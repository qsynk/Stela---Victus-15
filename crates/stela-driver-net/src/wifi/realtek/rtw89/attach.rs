// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2024 Realtek Corporation
// Copyright(c) 2026 Stela contributors
//! Claimed RTL8852BE-VT (`PCI 10EC:B520`) probe/attach entrypoint.
//!
//! Brings the PCIe BAR2 function from cold power-on through WCPU firmware boot,
//! 12-element validation, eFuse/MAC readback, AX MAC/PHY/RF/RFK initialization,
//! BT-coex `GNT_WL` grant, and VIF 0 creation, returning a [`Rtw89Wifi`]
//! (`Keeper<Rtw89Station<NativeDevice>>`) implementing [`crate::Link`].
use super::{
    bootstrap::{self, Claim},
    station::{self, NativeDevice, NativeInit, Rtw89Station, Rtw89Wifi},
};
use crate::{
    Clock,
    bus::dma::{mapping::DmaDomain, memory::PageSource},
    firmware::Provider,
    wifi::{
        network::Network,
        realtek::{firmware::Layout, identity::Observed},
        regulatory::database::{self, Database},
    },
};
use alloc::{format, string::String, sync::Arc};
use core::{any::Any, fmt, ptr::NonNull};
use stela_driver_base::entropy::Entropy;

/// Host services and target Wi-Fi network required to attach an RTL8852BE-VT
/// station.
pub struct Inputs {
    pub firmware: &'static dyn Provider,
    pub pages: &'static dyn PageSource,
    pub clock: Clock,
    /// `regulatory.db`, whose country `network.country` names, or world domain
    /// `"00"` when `network.country` is `None`.
    pub database: Database,
    pub network: Network,
    /// Source of WPA2/WPA3 handshake nonces and SAE scalars.
    pub entropy: Arc<dyn Entropy>,
    /// Whether the PCI function has a routed MSI vector.
    pub vector: bool,
}

/// Why an RTL8852BE-VT function did not reach a working [`Rtw89Wifi`] station.
#[derive(Debug)]
pub enum AttachError {
    /// No regulatory database loaded, so the radio may not transmit.
    NoRegulatoryDatabase,
    /// `regulatory.db` holds no usable rules for the network's country.
    Country([u8; 2], database::Error),
    /// Cold power-on, PCIe pre-init, firmware download, or eFuse readback failed.
    Bootstrap(bootstrap::Error),
    /// AX MAC/PHY/RF/RFK/VIF hardware initialization failed.
    Hardware(String),
    /// Station or scanner state-machine initialization failed.
    Station(station::Error),
}

impl fmt::Display for AttachError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoRegulatoryDatabase => f.write_str("RTL8852BE-VT: no regulatory database"),
            Self::Country(alpha2, error) => write!(
                f,
                "RTL8852BE-VT: regulatory.db country {}: {error:?}",
                alpha2.escape_ascii()
            ),
            Self::Bootstrap(error) => write!(f, "RTL8852BE-VT bring-up: {error}"),
            Self::Hardware(error) => write!(f, "RTL8852BE-VT hardware init: {error}"),
            Self::Station(error) => write!(f, "RTL8852BE-VT station: {error}"),
        }
    }
}

/// Bring up the claimed RTL8852BE-VT (`PCI 10EC:B520`) BAR2 function and keep
/// it connected to `inputs.network`, returning a [`crate::Link`].
///
/// # Safety
/// [`bootstrap::bring_up`]'s contract holds for `window`, `bytes`, `owner`,
/// `domain`, and `inputs.pages`, and if `inputs.vector` is true then `owner`'s
/// PCI function has a routed MSI.
pub unsafe fn attach(
    window: NonNull<u8>,
    bytes: usize,
    owner: Arc<dyn Any>,
    domain: Arc<dyn DmaDomain>,
    observed: Observed,
    inputs: Inputs,
) -> Result<Rtw89Wifi, AttachError> {
    let alpha2 = inputs.network.country.unwrap_or(*b"00");
    let country = inputs
        .database
        .select(alpha2)
        .map_err(|error| AttachError::Country(alpha2, error))?;

    // SAFETY: forwarded from caller.
    let brought_up = unsafe {
        bootstrap::bring_up(Claim {
            window,
            bytes,
            owner,
            clock: inputs.clock,
            pages: inputs.pages,
            domain: domain.clone(),
            firmware: inputs.firmware,
            observed,
        })
    }
    .map_err(AttachError::Bootstrap)?;

    // Re-borrow the verified firmware elements from the `'static` provider so
    // `NativeDevice::new` can load BB_REG, BB_GAIN, RADIO_A/B, RF_NCTL, and TXPWR.
    let staged = match brought_up.profile.stage(inputs.firmware) {
        Ok(staged) => staged,
        Err(error) => {
            let _ = brought_up.shutdown();
            return Err(AttachError::Hardware(format!(
                "firmware re-stage failed: {error:?}"
            )));
        }
    };
    let elements = match &staged.layout {
        Layout::Rtw89(image) => match image.elements() {
            Ok(elements) => elements,
            Err(error) => {
                let _ = brought_up.shutdown();
                return Err(AttachError::Hardware(format!(
                    "firmware elements parse failed: {error:?}"
                )));
            }
        },
        Layout::Rtw88(_) => {
            let _ = brought_up.shutdown();
            return Err(AttachError::Hardware(String::from(
                "unexpected rtw88 firmware layout for RTL8852BE-VT",
            )));
        }
    };

    let _ = inputs.vector;
    let device = NativeDevice::new(NativeInit {
        brought_up,
        elements: &elements,
        pages: inputs.pages,
        domain,
    })
    .map_err(AttachError::Hardware)?;
    let address = device.address();
    let radio = Rtw89Station::new(device, address, country, inputs.clock)
        .map_err(AttachError::Station)?;
    Ok(radio.keep(inputs.network, inputs.entropy))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wifi::intel::policy::tests::regdb;

    #[test]
    fn attach_error_formats_human_readable_messages() {
        let no_db = format!("{}", AttachError::NoRegulatoryDatabase);
        assert!(no_db.contains("RTL8852BE-VT"));

        let bad_country = match regdb(&[(*b"US", &[(2_402_000, 2_472_000, 0, 2000)])]).select(*b"ZZ")
        {
            Err(error) => error,
            Ok(_) => panic!("expected unknown country error"),
        };
        let country_msg = format!("{}", AttachError::Country(*b"ZZ", bad_country));
        assert!(country_msg.contains("ZZ"));

        let hw_msg = format!("{}", AttachError::Hardware(String::from("rfk timeout")));
        assert!(hw_msg.contains("rfk timeout"));
    }
}
