// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2020-2024 Realtek Corporation
//! End-to-end hardware bring-up for Realtek RTL8852BE-VT (`PCI 10EC:B520`):
//! firmware staging & 12-element verification, MAC power-on, secure-boot fuse
//! check, DMAC/DLE/HFC pre-init, PCIe 32-bit DMA ring setup, WCPU firmware
//! download & readiness confirmation, and DDV/DAV eFuse + phycap readback.
use super::{
    download,
    efuse::{self, Efuse},
    io::{NativeBar, Rtw89Io},
    pci::PciDma,
    power::{self, PowerCalibration},
    registers::*,
};
use crate::{
    Clock,
    bus::dma::{mapping::DmaDomain, memory::PageSource},
    firmware::Provider,
    wifi::realtek::{
        firmware::{Layout, REQUIRED_AX_NO_6GHZ_ELEMENTS, Rtw89},
        identity::{Chip, Observed, Profile},
    },
};
use alloc::{format, string::String, sync::Arc};
use core::{
    any::Any,
    fmt::{self, Debug},
    ptr::NonNull,
};

/// Claimed RTL8852BE-VT BAR2 function and host services needed for bring-up.
pub struct Claim {
    /// Exclusive uncached BAR2 mapping (`>= 0x1_0000` bytes).
    pub window: NonNull<u8>,
    pub bytes: usize,
    /// Keeps the PCI claim and BAR2 mapping alive.
    pub owner: Arc<dyn Any>,
    pub clock: Clock,
    pub pages: &'static dyn PageSource,
    pub domain: Arc<dyn DmaDomain>,
    pub firmware: &'static dyn Provider,
    pub observed: Observed,
}

/// Which bring-up stage failed, with its typed detail.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Error {
    pub step: &'static str,
    pub detail: String,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}: {}", self.step, self.detail)
    }
}

fn at<E: Debug>(step: &'static str) -> impl FnOnce(E) -> Error {
    move |error| Error {
        step,
        detail: format!("{error:?}"),
    }
}

/// Ownership transferred from [`BroughtUp`] into [`super::station::NativeDevice`].
pub(super) struct BroughtUpParts {
    pub(super) profile: Profile,
    pub(super) firmware_version: [u8; 4],
    pub(super) efuse: Efuse,
    pub(super) bar: NativeBar,
    pub(super) pci: PciDma,
}

/// An RTL8852BE-VT with WCPU firmware running, trailing PHY/TXPWR firmware
/// elements validated, and factory MAC/eFuse/phycap read from hardware.
pub struct BroughtUp {
    pub profile: Profile,
    /// Analog chip version (`XTAL_SI_CV` bits `3:0`).
    pub acv: u8,
    pub firmware_version: [u8; 4],
    pub commit_id: u32,
    pub element_count: usize,
    pub efuse: Efuse,
    live: Option<(NativeBar, PciDma)>,
}

impl BroughtUp {
    /// Hand exclusive ownership of the live BAR2 window and PCIe DMA rings to
    /// the station hardware driver without quarantining them on drop.
    pub(super) fn into_parts(mut self) -> Option<BroughtUpParts> {
        let (bar, pci) = self.live.take()?;
        Some(BroughtUpParts {
            profile: self.profile,
            firmware_version: self.firmware_version,
            efuse: self.efuse,
            bar,
            pci,
        })
    }

    /// Cleanly stop all PCIe DMA channels, unmap rings only after hardware
    /// confirms DMA idle, and power down the MAC. If DMA cannot be proven
    /// idle, every DMA mapping and the BAR2 claim are permanently quarantined.
    pub fn shutdown(mut self) -> Result<(), Error> {
        let Some((mut bar, mut pci)) = self.live.take() else {
            return Ok(());
        };
        if let Err(error) = pci.stop_and_drain(&mut bar) {
            pci.quarantine();
            bar.quarantine();
            return Err(at("dma shutdown")(error));
        }
        // SAFETY: `stop_and_drain` confirmed PCIe DMA and interrupts are idle.
        unsafe { power::power_off(&mut bar) }.map_err(at("power off"))?;
        Ok(())
    }
}

impl Drop for BroughtUp {
    fn drop(&mut self) {
        if let Some((mut bar, mut pci)) = self.live.take() {
            // Never unmap live DMA or drop the BAR claim without explicit
            // acknowledged quiescence via `BroughtUp::shutdown` or handoff.
            pci.quarantine();
            bar.quarantine();
        }
    }
}

/// Bring an RTL8852BE-VT (`PCI 10EC:B520`) from cold BAR2 to running WCPU
/// firmware and verified factory eFuse/MAC identity.
///
/// # Safety
/// `claim.window` is the exclusive uncached BAR2 of the RTL8852BE-VT described
/// by `claim.observed`, with prior DMA and interrupts quiet; `claim.domain`
/// isolates that requester, and `claim.pages` supplies coherent write-back RAM.
pub unsafe fn bring_up(claim: Claim) -> Result<BroughtUp, Error> {
    let Claim {
        window,
        bytes,
        owner,
        clock,
        pages,
        domain,
        firmware,
        observed,
    } = claim;

    let profile = Profile::select(observed).map_err(at("identity"))?;
    if profile.chip() != Chip::Rtl8852Bt {
        return Err(Error {
            step: "identity",
            detail: format!("expected Rtl8852Bt, got {:?}", profile.chip()),
        });
    }

    let staged = profile.stage(firmware).map_err(at("firmware"))?;
    let rtw89 = match &staged.layout {
        Layout::Rtw89(image) => image,
        Layout::Rtw88(_) => {
            return Err(Error {
                step: "firmware",
                detail: String::from("unexpected rtw88 layout for RTL8852BE-VT"),
            });
        }
    };
    let elements = rtw89.elements().map_err(at("firmware elements"))?;
    let missing = Rtw89::missing_elements(&elements, REQUIRED_AX_NO_6GHZ_ELEMENTS);
    if missing != 0 {
        return Err(Error {
            step: "firmware elements",
            detail: format!("missing required AX firmware element bitmask {missing:#x}"),
        });
    }
    let firmware_version = rtw89.image.version;
    let commit_id = rtw89.image.commit_id;
    let element_count = elements.len();

    // SAFETY: forwarded from `bring_up`'s exclusive BAR2 contract.
    let mut bar = unsafe { NativeBar::new(window, bytes, owner, clock, profile) }
        .map_err(at("bar2"))?;
    let mut pci = PciDma::allocate(pages, domain).map_err(at("dma rings"))?;

    let mut dma_published = false;
    let outcome = (|| -> Result<(u8, Efuse), Error> {
        PciDma::disable_interrupts(&mut bar).map_err(at("interrupt mask"))?;

        // SAFETY: requester is exclusively owned and DMA is quiet.
        unsafe { power::power_on(&mut bar, PowerCalibration::default()) }
            .map_err(at("power on"))?;

        let secure_fuses = efuse::read_secure_boot_bytes(&mut bar).map_err(at("secure fuse"))?;
        if secure_fuses != [0xff, 0xff] {
            return Err(Error {
                step: "secure boot",
                detail: format!(
                    "fused MSS secure-boot bytes {:02x} {:02x} are not yet supported",
                    secure_fuses[0], secure_fuses[1]
                ),
            });
        }

        // rtw89_mac_ctrl_hci_dma_trx(true)
        bar.write32_set(R_AX_HCI_FUNC_EN, B_AX_HCI_TXDMA_EN | B_AX_HCI_RXDMA_EN)
            .map_err(at("hci dma enable"))?;

        download::dmac_pre_init(&mut bar).map_err(at("dmac pre-init"))?;

        dma_published = true;
        // SAFETY: MAC power and DMAC pre-init succeeded on this exclusive requester.
        unsafe { pci.mac_pre_init(&mut bar) }.map_err(at("pcie pre-init"))?;

        download::download_firmware(&mut bar, &mut pci, &rtw89.image)
            .map_err(at("firmware download"))?;

        let efuse = efuse::read_efuse_and_phycap(&mut bar).map_err(at("efuse"))?;
        let acv = bar.xtal_si_read(XTAL_SI_CV).map_err(at("acv"))? & XTAL_SI_ACV_MASK;
        Ok((acv, efuse))
    })();

    match outcome {
        Ok((acv, efuse)) => Ok(BroughtUp {
            profile,
            acv,
            firmware_version,
            commit_id,
            element_count,
            efuse,
            live: Some((bar, pci)),
        }),
        Err(error) => {
            if dma_published && pci.stop_and_drain(&mut bar).is_err() {
                pci.quarantine();
                bar.quarantine();
                return Err(error);
            }
            // SAFETY: DMA was either never published or confirmed stopped above.
            let _ = unsafe { power::power_off(&mut bar) };
            Err(error)
        }
    }
}
