//! AMD ACP6.3 Pink Sardine direct-PDM microphone host (`1022:15e2 rev 0x63`,
//! PCI class `04:80:00`) over its canonical stopped requester, isolated DMA
//! domain and owned UC BAR0 mapping.
use super::{Bridge, NativeServices, ServiceError, map};
use crate::{
    Clock,
    audio::acp63,
    bus::{
        dma::memory::PageSource,
        mmio::owned::Mapping,
        pci::{
            Address, Bar, ConfigSpace, Function,
            owned::OwnedConfig,
            requester::preparation::{self, Attachment},
        },
    },
};
use alloc::{boxed::Box, collections::VecDeque, string::String};
use core::{any::Any, fmt};

/// Revision byte for AMD ACP6.3 Pink Sardine (Phoenix / Phoenix2).
const PINK_SARDINE_REVISION: u8 = 0x63;
/// One 4 KiB capture period at 48 kHz 32-bit stereo = 512 frames (~10.67 ms).
const PERIOD_BYTES: usize = 4096;
/// Bytes per stereo 32-bit interleaved PCM frame (`acp63::CAPTURE_FORMAT`).
const FRAME_BYTES: usize = 8;
/// Software capture queue depth in stereo frames (~85.3 ms at 48 kHz).
const MAX_PENDING_FRAMES: usize = 4096;
/// AMD ACP6.3 coherent DMA address ceiling (bit 63 is the PTE valid flag).
const ACP63_DMA_ADDRESS_BITS: u8 = 40;
/// Linux `ps-pdm-dma.c` default PDM WOV microphone gain encoding (0..=3).
const ACP63_DEFAULT_GAIN: u8 = 3;

/// Whether a PCI function matches AMD ACP6.3 Pink Sardine (`1022:15e2`, class
/// `04:80:00`). Revision `0x63` is verified from configuration space on attach.
pub fn is_candidate(identity: &crate::bus::pci::Identity) -> bool {
    identity.vendor == 0x1022
        && identity.device == 0x15e2
        && identity.class == [0x04, 0x80, 0x00]
}

/// Why an AMD ACP6.3 direct-PDM microphone host did not attach.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum AttachError {
    Service(ServiceError),
    Preparation(preparation::Error),
    Block(crate::block::BlockError),
    Config(crate::bus::pci::ConfigError),
    Controller(acp63::Error),
}

impl fmt::Display for AttachError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Service(error) => error.fmt(f),
            Self::Preparation(error) => write!(f, "cold requester preparation: {error}"),
            Self::Block(error) => error.fmt(f),
            Self::Config(error) => error.fmt(f),
            Self::Controller(error) => write!(f, "{error:?}"),
        }
    }
}

/// What a failed ACP6.3 attach returns: its typed cause and any owner that must
/// outlive the device because it holds configuration, BAR or DMA leases.
pub type Failure = (AttachError, Option<Box<dyn Any>>);

fn keep(error: AttachError, owner: impl Any) -> Failure {
    (error, Some(Box::new(owner)))
}

struct Resources {
    controller: Option<acp63::Controller<acp63::pci::NativeRegisters, Clock>>,
    attachment: Option<Attachment>,
    _retiring_registers: Option<acp63::pci::NativeRegisters>,
    retiring_function: Option<Function<OwnedConfig>>,
    retiring_mapping: Option<Mapping>,
    _pin_failure: Option<preparation::PinReleaseFailure>,
}

struct Owner(Option<Box<Resources>>);
impl Drop for Owner {
    fn drop(&mut self) {
        // Dropping an un-retired host must never release live DMA, IOMMU
        // attachment or MMIO register mappings.
        core::mem::forget(self.0.take());
    }
}

/// Attached AMD ACP6.3 Pink Sardine direct-PDM internal microphone host.
///
/// The controller captures 48 kHz stereo signed 32-bit MSB-aligned PCM in
/// 4096-byte (512-frame) hardware periods; [`Host::read_frames`] drains
/// completed periods without stopping DMA.
pub struct Host {
    pub location: String,
    owner: Owner,
    pages: &'static dyn PageSource,
    pending: VecDeque<[i32; 2]>,
    period_scratch: [u8; PERIOD_BYTES],
}

impl Host {
    /// Attach an AMD ACP6.3 Pink Sardine direct-PDM microphone controller,
    /// initialize its hardware block and prepare its 4-period (16 KiB) capture
    /// ring. Call [`Host::start`] to begin streaming.
    ///
    /// # Safety
    /// [`NativeServices`]' contract holds for `services`, `clock` is the
    /// handoff's calibrated clock, `bridges` lists the PCI bridges above
    /// `address`, UEFI `ExitBootServices` has completed, and no competing
    /// firmware, SOF, SoundWire or AML/SMM owner drives this ACP function.
    #[expect(
        clippy::result_large_err,
        reason = "A failed ACP6.3 attach keeps its typed cause and all original resource owners"
    )]
    pub(in crate::probe) unsafe fn attach(
        services: &dyn NativeServices,
        address: Address,
        clock: Clock,
        bridges: &[Bridge],
    ) -> Result<Self, Failure> {
        let minimum = services
            .minimum_delay()
            .map_err(|error| (AttachError::Service(error), None))?;
        let mut preparing = services
            .prepare_requester(address)
            .map_err(|error| (AttachError::Service(error), None))?;

        let revision = match preparing.function_mut().config().read8(0x08) {
            Ok(revision) => revision,
            Err(error) => return Err(keep(AttachError::Config(error), preparing)),
        };
        if !is_candidate(&preparing.function_mut().identity()) || revision != PINK_SARDINE_REVISION {
            return Err(keep(
                AttachError::Controller(acp63::Error::UnsupportedController),
                preparing,
            ));
        }

        let (child, wov, soundwire) = observe_acpi(services, address, bridges);
        let config = acp63::Config {
            ownership: acp63::Ownership::ExclusiveDirect,
            acp_config: Some(0),
            child,
            wov,
            soundwire,
            dma_address_bits: ACP63_DMA_ADDRESS_BITS,
            gain: ACP63_DEFAULT_GAIN,
        };
        if config.soundwire == acp63::SoundWireOwnership::ActiveOrUnknown {
            return Err(keep(
                AttachError::Controller(acp63::Error::Ownership),
                preparing,
            ));
        }
        if config.child
            != Some(acp63::DmicChild {
                address: 2,
                audio_device_type: 2,
            })
            || matches!(
                config.wov,
                acp63::WovObservation::Value(0) | acp63::WovObservation::Unavailable
            )
        {
            return Err(keep(
                AttachError::Controller(acp63::Error::MicrophoneAbsent),
                preparing,
            ));
        }

        if let Err(error) = preparing.function_mut().power_up(minimum.as_ref()) {
            return Err(keep(AttachError::Block(error), preparing));
        }
        let bars = match preparing.function_mut().bars() {
            Ok(bars) => bars,
            Err(error) => return Err(keep(AttachError::Config(error), preparing)),
        };
        let bar = match bars[0] {
            Some(bar @ Bar::Memory { .. }) => bar,
            _ => {
                return Err(keep(
                    AttachError::Service(ServiceError::Refused("missing memory BAR")),
                    preparing,
                ));
            }
        };
        let mapping = match map(services, address, &bars, 0) {
            Ok(mapping) => mapping,
            Err(error) => return Err(keep(AttachError::Service(error), preparing)),
        };
        if let Err(error) = preparing.function_mut().enable_polled_decode() {
            return Err(keep(AttachError::Block(error), (preparing, mapping)));
        }

        // SAFETY: UEFI ExitBootServices completed before native probe, the
        // mount parked this function with Bus Master, MSI, MSI-X and INTx
        // disabled, and ACPI inspection excluded SoundWire and confirmed
        // direct-PDM ownership. Finalization drains the original root before
        // binding the requester's isolated DMA domain.
        let bound = match unsafe { preparing.acknowledge_quiescence() }.finalize() {
            Ok(bound) => bound,
            Err(failure) => {
                return Err(keep(
                    AttachError::Preparation(failure.error),
                    (failure, mapping),
                ));
            }
        };
        let domain = bound.attachment.domain();
        // SAFETY: `bound.requester` is the finalized stopped requester for this
        // exact function, `mapping` is its uniquely owned UC BAR0 mapping, and
        // `bar` is its sized BAR0. `Host` retains both owners and
        // `bound.attachment` until `Controller::shutdown` completes.
        let registers = match unsafe {
            acp63::pci::NativeRegisters::attach(bound.requester, mapping, bar)
        } {
            Ok(registers) => registers,
            Err(failure) => {
                return Err(keep(
                    AttachError::Controller(failure.error),
                    (failure.function, failure.mapping, bound.attachment),
                ));
            }
        };
        // SAFETY: `registers` and `domain` belong to this exact PCI 1022:15e2
        // rev 0x63 class 04:80:00 function held in D0 with INTx/MSI/MSI-X
        // disabled; child/_WOV/SoundWire observations came from this function's
        // ACPI companion, and `Host` retains all owners across errors and Drop.
        let mut controller =
            match unsafe { acp63::Controller::claim(registers, clock, config, domain) } {
                Ok(controller) => controller,
                Err(error) => {
                    return Err(keep(AttachError::Controller(error), bound.attachment));
                }
            };
        let pages = services.pages();
        if let Err(error) = controller.initialize() {
            return Err(keep(
                AttachError::Controller(error),
                (controller, bound.attachment),
            ));
        }
        if let Err(error) = controller.prepare_capture(pages, acp63::CAPTURE_FORMAT, PERIOD_BYTES) {
            return Err(keep(
                AttachError::Controller(error),
                (controller, bound.attachment),
            ));
        }
        Ok(Self {
            location: alloc::format!("{address}"),
            owner: Owner(Some(Box::new(Resources {
                controller: Some(controller),
                attachment: Some(bound.attachment),
                _retiring_registers: None,
                retiring_function: None,
                retiring_mapping: None,
                _pin_failure: None,
            }))),
            pages,
            pending: VecDeque::with_capacity(MAX_PENDING_FRAMES),
            period_scratch: [0u8; PERIOD_BYTES],
        })
    }

    fn controller_mut(
        &mut self,
    ) -> Result<&mut acp63::Controller<acp63::pci::NativeRegisters, Clock>, acp63::Error> {
        self.owner
            .0
            .as_deref_mut()
            .and_then(|r| r.controller.as_mut())
            .ok_or(acp63::Error::Shutdown)
    }

    /// Start continuous 48 kHz stereo PDM microphone capture.
    /// Calling `start` while already running succeeds immediately.
    pub fn start(&mut self) -> Result<(), acp63::Error> {
        let controller = self.controller_mut()?;
        match controller.state() {
            acp63::State::Running => Ok(()),
            acp63::State::Suspended => {
                controller.resume_held_d0()?;
                controller.start()
            }
            _ => controller.start(),
        }
    }

    /// Poll completed hardware capture periods and move up to `out.len()`
    /// 48 kHz stereo signed 32-bit MSB-aligned frames into `out`.
    pub fn read_frames(&mut self, out: &mut [[i32; 2]]) -> Result<usize, acp63::Error> {
        let controller = self
            .owner
            .0
            .as_deref_mut()
            .and_then(|r| r.controller.as_mut())
            .ok_or(acp63::Error::Shutdown)?;
        // Drain up to one full 4-period hardware ring per poll so completed
        // periods do not linger and trigger a hardware CaptureOverrun.
        for _ in 0..4 {
            match controller.capture_period(&mut self.period_scratch)? {
                Some(period) => {
                    let byte_count = (period.frames * FRAME_BYTES).min(PERIOD_BYTES);
                    let (chunks, _) = self.period_scratch[..byte_count].as_chunks::<8>();
                    for chunk in chunks {
                        if self.pending.len() == MAX_PENDING_FRAMES {
                            self.pending.pop_front();
                        }
                        let left = i32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]);
                        let right = i32::from_le_bytes([chunk[4], chunk[5], chunk[6], chunk[7]]);
                        self.pending.push_back([left, right]);
                    }
                }
                None => break,
            }
        }
        let count = out.len().min(self.pending.len());
        for (slot, frame) in out.iter_mut().zip(self.pending.drain(..count)) {
            *slot = frame;
        }
        Ok(count)
    }

    /// Recover from a hardware capture fault (such as `CaptureOverrun`) by
    /// resetting the ACP6.3 block, re-preparing the 4-period capture ring and
    /// restarting DMA.
    pub fn recover(&mut self) -> Result<(), acp63::Error> {
        self.pending.clear();
        let pages = self.pages;
        let controller = self
            .owner
            .0
            .as_deref_mut()
            .and_then(|r| r.controller.as_mut())
            .ok_or(acp63::Error::Shutdown)?;
        controller.initialize()?;
        controller.prepare_capture(pages, acp63::CAPTURE_FORMAT, PERIOD_BYTES)?;
        controller.start()
    }

    /// Park ACP6.3 PDM capture while keeping PCI D0 and the capture ring alive.
    pub fn suspend_held_d0(&mut self) -> Result<(), acp63::Error> {
        self.pending.clear();
        self.controller_mut()?.suspend_held_d0()
    }

    /// Restore the parked ACP6.3 capture ring into `Prepared` state; call
    /// [`Host::start`] afterwards to resume streaming.
    pub fn resume_held_d0(&mut self) -> Result<(), acp63::Error> {
        self.controller_mut()?.resume_held_d0()
    }

    /// Stop PDM DMA, park ZSC, unmap the capture ring, detach the requester's
    /// DMA domain, and retire BAR0 and configuration mappings.
    pub fn shutdown(&mut self) -> Result<(), acp63::Error> {
        self.pending.clear();
        let Some(r) = self.owner.0.as_deref_mut() else {
            return Ok(());
        };
        let controller = r.controller.as_mut().ok_or(acp63::Error::Shutdown)?;
        controller.shutdown()?;
        let controller = r.controller.take().unwrap();
        let (registers, _clock) = match controller.into_stopped() {
            Ok(parts) => parts,
            Err(controller) => {
                r.controller = Some(controller);
                return Err(acp63::Error::NeedsReset);
            }
        };
        let (function, mapping) = match registers.into_stopped_resources() {
            Ok(parts) => parts,
            Err(refusal) => {
                let error = refusal.error;
                r._retiring_registers = Some(refusal.owner);
                return Err(error);
            }
        };
        r.retiring_function = Some(function);
        r.retiring_mapping = Some(mapping);
        let attachment = r.attachment.as_mut().ok_or(acp63::Error::PciAuthority)?;
        attachment
            .validate_irq_actions()
            .map_err(|_| acp63::Error::PciAuthority)?;
        // SAFETY: `controller.shutdown()` stopped PDM DMA, disabled interrupts,
        // soft-reset ACP, cleared PAGE_BASE and Bus Master, drained posted
        // writes, unmapped the capture ring, and parked ZSC; no IRQ/work users
        // exist.
        let detached = unsafe { attachment.detach() }.map_err(acp63::Error::Dma)?;
        if let Err(failed) = attachment.release_irq_pins(detached) {
            r._pin_failure = Some(failed);
            return Err(acp63::Error::PciAuthority);
        }
        // SAFETY: controller and unique attachment are retired above; no
        // register or DMA user remains.
        unsafe { r.retiring_mapping.as_mut().unwrap().retire() }
            .map_err(|_| acp63::Error::PciAuthority)?;
        // SAFETY: unique attachment released its configuration retention above;
        // this is the sole remaining owner of the function's configuration map.
        unsafe { r.retiring_function.as_mut().unwrap().config().retire() }
            .map_err(|_| acp63::Error::PciAuthority)?;
        drop(self.owner.0.take());
        Ok(())
    }
}

#[cfg(feature = "native-acpi")]
fn observe_acpi(
    services: &dyn NativeServices,
    address: Address,
    bridges: &[Bridge],
) -> (
    Option<acp63::DmicChild>,
    acp63::WovObservation,
    acp63::SoundWireOwnership,
) {
    use crate::platform::acpi::{Handle, Value};

    let Some(session) = services.acpi() else {
        return (
            None,
            acp63::WovObservation::Unavailable,
            acp63::SoundWireOwnership::ActiveOrUnknown,
        );
    };
    let Some(acp) = super::companion(session, address, bridges) else {
        return (
            None,
            acp63::WovObservation::Unavailable,
            acp63::SoundWireOwnership::ActiveOrUnknown,
        );
    };
    let Ok(acp_path) = acp.path() else {
        return (
            None,
            acp63::WovObservation::Unavailable,
            acp63::SoundWireOwnership::ActiveOrUnknown,
        );
    };
    let Ok(devices) = session.all_devices() else {
        return (
            None,
            acp63::WovObservation::Unavailable,
            acp63::SoundWireOwnership::ActiveOrUnknown,
        );
    };

    let parent_of = |handle: Handle<'_>| -> Option<String> {
        let path = handle.path().ok()?;
        path.rsplit_once('.')
            .map(|(parent, _)| String::from(parent))
    };

    let mut dmic_child: Option<acp63::DmicChild> = None;
    let mut dmic_handle: Option<Handle<'_>> = None;
    let mut soundwire_present = matches!(
        acp.property("mipi-sdw-manager-list"),
        Ok(Some(Value::Integer(mask))) if mask != 0
    );

    for device in devices {
        if parent_of(device).as_deref() != Some(acp_path.as_str()) {
            continue;
        }
        if device.child("_STA").is_ok()
            && super::integer(device, "_STA").is_none_or(|status| status & 1 == 0)
        {
            continue;
        }
        let adr = super::integer(device, "_ADR");
        if adr == Some(2) {
            if let Ok(Some(Value::Integer(audio_device_type))) =
                device.property("acp-audio-device-type")
            {
                dmic_child = Some(acp63::DmicChild {
                    address: 2,
                    audio_device_type,
                });
                dmic_handle = Some(device);
            }
        } else if matches!(
            device.property("mipi-sdw-manager-list"),
            Ok(Some(Value::Integer(mask))) if mask != 0
        ) || matches!(
            device.property("mipi-sdw-sw-interface-revision"),
            Ok(Some(_))
        ) {
            // Note: acp-audio-device-type == 1 is the standard ACP HDA companion
            // node (HDA0, _ADR=1), not a SoundWire manager; Linux pci-ps.c
            // detects SoundWire through mipi-sdw-manager-list / interface revision.
            soundwire_present = true;
        }
    }

    // Linux sound/soc/amd/ps/pci-ps.c evaluates `_WOV` on the ACP PCI handle
    // (defaulting on after child match when `_WOV` is absent or fails).
    let mut wov = acp63::WovObservation::EvaluatedFailure;
    for handle in core::iter::once(acp).chain(dmic_handle) {
        if handle.child("_WOV").is_ok() {
            wov = match handle.evaluate(Some("_WOV"), &[]) {
                Ok(Some(Value::Integer(value))) => acp63::WovObservation::Value(value),
                _ => acp63::WovObservation::EvaluatedFailure,
            };
            break;
        }
    }

    let soundwire = if soundwire_present {
        acp63::SoundWireOwnership::ActiveOrUnknown
    } else {
        acp63::SoundWireOwnership::EnumeratedAbsent
    };

    (dmic_child, wov, soundwire)
}

#[cfg(not(feature = "native-acpi"))]
fn observe_acpi(
    _services: &dyn NativeServices,
    _address: Address,
    _bridges: &[Bridge],
) -> (
    Option<acp63::DmicChild>,
    acp63::WovObservation,
    acp63::SoundWireOwnership,
) {
    (
        None,
        acp63::WovObservation::Unavailable,
        acp63::SoundWireOwnership::ActiveOrUnknown,
    )
}
