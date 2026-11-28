//! The host's native audio bridge behind the guest's full-duplex USB Audio
//! Class 2.0 device (`stela_soc::usb::audio::Audio`):
//! - Playback: drains 48 kHz stereo MSB-aligned 32-bit PCM frames from the
//!   guest's UAC2 speaker ring and writes them to the physical HD Audio
//!   controller (`native::hda::Host`), scrubbing played ring tail with digital
//!   silence when idle or underrun.
//! - Capture: prefers an AMD ACP6.3 Pink Sardine direct-PDM microphone
//!   (`native::acp63::Host`, with automatic `CaptureOverrun` recovery) and
//!   falls back to an HD Audio analog microphone capture stream when no ACP63
//!   microphone is available, delivering 48 kHz stereo 32-bit MSB-aligned PCM
//!   into the guest's UAC2 microphone ring.
//!
//! Host hardware accesses run strictly outside the guest devices lock inside
//! `RestoreRoot::try_enter`, so a busy host drivers lock on another core never
//! stalls guest device access.
use super::{output, storage::RestoreRoot};
use alloc::{collections::VecDeque, vec, vec::Vec};
use stela_drivers::{
    audio::acp63,
    probe::native::{acp63 as native_acp63, hda as native_hda},
};
use stela_soc::machine::{AppleDevices, USB_AUDIO_CHANNELS};

/// Maximum stereo frames drained from the guest playback ring per service turn
/// (~21.3 ms at 48 kHz).
const TAKE_FRAMES: usize = 1024;
/// Maximum buffered playback frames held across busy host turns (~42.7 ms).
const MAX_PENDING_PLAYBACK: usize = 2048;
/// Maximum stereo capture frames read per service turn (~21.3 ms at 48 kHz).
const CAPTURE_FRAMES: usize = 1024;
/// Cap on logged ACP63 capture overrun recovery messages per boot.
const MAX_OVERRUN_LOGS: u8 = 8;

/// Guest-side USB audio state sampled under the guest devices lock before
/// touching host HDA or ACP63 hardware.
#[derive(Clone, Copy)]
pub(super) struct AudioSnapshot {
    capture_streaming: bool,
    capture_room: usize,
}

/// Host owner for physical HD Audio playback/capture and AMD ACP6.3 PDM
/// microphone capture feeding the guest's UAC2 duplex audio device.
pub struct HostAudio {
    hda: Option<native_hda::Host>,
    acp63: Option<native_acp63::Host>,
    hda_playback_open: bool,
    hda_capture_open: bool,
    root: u64,
    playback_failed: bool,
    capture_failed: bool,
    overrun_logs: u8,
    pending_playback: VecDeque<[i32; USB_AUDIO_CHANNELS]>,
    take_buf: Vec<[i32; USB_AUDIO_CHANNELS]>,
    capture_buf: Vec<[i32; USB_AUDIO_CHANNELS]>,
}

impl Drop for HostAudio {
    fn drop(&mut self) {
        self.shutdown();
    }
}

impl HostAudio {
    /// Opens host audio playback and capture from probed HD Audio controllers
    /// and AMD ACP6.3 direct-PDM microphone hosts. Must be called inside the
    /// loader identity root (`storage::open`).
    pub fn open(
        hda_hosts: Vec<native_hda::Host>,
        acp63_mics: Vec<native_acp63::Host>,
        root: u64,
    ) -> Option<Self> {
        let mut hda: Option<native_hda::Host> = None;
        let mut fallback_hda: Option<native_hda::Host> = None;
        let mut hda_playback_open = false;

        for mut host in hda_hosts {
            if hda.is_some() {
                output::arguments(format_args!("HOST AUDIO HDA unused {}\n", host.location));
                let _ = host.shutdown();
                continue;
            }
            match host.open_playback() {
                Ok(info) => {
                    output::arguments(format_args!(
                        "HOST AUDIO playback {} codec {} ({:08x}) {:?} pin={} conv={} \
                         {}Hz {}b {}ch ring={}B\n",
                        host.location,
                        info.codec_address,
                        info.codec_vendor_id,
                        info.device,
                        info.pin,
                        info.converter,
                        info.format.rate,
                        info.format.bits,
                        info.format.channels,
                        info.ring_bytes,
                    ));
                    if let Some(mut prior) = fallback_hda.take() {
                        let _ = prior.shutdown();
                    }
                    hda = Some(host);
                    hda_playback_open = true;
                }
                Err(error) => {
                    output::arguments(format_args!(
                        "HOST AUDIO playback {} open failed: {error:?}\n",
                        host.location
                    ));
                    if fallback_hda.is_none() {
                        fallback_hda = Some(host);
                    } else {
                        let _ = host.shutdown();
                    }
                }
            }
        }

        let mut acp63_host: Option<native_acp63::Host> = None;
        for mut mic in acp63_mics {
            if acp63_host.is_some() {
                output::arguments(format_args!("HOST AUDIO ACP63 unused {}\n", mic.location));
                let _ = mic.shutdown();
                continue;
            }
            match mic.start() {
                Ok(()) => {
                    output::arguments(format_args!(
                        "HOST AUDIO capture ACP63 {} started (48000Hz 32b 2ch direct-PDM)\n",
                        mic.location
                    ));
                    acp63_host = Some(mic);
                }
                Err(error) => {
                    output::arguments(format_args!(
                        "HOST AUDIO capture ACP63 {} start failed: {error:?}\n",
                        mic.location
                    ));
                    let _ = mic.shutdown();
                }
            }
        }

        let mut hda_capture_open = false;
        if acp63_host.is_none() {
            if hda.is_none() {
                hda = fallback_hda.take();
            }
            if let Some(host) = hda.as_mut() {
                match host.open_capture() {
                    Ok(true) => {
                        output::arguments(format_args!(
                            "HOST AUDIO capture HDA {} analog mic started (48000Hz 16b 2ch)\n",
                            host.location
                        ));
                        hda_capture_open = true;
                    }
                    Ok(false) => {
                        output::arguments(format_args!(
                            "HOST AUDIO capture HDA {}: no analog capture endpoint\n",
                            host.location
                        ));
                    }
                    Err(error) => {
                        output::arguments(format_args!(
                            "HOST AUDIO capture HDA {} open failed: {error:?}\n",
                            host.location
                        ));
                    }
                }
            }
        } else if let Some(mut unused) = fallback_hda.take() {
            let _ = unused.shutdown();
        }

        if !hda_playback_open && acp63_host.is_none() && !hda_capture_open {
            if let Some(mut unused) = hda.take() {
                let _ = unused.shutdown();
            }
            return None;
        }

        Some(Self {
            hda,
            acp63: acp63_host,
            hda_playback_open,
            hda_capture_open,
            root,
            playback_failed: false,
            capture_failed: false,
            overrun_logs: 0,
            pending_playback: VecDeque::with_capacity(MAX_PENDING_PLAYBACK),
            take_buf: vec![[0; USB_AUDIO_CHANNELS]; TAKE_FRAMES],
            capture_buf: vec![[0; USB_AUDIO_CHANNELS]; CAPTURE_FRAMES],
        })
    }

    /// Samples guest UAC2 playback frames and capture capacity under the guest
    /// devices lock, without touching host hardware.
    pub(super) fn snapshot(&mut self, devices: &mut AppleDevices) -> AudioSnapshot {
        let _ = devices.audio_take_due();
        let playback_streaming = devices.audio_streaming();
        if self.hda_playback_open && !self.playback_failed {
            if playback_streaming {
                let taken = devices.audio_take(&mut self.take_buf);
                if taken > 0 {
                    let overflow = self
                        .pending_playback
                        .len()
                        .saturating_add(taken)
                        .saturating_sub(MAX_PENDING_PLAYBACK);
                    if overflow > 0 {
                        let drop_count = overflow.min(self.pending_playback.len());
                        self.pending_playback.drain(..drop_count);
                    }
                    self.pending_playback
                        .extend(self.take_buf[..taken].iter().copied());
                }
            } else {
                self.pending_playback.clear();
            }
        }
        let capture_streaming = devices.audio_capture_streaming();
        let capture_room = if capture_streaming {
            devices.audio_capture_room()
        } else {
            0
        };
        AudioSnapshot {
            capture_streaming,
            capture_room,
        }
    }

    /// Drives physical HD Audio playback/silence scrubbing and ACP63/HDA
    /// microphone capture outside the guest devices lock inside a non-blocking
    /// loader-root entry. Returns captured frames to deliver into the guest.
    pub(super) fn step(&mut self, snapshot: AudioSnapshot) -> &[[i32; USB_AUDIO_CHANNELS]] {
        let playback_active = self.hda_playback_open && !self.playback_failed;
        let capture_active =
            (self.acp63.is_some() || self.hda_capture_open) && !self.capture_failed;
        if !playback_active && !capture_active {
            return &[];
        }
        // SAFETY: the loader root `storage::open` captured, which maps the
        // HDA and ACP6.3 controllers' registers and DMA pages for the whole run.
        let Some(_root) = (unsafe { RestoreRoot::try_enter(self.root) }) else {
            return &[];
        };

        if playback_active && let Some(hda) = self.hda.as_mut() {
            if !self.pending_playback.is_empty() {
                let slice = self.pending_playback.make_contiguous();
                match hda.write_playback(slice) {
                    Ok(written) => {
                        self.pending_playback.drain(..written);
                    }
                    Err(error) => {
                        output::arguments(format_args!(
                            "HOST AUDIO playback {} failed: {error:?}\n",
                            hda.location
                        ));
                        self.playback_failed = true;
                        self.pending_playback.clear();
                    }
                }
            } else if let Err(error) = hda.poll_playback_silence() {
                output::arguments(format_args!(
                    "HOST AUDIO playback {} silence poll failed: {error:?}\n",
                    hda.location
                ));
                self.playback_failed = true;
            }
        }

        let mut captured = 0usize;
        if capture_active {
            if let Some(mic) = self.acp63.as_mut() {
                let want = if snapshot.capture_streaming {
                    snapshot.capture_room.min(self.capture_buf.len())
                } else {
                    self.capture_buf.len()
                };
                match mic.read_frames(&mut self.capture_buf[..want]) {
                    Ok(read) => {
                        if snapshot.capture_streaming {
                            captured = read;
                        }
                    }
                    Err(acp63::Error::CaptureOverrun { produced, consumed }) => {
                        if self.overrun_logs < MAX_OVERRUN_LOGS {
                            self.overrun_logs += 1;
                            output::arguments(format_args!(
                                "HOST AUDIO capture ACP63 {} overrun \
                                 (produced={produced}, consumed={consumed}), recovering\n",
                                mic.location
                            ));
                        }
                        if let Err(error) = mic.recover() {
                            output::arguments(format_args!(
                                "HOST AUDIO capture ACP63 {} recovery failed: {error:?}\n",
                                mic.location
                            ));
                            self.capture_failed = true;
                        }
                    }
                    Err(error) => {
                        output::arguments(format_args!(
                            "HOST AUDIO capture ACP63 {} failed: {error:?}\n",
                            mic.location
                        ));
                        self.capture_failed = true;
                    }
                }
            } else if self.hda_capture_open
                && let Some(hda) = self.hda.as_mut()
            {
                let want = if snapshot.capture_streaming {
                    snapshot.capture_room.min(self.capture_buf.len())
                } else {
                    self.capture_buf.len()
                };
                if want > 0 {
                    match hda.read_capture(&mut self.capture_buf[..want]) {
                        Ok(read) => {
                            if snapshot.capture_streaming {
                                captured = read;
                            }
                        }
                        Err(error) => {
                            output::arguments(format_args!(
                                "HOST AUDIO capture HDA {} failed: {error:?}\n",
                                hda.location
                            ));
                            self.capture_failed = true;
                        }
                    }
                }
            }
        }

        &self.capture_buf[..captured]
    }

    /// Delivers captured microphone frames into the guest's UAC2 input ring.
    pub(super) fn deliver(devices: &mut AppleDevices, captured: &[[i32; USB_AUDIO_CHANNELS]]) {
        if !captured.is_empty() {
            let _ = devices.audio_deliver_capture(captured);
        }
    }

    /// Stops and retires active HDA and ACP63 controllers inside the loader
    /// identity root. Idempotent across explicit stop and `Drop`.
    pub(super) fn shutdown(&mut self) {
        let hda = self.hda.take();
        let acp63 = self.acp63.take();
        if hda.is_none() && acp63.is_none() {
            return;
        }
        self.hda_playback_open = false;
        self.hda_capture_open = false;
        self.pending_playback.clear();
        super::network::in_loader_root(self.root, || {
            if let Some(mut mic) = acp63 {
                let _ = mic.shutdown();
                drop(mic);
            }
            if let Some(mut host) = hda {
                let _ = host.shutdown();
                drop(host);
            }
        });
    }
}
