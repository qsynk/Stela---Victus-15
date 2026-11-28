//! Conventional HDA through one original-root/config/BAR/DMA lifetime.
use super::{Failure, NativeServices, ServiceError, map};
use crate::{
    Clock,
    audio::{
        self,
        hda::{
            self, AnalogEndpoint, CodecFailure, CodecGraph, CodecSetup, PinConnection, PinDevice,
            PinOptions, StreamId, Vref,
        },
    },
    bus::{
        mmio::{Mmio, owned::Mapping},
        pci::Address,
    },
    probe::Error,
};
use alloc::{boxed::Box, string::String, vec::Vec};
mod lifetime;
pub use lifetime::Error as RetirementError;
use lifetime::{Core, Inputs, Native, OriginalUsers};

/// 48 kHz 16-bit signed stereo PCM format used by native cyclic HDA streams.
const STREAM_FORMAT: audio::PcmFormat = audio::PcmFormat {
    rate: 48_000,
    bits: 16,
    channels: 2,
};
const FRAME_BYTES: usize = 4;
const PERIOD_BYTES: usize = 4096;
const PERIODS: usize = 4;
const RING_BYTES: usize = PERIOD_BYTES * PERIODS;
/// Safety margin ahead of hardware LPIB to avoid racing DMA FIFO prefetch.
const PLAYBACK_GUARD_BYTES: usize = 512;
/// Lead-in silence written ahead of the playhead when recovering from underrun.
const UNDERRUN_LEAD_BYTES: usize = 1024;
/// Frames converted per stack-allocated scratch chunk during ring I/O.
const CHUNK_FRAMES: usize = 256;

/// Active analog playback stream parameters selected by [`Host::open_playback`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PlaybackInfo {
    pub codec_address: u8,
    pub codec_vendor_id: u32,
    pub pin: u8,
    pub converter: u8,
    pub device: PinDevice,
    pub format: audio::PcmFormat,
    pub ring_bytes: usize,
    pub period_bytes: usize,
}

struct PlaybackState {
    info: PlaybackInfo,
    stream: StreamId,
    write_cursor: usize,
    last_playhead: usize,
    queued_bytes: usize,
    dirty_bytes: usize,
}

struct CaptureState {
    stream: StreamId,
    read_cursor: usize,
}

/// HD Audio BAR0 through its actual owned uncached mapping/native widths.
pub struct Bar0 {
    mmio: Mmio,
    bytes: usize,
    mapping: Mapping,
}
impl hda::Registers for Bar0 {
    fn region_bytes(&self) -> usize {
        self.bytes
    }
    fn read8(&mut self, o: usize) -> u8 {
        self.mmio.read8(o)
    }
    fn read16(&mut self, o: usize) -> u16 {
        self.mmio.read16(o)
    }
    fn read32(&mut self, o: usize) -> u32 {
        self.mmio.read32(o)
    }
    fn write8(&mut self, o: usize, v: u8) {
        self.mmio.write8(o, v);
    }
    fn write16(&mut self, o: usize, v: u16) {
        self.mmio.write16(o, v);
    }
    fn write32(&mut self, o: usize, v: u32) {
        self.mmio.write32(o, v);
    }
}
pub struct Codec {
    pub graph: CodecGraph,
    pub setup: Result<CodecSetup, audio::Error>,
}
/// The real register provider/core/DMA allocator never escape independently.
/// Discovery is metadata; a retained success alone is not guest audio readiness.
pub struct Host {
    pub location: String,
    owner: Native<Bar0, audio::Timing<Clock>>,
    pub codecs: Vec<Codec>,
    pub codec_failures: Vec<CodecFailure>,
    pub discovery_error: Option<audio::Error>,
    playback: Option<PlaybackState>,
    capture: Option<CaptureState>,
}

fn write_ring(
    controller: &mut Core<Bar0, audio::Timing<Clock>>,
    stream: StreamId,
    offset: usize,
    bytes: &[u8],
) -> Result<(), audio::Error> {
    let first = bytes.len().min(RING_BYTES - offset);
    controller.write_pcm_live(stream, offset, &bytes[..first])?;
    if first < bytes.len() {
        controller.write_pcm_live(stream, 0, &bytes[first..])?;
    }
    Ok(())
}

fn zero_ring(
    controller: &mut Core<Bar0, audio::Timing<Clock>>,
    stream: StreamId,
    offset: usize,
    len: usize,
) -> Result<(), audio::Error> {
    let first = len.min(RING_BYTES - offset);
    controller.zero_pcm_live(stream, offset, first)?;
    if first < len {
        controller.zero_pcm_live(stream, 0, len - first)?;
    }
    Ok(())
}

fn read_ring(
    controller: &Core<Bar0, audio::Timing<Clock>>,
    stream: StreamId,
    offset: usize,
    bytes: &mut [u8],
) -> Result<(), audio::Error> {
    let first = bytes.len().min(RING_BYTES - offset);
    controller.read_pcm_live(stream, offset, &mut bytes[..first])?;
    if first < bytes.len() {
        controller.read_pcm_live(stream, 0, &mut bytes[first..])?;
    }
    Ok(())
}

fn advance_playhead_and_silence(
    controller: &mut Core<Bar0, audio::Timing<Clock>>,
    playback: &mut PlaybackState,
) -> Result<(), audio::Error> {
    let status = controller.status(playback.stream)?;
    let playhead = ((status.position_bytes as usize) % RING_BYTES) & !(FRAME_BYTES - 1);
    let advanced = (playhead + RING_BYTES - playback.last_playhead) % RING_BYTES;
    if advanced > 0 && playback.dirty_bytes > 0 {
        zero_ring(controller, playback.stream, playback.last_playhead, advanced)?;
        playback.dirty_bytes = playback.dirty_bytes.saturating_sub(advanced);
    }
    if advanced <= playback.queued_bytes {
        playback.queued_bytes -= advanced;
        playback.last_playhead = playhead;
    } else {
        playback.queued_bytes = 0;
        playback.last_playhead = playhead;
        playback.write_cursor = playhead;
    }
    Ok(())
}

fn choose_capture_vref(pin_caps: u32, device: PinDevice) -> Option<Vref> {
    const PIN_VREF: u32 = 0x37 << 8;
    if pin_caps & PIN_VREF == 0 {
        return Some(Vref::HighImpedance);
    }
    let order = if device == PinDevice::Microphone {
        [
            (12, Vref::EightyPercent),
            (9, Vref::Half),
            (13, Vref::Full),
            (8, Vref::HighImpedance),
            (10, Vref::Ground),
        ]
    } else {
        [
            (8, Vref::HighImpedance),
            (10, Vref::Ground),
            (9, Vref::Half),
            (12, Vref::EightyPercent),
            (13, Vref::Full),
        ]
    };
    order
        .into_iter()
        .find(|&(bit, _)| pin_caps & (1 << bit) != 0)
        .map(|(_, vref)| vref)
}

fn configure_route(
    controller: &mut Core<Bar0, audio::Timing<Clock>>,
    codec: &Codec,
    endpoint: &AnalogEndpoint,
    stream: StreamId,
    options: PinOptions,
) -> Result<(), audio::Error> {
    if matches!(codec.setup, Ok(CodecSetup::Realtek(_))) {
        controller.configure_realtek_route(&codec.graph, &endpoint.route, stream, 0, options)
    } else {
        controller.configure_analog_route(&codec.graph, &endpoint.route, stream, 0, options)
    }
}

fn is_preflight_route_rejection(error: audio::Error) -> bool {
    matches!(
        error,
        audio::Error::UnsupportedTopology
            | audio::Error::InvalidPinControl
            | audio::Error::RouteInUse
            | audio::Error::InvalidFormat
    )
}

impl Host {
    /// Select the best analog playback endpoint (plugged-in headphones, else
    /// internal speakers, else line-out/headphone fallback), configure its
    /// codec route with EAPD enabled and amplifiers unmuted, allocate a
    /// 4 x 4096-byte cyclic 48 kHz 16-bit stereo ring, zero it and start DMA.
    pub fn open_playback(&mut self) -> Result<PlaybackInfo, audio::Error> {
        if let Some(playback) = &self.playback {
            return Ok(playback.info);
        }
        let mut candidates: Vec<(usize, AnalogEndpoint)> = Vec::new();
        for (codec_index, codec) in self.codecs.iter().enumerate() {
            if codec.setup.is_err() {
                continue;
            }
            if let Ok(endpoints) = codec
                .graph
                .analog_endpoints(audio::Direction::Playback, STREAM_FORMAT)
            {
                for endpoint in endpoints {
                    candidates.push((codec_index, endpoint));
                }
            }
        }
        if candidates.is_empty() {
            return Err(audio::Error::UnsupportedTopology);
        }
        let codecs = &self.codecs;
        let capture = &mut self.capture;
        let state = self.owner.with_controller_and_dma(|controller, dma| {
            let mut scored: Vec<(u8, usize, AnalogEndpoint)> = Vec::with_capacity(candidates.len());
            for (codec_index, endpoint) in candidates {
                let codec = &codecs[codec_index];
                let config = endpoint.configuration;
                let device = config.device();
                let pin_caps = codec
                    .graph
                    .widget(endpoint.route.pin())
                    .and_then(|w| w.pin_capabilities)
                    .unwrap_or(0);
                let priority = match device {
                    PinDevice::Headphone => {
                        let plugged = if config.connection() != PinConnection::Fixed
                            && !config.no_presence_detection()
                            && pin_caps & (1 << 2) != 0
                        {
                            match controller.poll_pin_sense(&codec.graph, endpoint.route.pin()) {
                                Ok(sense) => sense.present,
                                Err(
                                    audio::Error::UnsupportedTopology
                                    | audio::Error::InvalidCodecGraph,
                                ) => false,
                                Err(error) => return Err(error),
                            }
                        } else {
                            false
                        };
                        if plugged { 0 } else { 3 }
                    }
                    PinDevice::Speaker => 1,
                    PinDevice::LineOut => 2,
                    _ => 4,
                };
                scored.push((priority, codec_index, endpoint));
            }
            scored.sort_by_key(|(priority, _, _)| *priority);

            // HDA codec routing requires all controller streams to be stopped.
            let paused_capture = capture.as_ref().map(|c| c.stream);
            if let Some(cap_stream) = paused_capture {
                controller.stop(cap_stream)?;
            }

            let stream = match controller.allocate_stream(
                audio::Direction::Playback,
                STREAM_FORMAT,
                PERIOD_BYTES,
                PERIODS,
                dma,
            ) {
                Ok(stream) => stream,
                Err(error) => {
                    if let Some(cap) = capture.as_mut() {
                        if controller.start(cap.stream).is_ok()
                            && let Ok(status) = controller.status(cap.stream)
                        {
                            cap.read_cursor = ((status.position.pcm_bytes as usize) % RING_BYTES)
                                & !(FRAME_BYTES - 1);
                        } else {
                            *capture = None;
                        }
                    }
                    return Err(error);
                }
            };

            let mut chosen = None;
            let mut last_error = audio::Error::UnsupportedTopology;
            for (_, codec_index, endpoint) in scored {
                let codec = &codecs[codec_index];
                let pin_caps = codec
                    .graph
                    .widget(endpoint.route.pin())
                    .and_then(|w| w.pin_capabilities)
                    .unwrap_or(0);
                let headphone = endpoint.configuration.device() == PinDevice::Headphone
                    && pin_caps & (1 << 3) != 0;
                let eapd = (pin_caps & (1 << 16) != 0).then_some(true);
                let options = PinOptions::Playback { headphone, eapd };
                match configure_route(controller, codec, &endpoint, stream, options) {
                    Ok(()) => {
                        chosen = Some((codec_index, endpoint));
                        break;
                    }
                    Err(error) if is_preflight_route_rejection(error) => {
                        last_error = error;
                    }
                    Err(error) => {
                        *capture = None;
                        return Err(error);
                    }
                }
            }
            let Some((codec_index, endpoint)) = chosen else {
                if let Some(cap) = capture.as_mut() {
                    if controller.start(cap.stream).is_ok()
                        && let Ok(status) = controller.status(cap.stream)
                    {
                        cap.read_cursor = ((status.position.pcm_bytes as usize) % RING_BYTES)
                            & !(FRAME_BYTES - 1);
                    } else {
                        *capture = None;
                    }
                }
                return Err(last_error);
            };
            controller.zero_pcm_live(stream, 0, RING_BYTES)?;
            controller.start(stream)?;
            let playhead = ((controller.position(stream)? as usize) % RING_BYTES)
                & !(FRAME_BYTES - 1);

            if let Some(cap) = capture.as_mut() {
                controller.start(cap.stream)?;
                cap.read_cursor = ((controller.status(cap.stream)?.position.pcm_bytes as usize)
                    % RING_BYTES)
                    & !(FRAME_BYTES - 1);
            }

            let codec = &codecs[codec_index];
            let info = PlaybackInfo {
                codec_address: codec.graph.address,
                codec_vendor_id: codec.graph.vendor_id,
                pin: endpoint.route.pin(),
                converter: endpoint.route.converter(),
                device: endpoint.configuration.device(),
                format: STREAM_FORMAT,
                ring_bytes: RING_BYTES,
                period_bytes: PERIOD_BYTES,
            };
            Ok(PlaybackState {
                info,
                stream,
                write_cursor: playhead,
                last_playhead: playhead,
                queued_bytes: 0,
                dirty_bytes: 0,
            })
        })?;
        let info = state.info;
        self.playback = Some(state);
        Ok(info)
    }

    /// Write 48 kHz stereo signed 32-bit MSB-aligned frames into the active
    /// 16-bit stereo cyclic DMA ring without overwriting unread audio. Returns
    /// the number of frames written.
    pub fn write_playback(&mut self, frames: &[[i32; 2]]) -> Result<usize, audio::Error> {
        let playback = self.playback.as_mut().ok_or(audio::Error::StreamStopped)?;
        self.owner.with_controller_and_dma(|controller, _| {
            advance_playhead_and_silence(controller, playback)?;
            if frames.is_empty() {
                return Ok(0);
            }
            if playback.queued_bytes < PLAYBACK_GUARD_BYTES {
                let lead = UNDERRUN_LEAD_BYTES - playback.queued_bytes;
                zero_ring(controller, playback.stream, playback.write_cursor, lead)?;
                playback.write_cursor = (playback.write_cursor + lead) % RING_BYTES;
                playback.queued_bytes = UNDERRUN_LEAD_BYTES;
            }
            let max_queued = RING_BYTES - PLAYBACK_GUARD_BYTES;
            let free_bytes = max_queued.saturating_sub(playback.queued_bytes);
            let to_write = frames.len().min(free_bytes / FRAME_BYTES);
            if to_write == 0 {
                return Ok(0);
            }
            let mut scratch = [0u8; CHUNK_FRAMES * FRAME_BYTES];
            for chunk in frames[..to_write].chunks(CHUNK_FRAMES) {
                let bytes_len = chunk.len() * FRAME_BYTES;
                let (dst_frames, _) = scratch[..bytes_len].as_chunks_mut::<4>();
                for (dst, &[left, right]) in dst_frames.iter_mut().zip(chunk) {
                    let l = ((left >> 16) as i16).to_le_bytes();
                    let r = ((right >> 16) as i16).to_le_bytes();
                    dst[0] = l[0];
                    dst[1] = l[1];
                    dst[2] = r[0];
                    dst[3] = r[1];
                }
                write_ring(
                    controller,
                    playback.stream,
                    playback.write_cursor,
                    &scratch[..bytes_len],
                )?;
                playback.write_cursor = (playback.write_cursor + bytes_len) % RING_BYTES;
                playback.queued_bytes += bytes_len;
                playback.dirty_bytes = RING_BYTES;
            }
            Ok(to_write)
        })
    }

    /// Zero already-played samples behind the hardware playhead so idle or
    /// underrun periods output digital silence rather than repeating stale PCM.
    pub fn poll_playback_silence(&mut self) -> Result<(), audio::Error> {
        let Some(playback) = self.playback.as_mut() else {
            return Ok(());
        };
        self.owner
            .with_controller_and_dma(|controller, _| advance_playhead_and_silence(controller, playback))
    }

    /// Open an optional 48 kHz 16-bit stereo analog capture stream if any
    /// discovered codec exposes an analog microphone or line-in endpoint.
    /// Returns `Ok(false)` when no analog capture endpoint is available.
    pub fn open_capture(&mut self) -> Result<bool, audio::Error> {
        if self.capture.is_some() {
            return Ok(true);
        }
        let mut candidates: Vec<(u8, usize, AnalogEndpoint, Vref)> = Vec::new();
        for (codec_index, codec) in self.codecs.iter().enumerate() {
            if codec.setup.is_err() {
                continue;
            }
            if let Ok(endpoints) = codec
                .graph
                .analog_endpoints(audio::Direction::Capture, STREAM_FORMAT)
            {
                for endpoint in endpoints {
                    let device = endpoint.configuration.device();
                    let pin_caps = codec
                        .graph
                        .widget(endpoint.route.pin())
                        .and_then(|w| w.pin_capabilities)
                        .unwrap_or(0);
                    let Some(vref) = choose_capture_vref(pin_caps, device) else {
                        continue;
                    };
                    let priority = match (device, endpoint.configuration.connection()) {
                        (PinDevice::Microphone, PinConnection::Fixed) => 0,
                        (PinDevice::Microphone, _) => 1,
                        _ => 2,
                    };
                    candidates.push((priority, codec_index, endpoint, vref));
                }
            }
        }
        if candidates.is_empty() {
            return Ok(false);
        }
        candidates.sort_by_key(|(priority, _, _, _)| *priority);

        let codecs = &self.codecs;
        let playback = &mut self.playback;
        let opened = self.owner.with_controller_and_dma(|controller, dma| {
            let paused_playback = playback.as_ref().map(|pb| pb.stream);
            if let Some(pb_stream) = paused_playback {
                controller.stop(pb_stream)?;
            }

            let stream = match controller.allocate_stream(
                audio::Direction::Capture,
                STREAM_FORMAT,
                PERIOD_BYTES,
                PERIODS,
                dma,
            ) {
                Ok(stream) => stream,
                Err(error) => {
                    if let Some(pb) = playback.as_mut() {
                        if controller.zero_pcm_live(pb.stream, 0, RING_BYTES).is_ok()
                            && controller.start(pb.stream).is_ok()
                            && let Ok(pos) = controller.position(pb.stream)
                        {
                            let playhead = ((pos as usize) % RING_BYTES) & !(FRAME_BYTES - 1);
                            pb.last_playhead = playhead;
                            pb.write_cursor = playhead;
                            pb.queued_bytes = 0;
                            pb.dirty_bytes = 0;
                        } else {
                            *playback = None;
                        }
                    }
                    return Err(error);
                }
            };

            let mut configured = false;
            for (_, codec_index, endpoint, vref) in candidates {
                let codec = &codecs[codec_index];
                let options = PinOptions::Capture { vref };
                match configure_route(controller, codec, &endpoint, stream, options) {
                    Ok(()) => {
                        configured = true;
                        break;
                    }
                    Err(error) if is_preflight_route_rejection(error) => {}
                    Err(error) => {
                        *playback = None;
                        return Err(error);
                    }
                }
            }

            let capture_state = if configured {
                controller.fill_capture(stream, 0)?;
                controller.start(stream)?;
                let read_cursor = ((controller.status(stream)?.position.pcm_bytes as usize)
                    % RING_BYTES)
                    & !(FRAME_BYTES - 1);
                Some(CaptureState {
                    stream,
                    read_cursor,
                })
            } else {
                None
            };

            if let Some(pb) = playback.as_mut() {
                controller.zero_pcm_live(pb.stream, 0, RING_BYTES)?;
                controller.start(pb.stream)?;
                let playhead = ((controller.position(pb.stream)? as usize) % RING_BYTES)
                    & !(FRAME_BYTES - 1);
                pb.last_playhead = playhead;
                pb.write_cursor = playhead;
                pb.queued_bytes = 0;
                pb.dirty_bytes = 0;
            }

            Ok(capture_state)
        })?;
        self.capture = opened;
        Ok(self.capture.is_some())
    }

    /// Read available 48 kHz stereo frames from the active analog capture ring,
    /// sign-extended and MSB-aligned to 32-bit signed samples.
    pub fn read_capture(&mut self, out: &mut [[i32; 2]]) -> Result<usize, audio::Error> {
        let capture = self.capture.as_mut().ok_or(audio::Error::StreamStopped)?;
        if out.is_empty() {
            return Ok(0);
        }
        self.owner.with_controller_and_dma(|controller, _| {
            let status = controller.status(capture.stream)?;
            let hw_pos = ((status.position.pcm_bytes as usize) % RING_BYTES) & !(FRAME_BYTES - 1);
            let available_bytes = (hw_pos + RING_BYTES - capture.read_cursor) % RING_BYTES;
            let to_read = out.len().min(available_bytes / FRAME_BYTES);
            if to_read == 0 {
                return Ok(0);
            }
            let mut scratch = [0u8; CHUNK_FRAMES * FRAME_BYTES];
            let mut written = 0;
            while written < to_read {
                let batch = (to_read - written).min(CHUNK_FRAMES);
                let bytes_len = batch * FRAME_BYTES;
                read_ring(
                    controller,
                    capture.stream,
                    capture.read_cursor,
                    &mut scratch[..bytes_len],
                )?;
                let (src_frames, _) = scratch[..bytes_len].as_chunks::<4>();
                for (dst, src) in out[written..written + batch].iter_mut().zip(src_frames) {
                    let left = i16::from_le_bytes([src[0], src[1]]);
                    let right = i16::from_le_bytes([src[2], src[3]]);
                    *dst = [i32::from(left) << 16, i32::from(right) << 16];
                }
                capture.read_cursor = (capture.read_cursor + bytes_len) % RING_BYTES;
                written += batch;
            }
            Ok(to_read)
        })
    }

    /// Explicit one-shot hardware/root/lease/Attachment/mapping retirement.
    /// Failure and unwind keep the complete graph and permanently close entry.
    pub fn shutdown(&mut self) -> Result<(), RetirementError> {
        self.playback = None;
        self.capture = None;
        self.owner.close()
    }
}
struct ColdOwner {
    requester: Option<crate::bus::pci::requester::preparation::PreparingRequester>,
    mapping: Option<Mapping>,
    minimum: Option<alloc::rc::Rc<dyn crate::bus::pci::power::Timer>>,
}
impl Drop for ColdOwner {
    fn drop(&mut self) {
        core::mem::forget(self.requester.take());
        core::mem::forget(self.mapping.take());
        core::mem::forget(self.minimum.take());
    }
}
/// # Safety
/// NativeServices ownership, calibrated clock and original D0/decode/power
/// hold. Conventional identity alone cannot exclude firmware/AML/SMM/DSP users.
/// Their original root/backing and competing-owner exclusions remain required.
/// UEFI `ExitBootServices` must have completed with legacy INTx and PCI
/// MSI/MSI-X disabled for this function before calling this factory.
#[expect(
    clippy::result_large_err,
    reason = "A failed HDA attach keeps its typed cause and all original resource owners"
)]
pub(in crate::probe) unsafe fn attach(
    services: &dyn NativeServices,
    address: Address,
    clock: Clock,
    minimum: alloc::rc::Rc<dyn crate::bus::pci::power::Timer>,
) -> Result<Host, Failure> {
    minimum.check().map_err(|error| {
        (
            Error::HdaNative(RetirementError::Controller(audio::Error::MinimumDelay(
                error,
            ))),
            None,
        )
    })?;
    // Check the largest selected conventional-core wait before any config or
    // vendor effect. Generic clock metadata alone does not qualify a timer.
    clock
        .check_duration(1_000_000)
        .map_err(|error| (Error::HdaNative(RetirementError::Clock(error)), None))?;
    let requester = services
        .prepare_requester(address)
        .map_err(|e| (Error::Native(e), None))?;
    let mut cold = ColdOwner {
        requester: Some(requester),
        mapping: None,
        minimum: Some(minimum),
    };
    if let Err(error) = cold
        .requester
        .as_mut()
        .unwrap()
        .function_mut()
        .power_up(cold.minimum.as_ref().unwrap().as_ref())
    {
        return Err((error.into(), Some(Box::new(cold))));
    }
    let bars = match cold.requester.as_mut().unwrap().function_mut().bars() {
        Ok(bars) => bars,
        Err(error) => return Err((error.into(), Some(Box::new(cold)))),
    };
    let mapping = match map(services, address, &bars, 0) {
        Ok(m) => m,
        Err(e) => return Err((Error::Native(e), Some(Box::new(cold)))),
    };
    cold.mapping = Some(mapping);
    if let Err(error) = cold
        .requester
        .as_mut()
        .unwrap()
        .function_mut()
        .enable_polled_decode()
    {
        return Err((error.into(), Some(Box::new(cold))));
    }
    let bar = bars[0].expect("map checked BAR0");
    let window = (|| {
        let mapping = cold.mapping.as_ref().unwrap();
        let bytes = mapping.bytes()?;
        Ok((mapping.address(0, bytes)?, bytes))
    })();
    let (window, bytes) = match window {
        Ok(v) => v,
        Err(e) => {
            return Err((
                Error::Native(ServiceError::Mapping(e)),
                Some(Box::new(cold)),
            ));
        }
    };
    let retained = match cold
        .requester
        .as_mut()
        .unwrap()
        .function_mut()
        .config()
        .retain_epoch()
    {
        Ok(retained) => retained,
        Err(e) => {
            return Err((
                Error::Native(ServiceError::Mapping(e)),
                Some(Box::new(cold)),
            ));
        }
    };
    let registers = Bar0 {
        // SAFETY: exactly this original owned UC BAR0; Native outer owner
        // keeps actual mapping across constructor error and callback unwind.
        mmio: unsafe { Mmio::new(window.as_ptr() as u64, bytes) },
        bytes,
        mapping: cold.mapping.take().unwrap(),
    };
    let inputs = Inputs {
        requester: cold.requester.take().unwrap(),
        registers,
        clock: audio::Timing::new(clock, cold.minimum.take().unwrap()),
        pages: services.pages(),
        bar,
        // SAFETY: UEFI ExitBootServices completed before native probe, the
        // mount parked this function with INTx/MSI/MSI-X disabled and no
        // competing firmware or Stela IRQ/work user exists; `retained` binds
        // this capability to this exact original configuration epoch.
        original_users: Some(unsafe { OriginalUsers::post_ebs(retained) }),
    };
    let mut owner = match Native::new(inputs) {
        Ok(owner) => owner,
        Err(failure) => {
            let error = failure
                .construction_error()
                .cloned()
                .map_or(Error::HdaNative(failure.error), Error::Device);
            return Err((error, Some(Box::new(failure))));
        }
    };
    let discovery = match owner.discover_and_setup() {
        Ok(d) => d,
        Err(error) => return Err((Error::HdaNative(error), Some(Box::new(owner)))),
    };
    Ok(Host {
        location: alloc::format!("{address}"),
        owner,
        codecs: discovery.codecs,
        codec_failures: discovery.codec_failures,
        discovery_error: discovery.discovery_error,
        playback: None,
        capture: None,
    })
}
