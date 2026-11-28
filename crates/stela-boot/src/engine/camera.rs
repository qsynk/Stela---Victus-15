//! The host's forwarded USB Video Class (UVC) camera behind the guest's
//! forwarded USB device (`stela_soc::usb::forwarded::Forwarded`).
//!
//! Control transfers (`SET_CONFIGURATION`, `SET_INTERFACE`,
//! `CLEAR_FEATURE(ENDPOINT_HALT)`, and UVC class/vendor EP0 requests) are
//! taken from the guest function outside the host drivers' lock, executed on
//! the physical `usb::forwarding::Device` inside `RestoreRoot::try_enter`,
//! and completed back into the guest function. While a non-zero streaming IN
//! alternate is active, the host continuously pipelines isochronous or bulk IN
//! transfers and delivers received payloads into `AppleDevices::camera_deliver_in`.
use super::{output, storage::RestoreRoot};
use alloc::{collections::VecDeque, string::String, vec, vec::Vec};
use stela_drivers::{
    bus::dma::{DmaAllocator, DmaBuffer, RegionAllocator},
    usb::{forwarding, xhci},
};
use stela_soc::machine::{
    AppleDevices, USB_FORWARDED_MAX_IN_QUEUE, UsbControlReply, UsbControlRequest, UsbControlTarget,
    UsbForwardedDescriptors, UsbForwardedEndpoint, UsbSpeed, UsbTransferType,
    usb_encode_string_descriptor,
};

/// Dedicated DMA arena carved from the host DMA region for camera endpoint
/// rings and bounce buffers (64 KiB aligned to match `xhci::MAX_TD`).
const CAMERA_DMA_BYTES: usize = 1024 * 1024;
/// Fallback arena when remaining host DMA memory is tight.
const CAMERA_DMA_FALLBACK_BYTES: usize = 512 * 1024;
/// Target number of concurrent isochronous packet-list requests in flight on
/// the physical xHCI controller while UVC streaming is active.
const ISO_INFLIGHT_TARGET: usize = 4;
/// Maximum service-interval packets packed into one isochronous request.
const ISO_BATCH_PACKETS: usize = 16;
/// Target transfer size for a bulk UVC streaming IN request.
const BULK_TRANSFER_BYTES: usize = 16 * 1024;
/// Headroom reserved in the guest IN queue before submitting more host IN work.
const GUEST_IN_QUEUE_HEADROOM: usize = 16;

/// Guest-side camera state sampled under the guest devices lock before touching
/// host USB hardware.
pub(super) struct GuestSnapshot {
    control: Option<UsbControlRequest>,
    streaming_in: Option<UsbForwardedEndpoint>,
    streaming_in_queue: usize,
    out_packets: Vec<(u8, Vec<u8>)>,
}

/// Completed host USB camera work ready to deliver back into the guest devices.
#[derive(Default)]
pub(super) struct HostOutcomes {
    control_reply: Option<UsbControlReply>,
    in_packets: Vec<(u8, Vec<u8>)>,
}

impl HostOutcomes {
    pub(super) fn is_empty(&self) -> bool {
        self.control_reply.is_none() && self.in_packets.is_empty()
    }
}

/// Host owner for one physical UVC camera forwarded to the guest USB hub.
pub struct HostCamera {
    /// Physical whole-device forwarding owner (dropped first in loader root).
    device: Option<forwarding::Device>,
    /// Dedicated DMA sub-allocator over `_arena`.
    dma: RegionAllocator,
    /// Backing DMA memory for `dma`; kept alive after `device` and `dma`.
    _arena: DmaBuffer,
    descriptors: UsbForwardedDescriptors,
    location: String,
    root: u64,
    /// Pending guest EP0 request held across turns when `RestoreRoot::try_enter`
    /// is busy on another core.
    pending_control: Option<UsbControlRequest>,
    /// Queued guest-to-host OUT packets waiting for submission.
    pending_out: VecDeque<(u8, Vec<u8>)>,
    /// In-flight non-EP0 OUT request, if any.
    out_inflight: Option<forwarding::Request>,
    /// Currently active streaming IN endpoint reported by the guest device.
    active_ep: Option<UsbForwardedEndpoint>,
    /// In-flight streaming IN requests on `active_ep`.
    inflight: VecDeque<forwarding::Request>,
    /// Terminal hardware or fencing error already reported.
    failed: bool,
}

impl Drop for HostCamera {
    fn drop(&mut self) {
        if let Some(mut device) = self.device.take() {
            super::network::in_loader_root(self.root, || {
                let _ = device.shutdown();
                drop(device);
            });
        }
    }
}

impl HostCamera {
    /// Claims the first forwarded camera probe found and carves its dedicated
    /// DMA slice from `dma`. Must be called in the loader identity root.
    pub fn first(
        cameras: Vec<forwarding::Device>,
        dma: &mut RegionAllocator,
        root: u64,
    ) -> Option<Self> {
        let mut cameras = cameras.into_iter();
        let device = cameras.next()?;
        let location = device.descriptors().location.clone();
        let summary = device.descriptors().summary();
        for mut extra in cameras {
            output::arguments(format_args!(
                "CAMERA unused {}\n",
                extra.descriptors().location
            ));
            let _ = extra.shutdown();
        }
        let arena = dma
            .allocate(CAMERA_DMA_BYTES, xhci::MAX_TD)
            .or_else(|_| dma.allocate(CAMERA_DMA_FALLBACK_BYTES, xhci::MAX_TD));
        let arena = match arena {
            Ok(arena) => arena,
            Err(error) => {
                output::arguments(format_args!(
                    "CAMERA FAILED {location}: dedicated DMA reservation failed: {error}\n"
                ));
                let mut device = device;
                let _ = device.shutdown();
                return None;
            }
        };
        // SAFETY: `arena` is owned exclusively by `HostCamera` in `_arena`,
        // declared after `device` and `dma`, and `Drop` retires `device` in
        // the loader root before `_arena` is released.
        let camera_dma = unsafe { RegionAllocator::within(&arena) };
        let descriptors = build_descriptors(device.descriptors());
        output::arguments(format_args!("CAMERA guest uses {summary}\n"));
        Some(Self {
            device: Some(device),
            dma: camera_dma,
            _arena: arena,
            descriptors,
            location,
            root,
            pending_control: None,
            pending_out: VecDeque::new(),
            out_inflight: None,
            active_ep: None,
            inflight: VecDeque::new(),
            failed: false,
        })
    }

    /// Physical descriptors presented verbatim on the guest hub port.
    pub fn descriptors(&self) -> UsbForwardedDescriptors {
        self.descriptors.clone()
    }

    /// Samples guest camera requests under the guest devices lock.
    pub(super) fn snapshot(&mut self, devices: &mut AppleDevices) -> GuestSnapshot {
        let control = if self.pending_control.is_none() {
            devices.camera_take_control()
        } else {
            None
        };
        let streaming_in = devices.camera_active_streaming_in();
        let streaming_in_queue = streaming_in.map_or(0, |ep| devices.camera_in_queue_len(ep.address));
        let out_packets = core::iter::from_fn(|| devices.camera_take_out()).collect();
        GuestSnapshot {
            control,
            streaming_in,
            streaming_in_queue,
            out_packets,
        }
    }

    /// Executes control transfers and pumps active streaming transfers on the
    /// physical xHCI controller outside the guest devices lock.
    pub(super) fn step(&mut self, snapshot: GuestSnapshot) -> HostOutcomes {
        let mut outcomes = HostOutcomes::default();
        if let Some(request) = snapshot.control {
            self.pending_control = Some(request);
        }
        self.pending_out.extend(snapshot.out_packets);
        if self.failed {
            if self.pending_control.take().is_some() {
                outcomes.control_reply = Some(UsbControlReply::Stall);
            }
            self.pending_out.clear();
            return outcomes;
        }
        // SAFETY: the loader root `storage::open` captured, which maps the
        // xHCI controller's registers and DMA pages for the whole run.
        let Some(_root) = (unsafe { RestoreRoot::try_enter(self.root) }) else {
            return outcomes;
        };

        // 1. Execute one pending EP0 control transfer if present, then return
        // immediately so `deliver()` commits the reply and updates the guest's
        // active interfaces/endpoints before the next turn samples streaming_in.
        if let Some(request) = self.pending_control.take() {
            outcomes.control_reply = Some(self.execute_control(request));
            return outcomes;
        }

        // 2. Track active streaming IN endpoint transitions (e.g. after a guest
        // USB bus reset), cancelling any pending host transfers on the old pipe.
        if self.active_ep != snapshot.streaming_in {
            let mut fenced = false;
            if let Some(old) = self.active_ep
                && !self.inflight.is_empty()
                && let Some(device) = self.device.as_mut()
            {
                let _ = device.cancel(old.address);
                let _ = device.take_completions();
                fenced = device.fenced();
            }
            self.active_ep = snapshot.streaming_in;
            self.inflight.clear();
            if fenced {
                self.refuse("cancelling streaming IN", "forwarded USB owner fenced");
                return outcomes;
            }
        }

        // 3. Poll completed streaming IN requests and drain cancellation receipts.
        self.poll_streaming_in(&mut outcomes.in_packets);

        // 4. Keep the physical streaming IN pipeline fed while the guest streams.
        if let Some(ep) = self.active_ep {
            let queued = snapshot.streaming_in_queue + outcomes.in_packets.len();
            if queued < USB_FORWARDED_MAX_IN_QUEUE.saturating_sub(GUEST_IN_QUEUE_HEADROOM) {
                self.submit_streaming_in(ep);
            }
        }

        // 5. Pump any non-EP0 OUT traffic if present.
        self.pump_out();

        outcomes
    }

    /// Delivers completed control replies and IN payloads into the guest device.
    pub(super) fn deliver(devices: &mut AppleDevices, outcomes: HostOutcomes) {
        if let Some(reply) = outcomes.control_reply {
            devices.camera_complete_control(reply);
        }
        for (endpoint, data) in outcomes.in_packets {
            devices.camera_deliver_in(endpoint, data);
        }
    }

    fn refuse(&mut self, what: &str, error: impl core::fmt::Display) {
        if !self.failed {
            output::arguments(format_args!(
                "CAMERA FAILED {} {what}: {error}\n",
                self.location
            ));
            self.failed = true;
        }
        self.inflight.clear();
        self.out_inflight = None;
        self.pending_out.clear();
    }

    fn execute_control(&mut self, request: UsbControlRequest) -> UsbControlReply {
        let Some(device) = self.device.as_mut() else {
            self.failed = true;
            return UsbControlReply::Stall;
        };
        let reply = match request.target {
            UsbControlTarget::SetConfiguration { configuration } => {
                self.inflight.clear();
                self.out_inflight = None;
                self.active_ep = None;
                let result = device.configure(configuration, &mut self.dma);
                let _ = device.take_completions();
                match result {
                    Ok(()) => UsbControlReply::Done,
                    Err(error) => {
                        output::arguments(format_args!(
                            "CAMERA {} SET_CONFIGURATION({configuration}) failed: {error}\n",
                            self.location
                        ));
                        UsbControlReply::Stall
                    }
                }
            }
            UsbControlTarget::SetInterface {
                interface,
                alternate,
            } => {
                if self.active_ep.is_some_and(|ep| ep.interface == interface) {
                    self.inflight.clear();
                    self.active_ep = None;
                }
                let result = device.set_interface(interface, alternate, &mut self.dma);
                let _ = device.take_completions();
                match result {
                    Ok(()) => UsbControlReply::Done,
                    Err(error) => {
                        output::arguments(format_args!(
                            "CAMERA {} SET_INTERFACE({interface}, alt {alternate}) failed: {error}\n",
                            self.location
                        ));
                        UsbControlReply::Stall
                    }
                }
            }
            UsbControlTarget::ClearHalt { endpoint } => {
                if self.active_ep.is_some_and(|ep| ep.address == endpoint) {
                    let _ = device.cancel(endpoint);
                    let _ = device.take_completions();
                    self.inflight.clear();
                }
                match device.clear_halt(endpoint) {
                    Ok(()) => UsbControlReply::Done,
                    Err(error) => {
                        output::arguments(format_args!(
                            "CAMERA {} CLEAR_HALT({endpoint:#x}) failed: {error}\n",
                            self.location
                        ));
                        UsbControlReply::Stall
                    }
                }
            }
            UsbControlTarget::Raw => match device.control(request.raw_setup, &request.data) {
                Ok(bytes) => {
                    if request.setup.device_to_host() && request.setup.length != 0 {
                        UsbControlReply::Data(bytes)
                    } else {
                        UsbControlReply::Done
                    }
                }
                Err(_) => UsbControlReply::Stall,
            },
        };
        if device.fenced() {
            self.refuse("control", "forwarded USB owner fenced");
        }
        reply
    }

    fn poll_streaming_in(&mut self, out: &mut Vec<(u8, Vec<u8>)>) {
        let Some(device) = self.device.as_mut() else {
            return;
        };
        let mut fence_error = None;
        while let Some(&request) = self.inflight.front() {
            match device.poll(request) {
                Ok(Some(completion)) => {
                    self.inflight.pop_front();
                    collect_completion(completion, out);
                }
                Ok(None) => break,
                Err(error) => {
                    self.inflight.pop_front();
                    if device.fenced() {
                        fence_error = Some(error);
                        break;
                    }
                }
            }
        }
        if let Ok(extra) = device.take_completions() {
            for completion in extra {
                collect_completion(completion, out);
            }
        }
        if let Some(error) = fence_error {
            self.refuse("polling streaming IN", error);
        } else if device.fenced() {
            self.refuse("polling streaming IN", "forwarded USB owner fenced");
        }
    }

    fn submit_streaming_in(&mut self, ep: UsbForwardedEndpoint) {
        let Some(device) = self.device.as_mut() else {
            return;
        };
        if !device.configuration().is_some_and(|c| c != 0) {
            return;
        }
        let mut fence_error = None;
        match ep.transfer_type {
            UsbTransferType::Isochronous => {
                let packet_len = usize::from(ep.bytes_per_interval)
                    .max(usize::from(ep.max_packet_size))
                    .min(xhci::MAX_TD);
                if packet_len == 0 {
                    return;
                }
                let batch = (xhci::MAX_TD / packet_len).clamp(1, ISO_BATCH_PACKETS);
                let lengths = vec![packet_len; batch];
                while self.inflight.len() < ISO_INFLIGHT_TARGET {
                    match device.submit_isochronous(ep.address, &lengths, &[], &mut self.dma) {
                        Ok(request) => self.inflight.push_back(request),
                        Err(error) => {
                            if device.fenced() {
                                fence_error = Some(error);
                            }
                            break;
                        }
                    }
                }
            }
            UsbTransferType::Bulk => {
                if self.inflight.is_empty() {
                    let max_packet = usize::from(ep.max_packet_size).max(1);
                    let transfer_len = ((BULK_TRANSFER_BYTES / max_packet).max(1) * max_packet)
                        .min(xhci::MAX_TD);
                    match device.submit(ep.address, 0, transfer_len, &[]) {
                        Ok(request) => self.inflight.push_back(request),
                        Err(error) => {
                            if device.fenced() {
                                fence_error = Some(error);
                            }
                        }
                    }
                }
            }
            UsbTransferType::Interrupt | UsbTransferType::Control => {}
        }
        if let Some(error) = fence_error {
            self.refuse("submitting streaming IN", error);
        }
    }

    fn pump_out(&mut self) {
        let Some(device) = self.device.as_mut() else {
            return;
        };
        let mut fence_error = None;
        if let Some(request) = self.out_inflight {
            match device.poll(request) {
                Ok(Some(_)) => self.out_inflight = None,
                Ok(None) => return,
                Err(error) => {
                    self.out_inflight = None;
                    if device.fenced() {
                        fence_error = Some(error);
                    }
                }
            }
        }
        if fence_error.is_none()
            && self.out_inflight.is_none()
            && let Some((endpoint, payload)) = self.pending_out.pop_front()
        {
            match device.submit(endpoint, 0, payload.len(), &payload) {
                Ok(request) => self.out_inflight = Some(request),
                Err(error) => {
                    if device.fenced() {
                        fence_error = Some(error);
                    }
                }
            }
        }
        if let Some(error) = fence_error {
            self.refuse("OUT transfer", error);
        }
    }
}

fn collect_completion(completion: forwarding::Completion, out: &mut Vec<(u8, Vec<u8>)>) {
    if !completion.packets.is_empty() {
        for packet in completion.packets {
            if !packet.data.is_empty() {
                out.push((completion.endpoint, packet.data));
            }
        }
    } else if matches!(
        completion.status,
        forwarding::Status::Complete | forwarding::Status::Isochronous(_)
    ) && !completion.data.is_empty()
    {
        out.push((completion.endpoint, completion.data));
    }
}

fn build_descriptors(physical: &xhci::Device) -> UsbForwardedDescriptors {
    let speed = match physical.speed {
        xhci::LOW_SPEED => UsbSpeed::Low,
        xhci::FULL_SPEED => UsbSpeed::Full,
        _ => UsbSpeed::High,
    };
    let configuration_descriptor = if !physical.configuration.is_empty() {
        physical.configuration.clone()
    } else {
        physical
            .configurations
            .first()
            .cloned()
            .unwrap_or_default()
    };
    let lang = physical.language.unwrap_or(0x0409).to_le_bytes();
    let mut strings = vec![(0u8, vec![4, 3, lang[0], lang[1]])];
    let mut push_string = |index: u8, text: Option<&String>| {
        if index != 0
            && !strings.iter().any(|(existing, _)| *existing == index)
            && let Some(text) = text
        {
            strings.push((index, usb_encode_string_descriptor(text)));
        }
    };
    push_string(physical.descriptor[14], physical.manufacturer.as_ref());
    push_string(physical.descriptor[15], physical.product.as_ref());
    push_string(physical.descriptor[16], physical.serial.as_ref());
    UsbForwardedDescriptors {
        speed,
        device_descriptor: physical.descriptor.to_vec(),
        configuration_descriptor,
        strings,
        address: 0,
    }
}
