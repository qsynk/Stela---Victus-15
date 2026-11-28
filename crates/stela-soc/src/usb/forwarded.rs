//! A guest-side USB device whose descriptors, control transfers, and data
//! endpoints are forwarded to and from a physical USB device on the host.
//!
//! Evidence: USB 2.0 sections 8.5.3 (control transfers), 9.1 (device states),
//! 9.3–9.4 (standard device requests), 9.6 (descriptors) and USB 3.2 9.6.2
//! (BOS descriptor), 9.6.7 (SuperSpeed Endpoint Companion).
//!
//! Standard read-only descriptor queries (`GET_DESCRIPTOR` for Device,
//! Configuration, cached String, and optional BOS) and `SET_ADDRESS` are
//! answered locally so guest enumeration succeeds with the physical device's
//! verbatim identity (for example, macOS `AppleUSBVideoSupport` /
//! `uvcassistant` binding natively to a UVC webcam). State-changing standard
//! requests (`SET_CONFIGURATION`, `SET_INTERFACE`, non-isochronous
//! `CLEAR_FEATURE(ENDPOINT_HALT)`) and all class/vendor control transfers
//! (such as UVC `GET_CUR`/`SET_CUR`/`GET_MIN`/`GET_MAX`/`GET_DEF`/`GET_INFO`/
//! `GET_RES` Probe/Commit controls) are queued as [`HostControlRequest`]s;
//! EP0 returns [`Reply::Nak`] until the host finishes the physical transfer
//! and calls [`Forwarded::complete_control`].
//!
//! Active interfaces and endpoints are parsed directly from the physical
//! configuration descriptor. Isochronous, bulk, and interrupt IN packets
//! delivered by the host via [`Forwarded::deliver_in`] are chunked onto the
//! bus at the endpoint's packet limit (with high-bandwidth `mult` support for
//! UVC isochronous streams), and an empty IN queue returns [`Reply::Nak`]
//! (which xHCI converts to a zero-length packet on isochronous IN).
use super::{
    BusPeer, Function, Reply, Speed, Token,
    control::{
        self, CLASS, CLEAR_FEATURE, CONFIGURATION, DEVICE, DEVICE_QUALIFIER, ENDPOINT,
        ENDPOINT_HALT, GET_CONFIGURATION, GET_DESCRIPTOR, GET_INTERFACE, GET_STATUS, INTERFACE,
        OTHER_SPEED_CONFIGURATION, RECIPIENT_DEVICE, RECIPIENT_ENDPOINT, RECIPIENT_INTERFACE,
        SET_ADDRESS, SET_CONFIGURATION, SET_FEATURE, SET_INTERFACE, STANDARD, STRING, Setup,
    },
};
use crate::Result;
use alloc::{
    collections::{BTreeMap, VecDeque},
    vec,
    vec::Vec,
};
use stela_contracts::refuse;

/// Vendor request type in `bmRequestType[6:5]` (USB 2.0 Table 9-2).
const VENDOR: u8 = 0x40;
/// Binary Device Object Store descriptor type (USB 3.2 Table 9-6).
const BOS: u8 = 0x0f;
/// SuperSpeed Endpoint Companion descriptor type (USB 3.2 9.6.7).
const SS_ENDPOINT_COMPANION: u8 = 0x30;
/// Maximum control OUT data stage size accepted (matches host forwarding cap).
const MAX_CONTROL_DATA: usize = 4096;

/// Maximum queued host-to-guest packets per active IN endpoint.
pub const MAX_IN_QUEUE: usize = 128;
/// Maximum queued guest-to-host packets across all OUT endpoints.
pub const MAX_OUT_QUEUE: usize = 64;

/// USB endpoint transfer type from `bmAttributes[1:0]` (USB 2.0 Table 9-13).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransferType {
    Control,
    Isochronous,
    Bulk,
    Interrupt,
}

impl TransferType {
    const fn from_attributes(attributes: u8) -> Self {
        match attributes & 0x03 {
            0 => Self::Control,
            1 => Self::Isochronous,
            2 => Self::Bulk,
            _ => Self::Interrupt,
        }
    }
}

/// Physical device descriptors presented verbatim to the guest.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ForwardedDescriptors {
    /// Signaling speed on the guest hub port.
    pub speed: Speed,
    /// Standard 18-byte USB Device Descriptor from the physical device.
    pub device_descriptor: Vec<u8>,
    /// Complete USB Configuration Descriptor (configuration header plus all
    /// interface, class-specific, and endpoint descriptors).
    pub configuration_descriptor: Vec<u8>,
    /// Cached string descriptors as `(index, raw_descriptor_bytes)` pairs.
    /// Index `0` is the LANGID list; if absent, US English (`0x0409`) is
    /// served by default.
    pub strings: Vec<(u8, Vec<u8>)>,
    /// Initial USB device address (`0` before guest `SET_ADDRESS`).
    pub address: u8,
}

/// Encodes UTF-8 text into a standard USB string descriptor (`[bLength, 3, utf16le...]`).
pub fn encode_string_descriptor(text: &str) -> Vec<u8> {
    control::string(text)
}

/// Dispatch classification for a [`HostControlRequest`], matching the managed
/// operations of `stela_drivers::usb::forwarding::Device`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ControlTarget {
    /// Standard `SET_CONFIGURATION` (`bConfigurationValue`).
    SetConfiguration { configuration: u8 },
    /// Standard `SET_INTERFACE` (`bInterfaceNumber`, `bAlternateSetting`).
    SetInterface { interface: u8, alternate: u8 },
    /// Standard `CLEAR_FEATURE(ENDPOINT_HALT)` on a non-isochronous endpoint.
    ClearHalt { endpoint: u8 },
    /// Any other host-bound control transfer (UVC/class/vendor IN or OUT, or
    /// uncached descriptor query such as BOS / Device Qualifier / String).
    Raw,
}

/// A guest EP0 control request queued for execution on the host USB device.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HostControlRequest {
    /// Parsed 8-byte SETUP fields.
    pub setup: Setup,
    /// Raw 8-byte little-endian SETUP packet ready for `forwarding::Device::control`.
    pub raw_setup: [u8; 8],
    /// Whether this request is a managed state change or raw control transfer.
    pub target: ControlTarget,
    /// Host-to-device OUT data payload (empty for IN and no-data transfers).
    pub data: Vec<u8>,
}

/// Completion supplied by the host for an in-flight [`HostControlRequest`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ControlReply {
    /// Device-to-host IN payload (truncated to `setup.length`).
    Data(Vec<u8>),
    /// OUT or no-data request succeeded.
    Done,
    /// Physical device STALLed or rejected the request.
    Stall,
}

/// An active non-EP0 endpoint parsed from the active configuration and
/// interface alternate settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ActiveEndpoint {
    /// Interface number owning this endpoint.
    pub interface: u8,
    /// Active alternate setting on `interface`.
    pub alternate: u8,
    /// Full USB endpoint address (bit 7 = direction IN, bits 3:0 = number).
    pub address: u8,
    /// Endpoint transfer type.
    pub transfer_type: TransferType,
    /// Raw `bmAttributes` byte from the endpoint descriptor.
    pub attributes: u8,
    /// Base maximum packet size (`wMaxPacketSize & 0x7ff`), in bytes.
    pub max_packet_size: u16,
    /// Transactions per microframe (`((wMaxPacketSize >> 11) & 3) + 1` for
    /// high-speed high-bandwidth endpoints, or `1`).
    pub mult: u8,
    /// SuperSpeed `bMaxBurst + 1` from an Endpoint Companion descriptor, or `1`.
    pub burst: u8,
    /// Total bytes per service interval (`wBytesPerInterval` when a companion
    /// descriptor is present, else `max_packet_size * mult`).
    pub bytes_per_interval: u16,
    /// `bInterval` byte from the endpoint descriptor.
    pub interval: u8,
}

impl ActiveEndpoint {
    /// Endpoint number (`address & 0x0f`).
    pub const fn number(&self) -> u8 {
        self.address & 0x0f
    }

    /// Whether this is an IN (device-to-host) endpoint.
    pub const fn is_in(&self) -> bool {
        self.address & 0x80 != 0
    }
}

/// Diagnostic counters for a [`Forwarded`] device.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Counters {
    /// Control requests queued for the host.
    pub control_requests: u64,
    /// IN packets accepted from the host.
    pub in_packets: u64,
    /// IN packets dropped (inactive endpoint or full queue).
    pub in_dropped: u64,
    /// OUT packets accepted from the guest.
    pub out_packets: u64,
    /// OUT packets dropped (isochronous queue overflow).
    pub out_dropped: u64,
}

/// Parsed endpoints of one `(interface, alternate)` descriptor.
#[derive(Debug, Clone)]
struct InterfaceAlt {
    interface: u8,
    alternate: u8,
    endpoints: Vec<ActiveEndpoint>,
}

/// State of one active IN endpoint.
#[derive(Debug, Clone)]
struct InEndpoint {
    info: ActiveEndpoint,
    halted: bool,
    queue: VecDeque<Vec<u8>>,
    offset: usize,
    zero_length_due: bool,
}

impl InEndpoint {
    fn new(info: ActiveEndpoint) -> Self {
        Self {
            info,
            halted: false,
            queue: VecDeque::new(),
            offset: 0,
            zero_length_due: false,
        }
    }

    fn read(&mut self, data: &mut [u8]) -> Reply {
        let Some(packet) = self.queue.front() else {
            return Reply::Nak;
        };
        if self.zero_length_due {
            self.zero_length_due = false;
            self.queue.pop_front();
            self.offset = 0;
            return Reply::Ack(0);
        }
        if packet.is_empty() {
            self.queue.pop_front();
            self.offset = 0;
            return Reply::Ack(0);
        }
        let max_packet = usize::from(self.info.max_packet_size);
        let chunk_limit = data.len().min(max_packet);
        if chunk_limit == 0 {
            return Reply::Ack(0);
        }
        let remaining = packet.len() - self.offset;
        let n = remaining.min(chunk_limit);
        data[..n].copy_from_slice(&packet[self.offset..self.offset + n]);
        self.offset += n;
        if self.offset == packet.len() {
            let service_max = usize::from(self.info.bytes_per_interval).max(max_packet);
            let need_zlp = self.info.transfer_type == TransferType::Isochronous
                && self.info.mult > 1
                && n == chunk_limit
                && packet.len() < service_max;
            if need_zlp {
                self.zero_length_due = true;
            } else {
                self.queue.pop_front();
                self.offset = 0;
            }
        }
        Reply::Ack(n)
    }
}

/// State of one active OUT endpoint.
#[derive(Debug, Clone)]
struct OutEndpoint {
    info: ActiveEndpoint,
    halted: bool,
}

/// EP0 control transfer state machine supporting asynchronous host completion.
#[derive(Debug, Clone)]
enum ControlStage {
    Idle,
    /// Serving local or host-completed IN data stage chunks.
    DataIn {
        data: Vec<u8>,
        sent: usize,
        length: usize,
        done: bool,
    },
    /// Collecting guest OUT data stage chunks before dispatching to the host.
    DataOut {
        setup: Setup,
        raw_setup: [u8; 8],
        data: Vec<u8>,
    },
    /// Waiting for the host to execute a queued [`HostControlRequest`] and
    /// call [`Forwarded::complete_control`].
    WaitingHost {
        setup: Setup,
        target: ControlTarget,
    },
    /// Status stage ready to ACK; `Some(addr)` applies `SET_ADDRESS` on ACK.
    Status(Option<u8>),
    /// Pipe stalled until the next SETUP packet.
    Stalled,
}

/// A forwarded USB function on a guest hub port.
#[derive(Debug, Clone)]
pub struct Forwarded {
    descriptors: ForwardedDescriptors,
    bos_descriptor: Option<Vec<u8>>,
    parsed_alts: Vec<InterfaceAlt>,
    address: u8,
    configuration: u8,
    /// Currently active `(interface -> alternate)` map when configured.
    active_interfaces: BTreeMap<u8, u8>,
    in_endpoints: BTreeMap<u8, InEndpoint>,
    out_endpoints: BTreeMap<u8, OutEndpoint>,
    out_queue: VecDeque<(u8, Vec<u8>)>,
    control_stage: ControlStage,
    /// Request queued for [`Self::take_control`].
    pending_control: Option<HostControlRequest>,
    /// Whether the host took the current request and has not yet called
    /// [`Self::complete_control`].
    host_inflight: bool,
    /// Number of previously taken requests superseded by a new SETUP or reset,
    /// whose late completions must be discarded.
    stale_completions: usize,
    counters: Counters,
}

fn parse_configuration(bytes: &[u8], speed: Speed) -> Vec<InterfaceAlt> {
    let mut alts: Vec<InterfaceAlt> = Vec::new();
    if bytes.len() < 9 || bytes[1] != CONFIGURATION {
        return alts;
    }
    let advertised = usize::from(u16::from_le_bytes([bytes[2], bytes[3]]));
    let limit = if advertised >= 9 {
        bytes.len().min(advertised)
    } else {
        bytes.len()
    };
    let mut at = usize::from(bytes[0]).max(9);
    let mut preceding_endpoint = false;
    while at + 2 <= limit {
        let len = usize::from(bytes[at]);
        if len < 2 || at + len > limit {
            break;
        }
        let desc = &bytes[at..at + len];
        match desc[1] {
            INTERFACE if len >= 9 => {
                alts.push(InterfaceAlt {
                    interface: desc[2],
                    alternate: desc[3],
                    endpoints: Vec::new(),
                });
                preceding_endpoint = false;
            }
            ENDPOINT if len >= 7 => {
                if let Some(current) = alts.last_mut() {
                    let address = desc[2];
                    let attributes = desc[3];
                    let raw_max_packet = u16::from_le_bytes([desc[4], desc[5]]);
                    let interval = desc[6];
                    let transfer_type = TransferType::from_attributes(attributes);
                    let max_packet_size = raw_max_packet & 0x07ff;
                    let mult = match transfer_type {
                        TransferType::Isochronous | TransferType::Interrupt
                            if speed == Speed::High =>
                        {
                            ((raw_max_packet >> 11) & 0x03) as u8 + 1
                        }
                        _ => 1,
                    };
                    let bytes_per_interval = max_packet_size.saturating_mul(u16::from(mult));
                    current.endpoints.push(ActiveEndpoint {
                        interface: current.interface,
                        alternate: current.alternate,
                        address,
                        transfer_type,
                        attributes,
                        max_packet_size,
                        mult,
                        burst: 1,
                        bytes_per_interval,
                        interval,
                    });
                    preceding_endpoint = true;
                } else {
                    preceding_endpoint = false;
                }
            }
            SS_ENDPOINT_COMPANION if len == 6 && preceding_endpoint => {
                if let Some(ep) = alts.last_mut().and_then(|a| a.endpoints.last_mut()) {
                    ep.burst = desc[2].saturating_add(1);
                    if ep.transfer_type == TransferType::Isochronous {
                        ep.mult = (desc[3] & 0x03) + 1;
                        ep.bytes_per_interval = u16::from_le_bytes([desc[4], desc[5]]);
                    } else if ep.transfer_type == TransferType::Interrupt {
                        ep.bytes_per_interval = u16::from_le_bytes([desc[4], desc[5]]);
                    }
                }
                preceding_endpoint = false;
            }
            _ => {
                preceding_endpoint = false;
            }
        }
        at += len;
    }
    alts
}

impl Forwarded {
    /// Creates a forwarded USB device from its physical descriptors.
    pub fn new(descriptors: ForwardedDescriptors) -> Self {
        let parsed_alts =
            parse_configuration(&descriptors.configuration_descriptor, descriptors.speed);
        let address = descriptors.address;
        Self {
            descriptors,
            bos_descriptor: None,
            parsed_alts,
            address,
            configuration: 0,
            active_interfaces: BTreeMap::new(),
            in_endpoints: BTreeMap::new(),
            out_endpoints: BTreeMap::new(),
            out_queue: VecDeque::new(),
            control_stage: ControlStage::Idle,
            pending_control: None,
            host_inflight: false,
            stale_completions: 0,
            counters: Counters::default(),
        }
    }

    /// Attaches a cached BOS descriptor to answer `GET_DESCRIPTOR(BOS)` locally.
    pub fn with_bos_descriptor(mut self, bos: Vec<u8>) -> Self {
        self.bos_descriptor = Some(bos);
        self
    }

    /// Updates or installs a cached BOS descriptor.
    pub fn set_bos_descriptor(&mut self, bos: Vec<u8>) {
        self.bos_descriptor = Some(bos);
    }

    /// The device's signaling speed.
    pub fn speed(&self) -> Speed {
        self.descriptors.speed
    }

    /// The physical descriptors held by this device.
    pub fn descriptors(&self) -> &ForwardedDescriptors {
        &self.descriptors
    }

    /// The currently selected USB device address.
    pub fn address(&self) -> u8 {
        self.address
    }

    /// The currently selected configuration value (`0` when unconfigured).
    pub fn configuration(&self) -> u8 {
        self.configuration
    }

    /// The active alternate setting for `interface`, if configured.
    pub fn active_interface(&self, interface: u8) -> Option<u8> {
        self.active_interfaces.get(&interface).copied()
    }

    /// All currently active non-EP0 endpoints.
    pub fn active_endpoints(&self) -> Vec<ActiveEndpoint> {
        self.in_endpoints
            .values()
            .map(|ep| ep.info)
            .chain(self.out_endpoints.values().map(|ep| ep.info))
            .collect()
    }

    /// Diagnostic counters.
    pub fn counters(&self) -> Counters {
        self.counters
    }

    /// Whether a guest control request is queued for [`Self::take_control`].
    pub fn has_pending_control(&self) -> bool {
        self.pending_control.is_some()
    }

    /// Takes the next guest-initiated control request destined for the host
    /// physical device.
    pub fn take_control(&mut self) -> Option<HostControlRequest> {
        let req = self.pending_control.take()?;
        self.host_inflight = true;
        Some(req)
    }

    /// Completes the control request previously obtained via [`Self::take_control`].
    pub fn complete_control(&mut self, reply: ControlReply) {
        if self.stale_completions > 0 {
            self.stale_completions -= 1;
            return;
        }
        if !self.host_inflight {
            return;
        }
        self.host_inflight = false;
        let ControlStage::WaitingHost { setup, target } = self.control_stage else {
            return;
        };
        match reply {
            ControlReply::Stall => {
                self.control_stage = ControlStage::Stalled;
            }
            ControlReply::Done => {
                if setup.device_to_host() && setup.length != 0 {
                    self.control_stage = ControlStage::DataIn {
                        data: Vec::new(),
                        sent: 0,
                        length: usize::from(setup.length),
                        done: false,
                    };
                } else {
                    self.apply_host_effect(target);
                    self.control_stage = ControlStage::Status(None);
                }
            }
            ControlReply::Data(mut data) => {
                if setup.device_to_host() && setup.length != 0 {
                    data.truncate(usize::from(setup.length));
                    self.control_stage = ControlStage::DataIn {
                        data,
                        sent: 0,
                        length: usize::from(setup.length),
                        done: false,
                    };
                } else {
                    self.apply_host_effect(target);
                    self.control_stage = ControlStage::Status(None);
                }
            }
        }
    }

    /// Enqueues one host-to-guest payload for active IN `endpoint`.
    /// Dropped and counted if the endpoint is inactive or its queue is full.
    pub fn deliver_in(&mut self, endpoint: u8, data: Vec<u8>) {
        let Some(ep) = self.in_endpoints.get_mut(&endpoint) else {
            self.counters.in_dropped += 1;
            return;
        };
        if ep.queue.len() >= MAX_IN_QUEUE {
            self.counters.in_dropped += 1;
            return;
        }
        self.counters.in_packets += 1;
        ep.queue.push_back(data);
    }

    /// Number of queued host-to-guest payloads waiting on IN `endpoint`.
    pub fn in_queue_len(&self, endpoint: u8) -> usize {
        self.in_endpoints
            .get(&endpoint)
            .map_or(0, |ep| ep.queue.len())
    }

    /// Takes the next guest-to-host `(endpoint, payload)` packet from OUT endpoints.
    pub fn take_out(&mut self) -> Option<(u8, Vec<u8>)> {
        self.out_queue.pop_front()
    }

    /// Reports the currently active non-zero-alternate streaming IN endpoint
    /// (preferring Isochronous, falling back to Bulk), so a host camera driver
    /// knows immediately when the guest starts or stops video streaming.
    pub fn active_streaming_in(&self) -> Option<ActiveEndpoint> {
        if self.configuration == 0 {
            return None;
        }
        let mut bulk_fallback = None;
        for ep in self.in_endpoints.values() {
            if ep.info.alternate == 0 {
                continue;
            }
            match ep.info.transfer_type {
                TransferType::Isochronous => return Some(ep.info),
                TransferType::Bulk if bulk_fallback.is_none() => bulk_fallback = Some(ep.info),
                _ => {}
            }
        }
        bulk_fallback
    }

    fn bcd_usb(&self) -> u16 {
        let d = &self.descriptors.device_descriptor;
        if d.len() >= 4 {
            u16::from_le_bytes([d[2], d[3]])
        } else {
            0x0200
        }
    }

    fn ep0_max_packet(&self) -> usize {
        let raw = self
            .descriptors
            .device_descriptor
            .get(7)
            .copied()
            .unwrap_or(control::EP0_PACKET as u8);
        if self.bcd_usb() >= 0x0300 && raw == 9 {
            512
        } else if matches!(raw, 8 | 16 | 32 | 64) {
            usize::from(raw)
        } else {
            control::EP0_PACKET
        }
    }

    fn config_value(&self) -> Option<u8> {
        self.descriptors
            .configuration_descriptor
            .get(5)
            .copied()
            .filter(|&v| v != 0)
    }

    fn self_powered(&self) -> bool {
        self.descriptors
            .configuration_descriptor
            .get(7)
            .is_some_and(|&attrs| attrs & 0x40 != 0)
    }

    fn num_configurations(&self) -> u8 {
        self.descriptors
            .device_descriptor
            .get(17)
            .copied()
            .unwrap_or(1)
    }

    fn apply_host_effect(&mut self, target: ControlTarget) {
        match target {
            ControlTarget::SetConfiguration { configuration } => {
                self.apply_configuration(configuration);
            }
            ControlTarget::SetInterface {
                interface,
                alternate,
            } => {
                self.apply_interface(interface, alternate);
            }
            ControlTarget::ClearHalt { endpoint } => {
                if let Some(ep) = self.in_endpoints.get_mut(&endpoint) {
                    ep.halted = false;
                } else if let Some(ep) = self.out_endpoints.get_mut(&endpoint) {
                    ep.halted = false;
                }
            }
            ControlTarget::Raw => {}
        }
    }

    fn apply_configuration(&mut self, value: u8) {
        self.configuration = value;
        self.active_interfaces.clear();
        self.in_endpoints.clear();
        self.out_endpoints.clear();
        self.out_queue.clear();
        if value == 0 {
            return;
        }
        let mut endpoints = Vec::new();
        for alt in &self.parsed_alts {
            if alt.alternate == 0 {
                self.active_interfaces.insert(alt.interface, 0);
                endpoints.extend_from_slice(&alt.endpoints);
            }
        }
        for ep in endpoints {
            self.install_endpoint(ep);
        }
    }

    fn apply_interface(&mut self, interface: u8, alternate: u8) {
        self.active_interfaces.insert(interface, alternate);
        self.in_endpoints
            .retain(|_, ep| ep.info.interface != interface);
        let removed_out: Vec<u8> = self
            .out_endpoints
            .iter()
            .filter_map(|(&addr, ep)| (ep.info.interface == interface).then_some(addr))
            .collect();
        self.out_endpoints
            .retain(|_, ep| ep.info.interface != interface);
        if !removed_out.is_empty() {
            self.out_queue
                .retain(|(addr, _)| !removed_out.contains(addr));
        }
        let endpoints: Vec<ActiveEndpoint> = self
            .parsed_alts
            .iter()
            .find(|a| a.interface == interface && a.alternate == alternate)
            .map(|a| a.endpoints.clone())
            .unwrap_or_default();
        for ep in endpoints {
            self.install_endpoint(ep);
        }
    }

    fn install_endpoint(&mut self, ep: ActiveEndpoint) {
        if ep.is_in() {
            self.in_endpoints.insert(ep.address, InEndpoint::new(ep));
        } else {
            self.out_endpoints.insert(
                ep.address,
                OutEndpoint {
                    info: ep,
                    halted: false,
                },
            );
        }
    }

    fn supersede_inflight(&mut self) {
        self.pending_control = None;
        if self.host_inflight {
            self.host_inflight = false;
            self.stale_completions += 1;
        }
    }

    fn queue_host(&mut self, setup: Setup, raw_setup: [u8; 8], target: ControlTarget, data: Vec<u8>) {
        self.counters.control_requests += 1;
        self.pending_control = Some(HostControlRequest {
            setup,
            raw_setup,
            target,
            data,
        });
        self.control_stage = ControlStage::WaitingHost { setup, target };
    }

    fn local_data(&mut self, setup: Setup, mut bytes: Vec<u8>) {
        if setup.length == 0 {
            self.control_stage = ControlStage::Status(None);
            return;
        }
        bytes.truncate(usize::from(setup.length));
        self.control_stage = ControlStage::DataIn {
            done: false,
            data: bytes,
            sent: 0,
            length: usize::from(setup.length),
        };
    }

    fn handle_setup(&mut self, raw_setup: [u8; 8]) {
        self.supersede_inflight();
        let setup = Setup::parse(raw_setup);
        if !setup.device_to_host() && setup.length != 0 {
            let kind = setup.kind();
            let recipient = setup.recipient();
            if !matches!(kind, CLASS | VENDOR)
                || recipient > RECIPIENT_ENDPOINT
                || usize::from(setup.length) > MAX_CONTROL_DATA
            {
                self.control_stage = ControlStage::Stalled;
                return;
            }
            self.control_stage = ControlStage::DataOut {
                setup,
                raw_setup,
                data: Vec::with_capacity(usize::from(setup.length)),
            };
            return;
        }
        self.dispatch_request(setup, raw_setup, Vec::new());
    }

    fn dispatch_request(&mut self, setup: Setup, raw_setup: [u8; 8], out_data: Vec<u8>) {
        let kind = setup.kind();
        let recipient = setup.recipient();
        let read = setup.device_to_host();

        if matches!(kind, CLASS | VENDOR) {
            if recipient > RECIPIENT_ENDPOINT {
                self.control_stage = ControlStage::Stalled;
                return;
            }
            self.queue_host(setup, raw_setup, ControlTarget::Raw, out_data);
            return;
        }

        if kind != STANDARD {
            self.control_stage = ControlStage::Stalled;
            return;
        }

        match (recipient, setup.request, read) {
            // Standard device requests.
            (RECIPIENT_DEVICE, GET_STATUS, true) if setup.value == 0 && setup.index == 0 => {
                let self_powered = u8::from(self.self_powered());
                self.local_data(setup, vec![self_powered, 0]);
            }
            (RECIPIENT_DEVICE, SET_ADDRESS, false)
                if setup.value <= 127
                    && setup.index == 0
                    && setup.length == 0
                    && self.configuration == 0 =>
            {
                self.control_stage = ControlStage::Status(Some(setup.value as u8));
            }
            (RECIPIENT_DEVICE, GET_DESCRIPTOR, true) => {
                self.handle_get_descriptor(setup, raw_setup);
            }
            (RECIPIENT_DEVICE, GET_CONFIGURATION, true) if setup.value == 0 && setup.index == 0 => {
                let config = self.configuration;
                self.local_data(setup, vec![config]);
            }
            (RECIPIENT_DEVICE, SET_CONFIGURATION, false)
                if setup.value <= 255
                    && setup.index == 0
                    && setup.length == 0
                    && self.address != 0 =>
            {
                let value = setup.value as u8;
                if value != 0 && Some(value) != self.config_value() {
                    self.control_stage = ControlStage::Stalled;
                    return;
                }
                self.queue_host(
                    setup,
                    raw_setup,
                    ControlTarget::SetConfiguration {
                        configuration: value,
                    },
                    Vec::new(),
                );
            }
            // Standard interface requests (require Configured state).
            (RECIPIENT_INTERFACE, GET_STATUS, true)
                if self.configuration != 0
                    && setup.value == 0
                    && setup.index <= 255
                    && self.active_interfaces.contains_key(&(setup.index as u8)) =>
            {
                self.local_data(setup, vec![0, 0]);
            }
            (RECIPIENT_INTERFACE, GET_INTERFACE, true)
                if self.configuration != 0
                    && setup.value == 0
                    && setup.index <= 255
                    && self.active_interfaces.contains_key(&(setup.index as u8)) =>
            {
                let alt = self.active_interfaces[&(setup.index as u8)];
                self.local_data(setup, vec![alt]);
            }
            (RECIPIENT_INTERFACE, SET_INTERFACE, false)
                if self.configuration != 0
                    && setup.index <= 255
                    && setup.value <= 255
                    && setup.length == 0 =>
            {
                let interface = setup.index as u8;
                let alternate = setup.value as u8;
                let exists = self
                    .parsed_alts
                    .iter()
                    .any(|a| a.interface == interface && a.alternate == alternate);
                if !exists {
                    self.control_stage = ControlStage::Stalled;
                    return;
                }
                self.queue_host(
                    setup,
                    raw_setup,
                    ControlTarget::SetInterface {
                        interface,
                        alternate,
                    },
                    Vec::new(),
                );
            }
            // Standard endpoint requests.
            (RECIPIENT_ENDPOINT, GET_STATUS, true) if setup.value == 0 && setup.index <= 255 => {
                let ep = setup.index as u8;
                if ep & 0x7f == 0 {
                    self.local_data(setup, vec![0, 0]);
                } else if self.configuration == 0 {
                    self.control_stage = ControlStage::Stalled;
                } else if let Some(state) = self.in_endpoints.get(&ep) {
                    let halted = u8::from(state.halted);
                    self.local_data(setup, vec![halted, 0]);
                } else if let Some(state) = self.out_endpoints.get(&ep) {
                    let halted = u8::from(state.halted);
                    self.local_data(setup, vec![halted, 0]);
                } else {
                    self.control_stage = ControlStage::Stalled;
                }
            }
            (RECIPIENT_ENDPOINT, CLEAR_FEATURE, false)
                if setup.value == ENDPOINT_HALT && setup.index <= 255 && setup.length == 0 =>
            {
                let ep = setup.index as u8;
                if ep & 0x7f == 0 {
                    self.control_stage = ControlStage::Status(None);
                    return;
                }
                if self.configuration == 0 {
                    self.control_stage = ControlStage::Stalled;
                    return;
                }
                let transfer_type = self
                    .in_endpoints
                    .get(&ep)
                    .map(|e| e.info.transfer_type)
                    .or_else(|| self.out_endpoints.get(&ep).map(|e| e.info.transfer_type));
                match transfer_type {
                    None => self.control_stage = ControlStage::Stalled,
                    // Isochronous endpoints have no halt condition; answer locally.
                    Some(TransferType::Isochronous) => {
                        self.control_stage = ControlStage::Status(None);
                    }
                    Some(_) => {
                        self.queue_host(
                            setup,
                            raw_setup,
                            ControlTarget::ClearHalt { endpoint: ep },
                            Vec::new(),
                        );
                    }
                }
            }
            (RECIPIENT_ENDPOINT, SET_FEATURE, false)
                if setup.value == ENDPOINT_HALT && setup.index <= 255 && setup.length == 0 =>
            {
                let ep = setup.index as u8;
                if ep & 0x7f == 0 || self.configuration == 0 {
                    self.control_stage = ControlStage::Stalled;
                    return;
                }
                if let Some(state) = self.in_endpoints.get_mut(&ep) {
                    if state.info.transfer_type != TransferType::Isochronous {
                        state.halted = true;
                    }
                    self.control_stage = ControlStage::Status(None);
                } else if let Some(state) = self.out_endpoints.get_mut(&ep) {
                    if state.info.transfer_type != TransferType::Isochronous {
                        state.halted = true;
                    }
                    self.control_stage = ControlStage::Status(None);
                } else {
                    self.control_stage = ControlStage::Stalled;
                }
            }
            _ => {
                self.control_stage = ControlStage::Stalled;
            }
        }
    }

    fn handle_get_descriptor(&mut self, setup: Setup, raw_setup: [u8; 8]) {
        let desc_type = (setup.value >> 8) as u8;
        let desc_index = setup.value as u8;
        match (desc_type, desc_index) {
            (DEVICE, 0) => {
                let bytes = self.descriptors.device_descriptor.clone();
                self.local_data(setup, bytes);
            }
            (CONFIGURATION, 0) => {
                let bytes = self.descriptors.configuration_descriptor.clone();
                self.local_data(setup, bytes);
            }
            (CONFIGURATION, _) if self.num_configurations() > 1 => {
                self.queue_host(setup, raw_setup, ControlTarget::Raw, Vec::new());
            }
            (STRING, index) => {
                if let Some((_, bytes)) = self
                    .descriptors
                    .strings
                    .iter()
                    .find(|(candidate, _)| *candidate == index)
                {
                    let bytes = bytes.clone();
                    self.local_data(setup, bytes);
                } else if index == 0 {
                    self.local_data(setup, vec![4, STRING, 0x09, 0x04]);
                } else {
                    self.queue_host(setup, raw_setup, ControlTarget::Raw, Vec::new());
                }
            }
            (BOS, 0) => {
                if let Some(bos) = &self.bos_descriptor {
                    let bytes = bos.clone();
                    self.local_data(setup, bytes);
                } else if self.bcd_usb() >= 0x0201 {
                    self.queue_host(setup, raw_setup, ControlTarget::Raw, Vec::new());
                } else {
                    self.control_stage = ControlStage::Stalled;
                }
            }
            (DEVICE_QUALIFIER | OTHER_SPEED_CONFIGURATION, 0) => {
                self.queue_host(setup, raw_setup, ControlTarget::Raw, Vec::new());
            }
            _ => {
                self.control_stage = ControlStage::Stalled;
            }
        }
    }

    fn control_in(&mut self, buffer: &mut [u8]) -> Reply {
        let ep0_max = self.ep0_max_packet();
        match &mut self.control_stage {
            ControlStage::DataIn {
                data,
                sent,
                length,
                done,
            } if !*done => {
                let packet_max = ep0_max.min(buffer.len());
                if packet_max == 0 {
                    self.control_stage = ControlStage::Stalled;
                    return Reply::Stall;
                }
                let n = (data.len() - *sent).min(packet_max);
                buffer[..n].copy_from_slice(&data[*sent..*sent + n]);
                *sent += n;
                *done = n < packet_max || *sent == *length;
                Reply::Ack(n)
            }
            ControlStage::WaitingHost { .. } => Reply::Nak,
            ControlStage::Status(effect) => {
                if let Some(address) = *effect {
                    self.address = address;
                }
                self.control_stage = ControlStage::Idle;
                Reply::Ack(0)
            }
            _ => {
                self.control_stage = ControlStage::Stalled;
                Reply::Stall
            }
        }
    }

    fn control_out(&mut self, data: &[u8]) -> Reply {
        let ep0_max = self.ep0_max_packet();
        match &mut self.control_stage {
            ControlStage::DataIn { .. } if data.is_empty() => {
                self.control_stage = ControlStage::Idle;
                Reply::Ack(0)
            }
            ControlStage::DataOut {
                setup,
                raw_setup,
                data: so_far,
            } => {
                let expected = usize::from(setup.length);
                if so_far.len().saturating_add(data.len()) > expected {
                    self.control_stage = ControlStage::Stalled;
                    return Reply::Stall;
                }
                so_far.extend_from_slice(data);
                if so_far.len() < expected && data.len() == ep0_max {
                    return Reply::Ack(data.len());
                }
                let (setup, raw_setup, payload) = (*setup, *raw_setup, core::mem::take(so_far));
                if payload.len() != expected {
                    self.control_stage = ControlStage::Stalled;
                } else {
                    self.dispatch_request(setup, raw_setup, payload);
                }
                Reply::Ack(data.len())
            }
            _ => {
                self.control_stage = ControlStage::Stalled;
                Reply::Stall
            }
        }
    }
}

impl BusPeer for Forwarded {
    fn reset(&mut self) -> Result<()> {
        self.supersede_inflight();
        self.address = 0;
        self.configuration = 0;
        self.active_interfaces.clear();
        self.in_endpoints.clear();
        self.out_endpoints.clear();
        self.out_queue.clear();
        self.control_stage = ControlStage::Idle;
        Ok(())
    }

    fn packet(&mut self, endpoint: u8, token: Token, data: &mut [u8]) -> Result<Reply> {
        if endpoint == 0 {
            return Ok(match token {
                Token::Setup => {
                    let bytes = <[u8; 8]>::try_from(&*data)
                        .map_err(|_| refuse!("a SETUP packet is 8 bytes"))?;
                    self.handle_setup(bytes);
                    Reply::Ack(8)
                }
                Token::In => self.control_in(data),
                Token::Out => self.control_out(data),
            });
        }
        if token == Token::Setup {
            return Err(refuse!("SETUP to a non-control endpoint"));
        }
        if self.configuration == 0 {
            return Ok(Reply::Stall);
        }
        match token {
            Token::In => {
                let Some(ep) = self.in_endpoints.get_mut(&endpoint) else {
                    return Ok(Reply::Stall);
                };
                if ep.halted {
                    return Ok(Reply::Stall);
                }
                Ok(ep.read(data))
            }
            Token::Out => {
                let Some(ep) = self.out_endpoints.get(&endpoint) else {
                    return Ok(Reply::Stall);
                };
                if ep.halted {
                    return Ok(Reply::Stall);
                }
                let isoch = ep.info.transfer_type == TransferType::Isochronous;
                if self.out_queue.len() >= MAX_OUT_QUEUE {
                    if isoch {
                        self.out_queue.pop_front();
                        self.counters.out_dropped += 1;
                    } else {
                        return Ok(Reply::Nak);
                    }
                }
                self.counters.out_packets += 1;
                self.out_queue.push_back((endpoint, data.to_vec()));
                Ok(Reply::Ack(data.len()))
            }
            Token::Setup => unreachable!(),
        }
    }
}

impl Function for Forwarded {
    fn set_time(&mut self, _now: u64) {}

    fn ready_at(&self, endpoint: u8) -> Option<u64> {
        if self.configuration == 0 {
            return None;
        }
        let ep = self.in_endpoints.get(&endpoint)?;
        (ep.halted || !ep.queue.is_empty()).then_some(0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::usb::control::tests::{setup, transfer};

    /// Minimal UVC 1.1 high-speed webcam configuration matching HP Wide Vision
    /// HD Camera (`30C9:0069`) topology:
    /// - Interface 0 alt 0: VideoControl + Interrupt IN EP `0x83` (16B)
    /// - Interface 1 alt 0: VideoStreaming idle (0 endpoints)
    /// - Interface 1 alt 1: VideoStreaming Isoch IN EP `0x81` (128B, mult=1)
    /// - Interface 1 alt 6: VideoStreaming Isoch IN EP `0x81` (3x 1024B, mult=3)
    /// - Interface 2 alt 0: Bulk IN `0x82` (512B) + Bulk OUT `0x02` (512B)
    fn uvc_descriptors() -> ForwardedDescriptors {
        let device_descriptor = vec![
            18, DEVICE, 0x01, 0x02, // bcdUSB 2.01 (BOS-capable)
            0xef, 0x02, 0x01, // Miscellaneous / IAD
            64,   // bMaxPacketSize0
            0xc9, 0x30, // idVendor 0x30C9
            0x69, 0x00, // idProduct 0x0069
            0x00, 0x01, // bcdDevice 1.00
            1, 2, 3, // iManufacturer, iProduct, iSerialNumber
            1, // bNumConfigurations
        ];
        let configuration_descriptor = control::configuration(
            1,
            500,
            &[
                // IAD for VideoControl (0) + VideoStreaming (1).
                &[8, 0x0b, 0, 2, 0x0e, 0x03, 0x00, 0],
                // Interface 0 alt 0: VideoControl + Interrupt IN 0x83.
                &[9, INTERFACE, 0, 0, 1, 0x0e, 0x01, 0x00, 0],
                &[7, ENDPOINT, 0x83, 0x03, 16, 0, 6],
                // Interface 1 alt 0: VideoStreaming idle.
                &[9, INTERFACE, 1, 0, 0, 0x0e, 0x02, 0x00, 0],
                // Interface 1 alt 1: Isoch IN 0x81, 128B, mult=1.
                &[9, INTERFACE, 1, 1, 1, 0x0e, 0x02, 0x00, 0],
                &[7, ENDPOINT, 0x81, 0x05, 128, 0, 1],
                // Interface 1 alt 6: Isoch IN 0x81, 3x 1024B (0x1400), mult=3.
                &[9, INTERFACE, 1, 6, 1, 0x0e, 0x02, 0x00, 0],
                &[7, ENDPOINT, 0x81, 0x05, 0x00, 0x14, 1],
                // Interface 2 alt 0: Bulk IN 0x82 + Bulk OUT 0x02 (512B).
                &[9, INTERFACE, 2, 0, 2, 0xff, 0x00, 0x00, 0],
                &[7, ENDPOINT, 0x82, 0x02, 0x00, 0x02, 0],
                &[7, ENDPOINT, 0x02, 0x02, 0x00, 0x02, 0],
            ],
        );
        ForwardedDescriptors {
            speed: Speed::High,
            device_descriptor,
            configuration_descriptor,
            strings: vec![
                (1, encode_string_descriptor("HP Inc.")),
                (2, encode_string_descriptor("HP Wide Vision HD Camera")),
                (3, encode_string_descriptor("0001")),
            ],
            address: 0,
        }
    }

    /// Drives an async host-backed control transfer on `dev`: SETUP + optional
    /// OUT data, verifies EP0 NAKs until `host` runs, completes with `reply`,
    /// then drains IN/STATUS.
    fn async_control(
        dev: &mut Forwarded,
        mut setup_bytes: [u8; 8],
        out: &[u8],
        reply: ControlReply,
    ) -> (HostControlRequest, core::result::Result<Vec<u8>, ()>) {
        assert_eq!(
            dev.packet(0, Token::Setup, &mut setup_bytes),
            Ok(Reply::Ack(8))
        );
        let read = setup_bytes[0] & 0x80 != 0;
        let length = usize::from(u16::from_le_bytes([setup_bytes[6], setup_bytes[7]]));
        if !read {
            for chunk in out.chunks(control::EP0_PACKET) {
                assert_eq!(
                    dev.packet(0, Token::Out, &mut chunk.to_vec()),
                    Ok(Reply::Ack(chunk.len()))
                );
            }
        }
        // Before host completes, EP0 must NAK.
        let mut probe = [0u8; control::EP0_PACKET];
        assert_eq!(dev.packet(0, Token::In, &mut probe), Ok(Reply::Nak));
        let req = dev.take_control().expect("host control request queued");
        dev.complete_control(reply);
        if read && length != 0 {
            let mut data = Vec::new();
            while data.len() < length {
                let mut pkt = [0u8; control::EP0_PACKET];
                match dev.packet(0, Token::In, &mut pkt).unwrap() {
                    Reply::Ack(n) => {
                        data.extend_from_slice(&pkt[..n]);
                        if n < control::EP0_PACKET {
                            break;
                        }
                    }
                    Reply::Stall => return (req, Err(())),
                    Reply::Nak => panic!("unexpected NAK after completion"),
                }
            }
            match dev.packet(0, Token::Out, &mut []).unwrap() {
                Reply::Ack(0) => (req, Ok(data)),
                _ => (req, Err(())),
            }
        } else {
            match dev.packet(0, Token::In, &mut []).unwrap() {
                Reply::Ack(0) => (req, Ok(Vec::new())),
                _ => (req, Err(())),
            }
        }
    }

    #[test]
    fn local_descriptors_address_and_bos_work() {
        let bos = vec![5, BOS, 12, 0, 1, 7, 0x10, 0x02, 0x02, 0, 0, 0];
        let mut dev = Forwarded::new(uvc_descriptors()).with_bos_descriptor(bos.clone());

        let device = transfer(&mut dev, setup(0x80, GET_DESCRIPTOR, 0x0100, 0, 18), &[]).unwrap();
        assert_eq!(&device[8..12], &[0xc9, 0x30, 0x69, 0x00]);
        assert_eq!(
            transfer(&mut dev, setup(0x80, GET_DESCRIPTOR, 0x0100, 0, 8), &[])
                .unwrap()
                .len(),
            8
        );

        let config = transfer(&mut dev, setup(0x80, GET_DESCRIPTOR, 0x0200, 0, 512), &[]).unwrap();
        assert_eq!(config, dev.descriptors().configuration_descriptor);

        let lang = transfer(&mut dev, setup(0x80, GET_DESCRIPTOR, 0x0300, 0, 255), &[]).unwrap();
        assert_eq!(lang, [4, STRING, 0x09, 0x04]);

        let product =
            transfer(&mut dev, setup(0x80, GET_DESCRIPTOR, 0x0302, 0x0409, 255), &[]).unwrap();
        assert_eq!(product, encode_string_descriptor("HP Wide Vision HD Camera"));

        let got_bos = transfer(&mut dev, setup(0x80, GET_DESCRIPTOR, 0x0f00, 0, 64), &[]).unwrap();
        assert_eq!(got_bos, bos);

        // SET_ADDRESS is handled locally.
        transfer(&mut dev, setup(0x00, SET_ADDRESS, 7, 0, 0), &[]).unwrap();
        assert_eq!(dev.address(), 7);
        assert!(!dev.has_pending_control());
    }

    #[test]
    fn host_bound_configuration_uvc_probe_commit_and_streaming_endpoints() {
        let mut dev = Forwarded::new(uvc_descriptors());
        transfer(&mut dev, setup(0x00, SET_ADDRESS, 5, 0, 0), &[]).unwrap();

        // SET_CONFIGURATION(1) queues for host and activates alt-0 endpoints on completion.
        let (req, res) = async_control(
            &mut dev,
            setup(0x00, SET_CONFIGURATION, 1, 0, 0),
            &[],
            ControlReply::Done,
        );
        assert_eq!(
            req.target,
            ControlTarget::SetConfiguration { configuration: 1 }
        );
        assert!(res.is_ok());
        assert_eq!(dev.configuration(), 1);
        assert_eq!(dev.active_streaming_in(), None);
        assert_eq!(
            transfer(&mut dev, setup(0x80, GET_CONFIGURATION, 0, 0, 1), &[]).unwrap(),
            [1]
        );

        // UVC SET_CUR (VS_PROBE_CONTROL = 0x0100, interface 1, 26 bytes).
        let probe_out = vec![0xaa; 26];
        let (req, res) = async_control(
            &mut dev,
            setup(0x21, 0x01, 0x0100, 0x0001, 26),
            &probe_out,
            ControlReply::Done,
        );
        assert_eq!(req.target, ControlTarget::Raw);
        assert_eq!(req.data, probe_out);
        assert!(res.is_ok());

        // UVC GET_CUR (VS_PROBE_CONTROL = 0x0100, interface 1, 26 bytes).
        let probe_in = vec![0x55; 26];
        let (req, res) = async_control(
            &mut dev,
            setup(0xa1, 0x81, 0x0100, 0x0001, 26),
            &[],
            ControlReply::Data(probe_in.clone()),
        );
        assert_eq!(req.target, ControlTarget::Raw);
        assert_eq!(res.unwrap(), probe_in);

        // Selecting Interface 1 Alt 6 exposes high-bandwidth Isoch IN EP 0x81 (3x 1024B).
        let (req, res) = async_control(
            &mut dev,
            setup(0x01, SET_INTERFACE, 6, 1, 0),
            &[],
            ControlReply::Done,
        );
        assert_eq!(
            req.target,
            ControlTarget::SetInterface {
                interface: 1,
                alternate: 6,
            }
        );
        assert!(res.is_ok());
        assert_eq!(
            transfer(&mut dev, setup(0x81, GET_INTERFACE, 0, 1, 1), &[]).unwrap(),
            [6]
        );

        let stream = dev.active_streaming_in().expect("active streaming IN EP");
        assert_eq!(stream.interface, 1);
        assert_eq!(stream.alternate, 6);
        assert_eq!(stream.address, 0x81);
        assert_eq!(stream.number(), 1);
        assert_eq!(stream.transfer_type, TransferType::Isochronous);
        assert_eq!(stream.max_packet_size, 1024);
        assert_eq!(stream.mult, 3);
        assert_eq!(stream.bytes_per_interval, 3072);

        // Empty isochronous IN returns Nak (xHCI converts Nak to ZLP).
        let mut buf = [0u8; 1024];
        assert_eq!(dev.packet(0x81, Token::In, &mut buf), Ok(Reply::Nak));

        // High-bandwidth 2500-byte UVC microframe chunks cleanly into 1024 + 1024 + 452.
        let mut frame = vec![0u8; 2500];
        for (i, byte) in frame.iter_mut().enumerate() {
            *byte = (i & 0xff) as u8;
        }
        dev.deliver_in(0x81, frame.clone());
        assert_eq!(dev.in_queue_len(0x81), 1);
        assert_eq!(dev.packet(0x81, Token::In, &mut buf), Ok(Reply::Ack(1024)));
        assert_eq!(&buf[..], &frame[..1024]);
        assert_eq!(dev.packet(0x81, Token::In, &mut buf), Ok(Reply::Ack(1024)));
        assert_eq!(&buf[..], &frame[1024..2048]);
        assert_eq!(dev.packet(0x81, Token::In, &mut buf), Ok(Reply::Ack(452)));
        assert_eq!(&buf[..452], &frame[2048..2500]);
        assert_eq!(dev.in_queue_len(0x81), 0);

        // Exact-multiple 2048B (< 3072B service interval) ends with a ZLP so
        // the next microframe's UVC header never merges into this TD.
        dev.deliver_in(0x81, vec![0x33; 2048]);
        dev.deliver_in(0x81, vec![0x77; 12]);
        assert_eq!(dev.packet(0x81, Token::In, &mut buf), Ok(Reply::Ack(1024)));
        assert_eq!(dev.packet(0x81, Token::In, &mut buf), Ok(Reply::Ack(1024)));
        assert_eq!(dev.packet(0x81, Token::In, &mut buf), Ok(Reply::Ack(0)));
        assert_eq!(dev.packet(0x81, Token::In, &mut buf), Ok(Reply::Ack(12)));
        assert_eq!(&buf[..12], &[0x77; 12]);

        // Switching back to Alt 0 stops streaming and preserves Interface 0 EP 0x83.
        dev.deliver_in(0x83, vec![1, 2, 3, 4]);
        let (_, res) = async_control(
            &mut dev,
            setup(0x01, SET_INTERFACE, 0, 1, 0),
            &[],
            ControlReply::Done,
        );
        assert!(res.is_ok());
        assert_eq!(dev.active_streaming_in(), None);
        assert_eq!(dev.packet(0x81, Token::In, &mut buf), Ok(Reply::Stall));
        assert_eq!(dev.ready_at(0x83), Some(0));
        assert_eq!(
            dev.packet(0x83, Token::In, &mut buf[..16]),
            Ok(Reply::Ack(4))
        );
        assert_eq!(dev.ready_at(0x83), None);
    }

    #[test]
    fn bulk_out_in_and_clear_halt_and_stall_handling() {
        let mut dev = Forwarded::new(uvc_descriptors());
        transfer(&mut dev, setup(0x00, SET_ADDRESS, 2, 0, 0), &[]).unwrap();
        let (_, res) = async_control(
            &mut dev,
            setup(0x00, SET_CONFIGURATION, 1, 0, 0),
            &[],
            ControlReply::Done,
        );
        assert!(res.is_ok());

        // Bulk OUT queues for host take_out().
        let mut out_pkt = [0xde, 0xad, 0xbe, 0xef];
        assert_eq!(
            dev.packet(0x02, Token::Out, &mut out_pkt),
            Ok(Reply::Ack(4))
        );
        assert_eq!(dev.take_out(), Some((0x02, vec![0xde, 0xad, 0xbe, 0xef])));
        assert_eq!(dev.take_out(), None);

        // SET_FEATURE(ENDPOINT_HALT) halts bulk IN 0x82; CLEAR_FEATURE queues to host.
        transfer(&mut dev, setup(0x02, SET_FEATURE, ENDPOINT_HALT, 0x82, 0), &[]).unwrap();
        assert_eq!(dev.packet(0x82, Token::In, &mut [0; 64]), Ok(Reply::Stall));
        assert_eq!(
            transfer(&mut dev, setup(0x82, GET_STATUS, 0, 0x82, 2), &[]).unwrap(),
            [1, 0]
        );
        let (req, res) = async_control(
            &mut dev,
            setup(0x02, CLEAR_FEATURE, ENDPOINT_HALT, 0x82, 0),
            &[],
            ControlReply::Done,
        );
        assert_eq!(req.target, ControlTarget::ClearHalt { endpoint: 0x82 });
        assert!(res.is_ok());
        assert_eq!(dev.packet(0x82, Token::In, &mut [0; 64]), Ok(Reply::Nak));

        // A host-stalled SET_INTERFACE leaves the previous alternate intact.
        let (_, res) = async_control(
            &mut dev,
            setup(0x01, SET_INTERFACE, 1, 1, 0),
            &[],
            ControlReply::Stall,
        );
        assert!(res.is_err());
        assert_eq!(dev.active_interface(1), Some(0));
        assert_eq!(dev.active_streaming_in(), None);

        // Reset clears address, configuration, and endpoints.
        dev.reset().unwrap();
        assert_eq!(dev.address(), 0);
        assert_eq!(dev.configuration(), 0);
        assert_eq!(dev.active_streaming_in(), None);
    }
}
