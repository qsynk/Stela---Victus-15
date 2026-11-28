// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2024 Realtek Corporation
// Copyright(c) 2026 Stela contributors
//! Realtek RTL8852BE-VT (`PCI 10EC:B520` / `rtw89_8852bte`) 2.4/5 GHz 20 MHz
//! Wi-Fi station (`Radio` + `Keeper` + [`Link`]), software CCMP-128 cipher for
//! data and PMF management frames, PCIe `ACH0`/`CH8`/`RPQ`/`RXQ` runtime
//! hardware backend ([`NativeDevice`]), and live diagnostic counters.
use super::{
    bootstrap::{BroughtUp, BroughtUpParts},
    h2c::{AddrBssidCam, BaCam, H2cSequencer, JoinInfo, RoleUpdMode, SelfRole, WifiRole},
    io::NativeBar,
    mac::{self, NetType},
    pci::PciDma,
    phy::{self, Band as PhyBand, BbGainTable, Channel20, TxPwrByRate},
    power,
    registers::{RTW89_HW_RATE_CCK1, RTW89_HW_RATE_OFDM6},
    rfk::{self, IqkStatus, RfkInitStatus},
    trx::{self, DataRings, RxPacket, TxCompletion, TxMeta, TxQueue, TxStatus},
};
use crate::{
    Clock, Link, LinkError, Mac,
    bus::dma::{mapping::DmaDomain, memory::PageSource},
    wifi::{
        Band, Channel, RadioStatus, RawRate,
        connection::keeper::{self, Advertisement, Keeper, Peer, Radio, Stage},
        frame::Mpdu,
        mediatek::reorder::Reorder,
        network::Network,
        realtek::firmware::{
            ELEMENT_BB_GAIN, ELEMENT_BB_REG, ELEMENT_RADIO_A, ELEMENT_RADIO_B, ELEMENT_RF_NCTL,
            FirmwareElement,
        },
        regulatory::{
            channel::{DISABLED, NO_IR},
            database::Country,
        },
        scan::{self, Outcome, Retirement, Scanner, result::Bss},
        security::{
            self, Cipher, InstallOutcome, Integrity, KeyIdentity, KeyScope, KeySlot, PacketNumber,
            ReplaySeed, SecurityStatus,
            aggregate::{OrderedGroup, Shape},
            management::{self as protection, BipKey, ManagementCipher},
            tx::TransmitSeed,
        },
        station::{
            Action, AssociationContext, Completion, Join, NativeBssObservation, Phase as Peering,
            RegulatoryPolicy, Station, Ticket, ba,
            data::{self, Ingress, Protection, Qos, SequenceOwner, TxClass},
            external,
            fragments::Fragments,
            monitor::{Monitor, Step as MonitorStep},
            multi_link::Affiliation,
            phy::{AccessCategory, Capabilities, McsMaps, Role, Wmm},
            wire::six_ghz::Selection,
        },
    },
};
use alloc::{boxed::Box, collections::VecDeque, format, string::String, sync::Arc, vec::Vec};
use core::{
    fmt,
    sync::atomic::{AtomicBool, AtomicU8, AtomicU32, AtomicU64, Ordering},
};
use stela_crypto::{
    Aes128,
    cipher::{BlockEncrypt, KeyInit, generic_array::GenericArray},
};
use stela_driver_base::entropy::Entropy;
use subtle::ConstantTimeEq;
use zeroize::Zeroizing;

/// `IEEE80211_CHANNEL_TIME` and `IEEE80211_PASSIVE_CHANNEL_TIME`.
const ACTIVE_DWELL_US: u64 = 30_000;
const PASSIVE_DWELL_US: u64 = 111_000;
/// Maximum time the boot network stack waits for dual-band scan + WPA2/WPA3 handshake.
const WIFI_CARRIER_WAIT_US: u64 = 30_000_000;
/// Timer tick interval for polled/interrupt-driven timers.
const TIMER_TICK_US: u64 = 100_000;
/// `IEEE80211_SCAN_RESULT_EXPIRE`.
const BSS_EXPIRY_US: u64 = 30_000_000;
/// Single STA MAC ID and hardware port (`mac_id = 0`, `port = 0`).
pub const MAC_ID: u8 = 0;
pub const PORT: u8 = 0;
/// Receive Block Ack reorder window (`IEEE80211_MIN_AMPDU_BUF`).
const RECEIVE_WINDOW: u16 = 64;
const REORDER_TICKS_PER_SECOND: u32 = 1_000_000;
/// Maximum queued TX data frames waiting for `ACH0` ring room.
const MAX_HELD: usize = 64;
/// Maximum `RXQ` segments drained per poll.
const RX_POLL_BUDGET: usize = 64;
/// Hardware OFDM 24 Mbps rate code (`RTW89_HW_RATE_OFDM24`) used for unicast data.
const RTW89_HW_RATE_OFDM24: u16 = 0x08;
/// `WLAN_CATEGORY_BACK`.
const BLOCK_ACK_CATEGORY: u8 = 3;
/// `ieee80211_add_wmm_info_ie`, without U-APSD.
const WMM_ELEMENT: [u8; 9] = [221, 7, 0, 0x50, 0xf2, 2, 0, 1, 0];
/// 5 GHz 20 MHz channels supported by RTL8852BE-VT (UNII-1 through UNII-4).
const CHANNELS_5GHZ: [u16; 28] = [
    36, 40, 44, 48, 52, 56, 60, 64, 100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140, 144,
    149, 153, 157, 161, 165, 169, 173, 177,
];
const SUPPORTED_2GHZ: [u8; 2] = [1, 14];
const SUPPORTED_5GHZ: [u8; 4] = [36, 28, 149, 9];

/// CCMP-128 constants.
const CCMP_MIC_LEN: usize = 8;
const CCMP_IV_LEN: usize = 8;
const AES_BLOCK_LEN: usize = 16;

/// AX `rtw89_rxinfo` and `rtw89_phy_sts_hdr` constants for `PpduStatus` RSSI decode.
const PPDU_MAC_INFO_SIZE: usize = 8;
const PPDU_MAC_INFO_USR_SIZE: usize = 4;
const PPDU_MAC_RX_CNT_SIZE: usize = 96;
const PPDU_MAX_USR: usize = 4;
const PHY_STS_HDR_LEN: usize = 8;

/// Live atomic diagnostic counters shared between [`NativeDevice`], [`Rtw89Station`],
/// and [`Wifi::diagnostic`].
#[derive(Debug, Default)]
pub struct Diagnostics {
    pub rx_wifi: AtomicU64,
    pub rx_beacons: AtomicU64,
    pub rx_c2h: AtomicU64,
    pub rx_ppdu: AtomicU64,
    pub rx_crc_errors: AtomicU64,
    pub tx_data: AtomicU64,
    pub tx_mgmt: AtomicU64,
    pub tx_full: AtomicU64,
    pub rpq_done: AtomicU64,
    pub rpq_fail: AtomicU64,
    pub ccmp_errors: AtomicU64,
    pub gnt_wl: AtomicBool,
    pub rfk_ok: AtomicBool,
    pub iqk_ok: AtomicBool,
    pub channel: AtomicU8,
    pub fw_version: AtomicU32,
}

impl Diagnostics {
    pub fn format_line(&self) -> String {
        let fw = self.fw_version.load(Ordering::Relaxed).to_le_bytes();
        format!(
            "rtw89 fw={}.{}.{}.{} ch={} rx={} bcn={} c2h={} ppdu={} crc={} tx_d={} tx_m={} full={} rpq={}/{} ccmp_err={} gnt_wl={} rfk={} iqk={}",
            fw[0],
            fw[1],
            fw[2],
            fw[3],
            self.channel.load(Ordering::Relaxed),
            self.rx_wifi.load(Ordering::Relaxed),
            self.rx_beacons.load(Ordering::Relaxed),
            self.rx_c2h.load(Ordering::Relaxed),
            self.rx_ppdu.load(Ordering::Relaxed),
            self.rx_crc_errors.load(Ordering::Relaxed),
            self.tx_data.load(Ordering::Relaxed),
            self.tx_mgmt.load(Ordering::Relaxed),
            self.tx_full.load(Ordering::Relaxed),
            self.rpq_done.load(Ordering::Relaxed),
            self.rpq_fail.load(Ordering::Relaxed),
            self.ccmp_errors.load(Ordering::Relaxed),
            u8::from(self.gnt_wl.load(Ordering::Relaxed)),
            u8::from(self.rfk_ok.load(Ordering::Relaxed)),
            u8::from(self.iqk_ok.load(Ordering::Relaxed)),
        )
    }
}

/// Decode RSSI (dBm) from an AX `RxPacket::PpduStatus` payload matching
/// `rtw89_core_rx_process_mac_ppdu` + `rtw89_core_update_phy_ppdu` +
/// `rtw8852bx_query_ppdu`.
pub fn parse_ppdu_rssi_dbm(data: &[u8], mac_info_valid: bool) -> Option<i8> {
    let phy_offset = if mac_info_valid {
        if data.len() < PPDU_MAC_INFO_SIZE {
            return None;
        }
        let w0 = u32::from_le_bytes(data[0..4].try_into().unwrap());
        let w1 = u32::from_le_bytes(data[4..8].try_into().unwrap());
        let usr_num = (w0 & 0x0f) as usize;
        if usr_num > PPDU_MAX_USR {
            return None;
        }
        let rx_cnt_valid = w0 & (1 << 29) != 0;
        let plcp_size = (((w1 >> 16) & 0xff) as usize) << 3;
        let mut off = PPDU_MAC_INFO_SIZE + usr_num * PPDU_MAC_INFO_USR_SIZE;
        if usr_num & 1 != 0 {
            off += PPDU_MAC_INFO_USR_SIZE;
        }
        if rx_cnt_valid {
            off += PPDU_MAC_RX_CNT_SIZE;
        }
        off.checked_add(plcp_size)?
    } else {
        0
    };

    let hdr = data.get(phy_offset..phy_offset.checked_add(PHY_STS_HDR_LEN)?)?;
    let w0 = u32::from_le_bytes(hdr[0..4].try_into().unwrap());
    let w1 = u32::from_le_bytes(hdr[4..8].try_into().unwrap());
    // `RTW89_PHY_STS_HDR_W0_VALID` (bit 7).
    if w0 & (1 << 7) == 0 {
        return None;
    }
    let rssi_avg = ((w0 >> 24) & 0xff) as u8;
    let rssi_a = (w1 & 0xff) as u8;
    let rssi_b = ((w1 >> 8) & 0xff) as u8;
    let raw = rssi_a.max(rssi_b);
    let best = if raw != 0 { raw } else { rssi_avg };
    if best == 0 {
        return None;
    }
    // `RTW89_RSSI_RAW_TO_DBM(rssi) = ((s8)((rssi) >> 1) - 110)`.
    let dbm = i16::from(best >> 1) - 110;
    Some(dbm.clamp(i16::from(i8::MIN), i16::from(i8::MAX)) as i8)
}

/// Encode one AX `H2C_FUNC_USR_EDCA` parameter word matching Realtek EDCA layout:
/// `(txop_32us << 16) | ((ecw_max & 0xf) << 12) | ((ecw_min & 0xf) << 8) | aifs_us`.
pub fn encode_edca_param(ac: &AccessCategory, band: Band, short_slot: bool) -> u32 {
    let slot_us: u32 = if short_slot { 9 } else { 20 };
    let sifs_us: u32 = if band == Band::Ghz5 { 16 } else { 10 };
    let aifs_us = (u32::from(ac.aifsn) * slot_us + sifs_us).min(0xff);
    (u32::from(ac.txop_32us) << 16)
        | (u32::from(ac.ecw_max & 0x0f) << 12)
        | (u32::from(ac.ecw_min & 0x0f) << 8)
        | aifs_us
}

// --- Full IEEE 802.11i software CCMP-128 for Data (24/26B) & Management (24B) ---

fn aes_encrypt_block(cipher: &Aes128, block: &mut [u8; AES_BLOCK_LEN]) {
    cipher.encrypt_block(GenericArray::from_mut_slice(block));
}

/// Compute header length (`24`, `26`, `30`, or `32`) of an 802.11 Data or
/// Management MPDU.
fn mpdu_header_len(frame: &[u8]) -> Option<usize> {
    if frame.len() < 24 {
        return None;
    }
    let fc0 = frame[0];
    let fc1 = frame[1];
    let frame_type = (fc0 >> 2) & 0x03;
    if frame_type != 0 && frame_type != 2 {
        return None;
    }
    let has_a4 = (fc1 & 0x03) == 0x03;
    let is_qos = frame_type == 2 && (fc0 & 0x80) != 0;
    let len = 24 + if has_a4 { 6 } else { 0 } + if is_qos { 2 } else { 0 };
    if frame.len() >= len { Some(len) } else { None }
}

/// IEEE 802.11-2020 12.5.3.3.3 / Linux `net/mac80211/wpa.c:ccmp_special_blocks`
/// for both Data (non-QoS & QoS) and Management frames.
fn ccmp_special_blocks(header: &[u8], pn: PacketNumber) -> Option<([u8; 13], Vec<u8>)> {
    let hdr_len = mpdu_header_len(header)?;
    if header.len() != hdr_len {
        return None;
    }
    let fc0 = header[0];
    let fc1 = header[1];
    let is_mgmt = ((fc0 >> 2) & 0x03) == 0;
    let has_a4 = (fc1 & 0x03) == 0x03;
    let is_qos = !is_mgmt && (fc0 & 0x80) != 0;
    let qos_off = 24 + if has_a4 { 6 } else { 0 };

    let mut nonce = [0u8; 13];
    nonce[0] = if is_mgmt {
        0x10
    } else if is_qos {
        header[qos_off] & 0x0f
    } else {
        0x00
    };
    nonce[1..7].copy_from_slice(&header[10..16]);
    let [p0, p1, p2, p3, p4, p5, ..] = pn.value().to_le_bytes();
    nonce[7..13].copy_from_slice(&[p5, p4, p3, p2, p1, p0]);

    let aad_len = (hdr_len - 2) as u16;
    let mut aad = Vec::with_capacity(hdr_len);
    aad.extend_from_slice(&aad_len.to_be_bytes());
    aad.push(if is_mgmt { fc0 } else { fc0 & 0x8f });
    aad.push((fc1 & 0xc7) | 0x40);
    aad.extend_from_slice(&header[4..22]);
    aad.push(header[22] & 0x0f);
    aad.push(0);
    if has_a4 {
        aad.extend_from_slice(&header[24..30]);
    }
    if is_qos {
        aad.push(header[qos_off] & 0x0f);
        aad.push(0);
    }
    Some((nonce, aad))
}

fn ccm_encrypt_and_mic(key: &[u8; 16], nonce: &[u8; 13], aad: &[u8], body: &[u8]) -> Vec<u8> {
    let cipher = Aes128::new(GenericArray::from_slice(key));
    let mut mac = [0u8; AES_BLOCK_LEN];
    mac[0] = 0x40 | (((CCMP_MIC_LEN as u8 - 2) / 2) << 3) | 1;
    mac[1..14].copy_from_slice(nonce);
    mac[14..16].copy_from_slice(&(body.len() as u16).to_be_bytes());
    aes_encrypt_block(&cipher, &mut mac);
    for chunk in aad.chunks(AES_BLOCK_LEN).chain(body.chunks(AES_BLOCK_LEN)) {
        for (byte, input) in mac.iter_mut().zip(chunk) {
            *byte ^= *input;
        }
        aes_encrypt_block(&cipher, &mut mac);
    }

    let counter = |number: u16| -> [u8; AES_BLOCK_LEN] {
        let mut block = [0u8; AES_BLOCK_LEN];
        block[0] = 1;
        block[1..14].copy_from_slice(nonce);
        block[14..16].copy_from_slice(&number.to_be_bytes());
        aes_encrypt_block(&cipher, &mut block);
        block
    };

    let mut out = Vec::with_capacity(body.len() + CCMP_MIC_LEN);
    for (idx, chunk) in body.chunks(AES_BLOCK_LEN).enumerate() {
        let stream = counter(idx as u16 + 1);
        out.extend(chunk.iter().zip(stream).map(|(b, k)| b ^ k));
    }
    let tag = counter(0);
    out.extend(
        mac.iter()
            .zip(tag)
            .take(CCMP_MIC_LEN)
            .map(|(b, k)| b ^ k),
    );
    out
}

/// Seal a Data (24/26B header) or Management (24B header) MPDU with CCMP-128.
pub fn ccmp_seal(
    key: &[u8; 16],
    header: &[u8],
    iv: &[u8; CCMP_IV_LEN],
    pn: PacketNumber,
    body: &[u8],
) -> Option<Vec<u8>> {
    let (nonce, aad) = ccmp_special_blocks(header, pn)?;
    let mut out = Vec::with_capacity(header.len() + CCMP_IV_LEN + body.len() + CCMP_MIC_LEN);
    out.extend_from_slice(header);
    out.extend_from_slice(iv);
    out.extend(ccm_encrypt_and_mic(key, &nonce, &aad, body));
    Some(out)
}

/// Decrypt and authenticate a CCMP-128 Data or Management MPDU in constant time,
/// returning `[header | 8B IV | plaintext | 8B zeroed MIC]` for `KeySlot::authorize`.
pub fn ccmp_open(key: &[u8; 16], frame: &[u8], pn: PacketNumber) -> Option<Vec<u8>> {
    let hdr_len = mpdu_header_len(frame)?;
    let header = frame.get(..hdr_len)?;
    let sealed = frame.get(hdr_len + CCMP_IV_LEN..)?;
    let body_len = sealed.len().checked_sub(CCMP_MIC_LEN)?;
    let (nonce, aad) = ccmp_special_blocks(header, pn)?;

    let cipher = Aes128::new(GenericArray::from_slice(key));
    let counter = |number: u16| -> [u8; AES_BLOCK_LEN] {
        let mut block = [0u8; AES_BLOCK_LEN];
        block[0] = 1;
        block[1..14].copy_from_slice(&nonce);
        block[14..16].copy_from_slice(&number.to_be_bytes());
        aes_encrypt_block(&cipher, &mut block);
        block
    };

    let ciphertext = &sealed[..body_len];
    let rx_mic = &sealed[body_len..];
    let mut clear = Vec::with_capacity(body_len);
    for (idx, chunk) in ciphertext.chunks(AES_BLOCK_LEN).enumerate() {
        let stream = counter(idx as u16 + 1);
        clear.extend(chunk.iter().zip(stream).map(|(b, k)| b ^ k));
    }

    let mut mac = [0u8; AES_BLOCK_LEN];
    mac[0] = 0x40 | (((CCMP_MIC_LEN as u8 - 2) / 2) << 3) | 1;
    mac[1..14].copy_from_slice(&nonce);
    mac[14..16].copy_from_slice(&(clear.len() as u16).to_be_bytes());
    aes_encrypt_block(&cipher, &mut mac);
    for chunk in aad.chunks(AES_BLOCK_LEN).chain(clear.chunks(AES_BLOCK_LEN)) {
        for (byte, input) in mac.iter_mut().zip(chunk) {
            *byte ^= *input;
        }
        aes_encrypt_block(&cipher, &mut mac);
    }
    let tag = counter(0);
    let expected_mic: [u8; CCMP_MIC_LEN] = core::array::from_fn(|i| mac[i] ^ tag[i]);
    if !bool::from(expected_mic.ct_eq(rx_mic)) {
        return None;
    }

    let mut out = frame.to_vec();
    let payload_start = hdr_len + CCMP_IV_LEN;
    out[payload_start..payload_start + body_len].copy_from_slice(&clear);
    out[payload_start + body_len..].fill(0);
    Some(out)
}

// --- Hardware device trait & RTL8852BE-VT native backend ---

/// One received 802.11 MPDU delivered by [`Device::poll`].
#[derive(Clone, Debug)]
pub struct Received {
    pub bytes: Vec<u8>,
    pub signal_dbm: Option<i8>,
    pub data_rate: u16,
}

/// Hardware event delivered by [`Device::poll`].
#[derive(Clone, Debug)]
pub enum Incoming {
    Frame(Received),
    TxComplete(TxCompletion),
}

/// Hardware VIF/STA configuration applied via MAC Port 0 and H2C commands.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct VifConfig {
    pub bssid: Mac,
    pub aid: u16,
    pub linked: bool,
    pub lowest_rate: u16,
    pub beacon_interval: u16,
    pub dtim_period: u8,
}

/// Hardware operations required by [`Rtw89Station`].
pub trait Device {
    /// Tune MAC + BB + RF + open-loop regulatory-capped TX power to a 20 MHz
    /// 2.4 GHz or 5 GHz channel (and run IQK outside scans).
    fn tune(&mut self, channel: Channel, scanning: bool, eirp_mbm: i32) -> Result<(), String>;
    /// Submit one MPDU on `ACH0` (data) or `CH8` (management). Returns `Ok(None)`
    /// when the ring has no free slot.
    fn transmit(
        &mut self,
        queue: TxQueue,
        meta: TxMeta,
        mpdu: &[u8],
    ) -> Result<Option<u16>, String>;
    /// Drain `RPQ` TX completions and `RXQ` packets into `sink`.
    fn poll(&mut self, sink: &mut dyn FnMut(Incoming)) -> Result<(), String>;
    /// Program Port 0, RX filter, Addr/BSSID CAM, Join Info, and CMAC table.
    fn configure_vif(&mut self, config: VifConfig) -> Result<(), String>;
    /// Toggle scan vs associated RX filter.
    fn set_rx_filter(&mut self, assoc_only: bool) -> Result<(), String>;
    /// Program all 4 WMM EDCA access categories via `H2C_FUNC_USR_EDCA`.
    fn set_edca(&mut self, edca: &[AccessCategory; 4], band: Band, short_slot: bool)
        -> Result<(), String>;
    /// Program or clear an AX RX Block Ack CAM entry via `H2C_FUNC_MAC_BA_CAM`.
    fn set_ba_cam(&mut self, tid: u8, ssn: u16, valid: bool) -> Result<(), String>;
    /// Shared live diagnostic counters.
    fn diagnostics(&self) -> Arc<Diagnostics>;
    /// Whether an MSI wakes the host core (`false` for polled operation).
    fn signals(&self) -> bool {
        false
    }
}

/// Initialization arguments for [`NativeDevice::new`].
pub(super) struct NativeInit<'a> {
    pub(super) brought_up: BroughtUp,
    pub(super) elements: &'a [FirmwareElement<'a>],
    pub(super) pages: &'static dyn PageSource,
    pub(super) domain: Arc<dyn DmaDomain>,
}

fn find_element<'a>(elements: &'a [FirmwareElement<'a>], id: u32) -> Result<&'a [u8], String> {
    elements
        .iter()
        .find(|e| e.id == id)
        .map(|e| e.payload)
        .ok_or_else(|| format!("missing firmware element {id}"))
}

/// Live PCIe hardware backend for an RTL8852BE-VT (`PCI 10EC:B520`).
pub struct NativeDevice {
    bar: NativeBar,
    pci: PciDma,
    rings: DataRings,
    h2c: H2cSequencer,
    bb_gain: BbGainTable,
    txpwr_byrate: TxPwrByRate,
    address: Mac,
    rfe_type: u8,
    iqk_done_bands: u8,
    last_rssi_dbm: Option<i8>,
    pending_completions: VecDeque<TxCompletion>,
    diagnostics: Arc<Diagnostics>,
}

impl NativeDevice {
    /// Complete AX MAC/PHY/RF/RFK initialization and VIF 0 creation on a
    /// [`BroughtUp`] RTL8852BE-VT.
    pub(super) fn new(init: NativeInit<'_>) -> Result<Self, String> {
        let NativeInit {
            brought_up,
            elements,
            pages,
            domain,
        } = init;
        let Some(BroughtUpParts {
            profile,
            firmware_version,
            efuse,
            mut bar,
            mut pci,
        }) = brought_up.into_parts()
        else {
            return Err(String::from("RTL8852BE-VT already shut down"));
        };

        let effective_rfe = if efuse.rfe_type == 0 || efuse.rfe_type == 0xff {
            1
        } else {
            efuse.rfe_type
        };
        let shared_antenna = !effective_rfe.is_multiple_of(2);
        let cv = profile.cut();

        let bb_reg_payload = find_element(elements, ELEMENT_BB_REG)?;
        let radio_a_payload = find_element(elements, ELEMENT_RADIO_A)?;
        let radio_b_payload = find_element(elements, ELEMENT_RADIO_B)?;
        let rf_nctl_payload = find_element(elements, ELEMENT_RF_NCTL)?;

        let bb_gain = match find_element(elements, ELEMENT_BB_GAIN) {
            Ok(payload) => BbGainTable::from_element(payload, effective_rfe, cv)
                .map_err(|e| format!("BB_GAIN parse: {e:?}"))?,
            Err(_) => BbGainTable::default(),
        };
        let txpwr_byrate = TxPwrByRate::from_elements(elements, effective_rfe)
            .map_err(|e| format!("TXPWR_BYRATE parse: {e:?}"))?;

        let mut rings = DataRings::allocate(pages, domain)
            .map_err(|e| format!("data rings allocate: {e:?}"))?;
        let mut h2c = H2cSequencer::new();
        let diagnostics = Arc::new(Diagnostics::default());
        diagnostics
            .fw_version
            .store(u32::from_le_bytes(firmware_version), Ordering::Relaxed);

        let setup = (|| -> Result<RfkInitStatus, String> {
            rings
                .arm_rx_rings(&mut bar, &mut pci)
                .map_err(|e| format!("arm rx rings: {e:?}"))?;
            mac::mac_init(&mut bar, mac::RX_FLTR_SCAN)
                .map_err(|e| format!("mac_init: {e:?}"))?;
            phy::init_bb_reg(&mut bar, bb_reg_payload, effective_rfe, cv)
                .map_err(|e| format!("init_bb_reg: {e:?}"))?;
            phy::bb_sethw(&mut bar).map_err(|e| format!("bb_sethw: {e:?}"))?;
            phy::bb_reset(&mut bar).map_err(|e| format!("bb_reset: {e:?}"))?;
            phy::init_rf_reg(&mut bar, &mut pci, &mut h2c, 0, radio_a_payload, effective_rfe, cv)
                .map_err(|e| format!("init_rf_reg A: {e:?}"))?;
            phy::init_rf_reg(&mut bar, &mut pci, &mut h2c, 1, radio_b_payload, effective_rfe, cv)
                .map_err(|e| format!("init_rf_reg B: {e:?}"))?;
            mac::btc_init_wl_grant(&mut bar)
                .map_err(|e| format!("btc_init_wl_grant: {e:?}"))?;
            phy::btc_init_rf_trx_mask(&mut bar, shared_antenna)
                .map_err(|e| format!("btc_init_rf_trx_mask: {e:?}"))?;
            diagnostics.gnt_wl.store(true, Ordering::Relaxed);
            phy::init_rf_nctl(&mut bar, rf_nctl_payload, effective_rfe, cv)
                .map_err(|e| format!("init_rf_nctl: {e:?}"))?;
            let rfk_status = rfk::rfk_init(&mut bar, effective_rfe)
                .map_err(|e| format!("rfk_init: {e:?}"))?;
            phy::init_txpwr_unit(&mut bar).map_err(|e| format!("init_txpwr_unit: {e:?}"))?;
            phy::set_txpwr_ctrl(&mut bar).map_err(|e| format!("set_txpwr_ctrl: {e:?}"))?;
            phy::bb_cfg_txrx_path(&mut bar, PhyBand::Band2G)
                .map_err(|e| format!("bb_cfg_txrx_path: {e:?}"))?;
            mac::cfg_ppdu_status(&mut bar, true).map_err(|e| format!("cfg_ppdu_status: {e:?}"))?;
            mac::set_rx_filter(&mut bar, mac::RX_FLTR_SCAN)
                .map_err(|e| format!("set_rx_filter: {e:?}"))?;

            // VIF 0 / MACID 0 initialization (`rtw89_mac_vif_init`).
            mac::init_macid_tables_indirect(&mut bar, MAC_ID)
                .map_err(|e| format!("init_macid_tables: {e:?}"))?;
            mac::port0_update(&mut bar, NetType::NoLink, 100, 1, 0)
                .map_err(|e| format!("port0_update: {e:?}"))?;
            h2c.send_macid_pause(&mut bar, &mut pci, MAC_ID, false)
                .map_err(|e| format!("h2c macid_pause: {e:?}"))?;
            h2c.send_role_maintain(
                &mut bar,
                &mut pci,
                MAC_ID,
                SelfRole::Client,
                RoleUpdMode::Create,
                WifiRole::Station,
            )
            .map_err(|e| format!("h2c role_maintain: {e:?}"))?;
            h2c.send_join_info(
                &mut bar,
                &mut pci,
                JoinInfo {
                    mac_id: MAC_ID,
                    disconnect: true,
                    band: 0,
                    wmm: 0,
                    port: PORT,
                    net_type: NetType::NoLink,
                    wifi_role: WifiRole::Station,
                    self_role: SelfRole::Client,
                },
            )
            .map_err(|e| format!("h2c join_info: {e:?}"))?;
            h2c.send_addr_bssid_cam(
                &mut bar,
                &mut pci,
                AddrBssidCam {
                    addr_cam_idx: 0,
                    bssid_cam_idx: 0,
                    mac_id: MAC_ID,
                    port: PORT,
                    valid: true,
                    bssid_valid: false,
                    net_type: NetType::NoLink,
                    self_mac: efuse.mac.0,
                    target_mac: [0; 6],
                    bssid: [0; 6],
                    aid: 0,
                    bss_color: 0,
                    hit_rule: 0,
                    bcn_hit_cond: 0,
                },
            )
            .map_err(|e| format!("h2c addr_bssid_cam: {e:?}"))?;
            h2c.send_default_cmac_tbl(&mut bar, &mut pci, MAC_ID, 0x3)
                .map_err(|e| format!("h2c default_cmac_tbl: {e:?}"))?;

            // Park radio on channel 1 (2.4 GHz 20 MHz) at conservative 14 dBm until first tune.
            let ch1 = Channel20::from_channel(1).map_err(|e| format!("channel 1: {e:?}"))?;
            phy::set_channel_20mhz(&mut bar, ch1, &bb_gain, effective_rfe)
                .map_err(|e| format!("initial channel: {e:?}"))?;
            phy::set_txpwr_open_loop(&mut bar, ch1, &txpwr_byrate, 14)
                .map_err(|e| format!("initial txpwr: {e:?}"))?;
            diagnostics.channel.store(1, Ordering::Relaxed);
            Ok(rfk_status)
        })();

        match setup {
            Ok(rfk_status) => {
                let rfk_ok = !rfk_status.rck_timeout[0]
                    && !rfk_status.rck_timeout[1]
                    && !rfk_status.dack.drck_timeout
                    && !rfk_status.dack.addck_timeout[0]
                    && !rfk_status.dack.addck_timeout[1]
                    && !rfk_status.dack.msbk_timeout[0]
                    && !rfk_status.dack.msbk_timeout[1];
                diagnostics.rfk_ok.store(rfk_ok, Ordering::Relaxed);
                Ok(Self {
                    bar,
                    pci,
                    rings,
                    h2c,
                    bb_gain,
                    txpwr_byrate,
                    address: efuse.mac,
                    rfe_type: effective_rfe,
                    iqk_done_bands: 0,
                    last_rssi_dbm: None,
                    pending_completions: VecDeque::new(),
                    diagnostics,
                })
            }
            Err(error) => {
                if pci.stop_and_drain(&mut bar).is_ok() {
                    // SAFETY: `pci.stop_and_drain` confirmed all PCIe DMA idle.
                    let _ = unsafe { rings.release_after_dma_idle() };
                    // SAFETY: DMA is idle and interrupts are disabled.
                    let _ = unsafe { power::power_off(&mut bar) };
                } else {
                    rings.quarantine();
                    pci.quarantine();
                    bar.quarantine();
                }
                Err(error)
            }
        }
    }

    pub fn address(&self) -> Mac {
        self.address
    }

    fn drain_rpq(&mut self) -> Result<(), String> {
        let completions = self
            .rings
            .poll_rpq(&mut self.bar)
            .map_err(|e| format!("poll_rpq: {e:?}"))?;
        for completion in completions {
            if completion.status == TxStatus::Done {
                self.diagnostics.rpq_done.fetch_add(1, Ordering::Relaxed);
            } else {
                self.diagnostics.rpq_fail.fetch_add(1, Ordering::Relaxed);
            }
            self.pending_completions.push_back(completion);
        }
        Ok(())
    }
}

impl Device for NativeDevice {
    fn tune(&mut self, channel: Channel, scanning: bool, eirp_mbm: i32) -> Result<(), String> {
        let ch_num = u8::try_from(channel.number)
            .map_err(|_| format!("unsupported channel {}", channel.number))?;
        let ch20 = Channel20::from_channel(ch_num)
            .map_err(|e| format!("unsupported channel {}: {e:?}", channel.number))?;
        phy::set_channel_20mhz(&mut self.bar, ch20, &self.bb_gain, self.rfe_type)
            .map_err(|e| format!("set_channel_20mhz({ch_num}): {e:?}"))?;
        let max_dbm = (eirp_mbm / 100).clamp(0, i32::from(phy::MAX_OPEN_LOOP_EIRP_DBM)) as i8;
        phy::set_txpwr_open_loop(&mut self.bar, ch20, &self.txpwr_byrate, max_dbm)
            .map_err(|e| format!("set_txpwr_open_loop({ch_num}): {e:?}"))?;
        self.diagnostics.channel.store(ch_num, Ordering::Relaxed);

        let band_bit = 1u8 << (ch20.band as u8);
        if !scanning && (self.iqk_done_bands & band_bit == 0) {
            let status: IqkStatus = rfk::iqk_20mhz(&mut self.bar, ch20, self.rfe_type)
                .map_err(|e| format!("iqk_20mhz({ch_num}): {e:?}"))?;
            self.iqk_done_bands |= band_bit;
            let ok = !status.tx_fail[0]
                && !status.tx_fail[1]
                && !status.rx_fail[0]
                && !status.rx_fail[1];
            self.diagnostics.iqk_ok.store(ok, Ordering::Relaxed);
        }
        Ok(())
    }

    fn transmit(
        &mut self,
        queue: TxQueue,
        meta: TxMeta,
        mpdu: &[u8],
    ) -> Result<Option<u16>, String> {
        // Reclaim completed TXWD slots while buffering completions for `poll`.
        self.drain_rpq()?;

        match self
            .rings
            .submit_tx(&mut self.bar, &mut self.pci, queue, meta, mpdu)
        {
            Ok(seq) => {
                match queue {
                    TxQueue::DataAch0 => {
                        self.diagnostics.tx_data.fetch_add(1, Ordering::Relaxed);
                    }
                    TxQueue::MgmtCh8 => {
                        self.diagnostics.tx_mgmt.fetch_add(1, Ordering::Relaxed);
                    }
                }
                Ok(Some(seq))
            }
            Err(trx::Error::TxQueueFull) => {
                self.diagnostics.tx_full.fetch_add(1, Ordering::Relaxed);
                Ok(None)
            }
            Err(error) => Err(format!("submit_tx: {error:?}")),
        }
    }

    fn poll(&mut self, sink: &mut dyn FnMut(Incoming)) -> Result<(), String> {
        self.drain_rpq()?;
        while let Some(completion) = self.pending_completions.pop_front() {
            sink(Incoming::TxComplete(completion));
        }
        let packets = self
            .rings
            .poll_rxq(&mut self.bar, RX_POLL_BUDGET)
            .map_err(|e| format!("poll_rxq: {e:?}"))?;

        let mut pending_wifi: Vec<(u8, Received)> = Vec::new();
        for pkt in packets {
            match pkt {
                RxPacket::Wifi { mpdu, meta } => {
                    if meta.crc32_err {
                        self.diagnostics
                            .rx_crc_errors
                            .fetch_add(1, Ordering::Relaxed);
                        continue;
                    }
                    self.diagnostics.rx_wifi.fetch_add(1, Ordering::Relaxed);
                    if mpdu.first().is_some_and(|&fc0| (fc0 & 0xfc) == 0x80) {
                        self.diagnostics.rx_beacons.fetch_add(1, Ordering::Relaxed);
                    }
                    pending_wifi.push((
                        meta.ppdu_cnt,
                        Received {
                            bytes: mpdu,
                            signal_dbm: self.last_rssi_dbm,
                            data_rate: meta.data_rate,
                        },
                    ));
                }
                RxPacket::PpduStatus { data, meta } => {
                    self.diagnostics.rx_ppdu.fetch_add(1, Ordering::Relaxed);
                    if let Some(dbm) = parse_ppdu_rssi_dbm(&data, meta.mac_info_valid) {
                        self.last_rssi_dbm = Some(dbm);
                        for (cnt, frame) in &mut pending_wifi {
                            if *cnt == meta.ppdu_cnt {
                                frame.signal_dbm = Some(dbm);
                            }
                        }
                    }
                }
                RxPacket::C2h(_) => {
                    self.diagnostics.rx_c2h.fetch_add(1, Ordering::Relaxed);
                }
                RxPacket::Other { .. } => {}
            }
        }
        for (_, frame) in pending_wifi {
            sink(Incoming::Frame(frame));
        }
        Ok(())
    }

    fn configure_vif(&mut self, config: VifConfig) -> Result<(), String> {
        let net_type = if config.linked {
            NetType::Infra
        } else {
            NetType::NoLink
        };
        mac::port0_update(
            &mut self.bar,
            net_type,
            config.beacon_interval,
            config.dtim_period,
            0,
        )
        .map_err(|e| format!("port0_update: {e:?}"))?;
        mac::set_rx_filter(
            &mut self.bar,
            if config.linked {
                mac::RX_FLTR_ASSOC
            } else {
                mac::RX_FLTR_SCAN
            },
        )
        .map_err(|e| format!("set_rx_filter: {e:?}"))?;
        self.h2c
            .send_addr_bssid_cam(
                &mut self.bar,
                &mut self.pci,
                AddrBssidCam {
                    addr_cam_idx: 0,
                    bssid_cam_idx: 0,
                    mac_id: MAC_ID,
                    port: PORT,
                    valid: true,
                    bssid_valid: config.linked || config.bssid.0 != [0; 6],
                    net_type,
                    self_mac: self.address.0,
                    target_mac: config.bssid.0,
                    bssid: config.bssid.0,
                    aid: config.aid,
                    bss_color: 0,
                    hit_rule: 0,
                    bcn_hit_cond: 0,
                },
            )
            .map_err(|e| format!("h2c addr_bssid_cam: {e:?}"))?;
        self.h2c
            .send_join_info(
                &mut self.bar,
                &mut self.pci,
                JoinInfo {
                    mac_id: MAC_ID,
                    disconnect: !config.linked,
                    // `H2C_JOIN_W0_BAND` selects CMAC index (`0 = CMAC0`, `1 = CMAC1`), not RF band.
                    band: 0,
                    wmm: 0,
                    port: PORT,
                    net_type,
                    wifi_role: WifiRole::Station,
                    self_role: SelfRole::Client,
                },
            )
            .map_err(|e| format!("h2c join_info: {e:?}"))?;
        if config.linked {
            self.h2c
                .send_assoc_cmac_tbl(
                    &mut self.bar,
                    &mut self.pci,
                    MAC_ID,
                    PORT,
                    config.lowest_rate,
                    true,
                )
                .map_err(|e| format!("h2c assoc_cmac_tbl: {e:?}"))?;
        } else {
            self.h2c
                .send_default_cmac_tbl(&mut self.bar, &mut self.pci, MAC_ID, 0x3)
                .map_err(|e| format!("h2c default_cmac_tbl: {e:?}"))?;
        }
        Ok(())
    }

    fn set_rx_filter(&mut self, assoc_only: bool) -> Result<(), String> {
        mac::set_rx_filter(
            &mut self.bar,
            if assoc_only {
                mac::RX_FLTR_ASSOC
            } else {
                mac::RX_FLTR_SCAN
            },
        )
        .map_err(|e| format!("set_rx_filter: {e:?}"))
    }

    fn set_edca(
        &mut self,
        edca: &[AccessCategory; 4],
        band: Band,
        short_slot: bool,
    ) -> Result<(), String> {
        for ac in edca {
            let param = encode_edca_param(ac, band, short_slot);
            self.h2c
                .send_edca(&mut self.bar, &mut self.pci, 0, ac.aci & 3, param)
                .map_err(|e| format!("h2c edca(ac={}): {e:?}", ac.aci))?;
        }
        Ok(())
    }

    fn set_ba_cam(&mut self, tid: u8, ssn: u16, valid: bool) -> Result<(), String> {
        self.h2c
            .send_ba_cam(
                &mut self.bar,
                &mut self.pci,
                BaCam {
                    mac_id: MAC_ID,
                    entry_idx: tid & 1,
                    tid: tid & 0x0f,
                    ssn: ssn & 0x0fff,
                    valid,
                    init_req: false,
                },
            )
            .map_err(|e| format!("h2c ba_cam: {e:?}"))
    }

    fn diagnostics(&self) -> Arc<Diagnostics> {
        self.diagnostics.clone()
    }
}

impl Drop for NativeDevice {
    fn drop(&mut self) {
        let _ = PciDma::disable_interrupts(&mut self.bar);
        if self.pci.stop_and_drain(&mut self.bar).is_ok() {
            // SAFETY: `pci.stop_and_drain` confirmed all PCIe TX/RX DMA channels idle.
            let _ = unsafe { self.rings.release_after_dma_idle() };
            // SAFETY: DMA is idle and interrupts are disabled.
            let _ = unsafe { power::power_off(&mut self.bar) };
        } else {
            self.rings.quarantine();
            self.pci.quarantine();
            self.bar.quarantine();
        }
    }
}

// --- Station & Keeper Radio implementation ---

/// Why an RTL8852BE-VT station operation failed.
#[derive(Debug)]
pub enum Error {
    Hardware(String),
    Station(crate::wifi::station::Error),
    Data(data::Error),
    Key(security::Error),
    Scan(scan::Error),
    Refused(&'static str),
    Unsupported(&'static str),
    Pending,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{self:?}")
    }
}

/// Keeper handle for an installed host-side IGTK.
pub struct ManagementKey;

struct Heard {
    observation: Arc<NativeBssObservation>,
    at: u64,
}

struct Hop {
    ticket: scan::Ticket,
    channels: Vec<Channel>,
    next: usize,
    leaves_at: u64,
}

struct Key {
    slot: KeySlot,
    pairwise: bool,
    index: u8,
    material: Zeroizing<[u8; 16]>,
}

struct Admitted<'a>(&'a [(Channel, u32)]);

impl RegulatoryPolicy for Admitted<'_> {
    fn allow_management_tx(&mut self, channel: Channel) -> bool {
        self.0.iter().any(|(known, _)| *known == channel)
    }

    fn allow_data_tx(&mut self, channel: Channel) -> bool {
        self.allow_management_tx(channel)
    }
}

impl scan::Policy for Admitted<'_> {
    fn allow_receive(&mut self, channel: Channel) -> bool {
        self.0.iter().any(|(known, _)| *known == channel)
    }

    fn allow_probe(&mut self, _: Channel) -> bool {
        true
    }

    fn lookup_channel(&mut self, band: Band, number: u16) -> Option<Channel> {
        self.0
            .iter()
            .map(|(channel, _)| *channel)
            .find(|channel| channel.band == band && channel.number == number)
    }
}

fn build_mgmt_frame(local: Mac, ap: Mac, subtype: u16, protected: bool, body: &[u8]) -> Vec<u8> {
    let mut bytes = alloc::vec![0u8; 24];
    let control = subtype | if protected { 0x4000 } else { 0 };
    bytes[..2].copy_from_slice(&control.to_le_bytes());
    bytes[4..10].copy_from_slice(&ap.0);
    bytes[10..16].copy_from_slice(&local.0);
    bytes[16..22].copy_from_slice(&ap.0);
    bytes.extend_from_slice(body);
    bytes
}

/// 20 MHz 2x2 HT capability + extended capabilities advertised by RTL8852BE-VT.
fn capability_elements() -> Vec<u8> {
    // LDPC (bit 0), SMPS disabled (3<<2), SGI20 (bit 5), TX STBC (bit 7), 1-stream RX STBC (bit 8).
    // Bit 1 (40 MHz) stays clear so every AP negotiates 20 MHz matching `set_channel_20mhz`.
    let ht: u16 = 1 | (3 << 2) | (1 << 5) | (1 << 7) | (1 << 8);
    let mut elements = alloc::vec![45u8, 26];
    elements.extend_from_slice(&ht.to_le_bytes());
    // 64 KiB max A-MPDU, 2 us minimum MPDU start spacing.
    elements.push(3 | (4 << 2));
    // MCS 0..15 (2 spatial streams).
    elements.extend_from_slice(&[0xff, 0xff, 0, 0, 0, 0, 0, 0, 0, 0]);
    elements.extend_from_slice(&144u16.to_le_bytes());
    // TX MCS set defined.
    elements.extend_from_slice(&[1, 0, 0, 0]);
    elements.extend_from_slice(&[0; 7]);
    // Extended capabilities: Operating Mode Notification.
    elements.extend_from_slice(&[127, 8, 0, 0, 0, 0, 0, 0, 0, 0x40]);
    elements
}

fn rate_elements(band: Band) -> &'static [u8] {
    match band {
        Band::Ghz2 => &[1, 8, 2, 4, 11, 22, 12, 18, 24, 36, 50, 4, 48, 72, 96, 108],
        _ => &[1, 8, 12, 18, 24, 36, 48, 72, 96, 108],
    }
}

fn probe_request(local: Mac, ssid: &[u8], band: Band, extra: &[u8]) -> Vec<u8> {
    let mut bytes = alloc::vec![0u8; 24];
    bytes[..2].copy_from_slice(&0x40u16.to_le_bytes());
    bytes[4..10].fill(0xff);
    bytes[10..16].copy_from_slice(&local.0);
    bytes[16..22].fill(0xff);
    bytes.extend_from_slice(&[0, ssid.len() as u8]);
    bytes.extend_from_slice(ssid);
    bytes.extend_from_slice(rate_elements(band));
    bytes.extend_from_slice(&capability_elements());
    bytes.extend_from_slice(extra);
    bytes
}

fn short_slot(band: Band, capabilities: u16) -> bool {
    band != Band::Ghz2 || capabilities & (1 << 10) != 0
}

fn lowest_hw_rate(band: Band, basic: Option<u16>) -> u16 {
    let base = if band == Band::Ghz2 {
        RTW89_HW_RATE_CCK1
    } else {
        RTW89_HW_RATE_OFDM6
    };
    basic
        .filter(|&bits| bits != 0)
        .map_or(base, |bits| base + bits.trailing_zeros() as u16)
}

fn data_hw_rate(context: &AssociationContext, is_control: bool, is_bmc: bool) -> (u16, u16) {
    let band = context.channel().band;
    let legacy = context.negotiated().legacy;
    let lowest = lowest_hw_rate(band, Some(legacy.basic));
    if is_control || is_bmc {
        return (lowest, lowest);
    }
    // Prefer OFDM 24M when negotiated; fall back to OFDM 6M or lowest basic rate.
    let ofdm24_bit = if band == Band::Ghz2 { 1 << 8 } else { 1 << 4 };
    let ofdm6_bit = if band == Band::Ghz2 { 1 << 4 } else { 1 };
    let data = if legacy.supported & ofdm24_bit != 0 {
        RTW89_HW_RATE_OFDM24
    } else if legacy.supported & ofdm6_bit != 0 {
        RTW89_HW_RATE_OFDM6
    } else {
        lowest
    };
    (data, lowest)
}

fn regulated_channels(country: &Country) -> Vec<(Channel, u32)> {
    let mut out = Vec::new();
    let mut add_band = |band: Band, numbers: &[u16], frequency: fn(u16) -> u16| {
        let centers: Vec<u16> = numbers.iter().map(|&n| frequency(n)).collect();
        for (&number, regulated) in numbers
            .iter()
            .zip(country.band(&centers).unwrap_or_default())
        {
            if regulated.flags & DISABLED == 0 {
                out.push((
                    Channel {
                        band,
                        number,
                        frequency_mhz: frequency(number),
                    },
                    regulated.flags,
                ));
            }
        }
    };
    add_band(
        Band::Ghz2,
        &[1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14],
        |n| if n == 14 { 2484 } else { 2407 + 5 * n },
    );
    add_band(Band::Ghz5, &CHANNELS_5GHZ, |n| 5000 + 5 * n);
    out
}

/// An RTL8852BE-VT station kept connected to one network via [`Keeper`] and
/// exposing live hardware [`Diagnostics`] through [`Link::diagnostic`].
pub struct Wifi<D: Device> {
    keeper: Keeper<Rtw89Station<D>>,
    diagnostics: Arc<Diagnostics>,
}

/// Attached RTL8852BE-VT Wi-Fi [`Link`] over native PCIe BAR2 + DMA.
pub type Rtw89Wifi = Wifi<NativeDevice>;

impl<D: Device> Wifi<D> {
    /// Access the live diagnostic snapshot string.
    pub fn diagnostic_line(&self) -> String {
        self.diagnostics.format_line()
    }
}

impl<D: Device> Link for Wifi<D> {
    fn mac(&self) -> Mac {
        self.keeper.mac()
    }

    fn carrier(&mut self) -> bool {
        self.keeper.carrier()
    }

    fn carrier_wait_us(&self) -> u64 {
        WIFI_CARRIER_WAIT_US
    }

    fn signals(&self) -> bool {
        self.keeper.signals()
    }

    fn due_us(&self) -> Option<u64> {
        self.keeper.due_us()
    }

    fn transmit(&mut self, frame: &[u8]) -> Result<(), LinkError> {
        self.keeper.transmit(frame)
    }

    fn receive(&mut self) -> Result<Option<Vec<u8>>, LinkError> {
        self.keeper.receive()
    }

    fn receive_reusing(&mut self, frame: &mut Vec<u8>) -> Result<bool, LinkError> {
        self.keeper.receive_reusing(frame)
    }

    fn diagnostic(&mut self) -> Option<String> {
        Some(self.diagnostics.format_line())
    }
}

/// RTL8852BE-VT station implementing Stela's [`Radio`] and [`Link`] traits.
pub struct Rtw89Station<D: Device> {
    device: D,
    diagnostics: Arc<Diagnostics>,
    address: Mac,
    clock: Clock,
    country: Country,
    channels: Vec<(Channel, u32)>,
    station: Station,
    scanner: Scanner,
    hop: Option<Hop>,
    scanned: Option<scan::Ticket>,
    observed: Vec<Heard>,
    outbox: VecDeque<(Option<Ticket>, Vec<u8>)>,
    events: VecDeque<keeper::Event>,
    received: VecDeque<Vec<u8>>,
    held: VecDeque<(TxMeta, Vec<u8>)>,
    admitted: Option<(Ticket, Arc<AssociationContext>)>,
    context: Option<Arc<AssociationContext>>,
    monitor: Option<Monitor>,
    edca_count: Option<u8>,
    capabilities: u16,
    keys: Vec<Key>,
    next_slot: u16,
    management_cipher: Option<ManagementCipher>,
    integrity: Option<BipKey>,
    tuned: Option<Channel>,
    agreements: [Option<Reorder<Mpdu>>; 8],
    fragments: Fragments,
    pending_mgmt_seq: Option<u16>,
    pending_probe_seq: Option<u16>,
    port_open: bool,
    departing: Option<Ticket>,
    left: bool,
    reported: Vec<&'static str>,
}

impl<D: Device> Rtw89Station<D> {
    /// Create a new RTL8852BE-VT station over `device` operating under `country`.
    pub fn new(device: D, address: Mac, country: Country, clock: Clock) -> Result<Self, Error> {
        let diagnostics = device.diagnostics();
        let channels = regulated_channels(&country);
        Ok(Self {
            device,
            diagnostics,
            address,
            clock,
            country,
            channels,
            station: Station::new(address).map_err(Error::Station)?,
            scanner: Scanner::new(address).map_err(Error::Scan)?,
            hop: None,
            scanned: None,
            observed: Vec::new(),
            outbox: VecDeque::new(),
            events: VecDeque::new(),
            received: VecDeque::new(),
            held: VecDeque::new(),
            admitted: None,
            context: None,
            monitor: None,
            edca_count: None,
            capabilities: 0,
            keys: Vec::new(),
            next_slot: 0,
            management_cipher: None,
            integrity: None,
            tuned: None,
            agreements: Default::default(),
            fragments: Fragments::default(),
            pending_mgmt_seq: None,
            pending_probe_seq: None,
            port_open: false,
            departing: None,
            left: false,
            reported: Vec::new(),
        })
    }

    /// Wrap this station in Stela's [`Keeper`] to keep it connected to `network`.
    pub fn keep(self, network: Network, entropy: Arc<dyn Entropy>) -> Wifi<D> {
        let clock = self.clock;
        let diagnostics = self.diagnostics.clone();
        Wifi {
            keeper: Keeper::keep(self, network, entropy, clock),
            diagnostics,
        }
    }

    fn hardware<T>(result: Result<T, String>) -> Result<T, Error> {
        result.map_err(Error::Hardware)
    }

    fn eirp_mbm(&self, frequency_mhz: u16) -> i32 {
        self.regulated_power_dbm(frequency_mhz) * 100
    }

    fn unsupported(&mut self, operation: &'static str) {
        if !self.reported.contains(&operation) {
            self.reported.push(operation);
            self.events.push_back(keeper::Event::Unsupported(operation));
        }
    }

    fn act(&mut self, action: Action) {
        match action {
            Action::Transmit { ticket, bytes, .. } => {
                self.outbox.push_back((Some(ticket), bytes));
            }
            Action::Configure {
                ticket,
                context: Some(context),
                ..
            } => self.admitted = Some((ticket, context)),
            Action::Configure { .. } => {
                self.admitted = None;
                if let Ok(Action::Remove { ticket, failure }) = self.station.disconnect() {
                    self.depart(ticket, failure);
                }
            }
            Action::Remove { ticket, failure } => self.depart(ticket, failure),
        }
    }

    fn depart(&mut self, ticket: Ticket, failure: Option<crate::wifi::station::Failure>) {
        if let Some(failure) = failure
            && self.station.external_authentication().is_some()
        {
            self.events
                .push_back(keeper::Event::SaeEnded(format!("{failure:?}")));
        }
        self.departing = Some(ticket);
        self.left = true;
        self.port_open = false;
        self.admitted = None;
        self.outbox.clear();
        self.held.clear();
    }

    fn clear(&mut self) -> Result<(), Error> {
        self.keys.clear();
        for (tid, agreement) in self.agreements.iter_mut().enumerate() {
            if let Some(mut reorder) = agreement.take() {
                reorder.stop();
                let _ = self.device.set_ba_cam(tid as u8, 0, false);
            }
        }
        self.fragments.clear();
        let band = self.tuned.map_or(Band::Ghz2, |c| c.band);
        Self::hardware(self.device.configure_vif(VifConfig {
            bssid: Mac([0; 6]),
            aid: 0,
            linked: false,
            lowest_rate: lowest_hw_rate(band, None),
            beacon_interval: 100,
            dtim_period: 1,
        }))?;
        self.context = None;
        self.monitor = None;
        self.edca_count = None;
        self.capabilities = 0;
        self.integrity = None;
        self.management_cipher = None;
        self.departing = None;
        self.left = false;
        self.pending_mgmt_seq = None;
        self.pending_probe_seq = None;
        Ok(())
    }

    fn observed(&self, handle: usize) -> Result<Arc<NativeBssObservation>, Error> {
        self.observed
            .get(handle)
            .map(|heard| heard.observation.clone())
            .ok_or(Error::Refused("the BSS is gone"))
    }

    fn approach(&mut self, bss: &Bss) -> Result<(), Error> {
        let eirp_mbm = self.eirp_mbm(bss.channel.frequency_mhz);
        Self::hardware(self.device.tune(bss.channel, false, eirp_mbm))?;
        self.tuned = Some(bss.channel);
        Self::hardware(self.device.configure_vif(VifConfig {
            bssid: bss.bssid,
            aid: 0,
            linked: false,
            lowest_rate: lowest_hw_rate(bss.channel.band, None),
            beacon_interval: bss.beacon_interval.max(10),
            dtim_period: 1,
        }))
    }

    fn walk(&mut self, now: u64) -> Result<(), Error> {
        let Some(hop) = &self.hop else {
            return Ok(());
        };
        if now < hop.leaves_at {
            return Ok(());
        }
        let ticket = hop.ticket;
        let Some(channel) = hop.channels.get(hop.next).copied() else {
            self.hop = None;
            self.scanner
                .completed(ticket, Outcome::Completed)
                .map_err(Error::Scan)?;
            self.scanned = Some(ticket);
            return Ok(());
        };
        let request = self.scanner.request().ok_or(Error::Refused("scan"))?;
        let active = request.active() && self.probes(channel);
        let probes: Vec<Vec<u8>> = if active {
            let extra = request.extra_elements();
            request
                .ssids()
                .iter()
                .map(|ssid| probe_request(self.address, ssid, channel.band, extra))
                .collect()
        } else {
            Vec::new()
        };
        if let Some(hop) = &mut self.hop {
            hop.next += 1;
            hop.leaves_at = now
                + if active {
                    ACTIVE_DWELL_US
                } else {
                    PASSIVE_DWELL_US
                };
        }
        let eirp_mbm = self.eirp_mbm(channel.frequency_mhz);
        Self::hardware(self.device.tune(channel, true, eirp_mbm))?;
        self.tuned = Some(channel);
        let rate = lowest_hw_rate(channel.band, None);
        for probe in probes {
            let meta = TxMeta::management(MAC_ID, rate, true);
            let _ = Self::hardware(self.device.transmit(TxQueue::MgmtCh8, meta, &probe))?;
        }
        Ok(())
    }

    fn seal_management(&mut self, bytes: &[u8]) -> Result<Vec<u8>, Error> {
        if bytes.len() < 24 {
            return Err(Error::Refused("truncated management frame"));
        }
        let key = self
            .keys
            .iter_mut()
            .find(|k| k.pairwise)
            .ok_or(Error::Refused("no pairwise key"))?;
        let identity = key.slot.installed().ok_or(Error::Refused("no key"))?;
        let nonce = key
            .slot
            .reserve_host_tx_nonce(identity)
            .map_err(Error::Key)?;
        let pn = nonce.packet_number();
        let iv = nonce.into_header();
        ccmp_seal(&key.material, &bytes[..24], &iv, pn, &bytes[24..])
            .ok_or(Error::Refused("CCMP management seal failed"))
    }

    fn send_management(&mut self) -> Result<(), Error> {
        while let Some((ticket, bytes)) = self.outbox.front().cloned() {
            let band = self.tuned.map_or(Band::Ghz2, |c| c.band);
            let basic = self.context.as_ref().map(|c| c.negotiated().legacy.basic);
            let rate = lowest_hw_rate(band, basic);
            let framed = if bytes.get(1).is_some_and(|&fc1| fc1 & 0x40 != 0) {
                self.seal_management(&bytes)?
            } else {
                bytes
            };
            let is_bmc = framed.get(4).is_some_and(|&a1| a1 & 1 != 0);
            let meta = TxMeta::management(MAC_ID, rate, is_bmc);
            let Some(seq) = Self::hardware(self.device.transmit(TxQueue::MgmtCh8, meta, &framed))?
            else {
                return Ok(());
            };
            self.outbox.pop_front();
            if let Some(ticket) = ticket {
                self.pending_mgmt_seq = Some(seq);
                self.station.submitted(ticket).map_err(Error::Station)?;
            }
        }
        Ok(())
    }

    fn send_data(&mut self) -> Result<(), Error> {
        while let Some((meta, mpdu)) = self.held.front() {
            let Some(_) = Self::hardware(self.device.transmit(TxQueue::DataAch0, *meta, mpdu))?
            else {
                return Ok(());
            };
            self.held.pop_front();
        }
        Ok(())
    }

    fn send_ethernet(&mut self, ethernet: &[u8], class: TxClass) -> Result<(), Error> {
        let epoch = self
            .station
            .association_epoch()
            .ok_or(Error::Refused("no association"))?;
        let context = self.context.clone().ok_or(Error::Refused("no context"))?;
        let tid = data::data_tid(&context, None, None, ethernet);
        let mut policy = Admitted(&self.channels);
        let mut key_slots: Vec<&mut KeySlot> = self.keys.iter_mut().map(|k| &mut k.slot).collect();
        let plan = match tid {
            Some(tid) => self.station.prepare_qos_msdu_refs(
                epoch,
                ethernet,
                class,
                Qos {
                    context: &context,
                    tid,
                },
                &mut key_slots,
                &mut policy,
            ),
            None => self.station.prepare_msdu_refs(
                epoch,
                ethernet,
                class,
                SequenceOwner::Host,
                &mut key_slots,
                &mut policy,
            ),
        }
        .map_err(Error::Data)?;

        let (_, _, plaintext, protection, _, control_port) = plan.into_parts();
        let mpdu = match protection {
            Protection::None => plaintext,
            Protection::HostIv { key, pn } => {
                let hdr_len = mpdu_header_len(&plaintext)
                    .ok_or(Error::Refused("malformed prepared data MPDU"))?;
                let held_key = self
                    .keys
                    .iter()
                    .find(|k| k.slot.installed() == Some(key))
                    .ok_or(Error::Refused("missing installed TX key"))?;
                let iv: [u8; CCMP_IV_LEN] = plaintext
                    .get(hdr_len..hdr_len + CCMP_IV_LEN)
                    .ok_or(Error::Refused("missing CCMP IV"))?
                    .try_into()
                    .unwrap();
                let body = plaintext
                    .get(hdr_len + CCMP_IV_LEN..)
                    .ok_or(Error::Refused("missing CCMP body"))?;
                ccmp_seal(&held_key.material, &plaintext[..hdr_len], &iv, pn, body)
                    .ok_or(Error::Refused("CCMP data seal failed"))?
            }
            Protection::Firmware { .. } => return Err(Error::Refused("unexpected firmware key")),
        };

        let is_bmc = mpdu.get(4).is_some_and(|&a1| a1 & 1 != 0);
        let sw_seq = u16::from_le_bytes([mpdu[22], mpdu[23]]) >> 4;
        let (rate, lowest) = data_hw_rate(&context, control_port, is_bmc);
        let mut meta = TxMeta::data(MAC_ID, sw_seq, rate, true, is_bmc);
        meta.retry_lowest_rate = lowest;
        if self.held.len() >= MAX_HELD {
            self.held.pop_front();
        }
        self.held.push_back((meta, mpdu));
        self.send_data()
    }

    fn take_incoming(&mut self, now: u64) -> Result<(), Error> {
        let mut incoming = Vec::new();
        Self::hardware(self.device.poll(&mut |item| incoming.push(item)))?;
        for item in incoming {
            match item {
                Incoming::TxComplete(completion) => {
                    let acked = completion.status == TxStatus::Done;
                    if completion.queue == Some(TxQueue::MgmtCh8)
                        && self.pending_mgmt_seq == Some(completion.seq)
                    {
                        self.pending_mgmt_seq = None;
                        self.station
                            .management_status(acked, now)
                            .map_err(Error::Station)?;
                    }
                    if completion.queue == Some(TxQueue::DataAch0)
                        && self.pending_probe_seq == Some(completion.seq)
                    {
                        self.pending_probe_seq = None;
                        if let Some(monitor) = &mut self.monitor {
                            monitor.acknowledged(acked, now);
                        }
                    }
                }
                Incoming::Frame(received) => {
                    if let Some(mpdu) = self.build_mpdu(received)
                        && let Err(error) = self.handle_frame(mpdu, now)
                    {
                        match error {
                            Error::Station(_) => {
                                self.unsupported("a management frame the station refuses");
                            }
                            other => return Err(other),
                        }
                    }
                }
            }
        }
        Ok(())
    }

    fn build_mpdu(&self, received: Received) -> Option<Mpdu> {
        let channel = self.tuned?;
        let radio = RadioStatus {
            band: channel.band,
            channel: channel.number,
            frequency_mhz: channel.frequency_mhz,
            signal_dbm: received.signal_dbm,
            chain_signal_dbm: [None; 4],
            rate: RawRate {
                layout: 0,
                words: [u32::from(received.data_rate), 0, 0, 0],
            },
            rx_rate: None,
            tsf: None,
        };
        Mpdu::new(received.bytes, radio, SecurityStatus::default()).ok()
    }

    fn decrypt_sw_ccmp(&mut self, frame: Mpdu, pairwise: bool) -> Option<Mpdu> {
        let header = *frame.header();
        let bytes = frame.bytes();
        let iv_slice = bytes.get(header.length..)?;
        let (pn, key_id) = PacketNumber::from_header(iv_slice).ok()?;
        let held = self
            .keys
            .iter()
            .find(|k| k.pairwise == pairwise && k.index == key_id)?;
        let identity = held.slot.installed()?;
        let Some(opened) = ccmp_open(&held.material, bytes, pn) else {
            self.diagnostics.ccmp_errors.fetch_add(1, Ordering::Relaxed);
            return None;
        };
        let security = SecurityStatus {
            key: Some(identity),
            pn: Some(pn),
            decrypted: true,
            integrity: Integrity::Verified,
            ..SecurityStatus::default()
        };
        Mpdu::new(opened, frame.radio.clone(), security).ok()
    }

    fn handle_frame(&mut self, mut frame: Mpdu, now: u64) -> Result<(), Error> {
        let header = *frame.header();
        if let (Some(monitor), Some(context)) = (&mut self.monitor, &self.context)
            && header.transmitter == Some(context.bssid())
            && !header.receiver.is_multicast()
        {
            monitor.heard(now);
        }

        // Observe beacons and probe responses during active/passive scan.
        if let Some(hop) = &self.hop
            && matches!(header.control & 0xfc, 0x80 | 0x50)
        {
            let ticket = hop.ticket;
            let mut policy = Admitted(&self.channels);
            if let Ok(bss) = self.scanner.observe(ticket, &frame, &mut policy) {
                self.hear(bss, now);
            }
            return Ok(());
        }

        if header.control & 0x0c == 0 {
            return self.management_frame(frame, now);
        }
        if header.control & 0x0c != 0x08 || !header.data_present() {
            return Ok(());
        }

        if header.protected() {
            let pairwise = !header.receiver.is_multicast();
            let Some(decrypted) = self.decrypt_sw_ccmp(frame, pairwise) else {
                return Ok(());
            };
            frame = decrypted;
        }
        if header.fragmented() {
            self.reassemble(&frame, now);
            return Ok(());
        }
        self.order(frame, now);
        Ok(())
    }

    fn reassemble(&mut self, frame: &Mpdu, now: u64) {
        let key = frame.security.key;
        let slot = self
            .keys
            .iter_mut()
            .map(|k| &mut k.slot)
            .find(|s| key.is_some() && s.installed() == key);
        if let Some(whole) = self.fragments.add(frame, slot, now) {
            self.deliver(whole);
        }
    }

    fn order(&mut self, frame: Mpdu, now: u64) {
        let header = frame.header();
        let agreement = header
            .tid
            .filter(|_| !header.receiver.is_multicast())
            .and_then(|tid| self.agreements.get_mut(usize::from(tid)))
            .and_then(Option::as_mut);
        let (Some(agreement), Some(sequence)) = (agreement, header.sequence) else {
            self.deliver(frame);
            return;
        };
        let mut ready = Vec::new();
        if let Err(rejected) =
            agreement.push(sequence, now as u32, frame, |f| ready.push(f))
        {
            ready.push(rejected.frame);
        }
        for ready_frame in ready {
            self.deliver(ready_frame);
        }
    }

    fn deliver(&mut self, frame: Mpdu) {
        let ingress = if frame.header().amsdu {
            let Some(context) = self.context.clone() else {
                return;
            };
            let key = frame.security.key;
            // SAFETY: single post-reorder A-MSDU record; `clear` drops any prior association state.
            let group =
                unsafe { OrderedGroup::new(context, alloc::vec![frame], Shape::WholeMpdu, ()) };
            let slot = self
                .keys
                .iter_mut()
                .map(|k| &mut k.slot)
                .find(|s| key.is_some() && s.installed() == key);
            let Ok(received) = self.station.receive_ordered_group(&group, slot) else {
                return;
            };
            let keys: Vec<&KeySlot> = self.keys.iter().map(|k| &k.slot).collect();
            match self.station.receive_group_refs(&received, &keys) {
                Ok(ingress) => ingress,
                Err(_) => return,
            }
        } else {
            let Some(epoch) = self.station.association_epoch() else {
                return;
            };
            let mut keys: Vec<&mut KeySlot> = self.keys.iter_mut().map(|k| &mut k.slot).collect();
            match self.station.receive_msdu_refs(epoch, &frame, &mut keys) {
                Ok(ingress) => alloc::vec![ingress],
                Err(_) => return,
            }
        };
        for item in ingress {
            match item {
                Ingress::Data(ethernet) => self.received.push_back(ethernet),
                Ingress::ControlPort { ethernet, .. } => {
                    self.events.push_back(keeper::Event::Eapol(ethernet));
                }
            }
        }
    }

    fn hear(&mut self, mut bss: Bss, now: u64) {
        if let Some(heard) = self
            .observed
            .iter_mut()
            .find(|h| h.observation.bss().bssid == bss.bssid)
        {
            bss.keep_name_of(heard.observation.bss());
            heard.observation = Arc::new(NativeBssObservation { bss });
            heard.at = now;
        } else {
            self.observed.push(Heard {
                observation: Arc::new(NativeBssObservation { bss }),
                at: now,
            });
        }
    }

    fn beacon_heard(&mut self, frame: &Mpdu, now: u64) -> Result<(), Error> {
        let Some(context) = self.context.clone() else {
            return Ok(());
        };
        if frame.header().transmitter != Some(context.bssid())
            || self.station.phase() != Peering::Associated
        {
            return Ok(());
        }
        if let Some(monitor) = &mut self.monitor {
            monitor.beacon(now);
        }
        let bytes = frame.bytes();
        let (Some(&[low, high]), Some(elements)) = (
            bytes.get(34..36).and_then(|bits| bits.first_chunk()),
            bytes.get(36..),
        ) else {
            return Ok(());
        };
        let band = context.channel().band;
        let cap = u16::from_le_bytes([low, high]);
        let slot_changed = short_slot(band, cap) != short_slot(band, self.capabilities);
        self.capabilities = cap;
        if let Some((count, edca)) = Wmm::announced(elements)
            && (self.edca_count != Some(count) || slot_changed)
        {
            self.edca_count = Some(count);
            Self::hardware(self.device.set_edca(&edca, band, short_slot(band, cap)))?;
        }
        Ok(())
    }

    fn management_frame(&mut self, frame: Mpdu, now: u64) -> Result<(), Error> {
        let header = *frame.header();
        match header.control & 0xfc {
            0x80 => return self.beacon_heard(&frame, now),
            0x50 => return Ok(()),
            _ => {}
        }
        if header.protected() {
            return self.protected_management(frame, now);
        }
        if self.station.phase() == Peering::ExternalAuthenticating {
            let session = self
                .station
                .external_authentication()
                .ok_or(Error::Refused("exchange"))?
                .clone();
            if let Some(received) = self
                .station
                .receive_external_authentication(&session, frame, now)
                .map_err(Error::Station)?
            {
                self.events
                    .push_back(keeper::Event::Sae(Box::new(received)));
            }
            return Ok(());
        }
        let Some(epoch) = self.station.association_epoch() else {
            return Ok(());
        };
        if header.control & 0xfc == 0xd0
            && frame.bytes().get(header.length) == Some(&BLOCK_ACK_CATEGORY)
        {
            if let Ok(action) = self.station.receive_block_ack(epoch, &frame, now) {
                self.block_ack(action);
            }
            return Ok(());
        }
        if header.receiver.is_multicast() && protection::robust(&frame) {
            let Some(integrity) = &mut self.integrity else {
                return Ok(());
            };
            let Ok(authenticated) = integrity.authenticate(&frame) else {
                return Ok(());
            };
            if matches!(header.control & 0xfc, 0xa0 | 0xc0) {
                let body = authenticated.body();
                let action = self
                    .station
                    .receive_protected_departure(epoch, &frame, body)
                    .map_err(Error::Station)?;
                self.events.push_back(keeper::Event::ConnectionLost);
                self.act(action);
            }
            return Ok(());
        }
        if self.station.requires_protected_management()
            && matches!(header.control & 0xfc, 0xa0 | 0xc0)
            && !self.keys.is_empty()
        {
            return Ok(());
        }
        let mut policy = Admitted(&self.channels);
        let action = self
            .station
            .receive(epoch, &frame, now, &mut policy)
            .map_err(Error::Station)?;
        self.act(action);
        Ok(())
    }

    fn protected_management(&mut self, frame: Mpdu, now: u64) -> Result<(), Error> {
        let local = self.address;
        let Some(epoch) = self.station.association_epoch() else {
            return Ok(());
        };
        let header = *frame.header();
        let Some(clear) = self.decrypt_sw_ccmp(frame, true) else {
            return Ok(());
        };
        let Some(key) = self.keys.iter_mut().find(|k| k.pairwise) else {
            return Ok(());
        };
        let Ok(authenticated) = key.slot.authorize_unicast_management(&clear, local) else {
            return Ok(());
        };
        let body = authenticated.body();
        match header.control & 0xfc {
            0xa0 | 0xc0 => {
                let action = self
                    .station
                    .receive_protected_departure(epoch, &clear, body)
                    .map_err(Error::Station)?;
                self.events.push_back(keeper::Event::ConnectionLost);
                self.act(action);
            }
            0xd0 if body.first() == Some(&BLOCK_ACK_CATEGORY) => {
                let Some(context) = self.context.clone() else {
                    return Ok(());
                };
                if let Ok(action) = self
                    .station
                    .receive_authenticated_block_ack(&context, &clear, body, now)
                {
                    self.block_ack(action);
                }
            }
            // SA Query Request -> SA Query Response (IEEE 802.11w).
            0xd0 if body.len() >= 4 && body[..2] == [8, 0] => {
                let response = [8, 1, body[2], body[3]];
                if let Some(ap) = header.transmitter {
                    self.outbox.push_back((
                        None,
                        build_mgmt_frame(self.address, ap, 0xd0, true, &response),
                    ));
                }
            }
            _ => {}
        }
        Ok(())
    }

    fn block_ack(&mut self, action: ba::Action) {
        match action {
            ba::Action::Program {
                ticket,
                session,
                enable,
            } => {
                let tid = usize::from(session.tid());
                let completion = if enable {
                    match Reorder::new(
                        session.tid(),
                        session.start_sequence(),
                        session.window().min(RECEIVE_WINDOW),
                        REORDER_TICKS_PER_SECOND,
                    ) {
                        Ok(reorder) => {
                            self.agreements[tid] = Some(reorder);
                            let _ = self.device.set_ba_cam(
                                session.tid(),
                                session.start_sequence(),
                                true,
                            );
                            Completion::Accepted
                        }
                        Err(_) => {
                            self.unsupported("a Block Ack window the host cannot hold");
                            Completion::RejectedAndIdle
                        }
                    }
                } else {
                    if let Some(mut agreement) = self.agreements[tid].take() {
                        agreement.stop();
                    }
                    let _ = self.device.set_ba_cam(session.tid(), 0, false);
                    Completion::Accepted
                };
                // SAFETY: host owns the reorder state matching `ticket`.
                if let Ok(next) = unsafe { self.station.complete_rx_block_ack(ticket, completion) }
                {
                    self.block_ack(next);
                }
            }
            ba::Action::Transmit {
                context, mut bytes, ..
            } => {
                if context.pmf().is_some() {
                    bytes[1] |= 0x40;
                }
                self.outbox.push_back((None, bytes));
            }
            ba::Action::Bar {
                session,
                start_sequence,
            } => {
                let tid = usize::from(session.tid());
                let mut ready = Vec::new();
                if let Some(agreement) = &mut self.agreements[tid] {
                    let _ = agreement.bar(start_sequence, |f| ready.push(f));
                }
                for frame in ready {
                    self.deliver(frame);
                }
            }
            ba::Action::Tx(_) | ba::Action::None => {}
        }
    }

    fn release_expired(&mut self, now: u64) {
        let mut ready = Vec::new();
        for agreement in self.agreements.iter_mut().flatten() {
            let _ = agreement.poll(now as u32, |f| ready.push(f));
        }
        for frame in ready {
            self.deliver(frame);
        }
    }

    fn poll_monitor(&mut self, now: u64) -> Result<(), Error> {
        let (Some(context), Some(monitor)) = (self.context.clone(), &mut self.monitor) else {
            return Ok(());
        };
        if self.left || self.station.phase() != Peering::Associated {
            return Ok(());
        }
        if self.hop.is_some() {
            monitor.restart(now);
            return Ok(());
        }
        match monitor.poll(now) {
            MonitorStep::Wait => Ok(()),
            MonitorStep::Lost => {
                self.events.push_back(keeper::Event::ConnectionLost);
                let action = self.station.disconnect().map_err(Error::Station)?;
                self.act(action);
                Ok(())
            }
            MonitorStep::Probe => {
                let mut nullfunc = alloc::vec![0u8; 24];
                nullfunc[..2].copy_from_slice(&[0x48, 0x01]);
                nullfunc[4..10].copy_from_slice(&context.bssid().0);
                nullfunc[10..16].copy_from_slice(&self.address.0);
                nullfunc[16..22].copy_from_slice(&context.bssid().0);
                let rate = lowest_hw_rate(
                    context.channel().band,
                    Some(context.negotiated().legacy.basic),
                );
                let meta = TxMeta::data(MAC_ID, 0, rate, true, false);
                if let Some(seq) =
                    Self::hardware(self.device.transmit(TxQueue::DataAch0, meta, &nullfunc))?
                {
                    self.pending_probe_seq = Some(seq);
                }
                Ok(())
            }
        }
    }

    fn operate(&mut self) -> Result<(), Error> {
        let now = self.clock.now_us();
        self.take_incoming(now)?;
        self.walk(now)?;
        self.release_expired(now);
        let mut policy = Admitted(&self.channels);
        if !self.left
            && let Some(action) = self
                .station
                .poll(now, &mut policy)
                .map_err(Error::Station)?
        {
            self.act(action);
        }
        if !self.left && self.station.phase() == Peering::ExternalAuthenticating {
            let mut policy = Admitted(&self.channels);
            if let Some(bytes) = self
                .station
                .external_retransmission(now, &mut policy)
                .map_err(Error::Station)?
            {
                self.outbox.push_back((None, bytes));
            }
        }
        self.poll_monitor(now)?;
        self.send_management()?;
        self.send_data()
    }
}

impl<D: Device> Link for Rtw89Station<D> {
    fn mac(&self) -> Mac {
        self.address
    }

    fn carrier(&mut self) -> bool {
        self.port_open
    }

    fn carrier_wait_us(&self) -> u64 {
        WIFI_CARRIER_WAIT_US
    }

    fn signals(&self) -> bool {
        self.port_open && self.device.signals()
    }

    fn due_us(&self) -> Option<u64> {
        self.signals()
            .then(|| self.clock.now_us().saturating_add(TIMER_TICK_US))
    }

    fn transmit(&mut self, frame: &[u8]) -> Result<(), LinkError> {
        if !self.port_open {
            return Err(LinkError::NoCarrier);
        }
        self.send_ethernet(frame, TxClass::Data)
            .map_err(|error| LinkError::Adapter(format!("{error}")))
    }

    fn receive(&mut self) -> Result<Option<Vec<u8>>, LinkError> {
        Ok(self.received.pop_front())
    }

    fn diagnostic(&mut self) -> Option<String> {
        Some(self.diagnostics.format_line())
    }
}

impl<D: Device> Radio for Rtw89Station<D> {
    type Handle = usize;
    type Profile = ();
    type Management = Arc<ManagementKey>;
    type Error = Error;

    const NAME: &'static str = "rtw89";
    const LISTEN_INTERVAL: u16 = 5;

    fn deferred(error: &Error) -> bool {
        matches!(error, Error::Pending)
    }

    fn service(&mut self) -> Result<(), Error> {
        self.operate()
    }

    fn take_event(&mut self) -> Option<keeper::Event> {
        self.events.pop_front()
    }

    fn stage(&self) -> Stage {
        if self.left {
            Stage::NeedsDrain
        } else if self.scanned.is_some() {
            Stage::Scanned
        } else if self.admitted.is_some() {
            Stage::Admitted
        } else if self.hop.is_none() && self.station.phase() == Peering::Idle {
            Stage::Idle
        } else {
            Stage::Busy
        }
    }

    fn station(&self) -> &Station {
        &self.station
    }

    fn channels(&self, band: Band) -> Vec<(Channel, u32)> {
        self.channels
            .iter()
            .filter(|(channel, _)| channel.band == band)
            .copied()
            .collect()
    }

    fn probes(&self, channel: Channel) -> bool {
        self.channels
            .iter()
            .any(|&(known, flags)| known == channel && flags & NO_IR == 0)
    }

    fn supported_channels(&self, band: Band) -> &'static [u8] {
        match band {
            Band::Ghz2 => &SUPPORTED_2GHZ,
            Band::Ghz5 => &SUPPORTED_5GHZ,
            Band::Ghz6 => &[],
        }
    }

    fn regulated_power_dbm(&self, frequency_mhz: u16) -> i32 {
        self.country.channel(frequency_mhz).max_reg_dbm
    }

    fn advertisement(&self, band: Band) -> Result<Advertisement, Error> {
        let mut elements = rate_elements(band).to_vec();
        elements.extend_from_slice(&capability_elements());
        elements.extend_from_slice(&WMM_ELEMENT);
        let capabilities = Capabilities::parse(band, Role::Station, &elements)
            .map_err(|_| Error::Refused("advertisement"))?;
        Ok(Advertisement {
            capabilities,
            elements,
            he_source_maps: [McsMaps {
                rx: 0xffff,
                tx: 0xffff,
            }; 3],
            multi_link: Some(false),
        })
    }

    fn profile(&self, _: Peer) -> Result<(), Error> {
        Ok(())
    }

    fn begin_scan(&mut self, request: scan::Request, budget_us: u64) -> Result<(), Error> {
        let now = self.clock.now_us();
        self.observed
            .retain(|heard| now.saturating_sub(heard.at) < BSS_EXPIRY_US);
        let channels = request.channels().to_vec();
        let mut policy = Admitted(&self.channels);
        let ticket = self
            .scanner
            .begin(request, now, budget_us, &mut policy)
            .map_err(Error::Scan)?;
        self.scanner
            .validate_submission(ticket, now, &mut policy)
            .map_err(Error::Scan)?;
        self.scanner.submitted(ticket).map_err(Error::Scan)?;
        Self::hardware(self.device.set_rx_filter(false))?;
        self.hop = Some(Hop {
            ticket,
            channels,
            next: 0,
            leaves_at: now,
        });
        Ok(())
    }

    unsafe fn retire_scan(&mut self) -> Result<(), Error> {
        let ticket = self.scanned.take().ok_or(Error::Refused("scan"))?;
        self.scanner
            .retire(ticket, Retirement::Confirmed)
            .map_err(Error::Scan)?;
        Ok(())
    }

    fn six_ghz_scan(
        &self,
        _: &scan::Request,
        _: scan::six_ghz::Options,
    ) -> Result<Option<scan::Request>, Error> {
        Ok(None)
    }

    fn bss(&self) -> Vec<(usize, &Bss)> {
        self.observed
            .iter()
            .enumerate()
            .map(|(handle, heard)| (handle, heard.observation.bss()))
            .collect()
    }

    fn observation(&self, handle: usize) -> Result<Arc<NativeBssObservation>, Error> {
        self.observed(handle)
    }

    fn join(&mut self, handle: usize, join: Join, _: ()) -> Result<(), Error> {
        let observed = self.observed(handle)?;
        let bss = observed.bss().clone();
        self.approach(&bss)?;
        let now = self.clock.now_us();
        self.management_cipher = join.request.pmf().map(|pmf| pmf.management());
        let mut policy = Admitted(&self.channels);
        let action = if join.request.pmf().is_some() {
            self.station
                .begin_modern_pmf(join, observed, now, &mut policy)
        } else {
            self.station
                .begin_modern(join, observed.bss().clone(), now, &mut policy)
        }
        .map_err(Error::Station)?;
        self.act(action);
        Ok(())
    }

    fn begin_external_authentication(
        &mut self,
        handle: usize,
        _: (),
        multi_link: Option<Affiliation>,
        budget_us: u64,
    ) -> Result<Arc<external::Session>, Error> {
        let observed = self.observed(handle)?;
        let bss = observed.bss().clone();
        self.approach(&bss)?;
        let now = self.clock.now_us();
        let mut policy = Admitted(&self.channels);
        self.station
            .begin_external_authentication(
                external::Peer {
                    bssid: bss.bssid,
                    channel: bss.channel,
                    ssid: bss.ssid.clone().unwrap_or_default(),
                    multi_link,
                },
                now,
                budget_us,
                &mut policy,
            )
            .map_err(Error::Station)
    }

    fn begin_six_ghz_external_authentication(
        &mut self,
        _: usize,
        _: Selection,
        _: (),
        _: Option<Affiliation>,
        _: u64,
    ) -> Result<Arc<external::Session>, Error> {
        Err(Error::Unsupported("6 GHz on RTL8852BE-VT"))
    }

    fn transmit_external_authentication(
        &mut self,
        session: &external::Session,
        frame: external::Frame<'_>,
    ) -> Result<(), Error> {
        let now = self.clock.now_us();
        let mut policy = Admitted(&self.channels);
        let bytes = self
            .station
            .external_authentication_transmit(session, frame, now, &mut policy)
            .map_err(Error::Station)?;
        self.outbox.push_back((None, bytes));
        Ok(())
    }

    fn associate_external(
        &mut self,
        session: &external::Session,
        handle: usize,
        join: Join,
    ) -> Result<(), Error> {
        let observed = self.observed(handle)?;
        let now = self.clock.now_us();
        self.management_cipher = join.request.pmf().map(|pmf| pmf.management());
        let mut policy = Admitted(&self.channels);
        let action = self
            .station
            .associate_external_pmf(session, join, observed, now, &mut policy)
            .map_err(Error::Station)?;
        self.act(action);
        Ok(())
    }

    fn configure(&mut self) -> Result<(), Error> {
        let (ticket, context) = self
            .admitted
            .take()
            .ok_or(Error::Refused("configuration"))?;
        let chan = context.channel();
        let eirp_mbm = self.eirp_mbm(chan.frequency_mhz);
        Self::hardware(self.device.tune(chan, false, eirp_mbm))?;
        self.tuned = Some(chan);

        let cap = context.beacon().capabilities;
        self.capabilities = cap;
        let slot = short_slot(chan.band, cap);
        if let Some(wmm) = &context.negotiated().wmm {
            self.edca_count = Some(wmm.parameter_set_count);
            Self::hardware(
                self.device
                    .set_edca(&wmm.access_categories, chan.band, slot),
            )?;
        }

        let lowest = lowest_hw_rate(chan.band, Some(context.negotiated().legacy.basic));
        Self::hardware(self.device.configure_vif(VifConfig {
            bssid: context.bssid(),
            aid: context.response().aid & 0x07ff,
            linked: true,
            lowest_rate: lowest,
            beacon_interval: context.beacon().beacon_interval,
            dtim_period: context.dtim_period(),
        }))?;

        let now = self.clock.now_us();
        self.monitor = Some(Monitor::new(context.beacon().beacon_interval, now));
        self.context = Some(context.clone());
        self.station
            .complete_configuration(ticket, Completion::Accepted, now)
            .map_err(Error::Station)?;
        if context.negotiated().ht.is_some() {
            self.station
                .configure_rx_block_ack(RECEIVE_WINDOW, true)
                .map_err(|_| Error::Refused("Block Ack limits"))?;
        }
        Ok(())
    }

    fn send_control(&mut self, ethernet: &[u8], key: Option<KeyIdentity>) -> Result<(), Error> {
        let class = key.map_or(TxClass::ControlPortPlaintext, TxClass::ControlPortProtected);
        self.send_ethernet(ethernet, class)
    }

    fn install_key(
        &mut self,
        pairwise: bool,
        index: u8,
        material: &[u8],
        receive: ReplaySeed,
    ) -> Result<KeyIdentity, Error> {
        let key_bytes: [u8; 16] = material
            .try_into()
            .map_err(|_| Error::Unsupported("non-CCMP-128 key on RTL8852BE-VT"))?;
        let peer = self
            .station
            .pairwise_peer()
            .ok_or(Error::Refused("no peer"))?;
        let scope = if pairwise {
            KeyScope::Pairwise(peer)
        } else {
            KeyScope::Group(peer)
        };
        let transmit = if pairwise {
            TransmitSeed::host(PacketNumber::new(0).ok_or(Error::Refused("packet number"))?)
        } else {
            TransmitSeed::RECEIVE_ONLY
        };
        // SAFETY: monotonically increasing host SW crypto slot id; hardware crypto is disabled.
        let mut slot = unsafe { KeySlot::new(self.next_slot) }.map_err(Error::Key)?;
        self.next_slot = self.next_slot.wrapping_add(1);
        let ticket = slot
            .begin_install(index, Cipher::Ccmp128, &key_bytes, receive, scope, transmit)
            .map_err(Error::Key)?;
        let identity = ticket.identity();
        // Software CCMP owns encryption/decryption; no hardware SEC CAM write required.
        slot.complete_install(ticket, InstallOutcome::Accepted)
            .map_err(Error::Key)?;
        self.keys
            .retain(|k| !(k.pairwise == pairwise && k.index == index));
        self.keys.push(Key {
            slot,
            pairwise,
            index,
            material: Zeroizing::new(key_bytes),
        });
        Ok(identity)
    }

    fn install_link_key(&mut self, _: u8, _: u8, _: &[u8], _: ReplaySeed) -> Result<(), Error> {
        Err(Error::Unsupported("MLO on RTL8852BE-VT"))
    }

    unsafe fn install_management_key(
        &mut self,
        _: u64,
        index: u8,
        material: &[u8],
        receive: PacketNumber,
    ) -> Result<Arc<ManagementKey>, Error> {
        let cipher = self
            .management_cipher
            .ok_or(Error::Refused("no management cipher"))?;
        let gtk = self
            .keys
            .iter()
            .rev()
            .find(|k| !k.pairwise)
            .and_then(|k| k.slot.installed())
            .ok_or(Error::Pending)?;
        self.integrity = Some(
            BipKey::new(gtk, cipher, index, material, receive)
                .map_err(|_| Error::Refused("the IGTK"))?,
        );
        Ok(Arc::new(ManagementKey))
    }

    unsafe fn rotate_management_key(
        &mut self,
        _: &Arc<ManagementKey>,
        index: u8,
        material: &[u8],
        receive: PacketNumber,
    ) -> Result<Arc<ManagementKey>, Error> {
        // SAFETY: forwarded from Keeper's management-key rotation contract.
        unsafe { self.install_management_key(0, index, material, receive) }
    }

    fn authorize_port(&mut self, epoch: u64) -> Result<(), Error> {
        let context = self.context.clone().ok_or(Error::Refused("no context"))?;
        let ptk = self
            .keys
            .iter()
            .find(|k| k.pairwise)
            .ok_or(Error::Refused("no pairwise key"))?;
        let gtk = self
            .keys
            .iter()
            .rev()
            .find(|k| !k.pairwise)
            .ok_or(Error::Refused("no group key"))?;
        let links = [(&ptk.slot, &gtk.slot)];
        if self.station.requires_protected_management() {
            self.station
                .authorize_protected_port(&context, epoch, &links)
        } else {
            self.station.authorize_port(epoch, &links)
        }
        .map_err(Error::Station)?;
        self.port_open = true;
        Ok(())
    }

    fn deauthenticate(&mut self, reason: u16) -> Result<(), Error> {
        if self.left || self.station.phase() == Peering::Idle {
            return Ok(());
        }
        if let Ok((local, ap)) = self.station.addresses() {
            let protected = self.station.protected_port_authorized();
            let bytes = build_mgmt_frame(local, ap, 0xc0, protected, &reason.to_le_bytes());
            self.outbox.push_back((None, bytes));
            self.send_management()?;
        }
        let action = self.station.disconnect().map_err(Error::Station)?;
        self.act(action);
        Ok(())
    }

    unsafe fn retire_peer(&mut self) -> Result<(), Error> {
        if let Some(ticket) = self.departing {
            self.station
                .complete_removal(ticket, Completion::Accepted)
                .map_err(Error::Station)?;
        }
        self.clear()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wifi::{
        intel::policy::tests::regdb,
        network::Secret,
        realtek::ccmp as mgmt_ccmp,
        supplicant::tests::Authenticator,
    };
    use alloc::{rc::Rc, vec};
    use core::cell::RefCell;
    use stela_driver_base::entropy::EntropyError;

    const CLOCK: Clock = Clock {
        ticks_per_microsecond: 1,
    };
    const LOCAL: Mac = Mac([0x02, 0x12, 0x34, 0x56, 0x78, 0x9a]);
    const AP: Mac = Mac([0x02, 0x20, 0x30, 0x40, 0x50, 0x60]);
    const SSID: &[u8] = b"stela-8852bt";
    /// Regulatory rules allowing 2.4 GHz (ch 1..11) and 5 GHz (UNII-1..4) at 20 dBm.
    const US_RULES: [(u32, u32, u8, u16); 2] = [
        (2_402_000, 2_472_000, 0, 2000),
        (5_170_000, 5_835_000, 0, 2000),
    ];
    /// RSN IE: CCMP-128 group, CCMP-128 pairwise, WPA2-PSK (AKM 2), MFPC=0.
    const RSN_WPA2: [u8; 22] = [
        48, 20, 1, 0, 0, 0x0f, 0xac, 4, 1, 0, 0, 0x0f, 0xac, 4, 1, 0, 0, 0x0f, 0xac, 2, 0, 0,
    ];
    /// 20 MHz 1SS HT Capabilities + HT Operation on channel 6.
    const HT_CH6: [u8; 52] = [
        45, 26, 0x2c, 0x01, 0x17, 0xff, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 61, 22, 6, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    ];
    const WMM_AP: [u8; 26] = [
        221, 24, 0, 0x50, 0xf2, 2, 1, 1, 0, 0, 3, 0xa4, 0, 0, 0x27, 0xa4, 0, 0, 0x42, 0x43, 0x5e,
        0, 0x62, 0x32, 0x2f, 0,
    ];

    fn us_country() -> Country {
        regdb(&[(*b"US", &US_RULES)]).select(*b"US").unwrap()
    }

    #[derive(Default)]
    struct FixedEntropy(AtomicU8);

    impl Entropy for FixedEntropy {
        fn fill(&self, bytes: &mut [u8]) -> Result<(), EntropyError> {
            bytes.fill(0x5a + self.0.fetch_add(1, Ordering::Relaxed));
            Ok(())
        }
    }

    #[derive(Default)]
    struct MockAir {
        tuned: Vec<(u16, bool, i32)>,
        vifs: Vec<VifConfig>,
        edca_calls: usize,
        tx_frames: Vec<(TxQueue, TxMeta, Vec<u8>)>,
        incoming: VecDeque<Incoming>,
        next_seq: u16,
        diagnostics: Arc<Diagnostics>,
    }

    #[derive(Clone)]
    struct MockDevice(Rc<RefCell<MockAir>>);

    impl Device for MockDevice {
        fn tune(&mut self, channel: Channel, scanning: bool, eirp_mbm: i32) -> Result<(), String> {
            let mut air = self.0.borrow_mut();
            air.tuned.push((channel.number, scanning, eirp_mbm));
            air.diagnostics
                .channel
                .store(channel.number as u8, Ordering::Relaxed);
            Ok(())
        }

        fn transmit(
            &mut self,
            queue: TxQueue,
            meta: TxMeta,
            mpdu: &[u8],
        ) -> Result<Option<u16>, String> {
            let mut air = self.0.borrow_mut();
            let seq = air.next_seq % 24;
            air.next_seq = air.next_seq.wrapping_add(1);
            air.tx_frames.push((queue, meta, mpdu.to_vec()));
            air.incoming.push_back(Incoming::TxComplete(TxCompletion {
                queue: Some(queue),
                seq,
                mac_id: meta.mac_id,
                status: TxStatus::Done,
                polluted: false,
            }));
            match queue {
                TxQueue::DataAch0 => air.diagnostics.tx_data.fetch_add(1, Ordering::Relaxed),
                TxQueue::MgmtCh8 => air.diagnostics.tx_mgmt.fetch_add(1, Ordering::Relaxed),
            };
            air.diagnostics.rpq_done.fetch_add(1, Ordering::Relaxed);
            Ok(Some(seq))
        }

        fn poll(&mut self, sink: &mut dyn FnMut(Incoming)) -> Result<(), String> {
            let mut air = self.0.borrow_mut();
            while let Some(item) = air.incoming.pop_front() {
                if matches!(item, Incoming::Frame(_)) {
                    air.diagnostics.rx_wifi.fetch_add(1, Ordering::Relaxed);
                }
                sink(item);
            }
            Ok(())
        }

        fn configure_vif(&mut self, config: VifConfig) -> Result<(), String> {
            self.0.borrow_mut().vifs.push(config);
            Ok(())
        }

        fn set_rx_filter(&mut self, _: bool) -> Result<(), String> {
            Ok(())
        }

        fn set_edca(&mut self, _: &[AccessCategory; 4], _: Band, _: bool) -> Result<(), String> {
            self.0.borrow_mut().edca_calls += 1;
            Ok(())
        }

        fn set_ba_cam(&mut self, _: u8, _: u16, _: bool) -> Result<(), String> {
            Ok(())
        }

        fn diagnostics(&self) -> Arc<Diagnostics> {
            self.0.borrow().diagnostics.clone()
        }
    }

    fn make_beacon(channel: u8) -> Vec<u8> {
        let mut frame = vec![0u8; 24];
        frame[..2].copy_from_slice(&0x80u16.to_le_bytes());
        frame[4..10].fill(0xff);
        frame[10..16].copy_from_slice(&AP.0);
        frame[16..22].copy_from_slice(&AP.0);
        // Timestamp (8), beacon interval (100 TU), capabilities (ESS + Privacy + ShortSlot).
        frame.extend_from_slice(&[0; 8]);
        frame.extend_from_slice(&100u16.to_le_bytes());
        frame.extend_from_slice(&0x0411u16.to_le_bytes());
        frame.extend_from_slice(&[0, SSID.len() as u8]);
        frame.extend_from_slice(SSID);
        frame.extend_from_slice(&[1, 8, 0x82, 0x84, 0x8b, 0x96, 12, 18, 24, 36]);
        frame.extend_from_slice(&[50, 4, 48, 72, 96, 108]);
        frame.extend_from_slice(&[3, 1, channel, 5, 4, 0, 2, 0, 0]);
        frame.extend_from_slice(&RSN_WPA2);
        frame.extend_from_slice(&HT_CH6);
        frame.extend_from_slice(&WMM_AP);
        frame
    }

    fn make_ap_mgmt(subtype: u16, body: &[u8]) -> Vec<u8> {
        let mut frame = vec![0u8; 24];
        frame[..2].copy_from_slice(&subtype.to_le_bytes());
        frame[4..10].copy_from_slice(&LOCAL.0);
        frame[10..16].copy_from_slice(&AP.0);
        frame[16..22].copy_from_slice(&AP.0);
        frame.extend_from_slice(body);
        frame
    }

    fn make_from_ds_data(
        dst: Mac,
        src: Mac,
        seq: u16,
        ethertype: u16,
        payload: &[u8],
        qos: Option<u8>,
    ) -> Vec<u8> {
        let mut frame = vec![0u8; if qos.is_some() { 26 } else { 24 }];
        let fc: u16 = if qos.is_some() { 0x0288 } else { 0x0208 };
        frame[..2].copy_from_slice(&fc.to_le_bytes());
        frame[4..10].copy_from_slice(&dst.0);
        frame[10..16].copy_from_slice(&AP.0);
        frame[16..22].copy_from_slice(&src.0);
        frame[22..24].copy_from_slice(&(seq << 4).to_le_bytes());
        if let Some(tid) = qos {
            frame[24] = tid;
        }
        frame.extend_from_slice(&[0xaa, 0xaa, 3, 0, 0, 0]);
        frame.extend_from_slice(&ethertype.to_be_bytes());
        frame.extend_from_slice(payload);
        frame
    }

    fn extract_eapol(frame: &[u8]) -> Option<&[u8]> {
        if frame.first()? & 0x0c != 0x08 {
            return None;
        }
        let hdr_len = mpdu_header_len(frame)?;
        let off = hdr_len + if frame[1] & 0x40 != 0 { CCMP_IV_LEN } else { 0 };
        (frame.get(off + 6..off + 8)? == [0x88, 0x8e]).then(|| &frame[off + 8..])
    }

    #[test]
    fn sw_ccmp_matches_ieee80211i_data_vector_qos_roundtrip_and_mgmt_seal() {
        // IEEE 802.11i standard CCMP-128 vector (non-QoS data frame).
        let key = [
            0xc9, 0x7c, 0x1f, 0x67, 0xce, 0x37, 0x11, 0x85, 0x51, 0x4a, 0x8a, 0x19, 0xf2, 0xbd,
            0xd5, 0x2f,
        ];
        let header = [
            0x08, 0x48, 0x00, 0x00, 0x0f, 0xd2, 0xe1, 0x28, 0xa5, 0x7c, 0x50, 0x30, 0xf1, 0x84,
            0x44, 0x08, 0xab, 0xae, 0xa5, 0xb8, 0xfc, 0xba, 0x80, 0x33,
        ];
        let pn = PacketNumber::new(0x0000_b503_9776_e70c).unwrap();
        let iv = [0x0c, 0xe7, 0x00, 0x20, 0x76, 0x97, 0x03, 0xb5];
        let body = [
            0xf8, 0xba, 0x1a, 0x55, 0xd0, 0x2f, 0x85, 0xae, 0x96, 0x7b, 0xb6, 0x2f, 0xb6, 0xcd,
            0xa8, 0xeb, 0x7e, 0x78, 0xa0, 0x50,
        ];
        let expected_sealed = [
            0xf3, 0xd0, 0xa2, 0xfe, 0x9a, 0x3d, 0xbf, 0x23, 0x42, 0xa6, 0x43, 0xe4, 0x32, 0x46,
            0xe8, 0x0c, 0x3c, 0x04, 0xd0, 0x19, 0x78, 0x45, 0xce, 0x0b, 0x16, 0xf9, 0x76, 0x23,
        ];
        let sealed = ccmp_seal(&key, &header, &iv, pn, &body).unwrap();
        assert_eq!(&sealed[32..], &expected_sealed);
        let opened = ccmp_open(&key, &sealed, pn).unwrap();
        assert_eq!(&opened[32..32 + body.len()], &body);
        assert_eq!(&opened[32 + body.len()..], &[0u8; 8]);

        // QoS data frame (26-byte header, TID 5) round-trip + tamper rejection.
        let mut qos_hdr = [0u8; 26];
        qos_hdr[..2].copy_from_slice(&0x4188u16.to_le_bytes());
        qos_hdr[4..10].copy_from_slice(&AP.0);
        qos_hdr[10..16].copy_from_slice(&LOCAL.0);
        qos_hdr[16..22].copy_from_slice(&AP.0);
        qos_hdr[24] = 5;
        let qos_pn = PacketNumber::new(42).unwrap();
        let qos_iv = [42, 0, 0, 0x20, 0, 0, 0, 0];
        let mut qos_sealed = ccmp_seal(&key, &qos_hdr, &qos_iv, qos_pn, b"hello-rtw89").unwrap();
        assert_eq!(
            &ccmp_open(&key, &qos_sealed, qos_pn).unwrap()[34..45],
            b"hello-rtw89"
        );
        qos_sealed[35] ^= 1;
        assert!(ccmp_open(&key, &qos_sealed, qos_pn).is_none());

        // Management frame seal matches `realtek::ccmp::seal` byte-for-byte.
        let mut mgmt_hdr = [0u8; 24];
        mgmt_hdr[..2].copy_from_slice(&0x40d0u16.to_le_bytes());
        mgmt_hdr[10..16].copy_from_slice(&LOCAL.0);
        assert_eq!(
            ccmp_seal(&key, &mgmt_hdr, &qos_iv, qos_pn, &[8, 0, 1, 2]).unwrap(),
            mgmt_ccmp::seal(&key, &mgmt_hdr, &qos_iv, qos_pn, &[8, 0, 1, 2])
        );
    }

    #[test]
    fn ppdu_rssi_and_edca_parameter_encoding_match_hardware_formats() {
        // MAC info (8B) + 1 user (4B) + 4B align = 16B, then 8B phy_sts_hdr.
        let mut ppdu = vec![0u8; 24];
        ppdu[0..4].copy_from_slice(&1u32.to_le_bytes()); // usr_num = 1, rx_cnt_vld = 0
        // phy_sts_hdr w0: valid (bit 7), rssi_avg = 120 (-50 dBm)
        let w0 = (1u32 << 7) | (120u32 << 24);
        // phy_sts_hdr w1: path A = 130 (-45 dBm), path B = 120 (-50 dBm)
        let w1 = 130u32 | (120u32 << 8);
        ppdu[16..20].copy_from_slice(&w0.to_le_bytes());
        ppdu[20..24].copy_from_slice(&w1.to_le_bytes());
        assert_eq!(parse_ppdu_rssi_dbm(&ppdu, true), Some(-45));
        assert_eq!(parse_ppdu_rssi_dbm(&ppdu[16..], false), Some(-45));

        let ac = AccessCategory {
            aci: 0,
            admission_control: false,
            aifsn: 3,
            ecw_min: 4,
            ecw_max: 10,
            txop_32us: 94,
        };
        assert_eq!(
            encode_edca_param(&ac, Band::Ghz5, true),
            (94 << 16) | 0xa400 | 43
        );
        assert_eq!(encode_edca_param(&ac, Band::Ghz2, false) & 0xff, 70);
    }

    #[test]
    fn keeper_scans_associates_and_completes_wpa2_four_way_handshake() {
        core::mem::forget(crate::test_clock::virtualize());
        let air = Rc::new(RefCell::new(MockAir::default()));
        let station = Rtw89Station::new(MockDevice(air.clone()), LOCAL, us_country(), CLOCK)
            .unwrap();
        let pmk = Zeroizing::new([0x33u8; 32]);
        let network = Network {
            ssid: SSID.to_vec(),
            secret: Secret::Psk(pmk.clone()),
            country: Some(*b"US"),
        };
        let mut wifi = station.keep(network, Arc::new(FixedEntropy::default()));

        assert_eq!(wifi.mac(), LOCAL);
        assert!(!wifi.carrier());
        assert_eq!(wifi.carrier_wait_us(), WIFI_CARRIER_WAIT_US);

        let security =
            crate::wifi::connection::security::Security::select(&RSN_WPA2, false).unwrap();
        let mut auth =
            Authenticator::between(security.suites(), pmk, AP, LOCAL, security.element());
        let mut responded_tx = 0usize;
        let mut injected_beacon = false;
        let mut handshake_step = 0u8;

        for _ in 0..4_000 {
            let up = wifi.carrier();
            {
                let mut a = air.borrow_mut();
                if !injected_beacon && a.tuned.iter().any(|&(ch, scan, _)| ch == 6 && scan) {
                    injected_beacon = true;
                    a.incoming.push_back(Incoming::Frame(Received {
                        bytes: make_beacon(6),
                        signal_dbm: Some(-42),
                        data_rate: RTW89_HW_RATE_OFDM6,
                    }));
                }
                while responded_tx < a.tx_frames.len() {
                    let (queue, _meta, frame) = a.tx_frames[responded_tx].clone();
                    responded_tx += 1;
                    if queue == TxQueue::MgmtCh8 {
                        match frame[0] & 0xfc {
                            0xb0 => a.incoming.push_back(Incoming::Frame(Received {
                                bytes: make_ap_mgmt(0xb0, &[0, 0, 2, 0, 0, 0]),
                                signal_dbm: Some(-42),
                                data_rate: RTW89_HW_RATE_OFDM6,
                            })),
                            0x00 => {
                                let mut body = vec![0x11, 0x04, 0, 0, 1, 0xc0];
                                body.extend_from_slice(&[
                                    1, 8, 0x82, 0x84, 0x8b, 0x96, 12, 18, 24, 36,
                                ]);
                                body.extend_from_slice(&[50, 4, 48, 72, 96, 108]);
                                body.extend_from_slice(&HT_CH6);
                                body.extend_from_slice(&WMM_AP);
                                a.incoming.push_back(Incoming::Frame(Received {
                                    bytes: make_ap_mgmt(0x10, &body),
                                    signal_dbm: Some(-42),
                                    data_rate: RTW89_HW_RATE_OFDM6,
                                }));
                            }
                            _ => {}
                        }
                    } else if queue == TxQueue::DataAch0
                        && let Some(eapol) = extract_eapol(&frame)
                    {
                        if handshake_step == 1 {
                            auth.message_2(eapol);
                            let msg3 = auth.message_3(&RSN_WPA2);
                            a.incoming.push_back(Incoming::Frame(Received {
                                bytes: make_from_ds_data(LOCAL, AP, 1, 0x888e, &msg3, Some(7)),
                                signal_dbm: Some(-42),
                                data_rate: RTW89_HW_RATE_OFDM6,
                            }));
                            handshake_step = 2;
                        } else if handshake_step == 2 {
                            auth.signed_reply(eapol, 0x0308);
                            handshake_step = 3;
                        }
                    }
                }
                if handshake_step == 0 && a.vifs.iter().any(|v| v.linked) {
                    let msg1 = auth.message_1();
                    a.incoming.push_back(Incoming::Frame(Received {
                        bytes: make_from_ds_data(LOCAL, AP, 0, 0x888e, &msg1, Some(7)),
                        signal_dbm: Some(-42),
                        data_rate: RTW89_HW_RATE_OFDM6,
                    }));
                    handshake_step = 1;
                }
            }
            if up && handshake_step == 3 {
                break;
            }
            crate::test_clock::advance(CLOCK, 5_000);
        }

        assert!(wifi.carrier(), "Keeper must bring carrier up after 4-way handshake");
        assert_eq!(handshake_step, 3);
        assert!(wifi.diagnostic().unwrap().contains("rtw89"));
    }

    #[test]
    fn radio_advertisement_channels_and_sw_ccmp_tx_rx_work_end_to_end() {
        let air = Rc::new(RefCell::new(MockAir::default()));
        let mut radio =
            Rtw89Station::new(MockDevice(air.clone()), LOCAL, us_country(), CLOCK).unwrap();

        // Both 2.4 GHz and 5 GHz channels are populated and 20 MHz HT advertisement parses.
        assert!(!radio.channels(Band::Ghz2).is_empty());
        assert!(!radio.channels(Band::Ghz5).is_empty());
        assert!(radio.channels(Band::Ghz6).is_empty());
        let adv2 = radio.advertisement(Band::Ghz2).unwrap();
        let adv5 = radio.advertisement(Band::Ghz5).unwrap();
        assert_eq!(adv2.multi_link, Some(false));
        assert_eq!(adv5.multi_link, Some(false));
        assert!(adv2.capabilities.ht().is_some());
        assert!(adv5.capabilities.ht().is_some());
        assert!(adv5.capabilities.vht().is_none());

        // Scan on channel 6, observe beacon, and retire scan.
        let ch6 = radio
            .channels(Band::Ghz2)
            .into_iter()
            .find(|(c, _)| c.number == 6)
            .unwrap()
            .0;
        let req = scan::Request::new(vec![ch6], vec![Vec::new()], Vec::new()).unwrap();
        radio.begin_scan(req, 5_000_000).unwrap();
        radio.service().unwrap();
        air.borrow_mut().incoming.push_back(Incoming::Frame(Received {
            bytes: make_beacon(6),
            signal_dbm: Some(-44),
            data_rate: RTW89_HW_RATE_OFDM6,
        }));
        radio.service().unwrap();
        assert_eq!(radio.bss().len(), 1);
        assert_eq!(radio.bss()[0].1.signal_dbm, Some(-44));
        assert_eq!(radio.bss()[0].1.ssid.as_deref(), Some(SSID));

        // Force scan dwell expiry cleanly to transition to Stage::Scanned and retire.
        if let Some(hop) = &mut radio.hop {
            hop.leaves_at = 0;
        }
        radio.service().unwrap();
        assert_eq!(radio.stage(), Stage::Scanned);
        // SAFETY: scan completed in single-threaded test with no interrupts.
        unsafe { radio.retire_scan() }.unwrap();
        assert_eq!(radio.stage(), Stage::Idle);

        // Build association Join and drive Open Auth -> Assoc -> Configure -> Keys -> Data TX/RX.
        let bss = radio.bss()[0].1.clone();
        let security =
            crate::wifi::connection::security::Security::select_on(Band::Ghz2, &bss.elements, true)
                .unwrap();
        let own_rsn = security.element();
        let elements = crate::wifi::connection::request_elements(
            &crate::wifi::connection::Request {
                ssid: SSID,
                rsn: &own_rsn,
                rsnxe: None,
                mode: crate::wifi::station::phy::Mode::Ht,
                wmm: true,
                spectrum: None,
            },
            &adv2.elements,
        );
        let local_caps = Capabilities::parse(Band::Ghz2, Role::Station, &elements).unwrap();
        let assoc_req = crate::wifi::station::wire::AssociationRequest::new_modern_with_local(
            0x0411,
            5,
            elements,
            local_caps,
            crate::wifi::station::phy::Mode::Ht,
            crate::wifi::station::phy::Width::Mhz20,
        )
        .unwrap();
        let join = Join {
            bssid: AP,
            channel: ch6,
            policy: crate::wifi::station::PortPolicy::Controlled,
            request: assoc_req,
        };
        radio.join(0, join, ()).unwrap();
        radio.service().unwrap(); // Sends Auth Req on CH8

        // Feed Auth Resp -> station sends Assoc Req.
        air.borrow_mut().incoming.push_back(Incoming::Frame(Received {
            bytes: make_ap_mgmt(0xb0, &[0, 0, 2, 0, 0, 0]),
            signal_dbm: Some(-44),
            data_rate: RTW89_HW_RATE_OFDM6,
        }));
        radio.service().unwrap();

        // Feed Assoc Resp -> Stage::Admitted.
        let mut assoc_body = vec![0x11, 0x04, 0, 0, 1, 0xc0];
        assoc_body.extend_from_slice(&[1, 8, 0x82, 0x84, 0x8b, 0x96, 12, 18, 24, 36]);
        assoc_body.extend_from_slice(&[50, 4, 48, 72, 96, 108]);
        assoc_body.extend_from_slice(&HT_CH6);
        assoc_body.extend_from_slice(&WMM_AP);
        air.borrow_mut().incoming.push_back(Incoming::Frame(Received {
            bytes: make_ap_mgmt(0x10, &assoc_body),
            signal_dbm: Some(-44),
            data_rate: RTW89_HW_RATE_OFDM6,
        }));
        radio.service().unwrap();
        assert_eq!(radio.stage(), Stage::Admitted);

        radio.configure().unwrap();
        assert!(air.borrow().vifs.iter().any(|v| v.linked && v.aid == 1));
        assert!(air.borrow().edca_calls >= 1);

        // Install PTK + GTK (SW CCMP-128) and authorize controlled port.
        let ptk = [0x11u8; 16];
        let gtk = [0x22u8; 16];
        let _ptk_id = radio.install_key(true, 0, &ptk, ReplaySeed::ZERO).unwrap();
        let _gtk_id = radio.install_key(false, 1, &gtk, ReplaySeed::ZERO).unwrap();
        let epoch = radio.station().association_epoch().unwrap();
        radio.authorize_port(epoch).unwrap();
        assert!(radio.carrier());

        // Transmit an Ethernet IPv4 frame -> must leave ACH0 encrypted with SW CCMP-128.
        let mut eth_tx = vec![0u8; 60];
        eth_tx[0..6].copy_from_slice(&AP.0);
        eth_tx[6..12].copy_from_slice(&LOCAL.0);
        eth_tx[12..14].copy_from_slice(&0x0800u16.to_be_bytes());
        eth_tx[14..22].copy_from_slice(b"ping-pkt");
        let tx_before = air.borrow().tx_frames.len();
        radio.transmit(&eth_tx).unwrap();
        let (tx_q, _tx_meta, tx_mpdu) = air.borrow().tx_frames[tx_before].clone();
        assert_eq!(tx_q, TxQueue::DataAch0);
        assert_ne!(tx_mpdu[1] & 0x40, 0); // Protected bit set
        let hdr_len = mpdu_header_len(&tx_mpdu).unwrap();
        let (tx_pn, tx_kid) = PacketNumber::from_header(&tx_mpdu[hdr_len..]).unwrap();
        assert_eq!(tx_kid, 0);
        let opened_tx = ccmp_open(&ptk, &tx_mpdu, tx_pn).unwrap();
        assert!(opened_tx[hdr_len + 8..].windows(8).any(|w| w == b"ping-pkt"));

        // Inject a CCMP-128 encrypted unicast FromDS data frame from AP -> must decrypt & deliver.
        let mut rx_plain =
            make_from_ds_data(LOCAL, AP, 2, 0x0800, b"pong-from-ap-payload", Some(0));
        rx_plain[1] |= 0x40; // Protected
        let rx_pn = PacketNumber::new(1).unwrap();
        let rx_iv = [1, 0, 0, 0x20, 0, 0, 0, 0];
        let rx_sealed = ccmp_seal(&ptk, &rx_plain[..26], &rx_iv, rx_pn, &rx_plain[26..]).unwrap();
        air.borrow_mut().incoming.push_back(Incoming::Frame(Received {
            bytes: rx_sealed,
            signal_dbm: Some(-41),
            data_rate: RTW89_HW_RATE_OFDM24,
        }));
        radio.service().unwrap();
        let delivered = radio.receive().unwrap().expect("decrypted Ethernet frame");
        assert_eq!(&delivered[0..6], &LOCAL.0);
        assert_eq!(&delivered[6..12], &AP.0);
        assert_eq!(&delivered[12..14], &0x0800u16.to_be_bytes());
        assert_eq!(&delivered[14..], b"pong-from-ap-payload");

        // Deauthenticate and cleanly retire peer.
        radio.deauthenticate(3).unwrap();
        assert_eq!(radio.stage(), Stage::NeedsDrain);
        // SAFETY: single-threaded test retirement.
        unsafe { radio.retire_peer() }.unwrap();
        assert_eq!(radio.stage(), Stage::Idle);
        assert!(!radio.carrier());
    }
}
