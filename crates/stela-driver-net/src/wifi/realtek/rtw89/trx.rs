// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2024 Realtek Corporation
//! PCIe data-path TXWD page pools (`ACH0` data + `CH8` management), `RPQ` TX
//! release-report reclaiming, and `RXQ` 256-slot receive ring + AX
//! `rxdesc_short`/`rxdesc_long` parsing for Realtek RTL8852BE-VT
//! (`PCI 10EC:B520`), adapted from Linux `v6.14` `rtw89/{pci.c,pci.h,core.c,txrx.h}`.
use super::{
    io::{Error as IoError, Rtw89Io, get_bits32, replace_bits32},
    pci::{
        ACH0_INDEX, CH8_INDEX, DmaBuffer, Error as PciError, PciDma, RING_LEN, RPQ_INDEX,
        RXQ_INDEX, encode_rxbd_32, encode_txbd_32,
    },
    registers::*,
};
use crate::bus::dma::{
    mapping::{Direction, DmaDomain},
    memory::PageSource,
};
use alloc::{sync::Arc, vec::Vec};
use core::sync::atomic::{Ordering, fence};

/// Reusable TXWD + TX payload slots per data/management queue (`24 * 2560 = 61,440 B <= 64 KiB`).
pub const TX_SLOTS_PER_QUEUE: usize = 24;
/// Payload DMA slot size per TX frame (covers max 802.11 MSDU + QoS + CCMP overhead).
pub const TX_PAYLOAD_SLOT_BYTES: usize = 2560;
/// Active byte length of one AX TXWD (`24B body + 24B info + 8B wp + 8B addr_info_32`).
pub const TXWD_TOTAL_LEN: usize =
    TXWD_BODY_LEN + TXWD_INFO_LEN + TXWP_INFO_LEN + TXADDR_INFO_LEN;

/// Size of each `RPQ` release-report DMA buffer (`256 * 256 = 64 KiB`).
pub const RPQ_SLOT_BYTES: usize = 256;
/// Size of each `RXQ` DMA receive segment buffer (`16 * 4096 = 64 KiB` per slab).
pub const RXQ_SLOT_BYTES: usize = 4096;

const RXQ_SLOTS_PER_SLAB: usize = 16;
const RXQ_SLABS: usize = RING_LEN / RXQ_SLOTS_PER_SLAB;
const MAX_RX_PACKET_BYTES: usize = 12_288;
const RXBD_INFO_LEN: usize = 4;
const RXDESC_SHORT_LEN: usize = 16;
const RXDESC_LONG_LEN: usize = 32;
const RPP_ENTRY_LEN: usize = 4;
const FCS_LEN: usize = 4;
const MAX_IN_FLIGHT_TXBD: usize = RING_LEN - RTW89_PCI_MULTITAG;

/// Why a PCIe data-path TX/RX operation failed.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Error {
    Io(IoError),
    Pci(PciError),
    FrameTooLarge(usize),
    EmptyFrame,
    TxQueueFull,
    InvalidHardwareIndex(u32),
    Quarantined,
}

impl From<IoError> for Error {
    fn from(error: IoError) -> Self {
        Self::Io(error)
    }
}

impl From<PciError> for Error {
    fn from(error: PciError) -> Self {
        Self::Pci(error)
    }
}

/// Active RTL8852BE-VT TX DMA queues owned by [`DataRings`].
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TxQueue {
    /// Best-effort 802.11 data queue (`ACH0`, `qsel = BE_0`, `ch_dma = 0`).
    DataAch0,
    /// Band-0 management queue (`CH8`, `qsel = B0_MGMT`, `ch_dma = 8`).
    MgmtCh8,
}

impl TxQueue {
    const fn ring_index(self) -> usize {
        match self {
            Self::DataAch0 => ACH0_INDEX,
            Self::MgmtCh8 => CH8_INDEX,
        }
    }

    const fn ch_dma(self) -> u32 {
        match self {
            Self::DataAch0 => RTW89_DMA_ACH0,
            Self::MgmtCh8 => RTW89_DMA_B0MG,
        }
    }

    const fn qsel(self) -> u32 {
        match self {
            Self::DataAch0 => RTW89_TX_QSEL_BE_0 as u32,
            Self::MgmtCh8 => RTW89_TX_QSEL_B0_MGMT as u32,
        }
    }

    const fn idx_reg(self) -> u32 {
        match self {
            Self::DataAch0 => R_AX_ACH0_TXBD_IDX,
            Self::MgmtCh8 => R_AX_CH8_TXBD_IDX,
        }
    }

    const fn from_qsel(qsel: u8) -> Option<Self> {
        match qsel {
            RTW89_TX_QSEL_BE_0 => Some(Self::DataAch0),
            RTW89_TX_QSEL_B0_MGMT => Some(Self::MgmtCh8),
            _ => None,
        }
    }
}

/// Metadata written into the AX `txwd_body` + `txwd_info` for one transmitted MPDU.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct TxMeta {
    pub mac_id: u8,
    pub port: u8,
    pub sw_seq: u16,
    pub data_rate: u16,
    pub retry_lowest_rate: u16,
    pub use_rate: bool,
    pub dis_data_fb: bool,
    pub is_bmc: bool,
}

impl TxMeta {
    /// Fixed-rate management frame metadata (`CCK 1M` on 2.4 GHz or `OFDM 6M` on 5 GHz).
    pub const fn management(mac_id: u8, data_rate: u16, is_bmc: bool) -> Self {
        Self {
            mac_id,
            port: 0,
            sw_seq: 0,
            data_rate,
            retry_lowest_rate: data_rate,
            use_rate: true,
            dis_data_fb: true,
            is_bmc,
        }
    }

    /// Data frame metadata using firmware rate control or explicit fixed rate.
    pub const fn data(
        mac_id: u8,
        sw_seq: u16,
        data_rate: u16,
        use_rate: bool,
        is_bmc: bool,
    ) -> Self {
        Self {
            mac_id,
            port: 0,
            sw_seq,
            data_rate,
            retry_lowest_rate: data_rate,
            use_rate,
            dis_data_fb: false,
            is_bmc,
        }
    }
}

/// Hardware TX completion status reported inside an `RPQ` release entry.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TxStatus {
    Done,
    RetryLimit,
    LifeTime,
    MacIdDrop,
    Unknown(u8),
}

impl TxStatus {
    const fn from_raw(raw: u8) -> Self {
        match raw {
            0 => Self::Done,
            1 => Self::RetryLimit,
            2 => Self::LifeTime,
            3 => Self::MacIdDrop,
            other => Self::Unknown(other),
        }
    }
}

/// One reclaimed TX completion entry decoded from an `RPQ` release report.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct TxCompletion {
    pub queue: Option<TxQueue>,
    pub seq: u16,
    pub mac_id: u8,
    pub status: TxStatus,
    pub polluted: bool,
}

/// Parsed fields of an AX `rtw89_rxdesc_short` / `rtw89_rxdesc_long`.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct RxDescMeta {
    pub pkt_size: u16,
    pub pkt_type: u8,
    pub long_rxdesc: bool,
    pub mac_info_valid: bool,
    pub data_rate: u16,
    pub bw: u8,
    pub ppdu_cnt: u8,
    pub ppdu_type: u8,
    pub crc32_err: bool,
    pub icv_err: bool,
    pub addr1_match: bool,
    pub sw_dec: bool,
    pub hw_dec: bool,
    pub frame_type: u8,
    pub mac_id: u8,
    pub addr_cam_valid: bool,
    pub offset: usize,
    pub rxd_len: usize,
}

/// One completed packet delivered by [`DataRings::poll_rxq`].
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum RxPacket {
    /// Received 802.11 MPDU (with hardware-appended 4-byte FCS stripped when `len >= 4`).
    Wifi { mpdu: Vec<u8>, meta: RxDescMeta },
    /// Firmware-to-host C2H event payload.
    C2h(Vec<u8>),
    /// PHY PPDU status report payload (RSSI/SNR/channel telemetry).
    PpduStatus { data: Vec<u8>, meta: RxDescMeta },
    /// Any other AX RX report type preserved without fabrication.
    Other { pkt_type: u8, data: Vec<u8> },
}

/// Encode the 64-byte AX TXWD (`txwd_body` + `txwd_info` + `txwp_info` +
/// `txaddr_info_32`) matching `rtw89_core_fill_txdesc` +
/// `rtw89_pci_txwd_submit` on `RTL8852BT`.
pub fn encode_txwd(
    queue: TxQueue,
    meta: TxMeta,
    txwd_seq: u16,
    payload_len: u16,
    payload_iova: u32,
) -> [u8; TXWD_TOTAL_LEN] {
    let mut out = [0u8; TXWD_TOTAL_LEN];

    // txwd_body (24 bytes): dword0, dword2, dword3 (dword1/4/5 are zero for SW crypto AX).
    let mut body0 = replace_bits32(0, RTW89_TXWD_BODY0_CHANNEL_DMA, queue.ch_dma())
        | RTW89_TXWD_BODY0_WD_INFO_EN
        | RTW89_TXWD_BODY0_WD_PAGE;
    if queue == TxQueue::MgmtCh8 {
        body0 = replace_bits32(body0, RTW89_TXWD_BODY0_HW_SSN_SEL, RTW89_MGMT_HW_SSN_SEL);
        body0 = replace_bits32(body0, RTW89_TXWD_BODY0_HW_SSN_MODE, RTW89_MGMT_HW_SEQ_MODE);
    }
    let body2 = (u32::from(payload_len) & TXWD_BODY2_TXPKT_SIZE_MASK)
        | replace_bits32(0, RTW89_TXWD_BODY2_QSEL, queue.qsel())
        | replace_bits32(0, RTW89_TXWD_BODY2_MACID, u32::from(meta.mac_id));
    let body3 = replace_bits32(0, RTW89_TXWD_BODY3_SW_SEQ, u32::from(meta.sw_seq));

    out[0..4].copy_from_slice(&body0.to_le_bytes());
    out[8..12].copy_from_slice(&body2.to_le_bytes());
    out[12..16].copy_from_slice(&body3.to_le_bytes());

    // txwd_info (24 bytes at offset 24): dword0, dword1, dword4 (dword2=0 -> SW crypto).
    let mut info0 = replace_bits32(0, RTW89_TXWD_INFO0_MULTIPORT_ID, u32::from(meta.port))
        | replace_bits32(0, RTW89_TXWD_INFO0_DATA_RATE, u32::from(meta.data_rate));
    if meta.use_rate {
        info0 |= RTW89_TXWD_INFO0_USE_RATE;
    }
    if meta.dis_data_fb {
        info0 |= RTW89_TXWD_INFO0_DISDATAFB;
    }
    let info1 = replace_bits32(
        0,
        RTW89_TXWD_INFO1_DATA_RTY_LOWEST_RATE,
        u32::from(meta.retry_lowest_rate),
    );
    let mut info4 = RTW89_TXWD_INFO4_HW_RTS_EN;
    if !meta.is_bmc {
        info4 |= RTW89_TXWD_INFO4_RTS_EN;
    }

    out[24..28].copy_from_slice(&info0.to_le_bytes());
    out[28..32].copy_from_slice(&info1.to_le_bytes());
    out[40..44].copy_from_slice(&info4.to_le_bytes());

    // txwp_info (8 bytes at offset 48): seq0 = seq | VALID.
    let seq0 = (txwd_seq & 0x7fff) | RTW89_PCI_TXWP_VALID;
    out[48..50].copy_from_slice(&seq0.to_le_bytes());

    // txaddr_info_32 (8 bytes at offset 56): single 32-bit MSDU segment.
    let opt = RTW89_PCI_ADDR_MSDU_LS | RTW89_PCI_ADDR_NUM_ONE;
    out[56..58].copy_from_slice(&payload_len.to_le_bytes());
    out[58..60].copy_from_slice(&opt.to_le_bytes());
    out[60..64].copy_from_slice(&payload_iova.to_le_bytes());
    out
}

/// Parse an AX `rtw89_rxdesc_short` (16 bytes) or `rtw89_rxdesc_long` (32 bytes)
/// starting at `data[data_offset..]`.
pub fn parse_rx_desc(data: &[u8], data_offset: usize) -> Option<RxDescMeta> {
    if data.len() < data_offset.checked_add(RXDESC_SHORT_LEN)? {
        return None;
    }
    let word = |idx: usize| -> u32 {
        let base = data_offset + idx * 4;
        u32::from_le_bytes(data[base..base + 4].try_into().unwrap())
    };
    let dw0 = word(0);
    let dw1 = word(1);
    let dw3 = word(3);

    let long_rxdesc = dw0 & AX_RXD_LONG_RXD != 0;
    let rxd_len = if long_rxdesc {
        if data.len() < data_offset.checked_add(RXDESC_LONG_LEN)? {
            return None;
        }
        RXDESC_LONG_LEN
    } else {
        RXDESC_SHORT_LEN
    };

    let shift_len = (get_bits32(dw0, AX_RXD_SHIFT_MASK) as usize) << 1;
    let drv_info_len = (get_bits32(dw0, AX_RXD_DRV_INFO_SIZE_MASK) as usize) << 3;
    let mut meta = RxDescMeta {
        pkt_size: get_bits32(dw0, AX_RXD_RPKT_LEN_MASK) as u16,
        pkt_type: get_bits32(dw0, AX_RXD_RPKT_TYPE_MASK) as u8,
        long_rxdesc,
        mac_info_valid: dw0 & AX_RXD_MAC_INFO_VLD != 0,
        data_rate: get_bits32(dw1, AX_RXD_RX_DATARATE_MASK) as u16,
        bw: get_bits32(dw1, AX_RXD_BW_MASK) as u8,
        ppdu_cnt: get_bits32(dw1, AX_RXD_PPDU_CNT_MASK) as u8,
        ppdu_type: get_bits32(dw1, AX_RXD_PPDU_TYPE_MASK) as u8,
        crc32_err: dw3 & AX_RXD_CRC32_ERR != 0,
        icv_err: dw3 & AX_RXD_ICV_ERR != 0,
        addr1_match: dw3 & AX_RXD_A1_MATCH != 0,
        sw_dec: dw3 & AX_RXD_SW_DEC != 0,
        hw_dec: dw3 & AX_RXD_HW_DEC != 0,
        frame_type: 0,
        mac_id: 0,
        addr_cam_valid: false,
        offset: data_offset + shift_len + drv_info_len,
        rxd_len,
    };

    if long_rxdesc {
        let dw4 = word(4);
        let dw5 = word(5);
        meta.frame_type = get_bits32(dw4, AX_RXD_TYPE_MASK) as u8;
        meta.addr_cam_valid = dw5 & AX_RXD_ADDR_CAM_VLD != 0;
        meta.mac_id = get_bits32(dw5, AX_RXD_MAC_ID_MASK) as u8;
    }
    Some(meta)
}

struct TxQueueState {
    txwd_pool: DmaBuffer,
    payload_pool: DmaBuffer,
    in_use: [bool; TX_SLOTS_PER_QUEUE],
    txbd_wp: usize,
    txbd_rp: usize,
    txbd_in_flight: usize,
}

impl TxQueueState {
    fn allocate(pages: &dyn PageSource, domain: Arc<dyn DmaDomain>) -> Result<Self, Error> {
        let txwd_pool = DmaBuffer::allocate(
            pages,
            domain.clone(),
            TX_SLOTS_PER_QUEUE * RTW89_PCI_TXWD_PAGE_SIZE,
            Direction::ToDevice,
        )?;
        let payload_pool = DmaBuffer::allocate(
            pages,
            domain,
            TX_SLOTS_PER_QUEUE * TX_PAYLOAD_SLOT_BYTES,
            Direction::ToDevice,
        )?;
        Ok(Self {
            txwd_pool,
            payload_pool,
            in_use: [false; TX_SLOTS_PER_QUEUE],
            txbd_wp: 0,
            txbd_rp: 0,
            txbd_in_flight: 0,
        })
    }

    fn claim_slot(&mut self) -> Option<usize> {
        for (idx, used) in self.in_use.iter_mut().enumerate() {
            if !*used {
                *used = true;
                return Some(idx);
            }
        }
        None
    }

    fn release_slot(&mut self, seq: usize) {
        if seq < self.in_use.len() {
            self.in_use[seq] = false;
        }
    }

    fn in_use_count(&self) -> usize {
        self.in_use.iter().filter(|&&used| used).count()
    }

    fn quarantine(&mut self) {
        self.txwd_pool.mark_published();
        self.payload_pool.mark_published();
    }

    /// # Safety
    /// Caller proved all PCIe TX DMA is stopped and observed idle.
    unsafe fn release(&mut self) -> Result<(), Error> {
        // SAFETY: caller proved PCIe DMA is quiescent.
        unsafe {
            self.txwd_pool.release()?;
            self.payload_pool.release()?;
        }
        Ok(())
    }
}

struct RxReassembly {
    meta: RxDescMeta,
    bytes: Vec<u8>,
}

/// Owned RTL8852BE-VT PCIe data-path TXWD/payload pools (`ACH0`, `CH8`),
/// `RPQ` release-report ring, and `RXQ` 256-slot receive slabs.
///
/// Dropping [`DataRings`] without first stopping PCIe DMA via
/// [`PciDma::stop_and_drain`] and calling [`Self::release_after_dma_idle`]
/// leaves every published DMA buffer quarantined in Stela's IOMMU/pin table.
pub struct DataRings {
    ach0: TxQueueState,
    ch8: TxQueueState,
    rpq_pool: DmaBuffer,
    rxq_slabs: Vec<DmaBuffer>,
    rpq_wp: usize,
    rxq_wp: usize,
    reassembly: Option<RxReassembly>,
    quarantined: bool,
}

impl DataRings {
    /// Allocate 32-bit DMA buffers for `ACH0` + `CH8` TXWDs/payloads, 256 `RPQ`
    /// slots, and 256 `RXQ` 4 KiB receive buffers (all slabs `<= 64 KiB`).
    pub fn allocate(pages: &dyn PageSource, domain: Arc<dyn DmaDomain>) -> Result<Self, Error> {
        let ach0 = TxQueueState::allocate(pages, domain.clone())?;
        let ch8 = TxQueueState::allocate(pages, domain.clone())?;
        let rpq_pool = DmaBuffer::allocate(
            pages,
            domain.clone(),
            RING_LEN * RPQ_SLOT_BYTES,
            Direction::FromDevice,
        )?;
        let mut rxq_slabs = Vec::with_capacity(RXQ_SLABS);
        for _ in 0..RXQ_SLABS {
            rxq_slabs.push(DmaBuffer::allocate(
                pages,
                domain.clone(),
                RXQ_SLOTS_PER_SLAB * RXQ_SLOT_BYTES,
                Direction::FromDevice,
            )?);
        }
        Ok(Self {
            ach0,
            ch8,
            rpq_pool,
            rxq_slabs,
            rpq_wp: 0,
            rxq_wp: 0,
            reassembly: None,
            quarantined: false,
        })
    }

    /// Populate all 256 `RXQ` and 256 `RPQ` 32-bit RXBD descriptors inside
    /// `pci` so hardware can DMA received frames and TX release reports into
    /// this instance's buffers.
    pub fn arm_rx_rings<I: Rtw89Io>(
        &mut self,
        io: &mut I,
        pci: &mut PciDma,
    ) -> Result<(), Error> {
        if self.quarantined || pci.is_quarantined() {
            return Err(Error::Quarantined);
        }
        self.rpq_pool.mark_published();
        let rpq_base = self.rpq_pool.iova32()?;
        for slot in 0..RING_LEN {
            let iova = rpq_base
                .checked_add((slot * RPQ_SLOT_BYTES) as u32)
                .ok_or(PciError::AddressOverflow)?;
            let bd = encode_rxbd_32(RPQ_SLOT_BYTES as u16, iova);
            pci.write_rx_bd(RPQ_INDEX, slot, bd)?;
        }

        for (slab_idx, slab) in self.rxq_slabs.iter_mut().enumerate() {
            slab.mark_published();
            let slab_base = slab.iova32()?;
            for local in 0..RXQ_SLOTS_PER_SLAB {
                let slot = slab_idx * RXQ_SLOTS_PER_SLAB + local;
                let iova = slab_base
                    .checked_add((local * RXQ_SLOT_BYTES) as u32)
                    .ok_or(PciError::AddressOverflow)?;
                let bd = encode_rxbd_32(RXQ_SLOT_BYTES as u16, iova);
                pci.write_rx_bd(RXQ_INDEX, slot, bd)?;
            }
        }

        self.rpq_wp = 0;
        self.rxq_wp = 0;
        self.reassembly = None;
        fence(Ordering::Release);
        io.write16(R_AX_RPQ_RXBD_IDX, 0)?;
        io.write16(R_AX_RXQ_RXBD_IDX, 0)?;
        Ok(())
    }

    /// Submit one 802.11 MPDU on `ACH0` (data) or `CH8` (management), returning
    /// the claimed TXWD sequence slot (`0..TX_SLOTS_PER_QUEUE`).
    pub fn submit_tx<I: Rtw89Io>(
        &mut self,
        io: &mut I,
        pci: &mut PciDma,
        queue: TxQueue,
        meta: TxMeta,
        mpdu: &[u8],
    ) -> Result<u16, Error> {
        if self.quarantined || pci.is_quarantined() {
            return Err(Error::Quarantined);
        }
        if mpdu.is_empty() {
            return Err(Error::EmptyFrame);
        }
        if mpdu.len() > TX_PAYLOAD_SLOT_BYTES {
            return Err(Error::FrameTooLarge(mpdu.len()));
        }

        let state = match queue {
            TxQueue::DataAch0 => &mut self.ach0,
            TxQueue::MgmtCh8 => &mut self.ch8,
        };

        // Refresh hardware TXBD read pointer so `txbd_in_flight` tracks real ring headroom.
        let idx_word = io.read32(queue.idx_reg())?;
        if idx_word == u32::MAX {
            return Err(Error::Io(IoError::DeviceRemoved));
        }
        let hw_rp = get_bits32(idx_word, TXBD_HW_IDX_MASK) as usize;
        if hw_rp >= RING_LEN {
            return Err(Error::InvalidHardwareIndex(idx_word));
        }
        let consumed = if hw_rp >= state.txbd_rp {
            hw_rp - state.txbd_rp
        } else {
            RING_LEN - (state.txbd_rp - hw_rp)
        };
        state.txbd_rp = hw_rp;
        state.txbd_in_flight = state.txbd_in_flight.saturating_sub(consumed);
        if state.txbd_in_flight >= MAX_IN_FLIGHT_TXBD {
            return Err(Error::TxQueueFull);
        }

        let seq = state.claim_slot().ok_or(Error::TxQueueFull)?;
        let submit = (|| -> Result<(), Error> {
            let payload_off = seq * TX_PAYLOAD_SLOT_BYTES;
            state.payload_pool.write(payload_off, mpdu)?;
            state
                .payload_pool
                .sync_for_device(payload_off..payload_off + mpdu.len())?;
            state.payload_pool.mark_published();

            let payload_iova = state
                .payload_pool
                .iova32()?
                .checked_add(payload_off as u32)
                .ok_or(PciError::AddressOverflow)?;

            let txwd = encode_txwd(queue, meta, seq as u16, mpdu.len() as u16, payload_iova);
            let txwd_off = seq * RTW89_PCI_TXWD_PAGE_SIZE;
            state.txwd_pool.write(txwd_off, &txwd)?;
            state
                .txwd_pool
                .sync_for_device(txwd_off..txwd_off + TXWD_TOTAL_LEN)?;
            state.txwd_pool.mark_published();

            let txwd_iova = state
                .txwd_pool
                .iova32()?
                .checked_add(txwd_off as u32)
                .ok_or(PciError::AddressOverflow)?;

            let bd = encode_txbd_32(TXWD_TOTAL_LEN as u16, txwd_iova);
            pci.write_tx_bd(queue.ring_index(), state.txbd_wp, bd)?;
            fence(Ordering::Release);

            let next_wp = (state.txbd_wp + 1) % RING_LEN;
            io.write16(queue.idx_reg(), next_wp as u16)?;
            state.txbd_wp = next_wp;
            state.txbd_in_flight += 1;
            Ok(())
        })();
        if let Err(err) = submit {
            state.release_slot(seq);
            return Err(err);
        }
        Ok(seq as u16)
    }

    /// Reclaim all completed `RPQ` release reports, freeing their TXWD slots in
    /// `ACH0`/`CH8` and returning per-packet completion statuses.
    pub fn poll_rpq<I: Rtw89Io>(&mut self, io: &mut I) -> Result<Vec<TxCompletion>, Error> {
        if self.quarantined {
            return Err(Error::Quarantined);
        }
        let word = io.read32(R_AX_RPQ_RXBD_IDX)?;
        if word == u32::MAX {
            return Err(Error::Io(IoError::DeviceRemoved));
        }
        let cur_rp = get_bits32(word, TXBD_HW_IDX_MASK) as usize;
        if cur_rp >= RING_LEN {
            return Err(Error::InvalidHardwareIndex(word));
        }
        let cnt = if cur_rp >= self.rpq_wp {
            cur_rp - self.rpq_wp
        } else {
            RING_LEN - (self.rpq_wp - cur_rp)
        };
        if cnt == 0 {
            return Ok(Vec::new());
        }

        fence(Ordering::Acquire);
        let mut completions = Vec::new();
        let mut scratch = [0u8; RPQ_SLOT_BYTES];
        for _ in 0..cnt {
            let slot_off = self.rpq_wp * RPQ_SLOT_BYTES;
            // SAFETY: observed RPQ hardware index advanced past `self.rpq_wp`,
            // handing this slot to the CPU until the host index is written back.
            unsafe {
                self.rpq_pool
                    .sync_for_cpu(slot_off..slot_off + RPQ_SLOT_BYTES)?;
            }
            self.rpq_pool.read_bytes(slot_off, &mut scratch)?;

            let info = u32::from_le_bytes(scratch[0..4].try_into().unwrap());
            let fs = info & RTW89_PCI_RXBD_FS != 0;
            let ls = info & RTW89_PCI_RXBD_LS != 0;
            let write_size = (info & RTW89_PCI_RXBD_WRITE_SIZE) as usize;

            if fs
                && ls
                && (RXBD_INFO_LEN + RXDESC_SHORT_LEN..=RPQ_SLOT_BYTES).contains(&write_size)
                && let Some(desc) = parse_rx_desc(&scratch[..write_size], RXBD_INFO_LEN)
            {
                let mut offset = desc.offset + desc.rxd_len;
                while offset + RPP_ENTRY_LEN <= write_size {
                    let rpp = u32::from_le_bytes(scratch[offset..offset + 4].try_into().unwrap());
                    let mac_id = get_bits32(rpp, RTW89_PCI_RPP_MACID) as u8;
                    let qsel = get_bits32(rpp, RTW89_PCI_RPP_QSEL) as u8;
                    let status = TxStatus::from_raw(get_bits32(rpp, RTW89_PCI_RPP_TX_STATUS) as u8);
                    let seq = get_bits32(rpp, RTW89_PCI_RPP_SEQ) as u16;
                    let polluted = rpp & RTW89_PCI_RPP_POLLUTED != 0;
                    let queue = TxQueue::from_qsel(qsel);
                    match queue {
                        Some(TxQueue::DataAch0) => self.ach0.release_slot(usize::from(seq)),
                        Some(TxQueue::MgmtCh8) => self.ch8.release_slot(usize::from(seq)),
                        None => {}
                    }
                    completions.push(TxCompletion {
                        queue,
                        seq,
                        mac_id,
                        status,
                        polluted,
                    });
                    offset += RPP_ENTRY_LEN;
                }
            }

            // Clear stale RXBD info header before handing slot back to hardware.
            self.rpq_pool.write(slot_off, &[0u8; RXBD_INFO_LEN])?;
            self.rpq_pool
                .sync_for_device(slot_off..slot_off + RPQ_SLOT_BYTES)?;
            self.rpq_wp = (self.rpq_wp + 1) % RING_LEN;
        }

        fence(Ordering::Release);
        io.write16(R_AX_RPQ_RXBD_IDX, self.rpq_wp as u16)?;
        Ok(completions)
    }

    /// Drain up to `budget` completed `RXQ` segments, reassembling multi-segment
    /// frames across `FS`/`LS` boundaries and splitting `Wifi`, `C2h`, and
    /// `PpduStatus` packets.
    pub fn poll_rxq<I: Rtw89Io>(
        &mut self,
        io: &mut I,
        budget: usize,
    ) -> Result<Vec<RxPacket>, Error> {
        if self.quarantined {
            return Err(Error::Quarantined);
        }
        let word = io.read32(R_AX_RXQ_RXBD_IDX)?;
        if word == u32::MAX {
            return Err(Error::Io(IoError::DeviceRemoved));
        }
        let cur_rp = get_bits32(word, TXBD_HW_IDX_MASK) as usize;
        if cur_rp >= RING_LEN {
            return Err(Error::InvalidHardwareIndex(word));
        }
        let available = if cur_rp >= self.rxq_wp {
            cur_rp - self.rxq_wp
        } else {
            RING_LEN - (self.rxq_wp - cur_rp)
        };
        let to_process = available.min(budget);
        if to_process == 0 {
            return Ok(Vec::new());
        }

        fence(Ordering::Acquire);
        let mut packets = Vec::new();
        let mut scratch = alloc::vec![0u8; RXQ_SLOT_BYTES];
        for _ in 0..to_process {
            let slab_idx = self.rxq_wp / RXQ_SLOTS_PER_SLAB;
            let local_off = (self.rxq_wp % RXQ_SLOTS_PER_SLAB) * RXQ_SLOT_BYTES;
            let slab = &self.rxq_slabs[slab_idx];
            // SAFETY: observed RXQ hardware index advanced past `self.rxq_wp`,
            // handing this slot to the CPU until the host index is written back.
            unsafe {
                slab.sync_for_cpu(local_off..local_off + RXQ_SLOT_BYTES)?;
            }
            slab.read_bytes(local_off, &mut scratch)?;

            let info = u32::from_le_bytes(scratch[0..4].try_into().unwrap());
            let fs = info & RTW89_PCI_RXBD_FS != 0;
            let ls = info & RTW89_PCI_RXBD_LS != 0;
            let write_size = (info & RTW89_PCI_RXBD_WRITE_SIZE) as usize;

            if write_size <= RXQ_SLOT_BYTES {
                if fs {
                    self.reassembly = None;
                    if write_size >= RXBD_INFO_LEN + RXDESC_SHORT_LEN
                        && let Some(meta) = parse_rx_desc(&scratch[..write_size], RXBD_INFO_LEN)
                    {
                        let start = meta.offset + meta.rxd_len;
                        let target = usize::from(meta.pkt_size).min(MAX_RX_PACKET_BYTES);
                        if start <= write_size {
                            let copy_len = (write_size - start).min(target);
                            let mut bytes = Vec::with_capacity(target);
                            bytes.extend_from_slice(&scratch[start..start + copy_len]);
                            self.reassembly = Some(RxReassembly { meta, bytes });
                        }
                    }
                } else if let Some(active) = &mut self.reassembly
                    && write_size > RXBD_INFO_LEN
                {
                    let target = usize::from(active.meta.pkt_size).min(MAX_RX_PACKET_BYTES);
                    let remaining = target.saturating_sub(active.bytes.len());
                    let copy_len = (write_size - RXBD_INFO_LEN).min(remaining);
                    active
                        .bytes
                        .extend_from_slice(&scratch[RXBD_INFO_LEN..RXBD_INFO_LEN + copy_len]);
                }

                if ls && let Some(done) = self.reassembly.take() {
                    let mut data = done.bytes;
                    let meta = done.meta;
                    let pkt = match meta.pkt_type {
                        RTW89_CORE_RX_TYPE_WIFI => {
                            if data.len() >= FCS_LEN {
                                data.truncate(data.len() - FCS_LEN);
                            }
                            RxPacket::Wifi { mpdu: data, meta }
                        }
                        RTW89_CORE_RX_TYPE_C2H => RxPacket::C2h(data),
                        RTW89_CORE_RX_TYPE_PPDU_STAT => RxPacket::PpduStatus { data, meta },
                        other => RxPacket::Other {
                            pkt_type: other,
                            data,
                        },
                    };
                    packets.push(pkt);
                }
            } else {
                self.reassembly = None;
            }

            slab.write(local_off, &[0u8; RXBD_INFO_LEN])?;
            slab.sync_for_device(local_off..local_off + RXQ_SLOT_BYTES)?;
            self.rxq_wp = (self.rxq_wp + 1) % RING_LEN;
        }

        fence(Ordering::Release);
        io.write16(R_AX_RXQ_RXBD_IDX, self.rxq_wp as u16)?;
        Ok(packets)
    }

    /// Number of TXWD slots currently in flight awaiting `RPQ` release on `queue`.
    pub fn in_flight(&self, queue: TxQueue) -> usize {
        match queue {
            TxQueue::DataAch0 => self.ach0.in_use_count(),
            TxQueue::MgmtCh8 => self.ch8.in_use_count(),
        }
    }

    /// Mark every owned buffer quarantined so dropping [`DataRings`] never
    /// unmaps DMA pages the hardware might still reference.
    pub fn quarantine(&mut self) {
        self.quarantined = true;
        self.ach0.quarantine();
        self.ch8.quarantine();
        self.rpq_pool.mark_published();
        for slab in &mut self.rxq_slabs {
            slab.mark_published();
        }
    }

    /// Unmap all TXWD, TX payload, `RPQ`, and `RXQ` DMA buffers after hardware
    /// PCIe DMA has been stopped and observed idle via [`PciDma::stop_and_drain`].
    ///
    /// # Safety
    /// All PCIe TX and RX DMA channels have been stopped and confirmed idle.
    pub unsafe fn release_after_dma_idle(&mut self) -> Result<(), Error> {
        // SAFETY: caller proved hardware PCIe DMA is quiescent.
        unsafe {
            self.ach0.release()?;
            self.ch8.release()?;
            self.rpq_pool.release()?;
            for slab in &mut self.rxq_slabs {
                slab.release()?;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use crate::wifi::realtek::{
        beacon::tests::{Domain, Model, Source},
        rtw89::io::tests::MockIo,
    };
    use std::sync::Mutex;

    fn make_rxbd_info(fs: bool, ls: bool, write_size: usize) -> [u8; 4] {
        let mut word = (write_size as u32) & RTW89_PCI_RXBD_WRITE_SIZE;
        if fs {
            word |= RTW89_PCI_RXBD_FS;
        }
        if ls {
            word |= RTW89_PCI_RXBD_LS;
        }
        word.to_le_bytes()
    }

    #[test]
    fn txwd_submit_and_rpq_reclaim_round_trip_on_ach0_and_ch8() {
        let model = Arc::new(Mutex::new(Model::default()));
        let domain = Arc::new(Domain(model.clone()));
        let mut pci = PciDma::allocate(&Source, domain.clone()).unwrap();
        let mut rings = DataRings::allocate(&Source, domain).unwrap();
        let mut io = MockIo::new();
        io.dbi.insert(RTW89_PCIE_PHY_RATE, 0x2);

        // SAFETY: deterministic mock IO and in-memory test DMA domain.
        unsafe { pci.mac_pre_init(&mut io) }.unwrap();
        rings.arm_rx_rings(&mut io, &mut pci).unwrap();

        let mgmt_mpdu = [0x40u8; 48];
        let seq_mgmt = rings
            .submit_tx(
                &mut io,
                &mut pci,
                TxQueue::MgmtCh8,
                TxMeta::management(0, RTW89_HW_RATE_OFDM6, true),
                &mgmt_mpdu,
            )
            .unwrap();
        assert_eq!(seq_mgmt, 0);
        assert_eq!(rings.in_flight(TxQueue::MgmtCh8), 1);

        let data_mpdu = [0x08u8; 120];
        let seq_data = rings
            .submit_tx(
                &mut io,
                &mut pci,
                TxQueue::DataAch0,
                TxMeta::data(0, 17, RTW89_HW_RATE_OFDM6, true, false),
                &data_mpdu,
            )
            .unwrap();
        assert_eq!(seq_data, 0);
        assert_eq!(rings.in_flight(TxQueue::DataAch0), 1);

        // Verify TXBDs and armed RXBDs were written with exact sizes and flags.
        let bd_ach0 = pci.read_tx_bd(ACH0_INDEX, 0).unwrap();
        assert_eq!(u16::from_le_bytes([bd_ach0[0], bd_ach0[1]]), TXWD_TOTAL_LEN as u16);
        assert_eq!(u16::from_le_bytes([bd_ach0[2], bd_ach0[3]]), RTW89_PCI_TXBD_OPT_LS);
        let bd_ch8 = pci.read_tx_bd(CH8_INDEX, 0).unwrap();
        assert_eq!(u16::from_le_bytes([bd_ch8[0], bd_ch8[1]]), TXWD_TOTAL_LEN as u16);
        let bd_rxq = pci.read_rx_bd(RXQ_INDEX, 0).unwrap();
        assert_eq!(u16::from_le_bytes([bd_rxq[0], bd_rxq[1]]), RXQ_SLOT_BYTES as u16);
        let bd_rpq = pci.read_rx_bd(RPQ_INDEX, 0).unwrap();
        assert_eq!(u16::from_le_bytes([bd_rpq[0], bd_rpq[1]]), RPQ_SLOT_BYTES as u16);

        // Simulate hardware writing an RPQ release report releasing both TXWDs.
        let mut rpq_frame = [0u8; RXBD_INFO_LEN + RXDESC_SHORT_LEN + 8];
        let rpq_len = rpq_frame.len();
        rpq_frame[0..4].copy_from_slice(&make_rxbd_info(true, true, rpq_len));
        // Short RX desc (16 B) with pkt_size = 8.
        rpq_frame[4..8].copy_from_slice(&8u32.to_le_bytes());
        let rpp0 = replace_bits32(0, RTW89_PCI_RPP_QSEL, u32::from(RTW89_TX_QSEL_B0_MGMT))
            | replace_bits32(0, RTW89_PCI_RPP_SEQ, u32::from(seq_mgmt));
        let rpp1 = replace_bits32(0, RTW89_PCI_RPP_QSEL, u32::from(RTW89_TX_QSEL_BE_0))
            | replace_bits32(0, RTW89_PCI_RPP_TX_STATUS, 1)
            | replace_bits32(0, RTW89_PCI_RPP_SEQ, u32::from(seq_data));
        rpq_frame[20..24].copy_from_slice(&rpp0.to_le_bytes());
        rpq_frame[24..28].copy_from_slice(&rpp1.to_le_bytes());
        rings.rpq_pool.write(0, &rpq_frame).unwrap();
        // Hardware advances RPQ rp to 1 (bits [27:16]).
        io.write32(R_AX_RPQ_RXBD_IDX, 1 << 16).unwrap();

        let completions = rings.poll_rpq(&mut io).unwrap();
        assert_eq!(completions.len(), 2);
        assert_eq!(completions[0].queue, Some(TxQueue::MgmtCh8));
        assert_eq!(completions[0].status, TxStatus::Done);
        assert_eq!(completions[1].queue, Some(TxQueue::DataAch0));
        assert_eq!(completions[1].status, TxStatus::RetryLimit);
        assert_eq!(rings.in_flight(TxQueue::MgmtCh8), 0);
        assert_eq!(rings.in_flight(TxQueue::DataAch0), 0);
        assert_eq!(io.read16(R_AX_RPQ_RXBD_IDX), Ok(1));

        // Clean DMA stop + release unmaps every single ring and slab mapping.
        pci.stop_and_drain(&mut io).unwrap();
        // SAFETY: `pci.stop_and_drain` observed all DMA channels idle.
        unsafe { rings.release_after_dma_idle() }.unwrap();
        assert!(model.lock().unwrap().mappings.is_empty());
    }

    #[test]
    fn rxq_splits_wifi_c2h_and_ppdu_packets_and_drop_quarantines_active_rings() {
        let model = Arc::new(Mutex::new(Model::default()));
        let domain = Arc::new(Domain(model.clone()));
        let mut pci = PciDma::allocate(&Source, domain.clone()).unwrap();
        let mut rings = DataRings::allocate(&Source, domain).unwrap();
        let mut io = MockIo::new();
        io.dbi.insert(RTW89_PCIE_PHY_RATE, 0x2);

        // SAFETY: deterministic mock IO and test DMA domain.
        unsafe { pci.mac_pre_init(&mut io) }.unwrap();
        rings.arm_rx_rings(&mut io, &mut pci).unwrap();

        // Slot 0: Long-RXD Wi-Fi MPDU (12-byte body + 4-byte FCS = 16 bytes).
        let wifi_payload = [0x80u8; 16];
        let slot0_len = RXBD_INFO_LEN + RXDESC_LONG_LEN + wifi_payload.len();
        let mut slot0 = alloc::vec![0u8; slot0_len];
        slot0[0..4].copy_from_slice(&make_rxbd_info(true, true, slot0_len));
        let dw0 = (wifi_payload.len() as u32) | AX_RXD_LONG_RXD;
        let dw1 = replace_bits32(0, AX_RXD_RX_DATARATE_MASK, u32::from(RTW89_HW_RATE_OFDM6));
        let dw3 = AX_RXD_A1_MATCH;
        slot0[4..8].copy_from_slice(&dw0.to_le_bytes());
        slot0[8..12].copy_from_slice(&dw1.to_le_bytes());
        slot0[16..20].copy_from_slice(&dw3.to_le_bytes());
        slot0[36..].copy_from_slice(&wifi_payload);
        rings.rxq_slabs[0].write(0, &slot0).unwrap();

        // Slot 1: Short-RXD C2H event (8 bytes).
        let c2h_payload = [0xaa, 0xbb, 0xcc, 0xdd, 1, 2, 3, 4];
        let slot1_len = RXBD_INFO_LEN + RXDESC_SHORT_LEN + c2h_payload.len();
        let mut slot1 = alloc::vec![0u8; slot1_len];
        slot1[0..4].copy_from_slice(&make_rxbd_info(true, true, slot1_len));
        let dw0_c2h = (c2h_payload.len() as u32)
            | replace_bits32(0, AX_RXD_RPKT_TYPE_MASK, u32::from(RTW89_CORE_RX_TYPE_C2H));
        slot1[4..8].copy_from_slice(&dw0_c2h.to_le_bytes());
        slot1[20..].copy_from_slice(&c2h_payload);
        rings.rxq_slabs[0].write(RXQ_SLOT_BYTES, &slot1).unwrap();

        // Slot 2: Short-RXD PPDU status report (12 bytes).
        let ppdu_payload = [0x55u8; 12];
        let slot2_len = RXBD_INFO_LEN + RXDESC_SHORT_LEN + ppdu_payload.len();
        let mut slot2 = alloc::vec![0u8; slot2_len];
        slot2[0..4].copy_from_slice(&make_rxbd_info(true, true, slot2_len));
        let dw0_ppdu = (ppdu_payload.len() as u32)
            | replace_bits32(0, AX_RXD_RPKT_TYPE_MASK, u32::from(RTW89_CORE_RX_TYPE_PPDU_STAT));
        slot2[4..8].copy_from_slice(&dw0_ppdu.to_le_bytes());
        slot2[20..].copy_from_slice(&ppdu_payload);
        rings.rxq_slabs[0]
            .write(2 * RXQ_SLOT_BYTES, &slot2)
            .unwrap();

        // Hardware advances RXQ rp to 3.
        io.write32(R_AX_RXQ_RXBD_IDX, 3 << 16).unwrap();

        let pkts = rings.poll_rxq(&mut io, 16).unwrap();
        assert_eq!(pkts.len(), 3);
        match &pkts[0] {
            RxPacket::Wifi { mpdu, meta } => {
                // Hardware-appended 4-byte FCS is stripped.
                assert_eq!(mpdu.len(), 12);
                assert!(meta.long_rxdesc);
                assert!(meta.addr1_match);
                assert_eq!(meta.data_rate, RTW89_HW_RATE_OFDM6);
            }
            other => panic!("expected Wifi packet, got {other:?}"),
        }
        assert_eq!(pkts[1], RxPacket::C2h(Vec::from(c2h_payload)));
        match &pkts[2] {
            RxPacket::PpduStatus { data, .. } => assert_eq!(data.as_slice(), &ppdu_payload),
            other => panic!("expected PpduStatus, got {other:?}"),
        }
        assert_eq!(io.read16(R_AX_RXQ_RXBD_IDX), Ok(3));

        // Dropping armed DataRings without stopping DMA must quarantine mappings.
        let mapped_before = model.lock().unwrap().mappings.len();
        assert!(mapped_before > 0);
        drop(rings);
        drop(pci);
        assert!(!model.lock().unwrap().mappings.is_empty());
    }
}
