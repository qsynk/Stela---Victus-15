// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2020-2024 Realtek Corporation
//! AX PCIe HCI pre-init, 32-bit TXBD/RXBD rings, and `CH12` FWCMD submission
//! for Realtek RTL8852BE-VT (`PCI 10EC:B520`), adapted from Linux `v6.14`
//! `rtw89/{pci.c,pci.h,rtw8852bte.c}`.
use super::{
    io::{Error as IoError, PciePhySpeed, Rtw89Io, get_bits32},
    registers::*,
};
use crate::bus::dma::{
    mapping::{Direction, DmaDomain, DmaError, DmaMapping},
    memory::{CpuMapping, MemoryError, PageSource},
};
use alloc::{sync::Arc, vec::Vec};
use core::sync::atomic::{Ordering, fence};

/// Descriptor count per TXBD and RXBD ring (`RTW89_PCI_TXBD_NUM_MAX` / `RXBD_NUM_MAX`).
pub const RING_LEN: usize = 256;
/// Size of one 32-bit `struct rtw89_pci_tx_bd_32` or `rtw89_pci_rx_bd_32`.
pub const BD_BYTES: usize = 8;
/// Size of each `CH12` FWCMD payload slot (fits 24-byte TXWD + 2020-byte FWDL chunk).
pub const FWCMD_SLOT_BYTES: usize = 2048;
/// Number of reusable `CH12` FWCMD slots (leaves `RTW89_PCI_MULTITAG = 8` guard slots).
pub const FWCMD_SLOTS: usize = 32;

const MAX_IN_FLIGHT_FWCMD: usize = FWCMD_SLOTS - RTW89_PCI_MULTITAG;
const ACTIVE_TX_CHANNELS: usize = 7;
const ACTIVE_RX_CHANNELS: usize = 2;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Error {
    Io(IoError),
    Memory(MemoryError),
    Dma(DmaError),
    AddressOverflow,
    PacketTooLarge(usize),
    InvalidHardwareIndex(u32),
    FwcmdRingFull,
    DmaNotIdle,
    Quarantined,
}

impl From<IoError> for Error {
    fn from(error: IoError) -> Self {
        Self::Io(error)
    }
}

impl From<MemoryError> for Error {
    fn from(error: MemoryError) -> Self {
        Self::Memory(error)
    }
}

impl From<DmaError> for Error {
    fn from(error: DmaError) -> Self {
        Self::Dma(error)
    }
}

/// Register tuple and BDRAM allocation for one active RTL8852BE-VT TX channel
/// (`rtw89_pci_ch_dma_addr_set` + `rtw89_bd_ram_table_single`).
#[derive(Clone, Copy, Debug)]
struct TxChannelSpec {
    num: u32,
    idx: u32,
    bdram: u32,
    desa_l: u32,
    bdram_start: u8,
    bdram_max: u8,
    bdram_min: u8,
}

const TX_SPECS: [TxChannelSpec; ACTIVE_TX_CHANNELS] = [
    TxChannelSpec {
        num: R_AX_ACH0_TXBD_NUM,
        idx: R_AX_ACH0_TXBD_IDX,
        bdram: R_AX_ACH0_BDRAM_CTRL,
        desa_l: R_AX_ACH0_TXBD_DESA_L,
        bdram_start: 0,
        bdram_max: 5,
        bdram_min: 2,
    },
    TxChannelSpec {
        num: R_AX_ACH1_TXBD_NUM,
        idx: R_AX_ACH1_TXBD_IDX,
        bdram: R_AX_ACH1_BDRAM_CTRL,
        desa_l: R_AX_ACH1_TXBD_DESA_L,
        bdram_start: 5,
        bdram_max: 5,
        bdram_min: 2,
    },
    TxChannelSpec {
        num: R_AX_ACH2_TXBD_NUM,
        idx: R_AX_ACH2_TXBD_IDX,
        bdram: R_AX_ACH2_BDRAM_CTRL,
        desa_l: R_AX_ACH2_TXBD_DESA_L,
        bdram_start: 10,
        bdram_max: 5,
        bdram_min: 2,
    },
    TxChannelSpec {
        num: R_AX_ACH3_TXBD_NUM,
        idx: R_AX_ACH3_TXBD_IDX,
        bdram: R_AX_ACH3_BDRAM_CTRL,
        desa_l: R_AX_ACH3_TXBD_DESA_L,
        bdram_start: 15,
        bdram_max: 5,
        bdram_min: 2,
    },
    TxChannelSpec {
        num: R_AX_CH8_TXBD_NUM,
        idx: R_AX_CH8_TXBD_IDX,
        bdram: R_AX_CH8_BDRAM_CTRL,
        desa_l: R_AX_CH8_TXBD_DESA_L,
        bdram_start: 20,
        bdram_max: 4,
        bdram_min: 1,
    },
    TxChannelSpec {
        num: R_AX_CH9_TXBD_NUM,
        idx: R_AX_CH9_TXBD_IDX,
        bdram: R_AX_CH9_BDRAM_CTRL,
        desa_l: R_AX_CH9_TXBD_DESA_L,
        bdram_start: 24,
        bdram_max: 4,
        bdram_min: 1,
    },
    TxChannelSpec {
        num: R_AX_CH12_TXBD_NUM,
        idx: R_AX_CH12_TXBD_IDX,
        bdram: R_AX_CH12_BDRAM_CTRL,
        desa_l: R_AX_CH12_TXBD_DESA_L,
        bdram_start: 28,
        bdram_max: 4,
        bdram_min: 1,
    },
];

pub(super) const ACH0_INDEX: usize = 0;
pub(super) const CH8_INDEX: usize = 4;
const CH12_INDEX: usize = 6;
pub(super) const RXQ_INDEX: usize = 0;
pub(super) const RPQ_INDEX: usize = 1;

#[derive(Clone, Copy, Debug)]
struct RxChannelSpec {
    num: u32,
    desa_l: u32,
}

const RX_SPECS: [RxChannelSpec; ACTIVE_RX_CHANNELS] = [
    RxChannelSpec {
        num: R_AX_RXQ_RXBD_NUM,
        desa_l: R_AX_RXQ_RXBD_DESA_L,
    },
    RxChannelSpec {
        num: R_AX_RPQ_RXBD_NUM,
        desa_l: R_AX_RPQ_RXBD_DESA_L,
    },
];

/// One 32-bit DMA allocation whose `Drop` quarantines any buffer that was ever
/// published to hardware without a subsequent acknowledged DMA stop.
pub(super) struct DmaBuffer {
    cpu: CpuMapping,
    dma: DmaMapping,
    bytes: usize,
    published: bool,
    unmapped: bool,
}

impl DmaBuffer {
    pub(super) fn allocate(
        pages: &dyn PageSource,
        domain: Arc<dyn DmaDomain>,
        bytes: usize,
        direction: Direction,
    ) -> Result<Self, Error> {
        let (cpu, dma) =
            crate::wifi::allocation::allocate_32bit::<Error>(pages, domain, bytes, direction)?;
        let buffer = Self {
            cpu,
            dma,
            bytes,
            published: false,
            unmapped: false,
        };
        buffer.zero()?;
        buffer.dma.sync_for_device(0..bytes)?;
        Ok(buffer)
    }

    pub(super) fn iova32(&self) -> Result<u32, Error> {
        u32::try_from(self.dma.address()?).map_err(|_| Error::AddressOverflow)
    }

    fn zero(&self) -> Result<(), Error> {
        let ptr = self.cpu.address(0, self.bytes)?;
        // SAFETY: `cpu.address` verified `0..self.bytes` lies inside this
        // exclusively owned native write-back allocation.
        unsafe { ptr.as_ptr().write_bytes(0, self.bytes) };
        Ok(())
    }

    pub(super) fn write(&self, offset: usize, data: &[u8]) -> Result<(), Error> {
        let ptr = self.cpu.address(offset, data.len())?;
        // SAFETY: `cpu.address` verified `offset..offset + data.len()` lies
        // inside this exclusively owned allocation; caller proves the device
        // is not concurrently reading this slot.
        unsafe {
            ptr.as_ptr()
                .copy_from_nonoverlapping(data.as_ptr(), data.len());
        }
        Ok(())
    }

    pub(super) fn read_bytes(&self, offset: usize, dst: &mut [u8]) -> Result<(), Error> {
        let ptr = self.cpu.address(offset, dst.len())?;
        // SAFETY: `cpu.address` verified `offset..offset + dst.len()` lies
        // inside this exclusively owned allocation; caller synced for CPU and
        // proved the device is not concurrently writing this slot.
        unsafe {
            dst.as_mut_ptr()
                .copy_from_nonoverlapping(ptr.as_ptr(), dst.len());
        }
        Ok(())
    }

    pub(super) fn sync_for_device(&self, range: core::ops::Range<usize>) -> Result<(), Error> {
        self.dma.sync_for_device(range)?;
        Ok(())
    }

    /// # Safety
    /// Caller proved hardware DMA is no longer writing `range` (either via a
    /// bounded ring producer index advance or full DMA stop/drain).
    pub(super) unsafe fn sync_for_cpu(&self, range: core::ops::Range<usize>) -> Result<(), Error> {
        // SAFETY: forwarded from caller's DMA ownership contract for `range`.
        unsafe { self.dma.sync_for_cpu(range)? };
        Ok(())
    }

    pub(super) fn mark_published(&mut self) {
        self.published = true;
    }

    /// # Safety
    /// Hardware PCIe DMA has been explicitly stopped and observed idle.
    pub(super) unsafe fn release(&mut self) -> Result<(), Error> {
        if !self.unmapped {
            // SAFETY: caller proved hardware DMA is quiescent.
            unsafe { self.dma.unmap()? };
            self.unmapped = true;
            self.published = false;
        }
        Ok(())
    }
}

impl Drop for DmaBuffer {
    fn drop(&mut self) {
        if !self.published && !self.unmapped {
            // SAFETY: buffer was never published to hardware.
            let _ = unsafe { self.dma.unmap() };
        }
        // If `self.published && !self.unmapped`, `DmaMapping::drop` retains
        // pins and IOMMU translations in Stela's global quarantine.
    }
}

/// Owned RTL8852BE-VT PCIe TXBD/RXBD rings and `CH12` FWCMD submission pool.
pub struct PciDma {
    tx_rings: Vec<DmaBuffer>,
    rx_rings: Vec<DmaBuffer>,
    fwcmd_pool: DmaBuffer,
    ch12_wp: usize,
    ch12_rp: usize,
    ch12_in_flight: usize,
    next_slot: usize,
    quarantined: bool,
}

impl PciDma {
    /// Allocate all 7 active TXBD rings (`ACH0..3`, `CH8`, `CH9`, `CH12`), 2
    /// RXBD rings (`RXQ`, `RPQ`), and the 32-slot `CH12` FWCMD payload pool.
    pub fn allocate(pages: &dyn PageSource, domain: Arc<dyn DmaDomain>) -> Result<Self, Error> {
        let ring_bytes = RING_LEN * BD_BYTES;
        let mut tx_rings = Vec::with_capacity(ACTIVE_TX_CHANNELS);
        for _ in 0..ACTIVE_TX_CHANNELS {
            tx_rings.push(DmaBuffer::allocate(
                pages,
                domain.clone(),
                ring_bytes,
                Direction::Bidirectional,
            )?);
        }
        let mut rx_rings = Vec::with_capacity(ACTIVE_RX_CHANNELS);
        for _ in 0..ACTIVE_RX_CHANNELS {
            rx_rings.push(DmaBuffer::allocate(
                pages,
                domain.clone(),
                ring_bytes,
                Direction::Bidirectional,
            )?);
        }
        let fwcmd_pool = DmaBuffer::allocate(
            pages,
            domain,
            FWCMD_SLOTS * FWCMD_SLOT_BYTES,
            Direction::ToDevice,
        )?;
        Ok(Self {
            tx_rings,
            rx_rings,
            fwcmd_pool,
            ch12_wp: 0,
            ch12_rp: 0,
            ch12_in_flight: 0,
            next_slot: 0,
            quarantined: false,
        })
    }

    /// `rtw89_pci_disable_intr`: mask all AX host and PCIe interrupts.
    pub fn disable_interrupts<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
        io.write32(R_AX_HIMR0, 0)?;
        io.write32(R_AX_PCIE_HIMR00, 0)?;
        io.write32(R_AX_PCIE_HIMR10, 0)?;
        Ok(())
    }

    /// `rtw89_pci_ops_mac_pre_init_ax` for `RTL8852BT`: configure PCIe PHY
    /// calibration/watchdog/mode registers, stop and reset DMA indices, install
    /// all BD ring addresses and BDRAM partitions, and enable `CH12` only for
    /// firmware download.
    ///
    /// # Safety
    /// The caller owns the exclusive RTL8852BE-VT requester whose MAC power and
    /// DMAC pre-init have already completed, and `self` was allocated in that
    /// requester's DMA domain.
    pub unsafe fn mac_pre_init<I: Rtw89Io>(&mut self, io: &mut I) -> Result<(), Error> {
        if self.quarantined {
            return Err(Error::Quarantined);
        }
        Self::disable_interrupts(io)?;

        // rtw89_pci_l1off_pwroff, aphy_pwrcut, hci_ldo
        io.write32_clr(R_AX_PCIE_PS_CTRL, B_AX_L1OFF_PWR_OFF_EN)?;
        io.write32_clr(R_AX_SYS_PW_CTRL, B_AX_PSUS_OFF_CAPC_EN)?;
        io.write32_set(R_AX_SYS_SDIO_CTRL, B_AX_PCIE_DIS_L2_CTRL_LDO_HCI)?;
        io.write32_clr(R_AX_SYS_SDIO_CTRL, B_AX_PCIE_DIS_WLSUS_AFT_PDN)?;

        // rtw89_pci_dphy_delay + rtw89_pci_autok_x
        io.mdio_write16_mask(
            RAC_REG_REV2,
            BAC_CMU_EN_DLY_MASK,
            PCIE_DPHY_DLY_25US,
            PciePhySpeed::Gen1,
        )?;
        io.mdio_write16_mask(
            RAC_REG_FLD_0,
            BAC_AUTOK_N_MASK,
            PCIE_AUTOK_4,
            PciePhySpeed::Gen1,
        )?;

        // rtw89_pci_auto_refclk_cal(rtwdev, false)
        Self::auto_refclk_cal_disable(io)?;

        // rtw89_pci_power_wake_ax(true), set_sic, set_lbc, set_dbg, set_keep_reg
        io.write32_set(R_AX_HCI_OPT_CTRL, BIT_WAKE_CTRL)?;
        io.write32_clr(R_AX_PCIE_EXP_CTRL, B_AX_SIC_EN_FORCE_CLKREQ)?;

        let mut lbc = io.read32(R_AX_LBC_WATCHDOG)?;
        lbc = super::io::replace_bits32(lbc, B_AX_LBC_TIMER, MAC_AX_LBC_TMR_2MS);
        lbc |= B_AX_LBC_FLAG | B_AX_LBC_EN;
        io.write32(R_AX_LBC_WATCHDOG, lbc)?;
        io.write32_set(R_AX_LBC_WATCHDOG, lbc)?;

        io.write32_set(R_AX_PCIE_DBG_CTRL, B_AX_ASFF_FULL_NO_STK | B_AX_EN_STUCK_DBG)?;
        io.write32_set(
            R_AX_PCIE_INIT_CFG1,
            B_AX_PCIE_TXRST_KEEP_REG | B_AX_PCIE_RXRST_KEEP_REG,
        )?;

        io.write32_set(R_AX_PCIE_DMA_STOP1, B_AX_STOP_WPDMA)?;

        // Stop DMA activities and wait for every TX and RX channel to go idle.
        Self::ctrl_dma_all(io, false)?;
        Self::poll_dma_all_idle(io)?;

        // Clear all TX and RX BD read/write pointers.
        io.write32_set(R_AX_TXBD_RWPTR_CLR1, B_AX_CLR_TX_SINGLE_MASK)?;
        io.write32_set(R_AX_RXBD_RWPTR_CLR, B_AX_CLR_RXQ_IDX | B_AX_CLR_RPQ_IDX)?;

        // rtw89_pci_mode_op for RTL8852BT.
        io.write32_clr(R_AX_PCIE_INIT_CFG1, B_AX_RXBD_MODE)?;
        io.write32_mask(
            R_AX_PCIE_INIT_CFG1,
            B_AX_PCIE_MAX_TXDMA_MASK,
            MAC_AX_TX_BURST_2048B,
        )?;
        io.write32_mask(
            R_AX_PCIE_INIT_CFG1,
            B_AX_PCIE_MAX_RXDMA_MASK,
            MAC_AX_RX_BURST_128B,
        )?;
        io.write32_set(R_AX_PCIE_INIT_CFG1, B_AX_LATENCY_CONTROL)?;
        io.write32_mask(R_AX_PCIE_EXP_CTRL, B_AX_MAX_TAG_NUM, MAC_AX_TAG_NUM_8)?;
        io.write32_mask(
            R_AX_PCIE_INIT_CFG2,
            B_AX_WD_ITVL_IDLE,
            MAC_AX_WD_DMA_INTVL_256NS,
        )?;
        io.write32_mask(
            R_AX_PCIE_INIT_CFG2,
            B_AX_WD_ITVL_ACT,
            MAC_AX_WD_DMA_INTVL_256NS,
        )?;
        io.write32_set(
            R_AX_TX_ADDRESS_INFO_MODE_SETTING,
            B_AX_HOST_ADDR_INFO_8B_SEL,
        )?;
        io.write32_clr(R_AX_PKTIN_SETTING, B_AX_WD_ADDR_INFO_LENGTH)?;

        // Install all TXBD/RXBD rings and BDRAM windows.
        self.program_rings(io)?;

        // rtw89_pci_rst_bdram_ax
        io.write32_set(R_AX_PCIE_INIT_CFG1, B_AX_RST_BDRAM)?;
        io.poll32(R_AX_PCIE_INIT_CFG1, B_AX_RST_BDRAM, 1, 100, |v| {
            v & B_AX_RST_BDRAM == 0
        })?;

        // Disable every TX DMA channel except CH12 (FWCMD) during firmware download.
        io.write32_set(R_AX_PCIE_DMA_STOP1, B_AX_TX_STOP1_MASK_V1)?;
        io.write32_clr(R_AX_PCIE_DMA_STOP1, B_AX_STOP_CH12)?;

        // Start PCIe DMA engine.
        Self::ctrl_dma_all(io, true)?;
        Ok(())
    }

    /// Submit one complete `CH12` FWCMD packet (already prefixed with its
    /// 24-byte `txwd_body` and optional 8-byte `fwcmd_hdr`) and ring the
    /// `R_AX_CH12_TXBD_IDX` doorbell.
    pub fn submit_fwcmd<I: Rtw89Io>(&mut self, io: &mut I, packet: &[u8]) -> Result<(), Error> {
        if self.quarantined {
            return Err(Error::Quarantined);
        }
        if packet.is_empty() || packet.len() > FWCMD_SLOT_BYTES {
            return Err(Error::PacketTooLarge(packet.len()));
        }

        // Wait for CH12 hardware read pointer to reclaim a slot if needed,
        // keeping `RTW89_PCI_MULTITAG` slots untouched just as Linux does.
        if self.ch12_in_flight >= MAX_IN_FLIGHT_FWCMD {
            let mut freed = false;
            for attempt in 0..=2_000 {
                self.reclaim_fwcmd(io)?;
                if self.ch12_in_flight < MAX_IN_FLIGHT_FWCMD {
                    freed = true;
                    break;
                }
                if attempt < 2_000 {
                    io.delay_us(10);
                }
            }
            if !freed {
                return Err(Error::FwcmdRingFull);
            }
        }

        let slot = self.next_slot;
        let slot_offset = slot * FWCMD_SLOT_BYTES;
        self.fwcmd_pool.write(slot_offset, packet)?;
        self.fwcmd_pool
            .dma
            .sync_for_device(slot_offset..slot_offset + packet.len())?;

        let payload_iova = self
            .fwcmd_pool
            .iova32()?
            .checked_add(slot_offset as u32)
            .ok_or(Error::AddressOverflow)?;

        let bd_bytes = encode_txbd_32(packet.len() as u16, payload_iova);
        let bd_offset = self.ch12_wp * BD_BYTES;
        // Mark payload published before placing its IOVA into the device-visible TXBD ring.
        self.fwcmd_pool.published = true;
        let ch12_ring = &mut self.tx_rings[CH12_INDEX];
        ch12_ring.write(bd_offset, &bd_bytes)?;
        ch12_ring
            .dma
            .sync_for_device(bd_offset..bd_offset + BD_BYTES)?;
        fence(Ordering::Release);

        let next_wp = (self.ch12_wp + 1) % RING_LEN;
        self.ch12_wp = next_wp;
        self.next_slot = (slot + 1) % FWCMD_SLOTS;
        self.ch12_in_flight += 1;

        io.write16(TX_SPECS[CH12_INDEX].idx, next_wp as u16)?;
        Ok(())
    }

    /// Reclaim completed `CH12` TXBDs by observing the hardware read index in
    /// `R_AX_CH12_TXBD_IDX`.
    pub fn reclaim_fwcmd<I: Rtw89Io>(&mut self, io: &mut I) -> Result<usize, Error> {
        let word = io.read32(TX_SPECS[CH12_INDEX].idx)?;
        if word == u32::MAX {
            return Err(Error::Io(IoError::DeviceRemoved));
        }
        let cur_rp = get_bits32(word, TXBD_HW_IDX_MASK) as usize;
        if cur_rp >= RING_LEN {
            return Err(Error::InvalidHardwareIndex(word));
        }
        let consumed = if cur_rp >= self.ch12_rp {
            cur_rp - self.ch12_rp
        } else {
            RING_LEN - (self.ch12_rp - cur_rp)
        };
        self.ch12_rp = cur_rp;
        self.ch12_in_flight = self.ch12_in_flight.saturating_sub(consumed);
        Ok(consumed)
    }

    /// Wait until hardware has consumed every submitted `CH12` TXBD.
    pub fn drain_fwcmd<I: Rtw89Io>(&mut self, io: &mut I) -> Result<(), Error> {
        for attempt in 0..=5_000 {
            self.reclaim_fwcmd(io)?;
            if self.ch12_rp == self.ch12_wp {
                self.ch12_in_flight = 0;
                return Ok(());
            }
            if attempt < 5_000 {
                io.delay_us(10);
            }
        }
        Err(Error::DmaNotIdle)
    }

    /// Stop all PCIe DMA channels, wait for hardware idle confirmation, clear
    /// `BIT_WAKE_CTRL`, and unmap DMA rings ONLY after idle is observed. If
    /// hardware fails to report idle, every DMA mapping remains quarantined.
    pub fn stop_and_drain<I: Rtw89Io>(&mut self, io: &mut I) -> Result<(), Error> {
        let _ = Self::disable_interrupts(io);
        let stopped = (|| -> Result<(), Error> {
            io.write32_set(R_AX_PCIE_DMA_STOP1, B_AX_TX_STOP1_MASK_V1 | B_AX_STOP_WPDMA)?;
            Self::ctrl_dma_all(io, false)?;
            Self::poll_dma_all_idle(io)?;
            io.write32_clr(R_AX_HCI_OPT_CTRL, BIT_WAKE_CTRL)?;
            Ok(())
        })();
        if let Err(error) = stopped {
            self.quarantine();
            return Err(error);
        }
        // SAFETY: `poll_dma_all_idle` confirmed every TX and RX DMA channel is
        // idle after disabling PCIeIO/TXHCI/RXHCI/WPDMA.
        unsafe {
            for ring in &mut self.tx_rings {
                ring.release()?;
            }
            for ring in &mut self.rx_rings {
                ring.release()?;
            }
            self.fwcmd_pool.release()?;
        }
        Ok(())
    }

    /// Mark every ring and payload buffer quarantined so dropping `PciDma`
    /// never unmaps pages the device might still touch.
    pub fn quarantine(&mut self) {
        self.quarantined = true;
        for ring in &mut self.tx_rings {
            ring.published = true;
        }
        for ring in &mut self.rx_rings {
            ring.published = true;
        }
        self.fwcmd_pool.published = true;
    }

    pub(super) fn is_quarantined(&self) -> bool {
        self.quarantined
    }

    /// Write one 8-byte 32-bit TXBD into TX ring `ring_index` at slot `bd_index`
    /// and sync that descriptor for device DMA.
    pub(super) fn write_tx_bd(
        &mut self,
        ring_index: usize,
        bd_index: usize,
        bd: [u8; BD_BYTES],
    ) -> Result<(), Error> {
        if self.quarantined {
            return Err(Error::Quarantined);
        }
        if ring_index >= self.tx_rings.len() || bd_index >= RING_LEN {
            return Err(Error::InvalidHardwareIndex(bd_index as u32));
        }
        let offset = bd_index * BD_BYTES;
        let ring = &mut self.tx_rings[ring_index];
        ring.write(offset, &bd)?;
        ring.sync_for_device(offset..offset + BD_BYTES)?;
        Ok(())
    }

    /// Write one 8-byte 32-bit RXBD into RX ring `ring_index` at slot `bd_index`
    /// and sync that descriptor for device DMA.
    pub(super) fn write_rx_bd(
        &mut self,
        ring_index: usize,
        bd_index: usize,
        bd: [u8; BD_BYTES],
    ) -> Result<(), Error> {
        if self.quarantined {
            return Err(Error::Quarantined);
        }
        if ring_index >= self.rx_rings.len() || bd_index >= RING_LEN {
            return Err(Error::InvalidHardwareIndex(bd_index as u32));
        }
        let offset = bd_index * BD_BYTES;
        let ring = &mut self.rx_rings[ring_index];
        ring.write(offset, &bd)?;
        ring.sync_for_device(offset..offset + BD_BYTES)?;
        Ok(())
    }

    #[cfg(test)]
    pub(super) fn read_tx_bd(
        &self,
        ring_index: usize,
        bd_index: usize,
    ) -> Result<[u8; BD_BYTES], Error> {
        let mut out = [0u8; BD_BYTES];
        self.tx_rings[ring_index].read_bytes(bd_index * BD_BYTES, &mut out)?;
        Ok(out)
    }

    #[cfg(test)]
    pub(super) fn read_rx_bd(
        &self,
        ring_index: usize,
        bd_index: usize,
    ) -> Result<[u8; BD_BYTES], Error> {
        let mut out = [0u8; BD_BYTES];
        self.rx_rings[ring_index].read_bytes(bd_index * BD_BYTES, &mut out)?;
        Ok(out)
    }

    fn program_rings<I: Rtw89Io>(&mut self, io: &mut I) -> Result<(), Error> {
        fence(Ordering::Release);
        for (spec, ring) in TX_SPECS.iter().zip(self.tx_rings.iter_mut()) {
            let iova = ring.iova32()?;
            ring.published = true;
            io.write16(spec.num, RING_LEN as u16)?;
            let bdram = u32::from(spec.bdram_start)
                | (u32::from(spec.bdram_max) << 8)
                | (u32::from(spec.bdram_min) << 16);
            io.write32(spec.bdram, bdram)?;
            io.write32(spec.desa_l, iova)?;
            io.write32(spec.desa_l + 4, 0)?;
        }
        for (spec, ring) in RX_SPECS.iter().zip(self.rx_rings.iter_mut()) {
            let iova = ring.iova32()?;
            ring.published = true;
            io.write16(spec.num, RING_LEN as u16)?;
            io.write32(spec.desa_l, iova)?;
            io.write32(spec.desa_l + 4, 0)?;
        }
        self.ch12_wp = 0;
        self.ch12_rp = 0;
        self.ch12_in_flight = 0;
        self.next_slot = 0;
        Ok(())
    }

    fn ctrl_dma_all<I: Rtw89Io>(io: &mut I, enable: bool) -> Result<(), Error> {
        if enable {
            io.write32_clr(R_AX_PCIE_DMA_STOP1, B_AX_STOP_PCIEIO)?;
            io.write32_set(R_AX_PCIE_INIT_CFG1, B_AX_RXHCI_EN | B_AX_TXHCI_EN)?;
        } else {
            io.write32_set(R_AX_PCIE_DMA_STOP1, B_AX_STOP_PCIEIO)?;
            io.write32_clr(R_AX_PCIE_INIT_CFG1, B_AX_RXHCI_EN | B_AX_TXHCI_EN)?;
        }
        Ok(())
    }

    fn poll_dma_all_idle<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
        io.poll32(R_AX_PCIE_DMA_BUSY1, DMA_BUSY1_CHECK_V1, 10, 100, |v| {
            v & DMA_BUSY1_CHECK_V1 == 0
        })
        .map_err(|err| match err {
            IoError::Timeout { .. } => Error::DmaNotIdle,
            other => Error::Io(other),
        })?;
        io.poll32(
            R_AX_PCIE_DMA_BUSY1,
            B_AX_RXQ_BUSY | B_AX_RPQ_BUSY,
            10,
            100,
            |v| v & (B_AX_RXQ_BUSY | B_AX_RPQ_BUSY) == 0,
        )
        .map_err(|err| match err {
            IoError::Timeout { .. } => Error::DmaNotIdle,
            other => Error::Io(other),
        })?;
        Ok(())
    }

    /// `rtw89_pci_auto_refclk_cal(rtwdev, false)` via BAR2 DBI + MDIO.
    fn auto_refclk_cal_disable<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
        let rate_byte = io.dbi_read8(RTW89_PCIE_PHY_RATE)?;
        let speed = match rate_byte & RTW89_PCIE_PHY_RATE_MASK {
            0x1 => PciePhySpeed::Gen1,
            0x2 => PciePhySpeed::Gen2,
            other => return Err(Error::Io(IoError::UnsupportedPcieSpeed(other))),
        };
        let l1_orig = io.dbi_read8(RTW89_PCIE_L1_CTRL)?;
        let l1_cleared = if l1_orig & RTW89_PCIE_BIT_L1 != 0 {
            io.dbi_write8(RTW89_PCIE_L1_CTRL, l1_orig & !RTW89_PCIE_BIT_L1)?;
            true
        } else {
            false
        };
        let mdio_result = (|| -> Result<(), Error> {
            let val = io.mdio_read16(RAC_CTRL_PPR_V1, speed)?;
            if val & B_AX_CALIB_EN != 0 {
                io.mdio_write16(RAC_CTRL_PPR_V1, val & !B_AX_CALIB_EN, speed)?;
            }
            Ok(())
        })();
        if l1_cleared {
            io.dbi_write8(RTW89_PCIE_L1_CTRL, l1_orig)?;
        }
        mdio_result
    }
}

/// Encode one 8-byte `struct rtw89_pci_tx_bd_32` for a single 32-bit IOVA segment.
pub fn encode_txbd_32(length: u16, dma_addr: u32) -> [u8; BD_BYTES] {
    let mut out = [0u8; BD_BYTES];
    out[0..2].copy_from_slice(&length.to_le_bytes());
    out[2..4].copy_from_slice(&RTW89_PCI_TXBD_OPT_LS.to_le_bytes());
    out[4..8].copy_from_slice(&dma_addr.to_le_bytes());
    out
}

/// Encode one 8-byte `struct rtw89_pci_rx_bd_32` for a 32-bit RX buffer IOVA.
pub fn encode_rxbd_32(buf_size: u16, dma_addr: u32) -> [u8; BD_BYTES] {
    let mut out = [0u8; BD_BYTES];
    out[0..2].copy_from_slice(&buf_size.to_le_bytes());
    out[4..8].copy_from_slice(&dma_addr.to_le_bytes());
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wifi::realtek::rtw89::io::tests::MockIo;

    #[test]
    fn txbd_32_encoding_sets_length_ls_and_iova() {
        let bd = encode_txbd_32(2044, 0x1234_5678);
        assert_eq!(u16::from_le_bytes([bd[0], bd[1]]), 2044);
        assert_eq!(u16::from_le_bytes([bd[2], bd[3]]), RTW89_PCI_TXBD_OPT_LS);
        assert_eq!(u32::from_le_bytes([bd[4], bd[5], bd[6], bd[7]]), 0x1234_5678);
    }

    #[test]
    fn auto_refclk_cal_clears_calib_bit_and_restores_l1_ctrl() {
        let mut io = MockIo::new();
        io.dbi.insert(RTW89_PCIE_PHY_RATE, 0x2);
        io.dbi.insert(RTW89_PCIE_L1_CTRL, RTW89_PCIE_BIT_L1 | 0x05);
        io.mdio
            .insert((RAC_CTRL_PPR_V1, PciePhySpeed::Gen2), B_AX_CALIB_EN | 0x0042);

        PciDma::auto_refclk_cal_disable(&mut io).unwrap();

        assert_eq!(
            io.mdio.get(&(RAC_CTRL_PPR_V1, PciePhySpeed::Gen2)),
            Some(&0x0042)
        );
        assert_eq!(
            io.dbi.get(&RTW89_PCIE_L1_CTRL),
            Some(&(RTW89_PCIE_BIT_L1 | 0x05))
        );
    }
}
