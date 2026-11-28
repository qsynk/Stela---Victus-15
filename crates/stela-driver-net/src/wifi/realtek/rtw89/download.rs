// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2024 Realtek Corporation
//! AX DMAC/DLE/HFC pre-init and WCPU firmware download over PCIe `CH12` for
//! Realtek RTL8852BE-VT (`PCI 10EC:B520`), adapted from Linux `v6.14`
//! `rtw89/{mac.c,fw.c,core.c,rtw8852bt.c}`.
use super::{
    io::{Error as IoError, Rtw89Io, get_bits32, replace_bits32},
    pci::{Error as PciError, PciDma},
    registers::*,
};
use crate::wifi::realtek::firmware::AxImage;
use alloc::vec::Vec;

/// `rtw8852bt_dle_mem_pcie[RTW89_QTA_DLFW]` + `ext_wde_min_qt_wcpu` from
/// `rtw8852bt_dle_mem_pcie[RTW89_QTA_SCC]` (`wde_qt23.wcpu = 48`).
const WDE_DLFW_LNK_PAGES: u32 = 0;
const WDE_DLFW_UNLNK_PAGES: u32 = 4096;
const WDE_DLFW_PAGE_BYTES: u32 = 64;
const PLE_DLFW_LNK_PAGES: u32 = 64;
const DLE_BOUND_UNIT: u32 = 8 * 1024;
const EXT_WDE_MIN_QT_WCPU: u32 = 48;
const PLE_DLFW_C2H_QUOTA: u32 = 16;
const PLE_DLFW_H2C_QUOTA: u32 = 48;

/// `rtw89_mac_size.hfc_preccfg_pcie` H2C channel-12 fields.
const HFC_PCIE_H2C_PREC: u32 = 40;
const HFC_PCIE_H2C_FULL_COND: u32 = 0;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Error {
    Io(IoError),
    Pci(PciError),
    DmacNotEnabled(u32),
    WcpuAlreadyEnabled,
    H2cPathNotReady,
    ChecksumFail,
    SecurityFail,
    ChipVersionMismatch,
    FirmwareNotReady { status: u8 },
    HeaderTooLarge(usize),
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

fn check_dmac_enabled<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    let val = io.read32(R_AX_DMAC_FUNC_EN)?;
    let required = B_AX_MAC_FUNC_EN | B_AX_DMAC_FUNC_EN;
    if val == R32_EA || val == R32_DEAD || (val & required) != required {
        return Err(Error::DmacNotEnabled(val));
    }
    Ok(())
}

fn write_wde_quota<I: Rtw89Io>(io: &mut I, reg: u32, min: u32, max: u32) -> Result<(), Error> {
    let val = replace_bits32(0, B_AX_WDE_MIN_SIZE_MASK, min)
        | replace_bits32(0, B_AX_WDE_MAX_SIZE_MASK, max);
    io.write32(reg, val)?;
    Ok(())
}

fn write_ple_quota<I: Rtw89Io>(io: &mut I, reg: u32, min: u32, max: u32) -> Result<(), Error> {
    let val = replace_bits32(0, B_AX_PLE_MIN_SIZE_MASK, min)
        | replace_bits32(0, B_AX_PLE_MAX_SIZE_MASK, max);
    io.write32(reg, val)?;
    Ok(())
}

/// `rtw89_mac_dmac_pre_init` for RTL8852BE-VT: enable DMAC/dispatcher/AXIDMA
/// clocks, configure DLE in `RTW89_QTA_DLFW` mode, and enable HFC for `CH12`
/// firmware download.
pub fn dmac_pre_init<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    // rtw89_mac_hci_func_en_ax
    io.write32(
        R_AX_DMAC_FUNC_EN,
        B_AX_MAC_FUNC_EN | B_AX_DMAC_FUNC_EN | B_AX_DISPATCHER_EN | B_AX_PKT_BUF_EN,
    )?;

    // rtw89_mac_dmac_func_pre_en_ax (RTL8852BT requires B_AX_AXIDMA_CLK_EN)
    io.write32(R_AX_DMAC_CLK_EN, B_AX_DISPATCHER_CLK_EN | B_AX_AXIDMA_CLK_EN)?;

    // rtw89_mac_dle_init(RTW89_QTA_DLFW, RTW89_QTA_SCC)
    check_dmac_enabled(io)?;
    io.write32_clr(R_AX_DMAC_FUNC_EN, B_AX_DLE_WDE_EN | B_AX_DLE_PLE_EN)?;
    io.write32_set(R_AX_DMAC_CLK_EN, B_AX_DLE_WDE_CLK_EN | B_AX_DLE_PLE_CLK_EN)?;

    let mut wde_cfg = io.read32(R_AX_WDE_PKTBUF_CFG)?;
    wde_cfg = replace_bits32(wde_cfg, B_AX_WDE_PAGE_SEL_MASK, S_AX_WDE_PAGE_SEL_64);
    wde_cfg = replace_bits32(wde_cfg, B_AX_WDE_START_BOUND_MASK, 0);
    wde_cfg = replace_bits32(wde_cfg, B_AX_WDE_FREE_PAGE_NUM_MASK, WDE_DLFW_LNK_PAGES);
    io.write32(R_AX_WDE_PKTBUF_CFG, wde_cfg)?;

    let ple_bound = (WDE_DLFW_LNK_PAGES + WDE_DLFW_UNLNK_PAGES) * WDE_DLFW_PAGE_BYTES
        / DLE_BOUND_UNIT;
    let mut ple_cfg = io.read32(R_AX_PLE_PKTBUF_CFG)?;
    ple_cfg = replace_bits32(ple_cfg, B_AX_PLE_PAGE_SEL_MASK, S_AX_PLE_PAGE_SEL_128);
    ple_cfg = replace_bits32(ple_cfg, B_AX_PLE_START_BOUND_MASK, ple_bound);
    ple_cfg = replace_bits32(ple_cfg, B_AX_PLE_FREE_PAGE_NUM_MASK, PLE_DLFW_LNK_PAGES);
    io.write32(R_AX_PLE_PKTBUF_CFG, ple_cfg)?;

    // wde_quota_cfg_ax (wde_qt4 + ext_wde_min_qt_wcpu = 48 from wde_qt23)
    write_wde_quota(io, R_AX_WDE_QTA0_CFG, 0, 0)?;
    write_wde_quota(io, R_AX_WDE_QTA1_CFG, EXT_WDE_MIN_QT_WCPU, 0)?;
    write_wde_quota(io, R_AX_WDE_QTA3_CFG, 0, 0)?;
    write_wde_quota(io, R_AX_WDE_QTA4_CFG, 0, 0)?;

    // ple_quota_cfg_ax (ple_qt13)
    for (reg, quota) in [
        (R_AX_PLE_QTA0_CFG, 0),
        (R_AX_PLE_QTA1_CFG, 0),
        (R_AX_PLE_QTA2_CFG, PLE_DLFW_C2H_QUOTA),
        (R_AX_PLE_QTA3_CFG, PLE_DLFW_H2C_QUOTA),
        (R_AX_PLE_QTA4_CFG, 0),
        (R_AX_PLE_QTA5_CFG, 0),
        (R_AX_PLE_QTA6_CFG, 0),
        (R_AX_PLE_QTA7_CFG, 0),
        (R_AX_PLE_QTA8_CFG, 0),
        (R_AX_PLE_QTA9_CFG, 0),
        (R_AX_PLE_QTA10_CFG, 0),
    ] {
        write_ple_quota(io, reg, quota, quota)?;
    }

    io.write32_set(R_AX_DMAC_FUNC_EN, B_AX_DLE_WDE_EN | B_AX_DLE_PLE_EN)?;
    io.poll32(R_AX_WDE_INI_STATUS, WDE_MGN_INI_RDY, 1, 2_000, |v| {
        (v & WDE_MGN_INI_RDY) == WDE_MGN_INI_RDY
    })?;
    io.poll32(R_AX_PLE_INI_STATUS, PLE_MGN_INI_RDY, 1, 2_000, |v| {
        (v & PLE_MGN_INI_RDY) == PLE_MGN_INI_RDY
    })?;

    // rtw89_mac_hfc_init(reset=true, en=false, h2c_en=true)
    check_dmac_enabled(io)?;
    io.write32_clr(R_AX_HCI_FC_CTRL, B_AX_HCI_FC_EN | B_AX_HCI_FC_CH12_EN)?;
    io.write32(
        R_AX_CH_PAGE_CTRL,
        replace_bits32(0, B_AX_PREC_PAGE_CH12_MASK, HFC_PCIE_H2C_PREC),
    )?;
    io.write32_mask(
        R_AX_HCI_FC_CTRL,
        B_AX_HCI_FC_CH12_FULL_COND_MASK,
        HFC_PCIE_H2C_FULL_COND,
    )?;
    io.write32_set(R_AX_HCI_FC_CTRL, B_AX_HCI_FC_CH12_EN)?;
    Ok(())
}

/// Build the 24-byte `struct rtw89_txwd_body` for a `CH12` H2C or FWDL packet
/// (`rtw89_core_fill_txdesc` on RTL8852BT).
pub fn encode_txwd_body(pkt_size: usize, fw_dl: bool) -> [u8; TXWD_BODY_LEN] {
    let mut body = [0u8; TXWD_BODY_LEN];
    let mut dword0 = RTW89_DMA_H2C << TXWD_BODY0_CHANNEL_DMA_SHIFT;
    if fw_dl {
        dword0 |= TXWD_BODY0_FW_DL;
    }
    let dword2 = (pkt_size as u32) & TXWD_BODY2_TXPKT_SIZE_MASK;
    body[0..4].copy_from_slice(&dword0.to_le_bytes());
    body[8..12].copy_from_slice(&dword2.to_le_bytes());
    body
}

fn encode_h2c_hdr0(cat: u32, class: u32, func: u32, seq: u8) -> u32 {
    cat | (class << 2) | (func << 8) | (u32::from(seq) << 24)
}

/// Build the tweaked v0 firmware header packet (`txwd_body` + 8-byte
/// `fwcmd_hdr` + fixed 32-byte header + 16-byte section headers, omitting any
/// dynamic header and setting `FW_HDR_W7_PART_SIZE = 2020`).
pub fn build_header_packet(image: &AxImage<'_>) -> Result<Vec<u8>, Error> {
    let base_hdr_len = image.header.len() + image.sections.len() * 16;
    let payload_len = H2C_HEADER_LEN + base_hdr_len;
    let total_len = TXWD_BODY_LEN + payload_len;
    if total_len > super::pci::FWCMD_SLOT_BYTES {
        return Err(Error::HeaderTooLarge(total_len));
    }

    let mut packet = Vec::with_capacity(total_len);
    packet.extend_from_slice(&encode_txwd_body(payload_len, false));

    // rtw89_h2c_pkt_set_hdr_fwdl(type=FWCMD_TYPE_H2C(0), cat=MAC(1), class=FWDL(3), func=0, seq=0)
    let hdr0 = encode_h2c_hdr0(H2C_CAT_MAC, H2C_CL_MAC_FWDL, H2C_FUNC_MAC_FWHDR_DL, 0);
    let hdr1 = (payload_len as u32) & 0x3fff;
    packet.extend_from_slice(&hdr0.to_le_bytes());
    packet.extend_from_slice(&hdr1.to_le_bytes());

    let hdr_start = packet.len();
    packet.extend_from_slice(image.header);
    for section in &image.sections {
        packet.extend_from_slice(section.descriptor);
    }

    // __rtw89_fw_download_tweak_hdr_v0: write FWDL_SECTION_PER_PKT_LEN into w7[15:0].
    let w7_offset = hdr_start + 28;
    let w7 = u32::from_le_bytes(packet[w7_offset..w7_offset + 4].try_into().unwrap());
    let tweaked = (w7 & !0xffff) | (FWDL_SECTION_PER_PKT_LEN as u32);
    packet[w7_offset..w7_offset + 4].copy_from_slice(&tweaked.to_le_bytes());
    Ok(packet)
}

/// `rtw89_mac_disable_cpu_ax` for RTL8852BT (`rtw89_is_rtl885xb`).
fn disable_cpu<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    io.write32_clr(R_AX_PLATFORM_ENABLE, B_AX_WCPU_EN)?;
    io.write32_clr(
        R_AX_WCPU_FW_CTRL,
        B_AX_WCPU_FWDL_EN | B_AX_H2C_PATH_RDY | B_AX_FWDL_PATH_RDY,
    )?;
    io.write32_clr(R_AX_SYS_CLK_CTRL, B_AX_CPU_CLK_EN)?;

    // rtw89_disable_fw_watchdog for rtw89_is_rtl885xb
    io.write32_clr(R_AX_PLATFORM_ENABLE, B_AX_APB_WRAP_EN)?;
    io.write32_set(R_AX_PLATFORM_ENABLE, B_AX_APB_WRAP_EN)?;

    io.write32_clr(R_AX_PLATFORM_ENABLE, B_AX_PLATFORM_EN)?;
    io.write32_set(R_AX_PLATFORM_ENABLE, B_AX_PLATFORM_EN)?;
    Ok(())
}

/// `rtw89_mac_enable_cpu_ax(boot_reason=0, dlfw=true)` for RTL8852BT.
fn enable_wcpu_fwdl<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    if io.read32(R_AX_PLATFORM_ENABLE)? & B_AX_WCPU_EN != 0 {
        return Err(Error::WcpuAlreadyEnabled);
    }
    for reg in [
        R_AX_UDM1,
        R_AX_UDM2,
        R_AX_HALT_H2C_CTRL,
        R_AX_HALT_C2H_CTRL,
        R_AX_HALT_H2C,
        R_AX_HALT_C2H,
    ] {
        io.write32(reg, 0)?;
    }
    io.write32_set(R_AX_SYS_CLK_CTRL, B_AX_CPU_CLK_EN)?;

    let mut ctrl = io.read32(R_AX_WCPU_FW_CTRL)?;
    ctrl &= !(B_AX_WCPU_FWDL_EN | B_AX_H2C_PATH_RDY | B_AX_FWDL_PATH_RDY);
    ctrl = replace_bits32(ctrl, B_AX_WCPU_FWDL_STS_MASK, u32::from(FWDL_INITIAL_STATE));
    ctrl |= B_AX_WCPU_FWDL_EN;
    io.write32(R_AX_WCPU_FW_CTRL, ctrl)?;

    // rtw89_is_rtl885xb requires SEC_IDMEM_SIZE_CONFIG = 0x2 before enabling WCPU.
    io.write32_mask(R_AX_SEC_CTRL, B_AX_SEC_IDMEM_SIZE_CONFIG_MASK, 0x2)?;
    io.write16_mask(R_AX_BOOT_REASON, B_AX_BOOT_REASON_MASK, 0)?;
    io.write32_set(R_AX_PLATFORM_ENABLE, B_AX_WCPU_EN)?;
    Ok(())
}

/// Execute `__rtw89_fw_download`: reset and enable WCPU for FWDL, wait for
/// `H2C_PATH_RDY`, stream the tweaked firmware header and all section chunks
/// over `CH12`, and wait for `FWDL_WCPU_FW_INIT_RDY`.
pub fn download_firmware<I: Rtw89Io>(
    io: &mut I,
    pci: &mut PciDma,
    image: &AxImage<'_>,
) -> Result<(), Error> {
    let header_packet = build_header_packet(image)?;

    disable_cpu(io)?;
    enable_wcpu_fwdl(io)?;

    // rtw89_fwdl_check_path_ready_ax(h2c_or_fwdl=true)
    io.poll32(R_AX_WCPU_FW_CTRL, B_AX_H2C_PATH_RDY, 1, FWDL_WAIT_US, |v| {
        v & B_AX_H2C_PATH_RDY != 0
    })
    .map_err(|err| match err {
        IoError::Timeout { .. } => Error::H2cPathNotReady,
        other => Error::Io(other),
    })?;

    pci.submit_fwcmd(io, &header_packet)?;

    let mut chunk_packet = Vec::with_capacity(TXWD_BODY_LEN + FWDL_SECTION_PER_PKT_LEN);
    for section in &image.sections {
        for chunk in section.data.chunks(FWDL_SECTION_PER_PKT_LEN) {
            chunk_packet.clear();
            chunk_packet.extend_from_slice(&encode_txwd_body(chunk.len(), true));
            chunk_packet.extend_from_slice(chunk);
            pci.submit_fwcmd(io, &chunk_packet)?;
        }
    }

    pci.drain_fwcmd(io)?;
    io.delay_us(5_000);

    // rtw89_fw_check_rdy
    let mut last_status = 0u8;
    let ready = io.poll32(
        R_AX_WCPU_FW_CTRL,
        B_AX_WCPU_FWDL_STS_MASK,
        1,
        FWDL_WAIT_US,
        |word| {
            last_status = get_bits32(word, B_AX_WCPU_FWDL_STS_MASK) as u8;
            last_status == FWDL_WCPU_FW_INIT_RDY
        },
    );
    match ready {
        Ok(_) => Ok(()),
        Err(IoError::Timeout { .. }) => match last_status {
            FWDL_CHECKSUM_FAIL => Err(Error::ChecksumFail),
            FWDL_SECURITY_FAIL => Err(Error::SecurityFail),
            FWDL_CV_NOT_MATCH => Err(Error::ChipVersionMismatch),
            status => Err(Error::FirmwareNotReady { status }),
        },
        Err(other) => Err(Error::Io(other)),
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use crate::wifi::realtek::{
        beacon::tests::{Domain, Model, Source},
        firmware::Rtw89,
        rtw89::io::tests::MockIo,
    };
    use alloc::sync::Arc;
    use std::sync::Mutex;

    fn minimal_ax_mfw() -> Vec<u8> {
        let mut hdr = [0u8; 32];
        hdr[4..8].copy_from_slice(&[0, 29, 122, 2]);
        hdr[8..12].copy_from_slice(&0x1234_5678u32.to_le_bytes());
        // w3: hdr_len=64 (32 + 1*16 + 16 dyn), hdr_ver=0
        hdr[12..16].copy_from_slice(&(64u32 << 16).to_le_bytes());
        // w6: section_num = 1
        hdr[24..28].copy_from_slice(&(1u32 << 8).to_le_bytes());
        // w7: part_size = 512 (must be overwritten to 2020), dyn_hdr_en = 1, idmem = 2
        hdr[28..32].copy_from_slice(&(512u32 | (1 << 16) | (2 << 18)).to_le_bytes());

        let mut sec = [0u8; 16];
        sec[0..4].copy_from_slice(&0x1897_0000u32.to_le_bytes());
        sec[4..8].copy_from_slice(&(2500u32 | (2 << 24)).to_le_bytes());

        let mut dyn_hdr = [0u8; 16];
        dyn_hdr[0..4].copy_from_slice(&16u32.to_le_bytes());

        let mut image = Vec::new();
        image.extend_from_slice(&hdr);
        image.extend_from_slice(&sec);
        image.extend_from_slice(&dyn_hdr);
        image.resize(image.len() + 2500, 0x5a);

        let mut mfw = vec![0u8; 32];
        mfw[0] = 0xff;
        mfw[1] = 1;
        mfw[16] = 0; // cut 0
        mfw[17] = 5; // NORMAL_CE
        mfw[20..24].copy_from_slice(&32u32.to_le_bytes());
        mfw[24..28].copy_from_slice(&(image.len() as u32).to_le_bytes());
        mfw.extend_from_slice(&image);
        mfw
    }

    #[test]
    fn dmac_pre_init_programs_dlfw_quotas_and_hfc_h2c() {
        let mut io = MockIo::new();
        dmac_pre_init(&mut io).unwrap();

        assert_eq!(
            io.read32(R_AX_DMAC_CLK_EN),
            Ok(B_AX_DISPATCHER_CLK_EN
                | B_AX_AXIDMA_CLK_EN
                | B_AX_DLE_WDE_CLK_EN
                | B_AX_DLE_PLE_CLK_EN)
        );
        assert_eq!(
            io.read32_mask(R_AX_PLE_PKTBUF_CFG, B_AX_PLE_START_BOUND_MASK),
            Ok(32)
        );
        assert_eq!(
            io.read32_mask(R_AX_WDE_QTA1_CFG, B_AX_WDE_MIN_SIZE_MASK),
            Ok(EXT_WDE_MIN_QT_WCPU)
        );
        assert_eq!(
            io.read32_mask(R_AX_PLE_QTA2_CFG, B_AX_PLE_MIN_SIZE_MASK),
            Ok(PLE_DLFW_C2H_QUOTA)
        );
        assert_eq!(
            io.read32_mask(R_AX_PLE_QTA3_CFG, B_AX_PLE_MIN_SIZE_MASK),
            Ok(PLE_DLFW_H2C_QUOTA)
        );
        assert_eq!(
            io.read32_mask(R_AX_CH_PAGE_CTRL, B_AX_PREC_PAGE_CH12_MASK),
            Ok(HFC_PCIE_H2C_PREC)
        );
        assert_eq!(io.read32(R_AX_HCI_FC_CTRL), Ok(B_AX_HCI_FC_CH12_EN));
    }

    #[test]
    fn header_packet_strips_dynamic_header_and_sets_2020_part_size() {
        let mfw = minimal_ax_mfw();
        let parsed = Rtw89::parse(&mfw, 0).unwrap();
        let packet = build_header_packet(&parsed.image).unwrap();

        // 24-byte TXWD + 8-byte H2C hdr + 32-byte fixed hdr + 16-byte section hdr
        assert_eq!(packet.len(), 24 + 8 + 48);
        assert_eq!(
            u32::from_le_bytes(packet[0..4].try_into().unwrap()),
            RTW89_DMA_H2C << TXWD_BODY0_CHANNEL_DMA_SHIFT
        );
        assert_eq!(u32::from_le_bytes(packet[8..12].try_into().unwrap()), 56);
        assert_eq!(
            u32::from_le_bytes(packet[24..28].try_into().unwrap()),
            H2C_CAT_MAC | (H2C_CL_MAC_FWDL << 2)
        );
        assert_eq!(u32::from_le_bytes(packet[28..32].try_into().unwrap()), 56);
        let w7 = u32::from_le_bytes(packet[32 + 28..32 + 32].try_into().unwrap());
        assert_eq!(w7 & 0xffff, FWDL_SECTION_PER_PKT_LEN as u32);
    }

    #[test]
    fn end_to_end_pcie_dma_and_firmware_download_reclaims_rings_on_stop() {
        let model = Arc::new(Mutex::new(Model::default()));
        let domain = Arc::new(Domain(model.clone()));
        let mut pci = PciDma::allocate(&Source, domain).unwrap();
        assert_eq!(model.lock().unwrap().mappings.len(), 10);

        let mut io = MockIo::new();
        io.dbi.insert(RTW89_PCIE_PHY_RATE, 0x2);
        io.fwdl_ready_after_kicks = 3; // 1 header + 2 chunks for 2500-byte section

        dmac_pre_init(&mut io).unwrap();
        // SAFETY: deterministic in-memory mock IO and test DMA model.
        unsafe { pci.mac_pre_init(&mut io) }.unwrap();

        let mfw = minimal_ax_mfw();
        let parsed = Rtw89::parse(&mfw, 0).unwrap();
        download_firmware(&mut io, &mut pci, &parsed.image).unwrap();

        assert_eq!(io.ch12_kicks, 3);
        assert!(io.delays_us >= 5_000);
        assert!(!io.writes.is_empty());
        assert_eq!(
            io.read32_mask(R_AX_SEC_CTRL, B_AX_SEC_IDMEM_SIZE_CONFIG_MASK),
            Ok(0x2)
        );

        pci.stop_and_drain(&mut io).unwrap();
        assert!(model.lock().unwrap().mappings.is_empty());
    }
}
