// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2024 Realtek Corporation
//! AX MAC/DMAC/CMAC initialization, SCC DLE/HFC partitioning, PCIe LTR & queue
//! release, Port 0 configuration, RX filtering, and BT-coex RF-switch grant
//! (`GNT_WL`) for Realtek RTL8852BE-VT (`PCI 10EC:B520`), adapted from Linux
//! `v6.14` `rtw89/{mac.c,pci.c,rtw8852b_common.c,rtw8852bt.c}`.
use super::{
    io::{Error as IoError, Rtw89Io, replace_bits16, replace_bits32},
    registers::*,
};

/// Default scan-mode RX filter: accepts broadcast, multicast, A1-matched
/// frames, and power-management frames without requiring a BSSID CAM match so
/// beacons and probe responses from any AP on the tuned channel reach the host.
pub const RX_FLTR_SCAN: u32 = B_AX_A_A1_MATCH | B_AX_A_BC | B_AX_A_MC | B_AX_A_PWR_MGNT;

/// Associated station RX filter: enables address-CAM matching for unicast,
/// broadcast, and beacons from the joined BSS while still forwarding
/// A1-matched frames.
pub const RX_FLTR_ASSOC: u32 = B_AX_A_A1_MATCH
    | B_AX_A_BC
    | B_AX_A_MC
    | B_AX_A_UC_CAM_MATCH
    | B_AX_A_BC_CAM_MATCH
    | B_AX_A_BCN_CHK_EN
    | B_AX_A_PWR_MGNT;

/// Why an AX MAC initialization or configuration step failed.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Error {
    Io(IoError),
    MacNotEnabled,
    DleNotReady { ple: bool },
    StaSchedulerTimeout,
    AddrCamTimeout,
    BaCamResetTimeout,
    LtrErrorRegister(u32),
}

impl From<IoError> for Error {
    fn from(error: IoError) -> Self {
        Self::Io(error)
    }
}

/// AX hardware port network type (`enum rtw89_net_type`).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u32)]
pub enum NetType {
    NoLink = 0,
    AdHoc = 1,
    Infra = 2,
    Ap = 3,
}

/// Per-band BT/WL antenna grant override (`struct rtw89_mac_ax_gnt`).
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct CoexGntBand {
    pub gnt_bt: bool,
    pub gnt_bt_sw_en: bool,
    pub gnt_wl: bool,
    pub gnt_wl_sw_en: bool,
}

/// Dual-path (S0 / S1) antenna switch grant override (`struct rtw89_mac_ax_coex_gnt`).
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct CoexGnt {
    pub band: [CoexGntBand; 2],
}

impl CoexGnt {
    /// Force both RF paths' shared antenna switch onto Wi-Fi (`GNT_WL=1, GNT_BT=0`)
    /// so the combo card's RF switch is not parked on Bluetooth during Wi-Fi
    /// bring-up, calibration, or single-mode operation.
    pub const fn wl_only() -> Self {
        let wl = CoexGntBand {
            gnt_bt: false,
            gnt_bt_sw_en: true,
            gnt_wl: true,
            gnt_wl_sw_en: true,
        };
        Self { band: [wl, wl] }
    }
}

/// SCC HFC channel quota table (`rtw8852bt_hfc_chcfg_pcie`), indexed by DMA
/// channel `0..=11` (`ACH0..3`, `ACH4..7` masked, `B0MG=8`, `B0HI=9`,
/// `B1MG=10` masked, `B1HI=11` masked).
const HFC_SCC_CH_CFG: [(u32, u32, u32); 12] = [
    (16, 742, 0), // ACH0
    (16, 742, 0), // ACH1
    (16, 742, 0), // ACH2
    (16, 742, 0), // ACH3
    (0, 0, 0),    // ACH4 (masked on 8852BT)
    (0, 0, 0),    // ACH5 (masked on 8852BT)
    (0, 0, 0),    // ACH6 (masked on 8852BT)
    (0, 0, 0),    // ACH7 (masked on 8852BT)
    (15, 743, 0), // CH8 / B0MGQ
    (15, 743, 0), // CH9 / B0HIQ
    (0, 0, 0),    // CH10 / B1MGQ (masked on 8852BT)
    (0, 0, 0),    // CH11 / B1HIQ (masked on 8852BT)
];

/// RTL8852BT masked DMA channels (`rtw8852bt_chip_info.dma_ch_mask`).
const DMA_CH_MASK_8852BT: u32 = (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 10) | (1 << 11);

/// RTL8852BT SCC DLE quotas (`wde_size23`, `ple_size9`, `wde_qt23`, `ple_qt57`, `ple_qt59`).
const WDE_SCC_LNK_PAGES: u32 = 1022;
const WDE_SCC_UNLNK_PAGES: u32 = 2;
const WDE_SCC_PAGE_BYTES: u32 = 64;
const PLE_SCC_LNK_PAGES: u32 = 2288;
const PLE_SCC_PAGE_BYTES: u32 = 128;
const PLE_SCC_C0_RX_QTA: u32 = 178;

const WDE_SCC_QUOTAS: [(u32, u32, u32); 4] = [
    (R_AX_WDE_QTA0_CFG, 958, 958), // hif
    (R_AX_WDE_QTA1_CFG, 48, 48),   // wcpu
    (R_AX_WDE_QTA3_CFG, 0, 0),     // pkt_in
    (R_AX_WDE_QTA4_CFG, 16, 16),   // cpu_io
];

const PLE_SCC_QUOTAS: [(u32, u32, u32); 11] = [
    (R_AX_PLE_QTA0_CFG, 147, 147),              // cma0_tx
    (R_AX_PLE_QTA1_CFG, 0, 0),                  // cma1_tx
    (R_AX_PLE_QTA2_CFG, 16, 32),                // c2h
    (R_AX_PLE_QTA3_CFG, 20, 20),                // h2c
    (R_AX_PLE_QTA4_CFG, 13, 1860),              // wcpu
    (R_AX_PLE_QTA5_CFG, 13, 13),                // mpdu_proc
    (R_AX_PLE_QTA6_CFG, PLE_SCC_C0_RX_QTA, 2025), // cma0_dma
    (R_AX_PLE_QTA7_CFG, 0, 0),                  // cma1_dma
    (R_AX_PLE_QTA8_CFG, 32, 1879),              // bb_rpt
    (R_AX_PLE_QTA9_CFG, 14, 14),                // wd_rel
    (R_AX_PLE_QTA10_CFG, 8, 24),                // cpu_io
];

/// `rtw89_mac_check_mac_en_ax` for DMAC.
pub fn check_dmac_en<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    let val = io.read32(R_AX_DMAC_FUNC_EN)?;
    let req = B_AX_MAC_FUNC_EN | B_AX_DMAC_FUNC_EN;
    if val == R32_EA || val == R32_DEAD || (val & req) != req {
        return Err(Error::MacNotEnabled);
    }
    Ok(())
}

/// `rtw89_mac_check_mac_en_ax` for CMAC0.
pub fn check_cmac0_en<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    let val = io.read32(R_AX_CMAC_FUNC_EN)?;
    if val == R32_EA || val == R32_DEAD || (val & B_AX_CMAC_EN) != B_AX_CMAC_EN {
        return Err(Error::MacNotEnabled);
    }
    Ok(())
}

/// `__rtw8852bx_mac_enable_bb_rf` for `RTL8852BT`: release BB/AFE resets,
/// configure S0/S1 LDO voltage selection, power on S0/S1 RF front-end rails via
/// `XTAL_SI`, and select PHY register access timing.
pub fn enable_bb_rf<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    io.write8_set(R_AX_SYS_FUNC_EN, B_AX_FEN_BBRSTB | B_AX_FEN_BB_GLB_RSTN)?;
    io.write32_mask(R_AX_SPS_DIG_ON_CTRL0, B_AX_REG_ZCDC_H_MASK, 0x1)?;
    io.write32_set(R_AX_WLRF_CTRL, B_AX_AFC_AFEDIG)?;
    io.write32_clr(R_AX_WLRF_CTRL, B_AX_AFC_AFEDIG)?;
    io.write32_set(R_AX_WLRF_CTRL, B_AX_AFC_AFEDIG)?;

    let mut afe = io.read32(R_AX_AFE_OFF_CTRL1)?;
    afe = replace_bits32(afe, B_AX_S0_LDO_VSEL_F_MASK, 0x1);
    afe = replace_bits32(afe, B_AX_S1_LDO_VSEL_F_MASK, 0x1);
    io.write32(R_AX_AFE_OFF_CTRL1, afe)?;

    io.xtal_si_write(XTAL_SI_WL_RFC_S0, 0xc7, FULL_BIT_MASK)?;
    io.xtal_si_write(XTAL_SI_WL_RFC_S1, 0xc7, FULL_BIT_MASK)?;
    io.write8(R_AX_PHYREG_SET, PHYREG_SET_XYN_CYCLE)?;
    Ok(())
}

/// `__rtw8852bx_mac_disable_bb_rf`: assert BB resets and disable RF S0/S1 rails.
pub fn disable_bb_rf<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    io.write32_clr(R_AX_WLRF_CTRL, B_AX_AFC_AFEDIG)?;
    io.write8_clr(R_AX_SYS_FUNC_EN, B_AX_FEN_BBRSTB | B_AX_FEN_BB_GLB_RSTN)?;

    let s0 = io.xtal_si_read(XTAL_SI_WL_RFC_S0)? & !XTAL_SI_RF00S_EN;
    io.xtal_si_write(XTAL_SI_WL_RFC_S0, s0, FULL_BIT_MASK)?;
    let s1 = io.xtal_si_read(XTAL_SI_WL_RFC_S1)? & !XTAL_SI_RF10S_EN;
    io.xtal_si_write(XTAL_SI_WL_RFC_S1, s1, FULL_BIT_MASK)?;
    Ok(())
}

/// `sys_init_ax` (`dmac_func_en_ax` + `cmac_func_en_ax(0, true)` + `chip_func_en_ax`).
pub fn sys_init_ax<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    let dmac_en = B_AX_MAC_FUNC_EN
        | B_AX_DMAC_FUNC_EN
        | B_AX_MAC_SEC_EN
        | B_AX_DISPATCHER_EN
        | B_AX_DLE_CPUIO_EN
        | B_AX_PKT_IN_EN
        | B_AX_DMAC_TBL_EN
        | B_AX_PKT_BUF_EN
        | B_AX_STA_SCH_EN
        | B_AX_TXPKT_CTRL_EN
        | B_AX_WD_RLS_EN
        | B_AX_MPDU_PROC_EN
        | B_AX_DMAC_CRPRT;
    io.write32(R_AX_DMAC_FUNC_EN, dmac_en)?;

    let dmac_clk = B_AX_MAC_SEC_CLK_EN
        | B_AX_DISPATCHER_CLK_EN
        | B_AX_DLE_CPUIO_CLK_EN
        | B_AX_PKT_IN_CLK_EN
        | B_AX_STA_SCH_CLK_EN
        | B_AX_TXPKT_CTRL_CLK_EN
        | B_AX_WD_RLS_CLK_EN
        | B_AX_BBRPT_CLK_EN
        | B_AX_AXIDMA_CLK_EN;
    io.write32(R_AX_DMAC_CLK_EN, dmac_clk)?;

    let cmac_clk = B_AX_CMAC_CKEN
        | B_AX_PHYINTF_CKEN
        | B_AX_CMAC_DMA_CKEN
        | B_AX_PTCLTOP_CKEN
        | B_AX_SCHEDULER_CKEN
        | B_AX_TMAC_CKEN
        | B_AX_RMAC_CKEN;
    let cmac_en = B_AX_CMAC_EN
        | B_AX_CMAC_TXEN
        | B_AX_CMAC_RXEN
        | B_AX_PHYINTF_EN
        | B_AX_CMAC_DMA_EN
        | B_AX_PTCLTOP_EN
        | B_AX_SCHEDULER_EN
        | B_AX_TMAC_EN
        | B_AX_RMAC_EN
        | B_AX_CMAC_CRPRT;
    io.write32_set(R_AX_CK_EN, cmac_clk)?;
    io.write32_set(R_AX_CMAC_FUNC_EN, cmac_en)?;

    // chip_func_en_ax for RTL885xB
    io.write32_set(R_AX_SPS_DIG_ON_CTRL0, B_AX_OCP_L1_MASK)?;
    Ok(())
}

/// `rtw89_mac_dle_init(..., RTW89_QTA_SCC, INVALID)` for `RTL8852BT` PCIe.
pub fn dle_init_scc<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    check_dmac_en(io)?;
    io.write32_clr(R_AX_DMAC_FUNC_EN, B_AX_DLE_WDE_EN | B_AX_DLE_PLE_EN)?;
    io.write32_set(R_AX_DMAC_CLK_EN, B_AX_DLE_WDE_CLK_EN | B_AX_DLE_PLE_CLK_EN)?;

    // WDE mix config: 64-byte pages, start bound 0, 1022 linked pages (+ 2 unlinked).
    let mut wde = io.read32(R_AX_WDE_PKTBUF_CFG)?;
    wde = replace_bits32(wde, B_AX_WDE_PAGE_SEL_MASK, S_AX_WDE_PAGE_SEL_64);
    wde = replace_bits32(wde, B_AX_WDE_START_BOUND_MASK, 0);
    wde = replace_bits32(wde, B_AX_WDE_FREE_PAGE_NUM_MASK, WDE_SCC_LNK_PAGES);
    io.write32(R_AX_WDE_PKTBUF_CFG, wde)?;

    // PLE mix config: 128-byte pages, start bound 8, 2288 linked pages (+ 16 unlinked).
    let ple_bound = (WDE_SCC_LNK_PAGES + WDE_SCC_UNLNK_PAGES) * WDE_SCC_PAGE_BYTES / DLE_BOUND_UNIT;
    let mut ple = io.read32(R_AX_PLE_PKTBUF_CFG)?;
    ple = replace_bits32(ple, B_AX_PLE_PAGE_SEL_MASK, S_AX_PLE_PAGE_SEL_128);
    ple = replace_bits32(ple, B_AX_PLE_START_BOUND_MASK, ple_bound);
    ple = replace_bits32(ple, B_AX_PLE_FREE_PAGE_NUM_MASK, PLE_SCC_LNK_PAGES);
    io.write32(R_AX_PLE_PKTBUF_CFG, ple)?;

    for &(reg, min_qt, max_qt) in &WDE_SCC_QUOTAS {
        let val = replace_bits32(0, B_AX_WDE_MIN_SIZE_MASK, min_qt)
            | replace_bits32(0, B_AX_WDE_MAX_SIZE_MASK, max_qt);
        io.write32(reg, val)?;
    }
    for &(reg, min_qt, max_qt) in &PLE_SCC_QUOTAS {
        let val = replace_bits32(0, B_AX_PLE_MIN_SIZE_MASK, min_qt)
            | replace_bits32(0, B_AX_PLE_MAX_SIZE_MASK, max_qt);
        io.write32(reg, val)?;
    }

    io.write32_set(R_AX_DMAC_FUNC_EN, B_AX_DLE_WDE_EN | B_AX_DLE_PLE_EN)?;
    io.poll32(R_AX_WDE_INI_STATUS, WDE_MGN_INI_RDY, 1, 2_000, |v| {
        v & WDE_MGN_INI_RDY == WDE_MGN_INI_RDY
    })
    .map_err(|err| match err {
        IoError::Timeout { .. } => Error::DleNotReady { ple: false },
        other => Error::Io(other),
    })?;
    io.poll32(R_AX_PLE_INI_STATUS, PLE_MGN_INI_RDY, 1, 2_000, |v| {
        v & PLE_MGN_INI_RDY == PLE_MGN_INI_RDY
    })
    .map_err(|err| match err {
        IoError::Timeout { .. } => Error::DleNotReady { ple: true },
        other => Error::Io(other),
    })?;
    Ok(())
}

/// `rtw89_mac_hfc_init(..., reset=true, en=true, h2c_en=true)` for `RTL8852BT` SCC PCIe.
pub fn hfc_init_scc<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    check_dmac_en(io)?;
    io.write32_clr(R_AX_HCI_FC_CTRL, B_AX_HCI_FC_EN | B_AX_HCI_FC_CH12_EN)?;

    for (ch, &(min_pg, max_pg, grp)) in HFC_SCC_CH_CFG.iter().enumerate() {
        if DMA_CH_MASK_8852BT & (1u32 << ch) != 0 {
            continue;
        }
        let val = replace_bits32(0, B_AX_MIN_PG_MASK, min_pg)
            | replace_bits32(0, B_AX_MAX_PG_MASK, max_pg)
            | if grp != 0 { B_AX_GRP } else { 0 };
        io.write32(R_AX_ACH0_PAGE_CTRL + (ch as u32) * 4, val)?;
    }

    // rtw8852bt_hfc_pubcfg_pcie = { grp0: 958, grp1: 0, pub_max: 958, wp_thrd: 0 }
    let pub1 = replace_bits32(0, B_AX_PUBPG_G0_MASK, 958) | replace_bits32(0, B_AX_PUBPG_G1_MASK, 0);
    io.write32(R_AX_PUB_PAGE_CTRL1, pub1)?;
    io.write32(R_AX_WP_PAGE_CTRL2, replace_bits32(0, B_AX_WP_THRD_MASK, 0))?;

    // hfc_preccfg_pcie = { ch011_prec: 2, h2c_prec: 40, wp_ch07: 0, wp_ch811: 0,
    //                      ch011_full_cond: 1, h2c_full_cond: 0, wp_ch07: 0, wp_ch811: 0 }
    let ch_ctrl = replace_bits32(0, B_AX_PREC_PAGE_CH011_MASK, 2)
        | replace_bits32(0, B_AX_PREC_PAGE_CH12_MASK, 40);
    io.write32(R_AX_CH_PAGE_CTRL, ch_ctrl)?;
    io.write32(R_AX_PUB_PAGE_CTRL2, replace_bits32(0, B_AX_PUBPG_ALL_MASK, 958))?;
    io.write32(R_AX_WP_PAGE_CTRL1, 0)?;

    let mut fc = io.read32(R_AX_HCI_FC_CTRL)?;
    fc = replace_bits32(fc, B_AX_HCI_FC_MODE_MASK, 0); // RTW89_HCIFC_POH
    fc = replace_bits32(fc, B_AX_HCI_FC_WD_FULL_COND_MASK, 1);
    fc = replace_bits32(fc, B_AX_HCI_FC_CH12_FULL_COND_MASK, 0);
    fc = replace_bits32(fc, B_AX_HCI_FC_WP_CH07_FULL_COND_MASK, 0);
    fc = replace_bits32(fc, B_AX_HCI_FC_WP_CH811_FULL_COND_MASK, 0);
    fc |= B_AX_HCI_FC_EN | B_AX_HCI_FC_CH12_EN;
    io.write32(R_AX_HCI_FC_CTRL, fc)?;
    io.delay_us(10);

    // Observe per-channel and public page info registers just as Linux does.
    for ch in 0..12u32 {
        if DMA_CH_MASK_8852BT & (1u32 << ch) != 0 {
            continue;
        }
        let _ = io.read32(R_AX_ACH0_PAGE_INFO + ch * 4)?;
    }
    let _ = io.read32(R_AX_PUB_PAGE_INFO1)?;
    let _ = io.read32(R_AX_PUB_PAGE_INFO2)?;
    let _ = io.read32(R_AX_PUB_PAGE_INFO3)?;
    let _ = io.read32(R_AX_WP_PAGE_INFO1)?;
    Ok(())
}

/// `sta_sch_init_ax` for `RTL8852BT`.
pub fn sta_sch_init_ax<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    check_dmac_en(io)?;
    io.write8_set(R_AX_SS_CTRL, B_AX_SS_EN)?;
    io.poll32(R_AX_SS_CTRL, B_AX_SS_INIT_DONE_1, 1, 2_000, |v| {
        v & B_AX_SS_INIT_DONE_1 != 0
    })
    .map_err(|err| match err {
        IoError::Timeout { .. } => Error::StaSchedulerTimeout,
        other => Error::Io(other),
    })?;
    io.write32_set(R_AX_SS_CTRL, B_AX_SS_WARM_INIT_FLG)?;
    io.write32_clr(R_AX_SS_CTRL, B_AX_SS_NONEMPTY_SS2FINFO_EN)?;
    Ok(())
}

/// `mpdu_proc_init_ax`.
pub fn mpdu_proc_init_ax<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    check_dmac_en(io)?;
    io.write32(R_AX_ACTION_FWD0, TRXCFG_MPDU_PROC_ACT_FRWD)?;
    io.write32(R_AX_TF_FWD, TRXCFG_MPDU_PROC_TF_FRWD)?;
    io.write32_set(R_AX_MPDU_PROC, B_AX_APPEND_FCS | B_AX_A_ICV_ERR)?;
    io.write32(R_AX_CUT_AMSDU_CTRL, TRXCFG_MPDU_PROC_CUT_CTRL)?;
    Ok(())
}

/// `sec_eng_init_ax` configured for host software crypto: clocks are enabled
/// while `B_AX_SEC_TX_ENC` / `B_AX_SEC_RX_DEC` remain cleared so WPA2/WPA3 CCMP
/// frames encrypted/decrypted in software pass through unmodified.
pub fn sec_eng_init_sw_crypto<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    check_dmac_en(io)?;
    let mut ctrl = io.read32(R_AX_SEC_ENG_CTRL)?;
    ctrl |= B_AX_CLK_EN_CGCMP | B_AX_CLK_EN_WAPI | B_AX_CLK_EN_WEP_TKIP;
    ctrl &= !(B_AX_SEC_TX_ENC
        | B_AX_SEC_RX_DEC
        | B_AX_MC_DEC
        | B_AX_BC_DEC
        | B_AX_TX_PARTIAL_MODE);
    io.write32(R_AX_SEC_ENG_CTRL, ctrl)?;

    let mut mpdu = io.read32(R_AX_SEC_MPDU_PROC)?;
    mpdu &= !(B_AX_APPEND_ICV | B_AX_APPEND_MIC);
    io.write32(R_AX_SEC_MPDU_PROC, mpdu)?;
    Ok(())
}

/// `cmac_init_ax` for CMAC0 on `RTL8852BT` PCIe.
pub fn cmac_init_ax<I: Rtw89Io>(io: &mut I, rx_fltr: u32) -> Result<(), Error> {
    check_cmac0_en(io)?;

    // 1. scheduler_init_ax
    io.write32_mask(R_AX_PREBKF_CFG_1, B_AX_SIFS_MACTXEN_T1_MASK, SIFS_MACTXEN_T1)?;
    io.write32_set(R_AX_SCH_EXT_CTRL, B_AX_PORT_RST_TSF_ADV)?;
    io.write32_clr(R_AX_CCA_CFG_0, B_AX_BTCCA_EN)?;
    io.write32_mask(R_AX_PREBKF_CFG_0, B_AX_PREBKF_TIME_MASK, SCH_PREBKF_24US)?;

    // 2. addr_cam_init_ax
    let mut cam = io.read32(R_AX_ADDR_CAM_CTRL)?;
    cam |= replace_bits32(0, B_AX_ADDR_CAM_RANGE_MASK, 0x7f)
        | B_AX_ADDR_CAM_CLR
        | B_AX_ADDR_CAM_EN;
    io.write32(R_AX_ADDR_CAM_CTRL, cam)?;
    io.poll16(R_AX_ADDR_CAM_CTRL, B_AX_ADDR_CAM_CLR as u16, 1, 2_000, |v| {
        v & (B_AX_ADDR_CAM_CLR as u16) == 0
    })
    .map_err(|err| match err {
        IoError::Timeout { .. } => Error::AddrCamTimeout,
        other => Error::Io(other),
    })?;

    // 3. rx_fltr_init_ax
    io.write32(R_AX_MGNT_FLTR, RX_FLTR_FRAME_TO_HOST)?;
    io.write32(R_AX_CTRL_FLTR, RX_FLTR_FRAME_TO_HOST)?;
    io.write32(R_AX_DATA_FLTR, RX_FLTR_FRAME_TO_HOST)?;
    io.write32(R_AX_RX_FLTR_OPT, rx_fltr)?;
    let plcp_fltr = B_AX_CCK_CRC_CHK
        | B_AX_CCK_SIG_CHK
        | B_AX_LSIG_PARITY_CHK_EN
        | B_AX_SIGA_CRC_CHK
        | B_AX_VHT_SU_SIGB_CRC_CHK
        | B_AX_VHT_MU_SIGB_CRC_CHK
        | B_AX_HE_SIGB_CRC_CHK;
    io.write16(R_AX_PLCP_HDR_FLTR, plcp_fltr)?;

    // 4. cca_ctrl_init_ax + _patch_dis_resp_chk (RTL8852BT uses default arm)
    let mut cca = io.read32(R_AX_CCA_CONTROL)?;
    cca |= B_AX_TB_CHK_BASIC_NAV
        | B_AX_TB_CHK_BTCCA
        | B_AX_TB_CHK_EDCCA
        | B_AX_TB_CHK_CCA_P20
        | B_AX_SIFS_CHK_BTCCA
        | B_AX_SIFS_CHK_CCA_P20
        | B_AX_CTN_CHK_INTRA_NAV
        | B_AX_CTN_CHK_BASIC_NAV
        | B_AX_CTN_CHK_BTCCA
        | B_AX_CTN_CHK_EDCCA
        | B_AX_CTN_CHK_CCA_S80
        | B_AX_CTN_CHK_CCA_S40
        | B_AX_CTN_CHK_CCA_S20
        | B_AX_CTN_CHK_CCA_P20;
    cca &= !(B_AX_TB_CHK_TX_NAV
        | B_AX_TB_CHK_CCA_S80
        | B_AX_TB_CHK_CCA_S40
        | B_AX_TB_CHK_CCA_S20
        | B_AX_SIFS_CHK_CCA_S80
        | B_AX_SIFS_CHK_CCA_S40
        | B_AX_SIFS_CHK_CCA_S20
        | B_AX_CTN_CHK_TXNAV
        | B_AX_SIFS_CHK_EDCCA);
    io.write32(R_AX_CCA_CONTROL, cca)?;

    let rsp_nav = B_AX_RSP_CHK_TXNAV | B_AX_RSP_CHK_INTRA_NAV | B_AX_RSP_CHK_BASIC_NAV;
    let rsp_cca = B_AX_RSP_CHK_SEC_CCA_80
        | B_AX_RSP_CHK_SEC_CCA_40
        | B_AX_RSP_CHK_SEC_CCA_20
        | B_AX_RSP_CHK_BTCCA
        | B_AX_RSP_CHK_EDCCA
        | B_AX_RSP_CHK_CCA;
    io.write32_set(R_AX_RSP_CHK_SIG, rsp_nav)?;
    io.write32_set(R_AX_TRXPTCL_RESP_0, rsp_cca)?;

    // 5. nav_ctrl_init_ax
    io.write32_set(
        R_AX_WMAC_NAV_CTL,
        B_AX_WMAC_PLCP_UP_NAV_EN | B_AX_WMAC_TF_UP_NAV_EN | B_AX_WMAC_NAV_UPPER_EN,
    )?;
    io.write32_mask(R_AX_WMAC_NAV_CTL, B_AX_WMAC_NAV_UPPER_MASK, NAV_25MS)?;

    // 6. spatial_reuse_init_ax
    io.write8_clr(R_AX_RX_SR_CTRL, B_AX_SR_EN)?;
    io.write8_set(R_AX_BSSID_SRC_CTRL, B_AX_PLCP_SRC_EN)?;

    // 7. tmac_init_ax
    io.write32_clr(R_AX_MAC_LOOPBACK, B_AX_MACLBK_EN)?;
    io.write32_mask(R_AX_TCR0, B_AX_TCR_UDF_THSD_MASK, TCR_UDF_THSD)?;
    io.write32_mask(
        R_AX_TXD_FIFO_CTRL,
        B_AX_TXDFIFO_HIGH_MCS_THRE_MASK,
        TXDFIFO_HIGH_MCS_THRE,
    )?;
    io.write32_mask(
        R_AX_TXD_FIFO_CTRL,
        B_AX_TXDFIFO_LOW_MCS_THRE_MASK,
        TXDFIFO_LOW_MCS_THRE,
    )?;

    // 8. trxptcl_init_ax
    let mut resp0 = io.read32(R_AX_TRXPTCL_RESP_0)?;
    resp0 = replace_bits32(resp0, B_AX_WMAC_SPEC_SIFS_CCK_MASK, WMAC_SPEC_SIFS_CCK);
    resp0 = replace_bits32(resp0, B_AX_WMAC_SPEC_SIFS_OFDM_MASK, WMAC_SPEC_SIFS_OFDM_52B);
    io.write32(R_AX_TRXPTCL_RESP_0, resp0)?;
    io.write32_set(R_AX_RXTRIG_TEST_USER_2, B_AX_RXTRIG_FCSCHK_EN)?;
    io.write32_mask(R_AX_TRXPTCL_RRSR_CTL_0, B_AX_WMAC_RESP_REF_RATE_SEL, 0)?;
    io.write32_mask(R_AX_TRXPTCL_RRSR_CTL_0, B_AX_WMAC_RESP_RSC_MASK, 2)?;

    // 9. rmac_init_ax (rst_bacam + DLK protect + max MPDU length)
    io.write32_mask(R_AX_RESPBA_CAM_CTRL, B_AX_BACAM_RST_MASK, S_AX_BACAM_RST_ALL)?;
    io.poll32(R_AX_RESPBA_CAM_CTRL, B_AX_BACAM_RST_MASK, 1, 1_000, |v| {
        v & B_AX_BACAM_RST_MASK == 0
    })
    .map_err(|err| match err {
        IoError::Timeout { .. } => Error::BaCamResetTimeout,
        other => Error::Io(other),
    })?;
    io.write8_set(R_AX_RESPBA_CAM_CTRL, B_AX_SSN_SEL)?;

    let mut dlk = io.read16(R_AX_DLK_PROTECT_CTL)?;
    dlk = replace_bits16(dlk, B_AX_RX_DLK_DATA_TIME_MASK, TRXCFG_RMAC_DATA_TO);
    dlk = replace_bits16(dlk, B_AX_RX_DLK_CCA_TIME_MASK, TRXCFG_RMAC_CCA_TO);
    dlk |= B_AX_RX_DLK_RST_EN; // RTL8852BT
    io.write16(R_AX_DLK_PROTECT_CTL, dlk)?;
    io.write8_mask(R_AX_RCR, B_AX_CH_EN_MASK, 0x1)?;

    let rx_qta = PLE_SCC_C0_RX_QTA.min(127);
    let rx_max_len = (rx_qta * PLE_SCC_PAGE_BYTES).min(11_454 + 512) / 512;
    io.write32_mask(R_AX_RX_FLTR_OPT, B_AX_RX_MPDU_MAX_LEN_MASK, rx_max_len)?;
    io.write8_clr(R_AX_PLCP_HDR_FLTR, B_AX_VHT_SU_SIGB_CRC_CHK as u8)?;

    // 10. cmac_com_init_ax
    let mut sub_carr = io.read32(R_AX_TX_SUB_CARRIER_VALUE)?;
    sub_carr = replace_bits32(sub_carr, B_AX_TXSC_20M_MASK, 0);
    sub_carr = replace_bits32(sub_carr, B_AX_TXSC_40M_MASK, 0);
    sub_carr = replace_bits32(sub_carr, B_AX_TXSC_80M_MASK, 0);
    io.write32(R_AX_TX_SUB_CARRIER_VALUE, sub_carr)?;
    io.write32_mask(R_AX_PTCL_RRSR1, B_AX_RRSR_RATE_EN_MASK, RRSR_OFDM_CCK_EN)?;

    // 11. ptcl_init_ax
    let mut sifs = io.read32(R_AX_SIFS_SETTING)?;
    sifs = replace_bits32(sifs, B_AX_HW_CTS2SELF_PKT_LEN_TH_MASK, S_AX_CTS2S_TH_1K);
    sifs = replace_bits32(sifs, B_AX_HW_CTS2SELF_PKT_LEN_TH_TWW_MASK, S_AX_CTS2S_TH_SEC_256B);
    sifs |= B_AX_HW_CTS2SELF_EN;
    io.write32(R_AX_SIFS_SETTING, sifs)?;

    let mut fsm = io.read32(R_AX_PTCL_FSM_MON)?;
    fsm = replace_bits32(fsm, B_AX_PTCL_TX_ARB_TO_THR_MASK, S_AX_PTCL_TO_2MS);
    fsm &= !B_AX_PTCL_TX_ARB_TO_MODE;
    io.write32(R_AX_PTCL_FSM_MON, fsm)?;

    io.write8_set(
        R_AX_PTCL_COMMON_SETTING_0,
        B_AX_CMAC_TX_MODE_0 | B_AX_CMAC_TX_MODE_1,
    )?;
    io.write8_clr(
        R_AX_PTCL_COMMON_SETTING_0,
        B_AX_PTCL_TRIGGER_SS_EN_0 | B_AX_PTCL_TRIGGER_SS_EN_1 | B_AX_PTCL_TRIGGER_SS_EN_UL,
    )?;
    io.write8_mask(R_AX_PTCLRPT_FULL_HDL, B_AX_SPE_RPT_PATH_MASK, FWD_TO_WLCPU)?;
    io.write32_mask(R_AX_AGG_LEN_VHT_0, B_AX_AMPDU_MAX_LEN_VHT_MASK, 0x3_ff80)?;

    // 12. cmac_dma_init_ax (RTL885xB)
    io.write8_clr(R_AX_RXDMA_CTRL_0, RX_FULL_MODE)?;
    Ok(())
}

/// `set_host_rpr_ax`: configure PCIe POH WD release report aggregation.
pub fn set_host_rpr_ax<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    io.write32_mask(R_AX_WDRLS_CFG, B_AX_WDRLS_MODE_MASK, RTW89_RPR_MODE_POH)?;
    io.write32_set(R_AX_RLSRPT0_CFG0, B_AX_RLSRPT0_FLTR_MAP_MASK)?;
    io.write32_mask(R_AX_RLSRPT0_CFG1, B_AX_RLSRPT0_AGGNUM_MASK, 30)?;
    io.write32_mask(R_AX_RLSRPT0_CFG1, B_AX_RLSRPT0_TO_MASK, 255)?;
    Ok(())
}

/// `trx_init_ax` in SCC mode for `RTL8852BT` PCIe.
pub fn trx_init_ax<I: Rtw89Io>(io: &mut I, rx_fltr: u32) -> Result<(), Error> {
    dle_init_scc(io)?;
    hfc_init_scc(io)?;
    sta_sch_init_ax(io)?;
    mpdu_proc_init_ax(io)?;
    sec_eng_init_sw_crypto(io)?;
    cmac_init_ax(io, rx_fltr)?;
    set_host_rpr_ax(io)?;
    Ok(())
}

fn is_ltr_err_val(val: u32) -> bool {
    val == R32_EA || val == u32::MAX
}

/// `rtw89_pci_ltr_set(..., true)` used by `rtw8852bte`.
pub fn pci_ltr_set<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    for reg in [
        R_AX_LTR_CTRL_0,
        R_AX_LTR_CTRL_1,
        R_AX_LTR_IDLE_LATENCY,
        R_AX_LTR_ACTIVE_LATENCY,
    ] {
        let val = io.read32(reg)?;
        if is_ltr_err_val(val) {
            return Err(Error::LtrErrorRegister(reg));
        }
    }
    io.write32_set(
        R_AX_LTR_CTRL_0,
        B_AX_LTR_HW_EN | B_AX_LTR_EN | B_AX_LTR_WD_NOEMP_CHK,
    )?;
    io.write32_mask(R_AX_LTR_CTRL_0, B_AX_LTR_SPACE_IDX_MASK, PCI_LTR_SPC_500US)?;
    io.write32_mask(
        R_AX_LTR_CTRL_0,
        B_AX_LTR_IDLE_TIMER_IDX_MASK,
        PCI_LTR_IDLE_TIMER_3_2MS,
    )?;
    io.write32_mask(R_AX_LTR_CTRL_1, B_AX_LTR_RX0_TH_MASK, 0x28)?;
    io.write32_mask(R_AX_LTR_CTRL_1, B_AX_LTR_RX1_TH_MASK, 0x28)?;
    io.write32(R_AX_LTR_IDLE_LATENCY, 0x9003_9003)?;
    io.write32(R_AX_LTR_ACTIVE_LATENCY, 0x880b_880b)?;
    Ok(())
}

/// `rtw89_pci_ops_mac_post_init_ax` for `RTL8852BT`: configure LTR, lock 8-byte
/// host address info mode, release all active TX channels (`ACH0..3`, `CH8`,
/// `CH9`, `CH12`), and clear `B_AX_STOP_WPDMA | B_AX_STOP_PCIEIO`.
pub fn pci_mac_post_init_ax<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    pci_ltr_set(io)?;
    io.write32_set(
        R_AX_TX_ADDRESS_INFO_MODE_SETTING,
        B_AX_HOST_ADDR_INFO_8B_SEL,
    )?;
    io.write32_clr(R_AX_PKTIN_SETTING, B_AX_WD_ADDR_INFO_LENGTH)?;
    io.write32_clr(R_AX_PCIE_DMA_STOP1, B_AX_TX_STOP1_MASK_V1)?;
    io.write32_clr(R_AX_PCIE_DMA_STOP1, B_AX_STOP_WPDMA | B_AX_STOP_PCIEIO)?;
    Ok(())
}

/// Full post-FWDL MAC initialization (`enable_bb_rf` -> `sys_init_ax` ->
/// `trx_init_ax` -> `pci_mac_post_init_ax`).
pub fn mac_init<I: Rtw89Io>(io: &mut I, rx_fltr: u32) -> Result<(), Error> {
    enable_bb_rf(io)?;
    sys_init_ax(io)?;
    trx_init_ax(io, rx_fltr)?;
    pci_mac_post_init_ax(io)?;
    Ok(())
}

/// Update `R_AX_RX_FLTR_OPT` filter bits while preserving `B_AX_RX_MPDU_MAX_LEN_MASK`.
pub fn set_rx_filter<I: Rtw89Io>(io: &mut I, filter_bits: u32) -> Result<(), Error> {
    check_cmac0_en(io)?;
    let cur = io.read32(R_AX_RX_FLTR_OPT)?;
    let next = (cur & B_AX_RX_MPDU_MAX_LEN_MASK) | (filter_bits & !B_AX_RX_MPDU_MAX_LEN_MASK);
    io.write32(R_AX_RX_FLTR_OPT, next)?;
    Ok(())
}

/// `rtw89_mac_cfg_ppdu_status_ax` for CMAC0.
pub fn cfg_ppdu_status<I: Rtw89Io>(io: &mut I, enable: bool) -> Result<(), Error> {
    check_cmac0_en(io)?;
    if !enable {
        io.write32_clr(R_AX_PPDU_STAT, B_AX_PPDU_STAT_RPT_EN)?;
        return Ok(());
    }
    io.write32(
        R_AX_PPDU_STAT,
        B_AX_PPDU_STAT_RPT_EN
            | B_AX_APP_MAC_INFO_RPT
            | B_AX_APP_RX_CNT_RPT
            | B_AX_APP_PLCP_HDR_RPT
            | B_AX_PPDU_STAT_RPT_CRC32,
    )?;
    io.write32_mask(
        R_AX_HW_RPT_FWD,
        B_AX_FWD_PPDU_STAT_MASK,
        RTW89_PRPT_DEST_HOST,
    )?;
    Ok(())
}

/// `rtw89_mac_port_update` for Port 0 (`RTW89_PORT_0`) on CMAC0.
pub fn port0_update<I: Rtw89Io>(
    io: &mut I,
    net_type: NetType,
    beacon_interval: u16,
    dtim_period: u8,
    bss_color: u8,
) -> Result<(), Error> {
    check_cmac0_en(io)?;
    io.write32_clr(R_AX_PORT_CFG_P0, B_AX_TXBCN_RPT_EN | B_AX_RXBCN_RPT_EN)?;
    io.write32_mask(R_AX_PORT_CFG_P0, B_AX_NET_TYPE_MASK, net_type as u32)?;

    if net_type != NetType::NoLink {
        io.write32_set(R_AX_PORT_CFG_P0, B_AX_TBTT_PROHIB_EN | B_AX_BRK_SETUP)?;
    } else {
        io.write32_clr(R_AX_PORT_CFG_P0, B_AX_TBTT_PROHIB_EN | B_AX_BRK_SETUP)?;
    }

    let rx_sync = matches!(net_type, NetType::Infra | NetType::AdHoc);
    if rx_sync {
        io.write32_set(R_AX_PORT_CFG_P0, B_AX_RX_BSSID_FIT_EN | B_AX_TSF_UDT_EN)?;
    } else {
        io.write32_clr(R_AX_PORT_CFG_P0, B_AX_RX_BSSID_FIT_EN | B_AX_TSF_UDT_EN)?;
    }

    if matches!(net_type, NetType::Ap | NetType::AdHoc) {
        io.write32_set(R_AX_PORT_CFG_P0, B_AX_BCNTX_EN)?;
    } else {
        io.write32_clr(R_AX_PORT_CFG_P0, B_AX_BCNTX_EN)?;
    }

    let bcn_int = if beacon_interval == 0 {
        BCN_INTERVAL
    } else {
        u32::from(beacon_interval)
    };
    io.write32_mask(R_AX_BCN_SPACE_CFG_P0, B_AX_BCN_SPACE_MASK, bcn_int)?;
    io.write8(
        R_AX_P0MB_HGQ_WINDOW_CFG_0,
        if net_type == NetType::Ap { 16 } else { 0 },
    )?;
    io.write8_set(R_AX_MD_TSFT_STMP_CTL, B_AX_UPD_HGQMD | B_AX_UPD_TIMIE)?;
    io.write16_mask(R_AX_DTIM_CTRL_P0, B_AX_DTIM_NUM_MASK, u16::from(dtim_period))?;

    let drop_val = io.read32(R_AX_MBSSID_DROP_0)?
        & !(replace_bits32(0, B_AX_PORT_DROP_4_0_MASK, 1) | 1);
    io.write32(R_AX_MBSSID_DROP_0, drop_val)?;

    io.write32_mask(R_AX_TBTT_PROHIB_P0, B_AX_TBTT_SETUP_MASK, BCN_SETUP_DEF)?;
    io.write32_mask(R_AX_TBTT_PROHIB_P0, B_AX_TBTT_HOLD_MASK, BCN_HOLD_DEF)?;
    io.write32_mask(R_AX_BCN_AREA_P0, B_AX_BCN_MSK_AREA_MASK, BCN_MASK_DEF)?;
    io.write16_mask(R_AX_TBTTERLYINT_CFG_P0, B_AX_TBTTERLY_MASK, TBTT_ERLY_DEF)?;
    io.write32_mask(
        R_AX_PTCL_BSS_COLOR_0,
        B_AX_BSS_COLOB_AX_PORT_0_MASK,
        u32::from(bss_color),
    )?;
    if net_type != NetType::Ap {
        io.write32_clr(R_AX_MBSSID_CTRL, B_AX_P0MB_ALL_MASK)?;
    }

    io.write32_set(R_AX_PORT_CFG_P0, B_AX_PORT_FUNC_EN)?;
    io.delay_us(BCN_ERLY_SET_DLY_US);
    io.write32_mask(R_AX_BCNERLYINT_CFG_P0, B_AX_BCNERLY_MASK, BCN_ERLY_DEF)?;
    Ok(())
}

/// Pause all CMAC0 hardware scheduler TX queues and return the previous mask.
pub fn stop_sch_tx<I: Rtw89Io>(io: &mut I) -> Result<u16, Error> {
    check_cmac0_en(io)?;
    let saved = io.read16(R_AX_CTN_TXEN)?;
    io.write16(R_AX_CTN_TXEN, 0)?;
    Ok(saved)
}

/// Restore the CMAC0 hardware scheduler TX enable mask saved by [`stop_sch_tx`].
pub fn resume_sch_tx<I: Rtw89Io>(io: &mut I, saved: u16) -> Result<(), Error> {
    check_cmac0_en(io)?;
    io.write16(R_AX_CTN_TXEN, saved)?;
    Ok(())
}

/// `rtw89_mac_dmac_tbl_init` & `rtw89_mac_cmac_tbl_init` (for non-secure-boot
/// AX chips when BAR2 maps `R_AX_INDIR_ACCESS_ENTRY`, otherwise safely skipped
/// and handled via H2C `default_cmac_tbl`).
pub fn init_macid_tables_indirect<I: Rtw89Io>(io: &mut I, mac_id: u8) -> Result<(), Error> {
    let mac_id = u32::from(mac_id);
    for word in 0..4u32 {
        io.write32(R_AX_FILTER_MODEL_ADDR, DMAC_TBL_BASE_ADDR + (mac_id << 4) + (word << 2))?;
        io.write32(R_AX_INDIR_ACCESS_ENTRY, 0)?;
    }
    io.write32(R_AX_FILTER_MODEL_ADDR, CMAC_TBL_BASE_ADDR + mac_id * CCTL_INFO_SIZE)?;
    const CMAC_INIT_WORDS: [u32; 8] = [
        0x0000_0004,
        0x400a_0004,
        0x0000_0000,
        0x0000_0000,
        0x0000_0000,
        0x0e43_000b,
        0x0000_0000,
        0x000b_8109,
    ];
    for (idx, &val) in CMAC_INIT_WORDS.iter().enumerate() {
        io.write32(R_AX_INDIR_ACCESS_ENTRY + (idx as u32) * 4, val)?;
    }
    Ok(())
}

// --- BT-Coex / PTA / RF-Switch Grant (`GNT_WL`) ---

/// `rtw89_mac_cfg_ctrl_path`: select whether Wi-Fi (`true`) or BT (`false`)
/// owns the shared RF switch / PTA control path (`R_AX_SYS_SDIO_CTRL + 3` bit 2).
pub fn cfg_ctrl_path<I: Rtw89Io>(io: &mut I, wl: bool) -> Result<(), Error> {
    let mut val = io.read8(R_AX_SYS_SDIO_CTRL + 3)?;
    if wl {
        val |= 1 << 2;
    } else {
        val &= !(1 << 2);
    }
    io.write8(R_AX_SYS_SDIO_CTRL + 3, val)?;
    Ok(())
}

/// `rtw89_mac_cfg_gnt`: program `R_AX_LTE_SW_CFG_1` over the LTE indirect bus
/// to control `GNT_WL` and `GNT_BT` software overrides on S0 and S1.
pub fn cfg_gnt<I: Rtw89Io>(io: &mut I, gnt: CoexGnt) -> Result<(), Error> {
    let mut val = 0u32;
    if gnt.band[0].gnt_bt {
        val |= B_AX_GNT_BT_RFC_S0_SW_VAL | B_AX_GNT_BT_BB_S0_SW_VAL;
    }
    if gnt.band[0].gnt_bt_sw_en {
        val |= B_AX_GNT_BT_RFC_S0_SW_CTRL | B_AX_GNT_BT_BB_S0_SW_CTRL;
    }
    if gnt.band[0].gnt_wl {
        val |= B_AX_GNT_WL_RFC_S0_SW_VAL | B_AX_GNT_WL_BB_S0_SW_VAL;
    }
    if gnt.band[0].gnt_wl_sw_en {
        val |= B_AX_GNT_WL_RFC_S0_SW_CTRL | B_AX_GNT_WL_BB_S0_SW_CTRL;
    }
    if gnt.band[1].gnt_bt {
        val |= B_AX_GNT_BT_RFC_S1_SW_VAL | B_AX_GNT_BT_BB_S1_SW_VAL;
    }
    if gnt.band[1].gnt_bt_sw_en {
        val |= B_AX_GNT_BT_RFC_S1_SW_CTRL | B_AX_GNT_BT_BB_S1_SW_CTRL;
    }
    if gnt.band[1].gnt_wl {
        val |= B_AX_GNT_WL_RFC_S1_SW_VAL | B_AX_GNT_WL_BB_S1_SW_VAL;
    }
    if gnt.band[1].gnt_wl_sw_en {
        val |= B_AX_GNT_WL_RFC_S1_SW_CTRL | B_AX_GNT_WL_BB_S1_SW_CTRL;
    }
    io.write_lte(R_AX_LTE_SW_CFG_1, val)?;
    Ok(())
}

/// `rtw89_mac_coex_init` (`RTW89_MAC_AX_COEX_RTK_MODE`) for `RTL8852BT`.
pub fn coex_init_rtk<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    io.write8_set(R_AX_GPIO_MUXCFG, B_AX_ENBT)?;
    io.write8_set(R_AX_BT_COEX_CFG_2 + 1, (B_AX_GNT_BT_POLARITY >> 8) as u8)?;
    io.write8_set(R_AX_CSR_MODE, (B_AX_STATIS_BT_EN | B_AX_WL_ACT_MSK) as u8)?;
    io.write8_set(R_AX_CSR_MODE + 2, (B_AX_BT_CNT_RST >> 16) as u8)?;

    let mut cca0 = io.read16(R_AX_CCA_CFG_0)?;
    cca0 = (cca0 | (B_AX_BTCCA_EN as u16)) & !B_AX_BTCCA_BRK_TXOP_EN;
    io.write16(R_AX_CCA_CFG_0, cca0)?;

    let lte2 = io.read_lte(R_AX_LTE_SW_CFG_2)? & B_AX_WL_RX_CTRL;
    io.write_lte(R_AX_LTE_SW_CFG_2, lte2)?;

    io.write8_mask(R_AX_GPIO_MUXCFG, B_AX_BTMODE_MASK, MAC_AX_BT_MODE_0_3)?;
    io.write8_set(R_AX_TDMA_MODE, B_AX_RTK_BT_ENABLE)?;
    io.write8_mask(
        R_AX_BT_COEX_CFG_5,
        B_AX_BT_RPT_SAMPLE_RATE_MASK,
        MAC_AX_RTK_RATE,
    )?;
    Ok(())
}

/// `__rtw8852bx_btc_set_wl_pri` + PTA break table + explicit `GNT_WL` grant on
/// both S0 and S1 so the combo card's antenna switch routes RF energy to Wi-Fi.
pub fn btc_init_wl_grant<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    cfg_ctrl_path(io, true)?;
    coex_init_rtk(io)?;
    io.write32_set(R_BTC_BT_COEX_MSK_TABLE, B_BTC_PRI_MASK_TX_RESP_V1)?;
    io.write32_set(R_AX_WL_PRI_MSK, B_AX_PTA_WL_PRI_MASK_BCNQ)?;
    io.write32(R_BTC_BREAK_TABLE, BTC_BREAK_PARAM)?;
    io.write32_set(R_AX_CSR_MODE, B_AX_BT_CNT_RST | B_AX_STATIS_BT_EN)?;
    cfg_gnt(io, CoexGnt::wl_only())?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wifi::realtek::rtw89::io::{get_bits32, tests::MockIo};

    fn read_rx_max_len<I: Rtw89Io>(io: &mut I) -> u32 {
        get_bits32(
            io.read32(R_AX_RX_FLTR_OPT).unwrap(),
            B_AX_RX_MPDU_MAX_LEN_MASK,
        )
    }

    #[test]
    fn mac_init_programs_scc_dle_hfc_cmac_sw_crypto_ltr_and_releases_queues() {
        let mut io = MockIo::new();
        io.write32(
            R_AX_PCIE_DMA_STOP1,
            B_AX_TX_STOP1_MASK_V1 | B_AX_STOP_WPDMA | B_AX_STOP_PCIEIO,
        )
        .unwrap();

        mac_init(&mut io, RX_FLTR_SCAN).unwrap();

        // BB/RF enabled and XTAL_SI RFC rails programmed to 0xC7.
        assert_eq!(io.xtal_si.get(&XTAL_SI_WL_RFC_S0), Some(&0xc7));
        assert_eq!(io.xtal_si.get(&XTAL_SI_WL_RFC_S1), Some(&0xc7));
        assert_eq!(io.read8(R_AX_PHYREG_SET), Ok(PHYREG_SET_XYN_CYCLE));

        // SCC DLE: WDE bound=0 / 1022 free pages; PLE bound=8 / 2288 free pages.
        let wde = io.read32(R_AX_WDE_PKTBUF_CFG).unwrap();
        assert_eq!(get_bits32(wde, B_AX_WDE_FREE_PAGE_NUM_MASK), 1022);
        let ple = io.read32(R_AX_PLE_PKTBUF_CFG).unwrap();
        assert_eq!(get_bits32(ple, B_AX_PLE_START_BOUND_MASK), 8);
        assert_eq!(get_bits32(ple, B_AX_PLE_FREE_PAGE_NUM_MASK), 2288);

        // HFC enabled with SCC CH0..3/CH8/CH9 quotas and CH4..7 skipped.
        let fc = io.read32(R_AX_HCI_FC_CTRL).unwrap();
        assert_eq!(fc & (B_AX_HCI_FC_EN | B_AX_HCI_FC_CH12_EN), B_AX_HCI_FC_EN | B_AX_HCI_FC_CH12_EN);
        assert_ne!(io.read32(R_AX_ACH0_PAGE_CTRL).unwrap(), 0);
        assert_eq!(io.read32(R_AX_ACH0_PAGE_CTRL + 4 * 4).unwrap(), 0);
        assert_ne!(io.read32(R_AX_ACH0_PAGE_CTRL + 8 * 4).unwrap(), 0);

        // Security engine leaves HW TX/RX crypto disabled for SW CCMP compatibility.
        let sec = io.read32(R_AX_SEC_ENG_CTRL).unwrap();
        assert_eq!(sec & (B_AX_SEC_TX_ENC | B_AX_SEC_RX_DEC), 0);
        assert_ne!(sec & B_AX_CLK_EN_CGCMP, 0);

        // RMAC computed rx_max_len = min(min(178, 127)*128, 11966)/512 = 23.
        assert_eq!(read_rx_max_len(&mut io), 23);

        // LTR programmed and all PCIe TX queues + WPDMA/PCIEIO released.
        assert_eq!(io.read32(R_AX_LTR_IDLE_LATENCY), Ok(0x9003_9003));
        assert_eq!(io.read32(R_AX_LTR_ACTIVE_LATENCY), Ok(0x880b_880b));
        assert_eq!(io.read32(R_AX_PCIE_DMA_STOP1), Ok(0));
    }

    #[test]
    fn port0_update_rx_filter_and_bt_coex_wl_grant_program_expected_bits() {
        let mut io = MockIo::new();
        mac_init(&mut io, RX_FLTR_SCAN).unwrap();

        // Port 0 Infra setup enables BSSID fit, TSF sync, and port function.
        port0_update(&mut io, NetType::Infra, 100, 1, 0).unwrap();
        let pcfg = io.read32(R_AX_PORT_CFG_P0).unwrap();
        assert_ne!(pcfg & B_AX_PORT_FUNC_EN, 0);
        assert_ne!(pcfg & B_AX_RX_BSSID_FIT_EN, 0);
        assert_ne!(pcfg & B_AX_TSF_UDT_EN, 0);
        assert_eq!(get_bits32(pcfg, B_AX_NET_TYPE_MASK), NetType::Infra as u32);

        // Switching RX filter preserves RX_MPDU_MAX_LEN.
        set_rx_filter(&mut io, RX_FLTR_ASSOC).unwrap();
        assert_eq!(read_rx_max_len(&mut io), 23);
        assert_ne!(io.read32(R_AX_RX_FLTR_OPT).unwrap() & B_AX_A_UC_CAM_MATCH, 0);

        // BT-coex grant routes shared antenna switch to WL on both S0 and S1.
        btc_init_wl_grant(&mut io).unwrap();
        assert_ne!(io.read8(R_AX_SYS_SDIO_CTRL + 3).unwrap() & (1 << 2), 0);
        let expected_gnt = B_AX_GNT_WL_RFC_S0_SW_VAL
            | B_AX_GNT_WL_BB_S0_SW_VAL
            | B_AX_GNT_WL_RFC_S0_SW_CTRL
            | B_AX_GNT_WL_BB_S0_SW_CTRL
            | B_AX_GNT_BT_RFC_S0_SW_CTRL
            | B_AX_GNT_BT_BB_S0_SW_CTRL
            | B_AX_GNT_WL_RFC_S1_SW_VAL
            | B_AX_GNT_WL_BB_S1_SW_VAL
            | B_AX_GNT_WL_RFC_S1_SW_CTRL
            | B_AX_GNT_WL_BB_S1_SW_CTRL
            | B_AX_GNT_BT_RFC_S1_SW_CTRL
            | B_AX_GNT_BT_BB_S1_SW_CTRL;
        assert_eq!(io.lte.get(&R_AX_LTE_SW_CFG_1), Some(&expected_gnt));
        assert_eq!(io.read32(R_BTC_BREAK_TABLE), Ok(BTC_BREAK_PARAM));
    }

    #[test]
    fn pci_ltr_set_refuses_dead_bus_register_reads() {
        let mut io = MockIo::new();
        io.write32(R_AX_LTR_CTRL_0, R32_EA).unwrap();
        assert_eq!(pci_ltr_set(&mut io), Err(Error::LtrErrorRegister(R_AX_LTR_CTRL_0)));
    }
}
