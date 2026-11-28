// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2024 Realtek Corporation
//! AX-generation register offsets and bitfields for Realtek RTL8852BE-VT
//! (`PCI 10EC:B520` / `rtw89_8852bte`), verified against Linux `v6.14`
//! `drivers/net/wireless/realtek/rtw89/{reg,pci,fw,mac,txrx,rtw8852bt}.h`.

/// Minimum BAR2 window required to reach every AX MAC (`0x0000..=0xffff`) and
/// BB/PHY (`0x1_0000..=0x1_ffff`) register on RTL8852BE-VT (hardware BAR2 is 1 MiB).
pub const BAR_BYTES: usize = 0x2_0000;

/// Base offset added to AX baseband/PHY register addresses (`rtw89_phy_gen_ax.cr_base`).
pub const PHY_CR_BASE: u32 = 0x1_0000;
/// Direct D-die RF register base offsets (within PHY space) for paths A and B.
pub const RF_BASE_ADDR: [u32; 2] = [0xe000, 0xf000];

/// Hardware dead-bus sentinel patterns checked by `rtw89_mac_check_mac_en_ax`.
pub const R32_EA: u32 = 0xeaea_eaea;
pub const R32_DEAD: u32 = 0xdead_beef;

// --- System / power / clock / eFuse registers ---

pub const R_AX_SYS_ISO_CTRL: u32 = 0x0000;
pub const B_AX_ISO_EB2CORE: u32 = 1 << 8;
pub const B_AX_PWC_EV2EF_B14: u32 = 1 << 14;
pub const B_AX_PWC_EV2EF_B15: u32 = 1 << 15;

pub const R_AX_SYS_FUNC_EN: u32 = 0x0002;
pub const B_AX_FEN_BBRSTB: u8 = 1;
pub const B_AX_FEN_BB_GLB_RSTN: u8 = 1 << 1;

pub const R_AX_SYS_PW_CTRL: u32 = 0x0004;
pub const B_AX_APFN_ONMAC: u32 = 1 << 8;
pub const B_AX_APFM_OFFMAC: u32 = 1 << 9;
pub const B_AX_APFM_SWLPS: u32 = 1 << 10;
pub const B_AX_AFSM_WLSUS_EN: u32 = 1 << 11;
pub const B_AX_AFSM_PCIE_SUS_EN: u32 = 1 << 12;
pub const B_AX_PSUS_OFF_CAPC_EN: u32 = 1 << 14;
pub const B_AX_APDM_HPDN: u32 = 1 << 15;
pub const B_AX_EN_WLON: u32 = 1 << 16;
pub const B_AX_RDY_SYSPWR: u32 = 1 << 17;
pub const B_AX_DIS_WLBT_PDNSUSEN_SOPC: u32 = 1 << 18;

pub const R_AX_SYS_CLK_CTRL: u32 = 0x0008;
pub const B_AX_CPU_CLK_EN: u32 = 1 << 14;

pub const R_AX_SYS_WL_EFUSE_CTRL: u32 = 0x000a;
pub const B_AX_AUTOLOAD_SUS: u16 = 1 << 5;

pub const R_AX_SYS_SWR_CTRL1: u32 = 0x0010;
pub const B_AX_SYM_CTRL_SPS_PWMFREQ: u32 = 1 << 10;

pub const R_AX_SYS_ADIE_PAD_PWR_CTRL: u32 = 0x0018;
pub const B_AX_SYM_PADPDN_WL_RFC_1P3: u32 = 1 << 5;
pub const B_AX_SYM_PADPDN_WL_PTA_1P3: u32 = 1 << 6;

pub const R_AX_EFUSE_CTRL: u32 = 0x0030;
pub const B_AX_EF_ADDR_MASK: u32 = 0x07ff_0000;
pub const B_AX_EF_RDY: u32 = 1 << 29;

pub const R_AX_SYS_SDIO_CTRL: u32 = 0x0070;
pub const B_AX_PCIE_CALIB_EN_V1: u32 = 1 << 12;
pub const B_AX_PCIE_DIS_WLSUS_AFT_PDN: u32 = 1 << 14;
pub const B_AX_PCIE_DIS_L2_CTRL_LDO_HCI: u32 = 1 << 15;

pub const R_AX_HCI_OPT_CTRL: u32 = 0x0074;
pub const BIT_WAKE_CTRL: u32 = 1 << 5;

pub const R_AX_PLATFORM_ENABLE: u32 = 0x0088;
pub const B_AX_PLATFORM_EN: u32 = 1;
pub const B_AX_WCPU_EN: u32 = 1 << 1;
pub const B_AX_APB_WRAP_EN: u32 = 1 << 2;

pub const R_AX_WLLPS_CTRL: u32 = 0x0090;
pub const B_AX_DIS_WLBT_LPSEN_LOPC: u32 = 1 << 1;
pub const SW_LPS_OPTION: u32 = 0x0001_a0b2;

pub const R_AX_SCOREBOARD: u32 = 0x00ac;
pub const MAC_AX_NOTIFY_PWR_MAJOR: u8 = 0x80;
pub const MAC_AX_NOTIFY_TP_MAJOR: u8 = 0x81;

pub const R_AX_PMC_DBG_CTRL2: u32 = 0x00cc;
pub const B_AX_SYSON_DIS_PMCR_AX_WRMSK: u32 = 1 << 2;

pub const R_AX_SYS_CFG1: u32 = 0x00f0;
pub const B_AX_CHIP_VER_MASK: u32 = 0x0000_f000;

pub const R_AX_HALT_H2C_CTRL: u32 = 0x0160;
pub const R_AX_HALT_C2H_CTRL: u32 = 0x0164;
pub const R_AX_HALT_H2C: u32 = 0x0168;
pub const R_AX_HALT_C2H: u32 = 0x016c;

pub const R_AX_HIMR0: u32 = 0x01a0;

pub const R_AX_WCPU_FW_CTRL: u32 = 0x01e0;
pub const B_AX_WCPU_FWDL_EN: u32 = 1;
pub const B_AX_H2C_PATH_RDY: u32 = 1 << 1;
pub const B_AX_FWDL_PATH_RDY: u32 = 1 << 2;
pub const B_AX_WCPU_FWDL_STS_MASK: u32 = 0x0000_00e0;

pub const R_AX_BOOT_REASON: u32 = 0x01e6;
pub const B_AX_BOOT_REASON_MASK: u16 = 0x0007;

pub const R_AX_UDM1: u32 = 0x01f4;
pub const R_AX_UDM2: u32 = 0x01f8;

pub const R_AX_SPS_DIG_ON_CTRL0: u32 = 0x0200;
pub const B_AX_VOL_L1_MASK: u32 = 0x0000_000f;
pub const B_AX_OCP_L1_MASK: u32 = 0x0000_e000;
pub const B_AX_REG_ZCDC_H_MASK: u32 = 0x0006_0000;
pub const B_AX_VREFPFM_L_MASK: u32 = 0x03c0_0000;

pub const R_AX_LDO_AON_CTRL0: u32 = 0x0218;
pub const B_AX_PD_REGU_L: u32 = 1 << 16;

pub const R_AX_WLAN_XTAL_SI_CTRL: u32 = 0x0270;
pub const B_AX_WL_XTAL_SI_ADDR_MASK: u32 = 0x0000_00ff;
pub const B_AX_WL_XTAL_SI_DATA_MASK: u32 = 0x0000_ff00;
pub const B_AX_WL_XTAL_SI_BITMASK_MASK: u32 = 0x00ff_0000;
pub const B_AX_WL_XTAL_SI_MODE_MASK: u32 = 0x0300_0000;
pub const B_AX_WL_XTAL_SI_CMD_POLL: u32 = 1 << 31;
pub const XTAL_SI_NORMAL_WRITE: u32 = 0x00;
pub const XTAL_SI_NORMAL_READ: u32 = 0x01;

pub const R_AX_EECS_EESK_FUNC_SEL: u32 = 0x02d8;
pub const B_AX_PINMUX_EESK_FUNC_SEL_MASK: u32 = 0x0000_00f0;

pub const R_AX_WLRF_CTRL: u32 = 0x02f0;
pub const B_AX_AFC_AFEDIG: u32 = 1 << 17;

pub const R_AX_IC_PWR_STATE: u32 = 0x03f0;
pub const B_AX_WLMAC_PWR_STE_MASK: u32 = 0x0000_0300;
pub const PWR_STATE_ACT: u32 = 1;

pub const R_AX_SEC_CTRL: u32 = 0x0c00;
pub const B_AX_SEC_IDMEM_SIZE_CONFIG_MASK: u32 = 0x0003_0000;

// --- XTAL_SI indirect registers ---

pub const XTAL_SI_XTAL_XMD_2: u8 = 0x24;
pub const XTAL_SI_XTAL_XMD_4: u8 = 0x26;
pub const XTAL_SI_CV: u8 = 0x41;
pub const XTAL_SI_LOW_ADDR: u8 = 0x62;
pub const XTAL_SI_CTRL: u8 = 0x63;
pub const XTAL_SI_READ_VAL: u8 = 0x7a;
pub const XTAL_SI_WL_RFC_S0: u8 = 0x80;
pub const XTAL_SI_WL_RFC_S1: u8 = 0x81;
pub const XTAL_SI_ANAPAR_WL: u8 = 0x90;
pub const XTAL_SI_SRAM_CTRL: u8 = 0xa1;

pub const XTAL_SI_ACV_MASK: u8 = 0x0f;
pub const XTAL_SI_LOW_ADDR_MASK: u8 = 0xff;
pub const XTAL_SI_HIGH_ADDR_MASK: u8 = 0x07;
pub const XTAL_SI_RDY: u8 = 1 << 5;
pub const XTAL_SI_MODE_SEL_MASK: u8 = 0xc0;
pub const XTAL_SI_LDO_LPS: u8 = 0x70;
pub const XTAL_SI_LPS_CAP: u8 = 0x0f;
pub const XTAL_SI_RF00: u8 = 1;
pub const XTAL_SI_RF10: u8 = 1;
pub const XTAL_SI_PON_WEI: u8 = 1;
pub const XTAL_SI_PON_EI: u8 = 1 << 1;
pub const XTAL_SI_OFF_WEI: u8 = 1 << 2;
pub const XTAL_SI_OFF_EI: u8 = 1 << 3;
pub const XTAL_SI_RFC2RF: u8 = 1 << 4;
pub const XTAL_SI_SHDN_WL: u8 = 1 << 5;
pub const XTAL_SI_GND_SHDN_WL: u8 = 1 << 6;
pub const XTAL_SI_SRAM2RFC: u8 = 1 << 7;
pub const XTAL_SI_SRAM_DIS: u8 = 1 << 1;

// --- PCIe HCI / DMA / MDIO / DBI registers ---

pub const R_AX_PCIE_INIT_CFG1: u32 = 0x1000;
pub const B_AX_RST_BDRAM: u32 = 1 << 3;
pub const B_AX_PCIE_MAX_TXDMA_MASK: u32 = 0x0000_0700;
pub const B_AX_TXHCI_EN: u32 = 1 << 11;
pub const B_AX_LATENCY_CONTROL: u32 = 1 << 12;
pub const B_AX_RXHCI_EN: u32 = 1 << 13;
pub const B_AX_PCIE_MAX_RXDMA_MASK: u32 = 0x0001_c000;
pub const B_AX_RXBD_MODE: u32 = 1 << 18;
pub const B_AX_PCIE_TXRST_KEEP_REG: u32 = 1 << 22;
pub const B_AX_PCIE_RXRST_KEEP_REG: u32 = 1 << 23;

pub const R_AX_PCIE_INIT_CFG2: u32 = 0x1004;
pub const B_AX_WD_ITVL_ACT: u32 = 0x000f_0000;
pub const B_AX_WD_ITVL_IDLE: u32 = 0x0f00_0000;

pub const R_AX_PCIE_PS_CTRL: u32 = 0x1008;
pub const B_AX_L1OFF_PWR_OFF_EN: u32 = 1 << 5;

pub const R_AX_PCIE_DMA_STOP1: u32 = 0x1010;
pub const B_AX_STOP_ACH0: u32 = 1 << 8;
pub const B_AX_STOP_ACH1: u32 = 1 << 9;
pub const B_AX_STOP_ACH2: u32 = 1 << 10;
pub const B_AX_STOP_ACH3: u32 = 1 << 11;
pub const B_AX_STOP_CH8: u32 = 1 << 16;
pub const B_AX_STOP_CH9: u32 = 1 << 17;
pub const B_AX_STOP_CH12: u32 = 1 << 18;
pub const B_AX_STOP_WPDMA: u32 = 1 << 19;
pub const B_AX_STOP_PCIEIO: u32 = 1 << 20;
pub const B_AX_TX_STOP1_MASK_V1: u32 = B_AX_STOP_ACH0
    | B_AX_STOP_ACH1
    | B_AX_STOP_ACH2
    | B_AX_STOP_ACH3
    | B_AX_STOP_CH8
    | B_AX_STOP_CH9
    | B_AX_STOP_CH12;

pub const R_AX_TXBD_RWPTR_CLR1: u32 = 0x1014;
pub const B_AX_CLR_ACH0_IDX: u32 = 1;
pub const B_AX_CLR_ACH1_IDX: u32 = 1 << 1;
pub const B_AX_CLR_ACH2_IDX: u32 = 1 << 2;
pub const B_AX_CLR_ACH3_IDX: u32 = 1 << 3;
pub const B_AX_CLR_CH8_IDX: u32 = 1 << 8;
pub const B_AX_CLR_CH9_IDX: u32 = 1 << 9;
pub const B_AX_CLR_CH12_IDX: u32 = 1 << 10;
pub const B_AX_CLR_TX_SINGLE_MASK: u32 = B_AX_CLR_ACH0_IDX
    | B_AX_CLR_ACH1_IDX
    | B_AX_CLR_ACH2_IDX
    | B_AX_CLR_ACH3_IDX
    | B_AX_CLR_CH8_IDX
    | B_AX_CLR_CH9_IDX
    | B_AX_CLR_CH12_IDX;

pub const R_AX_RXBD_RWPTR_CLR: u32 = 0x1018;
pub const B_AX_CLR_RXQ_IDX: u32 = 1;
pub const B_AX_CLR_RPQ_IDX: u32 = 1 << 1;

pub const R_AX_PCIE_DMA_BUSY1: u32 = 0x101c;
pub const B_AX_RXQ_BUSY: u32 = 1;
pub const B_AX_RPQ_BUSY: u32 = 1 << 1;
pub const B_AX_ACH0_BUSY: u32 = 1 << 8;
pub const B_AX_ACH1_BUSY: u32 = 1 << 9;
pub const B_AX_ACH2_BUSY: u32 = 1 << 10;
pub const B_AX_ACH3_BUSY: u32 = 1 << 11;
pub const B_AX_CH8_BUSY: u32 = 1 << 16;
pub const B_AX_CH9_BUSY: u32 = 1 << 17;
pub const B_AX_CH12_BUSY: u32 = 1 << 18;
pub const DMA_BUSY1_CHECK_V1: u32 = B_AX_ACH0_BUSY
    | B_AX_ACH1_BUSY
    | B_AX_ACH2_BUSY
    | B_AX_ACH3_BUSY
    | B_AX_CH8_BUSY
    | B_AX_CH9_BUSY
    | B_AX_CH12_BUSY;

pub const R_AX_RXQ_RXBD_NUM: u32 = 0x1020;
pub const R_AX_RPQ_RXBD_NUM: u32 = 0x1022;
pub const R_AX_ACH0_TXBD_NUM: u32 = 0x1024;
pub const R_AX_ACH1_TXBD_NUM: u32 = 0x1026;
pub const R_AX_ACH2_TXBD_NUM: u32 = 0x1028;
pub const R_AX_ACH3_TXBD_NUM: u32 = 0x102a;
pub const R_AX_CH8_TXBD_NUM: u32 = 0x1034;
pub const R_AX_CH9_TXBD_NUM: u32 = 0x1036;
pub const R_AX_CH12_TXBD_NUM: u32 = 0x1038;

pub const R_AX_RXQ_RXBD_IDX: u32 = 0x1050;
pub const R_AX_RPQ_RXBD_IDX: u32 = 0x1054;
pub const R_AX_ACH0_TXBD_IDX: u32 = 0x1058;
pub const R_AX_ACH1_TXBD_IDX: u32 = 0x105c;
pub const R_AX_ACH2_TXBD_IDX: u32 = 0x1060;
pub const R_AX_ACH3_TXBD_IDX: u32 = 0x1064;
pub const R_AX_CH8_TXBD_IDX: u32 = 0x1078;
pub const R_AX_CH9_TXBD_IDX: u32 = 0x107c;
pub const R_AX_CH12_TXBD_IDX: u32 = 0x1080;

pub const R_AX_DBI_FLAG: u32 = 0x1090;
pub const R_AX_DBI_WDATA: u32 = 0x1094;
pub const R_AX_DBI_RDATA: u32 = 0x1098;
pub const B_AX_DBI_2LSB: u16 = 0x0003;
pub const B_AX_DBI_ADDR_MSK: u16 = 0x0ffc;
pub const B_AX_DBI_WREN_SHIFT: u32 = 12;
pub const B_AX_DBI_WFLAG_BYTE: u8 = 1;
pub const B_AX_DBI_RFLAG_BYTE: u8 = 1 << 1;

pub const R_AX_MDIO_CFG: u32 = 0x10a0;
pub const R_AX_MDIO_WDATA: u32 = 0x10a4;
pub const R_AX_MDIO_RDATA: u32 = 0x10a6;
pub const B_AX_MDIO_WFLAG: u16 = 1 << 8;
pub const B_AX_MDIO_RFLAG: u16 = 1 << 9;
pub const B_AX_MDIO_PHY_ADDR_MASK: u16 = 0x3000;
pub const MDIO_PG0_G1: u16 = 0;
pub const MDIO_PG1_G1: u16 = 1;
pub const MDIO_PG0_G2: u16 = 2;
pub const MDIO_PG1_G2: u16 = 3;

pub const R_AX_PCIE_HIMR00: u32 = 0x10b0;
pub const R_AX_PCIE_HIMR10: u32 = 0x13b0;

pub const R_AX_RXQ_RXBD_DESA_L: u32 = 0x1100;
pub const R_AX_RPQ_RXBD_DESA_L: u32 = 0x1108;
pub const R_AX_ACH0_TXBD_DESA_L: u32 = 0x1110;
pub const R_AX_ACH1_TXBD_DESA_L: u32 = 0x1118;
pub const R_AX_ACH2_TXBD_DESA_L: u32 = 0x1120;
pub const R_AX_ACH3_TXBD_DESA_L: u32 = 0x1128;
pub const R_AX_CH8_TXBD_DESA_L: u32 = 0x1150;
pub const R_AX_CH9_TXBD_DESA_L: u32 = 0x1158;
pub const R_AX_CH12_TXBD_DESA_L: u32 = 0x1160;

pub const R_AX_PCIE_DBG_CTRL: u32 = 0x11c0;
pub const B_AX_EN_STUCK_DBG: u32 = 1;
pub const B_AX_ASFF_FULL_NO_STK: u32 = 1 << 1;

pub const R_AX_LBC_WATCHDOG: u32 = 0x11d8;
pub const B_AX_LBC_EN: u32 = 1;
pub const B_AX_LBC_FLAG: u32 = 1 << 1;
pub const B_AX_LBC_TIMER: u32 = 0x0000_00f0;
pub const MAC_AX_LBC_TMR_2MS: u32 = 8;

pub const R_AX_ACH0_BDRAM_CTRL: u32 = 0x1200;
pub const R_AX_ACH1_BDRAM_CTRL: u32 = 0x1204;
pub const R_AX_ACH2_BDRAM_CTRL: u32 = 0x1208;
pub const R_AX_ACH3_BDRAM_CTRL: u32 = 0x120c;
pub const R_AX_CH8_BDRAM_CTRL: u32 = 0x1220;
pub const R_AX_CH9_BDRAM_CTRL: u32 = 0x1224;
pub const R_AX_CH12_BDRAM_CTRL: u32 = 0x1228;

pub const R_AX_PCIE_EXP_CTRL: u32 = 0x13f0;
pub const B_AX_SIC_EN_FORCE_CLKREQ: u32 = 1 << 4;
pub const B_AX_MAX_TAG_NUM: u32 = 0x0007_0000;

pub const MAC_AX_TX_BURST_2048B: u32 = 7;
pub const MAC_AX_RX_BURST_128B: u32 = 3;
pub const MAC_AX_WD_DMA_INTVL_256NS: u32 = 1;
pub const MAC_AX_TAG_NUM_8: u32 = 7;

pub const RTW89_PCIE_PHY_RATE: u16 = 0x0082;
pub const RTW89_PCIE_PHY_RATE_MASK: u8 = 0x03;
pub const RTW89_PCIE_L1_CTRL: u16 = 0x0719;
pub const RTW89_PCIE_BIT_L1: u8 = 1 << 3;

pub const RAC_REG_REV2: u8 = 0x1b;
pub const BAC_CMU_EN_DLY_MASK: u16 = 0xf000;
pub const PCIE_DPHY_DLY_25US: u16 = 0x1;

pub const RAC_REG_FLD_0: u8 = 0x1d;
pub const BAC_AUTOK_N_MASK: u16 = 0x000c;
pub const PCIE_AUTOK_4: u16 = 0x3;

pub const RAC_CTRL_PPR_V1: u8 = 0x30;
pub const B_AX_CALIB_EN: u16 = 1 << 13;

pub const TXBD_HW_IDX_MASK: u32 = 0x0fff_0000;
pub const RTW89_PCI_TXBD_OPT_LS: u16 = 1 << 14;
pub const RTW89_PCI_MULTITAG: usize = 8;

// --- HCI / DMAC / DLE / HFC / CMAC registers ---

pub const R_AX_HCI_FUNC_EN: u32 = 0x8380;
pub const B_AX_HCI_TXDMA_EN: u32 = 1;
pub const B_AX_HCI_RXDMA_EN: u32 = 1 << 1;

pub const R_AX_DMAC_FUNC_EN: u32 = 0x8400;
pub const B_AX_DMACREG_GCKEN: u32 = 1 << 15;
pub const B_AX_MAC_SEC_EN: u32 = 1 << 16;
pub const B_AX_BBRPT_EN: u32 = 1 << 17;
pub const B_AX_DISPATCHER_EN: u32 = 1 << 18;
pub const B_AX_DLE_CPUIO_EN: u32 = 1 << 19;
pub const B_AX_PKT_IN_EN: u32 = 1 << 20;
pub const B_AX_DMAC_TBL_EN: u32 = 1 << 21;
pub const B_AX_PKT_BUF_EN: u32 = 1 << 22;
pub const B_AX_DLE_PLE_EN: u32 = 1 << 23;
pub const B_AX_STA_SCH_EN: u32 = 1 << 24;
pub const B_AX_TXPKT_CTRL_EN: u32 = 1 << 25;
pub const B_AX_DLE_WDE_EN: u32 = 1 << 26;
pub const B_AX_WD_RLS_EN: u32 = 1 << 27;
pub const B_AX_MPDU_PROC_EN: u32 = 1 << 28;
pub const B_AX_DMAC_FUNC_EN: u32 = 1 << 29;
pub const B_AX_MAC_FUNC_EN: u32 = 1 << 30;

pub const R_AX_DMAC_CLK_EN: u32 = 0x8404;
pub const B_AX_AXIDMA_CLK_EN: u32 = 1 << 9;
pub const B_AX_DISPATCHER_CLK_EN: u32 = 1 << 18;
pub const B_AX_DLE_PLE_CLK_EN: u32 = 1 << 23;
pub const B_AX_DLE_WDE_CLK_EN: u32 = 1 << 26;

pub const R_AX_TX_ADDRESS_INFO_MODE_SETTING: u32 = 0x8810;
pub const B_AX_HOST_ADDR_INFO_8B_SEL: u32 = 1;

pub const R_AX_HCI_FC_CTRL: u32 = 0x8a00;
pub const B_AX_HCI_FC_EN: u32 = 1;
pub const B_AX_HCI_FC_CH12_EN: u32 = 1 << 3;
pub const B_AX_HCI_FC_CH12_FULL_COND_MASK: u32 = 0x0000_0c00;

pub const R_AX_CH_PAGE_CTRL: u32 = 0x8a04;
pub const B_AX_PREC_PAGE_CH12_MASK: u32 = 0x01ff_0000;

pub const R_AX_WDE_PKTBUF_CFG: u32 = 0x8c08;
pub const B_AX_WDE_PAGE_SEL_MASK: u32 = 0x0000_0003;
pub const B_AX_WDE_START_BOUND_MASK: u32 = 0x0000_3f00;
pub const B_AX_WDE_FREE_PAGE_NUM_MASK: u32 = 0x1fff_0000;
pub const S_AX_WDE_PAGE_SEL_64: u32 = 0;

pub const R_AX_WDE_QTA0_CFG: u32 = 0x8c40;
pub const R_AX_WDE_QTA1_CFG: u32 = 0x8c44;
pub const R_AX_WDE_QTA3_CFG: u32 = 0x8c4c;
pub const R_AX_WDE_QTA4_CFG: u32 = 0x8c50;
pub const B_AX_WDE_MIN_SIZE_MASK: u32 = 0x0000_0fff;
pub const B_AX_WDE_MAX_SIZE_MASK: u32 = 0x0fff_0000;

pub const R_AX_WDE_INI_STATUS: u32 = 0x8d00;
pub const WDE_MGN_INI_RDY: u32 = 0x0000_0003;

pub const R_AX_PLE_PKTBUF_CFG: u32 = 0x9008;
pub const B_AX_PLE_PAGE_SEL_MASK: u32 = 0x0000_0003;
pub const B_AX_PLE_START_BOUND_MASK: u32 = 0x0000_3f00;
pub const B_AX_PLE_FREE_PAGE_NUM_MASK: u32 = 0x1fff_0000;
pub const S_AX_PLE_PAGE_SEL_128: u32 = 1;

pub const R_AX_PLE_QTA0_CFG: u32 = 0x9040;
pub const R_AX_PLE_QTA1_CFG: u32 = 0x9044;
pub const R_AX_PLE_QTA2_CFG: u32 = 0x9048;
pub const R_AX_PLE_QTA3_CFG: u32 = 0x904c;
pub const R_AX_PLE_QTA4_CFG: u32 = 0x9050;
pub const R_AX_PLE_QTA5_CFG: u32 = 0x9054;
pub const R_AX_PLE_QTA6_CFG: u32 = 0x9058;
pub const R_AX_PLE_QTA7_CFG: u32 = 0x905c;
pub const R_AX_PLE_QTA8_CFG: u32 = 0x9060;
pub const R_AX_PLE_QTA9_CFG: u32 = 0x9064;
pub const R_AX_PLE_QTA10_CFG: u32 = 0x9068;
pub const B_AX_PLE_MIN_SIZE_MASK: u32 = 0x0000_0fff;
pub const B_AX_PLE_MAX_SIZE_MASK: u32 = 0x0fff_0000;

pub const R_AX_PLE_INI_STATUS: u32 = 0x9100;
pub const PLE_MGN_INI_RDY: u32 = 0x0000_0003;

pub const R_AX_PKTIN_SETTING: u32 = 0x9a00;
pub const B_AX_WD_ADDR_INFO_LENGTH: u32 = 1 << 1;

pub const R_AX_CMAC_FUNC_EN: u32 = 0xc000;
pub const B_AX_RMAC_EN: u32 = 1;
pub const B_AX_TMAC_EN: u32 = 1 << 1;
pub const B_AX_SCHEDULER_EN: u32 = 1 << 2;
pub const B_AX_PTCLTOP_EN: u32 = 1 << 3;
pub const B_AX_CMAC_DMA_EN: u32 = 1 << 4;
pub const B_AX_PHYINTF_EN: u32 = 1 << 5;
pub const B_AX_FORCE_CMACREG_GCKEN: u32 = 1 << 15;
pub const B_AX_CMAC_RXEN: u32 = 1 << 28;
pub const B_AX_CMAC_TXEN: u32 = 1 << 29;
pub const B_AX_CMAC_EN: u32 = 1 << 30;

// --- Firmware download / H2C / TXWD constants ---

pub const FWDL_INITIAL_STATE: u8 = 0;
pub const FWDL_CHECKSUM_FAIL: u8 = 2;
pub const FWDL_SECURITY_FAIL: u8 = 3;
pub const FWDL_CV_NOT_MATCH: u8 = 4;
pub const FWDL_WCPU_FW_INIT_RDY: u8 = 7;
pub const FWDL_SECTION_PER_PKT_LEN: usize = 2020;
pub const FWDL_WAIT_US: u64 = 400_000;

pub const H2C_HEADER_LEN: usize = 8;
pub const H2C_CAT_MAC: u32 = 0x1;
pub const H2C_CL_MAC_FWDL: u32 = 0x3;
pub const H2C_FUNC_MAC_FWHDR_DL: u32 = 0x0;

pub const TXWD_BODY_LEN: usize = 24;
pub const TXWD_INFO_LEN: usize = 24;
pub const TXWP_INFO_LEN: usize = 8;
pub const TXADDR_INFO_LEN: usize = 8;
pub const RTW89_DMA_ACH0: u32 = 0;
pub const RTW89_DMA_B0MG: u32 = 8;
pub const RTW89_DMA_B0HI: u32 = 9;
pub const RTW89_DMA_H2C: u32 = 12;
pub const TXWD_BODY0_FW_DL: u32 = 1 << 20;
pub const TXWD_BODY0_CHANNEL_DMA_SHIFT: u32 = 16;
pub const TXWD_BODY2_TXPKT_SIZE_MASK: u32 = 0x3fff;

// --- AX MAC BB/RF enable, DMAC/CMAC clocks, DLE, HFC, and indirect tables ---

pub const R_AX_AFE_CTRL1: u32 = 0x0024;
pub const R_AX_GPIO_MUXCFG: u32 = 0x0040;
pub const B_AX_ENBT: u8 = 1 << 5;
pub const B_AX_BTMODE_MASK: u8 = 0xc0;
pub const MAC_AX_BT_MODE_0_3: u8 = 0;

pub const R_AX_SYS_ISO_CTRL_EXTEND: u32 = 0x0080;
pub const B_AX_CMAC1_FEN: u32 = 1 << 30;

pub const R_AX_AFE_OFF_CTRL1: u32 = 0x0444;
pub const B_AX_S0_LDO_VSEL_F_MASK: u32 = 0x0060_0000;
pub const B_AX_S1_LDO_VSEL_F_MASK: u32 = 0x0300_0000;

pub const R_AX_FILTER_MODEL_ADDR: u32 = 0x0c04;
pub const R_AX_INDIR_ACCESS_ENTRY: u32 = 0x4_0000;
pub const DMAC_TBL_BASE_ADDR: u32 = 0x1880_0000;
pub const CMAC_TBL_BASE_ADDR: u32 = 0x1884_0000;
pub const CCTL_INFO_SIZE: u32 = 0x20;

pub const R_AX_PHYREG_SET: u32 = 0x8040;
pub const PHYREG_SET_XYN_CYCLE: u8 = 0x0e;

pub const XTAL_SI_RF00S_EN: u8 = 0x07;
pub const XTAL_SI_RF10S_EN: u8 = 0x07;
pub const FULL_BIT_MASK: u8 = 0xff;

pub const B_AX_DMAC_CRPRT: u32 = 1 << 31;
pub const B_AX_MAC_SEC_CLK_EN: u32 = 1 << 16;
pub const B_AX_BBRPT_CLK_EN: u32 = 1 << 17;
pub const B_AX_DLE_CPUIO_CLK_EN: u32 = 1 << 19;
pub const B_AX_PKT_IN_CLK_EN: u32 = 1 << 20;
pub const B_AX_STA_SCH_CLK_EN: u32 = 1 << 24;
pub const B_AX_TXPKT_CTRL_CLK_EN: u32 = 1 << 25;
pub const B_AX_WD_RLS_CLK_EN: u32 = 1 << 27;

// --- PCIe LTR registers (`rtw89_pci_ltr_set`) ---

pub const R_AX_LTR_CTRL_0: u32 = 0x8410;
pub const B_AX_LTR_HW_EN: u32 = 1;
pub const B_AX_LTR_EN: u32 = 1 << 1;
pub const B_AX_LTR_WD_NOEMP_CHK: u32 = 1 << 6;
pub const B_AX_LTR_IDLE_TIMER_IDX_MASK: u32 = 0x0000_0700;
pub const B_AX_LTR_SPACE_IDX_MASK: u32 = 0x0000_3000;
pub const PCI_LTR_SPC_500US: u32 = 2;
pub const PCI_LTR_IDLE_TIMER_3_2MS: u32 = 7;

pub const R_AX_LTR_CTRL_1: u32 = 0x8414;
pub const B_AX_LTR_RX0_TH_MASK: u32 = 0x0000_0fff;
pub const B_AX_LTR_RX1_TH_MASK: u32 = 0x0fff_0000;
pub const R_AX_LTR_IDLE_LATENCY: u32 = 0x8418;
pub const R_AX_LTR_ACTIVE_LATENCY: u32 = 0x841c;

// --- HFC / DLE full SCC registers ---

pub const DLE_BOUND_UNIT: u32 = 8192;
pub const B_AX_HCI_FC_MODE_MASK: u32 = 0x0000_0006;
pub const B_AX_HCI_FC_WD_FULL_COND_MASK: u32 = 0x0000_0030;
pub const B_AX_HCI_FC_WP_CH07_FULL_COND_MASK: u32 = 0x0000_00c0;
pub const B_AX_HCI_FC_WP_CH811_FULL_COND_MASK: u32 = 0x0000_0300;
pub const B_AX_PREC_PAGE_CH011_MASK: u32 = 0x0000_01ff;

pub const R_AX_ACH0_PAGE_CTRL: u32 = 0x8a10;
pub const R_AX_ACH0_PAGE_INFO: u32 = 0x8a50;
pub const B_AX_MIN_PG_MASK: u32 = 0x0000_1fff;
pub const B_AX_MAX_PG_MASK: u32 = 0x1fff_0000;
pub const B_AX_GRP: u32 = 1 << 31;
pub const B_AX_USE_PG_MASK: u32 = 0x0000_1fff;
pub const B_AX_AVAL_PG_MASK: u32 = 0x0fff_0000;

pub const R_AX_PUB_PAGE_INFO3: u32 = 0x8a8c;
pub const R_AX_PUB_PAGE_CTRL1: u32 = 0x8a90;
pub const B_AX_PUBPG_G0_MASK: u32 = 0x0000_1fff;
pub const B_AX_PUBPG_G1_MASK: u32 = 0x1fff_0000;
pub const R_AX_PUB_PAGE_CTRL2: u32 = 0x8a94;
pub const B_AX_PUBPG_ALL_MASK: u32 = 0x0000_1fff;
pub const R_AX_PUB_PAGE_INFO1: u32 = 0x8a98;
pub const R_AX_PUB_PAGE_INFO2: u32 = 0x8a9c;
pub const R_AX_WP_PAGE_CTRL1: u32 = 0x8aa0;
pub const B_AX_PREC_PAGE_WP_CH07_MASK: u32 = 0x0000_01ff;
pub const B_AX_PREC_PAGE_WP_CH811_MASK: u32 = 0x01ff_0000;
pub const R_AX_WP_PAGE_CTRL2: u32 = 0x8aa4;
pub const B_AX_WP_THRD_MASK: u32 = 0x0000_1fff;
pub const R_AX_WP_PAGE_INFO1: u32 = 0x8aa8;

// --- DMAC STA scheduler, MPDU processor, security engine, WDRLS ---

pub const R_AX_WDRLS_CFG: u32 = 0x9408;
pub const B_AX_WDRLS_MODE_MASK: u32 = 0x0000_0003;
pub const RTW89_RPR_MODE_POH: u32 = 0;
pub const R_AX_RLSRPT0_CFG0: u32 = 0x9410;
pub const B_AX_RLSRPT0_FLTR_MAP_MASK: u32 = 0x0f00_0000;
pub const R_AX_RLSRPT0_CFG1: u32 = 0x9414;
pub const B_AX_RLSRPT0_AGGNUM_MASK: u32 = 0x0000_00ff;
pub const B_AX_RLSRPT0_TO_MASK: u32 = 0x00ff_0000;

pub const R_AX_MPDU_PROC: u32 = 0x9c00;
pub const B_AX_APPEND_FCS: u32 = 1;
pub const B_AX_A_ICV_ERR: u32 = 1 << 1;
pub const R_AX_ACTION_FWD0: u32 = 0x9c04;
pub const TRXCFG_MPDU_PROC_ACT_FRWD: u32 = 0x02a9_5a95;
pub const R_AX_TF_FWD: u32 = 0x9c14;
pub const TRXCFG_MPDU_PROC_TF_FRWD: u32 = 0x0000_aa55;
pub const R_AX_HW_RPT_FWD: u32 = 0x9c18;
pub const B_AX_FWD_PPDU_STAT_MASK: u32 = 0x0000_0003;
pub const RTW89_PRPT_DEST_HOST: u32 = 1;
pub const R_AX_CUT_AMSDU_CTRL: u32 = 0x9c40;
pub const TRXCFG_MPDU_PROC_CUT_CTRL: u32 = 0x010e_05f0;

pub const R_AX_SEC_ENG_CTRL: u32 = 0x9d00;
pub const B_AX_SEC_TX_ENC: u32 = 1;
pub const B_AX_SEC_RX_DEC: u32 = 1 << 1;
pub const B_AX_BC_DEC: u32 = 1 << 2;
pub const B_AX_MC_DEC: u32 = 1 << 3;
pub const B_AX_CLK_EN_WEP_TKIP: u32 = 1 << 8;
pub const B_AX_CLK_EN_WAPI: u32 = 1 << 9;
pub const B_AX_CLK_EN_CGCMP: u32 = 1 << 10;
pub const B_AX_TX_PARTIAL_MODE: u32 = 1 << 11;
pub const R_AX_SEC_MPDU_PROC: u32 = 0x9d04;
pub const B_AX_APPEND_MIC: u32 = 1;
pub const B_AX_APPEND_ICV: u32 = 1 << 1;

pub const R_AX_SS_CTRL: u32 = 0x9e10;
pub const B_AX_SS_EN: u8 = 1;
pub const B_AX_SS_NONEMPTY_SS2FINFO_EN: u32 = 1 << 28;
pub const B_AX_SS_WARM_INIT_FLG: u32 = 1 << 29;
pub const B_AX_SS_INIT_DONE_1: u32 = 1 << 31;

// --- CMAC0 registers ---

pub const B_AX_CMAC_CRPRT: u32 = 1 << 31;
pub const R_AX_CK_EN: u32 = 0xc004;
pub const B_AX_RMAC_CKEN: u32 = 1;
pub const B_AX_TMAC_CKEN: u32 = 1 << 1;
pub const B_AX_SCHEDULER_CKEN: u32 = 1 << 2;
pub const B_AX_PTCLTOP_CKEN: u32 = 1 << 3;
pub const B_AX_CMAC_DMA_CKEN: u32 = 1 << 4;
pub const B_AX_PHYINTF_CKEN: u32 = 1 << 5;
pub const B_AX_CMAC_CKEN: u32 = 1 << 30;

pub const R_AX_WMAC_RFMOD: u32 = 0xc010;
pub const B_AX_WMAC_RFMOD_MASK: u8 = 0x03;
pub const R_AX_TX_SUB_CARRIER_VALUE: u32 = 0xc088;
pub const B_AX_TXSC_20M_MASK: u32 = 0x0000_000f;
pub const B_AX_TXSC_40M_MASK: u32 = 0x0000_00f0;
pub const B_AX_TXSC_80M_MASK: u32 = 0x0000_0f00;
pub const R_AX_PTCL_RRSR1: u32 = 0xc090;
pub const B_AX_RRSR_RATE_EN_MASK: u32 = 0x0000_0f00;
pub const RRSR_OFDM_CCK_EN: u32 = 3;

pub const R_AX_PREBKF_CFG_0: u32 = 0xc338;
pub const B_AX_PREBKF_TIME_MASK: u32 = 0x0000_001f;
pub const SCH_PREBKF_24US: u32 = 0x18;
pub const R_AX_PREBKF_CFG_1: u32 = 0xc33c;
pub const B_AX_SIFS_MACTXEN_T1_MASK: u32 = 0x0000_007f;
pub const SIFS_MACTXEN_T1: u32 = 0x47;

pub const R_AX_CCA_CFG_0: u32 = 0xc340;
pub const B_AX_BTCCA_EN: u32 = 1 << 5;
pub const B_AX_BTCCA_BRK_TXOP_EN: u16 = 1 << 9;
pub const R_AX_CTN_TXEN: u32 = 0xc348;
pub const B_AX_CTN_TXEN_ALL_MASK: u16 = 0xffff;
pub const R_AX_CCA_CONTROL: u32 = 0xc390;
pub const B_AX_CTN_CHK_CCA_P20: u32 = 1;
pub const B_AX_CTN_CHK_CCA_S20: u32 = 1 << 1;
pub const B_AX_CTN_CHK_CCA_S40: u32 = 1 << 2;
pub const B_AX_CTN_CHK_CCA_S80: u32 = 1 << 3;
pub const B_AX_CTN_CHK_EDCCA: u32 = 1 << 4;
pub const B_AX_CTN_CHK_BTCCA: u32 = 1 << 5;
pub const B_AX_CTN_CHK_BASIC_NAV: u32 = 1 << 6;
pub const B_AX_CTN_CHK_INTRA_NAV: u32 = 1 << 7;
pub const B_AX_CTN_CHK_TXNAV: u32 = 1 << 8;
pub const B_AX_SIFS_CHK_CCA_P20: u32 = 1 << 16;
pub const B_AX_SIFS_CHK_CCA_S20: u32 = 1 << 17;
pub const B_AX_SIFS_CHK_CCA_S40: u32 = 1 << 18;
pub const B_AX_SIFS_CHK_CCA_S80: u32 = 1 << 19;
pub const B_AX_SIFS_CHK_EDCCA: u32 = 1 << 20;
pub const B_AX_SIFS_CHK_BTCCA: u32 = 1 << 21;
pub const B_AX_TB_CHK_CCA_P20: u32 = 1 << 24;
pub const B_AX_TB_CHK_CCA_S20: u32 = 1 << 25;
pub const B_AX_TB_CHK_CCA_S40: u32 = 1 << 26;
pub const B_AX_TB_CHK_CCA_S80: u32 = 1 << 27;
pub const B_AX_TB_CHK_EDCCA: u32 = 1 << 28;
pub const B_AX_TB_CHK_BTCCA: u32 = 1 << 29;
pub const B_AX_TB_CHK_BASIC_NAV: u32 = 1 << 30;
pub const B_AX_TB_CHK_TX_NAV: u32 = 1 << 31;

pub const R_AX_SCH_EXT_CTRL: u32 = 0xc3fc;
pub const B_AX_PORT_RST_TSF_ADV: u32 = 1 << 1;

// --- Port 0 registers ---

pub const R_AX_PORT_CFG_P0: u32 = 0xc400;
pub const B_AX_RXBCN_RPT_EN: u32 = 1;
pub const B_AX_TXBCN_RPT_EN: u32 = 1 << 1;
pub const B_AX_PORT_FUNC_EN: u32 = 1 << 2;
pub const B_AX_TSF_UDT_EN: u32 = 1 << 3;
pub const B_AX_RX_BSSID_FIT_EN: u32 = 1 << 4;
pub const B_AX_NET_TYPE_MASK: u32 = 0x0000_0c00;
pub const B_AX_BCNTX_EN: u32 = 1 << 12;
pub const B_AX_TBTT_PROHIB_EN: u32 = 1 << 13;
pub const B_AX_BRK_SETUP: u32 = 1 << 16;

pub const R_AX_TBTT_PROHIB_P0: u32 = 0xc404;
pub const B_AX_TBTT_SETUP_MASK: u32 = 0x0000_00ff;
pub const B_AX_TBTT_HOLD_MASK: u32 = 0x0fff_0000;
pub const R_AX_BCN_AREA_P0: u32 = 0xc408;
pub const B_AX_BCN_MSK_AREA_MASK: u32 = 0x0fff_0000;
pub const R_AX_BCNERLYINT_CFG_P0: u32 = 0xc40c;
pub const B_AX_BCNERLY_MASK: u32 = 0x0000_0fff;
pub const R_AX_TBTTERLYINT_CFG_P0: u32 = 0xc40e;
pub const B_AX_TBTTERLY_MASK: u16 = 0x0fff;
pub const R_AX_BCN_SPACE_CFG_P0: u32 = 0xc414;
pub const B_AX_BCN_SPACE_MASK: u32 = 0x0000_ffff;
pub const R_AX_DTIM_CTRL_P0: u32 = 0xc426;
pub const B_AX_DTIM_NUM_MASK: u16 = 0xff00;
pub const R_AX_MBSSID_CTRL: u32 = 0xc568;
pub const B_AX_P0MB_ALL_MASK: u32 = 0x00ff_fffe;
pub const R_AX_P0MB_HGQ_WINDOW_CFG_0: u32 = 0xc590;
pub const R_AX_MBSSID_DROP_0: u32 = 0xc63c;
pub const B_AX_PORT_DROP_4_0_MASK: u32 = 0x001f_0000;
pub const R_AX_PTCL_BSS_COLOR_0: u32 = 0xc6a0;
pub const B_AX_BSS_COLOB_AX_PORT_0_MASK: u32 = 0x0000_003f;
pub const R_AX_MD_TSFT_STMP_CTL: u32 = 0xca08;
pub const B_AX_UPD_TIMIE: u8 = 1;
pub const B_AX_UPD_HGQMD: u8 = 1 << 1;

pub const BCN_INTERVAL: u32 = 100;
pub const BCN_ERLY_DEF: u32 = 160;
pub const BCN_SETUP_DEF: u32 = 2;
pub const BCN_HOLD_DEF: u32 = 200;
pub const BCN_MASK_DEF: u32 = 0;
pub const TBTT_ERLY_DEF: u16 = 5;
pub const BCN_ERLY_SET_DLY_US: u64 = 20;

// --- PTCL / CMAC_DMA / TMAC / TRXPTCL / RMAC ---

pub const R_AX_PTCL_COMMON_SETTING_0: u32 = 0xc600;
pub const B_AX_CMAC_TX_MODE_0: u8 = 1;
pub const B_AX_CMAC_TX_MODE_1: u8 = 1 << 1;
pub const B_AX_PTCL_TRIGGER_SS_EN_0: u8 = 1 << 2;
pub const B_AX_PTCL_TRIGGER_SS_EN_1: u8 = 1 << 3;
pub const B_AX_PTCL_TRIGGER_SS_EN_UL: u8 = 1 << 4;
pub const R_AX_AGG_LEN_VHT_0: u32 = 0xc618;
pub const B_AX_AMPDU_MAX_LEN_VHT_MASK: u32 = 0x000f_ffff;
pub const R_AX_SIFS_SETTING: u32 = 0xc624;
pub const B_AX_HW_CTS2SELF_EN: u32 = 1 << 16;
pub const B_AX_HW_CTS2SELF_PKT_LEN_TH_TWW_MASK: u32 = 0x00fc_0000;
pub const B_AX_HW_CTS2SELF_PKT_LEN_TH_MASK: u32 = 0xff00_0000;
pub const S_AX_CTS2S_TH_1K: u32 = 4;
pub const S_AX_CTS2S_TH_SEC_256B: u32 = 1;
pub const R_AX_TXRATE_CHK: u32 = 0xc628;
pub const B_AX_CHECK_CCK_EN: u8 = 1;
pub const B_AX_RTS_LIMIT_IN_OFDM6: u8 = 1 << 1;
pub const B_AX_BAND_MODE: u8 = 1 << 4;
pub const R_AX_PTCLRPT_FULL_HDL: u32 = 0xc660;
pub const B_AX_SPE_RPT_PATH_MASK: u8 = 0x30;
pub const FWD_TO_WLCPU: u8 = 1;
pub const R_AX_PTCL_FSM_MON: u32 = 0xc6e8;
pub const B_AX_PTCL_TX_ARB_TO_THR_MASK: u32 = 0x0000_003f;
pub const B_AX_PTCL_TX_ARB_TO_MODE: u32 = 1 << 6;
pub const S_AX_PTCL_TO_2MS: u32 = 0x3f;

pub const R_AX_RXDMA_CTRL_0: u32 = 0xc804;
pub const RX_FULL_MODE: u8 = 0x3f;

pub const R_AX_TCR0: u32 = 0xca00;
pub const B_AX_TCR_UDF_THSD_MASK: u32 = 0x007f_0000;
pub const TCR_UDF_THSD: u32 = 6;
pub const R_AX_TXD_FIFO_CTRL: u32 = 0xca1c;
pub const B_AX_TXDFIFO_LOW_MCS_THRE_MASK: u32 = 0x0000_0f00;
pub const B_AX_TXDFIFO_HIGH_MCS_THRE_MASK: u32 = 0x0000_f000;
pub const TXDFIFO_LOW_MCS_THRE: u32 = 7;
pub const TXDFIFO_HIGH_MCS_THRE: u32 = 7;

pub const R_AX_RSP_CHK_SIG: u32 = 0xcc00;
pub const B_AX_RSP_CHK_TXNAV: u32 = 1 << 19;
pub const B_AX_RSP_CHK_INTRA_NAV: u32 = 1 << 20;
pub const B_AX_RSP_CHK_BASIC_NAV: u32 = 1 << 21;
pub const R_AX_TRXPTCL_RESP_0: u32 = 0xcc04;
pub const B_AX_WMAC_SPEC_SIFS_CCK_MASK: u32 = 0x0000_00ff;
pub const B_AX_WMAC_SPEC_SIFS_OFDM_MASK: u32 = 0x0000_ff00;
pub const B_AX_RSP_CHK_CCA: u32 = 1 << 23;
pub const B_AX_RSP_CHK_EDCCA: u32 = 1 << 24;
pub const B_AX_RSP_CHK_BTCCA: u32 = 1 << 25;
pub const B_AX_RSP_CHK_SEC_CCA_20: u32 = 1 << 26;
pub const B_AX_RSP_CHK_SEC_CCA_40: u32 = 1 << 27;
pub const B_AX_RSP_CHK_SEC_CCA_80: u32 = 1 << 28;
pub const WMAC_SPEC_SIFS_CCK: u32 = 0x0a;
pub const WMAC_SPEC_SIFS_OFDM_52B: u32 = 0x11;

pub const R_AX_TRXPTCL_RRSR_CTL_0: u32 = 0xcc08;
pub const B_AX_WMAC_RESP_REF_RATE_SEL: u32 = 1 << 9;
pub const B_AX_WMAC_RESP_RSC_MASK: u32 = 0x0000_0c00;
pub const R_AX_MAC_LOOPBACK: u32 = 0xcc20;
pub const B_AX_MACLBK_EN: u32 = 1;
pub const R_AX_WMAC_NAV_CTL: u32 = 0xcc80;
pub const B_AX_WMAC_NAV_UPPER_MASK: u32 = 0x0000_ff00;
pub const B_AX_WMAC_TF_UP_NAV_EN: u32 = 1 << 16;
pub const B_AX_WMAC_PLCP_UP_NAV_EN: u32 = 1 << 17;
pub const B_AX_WMAC_NAV_UPPER_EN: u32 = 1 << 26;
pub const NAV_25MS: u32 = 0xc4;
pub const R_AX_RXTRIG_TEST_USER_2: u32 = 0xccb0;
pub const B_AX_RXTRIG_FCSCHK_EN: u32 = 1 << 20;

pub const R_AX_RCR: u32 = 0xce00;
pub const B_AX_CH_EN_MASK: u8 = 0x0f;
pub const R_AX_DLK_PROTECT_CTL: u32 = 0xce02;
pub const B_AX_RX_DLK_RST_EN: u16 = 1 << 1;
pub const B_AX_RX_DLK_DATA_TIME_MASK: u16 = 0x00f0;
pub const B_AX_RX_DLK_CCA_TIME_MASK: u16 = 0xff00;
pub const TRXCFG_RMAC_DATA_TO: u16 = 15;
pub const TRXCFG_RMAC_CCA_TO: u16 = 32;

pub const R_AX_PLCP_HDR_FLTR: u32 = 0xce04;
pub const B_AX_CCK_CRC_CHK: u16 = 1;
pub const B_AX_CCK_SIG_CHK: u16 = 1 << 1;
pub const B_AX_LSIG_PARITY_CHK_EN: u16 = 1 << 2;
pub const B_AX_SIGA_CRC_CHK: u16 = 1 << 3;
pub const B_AX_VHT_SU_SIGB_CRC_CHK: u16 = 1 << 4;
pub const B_AX_VHT_MU_SIGB_CRC_CHK: u16 = 1 << 5;
pub const B_AX_HE_SIGB_CRC_CHK: u16 = 1 << 6;

pub const R_AX_RX_FLTR_OPT: u32 = 0xce20;
pub const B_AX_A_A1_MATCH: u32 = 1 << 1;
pub const B_AX_A_BC: u32 = 1 << 2;
pub const B_AX_A_MC: u32 = 1 << 3;
pub const B_AX_A_UC_CAM_MATCH: u32 = 1 << 4;
pub const B_AX_A_BC_CAM_MATCH: u32 = 1 << 5;
pub const B_AX_A_MC_LIST_CAM_MATCH: u32 = 1 << 6;
pub const B_AX_A_BCN_CHK_EN: u32 = 1 << 7;
pub const B_AX_A_BCN_CHK_RULE_MASK: u32 = 0x0000_0300;
pub const B_AX_A_PWR_MGNT: u32 = 1 << 10;
pub const B_AX_A_CRC32_ERR: u32 = 1 << 11;
pub const B_AX_A_ERR_PKT: u32 = 1 << 13;
pub const B_AX_RX_MPDU_MAX_LEN_MASK: u32 = 0x003f_0000;
pub const B_AX_UID_FILTER_MASK: u32 = 0xff00_0000;

pub const R_AX_CTRL_FLTR: u32 = 0xce24;
pub const R_AX_MGNT_FLTR: u32 = 0xce28;
pub const R_AX_DATA_FLTR: u32 = 0xce2c;
pub const RX_FLTR_FRAME_DROP: u32 = 0x0000_0000;
pub const RX_FLTR_FRAME_TO_HOST: u32 = 0x5555_5555;
pub const RX_FLTR_FRAME_TO_WLCPU: u32 = 0xaaaa_aaaa;

pub const R_AX_ADDR_CAM_CTRL: u32 = 0xce34;
pub const B_AX_ADDR_CAM_EN: u32 = 1;
pub const B_AX_ADDR_CAM_CLR: u32 = 1 << 8;
pub const B_AX_ADDR_CAM_RANGE_MASK: u32 = 0x00ff_0000;

pub const R_AX_RESPBA_CAM_CTRL: u32 = 0xce3c;
pub const B_AX_BACAM_RST_MASK: u32 = 0x0000_0003;
pub const S_AX_BACAM_RST_ALL: u32 = 2;
pub const B_AX_SSN_SEL: u8 = 1 << 2;

pub const R_AX_PPDU_STAT: u32 = 0xce40;
pub const B_AX_PPDU_STAT_RPT_EN: u32 = 1;
pub const B_AX_APP_MAC_INFO_RPT: u32 = 1 << 1;
pub const B_AX_APP_RX_CNT_RPT: u32 = 1 << 2;
pub const B_AX_APP_PLCP_HDR_RPT: u32 = 1 << 3;
pub const B_AX_PPDU_STAT_RPT_CRC32: u32 = 1 << 5;

pub const R_AX_RX_SR_CTRL: u32 = 0xce4a;
pub const B_AX_SR_EN: u8 = 1;
pub const R_AX_BSSID_SRC_CTRL: u32 = 0xce4b;
pub const B_AX_PLCP_SRC_EN: u8 = 1;

// --- MAC TX power tables (`0xd200..=0xd568`) ---

pub const R_AX_PWR_RATE_CTRL: u32 = 0xd200;
pub const B_AX_PWR_REF: u32 = 0x0fff_fc00;
pub const R_AX_PWR_RATE_OFST_CTRL: u32 = 0xd204;
pub const R_AX_PWR_COEXT_CTRL: u32 = 0xd220;
pub const R_AX_PWR_UL_CTRL0: u32 = 0xd240;
pub const R_AX_PWR_UL_CTRL2: u32 = 0xd248;
pub const R_AX_PWR_UL_TB_CTRL: u32 = 0xd288;
pub const B_AX_PWR_UL_TB_CTRL_EN: u32 = 1 << 31;
pub const R_AX_PWR_UL_TB_1T: u32 = 0xd28c;
pub const B_AX_PWR_UL_TB_1T_MASK: u32 = 0x0000_001f;
pub const R_AX_PWR_UL_TB_2T: u32 = 0xd290;
pub const B_AX_PWR_UL_TB_2T_MASK: u32 = 0x0000_001f;
pub const R_AX_PWR_BY_RATE: u32 = 0xd2c0;
pub const R_AX_PWR_LMT: u32 = 0xd2ec;
pub const R_AX_PWR_RU_LMT: u32 = 0xd33c;
pub const R_AX_PWR_MACID_LMT_TABLE0: u32 = 0xd36c;
pub const R_AX_PWR_MACID_LMT_TABLE127: u32 = 0xd568;

// --- BT-Coex / PTA / LTE indirect interface ---

pub const R_AX_WL_PRI_MSK: u32 = 0xda10;
pub const B_AX_PTA_WL_PRI_MASK_BCNQ: u32 = 1 << 8;
pub const R_BTC_BREAK_TABLE: u32 = 0xda2c;
pub const BTC_BREAK_PARAM: u32 = 0xf0ff_ffff;
pub const R_BTC_BT_COEX_MSK_TABLE: u32 = 0xda30;
pub const B_BTC_PRI_MASK_TX_RESP_V1: u32 = 1 << 3;
pub const B_BTC_PRI_MASK_RXCCK_V1: u32 = 1 << 28;
pub const R_AX_BT_COEX_CFG_2: u32 = 0xda34;
pub const B_AX_GNT_BT_POLARITY: u32 = 1 << 8;
pub const R_AX_CSR_MODE: u32 = 0xda40;
pub const B_AX_STATIS_BT_EN: u32 = 1 << 2;
pub const B_AX_WL_ACT_MSK: u32 = 1 << 3;
pub const B_AX_BT_CNT_RST: u32 = 1 << 16;
pub const R_AX_TDMA_MODE: u32 = 0xda4c;
pub const B_AX_RTK_BT_ENABLE: u8 = 1;
pub const R_AX_BT_COEX_CFG_5: u32 = 0xda6c;
pub const B_AX_BT_RPT_SAMPLE_RATE_MASK: u8 = 0x3f;
pub const MAC_AX_RTK_RATE: u8 = 5;

pub const R_AX_LTE_CTRL: u32 = 0xdaf0;
pub const R_AX_LTE_WDATA: u32 = 0xdaf4;
pub const R_AX_LTE_RDATA: u32 = 0xdaf8;
pub const R_AX_LTE_SW_CFG_1: u32 = 0x0038;
pub const R_AX_LTE_SW_CFG_2: u32 = 0x003c;
pub const B_AX_WL_RX_CTRL: u32 = 1 << 8;
pub const B_AX_GNT_WL_BB_S0_SW_CTRL: u32 = 1 << 8;
pub const B_AX_GNT_WL_BB_S0_SW_VAL: u32 = 1 << 9;
pub const B_AX_GNT_BT_BB_S0_SW_CTRL: u32 = 1 << 10;
pub const B_AX_GNT_BT_BB_S0_SW_VAL: u32 = 1 << 11;
pub const B_AX_GNT_WL_RFC_S0_SW_CTRL: u32 = 1 << 12;
pub const B_AX_GNT_WL_RFC_S0_SW_VAL: u32 = 1 << 13;
pub const B_AX_GNT_BT_RFC_S0_SW_CTRL: u32 = 1 << 14;
pub const B_AX_GNT_BT_RFC_S0_SW_VAL: u32 = 1 << 15;
pub const B_AX_GNT_WL_BB_S1_SW_CTRL: u32 = 1 << 24;
pub const B_AX_GNT_WL_BB_S1_SW_VAL: u32 = 1 << 25;
pub const B_AX_GNT_BT_BB_S1_SW_CTRL: u32 = 1 << 26;
pub const B_AX_GNT_BT_BB_S1_SW_VAL: u32 = 1 << 27;
pub const B_AX_GNT_WL_RFC_S1_SW_CTRL: u32 = 1 << 28;
pub const B_AX_GNT_WL_RFC_S1_SW_VAL: u32 = 1 << 29;
pub const B_AX_GNT_BT_RFC_S1_SW_CTRL: u32 = 1 << 30;
pub const B_AX_GNT_BT_RFC_S1_SW_VAL: u32 = 1 << 31;

pub const BTC_BT_SS_GROUP: u8 = 0;
pub const BTC_BT_TX_GROUP: u8 = 2;
pub const BTC_BT_RX_GROUP: u8 = 3;

// --- AX PHY / BB registers (offsets relative to `PHY_CR_BASE = 0x1_0000`) ---

pub const BYPASS_CR_DATA: u32 = 0xbabe_cafe;
pub const PHY_HEADLINE_VALID: u32 = 0xf;
pub const PHY_COND_CHECK: u32 = 0x4;
pub const PHY_COND_BRANCH_IF: u32 = 0x8;
pub const PHY_COND_BRANCH_ELIF: u32 = 0x9;
pub const PHY_COND_BRANCH_ELSE: u32 = 0xa;
pub const PHY_COND_BRANCH_END: u32 = 0xb;
pub const PHY_COND_DONT_CARE: u8 = 0xff;

pub const R_ANAPAR_PW15: u32 = 0x030c;
pub const B_ANAPAR_PW15_H: u32 = 0x0f00_0000;
pub const B_ANAPAR_PW15: u32 = 0xff00_0000;
pub const R_ANAPAR: u32 = 0x032c;
pub const B_ANAPAR_EN: u32 = 1 << 16;
pub const B_ANAPAR_15: u32 = 0xffff_0000;
pub const B_ANAPAR_FLTRST: u32 = 1 << 22;
pub const B_ANAPAR_ADCCLK: u32 = 1 << 30;
pub const B_ANAPAR_EN1: u32 = 1 << 31;
pub const R_CIRST: u32 = 0x035c;
pub const B_CIRST_SYN: u32 = 0x0000_0c00;

pub const R_SWSI_DATA_V1: u32 = 0x0370;
pub const B_SWSI_DATA_VAL_V1: u32 = 0x000f_ffff;
pub const B_SWSI_DATA_ADDR_V1: u32 = 0x0ff0_0000;
pub const B_SWSI_DATA_PATH_V1: u32 = 0x7000_0000;
pub const B_SWSI_DATA_BIT_MASK_EN_V1: u32 = 1 << 31;
pub const R_SWSI_BIT_MASK_V1: u32 = 0x0374;
pub const R_SWSI_READ_ADDR_V1: u32 = 0x0378;
pub const B_SWSI_READ_ADDR_ADDR_V1: u32 = 0x0000_00ff;
pub const B_SWSI_READ_ADDR_PATH_V1: u32 = 0x0000_0700;
pub const B_SWSI_READ_ADDR_V1: u32 = 0x0000_07ff;
pub const R_SWSI_V1: u32 = 0x174c;
pub const B_SWSI_W_BUSY_V1: u32 = 1 << 24;
pub const B_SWSI_R_BUSY_V1: u32 = 1 << 25;
pub const B_SWSI_R_DATA_DONE_V1: u32 = 1 << 26;

pub const R_UPD_CLK_ADC: u32 = 0x0700;
pub const B_ENABLE_CCK: u32 = 1 << 5;
pub const B_UPD_CLK_ADC_ON: u32 = 1 << 24;
pub const B_UPD_CLK_ADC_VAL: u32 = 0x0600_0000;
pub const B_UPD_GEN_ON: u32 = 1 << 27;
pub const R_RSTB_ASYNC: u32 = 0x0704;
pub const B_RSTB_ASYNC_ALL: u32 = 1 << 1;
pub const B_RSTB_ASYNC_BW80: u32 = 0x0000_0300;
pub const R_MAC_PIN_SEL: u32 = 0x0734;
pub const B_CH_IDX_SEG0: u32 = 0x00ff_0000;
pub const R_PMAC_GNT: u32 = 0x0980;
pub const B_PMAC_GNT_P1: u32 = 0x001e_0000;
pub const R_MAC_SEL: u32 = 0x09a4;
pub const B_MAC_SEL_MOD: u32 = 0x0000_001c;

pub const R_FAHM: u32 = 0x0c1c;
pub const B_RXTD_CKEN: u32 = 1 << 2;
pub const R_PD_CTRL: u32 = 0x0c3c;
pub const B_PD_HIT_DIS: u32 = 1 << 9;
pub const R_IOQ_IQK_DPK: u32 = 0x0c60;
pub const B_IOQ_IQK_DPK_CLKEN: u32 = 0x0000_0003;
pub const R_GNT_BT_WGT_EN: u32 = 0x0c6c;
pub const B_GNT_BT_WGT_EN: u32 = 1 << 21;
pub const R_IQK_DPK_RST: u32 = 0x0c6c;
pub const B_IQK_DPK_RST: u32 = 1;
pub const R_TX_COLLISION_T2R_ST: u32 = 0x0c70;
pub const B_TXRX_FORCE_VAL: u32 = 0x0000_03ff;

pub const R_RXHT_MCS_LIMIT: u32 = 0x0d18;
pub const B_RXHT_MCS_LIMIT: u32 = 0x0000_0300;
pub const R_RXVHT_MCS_LIMIT: u32 = 0x0d18;
pub const B_RXVHT_MCS_LIMIT: u32 = 0x0060_0000;
pub const R_P0_EN_SOUND_WO_NDP: u32 = 0x0d7c;
pub const B_P0_EN_SOUND_WO_NDP: u32 = 1 << 1;
pub const R_RXHE: u32 = 0x0d80;
pub const B_RXHE_USER_MAX: u32 = 0x0000_3fc0;
pub const B_RXHE_MAX_NSS: u32 = 0x0001_c000;
pub const B_RXHETB_MAX_NSS: u32 = 0x0380_0000;

pub const R_S0_HW_SI_DIS: u32 = 0x1200;
pub const B_S0_HW_SI_DIS_W_R_TRIG: u32 = 0x7000_0000;
pub const R_P0_RXCK: u32 = 0x12a0;
pub const B_P0_TXCK_VAL: u32 = 0x0000_7000;
pub const B_P0_TXCK_ON: u32 = 1 << 15;
pub const B_P0_RXCK_VAL: u32 = 0x0007_0000;
pub const B_P0_RXCK_ON: u32 = 1 << 19;
pub const B_P0_TXCK_ALL: u32 = 0x000f_f000;
pub const B_P0_RXCK_ADJ: u32 = 0xff80_0000;
pub const R_P0_RFMODE: u32 = 0x12ac;
pub const R_P0_RFMODE_ORI_RX: u32 = 0x12ac;
pub const B_P0_RFMODE_ORI_RX_ALL: u32 = 0x00ff_f000;
pub const B_P0_RFMODE_ORI_TXRX_FTM_TX: u32 = 0xffff_fff0;
pub const R_P0_RFMODE_FTM_RX: u32 = 0x12b0;
pub const B_P0_RFMODE_FTM_RX: u32 = 0x0000_0fff;
pub const R_P0_NRBW: u32 = 0x12b8;
pub const B_P0_NRBW_RSTB: u32 = 1 << 28;
pub const B_P0_NRBW_DBG: u32 = 1 << 30;

pub const R_TXCKEN_FORCE: u32 = 0x2008;
pub const B_TXCKEN_FORCE_ALL: u32 = 0x01ff_ffff;
pub const R_ADC_FIFO: u32 = 0x20fc;
pub const B_ADC_FIFO_RXK: u32 = 0xffff_0000;
pub const B_ADC_FIFO_RST: u32 = 0xff00_0000;

pub const R_TXFIR0: u32 = 0x2300;
pub const R_TXFIR2: u32 = 0x2304;
pub const R_TXFIR4: u32 = 0x2308;
pub const R_TXFIR6: u32 = 0x230c;
pub const R_TXFIR8: u32 = 0x2310;
pub const R_TXFIRA: u32 = 0x2314;
pub const R_TXFIRC: u32 = 0x2318;
pub const R_TXFIRE: u32 = 0x231c;
pub const B_TXFIR_MASK: u32 = 0x00ff_ffff;
pub const R_RXCCA: u32 = 0x2344;
pub const B_RXCCA_DIS: u32 = 1 << 31;
pub const R_RXSCOBC: u32 = 0x23b0;
pub const B_RXSCOBC_TH: u32 = 0x0007_ffff;
pub const R_RXSCOCCK: u32 = 0x23b4;
pub const B_RXSCOCCK_TH: u32 = 0x0007_ffff;

pub const R_P1_EN_SOUND_WO_NDP: u32 = 0x2d7c;
pub const B_P1_EN_SOUND_WO_NDP: u32 = 1 << 1;
pub const R_S1_HW_SI_DIS: u32 = 0x3200;
pub const B_S1_HW_SI_DIS_W_R_TRIG: u32 = 0x7000_0000;
pub const R_P1_RXCK: u32 = 0x32a0;
pub const B_P1_TXCK_ALL: u32 = 0x000f_f000;
pub const R_P1_RFMODE: u32 = 0x32ac;
pub const R_P1_RFMODE_ORI_RX: u32 = 0x32ac;
pub const B_P1_RFMODE_ORI_RX_ALL: u32 = 0x00ff_f000;
pub const B_P1_RFMODE_ORI_TXRX_FTM_TX: u32 = 0xffff_fff0;
pub const R_P1_RFMODE_FTM_RX: u32 = 0x32b0;
pub const B_P1_RFMODE_FTM_RX: u32 = 0x0000_0fff;
pub const R_P1_DBGMOD: u32 = 0x32b8;
pub const B_P1_DBGMOD_ON: u32 = 1 << 30;

pub const R_SEG0CSI_V1: u32 = 0x42b0;
pub const B_SEG0CSI_IDX: u32 = 0x0000_07ff;
pub const R_SEG0CSI_EN_V1: u32 = 0x42c8;
pub const B_SEG0CSI_EN: u32 = 1 << 23;
pub const R_BT_DYN_DC_EST_EN_V1: u32 = 0x4420;
pub const B_BT_DYN_DC_EST_EN_MSK: u32 = 1 << 31;
pub const R_ASSIGN_SBD_OPT_V1: u32 = 0x4440;
pub const B_ASSIGN_SBD_OPT_EN_V1: u32 = 1 << 31;
pub const R_DCFO_WEIGHT: u32 = 0x4490;
pub const B_DAC_CLK_IDX: u32 = 1 << 31;
pub const R_DPD_BF: u32 = 0x44a0;
pub const B_DPD_BF_SCA: u32 = 0x0000_007f;
pub const B_DPD_BF_OFDM: u32 = 0x0001_f000;

pub const R_PATH0_5MDET_V1: u32 = 0x46f8;
pub const B_PATH0_5MDET_EN: u32 = 1 << 12;
pub const R_PATH0_BAND_SEL_V1: u32 = 0x4738;
pub const B_PATH0_BAND_NRBW_EN_V1: u32 = 1 << 16;
pub const B_PATH0_BAND_SEL_MSK_V1: u32 = 1 << 17;
pub const B_PATH0_BT_SHARE_V1: u32 = 1 << 19;
pub const B_PATH0_BTG_PATH_V1: u32 = 1 << 22;
pub const R_PATH1_G_LNA6_OP1DB_V1: u32 = 0x476c;
pub const B_PATH1_G_LNA6_OP1DB_V1: u32 = 0xff00_0000;
pub const R_PATH1_G_TIA0_LNA6_OP1DB_V1: u32 = 0x4778;
pub const B_PATH1_G_TIA0_LNA6_OP1DB_V1: u32 = 0x0000_00ff;
pub const R_PATH1_5MDET_V1: u32 = 0x47b8;
pub const B_PATH1_5MDET_EN: u32 = 1 << 12;

pub const R_P0_RPL1: u32 = 0x49b0;
pub const B_P0_RPL1_SHIFT: u32 = 8;
pub const B_P0_RPL1_BIAS_MASK: u32 = 0x0000_00ff;
pub const B_P0_RPL1_20_MASK: u32 = 0x0000_ff00;
pub const B_P0_RPL1_40_MASK: u32 = 0x00ff_0000;
pub const B_P0_RPL1_41_MASK: u32 = 0xff00_0000;
pub const B_P0_RPL1_MASK: u32 = 0xffff_ff00;
pub const R_P0_RPL2: u32 = 0x49b4;
pub const R_P0_RPL3: u32 = 0x49b8;
pub const R_FC0_BW_V1: u32 = 0x49c0;
pub const B_FC0_BW_INV: u32 = 0x0000_007f;
pub const B_ANT_RX_1RCCA_SEG0: u32 = 0x0003_c000;
pub const B_ANT_RX_1RCCA_SEG1: u32 = 0x003c_0000;
pub const B_ANT_RX_BT_SEG0: u32 = 0x03c0_0000;
pub const B_FC0_BW_SET: u32 = 0xc000_0000;
pub const R_CHBW_MOD_V1: u32 = 0x49c4;
pub const B_ANT_RX_SEG0: u32 = 0x0000_000f;
pub const B_CHBW_MOD_PRICH: u32 = 0x0000_0f00;
pub const B_CHBW_MOD_SBW: u32 = 0x0000_3000;
pub const B_BT_SHARE: u32 = 1 << 14;
pub const R_P1_RPL1: u32 = 0x4a00;
pub const R_P1_RPL2: u32 = 0x4a04;
pub const R_P1_RPL3: u32 = 0x4a08;
pub const R_PATH1_BAND_SEL_V1: u32 = 0x4aa4;
pub const B_PATH1_BAND_NRBW_EN_V1: u32 = 1 << 16;
pub const B_PATH1_BAND_SEL_MSK_V1: u32 = 1 << 17;
pub const B_PATH1_BT_SHARE_V1: u32 = 1 << 19;
pub const B_PATH1_BTG_PATH_V1: u32 = 1 << 22;

pub const R_P0_TXPWR_REF_BASE: u32 = 0x5800;
pub const R_P1_TXPWR_REF_BASE: u32 = 0x7800;
pub const B_DPD_REF: u32 = 0x0000_01ff;
pub const B_DPD_PWR_CW: u32 = 0x0003_fe00;
pub const B_DPD_TSSI_CW: u32 = 0x07fc_0000;
pub const R_P0_TSSI_TRK: u32 = 0x5818;
pub const B_P0_TSSI_TRK_EN: u32 = 1 << 30;
pub const R_P0_RFCTM: u32 = 0x5864;
pub const B_P0_GOT_TXRX: u32 = 0x1800_0000;
pub const B_P0_RFCTM_EN: u32 = 1 << 29;
pub const B_P0_CLKG_FORCE: u32 = 0xc000_0000;
pub const R_P0_PATH_RST: u32 = 0x58ac;
pub const B_P0_PATH_RST: u32 = 1 << 27;
pub const R_P0_ADCFF_EN: u32 = 0x58c8;
pub const B_P0_ADCFF_EN: u32 = 1 << 24;
pub const R_P0_TXPW_RSTB: u32 = 0x58dc;
pub const B_P0_TXPW_RSTB_MANON: u32 = 1 << 30;
pub const B_P0_TXPW_RSTB_TSSI: u32 = 1 << 31;

pub const R_P1_TSSI_TRK: u32 = 0x7818;
pub const B_P1_TSSI_TRK_EN: u32 = 1 << 30;
pub const R_P1_RFCTM: u32 = 0x7864;
pub const B_P1_GOT_TXRX: u32 = 0x1800_0000;
pub const R_P1_PATH_RST: u32 = 0x78ac;
pub const B_P1_PATH_RST: u32 = 1 << 27;
pub const R_P1_ADCFF_EN: u32 = 0x78c8;
pub const B_P1_ADCFF_EN: u32 = 1 << 24;
pub const R_P1_TXPW_RSTB: u32 = 0x78dc;
pub const B_P1_TXPW_RSTB_MANON: u32 = 1 << 30;
pub const B_P1_TXPW_RSTB_TSSI: u32 = 1 << 31;

// --- RFK / NCTL / IQK / DACK / ADDCK / DRCK PHY registers ---

pub const R_NCTL_CFG: u32 = 0x8000;
pub const R_NCTL_RPT: u32 = 0x8008;
pub const B_NCTL_RPT_FLG: u32 = 1 << 26;
pub const R_NCTL_N1: u32 = 0x8010;
pub const B_NCTL_N1_CIP: u32 = 0x0000_00ff;
pub const R_IQK_DIF2: u32 = 0x8024;
pub const B_IQK_DIF2_RXPI: u32 = 0x000f_ffff;
pub const R_IQK_DIF4: u32 = 0x802c;
pub const B_IQK_DIF4_TXT: u32 = 0x0000_0fff;
pub const B_IQK_DIF4_RXT: u32 = 0x0fff_0000;
pub const R_IQK_RXA: u32 = 0x8044;
pub const B_IQK_RXAGC: u32 = 0x0000_e000;
pub const R_NCTL_POLL: u32 = 0x8080;
pub const R_KIP_SYSCFG: u32 = 0x8088;
pub const R_KIP_CLK: u32 = 0x808c;
pub const R_RPT_COM: u32 = 0x80fc;
pub const B_RPT_COM_RDY: u32 = 0x0000_ffff;
pub const R_COEF_SEL: u32 = 0x8104;
pub const R_CFIR_SYS: u32 = 0x8120;
pub const R_IQK_RES: u32 = 0x8124;
pub const B_IQK_RES_RXCFIR: u32 = 0x0000_000f;
pub const B_IQK_RES_TXCFIR: u32 = 0x0000_0f00;
pub const R_TXIQC: u32 = 0x8138;
pub const R_RXIQC: u32 = 0x813c;
pub const R_CFIR_LUT: u32 = 0x8154;
pub const R_DPD_CH0A: u32 = 0x81bc;
pub const B_DPD_CFG: u32 = 0x007f_ffff;
pub const R_KIP_IQP: u32 = 0x81cc;
pub const B_KIP_IQP_IQSW: u32 = 0x0000_003f;
pub const R_IQRSN: u32 = 0x8220;
pub const B_IQRSN_K2: u32 = 1 << 16;
pub const R_IQKINF: u32 = 0x9fe0;
pub const R_RFK_ST: u32 = 0xbff8;

pub const R_DCOF0: u32 = 0xc000;
pub const B_DCOF0_V: u32 = 0x0000_001e;
pub const B_DCOF0_RST: u32 = 1 << 17;
pub const R_DCOF1: u32 = 0xc004;
pub const B_DCOF1_S: u32 = 1;
pub const B_DCOF1_RST: u32 = 1 << 17;
pub const B_DCOF1_VAL: u32 = 0xfff0_0000;
pub const R_DCOF8: u32 = 0xc020;
pub const B_DCOF8_V: u32 = 0x0000_001e;
pub const R_DCOF9: u32 = 0xc024;
pub const B_DCOF9_RST: u32 = 1 << 17;
pub const B_DCOF9_VAL: u32 = 0xfff0_0000;
pub const R_DACK_S0P0: u32 = 0xc040;
pub const B_DACK_S0P0_OK: u32 = 1 << 31;
pub const R_DACK_BIAS00: u32 = 0xc048;
pub const B_DACK_BIAS00: u32 = 0x0000_0ffc;
pub const R_DACK_S0P2: u32 = 0xc05c;
pub const B_DACK_S0P2_OK: u32 = 1 << 2;
pub const B_DACK_S0M0: u32 = 0xff00_0000;
pub const R_DACK_DADCK00: u32 = 0xc060;
pub const B_DACK_DADCK00: u32 = 0xff00_0000;
pub const R_DACK_S0P1: u32 = 0xc064;
pub const B_DACK_S0P1_OK: u32 = 1 << 31;
pub const R_DACK_BIAS01: u32 = 0xc06c;
pub const B_DACK_BIAS01: u32 = 0x0000_0ffc;
pub const R_DACK_S0P3: u32 = 0xc080;
pub const B_DACK_S0P3_OK: u32 = 1 << 2;
pub const B_DACK_S0M1: u32 = 0xff00_0000;
pub const R_DACK_DADCK01: u32 = 0xc084;
pub const B_DACK_DADCK01: u32 = 0xff00_0000;
pub const R_DRCK_FH: u32 = 0xc094;
pub const B_DRCK_LAT: u32 = 1 << 9;
pub const R_DRCK: u32 = 0xc0c4;
pub const B_DRCK_VAL: u32 = 0x0000_001f;
pub const B_DRCK_EN: u32 = 1 << 6;
pub const B_DRCK_IDLE: u32 = 1 << 9;
pub const B_DRCK_MUL: u32 = 0x003e_0000;
pub const R_DRCK_RES: u32 = 0xc0c8;
pub const B_DRCK_POL: u32 = 1 << 3;
pub const R_PATH0_SAMPL_DLY_T_V1: u32 = 0xc0d4;
pub const B_P0_CFCH_CTL: u32 = 0x0000_0780;
pub const B_P0_CFCH_EN: u32 = 0x0000_7800;
pub const B_P0_CFCH_BW0: u32 = 0x0c00_0000;
pub const B_PATH0_SAMPL_DLY_T_MSK_V1: u32 = 0x0c00_0000;
pub const R_P0_CFCH_BW1: u32 = 0xc0d8;
pub const B_P0_CFCH_BW1: u32 = 0x0000_01e0;
pub const B_WDADC_SEL: u32 = 0x0000_0030;
pub const B_ADCMOD_LP: u32 = 0xffff_0000;
pub const B_DCIM_FR: u32 = 0x0000_6000;
pub const B_DCIM_RC: u32 = 0x00ff_0000;
pub const R_ADDCK0: u32 = 0xc0f4;
pub const B_ADDCK0_MAN: u32 = 0x0000_0030;
pub const B_ADDCK0: u32 = 0x0000_0300;
pub const B_ADDCK0_TRG: u32 = 1 << 11;
pub const R_ADDCK0_RL: u32 = 0xc0f8;
pub const B_ADDCK0_RL0: u32 = 0x0003_ff00;
pub const B_ADDCK0_RL1: u32 = 0x0ffc_0000;
pub const B_ADDCK0_RLS: u32 = 0x3000_0000;
pub const R_ADDCKR0: u32 = 0xc0fc;
pub const B_ADDCKR0_A1: u32 = 0x0000_03ff;
pub const B_ADDCKR0_A0: u32 = 0x000f_fc00;

pub const R_DACK10: u32 = 0xc100;
pub const B_DACK10: u32 = 0x0000_001e;
pub const B_DACK10_RST: u32 = 1 << 17;
pub const R_DACK1_K: u32 = 0xc104;
pub const B_DACK1_EN: u32 = 1;
pub const B_DACK1_RST: u32 = 1 << 17;
pub const B_DACK1_VAL: u32 = 0xfff0_0000;
pub const R_DACK11: u32 = 0xc120;
pub const B_DACK11: u32 = 0x0000_001e;
pub const R_DACK2_K: u32 = 0xc124;
pub const B_DACK2_RST: u32 = 1 << 17;
pub const B_DACK2_VAL: u32 = 0xfff0_0000;
pub const R_DACK_S1P0: u32 = 0xc140;
pub const B_DACK_S1P0_OK: u32 = 1 << 31;
pub const R_DACK_BIAS10: u32 = 0xc148;
pub const B_DACK_BIAS10: u32 = 0x0000_0ffc;
pub const R_DACK10S: u32 = 0xc15c;
pub const R_DACK_S1P2: u32 = 0xc15c;
pub const B_DACK_S1P2_OK: u32 = 1 << 2;
pub const B_DACK10S: u32 = 0xff00_0000;
pub const R_DACK_DADCK10: u32 = 0xc160;
pub const B_DACK_DADCK10: u32 = 0xff00_0000;
pub const R_DACK_S1P1: u32 = 0xc164;
pub const B_DACK_S1P1_OK: u32 = 1 << 31;
pub const R_DACK_BIAS11: u32 = 0xc16c;
pub const B_DACK_BIAS11: u32 = 0x0000_0ffc;
pub const R_DACK11S: u32 = 0xc180;
pub const R_DACK_S1P3: u32 = 0xc180;
pub const B_DACK_S1P3_OK: u32 = 1 << 2;
pub const B_DACK11S: u32 = 0xff00_0000;
pub const R_DACK_DADCK11: u32 = 0xc184;
pub const B_DACK_DADCK11: u32 = 0xff00_0000;
pub const R_PATH1_SAMPL_DLY_T_V1: u32 = 0xc1d4;
pub const B_PATH1_SAMPL_DLY_T_MSK_V1: u32 = 0x0c00_0000;
pub const R_PATH1_BW_SEL_V1: u32 = 0xc1d8;
pub const B_PATH1_BW_SEL_MSK_V1: u32 = 0x0000_01e0;
pub const R_ADDCK1: u32 = 0xc1f4;
pub const B_ADDCK1_MAN: u32 = 0x0000_0030;
pub const B_ADDCK1: u32 = 0x0000_0300;
pub const B_ADDCK1_TRG: u32 = 1 << 11;
pub const R_ADDCK1_RL: u32 = 0xc1f8;
pub const B_ADDCK1_RL0: u32 = 0x0003_ff00;
pub const B_ADDCK1_RL1: u32 = 0x0ffc_0000;
pub const B_ADDCK1_RLS: u32 = 0x3000_0000;
pub const R_ADDCKR1: u32 = 0xc1fc;
pub const B_ADDCKR1_A1: u32 = 0x0000_03ff;
pub const B_ADDCKR1_A0: u32 = 0x000f_fc00;

pub const R_DACKN0_CTL: u32 = 0xc210;
pub const R_DACKN1_CTL: u32 = 0xc224;
pub const R_DACKN2_CTL: u32 = 0xc238;
pub const R_DACKN3_CTL: u32 = 0xc24c;
pub const B_DACKN0_EN: u32 = 1;
pub const B_DACKN1_ON: u32 = 1;
pub const B_DACKN2_ON: u32 = 1;
pub const B_DACKN3_ON: u32 = 1;

// --- RF register addresses & masks (20-bit RF registers) ---

pub const RFREG_MASK: u32 = 0x000f_ffff;
pub const RTW89_RF_ADDR_ADSEL_MASK: u32 = 1 << 16;
pub const INV_RF_DATA: u32 = u32::MAX;

pub const RR_MOD: u32 = 0x00;
pub const RR_MOD_V_RX: u32 = 0x3;
pub const RR_MOD_RGM: u32 = 0x03ff0;
pub const RR_MOD_MASK: u32 = 0xf0000;
pub const RR_MOD_IQK: u32 = 0xffff0;
pub const RR_MODOPT: u32 = 0x01;
pub const RR_WLSEL: u32 = 0x02;
pub const RR_RSV1: u32 = 0x05;
pub const RR_RSV1_RST: u32 = 1;
pub const RR_DTXLOK: u32 = 0x08;
pub const RR_RSV2: u32 = 0x09;
pub const RR_LOKVB: u32 = 0x0a;
pub const RR_TXIG: u32 = 0x11;
pub const RR_TXIG_GR0: u32 = 0x00003;
pub const RR_TXIG_GR1: u32 = 0x00070;
pub const RR_TXIG_TG: u32 = 0x1f000;
pub const RR_CFGCH: u32 = 0x18;
pub const RR_CFGCH_V1: u32 = 0x10018;
pub const RR_CFGCH_CH: u32 = 0x000ff;
pub const RR_CFGCH_BAND0: u32 = 0x00300;
pub const RR_CFGCH_BW: u32 = 0x00c00;
pub const RR_CFGCH_BW2: u32 = 0x01000;
pub const RR_CFGCH_BCN: u32 = 0x02000;
pub const RR_CFGCH_TRX_AH: u32 = 0x04000;
pub const RR_CFGCH_POW_LCK: u32 = 0x08000;
pub const RR_CFGCH_BAND1: u32 = 0x30000;
pub const CFGCH_BW_20M: u32 = 0x3;
pub const CFGCH_BAND0_5G: u32 = 0x1;
pub const CFGCH_BAND1_5G: u32 = 0x1;
pub const RR_RCKC: u32 = 0x1b;
pub const RR_RCKC_CA: u32 = 0x07c00;
pub const RR_RCKS: u32 = 0x1c;
pub const RR_RXKPLL: u32 = 0x1e;
pub const RR_RSV4: u32 = 0x1f;
pub const RR_RXK: u32 = 0x20;
pub const RR_RXK_SEL5G: u32 = 1 << 7;
pub const RR_RXK_SEL2G: u32 = 1 << 8;
pub const RR_LUTWA: u32 = 0x33;
pub const RR_LUTWA_M2: u32 = 0x0001f;
pub const RR_LUTWA_M1: u32 = 0x000ff;
pub const RR_LUTWD0: u32 = 0x3f;
pub const RR_LUTWD0_LB: u32 = 0x0003f;
pub const RR_TXG1: u32 = 0x51;
pub const RR_TXG1_ATT1: u32 = 1 << 11;
pub const RR_TXG1_ATT2: u32 = 1 << 19;
pub const RR_TXG2: u32 = 0x52;
pub const RR_TXG2_ATT0: u32 = 1 << 11;
pub const RR_TXGA: u32 = 0x55;
pub const RR_TXGA_LOK_EXT: u32 = 0x0001f;
pub const RR_BIASA: u32 = 0x60;
pub const RR_BIASA_A: u32 = 0x00007;
pub const RR_RXBB: u32 = 0x83;
pub const RR_RXBB_C1G: u32 = 0x00300;
pub const RR_RXBB_C2G: u32 = 0x1fc00;
pub const RR_RXA2: u32 = 0x8c;
pub const RR_RXA2_HATT: u32 = 0x0007f;
pub const RR_RXA2_CC2: u32 = 0x00180;
pub const RR_DCK: u32 = 0x92;
pub const RR_DCK_LV: u32 = 1;
pub const RR_DCK_FINE: u32 = 1 << 1;
pub const RR_DCK1: u32 = 0x93;
pub const RR_DCK1_CLR: u32 = 0x0000f;
pub const RR_POW: u32 = 0xa0;
pub const RR_POW_SYN: u32 = 0x0000c;
pub const RR_SX: u32 = 0xaf;
pub const RR_LDO: u32 = 0xb1;
pub const RR_LDO_SEL: u32 = 0x001c0;
pub const RR_VCO: u32 = 0xb2;
pub const RR_LPF: u32 = 0xb7;
pub const RR_LPF_BUSY: u32 = 1 << 8;
pub const RR_SYNFB: u32 = 0xc5;
pub const RR_SYNFB_LK: u32 = 1 << 15;
pub const RR_LCKST: u32 = 0xcf;
pub const RR_LCKST_BIN: u32 = 1;
pub const RR_LCK_TRG: u32 = 0xd3;
pub const RR_LCK_TRGSEL: u32 = 1 << 8;
pub const RR_MMD: u32 = 0xd5;
pub const RR_MMD_RST_SYN: u32 = 1 << 6;
pub const RR_MMD_RST_EN: u32 = 1 << 8;
pub const RR_SYNLUT: u32 = 0xdd;
pub const RR_SYNLUT_MOD: u32 = 1 << 4;
pub const RR_LUTWE2: u32 = 0xee;
pub const RR_LUTWE2_RTXBW: u32 = 1 << 2;
pub const RR_LUTWE: u32 = 0xef;
pub const RR_LUTWE_LOK: u32 = 1 << 2;
pub const RR_BBDC: u32 = 0x10005;
pub const RR_BBDC_SEL: u32 = 1;

// --- TXWD / TXWP / TXADDR / RPP / RXBD / RXDESC / H2C constants ---

pub const RTW89_TXWD_BODY0_HW_SSN_MODE: u32 = 0x0000_0003;
pub const RTW89_TXWD_BODY0_HW_SSN_SEL: u32 = 0x0000_000c;
pub const RTW89_TXWD_BODY0_WD_PAGE: u32 = 1 << 7;
pub const RTW89_TXWD_BODY0_CHANNEL_DMA: u32 = 0x000f_0000;
pub const RTW89_TXWD_BODY0_WD_INFO_EN: u32 = 1 << 22;
pub const RTW89_TXWD_BODY0_WP_OFFSET: u32 = 0xff00_0000;
pub const RTW89_TXWD_BODY1_ADDR_INFO_NUM: u32 = 0xfc00_0000;
pub const RTW89_TXWD_BODY2_QSEL: u32 = 0x007e_0000;
pub const RTW89_TXWD_BODY2_TID_INDICATE: u32 = 1 << 23;
pub const RTW89_TXWD_BODY2_MACID: u32 = 0x7f00_0000;
pub const RTW89_TXWD_BODY3_SW_SEQ: u32 = 0x0000_0fff;
pub const RTW89_TXWD_BODY3_AGG_EN: u32 = 1 << 12;
pub const RTW89_TXWD_BODY3_BK: u32 = 1 << 13;

pub const RTW89_TXWD_INFO0_MULTIPORT_ID: u32 = 0x0000_0070;
pub const RTW89_TXWD_INFO0_DISDATAFB: u32 = 1 << 10;
pub const RTW89_TXWD_INFO0_DATA_RATE: u32 = 0x01ff_0000;
pub const RTW89_TXWD_INFO0_DATA_BW: u32 = 0x3000_0000;
pub const RTW89_TXWD_INFO0_USE_RATE: u32 = 1 << 30;
pub const RTW89_TXWD_INFO1_DATA_RTY_LOWEST_RATE: u32 = 0x01ff_0000;
pub const RTW89_TXWD_INFO4_RTS_EN: u32 = 1 << 27;
pub const RTW89_TXWD_INFO4_HW_RTS_EN: u32 = 1 << 31;

pub const RTW89_PCI_TXWD_PAGE_SIZE: usize = 128;
pub const RTW89_PCI_TXWP_VALID: u16 = 1 << 15;
pub const RTW89_PCI_ADDR_MSDU_LS: u16 = 1 << 15;
pub const RTW89_PCI_ADDR_NUM_ONE: u16 = 1;

pub const RTW89_PCI_RPP_MACID: u32 = 0x0000_00ff;
pub const RTW89_PCI_RPP_QSEL: u32 = 0x0000_1f00;
pub const RTW89_PCI_RPP_TX_STATUS: u32 = 0x0000_e000;
pub const RTW89_PCI_RPP_SEQ: u32 = 0x7fff_0000;
pub const RTW89_PCI_RPP_POLLUTED: u32 = 1 << 31;

pub const RTW89_PCI_RXBD_WRITE_SIZE: u32 = 0x0000_3fff;
pub const RTW89_PCI_RXBD_LS: u32 = 1 << 14;
pub const RTW89_PCI_RXBD_FS: u32 = 1 << 15;
pub const RTW89_PCI_RXBD_TAG: u32 = 0x1fff_0000;

pub const AX_RXD_RPKT_LEN_MASK: u32 = 0x0000_3fff;
pub const AX_RXD_SHIFT_MASK: u32 = 0x0000_c000;
pub const AX_RXD_BB_SEL: u32 = 1 << 22;
pub const AX_RXD_MAC_INFO_VLD: u32 = 1 << 23;
pub const AX_RXD_RPKT_TYPE_MASK: u32 = 0x0f00_0000;
pub const AX_RXD_DRV_INFO_SIZE_MASK: u32 = 0x7000_0000;
pub const AX_RXD_LONG_RXD: u32 = 1 << 31;
pub const AX_RXD_PPDU_TYPE_MASK: u32 = 0x0000_000f;
pub const AX_RXD_PPDU_CNT_MASK: u32 = 0x0000_0070;
pub const AX_RXD_RX_DATARATE_MASK: u32 = 0x01ff_0000;
pub const AX_RXD_BW_MASK: u32 = 0xc000_0000;
pub const AX_RXD_A1_MATCH: u32 = 1;
pub const AX_RXD_SW_DEC: u32 = 1 << 1;
pub const AX_RXD_HW_DEC: u32 = 1 << 2;
pub const AX_RXD_CRC32_ERR: u32 = 1 << 9;
pub const AX_RXD_ICV_ERR: u32 = 1 << 10;
pub const AX_RXD_TYPE_MASK: u32 = 0x0000_0003;
pub const AX_RXD_ADDR_CAM_MASK: u32 = 0x0000_ff00;
pub const AX_RXD_MAC_ID_MASK: u32 = 0x00ff_0000;
pub const AX_RXD_ADDR_CAM_VLD: u32 = 1 << 28;

pub const RTW89_CORE_RX_TYPE_WIFI: u8 = 0;
pub const RTW89_CORE_RX_TYPE_PPDU_STAT: u8 = 1;
pub const RTW89_CORE_RX_TYPE_C2H: u8 = 10;

pub const RTW89_TX_QSEL_BE_0: u8 = 0x00;
pub const RTW89_TX_QSEL_B0_MGMT: u8 = 0x12;
pub const RTW89_HW_RATE_CCK1: u16 = 0x00;
pub const RTW89_HW_RATE_OFDM6: u16 = 0x04;
pub const RTW89_MGMT_HW_SEQ_MODE: u32 = 1;
pub const RTW89_MGMT_HW_SSN_SEL: u32 = 1;

pub const H2C_HDR_CAT: u32 = 0x0000_0003;
pub const H2C_HDR_CLASS: u32 = 0x0000_00fc;
pub const H2C_HDR_FUNC: u32 = 0x0000_ff00;
pub const H2C_HDR_DEL_TYPE: u32 = 0x000f_0000;
pub const H2C_HDR_H2C_SEQ: u32 = 0xff00_0000;
pub const H2C_HDR_TOTAL_LEN: u32 = 0x0000_3fff;
pub const H2C_HDR_REC_ACK: u32 = 1 << 14;
pub const H2C_HDR_DONE_ACK: u32 = 1 << 15;

pub const H2C_CAT_OUTSRC: u32 = 0x2;
pub const H2C_CL_MAC_FR_EXCHG: u32 = 0x5;
pub const H2C_CL_MAC_ADDR_CAM_UPDATE: u32 = 0x6;
pub const H2C_CL_MAC_MEDIA_RPT: u32 = 0x8;
pub const H2C_CL_MAC_FW_OFLD: u32 = 0x9;
pub const H2C_CL_BA_CAM: u32 = 0xc;
pub const H2C_CL_OUTSRC_RF_REG_A: u32 = 0x8;
pub const H2C_CL_OUTSRC_RF_REG_B: u32 = 0x9;

pub const H2C_FUNC_MAC_CCTLINFO_UD: u32 = 0x2;
pub const H2C_FUNC_MAC_ADDR_CAM_UPD: u32 = 0x0;
pub const H2C_FUNC_MAC_JOININFO: u32 = 0x0;
pub const H2C_FUNC_MAC_FWROLE_MAINTAIN: u32 = 0x4;
pub const H2C_FUNC_MAC_MACID_PAUSE: u32 = 0x8;
pub const H2C_FUNC_USR_EDCA: u32 = 0x0f;
pub const H2C_FUNC_MAC_BA_CAM: u32 = 0x0;

pub const H2C_ROLE_MAINTAIN_LEN: usize = 4;
pub const H2C_JOININFO_LEN: usize = 4;
pub const H2C_BA_CAM_LEN: usize = 8;
pub const H2C_EDCA_LEN: usize = 12;
pub const H2C_CAM_LEN: usize = 60;
pub const H2C_CMC_TBL_LEN: usize = 68;
pub const H2C_MACID_PAUSE_LEN: usize = 32;
pub const RTW89_H2C_RF_PAGE_SIZE: usize = 500;
pub const RTW89_H2C_RF_PAGE_NUM: usize = 3;
