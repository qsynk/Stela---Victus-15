// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2024 Realtek Corporation
//! RTL8852BE-VT (`rtw8852bt`) MAC power-on and power-off sequences, adapted
//! verbatim from Linux `v6.14` `rtw89/rtw8852bt.c` and `rtw89/mac.c`.
use super::{
    io::{Error, Rtw89Io},
    registers::*,
};

/// Power-calibration flags known from eFuse/phycap (`rtwdev->efuse`).
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct PowerCalibration {
    pub efuse_valid: bool,
    pub power_k_valid: bool,
}

/// `rtw8852bt_pwr_on_func`: bring the RTL8852BE-VT MAC, DMAC, CMAC, and A-die
/// power rails online.
///
/// # Safety
/// The caller owns the exclusive RTL8852BE-VT requester with all prior DMA and
/// interrupts quiet.
pub unsafe fn pwr_on_func<I: Rtw89Io>(io: &mut I, cal: PowerCalibration) -> Result<(), Error> {
    io.write32_set(R_AX_LDO_AON_CTRL0, B_AX_PD_REGU_L)?;
    io.write32_clr(
        R_AX_SYS_PW_CTRL,
        B_AX_AFSM_WLSUS_EN | B_AX_AFSM_PCIE_SUS_EN,
    )?;
    io.write32_set(R_AX_SYS_PW_CTRL, B_AX_DIS_WLBT_PDNSUSEN_SOPC)?;
    io.write32_set(R_AX_WLLPS_CTRL, B_AX_DIS_WLBT_LPSEN_LOPC)?;
    io.write32_clr(R_AX_SYS_PW_CTRL, B_AX_APDM_HPDN)?;
    io.write32_clr(R_AX_SYS_PW_CTRL, B_AX_APFM_SWLPS)?;
    io.write32_mask(R_AX_SPS_DIG_ON_CTRL0, B_AX_OCP_L1_MASK, 7)?;

    io.poll32(R_AX_SYS_PW_CTRL, B_AX_RDY_SYSPWR, 1_000, 20_000, |v| {
        v & B_AX_RDY_SYSPWR != 0
    })?;

    io.write32_set(R_AX_SYS_PW_CTRL, B_AX_EN_WLON)?;
    io.write32_set(R_AX_SYS_PW_CTRL, B_AX_APFN_ONMAC)?;

    io.poll32(R_AX_SYS_PW_CTRL, B_AX_APFN_ONMAC, 1_000, 20_000, |v| {
        v & B_AX_APFN_ONMAC == 0
    })?;

    let platform_en = B_AX_PLATFORM_EN as u8;
    io.write8_set(R_AX_PLATFORM_ENABLE, platform_en)?;
    io.write8_clr(R_AX_PLATFORM_ENABLE, platform_en)?;
    io.write8_set(R_AX_PLATFORM_ENABLE, platform_en)?;
    io.write8_clr(R_AX_PLATFORM_ENABLE, platform_en)?;
    io.write8_set(R_AX_PLATFORM_ENABLE, platform_en)?;
    io.write32_clr(R_AX_SYS_SDIO_CTRL, B_AX_PCIE_CALIB_EN_V1)?;
    io.write32_set(R_AX_SYS_ADIE_PAD_PWR_CTRL, B_AX_SYM_PADPDN_WL_PTA_1P3)?;

    io.xtal_si_write(XTAL_SI_ANAPAR_WL, XTAL_SI_GND_SHDN_WL, XTAL_SI_GND_SHDN_WL)?;

    io.write32_set(R_AX_SYS_ADIE_PAD_PWR_CTRL, B_AX_SYM_PADPDN_WL_RFC_1P3)?;

    for (reg, val, mask) in [
        (XTAL_SI_ANAPAR_WL, XTAL_SI_SHDN_WL, XTAL_SI_SHDN_WL),
        (XTAL_SI_ANAPAR_WL, XTAL_SI_OFF_WEI, XTAL_SI_OFF_WEI),
        (XTAL_SI_ANAPAR_WL, XTAL_SI_OFF_EI, XTAL_SI_OFF_EI),
        (XTAL_SI_ANAPAR_WL, 0, XTAL_SI_RFC2RF),
        (XTAL_SI_ANAPAR_WL, XTAL_SI_PON_WEI, XTAL_SI_PON_WEI),
        (XTAL_SI_ANAPAR_WL, XTAL_SI_PON_EI, XTAL_SI_PON_EI),
        (XTAL_SI_ANAPAR_WL, 0, XTAL_SI_SRAM2RFC),
        (XTAL_SI_SRAM_CTRL, 0, XTAL_SI_SRAM_DIS),
        (XTAL_SI_XTAL_XMD_2, 0, XTAL_SI_LDO_LPS),
        (XTAL_SI_XTAL_XMD_4, 0, XTAL_SI_LPS_CAP),
    ] {
        io.xtal_si_write(reg, val, mask)?;
    }

    io.write32_set(R_AX_PMC_DBG_CTRL2, B_AX_SYSON_DIS_PMCR_AX_WRMSK)?;
    io.write32_set(R_AX_SYS_ISO_CTRL, B_AX_ISO_EB2CORE)?;
    io.write32_clr(R_AX_SYS_ISO_CTRL, B_AX_PWC_EV2EF_B15)?;
    io.delay_us(1_000);
    io.write32_clr(R_AX_SYS_ISO_CTRL, B_AX_PWC_EV2EF_B14)?;
    io.write32_clr(R_AX_PMC_DBG_CTRL2, B_AX_SYSON_DIS_PMCR_AX_WRMSK)?;

    if cal.efuse_valid && !cal.power_k_valid {
        io.write32_mask(R_AX_SPS_DIG_ON_CTRL0, B_AX_VOL_L1_MASK, 0x9)?;
        io.write32_mask(R_AX_SPS_DIG_ON_CTRL0, B_AX_VREFPFM_L_MASK, 0xa)?;
    }

    io.write32_set(
        R_AX_DMAC_FUNC_EN,
        B_AX_MAC_FUNC_EN
            | B_AX_DMAC_FUNC_EN
            | B_AX_MPDU_PROC_EN
            | B_AX_WD_RLS_EN
            | B_AX_DLE_WDE_EN
            | B_AX_TXPKT_CTRL_EN
            | B_AX_STA_SCH_EN
            | B_AX_DLE_PLE_EN
            | B_AX_PKT_BUF_EN
            | B_AX_DMAC_TBL_EN
            | B_AX_PKT_IN_EN
            | B_AX_DLE_CPUIO_EN
            | B_AX_DISPATCHER_EN
            | B_AX_BBRPT_EN
            | B_AX_MAC_SEC_EN
            | B_AX_DMACREG_GCKEN,
    )?;
    io.write32_set(
        R_AX_CMAC_FUNC_EN,
        B_AX_CMAC_EN
            | B_AX_CMAC_TXEN
            | B_AX_CMAC_RXEN
            | B_AX_FORCE_CMACREG_GCKEN
            | B_AX_PHYINTF_EN
            | B_AX_CMAC_DMA_EN
            | B_AX_PTCLTOP_EN
            | B_AX_SCHEDULER_EN
            | B_AX_TMAC_EN
            | B_AX_RMAC_EN,
    )?;
    io.write32_mask(R_AX_EECS_EESK_FUNC_SEL, B_AX_PINMUX_EESK_FUNC_SEL_MASK, 0x1)?;
    Ok(())
}

/// `rtw8852bt_pwr_off_func`: power down the RTL8852BE-VT MAC and A-die rails.
///
/// # Safety
/// The caller owns the exclusive RTL8852BE-VT requester and has stopped DMA
/// and interrupts.
pub unsafe fn pwr_off_func<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    for (reg, val, mask) in [
        (XTAL_SI_ANAPAR_WL, XTAL_SI_RFC2RF, XTAL_SI_RFC2RF),
        (XTAL_SI_ANAPAR_WL, 0, XTAL_SI_OFF_EI),
        (XTAL_SI_ANAPAR_WL, 0, XTAL_SI_OFF_WEI),
        (XTAL_SI_WL_RFC_S0, 0, XTAL_SI_RF00),
        (XTAL_SI_WL_RFC_S1, 0, XTAL_SI_RF10),
        (XTAL_SI_ANAPAR_WL, XTAL_SI_SRAM2RFC, XTAL_SI_SRAM2RFC),
        (XTAL_SI_ANAPAR_WL, 0, XTAL_SI_PON_EI),
        (XTAL_SI_ANAPAR_WL, 0, XTAL_SI_PON_WEI),
    ] {
        io.xtal_si_write(reg, val, mask)?;
    }

    io.write32_set(R_AX_SYS_PW_CTRL, B_AX_EN_WLON)?;
    io.write32_clr(R_AX_WLRF_CTRL, B_AX_AFC_AFEDIG)?;
    io.write8_clr(R_AX_SYS_FUNC_EN, B_AX_FEN_BB_GLB_RSTN | B_AX_FEN_BBRSTB)?;
    io.write32_clr(R_AX_SYS_ADIE_PAD_PWR_CTRL, B_AX_SYM_PADPDN_WL_RFC_1P3)?;

    io.xtal_si_write(XTAL_SI_ANAPAR_WL, 0, XTAL_SI_SHDN_WL)?;

    io.write32_clr(R_AX_SYS_ADIE_PAD_PWR_CTRL, B_AX_SYM_PADPDN_WL_PTA_1P3)?;

    io.xtal_si_write(XTAL_SI_ANAPAR_WL, 0, XTAL_SI_GND_SHDN_WL)?;

    io.write32_set(R_AX_SYS_PW_CTRL, B_AX_APFM_OFFMAC)?;
    io.poll32(R_AX_SYS_PW_CTRL, B_AX_APFM_OFFMAC, 1_000, 20_000, |v| {
        v & B_AX_APFM_OFFMAC == 0
    })?;

    io.write32(R_AX_WLLPS_CTRL, SW_LPS_OPTION)?;
    io.write32_set(R_AX_SYS_SWR_CTRL1, B_AX_SYM_CTRL_SPS_PWMFREQ)?;
    io.write32_mask(R_AX_SPS_DIG_ON_CTRL0, B_AX_REG_ZCDC_H_MASK, 0x3)?;
    io.write32_set(R_AX_SYS_PW_CTRL, B_AX_APFM_SWLPS)?;
    Ok(())
}

/// `rtw89_mac_power_switch` (with `rtw89_mac_partial_init`'s recovery path
/// when the MAC was left in `PWR_ACT` by firmware or a prior OS).
///
/// # Safety
/// Same exclusive quiet-requester contract as [`pwr_on_func`].
pub unsafe fn power_on<I: Rtw89Io>(io: &mut I, cal: PowerCalibration) -> Result<(), Error> {
    let state = io.read32_mask(R_AX_IC_PWR_STATE, B_AX_WLMAC_PWR_STE_MASK)?;
    if state == PWR_STATE_ACT {
        // SAFETY: caller owns the quiet requester.
        unsafe { power_off(io)? };
    }
    // SAFETY: caller owns the quiet requester.
    unsafe { pwr_on_func(io, cal)? };
    io.write8(R_AX_SCOREBOARD + 3, MAC_AX_NOTIFY_TP_MAJOR)
}

/// `rtw89_mac_power_switch(false)` + scoreboard notification.
///
/// # Safety
/// Same exclusive quiet-requester contract as [`pwr_off_func`].
pub unsafe fn power_off<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    // SAFETY: caller owns the quiet requester.
    unsafe { pwr_off_func(io)? };
    io.write8(R_AX_SCOREBOARD + 3, MAC_AX_NOTIFY_PWR_MAJOR)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wifi::realtek::rtw89::io::{replace_bits32, tests::MockIo};

    #[test]
    fn power_on_recovers_from_already_active_mac_and_applies_calibration_trim() {
        let mut io = MockIo::new();
        io.regs.insert(
            R_AX_IC_PWR_STATE,
            replace_bits32(0, B_AX_WLMAC_PWR_STE_MASK, PWR_STATE_ACT),
        );
        // SAFETY: deterministic in-memory mock IO.
        unsafe {
            power_on(
                &mut io,
                PowerCalibration {
                    efuse_valid: true,
                    power_k_valid: false,
                },
            )
        }
        .unwrap();

        assert_eq!(io.read8(R_AX_SCOREBOARD + 3), Ok(MAC_AX_NOTIFY_TP_MAJOR));
        assert_eq!(
            io.read32_mask(R_AX_SPS_DIG_ON_CTRL0, B_AX_VOL_L1_MASK),
            Ok(0x9)
        );
        assert_eq!(
            io.read32_mask(R_AX_SPS_DIG_ON_CTRL0, B_AX_VREFPFM_L_MASK),
            Ok(0xa)
        );
        assert_ne!(
            io.read32(R_AX_DMAC_FUNC_EN).unwrap() & (B_AX_MAC_FUNC_EN | B_AX_DMAC_FUNC_EN),
            0
        );
        assert_ne!(io.read32(R_AX_CMAC_FUNC_EN).unwrap() & B_AX_CMAC_EN, 0);
        assert_eq!(
            io.read32_mask(R_AX_EECS_EESK_FUNC_SEL, B_AX_PINMUX_EESK_FUNC_SEL_MASK),
            Ok(0x1)
        );

        // SAFETY: deterministic in-memory mock IO.
        unsafe { power_off(&mut io) }.unwrap();
        assert_eq!(io.read8(R_AX_SCOREBOARD + 3), Ok(MAC_AX_NOTIFY_PWR_MAJOR));
        assert_eq!(io.read32(R_AX_WLLPS_CTRL), Ok(SW_LPS_OPTION));
    }
}
