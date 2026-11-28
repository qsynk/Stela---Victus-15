// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2024 Realtek Corporation
//! Essential RF calibrations (DPK backoff init, RCK, DACK/DRCK/ADDCK, RX DCK,
//! and 20 MHz 2.4/5 GHz LOK/TX/RX IQK) for Realtek RTL8852BE-VT
//! (`PCI 10EC:B520`), adapted from Linux `v6.14` `rtw89/rtw8852bt_rfk.c`.
use super::{
    io::{Error as IoError, Rtw89Io},
    mac::{self, Error as MacError},
    phy::{
        self, AdcBandwidth, Band, Channel20, Error as PhyError, RF_PATH_NUM, read_rf_v1,
        write_rf_v1,
    },
    registers::*,
};

const BACKUP_BB_REGS: [u32; 4] = [0x2344, 0x5800, 0x7800, 0x0704];
const BACKUP_RF_REGS: [u32; 8] = [0xde, 0xdf, 0x8b, 0x90, 0x97, 0x85, 0x5, 0x10005];

const ADC_480M: u32 = 1;
const ADC_960M: u32 = 2;
const ADC_1920M: u32 = 3;

const DAC_160M: u32 = 3;
const DAC_960M: u32 = 7;

const ID_NBTXK: u8 = 0x4;
const ID_RXAGC: u8 = 0x5;
const ID_NBRXK: u8 = 0x6;
const ID_TXK: u8 = 0x8;
const ID_RXK: u8 = 0xb;

/// Why an RF calibration routine failed on bus or MAC access.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Error {
    Io(IoError),
    Mac(MacError),
    Phy(PhyError),
}

impl From<IoError> for Error {
    fn from(error: IoError) -> Self {
        Self::Io(error)
    }
}

impl From<MacError> for Error {
    fn from(error: MacError) -> Self {
        Self::Mac(error)
    }
}

impl From<PhyError> for Error {
    fn from(error: PhyError) -> Self {
        Self::Phy(error)
    }
}

/// Hardware completion summary returned by [`dack`].
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct DackStatus {
    pub drck_timeout: bool,
    pub addck_timeout: [bool; RF_PATH_NUM],
    pub msbk_timeout: [bool; RF_PATH_NUM],
}

/// Hardware completion summary returned by [`iqk_20mhz`].
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct IqkStatus {
    pub tx_fail: [bool; RF_PATH_NUM],
    pub rx_fail: [bool; RF_PATH_NUM],
}

/// Combined summary returned by [`rfk_init`].
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct RfkInitStatus {
    pub rck_timeout: [bool; RF_PATH_NUM],
    pub dack: DackStatus,
}

#[derive(Default)]
struct DackData {
    addck: [[u32; 2]; RF_PATH_NUM],
    msbk: [[[u32; 16]; 2]; RF_PATH_NUM],
    biask: [[u32; 2]; RF_PATH_NUM],
    dadck: [[u32; 2]; RF_PATH_NUM],
}

fn txck_force<I: Rtw89Io>(io: &mut I, path: u8, force: bool, ck: u32) -> Result<(), Error> {
    let reg = R_P0_RXCK | (u32::from(path) << 13);
    io.phy_write32_mask(reg, B_P0_TXCK_ON, 0x0)?;
    if !force {
        return Ok(());
    }
    io.phy_write32_mask(reg, B_P0_TXCK_VAL, ck)?;
    io.phy_write32_mask(reg, B_P0_TXCK_ON, 0x1)?;
    Ok(())
}

fn rxck_force<I: Rtw89Io>(
    io: &mut I,
    path: u8,
    force: bool,
    ck: u32,
    rfe_type: u8,
) -> Result<(), Error> {
    let reg = R_P0_RXCK | (u32::from(path) << 13);
    io.phy_write32_mask(reg, B_P0_RXCK_ON, 0x0)?;
    if !force {
        return Ok(());
    }
    io.phy_write32_mask(reg, B_P0_RXCK_VAL, ck)?;
    io.phy_write32_mask(reg, B_P0_RXCK_ON, 0x1)?;
    let bw = match ck {
        ADC_480M => AdcBandwidth::Bw20Or40,
        ADC_960M => AdcBandwidth::Bw80,
        _ => AdcBandwidth::Bw160,
    };
    phy::adc_cfg(io, bw, path, rfe_type)?;
    Ok(())
}

fn wait_rx_mode<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    for path in 0..RF_PATH_NUM as u8 {
        for attempt in 0..=2_500 {
            if read_rf_v1(io, path, RR_MOD, RR_MOD_MASK)? != 2 {
                break;
            }
            if attempt < 2_500 {
                io.delay_us(2);
            }
        }
    }
    Ok(())
}

// --- DPK init (`rtw8852bt_dpk_init` -> `_set_dpd_backoff`) ---

/// `rtw8852bt_dpk_init`: check BB OFDM backoff + TX scale and move DPD backoff
/// to `0 dB` (`0x7f7f7f`) when their sum reaches 44.
pub fn dpk_init<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    let ofdm_bkof = io.phy_read32_mask(R_DPD_BF, B_DPD_BF_OFDM)?;
    let tx_scale = io.phy_read32_mask(R_DPD_BF, B_DPD_BF_SCA)?;
    if ofdm_bkof + tx_scale >= 44 {
        for path in 0..RF_PATH_NUM as u32 {
            io.phy_write32_mask(R_DPD_CH0A + (path << 8), B_DPD_CFG, 0x7f_7f7f)?;
        }
    }
    Ok(())
}

// --- RCK (`rtw8852bt_rck`) ---

fn rck_path<I: Rtw89Io>(io: &mut I, path: u8) -> Result<bool, Error> {
    let rf_reg5 = read_rf_v1(io, path, RR_RSV1, RFREG_MASK)?;
    write_rf_v1(io, path, RR_RSV1, RR_RSV1_RST, 0x0)?;
    write_rf_v1(io, path, RR_MOD, RR_MOD_MASK, RR_MOD_V_RX)?;
    write_rf_v1(io, path, RR_RCKC, RFREG_MASK, 0x0_0240)?;

    let mut done = false;
    for attempt in 0..=15 {
        if read_rf_v1(io, path, RR_RCKS, 1 << 3)? != 0 {
            done = true;
            break;
        }
        if attempt < 15 {
            io.delay_us(2);
        }
    }

    let rck_val = read_rf_v1(io, path, RR_RCKC, RR_RCKC_CA)?;
    write_rf_v1(io, path, RR_RCKC, RFREG_MASK, rck_val)?;
    write_rf_v1(io, path, RR_RSV1, RFREG_MASK, rf_reg5)?;
    Ok(!done)
}

/// `rtw8852bt_rck`: run RC calibration on paths A and B.
pub fn rck<I: Rtw89Io>(io: &mut I) -> Result<[bool; RF_PATH_NUM], Error> {
    Ok([rck_path(io, 0)?, rck_path(io, 1)?])
}

// --- DACK (`rtw8852bt_dack`: DRCK + ADDCK + S0/S1 DACK) ---

fn drck<I: Rtw89Io>(io: &mut I) -> Result<bool, Error> {
    io.phy_write32_mask(R_DRCK, B_DRCK_EN, 0x1)?;
    let timeout = io
        .poll32(PHY_CR_BASE + R_DRCK_RES, B_DRCK_POL, 1, 10_000, |v| {
            v & B_DRCK_POL != 0
        })
        .is_err();
    io.phy_write32_mask(R_DRCK, B_DRCK_EN, 0x0)?;
    io.phy_write32_mask(R_DRCK_FH, B_DRCK_LAT, 0x1)?;
    io.delay_us(1);
    io.phy_write32_mask(R_DRCK_FH, B_DRCK_LAT, 0x0)?;

    let rck_d = io.phy_read32_mask(R_DRCK_RES, 0x7c00)?;
    io.phy_write32_mask(R_DRCK, B_DRCK_IDLE, 0x0)?;
    io.phy_write32_mask(R_DRCK, B_DRCK_VAL, rck_d)?;
    Ok(timeout)
}

fn dack_manual_off<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    io.phy_write32_mask(R_ADDCK0_RL, B_ADDCK0_RLS, 0x0)?;
    io.phy_write32_mask(R_ADDCK1_RL, B_ADDCK1_RLS, 0x0)?;
    io.phy_write32_mask(R_DACKN0_CTL, B_DACKN0_EN, 0x0)?;
    io.phy_write32_mask(R_DACKN1_CTL, B_DACKN1_ON, 0x0)?;
    io.phy_write32_mask(R_DACKN2_CTL, B_DACKN2_ON, 0x0)?;
    io.phy_write32_mask(R_DACKN3_CTL, B_DACKN3_ON, 0x0)?;
    Ok(())
}

fn addck_ori<I: Rtw89Io>(io: &mut I, data: &mut DackData) -> Result<[bool; RF_PATH_NUM], Error> {
    io.phy_write32_mask(R_ADDCK0, B_ADDCK0_MAN, 0x0)?;
    io.phy_write32_mask(R_ADDCK1, B_ADDCK1_MAN, 0x0)?;

    // Path S0
    io.phy_write32_mask(R_P0_NRBW, B_P0_NRBW_DBG, 0x1)?;
    io.phy_write32_mask(R_ANAPAR, B_ANAPAR_ADCCLK, 0x0)?;
    io.phy_write32_mask(R_ANAPAR, B_ANAPAR_FLTRST, 0x0)?;
    io.phy_write32_mask(R_ANAPAR, B_ANAPAR_FLTRST, 0x1)?;
    io.phy_write32_mask(R_ANAPAR_PW15, B_ANAPAR_PW15_H, 0xf)?;
    io.delay_us(100);
    io.phy_write32_mask(R_ANAPAR, B_ANAPAR_EN, 0x0)?;
    io.phy_write32_mask(R_PATH0_SAMPL_DLY_T_V1, 1 << 4, 0x1)?;
    io.phy_write32_mask(R_ANAPAR_PW15, B_ANAPAR_PW15_H, 0x3)?;
    io.phy_write32_mask(R_ADDCK0, B_ADDCK0_TRG, 0x1)?;
    io.phy_write32_mask(R_ADDCK0, B_ADDCK0_TRG, 0x0)?;
    io.delay_us(1);
    io.phy_write32_mask(R_ADDCK0, B_ADDCK0, 0x1)?;
    let s0_to = io
        .poll32(PHY_CR_BASE + R_ADDCKR0, 1, 1, 10_000, |v| v & 1 != 0)
        .is_err();
    io.phy_write32_mask(R_PATH0_SAMPL_DLY_T_V1, 1 << 4, 0x0)?;
    io.phy_write32_mask(R_ANAPAR, B_ANAPAR_EN, 0x1)?;
    io.phy_write32_mask(R_ANAPAR_PW15, B_ANAPAR_PW15_H, 0xc)?;
    io.phy_write32_mask(R_ANAPAR, B_ANAPAR_ADCCLK, 0x1)?;
    io.phy_write32_mask(R_ADDCK0, B_ADDCK0, 0x0)?;
    data.addck[0][0] = io.phy_read32_mask(R_ADDCKR0, B_ADDCKR0_A0)?;
    data.addck[0][1] = io.phy_read32_mask(R_ADDCKR0, B_ADDCKR0_A1)?;
    io.phy_write32_mask(R_P0_NRBW, B_P0_NRBW_DBG, 0x0)?;

    // Path S1
    io.phy_write32_mask(R_P1_DBGMOD, B_P1_DBGMOD_ON, 0x1)?;
    io.phy_write32_mask(R_ANAPAR, B_ANAPAR_ADCCLK, 0x0)?;
    io.phy_write32_mask(R_ANAPAR, B_ANAPAR_FLTRST, 0x0)?;
    io.phy_write32_mask(R_ANAPAR, B_ANAPAR_FLTRST, 0x1)?;
    io.phy_write32_mask(R_ANAPAR_PW15, B_ANAPAR_PW15_H, 0xf)?;
    io.delay_us(100);
    io.phy_write32_mask(R_ANAPAR, B_ANAPAR_EN, 0x0)?;
    io.phy_write32_mask(R_PATH1_SAMPL_DLY_T_V1, 1 << 4, 0x1)?;
    io.phy_write32_mask(R_ANAPAR_PW15, B_ANAPAR_PW15_H, 0x3)?;
    io.phy_write32_mask(R_ADDCK1, B_ADDCK1_TRG, 0x1)?;
    io.phy_write32_mask(R_ADDCK1, B_ADDCK1_TRG, 0x0)?;
    io.delay_us(1);
    io.phy_write32_mask(R_ADDCK1, B_ADDCK1, 0x1)?;
    let s1_to = io
        .poll32(PHY_CR_BASE + R_ADDCKR1, 1, 1, 10_000, |v| v & 1 != 0)
        .is_err();
    io.phy_write32_mask(R_PATH1_SAMPL_DLY_T_V1, 1 << 4, 0x0)?;
    io.phy_write32_mask(R_ANAPAR, B_ANAPAR_EN, 0x1)?;
    io.phy_write32_mask(R_ANAPAR_PW15, B_ANAPAR_PW15_H, 0xc)?;
    io.phy_write32_mask(R_ANAPAR, B_ANAPAR_ADCCLK, 0x1)?;
    io.phy_write32_mask(R_ADDCK1, B_ADDCK1, 0x0)?;
    data.addck[1][0] = io.phy_read32_mask(R_ADDCKR1, B_ADDCKR1_A0)?;
    data.addck[1][1] = io.phy_read32_mask(R_ADDCKR1, B_ADDCKR1_A1)?;
    io.phy_write32_mask(R_P1_DBGMOD, B_P1_DBGMOD_ON, 0x0)?;

    Ok([s0_to, s1_to])
}

fn addck_reload<I: Rtw89Io>(io: &mut I, data: &DackData) -> Result<(), Error> {
    io.phy_write32_mask(R_ADDCK0_RL, B_ADDCK0_RL1, data.addck[0][0])?;
    io.phy_write32_mask(R_ADDCK0_RL, B_ADDCK0_RL0, data.addck[0][1])?;
    io.phy_write32_mask(R_ADDCK0_RL, B_ADDCK0_RLS, 0x3)?;
    io.phy_write32_mask(R_ADDCK1_RL, B_ADDCK1_RL1, data.addck[1][0])?;
    io.phy_write32_mask(R_ADDCK1_RL, B_ADDCK1_RL0, data.addck[1][1])?;
    io.phy_write32_mask(R_ADDCK1_RL, B_ADDCK1_RLS, 0x3)?;
    Ok(())
}

fn dack_reset<I: Rtw89Io>(io: &mut I, path: u8) -> Result<(), Error> {
    if path == 0 {
        io.phy_write32_mask(R_DCOF0, B_DCOF0_RST, 0x0)?;
        io.phy_write32_mask(R_DCOF0, B_DCOF0_RST, 0x1)?;
    } else {
        io.phy_write32_mask(R_DACK10, B_DACK10_RST, 0x0)?;
        io.phy_write32_mask(R_DACK10, B_DACK10_RST, 0x1)?;
    }
    Ok(())
}

fn dack_reload<I: Rtw89Io>(io: &mut I, data: &DackData, path: usize) -> Result<(), Error> {
    for index in 0..2usize {
        let idx_offset: u32 = if index == 0 { 0 } else { 0x14 };
        let path_offset: u32 = if path == 0 { 0 } else { 0x28 };
        let tmp_offset = idx_offset + path_offset;

        io.phy_write32_mask(R_DCOF1, B_DCOF1_RST, 0x1)?;
        io.phy_write32_mask(R_DCOF9, B_DCOF9_RST, 0x1)?;
        io.phy_write32_mask(R_DACK1_K, B_DACK1_RST, 0x1)?;
        io.phy_write32_mask(R_DACK2_K, B_DACK2_RST, 0x1)?;

        for (reg_off, base_idx) in [(0xc200u32, 12usize), (0xc204, 8), (0xc208, 4), (0xc20c, 0)] {
            let mut tmp = 0u32;
            for i in 0..4usize {
                tmp |= (data.msbk[path][index][base_idx + i] & 0xff) << (i * 8);
            }
            io.phy_write32(reg_off + tmp_offset, tmp)?;
        }

        let bias_dad = (data.biask[path][index] << 22) | (data.dadck[path][index] << 14);
        io.phy_write32(0xc210 + tmp_offset, bias_dad)?;
        io.phy_write32_mask(R_DACKN0_CTL + tmp_offset, B_DACKN0_EN, 0x1)?;
    }
    Ok(())
}

fn dack_s0<I: Rtw89Io>(io: &mut I, data: &mut DackData) -> Result<bool, Error> {
    txck_force(io, 0, true, DAC_160M)?;
    io.phy_write32_mask(R_P0_NRBW, B_P0_NRBW_DBG, 0x1)?;
    io.phy_write32_mask(R_ANAPAR_PW15, 1 << 28, 0x1)?;
    io.phy_write32_mask(R_ANAPAR, B_ANAPAR_EN1, 0x0)?;
    io.delay_us(100);
    io.phy_write32_mask(R_DCOF1, B_DCOF1_VAL, 0x30)?;
    io.phy_write32_mask(R_DCOF9, B_DCOF9_VAL, 0x30)?;
    dack_reset(io, 0)?;
    io.phy_write32_mask(R_DCOF1, B_DCOF1_S, 0x1)?;
    io.delay_us(1);

    let mut done = false;
    for attempt in 0..=20_000 {
        let ok = io.phy_read32_mask(R_DACK_S0P0, B_DACK_S0P0_OK)? != 0
            && io.phy_read32_mask(R_DACK_S0P1, B_DACK_S0P1_OK)? != 0
            && io.phy_read32_mask(R_DACK_S0P2, B_DACK_S0P2_OK)? != 0
            && io.phy_read32_mask(R_DACK_S0P3, B_DACK_S0P3_OK)? != 0;
        if ok {
            done = true;
            break;
        }
        if attempt < 20_000 {
            io.delay_us(1);
        }
    }
    io.phy_write32_mask(R_DCOF1, B_DCOF1_S, 0x0)?;
    txck_force(io, 0, false, DAC_960M)?;

    // _dack_backup_s0
    io.phy_write32_mask(R_P0_NRBW, B_P0_NRBW_DBG, 0x1)?;
    for i in 0..16u32 {
        io.phy_write32_mask(R_DCOF0, B_DCOF0_V, i)?;
        data.msbk[0][0][i as usize] = io.phy_read32_mask(R_DACK_S0P2, B_DACK_S0M0)?;
        io.phy_write32_mask(R_DCOF8, B_DCOF8_V, i)?;
        data.msbk[0][1][i as usize] = io.phy_read32_mask(R_DACK_S0P3, B_DACK_S0M1)?;
    }
    data.biask[0][0] = io.phy_read32_mask(R_DACK_BIAS00, B_DACK_BIAS00)?;
    data.biask[0][1] = io.phy_read32_mask(R_DACK_BIAS01, B_DACK_BIAS01)?;
    data.dadck[0][0] = io.phy_read32_mask(R_DACK_DADCK00, B_DACK_DADCK00)?;
    data.dadck[0][1] = io.phy_read32_mask(R_DACK_DADCK01, B_DACK_DADCK01)?;

    dack_reload(io, data, 0)?;
    io.phy_write32_mask(R_P0_NRBW, B_P0_NRBW_DBG, 0x0)?;
    Ok(!done)
}

fn dack_s1<I: Rtw89Io>(io: &mut I, data: &mut DackData) -> Result<bool, Error> {
    txck_force(io, 1, true, DAC_160M)?;
    io.phy_write32_mask(R_P1_DBGMOD, B_P1_DBGMOD_ON, 0x1)?;
    io.phy_write32_mask(R_ANAPAR_PW15, 1 << 28, 0x1)?;
    io.phy_write32_mask(R_ANAPAR, B_ANAPAR_EN1, 0x0)?;
    io.delay_us(100);
    io.phy_write32_mask(R_DACK1_K, B_DACK1_VAL, 0x30)?;
    io.phy_write32_mask(R_DACK2_K, B_DACK2_VAL, 0x30)?;
    dack_reset(io, 1)?;
    io.phy_write32_mask(R_DACK1_K, B_DACK1_EN, 0x1)?;
    io.delay_us(1);

    let mut done = false;
    for attempt in 0..=10_000 {
        let ok = io.phy_read32_mask(R_DACK_S1P0, B_DACK_S1P0_OK)? != 0
            && io.phy_read32_mask(R_DACK_S1P1, B_DACK_S1P1_OK)? != 0
            && io.phy_read32_mask(R_DACK_S1P2, B_DACK_S1P2_OK)? != 0
            && io.phy_read32_mask(R_DACK_S1P3, B_DACK_S1P3_OK)? != 0;
        if ok {
            done = true;
            break;
        }
        if attempt < 10_000 {
            io.delay_us(1);
        }
    }
    io.phy_write32_mask(R_DACK1_K, B_DACK1_EN, 0x0)?;
    txck_force(io, 1, false, DAC_960M)?;

    // _dack_backup_s1
    io.phy_write32_mask(R_P1_DBGMOD, B_P1_DBGMOD_ON, 0x1)?;
    for i in 0..16u32 {
        io.phy_write32_mask(R_DACK10, B_DACK10, i)?;
        data.msbk[1][0][i as usize] = io.phy_read32_mask(R_DACK10S, B_DACK10S)?;
        io.phy_write32_mask(R_DACK11, B_DACK11, i)?;
        data.msbk[1][1][i as usize] = io.phy_read32_mask(R_DACK11S, B_DACK11S)?;
    }
    data.biask[1][0] = io.phy_read32_mask(R_DACK_BIAS10, B_DACK_BIAS10)?;
    data.biask[1][1] = io.phy_read32_mask(R_DACK_BIAS11, B_DACK_BIAS11)?;
    data.dadck[1][0] = io.phy_read32_mask(R_DACK_DADCK10, B_DACK_DADCK10)?;
    data.dadck[1][1] = io.phy_read32_mask(R_DACK_DADCK11, B_DACK_DADCK11)?;

    dack_reload(io, data, 1)?;
    io.phy_write32_mask(R_P1_DBGMOD, B_P1_DBGMOD_ON, 0x0)?;
    Ok(!done)
}

/// `rtw8852bt_dack`: run D-die RCK, ADC DC offset calibration, and S0/S1 DAC
/// calibration with reload into `0xc200..=0xc24c`.
pub fn dack<I: Rtw89Io>(io: &mut I, rfe_type: u8) -> Result<DackStatus, Error> {
    let mut data = DackData::default();
    let drck_timeout = drck(io)?;
    dack_manual_off(io)?;

    write_rf_v1(io, 0, RR_RSV1, RFREG_MASK, 0x0)?;
    write_rf_v1(io, 1, RR_RSV1, RFREG_MASK, 0x0)?;
    write_rf_v1(io, 0, RR_MOD, RFREG_MASK, 0x3_37e1)?;
    write_rf_v1(io, 1, RR_MOD, RFREG_MASK, 0x3_37e1)?;

    rxck_force(io, 0, true, ADC_960M, rfe_type)?;
    rxck_force(io, 1, true, ADC_960M, rfe_type)?;
    let addck_timeout = addck_ori(io, &mut data)?;
    rxck_force(io, 0, false, ADC_960M, rfe_type)?;
    rxck_force(io, 1, false, ADC_960M, rfe_type)?;
    addck_reload(io, &data)?;

    write_rf_v1(io, 0, RR_MODOPT, RFREG_MASK, 0x0)?;
    write_rf_v1(io, 1, RR_MODOPT, RFREG_MASK, 0x0)?;

    let msbk_s0 = dack_s0(io, &mut data)?;
    let msbk_s1 = dack_s1(io, &mut data)?;

    write_rf_v1(io, 0, RR_RSV1, RFREG_MASK, 0x1)?;
    write_rf_v1(io, 1, RR_RSV1, RFREG_MASK, 0x1)?;

    Ok(DackStatus {
        drck_timeout,
        addck_timeout,
        msbk_timeout: [msbk_s0, msbk_s1],
    })
}

// --- RX DCK (`rtw8852bt_rx_dck`) ---

/// `rtw8852bt_rx_dck`: pause MAC TX scheduler, wait for RX mode, and trigger
/// receiver DC offset calibration on paths A and B.
pub fn rx_dck<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    let saved_tx_en = mac::stop_sch_tx(io)?;
    let res = (|| -> Result<(), Error> {
        wait_rx_mode(io)?;
        for path in 0..RF_PATH_NUM as u8 {
            let rf_reg5 = read_rf_v1(io, path, RR_RSV1, RFREG_MASK)?;
            let dck_tune = read_rf_v1(io, path, RR_DCK, RR_DCK_FINE)?;

            write_rf_v1(io, path, RR_RSV1, RR_RSV1_RST, 0x0)?;
            write_rf_v1(io, path, RR_DCK, RR_DCK_FINE, 0x0)?;
            write_rf_v1(io, path, RR_MOD, RR_MOD_MASK, RR_MOD_V_RX)?;

            write_rf_v1(io, path, RR_DCK1, RR_DCK1_CLR, 0x0)?;
            write_rf_v1(io, path, RR_DCK, RR_DCK_LV, 0x0)?;
            write_rf_v1(io, path, RR_DCK, RR_DCK_LV, 0x1)?;
            io.delay_us(1_000);

            write_rf_v1(io, path, RR_DCK, RR_DCK_FINE, dck_tune)?;
            write_rf_v1(io, path, RR_RSV1, RFREG_MASK, rf_reg5)?;
        }
        Ok(())
    })();
    let _ = mac::resume_sch_tx(io, saved_tx_en);
    res
}

/// `rtw8852bt_rfk_init`: boot-time RF calibration sequence (`dpk_init`, `rck`,
/// `dack`, `rx_dck`).
pub fn rfk_init<I: Rtw89Io>(io: &mut I, rfe_type: u8) -> Result<RfkInitStatus, Error> {
    dpk_init(io)?;
    let rck_timeout = rck(io)?;
    let dack_status = dack(io, rfe_type)?;
    rx_dck(io)?;
    Ok(RfkInitStatus {
        rck_timeout,
        dack: dack_status,
    })
}

// --- 20 MHz 2.4/5 GHz IQK (`rtw8852bt_iqk`) ---

fn iqk_check_cal<I: Rtw89Io>(io: &mut I) -> Result<bool, Error> {
    let _ = io.poll32(PHY_CR_BASE + R_RFK_ST, 0xff, 10, 820, |v| {
        (v & 0xff) == 0x55
    });
    io.delay_us(10);
    let notready = io
        .poll32(PHY_CR_BASE + R_RPT_COM, B_RPT_COM_RDY, 10, 40, |v| {
            (v & B_RPT_COM_RDY) == 0x8000
        })
        .is_err();
    io.delay_us(10);
    io.phy_write32_mask(R_NCTL_N1, 0xff, 0x0)?;
    Ok(notready)
}

fn iqk_one_shot_20mhz<I: Rtw89Io>(io: &mut I, path: u8, ktype: u8) -> Result<bool, Error> {
    let p = u32::from(path);
    let cmd = match ktype {
        ID_NBTXK => 0x408 | (1 << (4 + p)),
        ID_RXAGC => 0x508 | (1 << (4 + p)) | (p << 1),
        ID_NBRXK => 0x608 | (1 << (4 + p)),
        ID_TXK => 0x008 | (1 << (4 + p)) | (0x8 << 8),
        ID_RXK => 0x008 | (1 << (4 + p)) | (0xb << 8),
        _ => return Ok(false),
    };
    io.phy_write32(R_NCTL_CFG, cmd + 1)?;
    iqk_check_cal(io)
}

fn iqk_macbb_setting<I: Rtw89Io>(io: &mut I, rfe_type: u8) -> Result<(), Error> {
    io.phy_write32_mask(R_ADC_FIFO, B_ADC_FIFO_RXK, 0x0303)?;
    io.phy_write32_mask(R_P0_RFCTM, B_P0_GOT_TXRX, 0x3)?;
    io.phy_write32_mask(R_P1_RFCTM, B_P1_GOT_TXRX, 0x3)?;
    io.phy_write32_mask(R_P0_ADCFF_EN, B_P0_ADCFF_EN, 0x1)?;
    io.phy_write32_mask(R_P1_ADCFF_EN, B_P1_ADCFF_EN, 0x1)?;
    io.phy_write32_mask(R_P0_RFCTM, B_P0_CLKG_FORCE, 0x3)?;
    io.phy_write32_mask(R_P1_RFCTM, B_P0_CLKG_FORCE, 0x3)?;
    io.phy_write32_mask(R_TXCKEN_FORCE, B_TXCKEN_FORCE_ALL, 0x01ff_ffff)?;
    io.phy_write32_mask(R_FAHM, B_RXTD_CKEN, 0x1)?;
    io.phy_write32_mask(R_UPD_CLK_ADC, B_UPD_GEN_ON, 0x1)?;
    io.phy_write32_mask(R_TX_COLLISION_T2R_ST, B_TXRX_FORCE_VAL, 0x3ff)?;
    io.phy_write32_mask(R_IOQ_IQK_DPK, B_IOQ_IQK_DPK_CLKEN, 0x3)?;
    io.phy_write32_mask(R_IQK_DPK_RST, B_IQK_DPK_RST, 0x1)?;
    io.phy_write32_mask(R_P0_PATH_RST, B_P0_PATH_RST, 0x1)?;
    io.phy_write32_mask(R_P1_PATH_RST, B_P1_PATH_RST, 0x1)?;
    io.phy_write32_mask(R_PD_CTRL, B_PD_HIT_DIS, 0x1)?;
    io.phy_write32_mask(R_RXCCA, B_RXCCA_DIS, 0x1)?;
    io.phy_write32_mask(R_DCFO_WEIGHT, B_DAC_CLK_IDX, 0x1)?;

    txck_force(io, 0, true, DAC_960M)?;
    txck_force(io, 1, true, DAC_960M)?;
    rxck_force(io, 0, true, ADC_1920M, rfe_type)?;
    rxck_force(io, 1, true, ADC_1920M, rfe_type)?;

    io.phy_write32_mask(R_UPD_CLK_ADC, B_UPD_CLK_ADC_ON, 0x1)?;
    io.phy_write32_mask(R_UPD_CLK_ADC, B_UPD_CLK_ADC_VAL, 0x2)?;
    io.phy_write32_mask(R_P0_NRBW, B_P0_NRBW_DBG, 0x1)?;
    io.phy_write32_mask(R_P1_DBGMOD, B_P1_DBGMOD_ON, 0x1)?;
    io.delay_us(10);
    io.phy_write32_mask(R_ANAPAR_PW15, B_ANAPAR_PW15, 0x1f)?;
    io.delay_us(10);
    io.phy_write32_mask(R_ANAPAR_PW15, B_ANAPAR_PW15, 0x13)?;
    io.phy_write32_mask(R_ANAPAR, B_ANAPAR_15, 0x0001)?;
    io.delay_us(10);
    io.phy_write32_mask(R_ANAPAR, B_ANAPAR_15, 0x0041)?;
    io.phy_write32_mask(R_P0_NRBW, B_P0_NRBW_RSTB, 0x1)?;
    io.phy_write32_mask(R_ADC_FIFO, B_ADC_FIFO_RXK, 0x3333)?;
    Ok(())
}

fn iqk_preset<I: Rtw89Io>(io: &mut I, path: u8) -> Result<(), Error> {
    let shift = u32::from(path) << 8;
    io.phy_write32_mask(R_COEF_SEL + shift, 0x1, 0)?;
    io.phy_write32_mask(R_CFIR_LUT + shift, 0x8, 0)?;
    io.phy_write32(R_TXIQC + shift, 0x4000_0000)?;
    io.phy_write32(R_RXIQC + shift, 0x4000_0000)?;
    write_rf_v1(io, path, RR_RSV1, RR_RSV1_RST, 0x0)?;
    write_rf_v1(io, path, RR_BBDC, RR_BBDC_SEL, 0x0)?;
    io.phy_write32(R_NCTL_RPT, 0x0000_0080)?;
    io.phy_write32(R_KIP_SYSCFG, 0x81ff_010a)?;
    Ok(())
}

fn iqk_lok<I: Rtw89Io>(io: &mut I, path: u8, band: Band) -> Result<(), Error> {
    match band {
        Band::Band2G => {
            write_rf_v1(io, path, RR_TXG1, RR_TXG1_ATT2, 0x0)?;
            write_rf_v1(io, path, RR_TXG1, RR_TXG1_ATT1, 0x0)?;
            write_rf_v1(io, path, RR_TXG2, RR_TXG2_ATT0, 0x1)?;
            write_rf_v1(io, path, RR_TXGA, RR_TXGA_LOK_EXT, 0x0)?;
            write_rf_v1(io, path, RR_LUTWE, RR_LUTWE_LOK, 0x1)?;
            write_rf_v1(io, path, RR_LUTWA, RR_LUTWA_M1, 0x00)?;
            write_rf_v1(io, path, RR_MOD, RR_MOD_IQK, 0x403e)?;
            write_rf_v1(io, path, RR_TXIG, RR_TXIG_GR0, 0x0)?;
            write_rf_v1(io, path, RR_TXIG, RR_TXIG_GR1, 0x5)?;
        }
        Band::Band5G => {
            write_rf_v1(io, path, RR_BIASA, RR_BIASA_A, 0x1)?;
            write_rf_v1(io, path, RR_TXGA, RR_TXGA_LOK_EXT, 0x0)?;
            write_rf_v1(io, path, RR_LUTWE, RR_LUTWE_LOK, 0x1)?;
            write_rf_v1(io, path, RR_LUTWA, RR_LUTWA_M1, 0x80)?;
            write_rf_v1(io, path, RR_MOD, RR_MOD_IQK, 0x403e)?;
            write_rf_v1(io, path, RR_TXIG, RR_TXIG_GR0, 0x0)?;
            write_rf_v1(io, path, RR_TXIG, RR_TXIG_GR1, 0x4)?;
        }
    }
    io.delay_us(1);

    let shift = u32::from(path) << 8;
    let p_cmd = u32::from(path) << 4;
    let steps: [(u32, u32, u32, bool); 4] = [
        (0x0, 0x09, 0x0119 + p_cmd, true),
        (0x12, 0x24, 0x0319 + p_cmd, false),
        (0x0, 0x09, 0x0219 + p_cmd, false),
        (0x12, 0x24, 0x0319 + p_cmd, false),
    ];
    for (tg, iqsw, cmd, set_dif4) in steps {
        write_rf_v1(io, path, RR_TXIG, RR_TXIG_TG, tg)?;
        io.phy_write32_mask(R_P0_RFCTM, B_P0_RFCTM_EN, 0x1)?;
        io.phy_write32_mask(R_KIP_IQP + shift, B_KIP_IQP_IQSW, iqsw)?;
        if set_dif4 {
            io.phy_write32_mask(R_IQK_DIF4, B_IQK_DIF4_TXT, 0x021)?;
        }
        io.phy_write32(R_NCTL_CFG, cmd)?;
        let _ = iqk_check_cal(io)?;
        io.phy_write32_mask(R_NCTL_N1, B_NCTL_N1_CIP, 0x00)?;
        io.phy_write32_mask(R_P0_RFCTM, B_P0_RFCTM_EN, 0x0)?;
    }
    Ok(())
}

fn iqk_tx<I: Rtw89Io>(io: &mut I, path: u8, band: Band) -> Result<bool, Error> {
    let track_range: [u32; 4] = match band {
        Band::Band2G => [0x4, 0x4, 0x6, 0x6],
        Band::Band5G => [0x3, 0x3, 0x6, 0x6],
    };
    let gain_bb: [u32; 4] = match band {
        Band::Band2G => [0x08, 0x0e, 0x08, 0x0e],
        Band::Band5G => [0x08, 0x10, 0x08, 0x0e],
    };
    const ITQT: [u32; 4] = [0x09, 0x12, 0x1b, 0x24];
    let shift = u32::from(path) << 8;
    let mut notready = false;

    for gp in 0..4usize {
        write_rf_v1(io, path, RR_TXIG, RR_TXIG_GR0, 0x0)?;
        write_rf_v1(io, path, RR_TXIG, RR_TXIG_GR1, track_range[gp])?;
        write_rf_v1(io, path, RR_TXIG, RR_TXIG_TG, gain_bb[gp])?;
        if band == Band::Band5G {
            io.phy_write32(R_KIP_IQP + shift, ITQT[gp])?;
        }
        io.phy_write32_mask(R_CFIR_LUT + shift, 0x100, 0x1)?;
        io.phy_write32_mask(R_CFIR_LUT + shift, 0x010, 0x1)?;
        io.phy_write32_mask(R_CFIR_LUT + shift, 0x004, 0x0)?;
        io.phy_write32_mask(R_CFIR_LUT + shift, 0x003, gp as u32)?;
        io.phy_write32_mask(R_IQK_DIF4, B_IQK_DIF4_TXT, 0x009)?;
        io.phy_write32_mask(R_KIP_IQP + shift, B_KIP_IQP_IQSW, ITQT[gp])?;
        let _ = iqk_one_shot_20mhz(io, path, ID_NBTXK)?;
        let _ = io.phy_read32(R_TXIQC + shift)?;

        io.phy_write32_mask(R_KIP_IQP + shift, B_KIP_IQP_IQSW, ITQT[gp])?;
        notready = iqk_one_shot_20mhz(io, path, ID_TXK)?;
        io.phy_write32_mask(R_NCTL_N1, B_NCTL_N1_CIP, 0x00)?;
    }

    let kfail = if !notready {
        io.phy_read32_mask(R_NCTL_RPT, B_NCTL_RPT_FLG)? != 0
    } else {
        true
    };
    if kfail {
        io.phy_write32_mask(R_IQK_RES + shift, B_IQK_RES_TXCFIR, 0x0)?;
    }
    Ok(kfail)
}

fn iqk_rx_20mhz<I: Rtw89Io>(
    io: &mut I,
    path: u8,
    band: Band,
    rfe_type: u8,
) -> Result<bool, Error> {
    // _iqk_rxclk_setting (20 MHz -> ADC_480M) + _iqk_adc_fifo_rst
    io.phy_write32_mask(R_ADC_FIFO, B_ADC_FIFO_RXK, 0x0303)?;
    rxck_force(io, 0, true, ADC_480M, rfe_type)?;
    rxck_force(io, 1, true, ADC_480M, rfe_type)?;
    io.delay_us(1);
    io.phy_write32_mask(R_UPD_CLK_ADC, B_UPD_CLK_ADC_ON, 0x1)?;
    io.phy_write32_mask(R_UPD_CLK_ADC, B_UPD_CLK_ADC_VAL, 0x0)?;
    io.phy_write32_mask(R_PATH0_SAMPL_DLY_T_V1, B_PATH0_SAMPL_DLY_T_MSK_V1, 0x3)?;
    io.phy_write32_mask(R_PATH1_SAMPL_DLY_T_V1, B_PATH1_SAMPL_DLY_T_MSK_V1, 0x3)?;
    io.phy_write32_mask(R_P0_CFCH_BW1, B_P0_CFCH_BW1, 0xf)?;
    io.phy_write32_mask(R_PATH1_BW_SEL_V1, B_PATH1_BW_SEL_MSK_V1, 0xf)?;
    io.phy_write32_mask(R_ADC_FIFO, B_ADC_FIFO_RXK, 0x0303)?;
    io.delay_us(10);
    io.phy_write32_mask(R_ADC_FIFO, B_ADC_FIFO_RXK, 0x3333)?;

    let shift = u32::from(path) << 8;
    let is_2g = band == Band::Band2G;
    let rxgain: [u32; 2] = if is_2g { [0x212, 0x310] } else { [0x110, 0x290] };
    let attc2: [u32; 2] = if is_2g { [0x00, 0x20] } else { [0x0f, 0x0f] };
    let attc1: [u32; 2] = if is_2g { [0x3, 0x2] } else { [0x2, 0x2] };
    let rxagc: [u32; 2] = if is_2g { [0x0, 0x2] } else { [0x4, 0x6] };
    const IDX: [u32; 2] = [0x0, 0x2];

    write_rf_v1(io, path, RR_MOD, RR_MOD_MASK, 0xc)?;
    write_rf_v1(
        io,
        path,
        RR_RXK,
        if is_2g { RR_RXK_SEL2G } else { RR_RXK_SEL5G },
        0x1,
    )?;
    let rf18 = read_rf_v1(io, path, RR_CFGCH, RFREG_MASK)?;
    write_rf_v1(io, path, RR_RSV4, RFREG_MASK, rf18)?;

    let mut notready = false;
    for gp in 0..2usize {
        write_rf_v1(io, path, RR_MOD, RR_MOD_RGM, rxgain[gp])?;
        if is_2g {
            write_rf_v1(io, path, RR_RXBB, RR_RXBB_C2G, attc2[gp])?;
            write_rf_v1(io, path, RR_RXBB, RR_RXBB_C1G, attc1[gp])?;
        } else {
            write_rf_v1(io, path, RR_RXA2, RR_RXA2_HATT, attc2[gp])?;
            write_rf_v1(io, path, RR_RXA2, RR_RXA2_CC2, attc1[gp])?;
        }

        io.phy_write32_mask(R_CFIR_LUT + shift, 0x100, 0x1)?;
        io.phy_write32_mask(R_CFIR_LUT + shift, 0x010, 0x0)?;
        io.phy_write32_mask(R_CFIR_LUT + shift, 0x007, IDX[gp])?;
        write_rf_v1(io, path, RR_RXKPLL, RFREG_MASK, 0x8_0013)?;
        io.delay_us(200);

        let rx_pi = read_rf_v1(io, path, RR_MOD, RFREG_MASK)?;
        io.phy_write32_mask(R_IQK_DIF2, B_IQK_DIF2_RXPI, rx_pi)?;
        io.phy_write32_mask(R_IQK_RXA, B_IQK_RXAGC, rxagc[gp])?;
        io.phy_write32_mask(R_P0_RFCTM, B_P0_RFCTM_EN, 0x1)?;
        io.phy_write32_mask(R_IQK_DIF4, B_IQK_DIF4_RXT, 0x11)?;
        let _ = iqk_one_shot_20mhz(io, path, ID_RXAGC)?;
        io.phy_write32_mask(R_P0_RFCTM, B_P0_RFCTM_EN, 0x0)?;

        write_rf_v1(io, path, RR_RXKPLL, RFREG_MASK, 0x8_0013)?;
        io.delay_us(200);
        io.phy_write32_mask(R_P0_RFCTM, B_P0_RFCTM_EN, 0x1)?;
        io.phy_write32_mask(R_IQK_DIF4, B_IQK_DIF4_RXT, 0x11)?;
        let _ = iqk_one_shot_20mhz(io, path, ID_NBRXK)?;
        let _ = io.phy_read32(R_RXIQC + shift)?;
        io.phy_write32_mask(R_NCTL_N1, B_NCTL_N1_CIP, 0x00)?;
        io.phy_write32_mask(R_P0_RFCTM, B_P0_RFCTM_EN, 0x0)?;

        io.phy_write32_mask(R_P0_RFCTM, B_P0_RFCTM_EN, 0x1)?;
        notready = iqk_one_shot_20mhz(io, path, ID_RXK)?;
        io.phy_write32_mask(R_NCTL_N1, B_NCTL_N1_CIP, 0x00)?;
        io.phy_write32_mask(R_P0_RFCTM, B_P0_RFCTM_EN, 0x0)?;
    }

    let kfail = if !notready {
        io.phy_read32_mask(R_NCTL_RPT, B_NCTL_RPT_FLG)? != 0
    } else {
        true
    };
    if kfail {
        io.phy_write32_mask(R_IQK_RES + shift, B_IQK_RES_RXCFIR, 0x0)?;
    }
    write_rf_v1(io, path, RR_RXK, RR_RXK_SEL2G | RR_RXK_SEL5G, 0x0)?;
    Ok(kfail)
}

fn iqk_restore<I: Rtw89Io>(io: &mut I, path: u8) -> Result<(), Error> {
    let shift = u32::from(path) << 8;
    io.phy_write32(R_TXIQC + shift, 0x4000_0000)?;
    io.phy_write32(R_RXIQC + shift, 0x4000_0000)?;
    io.phy_write32(R_NCTL_CFG, 0x0000_0e19 + (u32::from(path) << 4))?;
    let _ = iqk_check_cal(io)?;

    io.phy_write32_mask(R_NCTL_N1, B_NCTL_N1_CIP, 0x00)?;
    io.phy_write32(R_NCTL_RPT, 0)?;
    io.phy_write32(R_KIP_SYSCFG, 0x8000_0000)?;
    io.phy_write32(R_KIP_CLK, 0)?;
    io.phy_write32_mask(R_IQRSN, B_IQRSN_K2, 0x0)?;
    io.phy_write32_mask(R_CFIR_SYS + shift, 1 << 28, 0x0)?;

    write_rf_v1(io, path, RR_LUTWE, RR_LUTWE_LOK, 0x0)?;
    write_rf_v1(io, path, RR_LUTWE, RR_LUTWE_LOK, 0x0)?;
    write_rf_v1(io, path, RR_MOD, RR_MOD_MASK, 0x3)?;
    write_rf_v1(io, path, RR_RSV1, RR_RSV1_RST, 0x1)?;
    write_rf_v1(io, path, RR_BBDC, RR_BBDC_SEL, 0x1)?;
    Ok(())
}

fn iqk_afebb_restore<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    io.phy_write32_mask(R_ADC_FIFO, B_ADC_FIFO_RXK, 0x0303)?;
    io.phy_write32_mask(R_P0_NRBW, B_P0_NRBW_DBG, 0x0)?;
    io.phy_write32_mask(R_P1_DBGMOD, B_P1_DBGMOD_ON, 0x0)?;
    io.phy_write32_mask(R_P0_RFCTM, B_P0_CLKG_FORCE, 0x0)?;
    io.phy_write32_mask(R_P1_RFCTM, B_P0_CLKG_FORCE, 0x0)?;
    io.phy_write32_mask(R_TXCKEN_FORCE, B_TXCKEN_FORCE_ALL, 0x0)?;
    io.phy_write32_mask(R_FAHM, B_RXTD_CKEN, 0x0)?;
    io.phy_write32_mask(R_UPD_CLK_ADC, B_UPD_GEN_ON, 0x0)?;
    io.phy_write32_mask(R_TX_COLLISION_T2R_ST, 0x0000_001f, 0x03)?;
    io.phy_write32_mask(R_TX_COLLISION_T2R_ST, 0x0000_03e0, 0x03)?;
    io.phy_write32_mask(R_P0_RXCK, B_P0_TXCK_ALL, 0x0)?;
    io.phy_write32_mask(R_P1_RXCK, B_P1_TXCK_ALL, 0x0)?;
    io.phy_write32_mask(R_UPD_CLK_ADC, B_UPD_CLK_ADC_VAL | B_UPD_CLK_ADC_ON, 0x0)?;
    io.phy_write32_mask(R_PD_CTRL, B_PD_HIT_DIS, 0x0)?;
    io.phy_write32_mask(R_RXCCA, B_RXCCA_DIS, 0x0)?;
    io.phy_write32_mask(R_ADC_FIFO, B_ADC_FIFO_RXK, 0x0)?;
    io.phy_write32_mask(R_P0_ADCFF_EN, B_P0_ADCFF_EN, 0x0)?;
    io.phy_write32_mask(R_P1_ADCFF_EN, B_P1_ADCFF_EN, 0x0)?;
    Ok(())
}

fn do_iqk_path_20mhz<I: Rtw89Io>(
    io: &mut I,
    path: u8,
    chan: Channel20,
    rfe_type: u8,
) -> Result<(bool, bool), Error> {
    let mut backup_bb = [0u32; BACKUP_BB_REGS.len()];
    for (dst, &reg) in backup_bb.iter_mut().zip(BACKUP_BB_REGS.iter()) {
        *dst = io.phy_read32(reg)?;
    }
    let mut backup_rf = [0u32; BACKUP_RF_REGS.len()];
    for (dst, &reg) in backup_rf.iter_mut().zip(BACKUP_RF_REGS.iter()) {
        *dst = read_rf_v1(io, path, reg, RFREG_MASK)?;
    }

    let cal_res = (|| -> Result<(bool, bool), Error> {
        iqk_macbb_setting(io, rfe_type)?;
        iqk_preset(io, path)?;
        iqk_lok(io, path, chan.band)?;
        let tx_fail = iqk_tx(io, path, chan.band)?;
        let rx_fail = iqk_rx_20mhz(io, path, chan.band, rfe_type)?;
        Ok((tx_fail, rx_fail))
    })();

    let _ = iqk_restore(io, path);
    let _ = iqk_afebb_restore(io);
    for (&reg, &val) in BACKUP_BB_REGS.iter().zip(backup_bb.iter()) {
        let _ = io.phy_write32(reg, val);
    }
    for (&reg, &val) in BACKUP_RF_REGS.iter().zip(backup_rf.iter()) {
        let _ = write_rf_v1(io, path, reg, RFREG_MASK, val);
    }
    cal_res
}

/// `rtw8852bt_iqk`: run 20 MHz LOK + TX IQK + RX IQK on paths A and B for the
/// currently tuned 2.4 GHz or 5 GHz channel.
pub fn iqk_20mhz<I: Rtw89Io>(
    io: &mut I,
    chan: Channel20,
    rfe_type: u8,
) -> Result<IqkStatus, Error> {
    let saved_tx_en = mac::stop_sch_tx(io)?;
    let res = (|| -> Result<IqkStatus, Error> {
        wait_rx_mode(io)?;
        io.phy_write32(R_IQKINF, 0)?;

        let (tx0, rx0) = do_iqk_path_20mhz(io, 0, chan, rfe_type)?;
        let (tx1, rx1) = do_iqk_path_20mhz(io, 1, chan, rfe_type)?;
        Ok(IqkStatus {
            tx_fail: [tx0, tx1],
            rx_fail: [rx0, rx1],
        })
    })();
    let _ = mac::resume_sch_tx(io, saved_tx_en);
    res
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wifi::realtek::rtw89::io::tests::MockIo;

    #[test]
    fn rfk_init_completes_dpk_rck_dack_and_rx_dck_without_timeouts() {
        let mut io = MockIo::new();
        io.write32(R_AX_CMAC_FUNC_EN, B_AX_CMAC_EN).unwrap();
        io.write16(R_AX_CTN_TXEN, 0x00ff).unwrap();
        // Force ofdm_bkof + tx_scale >= 44 so dpk_init exercises backoff write.
        io.phy_write32_mask(R_DPD_BF, B_DPD_BF_OFDM, 24).unwrap();
        io.phy_write32_mask(R_DPD_BF, B_DPD_BF_SCA, 24).unwrap();

        let status = rfk_init(&mut io, 0).unwrap();

        assert_eq!(status.rck_timeout, [false, false]);
        assert!(!status.dack.drck_timeout);
        assert_eq!(status.dack.addck_timeout, [false, false]);
        assert_eq!(status.dack.msbk_timeout, [false, false]);
        assert_eq!(io.phy_read32_mask(R_DPD_CH0A, B_DPD_CFG), Ok(0x7f_7f7f));
        assert_eq!(io.phy_read32_mask(R_DPD_CH0A + 0x100, B_DPD_CFG), Ok(0x7f_7f7f));
        // DACK reload enabled all 4 DACKN control blocks (`0xc210`, `0xc224`, `0xc238`, `0xc24c`).
        for ctl in [R_DACKN0_CTL, R_DACKN1_CTL, R_DACKN2_CTL, R_DACKN3_CTL] {
            assert_eq!(io.phy_read32_mask(ctl, B_DACKN0_EN), Ok(1));
        }
        // TX scheduler resumed to original mask.
        assert_eq!(io.read16(R_AX_CTN_TXEN), Ok(0x00ff));
    }

    #[test]
    fn iqk_20mhz_succeeds_and_restores_bb_and_rf_registers_on_2g_and_5g() {
        let mut io = MockIo::new();
        io.write32(R_AX_CMAC_FUNC_EN, B_AX_CMAC_EN).unwrap();
        io.write16(R_AX_CTN_TXEN, 0x0123).unwrap();
        io.phy_write32(BACKUP_BB_REGS[0], 0x1122_3344).unwrap();
        write_rf_v1(&mut io, 0, BACKUP_RF_REGS[0], RFREG_MASK, 0x5_4321).unwrap();

        for ch in [6u8, 36u8] {
            let chan = Channel20::from_channel(ch).unwrap();
            let status = iqk_20mhz(&mut io, chan, 0).unwrap();
            assert_eq!(status.tx_fail, [false, false]);
            assert_eq!(status.rx_fail, [false, false]);
            assert_eq!(io.phy_read32(BACKUP_BB_REGS[0]), Ok(0x1122_3344));
            assert_eq!(
                read_rf_v1(&mut io, 0, BACKUP_RF_REGS[0], RFREG_MASK),
                Ok(0x5_4321)
            );
            assert_eq!(io.read16(R_AX_CTN_TXEN), Ok(0x0123));
        }
    }
}
