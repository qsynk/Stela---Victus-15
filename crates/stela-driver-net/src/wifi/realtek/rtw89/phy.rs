// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2024 Realtek Corporation
//! Baseband (BB), RF (D-die PI + A-die SWSI), firmware element table loading
//! (`BB_REG`, `BB_GAIN`, `RADIO_A`, `RADIO_B`, `RF_NCTL`, `TXPWR_BYRATE`),
//! 2.4/5 GHz 20 MHz channel tuning, BT-coex RF TRX-mask setup, and conservative
//! open-loop regulatory-capped TX power programming for Realtek RTL8852BE-VT
//! (`PCI 10EC:B520`), adapted from Linux `v6.14`
//! `rtw89/{phy.c,phy.h,rtw8852b_common.c,rtw8852bt.c,rtw8852bt_rfk.c}`.
use super::{
    h2c::H2cSequencer,
    io::{Error as IoError, Rtw89Io, replace_bits32},
    mac::{self, Error as MacError},
    pci::{Error as PciError, PciDma},
    registers::*,
};
use crate::wifi::realtek::firmware::FirmwareElement;
use alloc::vec::Vec;

/// Number of RF paths on RTL8852BE-VT (`RF_PATH_A = 0`, `RF_PATH_B = 1`).
pub const RF_PATH_NUM: usize = 2;
/// Maximum open-loop EIRP cap in dBm permitted without closed-loop TSSI tracking.
pub const MAX_OPEN_LOOP_EIRP_DBM: i8 = 20;

const BB_GAIN_BAND_NR: usize = 8;
const LNA_GAIN_NUM: usize = 7;
const TIA_GAIN_NUM: usize = 2;
const TXPWR_LMT_PAGE_SIZE_AX: usize = 40;
const TXPWR_LMT_RU_PAGE_SIZE_AX: usize = 24;
const CARRIER_SPACING_78_125: i64 = 78_125;
const MAX_TONE_NUM: i32 = 2048;

/// Why a BB/RF/PHY operation failed.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Error {
    Io(IoError),
    Mac(MacError),
    Pci(PciError),
    InvalidRfPath(u8),
    RfBusy,
    InvalidPhyTable,
    HeadlineNotFound { rfe_type: u8, cv: u8 },
    UnsupportedChannel(u8),
    MissingFirmwareElement(u32),
    InvalidTxPowerTable,
    NctlNotReady,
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

impl From<PciError> for Error {
    fn from(error: PciError) -> Self {
        Self::Pci(error)
    }
}

/// Operating RF band (`enum rtw89_band`).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum Band {
    Band2G = 0,
    Band5G = 1,
}

/// Operating RF subband (`enum rtw89_subband`).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum Subband {
    Ch2G = 0,
    Ch5GBand1 = 1,
    Ch5GBand3 = 2,
    Ch5GBand4 = 3,
}

/// ADC clock bandwidth mode passed to [`adc_cfg`] (`rtw8852bt_adc_cfg`).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AdcBandwidth {
    Bw20Or40,
    Bw80,
    Bw160,
}

/// A validated 20 MHz 2.4 GHz or 5 GHz channel.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Channel20 {
    pub band: Band,
    pub channel: u8,
    pub freq_mhz: u16,
}

impl Channel20 {
    /// Validate an IEEE 802.11 20 MHz channel number in 2.4 GHz (`1..=14`) or
    /// 5 GHz (`36..=64`, `100..=144`, `149..=177`, step 4).
    pub const fn from_channel(channel: u8) -> Result<Self, Error> {
        match channel {
            1..=13 => Ok(Self {
                band: Band::Band2G,
                channel,
                freq_mhz: 2407 + (channel as u16) * 5,
            }),
            14 => Ok(Self {
                band: Band::Band2G,
                channel,
                freq_mhz: 2484,
            }),
            36 | 40 | 44 | 48 | 52 | 56 | 60 | 64 | 100 | 104 | 108 | 112 | 116 | 120 | 124
            | 128 | 132 | 136 | 140 | 144 | 149 | 153 | 157 | 161 | 165 | 169 | 173 | 177 => {
                Ok(Self {
                    band: Band::Band5G,
                    channel,
                    freq_mhz: 5000 + (channel as u16) * 5,
                })
            }
            _ => Err(Error::UnsupportedChannel(channel)),
        }
    }

    pub const fn subband(self) -> Subband {
        match self.channel {
            1..=14 => Subband::Ch2G,
            36..=64 => Subband::Ch5GBand1,
            100..=144 => Subband::Ch5GBand3,
            _ => Subband::Ch5GBand4,
        }
    }

    /// Index into [`BbGainTable`] (`rtw89_subband_to_bb_gain_band`).
    pub const fn bb_gain_band(self) -> usize {
        match self.subband() {
            Subband::Ch2G => 0,
            Subband::Ch5GBand1 => 1,
            Subband::Ch5GBand3 => 2,
            Subband::Ch5GBand4 => 3,
        }
    }

    /// Encoded channel index written into `R_MAC_PIN_SEL` (`rtw89_encode_chan_idx`).
    pub const fn encoded_idx(self) -> u8 {
        match self.band {
            Band::Band2G => self.channel & 0x0f,
            Band::Band5G => {
                // `rtw89_ch_base_table`: [2]=36, [3]=100, [4]=132, [5]=149.
                let (base_idx, base_ch): (u8, u8) = if self.channel >= 149 {
                    (5, 149)
                } else if self.channel >= 132 {
                    (4, 132)
                } else if self.channel >= 100 {
                    (3, 100)
                } else {
                    (2, 36)
                };
                (base_idx << 4) | (((self.channel - base_ch) >> 1) & 0x0f)
            }
        }
    }
}

/// Parsed `ELEMENT_BB_GAIN` (`id = 3`) baseband gain-error and RPL offset tables.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct BbGainTable {
    pub lna_gain: [[[i8; LNA_GAIN_NUM]; RF_PATH_NUM]; BB_GAIN_BAND_NR],
    pub tia_gain: [[[i8; TIA_GAIN_NUM]; RF_PATH_NUM]; BB_GAIN_BAND_NR],
    pub rpl_ofst_20: [[i8; RF_PATH_NUM]; BB_GAIN_BAND_NR],
    pub rpl_ofst_40: [[[i8; 3]; RF_PATH_NUM]; BB_GAIN_BAND_NR],
    pub rpl_ofst_80: [[[i8; 11]; RF_PATH_NUM]; BB_GAIN_BAND_NR],
}

impl Default for BbGainTable {
    fn default() -> Self {
        Self {
            lna_gain: [[[0; LNA_GAIN_NUM]; RF_PATH_NUM]; BB_GAIN_BAND_NR],
            tia_gain: [[[0; TIA_GAIN_NUM]; RF_PATH_NUM]; BB_GAIN_BAND_NR],
            rpl_ofst_20: [[0; RF_PATH_NUM]; BB_GAIN_BAND_NR],
            rpl_ofst_40: [[[0; 3]; RF_PATH_NUM]; BB_GAIN_BAND_NR],
            rpl_ofst_80: [[[0; 11]; RF_PATH_NUM]; BB_GAIN_BAND_NR],
        }
    }
}

impl BbGainTable {
    /// Populate from the trailing `ELEMENT_BB_GAIN` (`id = 3`) payload.
    pub fn from_element(payload: &[u8], rfe_type: u8, cv: u8) -> Result<Self, Error> {
        let mut table = Self::default();
        walk_phy_table(payload, rfe_type, cv, |addr, data| {
            table.apply_entry(addr, data);
            Ok(())
        })?;
        Ok(table)
    }

    fn apply_entry(&mut self, addr: u32, mut data: u32) {
        if (0xf9..=0xfe).contains(&addr) {
            return;
        }
        let [b0, path, gain_band, cfg_type] = addr.to_le_bytes();
        let path = usize::from(path);
        let gband = usize::from(gain_band);
        if gband >= BB_GAIN_BAND_NR || path >= RF_PATH_NUM {
            return;
        }
        match cfg_type {
            0 => match b0 {
                0 => {
                    for slot in &mut self.lna_gain[gband][path][0..4] {
                        *slot = (data & 0xff) as i8;
                        data >>= 8;
                    }
                }
                1 => {
                    for slot in &mut self.lna_gain[gband][path][4..7] {
                        *slot = (data & 0xff) as i8;
                        data >>= 8;
                    }
                }
                2 => {
                    for slot in &mut self.tia_gain[gband][path][0..2] {
                        *slot = (data & 0xff) as i8;
                        data >>= 8;
                    }
                }
                _ => {}
            },
            1 => {
                let rxsc_start = b0 & 0x0f;
                let bw = b0 >> 4;
                match bw {
                    0 => self.rpl_ofst_20[gband][path] = (data & 0xff) as i8,
                    1 => {
                        if rxsc_start == 0 {
                            self.rpl_ofst_40[gband][path][0] = (data & 0xff) as i8;
                        } else if rxsc_start == 1 {
                            for i in 0..2 {
                                self.rpl_ofst_40[gband][path][1 + i] = (data & 0xff) as i8;
                                data >>= 8;
                            }
                        }
                    }
                    2 => {
                        if rxsc_start == 0 {
                            self.rpl_ofst_80[gband][path][0] = (data & 0xff) as i8;
                        } else if rxsc_start == 1 {
                            for i in 0..4 {
                                self.rpl_ofst_80[gband][path][1 + i] = (data & 0xff) as i8;
                                data >>= 8;
                            }
                        } else if rxsc_start == 9 {
                            for i in 0..2 {
                                self.rpl_ofst_80[gband][path][9 + i] = (data & 0xff) as i8;
                                data >>= 8;
                            }
                        }
                    }
                    _ => {}
                }
            }
            _ => {}
        }
    }
}

/// Per-band quarter-dBm TX power table parsed from `ELEMENT_TXPWR_BYRATE` (`id = 9`).
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct BandTxPwrByRate {
    pub cck: [i8; 4],
    pub ofdm: [i8; 8],
    pub mcs: [[i8; 12]; RF_PATH_NUM],
    pub hedcm: [[i8; 4]; RF_PATH_NUM],
    pub offset: [i8; 5],
}

impl Default for BandTxPwrByRate {
    fn default() -> Self {
        // Conservative 14 dBm (56 quarter-dBm) fallback if an entry is omitted.
        Self {
            cck: [56; 4],
            ofdm: [56; 8],
            mcs: [[56; 12]; RF_PATH_NUM],
            hedcm: [[56; 4]; RF_PATH_NUM],
            offset: [0; 5],
        }
    }
}

/// Parsed 2.4 GHz and 5 GHz TX power by-rate tables (`ELEMENT_TXPWR_BYRATE`).
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct TxPwrByRate {
    pub rfe_type: u8,
    pub bands: [BandTxPwrByRate; 2],
}

impl TxPwrByRate {
    /// Select the best matching `ELEMENT_TXPWR_BYRATE` (`id = 9`) element for
    /// `rfe_type` (exact match wins over default `rfe_type = 0`, matching
    /// `rtw89_fw_recognize_txpwr_from_elm`) and decode all 9-byte entries.
    pub fn from_elements(elements: &[FirmwareElement<'_>], rfe_type: u8) -> Result<Self, Error> {
        let mut chosen: Option<&FirmwareElement<'_>> = None;
        for element in elements {
            if element.id != 9 {
                continue;
            }
            let elm_rfe = element.private[2];
            if elm_rfe == rfe_type {
                chosen = Some(element);
            } else if elm_rfe == 0 && chosen.is_none_or(|prev| prev.private[2] == 0) {
                chosen = Some(element);
            }
        }
        let element = chosen.ok_or(Error::MissingFirmwareElement(9))?;
        Self::from_element(element)
    }

    /// Decode a single `ELEMENT_TXPWR_BYRATE` element (`ent_sz = 9`).
    pub fn from_element(element: &FirmwareElement<'_>) -> Result<Self, Error> {
        let rfe_type = element.private[2];
        let ent_sz = usize::from(element.private[3]);
        let num_ents = u32::from_le_bytes(element.private[4..8].try_into().unwrap()) as usize;
        if ent_sz != 9 || element.payload.len() < num_ents.saturating_mul(ent_sz) {
            return Err(Error::InvalidTxPowerTable);
        }

        let mut out = Self {
            rfe_type,
            bands: [BandTxPwrByRate::default(), BandTxPwrByRate::default()],
        };
        for idx in 0..num_ents {
            let entry = &element.payload[idx * ent_sz..(idx + 1) * ent_sz];
            let band = usize::from(entry[0]);
            let nss = usize::from(entry[1]);
            let rs = entry[2];
            let shf = usize::from(entry[3]);
            let len = usize::from(entry[4]);
            let mut data = u32::from_le_bytes(entry[5..9].try_into().unwrap());
            if band >= out.bands.len() || len > 4 {
                continue;
            }
            let target = &mut out.bands[band];
            for i in 0..len {
                let val = (data & 0xff) as i8;
                data >>= 8;
                let rate_idx = shf + i;
                match rs {
                    0 if rate_idx < target.cck.len() => target.cck[rate_idx] = val,
                    1 if rate_idx < target.ofdm.len() => target.ofdm[rate_idx] = val,
                    2 if nss < RF_PATH_NUM && rate_idx < target.mcs[nss].len() => {
                        target.mcs[nss][rate_idx] = val;
                    }
                    3 if nss < RF_PATH_NUM && rate_idx < target.hedcm[nss].len() => {
                        target.hedcm[nss][rate_idx] = val;
                    }
                    4 if rate_idx < target.offset.len() => target.offset[rate_idx] = val,
                    _ => {}
                }
            }
        }
        Ok(out)
    }
}

// --- D-die PI & A-die SWSI RF access (`rtw89_phy_read/write_rf_v1`) ---

fn poll_swsi_idle<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    let busy_mask = B_SWSI_W_BUSY_V1 | B_SWSI_R_BUSY_V1;
    io.poll32(PHY_CR_BASE + R_SWSI_V1, busy_mask, 1, 30, |v| {
        v & busy_mask == 0
    })
    .map_err(|err| match err {
        IoError::Timeout { .. } => Error::RfBusy,
        other => Error::Io(other),
    })?;
    Ok(())
}

/// `rtw89_phy_read_rf_v1`: read a 20-bit RF register from either D-die direct
/// PI (`addr & BIT(16) != 0`) or A-die SWSI (`addr & BIT(16) == 0`).
pub fn read_rf_v1<I: Rtw89Io>(io: &mut I, path: u8, addr: u32, mask: u32) -> Result<u32, Error> {
    let path_idx = usize::from(path);
    if path_idx >= RF_PATH_NUM {
        return Err(Error::InvalidRfPath(path));
    }
    let mask = mask & RFREG_MASK;
    if mask == 0 {
        return Ok(0);
    }

    if addr & RTW89_RF_ADDR_ADSEL_MASK != 0 {
        let direct_addr = RF_BASE_ADDR[path_idx] + ((addr & 0xff) << 2);
        return Ok(io.phy_read32_mask(direct_addr, mask)?);
    }

    poll_swsi_idle(io)?;
    let read_cmd = replace_bits32(0, B_SWSI_READ_ADDR_PATH_V1, u32::from(path))
        | replace_bits32(0, B_SWSI_READ_ADDR_ADDR_V1, addr & 0xff);
    io.phy_write32_mask(R_SWSI_READ_ADDR_V1, B_SWSI_READ_ADDR_V1, read_cmd)?;
    io.delay_us(2);
    io.poll32(
        PHY_CR_BASE + R_SWSI_V1,
        B_SWSI_R_DATA_DONE_V1,
        1,
        30,
        |v| v & B_SWSI_R_DATA_DONE_V1 != 0,
    )
    .map_err(|err| match err {
        IoError::Timeout { .. } => Error::RfBusy,
        other => Error::Io(other),
    })?;
    Ok(io.phy_read32_mask(R_SWSI_V1, mask)?)
}

/// `rtw89_phy_write_rf_v1`: write a 20-bit RF register on either D-die direct
/// PI (`addr & BIT(16) != 0`) or A-die SWSI (`addr & BIT(16) == 0`).
pub fn write_rf_v1<I: Rtw89Io>(
    io: &mut I,
    path: u8,
    addr: u32,
    mask: u32,
    data: u32,
) -> Result<(), Error> {
    let path_idx = usize::from(path);
    if path_idx >= RF_PATH_NUM {
        return Err(Error::InvalidRfPath(path));
    }
    let mask = mask & RFREG_MASK;
    if mask == 0 {
        return Ok(());
    }

    if addr & RTW89_RF_ADDR_ADSEL_MASK != 0 {
        let direct_addr = RF_BASE_ADDR[path_idx] + ((addr & 0xff) << 2);
        io.phy_write32_mask(direct_addr, mask, data)?;
        io.delay_us(1);
        return Ok(());
    }

    poll_swsi_idle(io)?;
    let mut val_data = data & RFREG_MASK;
    let mask_en = if mask != RFREG_MASK {
        io.phy_write32_mask(R_SWSI_BIT_MASK_V1, RFREG_MASK, mask)?;
        val_data = (val_data << mask.trailing_zeros()) & RFREG_MASK;
        1u32
    } else {
        0u32
    };
    let word = replace_bits32(0, B_SWSI_DATA_BIT_MASK_EN_V1, mask_en)
        | replace_bits32(0, B_SWSI_DATA_PATH_V1, u32::from(path))
        | replace_bits32(0, B_SWSI_DATA_ADDR_V1, addr & 0xff)
        | replace_bits32(0, B_SWSI_DATA_VAL_V1, val_data);
    io.phy_write32(R_SWSI_DATA_V1, word)?;
    Ok(())
}

// --- Binary PHY/RF firmware element interpreter (`rtw89_phy_init_reg`) ---

fn read_reg2(payload: &[u8], index: usize) -> (u32, u32) {
    let base = index * 8;
    let addr = u32::from_le_bytes(payload[base..base + 4].try_into().unwrap());
    let data = u32::from_le_bytes(payload[base + 4..base + 8].try_into().unwrap());
    (addr, data)
}

fn phy_compare(rfe: u8, cv: u8) -> u32 {
    (u32::from(rfe) << 16) | u32::from(cv)
}

/// `rtw89_phy_sel_headline`: return `(headline_size, cfg_target)` for `(rfe, cv)`.
pub fn select_headline(payload: &[u8], rfe: u8, cv: u8) -> Result<(usize, u32), Error> {
    if !payload.len().is_multiple_of(8) {
        return Err(Error::InvalidPhyTable);
    }
    let count = payload.len() / 8;
    let mut headline_size = 0usize;
    while headline_size < count {
        let (addr, _) = read_reg2(payload, headline_size);
        if (addr >> 28) != PHY_HEADLINE_VALID {
            break;
        }
        headline_size += 1;
    }
    if headline_size == 0 {
        return Ok((0, 0));
    }

    // Case 1: exact RFE match + exact CV match.
    let exact = phy_compare(rfe, cv);
    for i in 0..headline_size {
        let target = read_reg2(payload, i).0 & 0x0fff_ffff;
        if target == exact {
            return Ok((headline_size, target));
        }
    }

    // Case 2: exact RFE match + don't-care CV.
    let rfe_any_cv = phy_compare(rfe, PHY_COND_DONT_CARE);
    for i in 0..headline_size {
        let target = read_reg2(payload, i).0 & 0x0fff_ffff;
        if target == rfe_any_cv {
            return Ok((headline_size, target));
        }
    }

    // Case 3: exact RFE match + highest CV present in table.
    let mut best_cv = 0u8;
    let mut matched: Option<u32> = None;
    for i in 0..headline_size {
        let addr = read_reg2(payload, i).0;
        let rfe_para = ((addr >> 16) & 0xff) as u8;
        let cv_para = (addr & 0xff) as u8;
        if rfe_para == rfe && cv_para >= best_cv {
            best_cv = cv_para;
            matched = Some(addr & 0x0fff_ffff);
        }
    }
    if let Some(target) = matched {
        return Ok((headline_size, target));
    }

    // Case 4: don't-care RFE + highest CV present in table.
    let mut best_cv = 0u8;
    for i in 0..headline_size {
        let addr = read_reg2(payload, i).0;
        let rfe_para = ((addr >> 16) & 0xff) as u8;
        let cv_para = (addr & 0xff) as u8;
        if rfe_para == PHY_COND_DONT_CARE && cv_para >= best_cv {
            best_cv = cv_para;
            matched = Some(addr & 0x0fff_ffff);
        }
    }
    if let Some(target) = matched {
        return Ok((headline_size, target));
    }

    Err(Error::HeadlineNotFound { rfe_type: rfe, cv })
}

/// Walk a firmware `reg2` element payload, evaluating conditional
/// `IF`/`ELIF`/`ELSE`/`END`/`CHECK` branches against `(rfe_type, cv)`.
pub fn walk_phy_table<F>(
    payload: &[u8],
    rfe_type: u8,
    cv: u8,
    mut on_reg: F,
) -> Result<(), Error>
where
    F: FnMut(u32, u32) -> Result<(), Error>,
{
    let (headline_size, cfg_target) = select_headline(payload, rfe_type, cv)?;
    let count = payload.len() / 8;
    let mut target = 0u32;
    let mut is_matched = true;
    let mut target_found = false;

    for i in headline_size..count {
        let (addr, data) = read_reg2(payload, i);
        let cond = addr >> 28;
        match cond {
            PHY_COND_BRANCH_IF | PHY_COND_BRANCH_ELIF => {
                target = addr & 0x0fff_ffff;
            }
            PHY_COND_BRANCH_ELSE => {
                is_matched = false;
                if !target_found {
                    return Err(Error::InvalidPhyTable);
                }
            }
            PHY_COND_BRANCH_END => {
                is_matched = true;
                target_found = false;
            }
            PHY_COND_CHECK => {
                if target_found {
                    is_matched = false;
                } else if target == cfg_target {
                    is_matched = true;
                    target_found = true;
                } else {
                    is_matched = false;
                    target_found = false;
                }
            }
            _ => {
                if is_matched {
                    on_reg(addr, data)?;
                }
            }
        }
    }
    Ok(())
}

fn handle_phy_delay<I: Rtw89Io>(io: &mut I, addr: u32) -> bool {
    match addr {
        0xfe => io.delay_us(50_000),
        0xfd => io.delay_us(5_000),
        0xfc => io.delay_us(1_000),
        0xfb => io.delay_us(50),
        0xfa => io.delay_us(5),
        0xf9 => io.delay_us(1),
        _ => return false,
    }
    true
}

/// Load `ELEMENT_BB_REG` (`id = 2`) into baseband registers (`rtw89_phy_init_bb_reg`).
pub fn init_bb_reg<I: Rtw89Io>(
    io: &mut I,
    bb_reg_payload: &[u8],
    rfe_type: u8,
    cv: u8,
) -> Result<(), Error> {
    walk_phy_table(bb_reg_payload, rfe_type, cv, |addr, data| {
        if handle_phy_delay(io, addr) || data == BYPASS_CR_DATA {
            return Ok(());
        }
        io.phy_write32(addr, data)?;
        Ok(())
    })
}

/// Load `ELEMENT_RADIO_A` (`path = 0`, `id = 4`) or `ELEMENT_RADIO_B`
/// (`path = 1`, `id = 5`) via `write_rf_v1` and flush entries with
/// `addr >= 0x100` to WCPU via `H2cSequencer::send_rf_reg_page`
/// (`rtw89_phy_config_rf_reg_v1` + `rtw89_phy_config_rf_reg_fw`).
pub fn init_rf_reg<I: Rtw89Io>(
    io: &mut I,
    pci: &mut PciDma,
    h2c: &mut H2cSequencer,
    path: u8,
    radio_payload: &[u8],
    rfe_type: u8,
    cv: u8,
) -> Result<usize, Error> {
    if usize::from(path) >= RF_PATH_NUM {
        return Err(Error::InvalidRfPath(path));
    }
    let max_entries = RTW89_H2C_RF_PAGE_NUM * RTW89_H2C_RF_PAGE_SIZE;
    let mut stored = Vec::new();
    walk_phy_table(radio_payload, rfe_type, cv, |addr, data| {
        write_rf_v1(io, path, addr, RFREG_MASK, data)?;
        if addr >= 0x100 && stored.len() < max_entries {
            stored.push(((addr & 0xfff) << 20) | (data & RFREG_MASK));
        }
        Ok(())
    })?;

    for (page_idx, chunk) in stored.chunks(RTW89_H2C_RF_PAGE_SIZE).enumerate() {
        h2c.send_rf_reg_page(io, pci, path, page_idx as u8, chunk)?;
    }
    Ok(stored.len())
}

/// `rtw89_phy_preinit_rf_nctl_ax` + `ELEMENT_RF_NCTL` (`id = 8`) load.
pub fn init_rf_nctl<I: Rtw89Io>(
    io: &mut I,
    rf_nctl_payload: &[u8],
    rfe_type: u8,
    cv: u8,
) -> Result<(), Error> {
    io.phy_write32_set(R_IOQ_IQK_DPK, 0x3)?;
    io.phy_write32_set(R_GNT_BT_WGT_EN, 0x1)?;
    io.phy_write32_set(R_P0_PATH_RST, B_P0_PATH_RST)?;
    io.phy_write32_set(R_P1_PATH_RST, B_P1_PATH_RST)?;
    io.phy_write32_set(R_IOQ_IQK_DPK, 0x2)?;

    io.phy_write32(R_NCTL_CFG, 0x8)?;
    let mut ready = false;
    for attempt in 0..=100 {
        io.phy_write32(R_NCTL_POLL, 0x4)?;
        io.delay_us(1);
        if io.phy_read32(R_NCTL_POLL)? == 0x4 {
            ready = true;
            break;
        }
        if attempt < 100 {
            io.delay_us(10);
        }
    }
    if !ready {
        return Err(Error::NctlNotReady);
    }

    init_bb_reg(io, rf_nctl_payload, rfe_type, cv)
}

// --- BB hardware setup, resets, ADC, TX/RX paths, and BT-coex RF masks ---

/// `__rtw8852bx_bb_sethw`: disable sounding-without-NDP and clear the 128-entry
/// per-MACID TX power limit table (`0xd36c..=0xd568`).
pub fn bb_sethw<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    io.phy_write32_clr(R_P0_EN_SOUND_WO_NDP, B_P0_EN_SOUND_WO_NDP)?;
    io.phy_write32_clr(R_P1_EN_SOUND_WO_NDP, B_P1_EN_SOUND_WO_NDP)?;
    let mut addr = R_AX_PWR_MACID_LMT_TABLE0;
    while addr <= R_AX_PWR_MACID_LMT_TABLE127 {
        io.write32(addr, 0)?;
        addr += 4;
    }
    Ok(())
}

/// `__rtw8852bx_bb_reset_all`: toggle async BB reset while gating HW SI triggers.
pub fn bb_reset_all<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    io.phy_write32_mask(R_S0_HW_SI_DIS, B_S0_HW_SI_DIS_W_R_TRIG, 0x7)?;
    io.phy_write32_mask(R_S1_HW_SI_DIS, B_S1_HW_SI_DIS_W_R_TRIG, 0x7)?;
    io.delay_us(1);
    io.phy_write32_mask(R_RSTB_ASYNC, B_RSTB_ASYNC_ALL, 1)?;
    io.phy_write32_mask(R_RSTB_ASYNC, B_RSTB_ASYNC_ALL, 0)?;
    io.phy_write32_mask(R_S0_HW_SI_DIS, B_S0_HW_SI_DIS_W_R_TRIG, 0x0)?;
    io.phy_write32_mask(R_S1_HW_SI_DIS, B_S1_HW_SI_DIS_W_R_TRIG, 0x0)?;
    io.phy_write32_mask(R_RSTB_ASYNC, B_RSTB_ASYNC_ALL, 1)?;
    Ok(())
}

/// `rtw8852bt_bb_reset`: wrap [`bb_reset_all`] in TXPW_RSTB / TSSI_TRK gating.
pub fn bb_reset<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    let p0_rst = B_P0_TXPW_RSTB_MANON | B_P0_TXPW_RSTB_TSSI;
    let p1_rst = B_P1_TXPW_RSTB_MANON | B_P1_TXPW_RSTB_TSSI;
    io.phy_write32_mask(R_P0_TXPW_RSTB, p0_rst, 0x1)?;
    io.phy_write32_set(R_P0_TSSI_TRK, B_P0_TSSI_TRK_EN)?;
    io.phy_write32_mask(R_P1_TXPW_RSTB, p1_rst, 0x1)?;
    io.phy_write32_set(R_P1_TSSI_TRK, B_P1_TSSI_TRK_EN)?;
    bb_reset_all(io)?;
    io.phy_write32_mask(R_P0_TXPW_RSTB, p0_rst, 0x3)?;
    io.phy_write32_clr(R_P0_TSSI_TRK, B_P0_TSSI_TRK_EN)?;
    io.phy_write32_mask(R_P1_TXPW_RSTB, p1_rst, 0x3)?;
    io.phy_write32_clr(R_P1_TSSI_TRK, B_P1_TSSI_TRK_EN)?;
    Ok(())
}

/// `rtw8852bt_bb_reset_en`: quiet or re-enable BB RX CCA / PD / async reset
/// around channel switches.
pub fn bb_reset_en<I: Rtw89Io>(io: &mut I, band: Band, enable: bool) -> Result<(), Error> {
    if enable {
        io.phy_write32_mask(R_S0_HW_SI_DIS, B_S0_HW_SI_DIS_W_R_TRIG, 0x0)?;
        io.phy_write32_mask(R_S1_HW_SI_DIS, B_S1_HW_SI_DIS_W_R_TRIG, 0x0)?;
        io.phy_write32_mask(R_RSTB_ASYNC, B_RSTB_ASYNC_ALL, 1)?;
        if band == Band::Band2G {
            io.phy_write32_mask(R_RXCCA, B_RXCCA_DIS, 0x0)?;
        }
        io.phy_write32_mask(R_PD_CTRL, B_PD_HIT_DIS, 0x0)?;
    } else {
        io.phy_write32_mask(R_RXCCA, B_RXCCA_DIS, 0x1)?;
        io.phy_write32_mask(R_PD_CTRL, B_PD_HIT_DIS, 0x1)?;
        io.phy_write32_mask(R_S0_HW_SI_DIS, B_S0_HW_SI_DIS_W_R_TRIG, 0x7)?;
        io.phy_write32_mask(R_S1_HW_SI_DIS, B_S1_HW_SI_DIS_W_R_TRIG, 0x7)?;
        io.delay_us(1);
        io.phy_write32_mask(R_RSTB_ASYNC, B_RSTB_ASYNC_ALL, 0)?;
    }
    Ok(())
}

/// `rtw8852bt_adc_en`: release (`true`) or hold (`false`) ADC FIFO reset.
pub fn adc_en<I: Rtw89Io>(io: &mut I, enable: bool) -> Result<(), Error> {
    io.phy_write32_mask(R_ADC_FIFO, B_ADC_FIFO_RST, if enable { 0x0 } else { 0xf })?;
    Ok(())
}

/// `rtw8852bt_adc_cfg`: configure per-path RTL8852BT ADC sampling/decimation
/// parameters for 20/40 MHz, 80 MHz, or 160 MHz clock modes.
pub fn adc_cfg<I: Rtw89Io>(
    io: &mut I,
    bw: AdcBandwidth,
    path: u8,
    rfe_type: u8,
) -> Result<(), Error> {
    const RCK_RESET_COUNT: [u32; 2] = [0xc0e8, 0xc1e8];
    const ADC_OP5_BW_SEL: [u32; 2] = [0xc0d8, 0xc1d8];
    const ADC_SAMPLE_TD: [u32; 2] = [0xc0d4, 0xc1d4];
    const ADC_RST_CYCLE: [u32; 2] = [0xc0ec, 0xc1ec];
    const RCK_OFFSET: [u32; 2] = [0xc0c4, 0xc1c4];
    const RX_ADC_CLK: [u32; 2] = [0x12a0, 0x32a0];
    const WBADC_SEL: [u32; 2] = [0xc0e4, 0xc1e4];

    let p = usize::from(path);
    if p >= RF_PATH_NUM {
        return Err(Error::InvalidRfPath(path));
    }

    io.phy_write32_mask(ADC_SAMPLE_TD[p], B_P0_CFCH_CTL, 0x8)?;
    io.phy_write32_mask(RCK_RESET_COUNT[p], B_ADCMOD_LP, 0x9)?;
    io.phy_write32_mask(WBADC_SEL[p], B_WDADC_SEL, 0x2)?;
    io.phy_write32_mask(RX_ADC_CLK[p], B_P0_RXCK_ADJ, 0x49)?;
    io.phy_write32_mask(ADC_RST_CYCLE[p], B_DCIM_FR, 0x0)?;

    match bw {
        AdcBandwidth::Bw20Or40 => {
            io.phy_write32_mask(ADC_SAMPLE_TD[p], B_P0_CFCH_EN, 0x2)?;
            io.phy_write32_mask(ADC_SAMPLE_TD[p], B_P0_CFCH_BW0, 0x3)?;
            io.phy_write32_mask(ADC_OP5_BW_SEL[p], B_P0_CFCH_BW1, 0xf)?;
            io.phy_write32_mask(RCK_OFFSET[p], B_DRCK_MUL, 0x0)?;
            io.phy_write32_mask(R_RSTB_ASYNC, B_RSTB_ASYNC_BW80, 0)?;
            let rc = if rfe_type >= 51 { 0x2 } else { 0x3 };
            io.phy_write32_mask(ADC_RST_CYCLE[p], B_DCIM_RC, rc)?;
        }
        AdcBandwidth::Bw80 => {
            io.phy_write32_mask(ADC_SAMPLE_TD[p], B_P0_CFCH_EN, 0x2)?;
            io.phy_write32_mask(ADC_SAMPLE_TD[p], B_P0_CFCH_BW0, 0x2)?;
            io.phy_write32_mask(ADC_OP5_BW_SEL[p], B_P0_CFCH_BW1, 0x8)?;
            io.phy_write32_mask(RCK_OFFSET[p], B_DRCK_MUL, 0x0)?;
            io.phy_write32_mask(ADC_RST_CYCLE[p], B_DCIM_RC, 0x3)?;
            io.phy_write32_mask(R_RSTB_ASYNC, B_RSTB_ASYNC_BW80, 1)?;
        }
        AdcBandwidth::Bw160 => {
            io.phy_write32_mask(ADC_SAMPLE_TD[p], B_P0_CFCH_EN, 0x0)?;
            io.phy_write32_mask(ADC_SAMPLE_TD[p], B_P0_CFCH_BW0, 0x2)?;
            io.phy_write32_mask(ADC_OP5_BW_SEL[p], B_P0_CFCH_BW1, 0x4)?;
            io.phy_write32_mask(RCK_OFFSET[p], B_DRCK_MUL, 0x6)?;
            io.phy_write32_mask(ADC_RST_CYCLE[p], B_DCIM_RC, 0x3)?;
            io.phy_write32_mask(R_RSTB_ASYNC, B_RSTB_ASYNC_BW80, 2)?;
        }
    }
    Ok(())
}

/// `__rtw8852bx_ctrl_btg_bt_rx`: configure BB path-1 BTG antenna sharing.
pub fn ctrl_btg_bt_rx<I: Rtw89Io>(io: &mut I, enable: bool) -> Result<(), Error> {
    if enable {
        io.phy_write32_mask(R_PATH0_BAND_SEL_V1, B_PATH0_BT_SHARE_V1, 0x1)?;
        io.phy_write32_mask(R_PATH0_BAND_SEL_V1, B_PATH0_BTG_PATH_V1, 0x0)?;
        io.phy_write32_mask(R_PATH1_G_LNA6_OP1DB_V1, B_PATH1_G_LNA6_OP1DB_V1, 0x20)?;
        io.phy_write32_mask(
            R_PATH1_G_TIA0_LNA6_OP1DB_V1,
            B_PATH1_G_TIA0_LNA6_OP1DB_V1,
            0x30,
        )?;
        io.phy_write32_mask(R_PATH1_BAND_SEL_V1, B_PATH1_BT_SHARE_V1, 0x1)?;
        io.phy_write32_mask(R_PATH1_BAND_SEL_V1, B_PATH1_BTG_PATH_V1, 0x1)?;
        io.phy_write32_mask(R_PMAC_GNT, B_PMAC_GNT_P1, 0x0)?;
        io.phy_write32_mask(R_CHBW_MOD_V1, B_BT_SHARE, 0x1)?;
        io.phy_write32_mask(R_FC0_BW_V1, B_ANT_RX_BT_SEG0, 0x2)?;
        io.phy_write32_mask(R_BT_DYN_DC_EST_EN_V1, B_BT_DYN_DC_EST_EN_MSK, 0x1)?;
        io.phy_write32_mask(R_GNT_BT_WGT_EN, B_GNT_BT_WGT_EN, 0x1)?;
    } else {
        io.phy_write32_mask(R_PATH0_BAND_SEL_V1, B_PATH0_BT_SHARE_V1, 0x0)?;
        io.phy_write32_mask(R_PATH0_BAND_SEL_V1, B_PATH0_BTG_PATH_V1, 0x0)?;
        io.phy_write32_mask(R_PATH1_G_LNA6_OP1DB_V1, B_PATH1_G_LNA6_OP1DB_V1, 0x1a)?;
        io.phy_write32_mask(
            R_PATH1_G_TIA0_LNA6_OP1DB_V1,
            B_PATH1_G_TIA0_LNA6_OP1DB_V1,
            0x2a,
        )?;
        io.phy_write32_mask(R_PATH1_BAND_SEL_V1, B_PATH1_BT_SHARE_V1, 0x0)?;
        io.phy_write32_mask(R_PATH1_BAND_SEL_V1, B_PATH1_BTG_PATH_V1, 0x0)?;
        io.phy_write32_mask(R_PMAC_GNT, B_PMAC_GNT_P1, 0xc)?;
        io.phy_write32_mask(R_CHBW_MOD_V1, B_BT_SHARE, 0x0)?;
        io.phy_write32_mask(R_FC0_BW_V1, B_ANT_RX_BT_SEG0, 0x0)?;
        io.phy_write32_mask(R_BT_DYN_DC_EST_EN_V1, B_BT_DYN_DC_EST_EN_MSK, 0x1)?;
        io.phy_write32_mask(R_GNT_BT_WGT_EN, B_GNT_BT_WGT_EN, 0x0)?;
    }
    Ok(())
}

/// `__rtw8852bx_bb_cfg_txrx_path`: enable 2x2 (`RF_AB`) RX paths, RF-mode
/// state tables, MCS/NSS limits, and 2.4 GHz BTG RX path selection.
pub fn bb_cfg_txrx_path<I: Rtw89Io>(io: &mut I, band: Band) -> Result<(), Error> {
    io.phy_write32_mask(R_CHBW_MOD_V1, B_ANT_RX_SEG0, 3)?;
    io.phy_write32_mask(R_FC0_BW_V1, B_ANT_RX_1RCCA_SEG0, 3)?;
    io.phy_write32_mask(R_FC0_BW_V1, B_ANT_RX_1RCCA_SEG1, 3)?;
    io.phy_write32_mask(R_RXHT_MCS_LIMIT, B_RXHT_MCS_LIMIT, 1)?;
    io.phy_write32_mask(R_RXVHT_MCS_LIMIT, B_RXVHT_MCS_LIMIT, 1)?;
    io.phy_write32_mask(R_RXHE, B_RXHE_USER_MAX, 4)?;
    io.phy_write32_mask(R_RXHE, B_RXHE_MAX_NSS, 1)?;
    io.phy_write32_mask(R_RXHE, B_RXHETB_MAX_NSS, 1)?;

    ctrl_btg_bt_rx(io, band == Band::Band2G)?;

    let rst_mask1 = B_P1_TXPW_RSTB_MANON | B_P1_TXPW_RSTB_TSSI;
    io.phy_write32_mask(R_P1_TXPW_RSTB, rst_mask1, 1)?;
    io.phy_write32_mask(R_P1_TXPW_RSTB, rst_mask1, 3)?;

    io.phy_write32_mask(R_P0_RFMODE, B_P0_RFMODE_ORI_TXRX_FTM_TX, 0x0123_3312)?;
    io.phy_write32_mask(R_P0_RFMODE_FTM_RX, B_P0_RFMODE_FTM_RX, 0x333)?;
    io.phy_write32_mask(R_P1_RFMODE, B_P1_RFMODE_ORI_TXRX_FTM_TX, 0x0123_3312)?;
    io.phy_write32_mask(R_P1_RFMODE_FTM_RX, B_P1_RFMODE_FTM_RX, 0x333)?;

    io.phy_write32_mask(R_MAC_SEL, B_MAC_SEL_MOD, 0x0)?;
    Ok(())
}

/// `rtw8852bx_set_trx_mask`: write one RF TRX-mask LUT entry.
pub fn set_trx_mask<I: Rtw89Io>(io: &mut I, path: u8, group: u8, val: u32) -> Result<(), Error> {
    write_rf_v1(io, path, RR_LUTWE, RFREG_MASK, 0x20000)?;
    write_rf_v1(io, path, RR_LUTWA, RFREG_MASK, u32::from(group))?;
    write_rf_v1(io, path, RR_LUTWD0, RFREG_MASK, val)?;
    write_rf_v1(io, path, RR_LUTWE, RFREG_MASK, 0x0)?;
    Ok(())
}

/// RF portion of `__rtw8852bx_btc_init_cfg` for `RTL8852BT`: clear RF GNT
/// debug select and program shared/dedicated TRX masks including
/// `BTC_BT_RX_GROUP = 0x5df`.
pub fn btc_init_rf_trx_mask<I: Rtw89Io>(io: &mut I, shared_antenna: bool) -> Result<(), Error> {
    write_rf_v1(io, 0, RR_WLSEL, RFREG_MASK, 0x0)?;
    write_rf_v1(io, 1, RR_WLSEL, RFREG_MASK, 0x0)?;

    if shared_antenna {
        set_trx_mask(io, 0, BTC_BT_SS_GROUP, 0x5ff)?;
        set_trx_mask(io, 1, BTC_BT_SS_GROUP, 0x5ff)?;
        set_trx_mask(io, 0, BTC_BT_TX_GROUP, 0x5ff)?;
        set_trx_mask(io, 1, BTC_BT_TX_GROUP, 0x55f)?;
    } else {
        set_trx_mask(io, 0, BTC_BT_SS_GROUP, 0x5df)?;
        set_trx_mask(io, 1, BTC_BT_SS_GROUP, 0x5df)?;
        set_trx_mask(io, 0, BTC_BT_TX_GROUP, 0x5ff)?;
        set_trx_mask(io, 1, BTC_BT_TX_GROUP, 0x5ff)?;
    }
    set_trx_mask(io, 0, BTC_BT_RX_GROUP, 0x5df)?;
    set_trx_mask(io, 1, BTC_BT_RX_GROUP, 0x5df)?;
    Ok(())
}

// --- 2.4 GHz / 5 GHz 20 MHz channel tuning (MAC + BB + RF) ---

const SCO_BARKER_THRESHOLD: [u32; 14] = [
    0x1cfea, 0x1d0e1, 0x1d1d7, 0x1d2cd, 0x1d3c3, 0x1d4b9, 0x1d5b0, 0x1d6a6, 0x1d79c, 0x1d892,
    0x1d988, 0x1da7f, 0x1db75, 0x1ddc4,
];

const SCO_CCK_THRESHOLD: [u32; 14] = [
    0x27de3, 0x27f35, 0x28088, 0x281da, 0x2832d, 0x2847f, 0x285d2, 0x28724, 0x28877, 0x289c9,
    0x28b1c, 0x28c6e, 0x28dc1, 0x290ed,
];

const fn sco_mapping(central_ch: u8) -> u32 {
    match central_ch {
        1 => 109,
        2..=6 => 108,
        7..=10 => 107,
        11..=14 => 106,
        36 | 38 => 51,
        40..=58 => 50,
        60..=64 => 49,
        100 | 102 => 48,
        104..=126 => 47,
        128..=151 => 46,
        153..=177 => 45,
        _ => 0,
    }
}

struct GainRegEntry {
    gain_g: [u32; 2],
    gain_a: [u32; 2],
    mask: u32,
}

const BB_GAIN_LNA: [GainRegEntry; LNA_GAIN_NUM] = [
    GainRegEntry {
        gain_g: [0x4678, 0x475c],
        gain_a: [0x45dc, 0x4740],
        mask: 0x00ff_0000,
    },
    GainRegEntry {
        gain_g: [0x4678, 0x475c],
        gain_a: [0x45dc, 0x4740],
        mask: 0xff00_0000,
    },
    GainRegEntry {
        gain_g: [0x467c, 0x4760],
        gain_a: [0x4660, 0x4744],
        mask: 0x0000_00ff,
    },
    GainRegEntry {
        gain_g: [0x467c, 0x4760],
        gain_a: [0x4660, 0x4744],
        mask: 0x0000_ff00,
    },
    GainRegEntry {
        gain_g: [0x467c, 0x4760],
        gain_a: [0x4660, 0x4744],
        mask: 0x00ff_0000,
    },
    GainRegEntry {
        gain_g: [0x467c, 0x4760],
        gain_a: [0x4660, 0x4744],
        mask: 0xff00_0000,
    },
    GainRegEntry {
        gain_g: [0x4680, 0x4764],
        gain_a: [0x4664, 0x4748],
        mask: 0x0000_00ff,
    },
];

const BB_GAIN_TIA: [GainRegEntry; TIA_GAIN_NUM] = [
    GainRegEntry {
        gain_g: [0x4680, 0x4764],
        gain_a: [0x4664, 0x4748],
        mask: 0x00ff_0000,
    },
    GainRegEntry {
        gain_g: [0x4680, 0x4764],
        gain_a: [0x4664, 0x4748],
        mask: 0xff00_0000,
    },
];

fn set_gain_error<I: Rtw89Io>(
    io: &mut I,
    chan: Channel20,
    bb_gain: &BbGainTable,
    path: usize,
) -> Result<(), Error> {
    let gband = chan.bb_gain_band();
    let is_2g = chan.band == Band::Band2G;
    for (i, entry) in BB_GAIN_LNA.iter().enumerate() {
        let reg = if is_2g {
            entry.gain_g[path]
        } else {
            entry.gain_a[path]
        };
        let val = u32::from(bb_gain.lna_gain[gband][path][i] as u8);
        io.phy_write32_mask(reg, entry.mask, val)?;
    }
    for (i, entry) in BB_GAIN_TIA.iter().enumerate() {
        let reg = if is_2g {
            entry.gain_g[path]
        } else {
            entry.gain_a[path]
        };
        let val = u32::from(bb_gain.tia_gain[gband][path][i] as u8);
        io.phy_write32_mask(reg, entry.mask, val)?;
    }
    Ok(())
}

fn avg_s8_u8(a: i8, b: i8) -> u32 {
    (((i32::from(a) + i32::from(b)) >> 1) as u8).into()
}

fn set_rxsc_rpl_comp<I: Rtw89Io>(
    io: &mut I,
    chan: Channel20,
    bb_gain: &BbGainTable,
) -> Result<(), Error> {
    let b = chan.bb_gain_band();
    let rpl1 = (avg_s8_u8(bb_gain.rpl_ofst_20[b][0], bb_gain.rpl_ofst_20[b][1]) << 8)
        | (avg_s8_u8(bb_gain.rpl_ofst_40[b][0][0], bb_gain.rpl_ofst_40[b][1][0]) << 16)
        | (avg_s8_u8(bb_gain.rpl_ofst_40[b][0][1], bb_gain.rpl_ofst_40[b][1][1]) << 24);
    let rpl1_shifted = rpl1 >> B_P0_RPL1_SHIFT;
    io.phy_write32_mask(R_P0_RPL1, B_P0_RPL1_MASK, rpl1_shifted)?;
    io.phy_write32_mask(R_P1_RPL1, B_P0_RPL1_MASK, rpl1_shifted)?;

    let rpl2 = avg_s8_u8(bb_gain.rpl_ofst_40[b][0][2], bb_gain.rpl_ofst_40[b][1][2])
        | (avg_s8_u8(bb_gain.rpl_ofst_80[b][0][0], bb_gain.rpl_ofst_80[b][1][0]) << 8)
        | (avg_s8_u8(bb_gain.rpl_ofst_80[b][0][1], bb_gain.rpl_ofst_80[b][1][1]) << 16)
        | (avg_s8_u8(bb_gain.rpl_ofst_80[b][0][10], bb_gain.rpl_ofst_80[b][1][10]) << 24);
    io.phy_write32(R_P0_RPL2, rpl2)?;
    io.phy_write32(R_P1_RPL2, rpl2)?;

    let rpl3 = avg_s8_u8(bb_gain.rpl_ofst_80[b][0][2], bb_gain.rpl_ofst_80[b][1][2])
        | (avg_s8_u8(bb_gain.rpl_ofst_80[b][0][3], bb_gain.rpl_ofst_80[b][1][3]) << 8)
        | (avg_s8_u8(bb_gain.rpl_ofst_80[b][0][4], bb_gain.rpl_ofst_80[b][1][4]) << 16)
        | (avg_s8_u8(bb_gain.rpl_ofst_80[b][0][9], bb_gain.rpl_ofst_80[b][1][9]) << 24);
    io.phy_write32(R_P0_RPL3, rpl3)?;
    io.phy_write32(R_P1_RPL3, rpl3)?;
    Ok(())
}

/// `__rtw8852bx_set_channel_mac` for 20 MHz operation on CMAC0.
pub fn set_channel_mac_20mhz<I: Rtw89Io>(io: &mut I, chan: Channel20) -> Result<(), Error> {
    io.write8_clr(R_AX_WMAC_RFMOD, B_AX_WMAC_RFMOD_MASK)?;
    io.write32(R_AX_TX_SUB_CARRIER_VALUE, 0)?;

    if chan.channel > 14 {
        io.write8_clr(R_AX_TXRATE_CHK, B_AX_BAND_MODE)?;
        io.write8_set(
            R_AX_TXRATE_CHK,
            B_AX_CHECK_CCK_EN | B_AX_RTS_LIMIT_IN_OFDM6,
        )?;
    } else {
        io.write8_set(R_AX_TXRATE_CHK, B_AX_BAND_MODE)?;
        io.write8_clr(
            R_AX_TXRATE_CHK,
            B_AX_CHECK_CCK_EN | B_AX_RTS_LIMIT_IN_OFDM6,
        )?;
    }
    Ok(())
}

/// `__rtw8852bx_set_channel_bb` for 20 MHz operation on `RTL8852BT`.
pub fn set_channel_bb_20mhz<I: Rtw89Io>(
    io: &mut I,
    chan: Channel20,
    bb_gain: &BbGainTable,
) -> Result<(), Error> {
    let is_2g = chan.band == Band::Band2G;
    if is_2g {
        let idx = usize::from(chan.channel - 1);
        io.phy_write32_mask(R_RXSCOBC, B_RXSCOBC_TH, SCO_BARKER_THRESHOLD[idx])?;
        io.phy_write32_mask(R_RXSCOCCK, B_RXSCOCCK_TH, SCO_CCK_THRESHOLD[idx])?;
    }

    // rtw8852bx_ctrl_ch
    let band_sel = u32::from(is_2g);
    io.phy_write32_mask(R_PATH0_BAND_SEL_V1, B_PATH0_BAND_SEL_MSK_V1, band_sel)?;
    io.phy_write32_mask(R_PATH1_BAND_SEL_V1, B_PATH1_BAND_SEL_MSK_V1, band_sel)?;
    io.phy_write32_mask(R_FC0_BW_V1, B_FC0_BW_INV, sco_mapping(chan.channel))?;

    let txfir: [(u32, u32); 8] = if chan.channel == 14 {
        [
            (R_TXFIR0, 0x3b_13ff),
            (R_TXFIR2, 0x1c_42de),
            (R_TXFIR4, 0xfd_b0ad),
            (R_TXFIR6, 0xf6_0f6e),
            (R_TXFIR8, 0xfd_8f92),
            (R_TXFIRA, 0x02_d011),
            (R_TXFIRC, 0x01_c02c),
            (R_TXFIRE, 0xff_f00a),
        ]
    } else {
        [
            (R_TXFIR0, 0x3d_23ff),
            (R_TXFIR2, 0x29_b354),
            (R_TXFIR4, 0x0f_c1c8),
            (R_TXFIR6, 0xfd_b053),
            (R_TXFIR8, 0xf8_6f9a),
            (R_TXFIRA, 0xfa_ef92),
            (R_TXFIRC, 0xfe_5fcc),
            (R_TXFIRE, 0xff_dff5),
        ]
    };
    for (reg, val) in txfir {
        io.phy_write32_mask(reg, B_TXFIR_MASK, val)?;
    }

    set_gain_error(io, chan, bb_gain, 0)?;
    set_gain_error(io, chan, bb_gain, 1)?;
    set_rxsc_rpl_comp(io, chan, bb_gain)?;

    // rtw8852bx_ctrl_bw (20 MHz, including RTL8852BT NRBW_EN_V1 = 1)
    io.phy_write32_mask(R_FC0_BW_V1, B_FC0_BW_SET, 0x0)?;
    io.phy_write32_mask(R_CHBW_MOD_V1, B_CHBW_MOD_SBW, 0x0)?;
    io.phy_write32_mask(R_CHBW_MOD_V1, B_CHBW_MOD_PRICH, 0x0)?;
    io.phy_write32_mask(R_P0_RFMODE_ORI_RX, B_P0_RFMODE_ORI_RX_ALL, 0x333)?;
    io.phy_write32_mask(R_P1_RFMODE_ORI_RX, B_P1_RFMODE_ORI_RX_ALL, 0x333)?;
    io.phy_write32_mask(R_PATH0_BAND_SEL_V1, B_PATH0_BAND_NRBW_EN_V1, 0x1)?;
    io.phy_write32_mask(R_PATH1_BAND_SEL_V1, B_PATH1_BAND_NRBW_EN_V1, 0x1)?;

    // rtw8852bx_ctrl_cck_en
    io.phy_write32_mask(R_UPD_CLK_ADC, B_ENABLE_CCK, u32::from(is_2g))?;
    io.phy_write32_mask(R_RXCCA, B_RXCCA_DIS, u32::from(!is_2g))?;

    // rtw8852bt_set_csi_tone_idx (5 GHz 5760 MHz spur channels 151/153/155/163)
    if chan.band == Band::Band5G && matches!(chan.channel, 151 | 153 | 155 | 163) {
        let freq_diff = (5760i64 - i64::from(chan.freq_mhz)) * 1_000_000;
        let csi_idx = if freq_diff >= 0 {
            ((freq_diff + CARRIER_SPACING_78_125 / 2) / CARRIER_SPACING_78_125) as i32
        } else {
            ((freq_diff - CARRIER_SPACING_78_125 / 2) / CARRIER_SPACING_78_125) as i32
        };
        let tone_idx = csi_idx.rem_euclid(MAX_TONE_NUM) as u32;
        io.phy_write32_mask(R_SEG0CSI_V1, B_SEG0CSI_IDX, tone_idx)?;
        io.phy_write32_mask(R_SEG0CSI_EN_V1, B_SEG0CSI_EN, 1)?;
    } else {
        io.phy_write32_mask(R_SEG0CSI_EN_V1, B_SEG0CSI_EN, 0)?;
    }

    // Channel index + disable 5M mask (20 MHz) + async BB reset.
    io.phy_write32_mask(R_MAC_PIN_SEL, B_CH_IDX_SEG0, u32::from(chan.encoded_idx()))?;
    io.phy_write32_mask(R_PATH0_5MDET_V1, B_PATH0_5MDET_EN, 0x0)?;
    io.phy_write32_mask(R_PATH1_5MDET_V1, B_PATH1_5MDET_EN, 0x0)?;
    io.phy_write32_mask(R_ASSIGN_SBD_OPT_V1, B_ASSIGN_SBD_OPT_EN_V1, 0x0)?;
    bb_reset_all(io)?;
    Ok(())
}

fn set_s0_arfc18<I: Rtw89Io>(io: &mut I, val: u32) -> Result<bool, Error> {
    write_rf_v1(io, 0, RR_LCK_TRG, RR_LCK_TRGSEL, 0x1)?;
    write_rf_v1(io, 0, RR_CFGCH, RFREG_MASK, val)?;
    let mut locked = false;
    for attempt in 0..=1_000 {
        if read_rf_v1(io, 0, RR_LPF, RR_LPF_BUSY)? == 0 {
            locked = true;
            break;
        }
        if attempt < 1_000 {
            io.delay_us(1);
        }
    }
    write_rf_v1(io, 0, RR_LCK_TRG, RR_LCK_TRGSEL, 0x0)?;
    Ok(!locked)
}

fn lck_check<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    if read_rf_v1(io, 0, RR_SYNFB, RR_SYNFB_LK)? == 0 {
        write_rf_v1(io, 0, RR_MMD, RR_MMD_RST_EN, 0x1)?;
        write_rf_v1(io, 0, RR_MMD, RR_MMD_RST_SYN, 0x0)?;
        write_rf_v1(io, 0, RR_MMD, RR_MMD_RST_SYN, 0x1)?;
        write_rf_v1(io, 0, RR_MMD, RR_MMD_RST_EN, 0x0)?;
    }
    io.delay_us(10);

    if read_rf_v1(io, 0, RR_SYNFB, RR_SYNFB_LK)? == 0 {
        write_rf_v1(io, 0, RR_LCK_TRG, RR_LCK_TRGSEL, 0x1)?;
        let cur = read_rf_v1(io, 0, RR_CFGCH, RFREG_MASK)?;
        let _ = set_s0_arfc18(io, cur)?;
        write_rf_v1(io, 0, RR_LCK_TRG, RR_LCK_TRGSEL, 0x0)?;
    }

    if read_rf_v1(io, 0, RR_SYNFB, RR_SYNFB_LK)? == 0 {
        let pow = read_rf_v1(io, 0, RR_POW, RFREG_MASK)?;
        write_rf_v1(io, 0, RR_POW, RFREG_MASK, pow)?;
        let sx = read_rf_v1(io, 0, RR_SX, RFREG_MASK)?;
        write_rf_v1(io, 0, RR_SX, RFREG_MASK, sx)?;

        write_rf_v1(io, 0, RR_SYNLUT, RR_SYNLUT_MOD, 0x1)?;
        write_rf_v1(io, 0, RR_POW, RR_POW_SYN, 0x0)?;
        write_rf_v1(io, 0, RR_POW, RR_POW_SYN, 0x3)?;
        write_rf_v1(io, 0, RR_SYNLUT, RR_SYNLUT_MOD, 0x0)?;

        write_rf_v1(io, 0, RR_LCK_TRG, RR_LCK_TRGSEL, 0x1)?;
        let cur = read_rf_v1(io, 0, RR_CFGCH, RFREG_MASK)?;
        let _ = set_s0_arfc18(io, cur)?;
        write_rf_v1(io, 0, RR_LCK_TRG, RR_LCK_TRGSEL, 0x0)?;
    }
    Ok(())
}

fn rf_ch_setting<I: Rtw89Io>(io: &mut I, path: u8, chan: Channel20, dav: bool) -> Result<(), Error> {
    let reg18_addr = if dav { RR_CFGCH } else { RR_CFGCH_V1 };
    let mut rf18 = read_rf_v1(io, path, reg18_addr, RFREG_MASK)?;
    rf18 &= !(RR_CFGCH_BAND1
        | RR_CFGCH_POW_LCK
        | RR_CFGCH_TRX_AH
        | RR_CFGCH_BCN
        | RR_CFGCH_BAND0
        | RR_CFGCH_CH);
    rf18 = replace_bits32(rf18, RR_CFGCH_CH, u32::from(chan.channel));
    if chan.band == Band::Band5G {
        rf18 = replace_bits32(rf18, RR_CFGCH_BAND1, CFGCH_BAND1_5G);
        rf18 = replace_bits32(rf18, RR_CFGCH_BAND0, CFGCH_BAND0_5G);
    }
    rf18 &= !(RR_CFGCH_POW_LCK | RR_CFGCH_TRX_AH | RR_CFGCH_BCN | RR_CFGCH_BW2);
    rf18 |= RR_CFGCH_BW2;
    rf18 &= RFREG_MASK;

    if path == 0 && dav {
        let bak = read_rf_v1(io, 0, RR_LDO, RFREG_MASK)?;
        write_rf_v1(io, 0, RR_LDO, RR_LDO_SEL, 0x1)?;
        let timeout = set_s0_arfc18(io, rf18)?;
        write_rf_v1(io, 0, RR_LDO, RFREG_MASK, bak)?;
        if !timeout {
            lck_check(io)?;
        }
    } else {
        write_rf_v1(io, path, reg18_addr, RFREG_MASK, rf18)?;
    }

    write_rf_v1(io, path, RR_LCKST, RR_LCKST_BIN, 0)?;
    write_rf_v1(io, path, RR_LCKST, RR_LCKST_BIN, 1)?;
    Ok(())
}

fn rf_bw_setting_20mhz<I: Rtw89Io>(io: &mut I, path: u8, dav: bool) -> Result<(), Error> {
    let reg18_addr = if dav { RR_CFGCH } else { RR_CFGCH_V1 };
    let mut rf18 = read_rf_v1(io, path, reg18_addr, RFREG_MASK)?;
    rf18 = replace_bits32(rf18, RR_CFGCH_BW, CFGCH_BW_20M);
    rf18 &= !(RR_CFGCH_POW_LCK | RR_CFGCH_TRX_AH | RR_CFGCH_BCN | RR_CFGCH_BW2);
    rf18 |= RR_CFGCH_BW2;
    rf18 &= RFREG_MASK;
    write_rf_v1(io, path, reg18_addr, RFREG_MASK, rf18)
}

/// `rtw8852bt_set_channel_rf` for 20 MHz on both RF paths (DAV + DDV + RXBB).
pub fn set_channel_rf_20mhz<I: Rtw89Io>(io: &mut I, chan: Channel20) -> Result<(), Error> {
    rf_ch_setting(io, 0, chan, true)?;
    rf_ch_setting(io, 1, chan, true)?;
    rf_ch_setting(io, 0, chan, false)?;
    rf_ch_setting(io, 1, chan, false)?;

    rf_bw_setting_20mhz(io, 0, true)?;
    rf_bw_setting_20mhz(io, 1, true)?;
    rf_bw_setting_20mhz(io, 0, false)?;
    rf_bw_setting_20mhz(io, 1, false)?;

    for path in 0..RF_PATH_NUM as u8 {
        write_rf_v1(io, path, RR_LUTWE2, RR_LUTWE2_RTXBW, 0x1)?;
        write_rf_v1(io, path, RR_LUTWA, RR_LUTWA_M2, 0x12)?;
        write_rf_v1(io, path, RR_LUTWD0, RR_LUTWD0_LB, 0x1b)?;
        write_rf_v1(io, path, RR_LUTWE2, RR_LUTWE2_RTXBW, 0x0)?;
    }
    Ok(())
}

/// Full RTL8852BE-VT 20 MHz channel switch (`rtw8852bt_set_channel_help` +
/// MAC + BB + RF + path BTG update).
pub fn set_channel_20mhz<I: Rtw89Io>(
    io: &mut I,
    chan: Channel20,
    bb_gain: &BbGainTable,
    rfe_type: u8,
) -> Result<(), Error> {
    let saved_tx_en = mac::stop_sch_tx(io)?;
    mac::cfg_ppdu_status(io, false)?;
    adc_en(io, false)?;
    io.delay_us(40);
    bb_reset_en(io, chan.band, false)?;

    let res = (|| -> Result<(), Error> {
        set_channel_mac_20mhz(io, chan)?;
        set_channel_bb_20mhz(io, chan, bb_gain)?;
        adc_cfg(io, AdcBandwidth::Bw20Or40, 0, rfe_type)?;
        adc_cfg(io, AdcBandwidth::Bw20Or40, 1, rfe_type)?;
        set_channel_rf_20mhz(io, chan)?;
        ctrl_btg_bt_rx(io, chan.band == Band::Band2G)?;
        Ok(())
    })();

    // Always restore PPDU status, ADC, BB reset, and scheduler TX even on error.
    let _ = mac::cfg_ppdu_status(io, true);
    let _ = adc_en(io, true);
    let _ = bb_reset_en(io, chan.band, true);
    let _ = mac::resume_sch_tx(io, saved_tx_en);
    res
}

// --- Conservative open-loop regulatory-capped TX power ---

/// `__rtw8852bx_init_txpwr_unit`: initialize MAC TX power control registers and
/// zero UL-TB power offsets on CMAC0.
pub fn init_txpwr_unit<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    io.write32(R_AX_PWR_UL_CTRL2, 0x0776_3333)?;
    io.write32(R_AX_PWR_COEXT_CTRL, 0x01eb_f000)?;
    io.write32(R_AX_PWR_UL_CTRL0, 0x0002_f8ff)?;

    io.write32_set(R_AX_PWR_UL_TB_CTRL, B_AX_PWR_UL_TB_CTRL_EN)?;
    io.write32_mask(R_AX_PWR_UL_TB_1T, B_AX_PWR_UL_TB_1T_MASK, 0)?;
    // 2T UL-TB offset is max(0 - 3, -16) = -3 in 5-bit two's complement (0x1d).
    io.write32_mask(R_AX_PWR_UL_TB_2T, B_AX_PWR_UL_TB_2T_MASK, (-3i8 as u8 & 0x1f).into())?;
    Ok(())
}

fn cal_txpwr_ref(ref_val: i16, pwr_ofst_decrease: u16) -> u32 {
    const TSSI_16DBM_CW: i16 = 0x12c;
    const BASE_CW_0DB: i16 = 0x27;

    let pwr_s10_3 = (ref_val << 1) + (BASE_CW_0DB << 3) - (pwr_ofst_decrease as i16);
    let bb_pwr_cw = (pwr_s10_3 as u16) & 0x7;
    let rf_pwr_cw = (((pwr_s10_3 as u16) >> 3) & 0x3f).clamp(15, 63);
    let pwr_cw = u32::from((rf_pwr_cw << 3) | bb_pwr_cw);
    let tssi_ofst_cw = ((TSSI_16DBM_CW + (ref_val << 1) - (16 << 3)) - (pwr_ofst_decrease as i16))
        as u16 as u32;

    replace_bits32(0, B_DPD_TSSI_CW, tssi_ofst_cw)
        | replace_bits32(0, B_DPD_PWR_CW, pwr_cw)
        | replace_bits32(0, B_DPD_REF, ref_val as u16 as u32)
}

/// `__rtw8852bx_set_txpwr_ctrl` (`rtw8852bx_set_txpwr_ref(0)`): program
/// open-loop BB TX power reference words on both paths for OFDM and CCK.
pub fn set_txpwr_ctrl<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    io.write32_mask(R_AX_PWR_RATE_CTRL, B_AX_PWR_REF, 0)?;
    let mask = B_DPD_TSSI_CW | B_DPD_PWR_CW | B_DPD_REF;
    let ref_word = cal_txpwr_ref(0, 0);
    for base in [R_P0_TXPWR_REF_BASE, R_P1_TXPWR_REF_BASE] {
        io.phy_write32_mask(base + 0x4, mask, ref_word)?;
        io.phy_write32_mask(base + 0x8, mask, ref_word)?;
    }
    Ok(())
}

/// Pack 4 signed MAC half-dBm values into one little-endian 32-bit MAC TXPWR register word.
fn pack_s8x4(v: [i8; 4]) -> u32 {
    u32::from_le_bytes([v[0] as u8, v[1] as u8, v[2] as u8, v[3] as u8])
}

/// Program conservative open-loop regulatory-capped TX power tables
/// (`R_AX_PWR_BY_RATE`, `R_AX_PWR_RATE_OFST_CTRL`, `R_AX_PWR_LMT`, and
/// `R_AX_PWR_RU_LMT`) for `chan`, clamping every rate to at most
/// `max_eirp_dbm.clamp(0, MAX_OPEN_LOOP_EIRP_DBM)`.
pub fn set_txpwr_open_loop<I: Rtw89Io>(
    io: &mut I,
    chan: Channel20,
    byrate: &TxPwrByRate,
    max_eirp_dbm: i8,
) -> Result<(), Error> {
    let capped_dbm = max_eirp_dbm.clamp(0, MAX_OPEN_LOOP_EIRP_DBM);
    let max_qdbm = capped_dbm.saturating_mul(4);
    // AX chips convert RF quarter-dBm (`factor = 2`) to MAC half-dBm (`factor = 1`) via `>> 1`.
    let max_mac_hdbm = max_qdbm >> 1;

    let band_idx = chan.band as usize;
    let band_tbl = &byrate.bands[band_idx];
    let cck_tbl = &byrate.bands[Band::Band2G as usize].cck;

    let to_mac = |qdbm: i8| -> i8 { qdbm.min(max_qdbm) >> 1 };

    // Exact `rtw89_phy_set_txpwr_byrate_ax` dword order:
    // nss=0: CCK[4], OFDM[8], MCS0[12], HEDCM0[4] (7 dwords)
    // nss=1: MCS1[12], HEDCM1[4] (4 dwords)
    // Total = 11 dwords (`0xd2c0..=0xd2e8`).
    let mut addr = R_AX_PWR_BY_RATE;
    let mut write_slice = |io: &mut I, slice: &[i8]| -> Result<(), Error> {
        for chunk in slice.chunks_exact(4) {
            let word = pack_s8x4([
                to_mac(chunk[0]),
                to_mac(chunk[1]),
                to_mac(chunk[2]),
                to_mac(chunk[3]),
            ]);
            io.write32(addr, word)?;
            addr += 4;
        }
        Ok(())
    };

    write_slice(io, cck_tbl)?;
    write_slice(io, &band_tbl.ofdm)?;
    write_slice(io, &band_tbl.mcs[0])?;
    write_slice(io, &band_tbl.hedcm[0])?;
    write_slice(io, &band_tbl.mcs[1])?;
    write_slice(io, &band_tbl.hedcm[1])?;

    // `rtw89_phy_set_txpwr_offset_ax`: 5 4-bit nibbles in bits [19:0].
    let mut ofst_val = 0u32;
    for (idx, &raw) in band_tbl.offset.iter().enumerate() {
        let nibble = u32::from(((raw >> 1) as u8) & 0x0f);
        ofst_val |= nibble << (idx * 4);
    }
    io.write32_mask(R_AX_PWR_RATE_OFST_CTRL, 0x000f_ffff, ofst_val)?;

    // Regulatory ceiling across all non-RU (`2 * 40 B`) and RU (`2 * 24 B`) limit slots.
    let lmt_word = pack_s8x4([max_mac_hdbm; 4]);
    let mut lmt_addr = R_AX_PWR_LMT;
    for _ in 0..(RF_PATH_NUM * TXPWR_LMT_PAGE_SIZE_AX / 4) {
        io.write32(lmt_addr, lmt_word)?;
        lmt_addr += 4;
    }
    let mut ru_addr = R_AX_PWR_RU_LMT;
    for _ in 0..(RF_PATH_NUM * TXPWR_LMT_RU_PAGE_SIZE_AX / 4) {
        io.write32(ru_addr, lmt_word)?;
        ru_addr += 4;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wifi::realtek::rtw89::io::tests::MockIo;
    use alloc::vec;

    fn encode_reg2(pairs: &[(u32, u32)]) -> Vec<u8> {
        let mut out = Vec::with_capacity(pairs.len() * 8);
        for &(a, d) in pairs {
            out.extend_from_slice(&a.to_le_bytes());
            out.extend_from_slice(&d.to_le_bytes());
        }
        out
    }

    #[test]
    fn headline_and_branching_table_interpreter_selects_matching_rfe_branch() {
        let payload = encode_reg2(&[
            // Headlines: (rfe=0, cv=0) and (rfe=2, cv=1)
            ((PHY_HEADLINE_VALID << 28) | 0x00_0000, 0),
            ((PHY_HEADLINE_VALID << 28) | 0x02_0001, 0),
            // Unconditional write before branch
            (0x0010, 0x1111),
            // IF rfe=0, cv=0 -> CHECK -> write 0x0020 = 0xaaaa
            ((PHY_COND_BRANCH_IF << 28) | 0x00_0000, 0),
            (PHY_COND_CHECK << 28, 0),
            (0x0020, 0xaaaa),
            // ELIF rfe=2, cv=1 -> CHECK -> write 0x0020 = 0xbbbb
            ((PHY_COND_BRANCH_ELIF << 28) | 0x02_0001, 0),
            (PHY_COND_CHECK << 28, 0),
            (0x0020, 0xbbbb),
            // END
            (PHY_COND_BRANCH_END << 28, 0),
            // Bypass entry must be skipped
            (0x0030, BYPASS_CR_DATA),
        ]);

        let mut io = MockIo::new();
        init_bb_reg(&mut io, &payload, 2, 1).unwrap();
        assert_eq!(io.phy_read32(0x0010), Ok(0x1111));
        assert_eq!(io.phy_read32(0x0020), Ok(0xbbbb));
        assert_eq!(io.phy_read32(0x0030), Ok(0));
    }

    #[test]
    fn rf_v1_routes_ddie_direct_pi_and_adie_swsi_with_bitmask() {
        let mut io = MockIo::new();

        // D-die write/read on path B (`0x10000` bit set -> `RF_BASE_ADDR[1] + (0x18 << 2)`).
        write_rf_v1(&mut io, 1, RR_CFGCH_V1, RFREG_MASK, 0x1_2345).unwrap();
        assert_eq!(
            io.phy_read32(RF_BASE_ADDR[1] + (0x18 << 2)),
            Ok(0x1_2345)
        );
        assert_eq!(
            read_rf_v1(&mut io, 1, RR_CFGCH_V1, RR_CFGCH_CH),
            Ok(0x45)
        );

        // A-die SWSI full write followed by partial masked update on path A.
        write_rf_v1(&mut io, 0, RR_CFGCH, RFREG_MASK, 0x0_0f06).unwrap();
        write_rf_v1(&mut io, 0, RR_CFGCH, RR_CFGCH_CH, 0x0b).unwrap();
        assert_eq!(read_rf_v1(&mut io, 0, RR_CFGCH, RFREG_MASK), Ok(0x0_0f0b));
    }

    #[test]
    fn channel_20mhz_and_open_loop_txpwr_program_2g_and_5g_with_regulatory_cap() {
        let mut io = MockIo::new();
        io.write32(R_AX_CMAC_FUNC_EN, B_AX_CMAC_EN).unwrap();
        let gain_payload = encode_reg2(&[
            // cfg_type=0 (gain error), gain_band=0 (2G), path=0, type=0 (LNA 0..3)
            (0x0000_0000, 0x0403_0201),
            // cfg_type=1 (rpl_ofst), gain_band=0 (2G), path=0, bw=0 (20M)
            (0x0100_0000, 0x0000_000a),
            // cfg_type=1 (rpl_ofst), gain_band=0 (2G), path=1, bw=0 (20M)
            (0x0100_0100, 0x0000_000c),
        ]);
        let bb_gain = BbGainTable::from_element(&gain_payload, 0, 0).unwrap();
        assert_eq!(bb_gain.lna_gain[0][0][0..4], [1, 2, 3, 4]);
        assert_eq!(bb_gain.rpl_ofst_20[0], [10, 12]);

        let ch6 = Channel20::from_channel(6).unwrap();
        assert_eq!(ch6.freq_mhz, 2437);
        assert_eq!(ch6.encoded_idx(), 6);
        set_channel_20mhz(&mut io, ch6, &bb_gain, 0).unwrap();
        assert_eq!(io.phy_read32_mask(R_PATH0_BAND_SEL_V1, B_PATH0_BAND_SEL_MSK_V1), Ok(1));
        assert_eq!(io.phy_read32_mask(R_PATH0_BAND_SEL_V1, B_PATH0_BAND_NRBW_EN_V1), Ok(1));
        assert_eq!(read_rf_v1(&mut io, 0, RR_CFGCH, RR_CFGCH_CH), Ok(6));
        assert_eq!(read_rf_v1(&mut io, 1, RR_CFGCH_V1, RR_CFGCH_CH), Ok(6));

        let ch153 = Channel20::from_channel(153).unwrap();
        assert_eq!(ch153.freq_mhz, 5765);
        assert_eq!(ch153.encoded_idx(), (5 << 4) | 2);
        set_channel_20mhz(&mut io, ch153, &bb_gain, 0).unwrap();
        assert_eq!(io.phy_read32_mask(R_PATH0_BAND_SEL_V1, B_PATH0_BAND_SEL_MSK_V1), Ok(0));
        assert_eq!(io.phy_read32_mask(R_SEG0CSI_EN_V1, B_SEG0CSI_EN), Ok(1));
        assert_eq!(io.phy_read32_mask(R_SEG0CSI_V1, B_SEG0CSI_IDX), Ok(1984));

        // TX power by-rate with 24 dBm (96 quarter-dBm) entry must clamp to 17 dBm (34 half-dBm).
        let mut byr_payload = vec![0u8; 9];
        byr_payload[0] = 0; // 2G
        byr_payload[1] = 0; // 1SS
        byr_payload[2] = 0; // CCK
        byr_payload[3] = 0; // shf
        byr_payload[4] = 4; // len
        byr_payload[5..9].copy_from_slice(&[96, 96, 60, 48]);
        let elem = FirmwareElement {
            id: 9,
            version: [0, 9, 0, 0],
            private: [0, 0, 0, 9, 1, 0, 0, 0],
            payload: &byr_payload,
        };
        let byrate = TxPwrByRate::from_elements(&[elem], 0).unwrap();
        init_txpwr_unit(&mut io).unwrap();
        set_txpwr_ctrl(&mut io).unwrap();
        set_txpwr_open_loop(&mut io, ch6, &byrate, 17).unwrap();

        // 17 dBm -> 68 quarter-dBm -> 34 half-dBm; 60 -> 30; 48 -> 24.
        assert_eq!(
            io.read32(R_AX_PWR_BY_RATE),
            Ok(u32::from_le_bytes([34, 34, 30, 24]))
        );
        assert_eq!(
            io.read32(R_AX_PWR_LMT),
            Ok(u32::from_le_bytes([34, 34, 34, 34]))
        );
        assert_eq!(
            io.read32(R_AX_PWR_RU_LMT),
            Ok(u32::from_le_bytes([34, 34, 34, 34]))
        );
    }
}
