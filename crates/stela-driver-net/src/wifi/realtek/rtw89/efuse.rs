// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2024 Realtek Corporation
//! AX DDV/DAV physical eFuse dump, logical map decode, phycap `power_k`
//! validation, and `rtw8852be_efuse_parsing` for RTL8852BE-VT (`PCI 10EC:B520`),
//! adapted from Linux `v6.14` `rtw89/{efuse.c,rtw8852bt.c,rtw8852b_common.c}`.
use super::{
    io::{Error as IoError, Rtw89Io, replace_bits32},
    registers::*,
};
use crate::Mac;
use alloc::{vec, vec::Vec};

/// `rtw8852bt_chip_info` eFuse and phycap geometry.
pub const PHYSICAL_EFUSE_SIZE: usize = 1216;
pub const LOGICAL_EFUSE_SIZE: usize = 2048;
pub const SEC_CTRL_EFUSE_SIZE: usize = 4;
pub const DAV_PHY_EFUSE_SIZE: usize = 96;
pub const DAV_LOG_EFUSE_SIZE: usize = 16;
pub const PHYCAP_ADDR: u32 = 0x580;
pub const PHYCAP_SIZE: usize = 128;

/// `EFUSE_EXTERNALPN_ADDR_AX`: 2-byte MSS secure-boot fuse window.
pub const SECURE_BOOT_FUSE_ADDR: u32 = 0x5ec;

/// `PWR_K_CHK_OFFSET` and `PWR_K_CHK_VALUE` in `rtw8852bx_phycap_parsing_power_cal`.
const PWR_K_CHK_OFFSET: usize = 0x5e9 - PHYCAP_ADDR as usize;
const PWR_K_CHK_VALUE: u8 = 0xaa;

/// Verified byte offsets inside `struct rtw8852bx_efuse`.
const OFFSET_XTAL_K: usize = 0x2b9;
const OFFSET_RFE_TYPE: usize = 0x2ca;
const OFFSET_COUNTRY_CODE: usize = 0x2cb;
const OFFSET_PATH_A_THERM: usize = 0x2d0;
const OFFSET_PATH_B_THERM: usize = 0x2d1;
const OFFSET_PCIE_MAC_ADDR: usize = 0x400;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Error {
    Io(IoError),
    MalformedLogicalMap,
    InvalidMac([u8; 6]),
}

impl From<IoError> for Error {
    fn from(error: IoError) -> Self {
        Self::Io(error)
    }
}

/// Decoded factory identity and calibration fields from RTL8852BE-VT eFuse & phycap.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Efuse {
    pub mac: Mac,
    pub rfe_type: u8,
    pub country_code: [u8; 2],
    pub xtal_k: u8,
    pub path_a_therm: u8,
    pub path_b_therm: u8,
    pub autoload_valid: bool,
    pub power_k_valid: bool,
    pub dav_logical: [u8; DAV_LOG_EFUSE_SIZE],
}

/// `rtw89_enable_efuse_pwr_cut_ddv` for RTL8852BT.
fn enable_efuse_pwr_cut_ddv<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    io.write8_set(R_AX_PMC_DBG_CTRL2, B_AX_SYSON_DIS_PMCR_AX_WRMSK as u8)?;
    io.write16_set(R_AX_SYS_ISO_CTRL, B_AX_PWC_EV2EF_B14 as u16)?;
    io.delay_us(1_000);
    io.write16_set(R_AX_SYS_ISO_CTRL, B_AX_PWC_EV2EF_B15 as u16)?;
    io.write16_clr(R_AX_SYS_ISO_CTRL, B_AX_ISO_EB2CORE as u16)?;
    Ok(())
}

/// `rtw89_disable_efuse_pwr_cut_ddv` for RTL8852BT.
fn disable_efuse_pwr_cut_ddv<I: Rtw89Io>(io: &mut I) -> Result<(), Error> {
    io.write16_set(R_AX_SYS_ISO_CTRL, B_AX_ISO_EB2CORE as u16)?;
    io.write16_clr(R_AX_SYS_ISO_CTRL, B_AX_PWC_EV2EF_B15 as u16)?;
    io.delay_us(1_000);
    io.write16_clr(R_AX_SYS_ISO_CTRL, B_AX_PWC_EV2EF_B14 as u16)?;
    io.write8_clr(R_AX_PMC_DBG_CTRL2, B_AX_SYSON_DIS_PMCR_AX_WRMSK as u8)?;
    Ok(())
}

/// `rtw89_dump_physical_efuse_map_ddv`: dump `count` physical DDV eFuse bytes
/// starting at `start_addr`.
pub fn dump_physical_ddv<I: Rtw89Io>(
    io: &mut I,
    start_addr: u32,
    count: usize,
) -> Result<Vec<u8>, Error> {
    let mut out = Vec::with_capacity(count);
    enable_efuse_pwr_cut_ddv(io)?;
    let read_result = (|| -> Result<(), Error> {
        for offset in 0..count {
            let addr = start_addr + offset as u32;
            let ctrl = replace_bits32(0, B_AX_EF_ADDR_MASK, addr) & !B_AX_EF_RDY;
            io.write32(R_AX_EFUSE_CTRL, ctrl)?;
            let word = io.poll32(R_AX_EFUSE_CTRL, B_AX_EF_RDY, 1, 1_000_000, |v| {
                v & B_AX_EF_RDY != 0
            })?;
            out.push((word & 0xff) as u8);
        }
        Ok(())
    })();
    let disable_result = disable_efuse_pwr_cut_ddv(io);
    read_result?;
    disable_result?;
    Ok(out)
}

/// `rtw89_dump_physical_efuse_map_dav`: dump `count` physical DAV eFuse bytes
/// via indirect `XTAL_SI`.
pub fn dump_physical_dav<I: Rtw89Io>(
    io: &mut I,
    start_addr: u32,
    count: usize,
) -> Result<Vec<u8>, Error> {
    let mut out = Vec::with_capacity(count);
    for offset in 0..count {
        let addr = start_addr + offset as u32;
        io.xtal_si_write(XTAL_SI_CTRL, 0x40, 0xff)?;
        io.xtal_si_write(XTAL_SI_LOW_ADDR, (addr & 0xff) as u8, XTAL_SI_LOW_ADDR_MASK)?;
        io.xtal_si_write(
            XTAL_SI_CTRL,
            ((addr >> 8) & 0xff) as u8,
            XTAL_SI_HIGH_ADDR_MASK,
        )?;
        io.xtal_si_write(XTAL_SI_CTRL, 0, XTAL_SI_MODE_SEL_MASK)?;

        let mut ready = false;
        for attempt in 0..=10_000 {
            let status = io.xtal_si_read(XTAL_SI_CTRL)?;
            if status & XTAL_SI_RDY != 0 {
                ready = true;
                break;
            }
            if attempt < 10_000 {
                io.delay_us(1);
            }
        }
        if !ready {
            return Err(Error::Io(IoError::XtalSiTimeout {
                offset: XTAL_SI_CTRL,
            }));
        }
        out.push(io.xtal_si_read(XTAL_SI_READ_VAL)?);
    }
    Ok(out)
}

/// `rtw89_dump_logical_efuse_map`: decode 2-byte AX eFuse headers into a
/// `0xff`-initialized logical map, with explicit bounds checks on both maps.
pub fn decode_logical_map(
    physical: &[u8],
    logical_len: usize,
    sec_ctrl_size: usize,
) -> Result<Vec<u8>, Error> {
    let mut logical = vec![0xffu8; logical_len];
    let limit = physical.len().saturating_sub(sec_ctrl_size);
    let mut phy_idx = sec_ctrl_size;

    while phy_idx + 1 < limit {
        let hdr1 = physical[phy_idx];
        let hdr2 = physical[phy_idx + 1];
        if hdr1 == 0xff || hdr2 == 0xff {
            break;
        }
        let blk_idx = usize::from(((hdr2 & 0xf0) >> 4) | ((hdr1 & 0x0f) << 4));
        let word_en = hdr2 & 0x0f;
        phy_idx += 2;

        for word in 0..4usize {
            if word_en & (1 << word) != 0 {
                continue;
            }
            let log_idx = (blk_idx << 3) + (word << 1);
            if phy_idx + 2 > limit || log_idx + 2 > logical.len() {
                return Err(Error::MalformedLogicalMap);
            }
            logical[log_idx] = physical[phy_idx];
            logical[log_idx + 1] = physical[phy_idx + 1];
            phy_idx += 2;
        }
    }
    Ok(logical)
}

/// Read the 2-byte AX secure-boot fuse window (`EFUSE_EXTERNALPN_ADDR_AX = 0x5EC`).
/// Consumer non-secure-boot parts read `[0xff, 0xff]`.
pub fn read_secure_boot_bytes<I: Rtw89Io>(io: &mut I) -> Result<[u8; 2], Error> {
    let bytes = dump_physical_ddv(io, SECURE_BOOT_FUSE_ADDR, 2)?;
    Ok([bytes[0], bytes[1]])
}

/// Execute `rtw89_parse_efuse_map_ax` + `rtw89_parse_phycap_map_ax` and extract
/// the verified RTL8852BE-VT PCIe identity and calibration fields.
pub fn read_efuse_and_phycap<I: Rtw89Io>(io: &mut I) -> Result<Efuse, Error> {
    let autoload_valid = io.read16(R_AX_SYS_WL_EFUSE_CTRL)? & B_AX_AUTOLOAD_SUS != 0;

    let ddv_phy = dump_physical_ddv(io, 0, PHYSICAL_EFUSE_SIZE)?;
    let dav_phy = dump_physical_dav(io, 0, DAV_PHY_EFUSE_SIZE)?;

    let log_map = decode_logical_map(&ddv_phy, LOGICAL_EFUSE_SIZE, SEC_CTRL_EFUSE_SIZE)?;
    let dav_log_vec = decode_logical_map(&dav_phy, DAV_LOG_EFUSE_SIZE, SEC_CTRL_EFUSE_SIZE)?;
    let mut dav_logical = [0xffu8; DAV_LOG_EFUSE_SIZE];
    dav_logical.copy_from_slice(&dav_log_vec);

    let phycap = dump_physical_ddv(io, PHYCAP_ADDR, PHYCAP_SIZE)?;
    let power_k_valid = phycap[PWR_K_CHK_OFFSET] == PWR_K_CHK_VALUE;

    let mut raw_mac = [0u8; 6];
    raw_mac.copy_from_slice(&log_map[OFFSET_PCIE_MAC_ADDR..OFFSET_PCIE_MAC_ADDR + 6]);
    let mac = Mac(raw_mac);
    if !mac.is_valid() {
        return Err(Error::InvalidMac(raw_mac));
    }

    Ok(Efuse {
        mac,
        rfe_type: log_map[OFFSET_RFE_TYPE],
        country_code: [log_map[OFFSET_COUNTRY_CODE], log_map[OFFSET_COUNTRY_CODE + 1]],
        xtal_k: log_map[OFFSET_XTAL_K],
        path_a_therm: log_map[OFFSET_PATH_A_THERM],
        path_b_therm: log_map[OFFSET_PATH_B_THERM],
        autoload_valid,
        power_k_valid,
        dav_logical,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wifi::realtek::rtw89::io::tests::MockIo;

    fn append_efuse_block(phy: &mut Vec<u8>, logical_offset: usize, words: &[(usize, [u8; 2])]) {
        assert!(logical_offset.is_multiple_of(8));
        let blk_idx = (logical_offset >> 3) as u8;
        let mut word_en = 0x0fu8;
        for &(word, _) in words {
            assert!(word < 4);
            word_en &= !(1 << word);
        }
        let hdr1 = (blk_idx >> 4) & 0x0f;
        let hdr2 = ((blk_idx & 0x0f) << 4) | word_en;
        phy.push(hdr1);
        phy.push(hdr2);
        for word in 0..4usize {
            if let Some(&(_, bytes)) = words.iter().find(|&&(w, _)| w == word) {
                phy.extend_from_slice(&bytes);
            }
        }
    }

    #[test]
    fn efuse_and_phycap_decode_mac_rfe_country_and_power_k() {
        let mut io = MockIo::new();
        io.write16(R_AX_SYS_WL_EFUSE_CTRL, B_AX_AUTOLOAD_SUS)
            .unwrap();

        let mut ddv = vec![0xffu8; PHYSICAL_EFUSE_SIZE + 0x200];
        let mut encoded = vec![0u8; SEC_CTRL_EFUSE_SIZE];
        // Block at 0x2b8: word 0 = [channel_plan=0x7f, xtal_k=0x44]
        append_efuse_block(&mut encoded, 0x2b8, &[(0, [0x7f, 0x44])]);
        // Block at 0x2c8: word 1 = [rfe_type=0x32, country[0]='U'], word 2 = [country[1]='S', rsvd]
        append_efuse_block(&mut encoded, 0x2c8, &[(1, [0x32, b'U']), (2, [b'S', 0x00])]);
        // Block at 0x2d0: word 0 = [path_a_therm=0x28, path_b_therm=0x29]
        append_efuse_block(&mut encoded, 0x2d0, &[(0, [0x28, 0x29])]);
        // Block at 0x400: MAC = 02:88:52:be:vt(54):01
        append_efuse_block(
            &mut encoded,
            0x400,
            &[(0, [0x02, 0x88]), (1, [0x52, 0xbe]), (2, [0x54, 0x01])],
        );
        ddv[..encoded.len()].copy_from_slice(&encoded);
        // Phycap power_k check byte at 0x5E9 = 0xAA.
        ddv[0x5e9] = PWR_K_CHK_VALUE;
        io.efuse_ddv = ddv;

        let mut dav = vec![0xffu8; DAV_PHY_EFUSE_SIZE];
        let mut dav_encoded = vec![0u8; SEC_CTRL_EFUSE_SIZE];
        append_efuse_block(&mut dav_encoded, 0x00, &[(0, [0x11, 0x22])]);
        dav[..dav_encoded.len()].copy_from_slice(&dav_encoded);
        io.efuse_dav = dav;

        let efuse = read_efuse_and_phycap(&mut io).unwrap();
        assert_eq!(efuse.mac, Mac([0x02, 0x88, 0x52, 0xbe, 0x54, 0x01]));
        assert_eq!(efuse.rfe_type, 0x32);
        assert_eq!(efuse.country_code, *b"US");
        assert_eq!(efuse.xtal_k, 0x44);
        assert_eq!(efuse.path_a_therm, 0x28);
        assert_eq!(efuse.path_b_therm, 0x29);
        assert!(efuse.autoload_valid);
        assert!(efuse.power_k_valid);
        assert_eq!(efuse.dav_logical[0..2], [0x11, 0x22]);
    }
}
