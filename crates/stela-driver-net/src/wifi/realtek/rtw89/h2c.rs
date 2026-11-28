// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2024 Realtek Corporation
//! Host-to-Chip (`CH12` H2C) command framing and payload builders for Realtek
//! RTL8852BE-VT (`PCI 10EC:B520`), matching Linux `v6.14`
//! `rtw89/{fw.c,fw.h,cam.c,cam.h}`.
use super::{
    download::encode_txwd_body,
    io::{Rtw89Io, replace_bits32},
    mac::NetType,
    pci::{Error as PciError, PciDma},
    registers::*,
};
use alloc::vec::Vec;

/// Firmware role maintenance operation (`enum rtw89_upd_mode`).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u32)]
pub enum RoleUpdMode {
    Create = 0,
    Remove = 1,
    TypeChange = 2,
    Unused = 3,
}

/// Firmware role identifier (`enum rtw89_wifi_role`).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u32)]
pub enum WifiRole {
    Station = 1,
    Ap = 2,
}

/// Self role identifier (`enum rtw89_self_role`).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u32)]
pub enum SelfRole {
    Client = 0,
    Ap = 1,
    ApClient = 2,
}

/// Parameters for `rtw89_fw_h2c_join_info` (`H2C_FUNC_MAC_JOININFO`).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct JoinInfo {
    pub mac_id: u8,
    pub disconnect: bool,
    pub band: u8,
    pub wmm: u8,
    pub port: u8,
    pub net_type: NetType,
    pub wifi_role: WifiRole,
    pub self_role: SelfRole,
}

/// Parameters for `rtw89_fw_h2c_cam` (`H2C_FUNC_MAC_ADDR_CAM_UPD`), combining
/// both address-CAM and BSSID-CAM entries in one 60-byte H2C command.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct AddrBssidCam {
    pub addr_cam_idx: u8,
    pub bssid_cam_idx: u8,
    pub mac_id: u8,
    pub port: u8,
    pub valid: bool,
    pub bssid_valid: bool,
    pub net_type: NetType,
    pub self_mac: [u8; 6],
    pub target_mac: [u8; 6],
    pub bssid: [u8; 6],
    pub aid: u16,
    pub bss_color: u8,
    pub hit_rule: u8,
    pub bcn_hit_cond: u8,
}

/// Parameters for `rtw89_fw_h2c_ba_cam` (`H2C_FUNC_MAC_BA_CAM`).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct BaCam {
    pub mac_id: u8,
    pub entry_idx: u8,
    pub tid: u8,
    pub ssn: u16,
    pub valid: bool,
    pub init_req: bool,
}

/// Target firmware command routing tuple `(cat, class, func)` in `fwcmd_hdr`.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct H2cTarget {
    pub cat: u32,
    pub class: u32,
    pub func: u32,
}

impl H2cTarget {
    pub const fn new(cat: u32, class: u32, func: u32) -> Self {
        Self { cat, class, func }
    }
}

/// Tracks the 8-bit AX `h2c_seq` counter and frames H2C packets for `CH12`.
#[derive(Clone, Copy, Debug, Default)]
pub struct H2cSequencer {
    seq: u8,
}

impl H2cSequencer {
    pub const fn new() -> Self {
        Self { seq: 0 }
    }

    pub const fn seq(&self) -> u8 {
        self.seq
    }

    /// Build a complete `CH12` packet (24-byte `txwd_body`, 8-byte `fwcmd_hdr`,
    /// and `payload`), advancing `h2c_seq` and setting `H2C_HDR_REC_ACK` whenever
    /// `rack` is requested or `seq % 4 == 0` (`rtw89_h2c_pkt_set_hdr`).
    pub fn build_packet(
        &mut self,
        target: H2cTarget,
        rack: bool,
        dack: bool,
        payload: &[u8],
    ) -> Vec<u8> {
        let total_h2c_len = H2C_HEADER_LEN + payload.len();
        let txwd = encode_txwd_body(total_h2c_len, false);

        let seq = self.seq;
        self.seq = self.seq.wrapping_add(1);
        let need_rack = rack || seq.is_multiple_of(4);

        let hdr0 = replace_bits32(0, H2C_HDR_CAT, target.cat)
            | replace_bits32(0, H2C_HDR_CLASS, target.class)
            | replace_bits32(0, H2C_HDR_FUNC, target.func)
            | replace_bits32(0, H2C_HDR_H2C_SEQ, u32::from(seq));
        let mut hdr1 = replace_bits32(0, H2C_HDR_TOTAL_LEN, total_h2c_len as u32);
        if need_rack {
            hdr1 |= H2C_HDR_REC_ACK;
        }
        if dack {
            hdr1 |= H2C_HDR_DONE_ACK;
        }

        let mut out = Vec::with_capacity(TXWD_BODY_LEN + total_h2c_len);
        out.extend_from_slice(&txwd);
        out.extend_from_slice(&hdr0.to_le_bytes());
        out.extend_from_slice(&hdr1.to_le_bytes());
        out.extend_from_slice(payload);
        out
    }

    /// Frame and transmit an H2C command over `CH12`.
    pub fn send<I: Rtw89Io>(
        &mut self,
        io: &mut I,
        pci: &mut PciDma,
        target: H2cTarget,
        dack: bool,
        payload: &[u8],
    ) -> Result<(), PciError> {
        let pkt = self.build_packet(target, false, dack, payload);
        pci.submit_fwcmd(io, &pkt)
    }

    pub fn send_role_maintain<I: Rtw89Io>(
        &mut self,
        io: &mut I,
        pci: &mut PciDma,
        mac_id: u8,
        self_role: SelfRole,
        upd_mode: RoleUpdMode,
        wifi_role: WifiRole,
    ) -> Result<(), PciError> {
        let payload = build_role_maintain(mac_id, self_role, upd_mode, wifi_role);
        self.send(
            io,
            pci,
            H2cTarget::new(
                H2C_CAT_MAC,
                H2C_CL_MAC_MEDIA_RPT,
                H2C_FUNC_MAC_FWROLE_MAINTAIN,
            ),
            true,
            &payload,
        )
    }

    pub fn send_join_info<I: Rtw89Io>(
        &mut self,
        io: &mut I,
        pci: &mut PciDma,
        info: JoinInfo,
    ) -> Result<(), PciError> {
        let payload = build_join_info(info);
        self.send(
            io,
            pci,
            H2cTarget::new(H2C_CAT_MAC, H2C_CL_MAC_MEDIA_RPT, H2C_FUNC_MAC_JOININFO),
            true,
            &payload,
        )
    }

    pub fn send_addr_bssid_cam<I: Rtw89Io>(
        &mut self,
        io: &mut I,
        pci: &mut PciDma,
        cam: AddrBssidCam,
    ) -> Result<(), PciError> {
        let payload = build_addr_bssid_cam(cam);
        self.send(
            io,
            pci,
            H2cTarget::new(
                H2C_CAT_MAC,
                H2C_CL_MAC_ADDR_CAM_UPDATE,
                H2C_FUNC_MAC_ADDR_CAM_UPD,
            ),
            true,
            &payload,
        )
    }

    pub fn send_default_cmac_tbl<I: Rtw89Io>(
        &mut self,
        io: &mut I,
        pci: &mut PciDma,
        mac_id: u8,
        tx_path_mask: u8,
    ) -> Result<(), PciError> {
        let payload = build_default_cmac_tbl(mac_id, tx_path_mask);
        self.send(
            io,
            pci,
            H2cTarget::new(
                H2C_CAT_MAC,
                H2C_CL_MAC_FR_EXCHG,
                H2C_FUNC_MAC_CCTLINFO_UD,
            ),
            true,
            &payload,
        )
    }

    pub fn send_assoc_cmac_tbl<I: Rtw89Io>(
        &mut self,
        io: &mut I,
        pci: &mut PciDma,
        mac_id: u8,
        port: u8,
        lowest_rate: u16,
        is_sta: bool,
    ) -> Result<(), PciError> {
        let payload = build_assoc_cmac_tbl(mac_id, port, lowest_rate, is_sta);
        self.send(
            io,
            pci,
            H2cTarget::new(
                H2C_CAT_MAC,
                H2C_CL_MAC_FR_EXCHG,
                H2C_FUNC_MAC_CCTLINFO_UD,
            ),
            true,
            &payload,
        )
    }

    pub fn send_rf_reg_page<I: Rtw89Io>(
        &mut self,
        io: &mut I,
        pci: &mut PciDma,
        rf_path: u8,
        page: u8,
        entries: &[u32],
    ) -> Result<(), PciError> {
        let class = if rf_path == 0 {
            H2C_CL_OUTSRC_RF_REG_A
        } else {
            H2C_CL_OUTSRC_RF_REG_B
        };
        let payload = build_rf_reg_page(entries);
        self.send(
            io,
            pci,
            H2cTarget::new(H2C_CAT_OUTSRC, class, u32::from(page)),
            false,
            &payload,
        )
    }

    pub fn send_ba_cam<I: Rtw89Io>(
        &mut self,
        io: &mut I,
        pci: &mut PciDma,
        cam: BaCam,
    ) -> Result<(), PciError> {
        let payload = build_ba_cam(cam);
        self.send(
            io,
            pci,
            H2cTarget::new(H2C_CAT_MAC, H2C_CL_BA_CAM, H2C_FUNC_MAC_BA_CAM),
            true,
            &payload,
        )
    }

    pub fn send_macid_pause<I: Rtw89Io>(
        &mut self,
        io: &mut I,
        pci: &mut PciDma,
        mac_id: u8,
        pause: bool,
    ) -> Result<(), PciError> {
        let payload = build_macid_pause(mac_id, pause);
        self.send(
            io,
            pci,
            H2cTarget::new(H2C_CAT_MAC, H2C_CL_MAC_FW_OFLD, H2C_FUNC_MAC_MACID_PAUSE),
            true,
            &payload,
        )
    }

    pub fn send_edca<I: Rtw89Io>(
        &mut self,
        io: &mut I,
        pci: &mut PciDma,
        band: u8,
        ac: u8,
        param: u32,
    ) -> Result<(), PciError> {
        let payload = build_edca(band, ac, param);
        self.send(
            io,
            pci,
            H2cTarget::new(H2C_CAT_MAC, H2C_CL_MAC_FW_OFLD, H2C_FUNC_USR_EDCA),
            true,
            &payload,
        )
    }
}

fn put_le32(buf: &mut [u8], word_idx: usize, value: u32) {
    let at = word_idx * 4;
    buf[at..at + 4].copy_from_slice(&value.to_le_bytes());
}

fn replace_word(buf: &mut [u8], word_idx: usize, mask: u32, value: u32) {
    let at = word_idx * 4;
    let cur = u32::from_le_bytes([buf[at], buf[at + 1], buf[at + 2], buf[at + 3]]);
    put_le32(buf, word_idx, replace_bits32(cur, mask, value));
}

fn set_cmc_field(buf: &mut [u8; H2C_CMC_TBL_LEN], word_idx: usize, mask: u32, value: u32) {
    replace_word(buf, word_idx, mask, value);
    // Corresponding mask word is always at `word_idx + 8` in `H2C_CMC_TBL_LEN` (17 words).
    let full_mask = mask >> mask.trailing_zeros();
    replace_word(buf, word_idx + 8, mask, full_mask);
}

/// `rtw89_cam_addr_hash`: XOR bytes `addr[start..6]`.
pub fn cam_addr_hash(start: usize, addr: &[u8; 6]) -> u8 {
    let mut hash = 0u8;
    for &byte in addr.iter().skip(start) {
        hash ^= byte;
    }
    hash
}

/// `rtw89_fw_h2c_role_maintain` 4-byte payload.
pub fn build_role_maintain(
    mac_id: u8,
    self_role: SelfRole,
    upd_mode: RoleUpdMode,
    wifi_role: WifiRole,
) -> [u8; H2C_ROLE_MAINTAIN_LEN] {
    let w0 = replace_bits32(0, 0x0000_00ff, u32::from(mac_id))
        | replace_bits32(0, 0x0000_0300, self_role as u32)
        | replace_bits32(0, 0x0000_1c00, upd_mode as u32)
        | replace_bits32(0, 0x0001_e000, wifi_role as u32);
    w0.to_le_bytes()
}

/// `rtw89_fw_h2c_join_info` 4-byte AX payload.
pub fn build_join_info(info: JoinInfo) -> [u8; H2C_JOININFO_LEN] {
    let w0 = replace_bits32(0, 0x0000_00ff, u32::from(info.mac_id))
        | replace_bits32(0, 1 << 8, u32::from(info.disconnect))
        | replace_bits32(0, 1 << 9, u32::from(info.band))
        | replace_bits32(0, 0x0000_0c00, u32::from(info.wmm))
        | replace_bits32(0, 0x00e0_0000, u32::from(info.port))
        | replace_bits32(0, 0x0300_0000, info.net_type as u32)
        | replace_bits32(0, 0x3c00_0000, info.wifi_role as u32)
        | replace_bits32(0, 0xc000_0000, info.self_role as u32);
    w0.to_le_bytes()
}

/// `rtw89_fw_h2c_cam` 60-byte payload (`rtw89_cam_fill_addr_cam_info` +
/// `rtw89_cam_fill_bssid_cam_info`).
pub fn build_addr_bssid_cam(cam: AddrBssidCam) -> [u8; H2C_CAM_LEN] {
    let mut out = [0u8; H2C_CAM_LEN];
    let sma_hash = cam_addr_hash(0, &cam.self_mac);
    let tma_hash = cam_addr_hash(0, &cam.target_mac);

    // Word 1: addr_cam idx / offset (0) / len (0x28 = 40 bytes for AX addr CAM).
    replace_word(&mut out, 1, 0x0000_00ff, u32::from(cam.addr_cam_idx));
    replace_word(&mut out, 1, 0x0000_ff00, 0);
    replace_word(&mut out, 1, 0x00ff_0000, 0x28);

    // Word 2: valid, net_type, bcn_hit_cond, hit_rule, bb_sel=0, hashes.
    replace_word(&mut out, 2, 1, u32::from(cam.valid));
    replace_word(&mut out, 2, 0x0000_0006, cam.net_type as u32);
    replace_word(&mut out, 2, 0x0000_0018, u32::from(cam.bcn_hit_cond));
    replace_word(&mut out, 2, 0x0000_0060, u32::from(cam.hit_rule));
    replace_word(&mut out, 2, 0x00ff_0000, u32::from(sma_hash));
    replace_word(&mut out, 2, 0xff00_0000, u32::from(tma_hash));

    // Word 3: bssid_cam_idx.
    replace_word(&mut out, 3, 0x0000_003f, u32::from(cam.bssid_cam_idx));

    // Words 4..=6: SMA[0..6] and TMA[0..6].
    let w4 = u32::from_le_bytes([
        cam.self_mac[0],
        cam.self_mac[1],
        cam.self_mac[2],
        cam.self_mac[3],
    ]);
    let w5 = u32::from_le_bytes([
        cam.self_mac[4],
        cam.self_mac[5],
        cam.target_mac[0],
        cam.target_mac[1],
    ]);
    let w6 = u32::from_le_bytes([
        cam.target_mac[2],
        cam.target_mac[3],
        cam.target_mac[4],
        cam.target_mac[5],
    ]);
    put_le32(&mut out, 4, w4);
    put_le32(&mut out, 5, w5);
    put_le32(&mut out, 6, w6);

    // Word 8: macid, port_int, tsf_sync, tgt_ind (0 = host), frm_tgt_ind (0 = host).
    replace_word(&mut out, 8, 0x0000_00ff, u32::from(cam.mac_id));
    replace_word(&mut out, 8, 0x0000_0700, u32::from(cam.port));
    replace_word(&mut out, 8, 0x0000_3800, u32::from(cam.port));

    // Word 9: AID12.
    replace_word(&mut out, 9, 0x0000_0fff, u32::from(cam.aid & 0x0fff));

    // Word 12: BSSID CAM idx, offset (0), len (0x08 = 8 bytes).
    replace_word(&mut out, 12, 0x0000_00ff, u32::from(cam.bssid_cam_idx));
    replace_word(&mut out, 12, 0x0000_ff00, 0);
    replace_word(&mut out, 12, 0x00ff_0000, 0x08);

    // Word 13: valid, bb_sel=0, bss_mask=RTW89_BSSID_MATCH_ALL (0x3f), bss_color, bssid[0..2].
    replace_word(&mut out, 13, 1, u32::from(cam.bssid_valid));
    replace_word(&mut out, 13, 0x0000_00fc, 0x3f);
    replace_word(&mut out, 13, 0x0000_3f00, u32::from(cam.bss_color));
    replace_word(&mut out, 13, 0x00ff_0000, u32::from(cam.bssid[0]));
    replace_word(&mut out, 13, 0xff00_0000, u32::from(cam.bssid[1]));

    // Word 14: bssid[2..6].
    put_le32(
        &mut out,
        14,
        u32::from_le_bytes([cam.bssid[2], cam.bssid[3], cam.bssid[4], cam.bssid[5]]),
    );
    out
}

/// `rtw89_fw_h2c_default_cmac_tbl` 68-byte payload (`H2C_FUNC_MAC_CCTLINFO_UD`).
pub fn build_default_cmac_tbl(mac_id: u8, tx_path_mask: u8) -> [u8; H2C_CMC_TBL_LEN] {
    let mut out = [0u8; H2C_CMC_TBL_LEN];
    let ntx_path = if tx_path_mask == 0 { 0x2 } else { tx_path_mask };
    let map_b = u32::from(ntx_path == 0x3);

    // Word 0: ctrl info header (macid + operation = write).
    replace_word(&mut out, 0, 0x0000_007f, u32::from(mac_id));
    replace_word(&mut out, 0, 1 << 7, 1);

    // Word 5 / mask 13: txpwr_mode = 0.
    set_cmc_field(&mut out, 5, 0x0000_0e00, 0);

    // Word 6 / mask 14: ntx_path_en, path_map_a..d, antsel_a..d.
    set_cmc_field(&mut out, 6, 0x000f_0000, u32::from(ntx_path));
    set_cmc_field(&mut out, 6, 0x0030_0000, 0);
    set_cmc_field(&mut out, 6, 0x00c0_0000, map_b);
    set_cmc_field(&mut out, 6, 0x0300_0000, 0);
    set_cmc_field(&mut out, 6, 0x0c00_0000, 0);
    set_cmc_field(&mut out, 6, 1 << 28, 0);
    set_cmc_field(&mut out, 6, 1 << 29, 0);
    set_cmc_field(&mut out, 6, 1 << 30, 0);
    set_cmc_field(&mut out, 6, 1 << 31, 0);

    // Word 7 / mask 15: doppler_ctrl = 0, txpwr_tolerance = 0.
    set_cmc_field(&mut out, 7, 0x000c_0000, 0);
    set_cmc_field(&mut out, 7, 0x0f00_0000, 0);
    out
}

/// `rtw89_fw_h2c_assoc_cmac_tbl` 68-byte payload (`H2C_FUNC_MAC_CCTLINFO_UD`).
pub fn build_assoc_cmac_tbl(
    mac_id: u8,
    port: u8,
    lowest_rate: u16,
    is_sta: bool,
) -> [u8; H2C_CMC_TBL_LEN] {
    let mut out = [0u8; H2C_CMC_TBL_LEN];
    replace_word(&mut out, 0, 0x0000_007f, u32::from(mac_id));
    replace_word(&mut out, 0, 1 << 7, 1);

    // Word 1 / mask 9: disrtsfb = 1, disdatafb = 1.
    set_cmc_field(&mut out, 1, 1 << 25, 1);
    set_cmc_field(&mut out, 1, 1 << 26, 1);

    // Word 2 / mask 10: rts_txcnt_lmt_sel = 0, rts_rty_lowest_rate.
    set_cmc_field(&mut out, 2, 1 << 11, 0);
    set_cmc_field(&mut out, 2, 0xf000_0000, u32::from(lowest_rate & 0x0f));

    // Word 3 / mask 11: data_txcnt_lmt_sel = 0.
    set_cmc_field(&mut out, 3, 1 << 6, 0);

    // Word 5 / mask 13: multi_port_id.
    set_cmc_field(&mut out, 5, 0x0000_0007, u32::from(port));

    // Word 7 / mask 15: uldl (1 for STA), nominal_pkt_padding 20/40/80 = 0.
    set_cmc_field(&mut out, 7, 1 << 17, u32::from(is_sta));
    set_cmc_field(&mut out, 7, 0x0030_0000, 0);
    set_cmc_field(&mut out, 7, 0x00c0_0000, 0);
    set_cmc_field(&mut out, 7, 0xc000_0000, 0);

    // Word 8 / mask 16: nominal_pkt_padding160 = 0.
    set_cmc_field(&mut out, 8, 0x3000_0000, 0);
    out
}

/// `rtw89_fw_h2c_rf_reg`: pack `(addr << 20) | data` entries as little-endian u32s.
pub fn build_rf_reg_page(entries: &[u32]) -> Vec<u8> {
    let mut out = Vec::with_capacity(entries.len() * 4);
    for &entry in entries {
        out.extend_from_slice(&entry.to_le_bytes());
    }
    out
}

/// `rtw89_fw_h2c_ba_cam` 8-byte AX payload (`RTW89_BACAM_V0`).
pub fn build_ba_cam(cam: BaCam) -> [u8; H2C_BA_CAM_LEN] {
    let mut w0 = replace_bits32(0, 0x0000_ff00, u32::from(cam.mac_id))
        | replace_bits32(0, 0x0000_000c, u32::from(cam.entry_idx));
    if cam.valid {
        w0 |= 1
            | replace_bits32(0, 0x0000_00f0, u32::from(cam.tid))
            | replace_bits32(0, 1 << 1, u32::from(cam.init_req))
            | replace_bits32(0, 0xfff0_0000, u32::from(cam.ssn & 0x0fff));
    }
    let mut out = [0u8; H2C_BA_CAM_LEN];
    put_le32(&mut out, 0, w0);
    put_le32(&mut out, 1, 0);
    out
}

/// `rtw89_fw_h2c_macid_pause` 32-byte payload (`struct rtw89_fw_macid_pause_grp`).
pub fn build_macid_pause(mac_id: u8, pause: bool) -> [u8; H2C_MACID_PAUSE_LEN] {
    let mut out = [0u8; H2C_MACID_PAUSE_LEN];
    let grp = usize::from(mac_id >> 5).min(3);
    let bit = 1u32 << (mac_id & 0x1f);
    if pause {
        put_le32(&mut out, grp, bit);
    }
    put_le32(&mut out, 4 + grp, bit);
    out
}

/// `rtw89_fw_h2c_set_edca` 12-byte payload.
pub fn build_edca(band: u8, ac: u8, param: u32) -> [u8; H2C_EDCA_LEN] {
    let mut out = [0u8; H2C_EDCA_LEN];
    replace_word(&mut out, 0, 1 << 3, u32::from(band));
    replace_word(&mut out, 0, 0x0000_0060, u32::from(ac));
    put_le32(&mut out, 1, param);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn h2c_sequencer_sets_rack_every_fourth_command_and_frames_txwd_and_hdr() {
        let mut seq = H2cSequencer::new();
        let target = H2cTarget::new(H2C_CAT_MAC, H2C_CL_MAC_MEDIA_RPT, H2C_FUNC_MAC_JOININFO);
        let p0 = seq.build_packet(target, false, true, &[1, 2, 3, 4]);
        let p1 = seq.build_packet(target, false, true, &[1, 2, 3, 4]);
        assert_eq!(p0.len(), TXWD_BODY_LEN + H2C_HEADER_LEN + 4);
        assert_eq!(seq.seq(), 2);

        let hdr0_0 = u32::from_le_bytes(p0[24..28].try_into().unwrap());
        let hdr1_0 = u32::from_le_bytes(p0[28..32].try_into().unwrap());
        let hdr0_1 = u32::from_le_bytes(p1[24..28].try_into().unwrap());
        let hdr1_1 = u32::from_le_bytes(p1[28..32].try_into().unwrap());

        assert_eq!(hdr0_0 >> 24, 0);
        assert_ne!(hdr1_0 & H2C_HDR_REC_ACK, 0);
        assert_ne!(hdr1_0 & H2C_HDR_DONE_ACK, 0);
        assert_eq!(hdr1_0 & H2C_HDR_TOTAL_LEN, 12);

        assert_eq!(hdr0_1 >> 24, 1);
        assert_eq!(hdr1_1 & H2C_HDR_REC_ACK, 0);
        assert_ne!(hdr1_1 & H2C_HDR_DONE_ACK, 0);
    }

    #[test]
    fn cam_role_join_cmac_and_ba_cam_builders_encode_exact_linux_bitfields() {
        let role = build_role_maintain(0, SelfRole::Client, RoleUpdMode::Create, WifiRole::Station);
        assert_eq!(u32::from_le_bytes(role), 1 << 13);

        let join = build_join_info(JoinInfo {
            mac_id: 0,
            disconnect: false,
            band: 0,
            wmm: 0,
            port: 0,
            net_type: NetType::Infra,
            wifi_role: WifiRole::Station,
            self_role: SelfRole::Client,
        });
        assert_eq!(u32::from_le_bytes(join), (2 << 24) | (1 << 26));

        let sma = [0x02, 0x11, 0x22, 0x33, 0x44, 0x55];
        let bssid = [0xa0, 0xb1, 0xc2, 0xd3, 0xe4, 0xf5];
        assert_eq!(cam_addr_hash(0, &sma), 0x02 ^ 0x11 ^ 0x22 ^ 0x33 ^ 0x44 ^ 0x55);
        let cam = build_addr_bssid_cam(AddrBssidCam {
            addr_cam_idx: 0,
            bssid_cam_idx: 0,
            mac_id: 0,
            port: 0,
            valid: true,
            bssid_valid: true,
            net_type: NetType::Infra,
            self_mac: sma,
            target_mac: bssid,
            bssid,
            aid: 7,
            bss_color: 3,
            hit_rule: 0,
            bcn_hit_cond: 0,
        });
        let w2 = u32::from_le_bytes(cam[8..12].try_into().unwrap());
        assert_eq!(w2 & 1, 1);
        assert_eq!((w2 >> 16) & 0xff, u32::from(cam_addr_hash(0, &sma)));
        assert_eq!((w2 >> 24) & 0xff, u32::from(cam_addr_hash(0, &bssid)));
        assert_eq!(&cam[16..22], &sma);
        assert_eq!(&cam[22..28], &bssid);
        assert_eq!(u32::from_le_bytes(cam[36..40].try_into().unwrap()) & 0xfff, 7);
        assert_eq!(&cam[54..60], &bssid);

        let cmc = build_default_cmac_tbl(0, 0x3);
        assert_eq!(u32::from_le_bytes(cmc[0..4].try_into().unwrap()), 1 << 7);
        assert_eq!((u32::from_le_bytes(cmc[24..28].try_into().unwrap()) >> 16) & 0xf, 3);
        assert_eq!((u32::from_le_bytes(cmc[56..60].try_into().unwrap()) >> 16) & 0xf, 0xf);

        let assoc = build_assoc_cmac_tbl(0, 0, RTW89_HW_RATE_OFDM6, true);
        assert_ne!(u32::from_le_bytes(assoc[4..8].try_into().unwrap()) & (1 << 26), 0);
        assert_ne!(u32::from_le_bytes(assoc[28..32].try_into().unwrap()) & (1 << 17), 0);

        let ba = build_ba_cam(BaCam {
            mac_id: 0,
            entry_idx: 1,
            tid: 0,
            ssn: 42,
            valid: true,
            init_req: true,
        });
        let baw0 = u32::from_le_bytes(ba[0..4].try_into().unwrap());
        assert_eq!(baw0 & 0xf, 1 | (1 << 1) | (1 << 2));
        assert_eq!(baw0 >> 20, 42);

        let pause = build_macid_pause(5, false);
        assert_eq!(u32::from_le_bytes(pause[0..4].try_into().unwrap()), 0);
        assert_eq!(u32::from_le_bytes(pause[16..20].try_into().unwrap()), 1 << 5);

        let edca = build_edca(0, 2, 0x005e_4322);
        assert_eq!((u32::from_le_bytes(edca[0..4].try_into().unwrap()) >> 5) & 3, 2);
        assert_eq!(u32::from_le_bytes(edca[4..8].try_into().unwrap()), 0x005e_4322);
    }
}
