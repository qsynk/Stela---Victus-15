// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2024 Realtek Corporation
//! Volatile BAR2 register access plus AX indirect XTAL_SI, MDIO, and DBI
//! transactions for Realtek RTL8852BE-VT (`PCI 10EC:B520`).
use super::registers::*;
use crate::{
    Clock,
    bus::mmio::Mmio,
    wifi::realtek::identity::{Chip, Profile},
};
use alloc::sync::Arc;
use core::{any::Any, ptr::NonNull};

/// Why a register or indirect bus transaction failed.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Error {
    WrongChip,
    InvalidClock,
    Register,
    DeviceRemoved,
    Timeout { register: u32, mask: u32 },
    XtalSiTimeout { offset: u8 },
    MdioTimeout { address: u8 },
    DbiTimeout { address: u16 },
    UnsupportedPcieSpeed(u8),
}

/// PCIe PHY link speed selector for AX MDIO transactions.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd)]
pub enum PciePhySpeed {
    Gen1,
    Gen2,
}

/// Encode `value` into the bitfield selected by `mask` (matching Linux
/// `u32_replace_bits` / `FIELD_PREP`).
pub const fn replace_bits32(current: u32, mask: u32, value: u32) -> u32 {
    let shift = mask.trailing_zeros();
    (current & !mask) | ((value << shift) & mask)
}

/// Encode `value` into the 8-bit field selected by `mask`.
pub const fn replace_bits8(current: u8, mask: u8, value: u8) -> u8 {
    let shift = mask.trailing_zeros();
    (current & !mask) | ((value << shift) & mask)
}

/// Encode `value` into the 16-bit field selected by `mask`.
pub const fn replace_bits16(current: u16, mask: u16, value: u16) -> u16 {
    let shift = mask.trailing_zeros();
    (current & !mask) | ((value << shift) & mask)
}

/// Extract the 16-bit field selected by `mask`.
pub const fn get_bits16(word: u16, mask: u16) -> u16 {
    (word & mask) >> mask.trailing_zeros()
}

/// Extract the bitfield selected by `mask`.
pub const fn get_bits32(word: u32, mask: u32) -> u32 {
    (word & mask) >> mask.trailing_zeros()
}

/// Volatile BAR2 access for one exclusively owned RTL8852BE-VT requester.
///
/// # Safety
/// Every read is a real volatile observation of the selected requester's BAR2;
/// every write completes in program order. No competing worker touches the
/// device during bring-up. Delays wait at least the requested microseconds.
pub unsafe trait Rtw89Io {
    fn profile(&self) -> Profile;
    fn read8(&mut self, register: u32) -> Result<u8, Error>;
    fn read16(&mut self, register: u32) -> Result<u16, Error>;
    fn read32(&mut self, register: u32) -> Result<u32, Error>;
    fn write8(&mut self, register: u32, value: u8) -> Result<(), Error>;
    fn write16(&mut self, register: u32, value: u16) -> Result<(), Error>;
    fn write32(&mut self, register: u32, value: u32) -> Result<(), Error>;
    fn delay_us(&mut self, microseconds: u64);

    fn write8_set(&mut self, register: u32, bits: u8) -> Result<(), Error> {
        let value = self.read8(register)?;
        self.write8(register, value | bits)
    }

    fn write8_clr(&mut self, register: u32, bits: u8) -> Result<(), Error> {
        let value = self.read8(register)?;
        self.write8(register, value & !bits)
    }

    fn write8_mask(&mut self, register: u32, mask: u8, field: u8) -> Result<(), Error> {
        let value = self.read8(register)?;
        self.write8(register, replace_bits8(value, mask, field))
    }

    fn read16_mask(&mut self, register: u32, mask: u16) -> Result<u16, Error> {
        Ok(get_bits16(self.read16(register)?, mask))
    }

    fn write16_set(&mut self, register: u32, bits: u16) -> Result<(), Error> {
        let value = self.read16(register)?;
        self.write16(register, value | bits)
    }

    fn write16_clr(&mut self, register: u32, bits: u16) -> Result<(), Error> {
        let value = self.read16(register)?;
        self.write16(register, value & !bits)
    }

    fn write16_mask(&mut self, register: u32, mask: u16, field: u16) -> Result<(), Error> {
        let value = self.read16(register)?;
        self.write16(register, replace_bits16(value, mask, field))
    }

    fn read32_mask(&mut self, register: u32, mask: u32) -> Result<u32, Error> {
        Ok(get_bits32(self.read32(register)?, mask))
    }

    fn write32_set(&mut self, register: u32, bits: u32) -> Result<(), Error> {
        let value = self.read32(register)?;
        self.write32(register, value | bits)
    }

    fn write32_clr(&mut self, register: u32, bits: u32) -> Result<(), Error> {
        let value = self.read32(register)?;
        self.write32(register, value & !bits)
    }

    fn write32_mask(&mut self, register: u32, mask: u32, field: u32) -> Result<(), Error> {
        let value = self.read32(register)?;
        self.write32(register, replace_bits32(value, mask, field))
    }

    /// `rtw89_phy_read32`: read a 32-bit AX baseband register (`addr + PHY_CR_BASE`).
    fn phy_read32(&mut self, addr: u32) -> Result<u32, Error> {
        let reg = addr.checked_add(PHY_CR_BASE).ok_or(Error::Register)?;
        self.read32(reg)
    }

    /// `rtw89_phy_read32_mask`: read and shift a bitfield from an AX baseband register.
    fn phy_read32_mask(&mut self, addr: u32, mask: u32) -> Result<u32, Error> {
        Ok(get_bits32(self.phy_read32(addr)?, mask))
    }

    /// `rtw89_phy_write32`: write a 32-bit AX baseband register (`addr + PHY_CR_BASE`).
    fn phy_write32(&mut self, addr: u32, value: u32) -> Result<(), Error> {
        let reg = addr.checked_add(PHY_CR_BASE).ok_or(Error::Register)?;
        self.write32(reg, value)
    }

    /// `rtw89_phy_write32_set`: set bits in an AX baseband register.
    fn phy_write32_set(&mut self, addr: u32, bits: u32) -> Result<(), Error> {
        let value = self.phy_read32(addr)?;
        self.phy_write32(addr, value | bits)
    }

    /// `rtw89_phy_write32_clr`: clear bits in an AX baseband register.
    fn phy_write32_clr(&mut self, addr: u32, bits: u32) -> Result<(), Error> {
        let value = self.phy_read32(addr)?;
        self.phy_write32(addr, value & !bits)
    }

    /// `rtw89_phy_write32_mask`: update a bitfield in an AX baseband register.
    fn phy_write32_mask(&mut self, addr: u32, mask: u32, field: u32) -> Result<(), Error> {
        if mask == u32::MAX {
            return self.phy_write32(addr, field);
        }
        let value = self.phy_read32(addr)?;
        self.phy_write32(addr, replace_bits32(value, mask, field))
    }

    /// Poll a 16-bit register every `step_us` until `predicate` holds or
    /// `timeout_us` elapses.
    fn poll16(
        &mut self,
        register: u32,
        mask: u16,
        step_us: u64,
        timeout_us: u64,
        mut predicate: impl FnMut(u16) -> bool,
    ) -> Result<u16, Error> {
        let step = step_us.max(1);
        let attempts = timeout_us.div_ceil(step).saturating_add(1);
        for attempt in 0..attempts {
            let value = self.read16(register)?;
            if value == u16::MAX {
                return Err(Error::DeviceRemoved);
            }
            if predicate(value) {
                return Ok(value);
            }
            if attempt + 1 < attempts {
                self.delay_us(step);
            }
        }
        Err(Error::Timeout {
            register,
            mask: u32::from(mask),
        })
    }

    /// `rtw89_mac_write_lte`: write an indirect BT/LTE-coex register through `R_AX_LTE_CTRL`.
    fn write_lte(&mut self, offset: u32, value: u32) -> Result<(), Error> {
        self.poll32(R_AX_LTE_CTRL, 1 << 29, 50, 50_000, |word| {
            word & (1 << 29) != 0
        })?;
        self.write32(R_AX_LTE_WDATA, value)?;
        self.write32(R_AX_LTE_CTRL, 0xc00f_0000 | (offset & 0xffff))
    }

    /// `rtw89_mac_read_lte`: read an indirect BT/LTE-coex register through `R_AX_LTE_CTRL`.
    fn read_lte(&mut self, offset: u32) -> Result<u32, Error> {
        self.poll32(R_AX_LTE_CTRL, 1 << 29, 50, 50_000, |word| {
            word & (1 << 29) != 0
        })?;
        self.write32(R_AX_LTE_CTRL, 0x800f_0000 | (offset & 0xffff))?;
        self.read32(R_AX_LTE_RDATA)
    }

    /// Poll a 32-bit register every `step_us` until `predicate` holds or
    /// `timeout_us` elapses.
    fn poll32(
        &mut self,
        register: u32,
        mask: u32,
        step_us: u64,
        timeout_us: u64,
        mut predicate: impl FnMut(u32) -> bool,
    ) -> Result<u32, Error> {
        let step = step_us.max(1);
        let attempts = timeout_us.div_ceil(step).saturating_add(1);
        for attempt in 0..attempts {
            let value = self.read32(register)?;
            if value == u32::MAX {
                return Err(Error::DeviceRemoved);
            }
            if predicate(value) {
                return Ok(value);
            }
            if attempt + 1 < attempts {
                self.delay_us(step);
            }
        }
        Err(Error::Timeout { register, mask })
    }

    /// `rtw89_mac_write_xtal_si_ax`: write `value` under bitmask `mask` to
    /// indirect XTAL_SI register `offset`.
    fn xtal_si_write(&mut self, offset: u8, value: u8, mask: u8) -> Result<(), Error> {
        let command = replace_bits32(0, B_AX_WL_XTAL_SI_ADDR_MASK, u32::from(offset))
            | replace_bits32(0, B_AX_WL_XTAL_SI_DATA_MASK, u32::from(value))
            | replace_bits32(0, B_AX_WL_XTAL_SI_BITMASK_MASK, u32::from(mask))
            | replace_bits32(0, B_AX_WL_XTAL_SI_MODE_MASK, XTAL_SI_NORMAL_WRITE)
            | B_AX_WL_XTAL_SI_CMD_POLL;
        self.write32(R_AX_WLAN_XTAL_SI_CTRL, command)?;
        self.poll32(
            R_AX_WLAN_XTAL_SI_CTRL,
            B_AX_WL_XTAL_SI_CMD_POLL,
            50,
            50_000,
            |word| word & B_AX_WL_XTAL_SI_CMD_POLL == 0,
        )
        .map_err(|err| match err {
            Error::Timeout { .. } => Error::XtalSiTimeout { offset },
            other => other,
        })?;
        Ok(())
    }

    /// `rtw89_mac_read_xtal_si_ax`: read indirect XTAL_SI register `offset`.
    fn xtal_si_read(&mut self, offset: u8) -> Result<u8, Error> {
        let command = replace_bits32(0, B_AX_WL_XTAL_SI_ADDR_MASK, u32::from(offset))
            | replace_bits32(0, B_AX_WL_XTAL_SI_MODE_MASK, XTAL_SI_NORMAL_READ)
            | B_AX_WL_XTAL_SI_CMD_POLL;
        self.write32(R_AX_WLAN_XTAL_SI_CTRL, command)?;
        self.poll32(
            R_AX_WLAN_XTAL_SI_CTRL,
            B_AX_WL_XTAL_SI_CMD_POLL,
            50,
            50_000,
            |word| word & B_AX_WL_XTAL_SI_CMD_POLL == 0,
        )
        .map_err(|err| match err {
            Error::Timeout { .. } => Error::XtalSiTimeout { offset },
            other => other,
        })?;
        self.read8(R_AX_WLAN_XTAL_SI_CTRL + 1)
    }

    /// `rtw89_pci_check_mdio`: trigger one MDIO read or write and wait for completion.
    fn mdio_trigger(&mut self, address: u8, speed: PciePhySpeed, flag: u16) -> Result<(), Error> {
        self.write8(R_AX_MDIO_CFG, address & 0x1f)?;
        let page = match (speed, address < 0x20) {
            (PciePhySpeed::Gen1, true) => MDIO_PG0_G1,
            (PciePhySpeed::Gen1, false) => MDIO_PG1_G1,
            (PciePhySpeed::Gen2, true) => MDIO_PG0_G2,
            (PciePhySpeed::Gen2, false) => MDIO_PG1_G2,
        };
        let cfg = replace_bits16(self.read16(R_AX_MDIO_CFG)?, B_AX_MDIO_PHY_ADDR_MASK, page);
        self.write16(R_AX_MDIO_CFG, cfg)?;
        self.write16_set(R_AX_MDIO_CFG, flag)?;
        for attempt in 0..=200 {
            let status = self.read16(R_AX_MDIO_CFG)?;
            if status == u16::MAX {
                return Err(Error::DeviceRemoved);
            }
            if status & flag == 0 {
                return Ok(());
            }
            if attempt < 200 {
                self.delay_us(10);
            }
        }
        Err(Error::MdioTimeout { address })
    }

    /// `rtw89_read16_mdio`.
    fn mdio_read16(&mut self, address: u8, speed: PciePhySpeed) -> Result<u16, Error> {
        self.mdio_trigger(address, speed, B_AX_MDIO_RFLAG)?;
        self.read16(R_AX_MDIO_RDATA)
    }

    /// `rtw89_write16_mdio`.
    fn mdio_write16(&mut self, address: u8, data: u16, speed: PciePhySpeed) -> Result<(), Error> {
        self.write16(R_AX_MDIO_WDATA, data)?;
        self.mdio_trigger(address, speed, B_AX_MDIO_WFLAG)
    }

    /// `rtw89_write16_mdio_mask`.
    fn mdio_write16_mask(
        &mut self,
        address: u8,
        mask: u16,
        field: u16,
        speed: PciePhySpeed,
    ) -> Result<(), Error> {
        let current = self.mdio_read16(address, speed)?;
        let updated = replace_bits16(current, mask, field);
        self.mdio_write16(address, updated, speed)
    }

    /// `rtw89_dbi_read8`: read one byte from the PCIe controller's DBI config space.
    fn dbi_read8(&mut self, address: u16) -> Result<u8, Error> {
        self.write16(R_AX_DBI_FLAG, address & B_AX_DBI_ADDR_MSK)?;
        self.write8(R_AX_DBI_FLAG + 2, B_AX_DBI_RFLAG_BYTE)?;
        for attempt in 0..=20 {
            let flag = self.read8(R_AX_DBI_FLAG + 2)?;
            if flag == u8::MAX {
                return Err(Error::DeviceRemoved);
            }
            if flag == 0 {
                return self.read8(R_AX_DBI_RDATA + u32::from(address & B_AX_DBI_2LSB));
            }
            if attempt < 20 {
                self.delay_us(10);
            }
        }
        Err(Error::DbiTimeout { address })
    }

    /// `rtw89_dbi_write8`: write one byte to the PCIe controller's DBI config space.
    fn dbi_write8(&mut self, address: u16, data: u8) -> Result<(), Error> {
        let lsb = address & B_AX_DBI_2LSB;
        let write_addr = (address & B_AX_DBI_ADDR_MSK) | ((1u16 << lsb) << B_AX_DBI_WREN_SHIFT);
        self.write8(R_AX_DBI_WDATA + u32::from(lsb), data)?;
        self.write16(R_AX_DBI_FLAG, write_addr)?;
        self.write8(R_AX_DBI_FLAG + 2, B_AX_DBI_WFLAG_BYTE)?;
        for attempt in 0..=20 {
            let flag = self.read8(R_AX_DBI_FLAG + 2)?;
            if flag == u8::MAX {
                return Err(Error::DeviceRemoved);
            }
            if flag == 0 {
                return Ok(());
            }
            if attempt < 20 {
                self.delay_us(10);
            }
        }
        Err(Error::DbiTimeout { address })
    }
}

/// Exclusive BAR2 mapping for one claimed RTL8852BE-VT PCIe function.
pub struct NativeBar {
    mmio: Mmio,
    clock: Clock,
    profile: Profile,
    bytes: usize,
    owner: Option<Arc<dyn Any>>,
}

impl NativeBar {
    /// # Safety
    /// `window` is the exclusive uncached BAR2 of the RTL8852BE-VT requester
    /// described by `profile`, mapped for at least `bytes`, `owner` keeps that
    /// PCI claim and mapping alive, and `clock` is calibrated for this CPU.
    pub unsafe fn new(
        window: NonNull<u8>,
        bytes: usize,
        owner: Arc<dyn Any>,
        clock: Clock,
        profile: Profile,
    ) -> Result<Self, Error> {
        if bytes < BAR_BYTES || !window.as_ptr().addr().is_multiple_of(4) {
            return Err(Error::Register);
        }
        if clock.ticks_per_microsecond == 0 {
            return Err(Error::InvalidClock);
        }
        if profile.chip() != Chip::Rtl8852Bt {
            return Err(Error::WrongChip);
        }
        Ok(Self {
            // SAFETY: caller supplies the exclusive uncached BAR2 mapping.
            mmio: unsafe { Mmio::new(window.as_ptr() as u64, bytes) },
            clock,
            profile,
            bytes,
            owner: Some(owner),
        })
    }

    /// Permanently retain the PCI claim and BAR2 mapping if hardware DMA could
    /// not be proven quiescent before drop.
    pub fn quarantine(&mut self) {
        if let Some(owner) = self.owner.take() {
            core::mem::forget(owner);
        }
    }

    fn check(&self, register: u32, width: usize) -> Result<(), Error> {
        if self.owner.is_none()
            || !(register as usize).is_multiple_of(width)
            || (register as usize)
                .checked_add(width)
                .is_none_or(|end| end > self.bytes)
        {
            return Err(Error::Register);
        }
        Ok(())
    }
}

// SAFETY: `NativeBar::new` binds the exclusive uncached BAR2 and calibrated clock.
unsafe impl Rtw89Io for NativeBar {
    fn profile(&self) -> Profile {
        self.profile
    }

    fn read8(&mut self, register: u32) -> Result<u8, Error> {
        self.check(register, 1)?;
        Ok(self.mmio.read8(register as usize))
    }

    fn read16(&mut self, register: u32) -> Result<u16, Error> {
        self.check(register, 2)?;
        Ok(self.mmio.read16(register as usize))
    }

    fn read32(&mut self, register: u32) -> Result<u32, Error> {
        self.check(register, 4)?;
        Ok(self.mmio.read32(register as usize))
    }

    fn write8(&mut self, register: u32, value: u8) -> Result<(), Error> {
        self.check(register, 1)?;
        self.mmio.write8(register as usize, value);
        Ok(())
    }

    fn write16(&mut self, register: u32, value: u16) -> Result<(), Error> {
        self.check(register, 2)?;
        self.mmio.write16(register as usize, value);
        Ok(())
    }

    fn write32(&mut self, register: u32, value: u32) -> Result<(), Error> {
        self.check(register, 4)?;
        self.mmio.write32(register as usize, value);
        Ok(())
    }

    fn delay_us(&mut self, microseconds: u64) {
        self.clock.delay(microseconds);
    }
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    use crate::wifi::realtek::identity::Observed;
    use alloc::{collections::BTreeMap, vec::Vec};

    pub(in crate::wifi::realtek::rtw89) fn sample_profile() -> Profile {
        Profile::select(Observed {
            vendor: 0x10ec,
            device: 0xb520,
            subsystem_vendor: 0x103c,
            subsystem_device: 0x88e9,
            pci_revision: 0x00,
            sys_cfg1: 0x0000_0000,
        })
        .unwrap()
    }

    /// Reusable mock BAR2 register file for unit-testing RTL8852BE-VT sequences.
    pub(in crate::wifi::realtek::rtw89) struct MockIo {
        pub profile: Profile,
        pub regs: BTreeMap<u32, u32>,
        pub xtal_si: BTreeMap<u8, u8>,
        pub mdio: BTreeMap<(u8, PciePhySpeed), u16>,
        pub dbi: BTreeMap<u16, u8>,
        pub lte: BTreeMap<u32, u32>,
        pub rf_adie: BTreeMap<(u8, u8), u32>,
        pub efuse_ddv: Vec<u8>,
        pub efuse_dav: Vec<u8>,
        pub writes: Vec<(u32, u32)>,
        pub delays_us: u64,
        pub fwdl_ready_after_kicks: usize,
        pub ch12_kicks: usize,
    }

    impl MockIo {
        pub fn new() -> Self {
            let mut regs = BTreeMap::new();
            // LTE coex controller reports ready bit (BIT(5) at R_AX_LTE_CTRL + 3).
            regs.insert(R_AX_LTE_CTRL, 1 << 29);
            let mut rf_adie = BTreeMap::new();
            // Synthesizer locked by default for channel tuning tests.
            rf_adie.insert((0, RR_SYNFB as u8), RR_SYNFB_LK);
            rf_adie.insert((1, RR_SYNFB as u8), RR_SYNFB_LK);
            Self {
                profile: sample_profile(),
                regs,
                xtal_si: BTreeMap::new(),
                mdio: BTreeMap::new(),
                dbi: BTreeMap::new(),
                lte: BTreeMap::new(),
                rf_adie,
                efuse_ddv: Vec::new(),
                efuse_dav: Vec::new(),
                writes: Vec::new(),
                delays_us: 0,
                fwdl_ready_after_kicks: 0,
                ch12_kicks: 0,
            }
        }

        fn word(&self, aligned: u32) -> u32 {
            self.regs.get(&aligned).copied().unwrap_or(0)
        }

        fn set_word(&mut self, aligned: u32, value: u32) {
            self.regs.insert(aligned, value);
        }

        fn handle_side_effects(&mut self, register: u32) {
            // Simulate hardware auto-clearing APFN_ONMAC / APFM_OFFMAC and setting RDY_SYSPWR.
            if register == R_AX_SYS_PW_CTRL {
                let mut v = self.word(R_AX_SYS_PW_CTRL);
                if v & B_AX_APDM_HPDN == 0 {
                    v |= B_AX_RDY_SYSPWR;
                }
                if v & B_AX_APFN_ONMAC != 0 {
                    v &= !B_AX_APFN_ONMAC;
                    self.set_word(
                        R_AX_IC_PWR_STATE,
                        replace_bits32(
                            self.word(R_AX_IC_PWR_STATE),
                            B_AX_WLMAC_PWR_STE_MASK,
                            PWR_STATE_ACT,
                        ),
                    );
                }
                if v & B_AX_APFM_OFFMAC != 0 {
                    v &= !B_AX_APFM_OFFMAC;
                    self.set_word(
                        R_AX_IC_PWR_STATE,
                        replace_bits32(self.word(R_AX_IC_PWR_STATE), B_AX_WLMAC_PWR_STE_MASK, 0),
                    );
                }
                self.set_word(R_AX_SYS_PW_CTRL, v);
            }
            // Simulate XTAL_SI indirect read/write completion.
            if register == R_AX_WLAN_XTAL_SI_CTRL {
                let mut v = self.word(R_AX_WLAN_XTAL_SI_CTRL);
                if v & B_AX_WL_XTAL_SI_CMD_POLL != 0 {
                    let offset = get_bits32(v, B_AX_WL_XTAL_SI_ADDR_MASK) as u8;
                    let data = get_bits32(v, B_AX_WL_XTAL_SI_DATA_MASK) as u8;
                    let bitmask = get_bits32(v, B_AX_WL_XTAL_SI_BITMASK_MASK) as u8;
                    let mode = get_bits32(v, B_AX_WL_XTAL_SI_MODE_MASK);
                    if mode == XTAL_SI_NORMAL_WRITE {
                        let cur = self.xtal_si.get(&offset).copied().unwrap_or(0);
                        let next = (cur & !bitmask) | (data & bitmask);
                        self.xtal_si.insert(offset, next);
                        // Simulate DAV eFuse read trigger when XTAL_SI_CTRL mode_sel is written 0.
                        if offset == XTAL_SI_CTRL && bitmask == XTAL_SI_MODE_SEL_MASK && data == 0 {
                            let low = u16::from(
                                self.xtal_si.get(&XTAL_SI_LOW_ADDR).copied().unwrap_or(0),
                            );
                            let high = u16::from(next & XTAL_SI_HIGH_ADDR_MASK);
                            let addr = usize::from((high << 8) | low);
                            let byte = self.efuse_dav.get(addr).copied().unwrap_or(0xff);
                            self.xtal_si.insert(XTAL_SI_READ_VAL, byte);
                            self.xtal_si.insert(XTAL_SI_CTRL, next | XTAL_SI_RDY);
                        }
                    } else if mode == XTAL_SI_NORMAL_READ {
                        let cur = self.xtal_si.get(&offset).copied().unwrap_or(0);
                        v = replace_bits32(v, B_AX_WL_XTAL_SI_DATA_MASK, u32::from(cur));
                    }
                    v &= !B_AX_WL_XTAL_SI_CMD_POLL;
                    self.set_word(R_AX_WLAN_XTAL_SI_CTRL, v);
                }
            }
            // Simulate DDV eFuse read completion on R_AX_EFUSE_CTRL.
            if register == R_AX_EFUSE_CTRL {
                let v = self.word(R_AX_EFUSE_CTRL);
                if v & B_AX_EF_RDY == 0 {
                    let addr = get_bits32(v, B_AX_EF_ADDR_MASK) as usize;
                    let byte = self.efuse_ddv.get(addr).copied().unwrap_or(0xff);
                    self.set_word(R_AX_EFUSE_CTRL, (v & !0xff) | u32::from(byte) | B_AX_EF_RDY);
                }
            }
            // Simulate MDIO read/write completion.
            if register == R_AX_MDIO_CFG {
                let mut v = self.word(R_AX_MDIO_CFG);
                let addr = (v & 0x1f) as u8;
                let page = get_bits32(v, u32::from(B_AX_MDIO_PHY_ADDR_MASK)) as u16;
                let (speed, full_addr) = match page {
                    MDIO_PG0_G1 => (PciePhySpeed::Gen1, addr),
                    MDIO_PG1_G1 => (PciePhySpeed::Gen1, addr + 0x20),
                    MDIO_PG0_G2 => (PciePhySpeed::Gen2, addr),
                    _ => (PciePhySpeed::Gen2, addr + 0x20),
                };
                if v & u32::from(B_AX_MDIO_WFLAG) != 0 {
                    let wdata = (self.word(R_AX_MDIO_WDATA) & 0xffff) as u16;
                    self.mdio.insert((full_addr, speed), wdata);
                    v &= !u32::from(B_AX_MDIO_WFLAG);
                    self.set_word(R_AX_MDIO_CFG, v);
                } else if v & u32::from(B_AX_MDIO_RFLAG) != 0 {
                    let rdata = self.mdio.get(&(full_addr, speed)).copied().unwrap_or(0);
                    let w = self.word(R_AX_MDIO_WDATA);
                    self.set_word(R_AX_MDIO_WDATA, (w & 0xffff) | (u32::from(rdata) << 16));
                    v &= !u32::from(B_AX_MDIO_RFLAG);
                    self.set_word(R_AX_MDIO_CFG, v);
                }
            }
            // Simulate DBI read/write completion.
            if register == R_AX_DBI_FLAG {
                let mut v = self.word(R_AX_DBI_FLAG);
                let flag = ((v >> 16) & 0xff) as u8;
                let base = (v as u16) & B_AX_DBI_ADDR_MSK;
                if flag & B_AX_DBI_RFLAG_BYTE != 0 {
                    let mut rdata = 0u32;
                    for lane in 0..4u16 {
                        let byte = self.dbi.get(&(base + lane)).copied().unwrap_or(0);
                        rdata |= u32::from(byte) << (lane * 8);
                    }
                    self.set_word(R_AX_DBI_RDATA, rdata);
                    v &= !(0xff << 16);
                    self.set_word(R_AX_DBI_FLAG, v);
                } else if flag & B_AX_DBI_WFLAG_BYTE != 0 {
                    let wren = ((v >> B_AX_DBI_WREN_SHIFT) & 0xf) as u8;
                    let wdata = self.word(R_AX_DBI_WDATA);
                    for lane in 0..4u16 {
                        if wren & (1 << lane) != 0 {
                            let byte = ((wdata >> (lane * 8)) & 0xff) as u8;
                            self.dbi.insert(base + lane, byte);
                        }
                    }
                    v &= !(0xff << 16);
                    self.set_word(R_AX_DBI_FLAG, v);
                }
            }
            // Simulate BDRAM reset auto-clear.
            if register == R_AX_PCIE_INIT_CFG1 {
                let v = self.word(R_AX_PCIE_INIT_CFG1);
                if v & B_AX_RST_BDRAM != 0 {
                    self.set_word(R_AX_PCIE_INIT_CFG1, v & !B_AX_RST_BDRAM);
                }
            }
            // Simulate DLE init ready when WDE+PLE enabled.
            if register == R_AX_DMAC_FUNC_EN {
                let v = self.word(R_AX_DMAC_FUNC_EN);
                if v & (B_AX_DLE_WDE_EN | B_AX_DLE_PLE_EN) == (B_AX_DLE_WDE_EN | B_AX_DLE_PLE_EN) {
                    self.set_word(R_AX_WDE_INI_STATUS, WDE_MGN_INI_RDY);
                    self.set_word(R_AX_PLE_INI_STATUS, PLE_MGN_INI_RDY);
                }
            }
            // Simulate WCPU ROM raising H2C_PATH_RDY when enabled for FWDL.
            if register == R_AX_PLATFORM_ENABLE {
                let p = self.word(R_AX_PLATFORM_ENABLE);
                let f = self.word(R_AX_WCPU_FW_CTRL);
                if p & B_AX_WCPU_EN != 0 && f & B_AX_WCPU_FWDL_EN != 0 {
                    self.set_word(R_AX_WCPU_FW_CTRL, f | B_AX_H2C_PATH_RDY);
                }
            }
            // Simulate CH12 DMA consuming TXBDs immediately and advancing hw_rp.
            if register == R_AX_CH12_TXBD_IDX {
                let wp = self.word(R_AX_CH12_TXBD_IDX) & 0x0fff;
                self.set_word(R_AX_CH12_TXBD_IDX, wp | (wp << 16));
                self.ch12_kicks += 1;
                if self.fwdl_ready_after_kicks > 0 && self.ch12_kicks >= self.fwdl_ready_after_kicks
                {
                    let f = self.word(R_AX_WCPU_FW_CTRL);
                    self.set_word(
                        R_AX_WCPU_FW_CTRL,
                        replace_bits32(f, B_AX_WCPU_FWDL_STS_MASK, u32::from(FWDL_WCPU_FW_INIT_RDY)),
                    );
                }
            }
            // Simulate STA scheduler init completion.
            if register == R_AX_SS_CTRL {
                let v = self.word(R_AX_SS_CTRL);
                if v & u32::from(B_AX_SS_EN) != 0 {
                    self.set_word(R_AX_SS_CTRL, v | B_AX_SS_INIT_DONE_1);
                }
            }
            // Simulate ADDR_CAM clear auto-completion.
            if register == R_AX_ADDR_CAM_CTRL {
                let v = self.word(R_AX_ADDR_CAM_CTRL);
                if v & B_AX_ADDR_CAM_CLR != 0 {
                    self.set_word(R_AX_ADDR_CAM_CTRL, v & !B_AX_ADDR_CAM_CLR);
                }
            }
            // Simulate BA CAM reset auto-completion.
            if register == R_AX_RESPBA_CAM_CTRL {
                let v = self.word(R_AX_RESPBA_CAM_CTRL);
                if v & B_AX_BACAM_RST_MASK != 0 {
                    self.set_word(R_AX_RESPBA_CAM_CTRL, v & !B_AX_BACAM_RST_MASK);
                }
            }
            // Simulate LTE indirect BT-coex read/write completion.
            if register == R_AX_LTE_CTRL {
                let v = self.word(R_AX_LTE_CTRL);
                let offset = v & 0xffff;
                if v & 0xc000_0000 == 0xc000_0000 {
                    let data = self.word(R_AX_LTE_WDATA);
                    self.lte.insert(offset, data);
                } else if v & 0x8000_0000 != 0 {
                    let data = self.lte.get(&offset).copied().unwrap_or(0);
                    self.set_word(R_AX_LTE_RDATA, data);
                }
                self.set_word(R_AX_LTE_CTRL, (v & 0x00ff_ffff) | (1 << 29));
            }
            // Simulate A-die RF SWSI write transaction.
            if register == PHY_CR_BASE + R_SWSI_DATA_V1 {
                let v = self.word(register);
                let path = get_bits32(v, B_SWSI_DATA_PATH_V1) as u8;
                let addr = get_bits32(v, B_SWSI_DATA_ADDR_V1) as u8;
                let val = v & RFREG_MASK;
                let next = if v & B_SWSI_DATA_BIT_MASK_EN_V1 != 0 {
                    let mask = self.word(PHY_CR_BASE + R_SWSI_BIT_MASK_V1) & RFREG_MASK;
                    let cur = self.rf_adie.get(&(path, addr)).copied().unwrap_or(0);
                    (cur & !mask) | (val & mask)
                } else {
                    val
                };
                self.rf_adie.insert((path, addr), next);
                // RCK trigger sets done bit in RR_RCKS.
                if u32::from(addr) == RR_RCKC && next == 0x00240 {
                    self.rf_adie.insert((path, RR_RCKS as u8), 1 << 3);
                }
            }
            // Simulate A-die RF SWSI read transaction.
            if register == PHY_CR_BASE + R_SWSI_READ_ADDR_V1 {
                let v = self.word(register);
                let path = get_bits32(v, B_SWSI_READ_ADDR_PATH_V1) as u8;
                let addr = get_bits32(v, B_SWSI_READ_ADDR_ADDR_V1) as u8;
                let val = self.rf_adie.get(&(path, addr)).copied().unwrap_or(0) & RFREG_MASK;
                self.set_word(PHY_CR_BASE + R_SWSI_V1, val | B_SWSI_R_DATA_DONE_V1);
            }
            // Simulate D-die RCK, ADDCK, DACK S0/S1, and IQK NCTL hardware completions.
            if register == PHY_CR_BASE + R_DRCK && self.word(register) & B_DRCK_EN != 0 {
                let res = self.word(PHY_CR_BASE + R_DRCK_RES);
                self.set_word(PHY_CR_BASE + R_DRCK_RES, res | B_DRCK_POL | (0x12 << 10));
            }
            if register == PHY_CR_BASE + R_ADDCK0 && self.word(register) & B_ADDCK0 != 0 {
                self.set_word(PHY_CR_BASE + R_ADDCKR0, 1 | (0x055 << 10));
            }
            if register == PHY_CR_BASE + R_ADDCK1 && self.word(register) & B_ADDCK1 != 0 {
                self.set_word(PHY_CR_BASE + R_ADDCKR1, 1 | (0x0aa << 10));
            }
            if register == PHY_CR_BASE + R_DCOF1 && self.word(register) & B_DCOF1_S != 0 {
                self.set_word(PHY_CR_BASE + R_DACK_S0P0, B_DACK_S0P0_OK);
                self.set_word(PHY_CR_BASE + R_DACK_S0P1, B_DACK_S0P1_OK);
                self.set_word(PHY_CR_BASE + R_DACK_S0P2, B_DACK_S0P2_OK | (0x11 << 24));
                self.set_word(PHY_CR_BASE + R_DACK_S0P3, B_DACK_S0P3_OK | (0x22 << 24));
            }
            if register == PHY_CR_BASE + R_DACK1_K && self.word(register) & B_DACK1_EN != 0 {
                self.set_word(PHY_CR_BASE + R_DACK_S1P0, B_DACK_S1P0_OK);
                self.set_word(PHY_CR_BASE + R_DACK_S1P1, B_DACK_S1P1_OK);
                self.set_word(PHY_CR_BASE + R_DACK_S1P2, B_DACK_S1P2_OK | (0x33 << 24));
                self.set_word(PHY_CR_BASE + R_DACK_S1P3, B_DACK_S1P3_OK | (0x44 << 24));
            }
            if register == PHY_CR_BASE + R_NCTL_CFG && self.word(register) & 1 != 0 {
                self.set_word(PHY_CR_BASE + R_RFK_ST, 0x55);
                self.set_word(PHY_CR_BASE + R_RPT_COM, 0x8000);
            }
        }
    }

    // SAFETY: in-memory test fixture for deterministic rtw89 register sequences.
    unsafe impl Rtw89Io for MockIo {
        fn profile(&self) -> Profile {
            self.profile
        }

        fn read8(&mut self, register: u32) -> Result<u8, Error> {
            let aligned = register & !3;
            let shift = (register & 3) * 8;
            Ok(((self.word(aligned) >> shift) & 0xff) as u8)
        }

        fn read16(&mut self, register: u32) -> Result<u16, Error> {
            let aligned = register & !3;
            let shift = (register & 3) * 8;
            Ok(((self.word(aligned) >> shift) & 0xffff) as u16)
        }

        fn read32(&mut self, register: u32) -> Result<u32, Error> {
            Ok(self.word(register))
        }

        fn write8(&mut self, register: u32, value: u8) -> Result<(), Error> {
            let aligned = register & !3;
            let shift = (register & 3) * 8;
            let cur = self.word(aligned);
            let next = (cur & !(0xff << shift)) | (u32::from(value) << shift);
            self.set_word(aligned, next);
            self.writes.push((register, u32::from(value)));
            self.handle_side_effects(aligned);
            Ok(())
        }

        fn write16(&mut self, register: u32, value: u16) -> Result<(), Error> {
            let aligned = register & !3;
            let shift = (register & 3) * 8;
            let cur = self.word(aligned);
            let next = (cur & !(0xffff << shift)) | (u32::from(value) << shift);
            self.set_word(aligned, next);
            self.writes.push((register, u32::from(value)));
            self.handle_side_effects(aligned);
            Ok(())
        }

        fn write32(&mut self, register: u32, value: u32) -> Result<(), Error> {
            self.set_word(register, value);
            self.writes.push((register, value));
            self.handle_side_effects(register);
            Ok(())
        }

        fn delay_us(&mut self, microseconds: u64) {
            self.delays_us = self.delays_us.saturating_add(microseconds);
        }
    }

    #[test]
    fn xtal_si_mdio_and_dbi_round_trip_through_register_protocols() {
        let mut io = MockIo::new();
        io.xtal_si_write(XTAL_SI_ANAPAR_WL, XTAL_SI_SHDN_WL, XTAL_SI_SHDN_WL)
            .unwrap();
        assert_eq!(io.xtal_si_read(XTAL_SI_ANAPAR_WL), Ok(XTAL_SI_SHDN_WL));

        io.mdio_write16(RAC_CTRL_PPR_V1, B_AX_CALIB_EN | 0x0055, PciePhySpeed::Gen2)
            .unwrap();
        assert_eq!(
            io.mdio_read16(RAC_CTRL_PPR_V1, PciePhySpeed::Gen2),
            Ok(B_AX_CALIB_EN | 0x0055)
        );
        io.mdio_write16_mask(RAC_REG_REV2, BAC_CMU_EN_DLY_MASK, PCIE_DPHY_DLY_25US, PciePhySpeed::Gen1)
            .unwrap();
        assert_eq!(
            io.mdio_read16(RAC_REG_REV2, PciePhySpeed::Gen1),
            Ok(PCIE_DPHY_DLY_25US << 12)
        );

        io.dbi_write8(RTW89_PCIE_L1_CTRL, 0x2b).unwrap();
        assert_eq!(io.dbi_read8(RTW89_PCIE_L1_CTRL), Ok(0x2b));

        io.write_lte(R_AX_LTE_SW_CFG_1, 0x3300_3300).unwrap();
        assert_eq!(io.read_lte(R_AX_LTE_SW_CFG_1), Ok(0x3300_3300));

        io.phy_write32_mask(R_CHBW_MOD_V1, B_ANT_RX_SEG0, 3).unwrap();
        assert_eq!(io.phy_read32_mask(R_CHBW_MOD_V1, B_ANT_RX_SEG0), Ok(3));
    }

    #[test]
    fn native_bar_validates_chip_alignment_bounds_and_quarantine() {
        use core::sync::atomic::AtomicU32;
        let memory: Arc<Vec<AtomicU32>> =
            Arc::new((0..BAR_BYTES / 4).map(|_| AtomicU32::new(0)).collect());
        let weak = Arc::downgrade(&memory);
        let ptr = NonNull::new(memory[0].as_ptr() as *mut u8).unwrap();
        let clock = Clock {
            ticks_per_microsecond: 1,
        };
        // Reject non-8852BT profile.
        let rtw88 = Profile::select(Observed {
            vendor: 0x10ec,
            device: 0xc822,
            subsystem_vendor: 0x10ec,
            subsystem_device: 0xc822,
            pci_revision: 0,
            sys_cfg1: 0,
        })
        .unwrap();
        // SAFETY: local test backing; fails chip check before creating Mmio.
        let wrong = unsafe { NativeBar::new(ptr, BAR_BYTES, memory.clone(), clock, rtw88) };
        assert_eq!(wrong.err(), Some(Error::WrongChip));

        // SAFETY: local test backing exclusively owned by this test.
        let mut bar =
            unsafe { NativeBar::new(ptr, BAR_BYTES, memory, clock, sample_profile()) }.unwrap();
        bar.write32(R_AX_CMAC_FUNC_EN, 0x1234_5678).unwrap();
        assert_eq!(bar.read32(R_AX_CMAC_FUNC_EN), Ok(0x1234_5678));
        assert_eq!(bar.read32(BAR_BYTES as u32), Err(Error::Register));
        assert_eq!(bar.write32(1, 0), Err(Error::Register));
        bar.quarantine();
        assert_eq!(bar.read32(0), Err(Error::Register));
        drop(bar);
        assert!(weak.upgrade().is_some(), "quarantine must retain BAR owner");
    }
}
