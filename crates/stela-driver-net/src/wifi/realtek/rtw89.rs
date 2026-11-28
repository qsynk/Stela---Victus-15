// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
// Copyright(c) 2019-2024 Realtek Corporation
//! Realtek 802.11ax (`rtw89`) native PCIe Wi-Fi driver for RTL8852BE-VT
//! (`PCI 10EC:B520` / `rtw89_8852bte`).
//!
//! Covers cold BAR2 bring-up ([`bootstrap`]), AX MAC/DMAC/CMAC/DLE/HFC/BT-coex
//! `GNT_WL` initialization ([`mac`]), `CH12` H2C command framing ([`h2c`]),
//! BB/RF firmware table loading, 2.4/5 GHz 20 MHz tuning and open-loop
//! regulatory-capped TX power ([`phy`]), essential RF calibrations ([`rfk`]),
//! PCIe `ACH0`/`CH8`/`RPQ`/`RXQ` data rings ([`trx`]), and the full 2.4/5 GHz
//! 20 MHz WPA2-PSK/WPA3-SAE/PMF software-CCMP station implementing
//! [`crate::Link`] ([`station`], [`attach`]).
pub mod attach;
pub mod bootstrap;
pub mod download;
pub mod efuse;
pub mod h2c;
pub mod io;
pub mod mac;
pub mod pci;
pub mod phy;
pub mod power;
pub mod registers;
pub mod rfk;
pub mod station;
pub mod trx;
