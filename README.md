<h1 align="center">
  <img src="assets/stela-icon.png" alt="" width="96"><br>
  Stela — HP Victus 15 Edition
</h1>

<p align="center">
  A custom fork of <a href="https://github.com/tylertms/Stela">Stela</a> (v0.5.0) tuned for the <strong>HP Victus Gaming Laptop 15-fb3xxx</strong> (AMD Ryzen 7 7445HS + Radeon 740M 144 Hz + RTX 2050, 16 GB RAM).
</p>

Stela is a translation-based Apple Silicon layer for x86-64 PCs. It is a UEFI boot program with an arm64-to-x86-64 translator, a native Metal-to-Vulkan GPU driver stack, and a model of Apple Silicon hardware (currently presenting itself as an M2 Mac mini).

> [!WARNING]
> Stela is experimental software under active development. Performance, stability, and peripheral support on hybrid laptops are still evolving. Always back up important data before modifying disks, and collect `log.txt` if you hit a boot issue.

>[!NOTE] 
> This Repo Is Managed By Gemini 4 Neon

## Target Device Profile

This fork is configured and tested around the following laptop hardware configuration:

| Component | Hardware | Status in This Fork |
|---|---|---|
| **Model** | HP Victus Gaming Laptop 15-fb3xxx (16 GB RAM) | Primary target |
| **CPU** | AMD Ryzen 7 7445HS (Phoenix2, 6C / 12T, AVX2 & AVX-512) | Supported, 16 GB RAM & scheduler tuning |
| **Display & iGPU** | AMD Radeon 740M (`1002:1901`, RDNA 3 Phoenix2) → 1920×1080 @ 144 Hz eDP | Promoted as primary display GPU via AMD RADV (`--radv` / `amdgpu-port`) |
| **Discrete GPU** | NVIDIA GeForce RTX 2050 4 GB (`10DE:25AD`, muxless / 0 display outputs) | Handled gracefully; display-attached iGPU takes precedence |
| **Speakers & Jack** | AMD HD Audio (`1022:15E3`) + Realtek ALC245 (`10EC:0245`) | Supported via live HDA + UAC2 audio bridge |
| **Internal Mic** | AMD ACP6.3 Pink Sardine DMIC (`1022:15E2`) | Supported via full-duplex UAC2 capture |
| **Wi-Fi** | Realtek RTL8852BE-VT Wi-Fi 6 (`10EC:B520`) | Pure-Rust `rtw89` driver (2.4 / 5 GHz, WPA2-PSK & WPA3-SAE) |
| **Bluetooth** | Realtek RTL8852BT USB (`0BDA:B86A`) | EPATCH v2 firmware + bridged Apple-to-standard HCI |
| **Webcam** | HP Wide Vision HD Camera (`30C9:0069`, USB UVC) | Native USB UVC pass-through |
| **Ethernet** | Realtek RTL8168 Gigabit Ethernet | Supported (upstream) |
| **Firmware** | 64-bit UEFI (Secure Boot **Off**) | Required |

## What This Fork Adds Over Upstream Stela v0.5.0

- **144 Hz Smooth Graphics & Muxless iGPU Promotion:** Builds `stela.efi` with AMD RADV (`--radv`) and `stela` with `amdgpu-port`, bundles Phoenix2 (`GC 11.0.4`, `DCN 3.1.4`, `PSP 13.0.11`, `SDMA 6.0.1`, `VCN 4.0.2`) firmware, promotes the display-attached Radeon 740M over a muxless 0-output dGPU, lifts the display cadence to 144 Hz, and tunes guest memory and scheduler budgets for 16 GB RAM laptops.
- **Full-Duplex Laptop Audio:** Adds Realtek ALC245 codec configuration (speakers, EAPD, headphone jack sensing), fixes AMD APU HD Audio probing (`06:00.6`), adds AMD ACP6.3 Pink Sardine DMIC capture, and bridges playback + microphone over USB Audio Class 2.0 (UAC2).
- **Realtek Wi-Fi 6 (`RTL8852BE-VT`):** Implements a pure-Rust `rtw89` PCI driver with pinned `rtw89/rtw8852bt_fw.bin` firmware loading, Bluetooth coexistence (`GNT_WL`), and WPA2-PSK / WPA3-SAE station connectivity.
- **Realtek Bluetooth (`RTL8852BT`):** Adds EPATCH v2 firmware support (`rtl_bt/rtl8852btu_fw.bin`) and a bridged Apple-to-standard USB HCI transport.
- **Integrated Webcam Support:** Forwards the built-in USB UVC camera directly to macOS.
- **Faster USB Creation & Live Progress:** Downloads vendor firmware bundles across 6 concurrent threads with HTTP keep-alive pooling and emits periodic plain-text progress updates when stdout/stderr is redirected.

## General Requirements

| Part | Requirement |
|---|---|
| **CPU** | Intel or AMD x86-64-v2 or newer (AVX2 / AVX-512 used when present). |
| **Memory** | 8 GB minimum (16 GB recommended, tuned for 16 GB laptops). |
| **Firmware** | 64-bit UEFI with **Secure Boot disabled**. |
| **Disk** | NVMe or SATA (AHCI), at least 60 GB free for macOS (dedicated GPT partition or whole disk). |
| **USB Stick** | 8 GB+ for the Online installer, 32 GB+ for the Offline installer. |

## Install

1. Enter UEFI/BIOS setup on your Victus 15 and disable **Secure Boot**.
2. Download the latest archive for your OS from the [Releases page](https://github.com/qsynk/Stela---Victus-15/releases).
3. Run `stela`:
   - **Windows:** Right-click `stela.exe` (or open Terminal as Administrator) and run `.\stela.exe`.
   - **Linux / macOS:** Run `sudo ./stela`.
4. Select your target USB stick and installer mode (Online or Offline with a local `.ipsw`), then confirm. This erases the selected USB stick.
5. Reboot, open the UEFI Boot Menu (`F9` on HP Victus), and boot from the USB stick.

## Update

Download the newer `stela` release, plug in your Stela USB stick, and run:

- **Linux / macOS:**
  ```sh
  sudo ./stela update
  ```
- **Windows (Administrator Terminal):**
  ```powershell
  .\stela.exe update
  ```

## Collecting Boot Logs

If macOS fails to boot or a device does not initialize, plug the USB stick into any PC and export the boot log before rebooting too many times (the ring buffer retains the start of the last 8 boots and the tail of the latest run):

- **Linux / macOS:**
  ```sh
  sudo ./stela log --output log.txt
  ```
- **Windows (Administrator Terminal):**
  ```powershell
  .\stela.exe log --output log.txt
  ```

## Build From Source

Prerequisites: [Rust](https://rustup.rs) (see `rust-toolchain.toml`), `git`, Python 3.10+, and LLVM 21–23 (`clang`, `lld`, `libclang`, `glslangValidator`, `ninja`).

```sh
git clone https://github.com/qsynk/Stela---Victus-15
cd Stela---Victus-15
cargo xtask boot build --release --radv
STELA_EFI=target/boot/x86_64-unknown-uefi/release/stela-deploy.efi \
  cargo build --release --locked -p stela-cli --features amdgpu-port
```

The first build fetches and compiles sparse Linux, Mesa (NVK / ANV / RADV), and LLVM sources and takes significant time and disk space. Prebuilt binaries are also built automatically by the GitHub Actions release workflow.

## Upstream & Legal

- Upstream project: [tylertms/Stela](https://github.com/tylertms/Stela) · [Upstream Discord](https://discord.gg/aSkwrJEMYc)
- Stela contains no Apple software and no bundled proprietary vendor firmware binaries (firmware is fetched directly from upstream Linux/vendor sources with pinned SHA-256 verification during USB creation). You are responsible for following Apple's software license agreement and applicable vendor firmware licenses.
- Stela's code is licensed under **GPL-2.0-or-later**. See [LICENSE](LICENSE), [NOTICE](NOTICE), and [LICENSES/](LICENSES/).
