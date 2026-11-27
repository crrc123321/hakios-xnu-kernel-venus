# Xiaomi Mi 11 (`venus`)

| | |
| --- | --- |
| Device | Xiaomi Mi 11 (`venus`) |
| SoC | Qualcomm Snapdragon 888 (`sm8350`); `soc.dtsi` |
| State | Boots from RAM to the Darwin 27.2 home screen (`120 Hz` Metal, touch, audio, Wi-Fi, Bluetooth UART, native UFS persistence); verified on device on 2026-11-28. |

Nothing in the procedure writes to the Android partitions. It is booted from fastboot into RAM via `./bench`; a normal reboot brings Android back. Needs an unlocked bootloader.

## State

Verified on Xiaomi Mi 11 (`venus`) running Darwin 27.2 on 2026-11-28 (without manual `BENCH_CMDLINE`; defaults are embedded in `board.dts`):

| What | Feature / boot argument | State |
| --- | --- | --- |
| Boot to home screen | `root_apfs=ufs_darwin ufs=2 ufs_native=1 ufs_write=1 var_store=1 var_store_keychain=1 bootcpu=7` | Verified (`./bench` + `flashboot.apfs`, `var_store` persistence across runs) |
| Display & GPU / Metal | `display-scan` / `gpu=1 metal=1 metal_all=1 gpu_recover=1 adreno_speed=5 fb_hz=120 backlight=2` | Verified (`120 Hz` command mode + Adreno 660 Metal) |
| Touch | `touch-st-fts` / `touchscreen=1 touch_poll_us=4000` | Verified (`st_fts` on QUPv3 SE11, `4000 us` polling) |
| Buttons | `buttons-pmic` / `buttons=1` | Verified |
| CPU & memory | `cpufreq-epss ddr-rpmh` / `cpufreq=1 ddr=2` | Verified |
| Audio | `adsp speaker-cs35l41` / `adsp=1 sound=4` | Verified |
| Wi-Fi | `wifi=1` | Verified (QCA6390/6490 PCIe path) |
| Bluetooth | `bluetooth-wcn-uart` / `bt=2 bt_fw=1` | Partial (`bt-uart` firmware, DT `BD_ADDR` NVM tag 2, `bluetoothd` IPC connected; peripheral pairing under test) |
| Battery | `battery-uefi` / `battery=1` | Partial (UEFI charging/telemetry read; fast charging not managed) |
| Camera / Haptics / Sensors / Cellular | `cam=0 haptic=0 sensors=0` | Disabled / Untested |

## Where the values come from

- `soc.dtsi`: SM8350 (`lahaina`) register bases, SMMU streams, SPMI, RPMh, EPSS CPU frequency domains, and Adreno 660 blocks from the vendor Lahaina / Venus device trees and Linux `sm8350` drivers.
- `board.dts`: Xiaomi Mi 11 (`venus`) panel DCS backlight range, PMK8350/PM8350 buttons & RTC, `st_fts` SPI/GPIO wiring, `bluetooth` QUPv3 UART10/PMIC supplies, Adreno 660 speeds (`315–840 MHz`), and `bootargs`.
- **`storage { }`**: The `unique-guid`, `first-lba`, `last-lba`, and `write-first` values are for the test device's `darwin` partition and must be adjusted to match your phone's GPT partition layout if `ufs_write=1` / `var_store=1` are used.

## What a boot needs besides this package

- Your own Apple IPSW (`DeviceTree.bin` identity + Darwin system image), as Apple files are never included in this repository.
- Device-specific Qualcomm/Xiaomi firmware files extracted from your own phone (`firmware/venus/`), which are excluded by `.gitignore`.
- The kernel and userland changes from the companion `common` branch of this repository (for Adreno Metal, CS35L41 audio, QCA6490 PCIe Wi-Fi, ST FTS touch, and Bluetooth UART/HCI fixes).
