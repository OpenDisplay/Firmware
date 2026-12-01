> [!WARNING]
> **This firmware is retired. We no longer develop it.**
>
> Its ESP32 and nRF52840 boards are supported by the universal firmware,
> [Firmware_Unified](https://github.com/OpenDisplay/Firmware_Unified) 3.x (`targets/esp32-idf/` and `targets/nordic-zephyr/`).
>
> - **Getting firmware:** install it with the [OpenDisplay Toolbox](https://opendisplay.org/firmware/toolbox/), or download it from
>   [Firmware_Unified releases](https://github.com/OpenDisplay/Firmware_Unified/releases). Every board this repo built has a 3.x build there
>   (ESP32-S3, ESP32-C3, ESP32-C6, classic ESP32 including the WROVER-E board, and `xiao_nrf52840`).
> - **Issues and pull requests**, including new devices and presets: open them on [Firmware_Unified](https://github.com/OpenDisplay/Firmware_Unified/issues), not here.
> - **Moving a device to 3.x:** follow [Upgrading to 3.0 → ESP32](https://github.com/OpenDisplay/Firmware_Unified/blob/main/docs/UPGRADING.md#esp32-all-boards)
>   or [→ nRF52840](https://github.com/OpenDisplay/Firmware_Unified/blob/main/docs/UPGRADING.md#nrf52840-seeed-xiao-nrf52840-en04).
>   The move erases the config on both, so back it up first. nRF52840 units need one USB visit.
> - **Staying on 2.x:** the 2.x releases stay on this repo's [releases page](https://github.com/OpenDisplay/Firmware/releases).
>
> The content below is kept for reference and describes the 2.x firmware.

# Open Display Firmware for NRF52840 and ESP32

Firmware and tools for BLE (Bluetooth Low Energy) based Open Display tags.

## Getting Started

To quickly get started, visit the following resources:

- [Install](https://opendisplay.org/firmware/install/) — upload firmware to supported boards
- [Configure](https://opendisplay.org/firmware//config/) — configure your BLE tag settings  
- [Display](https://opendisplay.org/firmware/display/) —  test your display and upload images

## Community

Join the Open Display community on Discord for help, discussions, and development updates:  
[Open Display Discord Server](https://discord.gg/wgQ8XsgMkv)

## Supported Hardware

Currently, displays based on the following ICs should be supported:

- NRF52840
- ESP32-S3
- ESP32-C6
- ESP32-C3
