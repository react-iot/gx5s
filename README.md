<p align="center">
  <a href="https://reactiot.com.au">
    <picture>
      <source media="(prefers-color-scheme: dark)" srcset="docs/assets/reactiot-logo-dark.svg">
      <img src="docs/assets/reactiot-logo.svg" alt="React IoT" width="320">
    </picture>
  </a>
</p>

# GX5s Logger

Documentation and bench tools for the **GX5s Logger Development Board** (board version `v2106200`), an ESP32-S based IoT/vehicle logger.

<p align="center">
  <a href="https://reactiot.com.au/hardware/gx5-kit">
    <img src="docs/assets/gx5s-device.png" alt="GX5s Logger in its enclosure" width="400">
  </a>
</p>

<p align="center">
  <a href="https://reactiot.com.au/hardware/gx5"><img src="https://img.shields.io/badge/Buy-GX5_Board-2ea44f?style=for-the-badge" alt="Buy the GX5 board"></a>
  <a href="https://reactiot.com.au/hardware/gx5-kit"><img src="https://img.shields.io/badge/Buy-GX5_Kit-2ea44f?style=for-the-badge" alt="Buy the GX5 kit"></a>
</p>

## Board at a glance

- ESP32-S MCU (16 MB flash) with 1 GB onboard SD NAND
- 9–36 V external supply, ignition/voltage detection, external interrupt/wake
- Molex 2x6 Micro-Fit 3.0 harness: power, UART, I2C, CAN 2.0B
- Mini PCIe modem slot with MFF2 eSIM
- USB-C service port via CP2102 USB-UART bridge
- MPU-6050 motion sensor, PCF8563 RTC, TCA9555 GPIO expander
- LiPo charging, status LEDs

## Harness connector

<p align="center">
  <a href="docs/wiring.md">
    <img src="docs/assets/gx5s-harness-pinout.svg" alt="GX5s harness connector pin map: 12 pins with signal and voltage limit" width="760">
  </a>
</p>

Always check the pin assignment before connecting: the wrong voltage on a pin may cause damage.
Pin table and electrical notes: [`docs/wiring.md`](docs/wiring.md).

## Repository layout

| Path | Contents |
|---|---|
| [`docs/gx5s-board-spec.md`](docs/gx5s-board-spec.md) | Full board specification: interfaces, pinouts, buses, open items |
| [`docs/wiring.md`](docs/wiring.md) | Harness connector pin map, pin table and electrical notes |
| [`docs/components/`](docs/components/) | Per-component notes (ESP32 module, flash, RTC, IMU, GPIO expander, modem, USB) |
| [`docs/references/`](docs/references/) | Component datasheets |
| [`fw/`](fw/) | Base firmware (ESP-IDF 6.x), documented in [`fw/README.md`](fw/README.md) |
| [`tools/`](tools/) | Bench tools, e.g. [`esp32_mac_monitor.py`](tools/README.md) for reading board MACs |

## Base firmware

Open-source base firmware for the board: ESP-IDF 6.x, event driven, MQTT through the
cellular modem, built to never drain the vehicle battery. Build steps, MQTT topics,
provisioning, CAN and bench tests are in [`fw/README.md`](fw/README.md); the design is
in [`docs/adr/0001-base-firmware.md`](docs/adr/0001-base-firmware.md).

## Quick start: read a board's MAC

```sh
cd tools
python3 -m venv .venv
.venv/bin/python -m pip install esptool
python3 esp32_mac_monitor.py --once
```

See [`tools/README.md`](tools/README.md) for all options.
