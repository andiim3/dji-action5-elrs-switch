# DJI Action 5 Pro / GoPro FPV Controller (Seeed XIAO ESP32-C6)

Arduino IDE firmware for the **Seeed Studio XIAO ESP32-C6** (zero external libraries) that connects your FPV drone's Betaflight flight controller to a **DJI Osmo Action 5 Pro** (and Action 4/6/360 or **GoPro HERO9+**) over Bluetooth LE.

![Wiring Diagram and Setup Guide](wiring_diagram.jpg)

## Features

- **Arm-to-Record (PINIO on `D0`):** Automatically starts recording when armed and stops after a configurable disarm delay (`3000 ms` default, cancels if re-armed).
- **u-blox GPS Telemetry Overlay (`D7` RX):** Listen-only tap of the GPS module's TX line (`UBX NAV-PVT`, auto-baud) pushing 5 Hz fixes to the DJI Action 5 Pro (`0x00 / 0x17`) for DJI Mimo / Studio telemetry overlays.
- **Betaflight 2025.12+ Goggle OSD (`D8` / `D9`):** Pushes live camera battery, recording state/timer, GPS sats, and link status to Betaflight Custom Messages 1–4 (`MSP2_SET_TEXT` `0x3007`).
- **Wireless Betaflight BLE Config Bridge (`SpeedyBee XIAO`):** Transparent BLE GATT ↔ MSP UART passthrough so you can configure Betaflight wirelessly from your phone. Automatically silences while armed.
- **Built-in Wi-Fi Config Portal (`http://192.168.4.1`):** Offline mobile Web UI (SSID `DJI-FPV-XIAO`, pass `12345678`) to configure all settings, manage up to 4 saved cameras, and test recording. Auto-shuts off when armed.
- **Multi-Camera & DJI Wake-on-BLE (`WKP`):** Stores up to 4 paired cameras (DJI + GoPro) in NVS and broadcasts DJI's `WKP` wake packet on arm if the camera is asleep.
- **2.4 GHz ELRS Safe:** Defaults BLE TX power to `-9 dBm` (adjustable `-15..0 dBm` in Web UI).

## Wiring (3.3V Logic Only)

| XIAO ESP32-C6 | Connected To | Notes |
| :--- | :--- | :--- |
| `5V` | FC `5V` BEC pad | **Regulated 5V ONLY — NEVER LiPo VBAT** |
| `GND` | FC `GND` pad | Common ground |
| `D0` (`GPIO0`) | FC `PINIO` pad | 3.3V logic (optional 1 kΩ series resistor) |
| `D7` (`GPIO17` RX) | GPS module `TX` pad | Listen-only T-tap (in parallel with FC GPS RX) |
| `D9` (`GPIO20` RX) | FC spare UART `TX` | Enable **MSP 115200** on this UART |
| `D8` (`GPIO19` TX) | FC spare UART `RX` | Enable **MSP 115200** on this UART |

## Betaflight Setup

In Betaflight CLI (adjust `<pin>` to your FC's PINIO pad):
```text
resource PINIO 1 <pin>
set pinio_box = 0,255,255,255
save
```
- **Ports tab:** Enable **MSP** (`115200`) on the spare UART wired to `D8`/`D9`.
- **GPS:** Keep `gps_provider = UBLOX`.
- **OSD tab (Betaflight 2025.12+):** Place **Custom Message 1–4** elements on your OSD layout.

## Arduino IDE Setup

1. Install **esp32** board package (`>= 3.0.4`) in Arduino IDE Boards Manager.
2. Select **XIAO_ESP32C6**.
3. Set **USB CDC On Boot: Enabled**.
4. If needed for flash size, select **Huge APP (3MB No OTA/1MB SPIFFS)** under *Tools → Partition Scheme*.
5. Open `dji_action5_elrs_switch.ino` and upload.
