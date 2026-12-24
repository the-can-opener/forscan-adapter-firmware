# CANOpener SE OBDLink EX emulator

ESP-IDF firmware for the CANOpener OBD SE. Wired USB uses the
[OBDLink EX](https://www.obdlink.com/products/obdlink-ex/) (STN2232) protocol.
Wireless uses the [OBDLink MX Wi-Fi](https://www.scantool.net/obdlink-mxwf/)
protocol: a WPA2 access point and a command session at `192.168.0.10:35000`.
It switches the two onboard CAN controllers between Ford HS-CAN and MS-CAN
and reassembles ISO-TP messages up to 4 KB.

## Hardware

| Bus | OBD-II pins | GPIOs | Default bitrate |
| --- | --- | --- | --- |
| CAN 1, HS-CAN | 6 / 14 | TX 1, RX 0 | 500 kbit/s |
| CAN 2, MS-CAN or HS2-CAN | 3 / 11 | TX 8, RX 7 | 125 kbit/s |

`STP 51`–`54` select CAN 2. `STPBR` can raise that controller to 500 kbit/s
for vehicles that run a second high-speed network on pins 3 and 11. GPIO 3
holds both TCAN3414 transceivers out of standby. The WS2812 on GPIO 2 is
amber while idle, green on HS-CAN, cyan on MS-CAN or Wi-Fi, and red after a
bus error.

The board is CAN only. J1850, ISO 9141, K-Line, and single-wire CAN presets
are rejected or return `UNABLE TO CONNECT`. On v0.4Rev.A and later boards, the
firmware detects the `VBAT_ADC` resistor divider on GPIO 6 (`ADC1_CH5`, 150 kΩ /
10 kΩ on VDC after the OR-ing diodes) at boot and `ATRV`/`STVR` measure input
voltage directly (curve defaults and trim macros live in `main/vbat_adc.h`).
On older boards where GPIO 6 is unpopulated, `ATRV` and `STVR` report the
nominal voltage from `menuconfig` (12.6 V) until `STVCAL` changes it.
`STVCAL` still adds its offset to whichever reading was taken.

USB is the ESP32-C5 Serial/JTAG CDC port, not an FTDI bridge. In FORScan
choose connection type **COM** (or **Auto**), 115200 baud, and enable
auto-increase. Do not select FTDI.

## Install

Plug the adapter into a computer with USB-C and open the installer in Chrome, Edge, or Firefox:

https://espressif.github.io/esp-launchpad/minimal-launchpad/?flashConfigURL=https://raw.githubusercontent.com/the-can-opener/forscan-adapter-firmware/web-flash/flash.toml

Choose the USB serial port when the browser asks. That page installs the latest build from `main`. The link starts working after the Firmware workflow has published once. iPhone and iPad cannot install firmware from the browser.

## Build and flash

The project targets ESP-IDF v6.0.1 and the ESP32-C5.

```bash
. "$HOME/.espressif/v6.0.1/esp-idf/export.sh"
cd forscan-adapter-firmware
idf.py set-target esp32c5
idf.py build
idf.py -p <SERIAL_PORT> flash monitor
```

`idf.py menuconfig` changes the voltage reported by `ATRV`. Wi-Fi starts
as a WPA2 access point. An empty or short passphrase leaves USB in control
and does not create an open network.

| Setting | Value |
| --- | --- |
| SSID | `FORScan-EX-` plus the last two MAC bytes |
| Passphrase | `12345678` |
| Address | `192.168.0.10` |
| Port | `35000` |

Join that network and point FORScan's Wi-Fi adapter at `192.168.0.10:35000`.
A Wi-Fi client owns the diagnostic session until it disconnects. USB input
is ignored during that session, and either side disconnecting resets the
adapter state before the next host can send a command.

## What FORScan sees

The adapter answers the OBDLink EX identity FORScan probes:

| Command | Response |
| --- | --- |
| `ATI`, `ATZ`, `ATWS` | `ELM327 v1.4b` |
| `STI` | `STN2232 v5.10.3` |
| `STDI` | `OBDLink EX r2.7.1` |
| `STSN` | `2232` plus eight digits from the MAC |

`ATSP 6`/`7`/`8`/`9` and `STP 31`–`36` use CAN 1. `STP 53` uses CAN 2 at
125 kbit/s. `ATBRD` and `STBR` complete the baud handshake. The USB bitrate
itself does not change, because the CDC port has no UART divisor. Flow-control
pairs accept both names (`STCAFCP` / `STCFCPA`). `STPX` supports inline `d:`
data and the `l:` form that waits for a `DATA>` payload. Segmented ISO-TP
honors `STmin`, flow-control timeouts, and UDS response-pending (`7F xx 78`).

## Host check

```bash
python3 tools/test_obdlink_emulation.py --port /dev/cu.usbmodem1101
python3 tools/test_obdlink_emulation.py --host 192.168.0.10
```

The script expects `NO DATA` or `CAN ERROR` when nothing is answering on the
bus. Pass `--require-can` when a vehicle or a CAN1-to-CAN2 loopback with a
120 ohm termination is connected. A loopback only succeeds if one side is
transmitting and the other is configured as the active controller; the
firmware keeps a single STN-style channel open at a time, so a full ISO-TP
loopback needs a second CAN node.
