# FT-991A Control Panel & Remote Transceiver System

![Programmable buttons](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/programmable-buttons-1.png)

![Real-Time DSP configuration](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/real-time-dsp.png)

A dual-target (ESP32-P4 touchscreen & Linux desktop/headless) control panel, panadapter, amplifier controller, and low-latency LAN/WAN remote station system for the **Yaesu FT-991A**.

Schematic:

![Station diagram](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/diagram.jpg)

---

## Features

| [Large text for improved readability](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/programmable-buttons-1.png) | [Large buttons for frequency entry and band selection](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/b-sel.png) |
| :--- | :--- |
| [CLAR/RIT controls](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/clar.png) | [On roadmap: Use an ESP32-P4 screen to remotely control the radio.](https://pt.aliexpress.com/item/1005010023056143.html) |
| Configurable buttons and activities | Polls transceiver status, updating button statuses |
| Configurable poll interval | Supports CAT macros |
| [Internal web server for configuration](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/configurable-buttons-own-http-server.png) | TX, RX and Squelch timers |
| Configurable warning for long QSOs | [Supports RTL-SDR IF tap panadapter](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/band-scope.png) |
| Synchronizes transceiver time via NTP | Selectable button banks |
| [Real time graphic DSP configuration](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/real-time-dsp.png) | [Large scale-calibrated S-Meter](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/calibrated-s-meter.png) |
| [Simultaneous Power Out, SWR and ALC monitoring during transmission](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/multi-variable-tx-monitor.png) | [Supports Venture 500/H amplifier real time monitoring](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/amp-monitoring.png) |
| [Supports remote radio operation over TCP/IP in LAN and WAN environments](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/remote-operation-client-performance.png) | Supports Linux and ESP32-P4 touchscreen devices |

### Transceiver & UI Control
* **Full Yaesu FT-991A CAT Engine:** Real-time frequency, mode, TX/RX state, S-meter, ALC/SWR/PO meters, and customizable multi-bank button decks
* **Analog Meter & Dual-Stack TX Dashboard:** Smooth high-rate meter updates during RX and TX.
* **Built-in Web Configurator (`:8080`):** Live browser-based configuration for button banks, CAT macros, remote profiles, and amplifier settings.
* **USB Headset Integration (Sennheiser SC-60):** Native HID support for hardware phone-button MOX/PTT control and synchronized green TX status LED.

### Low-Latency Remote Operation (LAN & WAN)
* **Three Operating Roles:**
  * `LOCAL`: Direct serial CAT, local audio bridge, local amplifier WebSocket, and local RTL-SDR.
  * `SERVER`: station-side host bridging the FT-991A, USB Audio CODEC, Venture 500/H amp, and RTL-SDR. Supports a **headless CLI mode (`--server`)** for launching over SSH without a GUI.
  * `CLIENT`: Remote operator console (desktop or ESP32-P4) connecting over TCP/UDP port `9911` via IP or hostname.
* **Full-Duplex Audio Bridging:**
  * Role-aware SDL2 audio routing between the FT-991A Burr-Brown **PCM2903B** USB Audio CODEC and the operator's headset (**Sennheiser SC-60 supports MOX and tx status in its buttons**).
  * **LAN Profile:** Uncompressed `PCM16` audio.
  * **WAN Profile:** Low-bitrate **Opus** (`libopus`, with automatic `IMA-ADPCM` fallback) for crisp, low-latency TX/RX across cellular/ISP links.
* **Client-Side Bank Sync:** Non-telemetry CAT replies are forwarded over TCP so multi-state buttons (`NB`, `DNR`, `PREAMP`, `AGC`, `POWER`, etc.) populate automatically on the remote client as you switch banks.

### Venture 500/H Linear Amplifier Integration & Proxy
* **Station-Side Safety Interlocks:** Automatic CAT power-limiting commands (`cmd_on_operate` / `cmd_on_standby`) and `amp_stby_only` button lockouts remain strictly enforced on the station `SERVER`.
* **Remote Proxy:** In `CLIENT` mode, the server streams amp state/vitals (`OFFLINE`/`STANDBY`/`WAIT`/`OPERATE`, `LOW`/`HIGH`, temp, fan, PSU V/A) over TCP and real-time forward/reflected watts and SWR over UDP.

### On-Demand RTL-SDR Panadapter & Waterfall Scope
* **4096-Point FFT Spectrum & Waterfall:** Powered by `librtlsdr` with configurable IF offset, gain, noise floor, span, and spectrum inversion.
* **On-Demand Remote Streaming:** The server advertises RTL-SDR availability on connect and keeps the dongle completely idle until the client opens the Scope overlay.
* **Client-Defined Band Window & Resolution Toggle:** The client defines the frequency window and can toggle live between **HI** (`960 px @ ~15 fps`, LAN default) and **ECO** (`480 px upscaled @ ~10 fps`, ~38 kbps, WAN default) directly from the Scope header, alongside a live Scope S-meter.

---

## Architecture Overview

Built with **LVGL** and **C11**, the same core application runs on embedded ESP32-P4 hardware (via ESP-IDF) and on Linux (`sim_linux` via SDL2), allowing you to operate your station locally or remotely over the internet with full-duplex audio, live spectrum/waterfall, and linear amplifier control.

### Network

| Transport | Port | Purpose |
| :--- | :--- | :--- |
| **TCP** | `9911` | Handshake (`WELCOME` + SDR/codec caps), CAT commands & replies, rig state snapshots, Amp state/control, Scope config |
| **UDP** | `9911` | Full-duplex audio (Opus / ADPCM / PCM16), fast TX & Scope S-meter telemetry, Amp RF watts/SWR, single-datagram Scope FFT rows |
| **HTTP** | `8080` | Built-in Web Configurator UI |

---

## Prerequisites & Dependencies

### Linux (`sim_linux`)
* CMake >= 3.20, GCC/Clang (`C11`), `pkg-config`
* `SDL2` (`SDL2-devel`)
* **Optional (Recommended):**
  * `libopus` (`opus-devel`) - enables Opus codec for WAN audio.
  * `librtlsdr` (`rtl-sdr-devel`) - enables RTL-SDR panadapter/waterfall scope.

#### Fedora
```bash
sudo dnf install -y gcc cmake pkgconf-pkg-config SDL2-devel opus-devel rtl-sdr-devel
```

#### RHEL 8 / Rocky / Alma
Enable CodeReady Linux Builder (CRB) / PowerTools and EPEL for `opus-devel` and `rtl-sdr-devel`:
```bash
sudo subscription-manager repos --enable codeready-builder-for-rhel-8-$(arch)-rpms
sudo dnf install -y gcc cmake pkgconf-pkg-config SDL2-devel opus-devel rtl-sdr-devel
```

### ESP32-P4
* ESP-IDF (configured for `esp32p4` target), using SDK IDF >= 5.3

---

## Building

### Linux Simulator / Headless Server (`sim_linux`)
```bash
cmake -B sim_linux/build -S sim_linux
cmake --build sim_linux/build -j
```
Verify CMake reports:
* `Opus WAN audio codec ENABLED (libopus found)`
* `RTL-SDR support ENABLED (librtlsdr found)`

### ESP32-P4 Firmware
```bash
idf.py build
idf.py flash monitor
```

---

## Usage

### 1. Local Mode (station Desktop)
```bash
./sim_linux/build/ft991a_sim /dev/ttyUSB0
```

### 2. Headless Server Mode (via SSH)
Starts strictly in `SERVER` mode without initializing SDL video or LVGL, traps `SIGINT`/`SIGTERM` (`Ctrl+C`) for clean TX disarm (`TX0;MX0;PB00;`), and keeps the Web Configurator (`:8080`) active:
```bash
./sim_linux/build/ft991a_sim --server /dev/ttyUSB0
```
*(Optional flags: `--wan` or `--lan` to override the active profile from the CLI.)*

### 3. Remote Client Mode
Launch without a serial port, open the Wi-Fi/Remote modal (or Web Configurator at `http://localhost:8080`), set role to `CLIENT`, enter your server's IP or hostname, and select `LAN` or `WAN`:
```bash
./sim_linux/build/ft991a_sim
```

---

## Operational Notes

* **PulseAudio on RHEL 8:** The audio subsystem automatically sets `PULSE_LATENCY_MSEC=30` (unless overridden in the environment) to prevent PulseAudio timer-scheduling stalls on Burr-Brown PCM2903B USB CODECs.
* **RTL-SDR Kernel Driver:** If `dvb_usb_rtl28xxu` claims the dongle at boot, blacklist it:
  ```bash
  echo "blacklist dvb_usb_rtl28xxu" | sudo tee /etc/modprobe.d/blacklist-rtlsdr.conf
  sudo modprobe -r dvb_usb_rtl28xxu
  ```
* **WAN Port Forwarding:** Forward **TCP `9911`** and **UDP `9911`** on your station gateway to the `SERVER` host (ideally restricted to your remote client's public IP via dynamic DNAT/firewall rules).

* Prefer a wired Ethernet connection over Wi-Fi for link stability.

---

## Credits

Coded with the help of Google Gemini "Neon" model.

---

## License

See the repository's `LICENSE` file for details.
