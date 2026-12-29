# FT-991A Remote Transceiver System
![Cellphone HTTPS Web remote TX/RX](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/cell-remote.png)

![Remote Operation Diagram](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/remote-station-diagram.jpg)

# FT-991A Remote Head Control Panel
![Guition ESP32-P4 running FT-991A Commander](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/display-01.jpg)

![Guition ESP32-P4 running Panadapter](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/display-02.jpg)

![Real-Time DSP configuration](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/real-time-dsp.png)

A multi-target (**[ESP32-P4 7" touchscreen](https://pt.aliexpress.com/item/1005010023056143.html)**, **Raspberry Pi server**, and **HTTPS Mobile Web**) radio controller, panadapter, Venture 500/H linear amplifier monitor, and low-latency multi-client LAN/WAN remote station system for the **Yaesu FT-991A**.

## Main Features
| | |
| :--- | :--- |
| [High-contrast touch UI & rolling VFO odometer](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/programmable-buttons-1.png) | [Direct kHz entry & 12-band selector](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/b-sel.png) |
| [Touch CLAR / RIT modal & header readout](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/clar.png) | [Guition JC1060P470C_I_W_Y 7" panel](https://pt.aliexpress.com/item/1005010023056143.html) with RJ45 Ethernet & optional Wi-Fi |
| [Graphical IF DSP / QRM console & SSB Scissor recall](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/real-time-dsp.png) | [Pre-rendered multi-scale Analog Meter (S / PO / SWR / ALC / AMP)](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/calibrated-s-meter.png) |
| [60 FPS segmented LED TX dashboard (Radio & Dual-Stack)](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/multi-variable-tx-monitor.png) | [Dedicated Venture 500/H Amplifier Monitor & control](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/amp-monitoring.png) |
| [On-demand RTL-SDR IF panadapter & waterfall](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/band-scope.png) | [Multi-client LAN / WAN remote operation (`:9911`)](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/remote-operation-client-performance.png) |
| [HTTPS Mobile Web with two-way Opus/ADPCM/PCM16 audio](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/cell-remote.png) | [Built-in Web Configurator (`:8080`) with JSON import/export](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/configurable-buttons-own-http-server.png) |
| Headless Raspberry Pi server (`HEADLESS_ONLY=ON`, native ALSA) | Automatic High-SWR TX disarm, DVS contest keyer, NTP `:00` clock sync, and Tier 2 Soft Quiesce |

* **Dual-Target C11 + LVGL 9.2.2 Core:** Runs natively on the Guition ESP32-P4 7" panel (RJ45 Ethernet + optional ESP32-C6 Wi-Fi) and on Linux (`sim_linux` desktop GUI or zero-GUI headless `--server`).
* **Ultra-Light Headless Raspberry Pi Server (`HEADLESS_ONLY=ON`):** Compiles without SDL2 or LVGL using native ALSA (`libasound2`) with on-demand PCM2903B open/close (0% audio CPU when idle), event-driven `select()`, Q15 fixed-point integer ASRC, and ARMv6-tuned Opus complexity -- running smoothly even on a 512 MB Raspberry Pi B+ v1.2.
* **Smartphone HTTPS Web Remote (`ft991a_web`):** Pure-C local HTTP/WebSocket bridge (`127.0.0.1:8081`, ~1.5 MB RSS, zero external library dependencies) serving a single-screen portrait PWA (tested on iPhone 16 Pro Max / iOS Safari) behind `nginx` TLS. Supports separate RX and TX decks, default-ON S-meter, background speaker RX playback across app switches, Screen Wake Lock, native WebCodecs **Opus (20 kbps)** / **IMA-ADPCM (64 kbps)** / **PCM16 (256 kbps)** two-way audio, single-prompt `HttpOnly` cookie-gated `/ws` auth, and a 3-second TX dead-man's switch.
* **Multi-Client Remote Operation:** By feeding the FT-991A's USB port, one station `SERVER` bridges CAT, full-duplex audio (`PCM16` on LAN / `Opus` or `IMA-ADPCM` on WAN), Venture 500/H telemetry (via low-latency USB serial `115200 8N1` or WebSocket), and on-demand RTL-SDR waterfall to 1 audio client plus multiple `NO AUDIO` companion panels simultaneously.
* **Station Protection & Contest Tools:** Sustained High-SWR auto-disarm (`TX0;PC005;`), unified amp power-limiting interlocks, latched amplifier protection fault alerts, native ControlLink v2 `power.on`/`power.off`, TX-owner dead-man's switch, DVS repeating voice keyer with optional RX mute, Sennheiser SC-60 USB headset MOX/LED integration, and touch-and-hold display/network Soft Quiesce.

## Documentation
| Guide | Contents |
| :--- | :--- |
| **[INSTALL.md](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/docs/INSTALL.md)** | Dependencies (Fedora, RHEL 8, Raspberry Pi OS, ESP-IDF), `/tmp` RAM builds, `ft991a_web` + `nginx` HTTPS proxy, `systemd` services, Split DNS, and OS setup |
| **[MANUAL.md](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/docs/MANUAL.md)** | Complete operator guide: touchscreen HMI, Mobile HTTPS Web UI, button banks, TX dashboard, Amplifier Monitor, DSP/QRM, Scope, Analog Meter, and Web Configurator |
| **[ARCHITECTURE.md](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/docs/ARCHITECTURE.md)** | Hardware pinout (Guition JC1060P470C_I_W_Y), memory discipline, `:9911` protocol, `ft991a_web` WebSocket/WebCodecs bridge, native ALSA backend, and Soft Quiesce |

## Quick Start
```bash
# Linux desktop GUI + web bridge (builds ft991a_sim and ft991a_web)
cmake -B sim_linux/build -S sim_linux && cmake --build sim_linux/build -j
./sim_linux/build/ft991a_sim --help
./sim_linux/build/ft991a_sim                                                     # Remote desktop client

# Raspberry Pi headless shack server + mobile web bridge (native ALSA, RAM build in /tmp)
cmake -S sim_linux -B /tmp/ft991a-build -DHEADLESS_ONLY=ON -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/ft991a-build -j1                                              # Use -j$(nproc) on Pi 3/4/5
mkdir -p sim_linux/build && cp /tmp/ft991a-build/ft991a_sim /tmp/ft991a-build/ft991a_web sim_linux/build/
./sim_linux/build/ft991a_sim --server /dev/ttyRADIO0 --amp-serial /dev/ttyAMP0   # Shack server (:9911, :8080)
./sim_linux/build/ft991a_web --listen 127.0.0.1:8081 --server 127.0.0.1:9911     # Mobile web bridge (:8081)

# ESP32-P4 touchscreen firmware (ESP-IDF >= 5.3)
idf.py set-target esp32p4 && idf.py build && idf.py flash monitor
```

See **[INSTALL.md](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/docs/INSTALL.md)** for full platform dependencies, `nginx` TLS setup, `systemd` units, and OS notes.

## Credits
Coded with the help of Google Gemini "Neon" model.

## License
See the repository's `LICENSE` file for details.
