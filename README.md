# FT-991A Control Panel & Remote Transceiver System
![Guition ESP32-P4 running FT-991A Commander](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/display-01.jpg)

![Guition ESP32-P4 running Panadapter](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/display-02.jpg)

![Real-Time DSP configuration](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/real-time-dsp.png)

A dual-target (**[ESP32-P4 7" touchscreen](https://pt.aliexpress.com/item/1005010023056143.html)** and **Linux desktop/headless**) radio controller, panadapter, Venture 500/H linear amplifier monitor, and low-latency multi-client LAN/WAN remote station system for the **Yaesu FT-991A**.

## Main Features
| | |
| :--- | :--- |
| [High-contrast touch UI & rolling VFO odometer](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/programmable-buttons-1.png) | [Direct kHz entry & 12-band selector](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/b-sel.png) |
| [Touch CLAR / RIT modal & header readout](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/clar.png) | [Guition JC1060P470C_I_W_Y 7" panel](https://pt.aliexpress.com/item/1005010023056143.html) with RJ45 Ethernet & optional Wi-Fi |
| [Graphical IF DSP / QRM console & SSB Scissor recall](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/real-time-dsp.png) | [Pre-rendered multi-scale Analog Meter (S / PO / SWR / ALC / AMP)](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/calibrated-s-meter.png) |
| [60 FPS segmented LED TX dashboard (Radio & Dual-Stack)](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/multi-variable-tx-monitor.png) | [Dedicated Venture 500/H Amplifier Monitor & control](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/amp-monitoring.png) |
| [On-demand RTL-SDR IF panadapter & waterfall](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/band-scope.png) | [Multi-client LAN / WAN remote operation (`:9911`)](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/remote-operation-client-performance.png) |
| [Built-in Web Configurator (`:8080`) with JSON import/export](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/configurable-buttons-own-http-server.png) | Automatic High-SWR TX disarm, DVS contest keyer, NTP `:00` clock sync, and Tier 2 Soft Quiesce |

* **Dual-Target C11 + LVGL 9.2.2 Core:** Runs natively on the Guition ESP32-P4 7" panel (RJ45 Ethernet + optional ESP32-C6 Wi-Fi) and on Linux (`sim_linux` desktop GUI or headless `--server`).
* **Multi-Client Remote Operation:** By feeding 991A's USB port, one station `SERVER` bridges FT-991A CAT, full-duplex audio (`PCM16` on LAN / `Opus` or `IMA-ADPCM` on WAN), Venture 500/H telemetry (via low-latency USB serial `115200 8N1` or WebSocket), and on-demand RTL-SDR waterfall to 1 audio client plus multiple `NO AUDIO` companion panels simultaneously.
* **Station Protection & Contest Tools:** Sustained High-SWR auto-disarm (`TX0;PC005;`), unified amp power-limiting interlocks, latched amplifier protection fault alerts, native ControlLink v2 `power.on`/`power.off`, TX-owner dead-man's switch, DVS repeating voice keyer with optional RX mute, Sennheiser SC-60 USB headset MOX/LED integration, and touch-and-hold display/network Soft Quiesce.


## Remote operation diagram
![Station diagram](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/diagram.jpg)

## Documentation
| Guide | Contents |
| :--- | :--- |
| **[INSTALL.md](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/docs/INSTALL.md)** | Dependencies (Fedora, RHEL 8, Debian/Raspberry Pi OS, ESP-IDF), building, flashing, launch modes, and network/OS setup |
| **[MANUAL.md](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/docs/MANUAL.md)** | Complete operator guide: touch controls, button banks, TX dashboard, Amplifier Monitor, DSP/QRM, Scope, Analog Meter, and Web UI |
| **[ARCHITECTURE.md](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/docs/ARCHITECTURE.md)** | Hardware pinout (Guition JC1060P470C_I_W_Y), memory discipline, `:9911` TCP/UDP protocol, CAT/Amp/SDR engines, and Soft Quiesce |


## Quick Start
```bash
# Linux desktop / headless server
cmake -B sim_linux/build -S sim_linux && cmake --build sim_linux/build -j
./sim_linux/build/ft991a_sim --help
./sim_linux/build/ft991a_sim --server /dev/ttyRADIO0 --amp-serial /dev/ttyAMP0   # Headless server (USB serial amp)
./sim_linux/build/ft991a_sim --server /dev/ttyUSB0 --amp-ws 172.16.6.182         # Headless server (WebSocket amp)
./sim_linux/build/ft991a_sim                                                     # Remote desktop client

# ESP32-P4 touchscreen firmware (ESP-IDF >= 5.3)
idf.py set-target esp32p4 && idf.py build && idf.py flash monitor
```

See **[INSTALL.md](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/docs/INSTALL.md)** for full platform dependencies and setup steps.

## Credits
Coded with the help of Google Gemini "Neon" model.

## License
See the repository's `LICENSE` file for details.
