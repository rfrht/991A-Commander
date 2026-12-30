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
| Automatic High-SWR TX disarm, DVS contest keyer and clock sync | Runs in a meager Raspberry Pi B+ Version 1.2 and onward |

## Documentation
| Guide | Contents |
| :--- | :--- |
| **[INSTALL.md](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/docs/INSTALL.md)** | Full platform setup |
| **[MANUAL.md](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/docs/MANUAL.md)** | Complete operator guide: touchscreen HMI, Mobile HTTPS Web UI, button banks, TX dashboard, Amplifier Monitor, DSP/QRM, Scope, Analog Meter, and Web Configurator |
| **[ARCHITECTURE.md](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/docs/ARCHITECTURE.md)** | Hardware pinout (Guition JC1060P470C_I_W_Y), memory discipline, `:9911` protocol, `ft991a_web` WebSocket/WebCodecs bridge, native ALSA backend, and Soft Quiesce |

## Credits
Coded with the help of Google Gemini "Neon" model.

## License
See the repository's `LICENSE` file for details.
