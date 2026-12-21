# Build, Installation & Deployment Guide

This guide covers building and deploying **FT-991A Commander** on Linux (desktop client or headless station server) and on the **ESP32-P4** touchscreen (`Guition JC1060P470C_I_W_Y`).

---

## 1. Linux Build (`sim_linux`)

The Linux target builds a single binary (`sim_linux/build/ft991a_sim`) that supports all three roles (`LOCAL`, `CLIENT`, and headless `--server`).

### Prerequisites
* CMake >= 3.20, GCC or Clang (`C11`), `pkg-config`
* `SDL2` (`SDL2-devel` / `libsdl2-dev`)
* **Optional (Recommended):**
  * `libopus` -- enables low-bitrate Opus audio over WAN links (otherwise falls back to built-in IMA-ADPCM).
  * `librtlsdr` -- enables live RTL-SDR IF panadapter and waterfall capture (otherwise falls back to synthetic RF test beacons).

#### Fedora
```bash
sudo dnf install -y gcc cmake pkgconf-pkg-config SDL2-devel opus-devel rtl-sdr-devel
```

#### RHEL 8 / Rocky Linux 8 / AlmaLinux 8
Enable CodeReady Linux Builder (CRB) / PowerTools and EPEL first for `opus-devel` and `rtl-sdr-devel`:
```bash
sudo subscription-manager repos --enable codeready-builder-for-rhel-8-$(arch)-rpms
sudo dnf install -y gcc cmake pkgconf-pkg-config SDL2-devel opus-devel rtl-sdr-devel
```

#### Debian / Ubuntu / Raspberry Pi OS
```bash
sudo apt update
sudo apt install -y build-essential cmake pkg-config libsdl2-dev libopus-dev librtlsdr-dev
```

### Configure & Compile
```bash
cmake -B sim_linux/build -S sim_linux
cmake --build sim_linux/build -j
```

Confirm CMake detects the optional libraries during configuration:
* `Opus WAN audio codec ENABLED (libopus found)`
* `RTL-SDR support ENABLED (librtlsdr found)`

*(LVGL v9.2.2 is fetched automatically via CMake `FetchContent` during the first configure.)*

---

## 2. ESP32-P4 Firmware Build (`JC1060P470C_I_W_Y`)

### Prerequisites
* **ESP-IDF >= 5.3** (tested with **ESP-IDF v6.1.1**) with the `esp32p4` toolchain installed and sourced (`export.sh`).
* Managed IDF components declared in `main/idf_component.yml` (`esp_lcd_jd9165`, `esp_lcd_touch_gt911`, `esp_lvgl_port`, `ip101`, `esp_hosted ~2.13.1`, `esp_wifi_remote`) are downloaded automatically on the first build.

### Build & Flash
```bash
idf.py set-target esp32p4
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

### First-Boot Networking (ESP32-P4)
* **RJ45 Ethernet (Recommended):** Plug in an Ethernet cable before or after boot. The onboard IP101GRI PHY obtains an IP via DHCP automatically and is always preferred over Wi-Fi (`route_prio = 100` vs. `50`).
* **ESP32-C6 Wi-Fi (Optional):** Disabled by default to save power and avoid RF noise. Enable it on screen via **Wi-Fi icon -> WI-FI -> WI-FI RADIO switch -> SCAN -> select AP -> CONNECT & SAVE**. Credentials are stored exclusively in NVS (`ft991a_wifi`), never in `buttons.json`.
* **Web Configurator:** Once an IP is acquired, open `http://<panel-ip>:8080` in a browser (long-press the top-right gear icon on the panel to view its exact URL).

---

## 3. Running the Linux Binary

### Local Mode (Direct Shack Desktop)
Connects directly to the FT-991A Enhanced CAT port, USB Audio CODEC, local Venture 500/H WebSocket, and local RTL-SDR:
```bash
./sim_linux/build/ft991a_sim /dev/ttyUSB0
```

### Headless Server Mode (SSH / Shack Host / Raspberry Pi)
Runs strictly in `SERVER` mode without initializing SDL video or LVGL, traps `SIGINT` / `SIGTERM` (`Ctrl+C`) for clean TX disarm (`TX0;MX0;PB00;`), serves up to 8 simultaneous clients on TCP/UDP `:9911`, and keeps the `:8080` Web Configurator running:
```bash
./sim_linux/build/ft991a_sim --server /dev/ttyUSB0
```
Optional CLI profile overrides:
* `--lan` -- force LAN profile (`PCM16` audio, 20 ms fast-meter cadence)
* `--wan` -- force WAN profile (`Opus`/`ADPCM` audio, 80 ms fast-meter cadence)

### Remote Client Mode (Desktop Workstation)
Launch without a serial device, open the top-bar **Wi-Fi / Remote** modal (or `http://localhost:8080`), set role to `CLIENT`, enter the server IP or hostname, and choose `LAN`, `WAN`, or `NO AUDIO`:
```bash
./sim_linux/build/ft991a_sim
```

---

## 4. Operational & OS Notes

### FT-991A Menu Settings
* Set **031 CAT RATE** to `38400 bps` (matching `38400 8N1`).
* Set **032 CAT TOT** to `100 ms` or `1000 ms`.
* Set **033 CAT RTS** to `DISABLE`.
* For audio bridging via USB, ensure the FT-991A rear USB Audio CODEC (`PCM2903B`) is not muted by the host OS mixer.

### Serial & HID Permissions (Linux)
Add your user to the `dialout` group (and `plugdev` / udev rule for `/dev/hidraw*` if using the Sennheiser SC-60 headset button):
```bash
sudo usermod -aG dialout "$USER"
```
Log out and back in for group changes to take effect.

### RTL-SDR Kernel Driver Blacklist
If the Linux DVB TV driver claims the RTL-SDR dongle at boot, blacklist it:
```bash
echo "blacklist dvb_usb_rtl28xxu" | sudo tee /etc/modprobe.d/blacklist-rtlsdr.conf
sudo modprobe -r dvb_usb_rtl28xxu
```

### PulseAudio on RHEL 8
`sim_audio.c` automatically sets `PULSE_LATENCY_MSEC=30` (unless already defined in the environment) to prevent PulseAudio timer-scheduling stalls on Burr-Brown PCM2903B USB Audio CODECs.

### Firewall & WAN Port Forwarding
* **LAN:** Allow inbound **TCP `9911`**, **UDP `9911`**, and (optionally) **TCP `8080`** on the `SERVER` host firewall.
* **WAN:** Forward **TCP `9911`** and **UDP `9911`** on your station router to the `SERVER` host (ideally restricted to your remote client's public IP or tunneled over WireGuard/VPN). Do not expose `:8080` to the public internet.
* **Stability:** Prefer wired RJ45 Ethernet over Wi-Fi on both the station server and the ESP32-P4 panel.
