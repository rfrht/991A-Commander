# Build, Installation & Deployment Guide

This guide covers building and deploying **FT-991A Commander** across all supported platforms:
1. **Linux Desktop GUI** (`ft991a_sim` + `ft991a_web`)
2. **Headless Raspberry Pi Shack Server** (`HEADLESS_ONLY=ON` with native ALSA, `ft991a_web`, `nginx` HTTPS reverse proxy, and `systemd` services)
3. **ESP32-P4 Touchscreen Firmware** (`Guition JC1060P470C_I_W_Y`)

---

## 1. Linux Desktop Build (`sim_linux`)

The default CMake build compiles both `sim_linux/build/ft991a_sim` (desktop GUI client / local shack controller / headless `--server`) and `sim_linux/build/ft991a_web` (local mobile WebSocket/HTTP bridge).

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

#### Debian / Ubuntu (Desktop)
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

*(LVGL v9.2.2 is fetched automatically via CMake `FetchContent` during the first desktop configure.)*

---

## 2. Headless Raspberry Pi Shack Server (`HEADLESS_ONLY=ON`)

On a fresh vanilla **Raspberry Pi OS (Debian Bookworm or Trixie)**, enable `-DHEADLESS_ONLY=ON` to skip LVGL, SDL2, and HID completely. CMake auto-detects `libasound2-dev` and builds `ft991a_sim` with the **native ALSA** backend (zero SDL2/hotplug overhead, 80 ms hardware ring headroom, on-demand PCM2903B open/close, and ARMv6-safe Opus complexity) alongside the lightweight pure-C **`ft991a_web`** mobile bridge (~1.5 MB RSS).

### Install Dependencies (Vanilla Raspberry Pi OS)
```bash
sudo apt update
# Core compilation & headless server + native ALSA + Opus audio
sudo apt install -y git build-essential cmake pkg-config libasound2-dev libopus-dev

# Optional: only needed if plugging an RTL-SDR dongle into the Pi for remote panadapter
sudo apt install -y librtlsdr-dev

# Required for HTTPS Mobile Web UI (iOS Safari AudioWorklet & microphone require TLS)
sudo apt install -y nginx apache2-utils certbot
```
*(If you plan to use HTTP-01 certificate validation on port 80, also install `python3-certbot-nginx`.)*

### Fast RAM Build in `/tmp` (`tmpfs` Trick)
Building inside `/tmp` avoids thousands of small compiler writes to the microSD card and is dramatically faster. If `/tmp` is not already a `tmpfs` on your Pi, you can mount a temporary RAM disk (on 512 MB models such as Pi B+ / Pi Zero, use `size=192M` and compile with `-j1` to avoid OOM; on Pi 3 / 4 / 5, use `-j$(nproc)`):
```bash
# Optional: mount /tmp in RAM if not already tmpfs (check with: df -hT /tmp)
sudo mount -t tmpfs -o size=256M tmpfs /tmp

# Configure & build both ft991a_sim (headless native ALSA) and ft991a_web
cmake -S sim_linux -B /tmp/ft991a-build -DHEADLESS_ONLY=ON -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/ft991a-build -j1    # Use -j$(nproc) on Pi 3 / 4 / 5

# Copy compiled binaries into the repo directory
mkdir -p sim_linux/build
cp /tmp/ft991a-build/ft991a_sim /tmp/ft991a-build/ft991a_web sim_linux/build/
```

Confirm CMake reports during configure:
* `HEADLESS_ONLY enabled - skipping LVGL/GUI/HID build`
* `HEADLESS_ONLY native ALSA backend ENABLED (zero SDL2/hotplug overhead)`
* `Opus WAN audio codec ENABLED (libopus found)`

To rebuild only the mobile bridge after a web-only update:
```bash
cmake --build /tmp/ft991a-build --target ft991a_web -j1
cp /tmp/ft991a-build/ft991a_web sim_linux/build/ft991a_web
```

---

## 3. HTTPS Mobile Web UI (`ft991a_web` + `nginx` TLS)

Modern mobile browsers (especially **iOS Safari**) strictly require a **Secure Context (`https://`)** for both `AudioWorklet` RX playback and `getUserMedia()` microphone TX capture. Run `ft991a_web` bound exclusively to loopback (`127.0.0.1:8081`) behind `nginx` TLS.

### 3.1 Create HTTP Basic Auth Credentials
```bash
sudo htpasswd -c /etc/nginx/.htpasswd_ft991a <your_username>
```

### 3.2 Provision a Trusted TLS Certificate (Let's Encrypt)
* **Standard port 443 (port 80 forwarded to the Pi):**
  ```bash
  sudo certbot certonly --nginx -d radio.example.com
  ```
* **Custom external HTTPS port (e.g., port `1111`, no port 80 exposed -- DNS-01):**
  ```bash
  sudo certbot certonly --manual --preferred-challenges dns -d radio.example.com
  ```
  Create the `_acme-challenge` TXT record Certbot displays, wait for DNS propagation, and press Enter.

### 3.3 Install the `nginx` Reverse-Proxy Config
The repository ships a ready-to-copy reference template at **`deploy/nginx-ft991a.conf`** (configured for Debian Trixie's `http2 on;` syntax, `absolute_redirect off;`, `satisfy any;` passwordless LAN bypass + external Basic Auth, and cookie-authenticated `/ws` so iOS Safari prompts only once on cellular).

```bash
sudo cp deploy/nginx-ft991a.conf /etc/nginx/sites-available/ft991a
sudo nano /etc/nginx/sites-available/ft991a
```
Edit these items in `/etc/nginx/sites-available/ft991a`:
* `listen` port (`1111 ssl` or `443 ssl`), `server_name`, and `ssl_certificate` / `ssl_certificate_key` paths.
* Internal LAN/Wi-Fi `allow` subnet(s) under `satisfy any;` (e.g., `allow 172.16.6.0/24;`). Note: if your router applies SNAT/MASQUERADE to inbound WAN traffic, exclude the router's LAN IP (`deny <router-lan-ip>;`) *above* your LAN `allow` line so external users are always prompted.
* Keep `allow all; auth_basic off;` on `/worklet.js`, `/manifest.json`, `/favicon.ico` / `/apple-touch-icon*.png`, and `location = /ws` (which is enforced by `ft991a_web`'s 128-bit `HttpOnly; SameSite=Strict` `ft991a_ws` cookie, returning `403 Forbidden` to unauthenticated upgrades).

Enable and reload `nginx`:
```bash
sudo ln -sf /etc/nginx/sites-available/ft991a /etc/nginx/sites-enabled/ft991a
sudo nginx -t && sudo systemctl reload nginx
```

*(Note: If you mount `/var/log` on `tmpfs`, add `d /var/log/nginx 0755 www-data adm -` to `/etc/tmpfiles.d/nginx.conf` and run `sudo systemd-tmpfiles --create /etc/tmpfiles.d/nginx.conf` so `/var/log/nginx` is recreated automatically on boot.)*

### 3.4 Seamless Internal LAN Access (Valid TLS Certificate on Wi-Fi)
Connecting directly to `https://<pi-lan-ip>` triggers a certificate hostname mismatch. Keep using the exact same `https://radio.example.com:<port>/` URL on both home Wi-Fi and cellular by configuring:
* **Split-Horizon DNS (Recommended):** Map `radio.example.com` to your Pi's LAN IP on your local router/DNS server (e.g., `address=/radio.example.com/172.16.6.12` in `dnsmasq`, a `local-data:` entry in Unbound, or a Local DNS Record in Pi-hole / AdGuard Home). On iOS Wi-Fi settings for your home SSID, disable *Limit IP Address Tracking* if Safari bypasses local DNS.
* **Hairpin NAT / NAT Reflection (Optional Companion):** Enable NAT reflection on your router's port-forward rule so instant 5G-to-Wi-Fi handovers keep working even while a device still holds a cached public IP.

---

## 4. `systemd` Auto-Start Services (Raspberry Pi / Linux Server)

Reference unit files are versioned under **`deploy/ft991a-sim.service`** (shack server `:9911`/`:8080`) and **`deploy/ft991a-web.service`** (mobile web bridge `127.0.0.1:8081`).

From the repository root, install both units with your active username and directory path:
```bash
REPO_DIR="$(pwd)"
RUN_USER="$(whoami)"

sed -e "s|^User=pi$|User=${RUN_USER}|" -e "s|/home/pi/ft991a-panel|${REPO_DIR}|g"     deploy/ft991a-sim.service | sudo tee /etc/systemd/system/ft991a-sim.service > /dev/null

sed -e "s|^User=pi$|User=${RUN_USER}|" -e "s|/home/pi/ft991a-panel|${REPO_DIR}|g"     deploy/ft991a-web.service | sudo tee /etc/systemd/system/ft991a-web.service > /dev/null

sudo systemctl daemon-reload
sudo systemctl enable --now ft991a-sim.service ft991a-web.service
```

Edit `ExecStart=` in `/etc/systemd/system/ft991a-sim.service` if your serial device paths differ or if using `--amp-ws <IP>` instead of `--amp-serial /dev/ttyAMP0`. Verify both services and sockets:
```bash
systemctl is-active ft991a-sim.service ft991a-web.service
ss -tlnp | grep -E ':(8080|8081|9911)'
journalctl -u ft991a-sim.service -u ft991a-web.service -n 30 --no-pager
```

---

## 5. ESP32-P4 Firmware Build (`JC1060P470C_I_W_Y`)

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

## 6. Running the Linux Binaries Manually

Run `./sim_linux/build/ft991a_sim --help` or `./sim_linux/build/ft991a_web --help` at any time for the complete option summary.

### `ft991a_sim` Launch Modes
```bash
# Local Mode (Direct Shack Desktop)
./sim_linux/build/ft991a_sim /dev/ttyRADIO0 --amp-serial /dev/ttyAMP0

# Headless Server Mode (SSH / Raspberry Pi)
./sim_linux/build/ft991a_sim --server /dev/ttyRADIO0 --amp-serial /dev/ttyAMP0

# Remote Desktop Client Mode (configure host/IP in Wi-Fi modal or http://localhost:8080)
./sim_linux/build/ft991a_sim
```

### `ft991a_sim` CLI Options
| Option / Argument | Description |
| :--- | :--- |
| `RADIO_SERIAL_DEV` | Positional FT-991A Enhanced CAT serial port @ `38400 8N1` (e.g., `/dev/ttyRADIO0` or `/dev/ttyUSB0`) |
| `--server` | Run headless CLI shack server (no SDL/LVGL GUI, `role=SERVER`; implicit when built with `HEADLESS_ONLY=ON`) |
| `--lan` | Override remote profile to LAN (`PCM16` audio, 20 ms fast-meter cadence) |
| `--wan` | Override remote profile to WAN (`Opus`/`ADPCM` audio, 80 ms fast-meter cadence) |
| `--amp-serial <DEV>` | Use Venture 500/H over USB serial @ `115200 8N1` (e.g., `/dev/ttyAMP0`, 20 ms aggressive telemetry) |
| `--amp-ws <IP>` | Use Venture 500/H over WebSocket (`ws://<IP>/ws`, 100 ms safe Wi-Fi timings) |
| `-h`, `--help`, `-?` | Print usage summary and exit |

*Note:* `--amp-serial` and `--amp-ws` are mutually exclusive startup overrides applied after loading `buttons.json` (they do not overwrite `buttons.json` until you click **Save & Live Reload** in the Web Configurator).

### `ft991a_web` CLI Options
| Option | Default | Description |
| :--- | :--- | :--- |
| `--listen <IP:PORT>` | `127.0.0.1:8081` | HTTP/WebSocket bind address (keep on loopback behind `nginx` TLS) |
| `--server <IP:PORT>` | `127.0.0.1:9911` | Target `ft991a_sim --server` TCP/UDP remote-link address |
| `--http-cfg <URL>` | `127.0.0.1:8080` | `ft991a_sim` HTTP `/api/config` endpoint for live deck sync |
| `--config <PATH>` | `buttons.json` | Fallback local JSON path if `:8080` is disabled |
| `-h`, `--help`, `-?` | -- | Print usage summary and exit |

---

## 7. Operational & OS Notes

### FT-991A Menu Settings
* Set **031 CAT RATE** to `38400 bps` (matching `38400 8N1`).
* Set **032 CAT TOT** to `100 ms` or `1000 ms`.
* Set **033 CAT RTS** to `DISABLE`.
* For audio bridging via USB, ensure the FT-991A rear USB Audio CODEC (`PCM2903B`) is not muted by the host OS mixer (`alsamixer` on headless Linux).

### User Groups, udev Symlinks & HID Permissions (Linux)
Add your shack server user to `dialout`, `audio`, and (if using RTL-SDR) `rtlsdr`:
```bash
sudo usermod -aG dialout,audio "$USER"
# If librtlsdr / rtl-sdr udev rules are installed:
sudo usermod -aG rtlsdr "$USER"
```
Log out and back in for group changes to take effect.

When both the FT-991A and the Venture 500/H are connected over USB, create persistent `udev` symlinks (`/dev/ttyRADIO0` and `/dev/ttyAMP0` matched by USB vendor/product/serial via `udevadm info -a -n /dev/ttyUSB0`) so port numbers never swap across reboots. For the Sennheiser SC-60 inline MOX button and TX LED (`1395:0033`), grant `/dev/hidraw*` access:
```bash
echo 'SUBSYSTEM=="hidraw", ATTRS{idVendor}=="1395", ATTRS{idProduct}=="0033", MODE="0666"' | sudo tee /etc/udev/rules.d/99-sc60.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### Audio Backend Environment Overrides
* `FT991A_AUDIO_DEV`: Override the FT-991A audio device (e.g., `plughw:1,0` for native ALSA, or `pulse` on PulseAudio hosts such as RHEL 8 if running `HEADLESS_ONLY=ON`). By default, native ALSA auto-discovers `USB Audio CODEC` / `PCM2903` via `/proc/asound/cards` and opens `plughw:<card>,0` on demand.
* `FT991A_AUDIO_SAMPLES`: Override the audio period size in frames (`240..2400`, rounded to a multiple of 3; default `960` frames = 20 ms on `HEADLESS_ONLY`, `240` frames = 5 ms on desktop).
* **PulseAudio on RHEL 8:** Use `HEADLESS_ONLY=OFF` (SDL2) or set `FT991A_AUDIO_DEV=pulse` so ALSA `plughw:` does not collide with PulseAudio. `sim_audio.c` automatically sets `PULSE_LATENCY_MSEC=30` when using SDL2.

### Venture 500/H Firmware Requirements
* USB Serial ControlLink (`115200 8N1`, `SLCONSOLE` session handshake) and native `power.on` (`cmd = 22`) wake from Quiescent require Venture 500/H firmware supporting ControlLink v2 serial console and `power.on` (219-byte `SETTINGS` schema).
* In WebSocket mode (`--amp-ws`), the same `power.on` (`cmd = 22`) command is used over `ws://<amp-ip>/ws`.

### RTL-SDR Kernel Driver Blacklist
If the Linux DVB TV driver claims the RTL-SDR dongle at boot, blacklist it:
```bash
echo "blacklist dvb_usb_rtl28xxu" | sudo tee /etc/modprobe.d/blacklist-rtlsdr.conf
sudo modprobe -r dvb_usb_rtl28xxu
```

### Firewall & WAN Port Forwarding
* **LAN:** Allow inbound **TCP `9911`**, **UDP `9911`**, your `nginx` HTTPS port (e.g., **TCP `443`** or **`1111`**), and (optionally) **TCP `8080`** on the `SERVER` host firewall. Keep `ft991a_web` bound strictly to `127.0.0.1:8081`.
* **WAN (Desktop / ESP32-P4 Clients):** Forward **TCP `9911`** and **UDP `9911`** on your router (ideally restricted to known IPs or over WireGuard/VPN).
* **WAN (Smartphone HTTPS Web UI):** Forward your `nginx` TLS port (e.g., **TCP `443`** or **`1111`**) to the Raspberry Pi. Never expose raw `:8080` or `:8081` directly to the public internet.
* **Stability:** Prefer wired RJ45 Ethernet over Wi-Fi on both the station server and the ESP32-P4 panel.
