# System Architecture & Technical Reference
![Remote Operation Diagram](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/remote-station-diagram.jpg)

FT-991A Commander shares a single portable **C11 + LVGL 9.2.2** core (`components/app_core/`) across an embedded **ESP32-P4** touchscreen target (`main/`), a **Linux** desktop/headless server target (`sim_linux/ft991a_sim`), and a pure-C **Mobile Web Bridge** (`sim_linux/ft991a_web`). All targets compile strictly under `-std=c11 -Wall -Wextra -Werror`.

---
## 1. Repository Layout
```text
components/app_core/
  include/
    amp_client.h       Venture 500/H ControlLink v2 client API
    audio_bridge.h     48 kHz stereo Q15 ASRC ring buffer & tap interface
    btn_store.h        Config structs (banks, TX/Scope decks, amp, remote, scope)
    cat_engine.h       FT-991A CAT state machine, meter LUTs, DSP helpers
    panel_json.h       JSON serialization/persistence (buttons.json)
    remote_link.h      TCP/UDP :9911 multi-client remote protocol API
    scope_dsp.h        4096-pt radix-2 FFT & waterfall color LUT
    ui_panel.h         LVGL 9.2.2 HMI callbacks & update API
    web_ui_html.h      Embedded single-page Web Configurator HTML/JS
    wire_le.h          Shared little-endian wire pack/unpack helpers
  amp_client.c         ControlLink v2 framing, WS/Serial profiles, faults, power-limit interlock
  audio_bridge.c       Drift-compensating Q15 integer stereo audio rings (PSRAM on P4)
  btn_store.c          Descriptor-driven default banks & deck storage
  cat_engine.c         Reply-driven CAT poller, DVS repeater, SWR disarm, NTP
  panel_json.c         cJSON persistence (256 KB max)
  remote_link.c        Multi-client TCP/UDP :9911 transport, Opus/ADPCM/PCM16
  scope_dsp.c          Hann window, 4096-pt FFT, exponential avg, display map
  ui_panel.c           All LVGL screens, 60 FPS LED bars, RGB565 dial renderer

main/                  ESP32-P4 firmware (Guition JC1060P470C_I_W_Y)
  main.c               app_main loop, SPIFFS, HTTP :8080, SNTP, Tier 2 quiesce
  p4_display.h/.c      MIPI-DSI JD9165, GT911 touch, gamma PWM BL, DCS sleep
  p4_net.h/.c          IP101GRI RJ45 Ethernet + optional ESP32-C6 esp_hosted Wi-Fi

sim_linux/             Linux desktop GUI, headless --server, and mobile web bridge
  sim_main.c           SDL2/headless loop, CLI flags, 38400 CAT, event-driven select()
  sim_amp_serial.h/.c  Non-blocking 115200 8N1 ControlLink v2 serial transport (~HUPCL, poll())
  sim_amp_ws.h/.c      Non-blocking RFC 6455 WebSocket client (ws://<ip>/ws)
  sim_audio.h/.c       Native ALSA (HEADLESS_ONLY + HAVE_ALSA) / SDL2 role-aware audio backend
  sim_hid_sc60.c       Sennheiser SC-60 (1395:0033) hidraw MOX & TX LED driver
  sim_http.h/.c        Non-blocking HTTP :8080 server
  sim_rtlsdr.c         Worker-thread librtlsdr async reader + synthetic RF fallback
  web_bridge.c         Pure-C HTTP/RFC 6455 WebSocket local bridge (ft991a_web, :8081 <-> :9911)
  web_mobile_html.h    Embedded portrait Mobile PWA HTML/JS, AudioWorklet, and manifest

deploy/                Versioned reference deployment templates for Raspberry Pi / Linux
  nginx-ft991a.conf    nginx TLS reverse proxy (Basic Auth + LAN satisfy any + /ws cookie handoff)
  ft991a-sim.service   systemd unit for ft991a_sim headless shack server
  ft991a-web.service   systemd unit for ft991a_web mobile bridge
```

---
## 2. ESP32-P4 Hardware Architecture (`JC1060P470C_I_W_Y`)
### Pinout & Peripherals
| Subsystem | Driver / Chip | Pins & Parameters |
| :--- | :--- | :--- |
| **LCD Panel** | JD9165 1024x600 MIPI-DSI | 2 lanes @ 750 Mbps, 52 MHz DPI RGB565, LDO ch3 2500 mV, `LCD_RST = GPIO0`, 2 PSRAM framebuffers |
| **Backlight** | MP3202 active-high PWM | `GPIO23`, LEDC 10-bit @ `1 kHz` (MP3202 EN limit), gamma 2.2 curve (`duty 26..1023` for 10%-100%) |
| **Touch** | GT911 I2C capacitive | `I2C_NUM_0` @ 400 kHz, `SDA = GPIO7`, `SCL = GPIO8`, `INT = GPIO21`, `RST = GPIO22` (`0x5D` / `0x14`) |
| **Ethernet** | IP101GRI RMII PHY | `PHY_ADDR = 1`, `RST = GPIO51`, `MDC = GPIO31`, `MDIO = GPIO52`, `CLK = GPIO50`, `TX_EN = GPIO49`, `TXD0/1 = GPIO34/35`, `CRS_DV = GPIO28`, `RXD0/1 = GPIO29/30` |
| **Wi-Fi (Opt.)** | Onboard ESP32-C6 | `esp_hosted ~2.13.1` + `esp_wifi_remote` over SDIO; off by default; NVS namespace `ft991a_wifi` |
| **CAT UART** | `UART_NUM_1` (optional) | `TX = GPIO20`, `RX = GPIO47`, `38400 8N1` (skipped when `role == CLIENT`) |
| **Storage** | SPIFFS (`storage`) + NVS | `/spiffs/buttons.json` (up to 256 KB); Wi-Fi creds isolated in NVS |

### Memory & Locking Discipline
* **PSRAM Offload (`EXT_RAM_BSS_ATTR`):** All large static buffers (`s_srv_scope_snap`, `s_cli_scope_frame`, `s_aud_ring`, `s_audio_out48_tmp`, `s_scope_*`, `s_rx_ring`, `s_tx_ring`, `s_hann`, `s_fft_re/im`, `s_avg_db`, and lazily allocated RGB565 dial, waterfall, and spectrum grid-cache bitmaps) live in PSRAM (`UI_EXT_BSS` / `RL_EXT_BSS` / `AB_EXT_BSS` / `SCOPE_EXT_BSS`). Mutexes, task stacks, DMA pools, and active control structs stay in internal SRAM.
* **Internal DMA SRAM LVGL Draw Buffers (`p4_display.c`):** Allocates `2 x 24` lines (`96 KB`, `buff_dma = true`) in internal DMA SRAM whenever free internal SRAM `>= 192 KB` and largest block `>= 64 KB`, with automatic runtime fallback to `2 x 50` lines in PSRAM if internal headroom is low.
* **Decoupled Poll / Deferred UI Flush (`main.c`, `ui_panel.c`):** `app_main` runs in two phases so LVGL flushes never stall network or serial polling:
  * *Phase A (`s_state_lock` only):* Polls `p4_net_poll_state()`, UART RX, `remote_link_tick()`, `amp_client_tick()`, and `cat_engine_tick()`. Engine callbacks never touch LVGL directly; they set dirty flags and OR-accumulate `dsp_rx_mask` and `meter_rx_mask`.
  * *Phase B (non-blocking `p4_display_lock(2)` try-lock, or `50 ms` when an HTTP POST config is pending):* Flushes dirty UI snapshots and runs `ui_panel_tick()`.
* **Lock Ordering Invariant:** `p4_display_lock()` (`lvgl_port_lock`) is **always outer** to `s_state_lock` (recursive mutex, wired into `ui_panel_set_state_lock_cb()` for touch-driven mutations). Blocking operations (`httpd_stop()`, `esp_sntp_stop()`, `p4_display_set_sleep()`) and link-change service starts/stops execute strictly **outside** both locks to prevent deadlocks with `httpd` POST handlers.

---
## 3. Remote Protocol (`TCP/UDP :9911`, `RL_PROTO_VER = 1`)
### Framing
* **TCP (`RL_TCP_HDR_SZ = 8 B`):** `magic('F','9') | ver(1) | type(u8) | seq(u16 LE) | plen(u16 LE) | payload (<= 512 B)`
* **UDP (`RL_UDP_HDR_SZ = 12 B`):** `magic('F','9') | ver(1) | type(u8) | session_id(u32 LE) | seq(u16 LE) | plen(u16 LE) | payload (<= 1024 B)`

### Message Types
| Transport | ID | Name | Direction & Purpose |
| :--- | :---: | :--- | :--- |
| TCP | `1` | `RL_TCP_HELLO` | Client -> Server: profile (LAN/WAN), codec caps (`0` = NO AUDIO), timeout |
| TCP | `2` | `RL_TCP_WELCOME` | Server -> Client: accepted flag, effective profile, negotiated codec, SDR present flag, `session_id` |
| TCP | `3` | `RL_TCP_CAT_CMD` | Client -> Server: ASCII CAT command string (`<= 120 B`) |
| TCP | `4` | `RL_TCP_RIG_STATE` | Server -> All: 104-byte packed `cat_rig_state_t` snapshot (60 ms min / 1 s keepalive) |
| TCP | `5` | `RL_TCP_CTRL` | Client -> Server: 9-byte control op (`ANALOG_METER`, `TX_METER_SEL`, `QRM_CONSOLE`, `QRM_SYNC`, `SWR_RESET`, `DVS_TOGGLE`, `DVS_STOP`, `AMP_BYPASS`, `AMP_PWR_LVL`, `AMP_POWER_OFF`) |
| TCP | `6` | `RL_TCP_DISCONNECT` | Either: polite session teardown |
| TCP | `7` | `RL_TCP_CAT_RX` | Server -> All: non-telemetry CAT frame forwarding for client-side multi-state button sync |
| TCP | `8` | `RL_TCP_AMP_STATE` | Server -> All: 28-byte packed `amp_status_t` (`out[1]` bit 3 = `fast_link`, `out[20..23]` = fault/block/val; urgent on change, else 250 ms deferred flush) |
| TCP | `9` | `RL_TCP_SCOPE_CFG` | Client -> Server: 32-byte client scope window, HI/ECO flag, IF/gain/PPM/floor/span |
| UDP | `10/11` | `RL_UDP_HB_PING/PONG` | Client <-> Server: RTT, jitter, and loss heartbeat (200 ms LAN / 500 ms WAN) |
| UDP | `12/13/14` | `RL_UDP_AUDIO_*` | Bidirectional 16 kHz mono audio: `PCM16` (10 ms LAN), `OPUS` (20 ms WAN), `ADPCM` (20 ms fallback) |
| UDP | `15` | `RL_UDP_FAST_METER` | Server -> Client: 8-byte peak-accumulated radio meters + `meter_rx_mask` in `m[7]` bits 3..6 (`0x80` presence flag) |
| UDP | `16` | `RL_UDP_AMP_RF` | Server -> Client: 10-byte peak-accumulated amp `in_fwd`, `out_fwd`, `out_rev`, `out_fwd_peak`, `swr` |
| UDP | `17` | `RL_UDP_SCOPE_ROW` | Server -> Client: 12-byte header + `960` (HI) or `480` (ECO peak-decimated) uint8 spectrum columns |

### Multi-Client & Telemetry Guarantees
* **Slot Limits & Audio Lock:** Up to `RL_MAX_SRV_CLIENTS = 8` on Linux (`4` on ESP32-P4). First audio-capable client claims `audio_slot`; subsequent `NO AUDIO` clients join freely, and additional audio-capable clients automatically downgrade to `REMOTE_CODEC_NONE`.
* **Peak-Preserving UDP Accumulators & Trailing-Sample Flush:** Server accumulates window maxima per client slot (`rl_meter_acc_t` / `rl_amp_rf_acc_t`) and flushes at each client's cadence (`20 ms` LAN / `80 ms` WAN) in `remote_link_tick()`. `rl_amp_rf_acc_t` also preserves the final trailing sample (`has_tail` / `tail_*`) so decay and `0 W` transitions re-arm and flush on the next UDP tick instead of sticking on a peak. Throttled `RL_TCP_AMP_STATE` updates set `amp_state_dirty` and flush cleanly in `remote_link_tick()` after `250 ms`.
* **Freshness & Authority Guards:** In `CLIENT` mode, local `PEAK_HOLD_AGE_MS` expiry is disabled (server is sole authority). Slower TCP `RIG_STATE` / `AMP_STATE` frames do not overwrite fast meter/RF fields while UDP `FAST_METER` (`< 250 ms`) or `AMP_RF` (`< 350 ms` on WS / `< 250 ms` when `fast_link == true`) is active. When a TCP zero-RF update arrives inside that fresh window, `CLIENT` latches `remote_tcp_zero_pending` and executes the zero once the window expires (cancelled by any new live UDP RF frame), backed by a `CLIENT` stale-RF watchdog (`3000 ms` WS / `800 ms` Serial).
* **Ref-Counted Modes & TX-Owner Disarm:** `analog_meter_mode`, `qrm_console_mode`, and `scope_mode` are ref-counted across all active slots. `tx_owner_slot` (with 2 s key-up grace and TX->RX reset) ensures `TX0;MX0;PB00;` safety disarm fires only if the audio owner, TX owner, or last client drops.

---
## 4. FT-991A CAT Engine (`cat_engine.c`)
* **Normal RX/SQ Polling & Hidden-Deck Suppression:** `125 ms` round-robin (`IF;`, `TX;`, `BY;`, and paced multi-state button polls). Headless `--server` suppresses local button polls since each client polls its own active deck; opening the **Amplifier Monitor** (`amp_mon_mode`) likewise suppresses hidden Main-deck and TX-deck button polls across both `LOCAL` and `CLIENT` modes and invalidates active-bank polls on exit for immediate refresh.
* **Reply-Driven Weighted TX Ping-Pong:** On TX entry, replaces fixed polling with reply-driven `{ RM5;, RM6;, RM5;, RM4;, RM5;, TX; }` plus a paced TX button slot (`TX_FAST_POLL_WD_MS = 50 ms` fallback watchdog), raising `RM5;` (PO) to ~40-50 Hz and `RM6;`/`RM4;`/`TX;` to ~14-16 Hz.
* **Event-Driven Headless `select()` (`sim_main.c`):** The headless server loop collects every active descriptor (`s_serial_fd`, `sim_amp_serial_get_fd()`, `sim_amp_ws_get_fd()`, `remote_link_get_poll_fds()`, and `sim_http_get_poll_fds()`) and sleeps in `select()`, waking immediately on any serial or socket RX while capping idle timers at `5 ms` (TX / fast meters / Scope / active audio), `15 ms` (connected idle RX/SQ), and `25 ms` (no clients).
* **Analog Meter Ping-Pong:** Suspends normal polling for continuous active-channel `RM0;`/`RM5;`/`RM6;`/`RM4;` replies, interleaving `TX;` every 15 polls, `RM6;` safety checks during TX, and conservative RX `BY;` (2 Hz) / `IF;` (1 Hz). *(Caveat: if one remote client opens Analog METER, server-side ping-pong temporarily suspends multi-meter TX bars on other clients until METER closes.)*
* **High-SWR Disarm:** Trips when `swr_x10 >= threshold` for at least `SWR_TRIP_STREAK_REQ = 3` consecutive `RM6;` polls spanning `>= SWR_TRIP_MIN_MS = 240 ms`, immediately emitting `PB00;` (if DVS active) + `TX0;PC005;`.
* **NTP Clock Sync:** Fires strictly at `:00` seconds (when epoch >= `1700000000`, idle, and not in TX) on connect, GMT offset change, and every 10 minutes (`DT0...;DT1...;DT2...;`).

---
## 5. Venture 500/H SmartLinear Integration (`amp_client.c`, `sim_amp_serial.c`, `sim_amp_ws.c`)
* **Exclusive Transport Selection (`amp.transport`):** Runs strictly **EITHER** USB Serial (`"serial"`, default `/dev/ttyAMP0`) **OR** WebSocket (`"ws"`, `ws://<amp-ip>/ws`) with zero background traffic on the inactive transport. Both share the same ControlLink v2 framing (`SL` 8-byte header + LE payload + Modbus CRC-16 `0xA001` + tail-NUL recovery) with minimum-length payload checks (`ACK >= 6 B`, `SETTINGS >= 217 B` for 217/218/219+ B firmware, `BACKEND_RF >= 22 B`, `BACKEND_STATE >= 26 B`, `BACKEND_EVENT >= 18 B`).
* **USB Serial Profile (`AMP_LINK_SERIAL`, `sim_amp_serial.c` -- Aggressive):**
  * Opens `amp.serial_dev` at `115200 8N1` raw with `HUPCL` cleared (prevents ESP32 DTR/RTS reset), `VMIN = 1, VTIME = 0`, `O_NONBLOCK`, non-blocking `poll()` (`POLLIN | POLLHUP | POLLERR | POLLNVAL`), streaming `SL` deframer (`plen <= 2048`), and `500 ms -> 2000 ms` reconnect backoff.
  * **Session Handshake & KeepAlive:** Sends raw 11-byte magic (`00 53 4C 43 4F 4E 53 4F 4C 45 FF` = `0x00 "SLCONSOLE" 0xFF`) + `SL_CMD_SNAPSHOT_REQ (1)` every `350 ms` until `SL_MSG_SETUP (4)` confirms the session (magic stops once active), completes `SETTINGS_REQ (2)` -> `STREAM_CFG (4)` at `20 ms` (~25 Hz native RF stream), and sends empty `SL_MSG_KEEP_ALIVE (3)` (10 B) every `2000 ms` (timer reset on any outgoing command). Re-handshakes automatically if TX is idle `>= 14 s` (before the controller's 15 s CAT revert) or RX is silent `>= 4.5 s` (idle controller emits KA every ~3 s). Sets `fast_link = true`, `7.5 s` silence watchdog + `3 s` grace, `800 ms` stale RF zero, `350/700/1500 ms` WAIT resync, and `1500 ms` fault resync.
* **WebSocket Profile (`AMP_LINK_WS`, `sim_amp_ws.c` -- Safe Wi-Fi):**
  * Connects to `ws://<amp-ip>/ws` with `TCP_NODELAY`, `SO_KEEPALIVE`, `TCP_QUICKACK` re-armed after 16-frame `recv()` drains, `500 ms -> 3000 ms` backoff, active WS Pings after `8 s` idle, `STREAM_CFG` at `100 ms`, `20 s` silence watchdog + `10-20 s` grace (`~` pill cue), `3000 ms` stale RF zero, `600/1500/3000 ms` WAIT resync, and `3000 ms` fault resync.
* **Native Soft Power-Off & Wake:** `SL_CMD_POWER_OFF (11)` enters `AMP_STATE_QUIESCENT` (with `2000 ms` / `1200 ms` wake-bounce guards). Tapping `AMP: OFF` in `AMP_STATE_QUIESCENT` sends native ControlLink v2 `SL_CMD_POWER_ON (22)` directly over the active Serial or WebSocket link (no secondary `/ws/screen` socket) and arms a 15 s bounded `wake_sync_active` snapshot re-sync (`500/1000 ms` Serial, `800/1500 ms` WS), backed by a self-healing PSU-voltage contradiction check (`>= 25.0 V` after `< 15.0 V` discharge or `+2.0 V` rise).
* **Protection Faults & Unified Power-Limit Interlock:**
  * Decodes `SL_MSG_BACKEND_EVENT (12)` (`flags & 0x0002`) for latched `AMP_FAULT_* (1..11)` and `SL_MSG_BACKEND_STATE` `block_reason (1..6)`. Latched faults persist across `OPERATE` transitions until an explicit clear event (`fault_type == 0`), `OFFLINE`, `QUIESCENT`, or quiet close, blocking `bypass.toggle` and `amp_stby_only` buttons.
  * Diff-only `applied_pwr_lim` (`UNKNOWN` / `OPER` / `FULL`) maps `OPERATE` and confirmed `WAIT` -> `cmd_on_operate` (25 W cap) and `STANDBY` / `QUIESCENT` -> `cmd_on_standby` (100 W). Unconfirmed `SETTINGS` before `flags & 0x0002` never fires `cmd_on_operate` prematurely; an unreachable amp at startup (`3.5 s` Serial handshake timeout or WS connect failure) resolves once to 100 W while still capping to 25 W if the amp later comes online; latched faults and link-loss grace/OFFLINE hold the last applied limit untouched.

---
## 6. Audio Bridge, Native ALSA Headless Backend & RTL-SDR Scope DSP
### Audio Bridge (`audio_bridge.c`, `remote_link.c`, `sim_audio.c`)
* **48 kHz Stereo Q15 Integer ASRC Rings:** `16384` stereo frames (~341 ms), target fill `2048` frames (~42.6 ms), proportional drift adjustment (`+/-0.5%` step clamp) computed in Q15 fixed-point integer arithmetic (zero 64-bit `double` math in the per-sample loop).
* **Server RX-Ring Bypass:** In `REMOTE_ROLE_SERVER`, `audio_bridge_set_rx_ring_enabled(false)` feeds capture audio straight into `remote_link`'s tap without copying into the unused local playback ring.
* **Native ALSA Headless Backend (`HEADLESS_ONLY=1` + `HAVE_ALSA=1`):** Replaces SDL2 on headless Linux builds (eliminating SDL2's hardcoded 10 ms 2-period xruns and 1 Hz hotplug thread). Discovers the FT-991A PCM2903B from `/proc/asound/cards` (`plughw:<card>,0`, overridable via `FT991A_AUDIO_DEV`), opens `960`-frame periods (20 ms) x 4 periods (`3840` frames = 80 ms hardware buffer), and uses dedicated capture/playback `pthread`s with fatal USB disconnect recovery.
* **True On-Demand Server Audio (`sim_main.c`):** In `REMOTE_ROLE_SERVER`, `compute_want_audio()` keeps both ALSA PCM handles completely closed (0% audio CPU and 0 USB isochronous IRQs) whenever the rig is offline or no audio-capable client is connected (`codec == REMOTE_CODEC_NONE`), opening on demand when an audio client attaches and retrying every 3 s if the USB CODEC was temporarily unplugged.
* **Remote Resampling & ARMv6 Opus Tuning:** Exact 3:1 decimation (`48 kHz stereo -> 16 kHz mono`) on TX/capture tap and linear 1:3 upsampling (`16 kHz mono -> 48 kHz stereo`) on decode. Audio pauses cleanly whenever `!rig_online` and mutes via a static zero chunk when DVS "Mute when calling" is active. Non-NEON ARM targets (`__arm__ && !__ARM_NEON`) automatically set `OPUS_SET_COMPLEXITY(1)` (4 on x86_64/ARM64).

### RTL-SDR Panadapter (`scope_dsp.c`, `sim_rtlsdr.c`)
* **Background Capture:** Persistent `pthread` worker opens `librtlsdr`, configures `300 ksps` (bands `<= 155 kHz` wide) or `1.024 Msps` (wider bands), streams `16384 B` blocks, removes I/Q DC offset, applies a 4096-point Hann window + in-place radix-2 FFT, exponential averaging (`alpha = 0.42`), and DC-bin neighbor interpolation.
* **Display Mapping:** Linear interpolation when zoomed in (`< 1` FFT bin/px) and peak-hold decimation when zoomed out (`>= 1` bin/px) to preserve narrow CW/carrier peaks.

---
## 7. UI Rendering, Meter Ballistics & Tier 2 Soft Quiesce
* **Cached RGB565 Dials & Zero-Copy Scope Rendering:** Analog METER (`612x280`, 342 KB in PSRAM) and Scope mini S-meter (`234x40`) rasterize anti-aliased arcs and ticks once per scale change with tight needle bounding boxes. The Scope waterfall uses a zero-copy circular ring buffer (`s_scope_wf_head` + two stacked `lv_image` slices with alternating 2-slot descriptors, writing only `1.9 KB/row` instead of a `490 KB` `memmove`) and a lazily allocated PSRAM spectrum grid cache (`s_scope_spec_bg_buf`) rebuilt only when display window or valid bounds change.
* **Meter Ballistics (`METER_PHYS_MIN_DT_MS = 8 ms`):**
  * *Analog Needles:* 2-stage S-curve (`45/140 ms` RX/SWR/ALC; `36/120 ms` + `150/360 ms` PEP on Radio PO; Amp PO matches Radio `150/360 ms` PEP when `fast_link == true` over USB Serial, or widens to `280/400 ms` PEP over WebSocket, with `out_fwd_peak_x10` delta crest recovery).
  * *Segmented LED Bars (`led_bar_phys_t`):* Single-stage `30 ms` display glide (`AM_DISP_GLIDE_MS`) tracking the PEP envelope (`160 ms` Radio PO; Amp PO/IN match `160 ms` when `fast_link == true`, or widen to `280 ms` PO / `240 ms` IN over WebSocket) plus 2 s decaying zone-colored peak pips and differential per-segment dirty rendering.
* **Tier 2 Soft Quiesce (`p4_display.c`, `main.c`, `ui_panel.c`):**
  * Triggered by long-pressing the top-left Power icon (blocked during TX / SWR alarm; guarded by `s_pwr_long_press_consumed` + `lv_indev_wait_release()` + 650 ms release-bounce guard).
  * Closes all overlays and modals, blanks GPIO23 PWM to 0%, sends polite `RL_TCP_DISCONNECT` and closes `:9911`, stops `:8080` HTTP and SNTP, issues JD9165 DCS `0x30 0x00` -> `0x28` (20 ms) -> `0x10` (50 ms) Sleep-In, and throttles `app_main` to 50 ms idle ticks while GT911 touch remains active.
  * Tapping or swiping anywhere on the glass resumes JD9165 (`0x11` 120 ms -> `0x29` 20 ms), refreshes LVGL before lighting the backlight, and restores `:9911`, SNTP, and `:8080` (if `http_enabled`).

---
## 8. Mobile Web Bridge Architecture (`ft991a_web`)
`sim_linux/web_bridge.c` + `sim_linux/web_mobile_html.h` form a standalone pure-C local bridge daemon (~1.5 MB RSS, zero external library dependencies beyond `libc`/`pthread`/`m`, with built-in FIPS 180-4 SHA-1 and Base64 for RFC 6455) that translates between a smartphone browser over HTTPS/WSS (`nginx -> 127.0.0.1:8081`) and the shack server (`127.0.0.1:9911`).

### HTTP Routes & Cookie-Gated WebSocket Security
* **Static Routes:** Serves `/` (portrait PWA HTML/JS/CSS), `/worklet.js` (`AudioWorkletProcessor`), and `/manifest.json`.
* **Single-Prompt Auth Handoff:** At startup, `ft991a_web` reads 16 random bytes from `/dev/urandom` into a 32-hex session token (`ws_token`). Authorized `GET /` responses (after `nginx` passes LAN `satisfy any` or Basic Auth) emit `Set-Cookie: ft991a_ws=<token>; Path=/; HttpOnly; SameSite=Strict` (adding `; Secure` whenever `X-Forwarded-Proto: https` is present) with `Cache-Control: no-store`. `GET /ws` verifies `ft991a_ws` in constant time (`ct_streq`) and rejects missing or invalid cookies with `403 Forbidden`, allowing `nginx` to set `auth_basic off;` on `/ws` so iOS Safari never shows a second password prompt on `wss://`. If `ft991a_web` restarts and rotates its token, the browser automatically runs `fetch('/', { credentials: 'same-origin', cache: 'no-store' })` before reconnecting.

### On-Demand `:9911` Lifecycle, Guarded Preemption & Split Watchdog
* **Zero Idle Load:** Keeps `:9911` closed while no browser WebSocket is active. On `/ws` connect, fetches deck config from `http://127.0.0.1:8080/api/config` (falling back to `--config buttons.json`) and connects to `:9911` as `NO AUDIO` (`cli_caps = 0`) so opening the phone never steals `audio_slot` from a desktop client.
* **Audio Negotiation & Zero-Transcode Binary Tags:** When the browser requests audio (`{"t":"aud","en":1,"m":"opus"|"adpcm"|"pcm16"}`), `ft991a_web` reconnects on loopback (< 20 ms) with matching capability flags (`RL_CAP_OPUS | RL_CAP_ADPCM`, `RL_CAP_ADPCM`, or `RL_CAP_PCM16 | RL_CAP_ADPCM`), reporting `ab: 1` (`AUDIO BUSY`) if the server downgrades to `REMOTE_CODEC_NONE`. Binary WebSocket frames use a 1-byte codec tag:
  * `0x01`: 164-byte IMA-ADPCM 20 ms block (zero-transcode passthrough <-> `RL_UDP_AUDIO_ADPCM`).
  * `0x02`: 16 kHz mono signed 16-bit LE PCM (<-> `RL_UDP_AUDIO_PCM16`, with local ADPCM transcode fallback if the server is running `--wan`).
  * `0x03`: Raw RFC 6716 Opus frame (zero-transcode passthrough <-> `RL_UDP_AUDIO_OPUS`).
* **Guarded Single-Operator Preemption:** Evicts an idle browser tab with close code `4001` (stopping auto-reconnect on the displaced tab) and rejects newcomers with `4002` whenever the active session is in TX or DVS.
* **Split TX/RX Dead-Man's Switch:** Enforces a strict **3 s** watchdog (`WS_TX_HB_TIMEOUT_MS`) while `is_tx`, `dvs_active`, or `ws_tx_keyed` is active (firing `cmd_mox_off` + `TX0;MX0;PB00;` + `RL_CTRL_DVS_STOP` + `RL_TCP_DISCONNECT`). During RX, sends RFC 6455 Ping (`0x09`) every **2 s** with a **10 s** timeout (`WS_RX_HB_TIMEOUT_MS`) so iOS Safari's native WebSocket Pong replies keep background RX audio alive even when JS `setInterval` timers are throttled.
* **Browser Audio Pipeline & S-Meter/Poll Hygiene:** The PWA probes WebCodecs `AudioDecoder`/`AudioEncoder` (`16 kHz` or `48 kHz` with automatic 3:1 resampling) and routes `AudioWorkletNode` (dynamic `sampleRate` resampling + proportional drift jitter ring + 2 s worklet heartbeat) into `MediaStreamAudioDestinationNode -> <audio autoplay playsinline>` with `MediaSession` metadata for background playback. S-meter defaults ON (`smeter_user_req = true`) while paced active-bank multi-state polling (`150 ms` initial / `1000 ms` periodic) stays active and `REMOTE_CTRL_ANALOG_METER = 0` automatically releases on TX entry/key-down so TX meters are never starved.
