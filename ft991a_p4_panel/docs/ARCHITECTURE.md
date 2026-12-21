# System Architecture & Technical Reference
FT-991A Commander shares a single portable **C11 + LVGL 9.2.2** core (`components/app_core/`) across an embedded **ESP32-P4** touchscreen target (`main/`) and a **Linux** desktop/headless target (`sim_linux/`). Both targets compile strictly under `-std=c11 -Wall -Wextra -Werror`.

---
## 1. Repository Layout
```text
components/app_core/
  include/
    amp_client.h       Venture 500/H ControlLink v2 client API
    audio_bridge.h     48 kHz stereo ASRC ring buffer & tap interface
    btn_store.h        Config structs (banks, TX/Scope decks, amp, remote, scope)
    cat_engine.h       FT-991A CAT state machine, meter LUTs, DSP helpers
    panel_json.h       JSON serialization/persistence (buttons.json)
    remote_link.h      TCP/UDP :9911 multi-client remote protocol API
    scope_dsp.h        4096-pt radix-2 FFT & waterfall color LUT
    ui_panel.h         LVGL 9.2.2 HMI callbacks & update API
    web_ui_html.h      Embedded single-page Web Configurator HTML/JS
    wire_le.h          Shared little-endian wire pack/unpack helpers
  amp_client.c         ControlLink v2 framing, 20 s grace, WAIT resync
  audio_bridge.c       Drift-compensating stereo audio rings (PSRAM on P4)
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

sim_linux/             Linux desktop simulator & headless --server
  sim_main.c           SDL2/headless main loop, serial 38400 8N1, select() wake
  sim_amp_ws.c         Non-blocking RFC 6455 WS client (/ws & /ws/screen wake)
  sim_audio.c          Role-aware SDL2 audio streams (Rig CODEC / System Default)
  sim_hid_sc60.c       Sennheiser SC-60 (1395:0033) hidraw MOX & TX LED driver
  sim_http.c           Non-blocking HTTP :8080 server
  sim_rtlsdr.c         Worker-thread librtlsdr async reader + synthetic RF fallback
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
* **PSRAM Offload (`EXT_RAM_BSS_ATTR`):** All large static buffers (`s_srv_scope_snap`, `s_cli_scope_frame`, `s_aud_ring`, `s_audio_out48_tmp`, `s_scope_*`, `s_rx_ring`, `s_tx_ring`, `s_hann`, `s_fft_re/im`, `s_avg_db`, LVGL draw buffers, and lazily allocated RGB565 dial/scope bitmaps) live in PSRAM (`UI_EXT_BSS` / `RL_EXT_BSS` / `AB_EXT_BSS` / `SCOPE_EXT_BSS`). Mutexes, task stacks, DMA pools, and active control structs stay in internal SRAM.
* **Lock Ordering Invariant:** `p4_display_lock()` (`lvgl_port_lock`) is **always outer** to `s_state_lock` (recursive mutex). Blocking operations (`httpd_stop()`, `esp_sntp_stop()`, `p4_display_set_sleep()`) execute strictly **outside** both locks to prevent 3-way deadlocks with `httpd` POST handlers.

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
| TCP | `8` | `RL_TCP_AMP_STATE` | Server -> All: 28-byte packed `amp_status_t` (immediate on state/power/flash/ws change, else 250 ms) |
| TCP | `9` | `RL_TCP_SCOPE_CFG` | Client -> Server: 32-byte client scope window, HI/ECO flag, IF/gain/PPM/floor/span |
| UDP | `10/11` | `RL_UDP_HB_PING/PONG` | Client <-> Server: RTT, jitter, and loss heartbeat (200 ms LAN / 500 ms WAN) |
| UDP | `12/13/14` | `RL_UDP_AUDIO_*` | Bidirectional 16 kHz mono audio: `PCM16` (10 ms LAN), `OPUS` (20 ms WAN), `ADPCM` (20 ms fallback) |
| UDP | `15` | `RL_UDP_FAST_METER` | Server -> Client: 8-byte peak-accumulated radio meters + `meter_rx_mask` in `m[7]` bits 3..6 (`0x80` presence flag) |
| UDP | `16` | `RL_UDP_AMP_RF` | Server -> Client: 10-byte peak-accumulated amp `in_fwd`, `out_fwd`, `out_rev`, `out_fwd_peak`, `swr` |
| UDP | `17` | `RL_UDP_SCOPE_ROW` | Server -> Client: 12-byte header + `960` (HI) or `480` (ECO peak-decimated) uint8 spectrum columns |

### Multi-Client & Telemetry Guarantees
* **Slot Limits & Audio Lock:** Up to `RL_MAX_SRV_CLIENTS = 8` on Linux (`4` on ESP32-P4). First audio-capable client claims `audio_slot`; subsequent `NO AUDIO` clients join freely, and additional audio-capable clients automatically downgrade to `REMOTE_CODEC_NONE`.
* **Peak-Preserving UDP Accumulators:** Server accumulates window maxima per client slot (`rl_meter_acc_t` / `rl_amp_rf_acc_t`) and flushes at each client's cadence (`20 ms` LAN / `80 ms` WAN) in `remote_link_tick()`, preventing peak loss during Wi-Fi bursts.
* **Freshness & Authority Guards:** In `CLIENT` mode, local `PEAK_HOLD_AGE_MS` expiry is disabled (server is sole authority). Slower TCP `RIG_STATE` / `AMP_STATE` frames do not overwrite fast meter/RF fields while UDP `FAST_METER` (`< 250 ms`) or `AMP_RF` (`< 350 ms`) is active.
* **Ref-Counted Modes & TX-Owner Disarm:** `analog_meter_mode`, `qrm_console_mode`, and `scope_mode` are ref-counted across all active slots. `tx_owner_slot` (with 2 s key-up grace and TX->RX reset) ensures `TX0;MX0;PB00;` safety disarm fires only if the audio owner, TX owner, or last client drops.

---
## 4. FT-991A CAT Engine (`cat_engine.c`)
* **Normal RX/SQ Polling:** `125 ms` round-robin (`IF;`, `TX;`, `BY;`, and paced multi-state button polls; headless `--server` suppresses local button polls since each client polls its own active deck).
* **Reply-Driven Weighted TX Ping-Pong:** On TX entry, replaces fixed polling with reply-driven `{ RM5;, RM6;, RM5;, RM4;, RM5;, TX; }` plus a paced TX button slot (`TX_FAST_POLL_WD_MS = 50 ms` fallback watchdog), raising `RM5;` (PO) to ~40-50 Hz and `RM6;`/`RM4;`/`TX;` to ~14-16 Hz. Headless `--server` uses a 2 ms-capped `select()` on `s_serial_fd` for immediate serial wakeup.
* **Analog Meter Ping-Pong:** Suspends normal polling for continuous active-channel `RM0;`/`RM5;`/`RM6;`/`RM4;` replies, interleaving `TX;` every 15 polls, `RM6;` safety checks during TX, and conservative RX `BY;` (2 Hz) / `IF;` (1 Hz). *(Caveat: if one remote client opens Analog METER, server-side ping-pong temporarily suspends multi-meter TX bars on other clients until METER closes.)*
* **High-SWR Disarm:** Trips when `swr_x10 >= threshold` for at least `SWR_TRIP_STREAK_REQ = 3` consecutive `RM6;` polls spanning `>= SWR_TRIP_MIN_MS = 240 ms`, immediately emitting `PB00;` (if DVS active) + `TX0;PC005;`.
* **NTP Clock Sync:** Fires strictly at `:00` seconds (when epoch >= `1700000000`, idle, and not in TX) on connect, GMT offset change, and every 10 minutes (`DT0...;DT1...;DT2...;`).

---
## 5. Venture 500/H SmartLinear Integration (`amp_client.c`, `sim_amp_ws.c`)
* **ControlLink v2 Binary Protocol:** `ws://<amp-ip>/ws` with `SL` v2 8-byte header + CRC-16/Modbus (`0xA001`) + tail-NUL quirk recovery. Bootstrap handshake: `SNAPSHOT_REQ` -> `SETTINGS_REQ` -> `STREAM_CFG` (`SL_STREAM_INTERVAL_MS = 100 ms`).
* **Lossy Wi-Fi Resilience:** `TCP_NODELAY`, `SO_KEEPALIVE`, `TCP_QUICKACK` re-armed after 16-frame `recv()` drains, progressive reconnect backoff (`500 ms -> 3000 ms`), 20 s silence watchdog, active WS Pings after 8 s idle, 20 s reconnect holdover grace (`~` pill cue without re-firing `cmd_on_operate` or flashing `AMP: LOST`), and `AMP_RF_STALE_MS = 3000 ms`.
* **Stuck-in-WAIT Recovery:** Periodic `SL_CMD_SNAPSHOT_REQ` (`600 ms` initial, `1500 ms` x4, `3000 ms` backoff) forces fresh `SL_MSG_BACKEND_STATE` (`flags & 0x0002`) replies so missed `tx_en = 1` transitions resolve to `AMP: OPER` automatically, and `AMP_STATE_OPERATE` is preserved across brief reconnects while `!tx_enabled_known`.
* **Soft Power-Off & Screen Wake:** `SL_CMD_POWER_OFF (11)` puts the amp into `AMP_STATE_QUIESCENT` (with 2000 ms / 1200 ms wake-bounce guards). Waking from Quiescent opens a non-blocking one-shot WebSocket to `ws://<amp-ip>/ws/screen` and sends `touch:d:240:160` -> `80 ms` -> `touch:u:240:160` -> polite close.

---
## 6. Audio Bridge & RTL-SDR Scope DSP
### Audio Bridge (`audio_bridge.c`, `remote_link.c`)
* **48 kHz Stereo ASRC Rings:** `16384` stereo frames (~341 ms), target fill `2048` frames (~42.6 ms), proportional drift adjustment (`+/-0.5%` step clamp).
* **Remote Resampling:** 3:1 decimation (`48 kHz stereo -> 16 kHz mono`) on TX/capture tap; linear 1:3 upsampling (`16 kHz mono -> 48 kHz stereo`) on decode. Audio pauses cleanly whenever `!rig_online` and mutes cleanly via a static zero chunk when DVS "Mute when calling" is active.

### RTL-SDR Panadapter (`scope_dsp.c`, `sim_rtlsdr.c`)
* **Background Capture:** Persistent `pthread` worker opens `librtlsdr`, configures `300 ksps` (bands `<= 155 kHz` wide) or `1.024 Msps` (wider bands), streams `16384 B` blocks, removes I/Q DC offset, applies a 4096-point Hann window + in-place radix-2 FFT, exponential averaging (`alpha = 0.42`), and DC-bin neighbor interpolation.
* **Display Mapping:** Linear interpolation when zoomed in (`< 1` FFT bin/px) and peak-hold decimation when zoomed out (`>= 1` bin/px) to preserve narrow CW/carrier peaks.

---
## 7. UI Rendering, Meter Ballistics & Tier 2 Soft Quiesce
* **Cached RGB565 Dials:** Analog METER (`612x280`, 342 KB in PSRAM) and Scope mini S-meter (`234x40`) rasterize anti-aliased arcs and ticks once per scale change; needles and peak markers update inside tight bounding boxes.
* **Meter Ballistics (`METER_PHYS_MIN_DT_MS = 8 ms`):**
  * *Analog Needles:* 2-stage S-curve (`45/140 ms` RX/SWR/ALC; `36/120 ms` + `150/360 ms` PEP on Radio PO; `280/400 ms` PEP + `out_fwd_peak_x10` delta crest recovery on Amp PO).
  * *Segmented LED Bars (`led_bar_phys_t`):* Single-stage `30 ms` display glide (`AM_DISP_GLIDE_MS`) tracking the PEP envelope (`160 ms` Radio PO / `280 ms` Amp PO / `240 ms` Amp IN hold) plus 2 s decaying zone-colored peak pips and differential per-segment dirty rendering.
* **Tier 2 Soft Quiesce (`p4_display.c`, `main.c`, `ui_panel.c`):**
  * Triggered by long-pressing the top-left Power icon (blocked during TX / SWR alarm; guarded by `s_pwr_long_press_consumed` + `lv_indev_wait_release()` + 650 ms release-bounce guard).
  * Closes all overlays and modals, blanks GPIO23 PWM to 0%, sends polite `RL_TCP_DISCONNECT` and closes `:9911`, stops `:8080` HTTP and SNTP, issues JD9165 DCS `0x30 0x00` -> `0x28` (20 ms) -> `0x10` (50 ms) Sleep-In, and throttles `app_main` to 50 ms idle ticks while GT911 touch remains active.
  * Tapping or swiping anywhere on the glass resumes JD9165 (`0x11` 120 ms -> `0x29` 20 ms), refreshes LVGL before lighting the backlight, and restores `:9911`, SNTP, and `:8080` (if `http_enabled`).
