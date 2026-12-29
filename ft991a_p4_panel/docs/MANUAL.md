# Operator Manual
This manual covers every control, screen, gesture, and configuration option in **FT-991A Commander** (ESP32-P4 touchscreen, Linux desktop client, Built-in Web Configurator, and the Smartphone HTTPS Mobile Web UI).

---
## 1. Top Header Bar
From left to right across the 1024x70 header:

| Control | Short Tap | Long Press (Hold) | Notes |
| :--- | :--- | :--- | :--- |
| **Power Icon** (circle, far left) | Powers FT-991A ON (`PS1;WAIT1200;PS1;`) or OFF (`PS0;`) | **Tier 2 Soft Quiesce** (sleeps display & stops all network traffic) | Red = rig offline, Green = rig online, Amber = macro running. Long-press is blocked during active TX or SWR alarm. |
| **VFO Frequency** (rolling odometer) | Opens **Direct Frequency & Band Selector** | Opens **RX Clarifier (CLAR / RIT)** modal | Green in RX, Red in TX, `CAT OFFLINE` when disconnected. Shows amber `CLAR +/-Hz` directly above `MHz` when active. |
| **Step Pill** (`DOWN` / `UP`) | Steps VFO `-1 kHz` / `+1 kHz` (`+/-10 kHz` in FM / C4FM) | Hold to repeat steps continuously | Disabled during TX or when rig is offline. |
| **Wi-Fi / Remote Pill** | Opens **Remote Operation (`:9911`)** modal | -- | Color shows link quality: Gray = Local / Server waiting, Green = Good, Yellow = Degraded, Red = Poor / Disconnected. |
| **Mode Pill** (`USB`, `LSB`, etc.) | Opens **12-Mode Selector** overlay | -- | Yellow in RX, Red in TX. |
| **State & Timer Pill** | Status readout only | -- | `RX mm:ss` (green), `SQ mm:ss` (blue), `TX mm:ss` (red; flashes red/white once TX exceeds `tx_warn_sec`), or `OFFLINE`. |
| **AF Gain Pill** (`-` / speaker / `+`) | `-` / `+` steps RX volume by 50% (0%-800%); center icon toggles Mute | Hold `-` / `+` to repeat | Automatically hidden when `NO AUDIO` mode is enabled (default on ESP32-P4). |
| **Settings Gear** (far right) | Toggles built-in `:8080` Web Configurator ON / OFF | Opens **Panel & Web Config** modal (URL + Backlight slider) | Green = HTTP running, Gray = HTTP stopped. Backlight slider (10%-100%) appears on ESP32-P4 and saves on release. |

### Using Tier 2 Soft Quiesce (Power Icon Hold)
1. **To Quiesce:** Touch and hold the top-left **Power** icon (~0.4 s) until the screen goes dark, then lift your finger. This does **not** turn off the FT-991A; it puts the display glass to sleep, closes the `:9911` remote link, and stops the `:8080` Web Configurator and SNTP so the panel generates zero network traffic.
2. **To Wake:** Tap or swipe anywhere on the dark glass. The screen lights cleanly in ~200-350 ms and automatically reconnects to the server and restarts `:8080` (if enabled).
3. Unlike the optional inactivity sleep timer (which wakes automatically on TX), a manually quiesced panel stays dark even if another workstation transmits.

---
## 2. Main Button Deck & Banks
* **Switching Banks:** Tap any bank tab across the top of the deck, or **swipe left / right** anywhere on the 5x3 button grid.
* **Button Types:**
  * **Momentary:** Sends one CAT command or macro string (supports `WAIT<ms>;` delays, e.g., `PS1;WAIT1200;PS1;`).
  * **Multi-State / Radio Sync:** Cycles through 2-5 states (`NB`, `DNR`, `PREAMP`, `AGC`, `POWER`, etc.) and polls the transceiver automatically to stay in sync. An active non-zero state highlights with a green border.
  * **DVS Contest Repeater:** Tap to start auto-repeating FT-991A DVS voice channel (`PB01;`-`PB05;`) with a live countdown (`TX CH1` / `NEXT 5s`). Tap again (or hit `STOP DVS`) to abort. Enable **Mute when calling** in the Web Configurator to silence RX audio during DVS transmissions.
  * **Software `REV;` (Repeater Input Listen):** Any momentary button with command `REV;` queries the active FM repeater offset (`EX080`-`EX083`) and tunes to the repeater input frequency (orange border); tap again to return to the repeater output/memory channel.
* **Offline & Bypass Lockouts:** If the rig drops offline after being connected, the panel returns to Bank 1 and grays out rig controls. Buttons marked **Byp** (`amp_stby_only`, e.g., `PWR 100W`) remain grayed out whenever the amplifier is not confirmed in Bypass or Quiescent.

---
## 3. Header Overlays (Frequency, Mode, CLAR, Remote & Wi-Fi)

* **Direct Frequency & Band Selector:** Enter frequency in **kHz** (e.g., `7135` -> `7.135 MHz`, `145410` -> `145.410 MHz`, valid `30`-`470000 kHz`) and tap `ENT`, or tap any of the 12 band buttons (`1.8` through `430 MHz`) on the right.
* **Mode Selector:** 12 one-tap operating modes (`LSB`, `USB`, `AM`, `CW-LSB`, `CW-USB`, `FM`, `RTTY-LSB`, `RTTY-USB`, `C4FM`, `DATA-LSB`, `DATA-USB`, `DATA-FM`) with the active mode highlighted in green.
* **RX Clarifier (CLAR):** Long-press the VFO frequency to open the floating CLAR card. Tap or hold `-` / `+` for 10 Hz steps, toggle `CLAR: ON/OFF`, or tap `CLEAR` (`RC;`).
* **Remote Operation Modal:** Cycle **MODE** (`LOCAL` -> `SERVER` -> `CLIENT`) and **CAPABILITIES** (`LAN (PCM16)` -> `WAN (OPUS)` -> `NO AUDIO`), edit the **Server Host/IP** via the on-screen keyboard, view live RTT/Loss/Jitter/kbps stats, and tap **APPLY & SAVE**.
* **Network & Wi-Fi Modal (ESP32-P4):** Open via the **WI-FI** button inside the Remote modal. Shows live RJ45 Ethernet status/IP, the **WI-FI RADIO** flip switch, **SCAN** button, RSSI-sorted AP list, SSID/Password fields (password field always opens blank for hygiene; tap `SHOW` to preview), and **CONNECT & SAVE**.

---
## 4. Bottom Footer Bar & Instrument Overlays
The bottom status bar shows the active operating mode (`VFO`, `MEM 001 | TAG`, `MTUNE`, etc.) on the left and up to five instrument pills on the right:

### `AMP` & `LOW / HIGH` Pills (Venture 500/H)
* **`AMP` Pill Colors:**
  * Gray `AMP: OFF` -- Offline / disconnected (flashes red/white `AMP: LOST` twice on unexpected loss).
  * Flashing Red/White `FLT: ...` -- Latched protection fault (`FLT: INP`, `FLT: PWR`, `FLT: SWR`, `FLT: GAIN`, `FLT: TEMP`, `FLT: VOLT`, `FLT: IDD`, `FLT: SENS`, `FLT: FAN`, `FLT: PSU`, `FLT: LINK`). Persists until cleared on the amplifier; `AMP: LOST` takes priority if comms drop.
  * Blue `AMP: OFF` -- Quiescent soft-off (48 V PSU off, ControlLink alive).
  * Cyan `AMP: BYP` -- Bypass (48 V PSU on, RF bypassed).
  * Yellow `WAIT` -- Warming up / PSU stabilizing (auto-recovers to `OPER`).
  * Green `AMP: OPER` -- Active operate mode (automatically sends `cmd_on_operate` drive limiter).
  * Amber border + `~` suffix (`AMP: OPER~`) -- Brief link reconnect holdover (up to 20 s on WebSocket, 3 s on Serial; power limits stay held safely).
* **`AMP` Pill Gestures:**
  * **Short-tap:** Toggles Bypass <-> Operate, wakes the amp from Quiescent via native `power.on`, or -- while a **protection fault** is flashing -- opens the **Amplifier Monitor** in display-only mode to inspect the exact trip reading (never sends bypass or rearm).
  * **Long-press:** Powers the amp off into Quiescent (`AMP: OFF...`).
* **Power-Limiting Interlock:** `OPERATE` and confirmed `WAIT` apply `cmd_on_operate` (e.g., 25 W drive cap); `BYP`, `QUIESCENT`, or an unreachable amp at startup apply `cmd_on_standby` (100 W). Latched protection faults and link-loss holdover preserve the active limit until cleared or restored, and `Byp`-gated buttons stay locked during wake, holdover, or active faults.
* **`LOW / HIGH` Pill Gestures:** **Short-tap** toggles amplifier power level when active. **Long-press** opens or closes the dedicated **Amplifier Monitor** page (works in any amp state and stays open during TX).

### Dedicated Amplifier Monitor (2-Column 60 FPS LED View)
* **Status Header:** Displays `OPERATE LOW/HIGH`, `BYPASS LOW/HIGH`, contextual `WAIT (PSU)` / `WAIT (BAND)` / `WAIT (CFG)`, `QUIESCENT`, `OFFLINE`, or flashing red/white fault details (e.g., `FLT: SWR 1:3.2`, `FLT: INP 35.2W`, `FLT: TEMP 55C`).
* **Left Column (RF Metering):** `AMP OUTPUT` (auto-scales `LOW` 0-450 W / `HIGH` 0-550 W with `PK` readout), `AMP SWR` (1.0-3.0 + `REF` watts), and logarithmic `INPUT POWER` (0-40 W). When the server is linked to the amplifier over USB serial, meter ballistics automatically tighten to match the FT-991A radio bars.
* **Right Column (PSU & Thermal):**
  * `IDD CURRENT` (linear 0-12 A, 36 LEDs): dynamic zones (`LOW`: Green 0.0-6.9 A / Yellow 7.0-8.9 A / Red >= 9.0 A; `HIGH`: Green 0.0-5.9 A / Yellow 6.0-7.9 A / Red >= 8.0 A).
  * `FAN` (0-100%), `TEMPERATURE` (20-60 C), and `VOLTAGE` (30-60 V with dynamic green band: 40-45 V in `LOW`, 50-55 V in `HIGH`).
* Hidden Main-deck and TX-deck CAT button polls are paused automatically while Amplifier Monitor is open and refresh immediately upon closing. Tap `CLOSE` (top right) or long-press `LOW`/`HIGH` again to exit.

### `DSP / QRM` Console & SSB DSP Scissor
* **Live Passband Scope:** Visualizes active IF passband, nominal flat reference, Contour cut/boost curve, and Manual Notch V-cut.
* **Controls:** Sliders for **IF WIDTH (`SH`)**, **IF SHIFT (`IS`)**, **CONTOUR** (with toggle + `-15 dB` Down / `+15 dB` Up pills), and **MAN NOTCH** (with toggle), plus bottom bezel buttons (`FLAT`, customizable `Preset 1` & `Preset 2`, `NB`, `DNF`, `BACK`).
* **SSB DSP Scissor (Top Center Pill, LSB/USB only):** Appears in both the **DSP/QRM** and **SCOPE** headers.
  * **Short-tap** cycles `FLAT` (gray) -> `DSP 1` (white) -> `DSP 2` (light blue) to compare or toggle two volatile custom DSP+CLAR setups against a flat 3200 Hz passband.
  * **Long-press** while on `DSP 1` or `DSP 2` captures the transceiver's live IF Width, Shift, Contour, Notch, and CLAR settings into that slot (flashes green when saved).

### `SCOPE` (RTL-SDR Panadapter & Waterfall)
* **Tap-to-Tune:** Tap anywhere on the spectrum or waterfall to QSY directly to that frequency (snaps to `1 kHz` SSB, `100 Hz` CW/DATA/RTTY, `5 kHz` AM, `10 kHz` FM/C4FM).
* **Header Controls:** Band/span readout, SSB DSP Scissor pill, **Lightning Bolt (`HI` / `ECO`)** toggle in remote client mode (`HI` = 960 px @ 15 fps, `ECO` = 480 px @ 10 fps), and **Gear** icon for live `GAIN`, `REF` floor, and `WF` scroll speed adjustments.
* **Bottom Bezel:** Live mini RX S-meter on the left, 4 configurable Scope deck buttons in the center, and `BACK` on the right.

### `METER` (Analog Multi-Scale Dial)
* Displays S-meter in RX and switches automatically in TX to `PO`, `SWR`, `ALC`, or `AMP` (enabled whenever the linear amp is in `OPERATE`, auto-scaling `LOW` 0-450 W / `HIGH` 0-550 W). Stays open during TX until you tap `BACK` or another header overlay.

---
## 5. Automatic TX Dashboard & High-SWR Protection
* **Radio-Only TX View (Amp not in `OPERATE`):** Full-width 60 FPS segmented LED bars for `RF POWER` (0-120 W log), `SWR RATIO` (1.0-3.0), and `ALC LEVEL` (blue OK / red OVER), plus 5 configurable TX buttons along the bottom.
* **Dual-Stack TX View (Amp in `OPERATE`):** Left column shows FT-991A `DRIVE POWER` (0-40 W log), `RIG SWR`, and `ALC`; right column shows Venture 500/H `AMP OUTPUT`, `AMP SWR`, `REF`, and live `IN / V / A / C / FAN` vitals.
* **2-Second Post-TX Hold:** On unkeying, the TX dashboard freezes its final bars and readouts for 2 seconds before returning to the previous view (main deck, DSP/QRM, or Scope).
* **High-SWR Disarm Alarm:** If sustained SWR exceeds your configured threshold, TX is disarmed (`TX0;`), rig power is folded to 5 W (`PC005;`), and a flashing full-screen alarm locks out controls until you tap anywhere on the screen to acknowledge and reset.

---
## 6. Sennheiser SC-60 USB Headset (Linux)
When connected on Linux (`LOCAL` or `CLIENT` mode) with **Headset** enabled in config:
* Press the headset's inline **Phone** button to toggle MOX TX (`cmd_mox_on` / `cmd_mox_off`).
* The headset's green LED tracks the FT-991A's live TX state automatically.

---
## 7. Built-in Web Configurator (`http://<ip>:8080`)
* **System, Time & Protection:** Configure TX long-QSO warning minutes, GMT offset for NTP clock sync, High-SWR disarm enable & threshold, inactivity sleep hours (`0` = off), and display backlight percentage.
* **Subsystem Bars:** Configure Power ON/OFF macros, Remote role/profile/host/port/timeouts, Amplifier link (`WebSocket` with Amp IP, or `Serial (115200)` with device path such as `/dev/ttyAMP0`) & Operate/Bypass CAT macros, Headset MOX macros, DSP/QRM preset buttons, and RTL-SDR IF/offsets/gain/floor/band edges.
* **Deck Editor:** Edit up to 64 banks (15 buttons each), **TX DECK (5)**, and **SCOPE DECK (4)**. Drag any card's grip handle to swap slots, or use **Copy** to duplicate a button across banks.
* **Import / Export JSON:**
  * **Export JSON** downloads a clean `buttons.json` backup (telemetry stripped).
  * **Import JSON** (default, **Full** unchecked) imports only button banks, TX/Scope decks, and QRM presets while preserving the target device's local Remote, Amp, Scope, and Backlight settings -- ideal for syncing decks between your Linux workstation and ESP32-P4.
  * Check **Full** before importing to transfer every setting (prompts for confirmation if Remote role/audio would change).
* Click **Save & Live Reload** to persist to disk/SPIFFS and reload the touchscreen immediately without rebooting.

---
## 8. Smartphone HTTPS Mobile Web Interface (`ft991a_web`)

![Smartphone running the FT-991A HTTPS Mobile Web UI](https://github.com/rfrht/991A-Commander/blob/master/ft991a_p4_panel/screenshots/cell-remote.png)

Open `https://<your-domain>:<port>/` in **iOS Safari** (or tap **Share -> Add to Home Screen** to launch as a full-screen portrait standalone PWA). The mobile UI is synced live from your server's `buttons.json` (`:8080/api/config`) and fits in a single non-scrolling portrait viewport.

### Top Bar & Modals
* **PWR Dot:** Tap to open a confirmation dialog before sending the FT-991A Power ON or Power OFF macro.
* **Mode Pill:** Opens the 12-mode grid with active mode highlighted.
* **VFO Readout & Step Buttons (`-` / `+`):**
  * **Short-tap VFO:** Opens the tall **Direct Frequency** phone-layout keypad (`1 2 3 / 4 5 6 / 7 8 9 / DEL 0 ENT`, kHz entry `30`-`470000`) plus the 12-band selector.
  * **Long-press VFO (or tap amber `CLR` badge):** Opens the **RX Clarifier (`CLAR`)** modal (`-10 Hz`, `+10 Hz`, `CLAR: ON/OFF`, `CLEAR`).
  * **`-` / `+`:** Steps VFO by `1 kHz` (`10 kHz` in FM/C4FM); hold to repeat.
* **State Stopwatch & Link Pill:** Shows `RX`/`SQ`/`TX mm:ss` (flashes at `tx_warn_sec`) and live link/codec status (`OPU <rtt>ms`, `ADP <rtt>ms`, `PCM <rtt>ms`, `NO AUD`, `AUD BUSY`, `SRV WAIT`, or `WS OFF`). Tap the link pill to open **Audio & Link Settings** (AF gain slider `0-400%`, codec selector `OPUS (20k)` / `ADPCM (64k)` / `PCM16 (256k)`, `RELOAD DECKS`, and `RECONNECT`).

### Meter Strip, Separate RX Deck & TX Deck
* **RX View:** Shows the **S-meter** (enabled by default; tap `S-MTR` to toggle OFF/ON; automatically releases during TX so multi-meter TX polling is never starved) plus a 1-line Venture 500/H status & vitals readout (`OPER HI | 52.1V 1.2A 31C FAN 25%`), followed by horizontally scrollable **Bank Tabs** and the **3x5 RX Deck** (multi-state sync, DVS countdowns, `REV;`, and `amp_stby_only` lockout).
* **TX View (Auto-Switches on TX + 2 s Post-TX Hold):** Automatically swaps the bank tabs and 3x5 grid for the **5-button TX Deck** (`tx_buttons` from `buttons.json`), expands the meter strip into live Radio (`PO`/`SWR`/`ALC`) or Dual-Stack Amp (`AMP` 450/550 W auto-scale + `PK`, `ASWR`/`REF`, mini `DRV`/`RSWR`/`ALC`, and vitals), and displays a flashing full-width **`STOP TX`** override above the bottom bar.
* **Alerts:** Flashing red/white banners override the meter strip on High-SWR disarm (tap to reset) or latched amplifier faults.

### Fixed Bottom Bar & Two-Way Audio
| Button | Tap | Long Press / Behavior |
| :--- | :--- | :--- |
| **`AMP`** | Toggles Bypass <-> Operate, wakes from Quiescent, or shows active fault detail | **Hold (600 ms):** Powers amp off into Quiescent (`power.off`) with release-bounce guard |
| **`PWR`** | Toggles amplifier `LOW` / `HIGH` | Disabled (`---`) when Offline or Quiescent |
| **`RX`** | Toggles speaker RX audio ON/OFF | Auto-arms on page open (amber `TAP` cue on iOS Safari until first tap anywhere unlocks Web Audio). **Hold (550 ms):** Opens AF Gain & Codec modal. |
| **`MIC`** | Arms/disarms iPhone microphone (`getUserMedia`) for TX | Kept separate from `RX` so casual listening plays at full iPhone speaker volume instead of voice-call earpiece routing. Auto-disarms when switching apps. |
| **`MOX`** | Keys/unkeys TX using `headset.cmd_mox_on` / `cmd_mox_off` | Turns solid red while transmitting; backgrounding Safari during TX/DVS immediately sends `STOP TX`. |

### Codecs, Background Audio, Wake Lock & Multi-Tab Safety
* **Native WebCodecs Opus + Fallback:** Probes browser WebCodecs support at load and defaults to **`OPUS (20k)`** (~20 kbps) on capable browsers such as iOS Safari, falling back automatically to **`ADPCM (64k)`** if unsupported or if the server was built without `libopus`. Your chosen codec (`OPUS`, `ADPCM`, or `PCM16`) persists in `localStorage`.
* **Background RX Playback & Screen Wake Lock:** While connected in the foreground, the page holds a Screen Wake Lock to prevent inactivity screen lock. Routing RX audio through a hidden `<audio>` MediaStream with `MediaSession` metadata allows shack audio to keep playing when switching Safari to other apps (and shows the frequency on the iOS Lock Screen).
* **Desktop `audio_slot` Priority:** If a desktop client already holds the server's single audio slot, the phone stays connected for full control and reports `AUD BUSY` instead of stealing audio.
* **Single-Operator Tab Guard:** Opening a second mobile tab while idle cleanly moves control to the new tab (`4001`: displaced tab stops auto-reconnecting). Opening a second tab while actively transmitting rejects the newcomer (`4002`) so a live QSO is never interrupted.
