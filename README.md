# Wi-Fi Signal Finder (Flipper Zero + ESP32 UART)

![Wi-Fi Signal Finder Logo](assets/wifi_signal_finder_logo.png)

A live directional Wi-Fi signal strength finder for **Flipper Zero** paired with an external **ESP32 / Marauder Wi-Fi Devboard** over USART (`115200` baud). Designed for walking toward or around an access point while observing real-time `HOT` / `COLD` / `HOLD` signal deltas, peak RSSI (`Pk`), radar pulse feedback, vibration alerts, and a rolling sparkline graph.

![Finder Live View](assets/finder-live.png)

## Research & Authorized Use Only

This project is intended **strictly for research, educational purposes, and analyzing your own Wi-Fi networks and signal propagation**.

- Use this tool only on access points and environments that you own or have explicit permission to test and measure.
- Do not use this software or hardware setup for unauthorized monitoring, intrusion, or disruption of third-party networks.
- The authors assume no responsibility or liability for misuse or for complying with local radio, telecommunications, or privacy laws.

## Key Features

- **BSSID-Locked Tracking:** Tracks access points by BSSID rather than list position so focus and peak values stay anchored even when scan results reorder.
- **HOT / COLD / HOLD Trend Detection:** Calculates real-time RSSI deltas (`+dB` / `-dB`) with hold-time stabilization so movement trends remain readable while walking.
- **Rolling RSSI Sparkline:** Displays a compact `28`-sample signal history graph at the bottom of the Finder view alongside live `dBm` and quality labels (`EXC`, `V.GD`, `GOOD`, `FAIR`, `WEAK`).
- **Automatic Scan Refresh Cycle:** Periodically cycles `stopscan` / `scanap` in Finder mode when scanning is active so values update continuously without manually toggling pause/scan.
- **Dual Target Selection (`0/2`) & Quick Browse:** Select up to two target access points (`[1]` / `[2]`), pick a single AP directly from the list, or browse all discovered APs (`#n/N`).
- **Optional Vibration Alert:** Pulses the Flipper vibration motor on stronger positive RSSI jumps (`>= +2 dB`) when enabled in **Alert** (`< vib >` / `< off >`).

## Hardware & UART Protocol

- **Connection:** Flipper Zero USART (`TX` / `RX` / `GND`) connected to the ESP32 Wi-Fi Devboard at **115200 bps**.
- **Commands Sent:** `scanap` and `stopscan` (`\r\n`).
- **Expected Serial Lines:** Parses serial output containing `RSSI:`, `Ch:`, `BSSID:`, and `ESSID:` (or `SSID:`).

## Usage & Walkthrough

### 1. Connecting Hardware and Starting a Scan
1. Wire your ESP32 / Marauder Wi-Fi Devboard to the Flipper Zero GPIO header (`TX` -> Flipper `RX`, `RX` -> Flipper `TX`, `GND` -> `GND`) and supply power as required by your devboard.
2. Launch **Wi-Fi Signal Finder** from your Flipper Zero menu (`GPIO`).
3. On startup, the app initializes USART at `115200` baud and sends `scanap` automatically.
4. In the **Main Menu**, use **Up / Down** to navigate and **Left / Right** on **Scan** to switch between `< ap >` and `< stop >`, then press **OK** to apply.

### 2. Inspecting Discovered Access Points (`List` & `Info`)
- **List (`ap (N)`):** Displays discovered access points sorted by signal strength (`RSSI`), along with short quality ratings (`EXC`, `V.GD`, `GOOD`, `FAIR`, `WEAK`).
  - Select `[ Reset List & Scan ]` and press **OK** to clear stored entries and start a fresh scan.
  - Press **OK** on a specific access point to jump straight into the **Finder** view locked onto that AP's BSSID.
  - Press **Left / Right** inside the list to pause (`PAUS`) or resume (`SCAN`) scanning.
- **Info (`ap`):** Shows detailed metadata for the currently selected target (`[1/2]`), top list entry, or first available AP, including SSID, `MAC` (BSSID), channel (`Ch:`), frequency in `MHz` (for standard `2.4 GHz` and `5 GHz` channels), current `dBm`, signal quality description, trend state (`HOT` / `COLD` / `HOLD`), and time since last seen (`age_s`). If two APs are selected, use **Up / Down** to toggle between them.

### 3. Selecting Target Access Points (`Select`)
1. Open **Select** (`0/2`) from the **Main Menu**.
2. Move through discovered access points with **Up / Down** and press **OK** to toggle selection (`1` or `2` prefix).
3. You can track up to **two** target access points simultaneously. Selecting a third access point replaces the oldest selected slot (`1` / `2`).

### 4. Walking & Tracking Signals in `Finder`
1. Open **Finder** (`hot/cold`) from the **Main Menu** (or pick a single AP directly from **List**).
2. Watch the top status bar:
   - Left shows the target tag (`[1]`, `[2]`, `#n/N`, or `AP`) and frequency (`MHz`) or channel (`Ch:`).
   - Right shows `LIVE` when fresh data for that BSSID arrived recently (`<= 1600 ms`), `SCAN` while scanning with older data, or `PAUS` when paused.
3. Move slowly through your space to inspect how walls, distance, or orientation affect your signal:
   - **HOT (`+dB`):** Signal strength increased compared to the previous sample.
   - **COLD (`-dB`):** Signal strength decreased compared to the previous sample.
   - **HOLD (`0`):** Signal delta is neutral or within the short trend hold window.
   - **Pk:** Highest RSSI observed so far for that access point during the session.
   - **Sparkline:** Shows the rolling 28-sample RSSI curve across the bottom of the screen.
4. **Resetting Peak & Trend (`Long OK`):** Hold **OK** in the **Finder** view to reset `Pk` to the current RSSI and clear the active trend delta so you can start a fresh measurement from your current spot.
5. **Vibration Feedback (`Alert`):** In the **Main Menu**, set **Alert** to `< vib >` to get a brief vibration pulse when moving into a stronger signal zone (`>= +2 dB` jump in **Finder**), or `< off >` to disable vibration.

### 5. Resetting State (`Reset`)
- Choose **Reset** (`scan`) in the **Main Menu** and press **OK** (or **Long OK** outside the **Finder** view) to clear discovered APs, clear selected targets, and restart scanning from scratch.

## Controls Summary

### Main Menu
- **Up / Down:** Move selection
- **Left / Right:** Toggle inline options (`Scan`: `ap` / `stop`, `Alert`: `vib` / `off`)
- **OK:** Open `List`, `Select`, `Info`, or `Finder`, apply `Scan` option, toggle `Alert`, or run `Reset`
- **Back:** Exit app

### List & Select Views
- **Up / Down:** Move cursor
- **Left / Right:** Pause (`PAUS`) or resume (`SCAN`) scanning
- **OK:** Open AP in `Finder` (`List`), reset & rescan (`[ Reset List & Scan ]`), or toggle selection (`Select`)
- **Back:** Return to Main Menu

### Info View
- **Up / Down:** Switch between selected APs (`1` / `2`) when two are selected
- **Left / Back:** Return to Main Menu

### Finder View
- **Up / Down:** Switch between `[1]` and `[2]` (when two APs are selected) or cycle `#n/N` (when none are selected)
- **Left / Right:** Pause (`PAUS`) or resume (`SCAN`) scanning
- **Long OK:** Reset `Pk` and trend state for the currently viewed AP
- **Back:** Return to Main Menu

## Installation & Building with `ufbt`

### Quick Install (Prebuilt `.fap`)
Download `wifi_signal_finder.fap` from this repository and copy it onto your Flipper Zero SD card under:

```text
SD Card/apps/GPIO/wifi_signal_finder.fap
