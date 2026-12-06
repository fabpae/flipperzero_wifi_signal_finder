# Wi-Fi Signal Finder (Flipper Zero + ESP32 UART)

![Wi-Fi Signal Finder Logo](assets/wifi_signal_finder_logo.png)

A live directional Wi-Fi signal strength finder for **Flipper Zero** paired with an external **ESP32 / Marauder Wi-Fi Devboard** over USART (`115200` baud). Designed for walking toward an access point while watching real-time `HOT` / `COLD` / `HOLD` signal deltas, peak RSSI (`Pk`), radar pulse feedback, vibration alerts, and a rolling sparkline graph.

![Finder Live View](assets/finder-live.png)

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

## Controls

### Main Menu
- **Up / Down:** Move selection
- **Left / Right:** Toggle inline options (`Scan`: `ap` / `stop`, `Alert`: `vib` / `off`)
- **OK:** Open `List`, `Select`, `Info`, or `Finder`, apply `Scan` option, toggle `Alert`, or run `Reset`
- **Back:** Exit app

### Finder View
- **Up / Down:** Switch between `[1]` and `[2]` (when two APs are selected) or cycle `#n/N` (when none are selected)
- **Left / Right:** Pause (`PAUS`) or resume (`SCAN`) scanning
- **Long OK:** Reset `Pk` and trend state for the currently viewed AP
- **Back:** Return to Main Menu

## Building with `ufbt`

```bash
ufbt update
ufbt
