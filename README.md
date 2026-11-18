# radar (Cardputer ADV + RD-03D)

> This repo has a **public** GitHub remote. Keep this file free of anything private.

## What it is

A handheld "people and various beast detector": a **HiLink RD-03D** 24 GHz mmWave
radar (up to 3 targets, ~120° field of view) wired to an **M5Stack Cardputer ADV**.
It draws targets on a radar sweep with trails and pings, can turn the display to
match the device's heading, and can mirror the screen over WiFi to a browser.
Firmware is in `rd03d_radar/`.

## How it works

- **`src/rd03d.h`:** the RD-03D UART protocol.
  - **Link:** 256000 baud (it auto-detects 256000, then 115200).
  - **Frames:** 30 bytes: header `AA FF 03 00`, then 3 targets × 8 bytes, then
    footer `55 CC`.
  - **Each target:** X, Y and speed as little-endian 16-bit values with the
    **MSB as the sign** (15-bit magnitude). Distance = √(x²+y²), angle =
    atan2(x, y).
- **`src/main.cpp`:**
  - **Drawing:** composes each frame into one canvas and calls `pushSprite`
    **exactly once per frame** through a single `drawCurrent()` dispatcher (screen,
    then overlays).
  - **Settings menu:** tuning, brightness and WiFi setup.
  - **Heading:** reads the BMI270 IMU through `M5.Imu` to rotate the display.
  - **WiFi mirror:** a WebServer that streams the canvas with batched row writes
    and TCP_NODELAY.
  - **Credentials:** set from the menu (WiFi) with the shared `netcfg` library,
    vendored in `lib/netcfg/` from `code/esp-netcfg` (fix bugs there, re-copy). Saved
    to the SD card first (`/netcfg/radar.cfg`, password sealed to the chip), NVS as
    fallback, because apps started through the M5 Launcher share a small NVS that can
    be full. There is no secrets file and no default network: an unset radar boots
    straight into the radar and shows "Mirror: off - menu > WiFi". Hold `del` at boot
    to forget the saved network. Builds before netcfg kept the creds in NVS
    namespace `wifi`; they are moved once at first boot.

## Keys

The arrow keys are the keycaps printed with arrows (`;` ↑, `.` ↓, `,` ← and
`/` →). They work without `fn`.

| Where | Key | Does |
|---|---|---|
| Radar | `m` | open the settings menu (tuning, brightness, WiFi) |
| Radar | `d` | debug screen |
| Radar | `r` | reset heading to 0 |
| Radar | `+` / `-` | cycle range 1–8 m |
| Any | `0` | help overlay (any key closes it) |
| Menu | ↑ / ↓ | move the selection |
| Menu | ← / → | adjust the value (hold to repeat) |
| Menu | `ENT` | run the selected action (for example WiFi) |
| Menu | `ESC` or `h` | back to the radar |
| Boot | hold `del` | forget the saved WiFi network |
| Debug | `g` `h` `j` | gate probe and serial dumps |

## Why it's built this way

- **Never use raw `Wire` on the internal I2C bus (G8/G9).** The keyboard (TCA8418),
  IMU (BMI270) and audio codec (ES8311) share it, and raw register reads corrupted it
  (dead keyboard, no IMU). Use the M5 APIs only.
- **UART parsing is rate-limited:** an unbounded read loop starved
  `M5Cardputer.update()` and killed the keyboard.
- **One pushSprite per frame:** drawing an overlay with a second push flickers for
  the ~13 ms SPI transfer.
- **Keyboard:** iterate `keysState()`, not `isKeyPressed()`. ESC arrives as HID
  0x35. What an fn-combo does to `.word` depends on the M5Cardputer copy: this
  project's bare GitHub URL builds against HEAD, where `.word` is empty while Fn is
  held (older pinned 1.1.1 still delivers the base char). Check `st.fn` first.
- **Text budget:** 6 px per character horizontally. Bottom-row text needs cursor
  y ≤ 127, or it falls off the 135 px screen.
- **`WebServer::on` appends handlers,** so routes register once behind a guard and
  WiFi can be re-run from the menu without stacking duplicates.

## Wiring (read this, it bites)

- **The RD-03D silkscreen has TX and RX swapped.** Wire label to label ("TX" to the
  Cardputer's UART_TX) instead of crossing them.
- **The UART pins depend on how your connector is wired.** The official EXT header
  is G13 = RX, G15 = TX, and that's the default on GitHub. The author's own build is
  swapped (G15 = RX, G13 = TX) in the local copy.
  - This difference is **deliberate:** don't "sync" it away.
  - If you get no data with correct power, swap the two `#define`s.
- **Power:** VCC to 5VOUT, GND to GND.

## Build / flash

```bash
pio run -d rd03d_radar -t upload
```

espressif32@6.7.0, esp32-s3-devkitc-1, `-DARDUINO_USB_CDC_ON_BOOT=1
-DARDUINO_USB_MODE=1`, M5Cardputer from GitHub. **No PSRAM flags.** The author's
ADV unit has broken PSRAM.

## Status

- **v3.5 (radar, IMU, tuning, WiFi mirror): confirmed on hardware.**
- **Compiled but never flashed or run on hardware:**
  - v4.0 GUI overhaul (sweep and target trails, echo ping, help overlay, toasts,
    battery).
  - 2026-08-23 menu WiFi setup.
  - 2026-11-18 WiFi setup moved onto netcfg (SD file + NVS, legacy-NVS migration,
    secrets file removed). Builds clean (flash 31.5%, RAM 18.7%).
- The GitHub copy is synced by hand. It's behind local, and pushing needs the
  author's explicit OK.
