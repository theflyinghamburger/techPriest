# Tech Priest Cosplay Props

Firmware repo for a Tech Priest cosplay prop set. Each prop has its own microcontroller.

## Projects

| Project | Path | Platform | Build system | Purpose |
|---------|------|----------|--------------|---------|
| plasmaPistol | `plasmaPistol/` | ESP32 DevKit V1 | PlatformIO | 9-LED prop gun + BLE |
| LEDGoggles | `LEDGoggles/` | ESP32 DevKit V1 | PlatformIO | LED googles, spotlight, joystick, servo arm |
| servoSkull | `servoSkull/` | ESP32 DevKit V1 | PlatformIO | OLED eye animation (SSD1306, I2C) |
| flamer | `flamer/` | ESP32 DevKit V1 | PlatformIO | Smoke flamer, LEDs, BLE command + auto-shutoff |
| armDisplay | `armDisplay/` | Raspberry Pi Zero 2 W | Python | Touchscreen display (legacy Python) |
| armDisplay-rs | `armDisplay-rs/` | Raspberry Pi Zero 2 W | Rust / cargo | Touchscreen kiosk rewrite — DRM/KMS display, touch, publishes button codes to `props` |
| skitariiVisor | `skitariiVisor/` | ESP32 (any variant) | Arduino CLI | Skitarii visor: 40-LED NeoPixel breathing strip, MQTT colour modes; 1 large + 3 small spinning-wheel rings currently disabled |

Original Arduino IDE `.ino` files preserved in `legacy_code/`.

## MQTT topic scheme

Props reach the broker (mosquitto on the Pi) over a two-tier topic tree:

- `props` — broadcast. Every prop subscribes; the armDisplay kiosk publishes the button codes `A`/`B`/`C`/`D` here.
- `prop/<name>` — per-prop. A prop's own topic for messages meant only for it, e.g. `prop/visor`.

## Quick commands

Open each project folder in VS Code, then:

| Action | Command |
|--------|---------|
| Build | `pio run` |
| Upload | `pio run --target upload` |
| Monitor serial | `pio run --target monitor` (115200 baud) |
| Clean | `pio run --target clean` |

## Hardware wiring (plasmaPistol)

- **LEDs**: 9x WS2812B on GPIO 5 (GRB color order)
- **Button**: GPIO 6 (input pullup, active-low)
- **Board**: ESP32 DevKit V1

## State machine (plasmaPistol)

Four LED patterns driven by `gCurrentPatternNumber`:

| Index | Pattern | Trigger |
|-------|---------|---------|
| 0 | `idle` — green breathing | Default / after shooting |
| 1 | `charging` — blue + glitter | Button held |
| 2 | `overcharging` — blue→red blend | Button released after >2s hold |
| 3 | `shooting` — reverse LED kill | Button released after <2s hold |

## BLE (plasmaPistol)

- Advertises as `Plasma_Pistol`
- Service UUID: `09d2abe8-30ec-4519-86ff-ba0cbaf79160`
- Characteristic UUID: `102d8bfe-dc7b-44d2-8cfe-0e09f2ee6107` (bidirectional: notify + write)
- Notifies a single uint8_t pattern index on state change
- Pairing PIN: `123456` (MITM bonding, encrypted GATT, set via `esp_ble_gap_set_security_param`)

## Hardware wiring (flamer)

- **LEDs**: 9x WS2812B on GPIO 5 (GRB color order)
- **Vape coil MOSFET**: GPIO 18 (PWM, ledc channel 0)
- **Motor pump MOSFET**: GPIO 19 (PWM, ledc channel 1)
- **Board**: ESP32 DevKit V1

## State machine (flamer)

Five states driven by `gState`:

| Index | State | Description |
|-------|-------|-------------|
| 0 | `BOOT` | Startup animation (LEDs light up sequentially) |
| 1 | `IDLE` | LEDs off, mosfets off, waiting for BLE command |
| 2 | `RAMP_UP` | LEDs + mosfets ramp 0→100% over 1000ms |
| 3 | `FLAMING` | Full fire effect, mosfets at 100%, 30s auto-shutoff timer |
| 4 | `RAMP_DOWN` | LEDs + mosfets ramp 100%→0 over 1000ms |

## BLE (flamer)

- Advertises as `TechPriest_Flamer`
- Service UUID: `09d2abe8-30ec-4519-86ff-ba0cbaf79160` (shared across props)
- Characteristic UUID: `102d8bfe-dc7b-44d2-8cfe-0e09f2ee6107` (bidirectional: notify + write)
- **Receives**: `1` = turn ON, `0` = turn OFF
- **Notifies**: single uint8_t state index on state change
- 30-second auto-shutoff if no OFF command received

## Dependencies

- `fastled/FastLED@^3.10.3` — plasmaPistol, flamer
- `madhephaestus/ESP32Servo@^3.2.0` — LEDGoggles
- `NeoPixelBus@^2.7.15` — LEDGoggles
- `adafruit/Adafruit SSD1306@^2.5.14` — servoSkull
- `adafruit/Adafruit GFX Library@^1.11.9` — servoSkull
- `Pillow` — armDisplay
- `bleak` — armDisplay BLE client
- `Adafruit NeoPixel` — skitariiVisor (Arduino library: `arduino-cli lib install "Adafruit NeoPixel"`)

## Gotchas

- `startup()` uses `delay(200)` in a loop — blocks during boot animation
- `shooting()` is non-blocking — uses `millis()` with `shootingInterval` (20ms steps)
- Main loop frame rate is `1000 / FRAMES_PER_SECOND` ≈ 8ms (~120 fps), not 1 Hz
- `breathBrightness` in `idle()` clamps at 100–254, not the full 0–255 range
- `SecurityCallback::onPassKeyRequest()` returns `PASSKEY` (123456); the static passkey is also registered via `esp_ble_gap_set_security_param(ESP_BLE_SM_SET_STATIC_PASSKEY, ...)`

## armDisplay (PR #15)
- **Config**: `armDisplay/config.json` — button labels, colors, effect timing, BLE targets, display dimensions
- **Theming**: Tech Priest labels (PURGE, SCOUT, EXORCISE, RECALIBRATE)
- **Single update loop**: `main_update()` replaces four independent `after()` timers (~60fps)
- **BLE**: multi-prop discovery (Plasma_Pistol, LEDGoggles, Servo_Skull, TechPriest_Flamer), auto-reconnect with configurable attempts
- **Run**: `python3 armDisplay/armDisplay.py`

## skitariiVisor
- **Layout**: `skitariiVisor/skitariiVisor.ino` plus `skitariiVisor/sim/` (host render harness). The sketch file is named to match its folder, as Arduino tooling requires
- **Build**: Arduino CLI, not PlatformIO. `arduino-cli compile --fqbn esp32:esp32:esp32 --warnings all skitariiVisor` run from the repo root
- **Hardware**: a 40-px breathing strip on GPIO5, currently the only output. The ring chain on GPIO4 (one 16-px large ring, then 8-px top → middle → bottom) is commented out; search the sketch for `D4` to restore it, and see `skitariiVisor/README.md`
- **Animations**: `STYLE_WHEEL` (spinning wheel), `STYLE_COMET`, `STYLE_CHASE`, `STYLE_LENS`, `STYLE_BREATH`, chosen per channel in the `kChannels[]` table
- **Geometry is declarative**: spin direction, hue, group count (`spokes`) and group width (`width`) are fields on each `kChannels[]` row, never code inside a frame function
- **Preview without hardware**: `skitariiVisor/sim/render.sh` compiles the real sketch against stub Arduino/NeoPixel headers, drives a fake `millis()` and writes `visor_preview.mp4` plus an annotated still. Needs g++, ffmpeg and Pillow; the binary and both artifacts are gitignored
- **Gotcha**: the mirror in LEDGoggles' `spinningWheelsLED` (writing each pixel at both `z` and `N-1-z`) does not survive ring geometry. A ring has no centre to mirror about, and ported literally onto an 8-px ring three of the eight steps render fully dark. `frameWheel()` drops the mirror and tiles the comb around the closed loop instead
- **Gotcha**: a wheel comb tears where it wraps if `spokes` does not divide the ring count, and merges into a solid ring if `width` reaches the slot length. `setup()` warns on both at boot
- **MQTT control**: joins the `Noosphere_512` hotspot (credentials hardcoded in the sketch), subscribes to `props` + `prop/visor` on the broker at `192.168.50.1:1883`, auto-reconnecting every 5 s. Boot mode is PROTECTOR and runs regardless of link state; the kiosk's `A`/`B`/`C`/`D` on `props` switch colour modes — animations unchanged, only palettes shift, with the middle small ring as the accent
- **Colour modes**: CONQUEROR (all red / middle blue), PROTECTOR (all blue / middle red), AEGIS (all green / middle light-blue), CLEANSE (all purple / middle red) — one `switch` case per mode in `applyMode()`
- **Palettes**: five entries in `kPalettes[]` — blue, red, green, light-blue, purple
- **Render stubs**: `sim/stubs/` carries `WiFi.h` + `PubSubClient.h` stand-ins (plus a `byte` typedef in `Arduino.h`) so the preview harness compiles against the MQTT-enabled sketch
