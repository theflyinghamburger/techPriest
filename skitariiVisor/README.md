# Skitarii visor — NeoPixel firmware

ESP32 driver for a 40-LED NeoPixel breathing strip, with support for a chain of
one large and three small rings. The visor joins the `Noosphere_512` hotspot
over MQTT and switches colour modes on the kiosk's `A`/`B`/`C`/`D` commands; it
boots in PROTECTOR (blue).

> **The rings are currently disabled.** Only the strip on GPIO5 runs; the ring
> code on GPIO4 is commented out in the sketch. Sections marked *(rings)* apply
> only once they are [restored](#restoring-the-rings).

## Wiring

```
ESP32 GPIO5 (PIN_BREATH) ──DIN──> breathing strip (40 LEDs)
```

### Ring chain *(rings)*

Data leaves the controller and hits the **large** ring first:

```
ESP32 GPIO4 (PIN_RINGS) ──DIN──> LARGE ring ──DIN──> SMALL top
                                                        │
SMALL middle <──DIN── (chain continues)                 │
        │                                               │
        └──DIN──> SMALL bottom                          │
                                                        │
ESP32 GPIO5 (PIN_BREATH) ──DIN──> breathing strip  <────┘ (only if BREATH_ON_RING_CHAIN)
```

Concretely, in chain order: **large → top → middle → bottom**, then either a
second GPIO for the breathing strip (`BREATH_ON_RING_CHAIN = false`, the
default) or the breathing strip daisy-chained after the bottom ring
(`= true`, which frees GPIO5).

### Power

| Item | Value |
| --- | --- |
| LED supply | 5 V, 2 A minimum for the 40-px strip |
| Ground | LED supply ground **must** be common with the ESP32 ground |
| Capacitor | 1000 µF across 5 V and GND, at the strip's data-in |
| Injection | feed 5 V at both ends of a long chain to avoid dimming at the tail |
| Data level | ESP32 is 3.3 V. A 74AHCT1G125 level shifter is the clean fix; a 300–500 Ω series resistor on the data line is the common field expedient |

Peak LED current at the shipped defaults: 40 px × (140/255) × ~20 mA ≈ **0.44 A**
for red, green or blue, and at most twice that (0.88 A) for purple, which lights
two colours per LED. The ESP32 is extra. Restoring the rings adds another 40 px,
so work it out again first.

## Restoring the rings

Search `skitariiVisor.ino` for `D4` and, in every block it marks:

1. Uncomment the four ring rows in `kChannels[]`, and set the `breath` row's
   `start` back to `RING_TOTAL`.
2. Uncomment the `rings` controller, its setup in `setup()`, `rings.show()` in
   `flushLeds()`, and the boot prints.
3. In `putLed()`, uncomment the ring routing and delete the single active line
   that replaced it.

The preview simulator adapts by itself.

## Configuration

Everything you need to change is in the `CONFIGURATION` block at the top of
`skitariiVisor.ino`:

- `LARGE_LEDS`, `SMALL_LEDS`, `BREATH_LEDS` — pixel counts. **These must match
  the physical rings.** Wrong counts shift every animation downstream of the
  error.
- `PIN_RINGS`, `PIN_BREATH` — any free GPIO. Avoid 6–11 (flash) and 34–39
  (input-only, no internal pull-ups).
- `BREATH_ON_RING_CHAIN` — `true` puts the breathing strip on the same data
  line behind the bottom ring. Leave it `false` while the rings are disabled, or
  the strip stays dark.
- `MAX_BRIGHTNESS` — 0–255 cap. Lower it if the supply sags.
- `BREATH_FLOOR` — linear floor for the breathing strip, so it never reaches
  black. `0` lets it go fully dark. Gamma lifts this, so the visible resting
  glow is brighter than the number suggests; lower it for a dimmer rest state.
- `BLUE_*`, `RED_*`, `GREEN_*`, `LBLUE_*`, `PURPLE_*` (each with `_BASE`,
  `_MID`, `_HOT`) — palette intensities for the five hues. Animations scale
  these; they are not written raw.
- `LARGE_COMET_REACH` / `SMALL_COMET_REACH` — how many LEDs either side of a
  comet head stay lit, if a row is set back to `STYLE_COMET`. The lit block is
  `2*reach+1` LEDs wide. Ignored by the wheel.
- `LARGE_WHEEL_SPOKES` / `LARGE_WHEEL_WIDTH` and `SMALL_WHEEL_SPOKES` /
  `SMALL_WHEEL_WIDTH` — spinning-wheel group geometry: how many lit groups per
  revolution, and how many LEDs wide each group is. See
  [Spinning wheel](#spinning-wheel-rings).
- `WHEEL_STEP_MS` — wheel tempo, milliseconds per LED step.
- `COMET_PERIOD_MS`, `CHASE_STEP_MS`, `BREATH_PERIOD_MS`, `GLOW_PERIOD_MS`,
  `LENS_SCAN_MS`, `LENS_LOCK_MS` — tempo.

### Spin direction and hue

These are **table fields, not code**. Each row of `kChannels[]` carries a `dir`
and a `palette`:

| Field | Meaning |
| --- | --- |
| `dir` | `+1` forward spin, `-1` reverse spin. Affects `STYLE_COMET` and `STYLE_WHEEL`. |
| `palette` | One of `PAL_BLUE`, `PAL_RED`, `PAL_GREEN`, `PAL_LBLUE`, `PAL_PURPLE`. Every style reads its hue from here. |
| `reach` | `STYLE_COMET` only — LEDs lit either side of a comet head. Block width is `2*reach+1`. |
| `heads` | `STYLE_COMET` only — `1` single sweeping head, `2` opposed pair. |
| `spokes` | `STYLE_WHEEL` only — number of lit groups per revolution. Must divide `count`. |
| `width` | `STYLE_WHEEL` only — LEDs lit inside each group. Must stay below `count/spokes`. |

`reach`, `heads`, `spokes` and `width` are all still populated on every row even
where the active style ignores them, so a row can be switched to another style
without retuning.

To reverse a ring, flip its `dir`. To recolour it, change its `palette`. Adding
a hue means one row in `kPalettes[]` and one value in `PaletteId`.

## What each channel does

| Channel | Style | `dir` | `palette` | `spokes` × `width` | Behaviour |
| --- | --- | --- | --- | --- | --- |
| `large` *(rings)* | `STYLE_WHEEL` | `+1` | blue | 2 × 3 | Two groups of 3 lit LEDs (6 of 16), stepping forward — one lap in 1.6 s |
| `top` *(rings)* | `STYLE_WHEEL` | `-1` | blue | 2 × 2 | Two groups of 2 lit LEDs (4 of 8), stepping **backwards** |
| `middle` *(rings)* | `STYLE_WHEEL` | `+1` | **red** | 2 × 2 | Two groups of 2 lit LEDs, stepping forward, in red |
| `bottom` *(rings)* | `STYLE_WHEEL` | `-1` | blue | 2 × 2 | Two groups of 2 lit LEDs, stepping backwards |
| `breath` | `STYLE_BREATH` | — | blue | — | Whole strip fades up and back down on a 2.8 s sine ease, over `BREATH_FLOOR` so it never goes dark |

Wheel levels are **hard**: an LED inside a group is at full brightness, one
outside it is dark, and nothing sits between.

## MQTT control

The visor joins the `Noosphere_512` hotspot (SSID and password hardcoded in the
`CONFIGURATION` block) and connects to the broker at `192.168.50.1:1883` — the
Pi's `uap0` address on the hotspot, same subnet, no NAT hop. It subscribes to
two tiers and reconnects every 5 s:

- `props` — broadcast. The armDisplay kiosk publishes a single ASCII byte
  `A`/`B`/`C`/`D` here; each letter switches the visor's colour mode.
- `prop/visor` — visor-only messages, hooked for finer control later.

Boot mode is **PROTECTOR**, and the animation runs whether or not the broker is
reachable. Once connected, incoming `props` messages switch modes:

| Command | Mode | Strip and rings | Middle small ring *(rings)* |
| --- | --- | --- | --- |
| `A` | CONQUEROR | all red | blue |
| `B` | PROTECTOR | all blue | red |
| `C` | AEGIS | all green | light-blue |
| `D` | CLEANSE | all purple | red |

The animations themselves never change — only the palette assignment shifts,
with the middle small ring as the accent. With the rings disabled the accent is
not visible, and the whole strip shows the mode's main colour. One `switch` case per mode lives in
`applyMode()`.

## Spinning wheel *(rings)*

Ported from [`spinningWheelsLED()`](https://github.com/theflyinghamburger/techPriest/blob/main/LEDGoggles/src/LEDGoggles.cpp)
in the techPriest LEDGoggles sketch. Its comb is:

```cpp
if (((offset + z) & 7) < 2) { /* light z and N-1-z */ }
```

— a period of 8 indices with 2 of them lit (25% duty), stepping `offset` every
`wait` ms and wrapping at 8. Two things about that source do not survive the
move to rings, and both were checked by measurement rather than assumed:

**The mirror.** That sketch drives a *linear* strip and writes every LED twice,
at `z` and at `N-1-z`, so the picture is mirrored about the strip centre. A ring
has no centre. Ported literally onto an 8-LED ring, three of the eight steps
come out **fully dark**, because the mirror halves the ring to four positions
while the comb period stays eight:

```
offset=0  XX....XX      offset=3  ........   <-- all dark
offset=1  X......X      offset=4  ........   <-- all dark
offset=2  ........      offset=5  ...XX...
           ^ all dark
```

On the 16-LED ring the mirror survives but reads as a mirrored pair rather than
a wheel. So `frameWheel()` drops the mirror and makes the comb tile the closed
loop instead — same integer stepping, same tempo, no seam.

**Group geometry.** Group count and width are per-channel fields (`spokes`,
`width`) rather than derived from ring size, so any ring can carry any number
of groups at any width. The slot length is `count / spokes`, and two invariants
keep the comb sane — `setup()` warns on the serial monitor if either breaks:

- `spokes` must divide the ring count, or the comb tears where it wraps.
- `width` must stay below the slot length, or adjacent groups merge and the
  ring reads as solid.

As shipped: the large ring is 2 groups of 3 (slot 8, so 5 dark LEDs between
groups, 6 lit of 16) and the small rings are 2 groups of 2 (slot 4, so 2 dark
LEDs between groups, 4 lit of 8).

**The tempo.** The source steps every 50 ms, which against its period-8 comb
repeats the pattern every 400 ms. `WHEEL_STEP_MS` is 100 here, which holds the
small rings' 4-LED slot at that same 400 ms repeat; at 50 it would run at 5 Hz,
twice the source's rate and likely to strobe on real hardware. Set it to 50 for
the original tempo.

Resulting timings: comb repeat 800 ms on the large ring and 400 ms on the small
ones; one full lap 1600 ms on the large ring, 800 ms on the small ones, since
they share a step rate rather than a lap time.

`STYLE_COMET`, `STYLE_CHASE` and `STYLE_LENS` are all still implemented and
dispatchable; they are simply not in the default table. Set a row's `style` to
reuse one. If you go back to `STYLE_COMET`, note that `heads` is 1 on every
ring because an opposed pair tiles them: at `reach` 2 on an 8-LED ring two
heads four apart light five LEDs each and cover all eight — measured 8/8 lit,
no dark LEDs, no readable comet.

## Previewing without hardware

`sim/render.sh` compiles this exact sketch against host stubs, drives a fake
`millis()`, and writes `visor_preview.mp4` plus an annotated still. Change the
config block or the channel table and re-run; the render follows the firmware,
not a copy of it. Only channels in the table are drawn, so it works with the
rings disabled or restored. The stubs cover `Arduino.h`, `Adafruit_NeoPixel.h`, `WiFi.h`
and `PubSubClient.h` (plus a `byte` typedef), so the harness builds against the
MQTT-enabled sketch; `WiFi.status()` reports disconnected, so the render shows
the boot mode and never pretends to hold a broker session.

```sh
./sim/render.sh                      # needs g++, ffmpeg, Pillow
```

## Adding a channel

1. Append a row to `kChannels[]` with the next free `start` index and a `count`.
2. If it needs a new motion, add a value to `RingStyle`, write a
   `frameWhatever(const Channel&, uint32_t)` function, and add a `case` to
   `renderChannel()`.
3. If it is on its own GPIO, add an `Adafruit_NeoPixel` for it and extend
   `putLed()` / `flushLeds()` to route that index range.

Animation functions write through `putHue()` / `putLed()` and never touch pins,
buffer offsets, or `show()` — that is what keeps the table declarative.

## Compile

```sh
arduino-cli compile --fqbn esp32:esp32:esp32 --warnings all skitariiVisor
arduino-cli upload  --fqbn esp32:esp32:esp32 -p /dev/ttyUSB0 skitariiVisor
```

Run `arduino-cli` from the directory **containing** the sketch folder, or pass
the folder's full path — it resolves the sketch by directory name, not by the
`.ino` file.

Library needed: **Adafruit NeoPixel** (`arduino-cli lib install "Adafruit NeoPixel"`).

## Notes

- Pixel order is `NEO_GRB + NEO_KHZ800` (WS2812B). SK6812 RGBW rings want
  `NEO_RGBW + NEO_KHZ800` and one extra byte per pixel.
- The honeycomb mesh will show the LEDs as dots. A thin diffuser — tracing
  paper, or a 0.4 mm white PLA print — behind the mesh turns the dots into a
  continuous ring.
- The serial monitor prints the channel table at boot, including each channel's
  `dir`, palette and wheel geometry, and flags any channel whose pixels overflow
  the controller that owns them, whose palette index is out of range, whose
  `spokes` do not divide the ring count (the comb would tear at the seam), or
  whose `width` reaches the slot length (the groups would merge into a solid
  ring).
