# armDisplay — Rust Rewrite Plan (Raspberry Pi Zero 2 W)

Status: **M0 + M1a complete (2026-12-24)** — scaffold at `armDisplay-rs/`; host tests 11/11 green (config compat + display/effects); aarch64 cross-build gate passed; `demo` mode renders real frames host-side from the actual `background.jpeg`. M1b/M2/M3 acceptance need the board — but SSH suffices once it's powered (see §5 board access matrix).

## 1. Baseline (measured 2026-12-24, x86 desktop, DISPLAY=:0.0)

| Metric | Python/tkinter |
|---|---|
| Peak RSS | 49.8 MiB |
| Mean CPU | ~7% of one core |
| Frame loop | 16 ms tick + effects at 30/100/200 ms |
| BLE path | NOT exercised (bleak absent on host; graceful disable) |

Caveat: measured on a desktop x86 core, not on-target. The Zero 2 W (quad A53 @ 1 GHz) is
several times slower per core; expect materially higher CPU% and startup jank there. No
on-target measurement exists yet — M5 of this plan produces it.

## 2. Target hardware (verified)

- **Board:** Raspberry Pi Zero 2 W Rev 1.0 — Broadcom BCM2710A1, quad-core Cortex-A53 @ 1 GHz, 512 MB LPDDR2 (426 MiB usable after GPU carve-out).
- **OS reality (probed on-target 2026-12-24, 192.168.1.36):** **32-bit** Raspbian 12 bookworm — armv7l kernel 6.6.51+rpt, glibc 2.36, BlueZ 5.66, dbus 1.14.10. Target triple: `armv7-unknown-linux-gnueabihf`. The aarch64 build was proven to fail on-target (Exec format error); the armv7 build runs on-target (smoke test BINARY_OK, GLIBC 2.34 ≤ 2.36).
- **Displays (probed):** `fb1` = `ili9486drmfb` (ILI9486 SPI TFT, 480×320, **32 bpp**) — presumed the arm display panel; `fb0` = `BCM2708 FB` legacy firmware fb (HDMI/composite, forced 480×320 via cmdline). FB node ownership: root:video.
- **Touch (probed):** ADS7846 resistive controller registered (`ads7846 spi0.1`, irq 199 → `input/input0`) — event node presence still being verified.
- **Props networked over BLE:** Plasma_Pistol, LEDGoggles, Servo_Skull, TechPriest_Flamer.

## 3. Behaviour the rewrite must preserve (feature-parity contract)

From `armDisplay.py` + `config.json` + AGENTS.md/TODO.md (all TODO items already closed in Python):

1. **Config compatibility:** keep the existing `config.json` schema — `button_labels`,
   `button_colors`, `effects` (scanline_interval=30, flicker_interval=200, noise_interval=100,
   noise_dots=300), `ble` (targets, service `09d2abe8-30ec-4519-86ff-ba0cbaf79160`,
   char `102d8bfe-dc7b-44d2-8cfe-0e09f2ee6107`, scan_timeout=10, reconnect_delay=5,
   max_reconnect_attempts=3), `display` (480×320, background_image). Same file must load
   unchanged.
2. **CRT effects:**
   - Scanline: 3-line band (olivedrab/lime/olivedrab, widths 2/1/2), y advances +5 px per 30 ms tick, wraps at height.
   - Flicker: every 200 ms, canvas bg toggles black ↔ #0a0a0a (subtle, photosafety-fixed).
   - Noise: every 100 ms, 300 random dots, colours (200,200,200,60) / (100,100,100,60), replaced atomically.
   - Vignette: computed once at boot — concentric green ellipses, alpha ∝ (i/R)², stepped loop.
3. **Background:** `background.jpeg` decoded, resized to 480×320, drawn centre; missing file → solid-black fallback + logged warning (never crash).
4. **Buttons:** 4 touch buttons, lower band (y_start = 0.85·h, height = 0.15·h, width = w/7, x = (i+1)·(3w/25) + i·bw), themed labels from config; click → log + broadcast uint8 button index (0–3) to all connected BLE devices.
5. **BLE controller:** scan by name substring (10 s timeout) → connect → write uint8 to characteristic; status indicator top-right (red = none, yellow = partial, lime = all); reconnect loop with configurable delay and attempt cap; clean disconnect on shutdown (Ctrl+Q equivalent → SIGTERM).
6. **Known prop-side gotcha (out of scope but flagged):** receiving props need a *writable* characteristic; plasmaPistol is currently notify-only.

## 4. Rust architecture

**Principle:** no GUI toolkit, no interpreter, no runtime allocation in the frame path.
Direct framebuffer compositing + evdev input + async BLE task. One binary, one config file.

### Crate selection

| Concern | Crate | Notes |
|---|---|---|
| BLE client | `btleplug` | BlueZ D-Bus backend; replaces bleak; async scan/connect/write_gatt_char |
| Async runtime | `tokio` (rt-multi-thread, 2 workers) | BLE + watchdog only; frame loop stays sync |
| Config | `serde` + `serde_json` | Parse existing config.json schema verbatim |
| Image decode | `image` + `jpeg-decoder` | background.jpeg → RGB565 once at boot |
| fbdev / ioctl / mmap | `rustix` (or `libc`) | FBIOGET_VSCREENINFO/FBIOGET_FSCREENINFO, mmap, pan display |
| Input | `rustix` evdev (EVIOCGRAB, read events) | Or `evdev` crate; ABS_X/ABS_Y/BTN_TOUCH parse |
| RNG | `oorandom` (xoshiro256**) | Noise dots; no OS RNG in hot path |
| Logging | `tracing` + `tracing-subscriber` | journald; `RUST_LOG` tunable |
| GPIO buttons (optional) | `rppal` | Only if hardware buttons replace touch |

### Memory budget (512 MB board)

- Framebuffer RGB565 480×320 = **300 KB per buffer**, double-buffered = 600 KB.
- Precomputed at boot: background RGB565 (300 KB), vignette RGBA8 overlay (600 KB) or
  premultiplied RGB565+alpha (300 KB), 5×7 status font sprites (~2 KB).
- Total resident target: **< 10 MB** including runtime — vs 49.8 MiB Python baseline.

### Frame pipeline (fixed 30 ms tick ≈ 33 fps)

1. `memcpy` background → back buffer (300 KB, ~sub-ms on A53).
2. Alpha-blend precomputed vignette (SIMD-friendly loop; A53 has no NEON-heavy win here, keep scalar).
3. Scanline: write 3 horizontal lines at `y = scroll_y`, advance +5, wrap.
4. Noise: 300 dot writes into a scratch region, then single composited pass (or direct writes — cost is trivial).
5. Flicker: every 200 ms multiply-or-overlay a #0a0a0a tint (precomputed dark overlay, one memcpy-class op).
6. Status strip: BLE state text from font sprites.
7. Flip: fbdev `FBIOPAN_DISPLAY` (or swap mmap offsets) — tear-free if the panel supports pan; else vsync-timed copy.

Expected CPU on-target: single-digit % of one core; the Python 7% desktop figure is the floor, not the ceiling.

### BLE state machine (tokio task)

```
Scanning --found--> Connecting --ok--> Connected --drop--> Reconnecting(cap=3, delay=5s)
     |                  |                                   |
     +-- timeout --> Idle(retry on button press / periodic)  +-- cap reached --> Idle
```

- Send queue: button index bytes buffered per device; flush on connect.
- All BLE errors logged, never propagated to the frame loop.

### Input

- evdev grab on the touch device; hit-test against the same 4 rectangles as the Python layout.
- 50 ms debounce; press → log + BLE broadcast + brief visual pressed-state (invert button rect).

### Robustness (the point of the rewrite)

- **systemd unit:** `Restart=always`, `RestartSec=2`, `WatchdogSec=10` (sd_notify), `After=bluetooth.target network-online.target`.
- **Panic policy:** `panic = "abort"` in release; panic → journald trace + exit → systemd restart. No silent half-dead states.
- **No `unwrap()` on IO paths**; `?` + logged fallbacks (missing background → black; bad config → defaults + warning, matching Python semantics).
- **SIGTERM handler:** disconnect BLE devices, release evdev grab, exit < 1 s.
- **Read-only root friendliness:** binary + config + jpeg are the only files needed at runtime.

### Build & cross-compile

- Targets: `aarch64-unknown-linux-gnu` (64-bit Pi OS — Zero 2 W is 64-bit capable) or
  `armv7-unknown-linux-gnueabihf` (32-bit Pi OS). Decide by the OS image actually flashed.
- Cross-build verifiable **on this x86 host** with `cross`/`cargo-zigbuild` + gcc-aarch64-linux-gnu —
  compile-clean cross-build is an acceptance gate before any on-target run.
- Static-ish deployment: musl target optional for a single self-contained binary.

## 5. Milestones & acceptance criteria

| # | Milestone | Acceptance |
|---|---|---|
| M0 ✅ | Scaffolding + cross-build | **Done 2026-12-24:** `cargo zigbuild --release --target aarch64-unknown-linux-gnu` clean on x86 host → ELF aarch64 PIE, 1.2 MB stripped, max GLIBC symbol 2.30 (runs on Pi OS bookworm/bullseye+); host tests 2/2 green incl. `config.json` compat; `btleplug` feature-gated off (`ble`) pending M3 dbus sysroot |
| M1a ✅ | Display pipeline (host) | **Done 2026-12-24:** pure-Rust RGB565 compositing + effects; 9 host tests green; `demo` mode renders real frames to PNG (background + vignette + scanline + noise + flicker) — no board needed |
| M1b | Display pipeline (on-target) | `scripts/probe.sh` bring-up over SSH → FbdevBackend double-buffered 480×320 @ 33 fps; effects match Python; missing-bg fallback verified on the panel |
| M2 | Input | Touch hit-tests fire all 4 buttons with debounce; pressed-state visual; geometry matches config-driven layout |
| M3 | BLE | Discovers all 4 prop names on-target; connects; uint8 write lands on a writable characteristic; reconnect loop respects cap/delay; status strip correct in all states |
| M4 | Hardening | systemd unit + watchdog verified (kill -9 → auto-restart); SIGTERM clean-exit < 1 s; config.json loads unchanged from the Python version |
| M5 | On-target measurement | CPU%, RSS, fps recorded on Zero 2 W; compared against the §1 baseline; doc updated |

**Board access matrix** — what actually requires the Zero 2 W:
- *Board required:* fbdev bring-up (node geometry, pan/vsync — M1b); touch device enumeration + axis mapping (M2); BLE discovery against the **real** props (M3); on-target CPU/RSS/fps (M5).
- *SSH suffices:* all of the above once the Pi is powered and networked — `scripts/probe.sh` ships the bring-up probe. Physical access is only needed for first power-on/cabling.
- *Needs nothing:* compositing/effects (pure functions, host-tested), input parsing (synthetic evdev events), BLE state machine (mocked backend), config compat (real config.json), cross-build gate (x86 host + zig).

Rough effort: M0 1 d · M1 2–3 d · M2 1–2 d · M3 2–3 d · M4 1–2 d · M5 1 d (plus on-target access time).

## 6. Risks & open questions

1. **Display/touch bring-up on-target is the #1 unknown.** Official 3.5" screen on Pi OS (bookworm+) may present as DRM/KMS with a compat fbdev node, or need `fbcon=map` / kms quirks; touch device enumeration must be verified on the actual board. M0 includes a bring-up probe (list `/dev/fb*`, `/dev/input/event*`, `wc -d`) before any Rust code.
2. **BlueZ version:** AGENTS.md already flags BLE needs BlueZ 5.43+; verify `bluetoothctl` on the flashed image.
3. **Writable characteristic** on receiving props (plasmaPistol notify-only) — firmware-side change needed there for end-to-end button control; out of scope for this rewrite but blocks M3 acceptance on that prop.
4. **Tearing:** if the panel lacks pan support, vsync-timed page flip needs care; worst case accept minor tearing on a CRT-effect display (thematically forgivable, stated not hidden).
5. ~~64-bit vs 32-bit OS choice~~ **Resolved 2026-12-24:** board runs 32-bit bookworm → `armv7-unknown-linux-gnueabihf`; cross-build verified on-target (BINARY_OK).
6. **libdbus build dependency (M3):** btleplug → bluez-async → dbus → libdbus-sys needs libdbus-1
   dev headers at build time. Host x86 build needs `libdbus-1-dev` + pkg-config (not installed here,
   no sudo); aarch64 cross-build needs an arm64 libdbus sysroot (extractable from .debs without root,
   or build the BLE feature natively on the Pi). Hence `ble` is an opt-in feature, off by default.

## 7. What is deliberately dropped

- tkinter/X11 dependency, Pillow runtime resizing (done once at boot instead), asyncio-thread bridge,
  per-frame `Image.new` + `ImageTk.PhotoImage` churn (the noise-overlay allocation pattern) —
  all replaced by precomputation and direct buffer writes.
