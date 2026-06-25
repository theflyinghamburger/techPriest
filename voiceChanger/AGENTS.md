# voiceChanger — Adeptus Mechanicus Voice Modulator

ESP32-C3 firmware for a Tech Priest voice changer prop with I2S mic/amp and BLE control.

## Quick commands

| Action | Command |
|--------|---------|
| Build | `pio run` |
| Upload | `pio run --target upload` |
| Monitor serial | `pio run --target monitor` (115200 baud) |
| Clean build artifacts | `pio run --target clean` |

## Hardware wiring

- **INMP441 I2S mic**: SD→GPIO3, WS→GPIO4, SCK→GPIO5
- **MAX98357A I2S amp**: DIN→GPIO2, BCLK→GPIO5, LRCK→GPIO4
- **Board**: ESP32-C3 SuperMini

I2S0 full-duplex: RX reads mic (slave), TX drives amp. Shared BCLK and WS, separate data lines.

## Code structure

- `src/voiceChanger.cpp` — single-file application. All logic lives here.
- No external libraries — I2S and BLE are framework built-ins.

## Voice effects pipeline

```
I2S RX (16kHz, 16-bit) → bandpass (100-2600Hz) → effects → reverb → I2S TX
```

| Effect | Implementation |
|--------|---------------|
| Bandpass | 100–2600Hz, f0=510Hz, Q=0.204 — rejects sub-bass and high-frequency noise |
| Bit crush | `(sample >> bits) << bits` — truncates LSBs |
| Ring mod | `sample × sin(carrierPhase)` — FM-style metallic/robotic tones |
| Reverb | Single comb filter, 100ms delay (1600 samples), feedback 0.3-0.7 |

## Presets

| Preset | Bit crush | Ring mod carrier | Ring wet | Reverb feedback | Reverb wet |
|--------|-----------|-----------------|----------|-----------------|------------|
| BYPASS (0) | — | — | — | — | — |
| SERVO (1) | 2 bits | 80 Hz | 80% | 0.3 | 30% |
| TECHPRIEST (2) | 3 bits | 150 Hz | 80% | 0.5 | 50% |
| OMNISSE (3) | 4 bits | 250 Hz | 80% | 0.7 | 70% |

## BLE

- Advertises as `TechPriest_Voice`
- Service UUID: `09d2abe8-30ec-4519-86ff-ba0cbaf79160` (shared)
- Characteristic UUID: `102d8bfe-dc7b-44d2-8cfe-0e09f2ee6107` (bidirectional)
- **Write**: 1 byte `(preset << 4) | (gain & 0x0F)` — preset 0-3, gain 0(mute)-15(full)
- **Notify**: echoes current control byte on change
- Pairing PIN: `123456` (MITM bonding, encrypted GATT)

## Dependencies

- ESP32 Arduino framework (I2S + BLE APIs built-in)
- No external libraries

## Gotchas

- Bandpass coefficients hardcoded for 16kHz/510Hz/Q=0.204 — tune via `bp_b0`, `bp_a1`, `bp_a2`
- Ring mod uses `sinf()` — ensure `-lm` linked (Arduino does this)
- Reverb delay line: 1600 samples (100ms) = 6.4KB RAM. Tune `REVERB_DELAY_SAMPLES` for different tail lengths
- Single-channel processing: left channel filtered/effects, result duplicated to right
- I2S stereo format: each sample is 4 bytes (L+R), process in pairs
- BLE write handler runs in callback context — only sets `gControlByte`, main loop reads it
