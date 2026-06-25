# plasmaPistol — Code Review Issues

All 10 code review issues resolved and verified against current code in `plasmaPistol/src/plasmaPistol.cpp`.

Last verified: 2026-05-23.

---

# voiceChanger — Adeptus Mechanicus Voice Modulator

## Hardware

| Component | Notes |
|-----------|-------|
| ESP32-C3 SuperMini | I2S0 full-duplex, BLE 5.0 |
| INMP441 I2S mic | I2S slave, digital output |
| MAX98357A | I2S DAC + class-D amp in one chip |
| Speaker | 2", 3W, 4Ω |
| Power | 10,000mAh power bank (5V USB) |

## Wiring

```
INMP441           ESP32-C3               MAX98357A        Speaker
────────           ────────                 ─────────        ───────
SD   ──→ GPIO 3   (I2S DIN/RX)
WS   ──→ GPIO 4   (shared LRCLK)
SCK  ──→ GPIO 5   (shared BCLK)
      GPIO 2 ←─ (I2S DOUT/TX) ──→ DIN
      GPIO 5 ←─ BCLK           ──→ BCLK
      GPIO 4 ←─ LRCLK          ──→ LRCK
VCC ←─ 3.3V      VCC ←─ 5V USB           VCC ←─ 5V USB
GND ←─ GND       GND ←─ GND              GND ←─ GND
                                                    SP+ → speaker +
                                                    SP- → speaker -
```

I2S0 full-duplex: RX reads mic (slave), TX drives amp. Shared BCLK and WS, separate data lines.

## BLE Protocol

- **Device name**: `TechPriest_Voice`
- **Service UUID**: `09d2abe8-30ec-4519-86ff-ba0cbaf79160` (shared)
- **Characteristic UUID**: `102d8bfe-dc7b-44d2-8cfe-0e09f2ee6107` (bidirectional)
- **Pairing**: MITM, PIN `123456`

**Write** (1 byte): `(preset << 4) | (gain & 0x0F)`

| Preset (bits 7-4) | Name | Effects |
|---|---|---|
| 0 | BYPASS | passthrough, no effects |
| 1 | SERVO | bit crush 2 bits, light metallic |
| 2 | TECHPRIEST | bit crush 3 bits, rumble, metallic |
| 3 | OMNISSE | bit crush 4 bits, rumble, metallic, max drive |
| 4-7 | reserved | — |

**Gain (bits 3-0)**: 0 = mute, 1–15 = linear gain scale.

**Notify**: echoes current byte back on change.

## Voice Effects Pipeline

```
I2S RX (16kHz, 16-bit) → effects → I2S TX
```

| Effect | Implementation |
|--------|---------------|
| Bit crush | `(sample >> bits) << bits` — truncates LSBs for digital/robotic quality |
| Rumble | Phase-accumulated 60Hz sine layered onto sample for sub-bass authority |
| Metallic | Biquad bandpass ~1kHz, Q=5 for metallic resonance |

## armDisplay Integration

- Add `TechPriest_Voice` to BLE targets in `config.json`
- 4 preset buttons: BYPASS, SERVO, TECHPRIEST, OMNISSE
- 5 volume buttons: MUTED, VOL-2, VOL-1, VOL+1, VOL+2 (relative)
- Sends encoded byte: `(preset << 4) | gain`
- Volume is relative: MUTED sets gain=0, VOL± adjusts current gain ±1 (clamped 0–15), VOL+2 adjusts ±2

## Firmware

- PlatformIO, Arduino framework, ESP32-C3 SuperMini
- Single file: `src/voiceChanger.cpp`
- No external libraries — I2S and BLE are framework built-ins
- Single-threaded main loop: read I2S → apply effects → write I2S → check BLE flags
- ~128-sample ring buffer, ~8ms latency

## Implementation Steps

- [x] 1. Create voiceChanger project (PlatformIO, esp32-c3-supermini)
- [x] 2. I2S full-duplex passthrough (mic → speaker, no effects) — verify chain
- [x] 3. Add bit crush effect, verify audibly
- [x] 4. Add rumble effect, verify
- [x] 5. Add metallic bandpass filter, verify
- [x] 6. Add BLE server (preset + gain control, notify echo)
- [ ] 7. Test with nRF Connect (write bytes, verify presets and gain)
- [ ] 8. Tune filter coefficients and effect parameters per preset
- [x] 9. armDisplay: add TechPriest_Voice to BLE targets + voice control buttons
- [ ] 10. End-to-end test: armDisplay → BLE → voice changer
