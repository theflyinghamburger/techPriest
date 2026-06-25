# voiceChanger — Adeptus Mechanicus Voice Modulator

Voice changer firmware for ESP32-C3 SuperMini. I2S full-duplex audio chain: INMP441 mic → effects pipeline → MAX98357A amp.

## Wiring

```
INMP441           ESP32-C3               MAX98357A        Speaker
───────           ────────                 ─────────        ───────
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

I2S0 full-duplex: RX reads mic (slave mode), TX drives amp. Shared BCLK and WS, separate data lines.

## BLE

| Field | Value |
|-------|-------|
| Device name | `TechPriest_Voice` |
| Service UUID | `09d2abe8-30ec-4519-86ff-ba0cbaf79160` |
| Characteristic UUID | `102d8bfe-dc7b-44d2-8cfe-0e09f2ee6107` |
| Pairing | MITM, PIN `123456` |

**Write** (1 byte): `(preset << 4) | (gain & 0x0F)`

| Preset (bits 7-4) | Name | Effects |
|---|---|---|
| 0 | BYPASS | passthrough, no effects |
| 1 | SERVO | bit crush 2 bits, ring mod 80Hz (80% wet), light reverb |
| 2 | TECHPRIEST | bit crush 3 bits, ring mod 150Hz (80% wet), medium reverb |
| 3 | OMNISSE | bit crush 4 bits, ring mod 250Hz (80% wet), heavy reverb |

**Gain (bits 3-0)**: 0 = mute, 1–15 = linear gain scale.

**Notify**: echoes current byte back on change.

## Build

| Action | Command |
|--------|---------|
| Build | `pio run` |
| Upload | `pio run --target upload` |
| Monitor | `pio run --target monitor` |
| Clean | `pio run --target clean` |
