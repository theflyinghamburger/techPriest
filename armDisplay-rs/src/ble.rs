//! BLE controller — lands in M3.
//!
//! Planned (plan §4): `btleplug` scan-by-name over the config targets → connect →
//! `write_gatt_char(uint8 button index)` to the configured characteristic.
//! State machine: Scanning → Connecting → Connected → Reconnecting (delay + attempt
//! cap from config) → Idle. All BLE errors logged, never propagated to the frame loop.