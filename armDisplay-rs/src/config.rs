//! Application config — mirrors the `armDisplay/config.json` schema exactly.
//!
//! Compatibility contract (plan §3): the existing Python-era config.json must
//! load unchanged. Defaults mirror the Python `DEFAULT_CONFIG` block.

use serde::Deserialize;
use std::path::Path;

#[derive(Debug, Deserialize)]
#[serde(default)]
pub struct AppConfig {
    pub button_labels: Vec<String>,
    pub button_colors: ButtonColors,
    pub effects: Effects,
    pub ble: BleConfig,
    pub display: DisplayConfig,
}

#[derive(Debug, Deserialize)]
#[serde(default)]
pub struct ButtonColors {
    pub bg: String,
    pub fg: String,
    pub active_bg: String,
    pub active_fg: String,
    pub font: String,
    pub font_size: u16,
}

#[derive(Debug, Deserialize)]
#[serde(default)]
pub struct Effects {
    /// Scanline step period, ms.
    pub scanline_interval: u64,
    /// Flicker toggle period, ms.
    pub flicker_interval: u64,
    /// Noise regeneration period, ms.
    pub noise_interval: u64,
    /// Dots per noise frame.
    pub noise_dots: u32,
}

#[derive(Debug, Deserialize)]
#[serde(default)]
pub struct BleConfig {
    /// Prop names to discover by substring match.
    pub targets: Vec<String>,
    pub service_uuid: String,
    pub char_uuid: String,
    /// Discovery scan window, seconds.
    pub scan_timeout: u64,
    /// Reconnect retry delay, seconds.
    pub reconnect_delay: u64,
    pub max_reconnect_attempts: u32,
}

#[derive(Debug, Deserialize)]
#[serde(default)]
pub struct DisplayConfig {
    pub width: u32,
    pub height: u32,
    pub background_image: String,
}

// Defaults mirror the Python DEFAULT_CONFIG (armDisplay.py).
impl Default for AppConfig {
    fn default() -> Self {
        Self {
            button_labels: vec![
                "CONQUEROR".into(),
                "PROTECTOR".into(),
                "AEGIS".into(),
                "CLEANSE".into(),
            ],
            button_colors: ButtonColors::default(),
            effects: Effects::default(),
            ble: BleConfig::default(),
            display: DisplayConfig::default(),
        }
    }
}

impl Default for ButtonColors {
    fn default() -> Self {
        Self {
            bg: "black".into(),
            fg: "lime".into(),
            active_bg: "green".into(),
            active_fg: "black".into(),
            font: "Terminal".into(),
            font_size: 9,
        }
    }
}

impl Default for Effects {
    fn default() -> Self {
        Self {
            scanline_interval: 30,
            flicker_interval: 200,
            noise_interval: 100,
            noise_dots: 300,
        }
    }
}

impl Default for BleConfig {
    fn default() -> Self {
        Self {
            targets: vec!["Plasma_Pistol".into(), "LEDGoggles".into(), "Servo_Skull".into()],
            service_uuid: "09d2abe8-30ec-4519-86ff-ba0cbaf79160".into(),
            char_uuid: "102d8bfe-dc7b-44d2-8cfe-0e09f2ee6107".into(),
            scan_timeout: 10,
            reconnect_delay: 5,
            max_reconnect_attempts: 3,
        }
    }
}

impl Default for DisplayConfig {
    fn default() -> Self {
        Self {
            width: 480,
            height: 320,
            background_image: "background.jpeg".into(),
        }
    }
}

impl AppConfig {
    /// Load config from `path`. Missing file or parse failure falls back to
    /// defaults with a logged warning — same semantics as the Python original's
    /// `load_config()` (never crashes on bad config).
    pub fn load(path: impl AsRef<Path>) -> Self {
        let path = path.as_ref();
        match std::fs::read_to_string(path) {
            Ok(raw) => match serde_json::from_str::<AppConfig>(&raw) {
                Ok(cfg) => {
                    tracing::info!(path = %path.display(), "config loaded");
                    cfg
                }
                Err(e) => {
                    tracing::warn!(error = %e, "failed to parse config, using defaults");
                    Self::default()
                }
            },
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
                tracing::warn!(path = %path.display(), "config not found, using defaults");
                Self::default()
            }
            Err(e) => {
                tracing::warn!(error = %e, "config read failed, using defaults");
                Self::default()
            }
        }
    }
}