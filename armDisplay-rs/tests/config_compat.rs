//! Compatibility gate: the Rust config parser must load the *actual* Python-era
//! `armDisplay/config.json` unchanged (plan §5, M4 acceptance).

use armdisplay::config::AppConfig;

const PYTHON_CONFIG: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../armDisplay/config.json");

#[test]
fn loads_existing_python_config_unchanged() {
    let cfg = AppConfig::load(PYTHON_CONFIG);
    assert_eq!(
        cfg.button_labels,
        vec!["CONQUEROR", "PROTECTOR", "AEGIS", "CLEANSE"]
    );
    assert_eq!(cfg.display.width, 480);
    assert_eq!(cfg.display.height, 320);
    assert_eq!(cfg.display.background_image, "background.jpeg");
    assert_eq!(cfg.effects.scanline_interval, 30);
    assert_eq!(cfg.effects.flicker_interval, 200);
    assert_eq!(cfg.effects.noise_interval, 100);
    assert_eq!(cfg.effects.noise_dots, 300);
    assert_eq!(cfg.ble.service_uuid, "09d2abe8-30ec-4519-86ff-ba0cbaf79160");
    assert_eq!(cfg.ble.char_uuid, "102d8bfe-dc7b-44d2-8cfe-0e09f2ee6107");
    assert_eq!(cfg.ble.scan_timeout, 10);
    assert_eq!(cfg.ble.reconnect_delay, 5);
    assert_eq!(cfg.ble.max_reconnect_attempts, 3);
    assert!(cfg.ble.targets.contains(&"TechPriest_Flamer".to_string()));
    assert_eq!(cfg.button_colors.font_size, 9);
    assert_eq!(cfg.button_colors.fg, "lime");
}

#[test]
fn missing_config_falls_back_to_defaults() {
    let cfg = AppConfig::load("/nonexistent/config.json");
    assert_eq!(cfg.button_labels.len(), 4);
    assert_eq!(cfg.display.width, 480);
    assert_eq!(cfg.display.height, 320);
    assert_eq!(cfg.effects.noise_dots, 300);
}