//! Scaffold binary.
//! - no subcommand: load config, log the parsed shape, exit (M0 behaviour)
//! - `demo <config> [ticks] [prefix]`: composite frames host-side (background +
//!   vignette + scanline + noise + flicker) and dump PNGs — visual verification
//!   of the M1a pipeline without a board.

use armdisplay::{config::AppConfig, display, effects};
use oorandom::Rand64;
use std::path::{Path, PathBuf};

fn main() {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info")),
        )
        .init();

    let args: Vec<String> = std::env::args().collect();
    if args.get(1).map(String::as_str) == Some("demo") {
        demo(&args);
        return;
    }

    let path = args.get(1).cloned().unwrap_or_else(|| "config.json".to_string());
    let cfg = AppConfig::load(&path);
    tracing::info!(
        buttons = cfg.button_labels.len(),
        ble_targets = cfg.ble.targets.len(),
        display_w = cfg.display.width,
        display_h = cfg.display.height,
        "config parsed — M0 scaffold OK (M1a display core, M1b/M2/M3 pending board)"
    );
}

fn demo(args: &[String]) {
    let config_path = args.get(2).cloned().unwrap_or_else(|| "config.json".to_string());
    let cfg = AppConfig::load(&config_path);
    let ticks = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(3);
    let prefix = args.get(4).cloned().unwrap_or_else(|| "demo_frame".to_string());

    // Background lives next to the config file (matches the Python layout).
    let bg_path = Path::new(&config_path)
        .parent()
        .unwrap_or_else(|| Path::new("."))
        .join(&cfg.display.background_image);
    let background = display::load_background(&bg_path, cfg.display.width, cfg.display.height);
    let vignette = display::build_vignette_alpha(cfg.display.width, cfg.display.height);

    let mut rng = Rand64::new(0x5EED_C0DE);
    let mut y = 0u32;
    for t in 0..ticks {
        let mut frame = display::Frame::new(cfg.display.width, cfg.display.height);
        frame.blit(&background);
        frame.blend_overlay(&vignette, display::VIGNETTE_COLOR);
        effects::apply_scanline(&mut frame, y);
        effects::apply_noise(&mut frame, cfg.effects.noise_dots, &mut rng);
        effects::apply_flicker(&mut frame, t % 2 == 0);
        dump_png(&frame, &PathBuf::from(format!("{}_{}.png", prefix, t)));
        y = effects::next_scanline_y(y, cfg.display.height);
    }
}

fn dump_png(frame: &display::Frame, path: &Path) {
    let mut rgb = Vec::with_capacity(frame.pixels.len() * 3);
    for px in &frame.pixels {
        let (r, g, b) = display::rgb888(*px);
        rgb.extend_from_slice(&[r, g, b]);
    }
    match image::RgbImage::from_raw(frame.width, frame.height, rgb) {
        Some(img) => match img.save(path) {
            Ok(()) => tracing::info!(path = %path.display(), "frame dumped"),
            Err(e) => tracing::error!(error = %e, "png save failed"),
        },
        None => tracing::error!("frame dimensions do not match pixel count"),
    }
}