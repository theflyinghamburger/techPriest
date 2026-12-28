//! M1a acceptance tests: compositing + effects, all host-side, no board needed.

use armdisplay::display::{self, rgb565, rgb888, Frame, FrameBackend, MemoryBackend};
use armdisplay::effects;
use oorandom::Rand64;

const W: u32 = 480;
const H: u32 = 320;

#[test]
fn rgb565_lime_roundtrip() {
    let px = rgb565(0, 255, 0);
    assert_eq!(px, 0x07E0);
    assert_eq!(rgb888(px), (0, 255, 0));
}

#[test]
fn vignette_alpha_rises_outward() {
    let alpha = display::build_vignette_alpha(W, H);
    let center = alpha[(H / 2 * W + W / 2) as usize];
    let edge = alpha[(H / 2 * W + (W - 1)) as usize]; // right-edge midpoint
    let corner = alpha[0]; // top-left corner
    assert_eq!(center, 0);
    assert!(edge > center);
    assert!(corner > edge);
}

#[test]
fn scanline_band_layout() {
    let mut f = Frame::new(W, H);
    f.filled(0);
    effects::apply_scanline(&mut f, 100);
    assert_eq!(f.get(10, 100), effects::OLIVEDRAB);
    assert_eq!(f.get(10, 101), effects::OLIVEDRAB);
    assert_eq!(f.get(10, 102), effects::LIME);
    assert_eq!(f.get(10, 103), effects::OLIVEDRAB);
    assert_eq!(f.get(10, 104), effects::OLIVEDRAB);
    assert_eq!(f.get(10, 105), 0);
}

#[test]
fn scanline_wraps_and_clips() {
    // Python rule: y += 5, reset when past the bottom.
    assert_eq!(effects::next_scanline_y(318, H), 0); // 323 > 320
    assert_eq!(effects::next_scanline_y(315, H), 320); // 320 is not > 320
    // Band near the bottom edge clips rows past the edge instead of panicking.
    let mut f = Frame::new(W, H);
    effects::apply_scanline(&mut f, H - 2);
}

#[test]
fn noise_blends_within_budget() {
    let mut f = Frame::new(W, H);
    f.filled(rgb565(10, 10, 10));
    let before = f.pixels.clone();
    let mut rng = Rand64::new(12345);
    effects::apply_noise(&mut f, 300, &mut rng);
    let changed = f.pixels.iter().zip(&before).filter(|(a, b)| a != b).count();
    // Dots can collide; changed count is within [1, 300].
    assert!(changed > 0 && changed <= 300);
}

#[test]
fn flicker_dims_and_off_is_noop() {
    let mut f = Frame::new(W, H);
    f.filled(rgb565(255, 255, 255));
    effects::apply_flicker(&mut f, true);
    let (r, _, _) = rgb888(f.get(0, 0));
    assert!(r < 255); // tinted toward #0a0a0a
    assert_ne!(f.get(0, 0), rgb565(255, 255, 255));

    let mut g = Frame::new(W, H);
    g.filled(effects::LIME);
    effects::apply_flicker(&mut g, false);
    assert_eq!(g.get(0, 0), effects::LIME);
}

#[test]
fn memory_backend_keeps_last_frame() {
    let mut backend = MemoryBackend::default();
    let f = Frame::new(4, 4);
    backend.flip(&f).unwrap();
    assert!(backend.last.is_some());
}

#[test]
fn background_loads_and_resizes() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../armDisplay/background.jpeg");
    let frame = display::load_background(std::path::Path::new(path), W, H);
    assert_eq!(frame.pixels.len(), (W * H) as usize);
    // The real background has content — not an all-black fallback frame.
    assert!(frame.pixels.iter().any(|p| *p != 0));
}

#[test]
fn missing_background_falls_back_to_black() {
    let frame = display::load_background(std::path::Path::new("/nonexistent.jpeg"), W, H);
    assert!(frame.pixels.iter().all(|p| *p == 0));
}