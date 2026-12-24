//! CRT effects — pure functions over `Frame`, host-unit-testable (M1a).
//!
//! Approximations of the tkinter original are documented per function; the goal
//! is visual equivalence, not Tk rasterization fidelity.

use crate::display::{rgb565, rgb888, Frame};
use oorandom::Rand64;

/// Tk X11 "olivedrab" (#6B8E23) and lime — scanline band colors.
pub const OLIVEDRAB: u16 = rgb565(107, 142, 35);
pub const LIME: u16 = rgb565(0, 255, 0);
/// Flicker counterpart of Tk "black": #0a0a0a (photosafety-subtle per PR #13).
pub const FLICKER_TINT: u16 = rgb565(10, 10, 10);

/// Scrolling scanline band.
///
/// Python draws 3 Tk lines: y (olive, width 2), y+2 (lime, width 1), y+3
/// (olive, width 2). Tk centers stroked widths on the coordinate; rasterized
/// here as rows y..=y+1 olive, y+2 lime, y+3..=y+4 olive. Rows past the bottom
/// edge are clipped, not wrapped (the position itself wraps via `next_scanline_y`).
pub fn apply_scanline(frame: &mut Frame, y: u32) {
    let band: [(u32, u16); 5] = [
        (y, OLIVEDRAB),
        (y + 1, OLIVEDRAB),
        (y + 2, LIME),
        (y + 3, OLIVEDRAB),
        (y + 4, OLIVEDRAB),
    ];
    for (row, color) in band {
        if row >= frame.height {
            continue;
        }
        for x in 0..frame.width {
            frame.set(x, row, color);
        }
    }
}

/// Advance the scanline position per the Python tick rule (+5, wrap past bottom).
pub fn next_scanline_y(current: u32, height: u32) -> u32 {
    let next = current + 5;
    if next > height {
        0
    } else {
        next
    }
}

/// Noise dots: `dots` random pixels blended toward grey at alpha 60/255,
/// alternating between (200,200,200) and (100,100,100) like the Python original.
pub fn apply_noise(frame: &mut Frame, dots: u32, rng: &mut Rand64) {
    for _ in 0..dots {
        let x = rng.rand_u64() % frame.width as u64;
        let y = rng.rand_u64() % frame.height as u64;
        let grey: u8 = if rng.rand_u64() % 2 == 0 { 200 } else { 100 };
        blend_dot(frame, x as u32, y as u32, grey);
    }
}

fn blend_dot(frame: &mut Frame, x: u32, y: u32, grey: u8) {
    let idx = (y * frame.width + x) as usize;
    const A: u32 = 60;
    let inv = 255 - A;
    let (pr, pg, pb) = rgb888(frame.pixels[idx]);
    frame.pixels[idx] = rgb565(
        ((pr as u32 * inv + grey as u32 * A) / 255) as u8,
        ((pg as u32 * inv + grey as u32 * A) / 255) as u8,
        ((pb as u32 * inv + grey as u32 * A) / 255) as u8,
    );
}

/// Flicker.
///
/// The Python original toggles the *canvas background* between black and
/// #0a0a0a every 200 ms — effectively invisible behind the opaque background
/// image. Documented deviation (slightly more visible than the original, still
/// photosafety-subtle): on flicker ticks the whole frame is tinted toward
/// #0a0a0a at low alpha, giving the subtle CRT breathing the fix intended.
pub fn apply_flicker(frame: &mut Frame, on: bool) {
    if !on {
        return;
    }
    const A: u32 = 24;
    let inv = 255 - A;
    let (tr, tg, tb) = rgb888(FLICKER_TINT);
    for p in frame.pixels.iter_mut() {
        let (pr, pg, pb) = rgb888(*p);
        *p = rgb565(
            ((pr as u32 * inv + tr as u32 * A) / 255) as u8,
            ((pg as u32 * inv + tg as u32 * A) / 255) as u8,
            ((pb as u32 * inv + tb as u32 * A) / 255) as u8,
        );
    }
}