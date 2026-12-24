//! Display pipeline — RGB565 frame compositing, framebuffer backends, vignette.
//!
//! Host-testable core (M1a): `Frame`, `Vignette`, `FrameBackend` + `MemoryBackend`.
//! `FbdevBackend` (M1b) lands after the on-board bring-up probe (`scripts/probe.sh`,
//! runnable over SSH) identifies the panel's fb node and pan capability.

use std::path::Path;

/// RGB565 pixel buffer (r5 g6 b5 packed in u16), display-sized.
#[derive(Debug, Clone)]
pub struct Frame {
    pub width: u32,
    pub height: u32,
    pub pixels: Vec<u16>,
}

/// Pack 8-bit channels into RGB565 (per-channel nearest rounding).
pub const fn rgb565(r: u8, g: u8, b: u8) -> u16 {
    ((r as u16 >> 3) << 11) | ((g as u16 >> 2) << 5) | (b as u16 >> 3)
}

/// Unpack RGB565 to 8-bit channels (PNG dump / debugging).
pub fn rgb888(px: u16) -> (u8, u8, u8) {
    let r = (px >> 11) & 0x1F;
    let g = (px >> 5) & 0x3F;
    let b = px & 0x1F;
    (
        ((r << 3) | (r >> 2)) as u8,
        ((g << 2) | (g >> 4)) as u8,
        ((b << 3) | (b >> 2)) as u8,
    )
}

impl Frame {
    pub fn new(width: u32, height: u32) -> Self {
        Self {
            width,
            height,
            pixels: vec![0; (width * height) as usize],
        }
    }

    pub fn filled(&mut self, px: u16) {
        self.pixels.iter_mut().for_each(|p| *p = px);
    }

    pub fn get(&self, x: u32, y: u32) -> u16 {
        self.pixels[(y * self.width + x) as usize]
    }

    pub fn set(&mut self, x: u32, y: u32, px: u16) {
        self.pixels[(y * self.width + x) as usize] = px;
    }

    /// Blit `src` over this frame (same dimensions required).
    pub fn blit(&mut self, src: &Frame) {
        debug_assert_eq!(self.pixels.len(), src.pixels.len());
        self.pixels.copy_from_slice(&src.pixels);
    }

    /// Src-over alpha blend of a constant-color overlay given a per-pixel alpha map.
    pub fn blend_overlay(&mut self, alpha: &[u8], color: u16) {
        debug_assert_eq!(self.pixels.len(), alpha.len());
        let (cr, cg, cb) = rgb888(color);
        for (i, p) in self.pixels.iter_mut().enumerate() {
            let a = alpha[i] as u32;
            if a == 0 {
                continue;
            }
            let inv = 255 - a;
            let (pr, pg, pb) = rgb888(*p);
            let nr = (pr as u32 * inv + cr as u32 * a) / 255;
            let ng = (pg as u32 * inv + cg as u32 * a) / 255;
            let nb = (pb as u32 * inv + cb as u32 * a) / 255;
            *p = rgb565(nr as u8, ng as u8, nb as u8);
        }
    }
}

/// Vignette overlay color: Tk green (0, 100, 0), per the Python original.
pub const VIGNETTE_COLOR: u16 = rgb565(0, 100, 0);

/// Precomputed vignette alpha map.
///
/// The Python original draws 60 concentric *circle* outlines of radius i with
/// alpha = 255·(i/R)², R = (w+h)/2. The union of those rings approximates a
/// continuous radial gradient, so this builds the per-pixel gradient directly:
/// alpha(d) = 255·(d/R)², d = Euclidean distance from centre. Documented
/// approximation: ring texture is lost, radial profile is preserved.
pub fn build_vignette_alpha(width: u32, height: u32) -> Vec<u8> {
    let cx = width as f64 / 2.0;
    let cy = height as f64 / 2.0;
    let max_radius = ((width + height) / 2) as f64;
    let mut alpha = vec![0u8; (width * height) as usize];
    for y in 0..height {
        for x in 0..width {
            let dx = x as f64 - cx;
            let dy = y as f64 - cy;
            let d = (dx * dx + dy * dy).sqrt();
            let t = (d / max_radius).min(1.0);
            alpha[(y * width + x) as usize] = (255.0 * t * t) as u8;
        }
    }
    alpha
}

/// Load and resize the background image to display dimensions as RGB565.
/// Missing/corrupt file → black frame + logged warning (Python `load_config`
/// semantics: never crash on a missing asset).
pub fn load_background(path: &Path, width: u32, height: u32) -> Frame {
    let mut frame = Frame::new(width, height);
    let result = image::open(path)
        .map_err(|e| e.to_string())
        .map(|img| image::imageops::resize(&img, width, height, image::imageops::FilterType::Triangle));
    match result {
        Ok(img) => {
            for (i, p) in img.pixels().enumerate() {
                frame.pixels[i] = rgb565(p[0], p[1], p[2]);
            }
            tracing::info!(path = %path.display(), "background loaded");
        }
        Err(e) => {
            tracing::warn!(error = %e, "background unavailable, falling back to black");
        }
    }
    frame
}

/// Swap target for composited frames.
///
/// `MemoryBackend` is the host-test implementation. `FbdevBackend` (M1b) lands
/// after the bring-up probe identifies the panel node; ioctls are not written
/// against an unverified device.
pub trait FrameBackend {
    fn flip(&mut self, frame: &Frame) -> Result<(), std::io::Error>;
}

#[derive(Default)]
pub struct MemoryBackend {
    pub last: Option<Frame>,
}

impl FrameBackend for MemoryBackend {
    fn flip(&mut self, frame: &Frame) -> Result<(), std::io::Error> {
        self.last = Some(frame.clone());
        Ok(())
    }
}