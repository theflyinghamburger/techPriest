//! Effects renderer demo (step 2) — port of armDisplay.py's visual effects as
//! direct framebuffer writes, with a render loop + per-frame timing.
//!
//! Proves the speed win: effects render in Rust as plain memory writes (no
//! tkinter canvas, no Tcl/Tk round-trips, no per-frame Pillow conversions).
//! Cycles Scanline -> Flicker -> Noise -> Vignette every 2s on a ~30ms tick and
//! reports avg render time + render capacity (fps).
//!
//! REQUIRES DRM MASTER: lightdm/X must be stopped (reversible).

use std::fs::File;
use std::fs::OpenOptions;
use std::os::unix::io::{AsFd, BorrowedFd};
use std::time::{Duration, Instant};

use drm::buffer::DrmFourcc;
use drm::control::{connector, crtc, ClipRect, Device as ControlDevice};

#[derive(Debug)]
struct Card(File);

impl AsFd for Card {
    fn as_fd(&self) -> BorrowedFd<'_> {
        self.0.as_fd()
    }
}

impl drm::Device for Card {}
impl ControlDevice for Card {}

impl Card {
    fn open(path: &str) -> Self {
        let mut opts = OpenOptions::new();
        opts.read(true).write(true);
        Card(opts.open(path).expect("failed to open DRM card node"))
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Effect {
    Scanline,
    Flicker,
    Noise,
    Vignette,
}

impl Effect {
    fn next(self) -> Effect {
        match self {
            Effect::Scanline => Effect::Flicker,
            Effect::Flicker => Effect::Noise,
            Effect::Noise => Effect::Vignette,
            Effect::Vignette => Effect::Scanline,
        }
    }
    fn name(self) -> &'static str {
        match self {
            Effect::Scanline => "scanline",
            Effect::Flicker => "flicker",
            Effect::Noise => "noise",
            Effect::Vignette => "vignette",
        }
    }
}

// XRGB8888 little-endian memory layout: byte0=B, byte1=G, byte2=R, byte3=X.
fn fill_solid(bytes: &mut [u8], pitch: usize, w: usize, h: usize, b: u8, g: u8, r: u8) {
    let px = [b, g, r, 0];
    for y in 0..h {
        let row = &mut bytes[y * pitch..y * pitch + w * 4];
        for chunk in row.chunks_exact_mut(4) {
            chunk.copy_from_slice(&px);
        }
    }
}

fn draw_scanline(bytes: &mut [u8], pitch: usize, w: usize, h: usize, y: usize) {
    // 3px-tall cyan line across the width.
    let line = [255u8, 255, 0, 0]; // B,G,R,X -> cyan
    for dy in 0..3 {
        let yy = y + dy;
        if yy >= h {
            break;
        }
        let row = &mut bytes[yy * pitch..yy * pitch + w * 4];
        for chunk in row.chunks_exact_mut(4) {
            chunk.copy_from_slice(&line);
        }
    }
}

fn draw_noise(bytes: &mut [u8], pitch: usize, w: usize, h: usize, rng: &mut u32) {
    // ~300 random white dots (xorshift32, no external crate).
    for _ in 0..300 {
        *rng ^= *rng << 13;
        *rng ^= *rng >> 17;
        *rng ^= *rng << 5;
        let x = (*rng % w as u32) as usize;
        let y = (*rng % h as u32) as usize;
        let off = y * pitch + x * 4;
        if off + 4 <= bytes.len() {
            bytes[off] = 255;
            bytes[off + 1] = 255;
            bytes[off + 2] = 255;
        }
    }
}

fn apply_vignette(bytes: &mut [u8], pitch: usize, w: usize, h: usize) {
    // Darken toward the edges: scale RGB by a factor from center distance.
    let cx = w as f32 / 2.0;
    let cy = h as f32 / 2.0;
    let maxd = cx.max(cy);
    for y in 0..h {
        for x in 0..w {
            let dx = x as f32 - cx;
            let dy = y as f32 - cy;
            let d = (dx * dx + dy * dy).sqrt() / maxd;
            let factor = (1.0 - d * 0.6).max(0.2);
            let off = y * pitch + x * 4;
            bytes[off] = ((bytes[off] as f32) * factor) as u8;
            bytes[off + 1] = ((bytes[off + 1] as f32) * factor) as u8;
            bytes[off + 2] = ((bytes[off + 2] as f32) * factor) as u8;
        }
    }
}

fn main() {
    let card = Card::open("/dev/dri/card0");
    let res = card.resource_handles().expect("resource_handles failed");
    let coninfo: Vec<connector::Info> = res
        .connectors()
        .iter()
        .flat_map(|con| card.get_connector(*con, true))
        .collect();
    let crtcinfo: Vec<crtc::Info> = res
        .crtcs()
        .iter()
        .flat_map(|crtc| card.get_crtc(*crtc))
        .collect();
    let con = coninfo
        .iter()
        .find(|i| i.state() == connector::State::Connected)
        .expect("no connected connector");
    let &mode = con.modes().first().expect("connector reports no modes");
    let (mw, mh) = mode.size();
    let (w, h) = (mw as usize, mh as usize);
    let crtc = crtcinfo.first().expect("no crtc available");

    let fmt = DrmFourcc::Xrgb8888;
    let mut db = card
        .create_dumb_buffer((mw.into(), mh.into()), fmt, 32)
        .expect("create_dumb_buffer failed");
    // Create the FB before mapping: fb is just a handle, so the later mutable
    // borrow of `db` by the mapping does not conflict.
    let fb = card.add_framebuffer(&db, 24, 32).expect("add_framebuffer failed");
    card.set_crtc(crtc.handle(), Some(fb), (0, 0), &[con.handle()], Some(mode))
        .expect("set_crtc failed (DRM master required)");

    let mut map = card.map_dumb_buffer(&mut db).expect("map_dumb_buffer failed");
    let bytes: &mut [u8] = map.as_mut();
    let pitch = bytes.len() / h;

    eprintln!(
        "effects demo: {}x{}, ~30ms tick, cycling scanline/flicker/noise/vignette",
        w, h
    );

    let tick = Duration::from_millis(30);
    let mut effect = Effect::Scanline;
    let mut scanline_y = 0usize;
    let mut flicker_state = false;
    let mut rng = 0x2545F491u32;
    let mut frames = 0u64;
    let mut total_render = Duration::ZERO;
    let mut total_push = Duration::ZERO;
    let mut effect_start = Instant::now();

    loop {
        if effect_start.elapsed() >= Duration::from_secs(2) {
            effect_start = Instant::now();
            effect = effect.next();
            eprintln!("-- effect: {}", effect.name());
        }
        let t0 = Instant::now();
        match effect {
            Effect::Scanline => {
                fill_solid(bytes, pitch, w, h, 0, 0, 16);
                draw_scanline(bytes, pitch, w, h, scanline_y);
                scanline_y = (scanline_y + 4) % h;
            }
            Effect::Flicker => {
                flicker_state = !flicker_state;
                let (b, g, r): (u8, u8, u8) =
                    if flicker_state { (0, 0, 40) } else { (0, 0, 10) };
                fill_solid(bytes, pitch, w, h, b, g, r);
            }
            Effect::Noise => {
                fill_solid(bytes, pitch, w, h, 0, 0, 16);
                draw_noise(bytes, pitch, w, h, &mut rng);
            }
            Effect::Vignette => {
                fill_solid(bytes, pitch, w, h, 0, 0, 30);
                apply_vignette(bytes, pitch, w, h);
            }
        }
        let t_render = t0.elapsed();
        // Trigger the GRAM push: mark the framebuffer dirty so the driver
        // pushes the changed region over SPI to the panel. Full-screen clip
        // for now; timing reveals the real SPI bandwidth ceiling.
        let t1 = Instant::now();
        card
            .dirty_framebuffer(fb, &[ClipRect::new(0, 0, w as u16, h as u16)])
            .expect("dirty_framebuffer failed");
        let t_push = t1.elapsed();

        total_render += t_render;
        total_push += t_push;
        frames += 1;
        if frames == 1 || frames % 20 == 0 {
            let avg_r = total_render / frames as u32;
            let avg_p = total_push / frames as u32;
            eprintln!(
                "frames={} avg_render={:.3}ms avg_dirty_push={:.3}ms effect={}",
                frames,
                avg_r.as_secs_f64() * 1000.0,
                avg_p.as_secs_f64() * 1000.0,
                effect.name()
            );
        }
        std::thread::sleep(tick);
    }
}