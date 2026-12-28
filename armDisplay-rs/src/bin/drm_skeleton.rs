//! DRM/KMS display skeleton (M1b path).
//!
//! Proves a standalone Rust DRM client can modeset the ILI9486 panel and scan
//! out content — the hardware-proven display path (the same one X-on-KMS used).
//!
//! REQUIRES DRM MASTER: lightdm/X must be stopped before running (only one
//! DRM master at a time). Reversible: `systemctl start lightdm` restores desktop.
//!
//! Fills the panel with 4 vertical stripes (red|green|blue|white) in XRGB8888
//! to verify display + byte order + geometry on-target in one shot.

use std::fs::File;
use std::fs::OpenOptions;
use std::os::unix::io::{AsFd, BorrowedFd};
use std::time::Duration;

use drm::buffer::DrmFourcc;
use drm::control::{connector, crtc, Device as ControlDevice};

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
    let (w, h) = mode.size();
    let crtc = crtcinfo.first().expect("no crtc available");

    eprintln!("modeset target: {}x{} (connector {:?})", w, h, con.handle());

    let fmt = DrmFourcc::Xrgb8888;
    let mut db = card
        .create_dumb_buffer((w.into(), h.into()), fmt, 32)
        .expect("create_dumb_buffer failed");

    {
        let mut map = card.map_dumb_buffer(&mut db).expect("map_dumb_buffer failed");
        let bytes = map.as_mut();
        // Pitch-aware row indexing (handles any driver row padding).
        let pitch = bytes.len() / h as usize;
        let q = (w as usize) / 4;
        // XRGB8888 little-endian memory layout: byte0=B, byte1=G, byte2=R, byte3=X.
        let red = [0u8, 0, 255, 0];
        let green = [0u8, 255, 0, 0];
        let blue = [255u8, 0, 0, 0];
        let white = [255u8, 255, 255, 0];
        for y in 0..h as usize {
            for x in 0..w as usize {
                let c = if x < q {
                    red
                } else if x < 2 * q {
                    green
                } else if x < 3 * q {
                    blue
                } else {
                    white
                };
                let off = y * pitch + x * 4;
                bytes[off..off + 4].copy_from_slice(&c);
            }
        }
    }

    let fb = card
        .add_framebuffer(&db, 24, 32)
        .expect("add_framebuffer failed");
    card.set_crtc(crtc.handle(), Some(fb), (0, 0), &[con.handle()], Some(mode))
        .expect("set_crtc failed (DRM master required — is lightdm/X still running?)");

    eprintln!("stripes scanned out — holding display until killed");
    // Keep db + fb alive so the panel keeps scanning them out.
    loop {
        std::thread::sleep(Duration::from_secs(3600));
    }
}