//! Tech Priest arm display — kiosk v1.1.
//!
//! Background + 4 button regions + static green vignette + a smooth
//! *continuous-roll* scanline, drawn straight to the ILI9486 over DRM/KMS.
//! No desktop, no X, no Python.
//!
//! The static base (background + buttons + vignette) is composed once and
//! pushed full. The scanline then rolls with wrap-around and pushes ONLY the
//! rows it touches (row-grouped partial clips), so it stays smooth at 30 fps
//! without slamming the 18 MHz SPI wire with full frames — and the wrap is
//! seamless (no sit-at-the-bottom delay).
//!
//! REQUIRES DRM MASTER: lightdm/X must be stopped (reversible: systemctl start lightdm).
//! Run with cwd = the deploy dir so "config.json" / "background.jpeg" resolve.

use std::fs::File;
use std::fs::OpenOptions;
use std::io::Read;
use std::os::unix::io::{AsFd, BorrowedFd};
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant};

use drm::buffer::DrmFourcc;
use drm::control::{connector, crtc, ClipRect, Device as ControlDevice};

use fontdue::{Font, FontSettings};
use rumqttc::{AsyncClient, MqttOptions, QoS};

/// Bundled monospace font (LiberationMono-Bold) so the kiosk is self-contained.
const FONT_BYTES: &[u8] = include_bytes!("../../assets/LiberationMono-Bold.ttf");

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

// XRGB8888 little-endian memory layout: byte0=B, byte1=G, byte2=R, byte3=X.
#[inline]
fn set_px(bytes: &mut [u8], pitch: usize, x: usize, y: usize, r: u8, g: u8, b: u8) {
    let off = y * pitch + x * 4;
    bytes[off] = b;
    bytes[off + 1] = g;
    bytes[off + 2] = r;
    bytes[off + 3] = 0;
}

fn parse_color(name: &str) -> [u8; 3] {
    match name.trim().to_lowercase().as_str() {
        "black" => [0, 0, 0],
        "lime" => [0, 255, 0],
        "green" => [0, 128, 0],
        "white" => [255, 255, 255],
        "olivedrab" => [107, 142, 35],
        "yellow" => [255, 255, 0],
        "red" => [255, 0, 0],
        _ => {
            let s = name.trim().trim_start_matches('#');
            if s.len() == 6 {
                if let (Ok(r), Ok(g), Ok(b)) = (
                    u8::from_str_radix(&s[0..2], 16),
                    u8::from_str_radix(&s[2..4], 16),
                    u8::from_str_radix(&s[4..6], 16),
                ) {
                    return [r, g, b];
                }
            }
            [128, 128, 128]
        }
    }
}

/// Smooth radial vignette: darkens toward the edges/corners (classic vignette).
/// Centre stays clear; darkening rises quadratically to the corners. Composited
/// once into the base, so it costs nothing per frame.
fn apply_vignette(base: &mut [u8], pitch: usize, w: usize, h: usize) {
    let cx = w as f32 / 2.0;
    let cy = h as f32 / 2.0;
    let max_d = (cx * cx + cy * cy).sqrt(); // centre-to-corner distance
    let strength = 0.6f32; // corner darkening (0.6 -> corners at 40% brightness)
    for y in 0..h {
        let dy = y as f32 - cy;
        let dy2 = dy * dy;
        let row_off = y * pitch;
        for x in 0..w {
            let dx = x as f32 - cx;
            let t = (dx * dx + dy2).sqrt() / max_d; // 0 at centre, 1 at corner
            let factor = 1.0 - strength * t * t; // quadratic falloff
            let off = row_off + x * 4;
            base[off] = (base[off] as f32 * factor) as u8;
            base[off + 1] = (base[off + 1] as f32 * factor) as u8;
            base[off + 2] = (base[off + 2] as f32 * factor) as u8;
        }
    }
}

/// Green radial glow: the sigil emits green light — a radiance strongest at the
/// centre, falling off outward (Gaussian), filling the black around it. Additive
/// (emissive); composited once into the base. Tune the constants to taste.
fn apply_glow(base: &mut [u8], pitch: usize, w: usize, h: usize) {
    let cx = w as f32 / 2.0;
    let cy = h as f32 / 2.0;
    let sigma = 130.0f32;    // glow spread (px); larger = wider radiance
    let max_glow = 60.0f32; // peak radiance at the centre
    // Emitted light colour (yellow-green, matching the sigil): R, G, B.
    let (lr, lg, lb) = (80.0f32, 200.0f32, 40.0f32);
    let two_sigma2 = 2.0 * sigma * sigma;
    for y in 0..h {
        let dy = y as f32 - cy;
        let dy2 = dy * dy;
        let row_off = y * pitch;
        for x in 0..w {
            let dx = x as f32 - cx;
            let d2 = dx * dx + dy2;
            let glow = max_glow * (-d2 / two_sigma2).exp();
            if glow > 0.5 {
                let off = row_off + x * 4;
                let r = base[off + 2] as f32 + glow * lr / 255.0;
                let g = base[off + 1] as f32 + glow * lg / 255.0;
                let b = base[off] as f32 + glow * lb / 255.0;
                base[off] = b.min(255.0) as u8;
                base[off + 1] = g.min(255.0) as u8;
                base[off + 2] = r.min(255.0) as u8;
            }
        }
    }
}

/// Green radiance emanating outward from each button's boundary — the borders
/// glow and spill light into the surrounding black, mirroring the emblem's
/// centre radiance. Outward only; button interiors stay dark.
fn apply_button_glow(
    base: &mut [u8],
    pitch: usize,
    w: usize,
    h: usize,
    buttons: &[(usize, usize, usize, usize)],
) {
    let max_glow = 50.0f32; // radiance from each button border
    let sigma = 30.0f32;    // glow spread (px)
    let two_sigma2 = 2.0 * sigma * sigma;
    // Emitted light colour (yellow-green, matching the sigil): R, G, B.
    let (lr, lg, lb) = (80.0f32, 200.0f32, 40.0f32);
    for y in 0..h {
        let yf = y as f32;
        for x in 0..w {
            let xf = x as f32;
            let mut min_d2 = f32::MAX;
            let mut inside = false;
            for &(x0, y0, x1, y1) in buttons {
                if x >= x0 && x < x1 && y >= y0 && y < y1 {
                    inside = true;
                    break;
                }
                let x0f = x0 as f32;
                let x1f = (x1.saturating_sub(1)) as f32;
                let y0f = y0 as f32;
                let y1f = (y1.saturating_sub(1)) as f32;
                let dx = if xf < x0f { x0f - xf } else if xf > x1f { xf - x1f } else { 0.0 };
                let dy = if yf < y0f { y0f - yf } else if yf > y1f { yf - y1f } else { 0.0 };
                let d2 = dx * dx + dy * dy;
                if d2 < min_d2 {
                    min_d2 = d2;
                }
            }
            if inside {
                continue;
            }
            let glow = max_glow * (-min_d2 / two_sigma2).exp();
            if glow > 0.5 {
                let off = y * pitch + x * 4;
                let r = base[off + 2] as f32 + glow * lr / 255.0;
                let g = base[off + 1] as f32 + glow * lg / 255.0;
                let b = base[off] as f32 + glow * lb / 255.0;
                base[off] = b.min(255.0) as u8;
                base[off + 1] = g.min(255.0) as u8;
                base[off + 2] = r.min(255.0) as u8;
            }
        }
    }
}

/// Draw a button: filled rect + 1px border, centered at (cx, cy).
fn draw_button(
    bytes: &mut [u8],
    pitch: usize,
    w: usize,
    h: usize,
    cx: usize,
    cy: usize,
    bw: usize,
    bh: usize,
    fill: [u8; 3],
    border: [u8; 3],
) {
    let x0 = cx.saturating_sub(bw / 2);
    let y0 = cy.saturating_sub(bh / 2);
    let x1 = (x0 + bw).min(w);
    let y1 = (y0 + bh).min(h);
    for y in y0..y1 {
        for x in x0..x1 {
            set_px(bytes, pitch, x, y, fill[0], fill[1], fill[2]);
        }
    }
    for x in x0..x1 {
        set_px(bytes, pitch, x, y0, border[0], border[1], border[2]);
        if y1 > y0 + 1 {
            set_px(bytes, pitch, x, y1 - 1, border[0], border[1], border[2]);
        }
    }
    for y in y0..y1 {
        set_px(bytes, pitch, x0, y, border[0], border[1], border[2]);
        if x1 > x0 + 1 {
            set_px(bytes, pitch, x1 - 1, y, border[0], border[1], border[2]);
        }
    }
}

/// Render `text` centered at (cx, cy) in `color`, alpha-blended by glyph coverage.
/// fontdue's y axis is UP from the baseline and bitmap row 0 is the glyph TOP;
/// screen coords are y-DOWN, so the bitmap's top edge = baseline_y - (ymin + height).
/// `color` is [r, g, b]; the buffer is XRGB8888 (off=B, off+1=G, off+2=R).
fn draw_text_centered(
    bytes: &mut [u8],
    pitch: usize,
    w: usize,
    h: usize,
    text: &str,
    cx: usize,
    cy: usize,
    color: [u8; 3],
    font: &Font,
    pixel_size: f32,
) {
    let glyphs: Vec<(fontdue::Metrics, Vec<u8>)> =
        text.chars().map(|c| font.rasterize(c, pixel_size)).collect();
    if glyphs.is_empty() {
        return;
    }
    // Horizontal: center the total advance width on cx.
    let total_w: f32 = glyphs.iter().map(|(m, _)| m.advance_width).sum();
    let mut pen_x = cx as f32 - total_w / 2.0;
    // Vertical: center the glyph bounding box on cy.
    let mut min_fy = i32::MAX;
    let mut max_fy = i32::MIN;
    for (m, _) in &glyphs {
        min_fy = min_fy.min(m.ymin);
        max_fy = max_fy.max(m.ymin + m.height as i32);
    }
    let center_fy = (min_fy + max_fy) / 2;
    let baseline_y = cy as i32 + center_fy;
    let (cr, cg, cb) = (color[0] as f32, color[1] as f32, color[2] as f32);
    for (m, bitmap) in &glyphs {
        let top = baseline_y - m.ymin - m.height as i32;
        let x0 = (pen_x + m.xmin as f32).round() as i64;
        for (i, row) in bitmap.chunks(m.width).enumerate() {
            let y = top + i as i32;
            if y < 0 || y >= h as i32 {
                continue;
            }
            for (j, &cov) in row.iter().enumerate() {
                let x = x0 + j as i64;
                if x < 0 || x >= w as i64 {
                    continue;
                }
                let off = y as usize * pitch + x as usize * 4;
                let a = cov as f32 / 255.0;
                let ia = 1.0 - a;
                bytes[off] = (bytes[off] as f32 * ia + cb * a).min(255.0) as u8;
                bytes[off + 1] = (bytes[off + 1] as f32 * ia + cg * a).min(255.0) as u8;
                bytes[off + 2] = (bytes[off + 2] as f32 * ia + cr * a).min(255.0) as u8;
            }
        }
        pen_x += m.advance_width;
    }
}

/// Continuous-roll scanline band: 5 rows at (p + dy) % h (wrap-around), so the
/// band rolls seamlessly through the top/bottom edge with no sit-at-the-bottom.
fn draw_scanline_roll(bytes: &mut [u8], pitch: usize, w: usize, h: usize, p: usize) {
    let olive = [107u8, 142, 35];
    let lime = [0u8, 255, 0];
    for dy in 0..5usize {
        let yy = (p + dy) % h;
        let c = if dy == 2 { lime } else { olive };
        for x in 0..w {
            set_px(bytes, pitch, x, yy, c[0], c[1], c[2]);
        }
    }
}

/// Add a subtle glow radiating from the scanline band (rows above/below), so the
/// sweeping line emits light as it rolls. Uniform across each row (the band spans
/// the full width); falls off with vertical distance from the band edges.
fn apply_scanline_glow(bytes: &mut [u8], pitch: usize, w: usize, h: usize, p: usize, spread: usize) {
    let glow_intensity = 40.0f32;
    let sigma = 3.0f32; // glow falloff in rows
    let two_sigma2 = 2.0 * sigma * sigma;
    // Emitted light colour (yellow-green, matching the sigil): R, G, B.
    let (lr, lg, lb) = (80.0f32, 200.0f32, 40.0f32);
    for d in 1..=spread {
        let glow = glow_intensity * (-((d * d) as f32) / two_sigma2).exp();
        if glow > 0.5 {
            let above = (p + h - d) % h; // row d above the band's top edge
            add_row_glow(bytes, pitch, w, above, glow, lr, lg, lb);
            let below = (p + 4 + d) % h; // row d below the band's bottom edge
            add_row_glow(bytes, pitch, w, below, glow, lr, lg, lb);
        }
    }
}

#[inline]
fn add_row_glow(bytes: &mut [u8], pitch: usize, w: usize, y: usize, glow: f32, lr: f32, lg: f32, lb: f32) {
    let off = y * pitch;
    let gr = glow * lr / 255.0;
    let gg = glow * lg / 255.0;
    let gb = glow * lb / 255.0;
    for x in 0..w {
        let o = off + x * 4;
        bytes[o] = (bytes[o] as f32 + gb).min(255.0) as u8;
        bytes[o + 1] = (bytes[o + 1] as f32 + gg).min(255.0) as u8;
        bytes[o + 2] = (bytes[o + 2] as f32 + gr).min(255.0) as u8;
    }
}

/// Clip rects covering the rows the scanline + its glow occupy now + previously
/// (the changed region). Consecutive rows are grouped; a wrapped band yields two
/// segments (bottom + top). Keeps the push partial -> fast -> smooth.
fn scanline_clips(p: usize, p_prev: Option<usize>, w: usize, h: usize, spread: usize) -> Vec<ClipRect> {
    let count = 5 + 2 * spread;
    let mut rows: Vec<usize> = Vec::with_capacity(count * 2);
    let start = (p + h - spread) % h;
    for i in 0..count {
        rows.push((start + i) % h);
    }
    if let Some(pp) = p_prev {
        let pstart = (pp + h - spread) % h;
        for i in 0..count {
            rows.push((pstart + i) % h);
        }
    }
    rows.sort_unstable();
    rows.dedup();
    let mut clips = Vec::new();
    if rows.is_empty() {
        return clips;
    }
    let mut s = rows[0];
    let mut prev = rows[0];
    for &r in &rows[1..] {
        if r == prev + 1 {
            prev = r;
        } else {
            clips.push(ClipRect::new(0, s as u16, w as u16, (prev + 1) as u16));
            s = r;
            prev = r;
        }
    }
    clips.push(ClipRect::new(0, s as u16, w as u16, (prev + 1) as u16));
    clips
}

/// Spawn the touchscreen reader thread: opens the ADS7846 evdev node, decodes
/// EV_ABS/EV_KEY/EV_SYN events, scales the raw 12-bit ADC coordinates (0..=4095)
/// to panel pixels, hit-tests the four button rects, debounces (200 ms), and
/// reports the button index (0..=3) on the channel. Press is detected on
/// SYN_REPORT once BTN_TOUCH is latched, so coordinates are fresh — BTN_TOUCH can
/// fire before the ABS values within the same frame.
fn spawn_touch_input(
    rects: Vec<(usize, usize, usize, usize)>,
    w: usize,
    h: usize,
    tx: mpsc::Sender<usize>,
) {
    thread::spawn(move || {
        let mut f = match OpenOptions::new().read(true).open("/dev/input/event0") {
            Ok(f) => f,
            Err(e) => {
                eprintln!("touch: cannot open /dev/input/event0: {} (touch disabled)", e);
                return;
            }
        };
        let mut x: i32 = -1;
        let mut y: i32 = -1;
        let mut touching = false;
        let mut last_fire: Option<Instant> = None;
        let mut buf = [0u8; 256];
        // ADS7846 raw ADC range (absinfo): 0..=4095 on both axes.
        const ADC_MAX: f32 = 4095.0;
        eprintln!("touch: listening on /dev/input/event0 (ADC 0..4095 -> {}x{})", w, h);
        loop {
            let n = match f.read(&mut buf) {
                Ok(0) => break,
                Ok(n) => n,
                Err(_) => break,
            };
            // Each evdev event is 16 bytes on armv7: timeval(8) type(2) code(2) value(4).
            let mut i = 0usize;
            while i + 16 <= n {
                let ev_type = u16::from_le_bytes([buf[i + 8], buf[i + 9]]);
                let code = u16::from_le_bytes([buf[i + 10], buf[i + 11]]);
                let value = i32::from_le_bytes([buf[i + 12], buf[i + 13], buf[i + 14], buf[i + 15]]);
                i += 16;
                match (ev_type, code) {
                    (3, 0) => x = value,                 // EV_ABS / ABS_X
                    (3, 1) => y = value,                 // EV_ABS / ABS_Y
                    (1, 330) => touching = value == 1,   // EV_KEY / BTN_TOUCH latch
                    (0, 0) => {                          // EV_SYN / SYN_REPORT: frame done
                        if !touching || x < 0 || y < 0 {
                            continue;
                        }
                        // Scale raw ADC -> panel pixels. The touchscreen axes are
                        // swapped relative to the panel (verified on-target with all
                        // four buttons): panel X comes from raw Y (direct), panel Y
                        // comes from raw X (inverted).
                        let sx = (y as f32 * w as f32 / ADC_MAX).round();
                        let sy = ((ADC_MAX - x as f32) * h as f32 / ADC_MAX).round();
                        let sx = sx.clamp(0.0, w as f32 - 1.0) as usize;
                        let sy = sy.clamp(0.0, h as f32 - 1.0) as usize;
                        if let Some(idx) = hit_test(&rects, sx as i32, sy as i32) {
                            let now = Instant::now();
                            let ok = match last_fire {
                                Some(t) => now.duration_since(t).as_millis() >= 200,
                                None => true,
                            };
                            if ok {
                                last_fire = Some(now);
                                eprintln!("touch: button {} at pixel ({},{})", idx, sx, sy);
                                let _ = tx.send(idx);
                            }
                        }
                    }
                    _ => {}
                }
            }
        }
    });
}

/// Which button rect (if any) contains (x, y). Coordinates are screen pixels.
fn hit_test(rects: &[(usize, usize, usize, usize)], x: i32, y: i32) -> Option<usize> {
    if x < 0 || y < 0 {
        return None;
    }
    let (ux, uy) = (x as usize, y as usize);
    rects.iter().position(|&(x0, y0, x1, y1)| ux >= x0 && ux < x1 && uy >= y0 && uy < y1)
}

/// Map a pressed button index to its MQTT serial code (A/B/C/D) and hand it to
/// the publisher thread, which publishes it to the broker topic.
fn fire_button(idx: usize, code_tx: &mpsc::Sender<String>) {
    let code = (b'A' + idx as u8) as char;
    eprintln!("button {} pressed -> MQTT code {}", idx, code);
    let _ = code_tx.send(code.to_string());
}

/// Spawn the MQTT publisher thread: a dedicated thread runs a tokio runtime +
/// a rumqttc client to the local broker. Button codes arrive on `rx` and are
/// published to `topic`. The event loop is pumped continuously so the link stays
/// up and reconnects on error.
fn spawn_mqtt_publisher(
    broker: &str,
    port: u16,
    client_id: &str,
    topic: &str,
    rx: mpsc::Receiver<String>,
) {
    // Own the strings so the thread closure is 'static (the thread may outlive the caller).
    let broker = broker.to_string();
    let client_id = client_id.to_string();
    let topic = topic.to_string();
    thread::spawn(move || {
        let rt = match tokio::runtime::Builder::new_current_thread().enable_all().build() {
            Ok(rt) => rt,
            Err(e) => {
                eprintln!("mqtt: runtime build failed: {}", e);
                return;
            }
        };
        rt.block_on(async move {
            eprintln!("mqtt: connecting to {}:{} -> topic {}", broker, port, topic);
            let mut opts = MqttOptions::new(client_id, broker, port);
            opts.set_keep_alive(Duration::from_secs(30));
            let (client, mut eventloop) = AsyncClient::new(opts, 10);
            loop {
                // Pump the event loop: drives connect/reconnect + inbound events.
                if let Err(e) = eventloop.poll().await {
                    eprintln!("mqtt: link error: {}", e);
                    tokio::time::sleep(Duration::from_millis(1000)).await;
                    continue;
                }
                // Drain queued button codes and publish each to the topic.
                while let Ok(code) = rx.try_recv() {
                    let payload = code.clone().into_bytes();
                    match client
                        .publish(topic.as_str(), QoS::AtLeastOnce, false, payload)
                        .await
                    {
                        Ok(_) => eprintln!("mqtt: published code {}", code),
                        Err(e) => eprintln!("mqtt: publish failed: {}", e),
                    }
                }
                tokio::time::sleep(Duration::from_millis(10)).await;
            }
        });
    });
}

fn main() {
    // ---- config (essentials; full integration comes with the kiosk proper) ----
    let cfg_text = std::fs::read_to_string("config.json").unwrap_or_default();
    let cfg: serde_json::Value =
        serde_json::from_str(&cfg_text).unwrap_or_else(|_| serde_json::json!({}));
    let w = cfg["display"]["width"].as_u64().unwrap_or(480) as usize;
    let h = cfg["display"]["height"].as_u64().unwrap_or(320) as usize;
    let bg_path = cfg["display"]["background_image"]
        .as_str()
        .unwrap_or("background.jpeg");
    let scanline_interval = cfg["effects"]["scanline_interval"]
        .as_u64()
        .unwrap_or(30) as u64;
    let bg_color = parse_color(cfg["button_colors"]["bg"].as_str().unwrap_or("black"));
    let fg_color = parse_color(cfg["button_colors"]["fg"].as_str().unwrap_or("lime"));
    let active_bg = parse_color(cfg["button_colors"]["active_bg"].as_str().unwrap_or("green"));

    // ---- DRM modeset ----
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
    let crtc = crtcinfo.first().expect("no crtc available");

    let fmt = DrmFourcc::Xrgb8888;
    let mut db = card
        .create_dumb_buffer((mw.into(), mh.into()), fmt, 32)
        .expect("create_dumb_buffer failed");
    let fb = card.add_framebuffer(&db, 24, 32).expect("add_framebuffer failed");
    card.set_crtc(crtc.handle(), Some(fb), (0, 0), &[con.handle()], Some(mode))
        .expect("set_crtc failed (DRM master required)");

    let mut map = card.map_dumb_buffer(&mut db).expect("map_dumb_buffer failed");
    let bytes: &mut [u8] = map.as_mut();
    let pitch = bytes.len() / h;

    eprintln!("kiosk v1.1: {}x{}, bg={}, scanline={}ms", w, h, bg_path, scanline_interval);

    // ---- background image (sigil stamped opaquely) ----
    let img = image::open(bg_path)
        .unwrap_or_else(|e| panic!("failed to open background {}: {}", bg_path, e))
        .resize_to_fill(w as u32, h as u32, image::imageops::FilterType::Triangle);
    let rgb = img.to_rgb8();
    for (x, y, px) in rgb.enumerate_pixels() {
        let [r, g, b] = px.0;
        set_px(bytes, pitch, x as usize, y as usize, r, g, b);
    }

    // ---- button labels (bundled LiberationMono-Bold via fontdue) ----
    let font = Font::from_bytes(FONT_BYTES, FontSettings::default())
        .expect("failed to load bundled font");
    let labels: Vec<String> = cfg["button_labels"]
        .as_array()
        .map(|arr| {
            arr.iter()
                .filter_map(|v| v.as_str().map(|s| s.to_string()))
                .collect()
        })
        .unwrap_or_default();

    // ---- buttons (widened so the labels fit at a readable size) ----
    let button_y = (h as f64 * 0.85) as usize; // 272
    let button_h = (h as f64 * 0.3 / 2.0) as usize; // 48
    let button_w = w / 6; // 80 — widened from 68 so labels fit readably
    let step = w / 10; // 48
    let mut button_rects: Vec<(usize, usize, usize, usize)> = Vec::new();
    for i in 0..4usize {
        let cx = (i + 1) * step + i * button_w;
        draw_button(bytes, pitch, w, h, cx, button_y, button_w, button_h, bg_color, fg_color);
        let x0 = cx.saturating_sub(button_w / 2);
        let y0 = button_y.saturating_sub(button_h / 2);
        let x1 = (x0 + button_w).min(w);
        let y1 = (y0 + button_h).min(h);
        button_rects.push((x0, y0, x1, y1));
    }

    // ---- render the labels centered on each button ----
    // Auto-fit: size the font so the longest label fits the button interior.
    let longest_len = labels.iter().map(|l| l.chars().count()).max().unwrap_or(1).max(1);
    let (adv_ref, _) = font.rasterize('M', 10.0);
    let adv_per_unit = adv_ref.advance_width / 10.0;
    let interior = button_w.saturating_sub(2) as f32; // minus the 1px border each side
    let target_w = interior - 8.0; // ~4px margin each side
    let mut pixel_size = target_w / (longest_len as f32 * adv_per_unit);
    pixel_size = pixel_size.clamp(8.0, 16.0);
    for (i, label) in labels.iter().enumerate().take(4) {
        let cx = (i + 1) * step + i * button_w;
        draw_text_centered(bytes, pitch, w, h, label, cx, button_y, fg_color, &font, pixel_size);
    }

    // ---- green radial glow (sigil radiance from the emblem's centre) ----
    apply_glow(bytes, pitch, w, h);

    // ---- button border glow: radiates outward from each button's boundary,
    //      alongside the emblem's centre radiance ----
    apply_button_glow(bytes, pitch, w, h, &button_rects);

    // ---- vignette (static overlay, composited once into the base) ----
    apply_vignette(bytes, pitch, w, h);

    // ---- pristine base copy (for reverting scanline rows) ----
    let base = bytes.to_vec();

    // ---- push the static base (full frame, once) ----
    card.dirty_framebuffer(fb, &[ClipRect::new(0, 0, w as u16, h as u16)])
        .expect("dirty_framebuffer(base) failed");
    eprintln!("base composed + pushed (background + buttons + vignette)");

    // ---- touch input: button presses arrive on this channel ----
    let (tx, rx) = mpsc::channel::<usize>();
    spawn_touch_input(button_rects.clone(), w, h, tx);

    // ---- MQTT publisher: button codes go out to the local broker (Mosquitto
    //      on this Pi). Broker/topic are tunables; props subscribe per their id. ----
    let (code_tx, code_rx) = mpsc::channel::<String>();
    spawn_mqtt_publisher("127.0.0.1", 1883, "arm-display", "techpriest/cmd", code_rx);

    // ---- continuous-roll scanline: smooth partial pushes, seamless wrap ----
    let tick = Duration::from_millis(scanline_interval);
    let glow_spread = 4usize; // rows of glow above/below the band
    let mut p = 0usize;
    let mut p_prev: Option<usize> = None;
    let mut flash: Option<(usize, Instant)> = None; // (button idx, revert instant)

    loop {
        // React to any touch button presses (non-blocking): fire the MQTT code and
        // flash the button green (pressed state), reverting it after ~250 ms.
        while let Ok(idx) = rx.try_recv() {
            fire_button(idx, &code_tx);
            if idx < button_rects.len() {
                let cx = (idx + 1) * step + idx * button_w;
                draw_button(
                    bytes,
                    pitch,
                    w,
                    h,
                    cx,
                    button_y,
                    button_w,
                    button_h,
                    active_bg,
                    active_bg,
                );
                let (x0, y0, x1, y1) = button_rects[idx];
                card
                    .dirty_framebuffer(
                        fb,
                        &[ClipRect::new(x0 as u16, y0 as u16, x1 as u16, y1 as u16)],
                    )
                    .expect("dirty_framebuffer(flash) failed");
                flash = Some((idx, Instant::now() + Duration::from_millis(250)));
            }
        }
        // Revert the press-flash when it expires: restore the button from the base.
        if let Some((idx, until)) = flash {
            if Instant::now() >= until {
                let (x0, y0, x1, y1) = button_rects[idx];
                for y in y0..y1 {
                    let row = y * pitch;
                    bytes[row + x0 * 4..row + x1 * 4]
                        .copy_from_slice(&base[row + x0 * 4..row + x1 * 4]);
                }
                card
                    .dirty_framebuffer(
                        fb,
                        &[ClipRect::new(x0 as u16, y0 as u16, x1 as u16, y1 as u16)],
                    )
                    .expect("dirty_framebuffer(unflash) failed");
                flash = None;
            }
        }
        // Revert the previous affected region (band + glow) back to the base.
        if let Some(pp) = p_prev {
            let count = 5 + 2 * glow_spread;
            let rstart = (pp + h - glow_spread) % h;
            for i in 0..count {
                let yy = (rstart + i) % h;
                let off = yy * pitch;
                bytes[off..off + w * 4].copy_from_slice(&base[off..off + w * 4]);
            }
        }
        // Draw the new band (wrap-around) + its glow.
        draw_scanline_roll(bytes, pitch, w, h, p);
        apply_scanline_glow(bytes, pitch, w, h, p, glow_spread);

        // Push only the rows that changed. Each clip goes in its OWN single-clip
        // call: a multi-clip dirty_fb can make the driver coalesce the clips into
        // their bounding box — at the wrap that box is the whole screen, so the
        // frame stalls ~153 ms. Single-clip calls push just the region.
        let clips = scanline_clips(p, p_prev, w, h, glow_spread);
        for i in 0..clips.len() {
            card.dirty_framebuffer(fb, &clips[i..i + 1])
                .expect("dirty_framebuffer(scanline) failed");
        }

        p_prev = Some(p);
        p = (p + 5) % h;
        std::thread::sleep(tick);
    }
}