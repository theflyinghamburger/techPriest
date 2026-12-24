//! x86 probe: render the kiosk button scenario (80x48 box + lime border +
//! label centered with the kiosk's auto-fit size + vertical centering) to a PNG.
//! Verifies draw_text_centered's vertical centering + auto-fit before deploy.

use fontdue::{Font, FontSettings};
use image::{Rgb, RgbImage};

const FONT_BYTES: &[u8] = include_bytes!("../../assets/LiberationMono-Bold.ttf");

fn main() {
    let font = Font::from_bytes(FONT_BYTES, FontSettings::default()).expect("font load failed");
    let text = "CONQUEROR";
    let (bw, bh) = (80usize, 48usize); // button size (widened)
    let (iw, ih) = (bw, bh);
    let mut img = RgbImage::new(iw as u32, ih as u32);
    for p in img.pixels_mut() {
        *p = Rgb([0, 0, 0]);
    }

    // Lime 1px border (matches draw_button).
    let lime = [0u8, 255, 0];
    for x in 0..iw {
        img.put_pixel(x as u32, 0, Rgb(lime));
        img.put_pixel(x as u32, (ih - 1) as u32, Rgb(lime));
    }
    for y in 0..ih {
        img.put_pixel(0, y as u32, Rgb(lime));
        img.put_pixel((iw - 1) as u32, y as u32, Rgb(lime));
    }

    // Auto-fit font size — identical formula to the kiosk.
    let longest_len = text.chars().count();
    let (adv_ref, _) = font.rasterize('M', 10.0);
    let adv_per_unit = adv_ref.advance_width / 10.0;
    let interior = (bw - 2) as f32; // minus the 1px border each side
    let target_w = interior - 8.0; // ~4px margin each side
    let mut pixel_size = target_w / (longest_len as f32 * adv_per_unit);
    pixel_size = pixel_size.clamp(8.0, 16.0);

    // Render centered — identical logic to draw_text_centered (cy = bh/2).
    let cx = (iw / 2) as f32;
    let cy = (ih / 2) as i32;
    let glyphs: Vec<(fontdue::Metrics, Vec<u8>)> =
        text.chars().map(|c| font.rasterize(c, pixel_size)).collect();
    let total_w: f32 = glyphs.iter().map(|(m, _)| m.advance_width).sum();
    let mut pen_x = cx - total_w / 2.0;
    let mut min_fy = i32::MAX;
    let mut max_fy = i32::MIN;
    for (m, _) in &glyphs {
        min_fy = min_fy.min(m.ymin);
        max_fy = max_fy.max(m.ymin + m.height as i32);
    }
    let center_fy = (min_fy + max_fy) / 2;
    let baseline_y = cy + center_fy;
    for (m, bitmap) in &glyphs {
        let top = baseline_y - m.ymin - m.height as i32;
        let x0 = (pen_x + m.xmin as f32).round() as i64;
        for (i, row) in bitmap.chunks(m.width).enumerate() {
            let y = top + i as i32;
            if y < 0 || y >= ih as i32 {
                continue;
            }
            for (j, &cov) in row.iter().enumerate() {
                let x = x0 + j as i64;
                if x < 0 || x >= iw as i64 {
                    continue;
                }
                let px = img.get_pixel_mut(x as u32, y as u32);
                let a = cov as u32;
                let ia = 255 - a;
                px.0[1] = (px.0[1] as u32 * ia / 255 + 255 * a / 255) as u8; // lime green
            }
        }
        pen_x += m.advance_width;
    }

    let out = "/home/czar/.hermes/cache/scratch/text_probe.png";
    img.save(out).expect("png save failed");
    println!(
        "saved {}  pixel_size={:.2}  total_w={:.1}  baseline_y={}  center_fy={}",
        out, pixel_size, total_w, baseline_y, center_fy
    );
}