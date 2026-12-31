//! Small depth-shaded point splats. This is a local-space part preview, not
//! the project viewport, a quality map, or a reconstructed surface.
use egui::{Color32, ColorImage};

const W: usize = 432;
const H: usize = 240;

pub(super) fn render(points: &[[f32; 3]]) -> ColorImage {
    // Put the long axis across the card. Ignore isolated extreme returns for
    // framing only. Use f64 so even extreme finite f32 inputs remain bounded.
    let mut bounds = [(0., 0.); 3];
    for (axis, bound) in bounds.iter_mut().enumerate() {
        let mut v: Vec<_> = points.iter().map(|p| p[axis]).collect();
        let trim = v.len() / 500;
        let hi = v.len() - 1 - trim;
        let min = *v.select_nth_unstable_by(trim, f32::total_cmp).1 as f64;
        let max = *v.select_nth_unstable_by(hi, f32::total_cmp).1 as f64;
        *bound = ((min + max) * 0.5, max - min);
    }
    let mut axes = [0, 1, 2];
    axes.sort_by(|&a, &b| bounds[b].1.total_cmp(&bounds[a].1));
    let [a, b, c] = axes;
    // Sorting the axes must not mirror asymmetric parts.
    let sign = if (a + 1) % 3 == b { 1. } else { -1. };
    let (w, h, d) = (bounds[a].1, bounds[b].1, bounds[c].1);
    let scale = 0.9
        * (W as f64 / (0.94 * w + 0.34 * d))
            .min(H as f64 / (0.1 * w + 0.96 * h + 0.27 * d))
            .min(1e8);
    let mut depth = vec![f32::NEG_INFINITY; W * H];
    let radius = if points.len() < 15000 { 2 } else { 1 };
    for p in points {
        let [x, y, z] = axes.map(|k| (p[k] as f64 - bounds[k].0) * scale);
        let x = x * sign;
        let u = (W as f64 * 0.5 + 0.94 * x - 0.34 * z).round() as i32;
        let v = (H as f64 * 0.5 - 0.96 * y + 0.1 * x + 0.27 * z).round() as i32;
        if u < radius || v < radius || u >= W as i32 - radius || v >= H as i32 - radius {
            continue;
        }
        let value = (0.33 * x + 0.29 * y + 0.9 * z) as f32;
        for dy in -radius..=radius {
            for dx in -radius..=radius {
                if dx * dx + dy * dy > radius * radius + 1 {
                    continue;
                }
                let i = (v + dy) as usize * W + (u + dx) as usize;
                depth[i] = depth[i].max(value);
            }
        }
    }
    let mut pixels = vec![Color32::TRANSPARENT; W * H];
    for (i, &z) in depth.iter().enumerate() {
        if !z.is_finite() {
            continue;
        }
        let mut light = 0.72 + (z / 320.).clamp(-0.2, 0.2);
        for (dx, dy) in [(-3, -3), (3, 3), (0, -5), (-6, 0), (6, 0), (0, 5)] {
            let x = i % W;
            let y = i / W;
            let other = depth[y.saturating_add_signed(dy).min(H - 1) * W
                + x.saturating_add_signed(dx).min(W - 1)];
            if other.is_finite() {
                light -= ((other - z) / 50.).clamp(-0.04, 0.10);
            } else if dx + dy < 0 {
                light += 0.08;
            }
        }
        let l = light.clamp(0.15, 1.);
        pixels[i] = Color32::from_rgb(
            (220. * l * l) as u8,
            (242. * l) as u8,
            (124. + 131. * l) as u8,
        );
    }
    ColorImage::new([W, H], pixels)
}
