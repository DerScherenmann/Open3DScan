//! Lightweight XDG window-geometry persistence (size, position, maximized state).

use std::fs;
use std::path::PathBuf;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WindowState {
    pub width: f32,
    pub height: f32,
    pub pos_x: Option<f32>,
    pub pos_y: Option<f32>,
    pub maximized: bool,
}

impl Default for WindowState {
    fn default() -> Self {
        Self {
            width: 1440.0,
            height: 900.0,
            pos_x: None,
            pos_y: None,
            maximized: false,
        }
    }
}

impl WindowState {
    pub fn load() -> Self {
        let Some(path) = state_file_path() else {
            return Self::default();
        };
        let Ok(text) = fs::read_to_string(path) else {
            return Self::default();
        };
        Self::parse(&text)
    }

    pub fn save(&self) {
        let Some(path) = state_file_path() else {
            return;
        };
        if let Some(parent) = path.parent() {
            let _ = fs::create_dir_all(parent);
        }
        let _ = fs::write(path, self.serialize());
    }

    pub fn apply_to_viewport(self, mut builder: egui::ViewportBuilder) -> egui::ViewportBuilder {
        builder = builder.with_inner_size([
            self.width.clamp(960.0, 7680.0),
            self.height.clamp(620.0, 4320.0),
        ]);
        if let (Some(x), Some(y)) = (self.pos_x, self.pos_y)
            && x.is_finite()
            && y.is_finite()
        {
            builder = builder.with_position([x, y]);
        }
        if self.maximized {
            builder = builder.with_maximized(true);
        }
        builder
    }

    pub fn update_from_ctx(&mut self, ctx: &egui::Context) {
        ctx.input(|i| {
            let vp = i.viewport();
            if let Some(max) = vp.maximized {
                self.maximized = max;
            }
            // Only update normal dimensions/position when not maximized so unmaximizing restores cleanly
            if !self.maximized {
                if let Some(inner) = vp.inner_rect {
                    let w = inner.width();
                    let h = inner.height();
                    if w >= 400.0 && h >= 300.0 {
                        self.width = w;
                        self.height = h;
                    }
                }
                if let Some(outer) = vp.outer_rect {
                    self.pos_x = Some(outer.min.x);
                    self.pos_y = Some(outer.min.y);
                }
            }
        });
    }

    fn serialize(&self) -> String {
        let mut out = format!(
            "width={:.1}\nheight={:.1}\nmaximized={}\n",
            self.width, self.height, self.maximized
        );
        if let (Some(x), Some(y)) = (self.pos_x, self.pos_y) {
            out.push_str(&format!("pos_x={x:.1}\npos_y={y:.1}\n"));
        }
        out
    }

    fn parse(text: &str) -> Self {
        let mut s = Self::default();
        for line in text.lines() {
            let Some((k, v)) = line.split_once('=') else {
                continue;
            };
            match k.trim() {
                "width" => {
                    if let Ok(n) = v.trim().parse::<f32>() {
                        s.width = n.clamp(960.0, 7680.0);
                    }
                }
                "height" => {
                    if let Ok(n) = v.trim().parse::<f32>() {
                        s.height = n.clamp(620.0, 4320.0);
                    }
                }
                "pos_x" => {
                    if let Ok(n) = v.trim().parse::<f32>() {
                        s.pos_x = Some(n);
                    }
                }
                "pos_y" => {
                    if let Ok(n) = v.trim().parse::<f32>() {
                        s.pos_y = Some(n);
                    }
                }
                "maximized" => {
                    if let Ok(b) = v.trim().parse::<bool>() {
                        s.maximized = b;
                    }
                }
                _ => {}
            }
        }
        s
    }
}

fn state_file_path() -> Option<PathBuf> {
    if let Ok(xdg) = std::env::var("XDG_CONFIG_HOME")
        && !xdg.is_empty()
    {
        return Some(PathBuf::from(xdg).join("creality-raptor-reverse/window.state"));
    }
    let home = std::env::var("HOME").ok()?;
    Some(PathBuf::from(home).join(".config/creality-raptor-reverse/window.state"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_window_state() {
        let orig = WindowState {
            width: 1600.0,
            height: 920.0,
            pos_x: Some(120.0),
            pos_y: Some(45.0),
            maximized: true,
        };
        let parsed = WindowState::parse(&orig.serialize());
        assert_eq!(parsed, orig);
    }
}
