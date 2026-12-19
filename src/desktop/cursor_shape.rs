//! Match captured BGRA sprites against installed Xcursor bitmaps. No X server needed.
use std::{cell::RefCell, collections::HashSet, env, fs, path::PathBuf, sync::OnceLock};

// MouseCursorStyle values in desktop.proto. Include legacy X11 and CSS names.
const STYLES: &[(i32, &[&str])] = &[
    (1, &["default", "left_ptr", "arrow"]),
    (2, &["text", "xterm", "vertical-text"]),
    (3, &["crosshair", "cross", "tcross"]),
    // hand1 aliases grab on Adwaita but pointer on other themes.
    (4, &["pointer", "hand2"]),
    (
        5,
        &[
            "ew-resize",
            "e-resize",
            "w-resize",
            "col-resize",
            "sb_h_double_arrow",
            "left_side",
            "right_side",
        ],
    ),
    (
        6,
        &[
            "ns-resize",
            "n-resize",
            "s-resize",
            "row-resize",
            "sb_v_double_arrow",
            "top_side",
            "bottom_side",
        ],
    ),
    (
        7,
        &[
            "nwse-resize",
            "nw-resize",
            "se-resize",
            "top_left_corner",
            "bottom_right_corner",
            "size_fdiag",
        ],
    ),
    (
        8,
        &[
            "nesw-resize",
            "ne-resize",
            "sw-resize",
            "top_right_corner",
            "bottom_left_corner",
            "size_bdiag",
        ],
    ),
    (9, &["grab", "openhand"]),
    (10, &["grabbing", "closedhand"]),
    (11, &["not-allowed", "no-drop", "forbidden"]),
];

const SIDE: usize = 32;
struct Shape {
    aspect: f32,
    samples: [[u8; 4]; SIDE * SIDE],
}

impl Shape {
    fn new(width: usize, pixels: &[u8]) -> Option<Self> {
        // Ignore transparent plane padding and faint shadow fringes when cropping.
        let (mut left, mut top, mut right, mut bottom) = (width, usize::MAX, 0, 0);
        for (i, p) in pixels.chunks_exact(4).enumerate() {
            if p[3] >= 64 {
                left = left.min(i % width);
                top = top.min(i / width);
                right = right.max(i % width + 1);
                bottom = bottom.max(i / width + 1);
            }
        }
        if right <= left + 1 || bottom <= top.saturating_add(1) {
            return None;
        }
        let (w, h) = (right - left, bottom - top);
        let samples = std::array::from_fn(|i| {
            let x = left + (2 * (i % SIDE) + 1) * w / (2 * SIDE);
            let y = top + (2 * (i / SIDE) + 1) * h / (2 * SIDE);
            let start = (y * width + x) * 4;
            pixels[start..start + 4].try_into().unwrap()
        });
        Some(Self {
            aspect: w as f32 / h as f32,
            samples,
        })
    }

    fn identify(&self, templates: &[(i32, Shape)]) -> i32 {
        let (mut best, mut style) = (0.18, 0);
        for (id, other) in templates {
            let ratio = self.aspect / other.aspect;
            if !(0.8..=1.25).contains(&ratio) {
                continue;
            }
            // Weight opacity more than colour and normalize by visible area so
            // two sparse, unrelated shapes cannot match on empty space alone.
            let (mut error, mut mass) = (0u32, 0u32);
            for (a, b) in self.samples.iter().zip(&other.samples) {
                error += 3 * u32::from(a[3].abs_diff(b[3]));
                for c in 0..3 {
                    error += u32::from(a[c].abs_diff(b[c]));
                }
                mass += 6 * u32::from(a[3].max(b[3]));
            }
            let score = error as f32 / mass as f32 + (1.0 - ratio).abs() * 0.3;
            if score < best {
                (best, style) = (score, *id);
                if score == 0.0 {
                    break;
                }
            }
        }
        style
    }
}

// Xcursor stores little-endian premultiplied ARGB words (BGRA bytes).
fn images(data: &[u8]) -> impl Iterator<Item = (usize, &[u8])> {
    const IMAGE: u32 = 0xfffd0002;
    let word = |d: &[u8], i| Some(u32::from_le_bytes(d.get(i..i + 4)?.try_into().ok()?));
    let table = data.strip_prefix(b"Xcur").and_then(|header| {
        let offset = word(header, 0)? as usize;
        let count = word(header, 8)?.min(32) as usize;
        data.get(offset..)?.get(..count * 12)
    });
    table
        .unwrap_or_default()
        .chunks_exact(12)
        .filter_map(move |entry| {
            let chunk = data.get(word(entry, 8)? as usize..)?;
            if word(entry, 0)? != IMAGE || word(chunk, 4)? != IMAGE || word(chunk, 0)? != 36 {
                return None;
            }
            let (w, h) = (word(chunk, 16)? as usize, word(chunk, 20)? as usize);
            if !(1..=512).contains(&w) || !(1..=512).contains(&h) {
                return None;
            }
            Some((w, chunk.get(36..36 + w * h * 4)?))
        })
}

fn load() -> Vec<(i32, Shape)> {
    // GNOME need not export XCURSOR_THEME; include other installed themes too.
    let mut roots = Vec::new();
    if let Some(path) = env::var_os("XCURSOR_PATH") {
        roots.extend(env::split_paths(&path));
    }
    if let Some(home) = env::var_os("HOME") {
        roots.push(PathBuf::from(&home).join(".icons"));
        roots.push(PathBuf::from(home).join(".local/share/icons"));
    }
    if let Some(path) = env::var_os("XDG_DATA_HOME") {
        roots.push(PathBuf::from(path).join("icons"));
    }
    let dirs = env::var_os("XDG_DATA_DIRS").unwrap_or_else(|| "/usr/local/share:/usr/share".into());
    roots.extend(env::split_paths(&dirs).map(|p| p.join("icons")));
    let active = env::var_os("XCURSOR_THEME").unwrap_or_else(|| "default".into());
    let mut themes: Vec<_> = roots
        .iter()
        .map(|root| root.join(&active).join("cursors"))
        .collect();
    for root in roots {
        if let Ok(entries) = fs::read_dir(root) {
            themes.extend(
                entries
                    .flatten()
                    .map(|e| e.path().join("cursors"))
                    .filter(|p| p.is_dir()),
            );
        }
    }
    let mut seen = HashSet::new();
    let mut templates = Vec::new();
    for dir in themes {
        for &(style, names) in STYLES {
            for name in names {
                let Ok(path) = dir.join(name).canonicalize() else {
                    continue;
                };
                if !seen.insert(path.clone())
                    || !path
                        .metadata()
                        .is_ok_and(|m| m.is_file() && m.len() <= 4 * 1024 * 1024)
                {
                    continue;
                }
                let Ok(data) = fs::read(path) else { continue };
                for (w, pixels) in images(&data) {
                    if let Some(shape) = Shape::new(w, pixels) {
                        templates.push((style, shape));
                        if templates.len() == 4096 {
                            return templates;
                        }
                    }
                }
            }
        }
    }
    templates
}

pub(super) fn classify(width: u32, height: u32, pixels: &[u8]) -> i32 {
    static TEMPLATES: OnceLock<Vec<(i32, Shape)>> = OnceLock::new();
    thread_local! {
        static LAST: RefCell<(u32, Vec<u8>, i32)> = const { RefCell::new((0, Vec::new(), 0)) };
    }
    if !(1..=512).contains(&width)
        || !(1..=512).contains(&height)
        || pixels.len() != (width * height * 4) as usize
    {
        return 0;
    }
    LAST.with_borrow_mut(|(w, bitmap, style)| {
        if width != *w || pixels != bitmap.as_slice() {
            *style = Shape::new(width as usize, pixels)
                .map_or(0, |s| s.identify(TEMPLATES.get_or_init(load)));
            *w = width;
            bitmap.clear();
            bitmap.extend_from_slice(pixels);
        }
        *style
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scaled_and_padded() {
        let sprite = |scale: usize, pad: usize| {
            let width = 8 * scale + 2 * pad;
            let mut data = vec![0; width * width * 4];
            for y in 0..8 * scale {
                for x in 0..8 * scale {
                    if x / scale == y / scale {
                        data[((y + pad) * width + x + pad) * 4 + 3] = 255;
                    }
                }
            }
            Shape::new(width, &data).unwrap()
        };
        let templates = [(7, sprite(1, 0))];
        assert_eq!(sprite(3, 13).identify(&templates), 7);
        assert_eq!(Shape::new(8, &[255; 256]).unwrap().identify(&templates), 0);
    }

    #[test]
    fn invalid_or_invisible_is_unknown() {
        assert_eq!(classify(u32::MAX, 1, &[]), 0);
        assert_eq!(classify(4, 4, &[255; 63]), 0);
        assert_eq!(classify(4, 4, &[0; 64]), 0);
        assert_eq!(images(b"Xcur").count(), 0);
    }

    #[test]
    fn reads_xcursor_bgra_and_skips_truncation() {
        let words: [u32; 16] = [
            0x72756358, 16, 1, 1, 0xfffd0002, 2, 28, 36, 0xfffd0002, 2, 1, 2, 2, 0, 0, 0,
        ];
        let mut data: Vec<_> = words.into_iter().flat_map(u32::to_le_bytes).collect();
        data.extend([1, 2, 3, 255].repeat(4));
        assert_eq!(images(&data).next(), Some((2, &data[64..])));
        data.pop();
        assert_eq!(images(&data).count(), 0);
    }
}
