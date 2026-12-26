//! Drawing helpers shared by both panel families: ordered dithering, the
//! volume bar, the progress bar, the source icons, the track details and the
//! scrolling track title.

use crate::display::Canvas;
use crate::font::{Fonts, Size};
use crate::snapshot::FrameSnapshot;

/// Ordered (Bayer 4x4) dither thresholds: smooth gradients with 16 grey
/// levels (and readable shapes once thresholded on the mono panel).
const BAYER: [[u8; 4]; 4] = [[0, 8, 2, 10], [12, 4, 14, 6], [3, 11, 1, 9], [15, 7, 13, 5]];

/// Grey level for a fractional level lv (0..15) at pixel (x, y).
#[inline]
pub fn dither(lv: f32, x: i32, y: i32) -> u8 {
    let lo = lv as i32;
    let frac16 = ((lv - lo as f32) * 16.0) as i32;
    (lo + (frac16 > BAYER[(y & 3) as usize][(x & 3) as usize] as i32) as i32).min(15) as u8
}

/// Speed of the stream hatching, px/s.
const HATCH_SPEED: f32 = 12.0;

/// Progress bar inside a frame: filled up to elapsed/total, or, for a
/// stream with no end (total 0), diagonal hatching scrolling to the right.
/// `phase` (s) accumulates the frame times.
pub fn progress_bar(cv: &mut Canvas, (x, y, w, h): (i32, i32, i32, i32), inset: i32,
                    elapsed: u32, total: u32, phase: f32) {
    cv.rect(x, y, w, h, false, 15);
    let (ix, iy, iw, ih) = (x + 1 + inset, y + 1 + inset, w - 2 - 2 * inset, h - 2 - 2 * inset);
    if total > 0 {
        let pw = (elapsed.min(total) as i64 * iw as i64 / total as i64) as i32;
        if pw > 0 {
            cv.rect(ix, iy, pw, ih, true, 15);
        }
        return;
    }
    // Stripes as wide as the bar is tall, as wide again apart
    let period = 2 * ih.max(2);
    let shift = (phase * HATCH_SPEED) as i32;
    for r in 0..ih {
        for c in 0..iw {
            if (c + r - shift).rem_euclid(period) < period / 2 {
                cv.pixel(ix + c, iy + r, 15);
            }
        }
    }
}

/// What is playing, shown by an icon on Track Info.
#[derive(Clone, Copy)]
pub enum SourceIcon {
    /// A library track
    Disc,
    /// A stream with no end (web radio)
    Radio,
    /// A phone over Bluetooth
    Bluetooth,
}

// Icons, 16x10 (mono panel) and 32x20 (greyscale): '#' lit, '+' half grey,
// '-' faint (smoothing, grille, grooves; only '#' in the mono ones).
const RADIO_SMALL: [&str; 10] = [
    "...........#....",
    "..........#.....",
    ".##############.",
    "#..............#",
    "#.#.#.#..####..#",
    "#..#.#...#..#..#",
    "#.#.#.#..####..#",
    "#..#.#.........#",
    "#.#.#.#..#..#..#",
    ".##############.",
];

const RADIO_LARGE: [&str; 20] = [
    "..........................+#....",
    ".........................#.+....",
    "........................#.......",
    ".......................#........",
    "......................#.........",
    ".+############################+.",
    "+#............................#+",
    "#......#####...................#",
    "#.....#.+.+.#.....###########..#",
    "#....#.+.+.+.#....#.+.+#+.+.#..#",
    "#...#.+.+.+.+.#...#....#....#..#",
    "#...#+.+.+.+.+#...#....#....#..#",
    "#...#.+.+.+.+.#...###########..#",
    "#...#+.+.+.+.+#................#",
    "#...#.+.+.+.+.#....+#+...+#+...#",
    "#....#.+.+.+.#.....###...###...#",
    "#.....#.+.+.#......+#+...+#+...#",
    "#......#####...................#",
    "+#............................#+",
    ".+############################+.",
];

const DISC_SMALL: [&str; 10] = [
    "...####.........",
    ".##....##.......",
    ".#...##.#.......",
    "#......#.#......",
    "#...##.#.#......",
    "#...##...#......",
    "#........#......",
    ".#......#.......",
    ".##....##.......",
    "...####.........",
];

const DISC_LARGE: [&str; 20] = [
    ".......######...................",
    ".....##......##.................",
    "...##..--..+++.##...............",
    "..##.-..---+++++##..............",
    "..#.-.-..--++++++#..............",
    ".#.-.-.-...++++++.#.............",
    ".#..-....++..+++..#.............",
    "#.-..-.++++++.-..-.#............",
    "#.--...++++++...--.#............",
    "#..--.+++..+++.--..#............",
    "#..--.+++..+++.--..#............",
    "#.--...++++++...--.#............",
    "#.-..-.++++++.-..-.#............",
    ".#..-....++....-..#.............",
    ".#.-.-.-....-.-.-.#.............",
    "..#.-.-..--..-.-.#..............",
    "..##.-..----..-.##..............",
    "...##..--..--..##...............",
    ".....##......##.................",
    ".......######...................",
];

const BLUETOOTH_SMALL: [&str; 10] = [
    "...#............",
    "...##...........",
    ".#.#.#..........",
    "..###...........",
    "...#............",
    "...#............",
    "..###...........",
    ".#.#.#..........",
    "...##...........",
    "...#............",
];

const BLUETOOTH_LARGE: [&str; 20] = [
"......##........................",
    "......###.......................",
    "......####......................",
    "......##.##.....................",
    "......##..##....................",
    "......##...##...................",
    ".##...##..##....................",
    "..##..#####.....................",
    "...######.......................",
    ".....###........................",
    ".....###........................",
    "...######.......................",
    "..##..#####.....................",
    ".##...##..##....................",
    "......##...##...................",
    "......##..##....................",
    "......##.##.....................",
    "......####......................",
    "......###.......................",
    "......##........................",
];

/// The icon, top-left at (x, y): 16x10 on the mono panel, 32x20 if `large`.
pub fn source_icon(cv: &mut Canvas, x: i32, y: i32, icon: SourceIcon, large: bool) {
    let rows: &[&str] = match (icon, large) {
        (SourceIcon::Disc, false) => &DISC_SMALL,
        (SourceIcon::Disc, true) => &DISC_LARGE,
        (SourceIcon::Radio, false) => &RADIO_SMALL,
        (SourceIcon::Radio, true) => &RADIO_LARGE,
        (SourceIcon::Bluetooth, false) => &BLUETOOTH_SMALL,
        (SourceIcon::Bluetooth, true) => &BLUETOOTH_LARGE,
    };
    for (r, line) in rows.iter().enumerate() {
        for (c, b) in line.bytes().enumerate() {
            let level = match b {
                b'#' => 15,
                b'+' => 8,
                b'-' => 4,
                _ => continue,
            };
            cv.pixel(x + c as i32, y + r as i32, level);
        }
    }
}

/// Look of the volume bar on one panel family.
pub struct VolumeBar {
    pub w: i32,
    pub h: i32,
    pub size: Size,
    /// Dithered dark-to-light fill (greyscale); else solid (mono).
    pub gradient: bool,
    pub tick_level: u8,
}

impl VolumeBar {
    /// Rounded bar centred on the panel: filled up to the volume, quarter
    /// ticks on the empty track, percentage in the middle drawn black over
    /// the fill and white over the track, split pixel-exactly at the fill
    /// edge.
    pub fn draw(&self, cv: &mut Canvas, fonts: &Fonts, vol: i32) {
        let (w, h) = (self.w, self.h);
        let (x, y) = ((cv.width() - w) / 2, (cv.height() - h) / 2);
        let vol = vol.clamp(0, 100);

        cv.rect(x - 4, y - 4, w + 8, h + 8, true, 0); // backdrop
        // Frame with cut corners (reads as rounded at this size).
        cv.line(x + 2, y, x + w - 3, y, 15);
        cv.line(x + 2, y + h - 1, x + w - 3, y + h - 1, 15);
        cv.line(x, y + 2, x, y + h - 3, 15);
        cv.line(x + w - 1, y + 2, x + w - 1, y + h - 3, 15);
        for (px, py) in [(x + 1, y + 1), (x + w - 2, y + 1), (x + 1, y + h - 2), (x + w - 2, y + h - 2)] {
            cv.pixel(px, py, 15);
        }

        // Track, 1 px inside the frame.
        let (tx, ty, tw, th) = (x + 2, y + 2, w - 4, h - 4);
        let fill = vol * tw / 100;
        for i in 0..fill {
            let lv = 4.0 + 11.0 * i as f32 / (tw - 1) as f32;
            for r in 0..th {
                let level = if self.gradient { dither(lv, tx + i, ty + r) } else { 15 };
                cv.pixel(tx + i, ty + r, level);
            }
        }
        for q in 1..4 {
            let qx = tx + tw * q / 4;
            if qx >= tx + fill {
                cv.line(qx, ty, qx, ty + 2, self.tick_level);
                cv.line(qx, ty + th - 3, qx, ty + th - 1, self.tick_level);
            }
        }

        let text = format!("{vol}%");
        let text_x = x + (w - fonts.width(&text, self.size)) / 2;
        let base = ty + (th + fonts.cap_height(self.size)) / 2;
        if fill > 0 {
            fonts.render(cv, &text, text_x, base, self.size, true, 15, Some((tx, fill)));
        }
        if fill < tw {
            fonts.render(cv, &text, text_x, base, self.size, false, 15, Some((tx + fill, tw - fill)));
        }
    }
}

/// Ping-pong text scroller: waits, scrolls to the end, waits, scrolls back.
/// Text that fits stays still. Every text of variable length goes through
/// one, so that nothing is ever cut.
pub struct TextScroller {
    size: Size,
    text: String,
    width: i32,
    t: f32, // s, since the text was set
}

impl TextScroller {
    const SPEED: f32 = 25.0; // px/s
    const WAIT: f32 = 2.0; // s, at each end

    pub fn new(size: Size) -> Self {
        Self { size, text: String::new(), width: 0, t: 0.0 }
    }

    /// Pixels scrolled after `t` s, for a text `overflow` px too wide.
    fn offset(t: f32, overflow: i32) -> i32 {
        let travel = overflow as f32 / Self::SPEED;
        let t = t % (2.0 * (Self::WAIT + travel));
        let out = (t - Self::WAIT).clamp(0.0, travel);
        let back = (t - 2.0 * Self::WAIT - travel).max(0.0);
        ((out - back) * Self::SPEED) as i32
    }

    /// Moves on by dt (from the start if the text is new); returns how far
    /// the text is scrolled in a column of w px.
    fn advance(&mut self, fonts: &Fonts, text: &str, w: i32, dt: f32) -> i32 {
        if text != self.text {
            *self = Self { text: text.to_string(), width: fonts.width(text, self.size), ..Self::new(self.size) };
        }
        if self.width <= w {
            return 0;
        }
        self.t += dt.clamp(0.0, 0.1);
        Self::offset(self.t, self.width - w)
    }

    /// Draws the text with its baseline at y, clipped to [x, x + w): from
    /// the left edge, or centred if it fits.
    pub fn centered(&mut self, cv: &mut Canvas, fonts: &Fonts, text: &str, (x, y, w): (i32, i32, i32), dt: f32) {
        let scrolled = self.advance(fonts, text, w, dt);
        let left = x + (w - self.width).max(0) / 2 - scrolled;
        fonts.render(cv, text, left, y, self.size, false, 15, Some((x, w)));
    }

    /// Same, always from the left edge. `invert`: dark on a lit bar.
    pub fn line(&mut self, cv: &mut Canvas, fonts: &Fonts, text: &str, (x, y, w): (i32, i32, i32),
                invert: bool, level: u8, dt: f32) {
        let left = x - self.advance(fonts, text, w, dt);
        fonts.render(cv, text, left, y, self.size, invert, level, Some((x, w)));
    }
}

/// What is playing, as Track Info and Turntable show it.
pub struct Source {
    pub icon: SourceIcon,
    pub name: &'static str,
    /// A stream with no end (web radio).
    pub live: bool,
}

impl Source {
    pub fn of(snap: &FrameSnapshot) -> Self {
        if snap.bt_streaming {
            Self { icon: SourceIcon::Bluetooth, name: "Bluetooth", live: false }
        } else if snap.total_s == 0 && !snap.track.format.is_empty() {
            Self { icon: SourceIcon::Radio, name: "Web radio", live: true }
        } else {
            Self { icon: SourceIcon::Disc, name: "Library", live: false }
        }
    }
}

/// The title alone; a phone may not have sent one yet.
pub fn title(snap: &FrameSnapshot) -> &str {
    if snap.track.title.is_empty() { &snap.track.formatted_text } else { &snap.track.title }
}

/// "44kHz 16bit": MPD's format without the channels.
pub fn format_text(snap: &FrameSnapshot) -> String {
    let f = &snap.track.format;
    f.strip_suffix("/2ch").unwrap_or(f).replace('/', " ")
}

/// "mm:ss", or "h:mm:ss" from 100 minutes up (radios).
pub fn clock(s: u32) -> String {
    if s < 6000 { format!("{:02}:{:02}", s / 60, s % 60) } else { format!("{}:{:02}:{:02}", s / 3600, s / 60 % 60, s % 60) }
}

/// "Album (year)", either part being optional.
pub fn album_text(snap: &FrameSnapshot) -> String {
    let t = &snap.track;
    match (t.album.is_empty(), t.date.is_empty()) {
        (false, false) => format!("{} ({})", t.album, t.date),
        (true, false) => t.date.clone(),
        _ => t.album.clone(),
    }
}

/// Text ending at the right edge of the panel.
pub fn draw_right(cv: &mut Canvas, fonts: &Fonts, baseline: i32, text: &str, size: Size, level: u8) {
    fonts.draw(cv, cv.width() - fonts.width(text, size), baseline, text, size, level);
}

/// The track title scrolling across the top of each panel.
pub struct Titles {
    left: TextScroller,
    right: TextScroller,
    /// y is the top of the text row (SSD1322 layouts) rather than its
    /// baseline (SSD1309 layouts).
    top_aligned: bool,
}

impl Default for Titles {
    /// SSD1322 layout: Regular size, y = top of the row.
    fn default() -> Self {
        Self { left: TextScroller::new(Size::Regular), right: TextScroller::new(Size::Regular), top_aligned: true }
    }
}

impl Titles {
    /// SSD1309 layout: Small size, y = baseline.
    pub fn small() -> Self {
        Self { left: TextScroller::new(Size::Small), right: TextScroller::new(Size::Small), top_aligned: false }
    }

    pub fn draw(&mut self, cv: &mut Canvas, fonts: &Fonts, left: bool, y: i32, snap: &FrameSnapshot) {
        let text = &snap.track.formatted_text;
        if text.is_empty() {
            return;
        }
        let s = if left { &mut self.left } else { &mut self.right };
        let baseline = if self.top_aligned { y + fonts.ascent(s.size) } else { y };
        s.centered(cv, fonts, text, (0, baseline, cv.width()), snap.dt);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scroller_waits_at_both_ends() {
        let at = |t| TextScroller::offset(t, 50); // 2 s of travel each way
        assert_eq!([at(0.0), at(1.9), at(3.0), at(4.0), at(5.9)], [0, 0, 25, 50, 50]);
        assert_eq!([at(7.0), at(8.0), at(9.9), at(11.0)], [25, 0, 0, 25]);
    }

    #[test]
    fn clock_switches_to_hours_past_100_minutes() {
        assert_eq!((clock(83).as_str(), clock(5999).as_str()), ("01:23", "99:59"));
        assert_eq!((clock(6000).as_str(), clock(36_061).as_str()), ("1:40:00", "10:01:01"));
    }
}
