//! Track details on the left panel: source, title, artist, album (or
//! station) and format, brightest first. On the right, a dial: the elapsed
//! time inside a progress ring, circled by the spectrum (bass at the
//! bottom, treble at the top, one channel per side).

use crate::viz::{Frame, Viz};
use crate::display::Canvas;
use crate::font::{Fonts, Size};
use crate::snapshot::FrameSnapshot;
use crate::ui::{self, Source, TextScroller, clock, dither, draw_right};
use std::f32::consts::{PI, TAU};

/// One pixel of the dial, with its place worked out once.
struct DialPixel {
    x: u8,
    y: u8,
    cover: f32, // anti-aliasing, 0..1
    part: Part,
}

enum Part {
    /// Progress ring: turn clockwise from the top, 0..1.
    Ring(f32),
    /// Spectrum bar: channel, bar, height above the dial (px).
    Bar(usize, usize, f32),
}

const BARS: usize = 40; // per channel, 3 bands each

pub struct TrackInfo {
    title: TextScroller,
    artist: TextScroller,
    album: TextScroller,
    dial: Vec<DialPixel>,
    peaks: [[f32; BARS]; 2],
    phase: f32, // s, turns the light of the ring on a stream
}

impl TrackInfo {
    const CX: i32 = 120;
    const CY: i32 = 64;
    const RING: (f32, f32) = (33.0, 37.0); // inner, outer radius
    const R0: f32 = 40.0; // foot of the bars
    const BAR_MAX: f32 = 22.0;
    const PEAK_FALL: f32 = 10.0; // px/s

    pub fn new() -> Self {
        Self {
            title: TextScroller::new(Size::Large),
            artist: TextScroller::new(Size::Regular),
            album: TextScroller::new(Size::Regular),
            dial: Self::dial(),
            peaks: [[0.0; BARS]; 2],
            phase: 0.0,
        }
    }

    fn dial() -> Vec<DialPixel> {
        let mut dial = Vec::new();
        for y in 0..128i32 {
            for x in 0..240i32 {
                let (dx, dy) = ((x - Self::CX) as f32, (y - Self::CY) as f32);
                let d = dx.hypot(dy);
                let (part, cover) = if (Self::RING.0..Self::RING.1).contains(&d) {
                    let turn = dx.atan2(-dy).rem_euclid(TAU) / TAU;
                    (Part::Ring(turn), (d - Self::RING.0).min(Self::RING.1 - d).min(1.0))
                } else if (Self::R0..Self::R0 + Self::BAR_MAX + 3.0).contains(&d) {
                    let u = dx.abs().atan2(dy) / PI * BARS as f32; // 0 at the bottom
                    let bar = (u as usize).min(BARS - 1);
                    let off_axis = (u - bar as f32 - 0.5).abs() * PI / BARS as f32 * d;
                    (Part::Bar((dx > 0.0) as usize, bar, d - Self::R0), (1.6 - off_axis).min(1.0))
                } else {
                    continue;
                };
                if cover > 0.0 {
                    dial.push(DialPixel { x: x as u8, y: y as u8, cover, part });
                }
            }
        }
        dial
    }

    fn details(&mut self, cv: &mut Canvas, fonts: &Fonts, snap: &FrameSnapshot) {
        let (t, source) = (&snap.track, Source::of(snap));
        let w = cv.width();
        cv.clear();
        ui::source_icon(cv, 0, 0, source.icon, true);
        fonts.draw(cv, if snap.bt_streaming { 24 } else { 38 }, 15, source.name, Size::Regular, 8);
        self.title.line(cv, fonts, ui::title(snap), (0, 50, w), false, 15, snap.dt);
        self.artist.line(cv, fonts, &t.artist, (0, 73, w), false, 12, snap.dt);
        self.album.line(cv, fonts, &ui::album_text(snap), (0, 92, w), false, 7, snap.dt);
        cv.line(0, 104, w - 1, 104, 3);
        if snap.bt_streaming {
            fonts.draw(cv, 0, 121, "A2DP", Size::Regular, 7);
        } else {
            fonts.draw(cv, 0, 121, &ui::format_text(snap), Size::Regular, 7);
            draw_right(cv, fonts, 121, &t.bitrate, Size::Regular, 7);
        }
    }

    fn draw_dial(&mut self, cv: &mut Canvas, fonts: &Fonts, snap: &FrameSnapshot) {
        let live = Source::of(snap).live;
        let progress = if snap.total_s > 0 { snap.elapsed_s as f32 / snap.total_s as f32 } else { 0.0 };
        let mut bars = [[0.0f32; BARS]; 2];
        for (c, bands) in [&snap.spectrum_large_l, &snap.spectrum_large_r].into_iter().enumerate() {
            for (i, group) in bands.chunks_exact(3).take(BARS).enumerate() {
                let h = 1.5 + Self::BAR_MAX * group.iter().sum::<i32>() as f32 / 765.0;
                bars[c][i] = h;
                self.peaks[c][i] = h.max(self.peaks[c][i] - Self::PEAK_FALL * snap.dt);
            }
        }
        cv.clear();
        for p in &self.dial {
            let level = match p.part {
                // Three lights going round, for a stream
                Part::Ring(turn) if live => 3.0 + 11.0 * (0.5 + 0.5 * (turn * 3.0 * TAU - self.phase * 3.0).sin()).powi(3),
                Part::Ring(turn) => if turn < progress { 14.0 } else { 2.5 },
                Part::Bar(c, i, h) if h <= bars[c][i] => 5.0 + 10.0 * h / Self::BAR_MAX,
                Part::Bar(c, i, h) if (h - self.peaks[c][i] - 1.0).abs() < 0.7 => 13.0,
                Part::Bar(..) => continue,
            };
            let (x, y) = (p.x as i32, p.y as i32);
            cv.pixel(x, y, dither((level * p.cover).min(15.0), x, y));
        }
        // Past 100 minutes the time only fits in the smaller size
        let size = if snap.elapsed_s < 6000 { Size::Large } else { Size::Regular };
        fonts.draw_centered(cv, Self::CX + 1, 67, &clock(snap.elapsed_s), size, 15);
        if live {
            fonts.draw_centered(cv, Self::CX + 1, 85, "LIVE", Size::Regular, 8);
        } else if snap.total_s > 0 {
            fonts.draw_centered(cv, Self::CX + 1, 85, &clock(snap.total_s), Size::Regular, 8);
        }
    }
}

impl Viz for TrackInfo {
    fn name(&self) -> &'static str {
        "Track Info"
    }

    fn render(&mut self, f: &mut Frame, snap: &FrameSnapshot) {
        self.phase = (self.phase + snap.dt) % TAU;
        self.details(f.left, f.fonts, snap);
        self.draw_dial(f.right, f.fonts, snap);
    }
}
