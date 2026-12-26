//! Turntable: a record spinning at 33 rpm whose tone arm follows the
//! progress of the track, or, for a web radio, a mast sending waves; the
//! track details beside it. On the right panel, a mirrored 32-bar spectrum
//! (left channel up, right down) with falling peaks.

use crate::viz::{Frame, Viz};
use crate::display::Canvas;
use crate::font::{Fonts, Size};
use crate::snapshot::FrameSnapshot;
use crate::ui::{self, Source, TextScroller, clock, draw_right};
use std::f32::consts::TAU;

const BARS: usize = 32; // 2 bands each

// Text column, right of the picture.
const TX: i32 = 68;
const TW: i32 = 128 - TX;

/// Where the waves may show: pixel, distance to the antenna.
struct WavePixel {
    x: i32,
    y: i32,
    d: f32,
}

pub struct Turntable {
    title: TextScroller,
    artist: TextScroller,
    album: TextScroller,
    record: Canvas, // all but the label's print, drawn once
    waves: Vec<WavePixel>,
    angle: f32, // of the record
    waves_t: f32,
    hatch_phase: f32, // s, scrolls the stream hatching
    peaks: [[f32; BARS]; 2],
}

impl Turntable {
    // Record.
    const CX: i32 = 30;
    const CY: i32 = 33;
    const R: f32 = 29.0;
    const LABEL_R: f32 = 10.0;
    const SPEED: f32 = TAU * 33.333 / 60.0; // rad/s
    // Mast: height of the antenna, reach and speed (px/s) of its waves.
    const MAST_Y: i32 = 22;
    const REACH: f32 = 29.0;
    const WAVE_SPEED: f32 = 12.0;
    const WAVELENGTH: f32 = 7.0;
    // Mirrored spectrum.
    const BAR_MAX: f32 = 29.0;
    const PEAK_FALL: f32 = 15.0; // px/s

    pub fn new() -> Self {
        Self {
            title: TextScroller::new(Size::Small),
            artist: TextScroller::new(Size::Small),
            album: TextScroller::new(Size::Small),
            record: Self::draw_record(),
            waves: Self::wave_pixels(),
            angle: 0.0,
            waves_t: 0.0,
            hatch_phase: 0.0,
            peaks: [[0.0; BARS]; 2],
        }
    }

    fn draw_record() -> Canvas {
        let mut cv = Canvas::new(128, 64);
        let r = Self::R as i32 + 1;
        for dy in -r..=r {
            for dx in -r..=r {
                let d = (dx as f32).hypot(dy as f32);
                // Rim, label with its hole, and the grooves where the lamp
                // reflects on them
                let sheen = ((dy as f32).atan2(dx as f32) * 2.0 + 1.2).cos() > 0.55;
                let groove = d > Self::LABEL_R + 2.0 && d < Self::R - 2.0 && d as i32 % 3 == 0 && sheen;
                if (d - Self::R).abs() < 0.6 || groove || (d < Self::LABEL_R && d > 1.5) {
                    cv.pixel(Self::CX + dx, Self::CY + dy, 15);
                }
            }
        }
        cv
    }

    fn wave_pixels() -> Vec<WavePixel> {
        let r = Self::REACH as i32;
        let mut waves = Vec::new();
        for dy in -r..=r {
            for dx in -r..=r {
                let d = (dx as f32).hypot(dy as f32);
                let a = (dy as f32).atan2(dx.abs() as f32).abs(); // from the horizontal
                if (6.0..Self::REACH).contains(&d) && a < 0.75 {
                    waves.push(WavePixel { x: Self::CX + dx, y: Self::MAST_Y + dy, d });
                }
            }
        }
        waves
    }

    fn turntable(&self, cv: &mut Canvas, snap: &FrameSnapshot) {
        cv.buf.copy_from_slice(&self.record.buf);
        // Print on the label, turning with it
        for dy in -8..=8i32 {
            for dx in -8..=8i32 {
                let d = (dx as f32).hypot(dy as f32);
                if d > 3.5 && d < 8.0 && ((dy as f32).atan2(dx as f32) - self.angle).rem_euclid(TAU) < 1.2 {
                    cv.pixel(Self::CX + dx, Self::CY + dy, 0);
                }
            }
        }
        // Tone arm: from the outer groove to the label over the track. It
        // is outlined in black, to stand out from the grooves.
        let p = if snap.total_s > 0 { snap.elapsed_s as f32 / snap.total_s as f32 } else { 0.0 };
        let (r, a) = (27.0 - 14.0 * p, 0.5 - 0.3 * p);
        let (nx, ny) = (Self::CX + (r * a.cos()) as i32, Self::CY + (r * a.sin()) as i32);
        const PIVOT: (i32, i32) = (59, 4);
        for (o, level) in [(-1, 0), (2, 0), (0, 15), (1, 15)] {
            cv.line(PIVOT.0 + o, PIVOT.1, nx + o, ny, level);
        }
        cv.rect(nx - 2, ny - 2, 6, 5, true, 0);
        cv.rect(nx - 1, ny - 1, 4, 3, true, 15); // head
        cv.rect(PIVOT.0 - 2, PIVOT.1 - 2, 5, 5, true, 15);
        cv.pixel(PIVOT.0, PIVOT.1, 0);
    }

    fn mast(&self, cv: &mut Canvas, snap: &FrameSnapshot) {
        let (cx, cy) = (Self::CX, Self::MAST_Y);
        const FOOT: i32 = 62;
        // Louder music sends the waves further
        let reach = 14.0 + (Self::REACH - 14.0) * ((snap.vu_l + snap.vu_r) as f32 / 300.0).min(1.0);
        for p in self.waves.iter().filter(|p| p.d < reach) {
            if (p.d - self.waves_t * Self::WAVE_SPEED).rem_euclid(Self::WAVELENGTH) < 1.6 {
                cv.pixel(p.x, p.y, 15);
            }
        }
        cv.rect(cx - 1, cy - 2, 3, 5, true, 15);
        cv.rect(cx - 2, cy - 1, 5, 3, true, 15);
        let half = |y: i32| (y - cy) * 9 / (FOOT - cy);
        for side in [-1, 1] {
            cv.line(cx, cy, cx + side * 9, FOOT, 15);
        }
        for (i, y) in (32..60).step_by(10).enumerate() {
            let side = if i % 2 == 0 { 1 } else { -1 };
            cv.line(cx - side * half(y), y, cx + side * half(y + 10), y + 10, 15);
        }
        cv.line(cx - 14, FOOT, cx + 14, FOOT, 15);
    }

    fn details(&mut self, cv: &mut Canvas, fonts: &Fonts, snap: &FrameSnapshot, live: bool) {
        let t = &snap.track;
        self.title.line(cv, fonts, ui::title(snap), (TX, 7, TW), false, 15, snap.dt);
        self.artist.line(cv, fonts, &t.artist, (TX, 17, TW), false, 15, snap.dt);
        self.album.line(cv, fonts, &ui::album_text(snap), (TX, 27, TW), false, 15, snap.dt);
        let quality = if snap.bt_streaming { "Bluetooth" } else { t.bitrate.as_str() };
        fonts.draw(cv, TX, 40, quality, Size::Small, 15);
        fonts.draw(cv, TX, 53, &clock(snap.elapsed_s), Size::Small, 15);
        if live {
            draw_right(cv, fonts, 53, "LIVE", Size::Small, 15);
        } else if snap.total_s > 0 {
            draw_right(cv, fonts, 53, &clock(snap.total_s), Size::Small, 15);
        }
        if live || snap.total_s > 0 {
            ui::progress_bar(cv, (TX, 57, TW, 6), 0, snap.elapsed_s, snap.total_s, self.hatch_phase);
        }
    }

    fn spectrum(&mut self, cv: &mut Canvas, snap: &FrameSnapshot) {
        cv.clear();
        for (c, bands) in [&snap.spectrum_large_l, &snap.spectrum_large_r].into_iter().enumerate() {
            for (i, pair) in bands.chunks_exact(2).take(BARS).enumerate() {
                let x = i as i32 * 4;
                let h = (pair[0] + pair[1]) as f32 / 510.0 * Self::BAR_MAX;
                let peak = &mut self.peaks[c][i];
                *peak = h.max(*peak - Self::PEAK_FALL * snap.dt);
                let (h, p) = (1 + h as i32, 2 + *peak as i32);
                if c == 0 {
                    cv.rect(x, 32 - h, 3, h, true, 15);
                    cv.rect(x, 31 - p, 3, 1, true, 15);
                } else {
                    cv.rect(x, 33, 3, h, true, 15);
                    cv.rect(x, 33 + p, 3, 1, true, 15);
                }
            }
        }
    }
}

impl Viz for Turntable {
    fn name(&self) -> &'static str {
        "Turntable"
    }

    fn render(&mut self, f: &mut Frame, snap: &FrameSnapshot) {
        let live = Source::of(snap).live;
        if snap.track.is_playing { // paused: the record and the waves stop
            self.angle = (self.angle + snap.dt * Self::SPEED) % TAU;
            self.waves_t = (self.waves_t + snap.dt) % (Self::WAVELENGTH / Self::WAVE_SPEED);
            self.hatch_phase += snap.dt;
        }
        f.left.clear();
        if live {
            self.mast(f.left, snap);
        } else {
            self.turntable(f.left, snap);
        }
        self.details(f.left, f.fonts, snap, live);
        self.spectrum(f.right, snap);
    }
}
