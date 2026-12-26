//! Turntable: a record spinning at 33 rpm whose tone arm follows the
//! progress of the track, or, for a web radio, a mast whose waves follow
//! the level; the track details beside it. On the right panel, a mirrored
//! 60-bar spectrum (left channel up, right down) with falling peaks.

use super::{SCREEN_HEIGHT, SCREEN_WIDTH, disc};
use crate::viz::{Frame, Viz};
use crate::display::Canvas;
use crate::font::{Fonts, Size};
use crate::snapshot::FrameSnapshot;
use crate::ui::{self, Source, TextScroller, clock, dither, draw_right};
use std::f32::consts::TAU;

const BARS: usize = 60; // 2 bands each

// Text column, right of the picture.
const TX: i32 = 118;
const TW: i32 = SCREEN_WIDTH as i32 - TX;

/// Where the waves may show: pixel, distance to the antenna, brightness.
struct WavePixel {
    x: i32,
    y: i32,
    d: f32,
    gain: f32,
}

pub struct Turntable {
    title: TextScroller,
    artist: TextScroller,
    album: TextScroller,
    record: Canvas, // all but the label's print, drawn once
    waves: Vec<WavePixel>,
    angle: f32, // of the record
    waves_t: f32,
    phase: f32, // s, moves the light along the bar on a stream
    peaks: [[f32; BARS]; 2],
}

impl Turntable {
    // Record.
    const CX: i32 = 54;
    const CY: i32 = 66;
    const R: f32 = 52.0;
    const LABEL_R: f32 = 18.0;
    const SPEED: f32 = TAU * 33.333 / 60.0; // rad/s
    // Mast: height of the antenna, reach and speed (px/s) of its waves.
    const MAST_Y: i32 = 46;
    const REACH: f32 = 52.0;
    const WAVE_SPEED: f32 = 22.0;
    const WAVELENGTH: f32 = 13.0;
    // Mirrored spectrum.
    const BAR_MAX: f32 = 60.0;
    const PEAK_FALL: f32 = 25.0; // px/s

    pub fn new() -> Self {
        Self {
            title: TextScroller::new(Size::Regular),
            artist: TextScroller::new(Size::Regular),
            album: TextScroller::new(Size::Regular),
            record: Self::draw_record(),
            waves: Self::wave_pixels(),
            angle: 0.0,
            waves_t: 0.0,
            phase: 0.0,
            peaks: [[0.0; BARS]; 2],
        }
    }

    fn draw_record() -> Canvas {
        let mut cv = Canvas::new(SCREEN_WIDTH, SCREEN_HEIGHT);
        let r = Self::R as i32 + 1;
        for dy in -r..=r {
            for dx in -r..=r {
                let d = (dx as f32).hypot(dy as f32);
                let ring = d as i32;
                let level = if d > Self::R + 0.5 {
                    continue;
                } else if d > Self::R - 1.5 {
                    9.0 * (Self::R + 0.5 - d).min(1.0) // rim
                } else if d > Self::LABEL_R + 1.0 {
                    // Grooves, gaps between songs, and the two reflections
                    // of a lamp, which do not turn with the record
                    let sheen = ((dy as f32).atan2(dx as f32) * 2.0 + 1.2).cos().max(0.0).powi(10);
                    let groove = if ring % 3 == 0 { 0.6 } else { 1.0 };
                    let gap = if matches!(ring, 27 | 36 | 44) { 0.3 } else { 1.0 };
                    (1.6 + 9.0 * sheen) * groove * gap
                } else if d > Self::LABEL_R || d < 2.2 {
                    0.0
                } else {
                    11.0
                };
                let (x, y) = (Self::CX + dx, Self::CY + dy);
                cv.pixel(x, y, dither(level, x, y));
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
                if (9.0..Self::REACH).contains(&d) && a < 0.75 {
                    let gain = (1.0 - (d - 9.0) / 46.0) * (1.0 - (a / 0.8).powi(6));
                    waves.push(WavePixel { x: Self::CX + dx, y: Self::MAST_Y + dy, d, gain });
                }
            }
        }
        waves
    }

    fn turntable(&self, cv: &mut Canvas, snap: &FrameSnapshot) {
        cv.buf.copy_from_slice(&self.record.buf);
        // Print on the label, turning with it
        for dy in -15..=15i32 {
            for dx in -15..=15i32 {
                let d = (dx as f32).hypot(dy as f32);
                if d > 6.0 && d < 15.0 && d as i32 % 3 != 0
                    && ((dy as f32).atan2(dx as f32) - self.angle).rem_euclid(TAU) < 1.1 {
                    cv.pixel(Self::CX + dx, Self::CY + dy, 3);
                }
            }
        }
        // Tone arm: from the outer groove to the label over the track
        let p = if snap.total_s > 0 { snap.elapsed_s as f32 / snap.total_s as f32 } else { 0.0 };
        let (r, a) = (49.0 - 28.0 * p, 0.55 - 0.35 * p);
        let (nx, ny) = (Self::CX + (r * a.cos()) as i32, Self::CY + (r * a.sin()) as i32);
        const PIVOT: (i32, i32) = (106, 12);
        for o in 0..2 {
            cv.line(PIVOT.0 + o, PIVOT.1, nx + o, ny, 15);
        }
        cv.rect(nx - 1, ny - 1, 4, 5, true, 15); // head
        disc(cv, PIVOT.0, PIVOT.1, 5.0, 5, 12);
    }

    fn mast(&self, cv: &mut Canvas, snap: &FrameSnapshot) {
        let (cx, cy) = (Self::CX, Self::MAST_Y);
        const FOOT: i32 = 122;
        let loud = 5.0 + 12.0 * (snap.vu_l + snap.vu_r) as f32 / 510.0;
        for p in &self.waves {
            let w = ((p.d - self.waves_t * Self::WAVE_SPEED) * TAU / Self::WAVELENGTH).sin();
            if w > 0.0 {
                cv.pixel(p.x, p.y, dither((w * w * w * loud * p.gain).min(15.0), p.x, p.y));
            }
        }
        disc(cv, cx, cy, 4.0, 15, 15);
        for side in [-1, 1] {
            cv.line(cx, cy, cx + side * 16, FOOT, 11);
        }
        let half = |y: i32| (y - cy) * 16 / (FOOT - cy);
        for (i, y) in (62..118).step_by(14).enumerate() {
            let side = if i % 2 == 0 { 1 } else { -1 };
            cv.line(cx - half(y), y, cx + half(y), y, 6);
            cv.line(cx - side * half(y), y, cx + side * half(y + 14), y + 14, 6);
        }
        cv.line(cx - 24, FOOT, cx + 24, FOOT, 8);
    }

    fn details(&mut self, cv: &mut Canvas, fonts: &Fonts, snap: &FrameSnapshot, live: bool) {
        let t = &snap.track;
        self.title.line(cv, fonts, ui::title(snap), (TX, 14, TW), false, 15, snap.dt);
        self.artist.line(cv, fonts, &t.artist, (TX, 32, TW), false, 12, snap.dt);
        self.album.line(cv, fonts, &ui::album_text(snap), (TX, 49, TW), false, 7, snap.dt);
        let (format, bitrate) = if snap.bt_streaming { ("Bluetooth".into(), "A2DP") } else { (ui::format_text(snap), t.bitrate.as_str()) };
        fonts.draw(cv, TX, 69, &format, Size::Regular, 7);
        fonts.draw(cv, TX, 85, bitrate, Size::Regular, 7);
        fonts.draw(cv, TX, 107, &clock(snap.elapsed_s), Size::Regular, 15);
        if live {
            draw_right(cv, fonts, 107, "LIVE", Size::Regular, 8);
        } else if snap.total_s > 0 {
            draw_right(cv, fonts, 107, &clock(snap.total_s), Size::Regular, 8);
        }

        // Progress, or lights running along the bar for a stream
        const Y: i32 = 116;
        const H: i32 = 4;
        let done = if snap.total_s > 0 { (snap.elapsed_s.min(snap.total_s) as i64 * TW as i64 / snap.total_s as i64) as i32 } else { 0 };
        for i in 0..TW {
            let level = if live {
                2.0 + 11.0 * (0.5 + 0.5 * (i as f32 * TAU / 60.0 - self.phase * 3.0).sin()).powi(3)
            } else if i < done {
                5.0 + 8.0 * i as f32 / done as f32
            } else {
                2.0
            };
            for y in Y..Y + H {
                cv.pixel(TX + i, y, dither(level, TX + i, y));
            }
        }
        if snap.total_s > 0 {
            cv.rect(TX + done.min(TW - 2) - 1, Y - 2, 3, H + 4, true, 15);
        }
    }

    fn spectrum(&mut self, cv: &mut Canvas, snap: &FrameSnapshot) {
        cv.clear();
        for (c, bands) in [&snap.spectrum_large_l, &snap.spectrum_large_r].into_iter().enumerate() {
            let row = |k: i32| if c == 0 { 62 - k } else { 65 + k };
            for (i, pair) in bands.chunks_exact(2).take(BARS).enumerate() {
                let (x, h) = (i as i32 * 4, (pair[0] + pair[1]) as f32 / 510.0 * Self::BAR_MAX);
                for k in 0..h as i32 {
                    let level = 4.0 + 11.0 * k as f32 / Self::BAR_MAX;
                    for px in x..x + 3 {
                        cv.pixel(px, row(k), dither(level, px, row(k)));
                    }
                }
                let peak = &mut self.peaks[c][i];
                *peak = h.max(*peak - Self::PEAK_FALL * snap.dt);
                if *peak > 1.0 {
                    cv.rect(x, row(*peak as i32 + 1), 3, 1, true, 15);
                }
            }
        }
        cv.rect(0, 63, SCREEN_WIDTH as i32, 2, true, 3);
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
            self.phase = (self.phase + snap.dt) % TAU;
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
