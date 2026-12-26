//! Track details on the left panel: source and format, title, artist,
//! album (or station), time and progress. 64-band mirrored spectrum on the
//! right.

use crate::viz::{Frame, Viz};
use crate::display::Canvas;
use crate::font::{Fonts, Size};
use crate::snapshot::FrameSnapshot;
use crate::ui::{self, Source, TextScroller, clock, draw_right};

pub struct TrackInfo {
    title: TextScroller,
    artist: TextScroller,
    album: TextScroller,
    hatch_phase: f32, // s, scrolls the stream hatching
}

impl TrackInfo {
    pub fn new() -> Self {
        Self {
            title: TextScroller::new(Size::Large),
            artist: TextScroller::new(Size::Small),
            album: TextScroller::new(Size::Small),
            hatch_phase: 0.0,
        }
    }

    fn details(&mut self, cv: &mut Canvas, fonts: &Fonts, snap: &FrameSnapshot) {
        let (t, source) = (&snap.track, Source::of(snap));
        let w = cv.width();
        ui::source_icon(cv, 0, 0, source.icon, false);
        if snap.bt_streaming {
            fonts.draw(cv, 9, 8, source.name, Size::Small, 15);
            draw_right(cv, fonts, 8, "A2DP", Size::Small, 15);
        } else {
            fonts.draw(cv, 19, 8, &ui::format_text(snap), Size::Small, 15);
            draw_right(cv, fonts, 8, &t.bitrate, Size::Small, 15);
        }
        self.title.line(cv, fonts, ui::title(snap), (0, 24, w), false, 15, snap.dt);
        self.artist.line(cv, fonts, &t.artist, (0, 35, w), false, 15, snap.dt);
        self.album.line(cv, fonts, &ui::album_text(snap), (0, 45, w), false, 15, snap.dt);
        fonts.draw(cv, 0, 55, &clock(snap.elapsed_s), Size::Small, 15);
        if source.live {
            draw_right(cv, fonts, 55, "LIVE", Size::Small, 15);
        } else if snap.total_s > 0 {
            draw_right(cv, fonts, 55, &clock(snap.total_s), Size::Small, 15);
        }
        if source.live || snap.total_s > 0 {
            self.hatch_phase += snap.dt;
            ui::progress_bar(cv, (0, 58, w, 6), 0, snap.elapsed_s, snap.total_s, self.hatch_phase);
        }
    }
}

impl Viz for TrackInfo {
    fn name(&self) -> &'static str {
        "Track Info"
    }
    fn render(&mut self, f: &mut Frame, snap: &FrameSnapshot) {
        f.left.clear();
        self.details(f.left, f.fonts, snap);

        f.right.clear();
        for (i, (l, r)) in snap.spectrum_large_l.iter().zip(&snap.spectrum_large_r).enumerate() {
            let x = i as i32 * 2;
            let (hl, hr) = (1 + l * 31 / 255, 1 + r * 31 / 255);
            f.right.rect(x, 32 - hl, 1, hl, true, 15);
            f.right.rect(x, 32, 1, hr, true, 15);
        }
    }
}
