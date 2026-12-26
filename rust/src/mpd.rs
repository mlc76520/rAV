//! Minimal MPD client (the protocol is line-based text).
//!
//! A background thread keeps a connection in `idle player` to publish the
//! now-playing state; every second it leaves idle (`noidle`) to refresh
//! bitrate/elapsed. Control commands use short-lived connections so they
//! never interfere with the idle one; those of the library browser report
//! whether they worked. The buttons and the knob queue theirs to a worker
//! thread, so the render loop never waits on MPD.

use crate::snapshot::{NowPlaying, Published};
use anyhow::{Result, anyhow, bail};
use std::io::{BufRead, BufReader, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::os::fd::AsRawFd;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

type Pairs = Vec<(String, String)>;

/// MPD tags are supposed to be UTF-8, but old files often carry Latin-1:
/// decode those byte-for-byte instead of losing the accented letters.
fn decode(bytes: &[u8]) -> String {
    match std::str::from_utf8(bytes) {
        Ok(s) => s.to_string(),
        Err(_) => bytes.iter().map(|&b| b as char).collect(),
    }
}

fn quote(s: &str) -> String {
    format!("\"{}\"", s.replace('\\', "\\\\").replace('"', "\\\""))
}

fn get<'a>(pairs: &'a Pairs, key: &str) -> Option<&'a str> {
    pairs.iter().find(|(k, _)| k.eq_ignore_ascii_case(key)).map(|(_, v)| v.as_str())
}

struct Conn {
    reader: BufReader<TcpStream>,
}

impl Conn {
    fn connect(host: &str, port: u16, timeout: Duration) -> Result<Self> {
        let addr = (host, port).to_socket_addrs()?.next().ok_or_else(|| anyhow!("bad MPD address"))?;
        let stream = TcpStream::connect_timeout(&addr, timeout)?;
        stream.set_read_timeout(Some(timeout.max(Duration::from_secs(2))))?;
        let mut c = Self { reader: BufReader::new(stream) };
        let greeting = c.read_line()?;
        if !greeting.starts_with("OK MPD") {
            bail!("unexpected MPD greeting: {greeting}");
        }
        Ok(c)
    }

    fn read_line(&mut self) -> Result<String> {
        let mut buf = Vec::new();
        if self.reader.read_until(b'\n', &mut buf)? == 0 {
            bail!("MPD closed the connection");
        }
        while buf.last().is_some_and(|&b| b == b'\n' || b == b'\r') {
            buf.pop();
        }
        Ok(decode(&buf))
    }

    fn send(&mut self, cmd: &str) -> Result<()> {
        let s = self.reader.get_mut();
        s.write_all(cmd.as_bytes())?;
        s.write_all(b"\n")?;
        Ok(())
    }

    fn read_response(&mut self) -> Result<Pairs> {
        let mut pairs = Vec::new();
        loop {
            let line = self.read_line()?;
            if line == "OK" {
                return Ok(pairs);
            }
            if line.starts_with("ACK") {
                bail!("MPD error: {line}");
            }
            if let Some((k, v)) = line.split_once(": ") {
                pairs.push((k.to_string(), v.to_string()));
            }
        }
    }

    fn run(&mut self, cmd: &str) -> Result<Pairs> {
        self.send(cmd)?;
        self.read_response()
    }

    /// Waits up to `timeout` for the server to send something.
    fn readable(&self, timeout: Duration) -> bool {
        if !self.reader.buffer().is_empty() {
            return true;
        }
        let mut pfd = libc::pollfd { fd: self.reader.get_ref().as_raw_fd(), events: libc::POLLIN, revents: 0 };
        unsafe { libc::poll(&mut pfd, 1, timeout.as_millis() as i32) > 0 }
    }
}

#[derive(Clone)]
pub struct TrackInfo {
    pub title: String,
    pub file: String,
    pub track_num: String,
}

/// One line of a folder listing (or of an album/playlist, songs only).
pub enum Entry {
    Dir(String),
    Song(TrackInfo),
    /// A playlist file in the library (path with its extension).
    Playlist(String),
}

/// Library folder of playlists shared by the boxes (web radios...); they
/// are listed with the stored ones.
const LIBRARY_PLAYLISTS: &str = "playlists";

/// Library queries and queue changes run on the editor's worker thread, so
/// they may wait for a large listing or a long playlist.
const LIBRARY_TIMEOUT: Duration = Duration::from_secs(10);

/// A group of songs the editor can open, play or queue as a whole.
#[derive(Clone)]
pub enum Collection {
    /// Album name, and the artist when opened from one (only their songs).
    Album(String, Option<String>),
    Artist(String),
    /// Path relative to music_directory; "" is the root.
    Folder(String),
    Playlist(String),
}

impl Collection {
    /// Command that appends the whole collection to the queue.
    fn add_cmd(&self) -> String {
        match self {
            Collection::Album(..) | Collection::Artist(_) => format!("findadd {}", self.filter()),
            Collection::Folder(p) => format!("add {}", quote(p)),
            Collection::Playlist(n) => format!("load {}", quote(n)),
        }
    }

    /// Tag filter of an album or an artist.
    fn filter(&self) -> String {
        match self {
            Collection::Album(a, None) => format!("album {}", quote(a)),
            Collection::Album(a, Some(artist)) => format!("album {} artist {}", quote(a), quote(artist)),
            Collection::Artist(a) => format!("artist {}", quote(a)),
            _ => String::new(),
        }
    }

    fn list_cmd(&self) -> String {
        match self {
            Collection::Album(..) | Collection::Artist(_) => format!("find {}", self.filter()),
            Collection::Folder(p) if p.is_empty() => "lsinfo".into(),
            Collection::Folder(p) => format!("lsinfo {}", quote(p)),
            Collection::Playlist(n) => format!("listplaylistinfo {}", quote(n)),
        }
    }
}

/// Last component of an MPD path.
pub fn basename(path: &str) -> &str {
    path.rsplit('/').next().unwrap_or(path)
}

/// How a playlist reads in a list: a library file without its folder and
/// extension, a stored playlist as is.
pub fn playlist_name(name: &str) -> &str {
    let base = basename(name);
    match base.rsplit_once('.') {
        Some((stem, ext)) if ["m3u", "m3u8", "pls", "xspf", "asx"].contains(&ext.to_ascii_lowercase().as_str()) => stem,
        _ => base,
    }
}

fn is_stream(file: &str) -> bool {
    file.starts_with("http://") || file.starts_with("https://")
}

/// What to call the web radio `song`: the name it announces, unless that is
/// only its file name; else the playlist it was loaded from; else its server.
fn station_name(song: &Pairs, status: &Pairs) -> String {
    let url = get(song, "file").unwrap_or("");
    let name = get(song, "Name").unwrap_or("").trim();
    if !name.is_empty() && name != basename(url) {
        return name.to_string();
    }
    // With several songs queued, that playlist may not be this one's
    let playlist = get(status, "lastloadedplaylist").filter(|p| !p.is_empty());
    if let (Some(p), Some("1")) = (playlist, get(status, "playlistlength")) {
        return playlist_name(p).to_string();
    }
    url.split('/').nth(2).unwrap_or(url).to_string()
}

/// Title and artist of a web radio. Stations send both in the title, as
/// "Artist - Title"; one that sends none is shown by its name.
fn stream_title(song: &Pairs, station: &str) -> (String, String) {
    let title = get(song, "Title").unwrap_or("").trim();
    if title.is_empty() || title == station {
        return (station.to_string(), String::new());
    }
    if let Some(artist) = get(song, "Artist").filter(|a| !a.is_empty()) {
        return (title.to_string(), artist.to_string());
    }
    match title.split_once(" - ").map(|(a, t)| (a.trim(), t.trim())) {
        Some((artist, t)) if !artist.is_empty() && !t.is_empty() => (t.to_string(), artist.to_string()),
        _ => (title.to_string(), String::new()),
    }
}

/// Songs (file, then their tags), directories and playlist files from a
/// listing.
fn parse_entries(pairs: Pairs) -> Vec<Entry> {
    let mut entries = Vec::new();
    let mut in_song = false; // tags that follow belong to the last song
    for (k, v) in pairs {
        match k.as_str() {
            "directory" => {
                entries.push(Entry::Dir(v));
                in_song = false;
            }
            "playlist" => {
                entries.push(Entry::Playlist(v));
                in_song = false;
            }
            "file" => {
                let title = basename(&v).to_string();
                entries.push(Entry::Song(TrackInfo { title, file: v, track_num: String::new() }));
                in_song = true;
            }
            "Title" | "Track" if in_song => {
                let Some(Entry::Song(t)) = entries.last_mut() else { continue };
                if k == "Title" {
                    t.title = v;
                } else {
                    t.track_num = v.split('/').next().unwrap_or("").to_string();
                }
            }
            _ => {}
        }
    }
    entries
}

/// A front-panel command for the worker thread.
enum Job {
    Run(&'static str),
    /// Relative volume change, in %.
    Volume(i32),
}

/// A press that waited longer than this behind a stalled MPD is dropped
/// rather than replayed late.
const JOB_MAX_AGE: Duration = Duration::from_secs(1);

pub struct MpdClient {
    host: String,
    port: u16,
    now_playing: Published,
    running: AtomicBool,
    thread: Mutex<Option<JoinHandle<()>>>,
    jobs: Mutex<Option<Sender<(Job, Instant)>>>,
    new_volume: Mutex<Option<i32>>, // set by the last volume job
}

impl MpdClient {
    pub fn new(host: &str, port: u16) -> Arc<Self> {
        Arc::new(Self {
            host: host.into(),
            port,
            now_playing: Published::default(),
            running: AtomicBool::new(false),
            thread: Mutex::new(None),
            jobs: Mutex::new(None),
            new_volume: Mutex::new(None),
        })
    }

    pub fn start(self: &Arc<Self>) {
        if self.running.swap(true, Ordering::SeqCst) {
            return;
        }
        let me = Arc::clone(self);
        *self.thread.lock().unwrap() = Some(thread::Builder::new().name("mpd".into())
            .spawn(move || me.thread_loop()).expect("spawn mpd thread"));
        let (tx, rx) = mpsc::channel();
        *self.jobs.lock().unwrap() = Some(tx);
        let me = Arc::clone(self);
        thread::Builder::new().name("mpd-commands".into())
            .spawn(move || me.run_jobs(rx)).expect("spawn mpd command thread");
    }

    pub fn stop(&self) {
        self.running.store(false, Ordering::SeqCst);
        // The worker ends by itself: not joined, MPD may be keeping it waiting
        *self.jobs.lock().unwrap() = None;
        if let Some(t) = self.thread.lock().unwrap().take() {
            let _ = t.join();
        }
    }

    pub fn current(&self) -> Arc<NowPlaying> {
        self.now_playing.get()
    }

    // ---- background thread ----

    fn sleep_while_running(&self, d: Duration) {
        let end = Instant::now() + d;
        while self.running.load(Ordering::Relaxed) && Instant::now() < end {
            thread::sleep(Duration::from_millis(100));
        }
    }

    fn thread_loop(&self) {
        println!("MPD thread started");
        while self.running.load(Ordering::Relaxed) {
            let mut conn = match Conn::connect(&self.host, self.port, Duration::from_secs(5)) {
                Ok(c) => c,
                Err(_) => {
                    self.now_playing.set(NowPlaying::default());   // "Waiting for MPD..."
                    self.sleep_while_running(Duration::from_secs(5));
                    continue;
                }
            };
            println!("Connected to MPD at {}:{}", self.host, self.port);
            if let Err(e) = self.session(&mut conn) {
                println!("MPD connection lost ({e}), reconnecting...");
            }
        }
        println!("MPD thread stopped");
    }

    fn session(&self, conn: &mut Conn) -> Result<()> {
        self.full_update(conn)?;
        let mut last_refresh = Instant::now();
        while self.running.load(Ordering::Relaxed) {
            conn.send("idle player")?;
            loop {
                if !self.running.load(Ordering::Relaxed) {
                    return Ok(());
                }
                if conn.readable(Duration::from_millis(100)) {
                    let changed = conn.read_response()?;
                    if changed.iter().any(|(k, v)| k == "changed" && v == "player") {
                        self.full_update(conn)?;
                    }
                    break;
                }
                if last_refresh.elapsed() >= Duration::from_secs(1) {
                    last_refresh = Instant::now();
                    // noidle returns any event that raced in: a song change
                    // here must not be dropped.
                    let raced = conn.run("noidle")?;
                    if raced.iter().any(|(k, v)| k == "changed" && v == "player") {
                        self.full_update(conn)?;
                    } else {
                        self.refresh_status(conn)?;
                    }
                    break;
                }
            }
        }
        Ok(())
    }

    fn apply_status(np: &mut NowPlaying, st: &Pairs) {
        np.elapsed_ms = get(st, "elapsed").and_then(|v| v.parse::<f64>().ok())
            .map(|s| (s * 1000.0) as u32).unwrap_or(0);
        np.is_playing = get(st, "state") == Some("play");
        np.status_ts = Instant::now();
        np.bitrate = match get(st, "bitrate").and_then(|v| v.parse::<u32>().ok()) {
            Some(k) if k > 0 => format!("{k} kbps"),
            _ => "N/A".into(),
        };
    }

    fn full_update(&self, conn: &mut Conn) -> Result<()> {
        let song = conn.run("currentsong")?;
        let Some(file) = get(&song, "file") else {
            self.now_playing.set(NowPlaying { formatted_text: "No song playing".into(), ..Default::default() });
            return Ok(());
        };
        let st = conn.run("status")?;
        let mut title = get(&song, "Title").unwrap_or("Unknown Title").to_string();
        let mut artist = get(&song, "Artist").unwrap_or("").to_string();
        let mut album = get(&song, "Album").unwrap_or("").to_string();
        let date = get(&song, "Date").filter(|d| d.len() >= 4).map(|d| d[..4].to_string()).unwrap_or_default();
        let track = get(&song, "Pos").and_then(|p| p.parse::<u32>().ok()).unwrap_or(0) + 1;

        let mut text = format!("{track:02}. ");
        let mut track_number = track.to_string();
        if is_stream(file) {
            // A radio: no track number, and its station as the album
            let station = station_name(&song, &st);
            (title, artist) = stream_title(&song, &station);
            album = if title == station { String::new() } else { station };
            text.clear();
            track_number.clear();
        }
        text += &title;
        if !artist.is_empty() {
            text += &format!(" - {artist}");
        }
        if !date.is_empty() {
            text += &format!(" ({date})");
        }

        let mut np = NowPlaying {
            formatted_text: text,
            track_number,
            title,
            artist,
            album,
            date,
            format: "N/A".into(),
            ..Default::default()
        };
        Self::apply_status(&mut np, &st);
        np.total_s = get(&st, "duration").and_then(|v| v.parse::<f64>().ok()).map(|d| d as u32)
            .or_else(|| get(&st, "time").and_then(|t| t.split_once(':')).and_then(|(_, d)| d.parse().ok()))
            .unwrap_or(0);
        if let Some((rate, rest)) = get(&st, "audio").and_then(|a| a.split_once(':')) {
            if let (Ok(rate), Some((bits, ch))) = (rate.parse::<u32>(), rest.split_once(':')) {
                np.format = format!("{}kHz/{bits}bit/{ch}ch", rate / 1000);
            }
        }
        self.now_playing.set(np);
        Ok(())
    }

    fn refresh_status(&self, conn: &mut Conn) -> Result<()> {
        let st = conn.run("status")?;
        let mut np = (*self.current()).clone();   // copy-on-write
        Self::apply_status(&mut np, &st);
        self.now_playing.set(np);
        Ok(())
    }

    // ---- control (short-lived connections) ----

    fn with_conn<T>(&self, timeout: Duration, f: impl FnOnce(&mut Conn) -> Result<T>) -> Result<T> {
        f(&mut Conn::connect(&self.host, self.port, timeout)?)
    }

    /// For callers that only need to know whether it worked: the reason goes
    /// to the journal.
    fn logged<T>(result: Result<T>) -> Option<T> {
        result.map_err(|e| println!("MPD request failed: {e:#}")).ok()
    }

    /// Runs `cmds` in order, stopping at the first that fails (false then).
    fn run_all(&self, timeout: Duration, cmds: &[String]) -> bool {
        Self::logged(self.with_conn(timeout, |c| {
            for cmd in cmds {
                c.run(cmd)?;
            }
            Ok(())
        }))
        .is_some()
    }

    /// Transport commands: short timeout.
    fn quick(&self, cmd: &str) -> bool {
        self.run_all(Duration::from_secs(1), &[cmd.into()])
    }

    /// Worker thread: the front panel's commands, in order.
    fn run_jobs(&self, rx: Receiver<(Job, Instant)>) {
        for (job, asked) in rx {
            if asked.elapsed() > JOB_MAX_AGE {
                continue;
            }
            match job {
                Job::Run(cmd) => {
                    self.quick(cmd);
                }
                Job::Volume(delta) => {
                    if let Some(v) = self.change_volume(delta) {
                        *self.new_volume.lock().unwrap() = Some(v);
                    }
                }
            }
        }
    }

    fn queue_job(&self, job: Job) {
        if let Some(tx) = self.jobs.lock().unwrap().as_ref() {
            let _ = tx.send((job, Instant::now()));
        }
    }

    pub fn play_pause(&self) {
        self.queue_job(Job::Run(if self.current().is_playing { "pause" } else { "play" }));
    }

    pub fn next_track(&self) {
        self.queue_job(Job::Run("next"));
    }

    pub fn prev_track(&self) {
        self.queue_job(Job::Run("previous"));
    }

    /// The resulting volume comes back through take_new_volume().
    pub fn adjust_volume(&self, delta: i32) {
        self.queue_job(Job::Volume(delta));
    }

    /// Volume reached by the last adjust_volume(), reported once.
    pub fn take_new_volume(&self) -> Option<i32> {
        self.new_volume.lock().unwrap().take()
    }

    /// Idempotent: never starts playback (unlike play_pause's toggle).
    /// Waits for MPD: called from the Bluetooth thread.
    pub fn pause(&self) {
        self.quick("pause 1");
    }

    /// status + setvol on one connection; returns the new volume.
    fn change_volume(&self, delta: i32) -> Option<i32> {
        self.with_conn(Duration::from_secs(1), |c| {
            let st = c.run("status")?;
            let vol = get(&st, "volume").and_then(|v| v.parse::<i32>().ok()).ok_or_else(|| anyhow!("no volume"))?;
            let new = (vol + delta).clamp(0, 100);
            c.run(&format!("setvol {new}"))?;
            Ok(new)
        })
        .ok()
    }

    // ---- library (called from the editor's worker thread; None or false
    // when MPD could not be reached or refused) ----

    /// Sorted non-empty values of `key` in the response to `cmd`.
    fn names(&self, cmd: &str, key: &str) -> Result<Vec<String>> {
        let mut names: Vec<String> = self
            .with_conn(LIBRARY_TIMEOUT, |c| c.run(cmd))?
            .into_iter()
            .filter(|(k, v)| k == key && !v.is_empty())
            .map(|(_, v)| v)
            .collect();
        names.sort();
        Ok(names)
    }

    pub fn albums(&self) -> Option<Vec<String>> {
        Self::logged(self.names("list album", "Album"))
    }

    pub fn artists(&self) -> Option<Vec<String>> {
        Self::logged(self.names("list artist", "Artist"))
    }

    pub fn artist_albums(&self, artist: &str) -> Option<Vec<String>> {
        Self::logged(self.names(&format!("list album artist {}", quote(artist)), "Album"))
    }

    /// Stored playlists, then those of the library's playlists folder (by
    /// path, which load and listplaylistinfo accept too). That folder is
    /// optional: MPD refuses to list a missing one.
    pub fn playlists(&self) -> Option<Vec<String>> {
        let mut names = Self::logged(self.names("listplaylists", "playlist"))?;
        names.extend(self.names(&format!("lsinfo {}", quote(LIBRARY_PLAYLISTS)), "playlist").unwrap_or_default());
        Some(names)
    }

    /// Rescans music_directory in the background.
    pub fn update_database(&self) -> bool {
        self.run_all(LIBRARY_TIMEOUT, &["update".into()])
    }

    /// What `c` contains: songs, plus sub-directories for a folder.
    pub fn contents(&self, c: &Collection) -> Option<Vec<Entry>> {
        Self::logged(self.with_conn(LIBRARY_TIMEOUT, |conn| conn.run(&c.list_cmd()))).map(parse_entries)
    }

    /// The queue, and the position of the current song.
    pub fn queue(&self) -> Option<(Vec<TrackInfo>, Option<usize>)> {
        Self::logged(self.with_conn(LIBRARY_TIMEOUT, |c| {
            let songs = parse_entries(c.run("playlistinfo")?)
                .into_iter()
                .filter_map(|e| if let Entry::Song(t) = e { Some(t) } else { None })
                .collect();
            let st = c.run("status")?;
            Ok((songs, get(&st, "song").and_then(|v| v.parse().ok())))
        }))
    }

    pub fn add(&self, c: &Collection) -> bool {
        self.run_all(LIBRARY_TIMEOUT, &[c.add_cmd()])
    }

    /// Replaces the queue with `c` and plays it. `c` is appended first and
    /// the old songs are removed only once it is there, so a collection that
    /// cannot be added leaves the queue as it was.
    pub fn clear_and_play(&self, c: &Collection) -> bool {
        Self::logged(self.with_conn(LIBRARY_TIMEOUT, |conn| {
            let length = |conn: &mut Conn| -> Result<usize> {
                let st = conn.run("status")?;
                get(&st, "playlistlength").and_then(|v| v.parse().ok()).ok_or_else(|| anyhow!("no queue length"))
            };
            let old = length(conn)?;
            conn.run(&c.add_cmd())?;
            if length(conn)? <= old {
                bail!("nothing to play in the collection");
            }
            // One command list: no other client sees the queue in between
            let mut cmds = vec!["command_list_begin".to_string()];
            if old > 0 {
                cmds.push(format!("delete 0:{old}"));
            }
            cmds.extend(["play 0".to_string(), "command_list_end".to_string()]);
            conn.run(&cmds.join("\n"))?;
            Ok(())
        }))
        .is_some()
    }

    /// Plays the queue from position `pos`.
    pub fn play_pos(&self, pos: usize) -> bool {
        self.run_all(LIBRARY_TIMEOUT, &[format!("play {pos}")])
    }

    pub fn add_track(&self, file: &str) -> bool {
        self.run_all(LIBRARY_TIMEOUT, &[format!("add {}", quote(file))])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pairs(list: &[(&str, &str)]) -> Pairs {
        list.iter().map(|(k, v)| (k.to_string(), v.to_string())).collect()
    }

    #[test]
    fn quote_escapes_quotes_and_backslashes() {
        assert_eq!(quote("AC/DC"), "\"AC/DC\"");
        assert_eq!(quote(r#"12" mix \ dub"#), r#""12\" mix \\ dub""#);
    }

    #[test]
    fn decode_keeps_latin1_accents() {
        assert_eq!(decode("Été".as_bytes()), "Été");
        assert_eq!(decode(&[0xC9, b't', 0xE9]), "Été");
    }

    #[test]
    fn playlist_name_drops_folder_and_known_extensions() {
        assert_eq!(playlist_name("playlists/FIP Jazz.m3u"), "FIP Jazz");
        assert_eq!(playlist_name("Radio.PLS"), "Radio");
        assert_eq!(playlist_name("Best of vol. 2"), "Best of vol. 2");
        assert_eq!(basename("a/b/c.flac"), "c.flac");
    }

    #[test]
    fn parse_entries_attaches_tags_to_their_song() {
        let entries = parse_entries(pairs(&[
            ("directory", "Rock/Album"),
            ("Title", "not a song tag"),
            ("file", "Rock/01 intro.flac"),
            ("Title", "Intro"),
            ("Track", "1/12"),
            ("file", "Rock/untagged.mp3"),
            ("playlist", "playlists/radio.m3u"),
        ]));
        assert_eq!(entries.len(), 4);
        assert!(matches!(&entries[0], Entry::Dir(d) if d == "Rock/Album"));
        assert!(matches!(&entries[1], Entry::Song(t) if t.title == "Intro" && t.track_num == "1"));
        assert!(matches!(&entries[2], Entry::Song(t) if t.title == "untagged.mp3" && t.track_num.is_empty()));
        assert!(matches!(&entries[3], Entry::Playlist(p) if p == "playlists/radio.m3u"));
    }

    /// Buttons and knob against an MPD that is slow to answer.
    #[test]
    fn front_panel_commands_do_not_wait_for_mpd() {
        const STALL: Duration = Duration::from_millis(300);
        let server = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let mpd = MpdClient::new("127.0.0.1", server.local_addr().unwrap().port());
        let (tx, rx) = mpsc::channel();
        *mpd.jobs.lock().unwrap() = Some(tx);
        let me = Arc::clone(&mpd);
        let worker = thread::spawn(move || me.run_jobs(rx));

        let asked = Instant::now();
        mpd.next_track();
        mpd.adjust_volume(4);
        mpd.queue_job(Job::Run("previous"));
        // A press from too long ago is dropped
        let old = Instant::now() - 2 * JOB_MAX_AGE;
        mpd.jobs.lock().unwrap().as_ref().unwrap().send((Job::Run("play"), old)).unwrap();
        assert!(asked.elapsed() < STALL / 2, "the caller waited");
        assert_eq!(mpd.take_new_volume(), None);
        *mpd.jobs.lock().unwrap() = None; // the worker ends once it is done

        let mut seen = Vec::new();
        for _ in 0..3 {
            let (mut s, _) = server.accept().unwrap();
            if seen.is_empty() {
                thread::sleep(STALL);
            }
            s.write_all(b"OK MPD 0.24.0\n").unwrap();
            for line in BufReader::new(s.try_clone().unwrap()).lines() {
                let line = line.unwrap();
                s.write_all(if line == "status" { b"volume: 50\nOK\n" } else { b"OK\n" }).unwrap();
                seen.push(line);
            }
        }
        worker.join().unwrap();
        assert_eq!(seen, ["next", "status", "setvol 54", "previous"]);
        assert_eq!((mpd.take_new_volume(), mpd.take_new_volume()), (Some(54), None));
    }

    #[test]
    fn stream_title_splits_artist_and_falls_back_to_the_station() {
        let title = |t: &str| stream_title(&pairs(&[("Title", t)]), "My FM");
        let both = |t: &str, a: &str| (t.to_string(), a.to_string());
        assert_eq!(title("Nick Drake - Pink Moon"), both("Pink Moon", "Nick Drake"));
        assert_eq!(title("Nick Drake - Pink Moon - Live"), both("Pink Moon - Live", "Nick Drake"));
        assert_eq!(title("La Ritournelle"), both("La Ritournelle", ""));
        assert_eq!(title(" - Jingle"), both("- Jingle", ""));
        assert_eq!(title(" "), both("My FM", ""));
        assert_eq!(stream_title(&pairs(&[]), "My FM"), both("My FM", ""));
        let tagged = pairs(&[("Title", "One - Two"), ("Artist", "Three")]);
        assert_eq!(stream_title(&tagged, "My FM"), both("One - Two", "Three"));
    }

    #[test]
    fn station_name_prefers_a_real_name() {
        let radio = |name: &str| pairs(&[("file", "http://radio.example/live/fip-midfi.mp3"), ("Name", name)]);
        let status = |len: &str| pairs(&[("lastloadedplaylist", "playlists/FIP.m3u"), ("playlistlength", len)]);
        assert_eq!(station_name(&radio("Radio FIP"), &status("1")), "Radio FIP");
        assert_eq!(station_name(&radio("fip-midfi.mp3"), &status("1")), "FIP");
        assert_eq!(station_name(&radio(""), &status("3")), "radio.example");
        assert_eq!(station_name(&radio(""), &pairs(&[("lastloadedplaylist", ""), ("playlistlength", "1")])), "radio.example");
        assert!(is_stream("https://a/b") && !is_stream("Rock/01 http.flac"));
    }

    #[test]
    fn collection_commands() {
        let album = Collection::Album("Blue".into(), Some("Joni".into()));
        assert_eq!(album.add_cmd(), r#"findadd album "Blue" artist "Joni""#);
        assert_eq!(Collection::Folder(String::new()).list_cmd(), "lsinfo");
        assert_eq!(Collection::Playlist("a.m3u".into()).add_cmd(), r#"load "a.m3u""#);
    }
}
