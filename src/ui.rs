//! Terminal interface. A worker thread owns the instrument so drawing never waits on it.

use crate::device::{Device, Frame, Settings, TIMEBASES, TRIGGER_POS, VDIVS};
use crate::dsp::{self, Measure};
use crate::gfx::{self, Raster, Rgb};
use crate::protocol::{sample_rate, Source, DEPTH};
use crate::tuner::{self, Tuner};
use crate::Graphics;
use anyhow::Result;
use ratatui::crossterm::event::{self, Event, KeyCode, KeyEventKind, KeyModifiers};
use ratatui::layout::{Constraint, Layout, Rect};
use ratatui::style::{Color, Style, Stylize};
use ratatui::symbols::Marker;
use ratatui::text::{Line, Span};
use ratatui::widgets::canvas::{Canvas, Context, Line as Stroke, Points};
use ratatui::widgets::{Block, Paragraph, Wrap};
use std::collections::VecDeque;
use std::io::Write;
use std::sync::mpsc::{channel, Receiver, Sender, TryRecvError};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

const COLORS: [Rgb; 2] = [(255, 200, 60), (80, 200, 255)];
const XY_COLOR: Rgb = (90, 255, 140);
const GRID_COLOR: Rgb = (52, 60, 72);
const AXIS_COLOR: Rgb = (96, 108, 126);
const PERSIST: [usize; 5] = [1, 3, 8, 20, 60];
/// Full-scale choices for the X-Y view, in volts from the centre.
const XY_FULL: [f64; 12] = [0.1, 0.25, 0.5, 1.0, 2.0, 3.0, 4.0, 6.0, 8.0, 10.0, 15.0, 25.0];
/// Level meters run from minus this to plus this.
const METER_VOLTS: f64 = 10.0;
/// Where the search for a pitch starts and gives up, as timebase indexes.
const SEARCH: [usize; 2] = [13, 17];

enum Control {
    Set(Settings),
    Run(bool),
    Quit,
}

enum Update {
    Frame(Frame),
    Error(String),
    Lost(String),
}

fn worker(mut dev: Device, rx: Receiver<Control>, tx: Sender<Update>) {
    let mut settings = Settings::default();
    let mut running = true;
    let mut failures = 0;
    loop {
        // Returns true when something changed, or the interface has gone away.
        let mut quit = false;
        let mut poll = |settings: &mut Settings, running: &mut bool| {
            let mut changed = false;
            loop {
                match rx.try_recv() {
                    Ok(Control::Set(s)) => {
                        changed |= *settings != s;
                        *settings = s;
                    }
                    Ok(Control::Run(r)) => {
                        changed |= *running != r;
                        *running = r;
                    }
                    Ok(Control::Quit) | Err(TryRecvError::Disconnected) => {
                        quit = true;
                        return true;
                    }
                    Err(TryRecvError::Empty) => return changed,
                }
            }
        };
        poll(&mut settings, &mut running);
        let current = settings.clone();
        let result = if running {
            dev.capture(&current, &mut || poll(&mut settings, &mut running))
        } else {
            std::thread::sleep(Duration::from_millis(20));
            Ok(None)
        };
        if quit {
            return;
        }
        match result {
            Ok(Some(f)) => {
                failures = 0;
                if tx.send(Update::Frame(f)).is_err() {
                    return;
                }
            }
            Ok(None) => {}
            Err(e) => {
                failures += 1;
                if failures >= 5 || dev.resync().is_err() {
                    let _ = tx.send(Update::Lost(format!("{e:#}")));
                    return;
                }
                let _ = tx.send(Update::Error(format!("{e:#}, retrying")));
            }
        }
    }
}

#[derive(Clone, Copy, PartialEq)]
pub enum View {
    Time,
    Xy,
    Spectrum,
    Tuner,
}

struct App {
    name: String,
    settings: Settings,
    /// Settings to put back when leaving the tuner or X-Y view, which drive some of them.
    before: Option<(View, Settings)>,
    /// X-Y picks its own timebase until one is chosen by hand.
    xy_auto: bool,
    /// Set when the X-Y search ended with an input that has no pitch.
    xy_gave_up: bool,
    /// Index into `XY_FULL`, and whether it was chosen by hand.
    xy_full: (usize, bool),
    /// When the X-Y signal started fitting a smaller scale.
    xy_small_since: Option<Instant>,
    /// Fit the first capture automatically.
    fit_next: bool,
    help: bool,
    /// Pixel output, when the terminal supports it.
    screen: Option<gfx::Screen>,
    tuner: Tuner,
    view: View,
    channel: usize,
    /// Vertical trace positions, in divisions.
    position: [f64; 2],
    /// Index into `PERSIST` for the X-Y view, and for the others.
    persist: [usize; 2],
    hidden: [bool; 2],
    running: bool,
    /// Set while a single shot is armed. Holds the auto setting to put back afterwards.
    single: Option<bool>,
    frames: VecDeque<Frame>,
    measures: [Measure; 2],
    status: Option<(String, Instant)>,
    lost: Option<String>,
    fps: f64,
    last_frame: Option<Instant>,
}

pub fn run(name: String, dev: Device, view: View, graphics: Graphics) -> Result<()> {
    let (ctl, ctl_rx) = channel();
    let (tx, rx) = channel();
    let handle = std::thread::spawn(move || worker(dev, ctl_rx, tx));
    let mut app = App {
        name,
        settings: Settings::default(),
        before: None,
        xy_auto: true,
        xy_gave_up: false,
        xy_full: (7, false),
        xy_small_since: None,
        fit_next: true,
        help: false,
        screen: None,
        tuner: Tuner::default(),
        view: View::Time,
        channel: 0,
        position: [0.0; 2],
        persist: [1, 0],
        hidden: [false; 2],
        running: true,
        single: None,
        frames: VecDeque::new(),
        measures: Default::default(),
        status: None,
        lost: None,
        fps: 0.0,
        last_frame: None,
    };
    app.show(view);
    let _ = ctl.send(Control::Set(app.settings.clone()));
    let mut terminal = ratatui::init();
    if graphics == Graphics::Kitty || (graphics == Graphics::Auto && gfx::supported()) {
        app.screen = Some(gfx::Screen::default());
    }
    let result = app.event_loop(&mut terminal, &ctl, &rx);
    if let Some(mut s) = app.screen.take() {
        let _ = s.clear(&mut std::io::stdout());
    }
    ratatui::restore();
    let _ = ctl.send(Control::Quit);
    let _ = handle.join();
    result
}

impl App {
    fn event_loop(&mut self, term: &mut ratatui::DefaultTerminal, ctl: &Sender<Control>, rx: &Receiver<Update>) -> Result<()> {
        let mut dirty = true;
        loop {
            let (before, was_running) = (self.settings.clone(), self.running);
            while let Ok(u) = rx.try_recv() {
                dirty = true;
                match u {
                    Update::Frame(f) => self.push(f),
                    Update::Error(e) => self.say(e),
                    Update::Lost(e) => self.lost = Some(e),
                }
            }
            let mut area = Rect::default();
            term.draw(|f| area = self.draw(f))?;
            if dirty {
                self.paint(area)?;
                dirty = false;
            }
            if event::poll(Duration::from_millis(33))? {
                let event = event::read()?;
                // A key or a resize can both change the picture.
                dirty = true;
                if let Event::Key(key) = event {
                    let ctrl_c = key.code == KeyCode::Char('c') && key.modifiers.contains(KeyModifiers::CONTROL);
                    if key.code == KeyCode::Char('q') || ctrl_c {
                        return Ok(());
                    }
                    if key.kind != KeyEventKind::Release {
                        self.key(key.code);
                    }
                }
            }
            if self.settings != before {
                let _ = ctl.send(Control::Set(self.settings.clone()));
            }
            if self.running != was_running {
                let _ = ctl.send(Control::Run(self.running));
            }
        }
    }

    fn say(&mut self, text: impl Into<String>) {
        self.status = Some((text.into(), Instant::now()));
    }

    fn push(&mut self, f: Frame) {
        if !self.running || (self.single.is_some() && f.settings.shot != self.settings.shot) {
            return;
        }
        let rate = f.settings.rate();
        let s = &f.settings;
        self.measures = [0, 1].map(|c| dsp::measure(&f.volts[c], rate, s.range(c).step()));
        if self.view == View::Tuner && f.settings.timebase == self.settings.timebase && f.settings.source == self.settings.source {
            let m = self.measures[self.channel];
            self.settings.timebase = self.tuner.push(m.freq, f.settings.timebase);
            let mid = (m.max + m.min) / 2.0;
            if (self.settings.level - mid).abs() > m.vpp / 4.0 {
                self.settings.level = mid;
            }
        }
        if self.view == View::Xy {
            self.follow_xy(&f);
        }
        let now = Instant::now();
        if let Some(t) = self.last_frame.replace(now) {
            // Captures can queue up while the terminal starts, so ignore impossible rates.
            let inst = (1.0 / (now - t).as_secs_f64().max(1e-3)).min(6.0);
            self.fps = if self.fps == 0.0 { inst } else { self.fps * 0.8 + inst * 0.2 };
        }
        self.frames.push_back(f);
        while self.frames.len() > PERSIST[PERSIST.len() - 1] {
            self.frames.pop_front();
        }
        if self.single.is_some() {
            self.end_single();
            self.running = false;
        } else if self.view == View::Time && self.fit_next && self.measures.iter().any(|m| m.freq.is_some()) {
            self.fit();
        }
    }

    /// Picks the scale and timebase that show about one closed figure.
    fn follow_xy(&mut self, f: &Frame) {
        // A stray sample or two must not resize the figure.
        let peak = f.volts.iter().map(|v| dsp::robust_peak(v)).fold(0.0, f32::max) as f64;
        if !self.xy_full.1 {
            self.xy_full.0 = next_xy_scale(self.xy_full.0, peak, &mut self.xy_small_since, Instant::now());
        }
        if !self.xy_auto || f.settings.timebase != self.settings.timebase {
            return;
        }
        let tb = self.settings.timebase;
        let freqs: Vec<f64> = self.measures.iter().filter_map(|m| m.freq).collect();
        if freqs.len() == 2 {
            self.xy_gave_up = false;
        } else if !self.xy_gave_up {
            // Too fast a timebase hides a pitch, so step down until both show up.
            self.xy_gave_up = tb >= SEARCH[1];
            self.settings.timebase = if tb < SEARCH[0] { SEARCH[0] } else { (tb + 1).min(SEARCH[1]) };
            if !self.xy_gave_up {
                return;
            }
        }
        // Two cycles of the slower input must fit, or its pitch cannot be measured.
        let slowest = freqs.iter().copied().fold(f64::INFINITY, f64::min);
        let need = if slowest.is_finite() { figure_seconds(&self.measures).max(2.3 / slowest) * 1.1 } else { 0.025 };
        let long_enough = |t: usize| DEPTH as f64 / sample_rate(TIMEBASES[t].1) >= need;
        let best = (0..TIMEBASES.len()).find(|&t| long_enough(t)).unwrap_or(SEARCH[1]);
        // Move one step faster only with room to spare, which stops it from hunting.
        let spare = DEPTH as f64 / sample_rate(TIMEBASES[best].1) >= need * 1.15;
        if tb != best && (tb != best + 1 || spare) {
            self.settings.timebase = best;
        }
    }

    /// Waits for one trigger, then stops.
    fn arm_single(&mut self) {
        self.single.get_or_insert(self.settings.auto);
        self.settings.auto = false;
        self.settings.shot = self.settings.shot.wrapping_add(1);
        self.running = true;
        self.last_frame = None;
        self.frames.clear();
        self.measures = Default::default();
    }

    fn end_single(&mut self) {
        if let Some(auto) = self.single.take() {
            self.settings.auto = auto;
        }
    }

    fn show(&mut self, view: View) {
        match self.before.take() {
            // The tuner changes the trigger as well as the timebase.
            Some((View::Tuner, old)) => self.settings = Settings { vdiv: self.settings.vdiv, ..old },
            Some((_, old)) => self.settings.timebase = old.timebase,
            None => {}
        }
        self.view = view;
        match view {
            View::Tuner => {
                self.end_single();
                self.running = true;
                self.before = Some((view, self.settings.clone()));
                self.tuner.reset();
                self.settings.source = if self.channel == 0 { Source::A } else { Source::B };
                self.settings.falling = false;
                self.settings.auto = true;
            }
            View::Xy => {
                self.before = Some((view, self.settings.clone()));
                self.xy_gave_up = false;
            }
            _ => {}
        }
    }

    /// Handles keys that mean something else in the tuner. Returns false to fall through.
    fn tuner_key(&mut self, code: KeyCode) -> bool {
        match code {
            KeyCode::Enter => match self.tuner.record() {
                Ok(n) => self.say(format!("recorded octave {n:+}")),
                Err(e) => self.say(e),
            },
            KeyCode::Char('x') => self.tuner.clear_rows(),
            KeyCode::Char('a') | KeyCode::Char('b') => {
                self.channel = (code == KeyCode::Char('b')) as usize;
                self.show(View::Tuner);
            }
            KeyCode::Char('w') => match self.save_tracking() {
                Ok(name) => self.say(format!("saved {name}")),
                Err(e) => self.say(format!("save failed: {e}")),
            },
            // The tuner picks its own timebase and trigger.
            KeyCode::Left | KeyCode::Right | KeyCode::Char('s' | 'h' | 't' | 'e' | 'm' | 'f' | '[' | ']' | '0' | 'j' | 'k' | 'p') => {}
            _ => return false,
        }
        true
    }

    /// Handles keys that mean something else in the X-Y view. Returns false to fall through.
    fn xy_key(&mut self, code: KeyCode) -> bool {
        match code {
            KeyCode::Up => self.xy_full = (self.xy_full.0.saturating_sub(1), true),
            KeyCode::Down => self.xy_full = ((self.xy_full.0 + 1).min(XY_FULL.len() - 1), true),
            KeyCode::Char('f') => {
                self.xy_full.1 = false;
                self.xy_auto = true;
                self.xy_gave_up = false;
            }
            KeyCode::Char('h' | 'j' | 'k') => {}
            KeyCode::Left | KeyCode::Right => {
                self.xy_auto = false;
                return false;
            }
            _ => return false,
        }
        true
    }

    fn key(&mut self, code: KeyCode) {
        if code == KeyCode::Char('?') {
            self.help = !self.help;
            return;
        }
        if self.view == View::Xy && self.xy_key(code) {
            return;
        }
        if self.view == View::Tuner && self.tuner_key(code) {
            return;
        }
        // Someone setting up by hand does not want the first capture to undo it.
        if matches!(code, KeyCode::Left | KeyCode::Right | KeyCode::Up | KeyCode::Down | KeyCode::Char('[' | ']' | 's' | 'j' | 'k')) {
            self.fit_next = false;
        }
        match code {
            KeyCode::Char('1') => return self.show(View::Time),
            KeyCode::Char('2') => return self.show(View::Xy),
            KeyCode::Char('3') => return self.show(View::Spectrum),
            KeyCode::Char('4') => return self.show(View::Tuner),
            KeyCode::Tab => {
                return self.show(match self.view {
                    View::Time => View::Xy,
                    View::Xy => View::Spectrum,
                    View::Spectrum => View::Tuner,
                    View::Tuner => View::Time,
                })
            }
            KeyCode::Char('s') => return self.arm_single(),
            KeyCode::Char('m') if self.single.is_some() => return self.end_single(),
            KeyCode::Char('h') => {
                self.hidden[self.channel] ^= true;
                return;
            }
            _ => {}
        }
        let s = &mut self.settings;
        let c = self.channel;
        let up = |i: usize, len: usize| (i + 1).min(len - 1);
        match code {
            KeyCode::Char(' ') => {
                self.running = !self.running;
                self.last_frame = None;
                self.end_single();
            }
            KeyCode::Left => s.timebase = s.timebase.saturating_sub(1),
            KeyCode::Right => s.timebase = up(s.timebase, TIMEBASES.len()),
            KeyCode::Up => s.vdiv[c] = s.vdiv[c].saturating_sub(1),
            KeyCode::Down => s.vdiv[c] = up(s.vdiv[c], VDIVS.len()),
            KeyCode::Char('a') => self.channel = 0,
            KeyCode::Char('b') => self.channel = 1,
            KeyCode::Char('k') => self.position[c] = (self.position[c] + 0.5).min(5.0),
            KeyCode::Char('j') => self.position[c] = (self.position[c] - 0.5).max(-5.0),
            KeyCode::Char('[') | KeyCode::Char(']') => {
                let dir = if code == KeyCode::Char(']') { 1.0 } else { -1.0 };
                let step = VDIVS[s.vdiv[(s.source == Source::B) as usize]] / 5.0;
                // Snap to whole steps so repeated presses land back on zero.
                s.level = (((s.level / step).round() + dir) * step).clamp(-25.0, 25.0);
            }
            KeyCode::Char('0') => s.level = 0.0,
            KeyCode::Char('e') => s.falling = !s.falling,
            KeyCode::Char('m') => s.auto = !s.auto,
            KeyCode::Char('t') => {
                s.source = match s.source {
                    Source::A => Source::B,
                    Source::B => Source::External,
                    Source::External => Source::A,
                }
            }
            KeyCode::Char('p') => {
                let p = &mut self.persist[(self.view != View::Xy) as usize];
                *p = (*p + 1) % PERSIST.len();
            },
            KeyCode::Char('f') => self.fit(),
            KeyCode::Char('w') => match self.save() {
                Ok(name) => self.say(format!("saved {name}")),
                Err(e) => self.say(format!("save failed: {e}")),
            },
            _ => {}
        }
    }

    /// Scales both channels and the timebase to suit the last capture.
    fn fit(&mut self) {
        let Some(frame) = self.frames.back() else { return };
        self.fit_next = false;
        // With both inputs showing, each gets its own half of the screen.
        let both = !self.hidden[0] && !self.hidden[1];
        let room = if both { 2.3 } else { 4.5 };
        for c in (0..2).filter(|&c| !self.hidden[c]) {
            let m = self.measures[c];
            // A clipped trace hides its true size, so go to the wide range and let the next press refine it.
            self.settings.vdiv[c] = if frame.clipped[c] {
                5
            } else {
                let peak = m.max.abs().max(m.min.abs());
                VDIVS.iter().position(|v| v * room >= peak).unwrap_or(VDIVS.len() - 1)
            };
            self.position[c] = if both { [2.5, -2.5][c] } else { 0.0 };
        }
        let src = (self.settings.source == Source::B) as usize;
        if !frame.clipped[src] {
            self.settings.level = (self.measures[src].max + self.measures[src].min) / 2.0;
        }
        let slowest = (0..2).filter(|&c| !self.hidden[c]).filter_map(|c| self.measures[c].freq).fold(f64::INFINITY, f64::min);
        if slowest.is_finite() {
            self.settings.timebase = TIMEBASES
                .iter()
                .position(|(t, _)| t * 10.0 * slowest >= 3.0)
                .unwrap_or(TIMEBASES.len() - 1);
        }
    }

    fn save(&self) -> Result<String> {
        let f = self.frames.back().ok_or_else(|| anyhow::anyhow!("nothing captured yet"))?;
        let stamp = SystemTime::now().duration_since(UNIX_EPOCH)?.as_millis();
        let name = format!("cgrscope-{stamp}.csv");
        let mut out = std::io::BufWriter::new(std::fs::File::create(&name)?);
        writeln!(out, "seconds,a_volts,b_volts")?;
        for (i, (a, b)) in f.volts[0].iter().zip(&f.volts[1]).enumerate() {
            writeln!(out, "{:.9},{a:.4},{b:.4}", (i as f64 - f.trigger) / f.settings.rate())?;
        }
        out.flush()?;
        Ok(name)
    }

    fn save_tracking(&self) -> Result<String> {
        if self.tuner.rows.is_empty() {
            anyhow::bail!("no octaves recorded yet");
        }
        let stamp = SystemTime::now().duration_since(UNIX_EPOCH)?.as_millis();
        let name = format!("tracking-{stamp}.csv");
        let mut out = String::from("octave,hz,error_cents\n");
        for &(n, f) in &self.tuner.rows {
            let err = self.tuner.octave(f).map_or(0.0, |o| o.1);
            out += &format!("{n},{f:.3},{err:.2}\n");
        }
        std::fs::write(&name, out)?;
        Ok(name)
    }

    /// Draws the text. Returns the area left for the plot when pixels are available.
    fn draw(&self, f: &mut ratatui::Frame) -> Rect {
        let keys = match (self.help, self.view) {
            (false, View::Tuner) => "? keys  tab view  enter record  x clear  q quit",
            (false, _) => "? keys  tab view  f fit  s single  space stop  q quit",
            (_, View::Tuner) => "? hide keys  tab view  a/b channel  ↑↓ volts  enter record octave  x clear  space stop  w save table  q quit",
            (_, View::Xy) => "? hide keys  tab view  ←→ time  ↑↓ scale  a/b channel  [ ] level  t source  e edge  m mode  s single  f auto  p persist  space stop  w save  q quit",
            _ => "? hide keys  tab view  ←→ time  ↑↓ volts  a/b channel  h hide  j/k move  [ ] level  t source  e edge  m mode  s single  f fit  p persist  space stop  w save  q quit",
        };
        // Non-breaking spaces keep each key beside its label when the line wraps.
        let keys = keys.replace("  ", "\n").replace(' ', "\u{a0}").replace('\n', "  ");
        let help = Paragraph::new(keys.dark_gray()).wrap(Wrap { trim: true });
        let help_height = (help.line_count(f.area().width) as u16).clamp(1, 4);
        let meters = f.area().height >= 18;
        let info_height = if meters { 5 } else { 3 };
        let [top, plot, info, bottom] = Layout::vertical([
            Constraint::Length(1),
            Constraint::Min(4),
            Constraint::Length(info_height),
            Constraint::Length(help_height),
        ])
        .areas(f.area());
        f.render_widget(self.header(), top);
        let area = match self.view {
            View::Time => self.draw_time(f, plot),
            View::Xy => self.draw_xy(f, plot),
            View::Spectrum => self.draw_spectrum(f, plot),
            View::Tuner => {
                self.draw_tuner(f, plot);
                Rect::default()
            }
        };
        f.render_widget(Paragraph::new(self.readout(meters.then_some(info.width))), info);
        f.render_widget(help, bottom);
        area
    }

    /// Sends the plot to the terminal as pixels.
    fn paint(&mut self, area: Rect) -> Result<()> {
        let Some(mut screen) = self.screen.take() else { return Ok(()) };
        let out = &mut std::io::stdout().lock();
        if area.is_empty() {
            screen.clear(out)?;
        } else {
            let (cw, ch) = cell_pixels();
            let mut r = Raster::new(area.width as usize * cw, area.height as usize * ch);
            // Lines thicken with the font, so they look the same on a high density display.
            let pen = (ch as f32 / 22.0).max(0.7);
            match self.view {
                View::Time => self.paint_time(&mut r, pen),
                View::Xy => self.paint_xy(&mut r, pen),
                View::Spectrum => self.paint_spectrum(&mut r, pen),
                View::Tuner => {}
            }
            screen.show(out, &r, (area.x, area.y, area.width, area.height))?;
        }
        self.screen = Some(screen);
        Ok(())
    }

    fn paint_time(&self, r: &mut Raster, pen: f32) {
        let (w, h) = (r.width as f32 - 1.0, r.height as f32 - 1.0);
        let at = |(x, y): (f64, f64)| (x as f32 / 10.0 * w, (5.0 - y as f32) / 10.0 * h);
        for d in 0..=10 {
            r.rule(at((d as f64, -5.0)), at((d as f64, 5.0)), 1.0);
            r.rule(at((0.0, d as f64 - 5.0)), at((10.0, d as f64 - 5.0)), 1.0);
        }
        r.flush(GRID_COLOR);
        r.rule(at((TRIGGER_POS * 10.0, -5.0)), at((TRIGGER_POS * 10.0, 5.0)), 1.0);
        r.flush(AXIS_COLOR);
        for c in (0..2).filter(|&c| !self.hidden[c]) {
            // Zero volts, then the trace.
            r.rule(at((0.0, self.position[c])), at((10.0, self.position[c])), 0.5);
            r.flush(COLORS[c]);
            for (frame, level) in self.history() {
                let pts: Vec<_> = self.time_points(frame, c).map(at).collect();
                r.polyline(&pts, pen, level);
            }
            r.flush(COLORS[c]);
        }
    }

    fn paint_xy(&self, r: &mut Raster, pen: f32) {
        let (w, h) = (r.width as f32 - 1.0, r.height as f32 - 1.0);
        // Fit a true square into the area, whatever shape the cells are.
        let side = w.min(h);
        let at = |(x, y): (f64, f64)| (w / 2.0 + x as f32 * side / 2.0, h / 2.0 - y as f32 * side / 2.0);
        for d in -4..=4 {
            let d = d as f64 / 4.0;
            r.rule(at((d, -1.0)), at((d, 1.0)), 1.0);
            r.rule(at((-1.0, d)), at((1.0, d)), 1.0);
        }
        r.flush(GRID_COLOR);
        r.rule(at((0.0, -1.0)), at((0.0, 1.0)), 1.0);
        r.rule(at((-1.0, 0.0)), at((1.0, 0.0)), 1.0);
        r.flush(AXIS_COLOR);
        for (frame, level) in self.history() {
            let pts: Vec<_> = self.xy_points(frame).map(at).collect();
            for p in pts.windows(2) {
                // A real beam is dimmer where it moves fast. This keeps jumps from hiding the figure.
                let length = (p[1].0 - p[0].0).hypot(p[1].1 - p[0].1);
                let beam = (side / 12.0 / length.max(1.0)).clamp(0.3, 1.0);
                r.line(p[0], p[1], pen, level * beam);
            }
        }
        r.flush(XY_COLOR);
    }

    fn paint_spectrum(&self, r: &mut Raster, pen: f32) {
        let Some(frame) = self.frames.back() else { return };
        let [lo, hi] = spectrum_span(frame);
        let (w, h) = (r.width as f32 - 1.0, r.height as f32 - 1.0);
        let at = |(x, y): (f64, f64)| (((x - lo) / (hi - lo)) as f32 * w, ((DB[1] - y) / (DB[1] - DB[0])) as f32 * h);
        for d in lo.floor() as i32..=hi.floor() as i32 {
            for m in 1..10 {
                let x = d as f64 + (m as f64).log10();
                if x >= lo {
                    r.rule(at((x, DB[0])), at((x, DB[1])), if m == 1 { 1.0 } else { 0.35 });
                }
            }
        }
        for db in DB_LINES {
            r.rule(at((lo, db)), at((hi, db)), 1.0);
        }
        r.flush(GRID_COLOR);
        for c in (0..2).filter(|&c| !self.hidden[c]) {
            let pts: Vec<_> = spectrum_points(frame, c).map(at).collect();
            r.polyline(&pts, pen, 1.0);
            r.flush(COLORS[c]);
        }
    }

    /// One trace in divisions: 0 to 10 across, -5 to 5 up.
    fn time_points<'a>(&'a self, frame: &'a Frame, c: usize) -> impl Iterator<Item = (f64, f64)> + 'a {
        // The frame's own rate keeps the scale right after the timebase changes.
        let per_div = self.settings.sec_per_div() * frame.settings.rate();
        let scale = VDIVS[self.settings.vdiv[c]] as f64;
        dsp::smooth(&frame.volts[c], frame.settings.range(c).step())
            .into_iter()
            .enumerate()
            .map(move |(i, v)| ((i as f64 - frame.trigger) / per_div + TRIGGER_POS * 10.0, v as f64 / scale + self.position[c]))
    }

    /// The figure, from -1 to 1 each way. Draws one closed figure, since oscillators that
    /// are slightly out of tune smear the shape if it keeps going round.
    fn xy_points<'a>(&'a self, frame: &'a Frame) -> impl Iterator<Item = (f64, f64)> + 'a {
        let count = if self.xy_auto {
            ((figure_seconds(&self.measures) * frame.settings.rate()) as usize).saturating_add(2)
        } else {
            DEPTH
        };
        let full = XY_FULL[self.xy_full.0];
        let [x, y] = [0, 1].map(|c| dsp::smooth(&frame.volts[c], frame.settings.range(c).step()));
        x.into_iter().zip(y).take(count).map(move |(x, y)| (x as f64 / full, y as f64 / full))
    }

    fn header(&self) -> Paragraph<'static> {
        let s = &self.settings;
        let src = match s.source {
            Source::A => "A",
            Source::B => "B",
            Source::External => "ext",
        };
        let state = match (&self.lost, self.running, self.frames.back()) {
            (Some(_), ..) => "LOST".red(),
            (_, false, _) => "STOP".red(),
            _ if self.single.is_some() => "ARMED".yellow().bold(),
            (_, _, Some(f)) if f.triggered => "TRIG".green(),
            (_, _, Some(_)) if s.auto => "AUTO".yellow(),
            _ => "WAIT".yellow(),
        };
        let mut spans = vec![
            state,
            format!("  {}/div  {}S/s", si(s.sec_per_div(), "s"), si(s.rate(), "")).into(),
            format!(
                "  trig {src} {} {:+.2} V {}",
                if s.falling { "↓" } else { "↑" },
                s.level,
                match (self.single, s.auto) {
                    (Some(_), _) => "single",
                    (_, true) => "auto",
                    _ => "normal",
                }
            )
            .into(),
            format!("  persist {}", PERSIST[self.persist[(self.view != View::Xy) as usize]]).into(),
            format!("  {:.1} fps  {}", self.fps, self.name).dark_gray(),
        ];
        if let Some(e) = &self.lost {
            spans.push(format!("  {e}").red());
        } else if let Some((t, at)) = &self.status {
            if at.elapsed() < Duration::from_secs(4) {
                spans.push(format!("  {t}").magenta());
            }
        }
        Paragraph::new(Line::from(spans))
    }

    /// Two lines per channel with a level meter of the given width, or one line without it.
    fn readout(&self, meter: Option<u16>) -> Vec<Line<'static>> {
        let clipped = self.frames.back().map_or([false; 2], |f| f.clipped);
        let mut lines: Vec<Line> = Vec::new();
        for c in 0..2 {
            let m = &self.measures[c];
            let mark = if c == self.channel { "▶" } else { " " };
            let name = ["A", "B"][c];
            if self.hidden[c] && matches!(self.view, View::Time | View::Spectrum) {
                lines.push(format!("{mark}{name} hidden, press h to show").dark_gray().into());
                if meter.is_some() {
                    lines.push("".into());
                }
                continue;
            }
            // The most useful figures come first, so a narrow window cuts off the least useful.
            let mut spans = vec![Span::styled(format!("{mark}{name} "), Style::new().fg(rgb(COLORS[c], 1.0)).bold())];
            let (hz, note) = match m.freq {
                Some(hz) => (
                    format!("{hz:9.2} Hz"),
                    dsp::note(hz).map_or(String::new(), |(n, cents)| format!("{n} {cents:+.0}c")),
                ),
                None => ("       -- Hz".into(), String::new()),
            };
            spans.push(hz.bold());
            spans.push(format!("  {note:<8}").into());
            spans.push(format!("{:6.2} Vpp", m.vpp).into());
            if clipped[c] {
                spans.push(" CLIP".red().bold());
            }
            spans.push(format!("  {} V/div", VDIVS[self.settings.vdiv[c]]).dark_gray());
            spans.push(format!("  {:+.2} mean  {:+.2} to {:+.2} V", m.mean, m.min, m.max).dark_gray());
            lines.push(spans.into());
            if let Some(width) = meter {
                lines.push(level_meter(m, clipped[c], COLORS[c], width));
            }
        }
        let mut last = String::new();
        if let (Some(a), Some(b), Some(f)) = (self.measures[0].freq, self.measures[1].freq, self.frames.back()) {
            let (p, q, cents) = dsp::ratio(a, b);
            last = format!("   B:A {p}:{q}  {cents:+.1}c");
            if p == q && cents.abs() < 20.0 {
                if let Some(d) = dsp::phase(&self.measures[0], &self.measures[1], f.settings.rate()) {
                    last += &format!("  B lags {d:.0}°");
                }
            }
        }
        lines.push(last.into());
        lines
    }

    /// Recent frames, oldest first, each with a brightness.
    fn history(&self) -> impl Iterator<Item = (&Frame, f32)> {
        let n = PERSIST[self.persist[(self.view != View::Xy) as usize]].min(self.frames.len());
        self.frames.iter().skip(self.frames.len() - n).enumerate().map(move |(i, f)| {
            let age = (n - 1 - i) as f32 / n as f32;
            (f, (1.0 - age).powi(2).max(0.12))
        })
    }

    fn draw_time(&self, f: &mut ratatui::Frame, area: Rect) -> Rect {
        let inner = if self.screen.is_some() {
            area
        } else {
            let canvas = plain_canvas([0.0, 10.0], [-5.0, 5.0], |ctx| {
                grid(ctx);
                for (frame, level) in self.history() {
                    for c in (0..2).filter(|&c| !self.hidden[c]) {
                        polyline(ctx, self.time_points(frame, c), rgb(COLORS[c], level));
                    }
                }
            });
            f.render_widget(canvas.block(plain_block("")), area);
            Block::bordered().inner(area)
        };
        let row = |y: f64| inner.y + (((5.0 - y) / 10.0 * inner.height as f64) as u16).min(inner.height - 1);
        for c in (0..2).filter(|&c| !self.hidden[c] && self.position[c].abs() < 5.0) {
            f.buffer_mut().set_string(inner.x, row(self.position[c]), ["A", "B"][c], Style::new().fg(rgb(COLORS[c], 1.0)).bold());
        }
        if self.settings.source != Source::External {
            let c = (self.settings.source == Source::B) as usize;
            let y = self.settings.level as f64 / VDIVS[self.settings.vdiv[c]] as f64 + self.position[c];
            f.buffer_mut().set_string(inner.x + 1, row(y.clamp(-5.0, 5.0)), "▸", Style::new().fg(rgb(COLORS[c], 1.0)));
        }
        let x = inner.x + (TRIGGER_POS * inner.width as f64) as u16;
        f.buffer_mut().set_string(x, inner.y, "▾", Style::new().white());
        inner
    }

    fn draw_xy(&self, f: &mut ratatui::Frame, area: Rect) -> Rect {
        let full = XY_FULL[self.xy_full.0];
        let title = format!(" X: A  Y: B  ±{full} V{} ", if self.xy_auto { "" } else { "  manual, f for auto" });
        if self.screen.is_some() {
            f.buffer_mut().set_stringn(area.x, area.y, title, area.width as usize, Style::new().gray());
            return area;
        }
        // Terminal cells are about twice as tall as they are wide.
        let h = area.height.min(area.width / 2);
        let w = h * 2;
        let square = Rect::new(area.x + (area.width - w) / 2, area.y + (area.height - h) / 2, w, h);
        let canvas = plain_canvas([-1.0, 1.0], [-1.0, 1.0], |ctx| {
            ctx.draw(&Points { coords: &axes(), color: Color::DarkGray });
            ctx.layer();
            for (frame, level) in self.history() {
                polyline(ctx, self.xy_points(frame), rgb(XY_COLOR, level));
            }
        });
        f.render_widget(canvas.block(plain_block(&title)), square);
        square
    }

    fn draw_tuner(&self, f: &mut ratatui::Frame, area: Rect) {
        let t = &self.tuner;
        let mut lines: Vec<Line> = vec!["".into()];
        if let Some(hz) = t.average() {
            // Once a base is recorded, octaves of it are the target. Before that, the nearest note is.
            let (target, err) = match (t.octave(hz), dsp::note(hz)) {
                (Some((n, e)), _) => (format!("octave {n:+}"), e),
                (None, Some((n, e))) => (n, e),
                (None, None) => ("no note".into(), 0.0),
            };
            let color = match err.abs() {
                e if e < 1.0 => Color::Green,
                e if e < 5.0 => Color::Yellow,
                _ => Color::Red,
            };
            lines.push(Line::from(vec![
                format!("  {hz:10.3} Hz").bold(),
                format!("   {target:<10}").into(),
                format!("{err:+7.2} cents").fg(color).bold(),
            ]));
            let spread = t.spread().map_or(String::new(), |s| format!(", spread {s:.2} cents"));
            let state = if t.count() < tuner::AVERAGE { "averaging" } else { "steady" };
            lines.push(format!("  {state} {}/{}{spread}", t.count(), tuner::AVERAGE).dark_gray().into());
            lines.push("".into());
            // One character per cent, narrowed to fit small terminals.
            let half = 50.min(area.width.saturating_sub(8) as i32 / 2).max(5);
            let at = err.round().clamp(-half as f64, half as f64) as i32;
            let bar = (-half..=half).map(|i| match i {
                i if i == at => Span::styled("█", Style::new().fg(color)),
                0 => "│".white(),
                i if i % 10 == 0 => "┴".dark_gray(),
                _ => "─".dark_gray(),
            });
            lines.push(Line::from([vec!["  ".into()], bar.collect::<Vec<Span>>()].concat()));
            lines.push(format!("  flat{}sharp", " ".repeat((half * 2 - 8) as usize)).dark_gray().into());
        } else {
            lines.push("  listening for a pitch...".dark_gray().into());
        }
        lines.push("".into());
        if t.rows.is_empty() {
            lines.push("  Send 0 V, wait for \"steady\", then press enter. Add 1 V and repeat for each octave.".into());
        } else {
            lines.push("  octave           Hz    error    from last".dark_gray().into());
            let mut last: Option<(i32, f64)> = None;
            for &(n, hz) in &t.rows {
                let err = t.octave(hz).map_or(0.0, |o| o.1);
                let step = last.map_or(String::new(), |(m, g)| format!("{:+9.2}", tuner::cents(hz, g) - 1200.0 * (n - m) as f64));
                lines.push(format!("  {n:+6} {hz:12.3} {err:+8.2} {step:>12}").into());
                last = Some((n, hz));
            }
            if let Some(s) = t.scale() {
                let d = s - 1200.0;
                let verdict = match d {
                    d if d.abs() < 0.5 => "on target".green(),
                    d if d > 0.0 => "too wide, reduce the scale".yellow(),
                    _ => "too narrow, increase the scale".yellow(),
                };
                lines.push("".into());
                lines.push(Line::from(vec![format!("  {s:.2} cents per volt ({d:+.2})  ").bold(), verdict]));
            }
        }
        let title = format!(" Tuner: input {} ", ["A", "B"][self.channel]);
        f.render_widget(Paragraph::new(lines).block(Block::bordered().border_style(Color::DarkGray).title(title)), area);
    }

    fn draw_spectrum(&self, f: &mut ratatui::Frame, area: Rect) -> Rect {
        let Some(frame) = self.frames.back() else { return Rect::default() };
        let [lo, hi] = spectrum_span(frame);
        let inner = if self.screen.is_some() {
            area
        } else {
            let canvas = plain_canvas([lo, hi], DB, |ctx| {
                let mut dots = Vec::new();
                for d in lo.ceil() as i32..=hi.floor() as i32 {
                    dots.extend((0..60).map(|i| (d as f64, DB[0] + i as f64 / 60.0 * 100.0)));
                }
                for db in DB_LINES {
                    dots.extend((0..100).map(|i| (lo + i as f64 / 100.0 * (hi - lo), db)));
                }
                ctx.draw(&Points { coords: &dots, color: Color::DarkGray });
                ctx.layer();
                for c in (0..2).filter(|&c| !self.hidden[c]) {
                    polyline(ctx, spectrum_points(frame, c), rgb(COLORS[c], 1.0));
                }
            });
            f.render_widget(canvas.block(plain_block("")), area);
            Block::bordered().inner(area)
        };
        let style = Style::new().gray();
        for db in DB_LINES {
            let y = (DB[1] - db) / (DB[1] - DB[0]) * inner.height as f64;
            f.buffer_mut().set_string(inner.x, inner.y + y as u16, format!("{db:.0} dBV"), style);
        }
        for d in lo.ceil() as i32..=hi.floor() as i32 {
            let x = inner.x + ((d as f64 - lo) / (hi - lo) * inner.width as f64) as u16;
            let room = inner.right().saturating_sub(x) as usize;
            f.buffer_mut().set_stringn(x, inner.bottom() - 1, format!("{}Hz", si(10f64.powi(d), "")), room, style);
        }
        inner
    }
}

const DB: [f64; 2] = [-70.0, 30.0];
const TEXT_MODE_NOTE: &str = " text mode: run in Ghostty or Kitty for sharp plots ";
const DB_LINES: [f64; 5] = [-60.0, -40.0, -20.0, 0.0, 20.0];

/// Lowest and highest frequency in a capture, as powers of ten.
fn spectrum_span(frame: &Frame) -> [f64; 2] {
    let rate = frame.settings.rate();
    [(rate / DEPTH as f64).log10(), (rate / 2.0).log10()]
}

fn spectrum_points(frame: &Frame, c: usize) -> impl Iterator<Item = (f64, f64)> {
    let bin = frame.settings.rate() / DEPTH as f64;
    let s = dsp::spectrum(&frame.volts[c]);
    s.into_iter().enumerate().skip(1).map(move |(i, d)| ((i as f64 * bin).log10(), (d as f64).max(DB[0])))
}

/// How long the X-Y signal has to keep fitting a smaller scale before the view shrinks to it.
const XY_SHRINK_HOLD: Duration = Duration::from_secs(1);

/// The X-Y scale for a new capture, as an index into `XY_FULL`. It grows at once when the
/// signal gets bigger, and shrinks only after the signal has fitted well inside a smaller
/// scale for `XY_SHRINK_HOLD`, so the figure does not flick between two sizes.
fn next_xy_scale(now: usize, peak: f64, small_since: &mut Option<Instant>, at: Instant) -> usize {
    let want = XY_FULL.iter().position(|v| *v >= peak * 1.05).unwrap_or(XY_FULL.len() - 1);
    if want >= now || peak * 1.15 >= XY_FULL[want] {
        *small_since = None;
        return want.max(now);
    }
    let since = *small_since.get_or_insert(at);
    if at.duration_since(since) >= XY_SHRINK_HOLD {
        *small_since = None;
        want
    } else {
        now
    }
}

/// How long the two inputs take to trace one closed figure.
fn figure_seconds(m: &[Measure; 2]) -> f64 {
    match (m[0].freq, m[1].freq) {
        (Some(a), Some(b)) => dsp::ratio(a, b).1 as f64 / a,
        (Some(f), None) | (None, Some(f)) => 1.0 / f,
        // Two still or very slow voltages: show everything.
        _ => f64::INFINITY,
    }
}

/// Lowest to highest voltage as a bar on a ±10 V scale, with a tick at zero.
fn level_meter(m: &Measure, clipped: bool, color: Rgb, width: u16) -> Line<'static> {
    let left = " -10 ";
    let right = " +10 V";
    let cells = (width as usize).saturating_sub(left.len() + right.len() + 1).max(11);
    let cell = |v: f64| (((v / METER_VOLTS + 1.0) / 2.0).clamp(0.0, 1.0) * (cells - 1) as f64).round() as usize;
    let (lo, hi, zero) = (cell(m.min as f64), cell(m.max as f64), cell(0.0));
    let over = clipped || (m.max.max(-m.min) as f64) > METER_VOLTS;
    let on = Style::new().fg(if over { Color::Red } else { rgb(color, 1.0) });
    let mut spans = vec![left.dark_gray()];
    spans.extend((0..cells).map(|i| match i {
        i if i == zero && (lo..=hi).contains(&i) => Span::styled("┿", on),
        i if i == zero => "┼".gray(),
        i if (lo..=hi).contains(&i) => Span::styled("━", on),
        i if [cell(-5.0), cell(5.0)].contains(&i) => "┴".dark_gray(),
        _ => "─".dark_gray(),
    }));
    spans.push(right.dark_gray());
    spans.into()
}

/// Size of one character in pixels, or a guess if the terminal does not say.
fn cell_pixels() -> (usize, usize) {
    match ratatui::crossterm::terminal::window_size() {
        Ok(s) if s.width >= s.columns && s.height >= s.rows && s.columns > 0 && s.rows > 0 => {
            ((s.width / s.columns) as usize, (s.height / s.rows) as usize)
        }
        _ => (10, 20),
    }
}

/// The border for plots drawn with text characters. Only used when pixels are not available,
/// so it also says how to get them.
fn plain_block(title: &str) -> Block<'_> {
    Block::bordered()
        .border_style(Color::DarkGray)
        .title(title)
        .title_bottom(Line::from(TEXT_MODE_NOTE.gray()).right_aligned())
}

fn plain_canvas<F: Fn(&mut Context)>(x: [f64; 2], y: [f64; 2], paint: F) -> Canvas<'static, F> {
    Canvas::default().marker(Marker::Braille).x_bounds(x).y_bounds(y).paint(paint)
}

fn polyline(ctx: &mut Context, points: impl Iterator<Item = (f64, f64)>, color: Color) {
    let mut prev: Option<(f64, f64)> = None;
    for (x, y) in points {
        if let Some((x1, y1)) = prev {
            ctx.draw(&Stroke { x1, y1, x2: x, y2: y, color });
        }
        prev = Some((x, y));
    }
}

fn axes() -> Vec<(f64, f64)> {
    (-50..=50).flat_map(|i| [(i as f64 / 50.0, 0.0), (0.0, i as f64 / 50.0)]).collect()
}

fn grid(ctx: &mut Context) {
    let mut dots = Vec::new();
    for d in 1..10 {
        dots.extend((0..=50).map(|i| (d as f64, i as f64 / 5.0 - 5.0)));
        dots.extend((0..=100).map(|i| (i as f64 / 10.0, d as f64 - 5.0)));
    }
    ctx.draw(&Points { coords: &dots, color: Color::Rgb(60, 60, 60) });
    ctx.layer();
}

fn rgb((r, g, b): Rgb, level: f32) -> Color {
    let s = |x: u8| (x as f32 * level) as u8;
    Color::Rgb(s(r), s(g), s(b))
}

fn si(v: f64, unit: &str) -> String {
    let (scale, prefix) = match v {
        v if v >= 1e6 => (1e6, "M"),
        v if v >= 1e3 => (1e3, "k"),
        v if v >= 0.9999 => (1.0, ""),
        v if v >= 0.9999e-3 => (1e-3, "m"),
        v if v >= 0.9999e-6 => (1e-6, "µ"),
        _ => (1e-9, "n"),
    };
    let text = format!("{:.1}", v / scale);
    format!("{} {prefix}{unit}", text.trim_end_matches(".0"))
}

#[cfg(test)]
mod tests {
    use super::*;

    const SIX: usize = 7;
    const EIGHT: usize = 8;

    #[test]
    fn xy_scale_grows_at_once() {
        assert_eq!(XY_FULL[SIX], 6.0);
        assert_eq!(XY_FULL[EIGHT], 8.0);
        let mut since = None;
        assert_eq!(next_xy_scale(SIX, 7.0, &mut since, Instant::now()), EIGHT);
    }

    #[test]
    fn xy_scale_shrinks_only_after_the_hold() {
        let (t, mut since) = (Instant::now(), None);
        let at = |ms| t + Duration::from_millis(ms);
        assert_eq!(next_xy_scale(EIGHT, 5.0, &mut since, at(0)), EIGHT);
        assert_eq!(next_xy_scale(EIGHT, 5.0, &mut since, at(600)), EIGHT);
        assert_eq!(next_xy_scale(EIGHT, 5.0, &mut since, at(1000)), SIX);
    }

    #[test]
    fn xy_scale_hold_restarts_when_the_signal_grows_again() {
        let (t, mut since) = (Instant::now(), None);
        let at = |ms| t + Duration::from_millis(ms);
        assert_eq!(next_xy_scale(EIGHT, 5.0, &mut since, at(0)), EIGHT);
        // Too close to the smaller scale to count as fitting it.
        assert_eq!(next_xy_scale(EIGHT, 5.5, &mut since, at(500)), EIGHT);
        assert_eq!(next_xy_scale(EIGHT, 5.0, &mut since, at(800)), EIGHT);
        assert_eq!(next_xy_scale(EIGHT, 5.0, &mut since, at(1300)), EIGHT);
        assert_eq!(next_xy_scale(EIGHT, 5.0, &mut since, at(1800)), SIX);
    }
}
