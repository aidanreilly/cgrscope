//! Terminal interface. A worker thread owns the instrument so drawing never waits on it.

use crate::device::{Device, Frame, Settings, TIMEBASES, TRIGGER_POS, VDIVS};
use crate::dsp::{self, Measure};
use crate::protocol::Source;
use crate::tuner::{self, Tuner};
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

const COLORS: [(u8, u8, u8); 2] = [(255, 200, 60), (80, 200, 255)];
const XY_COLOR: (u8, u8, u8) = (90, 255, 140);
const PERSIST: [usize; 5] = [1, 3, 8, 20, 60];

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
    /// Settings to put back when leaving the tuner, which drives timebase and trigger itself.
    before_tuner: Option<Settings>,
    tuner: Tuner,
    view: View,
    channel: usize,
    /// Vertical trace positions, in divisions.
    position: [f64; 2],
    persist: usize,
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

pub fn run(name: String, dev: Device, view: View) -> Result<()> {
    let (ctl, ctl_rx) = channel();
    let (tx, rx) = channel();
    let handle = std::thread::spawn(move || worker(dev, ctl_rx, tx));
    let mut app = App {
        name,
        settings: Settings::default(),
        before_tuner: None,
        tuner: Tuner::default(),
        view: View::Time,
        channel: 0,
        position: [0.0; 2],
        persist: 2,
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
    let result = app.event_loop(&mut terminal, &ctl, &rx);
    ratatui::restore();
    let _ = ctl.send(Control::Quit);
    let _ = handle.join();
    result
}

impl App {
    fn event_loop(&mut self, term: &mut ratatui::DefaultTerminal, ctl: &Sender<Control>, rx: &Receiver<Update>) -> Result<()> {
        loop {
            let (before, was_running) = (self.settings.clone(), self.running);
            while let Ok(u) = rx.try_recv() {
                match u {
                    Update::Frame(f) => self.push(f),
                    Update::Error(e) => self.say(e),
                    Update::Lost(e) => self.lost = Some(e),
                }
            }
            term.draw(|f| self.draw(f))?;
            if event::poll(Duration::from_millis(33))? {
                if let Event::Key(key) = event::read()? {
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
        let now = Instant::now();
        if let Some(t) = self.last_frame.replace(now) {
            let inst = 1.0 / (now - t).as_secs_f64().max(1e-3);
            self.fps = if self.fps == 0.0 { inst } else { self.fps * 0.8 + inst * 0.2 };
        }
        self.frames.push_back(f);
        while self.frames.len() > PERSIST[PERSIST.len() - 1] {
            self.frames.pop_front();
        }
        if self.single.is_some() {
            self.end_single();
            self.running = false;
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
        self.view = view;
        if view == View::Tuner {
            self.end_single();
            self.running = true;
            if self.before_tuner.is_none() {
                self.before_tuner = Some(self.settings.clone());
            }
            self.tuner.reset();
            self.settings.source = if self.channel == 0 { Source::A } else { Source::B };
            self.settings.falling = false;
            self.settings.auto = true;
        } else if let Some(old) = self.before_tuner.take() {
            self.settings = Settings { vdiv: self.settings.vdiv, ..old };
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

    fn key(&mut self, code: KeyCode) {
        if self.view == View::Tuner && self.tuner_key(code) {
            return;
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
            KeyCode::Char('p') => self.persist = (self.persist + 1) % PERSIST.len(),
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
        for c in (0..2).filter(|&c| !self.hidden[c]) {
            let m = self.measures[c];
            // A clipped trace hides its true size, so go to the wide range and let the next press refine it.
            self.settings.vdiv[c] = if frame.clipped[c] {
                5
            } else {
                let peak = m.max.abs().max(m.min.abs());
                VDIVS.iter().position(|v| v * 4.5 >= peak).unwrap_or(VDIVS.len() - 1)
            };
            self.position[c] = 0.0;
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

    fn draw(&self, f: &mut ratatui::Frame) {
        let keys = if self.view == View::Tuner {
            "tab view  a/b channel  ↑↓ volts  enter record octave  x clear  space stop  w save table  q quit"
        } else {
            "tab view  ←→ time  ↑↓ volts  a/b channel  h hide  j/k move  [ ] level  t source  e edge  m mode  s single  f fit  p persist  space stop  w save  q quit"
        };
        // Non-breaking spaces keep each key beside its label when the line wraps.
        let keys = keys.replace("  ", "\n").replace(' ', "\u{a0}").replace('\n', "  ");
        let help = Paragraph::new(keys.dark_gray()).wrap(Wrap { trim: true });
        let help_height = (help.line_count(f.area().width) as u16).clamp(1, 4);
        let [top, plot, info, bottom] =
            Layout::vertical([Constraint::Length(1), Constraint::Min(4), Constraint::Length(3), Constraint::Length(help_height)]).areas(f.area());
        f.render_widget(self.header(), top);
        match self.view {
            View::Time => self.draw_time(f, plot),
            View::Xy => self.draw_xy(f, plot),
            View::Spectrum => self.draw_spectrum(f, plot),
            View::Tuner => self.draw_tuner(f, plot),
        }
        f.render_widget(Paragraph::new(self.readout()), info);
        f.render_widget(help, bottom);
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
            format!("  persist {}", PERSIST[self.persist]).into(),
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

    fn readout(&self) -> Vec<Line<'static>> {
        let clipped = self.frames.back().map_or([false; 2], |f| f.clipped);
        let mut lines: Vec<Line> = (0..2)
            .map(|c| {
                let m = &self.measures[c];
                if self.hidden[c] && matches!(self.view, View::Time | View::Spectrum) {
                    let mark = if c == self.channel { "▶" } else { " " };
                    return format!("{mark}{} hidden, press h to show", ["A", "B"][c]).dark_gray().into();
                }
                let mut spans = vec![
                    Span::styled(
                        format!("{}{} {:>4} V/div", if c == self.channel { "▶" } else { " " }, ["A", "B"][c], VDIVS[self.settings.vdiv[c]]),
                        Style::new().fg(rgb(COLORS[c], 1.0)),
                    ),
                    format!("  {:6.2} Vpp  {:+6.2} mean  {:+6.2} min  {:+6.2} max", m.vpp, m.mean, m.min, m.max).into(),
                ];
                if let Some(hz) = m.freq {
                    spans.push(format!("  {hz:9.2} Hz").into());
                    if let Some((n, cents)) = dsp::note(hz) {
                        spans.push(format!("  {n} {cents:+.0}c").into());
                    }
                }
                if clipped[c] {
                    spans.push("  CLIP".red().bold());
                }
                Line::from(spans)
            })
            .collect();
        let mut last = String::new();
        if let (Some(a), Some(b), Some(f)) = (self.measures[0].freq, self.measures[1].freq, self.frames.back()) {
            let (p, q, cents) = dsp::ratio(a, b);
            last = format!(" B:A {p}:{q} {cents:+.1}c");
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
        let n = PERSIST[self.persist].min(self.frames.len());
        self.frames.iter().skip(self.frames.len() - n).enumerate().map(move |(i, f)| {
            let age = (n - 1 - i) as f32 / n as f32;
            (f, (1.0 - age).powi(2).max(0.12))
        })
    }

    fn draw_time(&self, f: &mut ratatui::Frame, area: Rect) {
        let canvas = Canvas::default()
            .marker(Marker::Braille)
            .block(Block::bordered().border_style(Color::DarkGray))
            .x_bounds([0.0, 10.0])
            .y_bounds([-5.0, 5.0])
            .paint(|ctx| {
                grid(ctx);
                for (frame, level) in self.history() {
                    // The frame's own rate keeps the scale right after the timebase changes.
                    let per_div = self.settings.sec_per_div() * frame.settings.rate();
                    for c in (0..2).filter(|&c| !self.hidden[c]) {
                        let scale = VDIVS[self.settings.vdiv[c]] as f64;
                        let pts = frame.volts[c].iter().enumerate().map(|(i, &v)| {
                            ((i as f64 - frame.trigger) / per_div + TRIGGER_POS * 10.0, v as f64 / scale + self.position[c])
                        });
                        polyline(ctx, pts, rgb(COLORS[c], level));
                    }
                }
                ctx.layer();
                if self.settings.source != Source::External {
                    let c = (self.settings.source == Source::B) as usize;
                    let y = self.settings.level as f64 / VDIVS[self.settings.vdiv[c]] as f64 + self.position[c];
                    ctx.print(0.0, y.clamp(-5.0, 5.0), "▸".fg(rgb(COLORS[c], 1.0)));
                }
                ctx.print(TRIGGER_POS * 10.0, 5.0, "▾".white());
            });
        f.render_widget(canvas, area);
    }

    fn draw_xy(&self, f: &mut ratatui::Frame, area: Rect) {
        // Terminal cells are about twice as tall as they are wide.
        let h = area.height.min(area.width / 2);
        let w = h * 2;
        let square = Rect::new(area.x + (area.width - w) / 2, area.y + (area.height - h) / 2, w, h);
        let canvas = Canvas::default()
            .marker(Marker::Braille)
            .block(Block::bordered().border_style(Color::DarkGray).title(" X: A   Y: B "))
            .x_bounds([-5.0, 5.0])
            .y_bounds([-5.0, 5.0])
            .paint(|ctx| {
                ctx.draw(&Points { coords: &axes(), color: Color::DarkGray });
                ctx.layer();
                let scale = [0, 1].map(|c| VDIVS[self.settings.vdiv[c]] as f64);
                for (frame, level) in self.history() {
                    let pts = frame.volts[0]
                        .iter()
                        .zip(&frame.volts[1])
                        .map(|(&x, &y)| (x as f64 / scale[0] + self.position[0], y as f64 / scale[1] + self.position[1]));
                    polyline(ctx, pts, rgb(XY_COLOR, level));
                }
            });
        f.render_widget(canvas, square);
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

    fn draw_spectrum(&self, f: &mut ratatui::Frame, area: Rect) {
        let Some(frame) = self.frames.back() else { return };
        let rate = frame.settings.rate();
        let bin = rate / frame.volts[0].len() as f64;
        let (lo, hi) = (bin.log10(), (rate / 2.0).log10());
        const DB: [f64; 2] = [-70.0, 30.0];
        let canvas = Canvas::default()
            .marker(Marker::Braille)
            .block(Block::bordered().border_style(Color::DarkGray).title(" dBV peak, 20 dB per line "))
            .x_bounds([lo, hi])
            .y_bounds(DB)
            .paint(|ctx| {
                let mut dots = Vec::new();
                for d in lo.ceil() as i32..=hi.floor() as i32 {
                    dots.extend((0..60).map(|i| (d as f64, DB[0] + i as f64 / 60.0 * 100.0)));
                }
                for db in [-60.0, -40.0, -20.0, 0.0, 20.0] {
                    dots.extend((0..100).map(|i| (lo + i as f64 / 100.0 * (hi - lo), db)));
                }
                ctx.draw(&Points { coords: &dots, color: Color::DarkGray });
                ctx.layer();
                for c in (0..2).filter(|&c| !self.hidden[c]) {
                    let s = dsp::spectrum(&frame.volts[c]);
                    let pts = s.iter().enumerate().skip(1).map(|(i, &d)| ((i as f64 * bin).log10(), (d as f64).max(DB[0])));
                    polyline(ctx, pts, rgb(COLORS[c], 1.0));
                }
                ctx.layer();
                for d in lo.ceil() as i32..=hi.floor() as i32 {
                    ctx.print(d as f64, DB[0], format!("{}Hz", si(10f64.powi(d), "")).dark_gray());
                }
            });
        f.render_widget(canvas, area);
    }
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
    (-50..=50).flat_map(|i| [(i as f64 / 10.0, 0.0), (0.0, i as f64 / 10.0)]).collect()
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

fn rgb((r, g, b): (u8, u8, u8), level: f32) -> Color {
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
