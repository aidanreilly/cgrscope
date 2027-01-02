//! Terminal interface. A worker thread owns the instrument so drawing never waits on it.

use crate::device::{Device, Frame, Settings, TIMEBASES, TRIGGER_POS, VDIVS};
use crate::dsp::{self, Measure};
use crate::generator::{Generator, Wave, MAX_HZ, MAX_VPP, MIN_HZ};
use crate::gfx::{self, Raster, Rgb};
use crate::protocol::{sample_rate, Source, DEPTH};
use crate::response::{self, Plan, Point};
use crate::tuner::{self, Tuner};
use crate::vu::{self, Needle};
use crate::Graphics;
use anyhow::Result;
use ratatui::crossterm::event::{self, Event, KeyCode, KeyEventKind, KeyModifiers};
use ratatui::layout::{Constraint, Layout, Rect};
use ratatui::style::{Color, Style, Stylize};
use ratatui::symbols::Marker;
use ratatui::text::{Line, Span};
use ratatui::widgets::canvas::{Canvas, Context, Line as Stroke, Points};
use ratatui::widgets::{Block, Paragraph, Wrap};
use std::borrow::Cow;
use std::collections::VecDeque;
use std::io::Write;
use std::sync::mpsc::{channel, Receiver, Sender, TryRecvError};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

const COLORS: [Rgb; 2] = [(255, 200, 60), (80, 200, 255)];
const XY_COLOR: Rgb = (90, 255, 140);
const GRID_COLOR: Rgb = (52, 60, 72);
const AXIS_COLOR: Rgb = (96, 108, 126);
const RED: Rgb = (255, 80, 70);
const PHASE_COLOR: Rgb = (200, 150, 255);
const SPOT_COLOR: Rgb = (225, 255, 235);
/// How long the moving beam takes to go round the figure once.
const LAP: Duration = Duration::from_millis(1500);
/// How long the peak lamp stays lit.
const PEAK_HOLD: Duration = Duration::from_secs(1);
/// Moving pictures are drawn with at most this many pixels, so that they stay smooth.
const MOVING_PIXELS: f32 = 1.2e6;
/// Time between redraws.
const REDRAW: Duration = Duration::from_millis(33);
/// Shortest time between repaints while a capture fades, for 60 frames a second.
const FAST: Duration = Duration::from_millis(16);
/// Longest time between repaints while fading, however slow the terminal is.
const SLOW_FLOOR: Duration = Duration::from_millis(250);

/// Sets how often fading pictures are repainted, slowing down when the terminal can't keep up.
struct Pacer {
    /// Time from the start of one paint to the start of the next.
    period: Duration,
    /// How long the last paint took.
    took: Duration,
}

impl Pacer {
    fn new() -> Pacer {
        Pacer { period: FAST, took: Duration::ZERO }
    }

    /// Learns from how long the last frame took to draw, send and paint.
    fn after_paint(&mut self, took: Duration) {
        self.took = took;
        self.period = if took > self.period.mul_f32(0.8) {
            took.mul_f32(1.25).min(SLOW_FLOOR)
        } else {
            self.period.mul_f32(0.95).max(FAST)
        };
    }

    /// How long to wait after a paint ends before the next one. At least a quarter of the
    /// last paint, so a very slow terminal still leaves time for keys and other work.
    fn wait(&self) -> Duration {
        self.period.saturating_sub(self.took).max(self.took / 4)
    }
}
/// How long a capture glows after it arrives, the choices `p` steps through.
const GLOW: [Duration; 5] = [
    Duration::from_millis(200),
    Duration::from_millis(500),
    Duration::from_secs(1),
    Duration::from_secs(2),
    Duration::from_secs(5),
];
/// Most captures kept, whatever the glow time.
const KEPT: usize = 100;
/// Extra traces drawn behind a sliding picture, spread over the glow time.
const TRAIL: usize = 4;
/// Full-scale choices for the X-Y view, in volts from the centre.
const XY_FULL: [f64; 12] = [0.1, 0.25, 0.5, 1.0, 2.0, 3.0, 4.0, 6.0, 8.0, 10.0, 15.0, 25.0];
/// Level meters run from minus this to plus this.
const METER_VOLTS: f64 = 10.0;
/// Where the search for a pitch starts and gives up, as timebase indexes.
const SEARCH: [usize; 2] = [13, 17];

enum Control {
    Set(Settings),
    Run(bool),
    Generate(Generator),
    /// Starts a frequency sweep, or stops the one in progress.
    Sweep(Option<Plan>),
    Quit,
}

enum Update {
    Frame(Frame),
    /// A result from the sweep with this id.
    Point(u32, Point),
    /// The sweep with this id ended, with the reason if it failed.
    Swept(u32, Option<String>),
    Error(String),
    Lost(String),
}

/// What the interface has asked the worker to do.
struct Wanted {
    settings: Settings,
    running: bool,
    /// Nothing is sent to the generator until it is first used.
    generator: Option<Generator>,
    /// The sweep, the next point to measure, and the input ranges to measure it with.
    sweep: Option<(Plan, usize, [usize; 2])>,
    quit: bool,
}

impl Wanted {
    /// Takes in new requests. Returns true if any of them should cut a capture short.
    fn poll(&mut self, rx: &Receiver<Control>) -> bool {
        let mut changed = false;
        loop {
            match rx.try_recv() {
                Ok(Control::Set(s)) => {
                    changed |= self.settings != s && self.sweep.is_none();
                    self.settings = s;
                }
                Ok(Control::Run(r)) => {
                    changed |= self.running != r && self.sweep.is_none();
                    self.running = r;
                }
                Ok(Control::Generate(g)) => {
                    changed |= self.generator != Some(g) && self.sweep.is_none();
                    self.generator = Some(g);
                }
                Ok(Control::Sweep(plan)) => {
                    changed |= plan.is_some() || self.sweep.is_some();
                    self.sweep = plan.map(|p| (p, 0, response::START));
                    // The sweep plays the generator, so it has to be put back afterwards.
                    self.generator.get_or_insert_with(Generator::default);
                }
                Ok(Control::Quit) | Err(TryRecvError::Disconnected) => {
                    self.quit = true;
                    return true;
                }
                Err(TryRecvError::Empty) => return changed,
            }
        }
    }
}

/// Does one piece of work, and returns what there is to report.
fn work(dev: &mut Device, want: &mut Wanted, rx: &Receiver<Control>) -> Result<Vec<Update>> {
    if let Some((plan, i, mut vdiv)) = want.sweep {
        let Some((heard, point, frame)) = response::measure(dev, &plan, i, &mut vdiv, &mut || want.poll(rx))? else {
            return Ok(Vec::new());
        };
        // Settings can change without ending the sweep, but a new sweep starts from its own beginning.
        if want.sweep.is_none_or(|s| s.0.id != plan.id) {
            return Ok(Vec::new());
        }
        if heard < plan.vpp / 2.0 * 0.2 {
            want.sweep = None;
            let why = "input A can't hear the generator, so the sweep stopped";
            return Ok(vec![Update::Frame(frame), Update::Swept(plan.id, Some(why.into()))]);
        }
        let mut out = vec![Update::Frame(frame), Update::Point(plan.id, point)];
        want.sweep = (i + 1 < plan.len()).then_some((plan, i + 1, vdiv));
        if want.sweep.is_none() {
            out.push(Update::Swept(plan.id, None));
        }
        return Ok(out);
    }
    if let Some(g) = want.generator {
        dev.generate(&g)?;
    }
    if !want.running {
        std::thread::sleep(Duration::from_millis(20));
        return Ok(Vec::new());
    }
    let current = want.settings.clone();
    Ok(dev.capture(&current, &mut || want.poll(rx))?.map(Update::Frame).into_iter().collect())
}

fn worker(mut dev: Device, rx: Receiver<Control>, tx: Sender<Update>) {
    let mut want = Wanted { settings: Settings::default(), running: true, generator: None, sweep: None, quit: false };
    let mut failures = 0;
    loop {
        want.poll(&rx);
        let result = if want.quit { Ok(Vec::new()) } else { work(&mut dev, &mut want, &rx) };
        if want.quit {
            break;
        }
        match result {
            Ok(updates) => {
                if !updates.is_empty() {
                    failures = 0;
                }
                if updates.into_iter().any(|u| tx.send(u).is_err()) {
                    break;
                }
            }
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
    // The generator would otherwise keep playing after the program ends.
    if want.generator.is_some() {
        let _ = dev.silence();
    }
}

#[derive(Clone, Copy, PartialEq)]
pub enum View {
    Time,
    Xy,
    Spectrum,
    Tuner,
    Meters,
    Response,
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
    /// Give the whole window to the picture.
    full: bool,
    /// X-Y draws a spot moving round the figure.
    beam: bool,
    /// X-Y plots the selected input against itself.
    solo: bool,
    started: Instant,
    generator: Generator,
    /// The generator panel is open and takes the keys.
    generator_open: bool,
    /// A frequency being typed into the generator panel.
    typed: String,
    sweep: Option<Plan>,
    sweeps: u32,
    /// Index into `response::SPANS`.
    span: usize,
    /// The latest sweep, and the one before it to compare with.
    response: [Vec<Point>; 2],
    needles: [Needle; 2],
    /// When each input last went over the top.
    peaked: [Option<Instant>; 2],
    /// Pixel output, when the terminal supports it.
    screen: Option<gfx::Screen>,
    /// The grid last drawn, kept for reuse, with the view, size and full screen it was drawn for.
    background: Option<((View, usize, usize, bool), Raster)>,
    tuner: Tuner,
    view: View,
    channel: usize,
    /// Vertical trace positions, in divisions.
    position: [f64; 2],
    /// Index into `GLOW` for the X-Y view, and for the others.
    persist: [usize; 2],
    /// Whether the picture slides between captures, in the X-Y view and in the others.
    interp: [bool; 2],
    hidden: [bool; 2],
    running: bool,
    /// Set while a single shot is armed. Holds the auto setting to put back afterwards.
    single: Option<bool>,
    frames: VecDeque<Frame>,
    /// When each of `frames` arrived.
    arrived: VecDeque<Instant>,
    measures: [Measure; 2],
    status: Option<(String, Instant)>,
    lost: Option<String>,
    fps: f64,
    /// When recent pictures were sent, for the repaint rate.
    paints: VecDeque<Instant>,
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
        full: false,
        beam: false,
        solo: false,
        started: Instant::now(),
        generator: Generator::default(),
        generator_open: false,
        typed: String::new(),
        sweep: None,
        sweeps: 0,
        span: 0,
        response: Default::default(),
        needles: Default::default(),
        peaked: [None; 2],
        screen: None,
        background: None,
        tuner: Tuner::default(),
        view: View::Time,
        channel: 0,
        position: [0.0; 2],
        persist: [2, 0],
        interp: [true, false],
        hidden: [false; 2],
        running: true,
        single: None,
        frames: VecDeque::new(),
        arrived: VecDeque::new(),
        measures: Default::default(),
        status: None,
        lost: None,
        fps: 0.0,
        paints: VecDeque::new(),
        last_frame: None,
    };
    app.show(view);
    let _ = ctl.send(Control::Set(app.settings.clone()));
    let mut terminal = ratatui::init();
    set_title(true);
    if graphics == Graphics::Kitty || (graphics == Graphics::Auto && gfx::supported()) {
        app.screen = Some(gfx::Screen::default());
    }
    let result = app.event_loop(&mut terminal, &ctl, &rx);
    if let Some(mut s) = app.screen.take() {
        let _ = s.clear(&mut std::io::stdout());
    }
    set_title(false);
    ratatui::restore();
    let _ = ctl.send(Control::Quit);
    let _ = handle.join();
    result
}

/// Names the terminal window `cgrscope` while the scope runs, then puts the old title back.
/// Saves the old title on the terminal's title stack. Terminals without that stack ignore it.
fn set_title(on: bool) {
    let seq = if on { "\x1b[22;0t\x1b]0;cgrscope\x07" } else { "\x1b[23;0t" };
    let mut out = std::io::stdout();
    let _ = out.write_all(seq.as_bytes());
    let _ = out.flush();
}

impl App {
    fn event_loop(&mut self, term: &mut ratatui::DefaultTerminal, ctl: &Sender<Control>, rx: &Receiver<Update>) -> Result<()> {
        let mut dirty = true;
        let mut ticked = Instant::now();
        let mut painted = Rect::default();
        let mut pacer = Pacer::new();
        let mut last_paint_end = Instant::now();
        let mut was_glowing = false;
        loop {
            let begun = Instant::now();
            let (before, was_running, was_generator, was_sweep) = (self.settings.clone(), self.running, self.generator, self.sweep);
            while let Ok(u) = rx.try_recv() {
                dirty = true;
                match u {
                    Update::Frame(f) => self.push(f),
                    Update::Point(id, p) => {
                        if self.sweep.is_some_and(|s| s.id == id) {
                            self.response[0].push(p);
                        }
                    }
                    Update::Swept(id, failed) => {
                        if self.sweep.is_some_and(|s| s.id == id) {
                            self.sweep = None;
                            self.say(failed.unwrap_or("sweep finished".into()));
                        }
                    }
                    Update::Error(e) => self.say(e),
                    Update::Lost(e) => self.lost = Some(e),
                }
            }
            let seconds = begun.duration_since(std::mem::replace(&mut ticked, begun)).as_secs_f64();
            let mut swung = false;
            for n in &mut self.needles {
                swung |= n.step(seconds);
            }
            let glowing = self.screen.is_some() && matches!(self.view, View::Time | View::Xy) && self.animating();
            dirty |= match self.view {
                View::Meters => swung,
                View::Xy => self.beam && !self.frames.is_empty(),
                _ => false,
            };
            dirty |= glow_repaint_due(std::mem::replace(&mut was_glowing, glowing), glowing, last_paint_end.elapsed(), pacer.wait());
            let frame_start = Instant::now();
            let mut synced = false;
            let mut area = Rect::default();
            term.draw(|f| area = self.draw(f))?;
            // The text cells under the picture stay blank, so ratatui never rewrites them. When
            // the picture moves, wipe the screen, in case the terminal shifted old text under it.
            if self.screen.is_some() && area != std::mem::replace(&mut painted, area) {
                // Terminal::clear asks where the cursor is and waits, so clear by hand. Two
                // swaps leave ratatui's record of the screen blank, so it redraws every cell.
                // A synchronized update hides the blank screen until the picture is back.
                let mut out = std::io::stdout();
                out.write_all(b"\x1b[?2026h\x1b[2J")?;
                out.flush()?;
                synced = true;
                term.swap_buffers();
                term.swap_buffers();
                term.draw(|f| area = self.draw(f))?;
                dirty = true;
            }
            if dirty {
                self.paint(area)?;
                if glowing {
                    pacer.after_paint(frame_start.elapsed());
                }
                last_paint_end = Instant::now();
                self.paints.push_back(last_paint_end);
                while self.paints.front().is_some_and(|&t| last_paint_end - t >= Duration::from_secs(1)) {
                    self.paints.pop_front();
                }
                dirty = false;
            }
            if synced {
                let mut out = std::io::stdout();
                out.write_all(b"\x1b[?2026l")?;
                out.flush()?;
            }
            let wait = if glowing {
                pacer.wait().saturating_sub(last_paint_end.elapsed())
            } else {
                REDRAW.saturating_sub(begun.elapsed())
            };
            if event::poll(wait.max(Duration::from_millis(1)))? {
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
            if self.generator != was_generator {
                let _ = ctl.send(Control::Generate(self.generator));
            }
            if self.sweep != was_sweep {
                let _ = ctl.send(Control::Sweep(self.sweep));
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
        for c in 0..2 {
            let v = &f.volts[c];
            self.needles[c].target = vu::loudness(v, self.measures[c].mean.unwrap_or_else(|| v.iter().sum::<f32>() / v.len() as f32));
            if over(&self.measures[c], f.clipped[c]) {
                self.peaked[c] = Some(Instant::now());
            }
        }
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
        self.arrived.push_back(now);
        while self.frames.len() > KEPT || (self.frames.len() > 1 && now - self.arrived[0] > GLOW[GLOW.len() - 1]) {
            self.frames.pop_front();
            self.arrived.pop_front();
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
        let used = if self.solo { self.channel..self.channel + 1 } else { 0..2 };
        let peak = f.volts[used.clone()].iter().map(|v| dsp::robust_peak(v)).fold(0.0, f32::max) as f64;
        if !self.xy_full.1 {
            self.xy_full.0 = next_xy_scale(self.xy_full.0, peak, &mut self.xy_small_since, Instant::now());
        }
        if !self.xy_auto || f.settings.timebase != self.settings.timebase {
            return;
        }
        let tb = self.settings.timebase;
        let freqs: Vec<f64> = self.measures[used.clone()].iter().filter_map(|m| m.freq).collect();
        if freqs.len() == used.len() {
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
        let need = if slowest.is_finite() { self.figure_seconds().max(2.3 / slowest) * 1.1 } else { 0.025 };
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
        self.arrived.clear();
        self.measures = Default::default();
    }

    fn end_single(&mut self) {
        if let Some(auto) = self.single.take() {
            self.settings.auto = auto;
        }
    }

    fn show(&mut self, view: View) {
        self.sweep = None;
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
            View::Response => {
                self.end_single();
                self.running = true;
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
            KeyCode::Char('v') => self.beam = !self.beam,
            KeyCode::Char('d') => {
                self.solo = !self.solo;
                self.xy_gave_up = false;
            }
            KeyCode::Char('a' | 'b') => {
                self.xy_gave_up = false;
                return false;
            }
            KeyCode::Left | KeyCode::Right => {
                self.xy_auto = false;
                return false;
            }
            _ => return false,
        }
        true
    }

    /// Handles keys in the generator panel. Returns false to fall through.
    fn generator_key(&mut self, code: KeyCode) -> bool {
        let g = &mut self.generator;
        let tune = |hz: f64| hz.clamp(MIN_HZ, MAX_HZ);
        match code {
            KeyCode::Char(c) if c.is_ascii_digit() || (c == '.' && !self.typed.contains('.')) => {
                if self.typed.len() < 9 {
                    self.typed.push(c);
                }
                return true;
            }
            KeyCode::Char('k') | KeyCode::Enter if !self.typed.is_empty() => {
                let scale = if code == KeyCode::Enter { 1.0 } else { 1000.0 };
                if let Ok(hz) = self.typed.parse::<f64>() {
                    g.hz = tune(hz * scale);
                }
                self.typed.clear();
                return true;
            }
            KeyCode::Backspace => {
                self.typed.pop();
                return true;
            }
            KeyCode::Esc if !self.typed.is_empty() => {
                self.typed.clear();
                return true;
            }
            KeyCode::Char('g') | KeyCode::Esc | KeyCode::Enter => self.generator_open = false,
            KeyCode::Char(' ') => g.on = !g.on,
            KeyCode::Char('w') => g.wave = g.wave.next(),
            KeyCode::Left => g.hz = tune(g.hz / 2f64.powf(1.0 / 12.0)),
            KeyCode::Right => g.hz = tune(g.hz * 2f64.powf(1.0 / 12.0)),
            KeyCode::Char('[') => g.hz = tune(g.hz / 2.0),
            KeyCode::Char(']') => g.hz = tune(g.hz * 2.0),
            KeyCode::Down => g.vpp = (g.vpp - 0.5).max(0.5),
            KeyCode::Up => g.vpp = (g.vpp + 0.5).min(MAX_VPP),
            // These do the same as everywhere else. The rest would change things out of sight.
            KeyCode::Tab | KeyCode::Char('z' | '?') => return false,
            _ => {}
        }
        self.typed.clear();
        true
    }

    /// Handles keys that mean something else in the response view. Returns false to fall through.
    fn response_key(&mut self, code: KeyCode) -> bool {
        let spans = response::SPANS.len();
        match code {
            KeyCode::Enter if self.sweep.is_some() => {
                self.sweep = None;
                self.say("sweep stopped");
            }
            KeyCode::Enter => {
                let last = std::mem::take(&mut self.response[0]);
                // A sweep that was stopped early is not worth comparing with.
                if last.len() > 1 {
                    self.response[1] = last;
                }
                self.sweeps = self.sweeps.wrapping_add(1);
                self.sweep = Some(Plan { id: self.sweeps, span: response::SPANS[self.span], vpp: self.generator.vpp });
                self.running = true;
            }
            KeyCode::Left | KeyCode::Right => {
                self.sweep = None;
                self.span = (self.span + if code == KeyCode::Right { 1 } else { spans - 1 }) % spans;
            }
            KeyCode::Char('x') => {
                self.sweep = None;
                self.response = Default::default();
            }
            KeyCode::Char('w') => match self.save_response() {
                Ok(name) => self.say(format!("saved {name}")),
                Err(e) => self.say(format!("save failed: {e}")),
            },
            KeyCode::Up | KeyCode::Down | KeyCode::Char('s' | 'h' | 't' | 'e' | 'm' | 'f' | '[' | ']' | '0' | 'j' | 'k' | 'p' | ' ') => {}
            _ => return false,
        }
        true
    }

    fn key(&mut self, code: KeyCode) {
        if self.generator_open && self.generator_key(code) {
            return;
        }
        if code == KeyCode::Char('g') {
            self.generator_open = true;
            return;
        }
        if code == KeyCode::Char('?') {
            // The key list has no room in full screen, so asking for it leaves.
            self.help = self.full || !self.help;
            self.full = false;
            return;
        }
        if code == KeyCode::Char('z') || (self.full && code == KeyCode::Esc) {
            self.full = !self.full;
            return;
        }
        if self.view == View::Xy && self.xy_key(code) {
            return;
        }
        if self.view == View::Response && self.response_key(code) {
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
            KeyCode::Char('5') => return self.show(View::Meters),
            KeyCode::Char('6') => return self.show(View::Response),
            KeyCode::Tab => {
                return self.show(match self.view {
                    View::Time => View::Xy,
                    View::Xy => View::Spectrum,
                    View::Spectrum => View::Tuner,
                    View::Tuner => View::Meters,
                    View::Meters => View::Response,
                    View::Response => View::Time,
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
                *p = (*p + 1) % GLOW.len();
            },
            KeyCode::Char('i') => {
                let i = &mut self.interp[(self.view != View::Xy) as usize];
                *i = !*i;
            }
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

    fn save_response(&self) -> Result<String> {
        if self.response[0].is_empty() {
            anyhow::bail!("nothing swept yet");
        }
        let stamp = SystemTime::now().duration_since(UNIX_EPOCH)?.as_millis();
        let name = format!("response-{stamp}.csv");
        let mut out = String::from("hz,gain_db,phase_degrees\n");
        for p in &self.response[0] {
            out += &format!("{:.3},{:.2},{:.1}\n", p.hz, p.db, p.degrees);
        }
        std::fs::write(&name, out)?;
        Ok(name)
    }

    /// The generator's state in a few words.
    fn generator_text(&self) -> String {
        let g = &self.generator;
        let pitch = if g.wave == Wave::Noise { String::new() } else { format!(" {:.1} Hz", g.hz) };
        format!("{}{pitch} {:.1} Vpp", g.wave.name(), g.vpp)
    }

    /// The generator panel: its state, then its keys.
    fn generator_panel(&self) -> Line<'static> {
        let g = &self.generator;
        let mut spans = vec![
            " GEN ".black().on_yellow(),
            if g.on { " ON  ".green().bold() } else { " OFF ".red().bold() },
            self.generator_text().bold(),
        ];
        if !self.typed.is_empty() {
            spans.push(format!("  {}_ enter Hz, k kHz", self.typed).yellow());
        }
        spans.push("  space\u{a0}on/off  w\u{a0}wave  ←→\u{a0}semitone  [\u{a0}]\u{a0}octave  0-9\u{a0}type\u{a0}Hz  ↑↓\u{a0}level  g\u{a0}close".dark_gray());
        spans.into()
    }

    /// Draws the text. Returns the area left for the plot when pixels are available.
    fn draw(&self, f: &mut ratatui::Frame) -> Rect {
        let keys = match (self.help, self.view) {
            (false, View::Tuner) => "? keys  tab view  enter record  x clear  q quit",
            (false, View::Response) => "? keys  tab view  enter sweep  ←→ range  g generator  q quit",
            (_, View::Response) => "? hide keys  tab view  z full screen  enter start or stop sweep  ←→ range  x clear  g generator  w save  q quit",
            (false, _) => "? keys  tab view  z full  g generator  f fit  s single  space stop  q quit",
            (_, View::Tuner) => "? hide keys  tab view  z full screen  a/b channel  ↑↓ volts  enter record octave  x clear  space stop  w save table  q quit",
            (_, View::Xy) => "? hide keys  tab view  z full screen  ←→ time  ↑↓ scale  v beam  d one input  a/b channel  [ ] level  t source  e edge  m mode  s single  f auto  i interp  p glow  g generator  space stop  w save  q quit",
            _ => "? hide keys  tab view  z full screen  ←→ time  ↑↓ volts  a/b channel  h hide  j/k move  [ ] level  t source  e edge  m mode  s single  f fit  i interp  p glow  g generator  space stop  w save  q quit",
        };
        // Non-breaking spaces keep each key beside its label when the line wraps.
        let keys = keys.replace("  ", "\n").replace(' ', "\u{a0}").replace('\n', "  ");
        let keys: Line = if self.generator_open { self.generator_panel() } else { keys.dark_gray().into() };
        let help = Paragraph::new(keys).wrap(Wrap { trim: true });
        let help_height = (help.line_count(f.area().width) as u16).clamp(1, 4);
        let meters = f.area().height >= 18;
        let info_height = if meters { 5 } else { 3 };
        if self.full {
            let area = self.draw_view(f, f.area());
            // Trouble still has to show.
            if let Some(m) = self.message() {
                f.render_widget(Paragraph::new(m), Rect { height: 1, ..f.area() });
            }
            if self.generator_open {
                let y = f.area().height.saturating_sub(help_height);
                f.render_widget(help, Rect { y, height: help_height.min(f.area().height), ..f.area() });
            }
            return area;
        }
        let [top, plot, info, bottom] = Layout::vertical([
            Constraint::Length(1),
            Constraint::Min(4),
            Constraint::Length(info_height),
            Constraint::Length(help_height),
        ])
        .areas(f.area());
        f.render_widget(self.header(), top);
        let area = self.draw_view(f, plot);
        f.render_widget(Paragraph::new(self.readout(meters.then_some(info.width))), info);
        f.render_widget(help, bottom);
        area
    }

    fn draw_view(&self, f: &mut ratatui::Frame, area: Rect) -> Rect {
        match self.view {
            View::Time => self.draw_time(f, area),
            View::Xy => self.draw_xy(f, area),
            View::Spectrum => self.draw_spectrum(f, area),
            View::Meters => self.draw_meters(f, area),
            View::Response => self.draw_response(f, area),
            View::Tuner => {
                self.draw_tuner(f, area);
                Rect::default()
            }
        }
    }

    /// The fault, or whatever the scope said in the last few seconds.
    fn message(&self) -> Option<Span<'static>> {
        if let Some(e) = &self.lost {
            return Some(format!("  {e}").red());
        }
        let (text, at) = self.status.as_ref()?;
        (at.elapsed() < Duration::from_secs(4)).then(|| format!("  {text}").magenta())
    }

    /// Sends the plot to the terminal as pixels.
    fn paint(&mut self, area: Rect) -> Result<()> {
        let Some(mut screen) = self.screen.take() else { return Ok(()) };
        let out = &mut std::io::stdout().lock();
        if area.is_empty() {
            screen.clear(out)?;
        } else {
            let (cw, ch) = cell_pixels();
            let (w, h) = ((area.width as usize * cw) as f32, (area.height as usize * ch) as f32);
            let moving = moving_picture(self.view, self.beam, self.animating());
            // The terminal stretches a smaller picture to fit.
            let shrink = if moving { (MOVING_PIXELS / (w * h)).sqrt().min(1.0) } else { 1.0 };
            let size = ((w * shrink) as usize, (h * shrink) as usize);
            let mut r = match self.view {
                // The grid stays put, so draw it once per size and copy it.
                View::Time | View::Xy => {
                    let key = (self.view, size.0, size.1, self.full);
                    if self.background.as_ref().map(|b| b.0) != Some(key) {
                        let mut b = Raster::new(size.0, size.1);
                        if self.view == View::Time { time_grid(&mut b) } else { xy_grid(&mut b, self.full) }
                        self.background = Some((key, b));
                    }
                    self.background.as_ref().map(|b| b.1.clone()).unwrap_or_else(|| Raster::new(size.0, size.1))
                }
                _ => Raster::new(size.0, size.1),
            };
            // Lines thicken with the font, so they look the same on a high density display.
            let pen = (ch as f32 / 22.0 * shrink).max(0.7);
            match self.view {
                View::Time => self.paint_time(&mut r, pen),
                View::Xy => self.paint_xy(&mut r, pen),
                View::Spectrum => self.paint_spectrum(&mut r, pen),
                View::Meters => self.paint_meters(&mut r, pen),
                View::Response => self.paint_response(&mut r, pen),
                View::Tuner => {}
            }
            screen.show(out, &r, (area.x, area.y, area.width, area.height))?;
        }
        self.screen = Some(screen);
        Ok(())
    }

    /// Draws the traces over a background from `time_grid`.
    fn paint_time(&self, r: &mut Raster, pen: f32) {
        let (w, h) = (r.width as f32 - 1.0, r.height as f32 - 1.0);
        let at = |(x, y): (f64, f64)| (x as f32 / 10.0 * w, (5.0 - y as f32) / 10.0 * h);
        for c in (0..2).filter(|&c| !self.hidden[c]) {
            // Zero volts, then the trace.
            r.rule(at((0.0, self.position[c])), at((10.0, self.position[c])), 0.5);
            r.flush(COLORS[c]);
            for (frame, level) in self.history() {
                let pts: Vec<_> = self.time_points(&frame, c).map(at).collect();
                for p in pts.windows(2) {
                    let length = (p[1].0 - p[0].0).hypot(p[1].1 - p[0].1);
                    r.line(p[0], p[1], pen, level * speed_level(length, pen));
                }
            }
            r.flush(COLORS[c]);
        }
    }

    /// Draws the figure over a background from `xy_grid`.
    fn paint_xy(&self, r: &mut Raster, pen: f32) {
        let (w, h) = (r.width as f32 - 1.0, r.height as f32 - 1.0);
        let side = w.min(h);
        let at = xy_mapper(w, h);
        if self.beam {
            let Some(frame) = self.frames.back() else { return };
            let pts: Vec<_> = self.xy_points(&frame).into_iter().map(at).collect();
            let head = self.beam_head();
            for (i, p) in pts.windows(2).enumerate() {
                r.line(p[0], p[1], pen, beam_level(i, pts.len() - 1, head));
            }
            r.flush(XY_COLOR);
            if let Some(&spot) = pts.get((head * pts.len() as f64) as usize) {
                r.line(spot, spot, pen * 7.0, 0.25);
                r.flush(XY_COLOR);
                r.line(spot, spot, pen * 3.0, 1.0);
                r.flush(SPOT_COLOR);
            }
            return;
        }
        for (frame, level) in self.history() {
            let pts: Vec<_> = self.xy_points(&frame).into_iter().map(at).collect();
            for p in pts.windows(2) {
                // A real beam is dimmer where it moves fast. This keeps jumps from hiding the figure.
                let length = (p[1].0 - p[0].0).hypot(p[1].1 - p[0].1);
                let beam = (side / 12.0 / length.max(1.0)).clamp(0.3, 1.0);
                r.line(p[0], p[1], pen, level * beam);
            }
        }
        r.flush(XY_COLOR);
    }

    /// How far round the figure the moving beam is, from 0 to 1.
    fn beam_head(&self) -> f64 {
        (self.started.elapsed().as_secs_f64() / LAP.as_secs_f64()).fract()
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

    /// How long one closed figure takes to draw.
    fn figure_seconds(&self) -> f64 {
        if self.solo {
            self.measures[self.channel].freq.map_or(f64::INFINITY, |f| 1.0 / f)
        } else {
            figure_seconds(&self.measures)
        }
    }

    /// The figure, from -1 to 1 each way. Draws one closed figure, since oscillators that
    /// are slightly out of tune smear the shape if it keeps going round.
    fn xy_points(&self, frame: &Frame) -> Vec<(f64, f64)> {
        let rate = frame.settings.rate();
        let count = if self.xy_auto { ((self.figure_seconds() * rate) as usize).saturating_add(2) } else { DEPTH };
        let full = XY_FULL[self.xy_full.0];
        let trace = |c: usize| dsp::smooth(&frame.volts[c], frame.settings.range(c).step());
        let scale = |(x, y): (f32, f32)| (x as f64 / full, y as f64 / full);
        if self.solo {
            let m = &self.measures[self.channel];
            let delay = m.freq.map_or(DEPTH as f64 / 32.0, |f| rate / f / 4.0);
            // Starting on a crossing keeps the moving beam from jumping when a capture arrives.
            let start = if self.xy_auto { m.first as usize } else { 0 };
            return delayed(&trace(self.channel), delay, start, count).into_iter().map(scale).collect();
        }
        trace(0).into_iter().zip(trace(1)).take(count).map(scale).collect()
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
            format!("  glow {} s{}", glow_text(self.glow()), if !self.interpolating() { "" } else if self.slide_too_fast() { "  interp: too fast" } else { "  interp" }).into(),
        ];
        if self.sweep.is_some() {
            spans.push("  gen sweep".yellow());
        } else if self.generator.on {
            spans.push(format!("  gen {}", self.generator_text()).yellow());
        }
        // Captures come from the scope; pictures are the repaints you see.
        let rates = if self.screen.is_some() {
            format!("  {:.1} cap/s  {:.0} fps", self.fps, recent_rate(&self.paints, Instant::now()))
        } else {
            format!("  {:.1} cap/s", self.fps)
        };
        spans.push(format!("{rates}  {}", self.name).dark_gray());
        spans.extend(self.message());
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
            let mean = m.mean.map_or("--".into(), |v| format!("{v:+.2}"));
            spans.push(format!("  {} mean  {:+.2} to {:+.2} V", mean, m.min, m.max).dark_gray());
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

    /// How long a capture glows in the current view.
    fn glow(&self) -> Duration {
        GLOW[self.persist[(self.view != View::Xy) as usize]]
    }

    /// Recent frames, oldest first, each with a brightness from its age.
    fn history(&self) -> Vec<(Cow<'_, Frame>, f32)> {
        debug_assert_eq!(self.frames.len(), self.arrived.len(), "each frame needs its arrival time");
        if let Some(shown) = self.in_between() {
            return shown;
        }
        let levels = glow_levels(&self.arrived, Instant::now(), self.glow());
        self.frames.iter().map(Cow::Borrowed).zip(levels).filter(|&(_, level)| level > 0.0).collect()
    }

    /// Whether the picture slides between captures in this view.
    fn interpolating(&self) -> bool {
        self.interp[(self.view != View::Xy) as usize]
            && matches!(self.view, View::Time | View::Xy)
            && self.running
            && self.frames.len() >= 2
    }

    /// What sliding between the last two captures needs: the gap between them in seconds,
    /// the frequencies, and how each channel should move. None when not interpolating.
    fn slide(&self) -> Option<(f64, [Option<f64>; 2], [Option<Slip>; 2])> {
        if !self.interpolating() {
            return None;
        }
        let n = self.frames.len();
        let (older, newer) = (&self.frames[n - 2], &self.frames[n - 1]);
        if older.settings.timebase != newer.settings.timebase {
            return None;
        }
        let gap = self.arrived[n - 1].saturating_duration_since(self.arrived[n - 2]).as_secs_f64().max(1e-3);
        let freqs = [self.measures[0].freq, self.measures[1].freq];
        let trigger = match newer.settings.source {
            Source::A => Some(0),
            Source::B => Some(1),
            Source::External => None,
        };
        let slips = if older.triggered && newer.triggered {
            slips(freqs, trigger, older.settings.rate(), gap, self.view == View::Xy)
        } else {
            [None; 2]
        };
        Some((gap, freqs, slips))
    }

    /// Whether the figure changes too fast between captures to slide, so only the glow shows.
    fn slide_too_fast(&self) -> bool {
        self.slide().is_some_and(|(_, _, slips)| too_fast(&slips))
    }

    /// The picture between the last two captures, running one capture behind, with a trail
    /// of the same motion fading behind it. None when not interpolating, or when the figure
    /// changes more than the captures can show.
    fn in_between(&self) -> Option<Vec<(Cow<'_, Frame>, f32)>> {
        let (gap, freqs, slips) = self.slide()?;
        if too_fast(&slips) {
            return None;
        }
        let n = self.frames.len();
        let (older, newer) = (&self.frames[n - 2], &self.frames[n - 1]);
        let since = self.arrived[n - 1].elapsed().as_secs_f64();
        let step = self.glow().as_secs_f64() / (TRAIL + 1) as f64;
        Some(
            (0..=TRAIL)
                .rev()
                .filter_map(|k| {
                    let t = since - k as f64 * step;
                    (k == 0 || t >= 0.0).then(|| {
                        let level = if k == 0 { 1.0 } else { glow_level(Duration::from_secs_f64(k as f64 * step), self.glow()) };
                        (Cow::Owned(between(older, newer, freqs, slips, (t / gap).clamp(0.0, 1.0))), level)
                    })
                })
                .filter(|(_, level)| *level > 0.0)
                .collect(),
        )
    }

    /// Whether the picture changes without new data: a trace fading, or sliding between captures.
    fn animating(&self) -> bool {
        self.fading() || self.interpolating()
    }

    /// Whether an older capture is still fading, so the picture changes without new data.
    fn fading(&self) -> bool {
        let (now, glow) = (Instant::now(), self.glow());
        self.arrived.iter().skip(1).any(|&t| now - t < glow)
    }

    fn draw_time(&self, f: &mut ratatui::Frame, area: Rect) -> Rect {
        let inner = if self.screen.is_some() {
            area
        } else {
            let canvas = plain_canvas([0.0, 10.0], [-5.0, 5.0], |ctx| {
                grid(ctx);
                for (frame, level) in self.history() {
                    for c in (0..2).filter(|&c| !self.hidden[c]) {
                        polyline(ctx, self.time_points(&frame, c), rgb(COLORS[c], level));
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
        let axes_text = if self.solo { format!("{} against itself ¼ cycle later", ["A", "B"][self.channel]) } else { "X: A  Y: B".into() };
        let title = format!(" {axes_text}  ±{full} V{} ", if self.xy_auto { "" } else { "  manual, f for auto" });
        if self.screen.is_some() {
            if self.full {
                return area;
            }
            f.buffer_mut().set_stringn(area.x, area.y, title, area.width as usize, Style::new().gray());
            return area;
        }
        // Terminal cells are about twice as tall as they are wide.
        let h = area.height.min(area.width / 2);
        let w = h * 2;
        let square = Rect::new(area.x + (area.width - w) / 2, area.y + (area.height - h) / 2, w, h);
        let canvas = plain_canvas([-1.0, 1.0], [-1.0, 1.0], |ctx| {
            if !self.full {
                ctx.draw(&Points { coords: &axes(), color: Color::DarkGray });
                ctx.layer();
            }
            match self.frames.back() {
                Some(frame) if self.beam => {
                    let pts = self.xy_points(frame);
                    let head = self.beam_head();
                    // Dim parts first, because the last color drawn in a character wins.
                    let mut parts: Vec<_> = pts.windows(2).enumerate().map(|(i, p)| (beam_level(i, pts.len() - 1, head), p)).collect();
                    parts.sort_by(|a, b| a.0.total_cmp(&b.0));
                    for (level, p) in parts {
                        polyline(ctx, p.iter().copied(), rgb(XY_COLOR, level));
                    }
                }
                _ => {
                    for (frame, level) in self.history() {
                        polyline(ctx, self.xy_points(&frame).into_iter(), rgb(XY_COLOR, level));
                    }
                }
            }
        });
        let canvas = if self.full { canvas } else { canvas.block(plain_block(&title)) };
        f.render_widget(canvas, square);
        square
    }

    /// Draws the dials with pixels. The labels are text, drawn by `draw_meters`.
    fn paint_meters(&self, r: &mut Raster, pen: f32) {
        let (w, h) = (r.width as f64, r.height as f64);
        for (c, dial) in dials(w, h).iter().enumerate() {
            for (color, lines) in dial.face() {
                for l in lines {
                    r.polyline(&l.iter().map(|p| (p.0 as f32, p.1 as f32)).collect::<Vec<_>>(), pen, 1.0);
                }
                r.flush(color);
            }
            let hub = (dial.pivot.0 as f32, dial.pivot.1 as f32);
            let tip = dial.at(vu::place(self.needles[c].at), 0.97);
            r.line(hub, (tip.0 as f32, tip.1 as f32), pen * 1.3, 1.0);
            r.line(hub, hub, dial.radius as f32 * 0.05, 1.0);
            r.flush(COLORS[c]);
        }
    }

    fn draw_meters(&self, f: &mut ratatui::Frame, area: Rect) -> Rect {
        let inner = if self.screen.is_some() || self.full { area } else { Block::bordered().inner(area) };
        if inner.is_empty() {
            return Rect::default();
        }
        // Work in pixels in both modes, so that the dials stay round.
        let (cw, ch) = cell_pixels();
        let (w, h) = (inner.width as f64 * cw as f64, inner.height as f64 * ch as f64);
        let both = dials(w, h);
        if self.screen.is_none() {
            let canvas = plain_canvas([0.0, w], [0.0, h], |ctx| {
                let up = |p: &(f64, f64)| (p.0, h - p.1);
                for (c, dial) in both.iter().enumerate() {
                    for (color, lines) in dial.face() {
                        for l in lines {
                            polyline(ctx, l.iter().map(up), rgb(color, 1.0));
                        }
                    }
                    let needle = [dial.pivot, dial.at(vu::place(self.needles[c].at), 0.97)];
                    ctx.layer();
                    polyline(ctx, needle.iter().map(up), rgb(COLORS[c], 1.0));
                }
            });
            if self.full {
                f.render_widget(canvas, area);
            } else {
                f.render_widget(canvas.block(plain_block("")), area);
            }
        }
        let buf = f.buffer_mut();
        // Centres text on a pixel position, and drops whatever does not fit.
        let mut put = |(x, y): (f64, f64), text: &str, style: Style| {
            let left = (x / cw as f64 - text.chars().count() as f64 / 2.0).round();
            let row = (y / ch as f64 - 0.5).round();
            if left >= 0.0 && left + text.chars().count() as f64 <= inner.width as f64 && (0.0..inner.height as f64).contains(&row) {
                buf.set_string(inner.x + left as u16, inner.y + row as u16, text, style);
            }
        };
        for (c, dial) in both.iter().enumerate() {
            let wide = dial.radius > 14.0 * cw as f64;
            for m in vu::MARKS {
                // The marks crowd together at the bottom of small dials.
                if wide || [-20, -7, -3, 0, 3].contains(&m) {
                    let style = Style::new().fg(if m > 0 { rgb(RED, 1.0) } else { Color::Gray });
                    put(dial.at(vu::place(10f64.powf(m as f64 / 20.0)), 1.08 + 0.75 * ch as f64 / dial.radius), &format!("{}", m.abs()), style);
                }
            }
            let (x, y) = dial.pivot;
            let row = |n: f64| y + (n + 0.5) * ch as f64 + dial.radius * 0.05;
            let vu = vu::to_vu(self.needles[c].at);
            let reading = if vu < -40.0 { "  --  VU".into() } else { format!("{vu:+5.1} VU") };
            put((x, row(0.0)), &format!("{}  {reading}", ["A", "B"][c]), Style::new().fg(rgb(COLORS[c], 1.0)).bold());
            let lit = self.peaked[c].is_some_and(|t| t.elapsed() < PEAK_HOLD);
            put((x, row(1.0)), "● PEAK", if lit { Style::new().fg(rgb(RED, 1.0)).bold() } else { Style::new().dark_gray() });
        }
        inner
    }

    /// Sweep results as lines on a unit square, each with a color and a brightness.
    fn response_lines(&self) -> Vec<(Rgb, f32, Vec<(f64, f64)>)> {
        let span = response::SPANS[self.span];
        let mut out = Vec::new();
        // The older sweep goes underneath.
        for (points, level) in [(&self.response[1], 0.35), (&self.response[0], 1.0)] {
            let seen: Vec<&Point> = points.iter().filter(|p| (span.0 * 0.97..=span.1 * 1.03).contains(&p.hz)).collect();
            let mut phase: Vec<Vec<(f64, f64)>> = vec![Vec::new()];
            let mut last = None;
            for p in &seen {
                // Break the line where the phase wraps, or is too faint to know.
                if p.faint || last.is_some_and(|d: f64| (d - p.degrees).abs() > 180.0) {
                    phase.push(Vec::new());
                }
                last = Some(p.degrees);
                if !p.faint {
                    phase.last_mut().unwrap().push((hz_x(p.hz, span), phase_y(p.degrees)));
                }
            }
            out.extend(phase.into_iter().map(|l| (PHASE_COLOR, level, l)));
            out.push((XY_COLOR, level, seen.iter().map(|p| (hz_x(p.hz, span), gain_y(p.db))).collect()));
        }
        out
    }

    fn paint_response(&self, r: &mut Raster, pen: f32) {
        let (w, h) = (r.width as f32 - 1.0, r.height as f32 - 1.0);
        let at = |(x, y): (f64, f64)| (x as f32 * w, (1.0 - y as f32) * h);
        for (a, b, level) in response_grid(response::SPANS[self.span]) {
            r.rule(at(a), at(b), level);
        }
        r.flush(GRID_COLOR);
        r.rule(at((0.0, gain_y(0.0))), at((1.0, gain_y(0.0))), 1.0);
        r.flush(AXIS_COLOR);
        for (color, level, line) in self.response_lines() {
            let pts: Vec<_> = line.into_iter().map(at).collect();
            r.polyline(&pts, pen, level);
            // The newest point stands out while a sweep runs.
            if let (Some(&p), true, true) = (pts.last(), self.sweep.is_some(), color == XY_COLOR && level == 1.0) {
                r.line(p, p, pen * 3.0, 1.0);
            }
            r.flush(color);
        }
    }

    /// What the last sweep found, in one line.
    fn response_summary(&self) -> String {
        let (lo, hi) = response::SPANS[self.span];
        let mut text = format!(" B/A  {}Hz to {}Hz  {:.1} Vpp", si(lo, ""), si(hi, ""), self.sweep.map_or(self.generator.vpp, |s| s.vpp));
        if let Some(s) = &self.sweep {
            return text + &format!("  point {} of {} ", self.response[0].len() + 1, s.len());
        }
        if let Some(s) = response::shape(&self.response[0]) {
            text += &format!("  peak {:+.1} dB at {}Hz", s.peak.db, si(s.peak.hz, ""));
            let edges: Vec<String> = [s.below, s.above].into_iter().flatten().map(|f| format!("{}Hz", si(f, ""))).collect();
            if !edges.is_empty() {
                text += &format!("  3 dB below peak at {}", edges.join(" and "));
            }
        }
        text + " "
    }

    fn draw_response(&self, f: &mut ratatui::Frame, area: Rect) -> Rect {
        let span = response::SPANS[self.span];
        let inner = if self.screen.is_some() || self.full { area } else { Block::bordered().inner(area) };
        if inner.is_empty() {
            return Rect::default();
        }
        if self.screen.is_none() {
            let canvas = plain_canvas([0.0, 1.0], [0.0, 1.0], |ctx| {
                let mut dots = Vec::new();
                for (a, b, level) in response_grid(span) {
                    if level == 1.0 {
                        dots.extend((0..=60).map(|i| i as f64 / 60.0).map(|t| (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t)));
                    }
                }
                ctx.draw(&Points { coords: &dots, color: Color::Rgb(60, 60, 60) });
                ctx.layer();
                for (color, level, line) in self.response_lines() {
                    polyline(ctx, line.into_iter(), rgb(color, level));
                }
            });
            if self.full {
                f.render_widget(canvas, area);
            } else {
                f.render_widget(canvas.block(plain_block("")), area);
            }
        }
        let style = Style::new().gray();
        let row = |y: f64| inner.y + (((1.0 - y) * inner.height as f64) as u16).min(inner.height - 1);
        let buf = f.buffer_mut();
        for db in GAIN_LINES {
            buf.set_stringn(inner.x, row(gain_y(db)), format!("{db:+.0} dB"), inner.width as usize, style);
        }
        for d in [90.0, 0.0, -90.0] {
            buf.set_stringn(inner.x, row(phase_y(d)), format!("{d:+.0}°"), inner.width as usize, Style::new().fg(rgb(PHASE_COLOR, 0.8)));
        }
        for d in span.0.log10().ceil() as i32..=span.1.log10().floor() as i32 {
            let hz = 10f64.powi(d);
            let x = inner.x + (hz_x(hz, span) * inner.width as f64) as u16;
            let room = inner.right().saturating_sub(x) as usize;
            // The corner belongs to the decibels.
            if x > inner.x + 7 {
                buf.set_stringn(x, inner.bottom() - 1, format!("{}Hz", si(hz, "")), room, style);
            }
        }
        let left = inner.x + 8.min(inner.width - 1);
        buf.set_stringn(left, inner.y, self.response_summary(), (inner.right() - left) as usize, Style::new().white());
        if self.response[0].is_empty() && self.sweep.is_none() {
            let text = ["Patch the generator to input A and to the filter's input.", "Patch the filter's output to input B, then press enter."];
            for (i, t) in text.iter().enumerate() {
                let y = inner.y + 2 + i as u16;
                if y < inner.bottom() {
                    buf.set_stringn(left + 1, y, t, (inner.right() - left).saturating_sub(1) as usize, Style::new().white());
                }
            }
        }
        inner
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

/// The response plot runs from 0 to 1 each way, with the gain above the phase.
const GAIN: [f64; 2] = [-66.0, 30.0];
/// Steps of 12 dB, because filters are described in 12 or 24 dB per octave.
const GAIN_LINES: [f64; 8] = [-60.0, -48.0, -36.0, -24.0, -12.0, 0.0, 12.0, 24.0];
/// Height of the phase part, and where the gain part starts.
const PHASE_TOP: f64 = 0.3;
const GAIN_BOTTOM: f64 = 0.34;

fn gain_y(db: f64) -> f64 {
    GAIN_BOTTOM + ((db - GAIN[0]) / (GAIN[1] - GAIN[0])).clamp(0.0, 1.0) * (1.0 - GAIN_BOTTOM)
}

fn phase_y(degrees: f64) -> f64 {
    (degrees + 180.0) / 360.0 * PHASE_TOP
}

fn hz_x(hz: f64, span: (f64, f64)) -> f64 {
    ((hz / span.0).ln() / (span.1 / span.0).ln()).clamp(0.0, 1.0)
}

/// Lines from one point to another with a brightness, which is 1 for the main ones.
fn response_grid(span: (f64, f64)) -> Vec<((f64, f64), (f64, f64), f32)> {
    let mut out = Vec::new();
    for d in span.0.log10().floor() as i32..=span.1.log10().floor() as i32 {
        for m in 1..10 {
            let hz = m as f64 * 10f64.powi(d);
            if hz >= span.0 && hz <= span.1 {
                let (x, level) = (hz_x(hz, span), if m == 1 { 1.0 } else { 0.35 });
                out.push(((x, 0.0), (x, PHASE_TOP), level));
                out.push(((x, GAIN_BOTTOM), (x, 1.0), level));
            }
        }
    }
    out.extend(GAIN_LINES.map(|db| ((0.0, gain_y(db)), (1.0, gain_y(db)), 1.0)));
    out.extend([180.0, 90.0, 0.0, -90.0, -180.0].map(|d| ((0.0, phase_y(d)), (1.0, phase_y(d)), 1.0)));
    out
}

/// A needle meter's place in the picture, in pixels.
struct Dial {
    pivot: (f64, f64),
    radius: f64,
}

/// The two dials, side by side or one above the other, whichever makes them bigger.
fn dials(w: f64, h: f64) -> [Dial; 2] {
    let fit = |w: f64, h: f64| (w * 0.56).min(h * 0.66);
    let beside = fit(w / 2.0, h) >= fit(w, h / 2.0);
    let (cell_w, cell_h) = if beside { (w / 2.0, h) } else { (w, h / 2.0) };
    let radius = fit(cell_w, cell_h);
    [0.0, 1.0].map(|i| {
        let (left, top) = if beside { (i * cell_w, 0.0) } else { (0.0, i * cell_h) };
        // Room above for the numbers and below for the reading.
        Dial { pivot: (left + cell_w / 2.0, top + cell_h / 2.0 + radius * 0.45), radius }
    })
}

impl Dial {
    /// The point at a place on the scale, `reach` radii from the pivot.
    fn at(&self, place: f64, reach: f64) -> (f64, f64) {
        let (across, up) = vu::direction(place);
        (self.pivot.0 + across * self.radius * reach, self.pivot.1 - up * self.radius * reach)
    }

    /// The scale: the part up to 0 VU, then the red part.
    fn face(&self) -> [(Rgb, Vec<Vec<(f64, f64)>>); 2] {
        let zero = vu::place(1.0);
        let arc = |from: f64, to: f64, reach: f64| (0..=40).map(|i| self.at(from + (to - from) * i as f64 / 40.0, reach)).collect();
        let ticks = |hot: bool| {
            vu::MARKS.into_iter().filter(move |&m| (m > 0) == hot).map(|m| {
                let p = vu::place(10f64.powf(m as f64 / 20.0));
                vec![self.at(p, 1.0), self.at(p, 1.08)]
            })
        };
        let mut calm = vec![arc(0.0, zero, 1.0)];
        calm.extend(ticks(false));
        let mut hot = vec![arc(zero, 1.0, 1.0), arc(zero, 1.0, 1.02)];
        hot.extend(ticks(true));
        [((190, 198, 210), calm), (RED, hot)]
    }
}

/// Maps X-Y coordinates from -1 to 1 onto a true square in the middle of a `w` by `h` picture,
/// whatever shape the cells are.
fn xy_mapper(w: f32, h: f32) -> impl Fn((f64, f64)) -> (f32, f32) + Copy {
    let side = w.min(h);
    move |(x, y)| (w / 2.0 + x as f32 * side / 2.0, h / 2.0 - y as f32 * side / 2.0)
}

/// The time view's graticule and trigger line, which stay the same from one repaint to the next.
fn time_grid(r: &mut Raster) {
    let (w, h) = (r.width as f32 - 1.0, r.height as f32 - 1.0);
    let at = |(x, y): (f64, f64)| (x as f32 / 10.0 * w, (5.0 - y as f32) / 10.0 * h);
    for d in 0..=10 {
        r.rule(at((d as f64, -5.0)), at((d as f64, 5.0)), 1.0);
        r.rule(at((0.0, d as f64 - 5.0)), at((10.0, d as f64 - 5.0)), 1.0);
    }
    r.flush(GRID_COLOR);
    r.rule(at((TRIGGER_POS * 10.0, -5.0)), at((TRIGGER_POS * 10.0, 5.0)), 1.0);
    r.flush(AXIS_COLOR);
}

/// The X-Y view's graticule and axes. Full screen has none.
fn xy_grid(r: &mut Raster, full: bool) {
    if full {
        return;
    }
    let at = xy_mapper(r.width as f32 - 1.0, r.height as f32 - 1.0);
    for d in -4..=4 {
        let d = d as f64 / 4.0;
        r.rule(at((d, -1.0)), at((d, 1.0)), 1.0);
        r.rule(at((-1.0, d)), at((1.0, d)), 1.0);
    }
    r.flush(GRID_COLOR);
    r.rule(at((0.0, -1.0)), at((0.0, 1.0)), 1.0);
    r.rule(at((-1.0, 0.0)), at((1.0, 0.0)), 1.0);
    r.flush(AXIS_COLOR);
}

/// Whether a fading picture needs repainting: once `wait` has passed since the last paint
/// ended, and once more when the last old trace has gone, so no dim ghost is left on screen.
fn glow_repaint_due(was_glowing: bool, glowing: bool, since_last: Duration, wait: Duration) -> bool {
    (glowing && since_last >= wait) || (was_glowing && !glowing)
}

/// Whether a view's picture changes every repaint, so it is drawn smaller to keep up.
fn moving_picture(view: View, beam: bool, fading: bool) -> bool {
    match view {
        View::Meters => true,
        View::Xy => beam || fading,
        View::Time => fading,
        _ => false,
    }
}

/// Brightness of a trace segment `len_px` long, like a beam that is dimmer where it moves fast.
/// Fast edges never drop below 0.35, so they stay visible.
fn speed_level(len_px: f32, pen: f32) -> f32 {
    let slow = 2.0 * pen;
    if len_px <= slow { 1.0 } else { (slow / len_px).powf(0.25).max(0.35) }
}

/// Brightness of a capture `age` old, like phosphor: a quick drop from full brightness
/// to a dim afterglow, which lingers and reaches nothing at `glow`.
fn glow_level(age: Duration, glow: Duration) -> f32 {
    let t = age.as_secs_f32() / glow.as_secs_f32();
    if t >= 1.0 {
        return 0.0;
    }
    0.6 * (-t / 0.06).exp() + 0.4 * (1.0 - t).powf(1.5)
}

/// Like `glow_level`, but the newest capture stays lit until another replaces it.
fn history_level(newest: bool, age: Duration, glow: Duration) -> f32 {
    if newest { 1.0 } else { glow_level(age, glow) }
}

/// Brightness of each capture, oldest first. A capture starts fading when the next one
/// replaces it, so nothing jumps, and the newest stays lit.
fn glow_levels(arrived: &VecDeque<Instant>, now: Instant, glow: Duration) -> Vec<f32> {
    let last = arrived.len().saturating_sub(1);
    (0..arrived.len())
        .map(|i| if i == last { 1.0 } else { history_level(false, now.saturating_duration_since(arrived[i + 1]), glow) })
        .collect()
}

/// `older` slid a fraction `t` of the way towards `newer`: each channel with a known
/// frequency moves by that fraction of its drift between the two captures, guided by `slips`
/// where known. The samples are all from `older`; only where they sit in time is worked out.
/// What the frequencies say about one channel's move between captures: moves of whole
/// `step`s don't change the picture, and the rest should come near `expected` samples.
#[derive(Clone, Copy, Debug)]
struct Slip {
    step: f64,
    expected: f64,
}

fn between(older: &Frame, newer: &Frame, freqs: [Option<f64>; 2], slips: [Option<Slip>; 2], t: f64) -> Frame {
    let mut out = older.clone();
    for c in 0..2 {
        let Some(freq) = freqs[c] else { continue };
        let period = older.settings.rate() / freq;
        if !(period.is_finite() && period > 2.0) {
            continue;
        }
        let phases = (
            dsp::crossing_phase(&older.volts[c], older.trigger, period),
            dsp::crossing_phase(&newer.volts[c], newer.trigger, period),
        );
        if let (Some(from), Some(to)) = phases {
            let drift = match slips[c] {
                Some(s) => dsp::unwrap_drift(from, to, s.step, s.expected),
                None => dsp::wrap_half(to - from, period),
            };
            out.volts[c] = dsp::shift_periodic(&older.volts[c], t * drift, period);
        }
    }
    out
}

/// How each channel should move between two triggered captures `gap` seconds apart.
/// Against the trigger channel, a channel near a `p:q` ratio slips at its distance from that
/// ratio in hertz, and its wave crosses the trigger later as it falls behind. In the X-Y view
/// a move of a `q`th of its period only starts the same figure from another point, so those
/// moves are left out; the time view shows where the wave really is, so it keeps them.
fn slips(freqs: [Option<f64>; 2], trigger: Option<usize>, rate: f64, gap: f64, xy: bool) -> [Option<Slip>; 2] {
    let Some(t) = trigger else { return [None; 2] };
    let Some(ft) = freqs[t] else { return [None; 2] };
    [0, 1].map(|c| {
        let fc = freqs[c]?;
        let period = rate / fc;
        if c == t {
            return Some(Slip { step: period, expected: 0.0 });
        }
        let (p, q, _) = dsp::ratio(ft, fc);
        let slip_hz = fc - ft * p as f64 / q as f64;
        let step = if xy { period / q as f64 } else { period };
        Some(Slip { step, expected: -slip_hz * gap * period })
    })
}

/// Whether any channel is expected to move more than a whole step of its picture between
/// captures. Then the captures can't show how it got there, so sliding would only guess.
fn too_fast(slips: &[Option<Slip>; 2]) -> bool {
    slips.iter().flatten().any(|s| s.expected.abs() > s.step)
}

/// How many of `times` fall within the second before `now`.
fn recent_rate(times: &VecDeque<Instant>, now: Instant) -> f64 {
    times.iter().filter(|&&t| now.saturating_duration_since(t) < Duration::from_secs(1)).count() as f64
}

/// A glow time for the status line: 0.2, 0.5, 1, 2 or 5.
fn glow_text(d: Duration) -> String {
    let s = d.as_secs_f32();
    if s < 1.0 { format!("{s:.1}") } else { format!("{s:.0}") }
}

/// Brightness of part `i` of `n` when the beam is at `head`. It fades over most of a lap,
/// down to a faint outline of the whole figure.
fn beam_level(i: usize, n: usize, head: f64) -> f32 {
    let behind = (head - i as f64 / n.max(1) as f64).rem_euclid(1.0);
    ((1.0 - behind / 0.7).max(0.0).powi(2) as f32).max(0.1)
}

/// Each sample paired with the voltage `delay` samples later. Ends early rather than run
/// off the end of the capture, and moves `start` back if that saves the figure.
fn delayed(v: &[f32], delay: f64, start: usize, count: usize) -> Vec<(f32, f32)> {
    let last = v.len().saturating_sub(delay.ceil() as usize + 1);
    let count = count.min(last);
    let start = start.min(last - count);
    let (whole, part) = (delay as usize, delay.fract() as f32);
    (start..start + count)
        .map(|i| {
            let (a, b) = (v[i + whole], v[(i + whole + 1).min(v.len() - 1)]);
            (v[i], a + (b - a) * part)
        })
        .collect()
}

/// True past the top of the level meter, or when the input range clips.
fn over(m: &Measure, clipped: bool) -> bool {
    clipped || (m.max.max(-m.min) as f64) > METER_VOLTS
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
    let on = Style::new().fg(if over(m, clipped) { Color::Red } else { rgb(color, 1.0) });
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

    /// Passes everything to the simulator, keeping a copy of what was sent.
    struct Tap {
        fake: crate::fake::Fake,
        sent: std::sync::Arc<std::sync::Mutex<Vec<u8>>>,
        /// Swallow level commands, as if the generator was not patched in.
        unplugged: bool,
    }

    impl std::io::Write for Tap {
        fn write(&mut self, data: &[u8]) -> std::io::Result<usize> {
            self.sent.lock().unwrap().extend(data);
            if self.unplugged && data.starts_with(b"W A") {
                return Ok(data.len());
            }
            self.fake.write(data)
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    impl std::io::Read for Tap {
        fn read(&mut self, out: &mut [u8]) -> std::io::Result<usize> {
            self.fake.read(out)
        }
    }

    /// Runs the worker with some requests until `done`, then quits. Returns the commands sent.
    fn drive(unplugged: bool, asks: Vec<Control>, mut done: impl FnMut(Update) -> bool) -> Vec<String> {
        let sent = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
        let tap = Tap { fake: crate::fake::Fake::new(), sent: sent.clone(), unplugged };
        let dev = Device::open(Box::new(tap), Duration::ZERO).unwrap();
        let (ctl, ctl_rx) = channel();
        let (tx, rx) = channel();
        let handle = std::thread::spawn(move || worker(dev, ctl_rx, tx));
        asks.into_iter().for_each(|a| ctl.send(a).unwrap());
        while !done(rx.recv_timeout(Duration::from_secs(20)).expect("worker went quiet")) {}
        ctl.send(Control::Quit).unwrap();
        handle.join().unwrap();
        let bytes = sent.lock().unwrap().clone();
        String::from_utf8(bytes).unwrap().lines().map(String::from).collect()
    }

    #[test]
    fn the_generator_is_left_alone_until_used_and_silent_after_quitting() {
        let sent = drive(false, vec![], |u| matches!(u, Update::Frame(_)));
        assert!(!sent.iter().any(|c| c.starts_with('W')));
        let g = Generator { on: true, ..Default::default() };
        let sent = drive(false, vec![Control::Generate(g)], |u| matches!(u, Update::Frame(f) if f.volts[0][0].abs() < 3.1));
        assert!(sent.iter().any(|c| c == "W A 255"));
        assert_eq!(sent.iter().rfind(|c| c.starts_with("W A")).unwrap(), "W A 0");
    }

    #[test]
    fn a_sweep_reports_every_point_then_goes_quiet() {
        let plan = Plan { id: 7, span: (1000.0, 2000.0), vpp: 6.0 };
        let mut points = 0;
        let sent = drive(false, vec![Control::Sweep(Some(plan))], |u| match u {
            Update::Point(7, _) => {
                points += 1;
                false
            }
            Update::Swept(7, failed) => {
                assert_eq!(failed, None);
                true
            }
            _ => false,
        });
        assert_eq!(points, plan.len());
        assert_eq!(sent.iter().rfind(|c| c.starts_with("W A")).unwrap(), "W A 0");
    }

    #[test]
    fn a_sweep_stops_when_input_a_hears_nothing() {
        let plan = Plan { id: 1, span: (1000.0, 2000.0), vpp: 6.0 };
        drive(true, vec![Control::Sweep(Some(plan))], |u| match u {
            Update::Point(..) => panic!("measured without a generator"),
            Update::Swept(1, failed) => failed.is_some(),
            _ => false,
        });
    }

    #[test]
    fn a_delayed_sine_draws_a_circle() {
        let period = 397.3;
        let v: Vec<f32> = (0..DEPTH).map(|i| 5.0 * (std::f32::consts::TAU * i as f32 / period).sin()).collect();
        let pts = delayed(&v, period as f64 / 4.0, 396, 399);
        assert_eq!(pts.len(), 399);
        assert!(pts.iter().all(|p| (p.0.hypot(p.1) - 5.0).abs() < 0.01));
        let gap = (pts[0].0 - pts[398].0).hypot(pts[0].1 - pts[398].1);
        assert!(gap < 0.1, "{gap}");
        // Nothing here may run off the end.
        for (delay, start, count) in [(0.0, 0, DEPTH), (900.5, 1000, 500), (5000.0, 3, 7), (32.0, 0, usize::MAX)] {
            delayed(&v, delay, start, count);
        }
    }

    #[test]
    fn the_beam_is_brightest_at_its_head_and_fades_behind() {
        assert!(beam_level(50, 100, 0.5) > 0.99);
        assert!(beam_level(40, 100, 0.5) > beam_level(20, 100, 0.5));
        assert_eq!(beam_level(55, 100, 0.5), 0.1);
        // The tail carries on across the join.
        assert!(beam_level(99, 100, 0.0) > 0.9);
    }

    #[test]
    fn dials_stay_inside_the_picture() {
        for (w, h) in [(1600.0, 500.0), (400.0, 900.0), (800.0, 800.0)] {
            for d in dials(w, h) {
                for p in (0..=10).map(|i| d.at(i as f64 / 10.0, 1.08)).chain([d.pivot]) {
                    assert!((0.0..=w).contains(&p.0) && (0.0..=h).contains(&p.1), "{w}x{h} {p:?}");
                }
            }
        }
    }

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

    #[test]
    fn a_new_capture_is_bright_and_fades_to_nothing_at_the_glow_time() {
        let g = Duration::from_secs(1);
        assert_eq!(glow_level(Duration::ZERO, g), 1.0);
        let mid = glow_level(Duration::from_millis(500), g);
        assert!(mid > 0.0 && mid < 1.0);
        assert!(glow_level(Duration::from_millis(900), g) < mid);
        assert_eq!(glow_level(g, g), 0.0);
        assert_eq!(glow_level(Duration::from_secs(3), g), 0.0);
    }

    #[test]
    fn glow_steps_match_the_design() {
        assert_eq!(GLOW.map(|d| d.as_millis()), [200, 500, 1000, 2000, 5000]);
    }

    #[test]
    fn the_newest_capture_never_fades() {
        assert_eq!(history_level(true, Duration::from_secs(10), GLOW[0]), 1.0);
        assert_eq!(history_level(false, Duration::from_secs(10), GLOW[0]), 0.0);
    }

    #[test]
    fn slow_segments_are_bright_and_fast_ones_dim_but_visible() {
        let pen = 1.0;
        assert_eq!(speed_level(0.0, pen), 1.0);
        assert_eq!(speed_level(pen * 2.0, pen), 1.0);
        let fast = speed_level(500.0, pen);
        assert!(fast >= 0.35 && fast < 0.5);
        assert!(speed_level(20.0, pen) > fast);
    }

    #[test]
    fn the_pacer_backs_off_when_paints_are_slow_and_recovers() {
        let mut p = Pacer::new();
        assert_eq!(p.period, FAST);
        for _ in 0..50 {
            p.after_paint(Duration::from_millis(40));
        }
        assert!(p.period >= Duration::from_millis(40) && p.period <= SLOW_FLOOR);
        for _ in 0..50 {
            p.after_paint(Duration::from_secs(1));
        }
        assert_eq!(p.period, SLOW_FLOOR);
        for _ in 0..200 {
            p.after_paint(Duration::from_millis(2));
        }
        assert_eq!(p.period, FAST);
    }

    #[test]
    fn a_capture_starts_fading_when_the_next_one_replaces_it() {
        let t0 = Instant::now();
        let arrived: VecDeque<_> = [t0, t0 + Duration::from_millis(180)].into();
        let glow = GLOW[1];
        // Just after the second capture lands, the first is still at full brightness.
        assert_eq!(glow_levels(&arrived, t0 + Duration::from_millis(180), glow), [1.0, 1.0]);
        let later = glow_levels(&arrived, t0 + Duration::from_millis(430), glow);
        assert!(later[0] > 0.0 && later[0] < 1.0);
        assert_eq!(later[1], 1.0);
        assert_eq!(glow_levels(&arrived, t0 + Duration::from_secs(5), glow), [0.0, 1.0]);
    }

    #[test]
    fn fading_traces_count_as_moving_pictures() {
        assert!(moving_picture(View::Time, false, true));
        assert!(moving_picture(View::Xy, false, true));
        assert!(!moving_picture(View::Time, false, false));
        assert!(!moving_picture(View::Spectrum, false, true));
        assert!(moving_picture(View::Meters, false, false));
        assert!(moving_picture(View::Xy, true, false));
    }

    #[test]
    fn the_picture_is_repainted_once_more_when_the_fade_ends() {
        let (period, soon, late) = (FAST, Duration::from_millis(5), Duration::from_millis(20));
        assert!(glow_repaint_due(true, true, late, period));
        assert!(!glow_repaint_due(true, true, soon, period));
        // The last old trace just went out: paint once more so no ghost stays on screen.
        assert!(glow_repaint_due(true, false, soon, period));
        assert!(!glow_repaint_due(false, false, late, period));
    }

    #[test]
    fn the_pacer_always_leaves_a_pause_between_paints() {
        let mut p = Pacer::new();
        p.after_paint(Duration::from_millis(4));
        assert_eq!(p.wait(), FAST - Duration::from_millis(4));
        // A terminal slower than the floor still gets a quarter of each paint to itself.
        p.after_paint(Duration::from_millis(400));
        assert_eq!(p.period, SLOW_FLOOR);
        assert_eq!(p.wait(), Duration::from_millis(100));
    }

    #[test]
    fn the_paint_rate_counts_paints_in_the_last_second() {
        let now = Instant::now();
        let times: VecDeque<_> = (0..50).map(|i| now - Duration::from_millis(i * 25)).collect();
        // 40 of the 50 paints fall within the last second.
        assert_eq!(recent_rate(&times, now), 40.0);
        assert_eq!(recent_rate(&VecDeque::new(), now), 0.0);
    }

    /// A capture of two sines, A with a 40-sample period and B with 30, B delayed by `b_delay`.
    fn capture(b_delay: f64) -> Frame {
        let wave = |period: f64, delay: f64| -> Vec<f32> {
            (0..DEPTH).map(|i| ((i as f64 - delay) * std::f64::consts::TAU / period).sin() as f32 * 4.0).collect()
        };
        Frame {
            volts: [wave(40.0, 0.0), wave(30.0, b_delay)],
            clipped: [false; 2],
            settings: Settings::default(),
            trigger: 100.0,
            triggered: true,
        }
    }

    #[test]
    fn an_in_between_frame_slides_from_one_capture_towards_the_next() {
        let (older, newer) = (capture(0.0), capture(6.0));
        let rate = older.settings.rate();
        let freqs = [Some(rate / 40.0), Some(rate / 30.0)];
        let phase = |f: &Frame| dsp::crossing_phase(&f.volts[1], f.trigger, 30.0).unwrap();
        let at = |t: f64| phase(&between(&older, &newer, freqs, [None; 2], t));
        assert!((at(0.0) - phase(&older)).abs() < 0.1);
        assert!((at(1.0) - phase(&newer)).abs() < 0.1);
        assert!((at(0.5) - (phase(&older) + 3.0)).abs() < 0.1);
        // A doesn't drift, so it stays put.
        assert_eq!(between(&older, &newer, freqs, [None; 2], 0.5).volts[0].len(), DEPTH);
        let a_phase = dsp::crossing_phase(&between(&older, &newer, freqs, [None; 2], 0.5).volts[0], 100.0, 40.0).unwrap();
        assert!((a_phase - dsp::crossing_phase(&older.volts[0], 100.0, 40.0).unwrap()).abs() < 0.1);
    }

    #[test]
    fn a_channel_without_a_frequency_is_not_moved() {
        let (older, newer) = (capture(0.0), capture(6.0));
        assert_eq!(between(&older, &newer, [None, None], [None; 2], 0.5).volts, older.volts);
    }

    #[test]
    fn a_fast_slip_slides_the_way_the_frequencies_say() {
        // B slips back 0.54 of its 30-sample period between captures, which looks the same as
        // moving forward 0.46 unless the expected slip decides.
        let (older, newer) = (capture(0.0), capture(-16.2));
        let rate = older.settings.rate();
        let freqs = [Some(rate / 40.0), Some(rate / 30.0)];
        let phase = |f: &Frame| dsp::crossing_phase(&f.volts[1], f.trigger, 30.0).unwrap();
        let halfway = phase(&between(&older, &newer, freqs, [Some(Slip { step: 40.0, expected: 0.0 }), Some(Slip { step: 30.0, expected: -16.0 })], 0.5));
        let want = (phase(&older) - 8.1).rem_euclid(30.0);
        assert!((halfway - want).abs() < 0.2, "{halfway} against {want}");
    }

    #[test]
    fn a_flat_fifth_of_a_four_to_five_pair_slips_later_by_the_figure_step() {
        let rate = 39062.5;
        let (fa, fb) = (349.38, 277.14);
        let pb = rate / fb;
        let [a, b] = slips([Some(fa), Some(fb)], Some(0), rate, 0.227, true);
        let (a, b) = (a.unwrap(), b.unwrap());
        assert_eq!(a.expected, 0.0);
        // B runs 2.36 Hz slow of 4:5, so it crosses later each time, by 0.54 of its period.
        assert!((b.expected / pb - 0.536).abs() < 0.01, "{}", b.expected / pb);
        // In X-Y, a fifth of B's period only restarts the same figure.
        assert!((b.step - pb / 5.0).abs() < 1e-9);
        let [_, b_time] = slips([Some(fa), Some(fb)], Some(0), rate, 0.227, false);
        assert!((b_time.unwrap().step - pb).abs() < 1e-9);
        assert!(slips([Some(fa), Some(fb)], None, rate, 0.227, true).iter().all(Option::is_none));
    }

    #[test]
    fn sliding_stops_when_the_figure_changes_more_than_once_between_captures() {
        let slow = Slip { step: 28.0, expected: 9.0 };
        let fast = Slip { step: 28.0, expected: -75.0 };
        assert!(!too_fast(&[Some(Slip { step: 140.0, expected: 0.0 }), Some(slow)]));
        assert!(too_fast(&[Some(Slip { step: 140.0, expected: 0.0 }), Some(fast)]));
        assert!(!too_fast(&[None, None]));
    }

    #[test]
    fn the_glow_drops_fast_then_lingers_like_phosphor() {
        let g = Duration::from_secs(1);
        let at = |ms: u64| glow_level(Duration::from_millis(ms), g);
        // A sharp drop from the bright spot...
        assert!(at(100) < 0.6, "{}", at(100));
        // ...then a long, dim tail that is still there halfway and near the end.
        assert!(at(500) > 0.1, "{}", at(500));
        assert!(at(750) > 0.03, "{}", at(750));
        let levels: Vec<f32> = (0..=20).map(|i| at(i * 50)).collect();
        assert!(levels.windows(2).all(|w| w[1] < w[0]), "{levels:?}");
        assert_eq!(at(1000), 0.0);
    }
}
