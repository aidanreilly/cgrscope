mod device;
mod dsp;
mod fake;
mod generator;
mod gfx;
mod protocol;
mod response;
mod tuner;
mod ui;
mod vu;

use anyhow::Result;
use clap::{Parser, ValueEnum};
use device::{Device, Settings};
use std::time::{Duration, Instant};

/// How the plots are drawn.
#[derive(Clone, Copy, PartialEq, ValueEnum)]
pub enum Graphics {
    /// Use pixels if the terminal supports them.
    Auto,
    /// Pixels, through the Kitty graphics protocol.
    Kitty,
    /// Dots made of text characters. Works everywhere.
    Text,
}

/// Terminal oscilloscope for the Syscomp CircuitGear CGR-101.
#[derive(Parser)]
#[command(version)]
struct Args {
    /// Serial port, such as /dev/ttyUSB0. Found automatically if omitted.
    #[arg(short, long)]
    port: Option<String>,
    /// Use simulated hardware.
    #[arg(long)]
    demo: bool,
    /// Use a simulated oscillator that steps through six octaves, to try the tuner view.
    #[arg(long)]
    demo_vco: bool,
    /// Identify the instrument, take one capture, print the result and exit.
    #[arg(long)]
    probe: bool,
    /// Start in the X-Y view.
    #[arg(long)]
    xy: bool,
    /// Start in the tuner view.
    #[arg(long, conflicts_with = "xy")]
    tune: bool,
    /// How to draw the plots.
    #[arg(long, value_enum, default_value_t = Graphics::Auto)]
    graphics: Graphics,
    /// Input frequencies for the simulated hardware, such as 551,1084.
    #[arg(long, value_delimiter = ',', requires = "demo", hide = true)]
    demo_hz: Vec<f64>,
    /// Pause after each command, in milliseconds. Raise this if captures fail.
    #[arg(long, default_value_t = 2)]
    pace: u64,
}

fn main() -> Result<()> {
    let args = Args::parse();
    let pace = Duration::from_millis(args.pace);
    let (name, mut dev) = if args.demo || args.demo_vco {
        let fake = match args.demo_hz[..] {
            _ if args.demo_vco => fake::Fake::vco(),
            [a, b] => fake::Fake::pair(a, b),
            _ => fake::Fake::new(),
        };
        ("demo".to_string(), Device::open(Box::new(fake), pace)?)
    } else {
        device::connect(args.port.as_deref(), pace)?
    };
    if args.probe {
        return probe(&name, &mut dev);
    }
    let view = if args.xy {
        ui::View::Xy
    } else if args.tune {
        ui::View::Tuner
    } else {
        ui::View::Time
    };
    ui::run(name, dev, view, args.graphics)
}

fn probe(name: &str, dev: &mut Device) -> Result<()> {
    println!("port      {name}\nidentity  {}", dev.ident);
    println!("offsets   A high/low {:?}, B high/low {:?} counts", dev.offsets().0[0], dev.offsets().0[1]);
    if let Some(ms) = device::latency_timer_ms(name) {
        println!("latency   {ms} ms USB latency timer{}", if ms > 1 { ", so each capture waits longer" } else { "" });
    }
    let s = Settings::default();
    let start = Instant::now();
    let frame = dev.capture(&s, &mut || false)?.expect("probe is never interrupted");
    println!(
        "capture   {} samples per channel at {:.0} S/s in {} ms, {}",
        frame.volts[0].len(),
        s.rate(),
        start.elapsed().as_millis(),
        if frame.triggered { "triggered" } else { "free-running" }
    );
    for (c, (label, v)) in ["A", "B"].iter().zip(&frame.volts).enumerate() {
        let m = dsp::measure(v, s.rate(), s.range(c).step());
        let f = m.freq.map_or("no frequency".into(), |f| format!("{f:.2} Hz"));
        let mean = m.mean.map_or("--".into(), |v| format!("{v:+.2} V"));
        println!("input {label}   {:+.2} V to {:+.2} V, mean {mean}, {f}", m.min, m.max);
    }
    Ok(())
}
