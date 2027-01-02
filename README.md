# cgrscope

`cgrscope` is a terminal oscilloscope for the Syscomp CircuitGear CGR-101, written in Rust and aimed at modular synth signals.

It talks to the hardware through the `ftdi_sio` driver that ships with the Linux kernel, so there's no vendor driver to install.

The driver follows the command reference in the Syscomp manual.

You can use `cgrscope` to do the following:

* View two inputs over time, with triggering and single shot capture.
* Draw Lissajous figures from two oscillators, or from one.
* Check the spectrum of a signal.
* Tune oscillators and calibrate their 1V/oct tracking.
* Watch levels on needle meters.
* Play test signals with the built-in generator.
* Plot the frequency response of a filter.

<img width="700" alt="image" src="https://github.com/user-attachments/assets/8e2f4f1e-ab6f-4a59-8b97-126f58192289" />


## Terminals

The plots are drawn as real pixels in any terminal that supports the Kitty graphics protocol, for example Kitty or Ghostty. `cgrscope` asks the terminal at startup and falls back to dots made of text characters if it says no. The fallback works everywhere but looks much coarser.

If the plots look dotted in a terminal that supports graphics, check that you're not running inside `tmux` or `screen`. You can also force either mode with `--graphics kitty` or `--graphics text`.

## Install

Both ways below install the `cgrscope` command to `~/.local/bin`, and add a cgrscope app with a scope icon to your desktop's app list. The app opens the scope in your default terminal.

To install somewhere else, set `PREFIX`, for example `sudo env PREFIX=/usr/local ./install.sh`.

### From a release

Download and unpack the latest Linux x86_64 build from the [releases page](https://github.com/aidanreilly/cgrscope/releases), then run the install script. For 0.0.13:

```
curl -LO https://github.com/aidanreilly/cgrscope/releases/download/0.0.13/cgrscope-0.0.13-x86_64-linux.tar.gz
tar xzf cgrscope-0.0.13-x86_64-linux.tar.gz
cd cgrscope-0.0.13-x86_64-linux
./install.sh
```

Each release also has a `.sha256` file. To check the download, put it next to the archive and run `sha256sum -c cgrscope-0.0.13-x86_64-linux.tar.gz.sha256`.

### From source

You need a Rust toolchain, from [rustup](https://rustup.rs) or your distribution. Clone the repository and run the install script, which builds a release binary first:

```
git clone https://github.com/aidanreilly/cgrscope.git
cd cgrscope
./install.sh
```

To build without installing, run `cargo build --release`. The binary is `target/release/cgrscope`.

### Uninstall

Run `./uninstall.sh` from the release folder or the source tree, with the same `PREFIX` if you set one.

## Getting started

Try it without any hardware:

```
cgrscope --demo --xy
```

The `--demo` option also simulates the signal generator, patched through a resonant low pass filter at 1 kHz.

Plug in the CGR-101 and check that it answers:

```
cgrscope --probe
```

This prints the identity string, the calibration offsets, and one capture from each input. If you get a permission error, add yourself to the group that owns the port, for example:

```
sudo usermod -aG dialout $USER
```

Log out and back in for that to take effect. On Arch the group is `uucp`.

Then start the scope:

```
cgrscope
```

If captures fail, try a longer pause between commands, for example `--pace 100`.

## Keys

These keys work in the time view. Some of them do something else in the other views, and those are covered in the sections below.

| Key | Action |
|---|---|
| `?` | Show or hide the full list of keys |
| `tab` | Go to the next view |
| `1` `2` `3` | Time, X-Y and spectrum views |
| `4` `5` `6` | Tuner, needle meter and filter response views |
| `g` | Open the signal generator panel |
| `z` | Full screen: show only the picture. Press `z` or `esc` to go back |
| `←` `→` | Timebase |
| `↑` `↓` | Volts per division for the selected channel, or the overall scale in the X-Y view |
| `a` `b` | Select a channel |
| `h` | Hide or show the selected channel |
| `j` `k` | Move the trace down or up |
| `[` `]` `0` | Trigger level down, up, or back to 0 V |
| `t` `e` `m` | Trigger source, edge, and auto or normal mode |
| `s` | Single shot: wait for one trigger, then stop |
| `f` | Fit the signal to the screen, with each input in its own half. In the X-Y view, go back to automatic scale and timebase |
| `p` | Glow time in the time view, from 0.2 to 5 seconds |
| `v` | In the X-Y view, show a spot moving round the figure |
| `d` | In the X-Y view, draw a figure from the selected input alone |
| `space` | Stop or run |
| `w` | Save the last capture to a CSV file in the current directory |
| `q` | Quit |

## Single shot

Use this to catch an envelope or a trigger. Set the trigger level a little above the resting voltage, for example 1 V for an envelope that starts at 0 V, then press `s`. The top line shows ARMED until the signal crosses the level, then the capture stays on screen. Press `s` to arm it again, or `space` to go back to running.

You can still change the timebase and volts per division while stopped, which rescales the capture on screen.

## Lissajous figures

Patch one oscillator to input A and another to input B, then press `2`. The bottom line shows the nearest whole-number ratio and how many cents you are away from it. Tune until the figure stops turning. The figure runs one capture behind and morphs smoothly from each capture to the next, by the smallest change. When the two oscillators are far from a whole-number ratio, the real figure changes faster than the scope can capture, so the morph is smoother and slower than reality.

The X-Y view picks its own scale and timebase, and draws about one closed figure from each capture. This keeps the lines crisp when the oscillators are slightly out of tune, because the figure has no time to turn while it's being drawn. Press `←` or `→` to set the timebase by hand and draw the whole capture, or `f` to go back to automatic.

Press `z` to fill the window with the figure and hide everything else, including the grid.

Press `v` for a bright spot that goes round the figure with a fading tail. This is a slowed-down replay of the latest capture, and takes 1.5 seconds a lap.

Press `d` to draw a figure from one oscillator. It plots the selected input against itself a quarter of a cycle later, so a sine makes a circle and other waves make their own shapes. Press `a` or `b` to choose the input.

## Spectrum

Press `3` to see how much of each frequency is in the signal. The scale is in dBV, where 0 dBV is a sine with a 1 V peak. For example, a 10 V peak to peak sine reads +14 dBV.

The timebase sets the range. The spectrum stops at half the sample rate, for example 19.5 kHz at 2 ms/div. Press `←` to see higher frequencies, or `→` to separate low ones that are close together. Press `h` to hide the selected channel.

## Needle meters

Press `5` for a pair of VU meters. 0 VU is a 10 V peak to peak sine, and the needles take 300 ms to settle like the real thing. They ignore any DC offset, so use the level meters below for control voltages. The peak lamp lights for a second when the signal goes past 10 V or clips the input range.

The instrument sends about 5 captures per second, so the needles can miss a very short hit.

## Signal generator

Press `g` to open the generator panel at the bottom of the screen. While it's open, the keys work the generator:

| Key | Action |
|---|---|
| `space` | Output on or off |
| `w` | Sine, triangle, saw, square or noise |
| `←` `→` | Down or up a semitone |
| `[` `]` | Down or up an octave |
| `0` to `9`, `.` | Type a frequency, then press `enter` for Hz or `k` for kHz |
| `↑` `↓` | Level, in steps of 0.5 V peak to peak |
| `g` | Close the panel. The output keeps playing |

The frequency goes from 0.1 Hz to 2 MHz. The output reaches 6 V peak to peak at most, through 150 ohms, so it's quieter than most oscillators. It turns off when you quit, and `cgrscope` sends nothing to the generator until you use it. If the program is killed or the cable is pulled, the instrument might keep playing until you unplug it.

## Filter response

Press `6` to plot how a filter, or anything else with an input and an output, changes the level and phase of a sine at each frequency.

1. Patch the generator output to input A and to the filter's audio input, with a mult or a stackable cable.
2. Patch the filter's output to input B.
3. Press `enter`. A sweep from 20 Hz to 20 kHz takes about 20 seconds.

The green line is the gain from input A to input B, and the purple line is the phase. The top line shows the peak and the frequencies where the response is 3 dB below it. For a low pass filter without resonance, that's the cutoff. With resonance, it's measured from the top of the resonant peak instead.

Sweep again after turning a knob, and the last sweep stays on screen, dimmed, to compare with.

| Key | Action |
|---|---|
| `enter` | Start or stop a sweep |
| `←` `→` | Frequency range, from 2 Hz up to 1 MHz in five overlapping choices |
| `x` | Clear both sweeps |
| `w` | Save the sweep to a CSV file |

The sweep uses the level set in the generator panel. Turn it down if the filter distorts. Input B can't resolve much below -50 dB at full level, so a steep filter's slope ends there. The phase line stops when the output is too small to measure.

The sweep stops if you switch to another view. It also stops if input A can't hear the generator, so check the patch if you see that message.

To check your setup, patch the generator to both inputs with no filter and run a sweep. The gain should be flat at 0 dB and the phase flat at 0°.

## Level meters

Each input has a meter that runs from -10 V to +10 V. The bar covers the lowest to the highest voltage in the last capture, with a tick at 0 V. It turns red when the signal goes past 10 V or clips the input range.

## Tuning and 1V/oct calibration

Press `4` for the tuner, or start there with `--tune`. It averages 8 captures and picks its own timebase and trigger.

1. Let the oscillator warm up for 20 to 30 minutes.
2. Patch a sine or triangle output to input A.
3. Send 0 V, or your lowest note. Wait for "steady", then press `enter`. This sets the base pitch.
4. Go up by exactly 1 V, wait for "steady", and press `enter` again. Repeat for each octave.
5. Check the cents per volt figure at the bottom. Perfect tracking is 1200.
6. Adjust the scale trimmer, then measure again. Recording an octave twice replaces the old reading. Press `x` to start over.

If the low octaves are right and the top ones go flat, look for a separate high frequency trimmer.

The tuner measures pitch only. Check your 1 V steps with a good multimeter, because 1 mV of error in the control voltage is 1.2 cents.

Press `w` to save the table to a CSV file. To try it without hardware, run this:

```
cgrscope --demo-vco --tune
```

The simulated oscillator goes up an octave every 8 seconds and is 6 cents wide per octave.

## Limits

* The inputs take ±25 V, with 52 mV per step at 1 V/div and above. Below 1 V/div, the range is about ±2.5 V at 6 mV per step.
* Each capture is 1024 samples per channel and takes about 180 ms to cross the serial link. This caps the refresh rate at about 5 captures per second.
* The slowest capture covers 1.7 seconds, so slower LFOs and envelopes don't fit on one screen.
* The mean is taken over whole cycles, and shows `--` when a capture doesn't hold one. Press `→` for a slower timebase.
* The minimum, maximum and Vpp readings ignore the two most extreme samples at each end, so a stray sample doesn't make them jump. This means a pulse that is only one or two samples wide doesn't show in the readings.
* In auto mode, the scope waits at least half a second for a trigger before it captures anyway. Steady voltages refresh more slowly because of this.
* Traces are lightly smoothed on screen to hide the steps between converter counts. CSV files from the time, X-Y, spectrum and meter views hold the raw samples.
* There is no anti-aliasing filter. If a frequency looks wrong, use a faster timebase and check that it stays put.
* The instrument ground is connected to the computer ground. Never connect it to mains.
