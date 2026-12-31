# cgrscope

`cgrscope` is a terminal oscilloscope for the Syscomp CircuitGear CGR-101, written in Rust and aimed at modular synth signals.

It talks to the hardware through the `ftdi_sio` driver that ships with the Linux kernel, so there's no vendor driver to install.

The driver follows the command reference in the Syscomp manual.

<img width="700" alt="image" src="https://github.com/user-attachments/assets/8e2f4f1e-ab6f-4a59-8b97-126f58192289" />


## Terminals

The plots are drawn as real pixels in any terminal that supports the Kitty graphics protocol, for example Kitty or Ghostty. `cgrscope` asks the terminal at startup and falls back to dots made of text characters if it says no. The fallback works everywhere but looks much coarser. In text mode, the bottom edge of the plot says so.

If the plots look dotted in a terminal that supports graphics, check that you're not running inside `tmux` or `screen`. You can also force either mode with `--graphics kitty` or `--graphics text`.

## Install

Both ways below install the `cgrscope` command to `~/.local/bin`, and add a cgrscope app with a scope icon to your desktop's app list. The app opens the scope in your default terminal.

To install somewhere else, set `PREFIX`, for example `sudo env PREFIX=/usr/local ./install.sh`.

### From a release

Download and unpack the latest Linux x86_64 build from the [releases page](https://github.com/aidanreilly/cgrscope/releases), then run the install script. For 0.0.4:

```
curl -LO https://github.com/aidanreilly/cgrscope/releases/download/0.0.4/cgrscope-0.0.4-x86_64-linux.tar.gz
tar xzf cgrscope-0.0.4-x86_64-linux.tar.gz
cd cgrscope-0.0.4-x86_64-linux
./install.sh
```

Each release also has a `.sha256` file. To check the download, put it next to the archive and run `sha256sum -c cgrscope-0.0.4-x86_64-linux.tar.gz.sha256`.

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

| Key | Action |
|---|---|
| `?` | Show or hide the full list of keys |
| `tab`, `1` `2` `3` `4` | Switch between time, X-Y, spectrum and tuner views |
| `←` `→` | Timebase |
| `↑` `↓` | Volts per division for the selected channel, or the overall scale in the X-Y view |
| `a` `b` | Select a channel |
| `h` | Hide or show the selected channel |
| `j` `k` | Move the trace down or up |
| `[` `]` `0` | Trigger level down, up, or back to 0 V |
| `t` `e` `m` | Trigger source, edge, and auto or normal mode |
| `s` | Single shot: wait for one trigger, then stop |
| `f` | Fit the signal to the screen, with each input in its own half. In the X-Y view, go back to automatic scale and timebase |
| `p` | Persistence, from 1 to 60 captures |
| `space` | Stop or run |
| `w` | Save the last capture to a CSV file in the current directory |
| `q` | Quit |

## Single shot

Use this to catch an envelope or a trigger. Set the trigger level a little above the resting voltage, for example 1 V for an envelope that starts at 0 V, then press `s`. The top line shows ARMED until the signal crosses the level, then the capture stays on screen. Press `s` to arm it again, or `space` to go back to running.

You can still change the timebase and volts per division while stopped, which rescales the capture on screen.

## Lissajous figures

Patch one oscillator to input A and another to input B, then press `2`. The bottom line shows the nearest whole-number ratio and how many cents you are away from it. Tune until the figure stops turning. Press `p` for longer trails.

The X-Y view picks its own scale and timebase, and draws about one closed figure from each capture. This keeps the lines crisp when the oscillators are slightly out of tune, because the figure has no time to turn while it's being drawn. Press `←` or `→` to set the timebase by hand and draw the whole capture, or `f` to go back to automatic.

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
* Traces are lightly smoothed on screen to hide the steps between converter counts. Measurements and CSV files use the raw samples.
* There is no anti-aliasing filter. If a frequency looks wrong, use a faster timebase and check that it stays put.
* The instrument ground is connected to the computer ground. Never connect it to mains.
