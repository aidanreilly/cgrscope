# cgrscope

`cgrscope` is a terminal oscilloscope for the Syscomp CircuitGear CGR-101, written in Rust and aimed at modular synth signals.

It talks to the hardware through the `ftdi_sio` driver that ships with the Linux kernel, so there's no vendor driver to install.

**Note:** The driver follows the command reference in the Syscomp manual. It has been tested against simulated hardware only, so run `--probe` first.

## Getting started

Build it:

```
$ cargo build --release
```

Try it without any hardware:

```
$ ./target/release/cgrscope --demo --xy
```

Plug in the CGR-101 and check that it answers:

```
$ ./target/release/cgrscope --probe
```

This prints the identity string, the calibration offsets, and one capture from each input. If you get a permission error, add yourself to the group that owns the port, for example:

```
$ sudo usermod -aG dialout $USER
```

Log out and back in for that to take effect. On Arch the group is `uucp`.

Then start the scope:

```
$ ./target/release/cgrscope
```

If captures fail, try a longer pause between commands, for example `--pace 100`.

## Keys

| Key | Action |
|---|---|
| `tab`, `1` `2` `3` `4` | Switch between time, X-Y, spectrum and tuner views |
| `←` `→` | Timebase |
| `↑` `↓` | Volts per division for the selected channel |
| `a` `b` | Select a channel |
| `h` | Hide or show the selected channel |
| `j` `k` | Move the trace down or up |
| `[` `]` `0` | Trigger level down, up, or back to 0 V |
| `t` `e` `m` | Trigger source, edge, and auto or normal mode |
| `s` | Single shot: wait for one trigger, then stop |
| `f` | Fit the signal to the screen |
| `p` | Persistence, from 1 to 60 captures |
| `space` | Stop or run |
| `w` | Save the last capture to a CSV file in the current directory |
| `q` | Quit |

## Single shot

Use this to catch an envelope or a trigger. Set the trigger level a little above the resting voltage, for example 1 V for an envelope that starts at 0 V, then press `s`. The top line shows ARMED until the signal crosses the level, then the capture stays on screen. Press `s` to arm it again, or `space` to go back to running.

You can still change the timebase and volts per division while stopped, which rescales the capture on screen.

## Lissajous figures

Patch one oscillator to input A and another to input B, then press `2`. The bottom line shows the nearest whole-number ratio and how many cents you are away from it. Tune until the figure stops turning. Press `p` for longer trails.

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
$ ./target/release/cgrscope --demo-vco --tune
```

The simulated oscillator goes up an octave every 8 seconds and is 6 cents wide per octave.

## Limits

* The inputs take ±25 V, with 52 mV per step at 1 V/div and above. Below 1 V/div, the range is about ±2.5 V at 6 mV per step.
* Each capture is 1024 samples per channel and takes about 180 ms to cross the serial link. This caps the refresh rate at about 5 captures per second.
* The slowest capture covers 1.7 seconds, so slower LFOs and envelopes don't fit on one screen.
* There is no anti-aliasing filter. If a frequency looks wrong, use a faster timebase and check that it stays put.
* The instrument ground is connected to the computer ground. Never connect it to mains.
