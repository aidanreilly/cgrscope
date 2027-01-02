//! Pixel drawing for terminals that support the Kitty graphics protocol.

use flate2::{write::ZlibEncoder, Compression};
use std::io::{self, IsTerminal, Write};
use std::time::{Duration, Instant};

pub type Rgb = (u8, u8, u8);
const BACKGROUND: Rgb = (13, 16, 21);

/// An RGB picture with antialiased lines.
#[derive(Clone)]
pub struct Raster {
    pub width: usize,
    pub height: usize,
    data: Vec<u8>,
    mask: Vec<f32>,
}

impl Raster {
    pub fn new(width: usize, height: usize) -> Self {
        let (r, g, b) = BACKGROUND;
        Raster { width, height, data: [r, g, b].repeat(width * height), mask: vec![0.0; width * height] }
    }

    /// Adds a line to the current layer. Coordinates and `radius` are in pixels.
    pub fn line(&mut self, a: (f32, f32), b: (f32, f32), radius: f32, level: f32) {
        // Swap axes for steep lines, so the walk always follows the longer axis.
        let steep = (b.1 - a.1).abs() > (b.0 - a.0).abs();
        let flip = |p: (f32, f32)| if steep { (p.1, p.0) } else { p };
        let (mut p, mut q) = (flip(a), flip(b));
        if p.0 > q.0 {
            std::mem::swap(&mut p, &mut q);
        }
        let (long, short) = if steep { (self.height, self.width) } else { (self.width, self.height) };
        let (dx, dy) = (q.0 - p.0, q.1 - p.1);
        let len2 = dx * dx + dy * dy;
        let slope = if dx > 0.0 { dy / dx } else { 0.0 };
        let reach = (radius + 1.0) * 1.5 + 1.0;
        let first = (p.0 - radius - 1.0).floor().max(0.0) as usize;
        let last = (q.0 + radius + 1.0).ceil().min(long as f32 - 1.0);
        if last < 0.0 {
            return;
        }
        for i in first..=last as usize {
            let centre = p.1 + (i as f32 - p.0).clamp(0.0, dx) * slope;
            let (lo, hi) = ((centre - reach).ceil().max(0.0), (centre + reach).floor().min(short as f32 - 1.0));
            if lo > hi {
                continue;
            }
            for j in lo as usize..=hi as usize {
                let (x, y) = (i as f32 - p.0, j as f32 - p.1);
                let t = if len2 > 0.0 { ((x * dx + y * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
                let distance = (x - t * dx).hypot(y - t * dy);
                let cover = (radius + 0.5 - distance).clamp(0.0, 1.0) * level;
                let (px, py) = if steep { (j, i) } else { (i, j) };
                let m = &mut self.mask[py * self.width + px];
                *m = m.max(cover);
            }
        }
    }

    /// Adds a one pixel wide straight line, snapped to the pixel grid so it stays sharp.
    pub fn rule(&mut self, a: (f32, f32), b: (f32, f32), level: f32) {
        self.line((a.0.round(), a.1.round()), (b.0.round(), b.1.round()), 0.5, level);
    }

    pub fn polyline(&mut self, points: &[(f32, f32)], radius: f32, level: f32) {
        for w in points.windows(2) {
            self.line(w[0], w[1], radius, level);
        }
    }

    /// Paints the current layer in one color and starts a new one.
    pub fn flush(&mut self, (r, g, b): Rgb) {
        for (m, px) in self.mask.iter_mut().zip(self.data.chunks_exact_mut(3)) {
            if *m > 0.0 {
                for (p, c) in px.iter_mut().zip([r, g, b]) {
                    *p = (*p as f32 + (c as f32 - *p as f32) * *m) as u8;
                }
                *m = 0.0;
            }
        }
    }

    #[cfg(test)]
    fn pixel(&self, x: usize, y: usize) -> &[u8] {
        &self.data[(y * self.width + x) * 3..][..3]
    }
}

/// Sends pictures to the terminal, placed behind the text.
#[derive(Default)]
pub struct Screen {
    /// Alternates between two image ids so the old picture stays up until the new one is ready.
    shown: Option<u32>,
}

impl Screen {
    /// Draws `raster` over `cols` by `rows` cells with its top left corner at (`x`, `y`).
    pub fn show(&mut self, out: &mut impl Write, raster: &Raster, (x, y, cols, rows): (u16, u16, u16, u16)) -> io::Result<()> {
        let mut z = ZlibEncoder::new(Vec::new(), Compression::fast());
        z.write_all(&raster.data)?;
        let payload = base64(&z.finish()?);
        let id = if self.shown == Some(1) { 2 } else { 1 };
        // Begin a synchronized update, save the cursor and move to the corner.
        write!(out, "\x1b[?2026h\x1b7\x1b[{};{}H", y + 1, x + 1)?;
        let mut chunks = payload.chunks(4096).peekable();
        let mut head = format!(
            "a=T,q=2,f=24,o=z,s={},v={},i={id},p=1,c={cols},r={rows},z=-1,C=1,",
            raster.width, raster.height
        );
        while let Some(chunk) = chunks.next() {
            write!(out, "\x1b_G{head}m={};", chunks.peek().is_some() as u8)?;
            out.write_all(chunk)?;
            out.write_all(b"\x1b\\")?;
            head.clear();
        }
        if let Some(old) = self.shown.replace(id) {
            write!(out, "\x1b_Ga=d,d=I,i={old},q=2\x1b\\")?;
        }
        write!(out, "\x1b8\x1b[?2026l")?;
        out.flush()
    }

    pub fn clear(&mut self, out: &mut impl Write) -> io::Result<()> {
        if let Some(old) = self.shown.take() {
            write!(out, "\x1b_Ga=d,d=I,i={old},q=2\x1b\\")?;
            out.flush()?;
        }
        Ok(())
    }
}

fn base64(data: &[u8]) -> Vec<u8> {
    const SET: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = Vec::with_capacity(data.len().div_ceil(3) * 4);
    for c in data.chunks(3) {
        let n = (c[0] as u32) << 16 | (*c.get(1).unwrap_or(&0) as u32) << 8 | *c.get(2).unwrap_or(&0) as u32;
        for i in 0..4 {
            out.push(if i <= c.len() { SET[(n >> (18 - 6 * i)) as usize & 63] } else { b'=' });
        }
    }
    out
}

/// Asks the terminal whether it can show Kitty graphics. Needs raw mode.
///
/// Every terminal answers the second question, so its reply marks the end of the wait.
pub fn supported() -> bool {
    let (stdin, mut out) = (io::stdin(), io::stdout());
    if !stdin.is_terminal() || !out.is_terminal() {
        return false;
    }
    if out.write_all(b"\x1b_Gi=31,s=1,v=1,a=q,t=d,f=24;AAAA\x1b\\\x1b[c").and_then(|_| out.flush()).is_err() {
        return false;
    }
    let mut reply = Vec::new();
    let end = Instant::now() + Duration::from_secs(1);
    while let Some(left) = end.checked_duration_since(Instant::now()) {
        let mut fd = libc::pollfd { fd: 0, events: libc::POLLIN, revents: 0 };
        // SAFETY: `fd` is one valid pollfd that outlives the call.
        if unsafe { libc::poll(&mut fd, 1, left.as_millis() as i32) } <= 0 {
            break;
        }
        let mut buf = [0u8; 256];
        // SAFETY: `buf` is writable for its full length. Reading the descriptor directly
        // keeps std's buffer from swallowing key presses meant for crossterm.
        let n = unsafe { libc::read(0, buf.as_mut_ptr().cast(), buf.len()) };
        if n <= 0 {
            break;
        }
        reply.extend_from_slice(&buf[..n as usize]);
        if answered(&reply) {
            break;
        }
    }
    reply.windows(5).any(|w| w == b"31;OK")
}

/// True once the device attributes reply, `ESC [ ? ... c`, has arrived in full.
fn answered(reply: &[u8]) -> bool {
    reply.windows(3).position(|w| w == b"\x1b[?").is_some_and(|i| reply[i..].contains(&b'c'))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_flushed_raster_can_be_reused_as_a_background() {
        let mut background = Raster::new(40, 30);
        background.rule((0.0, 15.0), (39.0, 15.0), 1.0);
        background.flush((50, 50, 50));
        let mut reused = background.clone();
        reused.line((5.0, 5.0), (35.0, 25.0), 1.0, 1.0);
        reused.flush((255, 200, 0));

        let mut fresh = Raster::new(40, 30);
        fresh.rule((0.0, 15.0), (39.0, 15.0), 1.0);
        fresh.flush((50, 50, 50));
        fresh.line((5.0, 5.0), (35.0, 25.0), 1.0, 1.0);
        fresh.flush((255, 200, 0));
        assert_eq!(reused.data, fresh.data);
    }

    #[test]
    fn lines_are_continuous_and_thin() {
        // Shallow, steep, reversed and flat lines all have to cover every step they cross.
        for (a, b) in [((5.0, 5.0), (90.0, 40.0)), ((40.0, 90.0), (5.0, 5.0)), ((5.0, 50.0), (90.0, 50.0)), ((50.0, 90.0), (50.0, 5.0))] {
            let mut r = Raster::new(100, 100);
            r.line(a, b, 1.0, 1.0);
            r.flush((255, 255, 255));
            for i in 0..=100 {
                let t = i as f32 / 100.0;
                let (x, y) = (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t);
                assert!(r.pixel(x.round() as usize, y.round() as usize)[0] > 200, "{a:?} {b:?} gap at {x},{y}");
            }
            let lit = (0..100 * 100).filter(|&i| r.pixel(i % 100, i / 100)[0] > 128).count();
            assert!(lit < 320, "{lit} pixels lit");
        }
    }

    #[test]
    fn off_screen_lines_are_clipped() {
        let mut r = Raster::new(20, 20);
        r.line((-500.0, -90.0), (700.0, 95.0), 1.0, 1.0);
        r.line((-50.0, -50.0), (-10.0, -10.0), 1.0, 1.0);
        r.line((5.0, 400.0), (15.0, 900.0), 1.0, 1.0);
        r.flush((255, 255, 255));
    }

    #[test]
    fn base64_matches_rfc4648() {
        for (i, o) in [("f", "Zg=="), ("fo", "Zm8="), ("foo", "Zm9v"), ("foobar", "Zm9vYmFy")] {
            assert_eq!(base64(i.as_bytes()), o.as_bytes());
        }
    }

    #[test]
    fn waits_for_the_whole_attributes_reply() {
        assert!(!answered(b"\x1b_Gi=31;OK\x1b\\"));
        assert!(!answered(b"\x1b_Gi=31;OK\x1b\\\x1b[?62;"));
        assert!(answered(b"\x1b_Gi=31;OK\x1b\\\x1b[?62;4c"));
    }
}
