//! Signals into the chip's input pins from outside (the simulated engine), as edges in
//! time order. The chip takes each one at its exact cycle, between instructions or
//! while the CPU sleeps, like any other event.

/// An input pin that something outside drives.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Pin {
    /// TI0A–TI0D (k = 0..=3): the ATU-II channel 0 input captures ICR0A–ICR0D.
    Ti0(u8),
    /// TI10: the ATU-II channel 10 tooth input (AGCK).
    Ti10,
    /// TIO3A–TIO5D: channel `ch` (3..=5) and general register `g` (0..=3 for A..D). An
    /// edge is captured into the general register when TIOR makes it an input capture.
    Tio(u8, u8),
}

impl Pin {
    /// The pin a name gives: `TI0A`-`TI0D`, `TI10`, `TIO3A`-`TIO5D` (any case).
    pub fn parse(name: &str) -> Option<Self> {
        let n = name.to_ascii_uppercase();
        let letter = |c: u8| (b'A'..=b'D').contains(&c).then(|| c - b'A');
        if n == "TI10" {
            return Some(Self::Ti10);
        }
        if let Some(r) = n.strip_prefix("TIO")
            && let [ch @ b'3'..=b'5', g] = r.as_bytes()
        {
            return Some(Self::Tio(ch - b'0', letter(*g)?));
        }
        if let Some(r) = n.strip_prefix("TI0")
            && let [g] = r.as_bytes()
        {
            return Some(Self::Ti0(letter(*g)?));
        }
        None
    }

    /// Its name in the manual.
    pub fn name(self) -> String {
        match self {
            Self::Ti0(k) => format!("TI0{}", (b'A' + k) as char),
            Self::Ti10 => "TI10".into(),
            Self::Tio(ch, g) => format!("TIO{ch}{}", (b'A' + g) as char),
        }
    }
}

/// One edge: when, where, and the level after it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Edge {
    /// CPU cycle.
    pub at: u64,
    /// The pin.
    pub pin: Pin,
    /// The level after the edge: true for a rising edge.
    pub high: bool,
}

/// Something that drives input pins: the engine, a test bench.
pub trait Stimulus: Send {
    /// The next edge, if any, without taking it.
    fn peek(&self) -> Option<Edge>;
    /// Takes the next edge.
    fn take(&mut self) -> Option<Edge>;
    /// Changes a setting while running (an engine speed, a frequency), from cycle `now`
    /// on. Settings a stimulus does not have are ignored.
    fn set(&mut self, _key: &str, _value: f64, _now: u64) {}
    /// Where the crankshaft it turns is at cycle `now`, in degrees over the 720° of a
    /// cam cycle, if it turns one.
    fn crank_angle(&self, _now: u64) -> Option<f64> {
        None
    }
}

/// Edges given in advance, for tests.
#[derive(Clone, Debug, Default)]
pub struct Script(pub std::collections::VecDeque<Edge>);

impl Stimulus for Script {
    fn peek(&self) -> Option<Edge> {
        self.0.front().copied()
    }

    fn take(&mut self) -> Option<Edge> {
        self.0.pop_front()
    }
}

/// Several stimuli driving different pins, merged in time order.
#[derive(Default)]
pub struct Merge(pub Vec<Box<dyn Stimulus>>);

impl Merge {
    /// The source with the earliest edge.
    fn first(&self) -> Option<usize> {
        self.0
            .iter()
            .enumerate()
            .filter_map(|(k, s)| s.peek().map(|e| (e.at, k)))
            .min()
            .map(|(_, k)| k)
    }
}

impl Stimulus for Merge {
    fn peek(&self) -> Option<Edge> {
        self.first().and_then(|k| self.0[k].peek())
    }

    fn take(&mut self) -> Option<Edge> {
        let k = self.first()?;
        self.0[k].take()
    }

    fn set(&mut self, key: &str, value: f64, now: u64) {
        for s in &mut self.0 {
            s.set(key, value, now);
        }
    }

    fn crank_angle(&self, now: u64) -> Option<f64> {
        self.0.iter().find_map(|s| s.crank_angle(now))
    }
}

/// A square wave on one pin, at a frequency that can change while it runs: what a
/// frequency-output sensor (a mass air flow meter) gives.
#[derive(Clone, Debug)]
pub struct SquareWave {
    /// The pin.
    pub pin: Pin,
    /// The name its frequency is set by, through [`Stimulus::set`].
    pub key: &'static str,
    /// CPU cycles per second.
    pub clock: f64,
    hz: f64,
    /// Cycle of the next edge, kept fractional so the period does not drift.
    next: f64,
    high: bool,
}

impl SquareWave {
    /// A wave at `hz` starting with a rising edge at cycle `start`. A frequency of 0 or
    /// less gives no edges.
    pub fn new(pin: Pin, key: &'static str, hz: f64, clock: f64, start: u64) -> Self {
        Self {
            pin,
            key,
            clock,
            hz,
            next: start as f64,
            high: false,
        }
    }

    /// Changes the frequency from cycle `now` on: the next edge comes half a new period
    /// after `now`, or stays where it was if that is sooner.
    pub fn set_hz(&mut self, hz: f64, now: u64) {
        if self.hz <= 0.0 {
            self.next = now as f64;
        } else if hz > 0.0 {
            self.next = self.next.min(now as f64 + self.clock / hz / 2.0);
        }
        self.hz = hz;
    }
}

impl Stimulus for SquareWave {
    fn peek(&self) -> Option<Edge> {
        (self.hz > 0.0).then_some(Edge {
            at: self.next as u64,
            pin: self.pin,
            high: !self.high,
        })
    }

    fn take(&mut self) -> Option<Edge> {
        let e = self.peek()?;
        self.high = !self.high;
        self.next += self.clock / self.hz / 2.0;
        Some(e)
    }

    fn set(&mut self, key: &str, value: f64, now: u64) {
        if key == self.key {
            self.set_hz(value, now);
        }
    }
}

/// A pulse-width modulated signal on one pin: a frequency and a duty (the fraction of
/// each period it is high), both settable while it runs, as a PWM sensor or a
/// generator's load signal gives. `key` sets the frequency through [`Stimulus::set`] and
/// `key` followed by `.duty` the duty. A frequency of 0, or a duty of 0 or 1, stops the
/// edges: the pin stays where the last one left it.
#[derive(Clone, Debug)]
pub struct Pwm {
    /// The pin.
    pub pin: Pin,
    /// The name its frequency is set by; its duty is `key.duty`.
    pub key: &'static str,
    /// CPU cycles per second.
    pub clock: f64,
    hz: f64,
    duty: f64,
    /// Cycle of the next edge, kept fractional so the period does not drift.
    next: f64,
    high: bool,
}

impl Pwm {
    /// A signal at `hz` with `duty` high, its first rising edge at cycle `start`.
    pub fn new(pin: Pin, key: &'static str, hz: f64, duty: f64, clock: f64, start: u64) -> Self {
        Self {
            pin,
            key,
            clock,
            hz,
            duty: duty.clamp(0.0, 1.0),
            next: start as f64,
            high: false,
        }
    }

    fn running(&self) -> bool {
        self.hz > 0.0 && self.duty > 0.0 && self.duty < 1.0
    }
}

impl Stimulus for Pwm {
    fn peek(&self) -> Option<Edge> {
        self.running().then_some(Edge {
            at: self.next as u64,
            pin: self.pin,
            high: !self.high,
        })
    }

    fn take(&mut self) -> Option<Edge> {
        let e = self.peek()?;
        self.high = !self.high;
        let part = if self.high {
            self.duty
        } else {
            1.0 - self.duty
        };
        self.next += self.clock / self.hz * part;
        Some(e)
    }

    fn set(&mut self, key: &str, value: f64, now: u64) {
        let was = self.running();
        if key == self.key {
            self.hz = value;
        } else if key.strip_suffix(".duty") == Some(self.key) {
            self.duty = value.clamp(0.0, 1.0);
        } else {
            return;
        }
        if !was && self.running() {
            // Starts at `now` with a rising edge.
            self.next = now as f64;
            self.high = false;
        }
    }
}

/// A train of pulses that repeats on one pin: each step is high for one time, then low
/// for another, and after the last step the first comes again. A PWM sensor whose duty
/// moves (a level sender), or a pattern of pulses, given as times.
#[derive(Clone, Debug)]
pub struct PulseTrain {
    /// The pin.
    pub pin: Pin,
    /// Each step: CPU cycles high, then low.
    pub steps: Vec<(f64, f64)>,
    step: usize,
    /// Cycle of the next edge, kept fractional so the train does not drift.
    next: f64,
    high: bool,
}

impl PulseTrain {
    /// A train of `steps` (µs high, µs low) on `pin`, its first rising edge at cycle
    /// `start`, the CPU at `clock` cycles a second. Steps that are not both above 0 are
    /// left out; with none left there are no edges.
    pub fn new(pin: Pin, steps_us: &[(f64, f64)], clock: f64, start: u64) -> Self {
        let per_us = clock / 1e6;
        Self {
            pin,
            steps: steps_us
                .iter()
                .filter(|(h, l)| *h > 0.0 && *l > 0.0)
                .map(|(h, l)| (h * per_us, l * per_us))
                .collect(),
            step: 0,
            next: start as f64,
            high: false,
        }
    }
}

impl Stimulus for PulseTrain {
    fn peek(&self) -> Option<Edge> {
        (!self.steps.is_empty()).then_some(Edge {
            at: self.next as u64,
            pin: self.pin,
            high: !self.high,
        })
    }

    fn take(&mut self) -> Option<Edge> {
        let e = self.peek()?;
        self.high = !self.high;
        let (h, l) = self.steps[self.step];
        if self.high {
            self.next += h;
        } else {
            self.next += l;
            self.step = (self.step + 1) % self.steps.len();
        }
        Some(e)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pins_read_and_write_their_names() {
        for n in ["TI0A", "TI0D", "TI10", "TIO3A", "TIO5D"] {
            assert_eq!(Pin::parse(n).map(Pin::name).as_deref(), Some(n));
        }
        assert_eq!(Pin::parse("tio4b"), Some(Pin::Tio(4, 1)));
        for n in ["TI0E", "TIO6A", "TIO2A", "TI1", ""] {
            assert_eq!(Pin::parse(n), None, "{n}");
        }
    }

    #[test]
    fn a_pulse_train_repeats_its_steps() {
        // 80 cycles a µs: (1 µs, 2 µs) then (3 µs, 4 µs)
        let mut t = PulseTrain::new(Pin::Tio(4, 0), &[(1.0, 2.0), (3.0, 4.0)], 80e6, 10);
        let at: Vec<(u64, bool)> = std::iter::from_fn(|| t.take())
            .take(6)
            .map(|e| (e.at, e.high))
            .collect();
        assert_eq!(
            at,
            [
                (10, true),
                (90, false),
                (250, true),
                (490, false),
                (810, true),
                (890, false)
            ]
        );
        assert!(
            PulseTrain::new(Pin::Ti10, &[(0.0, 1.0)], 80e6, 0)
                .peek()
                .is_none()
        );
    }

    #[test]
    fn a_square_wave_merged_with_a_script() {
        let wave = SquareWave::new(Pin::Ti0(2), "maf", 1000.0, 80e6, 0);
        let script = Script(
            [Edge {
                at: 50_000,
                pin: Pin::Ti10,
                high: true,
            }]
            .into_iter()
            .collect(),
        );
        let mut m = Merge(vec![Box::new(wave), Box::new(script)]);
        let edges: Vec<Edge> = std::iter::from_fn(|| m.take()).take(5).collect();
        let at: Vec<(u64, bool)> = edges.iter().map(|e| (e.at, e.high)).collect();
        // 1 kHz at 80 MHz: an edge every 40 000 cycles, rising first.
        assert_eq!(
            at,
            [
                (0, true),
                (40_000, false),
                (50_000, true),
                (80_000, true),
                (120_000, false)
            ]
        );
        assert_eq!(edges[2].pin, Pin::Ti10);
        // Stopped, then started at cycle 1000: the first edge there.
        let mut w = SquareWave::new(Pin::Ti0(2), "maf", 0.0, 80e6, 0);
        assert!(w.peek().is_none());
        let mut m = Merge(vec![Box::new(w.clone())]);
        m.set("maf", 2000.0, 1000);
        assert_eq!(m.peek().map(|e| e.at), Some(1000));
        m.set("other", 5.0, 2000);
        assert_eq!(m.peek().map(|e| e.at), Some(1000), "not its key");
        // Faster from cycle 1000: the next edge moves in.
        w.set_hz(1000.0, 0);
        w.take();
        assert_eq!(w.peek().map(|e| e.at), Some(40_000));
        w.set_hz(10_000.0, 1000);
        assert_eq!(w.peek().map(|e| e.at), Some(5000));
    }

    #[test]
    fn a_pwm_signal_keeps_its_duty_and_can_change_it() {
        // 1 kHz, 25 % high, at 80 MHz: 20 000 cycles high, 60 000 low.
        let mut p = Pwm::new(Pin::Tio(3, 0), "pwm", 1000.0, 0.25, 80e6, 0);
        let at: Vec<(u64, bool)> = std::iter::from_fn(|| p.take())
            .take(4)
            .map(|e| (e.at, e.high))
            .collect();
        assert_eq!(
            at,
            [(0, true), (20_000, false), (80_000, true), (100_000, false)]
        );
        p.set("pwm.duty", 0.5, 100_000);
        assert_eq!(
            p.take().map(|e| e.at),
            Some(160_000),
            "the low part already begun"
        );
        assert_eq!(
            p.take().map(|e| e.at),
            Some(200_000),
            "then half a period high"
        );
        p.set("pwm.duty", 1.0, 200_000);
        assert!(p.peek().is_none(), "a duty of 1: no edges");
        p.set("pwm.duty", 0.5, 300_000);
        assert_eq!(p.peek().map(|e| (e.at, e.high)), Some((300_000, true)));
    }
}
