//! The diagnostic tool's side of the CAN bus to the emulated ECU.
//!
//! [`VirtualLink`] runs the machine itself while it waits, in virtual time, so a session
//! is deterministic and goes as fast as the emulator. [`RealTimeEcu`] runs the machine in
//! its own thread, paced to the wall clock, for tools on the other end of a socket.

use sh7059::hcan::Frame;
use sh7059::{Machine, ROM_SIZE};
use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{self, Receiver, Sender, TrySendError};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// CPU cycles per microsecond: φ = 80 MHz, as the firmware's own timing implies.
pub const CYCLES_PER_US: u64 = 80;

/// The tool's bus speed, bits per second: the 500 kbit/s the ECU is set to.
pub const BUS_BPS: u64 = 500_000;

/// CPU cycles a frame from the tool takes on the bus before the ECU has it.
pub fn wire_cycles(f: &Frame) -> u64 {
    f.bits() * CYCLES_PER_US * 1_000_000 / BUS_BPS
}

/// A CAN bus as a diagnostic tool sees it.
pub trait CanLink {
    /// Puts a frame on the bus.
    fn send(&mut self, frame: Frame);
    /// The next frame from the ECU or another node on the bus, waiting at most
    /// `timeout_us` of bus time.
    fn recv(&mut self, timeout_us: u64) -> Option<Frame>;
    /// Bus time now, in microseconds from an arbitrary start.
    fn now_us(&self) -> u64;
    /// The tool drives a pin of its connector: millivolts, [`PIN_GROUND`] or
    /// [`PIN_OFF`], as `PassThruSetProgrammingVoltage` takes them. Nothing listens
    /// unless the link says so.
    fn pin(&mut self, _pin: u32, _level: u32) {}
}

/// Pin level: shorted to ground.
pub const PIN_GROUND: u32 = 0xFFFF_FFFE;
/// Pin level: let go.
pub const PIN_OFF: u32 = 0xFFFF_FFFF;
/// The pin that switches the ECU's supply: L line, OBD pin 15. One seller of the
/// TunerWire TW1 bench cable says it switches the ECU "via the L-line", and Scanmatik's
/// J2534 library can only short pins 1, 9, 12 and 15 to ground. That ground means on is
/// a guess [SUP].
pub const POWER_PIN: u32 = 15;

/// The frame a flasher repeats while the ECU is switched on, to stop it in its boot
/// loader before the application starts.
pub const BOOT_REQUEST: [u8; 8] = [0xFF, 0x86, 0, 0, 0, 0, 0, 0];

/// End of the first-stage boot loader in the flash: with the PC above it, and in the
/// flash, the ECU is past the point where it listens for [`BOOT_REQUEST`].
const LOADER_END: u32 = 0x2000;

/// Builds an ECU just powered on from the one switched off.
pub type Build = Box<dyn FnMut(&Machine) -> Result<Machine, String> + Send>;

/// What the ECU needs to be switched off and on again, and to keep what a tool writes
/// into it.
pub struct Bench {
    /// Builds the ECU just powered on, not yet run, with the flash and EEPROM of the one
    /// given.
    pub build: Build,
    /// A number that changes when the flash or the EEPROM is written.
    pub version: Box<dyn Fn(&Machine) -> u64 + Send>,
    /// Keeps the flash and the EEPROM; called [`SETTLE`] after the last write, before
    /// the power goes and at the end. False when something could not be kept: it is
    /// called again [`SETTLE`] later.
    pub save: Box<dyn FnMut(&Machine) -> bool + Send>,
    /// Says what happens.
    pub log: Box<dyn FnMut(&str) + Send>,
}

/// Quiet time after a write before the images are saved.
pub const SETTLE: Duration = Duration::from_secs(1);

/// The bench inside the ECU's thread.
struct Supply {
    bench: Bench,
    on: bool,
    saved: u64,
    seen: u64,
    changed: Instant,
    /// The last save failed: it is owed, also after a power cycle.
    owed: bool,
}

impl Supply {
    fn keep(&mut self, m: &Machine, now: bool) {
        let v = (self.bench.version)(m);
        if v != self.seen {
            self.seen = v;
            self.changed = Instant::now();
        }
        if (v != self.saved || self.owed) && (now || self.changed.elapsed() >= SETTLE) {
            self.owed = !(self.bench.save)(m);
            self.saved = v;
            self.changed = Instant::now();
        }
    }

    /// Off and on: the new machine starts from its reset vectors.
    fn cycle(&mut self, m: &mut Machine, why: &str) {
        self.keep(m, true);
        match (self.bench.build)(m) {
            Ok(new) => {
                *m = new;
                self.on = true;
                self.saved = (self.bench.version)(m);
                self.seen = self.saved;
                (self.bench.log)(&format!("ECU power on: {why}"));
            }
            Err(e) => (self.bench.log)(&format!("ECU power: {e}")),
        }
    }
}

/// Runs the machine while waiting for frames: virtual time, deterministic.
pub struct VirtualLink<'a> {
    /// The ECU.
    pub machine: &'a mut Machine,
    /// HCAN channel the tool is on.
    pub channel: usize,
    /// Frames from the ECU not read yet.
    pending: VecDeque<Frame>,
    /// Frames from the tool on the wire, with the cycle each is complete.
    inbound: VecDeque<(u64, Frame)>,
}

impl<'a> VirtualLink<'a> {
    /// A link to `machine` on HCAN channel `channel`. Frames the ECU sent before now are
    /// dropped.
    pub fn new(machine: &'a mut Machine, channel: usize) -> Self {
        machine.chip.hcan.ch[channel].outbox.clear();
        Self {
            machine,
            channel,
            pending: VecDeque::new(),
            inbound: VecDeque::new(),
        }
    }
}

impl CanLink for VirtualLink<'_> {
    fn now_us(&self) -> u64 {
        self.machine.cpu.cycles / CYCLES_PER_US
    }

    /// The frame reaches the ECU once its bits are through, after any frame the tool
    /// sent before it.
    fn send(&mut self, frame: Frame) {
        let start = self
            .inbound
            .back()
            .map_or(self.machine.cpu.cycles, |&(t, _)| t)
            .max(self.machine.cpu.cycles);
        self.inbound.push_back((start + wire_cycles(&frame), frame));
    }

    fn recv(&mut self, timeout_us: u64) -> Option<Frame> {
        let deadline = self.machine.cpu.cycles + timeout_us * CYCLES_PER_US;
        loop {
            while let Some(&(t, f)) = self.inbound.front() {
                if t > self.machine.cpu.cycles {
                    break;
                }
                self.inbound.pop_front();
                self.machine.chip.can_deliver(self.channel, &f);
            }
            if let Some(f) = self.pending.pop_front() {
                return Some(f);
            }
            if self.machine.cpu.cycles >= deadline {
                return None;
            }
            // About 25 µs of emulation at a time: short next to any diagnostic timeout.
            self.machine.run(2_000);
            let out = &mut self.machine.chip.hcan.ch[self.channel].outbox;
            self.pending.extend(out.drain(..).map(|(_, f)| f));
        }
    }
}

/// How the real-time thread is doing.
#[derive(Debug, Default)]
pub struct Stats {
    /// Emulated CPU cycles.
    pub cycles: AtomicU64,
    /// Wall-clock microseconds since start.
    pub wall_us: AtomicU64,
    /// Microseconds the emulation was behind the wall clock at its worst.
    pub worst_lag_us: AtomicU64,
}

/// The machine running in its own thread, paced to the wall clock (or as fast as it
/// goes), with the bus to it over channels.
pub struct RealTimeEcu {
    to_ecu: Sender<Frame>,
    pins: Sender<(u32, u32)>,
    from_ecu: Receiver<Frame>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<Machine>>,
    /// Progress, for showing the real-time factor.
    pub stats: Arc<Stats>,
    /// When it started, for [`CanLink::now_us`].
    start: Instant,
}

/// Frames from the ECU kept for a tool that has not read them; later ones are dropped.
const BACKLOG: usize = 4096;

impl RealTimeEcu {
    /// Starts `machine` on HCAN channel `channel`. With `paced`, emulated time follows
    /// the wall clock; without, it runs flat out.
    pub fn spawn(machine: Machine, channel: usize, paced: bool) -> Self {
        Self::start(machine, channel, paced, None)
    }

    /// The same on a bench: the ECU can be switched off and on, through [`POWER_PIN`] or
    /// by itself when a tool asks for the boot loader and the application is already
    /// running (the moment someone at a real bench would switch it), and what a tool
    /// writes into it is kept.
    pub fn spawn_bench(machine: Machine, channel: usize, paced: bool, bench: Bench) -> Self {
        Self::start(machine, channel, paced, Some(bench))
    }

    fn start(mut machine: Machine, channel: usize, paced: bool, bench: Option<Bench>) -> Self {
        let (to_ecu, ecu_rx) = mpsc::channel::<Frame>();
        let (pins, pin_rx) = mpsc::channel::<(u32, u32)>();
        let (ecu_tx, from_ecu) = mpsc::sync_channel::<Frame>(BACKLOG);
        let stop = Arc::new(AtomicBool::new(false));
        let stats = Arc::new(Stats::default());
        let (stop2, stats2) = (stop.clone(), stats.clone());
        let thread = std::thread::spawn(move || {
            // Both move when the ECU is switched on: its cycles start at 0 again.
            let mut start = Instant::now();
            let mut c0 = machine.cpu.cycles;
            let mut supply = bench.map(|bench| {
                let v = (bench.version)(&machine);
                Supply {
                    bench,
                    on: true,
                    saved: v,
                    seen: v,
                    changed: start,
                    owed: false,
                }
            });
            machine.chip.hcan.ch[channel].outbox.clear();
            // Frames from the tool on the wire: each reaches the ECU once its bits are
            // through, after the one before it.
            let mut inbound: VecDeque<(u64, Frame)> = VecDeque::new();
            while !stop2.load(Ordering::Relaxed) {
                let mut powered = false;
                if let Some(s) = &mut supply {
                    while let Ok((pin, level)) = pin_rx.try_recv() {
                        if pin != POWER_PIN {
                            continue;
                        }
                        if level == PIN_GROUND {
                            s.cycle(&mut machine, "pin 15 to ground");
                            powered = true;
                        } else if level == PIN_OFF && s.on {
                            s.keep(&machine, true);
                            s.on = false;
                            (s.bench.log)("ECU power off: pin 15 let go");
                        }
                    }
                    s.keep(&machine, false);
                }
                while let Ok(f) = ecu_rx.try_recv() {
                    if let Some(s) = &mut supply
                        && f.data == BOOT_REQUEST
                        && !powered
                        && (!s.on || (LOADER_END..ROM_SIZE as u32).contains(&machine.cpu.pc))
                    {
                        s.cycle(&mut machine, "a tool asks for the boot loader");
                        powered = true;
                    }
                    if supply.as_ref().is_some_and(|s| !s.on) {
                        continue;
                    }
                    if powered {
                        start = Instant::now();
                        c0 = 0;
                        inbound.clear();
                        powered = false;
                    }
                    let from = inbound
                        .back()
                        .map_or(machine.cpu.cycles, |&(t, _)| t)
                        .max(machine.cpu.cycles);
                    inbound.push_back((from + wire_cycles(&f), f));
                }
                if powered {
                    start = Instant::now();
                    c0 = 0;
                    inbound.clear();
                }
                if supply.as_ref().is_some_and(|s| !s.on) {
                    inbound.clear();
                    std::thread::sleep(Duration::from_millis(1));
                    continue;
                }
                while let Some(&(t, f)) = inbound.front() {
                    if t > machine.cpu.cycles {
                        break;
                    }
                    inbound.pop_front();
                    machine.chip.can_deliver(channel, &f);
                }
                let wall = start.elapsed().as_micros() as u64;
                let target = c0 + wall * CYCLES_PER_US;
                let done = machine.cpu.cycles;
                if paced && done >= target {
                    std::thread::sleep(Duration::from_micros(200));
                    continue;
                }
                if done < target {
                    let lag = (target - done) / CYCLES_PER_US;
                    stats2.worst_lag_us.fetch_max(lag, Ordering::Relaxed);
                }
                // About 100 µs of emulation, then look at the bus again: what the ECU
                // and the other nodes put on it, in time order.
                machine.run(8_000);
                let mut bus: Vec<(u64, Frame)> =
                    machine.chip.hcan.ch[channel].outbox.drain(..).collect();
                if channel == 0 {
                    bus.append(&mut machine.chip.heard);
                    bus.sort_by_key(|&(t, _)| t);
                }
                for (_, f) in bus {
                    match ecu_tx.try_send(f) {
                        Ok(()) | Err(TrySendError::Full(_)) => {}
                        Err(TrySendError::Disconnected(_)) => break,
                    }
                }
                stats2
                    .cycles
                    .store(machine.cpu.cycles - c0, Ordering::Relaxed);
                stats2.wall_us.store(wall, Ordering::Relaxed);
            }
            if let Some(s) = &mut supply {
                s.keep(&machine, true);
            }
            machine
        });
        Self {
            to_ecu,
            pins,
            from_ecu,
            stop,
            thread: Some(thread),
            stats,
            start: Instant::now(),
        }
    }

    /// Emulated time over wall time so far: 1.0 is real time.
    pub fn real_time_factor(&self) -> f64 {
        let c = self.stats.cycles.load(Ordering::Relaxed) as f64;
        let w = self.stats.wall_us.load(Ordering::Relaxed) as f64;
        if w == 0.0 {
            0.0
        } else {
            c / CYCLES_PER_US as f64 / w
        }
    }

    /// Stops the thread and gives the machine back.
    pub fn stop(mut self) -> Machine {
        self.stop.store(true, Ordering::Relaxed);
        self.thread
            .take()
            .expect("running")
            .join()
            .expect("emulation thread")
    }

    /// Drops what the ECU sent before now, so a request only sees its own answers.
    pub fn flush(&mut self) {
        while self.from_ecu.try_recv().is_ok() {}
    }
}

impl CanLink for RealTimeEcu {
    fn now_us(&self) -> u64 {
        self.start.elapsed().as_micros() as u64
    }

    fn send(&mut self, frame: Frame) {
        let _ = self.to_ecu.send(frame);
    }

    fn pin(&mut self, pin: u32, level: u32) {
        let _ = self.pins.send((pin, level));
    }

    fn recv(&mut self, timeout_us: u64) -> Option<Frame> {
        self.from_ecu
            .recv_timeout(Duration::from_micros(timeout_us))
            .ok()
    }
}

impl Drop for RealTimeEcu {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// A shared real-time ECU, for several connections one after another.
pub type SharedEcu = Arc<Mutex<RealTimeEcu>>;
