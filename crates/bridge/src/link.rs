//! The diagnostic tool's side of the CAN bus to the emulated ECU.
//!
//! [`VirtualLink`] runs the machine itself while it waits, in virtual time, so a session
//! is deterministic and goes as fast as the emulator. [`RealTimeEcu`] runs the machine in
//! its own thread, paced to the wall clock, for tools on the other end of a socket.

pub use sh7059::hcan::Frame;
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

/// Machine operations needed by the diagnostic bridges, independent of controller type.
pub trait CanMachine: Send + 'static {
    /// Monotonic CPU clock.
    fn cycles(&self) -> u64;
    /// Advance a bounded batch of about `budget` instructions or cycles, as suits the
    /// machine, or report that it stopped. Timing comes from `cycles()`, not from this.
    fn run_budget(&mut self, budget: u64) -> Result<(), String>;
    /// Deliver a complete frame to one controller.
    fn deliver(&mut self, channel: usize, frame: &Frame);
    /// Drain controller transmissions.
    fn drain_frames(&mut self, channel: usize) -> Vec<(u64, Frame)>;
    /// Drain the complete bus, including board peers when applicable.
    fn drain_bus(&mut self, channel: usize) -> Vec<(u64, Frame)> {
        self.drain_frames(channel)
    }
    /// The application runs, so nothing listens for [`BOOT_REQUEST`] any more: on a
    /// bench, the request then switches the ECU off and on.
    fn past_loader(&self) -> bool {
        false
    }
}

impl CanMachine for Machine {
    fn cycles(&self) -> u64 {
        self.cpu.cycles
    }
    fn run_budget(&mut self, budget: u64) -> Result<(), String> {
        self.run(budget);
        Ok(())
    }
    fn deliver(&mut self, channel: usize, frame: &Frame) {
        self.chip.can_deliver(channel, frame);
    }
    fn drain_frames(&mut self, channel: usize) -> Vec<(u64, Frame)> {
        self.chip.hcan.ch[channel].outbox.drain(..).collect()
    }
    fn drain_bus(&mut self, channel: usize) -> Vec<(u64, Frame)> {
        let mut frames = self.drain_frames(channel);
        if channel == 0 {
            frames.append(&mut self.chip.heard);
            frames.sort_by_key(|f| f.0);
        }
        frames
    }
    fn past_loader(&self) -> bool {
        (LOADER_END..ROM_SIZE as u32).contains(&self.cpu.pc)
    }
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
    /// Backend failure, if the emulation stopped.
    fn failure(&self) -> Option<String> {
        None
    }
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
pub type Build<M = Machine> = Box<dyn FnMut(&M) -> Result<M, String> + Send>;

/// What the ECU needs to be switched off and on again, and to keep what a tool writes
/// into it.
pub struct Bench<M: CanMachine = Machine> {
    /// Builds the ECU just powered on, not yet run, with the flash and EEPROM of the one
    /// given.
    pub build: Build<M>,
    /// A number that changes when the flash or the EEPROM is written.
    pub version: Box<dyn Fn(&M) -> u64 + Send>,
    /// Keeps the flash and the EEPROM; called [`SETTLE`] after the last write, before
    /// the power goes and at the end. False when something could not be kept: it is
    /// called again [`SETTLE`] later.
    pub save: Box<dyn FnMut(&M) -> bool + Send>,
    /// Says what happens.
    pub log: Box<dyn FnMut(&str) + Send>,
}

/// Quiet time after a write before the images are saved.
pub const SETTLE: Duration = Duration::from_secs(1);

/// The bench inside the ECU's thread.
struct Supply<M: CanMachine> {
    bench: Bench<M>,
    on: bool,
    saved: u64,
    seen: u64,
    changed: Instant,
    /// The last save failed: it is owed, also after a power cycle.
    owed: bool,
}

impl<M: CanMachine> Supply<M> {
    fn keep(&mut self, m: &M, now: bool) {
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
    fn cycle(&mut self, m: &mut M, why: &str) {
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
pub struct VirtualLink<'a, M: CanMachine = Machine> {
    /// The ECU.
    pub machine: &'a mut M,
    /// HCAN channel the tool is on.
    pub channel: usize,
    /// Frames from the ECU not read yet.
    pending: VecDeque<Frame>,
    /// Frames from the tool on the wire, with the cycle each is complete.
    inbound: VecDeque<(u64, Frame)>,
    failure: Option<String>,
}

impl<'a, M: CanMachine> VirtualLink<'a, M> {
    /// A link to `machine` on HCAN channel `channel`. Frames the ECU sent before now are
    /// dropped.
    pub fn new(machine: &'a mut M, channel: usize) -> Self {
        machine.drain_frames(channel);
        Self {
            machine,
            channel,
            pending: VecDeque::new(),
            inbound: VecDeque::new(),
            failure: None,
        }
    }
}

impl<M: CanMachine> CanLink for VirtualLink<'_, M> {
    fn failure(&self) -> Option<String> {
        self.failure.clone()
    }
    fn now_us(&self) -> u64 {
        self.machine.cycles() / CYCLES_PER_US
    }

    /// The frame reaches the ECU once its bits are through, after any frame the tool
    /// sent before it.
    fn send(&mut self, frame: Frame) {
        let start = self
            .inbound
            .back()
            .map_or(self.machine.cycles(), |&(t, _)| t)
            .max(self.machine.cycles());
        self.inbound.push_back((start + wire_cycles(&frame), frame));
    }

    fn recv(&mut self, timeout_us: u64) -> Option<Frame> {
        let deadline = self.machine.cycles() + timeout_us * CYCLES_PER_US;
        loop {
            while let Some(&(t, f)) = self.inbound.front() {
                if t > self.machine.cycles() {
                    break;
                }
                self.inbound.pop_front();
                self.machine.deliver(self.channel, &f);
            }
            if let Some(f) = self.pending.pop_front() {
                return Some(f);
            }
            if self.machine.cycles() >= deadline {
                return None;
            }
            // About 25 µs of emulation at a time: short next to any diagnostic timeout.
            if let Err(error) = self.machine.run_budget(2_000) {
                self.failure = Some(error);
                return None;
            }
            self.pending.extend(
                self.machine
                    .drain_frames(self.channel)
                    .into_iter()
                    .map(|(_, f)| f),
            );
        }
    }
}

/// How the real-time thread is doing.
#[derive(Debug, Default)]
pub struct Stats {
    /// Backend failure, if execution stopped.
    pub failure: Mutex<Option<String>>,
    /// Emulated CPU cycles.
    pub cycles: AtomicU64,
    /// Wall-clock microseconds since start.
    pub wall_us: AtomicU64,
    /// Microseconds the emulation was behind the wall clock at its worst.
    pub worst_lag_us: AtomicU64,
}

/// The machine running in its own thread, paced to the wall clock (or as fast as it
/// goes), with the bus to it over channels.
pub struct RealTimeEcu<M: CanMachine = Machine> {
    to_ecu: Sender<Frame>,
    pins: Sender<(u32, u32)>,
    from_ecu: Receiver<Frame>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<M>>,
    /// Progress, for showing the real-time factor.
    pub stats: Arc<Stats>,
    /// When it started, for [`CanLink::now_us`].
    start: Instant,
}

/// Frames from the ECU kept for a tool that has not read them; later ones are dropped.
const BACKLOG: usize = 4096;

impl<M: CanMachine> RealTimeEcu<M> {
    /// Starts `machine` on HCAN channel `channel`. With `paced`, emulated time follows
    /// the wall clock; without, it runs flat out.
    pub fn spawn(machine: M, channel: usize, paced: bool) -> Self {
        Self::start(machine, channel, paced, None)
    }

    /// The same on a bench: the ECU can be switched off and on, through [`POWER_PIN`] or
    /// by itself when a tool asks for the boot loader and the application is already
    /// running (the moment someone at a real bench would switch it), and what a tool
    /// writes into it is kept.
    pub fn spawn_bench(machine: M, channel: usize, paced: bool, bench: Bench<M>) -> Self {
        Self::start(machine, channel, paced, Some(bench))
    }

    fn start(mut machine: M, channel: usize, paced: bool, bench: Option<Bench<M>>) -> Self {
        let (to_ecu, ecu_rx) = mpsc::channel::<Frame>();
        let (pins, pin_rx) = mpsc::channel::<(u32, u32)>();
        let (ecu_tx, from_ecu) = mpsc::sync_channel::<Frame>(BACKLOG);
        let stop = Arc::new(AtomicBool::new(false));
        let stats = Arc::new(Stats::default());
        let (stop2, stats2) = (stop.clone(), stats.clone());
        let thread = std::thread::spawn(move || {
            // Both move when the ECU is switched on: its cycles start at 0 again.
            let mut start = Instant::now();
            let mut c0 = machine.cycles();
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
            machine.drain_frames(channel);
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
                        && (!s.on || machine.past_loader())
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
                        .map_or(machine.cycles(), |&(t, _)| t)
                        .max(machine.cycles());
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
                    if t > machine.cycles() {
                        break;
                    }
                    inbound.pop_front();
                    machine.deliver(channel, &f);
                }
                let wall = start.elapsed().as_micros() as u64;
                let target = c0 + wall * CYCLES_PER_US;
                let done = machine.cycles();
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
                if let Err(error) = machine.run_budget(8_000) {
                    *stats2.failure.lock().unwrap_or_else(|e| e.into_inner()) = Some(error);
                    break;
                }
                let bus = machine.drain_bus(channel);
                for (_, f) in bus {
                    match ecu_tx.try_send(f) {
                        Ok(()) | Err(TrySendError::Full(_)) => {}
                        Err(TrySendError::Disconnected(_)) => break,
                    }
                }
                stats2
                    .cycles
                    .store(machine.cycles() - c0, Ordering::Relaxed);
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
    pub fn stop(mut self) -> M {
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

impl<M: CanMachine> CanLink for RealTimeEcu<M> {
    fn failure(&self) -> Option<String> {
        self.stats
            .failure
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone()
    }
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

impl<M: CanMachine> Drop for RealTimeEcu<M> {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// A shared real-time ECU, for several connections one after another.
pub type SharedEcu = Arc<Mutex<RealTimeEcu>>;

#[cfg(test)]
mod backend_tests {
    use super::*;
    #[derive(Default)]
    struct Backend {
        cycles: u64,
        delivered: Vec<(u64, Frame)>,
        out: Vec<(u64, Frame)>,
        fail: bool,
        past_loader: bool,
    }
    impl CanMachine for Backend {
        fn cycles(&self) -> u64 {
            self.cycles
        }
        fn run_budget(&mut self, cycles: u64) -> Result<(), String> {
            if self.fail {
                return Err("backend stopped".into());
            }
            self.cycles += cycles;
            Ok(())
        }
        fn deliver(&mut self, _: usize, frame: &Frame) {
            self.delivered.push((self.cycles, *frame));
            self.out.push((self.cycles, *frame));
        }
        fn drain_frames(&mut self, _: usize) -> Vec<(u64, Frame)> {
            std::mem::take(&mut self.out)
        }
        fn past_loader(&self) -> bool {
            self.past_loader
        }
    }
    #[test]
    fn generic_virtual_backend_observes_inbound_wire_time() {
        let mut backend = Backend::default();
        let f = Frame::standard(0x7e0, &[2, 1, 1, 0, 0, 0, 0, 0]);
        let mut link = VirtualLink::new(&mut backend, 0);
        link.send(f);
        assert_eq!(link.recv(1000), Some(f));
        assert_eq!(link.failure(), None);
        assert!(backend.delivered[0].0 >= wire_cycles(&f));
    }
    #[test]
    fn virtual_backend_failure_is_reported_without_spinning() {
        let mut backend = Backend {
            fail: true,
            ..Backend::default()
        };
        let mut link = VirtualLink::new(&mut backend, 0);
        assert_eq!(link.recv(1000), None);
        assert_eq!(link.failure().as_deref(), Some("backend stopped"));
    }
    #[test]
    fn real_time_backend_failure_closes_frame_channel_and_is_reported() {
        let mut ecu = RealTimeEcu::spawn(
            Backend {
                fail: true,
                ..Backend::default()
            },
            0,
            false,
        );
        assert_eq!(ecu.recv(1_000_000), None);
        assert_eq!(ecu.failure().as_deref(), Some("backend stopped"));
        assert_eq!(ecu.stop().cycles, 0);
    }
    /// Asks a stand-in on a bench for the boot loader; how often it was switched on.
    fn boot_requests(past_loader: bool) -> u64 {
        let built = Arc::new(AtomicU64::new(0));
        let built2 = built.clone();
        let bench = Bench {
            build: Box::new(move |_: &Backend| {
                built2.fetch_add(1, Ordering::Relaxed);
                Ok(Backend::default())
            }),
            version: Box::new(|_| 0),
            save: Box::new(|_| true),
            log: Box::new(|_| {}),
        };
        let machine = Backend {
            past_loader,
            ..Backend::default()
        };
        let mut ecu = RealTimeEcu::spawn_bench(machine, 0, false, bench);
        let f = Frame::standard(0x7e0, &BOOT_REQUEST);
        ecu.send(f);
        assert_eq!(ecu.recv(5_000_000), Some(f), "the request reaches the ECU");
        ecu.stop();
        built.load(Ordering::Relaxed)
    }
    #[test]
    fn generic_bench_switches_on_when_the_application_already_runs() {
        assert_eq!(boot_requests(true), 1);
        assert_eq!(boot_requests(false), 0);
    }
}
