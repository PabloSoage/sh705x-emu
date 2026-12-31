//! The Android app's native side. As in the desktop window (ADR-0004), the emulated ECU
//! runs on a thread of its own that owns the machine ([`Live`]): the app sends it
//! [`Order`]s and reads what it publishes, a status and the engine's history, as one
//! flat array per frame ([`Live::frame`]). [`exports`] is the JNI bridge to
//! `com.varuna.sh705x.Native`.

mod debug;
mod edit;
mod exports;
mod faults;
mod maps;
mod osc;
mod plugins;

use bridge::link::CYCLES_PER_US;
use session::maps::MapTrace;
use session::names::{Name, Profile};
use session::scope::{Scope, TRACES};
use session::{Engine, PlantMode, Session};
use sh7059::Stop;
use std::collections::BTreeMap;
use std::sync::mpsc::{Receiver, RecvTimeoutError, Sender, channel};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// Orders from the app.
#[derive(Clone, Debug, PartialEq)]
pub enum Order {
    /// Run (true) or pause.
    Run(bool),
    /// ECU time per wall-clock time: 1 is real time, 0.001 a tooth at idle about every
    /// second.
    Speed(f64),
    /// The engine speed, rpm (0 stops it).
    Rpm(f64),
    /// A sensor by key, in physical units.
    Sensor(String, f64),
    /// Put the plants around the ECU, or take them away.
    Plants(PlantMode),
    /// Feed the firmware the temperatures of the engine's physics, or stop.
    PhysicsFeed(bool),
    /// Set constants of the engine's physics, `name=value,...`.
    Physics(String),
    /// All sensors and the speed at once: ignition on and still (false) or idling.
    Preset(bool),
    /// Paused, run to the next tooth position (6°).
    NextTooth,
    /// Paused, run to the next edge on the input pins.
    NextEdge,
    /// Trace the maps the firmware reads, or stop.
    TraceMaps(bool),
    /// Watch the pins as waveforms (the oscilloscope), or stop.
    ScopePins(bool),
    /// Stop at the next lookup of this map (its descriptor), or no longer.
    BreakOnMap(Option<u32>),
    /// Name the variables: the sensors, and a profile's parameters if given.
    NameVariables(Option<Profile>),
    /// Map labels, by descriptor.
    LabelMaps(BTreeMap<u32, Name>),
    /// What an ASAP2 file names: variables by address, maps by their cells.
    ImportA2l(session::names::A2l),
    /// Stop at the next test of this fault code (its index), or no longer.
    BreakOnTest(Option<u16>),
    /// Ask the ECU for its confirmed and pending codes.
    ReadCodes,
    /// Descriptions of fault codes, by code.
    DescribeCodes(BTreeMap<String, String>),
    /// Load a plugin: its module, and the file it came from.
    LoadPlugin(Vec<u8>, String),
    /// Unload the plugin at this index.
    UnloadPlugin(usize),
    /// Paused, execute this many instructions (breakpoints still stop it).
    Step(u64),
    /// Replace the PC breakpoints.
    Breakpoints(Vec<u32>),
    /// Show memory from this address.
    Memory(u32),
    /// Show the code from this address, or follow the PC.
    CodeAt(Option<u32>),
    /// Send an ELM327 command line over the emulated CAN bus, in virtual time.
    Elm(String),
    /// The debug tab is open (log the bus, publish the view) or closed.
    Debug(bool),
    /// Write these bytes, each in the flash or the RAM where its address is: a changed
    /// map cell, never the car.
    Poke(Vec<(u32, u8)>),
    /// Set an A/D input: channel, 10-bit code.
    Adc(usize, u16),
    /// Run flat out (true) or follow the wall clock at the speed set.
    FlatOut(bool),
    /// Put a recorded drive on the inputs.
    Drive(session::drive::Drive),
    /// End the thread.
    Quit,
}

/// The maps being traced, as the thread publishes them.
type MapSlot = Arc<Mutex<Option<Arc<Mutex<MapTrace>>>>>;
/// The pins being watched, as the thread publishes them.
type OscSlot = Arc<Mutex<Option<Arc<Mutex<session::osc::Osc>>>>>;
/// The plugins loaded, and what the last load did, as the thread publishes them.
type PluginSlot = Arc<Mutex<(Vec<::plugins::Status>, Option<String>)>>;
/// The debug tab's view, while it is open, as the thread publishes it.
type DebugSlot = Arc<Mutex<Option<debug::DebugView>>>;

/// What the thread published last.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Status {
    /// ECU time, µs.
    pub us: f64,
    /// Crankshaft angle over 720°, NaN with the engine stopped.
    pub crank: f64,
    /// Engine speed, rpm.
    pub rpm: f64,
    /// ECU time over wall time over the last second; 0 paused.
    pub rt_factor: f64,
    /// Running or paused.
    pub running: bool,
    /// ECU time per wall-clock time.
    pub speed: f64,
    /// The plants: 0 off, 1 held, 2 turning on the firmware's torque.
    pub plants: u8,
    /// Why it last stopped other than by being paused, if it did.
    pub stop: Option<String>,
    /// The firmware runs natively: `None` without a library, false while something has
    /// to see every instruction (see [`sh7059::Machine::native`]).
    pub native: Option<bool>,
    /// The A/D inputs, 10-bit codes.
    pub adc: [u16; 32],
    /// Running flat out rather than at the speed set.
    pub flat_out: bool,
    /// Where the recorded drive is, if there is one: seconds into it, and its length.
    pub drive: Option<(f64, f64)>,
    /// The engine's physics as text (see [`engine::physics::report`]), with the plants on.
    pub physics: Vec<String>,
    /// The last cycle's cylinder pressure (see [`curve_text`]); empty with the plants off.
    pub curve: String,
}

/// A cycle's cylinder pressure for the app: peak bar, peak degree, the first point's degree
/// and the degrees between points, then the pressures, all separated by spaces.
pub fn curve_text(c: &engine::physics::Cycle) -> String {
    use std::fmt::Write;
    let t = &c.trace;
    let mut s = format!(
        "{:.1} {:.1} {} {}",
        c.peak_bar,
        c.peak_deg,
        t.from_deg,
        engine::physics::TRACE_DEG
    );
    for (_, bar) in t.points() {
        let _ = write!(s, " {bar:.1}");
    }
    s
}

/// Numbers before the columns in a [`Live::frame`].
pub const HEADER: usize = 10;
/// Numbers in a column: time, crank angle, then each trace's minimum and maximum.
pub const COLUMN: usize = 2 + 2 * TRACES.len();

/// The emulated ECU, running on its thread.
pub struct Live {
    orders: Sender<Order>,
    status: Arc<Mutex<Status>>,
    scope: Arc<Mutex<Scope>>,
    maps: MapSlot,
    osc: OscSlot,
    plugins: PluginSlot,
    debug: DebugSlot,
    edits: Mutex<edit::Edits>,
    thread: Option<JoinHandle<()>>,
}

/// A lock, also if a panic on the other side poisoned it: what it guards is plain data.
fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

impl Live {
    /// Powers on an ECU on `flash` (and `eeprom`, if given), ignition on and the engine
    /// still, paused; with `aot`, the firmware runs from that library built for this flash
    /// and this phone (`sh705x aot-compile --target android-arm64`).
    pub fn open(
        flash: &[u8],
        eeprom: Option<&[u8]>,
        aot: Option<&std::path::Path>,
    ) -> Result<Self, String> {
        let mut m = session::machine(flash, eeprom, board::DEFAULT_LAYOUT)?;
        if let Some(lib) = aot {
            aot::attach(&mut m, lib).map_err(|e| format!("native code: {e}"))?;
        }
        let native = m.native();
        let engine = Engine::ignition_on();
        engine.apply(&mut m);
        let ecu = Session::new(m, engine);
        let (orders, rx) = channel();
        let status = Arc::new(Mutex::new(Status {
            crank: f64::NAN,
            speed: 1.0,
            native,
            ..Status::default()
        }));
        let scope = Arc::new(Mutex::new(Scope::default()));
        let (s2, sc2) = (status.clone(), scope.clone());
        let maps: MapSlot = Arc::default();
        let m2 = maps.clone();
        let osc: OscSlot = Arc::default();
        let o2 = osc.clone();
        let plugins: PluginSlot = Arc::default();
        let p2 = plugins.clone();
        let debug: DebugSlot = Arc::default();
        let d2 = debug.clone();
        let thread = std::thread::Builder::new()
            .name("ecu".into())
            .spawn(move || run(ecu, rx, s2, sc2, m2, o2, p2, d2))
            .map_err(|e| e.to_string())?;
        Ok(Self {
            orders,
            status,
            scope,
            maps,
            osc,
            plugins,
            debug,
            edits: Mutex::new(edit::Edits::new(flash)),
            thread: Some(thread),
        })
    }

    /// The debug tab's view as text ([`debug::DebugView::text`]), or an empty string
    /// before the thread has published one.
    pub fn debug_text(&self) -> String {
        lock(&self.debug)
            .as_ref()
            .map(debug::DebugView::text)
            .unwrap_or_default()
    }

    /// Sends an order; it is lost only if the thread has ended.
    pub fn send(&self, o: Order) {
        let _ = self.orders.send(o);
    }

    /// What the thread published last.
    pub fn status(&self) -> Status {
        lock(&self.status).clone()
    }

    /// The status and the last `window_us` of history, as one array:
    ///
    /// - [`HEADER`] numbers: ECU time (µs), crank angle, rpm, real-time factor, running
    ///   (1/0), speed, plants (0/1/2), the columns that follow, the pulses after them,
    ///   native code (-1 without a library, 0 off, 1 on);
    /// - the window in up to `columns` columns of [`COLUMN`] numbers each: the time of
    ///   the column's last sample, its crank angle, then each trace's minimum and
    ///   maximum over the column, so a move faster than a column still shows;
    /// - the channel 8 pulses that end inside the window: output, start, end (µs).
    pub fn frame(&self, window_us: f64, columns: usize) -> Vec<f64> {
        let st = self.status();
        let sc = lock(&self.scope);
        let now = sc.samples.back().map_or(st.us, |s| s.us);
        let from = now - window_us;
        let mut cols: Vec<f64> = Vec::new();
        let mut n = 0;
        let mut current: Option<usize> = None;
        let first = sc.samples.partition_point(|s| s.us < from);
        for s in sc.samples.range(first..) {
            let col = (((s.us - from) / window_us * columns as f64) as usize)
                .min(columns.saturating_sub(1));
            if current != Some(col) {
                current = Some(col);
                n += 1;
                cols.extend([s.us, s.crank as f64]);
                cols.extend(std::iter::repeat_n(f64::NAN, 2 * TRACES.len()));
            }
            let at = cols.len() - COLUMN;
            cols[at] = s.us;
            cols[at + 1] = s.crank as f64;
            for (k, &v) in s.v.iter().enumerate() {
                let (lo, hi) = (at + 2 + 2 * k, at + 3 + 2 * k);
                cols[lo] = cols[lo].min(v as f64);
                cols[hi] = cols[hi].max(v as f64);
            }
        }
        let pulses: Vec<f64> = sc
            .pulses
            .iter()
            .filter(|p| p.2 >= from)
            .flat_map(|&(k, a, b)| [k as f64, a, b])
            .collect();
        let mut out = Vec::with_capacity(HEADER + cols.len() + pulses.len());
        out.extend([
            now,
            st.crank,
            st.rpm,
            st.rt_factor,
            if st.running { 1.0 } else { 0.0 },
            st.speed,
            st.plants as f64,
            n as f64,
            (pulses.len() / 3) as f64,
            st.native.map_or(-1.0, |on| if on { 1.0 } else { 0.0 }),
        ]);
        out.extend(cols);
        out.extend(pulses);
        out
    }
}

impl Drop for Live {
    fn drop(&mut self) {
        self.send(Order::Quit);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// The traces, one per line: name, a tab, unit.
pub fn traces() -> String {
    TRACES
        .iter()
        .map(|t| format!("{}\t{}", t.name, t.unit))
        .collect::<Vec<_>>()
        .join("\n")
}

/// Runs the machine until told to quit, as the desktop window does (`gui` emu), always
/// paced to the wall clock.
#[allow(clippy::too_many_arguments)] // one slot per thing the thread publishes
fn run(
    mut ecu: Session,
    orders: Receiver<Order>,
    status: Arc<Mutex<Status>>,
    scope: Arc<Mutex<Scope>>,
    maps: MapSlot,
    osc: OscSlot,
    plugins: PluginSlot,
    debug_view: DebugSlot,
) {
    let mut dbg = debug::Debugger::default();
    let mut flat_out = false;
    let mut running = false;
    let mut speed = 1.0f64;
    let mut stop: Option<Stop> = None;
    let (mut pace_cycle, mut pace_wall) = (ecu.m.cpu.cycles, Instant::now());
    let (mut rt_cycle, mut rt_wall, mut rt_factor) = (ecu.m.cpu.cycles, Instant::now(), 0.0);
    let mut published = Instant::now() - Duration::from_secs(1);
    loop {
        let first = if running {
            orders.try_recv().ok()
        } else {
            match orders.recv_timeout(Duration::from_millis(30)) {
                Ok(o) => Some(o),
                Err(RecvTimeoutError::Timeout) => None,
                Err(RecvTimeoutError::Disconnected) => return,
            }
        };
        let mut next = first;
        while let Some(o) = next.take() {
            match o {
                Order::Run(r) => {
                    running = r;
                    if r {
                        stop = None;
                        ecu.resync();
                        (pace_cycle, pace_wall) = (ecu.m.cpu.cycles, Instant::now());
                    }
                }
                Order::Speed(s) => {
                    speed = s.clamp(1e-4, 1.0);
                    (pace_cycle, pace_wall) = (ecu.m.cpu.cycles, Instant::now());
                }
                Order::Rpm(r) => ecu.set_rpm(r),
                Order::Sensor(k, v) => {
                    let _ = ecu.set_sensor(&k, v);
                }
                Order::Plants(p) => ecu.set_plants(p),
                Order::PhysicsFeed(on) => ecu.set_physics_feed(on),
                Order::Physics(list) => {
                    let _ = ecu.set_physics(&list);
                }
                Order::Preset(idle) => ecu.preset(idle),
                Order::NextTooth => {
                    running = false;
                    stop = ecu.next_tooth();
                }
                Order::NextEdge => {
                    running = false;
                    stop = ecu.next_edge();
                }
                Order::TraceMaps(on) => {
                    ecu.trace_maps(on);
                    *lock(&maps) = ecu.maps.clone();
                }
                Order::ScopePins(on) => {
                    ecu.scope_pins(on);
                    *lock(&osc) = ecu.osc.clone();
                }
                Order::BreakOnMap(d) => ecu.break_on_map(d),
                Order::NameVariables(p) => {
                    ecu.name_variables(p.as_ref());
                    (pace_cycle, pace_wall) = (ecu.m.cpu.cycles, Instant::now());
                }
                Order::LabelMaps(l) => ecu.label_maps(l),
                Order::ImportA2l(a) => {
                    ecu.import_a2l(&a);
                }
                Order::BreakOnTest(i) => ecu.break_on_test(i),
                Order::ReadCodes => {
                    ecu.read_codes();
                    (pace_cycle, pace_wall) = (ecu.m.cpu.cycles, Instant::now());
                }
                Order::DescribeCodes(t) => ecu.describe_codes(t),
                Order::LoadPlugin(wasm, file) => {
                    let note = match ecu.plugins.load(&wasm, &file) {
                        Ok(i) => {
                            format!("{file}: loaded ({})", ecu.plugins.plugins[i].manifest.name)
                        }
                        Err(e) => format!("{file}: {e}"),
                    };
                    lock(&plugins).1 = Some(note);
                }
                Order::UnloadPlugin(i) => ecu.plugins.unload(i),
                Order::Step(n) => {
                    running = false;
                    stop = Some(ecu.step(n));
                }
                Order::Breakpoints(b) => {
                    dbg.breakpoints = b.clone();
                    ecu.set_breakpoints(b);
                }
                Order::Memory(a) => dbg.mem_addr = a & !0xF,
                Order::CodeAt(a) => dbg.code_at = a.map(|a| a & !1),
                Order::Elm(line) => {
                    dbg.console.line(&mut ecu, &mut dbg.can, &line);
                    (pace_cycle, pace_wall) = (ecu.m.cpu.cycles, Instant::now());
                }
                Order::Poke(bytes) => {
                    for &(a, v) in &bytes {
                        if !ecu.m.chip.poke_rom(a, v) {
                            ecu.m.chip.poke_ram(a, v);
                        }
                    }
                    if let Some(t) = &ecu.maps {
                        let written: Vec<u32> = bytes.iter().map(|b| b.0).collect();
                        lock(t).reread(&ecu.m.chip, &written);
                    }
                }
                Order::Adc(c, v) => {
                    if let Some(x) = ecu.m.chip.adc.input.get_mut(c) {
                        *x = v.min(1023);
                    }
                }
                Order::FlatOut(f) => {
                    flat_out = f;
                    (pace_cycle, pace_wall) = (ecu.m.cpu.cycles, Instant::now());
                }
                Order::Drive(d) => {
                    ecu.preset(true);
                    ecu.start_drive(d);
                }
                Order::Debug(on) => {
                    dbg.on = on;
                    if !on {
                        *lock(&debug_view) = None;
                    }
                }
                Order::Quit => return,
            }
            next = orders.try_recv().ok();
        }
        if running {
            let wall_us = pace_wall.elapsed().as_micros() as f64;
            let ahead = !flat_out
                && (ecu.m.cpu.cycles - pace_cycle) as f64 > wall_us * CYCLES_PER_US as f64 * speed;
            if ahead {
                std::thread::sleep(Duration::from_micros(500));
            } else {
                // Slowed down, in smaller slices, so the teeth come one by one.
                let slice = if flat_out {
                    40_000
                } else {
                    (40_000.0 * speed).max(200.0) as u64
                };
                let s = ecu.run(slice);
                if s != Stop::Count {
                    running = false;
                    stop = Some(s);
                }
            }
        }
        if dbg.on {
            dbg.can.collect(&mut ecu.m);
        } else {
            // Nobody reads the bus: what the ECU and the other nodes sent is dropped.
            ecu.m.chip.hcan.ch[0].outbox.clear();
            ecu.m.chip.heard.clear();
        }
        if rt_wall.elapsed() >= Duration::from_secs(1) {
            let w = rt_wall.elapsed().as_secs_f64();
            rt_factor = (ecu.m.cpu.cycles - rt_cycle) as f64 / (CYCLES_PER_US as f64 * 1e6) / w;
            (rt_cycle, rt_wall) = (ecu.m.cpu.cycles, Instant::now());
        }
        ecu.sample(&mut lock(&scope), !running);
        if published.elapsed() >= Duration::from_millis(30) {
            let m = &ecu.m;
            *lock(&status) = Status {
                us: m.cpu.cycles as f64 / CYCLES_PER_US as f64,
                crank: m.chip.crank_angle(m.cpu.cycles).unwrap_or(f64::NAN),
                rpm: ecu.engine.rpm,
                rt_factor: if running { rt_factor } else { 0.0 },
                running,
                speed,
                plants: match ecu.plant_mode {
                    PlantMode::Off => 0,
                    PlantMode::Held => 1,
                    PlantMode::Turning => 2,
                },
                stop: stop.filter(|s| *s != Stop::Count).map(|s| format!("{s:?}")),
                native: m.native(),
                adc: m.chip.adc.input,
                flat_out,
                drive: ecu.drive().map(|d| (d.t, d.seconds)),
                curve: ecu
                    .plant
                    .as_ref()
                    .and_then(|p| p.physics.as_ref())
                    .map(|s| curve_text(&s.cycle))
                    .unwrap_or_default(),
                physics: ecu
                    .plant
                    .as_ref()
                    .and_then(|p| {
                        p.thermal.map(|t| {
                            engine::physics::report(p.physics.as_ref(), &t, p.maxima.as_ref())
                        })
                    })
                    .unwrap_or_default(),
            };
            lock(&plugins).0 = ecu.plugins.status();
            if dbg.on {
                *lock(&debug_view) = Some(dbg.view(&ecu));
            }
            published = Instant::now();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The flash in `SH705X_FLASH`, or `None` to skip.
    fn flash() -> Option<Vec<u8>> {
        std::env::var("SH705X_FLASH")
            .ok()
            .map(|p| std::fs::read(p).expect("SH705X_FLASH"))
    }

    fn wait_for(live: &Live, what: impl Fn(&Status) -> bool) -> Status {
        let t = Instant::now();
        loop {
            let s = live.status();
            if what(&s) {
                return s;
            }
            assert!(t.elapsed() < Duration::from_secs(60), "timed out: {s:?}");
            std::thread::sleep(Duration::from_millis(20));
        }
    }

    #[test]
    fn a_bad_image_is_refused() {
        assert!(Live::open(&[0; 16], None, None).is_err());
    }

    #[test]
    fn a_library_that_does_not_load_is_named() {
        let Some(img) = flash() else {
            eprintln!("SKIPPED (needs a local dump) {}:{}", file!(), line!());
            return;
        };
        let lib = std::env::temp_dir().join("sh705x-android-not-a-library.so");
        std::fs::write(&lib, b"not a library").unwrap();
        let e = Live::open(&img, None, Some(&lib)).err().expect("refused");
        assert!(e.starts_with("native code: "), "{e}");
    }

    /// The debug view as published, once `what` holds of its text.
    fn wait_debug(live: &Live, what: impl Fn(&str) -> bool) -> String {
        let t = Instant::now();
        loop {
            let s = live.debug_text();
            if what(&s) {
                return s;
            }
            assert!(t.elapsed() < Duration::from_secs(20), "timed out: {s}");
            std::thread::sleep(Duration::from_millis(20));
        }
    }

    #[test]
    fn the_debug_tab_steps_stops_and_shows_the_machine() {
        // A loop at the reset vector: ADD #1,R1; BRA loop; NOP.
        let mut img = vec![0u8; sh7059::ROM_SIZE];
        img[0..4].copy_from_slice(&0x0000_1000u32.to_be_bytes());
        img[4..8].copy_from_slice(&0xFFFF_BFF0u32.to_be_bytes());
        for (i, c) in [0x7101u16, 0xAFFD, 0x0009].iter().enumerate() {
            img[0x1000 + 2 * i..0x1002 + 2 * i].copy_from_slice(&c.to_be_bytes());
        }
        let live = Live::open(&img, None, None).unwrap();
        live.send(Order::Debug(true));
        live.send(Order::Step(30));
        let t = wait_debug(&live, |t| t.contains("\t30\t"));
        let s: Vec<&str> = t.split(debug::SECTION).collect();
        assert_eq!(s.len(), 7);
        assert!(s[1].contains("R1  0000000A"), "{}", s[1]);
        assert!(s[2].contains("00001000\t7101\tADD"), "{}", s[2]);
        // A breakpoint on the loop's first instruction stops a run.
        live.send(Order::Step(1));
        live.send(Order::Breakpoints(vec![0x1000]));
        live.send(Order::Run(true));
        wait_for(&live, |s| s.stop.as_deref() == Some("Breakpoint"));
        // Not the view after the first 30 steps, which was at the same address.
        let t = wait_debug(&live, |t| {
            t.starts_with("00001000\t") && !t.starts_with("00001000\t30\t")
        });
        let head = t.split(debug::SECTION).next().unwrap();
        assert!(head.ends_with("\t00001000"), "breakpoints listed: {head}");
        // The memory window, from the reset vector.
        live.send(Order::Memory(0));
        let t = wait_debug(&live, |t| t.contains("00000000  00 00 10 00"));
        assert!(
            t.split(debug::SECTION)
                .nth(3)
                .unwrap()
                .starts_with("00000000")
        );
        // Closed, nothing is published.
        live.send(Order::Debug(false));
        wait_debug(&live, str::is_empty);
    }

    /// On the Astra's flash: a cell changed reads back in the trace and the saved flash,
    /// a revert puts it back, and a compared flash with that cell changed lists the map
    /// under DIFF.
    #[test]
    fn a_map_cell_is_changed_put_back_and_compared() {
        let Some(img) = flash() else {
            eprintln!("SKIPPED (needs a local dump) {}:{}", file!(), line!());
            return;
        };
        let live = Live::open(&img, None, None).unwrap();
        live.send(Order::TraceMaps(true));
        live.send(Order::Preset(true));
        live.send(Order::Run(true));
        wait_for(&live, |s| s.us > 1e6);
        // A map stored in the flash with byte or word cells, as the firmware read it.
        let (desc, map) = live
            .with_maps(|t| {
                t.seen.iter().find_map(|(&d, s)| {
                    let m = s.map.clone()?;
                    ((m.z_at as usize) < img.len() && m.cell != session::maps::Cell::Float)
                        .then_some((d, m))
                })
            })
            .flatten()
            .expect("a stored integer map was read");
        let old = map.z[0];
        let new = old + map.scale;
        assert_eq!(live.set_cell(desc, 0, 0, &format!("{new}")), "");
        assert_eq!(live.cells_edited(desc), 1);
        let edited = live.edited_flash();
        assert_ne!(edited, img, "the saved flash carries the change");
        let at = map.z_at as usize;
        let w = map.cell.bytes() as usize;
        assert_eq!(edited[at..at + w], map.encode(new).unwrap()[..]);
        // The running ECU reads it: the trace rereads the cell.
        let t = Instant::now();
        while live
            .with_maps(|t| t.seen[&desc].map.as_ref().map(|m| m.z[0]))
            .flatten()
            != Some(new)
        {
            assert!(t.elapsed() < Duration::from_secs(20), "not reread");
            std::thread::sleep(Duration::from_millis(20));
        }
        assert!(
            live.map_list(&format!("{desc:06X}")).ends_with("\t-1\t1"),
            "no compared flash, one cell edited"
        );
        assert_eq!(live.revert_map(desc), "");
        assert_eq!(live.edited_flash(), img);
        assert_eq!(live.maps_edited(), 0);
        // Another flash with that cell changed: the map is listed under DIFF.
        assert!(live.compare_with("short.bin", vec![0; 4]).contains("bytes"));
        assert_eq!(live.compare_with("other.bin", edited), "");
        assert_eq!(live.compared(), "other.bin");
        let diff = live.map_list("DIFF");
        assert!(diff.starts_with(&format!("{desc:06X}")), "{diff}");
        assert!(diff.lines().next().unwrap().ends_with("\t1\t0"), "{diff}");
    }

    #[test]
    fn the_traces_are_named_with_their_units() {
        let t = traces();
        assert_eq!(t.lines().count(), TRACES.len());
        assert!(t.starts_with("engine speed\trpm"));
    }

    #[test]
    fn it_idles_on_its_torque_and_frames_the_history() {
        let Some(img) = flash() else {
            eprintln!("SKIPPED (needs a local dump) {}:{}", file!(), line!());
            return;
        };
        let live = Live::open(&img, None, None).unwrap();
        live.send(Order::Preset(true));
        live.send(Order::Plants(PlantMode::Turning));
        live.send(Order::Run(true));
        // Two seconds of ECU time: the crankshaft is turning on the firmware's torque.
        let s = wait_for(&live, |s| s.us > 2e6);
        assert!(s.running && s.plants == 2 && s.crank.is_finite(), "{s:?}");
        assert!(s.rpm > 300.0, "{s:?}");
        let f = live.frame(100_000.0, 50);
        let (cols, pulses) = (f[7] as usize, f[8] as usize);
        assert_eq!(f[9], -1.0, "no native library");
        assert!(cols > 0 && cols <= 50, "{cols}");
        assert_eq!(f.len(), HEADER + cols * COLUMN + pulses * 3);
        // Each column's minimum is at most its maximum, and times go forward.
        let col = |c: usize| &f[HEADER + c * COLUMN..HEADER + (c + 1) * COLUMN];
        for c in 0..cols {
            let x = col(c);
            for k in 0..TRACES.len() {
                let (lo, hi) = (x[2 + 2 * k], x[3 + 2 * k]);
                assert!(lo.is_nan() || lo <= hi);
            }
            if c > 0 {
                assert!(x[0] > col(c - 1)[0]);
            }
        }
        // Paused, a tooth at a time.
        live.send(Order::Run(false));
        let a = wait_for(&live, |s| !s.running).crank;
        live.send(Order::NextTooth);
        let b = wait_for(&live, |s| s.crank != a).crank;
        let turned = (b - a).rem_euclid(720.0);
        assert!(turned > 0.0 && turned < 12.0, "{a} -> {b}");
    }

    #[test]
    fn the_maps_read_as_the_app_lays_them_out() {
        let Some(img) = flash() else {
            eprintln!("SKIPPED (needs a local dump) {}:{}", file!(), line!());
            return;
        };
        let live = Live::open(&img, None, None).unwrap();
        live.send(Order::Preset(true));
        live.send(Order::TraceMaps(true));
        live.send(Order::Speed(1.0));
        live.send(Order::Run(true));
        // The boost target (resultados fase 7) among the maps read.
        let t = Instant::now();
        while !live.map_list("09DADC").starts_with("09DADC") {
            assert!(t.elapsed() < Duration::from_secs(60), "timed out");
            std::thread::sleep(Duration::from_millis(50));
        }
        assert!(live.maps_status().contains("routines 3D 7128, 2D 70B4"));
        let d = live.map_data(0x9DADC);
        let (nx, ny, trail) = (d[1] as usize, d[2] as usize, d[7] as usize);
        assert_eq!((d[0], nx, ny), (3.0, 20, 20));
        assert_eq!(
            d.len(),
            crate::maps::MAP_HEADER + nx + ny + nx * ny + 3 * trail
        );
        let text = live.map_text(0x9DADC);
        assert!(text.contains("from 03D852"), "{text}");
        assert!(text.contains("engine speed (routine 00D432)"), "{text}");
        assert!(live.map_data(0x1234).is_empty());
        // The codes, traced with the maps.
        assert!(
            live.codes_status().starts_with("202 codes"),
            "{}",
            live.codes_status()
        );
        assert!(live.code_list("P0101", false, false).contains("	P0101	"));
        let p0101 = live.code_text(2);
        assert!(p0101.contains("which reads 09A13C"), "{p0101}");
        // The oscilloscope: crank and SCV over 10 ms, held on the crank.
        live.send(Order::ScopePins(true));
        let t = Instant::now();
        let f = loop {
            let f = live.osc_frame(10_000.0, 0, true, 0.2, 0b1001);
            if f.get(3) == Some(&1.0) {
                break f;
            }
            assert!(t.elapsed() < Duration::from_secs(60), "no trigger");
            std::thread::sleep(Duration::from_millis(50));
        };
        assert_eq!((f[0], f[2]), (10_000.0, 2.0));
        assert!(Live::osc_channels().starts_with("crank (TI0A)"));
    }
}
