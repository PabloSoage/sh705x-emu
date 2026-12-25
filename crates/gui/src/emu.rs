//! The emulation thread: it owns the machine, takes orders from the interface over a
//! channel, and publishes a snapshot about every 30 ms (ADR-0004).

use bridge::link::CYCLES_PER_US;
use engine::plants::State;
use session::Session;
pub use session::debug::{CanEvent, Origin};
use session::debug::{CanLog, Console};
use session::scope::Scope;
pub use session::{Engine, PlantMode};
use sh2e::Cpu;
use sh7059::{Machine, Stop};
use std::collections::VecDeque;
use std::sync::mpsc::{Receiver, RecvTimeoutError};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// Orders from the interface.
#[derive(Clone, Debug)]
pub enum Cmd {
    /// Run until paused or stopped.
    Run,
    /// Pause.
    Pause,
    /// Execute this many instructions (breakpoints still stop it).
    Step(u64),
    /// Replace the PC breakpoints.
    Breakpoints(Vec<u32>),
    /// Set an A/D input (channel, 10-bit code).
    Adc(usize, u16),
    /// Set a sensor by key, in physical units.
    Sensor(&'static str, f64),
    /// Set the engine speed, rpm (0 stops it).
    Rpm(f64),
    /// All sensors and the speed at once: ignition on and still (false) or idling.
    Preset(bool),
    /// Show memory from this address.
    Memory(u32),
    /// Paused, run until the next edge on the input pins (crank, cam or MAF) has
    /// reached the chip; breakpoints still stop it.
    NextEdge,
    /// Paused, run until the crankshaft has turned to the next tooth position (6°) and
    /// its edge has reached the chip; breakpoints still stop it.
    NextTooth,
    /// Follow the wall clock (true) or run flat out.
    RealTime(bool),
    /// ECU time per wall-clock time when following the wall clock: 1 is real time,
    /// 0.001 shows a tooth at idle about every second.
    Speed(f64),
    /// Put a recorded drive on the inputs.
    Drive(session::drive::Drive),
    /// Run flat out to this ECU time (ms since power-on), then follow the wall clock at
    /// this speed.
    SlowAt(f64, f64),
    /// Send an ELM327 command line over the emulated CAN bus, in virtual time.
    Elm(String),
    /// Put the plants around the ECU, or take them away.
    Plants(PlantMode),
    /// Feed the firmware the temperatures of the engine's physics, or stop.
    PhysicsFeed(bool),
    /// Set constants of the engine's physics, `name=value,...`.
    Physics(String),
    /// Start the physics' highest values again.
    ClearMaxima,
    /// Trace the maps the firmware reads, or stop.
    TraceMaps(bool),
    /// Watch the pins as waveforms (the oscilloscope), or stop.
    ScopePins(bool),
    /// Stop at the next lookup of this map (its descriptor), or no longer.
    BreakOnMap(Option<u32>),
    /// Name the variables the maps read and give: the sensors, and a profile's
    /// parameters if given.
    NameVariables(Option<session::names::Profile>),
    /// Map labels, by descriptor.
    LabelMaps(std::collections::BTreeMap<u32, session::names::Name>),
    /// What an ASAP2 file names: variables by address, maps by their cells.
    ImportA2l(session::names::A2l),
    /// Stop at the next test of this fault code (its index), or no longer.
    BreakOnTest(Option<u16>),
    /// Ask the ECU for its confirmed and pending codes.
    ReadCodes,
    /// Descriptions of fault codes, by code.
    DescribeCodes(std::collections::BTreeMap<String, String>),
    /// Write these bytes, each in the flash or the RAM where its address is: a tool
    /// changing calibration data, never the car.
    Poke(Vec<(u32, u8)>),
    /// Load a plugin: its module, and the file it came from.
    LoadPlugin(Vec<u8>, String),
    /// Unload the plugin at this index.
    UnloadPlugin(usize),
    /// Record which instructions run (for the flash map), or stop.
    Coverage(bool),
    /// End the thread.
    Quit,
}

/// What the interface shows, as of the last publication.
#[derive(Clone, Debug)]
pub struct Snapshot {
    /// Selected microcontroller.
    pub model: sh7059::Model,
    /// Watchdog resets and most recent cause.
    pub reset_count: u64,
    /// Most recent internal reset.
    pub last_reset: Option<sh7059::wdt::ResetCause>,
    /// Unsupported hardware accesses observed so far.
    pub unsupported_accesses: u64,
    /// The CPU.
    pub cpu: Cpu,
    /// Running or paused.
    pub running: bool,
    /// Why it last stopped.
    pub stop: Option<Stop>,
    /// Interrupts taken, per vector, for the vectors that have any.
    pub interrupts: Vec<session::debug::Interrupt>,
    /// The latest CAN frames, oldest first.
    pub can: VecDeque<CanEvent>,
    /// Address of the memory window.
    pub mem_addr: u32,
    /// The memory window.
    pub mem: Vec<u8>,
    /// Emulated time over wall time over the last second.
    pub rt_factor: f64,
    /// A/D inputs.
    pub adc: [u16; 32],
    /// ECU time per wall-clock time when following it.
    pub speed: f64,
    /// The crankshaft angle, degrees over 720, if the engine turns.
    pub crank_angle: Option<f64>,
    /// The next edge on the input pins.
    pub next_edge: Option<sh7059::pins::Edge>,
    /// Following the wall clock.
    pub real_time: bool,
    /// The ELM327 console: commands and answers.
    pub console: Vec<String>,
    /// Bytes sent and received on each SCI channel.
    pub sci: [(usize, usize); 5],
    /// The firmware runs natively (`--aot`): `None` without a library, false while
    /// something has to see every instruction (see [`sh7059::Machine::native`]).
    pub native: Option<bool>,
    /// The engine as set: speed and sensors.
    pub engine: Engine,
    /// The plants around the ECU.
    pub plant_mode: PlantMode,
    /// Whether the firmware's release is one known.
    pub known: bool,
    /// What they gave last, if they are on.
    pub plant: Option<State>,
    /// Whether the engine's physics feeds the firmware its temperatures.
    pub physics_feed: bool,
    /// Whether the turbocharger's shaft gives the boost.
    pub physics_shaft: bool,
    /// Where the drive is, if there is one.
    pub drive: Option<session::drive::Moment>,
    /// The history the engine view draws (the same one in every snapshot).
    pub scope: Arc<Mutex<Scope>>,
    /// The variables watched, with their history (the same list in every snapshot; the
    /// window adds and removes them, this thread samples them).
    pub variables: Arc<Mutex<session::watch::Watchlist>>,
    /// The maps the firmware reads, while they are traced.
    pub maps: Option<Arc<Mutex<session::maps::MapTrace>>>,
    /// What the next stop waits for.
    pub watch: Option<session::Watch>,
    /// The pins as waveforms, while the oscilloscope is on.
    pub osc: Option<Arc<Mutex<session::osc::Osc>>>,
    /// The flash addresses of the instructions run since coverage was turned on, renewed
    /// about once a second, while it is on.
    pub covered: Option<Arc<Vec<u32>>>,
    /// The plugins loaded.
    pub plugins: Vec<plugins::Status>,
    /// What the last plugin load did.
    pub plugin_note: Option<String>,
}

/// Frames kept for the CAN view.
const CAN_KEPT: usize = 400;
/// Bytes in the memory window.
pub const MEM_WINDOW: u32 = 256;

/// Runs the machine until told to quit.
pub fn run(m: Machine, engine: Engine, cmds: Receiver<Cmd>, shared: Arc<Mutex<Snapshot>>) {
    let mut ecu = Session::new(m, engine);
    let mut running = false;
    let mut real_time = true;
    let mut speed = 1.0f64;
    // Flat out to this cycle, then at this speed.
    let mut slow_at: Option<(u64, f64)> = None;
    let mut stop = None;
    let mut mem_addr = ecu.m.chip.spec().ram_base;
    let mut can = CanLog {
        kept: CAN_KEPT,
        ..CanLog::default()
    };
    let mut console = Console::default();
    // Pacing: the cycle and wall-clock instant real time is measured from.
    let (mut pace_cycle, mut pace_wall) = (ecu.m.cpu.cycles, Instant::now());
    // Real-time factor over the last second.
    let (mut rt_cycle, mut rt_wall, mut rt_factor) = (ecu.m.cpu.cycles, Instant::now(), 0.0);
    let mut published = Instant::now() - Duration::from_secs(1);
    let scope = shared.lock().expect("snapshot lock").scope.clone();
    let variables = shared.lock().expect("snapshot lock").variables.clone();
    let mut plugin_note = None;
    let mut rates = session::debug::InterruptRates::default();
    let mut covered: Option<Arc<Vec<u32>>> = None;
    let mut covered_at = Instant::now();
    loop {
        // Orders: wait for one while paused, take what is there while running.
        let first = if running {
            cmds.try_recv().ok()
        } else {
            match cmds.recv_timeout(Duration::from_millis(30)) {
                Ok(c) => Some(c),
                Err(RecvTimeoutError::Timeout) => None,
                Err(RecvTimeoutError::Disconnected) => return,
            }
        };
        let mut next = first;
        while let Some(c) = next.take() {
            if ecu.mode == session::SessionMode::BareChip
                && matches!(
                    &c,
                    Cmd::Sensor(..)
                        | Cmd::Rpm(..)
                        | Cmd::Preset(..)
                        | Cmd::Plants(..)
                        | Cmd::TraceMaps(..)
                        | Cmd::BreakOnMap(..)
                        | Cmd::NameVariables(..)
                        | Cmd::LabelMaps(..)
                        | Cmd::BreakOnTest(..)
                        | Cmd::ReadCodes
                        | Cmd::ImportA2l(..)
                        | Cmd::PhysicsFeed(..)
                        | Cmd::Physics(..)
                        | Cmd::ClearMaxima
                        | Cmd::Drive(..)
                        | Cmd::DescribeCodes(..)
                        | Cmd::NextTooth
                )
            {
                next = cmds.try_recv().ok();
                continue;
            }
            match c {
                Cmd::Run => {
                    running = true;
                    stop = None;
                    ecu.resync();
                    (pace_cycle, pace_wall) = (ecu.m.cpu.cycles, Instant::now());
                }
                Cmd::Pause => running = false,
                Cmd::Step(n) => {
                    running = false;
                    stop = Some(ecu.step(n));
                }
                Cmd::Breakpoints(b) => ecu.set_breakpoints(b),
                Cmd::TraceMaps(on) => ecu.trace_maps(on),
                Cmd::ScopePins(on) => ecu.scope_pins(on),
                Cmd::BreakOnMap(d) => ecu.break_on_map(d),
                Cmd::NameVariables(p) => {
                    ecu.name_variables(p.as_ref());
                    (pace_cycle, pace_wall) = (ecu.m.cpu.cycles, Instant::now());
                }
                Cmd::LabelMaps(l) => ecu.label_maps(l),
                Cmd::ImportA2l(a) => {
                    ecu.import_a2l(&a);
                }
                Cmd::BreakOnTest(i) => ecu.break_on_test(i),
                Cmd::ReadCodes => {
                    ecu.read_codes();
                    (pace_cycle, pace_wall) = (ecu.m.cpu.cycles, Instant::now());
                }
                Cmd::DescribeCodes(t) => ecu.describe_codes(t),
                Cmd::LoadPlugin(wasm, file) => {
                    plugin_note = Some(match ecu.plugins.load(&wasm, &file) {
                        Ok(i) => {
                            format!("{file}: loaded ({})", ecu.plugins.plugins[i].manifest.name)
                        }
                        Err(e) => format!("{file}: {e}"),
                    });
                }
                Cmd::UnloadPlugin(i) => ecu.plugins.unload(i),
                Cmd::Poke(bytes) => {
                    for &(a, v) in &bytes {
                        if !ecu.m.chip.poke_rom(a, v) {
                            ecu.m.chip.poke_ram(a, v);
                        }
                    }
                    if let Some(t) = &ecu.maps {
                        let written: Vec<u32> = bytes.iter().map(|b| b.0).collect();
                        t.lock()
                            .expect("map trace lock")
                            .reread(&ecu.m.chip, &written);
                    }
                }
                Cmd::Adc(c, v) if c < 32 && v <= 1023 => ecu.m.chip.adc.input[c] = v,
                Cmd::Adc(..) => {}
                Cmd::Sensor(k, v) => {
                    let _ = ecu.set_sensor(k, v);
                }
                Cmd::Rpm(r) => ecu.set_rpm(r),
                Cmd::Plants(mode) => ecu.set_plants(mode),
                Cmd::PhysicsFeed(on) => ecu.set_physics_feed(on),
                Cmd::Physics(list) => {
                    let _ = ecu.set_physics(&list);
                }
                Cmd::ClearMaxima => ecu.clear_maxima(),
                Cmd::Preset(idle) => ecu.preset(idle),
                Cmd::Drive(d) => ecu.start_drive(d),
                Cmd::Memory(a) => mem_addr = a,
                Cmd::SlowAt(ms, v) => {
                    slow_at = Some(((ms.max(0.0) * 1000.0) as u64 * CYCLES_PER_US, v));
                    real_time = false;
                }
                Cmd::RealTime(r) => {
                    slow_at = None;
                    real_time = r;
                    (pace_cycle, pace_wall) = (ecu.m.cpu.cycles, Instant::now());
                }
                Cmd::Speed(s) => {
                    slow_at = None;
                    speed = s.clamp(1e-4, 1.0);
                    (pace_cycle, pace_wall) = (ecu.m.cpu.cycles, Instant::now());
                }
                Cmd::NextEdge => {
                    running = false;
                    stop = ecu.next_edge();
                }
                Cmd::NextTooth => {
                    running = false;
                    stop = ecu.next_tooth();
                }
                Cmd::Elm(line) => {
                    console.line(&mut ecu, &mut can, &line);
                    (pace_cycle, pace_wall) = (ecu.m.cpu.cycles, Instant::now());
                }
                Cmd::Coverage(on) => {
                    if on && ecu.m.coverage.is_none() {
                        ecu.m.enable_coverage();
                        covered = Some(Arc::default());
                    } else if !on {
                        ecu.m.coverage = None;
                        covered = None;
                    }
                }
                Cmd::Quit => return,
            }
            next = cmds.try_recv().ok();
        }
        if let Some((at, v)) = slow_at
            && ecu.m.cpu.cycles >= at
        {
            slow_at = None;
            real_time = true;
            speed = v.clamp(1e-4, 1.0);
            (pace_cycle, pace_wall) = (ecu.m.cpu.cycles, Instant::now());
        }
        if running {
            let ahead = real_time && {
                let wall_us = pace_wall.elapsed().as_micros() as u64;
                (ecu.m.cpu.cycles - pace_cycle) as f64
                    > wall_us as f64 * CYCLES_PER_US as f64 * speed
            };
            if ahead {
                std::thread::sleep(Duration::from_micros(500));
            } else {
                // Slowed down, in smaller slices, so the teeth come one by one.
                let slice = if real_time {
                    (40_000.0 * speed).max(200.0) as u64
                } else {
                    40_000
                };
                let s = ecu.run(slice);
                if s != Stop::Count {
                    running = false;
                    stop = Some(s);
                }
            }
        }
        // CAN frames the ECU and the other nodes sent, in time order.
        can.collect(&mut ecu.m);
        let m = &mut ecu.m;
        if rt_wall.elapsed() >= Duration::from_secs(1) {
            let w = rt_wall.elapsed().as_secs_f64();
            rt_factor = (m.cpu.cycles - rt_cycle) as f64 / (CYCLES_PER_US as f64 * 1e6) / w;
            (rt_cycle, rt_wall) = (m.cpu.cycles, Instant::now());
        }
        ecu.sample(&mut scope.lock().expect("scope lock"), !running);
        rates.sample(&ecu.m);
        variables.lock().expect("watch lock").sample(&ecu.m);
        if covered.is_some() && covered_at.elapsed() >= Duration::from_secs(1) {
            covered = Some(Arc::new(ecu.m.covered()));
            covered_at = Instant::now();
        }
        if published.elapsed() >= Duration::from_millis(30) {
            let m = &ecu.m;
            let interrupts = rates.rows(m);
            let snap = Snapshot {
                model: m.chip.model(),
                reset_count: m.reset_count,
                last_reset: m.last_reset,
                unsupported_accesses: m.chip.unsupported_accesses,
                cpu: m.cpu.clone(),
                running,
                stop,
                interrupts,
                can: can.events.clone(),
                mem_addr,
                mem: (0..MEM_WINDOW)
                    .map(|k| m.chip.peek(mem_addr.wrapping_add(k)))
                    .collect(),
                rt_factor: if running { rt_factor } else { 0.0 },
                native: m.native(),
                adc: m.chip.adc.input,
                real_time,
                speed,
                crank_angle: m.chip.crank_angle(m.cpu.cycles),
                next_edge: m.chip.next_edge(),
                console: console.lines.clone(),
                sci: std::array::from_fn(|k| {
                    let c = &m.chip.sci.ch[k];
                    (c.sent.len(), c.received.len())
                }),
                engine: ecu.engine.clone(),
                plant_mode: ecu.plant_mode,
                known: ecu.software.is_some(),
                plant: ecu.plant,
                physics_feed: ecu.physics_feed,
                physics_shaft: ecu.physics_shaft(),
                drive: ecu.drive(),
                scope: scope.clone(),
                variables: variables.clone(),
                maps: ecu.maps.clone(),
                watch: ecu.watching(),
                osc: ecu.osc.clone(),
                covered: covered.clone(),
                plugins: ecu.plugins.status(),
                plugin_note: plugin_note.clone(),
            };
            *shared.lock().expect("snapshot lock") = snap;
            published = Instant::now();
        }
    }
}

/// A snapshot of a machine that has not run yet, with `engine` on its inputs.
pub fn first_snapshot(m: &Machine, engine: &Engine) -> Snapshot {
    Snapshot {
        model: m.chip.model(),
        reset_count: m.reset_count,
        last_reset: m.last_reset,
        unsupported_accesses: m.chip.unsupported_accesses,
        cpu: m.cpu.clone(),
        running: false,
        stop: None,
        interrupts: Vec::new(),
        can: VecDeque::new(),
        mem_addr: m.chip.spec().ram_base,
        mem: vec![0; MEM_WINDOW as usize],
        rt_factor: 0.0,
        native: m.native(),
        adc: m.chip.adc.input,
        real_time: true,
        speed: 1.0,
        crank_angle: m.chip.crank_angle(m.cpu.cycles),
        next_edge: m.chip.next_edge(),
        console: Vec::new(),
        sci: [(0, 0); 5],
        engine: engine.clone(),
        plant_mode: PlantMode::Off,
        known: true,
        plant: None,
        physics_feed: false,
        physics_shaft: false,
        drive: None,
        scope: Arc::default(),
        variables: Arc::default(),
        maps: None,
        watch: None,
        osc: None,
        covered: None,
        plugins: Vec::new(),
        plugin_note: None,
    }
}
