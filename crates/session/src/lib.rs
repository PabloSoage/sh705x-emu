//! The emulated ECU as an interactive front end drives it: the chip wired into its board
//! and car ([`wire`], [`machine`]), the engine's settings ([`Engine`]), the plants around
//! it ([`PlantMode`]), run in slices or a tooth or an edge at a time ([`Session`]), and
//! the history the engine view draws ([`scope`]). The desktop window (`gui`) and the
//! Android app (`android`) both drive it; the command line has its own rig.

pub mod a2l;
pub mod checksums;
pub mod debug;
mod discover;
pub mod drive;
pub mod dtcs;
pub mod flashmap;
pub mod j1979;
pub mod maps;
pub mod names;
pub mod osc;
pub mod scope;
pub mod sites;
pub mod watch;

use bridge::link::CYCLES_PER_US;
use engine::crank::Crank;
use engine::plants::{Plants, State, Wiring};
use engine::sensors::{MAF_KEY, Sensors};
use engine::software::{self, Software};
use maps::{MapTrace, Masters};
use sh7059::pins::{Merge, Pin, SquareWave};
use sh7059::{Machine, Sh7059, Stop};
use std::sync::{Arc, Mutex, PoisonError};

/// AN14 code that turns the ignition on (see `sh705x` IGNITION_ON).
pub const IGNITION_ON: u16 = 600;

/// The board and the car around the chip: status chips, ignition on, the crank and cam
/// wheels (stopped) and the MAF, so both can be set while running, and the ABS on the bus.
pub fn wire(chip: &mut Sh7059) {
    board::wire_status(chip);
    chip.adc.input[14] = IGNITION_ON;
    chip.set_stimulus(Box::new(Merge(vec![
        Box::new(engine::wheel::Wheels::new(0.0, 0)),
        Box::new(SquareWave::new(
            Pin::Ti0(2),
            engine::sensors::MAF_KEY,
            0.0,
            engine::wheel::CYCLES_PER_S,
            0,
        )),
    ])));
    chip.set_can_source(Box::new(engine::bus::abs()));
}

/// A machine on `flash`, with `eeprom` (the board's four 93C86, 8192 bytes, as `layout`
/// places them) if given, [`wire`]d, at reset.
pub fn machine(
    flash: &[u8],
    eeprom: Option<&[u8]>,
    layout: board::Layout,
) -> Result<Machine, String> {
    machine_with_model(sh7059::Model::Sh7059, flash, eeprom, layout)
}

/// Power on a selected chip. SH7058 has no attached ECU board or engine.
pub fn machine_with_model(
    model: sh7059::Model,
    flash: &[u8],
    eeprom: Option<&[u8]>,
    layout: board::Layout,
) -> Result<Machine, String> {
    if model == sh7059::Model::Sh7058 && eeprom.is_some() {
        return Err("SH7058 bare-chip mode has no Astra EEPROM board".into());
    }
    let mut chip = Sh7059::with_model(model, flash).map_err(|e| e.to_string())?;
    if let Some(bytes) = eeprom {
        let e = board::Eeprom::new(bytes).map_err(|e| e.to_string())?;
        if e.len() != 4 * board::CHIP_BYTES {
            return Err("the board has four 93C86, 8192 bytes".into());
        }
        board::wire_eeproms(&mut chip, &e, layout);
    }
    if model == sh7059::Model::Sh7059 {
        wire(&mut chip);
    }
    Ok(Machine::new(chip, true))
}

/// The simulated engine's settings: what drives the ECU's inputs.
#[derive(Clone, Debug, PartialEq)]
pub struct Engine {
    /// Speed, rpm; 0 is stopped.
    pub rpm: f64,
    /// Sensors in physical units.
    pub sensors: Sensors,
}

impl Engine {
    /// A warm engine with the ignition on, not turning.
    pub fn ignition_on() -> Self {
        Self {
            rpm: 0.0,
            sensors: Sensors::ignition_on(),
        }
    }

    /// Empty engine settings for a bare chip; no physical sensor curves are applied.
    pub fn bare() -> Self {
        Self {
            rpm: 0.0,
            sensors: Sensors { values: Vec::new() },
        }
    }

    /// The car's warm idle: 750 rpm, the sensors as it reports them.
    pub fn idle() -> Self {
        Self {
            rpm: 750.0,
            sensors: Sensors::idle(),
        }
    }

    /// A sensor's value as set, if `key` is one.
    pub fn sensor(&self, key: &str) -> Option<f64> {
        self.sensors
            .values
            .iter()
            .find(|(x, _)| *x == key)
            .map(|&(_, v)| v)
    }

    /// Puts every setting on the machine: A/D codes, the wheels' speed, the MAF.
    pub fn apply(&self, m: &mut Machine) {
        if m.chip.model() == sh7059::Model::Sh7058 {
            return;
        }
        for (c, v) in self.sensors.codes() {
            m.chip.adc.input[c] = v;
        }
        m.chip.stimulus_set("rpm", self.rpm);
        if let Some(hz) = self.sensors.maf_hz() {
            m.chip.stimulus_set(MAF_KEY, hz);
        }
    }
}

/// The plants around the ECU (`engine::plants`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlantMode {
    /// None: the inputs are what the sensors are set to.
    Off,
    /// The SCV, EGR, fresh air and turbocharger close their loops; the speed is what it
    /// is set to.
    Held,
    /// And the engine turns on the firmware's torque, against the idling car's load.
    Turning,
}

/// The idling car's load beyond the friction the firmware models, N·m (see `sh705x plant`).
const IDLE_LOAD: f64 = 12.0;
/// The plants' step, CPU cycles: a millisecond.
const PLANT_CYCLES: u64 = 1000 * CYCLES_PER_US;
/// ECU time the crankshaft is held at its speed after power-on, cycles: half a second, the
/// command line's default boot.
const BOOT_CYCLES: u64 = 500_000 * CYCLES_PER_US;
/// Instructions a tooth or edge step runs at most before giving up: a tooth is about
/// 100 000 at 750 rpm.
const STEP_LIMIT: usize = 50_000_000;

/// Whether an ECU board and engine are attached to this session.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SessionMode {
    /// Existing Astra board, engine and firmware tooling.
    Astra,
    /// Chip execution and debugging only.
    BareChip,
}

/// The machine, the engine's settings and the plants, run together.
pub struct Session {
    /// Target capabilities; derived from the selected chip at construction.
    pub mode: SessionMode,
    /// The machine.
    pub m: Machine,
    /// The engine as set: speed and sensors.
    pub engine: Engine,
    /// The firmware release, if it is one known: without it the engine cannot turn on its
    /// torque, nor can what it asks for be shown.
    pub software: Option<&'static Software>,
    /// The plants around the ECU.
    pub plant_mode: PlantMode,
    /// What they gave last, if they are on.
    pub plant: Option<State>,
    plants: Option<Plants>,
    /// The engine physics with the plants feeds the firmware its coolant and exhaust
    /// temperature sensors (see [`engine::physics`]).
    pub physics_feed: bool,
    /// Constants of that physics set by name, kept when the plants are put again.
    physics_constants: Vec<(String, f64)>,
    /// Cycle of the plants' last step.
    plant_cycle: u64,
    /// The maps the firmware reads, while they are traced.
    pub maps: Option<Arc<Mutex<MapTrace>>>,
    /// The pins as waveforms, while the oscilloscope is on.
    pub osc: Option<Arc<Mutex<osc::Osc>>>,
    /// The breakpoints asked for (the machine's may add the masters, for `map_break`).
    breakpoints: Vec<u32>,
    /// Stop at the next lookup of a map, or the next test of a fault code.
    watch: Option<Watch>,
    /// The plugins loaded: nodes on the bus, readers of memory.
    pub plugins: plugins::Host,
    /// A recorded drive on the inputs.
    driving: Option<drive::Driving>,
}

/// What to stop at next.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Watch {
    /// A lookup of this map (its descriptor).
    Map(u32),
    /// A test of this fault code (its index).
    Test(u16),
}

/// Passes the breakpoints set for a stop when another map is looked up, or another code
/// tested.
struct MapBreak {
    /// The map (descriptor) or code (index) stopped for: R4 at the routine.
    want: u32,
    /// The routines.
    entries: Vec<u32>,
    /// The breakpoints asked for, which always stop.
    user: Vec<u32>,
}

impl MapBreak {
    /// Whether a stop at a breakpoint should go on: at a routine, for another map or code.
    fn passes(&self, m: &Machine) -> bool {
        let pc = m.cpu.pc;
        self.entries.contains(&pc) && !self.user.contains(&pc) && m.cpu.r[4] != self.want
    }
}

/// `m.run_until(n)`, going on past the stops `skip` passes.
fn run_past(m: &mut Machine, n: u64, skip: Option<&MapBreak>) -> Stop {
    let end = m.cpu.instructions + n;
    loop {
        let left = end.saturating_sub(m.cpu.instructions);
        if left == 0 {
            return Stop::Count;
        }
        let s = m.run_until(left);
        if s == Stop::Breakpoint && skip.is_some_and(|k| k.passes(m)) {
            continue;
        }
        return s;
    }
}

impl Session {
    /// `m` as it is, with `engine` as its settings (put on its inputs or not: see
    /// [`Engine::apply`]), no plants.
    pub fn new(m: Machine, engine: Engine) -> Self {
        let plant_cycle = m.cpu.cycles;
        let mode = if m.chip.model() == sh7059::Model::Sh7058 {
            SessionMode::BareChip
        } else {
            SessionMode::Astra
        };
        let engine = if mode == SessionMode::BareChip {
            Engine::bare()
        } else {
            engine
        };
        Self {
            mode,
            software: software::of(&m),
            m,
            engine,
            plant_mode: PlantMode::Off,
            plant: None,
            plants: None,
            physics_feed: false,
            physics_constants: Vec::new(),
            plant_cycle,
            maps: None,
            osc: None,
            breakpoints: Vec::new(),
            watch: None,
            plugins: plugins::Host::default(),
            driving: None,
        }
    }

    /// Starts tracing the maps the firmware reads (its interpolation routines found in its
    /// flash), or stops.
    pub fn trace_maps(&mut self, on: bool) {
        if self.mode == SessionMode::BareChip {
            return;
        }
        if on && self.maps.is_none() {
            let chip = &self.m.chip;
            let flash: Vec<u8> = (0..chip.rom().len() as u32).map(|a| chip.peek(a)).collect();
            let flash = Arc::new(flash);
            let mut t = MapTrace::attach(&mut self.m, maps::find_masters(&flash));
            let id = self.software.map(|s| s.id);
            t.names = names::Names::builtin(self.software);
            // The fault codes' tests are probed with the maps, where the layout is known
            // or found.
            if let Some(l) = dtcs::layout(id, &flash) {
                if let Some(p) = self.m.probes.as_mut() {
                    p.routines.extend([l.reporter, l.counter]);
                }
                t.dtcs = Some(dtcs::DtcTrace::new(flash.clone(), l));
            }
            self.maps = Some(Arc::new(Mutex::new(t)));
        } else if !on {
            self.m.probes = None;
            self.maps = None;
            self.watch = None;
            self.apply_breakpoints();
        }
    }

    /// Names the variables the maps read and give: the sensors, and with `profile` its
    /// parameters (see [`Session::find_names`]); kept with the maps traced, after the
    /// names already there.
    pub fn name_variables(&mut self, profile: Option<&names::Profile>) {
        if self.mode == SessionMode::BareChip {
            return;
        }
        if self.maps.is_none() {
            return;
        }
        let found = self.find_names(profile);
        if let Some(t) = &self.maps {
            t.lock()
                .unwrap_or_else(PoisonError::into_inner)
                .names
                .merge(found);
        }
    }

    /// Adds map labels (by descriptor) to the maps traced, after those already there.
    pub fn label_maps(&mut self, labels: std::collections::BTreeMap<u32, names::Name>) {
        if self.mode == SessionMode::BareChip {
            return;
        }
        if let Some(t) = &self.maps {
            t.lock()
                .unwrap_or_else(PoisonError::into_inner)
                .names
                .merge(names::Names {
                    maps: labels,
                    ..Default::default()
                });
        }
    }

    /// Adds what an ASAP2 file names to the maps traced, after the names already there: its
    /// variables by address, and its maps by descriptor, found through the cells' address in
    /// the flash's own catalogue ([`maps::catalog`]). Returns (variables, maps) named; a
    /// `CHARACTERISTIC` that is no map's cells (a single value) is not shown here.
    pub fn import_a2l(&mut self, a2l: &names::A2l) -> (usize, usize) {
        if self.mode == SessionMode::BareChip {
            return (0, 0);
        }
        let flash: Vec<u8> = (0..self.m.chip.rom().len() as u32)
            .map(|a| self.m.chip.peek(a))
            .collect();
        let by_cells: std::collections::BTreeMap<u32, u32> = maps::catalog(&flash)
            .iter()
            .map(|f| (f.map.z_at, f.map.desc))
            .collect();
        let mut n = names::Names {
            vars: a2l.vars.clone(),
            ..Default::default()
        };
        for (a, name) in &a2l.data {
            if let Some(&d) = by_cells.get(a) {
                n.maps.entry(d).or_insert_with(|| name.clone());
            }
        }
        let counts = (n.vars.len(), n.maps.len());
        if let Some(t) = &self.maps {
            t.lock()
                .unwrap_or_else(PoisonError::into_inner)
                .names
                .merge(n);
        }
        counts
    }

    /// The masters being traced.
    pub fn masters(&self) -> Masters {
        self.maps.as_ref().map_or_else(Masters::default, |t| {
            t.lock().unwrap_or_else(PoisonError::into_inner).masters
        })
    }

    /// Replaces the PC breakpoints.
    pub fn set_breakpoints(&mut self, b: Vec<u32>) {
        self.breakpoints = b;
        self.apply_breakpoints();
    }

    /// Stops at the next lookup of the map whose descriptor is `desc` (with the maps
    /// traced), or no longer.
    pub fn break_on_map(&mut self, desc: Option<u32>) {
        self.stop_at(desc.map(Watch::Map));
    }

    /// Stops at the next test of the fault code `index` (with the maps traced and the
    /// calibration's codes known), or no longer.
    pub fn break_on_test(&mut self, index: Option<u16>) {
        self.stop_at(index.map(Watch::Test));
    }

    /// Stops at the next lookup of a map or test of a code, or no longer.
    pub fn stop_at(&mut self, w: Option<Watch>) {
        if self.mode == SessionMode::BareChip {
            return;
        }
        self.watch = w.filter(|w| !self.entries(*w).is_empty());
        self.apply_breakpoints();
    }

    /// The map stopped for, if a map break is set.
    pub fn map_break(&self) -> Option<u32> {
        match self.watch {
            Some(Watch::Map(d)) => Some(d),
            _ => None,
        }
    }

    /// What the next stop is set for, if anything.
    pub fn watching(&self) -> Option<Watch> {
        self.watch
    }

    /// The routines a stop at `w` waits at: the masters for a map, the reporter for a
    /// code's test; none while they are not traced.
    fn entries(&self, w: Watch) -> Vec<u32> {
        let Some(t) = &self.maps else {
            return Vec::new();
        };
        let t = t.lock().unwrap_or_else(PoisonError::into_inner);
        match w {
            Watch::Map(_) => [t.masters.d3, t.masters.d2].into_iter().flatten().collect(),
            Watch::Test(_) => t
                .dtcs
                .as_ref()
                .map(|d| d.layout.reporter)
                .into_iter()
                .collect(),
        }
    }

    /// The machine's breakpoints: those asked for, and the routines a stop waits at.
    fn apply_breakpoints(&mut self) {
        let mut b = self.breakpoints.clone();
        if let Some(w) = self.watch {
            b.extend(self.entries(w));
        }
        self.m.breakpoints = b;
    }

    /// What a stop passes, if one is set.
    fn skip(&self) -> Option<MapBreak> {
        self.watch.map(|w| MapBreak {
            want: match w {
                Watch::Map(d) => d,
                Watch::Test(i) => i as u32,
            },
            entries: self.entries(w),
            user: self.breakpoints.clone(),
        })
    }

    /// Sets the descriptions of fault codes read from the user's own file (by code).
    pub fn describe_codes(&mut self, texts: std::collections::BTreeMap<String, String>) {
        if self.mode == SessionMode::BareChip {
            return;
        }
        if let Some(t) = &self.maps
            && let Some(d) = t
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .dtcs
                .as_mut()
        {
            d.texts.extend(texts);
        }
    }

    /// Asks the ECU which fault codes it has confirmed (mode 03) and pending (07), and
    /// keeps them with the codes traced. Asked twice if need be; those a request is not
    /// answered for stay as they were, since no answer is not "no codes".
    pub fn read_codes(&mut self) {
        if self.mode == SessionMode::BareChip {
            return;
        }
        let mut ask = |mode| self.request(&[mode]).or_else(|| self.request(&[mode]));
        let (confirmed, pending) = (ask(0x03), ask(0x07));
        if let Some(t) = &self.maps
            && let Some(d) = t
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .dtcs
                .as_mut()
        {
            if let Some(a) = confirmed {
                d.confirmed = dtcs::codes_in(&a);
            }
            if let Some(a) = pending {
                d.pending = dtcs::codes_in(&a);
            }
        }
    }

    /// Watches the pins as waveforms (inputs, PWM and one-shot outputs), or stops.
    pub fn scope_pins(&mut self, on: bool) {
        if on && self.osc.is_none() {
            self.osc = Some(Arc::new(Mutex::new(osc::Osc::attach(&mut self.m))));
        } else if !on {
            self.m.chip.edge_log = None;
            self.osc = None;
        }
    }

    /// Takes the lookups made and what the pins did since the last time.
    fn take_maps(&mut self) {
        if let Some(o) = &self.osc {
            o.lock()
                .unwrap_or_else(PoisonError::into_inner)
                .take(&mut self.m);
        }
        if let Some(t) = &self.maps {
            t.lock()
                .unwrap_or_else(PoisonError::into_inner)
                .take(&mut self.m);
        }
    }

    /// Executes `n` instructions (breakpoints still stop it), without the plants.
    pub fn step(&mut self, n: u64) -> Stop {
        let skip = self.skip();
        let s = run_past(&mut self.m, n, skip.as_ref());
        self.after_run();
        s
    }

    /// Sets the engine speed, rpm (0 stops it); with the engine turning on its torque,
    /// that is where the crankshaft goes on from.
    pub fn set_rpm(&mut self, rpm: f64) {
        if self.mode == SessionMode::BareChip {
            return;
        }
        self.engine.rpm = rpm.max(0.0);
        self.engine.apply(&mut self.m);
        if let Some(p) = self.plants.as_mut() {
            p.rpm = self.engine.rpm;
            if let Some(c) = p.crank.as_mut() {
                c.rpm = self.engine.rpm;
            }
        }
    }

    /// Sets a sensor by key, in physical units.
    pub fn set_sensor(&mut self, key: &str, value: f64) -> Result<(), String> {
        if self.mode == SessionMode::BareChip {
            return Err("physical sensors require an ECU board model".into());
        }
        self.engine.sensors.set(key, value)?;
        self.engine.apply(&mut self.m);
        Ok(())
    }

    /// All sensors and the speed at once: ignition on and still, or idling.
    pub fn preset(&mut self, idle: bool) {
        if self.mode == SessionMode::BareChip {
            return;
        }
        self.engine = if idle {
            Engine::idle()
        } else {
            Engine::ignition_on()
        };
        self.engine.apply(&mut self.m);
    }

    /// Puts the plants around the ECU, or takes them away. On a release that is not known
    /// its torque is not either, and the speed stays held.
    pub fn set_plants(&mut self, mode: PlantMode) {
        if self.mode == SessionMode::BareChip {
            return;
        }
        let mode = match mode {
            PlantMode::Turning if self.software.is_none() => PlantMode::Held,
            m => m,
        };
        self.plant_mode = mode;
        let wiring = Wiring::of(self.software);
        let rest = self.engine.sensor("boost").unwrap_or(98.0);
        let intake = self.engine.sensor("intake2").unwrap_or(26.0);
        let rpm = self.engine.rpm;
        self.plants = match mode {
            PlantMode::Off => None,
            PlantMode::Held => Some(Plants::new(wiring, rpm, None, rest, intake)),
            PlantMode::Turning => {
                let mut c = Crank::new(rpm);
                c.load = IDLE_LOAD;
                Some(Plants::new(wiring, rpm, Some(c), rest, intake))
            }
        };
        // The engine's physics runs with the plants: a model of the cylinder, the
        // turbocharger, the coolant and the oil on what the firmware asks for.
        let coolant = self.engine.sensor("coolant").unwrap_or(85.0);
        let ambient = self.engine.sensor("intake").unwrap_or(20.0);
        if let Some(p) = self.plants.as_mut() {
            let mut ph = engine::physics::Physics::a17dtj(coolant, ambient);
            for (k, v) in &self.physics_constants {
                let _ = ph.set(k, *v);
            }
            ph.feed = self.physics_feed;
            p.physics = Some(ph);
        }
        self.plant = None;
        self.plant_cycle = self.m.cpu.cycles;
        if self.plants.is_none() {
            self.engine.apply(&mut self.m);
        }
    }

    /// Sets constants of the engine's physics, `name=value,...`
    /// ([`engine::physics::CONSTANTS`]), now and for the plants put later; all of them or,
    /// with a wrong one, none.
    pub fn set_physics(&mut self, list: &str) -> Result<(), String> {
        if self.mode == SessionMode::BareChip {
            return Err("the engine's physics are not available on a bare chip".into());
        }
        let mut set = Vec::new();
        for kv in list.split(',').filter(|t| !t.trim().is_empty()) {
            let (k, v) = kv
                .split_once('=')
                .ok_or_else(|| format!("'{kv}' is not name=value"))?;
            let v: f64 = v
                .trim()
                .parse()
                .map_err(|_| format!("'{kv}': not a number"))?;
            engine::physics::Physics::a17dtj(85.0, 20.0).set(k.trim(), v)?;
            set.push((k.trim().to_string(), v));
        }
        for (k, v) in set {
            if k == "feed" {
                self.set_physics_feed(v != 0.0);
                continue;
            }
            if let Some(ph) = self.plants.as_mut().and_then(|p| p.physics.as_mut()) {
                ph.set(&k, v)?;
            }
            // The coolant and the oil are where the engine is now, not constants.
            if k != "coolant" && k != "oil" {
                self.physics_constants.retain(|c| c.0 != k);
                self.physics_constants.push((k, v));
            }
        }
        Ok(())
    }

    /// Whether the turbocharger's shaft gives the boost.
    pub fn physics_shaft(&self) -> bool {
        self.physics_constants
            .iter()
            .any(|(k, v)| k == "shaft" && *v != 0.0)
    }

    /// Starts the physics' highest values again.
    pub fn clear_maxima(&mut self) {
        if let Some(ph) = self.plants.as_mut().and_then(|p| p.physics.as_mut()) {
            ph.maxima = engine::physics::Maxima::default();
        }
    }

    /// Feeds the firmware the coolant and exhaust temperatures the engine's physics
    /// computes, or gives it back the sensors as set.
    pub fn set_physics_feed(&mut self, on: bool) {
        if self.mode == SessionMode::BareChip {
            return;
        }
        self.physics_feed = on;
        if let Some(ph) = self.plants.as_mut().and_then(|p| p.physics.as_mut()) {
            ph.feed = on;
        }
        if !on {
            self.engine.apply(&mut self.m);
        }
    }

    /// Puts a recorded drive on the inputs: the plants hold its engine speed, the wheels
    /// turn at its road speed, and [`drive::WARM_UP`] later it starts. The ABS on the bus
    /// is that of the car on the road from here on.
    pub fn start_drive(&mut self, d: drive::Drive) {
        if self.mode == SessionMode::BareChip {
            return;
        }
        let road = engine::bus::Road::default();
        self.m
            .chip
            .set_can_source(Box::new(engine::bus::RollingWheels::new(road.clone())));
        self.driving = Some(drive::Driving::new(d, road, self.m.cpu.cycles));
        self.put_drive();
        self.engine.apply(&mut self.m);
        // With no boost the manifold is at the air outside.
        if let Some(b) = self.engine.sensor("baro") {
            let _ = self.engine.sensors.set("boost", b);
        }
        self.set_plants(PlantMode::Held);
    }

    /// Where the drive is, if there is one.
    pub fn drive(&self) -> Option<drive::Moment> {
        self.driving.as_ref().map(|d| d.moment(self.m.cpu.cycles))
    }

    /// Puts the drive's moment on the inputs it sets, and on those only: the rest are the
    /// plants'.
    fn put_drive(&mut self) {
        let Some(d) = &self.driving else { return };
        let (rpm, sensors) = (d.rpm(), d.sensors());
        self.engine.rpm = rpm;
        self.m.chip.stimulus_set("rpm", rpm);
        if let Some(p) = self.plants.as_mut() {
            p.rpm = rpm;
        }
        for (k, v) in sensors {
            if self.engine.sensors.set(k, v).is_ok()
                && let Some(i) = engine::sensors::input(k)
            {
                self.m.chip.adc.input[i.channel] = i.code(v);
                if k == "intake2"
                    && let Some(p) = self.plants.as_mut()
                {
                    p.intake_c = v;
                }
            }
        }
    }

    /// The plants pick up from now: after the machine ran without them (a step, a
    /// diagnostic exchange) or after a pause.
    pub fn resync(&mut self) {
        self.plant_cycle = self.m.cpu.cycles;
    }

    /// Runs `cycles` (breakpoints still stop it), then steps the plants if a millisecond
    /// of ECU time has gone by since their last step.
    pub fn run(&mut self, cycles: u64) -> Stop {
        let now = self.m.cpu.cycles;
        if self.driving.as_mut().is_some_and(|d| d.advance(now)) {
            self.put_drive();
        }
        let skip = self.skip();
        let s = run_past(&mut self.m, cycles, skip.as_ref());
        self.after_run();
        if let Some(p) = self.plants.as_mut()
            && self.m.cpu.cycles - self.plant_cycle >= PLANT_CYCLES
        {
            let dt = (self.m.cpu.cycles - self.plant_cycle) as f64 / (CYCLES_PER_US as f64 * 1e6);
            // The crankshaft turns once the firmware has booted (see sh705x rig).
            p.held = self.m.cpu.cycles < BOOT_CYCLES;
            let st = p.step(&mut self.m, dt);
            self.engine.rpm = st.rpm;
            self.plant = Some(st);
            self.plant_cycle = self.m.cpu.cycles;
        }
        s
    }

    /// Runs until the next edge on the input pins (crank, cam or MAF) has reached the
    /// chip, or a breakpoint; `None` if no edge is coming.
    pub fn next_edge(&mut self) -> Option<Stop> {
        let skip = self.skip();
        let m = &mut self.m;
        let r = m.chip.next_edge().map(|e| {
            let mut s = Stop::Count;
            for _ in 0..STEP_LIMIT {
                if s != Stop::Count || m.chip.next_edge().is_none_or(|n| n.at > e.at) {
                    break;
                }
                s = run_past(m, 1, skip.as_ref());
            }
            s
        });
        self.after_run();
        r
    }

    /// Runs until the crankshaft has turned to the next tooth position (6°) and its edge
    /// has reached the chip, or a breakpoint; `None` with the engine stopped.
    pub fn next_tooth(&mut self) -> Option<Stop> {
        let skip = self.skip();
        let m = &mut self.m;
        let pitch = |m: &Machine| {
            m.chip
                .crank_angle(m.cpu.cycles)
                .map(|a| (a / 6.0).floor() as u32)
        };
        let r = pitch(m).map(|start| {
            let mut s = Stop::Count;
            for _ in 0..STEP_LIMIT {
                let turned = pitch(m).is_some_and(|p| p != start);
                let due = m.chip.next_edge().is_some_and(|e| e.at <= m.cpu.cycles);
                if s != Stop::Count || (turned && !due) {
                    break;
                }
                s = run_past(m, 1, skip.as_ref());
            }
            s
        });
        self.after_run();
        r
    }

    /// After the machine ran: the maps it read, and the plugins' turn.
    fn after_run(&mut self) {
        self.take_maps();
        self.plugins.step(&mut self.m, CYCLES_PER_US);
    }

    /// Adds the moment to `scope` (every moment with `stepping`, else at its pace).
    pub fn sample(&self, scope: &mut scope::Scope, stepping: bool) {
        if self.mode == SessionMode::BareChip {
            return;
        }
        scope.take(
            &self.m,
            self.software,
            self.plant.as_ref(),
            &self.engine,
            self.drive().map(|d| d.recorded),
            stepping,
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// On the Astra's flash, cruising at 1860 rpm and 100 km/h with a light foot the
    /// firmware opens the EGR; with the car standing, at the same speed and pedal, it keeps
    /// it shut; and it reads the road speed its wheels' frames say.
    #[test]
    fn on_the_road_the_firmware_opens_the_egr() {
        let Some(f) = std::env::var("SH705X_FLASH")
            .ok()
            .and_then(|p| std::fs::read(p).ok())
        else {
            eprintln!("SKIPPED (needs a local dump) {}:{}", file!(), line!());
            return;
        };
        let cruise = |kmh: f64| {
            let mut m = machine(&f, None, board::DEFAULT_LAYOUT).unwrap();
            Engine::idle().apply(&mut m);
            let mut s = Session::new(m, Engine::idle());
            let csv = format!("t,rpm,kmh,pedal,coolant\n0,1860,{kmh},8,80\n1,1860,{kmh},8,80\n");
            s.start_drive(drive::Drive::read(&csv).unwrap());
            while s.m.cpu.cycles < 5_000_000 * CYCLES_PER_US {
                s.run(40_000);
            }
            (
                engine::plants::f32_at(&s.m, 0xFFFF_17A8),
                s.plant.unwrap().egr,
            )
        };
        let (kmh, egr) = cruise(100.0);
        assert!((kmh - 100.0).abs() < 0.5, "{kmh}");
        assert!(egr > 15.0, "{egr}");
        let (kmh, egr) = cruise(0.0);
        assert!(kmh < 0.5 && egr < 1.0, "{kmh} {egr}");
    }

    /// The ECU (with its EEPROM, which says the ABS is fitted) idling with no other node on
    /// the bus and its codes traced, and `plugin` loaded if given; the codes it reports
    /// after eight seconds (U0121 takes seven, resultados fase 12), and the plugin's status.
    fn alone(f: &[u8], e: &[u8], plugin: Option<&[u8]>) -> (Vec<u16>, Option<plugins::Status>) {
        let mut m = machine(f, Some(e), board::DEFAULT_LAYOUT).unwrap();
        m.chip.can_source = None;
        Engine::idle().apply(&mut m);
        let mut s = Session::new(m, Engine::idle());
        s.trace_maps(true);
        if let Some(p) = plugin {
            s.plugins.load(p, "abs_node.wasm").unwrap();
        }
        while s.m.cpu.cycles < 8_000_000 * CYCLES_PER_US {
            s.run(40_000);
        }
        s.read_codes();
        let t = s.maps.clone().unwrap();
        let g = t.lock().unwrap();
        let d = g.dtcs.as_ref().unwrap();
        let codes = d.confirmed.iter().chain(&d.pending).copied().collect();
        (codes, s.plugins.status().first().cloned())
    }

    #[test]
    fn sh7058_bare_session_does_not_attach_astra_hardware() {
        let mut f = vec![0; sh7059::sh7058::ROM_SIZE];
        f[..4].copy_from_slice(&0x1000u32.to_be_bytes());
        f[4..8].copy_from_slice(&0xFFFFC000u32.to_be_bytes());
        let m = machine_with_model(sh7059::Model::Sh7058, &f, None, board::DEFAULT_LAYOUT).unwrap();
        assert!(m.chip.inputs.is_empty());
        assert!(m.chip.stimulus.is_none());
        assert!(m.chip.can_source.is_none());
        assert_eq!(m.chip.adc.input, [0; 32]);
        let mut s = Session::new(m, Engine::idle());
        s.preset(true);
        s.set_rpm(2000.0);
        s.set_plants(PlantMode::Turning);
        s.trace_maps(true);
        s.read_codes();
        s.break_on_test(Some(1));
        assert!(s.set_sensor("coolant", 90.0).is_err());
        s.set_physics_feed(true);
        assert!(s.set_physics("shaft=1").is_err());
        s.start_drive(drive::Drive::read("t,rpm,kmh\n0,800,0\n10,2000,50\n").unwrap());
        assert!(s.drive().is_none() && s.m.chip.can_source.is_none());
        assert_eq!(s.mode, SessionMode::BareChip);
        assert!(s.engine.sensors.values.is_empty());
        assert_eq!(s.m.chip.adc.input, [0; 32]);
        assert!(s.plant.is_none() && s.maps.is_none());
        assert!(s.watching().is_none());
        assert!(
            machine_with_model(
                sh7059::Model::Sh7058,
                &f,
                Some(&[0; 8192]),
                board::DEFAULT_LAYOUT
            )
            .is_err()
        );
    }

    /// Alone on the bus the ECU misses the ABS (U0121); with the example plugin
    /// (`plugins/abs-node`, built, in `SH705X_PLUGIN`) standing in for it, it does not,
    /// and the plugin hears the ECU and reads its engine speed. Needs `SH705X_EEPROM` too.
    #[test]
    fn a_plugin_stands_in_for_a_node_on_the_bus() {
        let read = |k: &str| std::env::var(k).ok().and_then(|p| std::fs::read(p).ok());
        let (Some(f), Some(e), Some(p)) = (
            read("SH705X_FLASH"),
            read("SH705X_EEPROM"),
            read("SH705X_PLUGIN"),
        ) else {
            eprintln!("SKIPPED (needs a local dump) {}:{}", file!(), line!());
            return;
        };
        let (codes, _) = alone(&f, &e, None);
        assert!(codes.contains(&0xC121), "{codes:x?}");
        let (codes, st) = alone(&f, &e, Some(&p));
        let st = st.unwrap();
        assert!(!codes.contains(&0xC121), "{codes:x?}");
        assert_eq!(st.error, None);
        assert!(st.heard > 0 && st.sent > 200, "{st:?}");
        eprintln!("{:?}", st.log);
        assert!(
            st.log.iter().any(|l| l.contains("engine speed 7")),
            "{:?}",
            st.log
        );
    }
}
