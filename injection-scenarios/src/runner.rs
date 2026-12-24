//! Scenario runner: drive the emulated ECU off idle and read back what the firmware asks
//! for (torque, fuel, boost, rail) at a steady operating point.
//!
//! The emulator has no body-control module in front of the ECU, so the engine-state flags a
//! running car would carry are set directly: "the engine is running, in gear, fuelling
//! enabled". That stands in for a running engine; it is not a bypass of any vehicle security
//! function, and no such function is modelled or touched here.

use engine::bus::{Merged, Periodic, Road, RollingWheels};
use engine::physics::{Physics, Snapshot, Thermal};
use engine::plants::{f32_at, Plants, Wiring, ASTRA};
use engine::sensors::{maf_hz, pedal_sensors, Sensors, MAF_KEY};
use engine::vehicle::Vehicle;
use engine::wheel::Wheels;
use sh7059::{Machine, Sh7059};

/// The ignition input, AN14, and the code that reads as on (as the emulator's own front ends
/// wire it).
const IGNITION: (usize, u16) = (14, 600);

/// RAM variables this tool reads or sets, for one firmware software (SW) id.
///
/// The firmware's RAM layout differs between software releases: reading the AX36 addresses
/// on another release silently returns zeros. The table is chosen from the SW id stored in
/// the flash at 0xC0000; an unknown SW is an error rather than a run of zeros.
#[derive(Clone, Copy, Debug)]
pub struct Addrs {
    /// Driver demand map output (pedal map output, Nm).
    pub driver_demand_trq: u32,
    /// Final delivered torque to the engine (Nm).
    pub delivered_trq: u32,
    /// Net engine torque reported over OBD/GMLAN DID 0x1A2D (Nm).
    pub net_trq: u32,
    /// Torque limit from the smoke/flow limiter (Nm).
    pub trq_limit_smoke: u32,
    /// Fuel quantity requested / injected (mm3/stroke).
    pub fuel_requested: u32,
    /// Flow limit (mm3/stroke).
    pub flow_limit: u32,
    /// Desired rail pressure (DID 0x308A, MPa).
    pub rail_pressure_desired: u32,
    /// Desired manifold boost pressure (DID 0x328A, kPa).
    pub boost_pressure_desired: u32,
    /// Accelerator pedal position in RAM (% travel).
    pub pedal_position_ram: u32,
}

/// NCLSW420AX36, the reference image. AX39NCLSW440 shares this RAM layout: the twelve
/// variables have the same number of literal-pool references in both images and the tool
/// returns the same values on both.
pub const AX36: Addrs = Addrs {
    driver_demand_trq: 0xFFFE_FC14,
    delivered_trq: 0xFFFE_FC6C,
    net_trq: 0xFFFE_FC4C,
    trq_limit_smoke: 0xFFFE_FD04,
    fuel_requested: 0xFFFE_F8F4,
    flow_limit: 0xFFFF_0E70,
    rail_pressure_desired: 0xFFFE_F924,
    boost_pressure_desired: 0xFFFE_FE84,
    pedal_position_ram: 0xFFFE_D614,
};

/// AZ07NCLNP030. Derived from AX36 by matching the code around every literal-pool load of
/// each variable (the routines are byte-identical; only the literals differ) and taking the
/// literal the same instruction loads here; every variable got a single, unanimous answer.
/// The net torque has no second copy here as it has on AX36: it is read where it is
/// computed, which is what 0x1A2D answers.
pub const AZ07: Addrs = Addrs {
    driver_demand_trq: 0xFFFE_FDA8,
    delivered_trq: 0xFFFE_FE08,
    net_trq: 0xFFFE_FDC8,
    trq_limit_smoke: 0xFFFE_FEA0,
    fuel_requested: 0xFFFE_FA88,
    flow_limit: 0xFFFF_100C,
    rail_pressure_desired: 0xFFFE_FAB8,
    boost_pressure_desired: 0xFFFF_0020,
    pedal_position_ram: 0xFFFE_D7A8,
};

/// AZ03NCLNP000, derived the same way as AZ07.
pub const AZ03: Addrs = Addrs {
    driver_demand_trq: 0xFFFE_FDA8,
    delivered_trq: 0xFFFE_FE0C,
    net_trq: 0xFFFE_FDE0,
    trq_limit_smoke: 0xFFFE_FEA4,
    fuel_requested: 0xFFFE_FA88,
    flow_limit: 0xFFFF_1010,
    rail_pressure_desired: 0xFFFE_FAB8,
    boost_pressure_desired: 0xFFFF_0024,
    pedal_position_ram: 0xFFFE_D7A8,
};

/// The 12-character software id at 0xC0000 (e.g. "AX36NCLSW420").
pub fn sw_id(flash: &[u8]) -> Option<String> {
    let id = flash.get(0xC0000..0xC000C)?;
    id.iter()
        .all(|b| b.is_ascii_alphanumeric())
        .then(|| String::from_utf8_lossy(id).into_owned())
}

/// The RAM table for a flash image, or an error naming the SW and the supported ones.
pub fn addrs_for(flash: &[u8]) -> Result<Addrs, String> {
    let id = sw_id(flash).unwrap_or_else(|| "?".into());
    match id.as_str() {
        "AX36NCLSW420" | "AX39NCLSW440" => Ok(AX36),
        "AZ07NCLNP030" => Ok(AZ07),
        "AZ03NCLNP000" => Ok(AZ03),
        _ => Err(format!(
            "software '{id}' is not supported: its RAM addresses are unknown and reading the \
             AX36 ones would return zeros (supported: AX36NCLSW420, AX39NCLSW440, AZ07NCLNP030, \
             AZ03NCLNP000)"
        )),
    }
}

/// Scenario output readings at steady state.
#[derive(Clone, Debug, Default)]
pub struct ScenarioResult {
    pub rpm: f64,
    pub pedal_pct: f64,
    pub gear: u8,
    pub pedal_ram_pct: f64,
    pub driver_demand_nm: f64,
    pub delivered_trq_nm: f64,
    pub net_trq_nm: f64,
    pub trq_limit_smoke_nm: f64,
    pub fuel_req_mm3: f64,
    pub flow_limit_mm3: f64,
    pub boost_desired_kpa: f64,
    pub rail_desired_mpa: f64,
    pub vgt_duty_pct: f64,
    pub scv_current_ma: f64,
    pub egr_position_pct: f64,
    /// Manifold pressure the turbo plant gives, kPa.
    pub boost_kpa: f64,
    /// Fresh air the air plant gives (and the MAF reports), g/s.
    pub maf_gs: f64,
    /// The main injection timing the firmware asks for, ° BTDC (NaN where not known).
    pub soi_asked: f64,
    /// The injectors' main pulses in the last engine cycle: (cylinder 1..4 as TO8I..L,
    /// start in crank degrees after the crank wheel's first tooth, width µs).
    pub pulses: Vec<(u8, f64, f64)>,
    /// The engine's physics at the end, with `--physics`.
    pub physics: Option<Snapshot>,
    /// Its slow state.
    pub thermal: Option<Thermal>,
}

/// The longest pulse of each injector output (TO8I..L) over the last engine cycle at a
/// steady `rpm`: (cylinder, start in degrees after tooth 0 of the crank wheel, width µs).
/// The wheel turns from cycle 0 with tooth 0 first ([`engine::wheel::Wheels::new`]).
pub fn main_pulses(m: &Machine, rpm: f64) -> Vec<(u8, f64, f64)> {
    let per_deg = engine::wheel::CYCLES_PER_S * 60.0 / (rpm * 360.0);
    let Some(&(_, _, newest)) = m.chip.atu.pulses.back() else {
        return Vec::new();
    };
    let from = newest as f64 - 720.0 * per_deg;
    let mut out = Vec::new();
    for output in 8u8..12 {
        let best = m
            .chip
            .atu
            .pulses
            .iter()
            .filter(|(o, start, _)| *o == output && *start as f64 >= from)
            .max_by_key(|(_, start, end)| end - start);
        if let Some(&(_, start, end)) = best {
            let deg = (start as f64 / per_deg) % 720.0;
            let us = (end - start) as f64 / engine::wheel::CYCLES_PER_S * 1e6;
            out.push((output - 7, deg, us));
        }
    }
    out
}

/// What the firmware reads from the rest of the car and the tool cannot make up: without
/// them it runs in a reduced mode at full load (see the README).
#[derive(Clone, Debug, Default)]
pub struct CarInputs {
    /// An 8 KB dump of the board's serial EEPROM; erased without one.
    pub eeprom: Option<String>,
    /// Frames from the car's other nodes, besides the wheels': (frame, period ms).
    pub can: Vec<(sh7059::hcan::Frame, f64)>,
    /// Not an input of the car: the native library (`sh705x aot-compile`) to run the
    /// firmware with, carried here because every command takes these options.
    pub aot: Option<String>,
    /// Sensors read other than at their warm defaults, `key=value` in physical units
    /// (engine::sensors), e.g. `baro=80` for altitude.
    pub sensors: Vec<String>,
    /// Run the engine's physics beside the plants (`--physics`).
    pub physics: bool,
    /// Feed the firmware the coolant and exhaust temperatures the physics computes
    /// (`--feed-sensors`; implies `--physics`).
    pub feed: bool,
    /// Ambient air for the physics, °C (`--ambient`, 20 by default).
    pub ambient_c: Option<f64>,
    /// Constants of the physics, `name=value,...` (`--engine-physics`; implies
    /// `--physics`).
    pub constants: String,
}

impl CarInputs {
    /// Takes `--eeprom <path>`, `--can <ID:DATA@MS>`, `--aot <library>` and
    /// `--sensor <key=value>`; false for any other option.
    pub fn option(&mut self, name: &str, value: &str) -> Result<bool, String> {
        match name {
            "--eeprom" => self.eeprom = Some(value.to_string()),
            "--can" => self.can.push(engine::bus::parse_periodic(value)?),
            "--aot" => self.aot = Some(value.to_string()),
            "--sensor" => {
                engine::sensors::parse(value)?;
                self.sensors.push(value.to_string());
            }
            _ => return Ok(false),
        }
        Ok(true)
    }

    /// Sets the sensors given with `--sensor` over `s`, and returns the manifold pressure
    /// with no boost: the barometer if one was given, else the 100 kPa the plants have
    /// always rested at.
    pub fn sensors(&self, s: &mut Sensors) -> Result<f64, String> {
        sensors_over(&self.sensors, s)
    }

    /// The physics to run, if asked for: the A17DTJ at the coolant given with `--sensor`
    /// (85 °C by default) in air at `--ambient`.
    pub fn physics(&self) -> Option<Physics> {
        if !(self.physics || self.feed || !self.constants.is_empty()) {
            return None;
        }
        let coolant = self
            .sensors
            .iter()
            .filter_map(|kv| engine::sensors::parse(kv).ok())
            .filter(|(k, _)| *k == "coolant")
            .map(|(_, v)| v)
            .next_back()
            .unwrap_or(85.0);
        let mut p = Physics::a17dtj(coolant, self.ambient_c.unwrap_or(20.0));
        p.feed = self.feed;
        p.set_all(&self.constants)
            .expect("checked when the options were read");
        Some(p)
    }

    /// Gives `m` the native library, if there is one. Same results as without it, faster.
    pub fn attach(&self, m: &mut Machine) -> Result<(), String> {
        if let Some(lib) = &self.aot {
            aot::attach(m, std::path::Path::new(lib)).map_err(|e| format!("--aot {lib}: {e}"))?;
        }
        Ok(())
    }

    /// Wires the EEPROM, if given, and the board's status chips after it (as the board has
    /// them), puts the frames on the bus with the wheels on `road`.
    pub fn wire(&self, chip: &mut Sh7059, road: &Road) -> Result<(), String> {
        if let Some(path) = &self.eeprom {
            let image = std::fs::read(path).map_err(|e| format!("{path}: {e}"))?;
            let e = board::Eeprom::new(&image).map_err(|e| format!("{path}: {e}"))?;
            if e.len() != 4 * board::CHIP_BYTES {
                return Err(format!(
                    "{path}: {} bytes; the board has four 93C86, 8192 bytes",
                    e.len()
                ));
            }
            board::wire_eeproms(chip, &e, board::DEFAULT_LAYOUT);
        }
        board::wire_status(chip);
        let mut others = Periodic::default();
        for &(frame, ms) in &self.can {
            others.add(frame, ms, 0);
        }
        chip.set_can_source(Box::new(Merged(vec![
            Box::new(RollingWheels::new(road.clone())),
            Box::new(others),
        ])));
        Ok(())
    }
}

/// Sets each `key=value` of `given` over `s`; returns the barometer given, or 100 kPa.
pub fn sensors_over(given: &[String], s: &mut Sensors) -> Result<f64, String> {
    let mut rest = 100.0;
    for kv in given {
        let (k, v) = engine::sensors::parse(kv)?;
        s.set(k, v)?;
        if k == "baro" {
            rest = v;
        }
    }
    Ok(rest)
}

/// Options for configuring an ECU scenario run.
#[derive(Clone, Debug)]
pub struct ScenarioOptions {
    pub flash_path: String,
    pub rpm: f64,
    pub pedal_pct: f64,
    pub gear: u8,
    pub millis: u64,
    pub car: CarInputs,
}

impl Default for ScenarioOptions {
    fn default() -> Self {
        Self {
            flash_path: "flash.bin".into(),
            rpm: 2000.0,
            pedal_pct: 50.0,
            gear: 4, // 4th gear default for dyno / road load
            millis: 400,
            car: CarInputs::default(),
        }
    }
}

/// Builds, boots, and runs the simulated ECU scenario off idle.
pub fn run_scenario(opts: &ScenarioOptions) -> Result<ScenarioResult, String> {
    let bytes = std::fs::read(&opts.flash_path)
        .map_err(|e| format!("Failed to read flash file '{}': {e}", opts.flash_path))?;
    let mut chip =
        Sh7059::new(&bytes).map_err(|e| format!("Failed to initialize SH7059 core: {e}"))?;
    let addrs = addrs_for(&bytes)?;
    // Ignition on. Without it the firmware sees the key off, and its supervisor drops the
    // engine-running flag every few ticks however often this tool sets it.
    chip.adc.input[IGNITION.0] = IGNITION.1;

    let mut s = Sensors::idle();
    let (s1, s2) = pedal_sensors(opts.pedal_pct);
    s.set("pedal1", s1)?;
    s.set("pedal2", s2)?;
    let rest_kpa = opts.car.sensors(&mut s)?;

    for (c, v) in s.codes() {
        chip.adc.input[c] = v;
    }

    let mut pins = sh7059::pins::Merge::default();
    pins.0.push(Box::new(Wheels::new(opts.rpm, 0)));
    // Estimate initial MAF from RPM and pedal to prime the smoke limiter.
    let est_maf = (opts.rpm / 1000.0) * (18.0 + 0.65 * opts.pedal_pct);
    pins.0.push(Box::new(sh7059::pins::SquareWave::new(
        sh7059::pins::Pin::Ti0(2),
        MAF_KEY,
        maf_hz(est_maf),
        engine::wheel::CYCLES_PER_S,
        0,
    )));
    chip.set_stimulus(Box::new(pins));

    let road = Road::default();
    road.set(Vehicle::astra(opts.gear).kmh_at(opts.rpm));
    opts.car.wire(&mut chip, &road)?;

    let mut m = Machine::new(chip, true);
    opts.car.attach(&mut m)?;
    let wiring = Wiring {
        torque_at: Some(addrs.net_trq),
        quantity_at: Some(addrs.fuel_requested),
        rail_asked_at: Some(addrs.rail_pressure_desired),
        soi_asked_at: engine::software::identify(&bytes).and_then(|s| s.ram.soi_asked),
        injection_time_at: engine::software::identify(&bytes).map(|s| s.injection_time),
        ..ASTRA
    };
    let mut plants = Plants::new(wiring, opts.rpm, None, rest_kpa, 30.0);
    plants.physics = opts.car.physics();

    let mut last_vgt = 0.0;
    let mut last_scv_ma = 0.0;
    let mut last_egr = 0.0;
    let (mut last_boost, mut last_maf) = (0.0, 0.0);

    for _ in 0..opts.millis {
        m.run(1000 * bridge::link::CYCLES_PER_US);
        m.chip.hcan.ch[0].outbox.clear();
        let st = plants.step(&mut m, 0.001);
        // A steady point: the exhaust sensors and the turbine housing are where it takes
        // them, as if it had been held long enough (their lags are for `accel`).
        if let Some(ph) = plants.physics.as_mut() {
            if let Some(s) = ph.latest {
                ph.thermal.settle(&s, ph.ambient_c);
            }
        }

        last_vgt = st.vgt_duty.unwrap_or(0.0) * 100.0;
        last_scv_ma = st.scv_ma;
        last_egr = st.egr;
        last_boost = st.boost;
        last_maf = st.maf;
    }

    Ok(ScenarioResult {
        rpm: opts.rpm,
        pedal_pct: opts.pedal_pct,
        gear: opts.gear,
        pedal_ram_pct: f32_at(&m, addrs.pedal_position_ram),
        driver_demand_nm: f32_at(&m, addrs.driver_demand_trq),
        delivered_trq_nm: f32_at(&m, addrs.delivered_trq),
        net_trq_nm: f32_at(&m, addrs.net_trq),
        trq_limit_smoke_nm: f32_at(&m, addrs.trq_limit_smoke),
        fuel_req_mm3: f32_at(&m, addrs.fuel_requested),
        flow_limit_mm3: f32_at(&m, addrs.flow_limit),
        boost_desired_kpa: f32_at(&m, addrs.boost_pressure_desired),
        rail_desired_mpa: f32_at(&m, addrs.rail_pressure_desired),
        vgt_duty_pct: last_vgt,
        scv_current_ma: last_scv_ma,
        egr_position_pct: last_egr,
        boost_kpa: last_boost,
        maf_gs: last_maf,
        soi_asked: wiring.soi_asked_at.map_or(f64::NAN, |a| f32_at(&m, a)),
        pulses: main_pulses(&m, opts.rpm),
        physics: plants.physics.as_ref().and_then(|p| p.latest),
        thermal: plants.physics.as_ref().map(|p| p.thermal),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn car_inputs_take_their_options_and_leave_the_rest() {
        let mut car = CarInputs::default();
        assert!(car.option("--eeprom", "e.bin").unwrap());
        assert!(car.option("--can", "4E9:0102@760").unwrap());
        assert!(!car.option("--rpm", "2000").unwrap());
        assert!(car.option("--can", "4E9:01").is_err());
        assert_eq!(car.eeprom.as_deref(), Some("e.bin"));
        assert_eq!(
            (car.can.len(), car.can[0].0.id, car.can[0].1),
            (1, 0x4E9, 760.0)
        );
    }

    #[test]
    fn a_barometer_given_is_where_the_manifold_rests() {
        let mut car = CarInputs::default();
        assert!(car.option("--sensor", "baro=70").unwrap());
        assert!(car.option("--sensor", "nonsense").is_err());
        let mut s = Sensors::idle();
        assert_eq!(car.sensors(&mut s).unwrap(), 70.0);
        assert_eq!(
            CarInputs::default().sensors(&mut Sensors::idle()).unwrap(),
            100.0
        );
    }
}
