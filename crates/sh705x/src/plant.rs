//! `sh705x plant`: run the engine on the firmware's own torque demand, immobiliser or
//! no immobiliser.
//!
//! With the immobiliser shut the firmware arms no injector, but it still computes how
//! much fuel it wants and the torque that fuel would give (resultados fase 8). Here a
//! crankshaft ([`engine::crank`]) turns under that torque, the crank wheel follows its
//! speed tooth by tooth, the MAF reads what the engine draws at that speed, and the SCV
//! and EGR plants close as in `sh705x actuators`. So the firmware's idle governor and
//! pedal map close their loop through a simulated engine: nothing in the firmware is
//! changed, and nothing here would make a real engine run. It needs to know where the
//! firmware keeps its torque ([`engine::software`]).

use crate::rig::Rig;
use crate::{EcuOptions, f32_at};
use engine::bus::{Road, RollingWheels};
use engine::crank::Crank;
use engine::vehicle::Vehicle;
use sh7059::Machine;
use std::fmt::Write as _;

/// Options of `sh705x plant`.
#[derive(Debug, PartialEq)]
pub struct PlantOptions {
    /// The ECU and the scenario (starting speed, sensors, pedal).
    pub ecu: EcuOptions,
    /// ECU time to run, milliseconds.
    pub millis: u64,
    /// Plant step, microseconds.
    pub step_us: u64,
    /// External load on the crank, N·m: by default [`IDLE_LOAD`].
    pub load: f64,
    /// Optional gearbox gear (`0` = neutral, `1..=6` = forward gear) for vehicle road load.
    pub gear: Option<u8>,
    /// Constants of the engine's physics, `name=value,...`
    /// ([`engine::physics::CONSTANTS`]).
    pub physics: Option<String>,
}

/// The load on a warm idling Astra beyond the friction the firmware models, N·m: the
/// torque its ECU reports then, which at a steady speed equals that load (median of
/// scanmatik-bench routes 67, 69 and 72, standing at 650-900 rpm with coolant at 70 °C
/// or more: 12.0 N·m, 9090 samples) [DER].
pub const IDLE_LOAD: f64 = 12.0;

/// The torque the firmware reports on diagnostics, N·m (0x1A2D, signed, 0.25 a bit).
fn diagnostic_torque(m: &mut Machine) -> Option<f64> {
    let mut link = bridge::link::VirtualLink::new(m, 0);
    let mut elm = bridge::elm::Elm327::new();
    elm.echo = false;
    let b: Vec<u8> = elm
        .line("221A2D", &mut link)
        .split_whitespace()
        .filter_map(|h| u8::from_str_radix(h, 16).ok())
        .collect();
    let at = b.windows(3).position(|w| w == [0x62, 0x1A, 0x2D])? + 3;
    let raw = i16::from_be_bytes([*b.get(at)?, *b.get(at + 1)?]);
    Some(raw as f64 * 0.25)
}

/// One sample of the trace.
struct Sample {
    t: f64,
    rpm: f64,
    kmh: f64,
    target: f64,
    torque: f64,
    quantity: f64,
    maf: f64,
    egr: f64,
    boost: f64,
    boost_asked: f64,
    vgt: f64,
}

/// Runs `sh705x plant`.
pub fn plant(o: &PlantOptions) -> Result<String, String> {
    let mut crank = Crank::new(o.ecu.rpm.unwrap_or(750) as f64);
    crank.load = o.load;
    let mut rig = Rig::new(&o.ecu, Some(crank), o.step_us)?;
    if let Some(g) = o.gear {
        let mut v = Vehicle::astra(g);
        v.aux_load_nm = o.load;
        let road = Road::default();
        road.set(v.kmh_at(rig.plants.rpm));
        rig.m
            .chip
            .set_can_source(Box::new(RollingWheels::new(road.clone())));
        rig.plants.vehicle = Some(v);
        rig.plants.road = Some(road);
    }

    let Some(ram) = rig.software.map(|s| s.ram) else {
        return Err("this software is not known: where it keeps its torque is not either".into());
    };
    // The RAM must hold what the diagnostics say, or the release is not what it says.
    // Torque can move during the diagnostic exchange itself, so bracket it before/after.
    let before = f32_at(&rig.m, ram.torque);
    let said = diagnostic_torque(&mut rig.m).ok_or("no answer to 0x1A2D")?;
    let after = f32_at(&rig.m, ram.torque);
    let (lo, hi) = (before.min(after) - 0.5, before.max(after) + 0.5);
    if !(lo..=hi).contains(&said) {
        return Err(format!(
            "the torque is not at {:08X} in this image ({before}..{after} there, {said} on \
             diagnostics): another software",
            ram.torque
        ));
    }

    let coolant = o
        .ecu
        .sensors
        .iter()
        .filter_map(|kv| engine::sensors::parse(kv).ok())
        .filter(|(k, _)| *k == "coolant")
        .map(|(_, v)| v)
        .next_back()
        .unwrap_or(85.0);
    let mut physics = engine::physics::Physics::a17dtj(coolant, 20.0);
    physics.set_all(o.physics.as_deref().unwrap_or(""))?;
    rig.plants.physics = Some(physics);
    let samples = o.millis * 1000 / o.step_us.max(1);
    let mut trace: Vec<Sample> = Vec::new();
    for k in 0..samples {
        let st = rig.step();
        trace.push(Sample {
            t: (k + 1) as f64 * rig.dt * 1000.0,
            rpm: st.rpm,
            kmh: st.kmh,
            target: f32_at(&rig.m, ram.idle_target),
            torque: st.torque,
            quantity: f32_at(&rig.m, ram.quantity),
            maf: st.maf,
            egr: st.egr,
            boost: st.boost,
            boost_asked: f32_at(&rig.m, ram.boost_asked),
            vgt: st.vgt_duty.unwrap_or(0.0) * 100.0,
        });
    }

    let mut out = String::new();
    match o.gear {
        Some(g) => writeln!(
            out,
            "Engine on the firmware's torque: {} ms, every {} µs, gear {}, aux load {} N·m",
            o.millis, o.step_us, g, o.load
        ),
        None => writeln!(
            out,
            "Engine on the firmware's torque: {} ms, every {} µs, external load {} N·m",
            o.millis, o.step_us, o.load
        ),
    }
    .unwrap();
    if o.gear.is_some() {
        writeln!(
            out,
            "{:>8} {:>8} {:>6} {:>8} {:>10} {:>9} {:>8} {:>6} {:>6} {:>6} {:>5}",
            "t/ms",
            "rpm",
            "km/h",
            "target",
            "torque/Nm",
            "fuel/mm3",
            "maf/g/s",
            "egr/%",
            "kPa",
            "asked",
            "vgt"
        )
        .unwrap();
    } else {
        writeln!(
            out,
            "{:>8} {:>8} {:>8} {:>10} {:>9} {:>8} {:>6} {:>6} {:>6} {:>5}",
            "t/ms",
            "rpm",
            "target",
            "torque/Nm",
            "fuel/mm3",
            "maf/g/s",
            "egr/%",
            "kPa",
            "asked",
            "vgt"
        )
        .unwrap();
    }
    // Show at most ~40 rows, thinning evenly, but always the last.
    let keep = (trace.len() / 40).max(1);
    for (i, r) in trace.iter().enumerate() {
        if i % keep == 0 || i + 1 == trace.len() {
            if o.gear.is_some() {
                writeln!(
                    out,
                    "{:>8.0} {:>8.1} {:>6.1} {:>8.0} {:>10.2} {:>9.2} {:>8.2} {:>6.1} {:>6.1} {:>6.1} {:>5.1}",
                    r.t,
                    r.rpm,
                    r.kmh,
                    r.target,
                    r.torque,
                    r.quantity,
                    r.maf,
                    r.egr,
                    r.boost,
                    r.boost_asked,
                    r.vgt
                )
                .unwrap();
            } else {
                writeln!(
                    out,
                    "{:>8.0} {:>8.1} {:>8.0} {:>10.2} {:>9.2} {:>8.2} {:>6.1} {:>6.1} {:>6.1} {:>5.1}",
                    r.t,
                    r.rpm,
                    r.target,
                    r.torque,
                    r.quantity,
                    r.maf,
                    r.egr,
                    r.boost,
                    r.boost_asked,
                    r.vgt
                )
                .unwrap();
            }
        }
    }
    // Settling: the speed over the last quarter.
    let tail = &trace[trace.len() - trace.len().div_ceil(4)..];
    let (lo, hi) = tail
        .iter()
        .map(|r| r.rpm)
        .fold((f64::MAX, f64::MIN), |(a, b), v| (a.min(v), b.max(v)));
    let mean = |f: fn(&Sample) -> f64| tail.iter().map(f).sum::<f64>() / tail.len() as f64;
    writeln!(out).unwrap();
    if o.gear.is_some() {
        writeln!(
            out,
            "Last quarter: {:.0} rpm ({:.1} km/h) on average (from {lo:.0} to {hi:.0}), aiming \
             at an idle of {:.0}; {:.1} N·m, {:.2} mm3 a stroke asked for; EGR {:.1} % open, \
             {:.2} g/s of fresh air; boost {:.1} kPa for {:.1} asked, VGT at {:.1} %.",
            mean(|r| r.rpm),
            mean(|r| r.kmh),
            mean(|r| r.target),
            mean(|r| r.torque),
            mean(|r| r.quantity),
            mean(|r| r.egr),
            mean(|r| r.maf),
            mean(|r| r.boost),
            mean(|r| r.boost_asked),
            mean(|r| r.vgt),
        )
        .unwrap();
    } else {
        writeln!(
            out,
            "Last quarter: {:.0} rpm on average (from {lo:.0} to {hi:.0}), aiming at an idle of \
             {:.0}; {:.1} N·m, {:.2} mm3 a stroke asked for; EGR {:.1} % open, {:.2} g/s of \
             fresh air; boost {:.1} kPa for {:.1} asked, VGT at {:.1} %.",
            mean(|r| r.rpm),
            mean(|r| r.target),
            mean(|r| r.torque),
            mean(|r| r.quantity),
            mean(|r| r.egr),
            mean(|r| r.maf),
            mean(|r| r.boost),
            mean(|r| r.boost_asked),
            mean(|r| r.vgt),
        )
        .unwrap();
    }
    if let Some(ph) = &rig.plants.physics {
        writeln!(out).unwrap();
        for line in engine::physics::report(ph.latest.as_ref(), &ph.thermal, Some(&ph.maxima)) {
            writeln!(out, "{line}").unwrap();
        }
    }
    Ok(out)
}
