//! A recorded pedal against time with the engine free in gear: the engine speed comes from
//! the firmware's net torque and the car's load ([`engine::vehicle::Vehicle`]), not from a
//! set point. For checking an acceleration against a recording of the car.

use crate::runner::{addrs_for, CarInputs};
use engine::bus::Road;
use engine::crank::Crank;
use engine::physics::Physics;
use engine::plants::{f32_at, Plants, Wiring, ASTRA};
use engine::sensors::{input, maf_hz, pedal_sensors, Sensors, MAF_KEY};
use engine::vehicle::Vehicle;
use engine::wheel::Wheels;
use sh7059::{Machine, Sh7059};
use std::fmt::Write as _;

/// The ignition input, AN14, and the code that reads as on.
const IGNITION: (usize, u16) = (14, 600);

/// Options of `accel`.
pub struct AccelOptions {
    /// Flash image.
    pub flash: String,
    /// Gear, 1..=6.
    pub gear: u8,
    /// Engine speed at the start, rpm.
    pub rpm: f64,
    /// The pedal: (s from the start, % of travel), times rising.
    pub pedal: Vec<(f64, f64)>,
    /// ECU time held at the starting speed and pedal before the run, s: the firmware boots
    /// and its loops settle.
    pub warm_s: f64,
    /// The car's load, over [`Vehicle::astra`]'s: mass (kg), rolling resistance and drag
    /// area (m²), where given.
    pub mass_kg: Option<f64>,
    pub c_rr: Option<f64>,
    pub cd_a: Option<f64>,
    /// Intake air temperature, °C: the sensor the firmware reads and the air plant's
    /// manifold temperature.
    pub intake_c: f64,
    /// Other sensors, `key=value` in physical units (engine::sensors).
    pub sensors: Vec<String>,
    /// What changes on the way.
    pub at: Vec<Change>,
    /// The EEPROM and the frames of the rest of the car.
    pub car: CarInputs,
    /// RAM printed as extra columns, named `0x...`.
    pub watch: Vec<Watch>,
    /// A recorded engine and road speed, (s, rpm, km/h), times rising: the crank follows it
    /// instead of turning on the firmware's torque, for transients where the clutch or the
    /// gear changes (the drive train is not modelled there).
    pub follow: Option<Vec<(f64, f64, f64)>>,
    /// Output every this many ms.
    pub every_ms: u64,
}

/// Reads `t,rpm,kmh` rows (a header line first) for [`AccelOptions::follow`].
pub fn read_follow(text: &str) -> Result<Vec<(f64, f64, f64)>, String> {
    let mut out: Vec<(f64, f64, f64)> = Vec::new();
    for (n, line) in text.lines().skip(1).enumerate() {
        if line.trim().is_empty() {
            continue;
        }
        let v: Vec<f64> = line
            .split(',')
            .map(|x| x.trim().parse::<f64>())
            .collect::<Result<_, _>>()
            .map_err(|_| format!("follow row {}: wants t,rpm,kmh", n + 1))?;
        let [t, rpm, kmh] = v[..] else {
            return Err(format!("follow row {}: wants t,rpm,kmh", n + 1));
        };
        if out.last().is_some_and(|&(t0, _, _)| t <= t0) {
            return Err(format!("follow row {}: t does not rise", n + 1));
        }
        out.push((t, rpm.max(0.0), kmh.max(0.0)));
    }
    if out.is_empty() {
        return Err("no follow rows".into());
    }
    Ok(out)
}

/// Linear between the samples, held past the ends.
fn follow_at(f: &[(f64, f64, f64)], t: f64) -> (f64, f64) {
    let k = f.partition_point(|&(x, _, _)| x <= t);
    if k == 0 {
        return (f[0].1, f[0].2);
    }
    if k == f.len() {
        return (f[k - 1].1, f[k - 1].2);
    }
    let ((t0, r0, v0), (t1, r1, v1)) = (f[k - 1], f[k]);
    let a = (t - t0) / (t1 - t0);
    (r0 + (r1 - r0) * a, v0 + (v1 - v0) * a)
}

/// A RAM value printed by `accel`: an f32, or a byte.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Watch {
    pub addr: u32,
    pub byte: bool,
}

impl Watch {
    /// `FFFF0D50` (f32) or `FFFEF7EE:u8`, with or without `0x`.
    pub fn parse(s: &str) -> Result<Self, String> {
        let (a, byte) = match s.strip_suffix(":u8") {
            Some(a) => (a, true),
            None => (s.strip_suffix(":f32").unwrap_or(s), false),
        };
        let addr = u32::from_str_radix(a.trim_start_matches("0x"), 16)
            .map_err(|_| format!("bad --watch '{s}'"))?;
        Ok(Self { addr, byte })
    }

    fn read(&self, m: &Machine) -> f64 {
        if self.byte {
            m.chip.peek(self.addr) as f64
        } else {
            f32_at(m, self.addr)
        }
    }
}

/// The pedal at `t`, linear between the samples, held past the ends.
fn pedal_at(p: &[(f64, f64)], t: f64) -> f64 {
    let k = p.partition_point(|&(x, _)| x <= t);
    if k == 0 {
        return p[0].1;
    }
    if k == p.len() {
        return p[k - 1].1;
    }
    let ((t0, v0), (t1, v1)) = (p[k - 1], p[k]);
    v0 + (v1 - v0) * (t - t0) / (t1 - t0)
}

/// Reads `t,pedal` rows (a header line first).
pub fn read_pedal(text: &str) -> Result<Vec<(f64, f64)>, String> {
    let mut out: Vec<(f64, f64)> = Vec::new();
    for (n, line) in text.lines().skip(1).enumerate() {
        if line.trim().is_empty() {
            continue;
        }
        let mut f = line.split(',').map(str::trim);
        let parse = |v: Option<&str>| v.and_then(|v| v.parse::<f64>().ok());
        let (Some(t), Some(p)) = (parse(f.next()), parse(f.next())) else {
            return Err(format!("pedal row {}: wants t,pedal", n + 1));
        };
        if out.last().is_some_and(|&(t0, _)| t <= t0) {
            return Err(format!("pedal row {}: t does not rise", n + 1));
        }
        out.push((t, p.clamp(0.0, 100.0)));
    }
    if out.is_empty() {
        return Err("no pedal rows".into());
    }
    Ok(out)
}

/// Runs the pedal and returns CSV rows every [`AccelOptions::every_ms`] of the run:
/// `t,pedal,rpm,kmh,torque,fuel,pedal_ram`
/// (the firmware's net torque, N·m, fuel per stroke, mm³, and the pedal it reads, %).
/// Each [`AccelOptions::watch`] adds a column with its value.
pub fn run_accel(o: &AccelOptions) -> Result<String, String> {
    let bytes = std::fs::read(&o.flash).map_err(|e| format!("{}: {e}", o.flash))?;
    let addrs = addrs_for(&bytes)?;
    let mut chip = Sh7059::new(&bytes).map_err(|e| format!("{}: {e}", o.flash))?;
    chip.adc.input[IGNITION.0] = IGNITION.1;
    let mut sensors = Sensors::idle();
    sensors.set("intake", o.intake_c)?;
    let given: Vec<String> = o.sensors.iter().chain(&o.car.sensors).cloned().collect();
    let rest_kpa = crate::runner::sensors_over(&given, &mut sensors)?;
    for (c, v) in sensors.codes() {
        chip.adc.input[c] = v;
    }
    let (p1, p2) = (
        input("pedal1").ok_or("no pedal1")?,
        input("pedal2").ok_or("no pedal2")?,
    );
    let set_pedal = |m: &mut Machine, travel: f64| {
        let (s1, s2) = pedal_sensors(travel);
        m.chip.adc.input[p1.channel] = p1.code(s1);
        m.chip.adc.input[p2.channel] = p2.code(s2);
    };

    let (rpm0, kmh0) = match &o.follow {
        Some(f) => follow_at(f, 0.0),
        None => (o.rpm, f64::NAN),
    };
    let mut pins = sh7059::pins::Merge::default();
    pins.0.push(Box::new(Wheels::new(rpm0, 0)));
    pins.0.push(Box::new(sh7059::pins::SquareWave::new(
        sh7059::pins::Pin::Ti0(2),
        MAF_KEY,
        maf_hz(rpm0 / 1000.0 * 20.0),
        engine::wheel::CYCLES_PER_S,
        0,
    )));
    chip.set_stimulus(Box::new(pins));
    let mut vehicle = Vehicle::astra(o.gear);
    vehicle.mass_kg = o.mass_kg.unwrap_or(vehicle.mass_kg);
    vehicle.c_rr = o.c_rr.unwrap_or(vehicle.c_rr);
    vehicle.cd_a = o.cd_a.unwrap_or(vehicle.cd_a);
    let road = Road::default();
    road.set(if o.follow.is_some() {
        kmh0
    } else {
        vehicle.kmh_at(rpm0)
    });
    o.car.wire(&mut chip, &road)?;

    let mut m = Machine::new(chip, true);
    o.car.attach(&mut m)?;
    let wiring = Wiring {
        torque_at: Some(addrs.net_trq),
        quantity_at: Some(addrs.fuel_requested),
        rail_asked_at: Some(addrs.rail_pressure_desired),
        soi_asked_at: engine::software::identify(&bytes).and_then(|s| s.ram.soi_asked),
        injection_time_at: engine::software::identify(&bytes).map(|s| s.injection_time),
        ..ASTRA
    };
    let mut plants = Plants::new(wiring, rpm0, Some(Crank::new(rpm0)), rest_kpa, o.intake_c);
    plants.physics = o.car.physics();
    if o.follow.is_none() {
        plants.vehicle = Some(vehicle);
        plants.road = Some(road.clone());
    }
    plants.held = true;
    let mut due: Vec<&Change> = o.at.iter().collect();
    due.sort_by(|a, b| b.t.total_cmp(&a.t));
    let every = o.every_ms.max(1);

    let ms = |s: f64| (s * 1000.0).round() as u64;
    let warm = ms(o.warm_s);
    let run = ms(o.pedal[o.pedal.len() - 1].0);
    let mut out = String::from("t,pedal,rpm,kmh,torque,fuel,pedal_ram");
    for w in &o.watch {
        write!(out, ",0x{:08X}", w.addr).unwrap();
    }
    if plants.physics.is_some() {
        out.push_str(",soi,pmax_bar,ca50,t3_c,egt1_c,egt2_c,p3_kpa,lambda,g_kwh,model_nm,coolant_c,oil_c,oil_bar,boost_kpa,turbo_rpm,piston_c");
    }
    out.push('\n');
    let mut last: Option<f64> = None;
    for k in 0..warm + run + 1 {
        let t = k as f64 / 1000.0 - o.warm_s;
        let p = pedal_at(&o.pedal, t.max(0.0));
        if last.is_none_or(|l| (p - l).abs() > 0.05) {
            set_pedal(&mut m, p);
            last = Some(p);
        }
        while let Some(c) = due.pop_if(|c| k >= warm && c.t <= t) {
            if c.physics {
                let ph = plants
                    .physics
                    .as_mut()
                    .ok_or("--at ...:physics:... needs --physics")?;
                ph.set(&c.key, c.value)?;
                continue;
            }
            let i = input(&c.key).ok_or_else(|| format!("no sensor '{}'", c.key))?;
            m.chip.adc.input[i.channel] = i.code(c.value);
            if c.key == "baro" {
                plants.rest_kpa = c.value;
            }
        }
        if let Some(f) = &o.follow {
            let (rpm, kmh) = follow_at(f, t.max(0.0));
            road.set(kmh);
            if (rpm - plants.rpm).abs() > 0.5 {
                plants.rpm = rpm;
                m.chip.stimulus_set("rpm", rpm);
            }
        } else if k == warm {
            plants.held = false;
        }
        m.run(1000 * bridge::link::CYCLES_PER_US);
        m.chip.hcan.ch[0].outbox.clear();
        let st = plants.step(&mut m, 0.001);
        let kmh = if o.follow.is_some() {
            road.kmh()
        } else {
            st.kmh
        };
        if k >= warm && (k - warm) % every == 0 {
            write!(
                out,
                "{:.1},{:.1},{:.0},{:.2},{:.1},{:.2},{:.1}",
                t,
                p,
                st.rpm,
                kmh,
                f32_at(&m, addrs.net_trq),
                f32_at(&m, addrs.fuel_requested),
                f32_at(&m, addrs.pedal_position_ram)
            )
            .unwrap();
            for w in &o.watch {
                write!(out, ",{:.3}", w.read(&m)).unwrap();
            }
            if let (Some(s), Some(th)) = (st.physics, st.thermal) {
                write!(
                    out,
                    ",{:.1},{:.1},{:.1},{:.0},{:.0},{:.0},{:.0},{:.2},{:.0},{:.1},{:.1},{:.1},{:.2},{:.1},{:.0},{:.0}",
                    s.soi_btdc,
                    s.cycle.peak_bar,
                    s.cycle.ca50,
                    s.turbo.before_c,
                    th.egt1_c,
                    th.egt2_c,
                    s.turbo.before_kpa,
                    s.cycle.lambda,
                    s.bsfc,
                    s.torque_nm,
                    th.coolant_c,
                    th.oil_c,
                    th.oil_bar,
                    st.boost,
                    s.turbo.speed_rpm,
                    th.piston_c
                )
                .unwrap();
            } else if plants.physics.is_some() {
                out.push_str(",,,,,,,,,,,,,,,,");
            }
            out.push('\n');
        }
    }
    Ok(out)
}

/// An input changed on the way (`--at`): seconds after the pedal starts, and a sensor or,
/// with `physics:` before it, a constant of the engine's physics.
#[derive(Clone, Debug, PartialEq)]
pub struct Change {
    /// Seconds after the pedal starts.
    pub t: f64,
    /// A constant of the physics rather than a sensor.
    pub physics: bool,
    /// Its name.
    pub key: String,
    /// The value it takes, in its own units.
    pub value: f64,
}

impl Change {
    /// Reads `<s>:<key>=<value>` or `<s>:physics:<name>=<value>`.
    pub fn parse(s: &str) -> Result<Self, String> {
        let bad = || format!("bad --at '{s}': want <s>:<key>=<value>");
        let (t, rest) = s.split_once(':').ok_or_else(bad)?;
        let (physics, kv) = match rest.strip_prefix("physics:") {
            Some(r) => (true, r),
            None => (false, rest),
        };
        let (key, value) = kv.split_once('=').ok_or_else(bad)?;
        let (t, value) = (
            t.parse().map_err(|_| bad())?,
            value.parse().map_err(|_| bad())?,
        );
        if physics {
            Physics::a17dtj(85.0, 20.0).set(key, value)?;
        } else if input(key).is_none() {
            return Err(format!("no sensor '{key}'"));
        }
        Ok(Self {
            t,
            physics,
            key: key.into(),
            value,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_change_on_the_way_is_a_sensor_or_a_constant() {
        let c = Change::parse("2.5:baro=80").unwrap();
        assert_eq!(
            (c.t, c.physics, c.key.as_str(), c.value),
            (2.5, false, "baro", 80.0)
        );
        assert!(Change::parse("3:physics:ambient=40").unwrap().physics);
        for bad in [
            "baro=80",
            "1:nothing=3",
            "1:physics:bore=3",
            "x:baro=80",
            "1:baro",
        ] {
            assert!(Change::parse(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn the_pedal_is_linear_between_samples_and_held_at_the_ends() {
        let p = read_pedal("t,pedal\n0,10\n1,30\n3,30\n").unwrap();
        assert_eq!(pedal_at(&p, -1.0), 10.0);
        assert_eq!(pedal_at(&p, 0.5), 20.0);
        assert_eq!(pedal_at(&p, 2.0), 30.0);
        assert_eq!(pedal_at(&p, 9.0), 30.0);
        assert!(read_pedal("t,pedal\n1,5\n1,6\n").is_err());
        assert!(read_pedal("t,pedal\n").is_err());
    }

    #[test]
    fn a_followed_speed_is_linear_between_samples() {
        let f = read_follow("t,rpm,kmh\n0,800,0\n2,1800,40\n").unwrap();
        assert_eq!(follow_at(&f, 1.0), (1300.0, 20.0));
        assert_eq!(follow_at(&f, 5.0), (1800.0, 40.0));
        assert!(read_follow("t,rpm,kmh\n0,800\n").is_err());
        assert!(read_follow("t,rpm,kmh\n1,800,0\n0,900,0\n").is_err());
    }
}
