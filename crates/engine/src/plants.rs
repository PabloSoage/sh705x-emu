//! The plants around the ECU, stepped together: the SCV's current, the EGR valve and the
//! fresh air it leaves, the turbocharger, and, if asked, the crankshaft on the firmware's
//! torque. What the firmware drives goes into them and what they give comes back to its
//! inputs, so its own loops close through them.
//!
//! [`Plants::step`] follows a stretch of ECU time the caller has just run: the command
//! line steps them every millisecond from power-on (the firmware tests some actuators at
//! power-on, and a plant that starts later fails those tests: resultados fase 9), and the
//! GUI after each slice it runs.

use crate::actuators::{Egr, Solenoid};
use crate::bus::Road;
use crate::crank::Crank;
use crate::physics::{Maxima, PILOTS, Physics, Pilot, Snapshot, Thermal};
use crate::rail::Rail;
use crate::sensors::{Input, MAF_KEY, input, maf_hz};
use crate::software::Software;
use crate::turbo::Turbo;
use crate::vehicle::Vehicle;
use crate::wheel::CYCLES_PER_S;
use sh7059::Machine;

/// Where the plants meet one ECU: its outputs, as ATU-II (channel 0/1 = 6/7, timer
/// 0..3 = A..D), and the floats in RAM they read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Wiring {
    /// The SCV's PWM.
    pub scv: (usize, usize),
    /// The VGT's solenoid.
    pub vgt: (usize, usize),
    /// The half of the EGR's H-bridge that opens it.
    pub egr_open: (usize, usize),
    /// The half that closes it.
    pub egr_close: (usize, usize),
    /// The firmware's net torque, N·m (what 0x1A2D reports), where its release is known.
    pub torque_at: Option<u32>,
    /// The fuel per stroke it asks for, mm³, where its release is known.
    pub quantity_at: Option<u32>,
    /// The rail pressure it asks for, MPa (what 0x308A reports), where its release is known.
    pub rail_asked_at: Option<u32>,
    /// The main injection timing it asks for, ° BTDC, where its release is known.
    pub soi_asked_at: Option<u32>,
    /// The descriptor of its map of injection time, where its release is known.
    pub injection_time_at: Option<u32>,
}

/// The outputs of the Astra J's board (A17DTJ), found in its firmware NCLSW420AX36 [MED],
/// with no release's variables (see [`Wiring::of`]):
/// - the SCV on 6A: the firmware writes its command (0x323D, `FFFEF9C0`, % on-time) there,
///   with a period it varies (`0xC4A4`);
/// - the VGT on 7A, which carries the vane command 0x2041 reports (`FFFEFDDC`);
/// - the EGR's H-bridge: a positive command on 7D, a negative one on 7C (`0xB76C`).
pub const ASTRA: Wiring = Wiring {
    scv: (0, 0),
    vgt: (1, 0),
    egr_open: (1, 3),
    egr_close: (1, 2),
    torque_at: None,
    quantity_at: None,
    rail_asked_at: None,
    soi_asked_at: None,
    injection_time_at: None,
};

impl Wiring {
    /// The Astra's board running `software`; without its variables if it is not a release
    /// known, so that the plants never read another release's.
    pub fn of(software: Option<&Software>) -> Self {
        Self {
            torque_at: software.map(|s| s.ram.torque),
            quantity_at: software.map(|s| s.ram.quantity),
            rail_asked_at: software.map(|s| s.ram.rail_asked),
            soi_asked_at: software.and_then(|s| s.ram.soi_asked),
            injection_time_at: software.map(|s| s.injection_time),
            ..ASTRA
        }
    }
}

/// Time an injector is driven before fuel flows, µs, where its firmware's own map is not
/// known [SUP].
const DEAD_US: f64 = 230.0;

/// The injectors as the firmware knows them: the time it drives one for the fuel it wants,
/// by rail pressure, read from the flash itself.
#[derive(Clone, Debug)]
pub struct Injector {
    /// Rail pressures, MPa, and fuel, mm³.
    rail: Vec<f64>,
    fuel: Vec<f64>,
    /// Times, ms, a row of rail pressures per fuel.
    ms: Vec<f64>,
}

impl Injector {
    /// The map whose descriptor is at `at`: counts, the pointers to its axes (floats) and to
    /// its cells (16-bit words with a scale). None if it does not read as one.
    pub fn read(m: &Machine, at: u32) -> Option<Self> {
        let byte = |a: u32| m.chip.peek(a) as u32;
        let half = |a: u32| byte(a) << 8 | byte(a + 1);
        let long = |a: u32| half(a) << 16 | half(a + 2);
        let (nx, ny) = (half(at), half(at + 2));
        if !(2..=64).contains(&nx) || !(2..=64).contains(&ny) || byte(at + 16) != 8 {
            return None;
        }
        let axis = |p: u32, n: u32| (0..n).map(|k| f32_at(m, p + 4 * k)).collect::<Vec<_>>();
        let (scale, offset) = (f32_at(m, at + 20), f32_at(m, at + 24));
        let cells = long(at + 12);
        let map = Self {
            rail: axis(long(at + 4), nx),
            fuel: axis(long(at + 8), ny),
            ms: (0..nx * ny)
                .map(|k| offset + scale * half(cells + 2 * k) as f64)
                .collect(),
        };
        let rising = |v: &[f64]| v.windows(2).all(|w| w[0] < w[1]);
        (rising(&map.rail) && rising(&map.fuel)).then_some(map)
    }

    /// The fuel, mm³, of a pulse of `us` with the rail at `mpa`.
    pub fn fuel(&self, us: f64, mpa: f64) -> f64 {
        let n = self.rail.len();
        let p = mpa.clamp(self.rail[0], self.rail[n - 1]);
        let i = self
            .rail
            .iter()
            .rposition(|&r| r <= p)
            .unwrap_or(0)
            .min(n - 2);
        let f = (p - self.rail[i]) / (self.rail[i + 1] - self.rail[i]);
        let time = |j: usize| {
            let r = &self.ms[j * n..];
            r[i] + (r[i + 1] - r[i]) * f
        };
        let t = us / 1000.0;
        let last = self.fuel.len() - 1;
        for j in 1..=last {
            let (a, b) = (time(j - 1), time(j));
            if t < b || j == last {
                let q = if b > a { (t - a) / (b - a) } else { 1.0 };
                return (self.fuel[j - 1] + (self.fuel[j] - self.fuel[j - 1]) * q).max(0.0);
            }
        }
        0.0
    }
}

/// The injections before the main one, from the injectors' own pulses (TO8I..L) of the last
/// engine cycle before cycle `now`, at `rpm` with `fuel` mm³ a stroke: none where the
/// firmware fires none (its immobiliser shut). The main one is the longest; the fuel is
/// shared out by what `flows` gives for each pulse's length, µs.
fn pilots(
    pulses: &std::collections::VecDeque<(u8, u64, u64)>,
    now: u64,
    rpm: f64,
    fuel: f64,
    flows: &dyn Fn(f64) -> f64,
) -> [Pilot; PILOTS] {
    let mut out = [Pilot::default(); PILOTS];
    if rpm <= 0.0 {
        return out;
    }
    let per_deg = CYCLES_PER_S * 60.0 / (rpm * 360.0);
    let from = now as f64 - 720.0 * per_deg;
    let recent = || {
        pulses
            .iter()
            .rev()
            .take_while(|p| p.2 as f64 >= from)
            .filter(|p| (8..12).contains(&p.0))
    };
    let longest = recent().map(|p| p.2 - p.1).max().unwrap_or(0) as f64;
    // The newest as long as the longest, near enough: a pilot whose main is still to come
    // is passed over.
    let Some(main) = recent().find(|p| (p.2 - p.1) as f64 > 0.9 * longest) else {
        return out;
    };
    let flows = |p: &(u8, u64, u64)| flows((p.2 - p.1) as f64 / CYCLES_PER_S * 1e6);
    let before: Vec<_> = pulses
        .iter()
        .rev()
        .take_while(|p| p.2 as f64 >= from - 120.0 * per_deg)
        .filter(|p| p.0 == main.0 && p.1 < main.1 && (main.1 - p.1) as f64 <= 120.0 * per_deg)
        .take(PILOTS)
        .collect();
    let total = flows(main) + before.iter().map(|p| flows(p)).sum::<f64>();
    if total > 0.0 {
        for (slot, p) in out.iter_mut().zip(before) {
            *slot = Pilot {
                ahead_deg: (main.1 - p.1) as f64 / per_deg,
                fuel_mm3: fuel * flows(p) / total,
            };
        }
    }
    out
}

/// A big-endian float in the chip's memory.
pub fn f32_at(m: &Machine, addr: u32) -> f64 {
    let bits = (0..4).fold(0u32, |v, k| v << 8 | m.chip.peek(addr + k) as u32);
    f32::from_bits(bits) as f64
}

/// What one step gave.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct State {
    /// Engine speed, rpm.
    pub rpm: f64,
    /// SCV duty the firmware drives, if its timer runs.
    pub scv_duty: Option<f64>,
    /// VGT duty, if its timer runs.
    pub vgt_duty: Option<f64>,
    /// SCV current, mA.
    pub scv_ma: f64,
    /// EGR net drive, opening minus closing, -1..1.
    pub egr_drive: f64,
    /// EGR position, % open.
    pub egr: f64,
    /// Fresh air the MAF reads, g/s; 0 with the engine stopped.
    pub maf: f64,
    /// Manifold pressure, kPa: the resting value plus the turbocharger's boost.
    pub boost: f64,
    /// The firmware's net torque, N·m; NaN where its variable is not known.
    pub torque: f64,
    /// The fuel per stroke it asks for, mm³; NaN where its variable is not known.
    pub quantity: f64,
    /// Rail pressure, MPa; NaN where the firmware's setpoint is not known.
    pub rail: f64,
    /// Road speed, km/h (0.0 in neutral or without a vehicle).
    pub kmh: f64,
    /// The engine's physics at this moment, if the plants run it (see [`Plants::physics`]).
    pub physics: Option<Snapshot>,
    /// Its slow state: coolant, oil, turbine housing, exhaust sensors.
    pub thermal: Option<Thermal>,
    /// The highest values it has given.
    pub maxima: Option<Maxima>,
}

/// The plants and the inputs they feed.
#[derive(Clone, Debug)]
pub struct Plants {
    /// Where they meet the ECU.
    pub wiring: Wiring,
    /// The crankshaft, if the engine turns on the firmware's torque; otherwise the speed is
    /// held at [`Plants::rpm`].
    pub crank: Option<Crank>,
    /// Optional vehicle + gearbox coupled to the crankshaft.
    pub vehicle: Option<Vehicle>,
    /// Optional road speed updated on the CAN bus when `vehicle` is set.
    pub road: Option<Road>,
    /// The crankshaft is held at its speed for now (while the firmware boots: its torque
    /// only means something once it runs its idle governor).
    pub held: bool,
    /// Engine speed, rpm.
    pub rpm: f64,
    /// Manifold pressure with no boost, kPa.
    pub rest_kpa: f64,
    /// Manifold air temperature, °C.
    pub intake_c: f64,
    /// The SCV coil.
    pub scv: Solenoid,
    /// The EGR valve.
    pub egr: Egr,
    /// The turbocharger.
    pub turbo: Turbo,
    /// The high-pressure fuel rail.
    pub rail: Rail,
    /// The engine's physics (cylinder, turbocharger, cooling and oil), if asked for: a
    /// model that reads the fuel, the timing and the boost and gives pressures and
    /// temperatures; with [`Physics::feed`] it feeds the firmware its coolant and exhaust
    /// temperature sensors.
    pub physics: Option<Physics>,
    /// The injectors' map, read from the flash when the physics first needs it.
    injector: Option<Injector>,
    scv_in: &'static Input,
    egr_in: &'static Input,
    boost_in: &'static Input,
    rail_in: &'static Input,
    dpf_in: &'static Input,
    /// The last code given to the filter's sensor. While the input still holds it, the
    /// plants drive it; a value set by hand stays.
    dpf_code: u16,
}

impl Plants {
    /// The plants of `wiring`, the engine at `rpm` (turning on the firmware's torque if
    /// `crank` is given and the torque is known, from `rpm`), the manifold at `rest_kpa` with no boost and
    /// `intake_c`.
    pub fn new(
        wiring: Wiring,
        rpm: f64,
        crank: Option<Crank>,
        rest_kpa: f64,
        intake_c: f64,
    ) -> Self {
        let crank = crank.filter(|_| wiring.torque_at.is_some());
        let rpm = crank.as_ref().map_or(rpm, |c| c.rpm);
        let mut rail = Rail::astra();
        if rpm > 0.0 {
            rail.p = 23.7;
        }
        Self {
            wiring,
            rpm,
            crank,
            vehicle: None,
            road: None,
            held: false,
            rest_kpa,
            intake_c,
            scv: Solenoid::scv(),
            egr: Egr::new(),
            turbo: Turbo::new(),
            rail,
            physics: None,
            injector: None,
            scv_in: input("scv-feedback").expect("scv-feedback curve"),
            egr_in: input("egr").expect("egr curve"),
            boost_in: input("boost").expect("boost curve"),
            rail_in: input("rail").expect("rail curve"),
            dpf_in: input("dpf").expect("dpf curve"),
            dpf_code: input("dpf").expect("dpf curve").code(0.0),
        }
    }

    /// Steps the plants over the `dt` seconds of ECU time just run, on what the firmware
    /// drives now, and feeds them back to its inputs.
    pub fn step(&mut self, m: &mut Machine, dt: f64) -> State {
        let w = self.wiring;
        let read = |m: &Machine, at: Option<u32>| at.map_or(f64::NAN, |a| f32_at(m, a));
        let torque = read(m, w.torque_at);
        let quantity = read(m, w.quantity_at);
        let mut kmh = 0.0;
        if let Some(c) = self.crank.as_mut().filter(|_| !self.held) {
            let was = self.rpm;
            if let Some(v) = &self.vehicle {
                let (rpm, k) = v.step(c, torque, dt);
                self.rpm = rpm;
                kmh = k;
                if let Some(r) = &self.road {
                    r.set(kmh);
                }
            } else {
                self.rpm = c.step(torque, dt);
            }
            if self.rpm != was {
                m.chip.stimulus_set("rpm", self.rpm);
            }
        } else if let Some(v) = &self.vehicle {
            kmh = v.kmh_at(self.rpm);
            if let Some(r) = &self.road {
                r.set(kmh);
            }
        }
        let duty = |(c, k): (usize, usize)| m.chip.pwm_duty(c, k);
        let scv_duty = duty(w.scv);
        let vgt_duty = duty(w.vgt);
        let egr_drive = duty(w.egr_open).unwrap_or(0.0) - duty(w.egr_close).unwrap_or(0.0);
        self.scv.step(scv_duty.unwrap_or(0.0), dt);
        let egr_sensor = self.egr.step(egr_drive, dt);
        let egr = egr_sensor.max(0.0);
        m.chip.adc.input[self.scv_in.channel] = self.scv_in.code(self.scv.milliamps());
        m.chip.adc.input[self.egr_in.channel] = self.egr_in.code(egr_sensor);
        let rail = if let Some(addr) = w.rail_asked_at {
            let asked = f32_at(m, addr);
            if asked.is_finite() && asked >= 0.0 {
                let p = self.rail.step(asked, dt);
                m.chip.adc.input[self.rail_in.channel] = self.rail_in.code(p);
                p
            } else {
                f64::NAN
            }
        } else {
            f64::NAN
        };
        // The turbine on the fuel the firmware asks for, with its vanes where it puts them;
        // no boost where the fuel is not known.
        let burnt = w.quantity_at.map_or(0.0, |_| quantity);
        let vgt = vgt_duty.unwrap_or(0.0) * 100.0;
        let table = self.turbo.step(self.rpm, burnt, vgt, dt);
        let shaft = self.physics.as_ref().and_then(|p| p.shaft);
        let boost = self.rest_kpa + shaft.map_or(table, |s| s.boost_kpa);
        m.chip.adc.input[self.boost_in.channel] = self.boost_in.code(boost);
        let maf = if self.rpm > 0.0 {
            let g = crate::air::fresh_air_g_per_s(self.rpm, boost, self.intake_c, egr);
            m.chip.stimulus_set(MAF_KEY, maf_hz(g));
            g
        } else {
            0.0
        };
        let dpf = &mut m.chip.adc.input[self.dpf_in.channel];
        if *dpf == self.dpf_code {
            *dpf = self.dpf_in.code(crate::dpf::drop_kpa(maf));
            self.dpf_code = *dpf;
        }
        if self.physics.is_some() && self.injector.is_none() {
            // Once: the descriptor is the release's, so it reads or it never will.
            self.injector = w.injection_time_at.and_then(|at| Injector::read(m, at));
        }
        if let Some(ph) = self.physics.as_mut() {
            let soi = w
                .soi_asked_at
                .map(|a| f32_at(m, a))
                .filter(|v| v.is_finite() && (-30.0..60.0).contains(v));
            let inputs =
                crate::physics::Inputs {
                    rpm: self.rpm,
                    fuel_mm3: burnt,
                    soi_btdc: soi,
                    manifold_kpa: boost,
                    baro_kpa: self.rest_kpa,
                    ambient_c: ph.ambient_c,
                    air_g_s: maf,
                    egr_share: crate::air::egr_fraction(egr),
                    rail_mpa: if rail.is_finite() { rail } else { 30.0 },
                    coolant_c: ph.thermal.coolant_c,
                    pilots: pilots(&m.chip.atu.pulses, m.cpu.cycles, self.rpm, burnt, &|us| {
                        match &self.injector {
                            Some(i) if rail.is_finite() => i.fuel(us, rail),
                            _ => (us - DEAD_US).max(0.0),
                        }
                    }),
                    vgt_pct: vgt,
                    back_kpa: None,
                };
            let known = self.rpm > 0.0 && w.quantity_at.is_some() && burnt.is_finite();
            ph.step(known.then_some(&inputs), kmh, dt);
            if ph.feed {
                for (key, v) in [
                    ("coolant", ph.thermal.coolant_c),
                    ("egt1", ph.thermal.egt1_c),
                    ("egt2", ph.thermal.egt2_c),
                ] {
                    let i = input(key).expect("known sensor");
                    m.chip.adc.input[i.channel] = i.code(v);
                }
            }
        }
        State {
            rpm: self.rpm,
            scv_duty,
            vgt_duty,
            scv_ma: self.scv.milliamps(),
            egr_drive,
            egr,
            maf,
            boost,
            torque,
            quantity,
            rail,
            kmh,
            physics: self.physics.as_ref().and_then(|p| p.latest),
            thermal: self.physics.as_ref().map(|p| p.thermal),
            maxima: self.physics.as_ref().map(|p| p.maxima),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_pilots_come_from_the_pulses() {
        // As measured on AX36 at 2500 rpm: 526 µs, then 1795 µs 2582 µs later.
        let us = |t: f64| (t * CYCLES_PER_S / 1e6) as u64;
        let mut pulses = std::collections::VecDeque::new();
        for (out, t) in [(8u8, 0.0), (10, 12_000.0), (11, 24_000.0)] {
            pulses.push_back((out, us(t), us(t + 526.0)));
            pulses.push_back((out, us(t + 2582.0), us(t + 4377.0)));
        }
        // A pilot whose main has not come yet.
        pulses.push_back((9, us(36_000.0), us(36_526.0)));
        let flows = |us: f64| (us - 300.0).max(0.0);
        let p = pilots(&pulses, us(36_600.0), 2500.0, 40.0, &flows);
        assert!((p[0].ahead_deg - 38.7).abs() < 0.1, "{p:?}");
        assert!(
            (p[0].fuel_mm3 - 40.0 * 226.0 / 1721.0).abs() < 0.05,
            "{p:?}"
        );
        assert_eq!(p[1], Pilot::default());
        // Long after the last pulse there are none.
        assert_eq!(
            pilots(&pulses, us(400_000.0), 2500.0, 40.0, &flows)[0],
            Pilot::default()
        );
    }

    #[test]
    fn the_injectors_map_gives_back_the_fuel() {
        let i = Injector {
            rail: vec![50.0, 100.0],
            fuel: vec![0.0, 10.0, 50.0],
            ms: vec![0.3, 0.2, 0.7, 0.5, 1.5, 1.1],
        };
        assert!((i.fuel(700.0, 50.0) - 10.0).abs() < 1e-9);
        assert!((i.fuel(600.0, 75.0) - 10.0).abs() < 1e-9);
        assert!((i.fuel(800.0, 100.0) - 30.0).abs() < 1e-9);
        assert_eq!(i.fuel(100.0, 100.0), 0.0);
        // Past the last row it goes on along it.
        assert!(i.fuel(1250.0, 100.0) > 50.0);
    }
}
