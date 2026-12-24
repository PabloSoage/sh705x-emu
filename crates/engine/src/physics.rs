//! Engine physics: what the cylinders, the turbocharger and the cooling and oil circuits do
//! with the fuel, the injection timing and the boost the firmware asks for.
//!
//! None of this is measured on the car; it is a model, written from textbook correlations,
//! with the A17DTJ's published geometry and the rest assumed (each constant says which).
//! It answers "does this calibration make the engine run hotter or harder", not "this is
//! the pressure in cylinder 3". Its parts:
//!
//! - [`cycle`]: one cylinder's closed cycle, degree by degree from the inlet valve closing
//!   to the exhaust valve opening: the ignition delay (Hardenberg and Hase, summed as Livengood and Wu), the heat
//!   release (two Wiebe functions, premixed and diffusion, split as Watson), the heat lost
//!   to the walls (Woschni), and the work. It gives the peak pressure and where it comes,
//!   the pressure and temperature at the end of compression without combustion (what the
//!   boost and the compression ratio give before any fuel burns), the crank angles where
//!   10, 50 and 90 % of the fuel has burnt, and the gas at the exhaust valve opening.
//! - [`Turbo`]: the turbocharger's power balance: the compressor's work for the boost the
//!   manifold has (from the plants, which follow the car's), and the exhaust back pressure
//!   the turbine needs to give it, with the temperatures before and after the turbine.
//!   When the exhaust has not got the energy for that boost it says so.
//! - [`Snapshot`]: the engine's balance at one operating point: brake torque, power, the
//!   friction (Chen and Flynn) and pumping losses, the efficiency, the specific
//!   consumption, lambda, and where the fuel's energy goes.
//! - [`Thermal`]: what changes slowly: the coolant (thermostat, radiator, fan), the oil
//!   (its temperature, and its pressure from the pump and its viscosity), the turbine
//!   housing, and the two exhaust temperature sensors, with their lags.
//!
//! The ECU measures none of the cylinder pressure, the oil pressure or the oil temperature
//! (the A17DTJ has an oil level switch only, `oil-level` in [`crate::sensors`]). It does
//! measure the coolant and the two exhaust gas temperatures, which [`Thermal`] can feed it.

use std::f64::consts::PI;

/// Universal gas constant, J/(mol·K).
const R_UNIVERSAL: f64 = 8.314_462;
/// Specific gas constant of air, and taken for the burnt gas too, J/(kg·K).
const R_GAS: f64 = 287.05;
/// Specific heat of air at constant pressure, J/(kg·K).
const CP_AIR: f64 = 1005.0;
/// Specific heat of exhaust gas at constant pressure, J/(kg·K), and its ratio of heats.
const CP_EXHAUST: f64 = 1150.0;
const GAMMA_EXHAUST: f64 = 1.33;

/// Diesel: density (EN 590 allows 820–845 kg/m³), lower heating value, stoichiometric
/// air–fuel ratio and cetane number (EN 590's minimum) [CIT].
pub const FUEL_MG_PER_MM3: f64 = 0.835;
/// Lower heating value of diesel, J/kg.
pub const FUEL_LHV_J_PER_KG: f64 = 42.8e6;
/// Stoichiometric air–fuel ratio of diesel.
pub const AFR_STOICH: f64 = 14.5;
/// Cetane number of the fuel.
pub const CETANE: f64 = 51.0;

/// The engine's dimensions and valve events.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Geometry {
    /// Bore and stroke, m.
    pub bore: f64,
    /// Stroke, m.
    pub stroke: f64,
    /// Connecting rod, centre to centre, m.
    pub conrod: f64,
    /// Geometric compression ratio.
    pub compression: f64,
    /// Cylinders.
    pub cylinders: u32,
    /// Inlet valve closing and exhaust valve opening, crank degrees from the firing top
    /// dead centre (negative before it).
    pub ivc: f64,
    /// Exhaust valve opening, degrees after the firing TDC.
    pub evo: f64,
}

impl Geometry {
    /// The A17DTJ: 79 × 86 mm, 1686 cm³ [CIT]; 18.0:1 as published for the A17DT family
    /// [CIT], not measured on this engine; the rod and the valve events are assumed, the
    /// usual for a small diesel [SUP].
    pub const A17DTJ: Geometry = Geometry {
        bore: 0.079,
        stroke: 0.086,
        conrod: 0.140,
        compression: 18.0,
        cylinders: 4,
        ivc: -150.0,
        evo: 135.0,
    };

    /// Swept volume of one cylinder, m³.
    pub fn swept(&self) -> f64 {
        PI / 4.0 * self.bore * self.bore * self.stroke
    }

    /// Swept volume of the engine, m³.
    pub fn displacement(&self) -> f64 {
        self.swept() * self.cylinders as f64
    }

    fn clearance(&self) -> f64 {
        self.swept() / (self.compression - 1.0)
    }

    fn piston_area(&self) -> f64 {
        PI / 4.0 * self.bore * self.bore
    }

    /// Piston distance from top dead centre, m, at `deg`.
    fn travel(&self, deg: f64) -> f64 {
        let a = deg.to_radians();
        let r = self.stroke / 2.0;
        let l = self.conrod;
        r * (1.0 - a.cos()) + l - (l * l - (r * a.sin()).powi(2)).sqrt()
    }

    /// Cylinder volume, m³, at `deg`.
    pub fn volume(&self, deg: f64) -> f64 {
        self.clearance() + self.piston_area() * self.travel(deg)
    }

    /// dV/dθ, m³ per crank degree.
    fn dvolume(&self, deg: f64) -> f64 {
        let a = deg.to_radians();
        let r = self.stroke / 2.0;
        let l = self.conrod;
        let s = a.sin();
        let dx = r * s * (1.0 + r * a.cos() / (l * l - (r * s).powi(2)).sqrt());
        self.piston_area() * dx * PI / 180.0
    }

    /// Area the gas touches, m²: the head, the piston crown with its bowl (taken as 1.3
    /// times its section [SUP]) and the liner uncovered.
    fn wall_area(&self, deg: f64) -> f64 {
        let top = self.clearance() / self.piston_area();
        2.3 * self.piston_area() + PI * self.bore * (top + self.travel(deg))
    }

    /// Mean piston speed, m/s.
    pub fn piston_speed(&self, rpm: f64) -> f64 {
        2.0 * self.stroke * rpm / 60.0
    }
}

/// Ratio of specific heats of the cylinder gas at `t` K (Gatowski's fit) [CIT].
fn gamma(t: f64) -> f64 {
    (1.338 - 6.0e-5 * t + 1.0e-8 * t * t).clamp(1.22, 1.40)
}

/// Pilot injections taken at most.
pub const PILOTS: usize = 3;

/// An injection before the main one.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pilot {
    /// Crank degrees it starts before the main injection.
    pub ahead_deg: f64,
    /// Its fuel, mm³, part of the total per stroke; 0 for none.
    pub fuel_mm3: f64,
}

/// What one cylinder gets for a cycle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Charge {
    /// Engine speed, rpm.
    pub rpm: f64,
    /// Fuel per stroke, mm³, the pilots' included.
    pub fuel_mm3: f64,
    /// Start of the main injection, degrees before top dead centre.
    pub soi_btdc: f64,
    /// The injections before it.
    pub pilots: [Pilot; PILOTS],
    /// Manifold pressure, kPa, and temperature, °C.
    pub manifold_kpa: f64,
    /// Manifold temperature, °C.
    pub manifold_c: f64,
    /// Fresh air trapped, mg, and exhaust gas let in by the EGR with it, mg.
    pub air_mg: f64,
    /// Exhaust gas let in by the EGR, mg.
    pub egr_mg: f64,
    /// Rail pressure, MPa: a higher one atomises better and burns faster.
    pub rail_mpa: f64,
    /// Combustion chamber wall temperature, °C.
    pub wall_c: f64,
}

/// Cylinder pressure along the closed cycle, bar, a point every [`TRACE_DEG`] degrees from
/// the inlet valve closing on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Trace {
    /// Crank angle of the first point, degrees after TDC.
    pub from_deg: f64,
    /// Points in use.
    pub len: usize,
    /// The pressures.
    pub bar: [f32; TRACE_POINTS],
}

/// Crank degrees between two points of a [`Trace`].
pub const TRACE_DEG: f64 = 1.5;
/// Points a [`Trace`] can hold.
pub const TRACE_POINTS: usize = 240;

impl Default for Trace {
    fn default() -> Self {
        Self {
            from_deg: 0.0,
            len: 0,
            bar: [0.0; TRACE_POINTS],
        }
    }
}

impl Trace {
    /// Its points: degrees after TDC, bar.
    pub fn points(&self) -> impl Iterator<Item = (f64, f64)> + '_ {
        self.bar[..self.len]
            .iter()
            .enumerate()
            .map(|(k, &b)| (self.from_deg + k as f64 * TRACE_DEG, b as f64))
    }
}

/// One cylinder's closed cycle, from [`cycle`].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Cycle {
    /// Pressure, bar, and temperature, °C, at top dead centre with no combustion: what the
    /// boost and the compression give.
    pub compression_bar: f64,
    /// Temperature at TDC with no combustion, °C.
    pub compression_c: f64,
    /// Peak pressure, bar, the crank angle where it comes, and the steepest rise, bar/°.
    pub peak_bar: f64,
    /// Crank angle of the peak pressure, degrees after TDC.
    pub peak_deg: f64,
    /// Steepest pressure rise, bar per degree.
    pub rise_bar_per_deg: f64,
    /// Peak mean gas temperature, °C.
    pub peak_c: f64,
    /// Ignition delay, crank degrees, and the start of combustion, degrees after TDC.
    pub delay_deg: f64,
    /// Start of combustion, degrees after TDC.
    pub start_deg: f64,
    /// Share of the fuel that burns premixed, 0..1.
    pub premixed: f64,
    /// Crank angles where 10, 50 and 90 % of the fuel's heat has been released.
    pub ca10: f64,
    /// Crank angle where half the heat has been released.
    pub ca50: f64,
    /// Crank angle where 90 % of the heat has been released.
    pub ca90: f64,
    /// Gross indicated work of the closed cycle, J, and its mean effective pressure, bar.
    pub work_j: f64,
    /// Gross indicated mean effective pressure, bar.
    pub imep_bar: f64,
    /// Heat of the fuel, J, the share released (combustion efficiency), and the heat lost
    /// to the walls, J.
    pub fuel_j: f64,
    /// Share of the fuel heat released (combustion efficiency).
    pub burnt: f64,
    /// Heat lost to the walls, J.
    pub wall_j: f64,
    /// Gas at the exhaust valve opening: pressure, kPa, temperature, K.
    pub evo_kpa: f64,
    /// Gas temperature at the exhaust valve opening, K.
    pub evo_k: f64,
    /// Trapped mass, mg; lambda of the fresh air to the fuel.
    pub trapped_mg: f64,
    /// Lambda: fresh air over the stoichiometric air for the fuel.
    pub lambda: f64,
    /// Injections: the main one and its pilots.
    pub injections: u32,
    /// The pressure along it.
    pub trace: Trace,
}

/// Crank degrees per integration step.
const STEP: f64 = 0.25;

/// Combustion efficiency against lambda: complete above 1.4, falling to 85 % at 1.0, the
/// usual shape for a diesel's smoke limit [SUP].
fn burnt_share(lambda: f64) -> f64 {
    if !lambda.is_finite() || lambda >= 1.4 {
        0.99
    } else {
        (0.85 + (0.99 - 0.85) * (lambda - 1.0) / 0.4).clamp(0.5, 0.99)
    }
}

/// Ignition delay, crank degrees, with the gas at `p_bar` and `t_k` when the fuel comes
/// (Hardenberg and Hase, Heywood eq. 10.37) [CIT].
fn ignition_delay(g: &Geometry, rpm: f64, p_bar: f64, t_k: f64) -> f64 {
    let ea = 618_840.0 / (CETANE + 25.0);
    let p = p_bar.max(13.0);
    let exponent =
        ea * (1.0 / (R_UNIVERSAL * t_k) - 1.0 / 17_190.0) + (21.2 / (p - 12.4)).powf(0.63);
    ((0.36 + 0.22 * g.piston_speed(rpm)) * exponent.exp()).clamp(0.5, 40.0)
}

/// Fraction burnt by a Wiebe function starting at `start` and lasting `length` degrees.
fn wiebe(deg: f64, start: f64, length: f64, m: f64) -> f64 {
    if deg <= start {
        0.0
    } else {
        let x = ((deg - start) / length).min(1.5);
        1.0 - (-6.9 * x.powf(m + 1.0)).exp()
    }
}

/// One injection's burn.
#[derive(Clone, Copy, Debug)]
struct Burn {
    /// Where the fuel comes, degrees after TDC, and its share of the stroke's.
    at: f64,
    share: f64,
    /// The share of its ignition delay gone by.
    waited: f64,
    /// Where it lights (infinite until it does), and its premixed share.
    start: f64,
    premixed: f64,
}

impl Default for Burn {
    fn default() -> Self {
        Self {
            at: 0.0,
            share: 0.0,
            waited: 0.0,
            start: f64::INFINITY,
            premixed: 0.0,
        }
    }
}

impl Burn {
    /// The share of the stroke's fuel it has burnt by `deg`, its diffusion burn lasting
    /// `diffusion` degrees.
    fn released(&self, deg: f64, diffusion: f64) -> f64 {
        self.share
            * (self.premixed * wiebe(deg, self.start, 10.0, 2.0)
                + (1.0 - self.premixed) * wiebe(deg, self.start, diffusion, 0.8))
    }
}

/// The closed cycle of one cylinder of `g` with `c`.
pub fn cycle(g: &Geometry, c: &Charge) -> Cycle {
    let rpm = c.rpm.max(100.0);
    let trapped = (c.air_mg + c.egr_mg).max(1.0) * 1e-6; // kg
    let t_ivc = c.manifold_c + 273.15 + 15.0; // warmed by the port and the residual gas [SUP]
    let v_ivc = g.volume(g.ivc);
    // The trapped mass sets the pressure at the valve closing with the temperature.
    let p_ivc = trapped * R_GAS * t_ivc / v_ivc; // Pa
    let fuel_kg = c.fuel_mm3.max(0.0) * FUEL_MG_PER_MM3 * 1e-6;
    let lambda = if fuel_kg > 0.0 {
        c.air_mg * 1e-6 / (fuel_kg * AFR_STOICH)
    } else {
        f64::INFINITY
    };
    let burnt = burnt_share(lambda);
    let fuel_j = fuel_kg * FUEL_LHV_J_PER_KG;
    let heat = fuel_j * burnt;
    let wall_k = c.wall_c + 273.15;
    let sp = g.piston_speed(rpm);
    let s_per_deg = 1.0 / (6.0 * rpm);

    // Without combustion first: the end of compression.
    let (p_tdc, t_tdc) = {
        let (mut p, mut deg) = (p_ivc, g.ivc);
        while deg < 0.0 {
            let v = g.volume(deg);
            let t = p * v / (trapped * R_GAS);
            let h = woschni(g, p, t, 2.28 * sp, 0.0);
            let dq_wall = h * g.wall_area(deg) * (t - wall_k) * s_per_deg;
            let gm = gamma(t);
            let dp = (gm - 1.0) / v * (-dq_wall) - gm * p / v * g.dvolume(deg);
            p += dp * STEP;
            deg += STEP;
        }
        (p, p * g.volume(0.0) / (trapped * R_GAS))
    };
    let phi = if lambda.is_finite() {
        1.0 / lambda
    } else {
        0.0
    };
    // The injections, the main one first: where each comes and its share of the fuel. Each
    // lights after its own delay on the gas there is then, so a pilot that has burnt
    // shortens the main one's.
    let soi = -c.soi_btdc;
    let total = c.fuel_mm3.max(1e-9);
    let mut burns = [Burn::default(); PILOTS + 1];
    let mut main_share = 1.0;
    let mut n = 1;
    for pilot in c.pilots.iter().filter(|p| p.fuel_mm3 > 0.0) {
        let share = (pilot.fuel_mm3 / total).min(main_share);
        main_share -= share;
        burns[n] = Burn {
            at: soi - pilot.ahead_deg.max(0.0),
            share,
            ..Burn::default()
        };
        n += 1;
    }
    burns[0] = Burn {
        at: soi,
        share: main_share,
        ..Burn::default()
    };
    // Durations: premixed 10°; the diffusion burn longer with more fuel and speed, shorter
    // with more rail pressure: 45° at 2000 rpm, 40 mm³, 100 MPa [SUP]. A pilot burns
    // premixed.
    let diffusion_len = (45.0
        * (rpm / 2000.0).powf(0.35)
        * (c.fuel_mm3.max(1.0) * main_share / 40.0)
            .max(1e-3)
            .powf(0.4)
        * (100.0 / c.rail_mpa.max(20.0)).powf(0.25))
    .clamp(20.0, 90.0);

    // Woschni's reference state for the combustion term: the valve closing.
    let (p_r, t_r, v_r) = (p_ivc, t_ivc, v_ivc);
    let (mut p, mut deg) = (p_ivc, g.ivc);
    let mut pm = p_ivc; // motored pressure alongside
    let mut out = Cycle {
        compression_bar: p_tdc / 1e5,
        compression_c: t_tdc - 273.15,
        delay_deg: f64::NAN,
        start_deg: f64::NAN,
        fuel_j,
        burnt,
        trapped_mg: trapped * 1e6,
        lambda,
        injections: if fuel_kg > 0.0 { n as u32 } else { 0 },
        trace: Trace {
            from_deg: g.ivc,
            ..Trace::default()
        },
        ca10: f64::NAN,
        ca50: f64::NAN,
        ca90: f64::NAN,
        ..Cycle::default()
    };
    let mut peak_t = 0.0f64;
    let mut x_before = 0.0;
    let every = (TRACE_DEG / STEP) as usize;
    let mut step = 0;
    let mut lit = false;
    while deg < g.evo {
        let v = g.volume(deg);
        let dv = g.dvolume(deg);
        let t = p * v / (trapped * R_GAS);
        if step % every == 0 && out.trace.len < TRACE_POINTS {
            out.trace.bar[out.trace.len] = (p / 1e5) as f32;
            out.trace.len += 1;
        }
        step += 1;
        for (k, b) in burns[..n].iter_mut().enumerate() {
            if b.start.is_finite() || deg < b.at {
                continue;
            }
            // The gas changes while the fuel waits: it lights when the shares of the delay
            // run at each moment's pressure and temperature add up to one (Livengood and
            // Wu) [CIT].
            b.waited += STEP / ignition_delay(g, rpm, p / 1e5, t);
            if b.waited < 1.0 {
                continue;
            }
            b.start = deg + STEP;
            let delay = b.start - b.at;
            if k > 0 {
                b.premixed = 1.0;
                continue;
            }
            // Watson's premixed share, a = 0.926, b = 0.37, c = 0.26 [CIT].
            let delay_ms = delay * s_per_deg * 1000.0;
            b.premixed = (1.0 - 0.926 * phi.max(1e-3).powf(0.37) / delay_ms.max(0.05).powf(0.26))
                .clamp(0.02, 0.7);
            out.delay_deg = delay;
            out.start_deg = b.start;
            out.premixed = b.premixed;
        }
        let x: f64 = burns[..n]
            .iter()
            .map(|b| b.released(deg + STEP, diffusion_len))
            .sum();
        lit |= x > 0.0;
        let dq_fuel = heat * (x - x_before) / STEP;
        let w2 = if lit {
            3.24e-3 * v_r * t_r / (p_r * v_r) * (p - pm).max(0.0)
        } else {
            0.0
        };
        let h = woschni(g, p, t, 2.28 * sp, w2);
        let dq_wall = h * g.wall_area(deg) * (t - wall_k) * s_per_deg;
        let gm = gamma(t);
        let dp = (gm - 1.0) / v * (dq_fuel - dq_wall) - gm * p / v * dv;
        let gmm = gamma(pm * v / (trapped * R_GAS));
        pm += -gmm * pm / v * dv * STEP;
        out.work_j += p * dv * STEP;
        out.wall_j += dq_wall * STEP;
        out.rise_bar_per_deg = out.rise_bar_per_deg.max(dp / 1e5);
        p += dp * STEP;
        deg += STEP;
        if p / 1e5 > out.peak_bar {
            out.peak_bar = p / 1e5;
            out.peak_deg = deg;
        }
        peak_t = peak_t.max(t);
        for (share, slot) in [
            (0.1, &mut out.ca10),
            (0.5, &mut out.ca50),
            (0.9, &mut out.ca90),
        ] {
            if slot.is_nan() && heat > 0.0 && x >= share {
                *slot = deg;
            }
        }
        x_before = x;
    }
    out.peak_c = peak_t - 273.15;
    out.evo_kpa = p / 1000.0;
    out.evo_k = p * g.volume(g.evo) / (trapped * R_GAS);
    out.imep_bar = out.work_j / g.swept() / 1e5;
    out
}

/// Woschni's heat transfer coefficient, W/(m²·K), with the gas at `p` Pa and `t` K and a
/// gas velocity of `w1` m/s plus the combustion term `w2` (Heywood eq. 12.19) [CIT].
fn woschni(g: &Geometry, p: f64, t: f64, w1: f64, w2: f64) -> f64 {
    3.26 * g.bore.powf(-0.2) * (p / 1000.0).powf(0.8) * t.powf(-0.55) * (w1 + w2).powf(0.8)
}

/// The turbocharger's assumed efficiencies and the exhaust after it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Turbo {
    /// Compressor and turbine isentropic efficiencies, and the shaft's mechanical one.
    pub compressor: f64,
    /// Turbine isentropic efficiency.
    pub turbine: f64,
    /// Mechanical efficiency of the shaft.
    pub mechanical: f64,
    /// Intercooler effectiveness.
    pub intercooler: f64,
    /// Pressure drop of the air filter, kPa, at 0.1 kg/s (rising as the flow squared).
    pub filter_kpa: f64,
    /// Back pressure after the turbine (catalyst, particle filter, silencer), kPa, at
    /// 0.1 kg/s (as the flow squared).
    pub exhaust_kpa: f64,
    /// Share of the way from the gas at the valve opening (let down to the back pressure)
    /// to the coolant that the exhaust ports and manifold take off before the turbine.
    pub port_loss: f64,
    /// Compressor wheel, m.
    pub wheel: f64,
}

impl Turbo {
    /// A small VGT's usual figures [SUP]: 70 % compressor, 65 % turbine, 95 % shaft; a
    /// 75 % intercooler; 3 kPa through the filter and 15 kPa after the turbine at 0.1 kg/s.
    /// The port loss, 0.22, is fitted: with it the temperature after the turbine meets the
    /// car's EGT1 on average over eight full-load bands from 1500 to 4500 rpm, each within
    /// −66…+50 K (+19 K at a warm idle), with the firmware's own injection timing (see the
    /// test `against_the_car`) [DER].
    pub const A17DTJ: Turbo = Turbo {
        compressor: 0.70,
        turbine: 0.65,
        mechanical: 0.95,
        intercooler: 0.75,
        filter_kpa: 3.0,
        exhaust_kpa: 15.0,
        port_loss: 0.22,
        wheel: 0.044, // [SUP]
    };
}

/// Work a compressor wheel gives the air over its tip speed squared: a small backswept
/// wheel's usual figure [SUP].
const WORK_COEFFICIENT: f64 = 0.7;
/// Inertia of the shaft with its two wheels, kg·m² [SUP].
const SHAFT_INERTIA: f64 = 2.0e-5;
/// Ratio of heats exponent of air, (γ − 1) / γ.
const K_AIR: f64 = 0.4 / 1.4;
/// The same of the exhaust gas.
const K_EXHAUST: f64 = (GAMMA_EXHAUST - 1.0) / GAMMA_EXHAUST;

impl Turbo {
    /// Shaft speed, rpm, that heats the air `rise_k` K in the compressor.
    fn speed(&self, rise_k: f64) -> f64 {
        let tip = (CP_AIR * rise_k.max(0.0) / WORK_COEFFICIENT).sqrt();
        tip / (PI * self.wheel) * 60.0
    }

    /// Air pressure at the compressor's inlet, kPa, with `air` kg/s drawn at `baro` kPa,
    /// and the pressure lost from its outlet to the manifold (3 kPa at 0.1 kg/s [SUP]).
    fn ducts(&self, air: f64, baro: f64) -> (f64, f64) {
        let flow2 = (air / 0.1).powi(2);
        (baro - self.filter_kpa * flow2, 3.0 * flow2)
    }

    /// Pressure after the turbine, kPa, with `gas` kg/s of exhaust at `baro` kPa.
    fn after(&self, gas: f64, baro: f64) -> f64 {
        baro + self.exhaust_kpa * (gas / 0.1).powi(2)
    }
}

/// Mass flow over area, kg/(s·m²), through a nozzle from `p` kPa and `t` K to `after` kPa.
fn nozzle(p: f64, t: f64, after: f64) -> f64 {
    let g = GAMMA_EXHAUST;
    let choked = (2.0 / (g + 1.0)).powf(g / (g - 1.0));
    let r = (after / p).clamp(choked, 1.0);
    let f = (2.0 * g / (g - 1.0) * (r.powf(2.0 / g) - r.powf((g + 1.0) / g))).max(0.0);
    p * 1000.0 / (R_GAS * t).sqrt() * f.sqrt()
}

/// The turbine's effective area, cm², by the vanes' command, %: more command closes them.
///
/// Between 36 and 59 % it is the area that passes the car's gas at the back pressure
/// [`Turbo`]'s balance needs, at the car's own boost and usual command, averaged over 20 to
/// 60 mm³ (within 20 % of it; see the test `the_vanes_area`) [DER]. It stands for the vanes
/// only through that balance, whose efficiencies are assumed. The ends are carried on by
/// eye [SUP].
const VANES: [(f64, f64); 9] = [
    (0.0, 4.5),
    (28.0, 3.7),
    (36.0, 3.35),
    (37.7, 2.93),
    (51.0, 2.52),
    (55.1, 2.15),
    (56.4, 1.88),
    (59.0, 1.65),
    (100.0, 0.7),
];

/// The turbine's effective area, m², with the vanes' command at `vgt` %.
pub fn vane_area(vgt: f64) -> f64 {
    let v = vgt.clamp(0.0, 100.0);
    let k = VANES
        .iter()
        .position(|p| p.0 > v)
        .unwrap_or(VANES.len() - 1);
    let ((x0, y0), (x1, y1)) = (VANES[k - 1], VANES[k]);
    (y0 + (y1 - y0) * (v - x0) / (x1 - x0)) * 1e-4
}

/// The turbocharger's shaft turning on its own: the exhaust drives the turbine through the
/// vanes, the compressor takes its power off, and what is left speeds the shaft up. Its
/// boost then has the shaft's lag and falls short when the exhaust is short of energy,
/// where the plant's follows the car's own readings.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Shaft {
    /// Speed, rad/s.
    pub omega: f64,
    /// Manifold pressure over the barometer it gives, kPa.
    pub boost_kpa: f64,
    /// Back pressure before the turbine, kPa.
    pub back_kpa: f64,
}

impl Shaft {
    /// Advances `dt` seconds on the inputs `i` with the exhaust of `s`.
    pub fn step(&mut self, tb: &Turbo, i: &Inputs, s: &Snapshot, dt: f64) {
        let air = i.air_g_s.max(0.0) / 1000.0;
        let gas = air + s.fuel_kg_s;
        let after = tb.after(gas, i.baro_kpa);
        let t3 = s.turbo.before_c + 273.15;
        // The back pressure that passes the gas through the vanes.
        let area = vane_area(i.vgt_pct);
        let (mut lo, mut hi) = (after, MAX_BACK_KPA);
        for _ in 0..30 {
            let mid = 0.5 * (lo + hi);
            if nozzle(mid, t3, after) * area < gas {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        self.back_kpa = hi;
        let turbine =
            gas * CP_EXHAUST * t3 * tb.turbine * (1.0 - (after / self.back_kpa).powf(K_EXHAUST));
        let rise = |omega: f64| WORK_COEFFICIENT * (omega * tb.wheel / 2.0).powi(2) / CP_AIR;
        // Short steps: the shaft answers in tenths of a second.
        let n = (dt / 0.002).ceil().max(1.0);
        for _ in 0..n as usize {
            let compressor = air * CP_AIR * rise(self.omega);
            let net = turbine * tb.mechanical - compressor;
            let e = 0.5 * SHAFT_INERTIA * self.omega * self.omega + net * dt / n;
            self.omega = (2.0 * e.max(0.0) / SHAFT_INERTIA).sqrt();
        }
        let (inlet, drop) = tb.ducts(air, i.baro_kpa);
        let t1 = i.ambient_c + 273.15;
        let ratio = (1.0 + tb.compressor * rise(self.omega) / t1).powf(1.0 / K_AIR);
        self.boost_kpa = (inlet * ratio - drop - i.baro_kpa).max(0.0);
    }

    /// Its speed, rpm.
    pub fn rpm(&self) -> f64 {
        self.omega * 30.0 / PI
    }
}

/// The turbocharger's state at one operating point.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TurboState {
    /// Compressor inlet pressure, kPa, pressure ratio, outlet temperature, °C, and power, kW.
    pub inlet_kpa: f64,
    /// Compressor pressure ratio.
    pub ratio: f64,
    /// Compressor outlet temperature, °C.
    pub compressor_out_c: f64,
    /// Compressor power, kW.
    pub compressor_kw: f64,
    /// Compressor mass flow corrected to 298 K and 100 kPa, kg/s (for a compressor map).
    pub corrected_flow: f64,
    /// Air temperature after the intercooler, °C.
    pub charge_c: f64,
    /// Exhaust back pressure before the turbine, kPa, and after it.
    pub before_kpa: f64,
    /// Exhaust pressure after the turbine, kPa.
    pub after_kpa: f64,
    /// Exhaust temperature before and after the turbine, °C.
    pub before_c: f64,
    /// Exhaust temperature after the turbine, °C.
    pub after_c: f64,
    /// Shaft speed, rpm: the shaft's own with [`Shaft`], else what this compressor work
    /// takes from a wheel of the size assumed.
    pub speed_rpm: f64,
    /// The exhaust has not got the energy for this boost: the turbine would need more
    /// back pressure than [`MAX_BACK_KPA`].
    pub short: bool,
}

/// Highest back pressure before the turbine taken, kPa.
pub const MAX_BACK_KPA: f64 = 450.0;

/// The engine's balance at one operating point.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Snapshot {
    /// What it was computed for: speed, fuel per stroke, main injection timing (° BTDC)
    /// and whether that timing is the firmware's own setpoint (false: assumed).
    pub rpm: f64,
    /// Fuel per stroke, mm³.
    pub fuel_mm3: f64,
    /// Main injection timing, degrees before TDC.
    pub soi_btdc: f64,
    /// Whether that timing is the firmware's setpoint (false: assumed).
    pub soi_from_firmware: bool,
    /// The injections before the main one it was computed for.
    pub pilots: [Pilot; PILOTS],
    /// The closed cycle of one cylinder.
    pub cycle: Cycle,
    /// The turbocharger.
    pub turbo: TurboState,
    /// Mean effective pressures, bar: friction and pumping.
    pub fmep_bar: f64,
    /// Pumping mean effective pressure, bar.
    pub pmep_bar: f64,
    /// Brake torque, N·m, and power, kW.
    pub torque_nm: f64,
    /// Brake power, kW.
    pub power_kw: f64,
    /// Brake efficiency, 0..1, and specific consumption, g/kWh (NaN with no power).
    pub efficiency: f64,
    /// Brake specific fuel consumption, g/kWh (NaN with no power).
    pub bsfc: f64,
    /// Where the fuel's energy goes, shares of it: brake work, friction, pumping, walls,
    /// exhaust (with what does not burn).
    pub to_work: f64,
    /// Share of the fuel energy lost to friction.
    pub to_friction: f64,
    /// Share of the fuel energy spent pumping the gas.
    pub to_pumping: f64,
    /// Share of the fuel energy lost to the walls.
    pub to_walls: f64,
    /// Share of the fuel energy that leaves with the exhaust (and does not burn).
    pub to_exhaust: f64,
    /// Fuel, kg/s.
    pub fuel_kg_s: f64,
    /// Heat lost to the cylinders' walls, kW.
    pub walls_kw: f64,
    /// Heat into the coolant and into the oil, kW, from the walls and the friction.
    pub coolant_kw: f64,
    /// Heat into the oil, kW.
    pub oil_kw: f64,
}

/// What the physics needs from the plants at one moment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Inputs {
    /// Engine speed, rpm.
    pub rpm: f64,
    /// Fuel per stroke, mm³.
    pub fuel_mm3: f64,
    /// Main injection timing, ° BTDC, if the firmware's setpoint is known.
    pub soi_btdc: Option<f64>,
    /// Manifold pressure, kPa; barometer, kPa; ambient air, °C.
    pub manifold_kpa: f64,
    /// Barometric pressure, kPa.
    pub baro_kpa: f64,
    /// Ambient air, °C.
    pub ambient_c: f64,
    /// Fresh air, g/s (what the MAF reads), and EGR share of the charge, 0..1.
    pub air_g_s: f64,
    /// EGR share of the charge, 0..1.
    pub egr_share: f64,
    /// Rail pressure, MPa.
    pub rail_mpa: f64,
    /// Coolant, °C.
    pub coolant_c: f64,
    /// Injections before the main one, where the injectors' pulses are known.
    pub pilots: [Pilot; PILOTS],
    /// The vanes' command, %, for [`Shaft`].
    pub vgt_pct: f64,
    /// Back pressure before the turbine, kPa, where the shaft gives it; else the one the
    /// power balance needs.
    pub back_kpa: Option<f64>,
}

impl Default for Inputs {
    /// A warm engine idling at sea level.
    fn default() -> Self {
        Self {
            rpm: 750.0,
            fuel_mm3: 7.0,
            soi_btdc: None,
            manifold_kpa: 98.0,
            baro_kpa: 98.0,
            ambient_c: 20.0,
            air_g_s: 5.5,
            egr_share: 0.4,
            rail_mpa: 24.0,
            coolant_c: 85.0,
            pilots: [Pilot::default(); PILOTS],
            vgt_pct: 60.0,
            back_kpa: None,
        }
    }
}

/// Main injection timing taken where the firmware's is not known: 4° before TDC [SUP].
pub const SOI_ASSUMED: f64 = 4.0;

/// Friction mean effective pressure, bar, at `rpm` with a peak pressure of `peak_bar`, and
/// oil at `oil_c` (Chen and Flynn's form, 0.4 bar + 0.005·p_max + 0.09·S_p + 0.0009·S_p²,
/// with 20 % more per halving of the oil's fluidity under 90 °C) [CIT form, SUP constants].
pub fn fmep(g: &Geometry, rpm: f64, peak_bar: f64, oil_c: f64) -> f64 {
    let sp = g.piston_speed(rpm);
    let warm = 0.4 + 0.005 * peak_bar + 0.09 * sp + 0.0009 * sp * sp;
    let cold = (oil_viscosity(oil_c) / oil_viscosity(90.0)).max(1.0).log2();
    warm * (1.0 + 0.2 * cold)
}

/// Kinematic viscosity of a 5W-30 oil, cSt, at `t` °C: 65 at 40 °C and 11 at 100 °C, the
/// grade's usual [CIT], between them and beyond as `ln ν = a + b / (t + 95)` [SUP].
pub fn oil_viscosity(t: f64) -> f64 {
    (-1.598 + 779.2 / (t.max(-30.0) + 95.0)).exp()
}

/// The engine of `g` with the turbo `tb` at the point `i`, its oil at `oil_c`.
pub fn snapshot(g: &Geometry, tb: &Turbo, i: &Inputs, oil_c: f64) -> Snapshot {
    let rpm = i.rpm.max(100.0);
    let cyl = g.cylinders as f64;
    let cycles_per_s = rpm / 120.0 * cyl; // cylinder events per second
    let air_kg_s = i.air_g_s.max(0.0) / 1000.0;
    let fuel_kg_s = i.fuel_mm3.max(0.0) * FUEL_MG_PER_MM3 * 1e-6 * cycles_per_s;

    // Compressor: from the barometer, less the filter, to the manifold, plus the
    // intercooler's drop.
    let (inlet, drop) = tb.ducts(air_kg_s, i.baro_kpa);
    let ratio = ((i.manifold_kpa + drop) / inlet).max(1.0);
    let t1 = i.ambient_c + 273.15;
    let t2 = t1 * (1.0 + (ratio.powf(K_AIR) - 1.0) / tb.compressor);
    let compressor_w = air_kg_s * CP_AIR * (t2 - t1);
    let charge_k = t2 - tb.intercooler * (t2 - t1);

    // The cylinder, on the charge it gets.
    let egr = i.egr_share.clamp(0.0, 0.9);
    let air_mg = if cycles_per_s > 0.0 {
        air_kg_s / cycles_per_s * 1e6
    } else {
        0.0
    };
    let egr_mg = air_mg * egr / (1.0 - egr);
    // EGR gas, cooled, at about 150 °C [SUP], mixed into the charge.
    let manifold_k = (1.0 - egr) * charge_k + egr * 423.15;
    let soi = i.soi_btdc.unwrap_or(SOI_ASSUMED);
    let cy = cycle(
        g,
        &Charge {
            rpm,
            fuel_mm3: i.fuel_mm3,
            soi_btdc: soi,
            pilots: i.pilots,
            manifold_kpa: i.manifold_kpa,
            manifold_c: manifold_k - 273.15,
            air_mg,
            egr_mg,
            rail_mpa: i.rail_mpa,
            wall_c: i.coolant_c + 110.0, // the chamber's walls run hotter than the coolant [SUP]
        },
    );

    // Turbine: the back pressure that gives the compressor its power, with the exhaust
    // temperature from the gas at the valve opening let down to it.
    let exhaust_kg_s = air_kg_s + fuel_kg_s;
    let after = tb.after(exhaust_kg_s, i.baro_kpa);
    let need_w = compressor_w / tb.mechanical;
    let k_ex = K_EXHAUST;
    let gm = gamma(cy.evo_k);
    let t3_at = |p3: f64| -> f64 {
        // Blowdown to p3, then part of the way to the coolant through the port.
        let t = cy.evo_k * (p3 / cy.evo_kpa.max(p3)).powf((gm - 1.0) / gm);
        t - tb.port_loss * (t - (i.coolant_c + 273.15))
    };
    let mut p3 = (i.manifold_kpa * 1.1).max(after + 1.0);
    let mut short = false;
    if let Some(given) = i.back_kpa {
        p3 = given.clamp(after, MAX_BACK_KPA);
    }
    for _ in 0..if i.back_kpa.is_some() { 0 } else { 30 } {
        let t3 = t3_at(p3);
        let avail = exhaust_kg_s * CP_EXHAUST * t3 * tb.turbine;
        let share = if avail > 0.0 { need_w / avail } else { 1.0 };
        let next = if share >= 1.0 {
            MAX_BACK_KPA
        } else {
            after / (1.0 - share).powf(1.0 / k_ex)
        };
        let next = next.clamp(after, MAX_BACK_KPA);
        short = next >= MAX_BACK_KPA;
        if (next - p3).abs() < 0.05 {
            p3 = next;
            break;
        }
        p3 = 0.5 * (p3 + next);
    }
    let t3 = t3_at(p3);
    let t4 = t3 * (1.0 - tb.turbine * (1.0 - (after / p3).powf(k_ex)));
    let turbo = TurboState {
        inlet_kpa: inlet,
        ratio,
        compressor_out_c: t2 - 273.15,
        compressor_kw: compressor_w / 1000.0,
        corrected_flow: air_kg_s * (t1 / 298.0).sqrt() / (inlet / 100.0),
        charge_c: charge_k - 273.15,
        before_kpa: p3,
        after_kpa: after,
        before_c: t3 - 273.15,
        after_c: t4 - 273.15,
        speed_rpm: tb.speed(t2 - t1),
        short,
    };

    // The balance.
    let pmep = (p3 - i.manifold_kpa) / 100.0;
    let fmep = fmep(g, rpm, cy.peak_bar, oil_c);
    let bmep = cy.imep_bar - pmep - fmep;
    let torque = bmep * 1e5 * g.displacement() / (4.0 * PI);
    let power = torque * rpm * PI / 30.0 / 1000.0;
    let fuel_w = fuel_kg_s * FUEL_LHV_J_PER_KG;
    // Shares of the fuel's energy: none without fuel.
    let fuel_j = if cy.fuel_j > 0.0 { cy.fuel_j } else { f64::NAN };
    let per_cycle = |mep: f64| mep * 1e5 * g.swept() / fuel_j;
    let to_work = per_cycle(bmep);
    let to_friction = per_cycle(fmep);
    let to_pumping = per_cycle(pmep);
    let to_walls = cy.wall_j / fuel_j;
    let friction_kw = fmep * 1e5 * g.displacement() * rpm / 120.0 / 1000.0;
    let walls_kw = cy.wall_j * cycles_per_s / 1000.0;
    Snapshot {
        rpm,
        fuel_mm3: i.fuel_mm3,
        soi_btdc: soi,
        soi_from_firmware: i.soi_btdc.is_some(),
        pilots: i.pilots,
        cycle: cy,
        turbo,
        fmep_bar: fmep,
        pmep_bar: pmep,
        torque_nm: torque,
        power_kw: power,
        efficiency: if fuel_w > 0.0 {
            power * 1000.0 / fuel_w
        } else {
            f64::NAN
        },
        bsfc: if power > 0.1 {
            fuel_kg_s * 3.6e6 / power
        } else {
            f64::NAN
        },
        to_work,
        to_friction,
        to_pumping,
        to_walls,
        to_exhaust: 1.0 - to_work - to_friction - to_pumping - to_walls,
        // The walls' heat goes to the coolant but for what the piston gives the oil
        // (15 % [SUP]); the friction's, half to each [SUP].
        fuel_kg_s,
        walls_kw,
        coolant_kw: 0.85 * walls_kw + 0.5 * friction_kw,
        oil_kw: 0.15 * walls_kw + 0.5 * friction_kw,
    }
}

/// What changes slowly: temperatures with their thermal masses, and the oil pressure.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Thermal {
    /// Coolant and oil, °C.
    pub coolant_c: f64,
    /// Oil temperature, °C.
    pub oil_c: f64,
    /// Oil pressure in the main gallery, bar over the atmosphere.
    pub oil_bar: f64,
    /// Turbine housing, °C.
    pub turbine_c: f64,
    /// Piston crown, °C, a mean of the four.
    pub piston_c: f64,
    /// What the first exhaust temperature sensor reads, °C (after the turbine, before the
    /// catalyst: see [`sensed`]).
    pub egt1_c: f64,
    /// What the second exhaust temperature sensor reads, °C.
    pub egt2_c: f64,
    /// Thermostat opening, 0..1, and the fan, on or off.
    pub thermostat: f64,
    /// Whether the radiator fan runs.
    pub fan: bool,
}

impl Thermal {
    /// A warm engine at `coolant_c`.
    pub fn warm(coolant_c: f64) -> Self {
        Self {
            coolant_c,
            oil_c: coolant_c + 5.0,
            oil_bar: 0.0,
            turbine_c: 200.0,
            piston_c: coolant_c + 40.0,
            egt1_c: 200.0,
            egt2_c: 200.0,
            thermostat: 0.0,
            fan: false,
        }
    }

    /// Advances `dt` seconds with the engine at `s` (None: stopped), the car at `kmh` in
    /// air at `ambient_c`.
    ///
    /// The thermal masses, the radiator and the circuits are a small diesel's usual
    /// [SUP]: coolant and the block's share of metal 40 kJ/K, oil and sump 18 kJ/K; a
    /// thermostat opening from 88 to 103 °C; a radiator of 200 W/K standing plus 12 W/K per
    /// km/h when open, the fan adding 600 W/K from 102 °C until 97 °C; an oil–coolant
    /// exchanger of 150 W/K; the turbine housing following the gas with a 40 s lag and the
    /// sensors with 2 s. The piston takes half of its cylinder's wall heat and gives it to
    /// the rings and the oil jet through 0.1 K/W, with a 20 s lag.
    pub fn step(&mut self, s: Option<&Snapshot>, rpm: f64, kmh: f64, ambient_c: f64, dt: f64) {
        let (to_coolant, to_oil) =
            s.map_or((0.0, 0.0), |s| (s.coolant_kw * 1000.0, s.oil_kw * 1000.0));
        self.thermostat = ((self.coolant_c - 88.0) / 15.0).clamp(0.0, 1.0);
        if self.coolant_c > 102.0 {
            self.fan = true;
        } else if self.coolant_c < 97.0 {
            self.fan = false;
        }
        let radiator =
            self.thermostat * (200.0 + 12.0 * kmh.max(0.0)) + if self.fan { 600.0 } else { 0.0 };
        let block_loss = 30.0 + 0.5 * kmh.max(0.0);
        let exchanger = 150.0 * (self.oil_c - self.coolant_c);
        let coolant_out = (radiator + block_loss) * (self.coolant_c - ambient_c);
        self.coolant_c += (to_coolant + exchanger - coolant_out) / 40_000.0 * dt;
        let sump_loss = (15.0 + 1.0 * kmh.max(0.0)) * (self.oil_c - ambient_c);
        self.oil_c += (to_oil - exchanger - sump_loss) / 18_000.0 * dt;
        // The pump's flow grows with speed; the gallery's resistance with the viscosity;
        // the relief valve opens at 5 bar: 1.3 bar at a hot idle [SUP].
        self.oil_bar = if rpm > 0.0 {
            (1.576e-4 * rpm * oil_viscosity(self.oil_c)).min(5.0)
        } else {
            0.0
        };
        let (housing, egt1, egt2) = sensed(s, ambient_c);
        let piston = self.piston_at(s);
        self.piston_c += (piston - self.piston_c) * (dt / 20.0).min(1.0);
        self.turbine_c += (housing - self.turbine_c) * (dt / 40.0).min(1.0);
        self.egt1_c += (egt1 - self.egt1_c) * (dt / 2.0).min(1.0);
        self.egt2_c += (egt2 - self.egt2_c) * (dt / 2.0).min(1.0);
    }

    /// Puts the turbine housing and the exhaust sensors at once where `s` would take
    /// them, for a steady operating point held from its start.
    pub fn settle(&mut self, s: &Snapshot, ambient_c: f64) {
        (self.turbine_c, self.egt1_c, self.egt2_c) = sensed(Some(s), ambient_c);
        self.piston_c = self.piston_at(Some(s));
    }

    /// Where the piston crown goes at `s`, °C.
    fn piston_at(&self, s: Option<&Snapshot>) -> f64 {
        let heat = s.map_or(0.0, |s| 0.5 * s.walls_kw * 1000.0 / 4.0);
        0.5 * (self.coolant_c + self.oil_c) + 0.1 * heat
    }
}

/// Where the turbine housing and the two exhaust sensors go at `s`, °C.
///
/// Which sensor sits where is not known on the A17DTJ. The car's own readings point at
/// both after the turbine: the first before the oxidation catalyst, the second after it
/// [DER]. At a warm idle the second reads 23 K over the first, a catalyst's warmth from
/// the unburnt fuel; under load it reads 3 to 80 K under it, more the more gas, about a
/// tenth of the way down to the ambient, which is taken here; and the first reads 410 to
/// 540 °C at full load where a turbine's inlet runs 600 °C and more (scanmatik-bench routes
/// 67, 69, 72 and 109, 90th percentiles in bands of speed and fuel) [MED]. The catalyst's
/// own heat is not modelled.
fn sensed(s: Option<&Snapshot>, ambient_c: f64) -> (f64, f64, f64) {
    s.map_or((ambient_c, ambient_c, ambient_c), |s| {
        let after = s.turbo.after_c;
        (s.turbo.before_c, after, after - 0.1 * (after - ambient_c))
    })
}

/// The highest values since power-on, or since they were cleared.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Maxima {
    /// Cylinder pressure, bar.
    pub peak_bar: f64,
    /// Pressure rise, bar per degree.
    pub rise_bar_per_deg: f64,
    /// Exhaust before the turbine, °C.
    pub before_c: f64,
    /// What the first exhaust sensor reads, °C.
    pub egt1_c: f64,
    /// Turbine housing, °C.
    pub turbine_c: f64,
    /// Piston crown, °C.
    pub piston_c: f64,
    /// Turbocharger speed, rpm.
    pub turbo_rpm: f64,
    /// Oil, °C.
    pub oil_c: f64,
    /// Coolant, °C.
    pub coolant_c: f64,
}

impl Maxima {
    fn take(&mut self, s: Option<&Snapshot>, t: &Thermal) {
        if let Some(s) = s {
            self.peak_bar = self.peak_bar.max(s.cycle.peak_bar);
            self.rise_bar_per_deg = self.rise_bar_per_deg.max(s.cycle.rise_bar_per_deg);
            self.before_c = self.before_c.max(s.turbo.before_c);
            self.turbo_rpm = self.turbo_rpm.max(s.turbo.speed_rpm);
        }
        self.egt1_c = self.egt1_c.max(t.egt1_c);
        self.turbine_c = self.turbine_c.max(t.turbine_c);
        self.piston_c = self.piston_c.max(t.piston_c);
        self.oil_c = self.oil_c.max(t.oil_c);
        self.coolant_c = self.coolant_c.max(t.coolant_c);
    }
}

/// The physics running beside the plants: the latest snapshot and the slow state.
#[derive(Clone, Debug)]
pub struct Physics {
    /// The engine's dimensions.
    pub geometry: Geometry,
    /// The turbocharger.
    pub turbo: Turbo,
    /// The slow state: temperatures and the oil pressure.
    pub thermal: Thermal,
    /// Ambient air, °C.
    pub ambient_c: f64,
    /// Feed the firmware the coolant and exhaust temperatures computed here, instead of
    /// the fixed values of its sensors.
    pub feed: bool,
    /// The turbocharger's shaft, if its speed is to give the boost; None leaves the boost
    /// to the plant, which follows the car's.
    pub shaft: Option<Shaft>,
    /// The latest balance; None with the engine stopped or the fuel not known.
    pub latest: Option<Snapshot>,
    /// The highest values so far.
    pub maxima: Maxima,
    since: f64,
}

/// The names [`Physics::set`] takes, with what each is.
pub const CONSTANTS: &[(&str, &str)] = &[
    ("compression", "compression ratio"),
    ("conrod", "connecting rod, mm"),
    ("ivc", "inlet valve closing, ° after TDC (negative before)"),
    ("evo", "exhaust valve opening, ° after TDC"),
    ("compressor", "compressor efficiency, 0..1"),
    ("turbine", "turbine efficiency, 0..1"),
    ("mechanical", "turbocharger shaft efficiency, 0..1"),
    ("intercooler", "intercooler effectiveness, 0..1"),
    ("filter", "air filter drop, kPa at 0.1 kg/s"),
    (
        "exhaust",
        "back pressure after the turbine, kPa at 0.1 kg/s",
    ),
    ("port-loss", "heat the exhaust ports take, 0..1"),
    ("wheel", "compressor wheel, mm"),
    ("ambient", "air outside, °C"),
    ("coolant", "coolant now, °C"),
    ("oil", "oil now, °C"),
    (
        "shaft",
        "1: the boost comes from the turbocharger's shaft; 0: from the car's readings",
    ),
    (
        "feed",
        "1: feed the ECU the coolant and exhaust temperatures; 0: do not",
    ),
];

/// Seconds between two cycle computations.
pub const EVERY_S: f64 = 0.01;

impl Physics {
    /// The A17DTJ warm, at `coolant_c`, in air at `ambient_c`.
    pub fn a17dtj(coolant_c: f64, ambient_c: f64) -> Self {
        Self {
            geometry: Geometry::A17DTJ,
            turbo: Turbo::A17DTJ,
            thermal: Thermal::warm(coolant_c),
            ambient_c,
            feed: false,
            shaft: None,
            latest: None,
            maxima: Maxima::default(),
            since: EVERY_S,
        }
    }

    /// Sets one of [`CONSTANTS`]. Fails on an unknown name or a value that makes no engine.
    pub fn set(&mut self, name: &str, v: f64) -> Result<(), String> {
        let (g, tb) = (&mut self.geometry, &mut self.turbo);
        let (slot, value, lo, hi) = match name {
            "compression" => (&mut g.compression, v, 8.0, 30.0),
            "conrod" => (&mut g.conrod, v / 1000.0, 0.08, 0.3),
            "ivc" => (&mut g.ivc, v, -179.0, -90.0),
            "evo" => (&mut g.evo, v, 90.0, 179.0),
            "compressor" => (&mut tb.compressor, v, 0.2, 1.0),
            "turbine" => (&mut tb.turbine, v, 0.2, 1.0),
            "mechanical" => (&mut tb.mechanical, v, 0.2, 1.0),
            "intercooler" => (&mut tb.intercooler, v, 0.0, 1.0),
            "filter" => (&mut tb.filter_kpa, v, 0.0, 30.0),
            "exhaust" => (&mut tb.exhaust_kpa, v, 0.0, 200.0),
            "port-loss" => (&mut tb.port_loss, v, 0.0, 0.9),
            "wheel" => (&mut tb.wheel, v / 1000.0, 0.02, 0.1),
            "ambient" => (&mut self.ambient_c, v, -50.0, 60.0),
            "coolant" => (&mut self.thermal.coolant_c, v, -50.0, 150.0),
            "oil" => (&mut self.thermal.oil_c, v, -50.0, 200.0),
            "feed" => {
                self.feed = v != 0.0;
                return Ok(());
            }
            "shaft" => {
                self.shaft = (v != 0.0).then(|| self.shaft.unwrap_or_default());
                return Ok(());
            }
            _ => {
                let known: Vec<&str> = CONSTANTS.iter().map(|c| c.0).collect();
                return Err(format!(
                    "no constant '{name}' (there are {})",
                    known.join(", ")
                ));
            }
        };
        if !(lo..=hi).contains(&value) {
            return Err(format!("{name} = {v} is out of range"));
        }
        *slot = value;
        Ok(())
    }

    /// Sets several, `name=value,name=value...`.
    pub fn set_all(&mut self, list: &str) -> Result<(), String> {
        for kv in list.split(',').filter(|t| !t.trim().is_empty()) {
            let (k, v) = kv
                .split_once('=')
                .ok_or_else(|| format!("'{kv}' is not name=value"))?;
            let v = v
                .trim()
                .parse()
                .map_err(|_| format!("'{kv}': not a number"))?;
            self.set(k.trim(), v)?;
        }
        Ok(())
    }

    /// Advances `dt` seconds on `i` (None: the engine stopped, or its fuel not known), the
    /// car at `kmh`. The cycle is recomputed every [`EVERY_S`].
    pub fn step(&mut self, i: Option<&Inputs>, kmh: f64, dt: f64) {
        self.since += dt;
        if self.since >= EVERY_S {
            self.since = 0.0;
            self.latest = i
                .filter(|i| i.rpm > 0.0 && i.fuel_mm3.is_finite())
                .map(|i| {
                    // With the shaft turning, the turbine sees the back pressure of its vanes.
                    let back = self.shaft.map(|s| s.back_kpa).filter(|&b| b > 0.0);
                    let i = Inputs {
                        back_kpa: back,
                        ..*i
                    };
                    let mut s = snapshot(&self.geometry, &self.turbo, &i, self.thermal.oil_c);
                    if let Some(shaft) = &self.shaft {
                        s.turbo.speed_rpm = shaft.rpm();
                    }
                    s
                });
        }
        if let Some(shaft) = self.shaft.as_mut() {
            match (i, &self.latest) {
                (Some(i), Some(s)) => shaft.step(&self.turbo, i, s, dt),
                _ => *shaft = Shaft::default(),
            }
        }
        let rpm = i.map_or(0.0, |i| i.rpm);
        self.thermal
            .step(self.latest.as_ref(), rpm, kmh, self.ambient_c, dt);
        self.maxima.take(self.latest.as_ref(), &self.thermal);
    }
}

/// The balance `s` (if the engine runs) and the slow state `t` as lines of text, for the
/// command line and the agents; with the highest values so far, if given.
pub fn report(s: Option<&Snapshot>, t: &Thermal, max: Option<&Maxima>) -> Vec<String> {
    let mut out = vec!["Engine physics (a model; not measured on the car):".to_string()];
    if let Some(s) = s {
        let c = &s.cycle;
        let tb = &s.turbo;
        out.push(format!(
            "  injection {:.1}° BTDC ({}), {} a stroke; compression with no fuel {:.1} bar, {:.0} °C",
            s.soi_btdc,
            if s.soi_from_firmware {
                "the firmware's setpoint"
            } else {
                "assumed"
            },
            c.injections,
            c.compression_bar,
            c.compression_c
        ));
        out.push(format!(
            "  peak pressure {:.1} bar at {:.1}° ATDC, steepest rise {:.1} bar/°; delay {:.1}°, \
             CA10/50/90 {:.1}/{:.1}/{:.1}° ATDC, premixed {:.0} %, peak gas {:.0} °C",
            c.peak_bar,
            c.peak_deg,
            c.rise_bar_per_deg,
            c.delay_deg,
            c.ca10,
            c.ca50,
            c.ca90,
            c.premixed * 100.0,
            c.peak_c
        ));
        out.push(format!(
            "  lambda {:.2}; {:.1} N·m, {:.1} kW; IMEP {:.2}, FMEP {:.2}, PMEP {:.2} bar; \
             efficiency {:.1} %, {:.0} g/kWh",
            c.lambda,
            s.torque_nm,
            s.power_kw,
            c.imep_bar,
            s.fmep_bar,
            s.pmep_bar,
            s.efficiency * 100.0,
            s.bsfc
        ));
        out.push(format!(
            "  fuel energy: work {:.0} %, walls {:.0} %, exhaust {:.0} %, friction {:.0} %, \
             pumping {:.0} %",
            s.to_work * 100.0,
            s.to_walls * 100.0,
            s.to_exhaust * 100.0,
            s.to_friction * 100.0,
            s.to_pumping * 100.0
        ));
        out.push(format!(
            "  compressor ratio {:.2}, out {:.0} °C, {:.1} kW, corrected flow {:.3} kg/s, {:.0} \
             rpm; charge air {:.0} °C",
            tb.ratio,
            tb.compressor_out_c,
            tb.compressor_kw,
            tb.corrected_flow,
            tb.speed_rpm,
            tb.charge_c
        ));
        out.push(format!(
            "  turbine in {:.0} °C at {:.0} kPa, out {:.0} °C at {:.0} kPa{}",
            tb.before_c,
            tb.before_kpa,
            tb.after_c,
            tb.after_kpa,
            if tb.short {
                "; the exhaust has not got the energy for this boost"
            } else {
                ""
            }
        ));
    } else {
        out.push("  the engine is stopped, or the fuel it asks for is not known".into());
    }
    out.push(format!(
        "  coolant {:.1} °C, oil {:.1} °C at {:.2} bar (neither oil figure is measured by the \
         ECU); thermostat {:.0} %, fan {}",
        t.coolant_c,
        t.oil_c,
        t.oil_bar,
        t.thermostat * 100.0,
        if t.fan { "on" } else { "off" }
    ));
    out.push(format!(
        "  exhaust sensors would read EGT1 {:.0} °C, EGT2 {:.0} °C; turbine housing {:.0} °C, \
         piston crown {:.0} °C",
        t.egt1_c, t.egt2_c, t.turbine_c, t.piston_c
    ));
    if let Some(m) = max {
        out.push(format!(
            "  highest so far: cylinder {:.1} bar, rise {:.1} bar/°, before the turbine {:.0} °C, \
             EGT1 {:.0} °C, housing {:.0} °C, piston {:.0} °C, turbo {:.0} rpm, oil {:.1} °C, \
             coolant {:.1} °C",
            m.peak_bar,
            m.rise_bar_per_deg,
            m.before_c,
            m.egt1_c,
            m.turbine_c,
            m.piston_c,
            m.turbo_rpm,
            m.oil_c,
            m.coolant_c
        ));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn point(rpm: f64, q: f64, kpa: f64, soi: f64) -> Snapshot {
        let g = Geometry::A17DTJ;
        let air = crate::air::maf_g_per_s(rpm, kpa, 45.0);
        snapshot(
            &g,
            &Turbo::A17DTJ,
            &Inputs {
                rpm,
                fuel_mm3: q,
                soi_btdc: Some(soi),
                manifold_kpa: kpa,
                baro_kpa: 100.0,
                ambient_c: 20.0,
                air_g_s: air,
                egr_share: 0.0,
                rail_mpa: 120.0,
                coolant_c: 90.0,
                ..Inputs::default()
            },
            90.0,
        )
    }

    #[test]
    fn the_geometry_is_the_engines() {
        let g = Geometry::A17DTJ;
        assert!((g.displacement() * 1e6 - 1686.0).abs() < 1.0);
        let ratio = g.volume(-180.0) / g.volume(0.0);
        assert!((ratio - 18.0).abs() < 1e-9);
        // dV/dθ integrates to the swept volume.
        let mut v = 0.0;
        let mut d = -180.0;
        while d < 0.0 {
            v += g.dvolume(d + 0.005) * 0.01;
            d += 0.01;
        }
        assert!((v + g.swept()).abs() / g.swept() < 1e-3);
    }

    #[test]
    fn compression_alone_gives_the_textbook_pressure() {
        // At 1 bar and no fuel: the valve closes 30° after BDC (an effective ratio of
        // about 16.7) on 85 % of a manifold's charge, so 0.85 × 16.7^1.35 ≈ 38 bar less
        // what the walls take.
        let s = point(2000.0, 0.0, 100.0, 4.0);
        assert!(
            (28.0..45.0).contains(&s.cycle.compression_bar),
            "{}",
            s.cycle.compression_bar
        );
        assert!(
            (450.0..700.0).contains(&s.cycle.compression_c),
            "{}",
            s.cycle.compression_c
        );
        assert!(s.cycle.ca50.is_nan());
    }

    #[test]
    fn a_full_load_point_is_a_diesels() {
        // 2500 rpm, 60 mm³, 240 kPa: what the car does at full load [MED: route 72].
        let s = point(2500.0, 60.0, 240.0, 6.0);
        assert!(
            (120.0..180.0).contains(&s.cycle.peak_bar),
            "peak {}",
            s.cycle.peak_bar
        );
        assert!((5.0..20.0).contains(&s.cycle.ca50), "ca50 {}", s.cycle.ca50);
        assert!(
            (1.1..1.6).contains(&s.cycle.lambda),
            "lambda {}",
            s.cycle.lambda
        );
        assert!(
            (220.0..320.0).contains(&s.torque_nm),
            "torque {}",
            s.torque_nm
        );
        assert!(
            (0.33..0.44).contains(&s.efficiency),
            "efficiency {}",
            s.efficiency
        );
        assert!(
            (500.0..850.0).contains(&s.turbo.before_c),
            "T3 {}",
            s.turbo.before_c
        );
        assert!(s.turbo.after_c < s.turbo.before_c);
        assert!(!s.turbo.short);
        let sum = s.to_work + s.to_friction + s.to_pumping + s.to_walls + s.to_exhaust;
        assert!((sum - 1.0).abs() < 1e-9);
    }

    #[test]
    fn advancing_the_injection_raises_the_peak_pressure() {
        let late = point(2500.0, 50.0, 200.0, 2.0);
        let early = point(2500.0, 50.0, 200.0, 10.0);
        assert!(early.cycle.peak_bar > late.cycle.peak_bar + 10.0);
        assert!(early.cycle.ca50 < late.cycle.ca50);
        assert!(early.turbo.before_c < late.turbo.before_c);
    }

    #[test]
    fn more_fuel_on_the_same_air_runs_hotter() {
        let a = point(2500.0, 45.0, 200.0, 6.0);
        let b = point(2500.0, 65.0, 200.0, 6.0);
        assert!(b.turbo.before_c > a.turbo.before_c + 80.0);
        assert!(b.cycle.lambda < a.cycle.lambda);
    }

    #[test]
    fn a_pilot_softens_the_main_burn() {
        let g = Geometry::A17DTJ;
        let one = Charge {
            rpm: 1500.0,
            fuel_mm3: 15.0,
            soi_btdc: 2.0,
            pilots: [Pilot::default(); PILOTS],
            manifold_kpa: 110.0,
            manifold_c: 45.0,
            air_mg: 420.0,
            egr_mg: 0.0,
            rail_mpa: 50.0,
            wall_c: 200.0,
        };
        let mut two = one;
        two.pilots[0] = Pilot {
            ahead_deg: 20.0,
            fuel_mm3: 2.0,
        };
        let (a, b) = (cycle(&g, &one), cycle(&g, &two));
        assert_eq!((a.injections, b.injections), (1, 2));
        // The pilot's heat shortens the main delay; the fuel is the same.
        assert!(b.delay_deg < a.delay_deg, "{} {}", b.delay_deg, a.delay_deg);
        assert!(b.premixed < a.premixed);
        assert_eq!(a.fuel_j, b.fuel_j);
        // The curve holds the peak, to its spacing.
        let top = b.trace.points().map(|p| p.1).fold(0.0, f64::max);
        assert!((b.peak_bar - top).abs() < 1.0 && top <= b.peak_bar + 1e-3);
        assert_eq!(b.trace.len, 190);
    }

    #[test]
    fn the_constants_are_set_by_name() {
        let mut p = Physics::a17dtj(85.0, 20.0);
        p.set_all("compression=16.5, wheel=46,shaft=1").unwrap();
        assert_eq!((p.geometry.compression, p.turbo.wheel), (16.5, 0.046));
        assert!(p.shaft.is_some());
        assert!(p.set("compression", 2.0).is_err());
        assert!(p.set("nothing", 1.0).unwrap_err().contains("port-loss"));
        assert!(p.set_all("turbine").is_err());
        for (name, _) in CONSTANTS {
            // Every name listed is taken, or refused for its value only.
            if let Err(e) = p.set(name, 1.0) {
                assert!(e.contains("out of range"), "{e}");
            }
        }
    }

    #[test]
    fn a_hot_idle_has_its_oil_pressure_and_warms_up_slowly() {
        let mut t = Thermal::warm(20.0);
        let idle = point(750.0, 6.0, 98.0, 2.0);
        for _ in 0..600 {
            t.step(Some(&idle), 750.0, 0.0, 20.0, 1.0);
        }
        // Ten minutes of idling from cold warm it, but not to the thermostat.
        assert!(t.coolant_c > 30.0 && t.coolant_c < 88.0, "{}", t.coolant_c);
        let mut hot = Thermal::warm(90.0);
        hot.oil_c = 95.0;
        hot.step(Some(&idle), 750.0, 0.0, 20.0, 0.01);
        assert!((0.8..2.0).contains(&hot.oil_bar), "{}", hot.oil_bar);
    }
}

#[cfg(test)]
mod against_the_car {
    use super::*;

    /// rpm, mm³, boost kPa, MAF g/s, EGR %, EGT1 °C, EGT2 °C, injection ° BTDC.
    type Band = (f64, f64, f64, f64, f64, f64, f64, f64);

    /// The car's own operating points, warm, from scanmatik-bench routes 67, 69, 72 and 109
    /// (bands of 500 rpm and 10 mm³): rpm, mm³, boost kPa, MAF g/s, EGR %, and the 90th
    /// percentile of its EGT1 and EGT2, °C (the upper part, nearer the steady value than
    /// the median, which the sensors' lag pulls down in transients) [MED].
    const CAR: [Band; 9] = [
        (750.0, 8.0, 97.6, 5.3, 34.1, 202.0, 225.1, 2.0),
        (1500.0, 40.0, 144.3, 33.9, 0.0, 423.6, 410.0, 6.7),
        (1500.0, 60.0, 220.6, 58.4, 0.0, 409.8, 378.7, 6.7),
        (2000.0, 40.0, 178.8, 45.8, 0.0, 427.0, 399.8, 6.8),
        (2000.0, 60.0, 230.5, 66.1, 0.0, 430.5, 427.1, 6.8),
        (2500.0, 60.0, 240.8, 77.9, 0.0, 442.0, 406.6, 5.8),
        (3500.0, 50.0, 234.4, 109.3, 0.0, 469.7, 398.6, 5.4),
        (4000.0, 50.0, 222.1, 109.7, 0.0, 517.2, 438.8, 9.0),
        (4500.0, 40.0, 203.0, 105.1, 0.0, 535.6, 454.4, 13.5),
    ];

    fn at(tb: &Turbo, p: Band) -> Snapshot {
        let (rpm, q, kpa, maf, egr, _, _, soi) = p;
        snapshot(
            &Geometry::A17DTJ,
            tb,
            &Inputs {
                rpm,
                fuel_mm3: q,
                soi_btdc: Some(soi),
                manifold_kpa: kpa,
                baro_kpa: 100.0,
                ambient_c: 20.0,
                air_g_s: maf,
                egr_share: crate::air::egr_fraction(egr),
                rail_mpa: 100.0,
                coolant_c: 90.0,
                ..Inputs::default()
            },
            95.0,
        )
    }

    /// Prints, at the car's own fuel, boost and usual vane command, the turbine area the
    /// balance needs, to fit [`vane_area`]; `--ignored --nocapture`.
    #[test]
    #[ignore]
    fn the_vanes_area() {
        for rpm in [1500.0, 2000.0, 2500.0, 3000.0, 3500.0, 4000.0] {
            for q in [20.0, 30.0, 40.0, 50.0, 60.0] {
                let (s, i) = car_point(rpm, q);
                let gas = i.air_g_s / 1000.0 + s.fuel_kg_s;
                let area = gas
                    / nozzle(
                        s.turbo.before_kpa,
                        s.turbo.before_c + 273.15,
                        s.turbo.after_kpa,
                    );
                println!(
                    "{rpm:5.0} {q:3.0} vgt {:4.1} p3 {:5.1} area {:.2} cm2, fit {:.2}, {:.0} rpm",
                    i.vgt_pct,
                    s.turbo.before_kpa,
                    area * 1e4,
                    vane_area(i.vgt_pct) * 1e4,
                    s.turbo.speed_rpm
                );
            }
        }
    }

    /// The shaft, held at the car's fuel and usual vanes until it settles, against the
    /// car's boost.
    #[test]
    fn the_shaft_settles_near_the_cars_boost() {
        for (rpm, q) in [
            (1500.0, 40.0),
            (2000.0, 40.0),
            (2500.0, 50.0),
            (3000.0, 40.0),
            (3500.0, 50.0),
            (4000.0, 40.0),
        ] {
            let mut p = Physics::a17dtj(90.0, 20.0);
            p.set("shaft", 1.0).unwrap();
            let (_, mut i) = car_point(rpm, q);
            let (mut at_half, mut boost) = (0.0, 0.0);
            for k in 0..20_000 {
                i.manifold_kpa = 100.0 + boost;
                i.air_g_s = crate::air::maf_g_per_s(rpm, i.manifold_kpa, 45.0);
                p.step(Some(&i), 0.0, 0.001);
                boost = p.shaft.unwrap().boost_kpa;
                if k == 500 {
                    at_half = boost;
                }
            }
            let car = crate::turbo::car_boost(rpm, q);
            println!(
                "{rpm} {q}: shaft {boost:.1} kPa ({at_half:.1} at 0.5 s), car {car:.1}, {:.0} rpm",
                p.shaft.unwrap().rpm()
            );
            assert!(
                (boost - car).abs() < 0.3 * car,
                "{rpm} {q}: {boost} against {car}"
            );
            assert!(at_half < boost);
        }
    }

    /// The balance and its inputs with the car's boost and usual vanes.
    fn car_point(rpm: f64, q: f64) -> (Snapshot, Inputs) {
        let kpa = 100.0 + crate::turbo::car_boost(rpm, q);
        let i = Inputs {
            rpm,
            fuel_mm3: q,
            soi_btdc: Some(6.0),
            manifold_kpa: kpa,
            baro_kpa: 100.0,
            ambient_c: 20.0,
            air_g_s: crate::air::maf_g_per_s(rpm, kpa, 45.0),
            egr_share: 0.0,
            rail_mpa: 100.0,
            coolant_c: 90.0,
            vgt_pct: crate::turbo::typical_vgt(rpm),
            ..Inputs::default()
        };
        (snapshot(&Geometry::A17DTJ, &Turbo::A17DTJ, &i, 95.0), i)
    }

    /// Prints the model beside the car, and the mean error of the temperatures after the
    /// turbine against its EGT1 for each port loss; `--ignored --nocapture`.
    #[test]
    #[ignore]
    fn print() {
        for loss in [0.15, 0.2, 0.25, 0.3, 0.35] {
            let tb = Turbo {
                port_loss: loss,
                ..Turbo::A17DTJ
            };
            let (mut e3, mut e4) = (0.0, 0.0);
            for p in &CAR[1..] {
                let s = at(&tb, *p);
                e3 += s.turbo.before_c - p.5;
                e4 += s.turbo.after_c - p.5;
            }
            let n = (CAR.len() - 1) as f64;
            println!(
                "port loss {loss:.2}: T3 − EGT1 {:+6.1} K, T4 − EGT1 {:+6.1} K",
                e3 / n,
                e4 / n
            );
        }
        for p in CAR {
            let s = at(&Turbo::A17DTJ, p);
            println!(
                "{:5.0} {:4.0} {:5.1} | car egt1 {:5.1} egt2 {:5.1} | T3 {:5.1} T4 {:5.1} p3 {:5.1} | pmax {:5.1} ca50 {:5.1} lam {:4.2} | {:5.1} N·m {:4.1} % {:4.0} g/kWh",
                p.0,
                p.1,
                p.2,
                p.5,
                p.6,
                s.turbo.before_c,
                s.turbo.after_c,
                s.turbo.before_kpa,
                s.cycle.peak_bar,
                s.cycle.ca50,
                s.cycle.lambda,
                s.torque_nm,
                s.efficiency * 100.0,
                s.bsfc
            );
        }
    }
}
