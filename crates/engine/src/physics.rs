//! Engine physics: what the cylinders, the turbocharger and the cooling and oil circuits do
//! with the fuel, the injection timing and the boost the firmware asks for.
//!
//! None of this is measured on the car; it is a model, written from textbook correlations,
//! with the A17DTJ's published geometry and the rest assumed (each constant says which).
//! It answers "does this calibration make the engine run hotter or harder", not "this is
//! the pressure in cylinder 3". Its parts:
//!
//! - [`cycle`]: one cylinder's closed cycle, degree by degree from the inlet valve closing
//!   to the exhaust valve opening: the ignition delay (Hardenberg and Hase), the heat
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

/// What one cylinder gets for a cycle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Charge {
    /// Engine speed, rpm.
    pub rpm: f64,
    /// Fuel per stroke, mm³.
    pub fuel_mm3: f64,
    /// Start of the main injection, degrees before top dead centre.
    pub soi_btdc: f64,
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

    // Without combustion first: the end of compression and the gas when the fuel comes.
    let soi = -c.soi_btdc;
    let motored = |until: f64| -> (f64, f64) {
        let (mut p, mut deg) = (p_ivc, g.ivc);
        while deg < until {
            let v = g.volume(deg);
            let t = p * v / (trapped * R_GAS);
            let h = woschni(g, p, t, 2.28 * sp, 0.0);
            let dq_wall = h * g.wall_area(deg) * (t - wall_k) * s_per_deg;
            let gm = gamma(t);
            let dp = (gm - 1.0) / v * (-dq_wall) - gm * p / v * g.dvolume(deg);
            p += dp * STEP;
            deg += STEP;
        }
        (p, p * g.volume(until) / (trapped * R_GAS))
    };
    let (p_tdc, t_tdc) = motored(0.0);
    let (p_soi, t_soi) = motored(soi.max(g.ivc));
    let delay = ignition_delay(g, rpm, p_soi / 1e5, t_soi);
    let start = soi + delay;
    let delay_ms = delay * s_per_deg * 1000.0;
    let phi = if lambda.is_finite() {
        1.0 / lambda
    } else {
        0.0
    };
    // Watson's premixed share, a = 0.926, b = 0.37, c = 0.26 [CIT].
    let premixed =
        (1.0 - 0.926 * phi.max(1e-3).powf(0.37) / delay_ms.max(0.05).powf(0.26)).clamp(0.02, 0.7);
    // Durations: premixed 10°; the diffusion burn longer with more fuel and speed, shorter
    // with more rail pressure: 45° at 2000 rpm, 40 mm³, 100 MPa [SUP].
    let premixed_len = 10.0;
    let diffusion_len = (45.0
        * (rpm / 2000.0).powf(0.35)
        * (c.fuel_mm3.max(1.0) / 40.0).powf(0.4)
        * (100.0 / c.rail_mpa.max(20.0)).powf(0.25))
    .clamp(20.0, 90.0);
    let released = |deg: f64| -> f64 {
        premixed * wiebe(deg, start, premixed_len, 2.0)
            + (1.0 - premixed) * wiebe(deg, start, diffusion_len, 0.8)
    };

    // Woschni's reference state for the combustion term: the valve closing.
    let (p_r, t_r, v_r) = (p_ivc, t_ivc, v_ivc);
    let (mut p, mut deg) = (p_ivc, g.ivc);
    let mut pm = p_ivc; // motored pressure alongside
    let mut out = Cycle {
        compression_bar: p_tdc / 1e5,
        compression_c: t_tdc - 273.15,
        delay_deg: delay,
        start_deg: start,
        premixed,
        fuel_j,
        burnt,
        trapped_mg: trapped * 1e6,
        lambda,
        ca10: f64::NAN,
        ca50: f64::NAN,
        ca90: f64::NAN,
        ..Cycle::default()
    };
    let mut peak_t = 0.0f64;
    let mut x_before = released(deg);
    while deg < g.evo {
        let v = g.volume(deg);
        let dv = g.dvolume(deg);
        let t = p * v / (trapped * R_GAS);
        let x = released(deg + STEP);
        let dq_fuel = heat * (x - x_before) / STEP;
        let w2 = if deg >= start {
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
    };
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
    // intercooler's drop (3 kPa at 0.1 kg/s [SUP]).
    let flow2 = (air_kg_s / 0.1).powi(2);
    let inlet = i.baro_kpa - tb.filter_kpa * flow2;
    let outlet = i.manifold_kpa + 3.0 * flow2;
    let ratio = (outlet / inlet).max(1.0);
    let t1 = i.ambient_c + 273.15;
    let k_air = (1.4 - 1.0) / 1.4;
    let t2 = t1 * (1.0 + (ratio.powf(k_air) - 1.0) / tb.compressor);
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
    let after = i.baro_kpa + tb.exhaust_kpa * (exhaust_kg_s / 0.1).powi(2);
    let need_w = compressor_w / tb.mechanical;
    let k_ex = (GAMMA_EXHAUST - 1.0) / GAMMA_EXHAUST;
    let gm = gamma(cy.evo_k);
    let t3_at = |p3: f64| -> f64 {
        // Blowdown to p3, then part of the way to the coolant through the port.
        let t = cy.evo_k * (p3 / cy.evo_kpa.max(p3)).powf((gm - 1.0) / gm);
        t - tb.port_loss * (t - (i.coolant_c + 273.15))
    };
    let mut p3 = (i.manifold_kpa * 1.1).max(after + 1.0);
    let mut short = false;
    for _ in 0..30 {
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
        short,
    };

    // The balance.
    let pmep = (p3 - i.manifold_kpa) / 100.0;
    let fmep = fmep(g, rpm, cy.peak_bar, oil_c);
    let bmep = cy.imep_bar - pmep - fmep;
    let torque = bmep * 1e5 * g.displacement() / (4.0 * PI);
    let power = torque * rpm * PI / 30.0 / 1000.0;
    let fuel_w = fuel_kg_s * FUEL_LHV_J_PER_KG;
    let per_cycle = |mep: f64| mep * 1e5 * g.swept() / cy.fuel_j.max(1e-9);
    let to_work = per_cycle(bmep);
    let to_friction = per_cycle(fmep);
    let to_pumping = per_cycle(pmep);
    let to_walls = cy.wall_j / cy.fuel_j.max(1e-9);
    let friction_kw = fmep * 1e5 * g.displacement() * rpm / 120.0 / 1000.0;
    let walls_kw = cy.wall_j * cycles_per_s / 1000.0;
    Snapshot {
        rpm,
        fuel_mm3: i.fuel_mm3,
        soi_btdc: soi,
        soi_from_firmware: i.soi_btdc.is_some(),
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
    /// sensors with 2 s.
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
        self.turbine_c += (housing - self.turbine_c) * (dt / 40.0).min(1.0);
        self.egt1_c += (egt1 - self.egt1_c) * (dt / 2.0).min(1.0);
        self.egt2_c += (egt2 - self.egt2_c) * (dt / 2.0).min(1.0);
    }

    /// Puts the turbine housing and the exhaust sensors at once where `s` would take
    /// them, for a steady operating point held from its start.
    pub fn settle(&mut self, s: &Snapshot, ambient_c: f64) {
        (self.turbine_c, self.egt1_c, self.egt2_c) = sensed(Some(s), ambient_c);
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
    /// The latest balance; None with the engine stopped or the fuel not known.
    pub latest: Option<Snapshot>,
    since: f64,
}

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
            latest: None,
            since: EVERY_S,
        }
    }

    /// Advances `dt` seconds on `i` (None: the engine stopped, or its fuel not known), the
    /// car at `kmh`. The cycle is recomputed every [`EVERY_S`].
    pub fn step(&mut self, i: Option<&Inputs>, kmh: f64, dt: f64) {
        self.since += dt;
        if self.since >= EVERY_S {
            self.since = 0.0;
            self.latest = i
                .filter(|i| i.rpm > 0.0 && i.fuel_mm3.is_finite())
                .map(|i| snapshot(&self.geometry, &self.turbo, i, self.thermal.oil_c));
        }
        let rpm = i.map_or(0.0, |i| i.rpm);
        self.thermal
            .step(self.latest.as_ref(), rpm, kmh, self.ambient_c, dt);
    }
}

/// The balance `s` (if the engine runs) and the slow state `t` as lines of text, for the
/// command line and the agents.
pub fn report(s: Option<&Snapshot>, t: &Thermal) -> Vec<String> {
    let mut out = vec!["Engine physics (a model; not measured on the car):".to_string()];
    if let Some(s) = s {
        let c = &s.cycle;
        let tb = &s.turbo;
        out.push(format!(
            "  injection {:.1}° BTDC ({}); compression with no fuel {:.1} bar, {:.0} °C",
            s.soi_btdc,
            if s.soi_from_firmware {
                "the firmware's setpoint"
            } else {
                "assumed"
            },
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
            "  compressor ratio {:.2}, out {:.0} °C, {:.1} kW, corrected flow {:.3} kg/s; \
             charge air {:.0} °C",
            tb.ratio, tb.compressor_out_c, tb.compressor_kw, tb.corrected_flow, tb.charge_c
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
        "  exhaust sensors would read EGT1 {:.0} °C, EGT2 {:.0} °C; turbine housing {:.0} °C",
        t.egt1_c, t.egt2_c, t.turbine_c
    ));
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
            },
            95.0,
        )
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
