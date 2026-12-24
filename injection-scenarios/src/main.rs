//! Command-line tool for off-idle injection and calibration scenarios.
//!
//! Boots a flash image in the emulator, holds it at a running operating point, and reads
//! back what the firmware asks for: torque, fuel, boost and rail pressure. Point `--flash`
//! at an image you own. Not built into the released binaries; build it yourself (see
//! README.md).

mod accel;
mod dyno;
mod grid;
mod runner;

use accel::{read_follow, read_pedal, run_accel, AccelOptions, Watch};
use dyno::{run_dyno, DynoOptions};
use grid::{run_grid, GridOptions};
use runner::{run_scenario, CarInputs, ScenarioOptions};

const DEFAULT_FLASH: &str = "flash.bin";

fn print_usage() {
    println!(
        "\
Off-idle fuel injection & calibration scenario tool
Usage:
  injection-scenarios scenario [--flash <path>] [--rpm <rpm>] [--pedal <%>] [--gear <1-6>] [--millis <ms>]
  injection-scenarios grid     [--flash <path>] [--compare <path>] [--gear <1-6>]
  injection-scenarios dyno     [--flash <path>] [--compare <path>] [--gear <1-6>] [--start <rpm>] [--end <rpm>]
  injection-scenarios accel    [--flash <path>] --gear <1-6> --rpm <start rpm> --pedal-csv <t,pedal.csv> [--warm <s>]
                               [--mass <kg>] [--crr <c>] [--cda <m2>] [--intake <degC, 30>]
                               [--sensor <key=value>]... [--watch <hex RAM address>[:u8]]...
                               [--follow <t,rpm,kmh.csv>] [--every <ms, 100>]
                               [--at <s:key=value>]...
  All four also take [--eeprom <8 KB dump>] [--can <ID:DATA@MS>]... [--aot <library>]
                    [--sensor <key=value>]... (e.g. --sensor baro=80 for altitude)
                    [--physics] [--feed-sensors] [--ambient <degC, 20>]
                    [--engine-physics <name=value,...>]

--physics runs a model of the engine beside the plants (engine::physics: the cylinder
degree by degree, the turbocharger's power balance, friction, coolant and oil) on the fuel,
injection timing and boost the firmware asks for, and prints what it gives: peak cylinder
pressure, combustion phasing, exhaust temperatures and back pressure, lambda, efficiency
and g/kWh, coolant, oil temperature and pressure. None of it is measured on the car.
--feed-sensors also feeds the firmware the coolant and the two exhaust temperatures it
computes, so its protections (the fuel cut by exhaust temperature) act on them.
--engine-physics changes the model's constants by name (a wrong name lists them all), e.g.
compression=16.5; shaft=1 takes the boost from the turbocharger's own shaft, with its
inertia, instead of the car's readings.
accel --at changes an input at a time: a sensor (2.5:baro=80) or one of the model's
constants (10:physics:ambient=40).

accel plays a pedal against time (CSV with a header, t in s and pedal travel in %) with
the engine free in gear: its speed comes from the firmware's net torque and the car's load,
and it prints t,pedal,rpm,kmh,torque,fuel,pedal_ram every 100 ms after --warm (4 s held at the start).
Each --watch adds a column with the f32 (or byte, :u8) at that RAM address. Without --eeprom the
serial EEPROM reads erased, and the firmware treats what it keeps there as missing; each --can
adds a frame another node sends every MS ms (hex ID and data), for frames of your own car that
the firmware checks against its EEPROM; the wheels' frames are always there. --aot runs the
firmware natively with a library from `sh705x aot-compile` built for the same flash: the same
results, faster.

--flash defaults to ./flash.bin; supply a flash image of a chip you own.

Examples:
  injection-scenarios scenario --flash flash.bin --rpm 2500 --pedal 60 --gear 4
  injection-scenarios grid --flash flash.bin --gear 4
  injection-scenarios dyno --flash flash.bin --start 1400 --end 4200 --gear 4
"
    );
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args: Vec<String> = std::env::args().collect();
    let phys = PhysicsFlags::take(&mut args)?;

    if args.len() < 2 {
        print_usage();
        return Ok(());
    }

    match args[1].as_str() {
        "scenario" => {
            let mut opts = ScenarioOptions::default();
            let mut i = 2;
            while i < args.len() {
                match args[i].as_str() {
                    "--flash" => {
                        opts.flash_path = args.get(i + 1).cloned().unwrap_or(DEFAULT_FLASH.into());
                        i += 2;
                    }
                    "--rpm" => {
                        opts.rpm = args
                            .get(i + 1)
                            .and_then(|s| s.parse().ok())
                            .unwrap_or(2000.0);
                        i += 2;
                    }
                    "--pedal" => {
                        opts.pedal_pct =
                            args.get(i + 1).and_then(|s| s.parse().ok()).unwrap_or(50.0);
                        i += 2;
                    }
                    "--gear" => {
                        opts.gear = args.get(i + 1).and_then(|s| s.parse().ok()).unwrap_or(4);
                        i += 2;
                    }
                    "--millis" => {
                        opts.millis = args.get(i + 1).and_then(|s| s.parse().ok()).unwrap_or(450);
                        i += 2;
                    }
                    name @ ("--eeprom" | "--can" | "--aot" | "--sensor") => {
                        opts.car
                            .option(name, args.get(i + 1).map_or("", |s| s.as_str()))?;
                        i += 2;
                    }
                    _ => {
                        eprintln!("Unknown scenario option: {}", args[i]);
                        i += 1;
                    }
                }
            }
            phys.apply(&mut opts.car);
            let res = run_scenario(&opts)?;
            print_scenario_result(&res);
        }
        "grid" => {
            let mut flash_a = DEFAULT_FLASH.to_string();
            let mut flash_b = None;
            let mut gear = 4;
            let mut car = CarInputs::default();
            let mut i = 2;
            while i < args.len() {
                match args[i].as_str() {
                    "--flash" => {
                        if let Some(f) = args.get(i + 1) {
                            flash_a = f.clone();
                        }
                        i += 2;
                    }
                    name @ ("--eeprom" | "--can" | "--aot" | "--sensor") => {
                        car.option(name, args.get(i + 1).map_or("", |s| s.as_str()))?;
                        i += 2;
                    }
                    "--compare" => {
                        flash_b = args.get(i + 1).cloned();
                        i += 2;
                    }
                    "--gear" => {
                        gear = args.get(i + 1).and_then(|s| s.parse().ok()).unwrap_or(4);
                        i += 2;
                    }
                    _ => i += 1,
                }
            }
            let opts = GridOptions {
                flash_a,
                flash_b,
                rpm_list: vec![750.0, 1500.0, 2000.0, 2500.0, 3000.0, 3800.0],
                pedal_list: vec![0.0, 20.0, 40.0, 60.0, 80.0, 100.0],
                gear,
                millis: 450,
                car,
            };
            let mut opts = opts;
            phys.apply(&mut opts.car);
            let table = run_grid(&opts)?;
            println!("{table}");
        }
        "dyno" => {
            let mut opts = DynoOptions::default();
            let mut i = 2;
            while i < args.len() {
                match args[i].as_str() {
                    "--flash" => {
                        if let Some(f) = args.get(i + 1) {
                            opts.flash_a = f.clone();
                        }
                        i += 2;
                    }
                    "--compare" => {
                        opts.flash_b = args.get(i + 1).cloned();
                        i += 2;
                    }
                    "--gear" => {
                        opts.gear = args.get(i + 1).and_then(|s| s.parse().ok()).unwrap_or(4);
                        i += 2;
                    }
                    "--start" => {
                        opts.start_rpm = args
                            .get(i + 1)
                            .and_then(|s| s.parse().ok())
                            .unwrap_or(1200.0);
                        i += 2;
                    }
                    "--end" => {
                        opts.end_rpm = args
                            .get(i + 1)
                            .and_then(|s| s.parse().ok())
                            .unwrap_or(4200.0);
                        i += 2;
                    }
                    name @ ("--eeprom" | "--can" | "--aot" | "--sensor") => {
                        opts.car
                            .option(name, args.get(i + 1).map_or("", |s| s.as_str()))?;
                        i += 2;
                    }
                    _ => i += 1,
                }
            }
            phys.apply(&mut opts.car);
            let table = run_dyno(&opts)?;
            println!("{table}");
        }
        "accel" => {
            let mut o = AccelOptions {
                flash: "flash.bin".into(),
                gear: 4,
                rpm: 1500.0,
                pedal: Vec::new(),
                warm_s: 4.0,
                mass_kg: None,
                c_rr: None,
                cd_a: None,
                intake_c: 30.0,
                sensors: Vec::new(),
                watch: Vec::new(),
                at: Vec::new(),
                car: CarInputs::default(),
                follow: None,
                every_ms: 100,
            };
            let mut i = 2;
            while i < args.len() {
                let v = args.get(i + 1).cloned().unwrap_or_default();
                match args[i].as_str() {
                    "--flash" => o.flash = v,
                    "--gear" => o.gear = v.parse().map_err(|_| format!("bad --gear '{v}'"))?,
                    "--rpm" => o.rpm = v.parse().map_err(|_| format!("bad --rpm '{v}'"))?,
                    "--warm" => o.warm_s = v.parse().map_err(|_| format!("bad --warm '{v}'"))?,
                    "--mass" => {
                        o.mass_kg = Some(v.parse().map_err(|_| format!("bad --mass '{v}'"))?)
                    }
                    "--crr" => o.c_rr = Some(v.parse().map_err(|_| format!("bad --crr '{v}'"))?),
                    "--sensor" => o.sensors.push(v),
                    "--watch" => o.watch.push(Watch::parse(&v)?),
                    "--at" => o.at.push(accel::Change::parse(&v)?),
                    name @ ("--eeprom" | "--can" | "--aot") => {
                        o.car.option(name, &v)?;
                    }
                    "--intake" => {
                        o.intake_c = v.parse().map_err(|_| format!("bad --intake '{v}'"))?
                    }
                    "--cda" => o.cd_a = Some(v.parse().map_err(|_| format!("bad --cda '{v}'"))?),
                    "--follow" => {
                        o.follow = Some(read_follow(
                            &std::fs::read_to_string(&v).map_err(|e| format!("{v}: {e}"))?,
                        )?)
                    }
                    "--every" => {
                        o.every_ms = v.parse().map_err(|_| format!("bad --every '{v}'"))?
                    }
                    "--pedal-csv" => {
                        o.pedal = read_pedal(
                            &std::fs::read_to_string(&v).map_err(|e| format!("{v}: {e}"))?,
                        )?
                    }
                    other => return Err(format!("unknown accel option {other}").into()),
                }
                i += 2;
            }
            if o.pedal.is_empty() {
                return Err("accel needs --pedal-csv".into());
            }
            phys.apply(&mut o.car);
            print!("{}", run_accel(&o)?);
        }
        _ => {
            print_usage();
        }
    }

    Ok(())
}

/// The physics options, taken out of the arguments before any command reads them.
#[derive(Clone, Debug, Default)]
struct PhysicsFlags {
    physics: bool,
    feed: bool,
    ambient_c: Option<f64>,
    constants: String,
}

impl PhysicsFlags {
    fn take(args: &mut Vec<String>) -> Result<Self, String> {
        let mut f = Self::default();
        let mut i = 0;
        while i < args.len() {
            match args[i].as_str() {
                "--physics" => {
                    f.physics = true;
                    args.remove(i);
                }
                "--feed-sensors" => {
                    f.feed = true;
                    args.remove(i);
                }
                "--engine-physics" => {
                    let v = args
                        .get(i + 1)
                        .ok_or("--engine-physics needs name=value,...")?;
                    engine::physics::Physics::a17dtj(85.0, 20.0).set_all(v)?;
                    f.constants = v.clone();
                    args.drain(i..i + 2);
                }
                "--ambient" => {
                    let v = args.get(i + 1).ok_or("--ambient needs degC")?;
                    f.ambient_c = Some(v.parse().map_err(|_| format!("bad --ambient '{v}'"))?);
                    args.drain(i..i + 2);
                }
                _ => i += 1,
            }
        }
        Ok(f)
    }

    fn apply(&self, car: &mut CarInputs) {
        car.physics |= self.physics;
        car.constants.clone_from(&self.constants);
        car.feed |= self.feed;
        car.ambient_c = self.ambient_c.or(car.ambient_c);
    }
}

fn print_physics(s: &engine::physics::Snapshot, t: Option<&engine::physics::Thermal>) {
    let c = &s.cycle;
    let tb = &s.turbo;
    println!("--- Engine physics (a model; not measured on the car) ---");
    println!(
        "Injection timing:       {:.1}° BTDC ({})",
        s.soi_btdc,
        if s.soi_from_firmware {
            "the firmware's setpoint"
        } else {
            "assumed"
        }
    );
    println!(
        "Compression (no fuel):  {:.1} bar, {:.0} °C at TDC",
        c.compression_bar, c.compression_c
    );
    println!(
        "Peak cylinder pressure: {:.1} bar at {:.1}° ATDC, steepest rise {:.1} bar/°",
        c.peak_bar, c.peak_deg, c.rise_bar_per_deg
    );
    println!(
        "Combustion:             delay {:.1}°, start {:.1}°, premixed {:.0} %, CA10/50/90 {:.1}/{:.1}/{:.1}° ATDC, peak gas {:.0} °C",
        c.delay_deg, c.start_deg, c.premixed * 100.0, c.ca10, c.ca50, c.ca90, c.peak_c
    );
    println!("Lambda:                 {:.2}", c.lambda);
    println!(
        "Torque / power:         {:.1} N·m, {:.1} kW (IMEP {:.2}, FMEP {:.2}, PMEP {:.2} bar)",
        s.torque_nm, s.power_kw, c.imep_bar, s.fmep_bar, s.pmep_bar
    );
    println!(
        "Efficiency:             {:.1} %, {:.0} g/kWh",
        s.efficiency * 100.0,
        s.bsfc
    );
    println!(
        "Fuel energy goes to:    work {:.0} %, walls {:.0} %, exhaust {:.0} %, friction {:.0} %, pumping {:.0} %",
        s.to_work * 100.0,
        s.to_walls * 100.0,
        s.to_exhaust * 100.0,
        s.to_friction * 100.0,
        s.to_pumping * 100.0
    );
    println!(
        "Compressor:             ratio {:.2}, out {:.0} °C, {:.1} kW, corrected flow {:.3} kg/s; charge after intercooler {:.0} °C",
        tb.ratio, tb.compressor_out_c, tb.compressor_kw, tb.corrected_flow, tb.charge_c
    );
    println!("Turbocharger speed:     {:.0} rpm", tb.speed_rpm);
    println!(
        "Turbine:                in {:.0} °C at {:.0} kPa, out {:.0} °C at {:.0} kPa{}",
        tb.before_c,
        tb.before_kpa,
        tb.after_c,
        tb.after_kpa,
        if tb.short {
            " — the exhaust has not got the energy for this boost"
        } else {
            ""
        }
    );
    if let Some(t) = t {
        println!(
            "Coolant / oil:          {:.1} °C / {:.1} °C, oil {:.2} bar (thermostat {:.0} %, fan {})",
            t.coolant_c,
            t.oil_c,
            t.oil_bar,
            t.thermostat * 100.0,
            if t.fan { "on" } else { "off" }
        );
        println!(
            "Exhaust sensors:        EGT1 {:.0} °C, EGT2 {:.0} °C; turbine housing {:.0} °C, piston crown {:.0} °C",
            t.egt1_c, t.egt2_c, t.turbine_c, t.piston_c
        );
    }
}

fn print_scenario_result(res: &runner::ScenarioResult) {
    println!("=== Scenario Execution Result ===");
    println!(
        "Operating Point:        {:.0} RPM | {:.0}% Pedal | Gear {}",
        res.rpm, res.pedal_pct, res.gear
    );
    println!("Pedal Measured (RAM):   {:.1}%", res.pedal_ram_pct);
    println!(
        "Driver Demand Torque:   {:.1} N·m (per-gear maps 0x09D60C..6D0)",
        res.driver_demand_nm
    );
    println!("Delivered Torque:       {:.1} N·m", res.delivered_trq_nm);
    println!(
        "Net Output Torque:      {:.1} N·m (DID 0x1A2D)",
        res.net_trq_nm
    );
    println!(
        "Torque Smoke Limiter:   {:.1} N·m (v_FD04)",
        res.trq_limit_smoke_nm
    );
    println!(
        "Fuel Injected / Req:    {:.2} mm3/stroke (v_F8F4)",
        res.fuel_req_mm3
    );
    println!(
        "Fuel Flow Limiter:      {:.2} mm3/stroke (v_0E70)",
        res.flow_limit_mm3
    );
    println!(
        "Desired Boost Pressure: {:.1} kPa ({:.2} bar abs)",
        res.boost_desired_kpa,
        res.boost_desired_kpa / 100.0
    );
    println!(
        "Desired Rail Pressure:  {:.1} MPa ({:.0} bar)",
        res.rail_desired_mpa,
        res.rail_desired_mpa * 10.0
    );
    println!("VGT Vane Duty Cycle:    {:.1}%", res.vgt_duty_pct);
    println!("SCV Pump Current:       {:.0} mA", res.scv_current_ma);
    println!("EGR Valve Position:     {:.1}%", res.egr_position_pct);
    if res.soi_asked.is_finite() {
        println!(
            "Injection Timing Asked: {:.2}° BTDC (v_3974)",
            res.soi_asked
        );
    }
    for (cyl, deg, us) in &res.pulses {
        println!("Injector {cyl} main pulse:  starts {deg:.1}° after crank tooth 0, {us:.0} µs");
    }
    if let Some(s) = &res.physics {
        print_physics(s, res.thermal.as_ref());
    }
    println!("Boost (turbo plant):    {:.1} kPa", res.boost_kpa);
    println!("Fresh Air (air plant):  {:.1} g/s", res.maf_gs);
    println!("---------------------------------");
    let p_kw = res.delivered_trq_nm * res.rpm * std::f64::consts::PI / 30000.0;
    println!(
        "Calculated Shaft Power: {:.1} kW ({:.1} CV / HP)",
        p_kw,
        p_kw * 1.35962
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_physics_flags_come_out_of_the_arguments() {
        let mut args: Vec<String> =
            "x dyno --physics --flash f.bin --ambient 35 --feed-sensors --gear 3"
                .split(' ')
                .map(String::from)
                .collect();
        let f = PhysicsFlags::take(&mut args).unwrap();
        assert!(f.physics && f.feed);
        assert_eq!(f.ambient_c, Some(35.0));
        assert_eq!(args.join(" "), "x dyno --flash f.bin --gear 3");
        let mut car = CarInputs::default();
        f.apply(&mut car);
        assert!(car.physics().is_some_and(|p| p.feed && p.ambient_c == 35.0));
        assert!(CarInputs::default().physics().is_none());
        let mut bad: Vec<String> = vec!["x".into(), "--ambient".into()];
        assert!(PhysicsFlags::take(&mut bad).is_err());
        let mut args: Vec<String> = ["x", "--engine-physics", "compression=16.5,shaft=1"]
            .map(String::from)
            .into();
        let mut car = CarInputs::default();
        PhysicsFlags::take(&mut args).unwrap().apply(&mut car);
        assert!(car
            .physics()
            .is_some_and(|p| p.geometry.compression == 16.5 && p.shaft.is_some()));
        let mut bad: Vec<String> = ["--engine-physics", "bore=1"].map(String::from).into();
        assert!(PhysicsFlags::take(&mut bad).is_err());
    }
}
