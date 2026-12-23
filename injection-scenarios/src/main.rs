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
  All four also take [--eeprom <8 KB dump>] [--can <ID:DATA@MS>]... [--aot <library>]
                    [--sensor <key=value>]... (e.g. --sensor baro=80 for altitude)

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
    let args: Vec<String> = std::env::args().collect();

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
            print!("{}", run_accel(&o)?);
        }
        _ => {
            print_usage();
        }
    }

    Ok(())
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
