//! Standalone AOT compiler & runner CLI (`sh705x-aot`).

mod abi;
mod build_so;
mod discover;
mod emit_sh2e;
mod runtime;

use std::path::PathBuf;
use std::process::ExitCode;

use sh7059::{Machine, Sh7059};

use crate::abi::AotLibrary;
use crate::runtime::AotRuntime;

struct Opts {
    flash: Option<String>,
    aot_out: Option<PathBuf>,
    aot_lib: Option<PathBuf>,
    max: u64,
    warmup_steps: u64,
    rpm: Option<u32>,
    boot: u64,
}

impl Default for Opts {
    fn default() -> Self {
        Self {
            flash: None,
            aot_out: None,
            aot_lib: None,
            max: 200_000_000,
            warmup_steps: 100_000_000,
            rpm: None,
            boot: 40_000_000,
        }
    }
}

fn parse_opts(args: &[String]) -> Result<Opts, String> {
    let mut o = Opts::default();
    let mut i = 0;
    while i < args.len() {
        let a = args[i].as_str();
        let next = |i: &mut usize| -> Result<String, String> {
            *i += 1;
            args.get(*i)
                .cloned()
                .ok_or_else(|| format!("missing value after {a}"))
        };
        match a {
            "--flash" => o.flash = Some(next(&mut i)?),
            "--out" => o.aot_out = Some(PathBuf::from(next(&mut i)?)),
            "--aot" => o.aot_lib = Some(PathBuf::from(next(&mut i)?)),
            "--max" => {
                let s = next(&mut i)?;
                o.max = s.parse().map_err(|e| format!("bad --max '{s}': {e}"))?;
            }
            "--warmup-steps" => {
                let s = next(&mut i)?;
                o.warmup_steps = s
                    .parse()
                    .map_err(|e| format!("bad --warmup-steps '{s}': {e}"))?;
            }
            "--rpm" => {
                let s = next(&mut i)?;
                o.rpm = Some(s.parse().map_err(|e| format!("bad --rpm '{s}': {e}"))?);
            }
            "--boot" => {
                let s = next(&mut i)?;
                o.boot = s.parse().map_err(|e| format!("bad --boot '{s}': {e}"))?;
            }
            other => return Err(format!("unknown option '{other}'")),
        }
        i += 1;
    }
    Ok(o)
}

fn load_trace_machine(o: &Opts) -> Result<Machine, String> {
    let flash_path = o.flash.as_deref().ok_or("missing --flash <ecu.bin>")?;
    let image = std::fs::read(flash_path).map_err(|e| format!("read {flash_path}: {e}"))?;
    let mut chip = Sh7059::new(&image).map_err(|e| format!("{flash_path}: {e}"))?;
    board::wire_status(&mut chip);
    Ok(Machine::new(chip, false))
}

fn load_bench_machine(o: &Opts) -> Result<Machine, String> {
    let flash_path = o.flash.as_deref().ok_or("missing --flash <ecu.bin>")?;
    let image = std::fs::read(flash_path).map_err(|e| format!("read {flash_path}: {e}"))?;
    let mut chip = Sh7059::new(&image).map_err(|e| format!("{flash_path}: {e}"))?;
    board::wire_status(&mut chip);
    let sensors = if o.rpm.is_some() {
        engine::sensors::Sensors::idle()
    } else {
        engine::sensors::Sensors::ignition_on()
    };
    for (c, v) in sensors.codes() {
        chip.adc.input[c] = v;
    }
    let mut pins = sh7059::pins::Merge::default();
    if let Some(rpm) = o.rpm {
        pins.0.push(Box::new(engine::wheel::Wheels::new(rpm as f64, 0)));
    }
    if let Some(hz) = sensors.maf_hz() {
        pins.0.push(Box::new(sh7059::pins::SquareWave::new(
            sh7059::pins::Pin::Ti0(2),
            engine::sensors::MAF_KEY,
            hz,
            engine::wheel::CYCLES_PER_S,
            0,
        )));
    }
    if !pins.0.is_empty() {
        chip.set_stimulus(Box::new(pins));
    }
    chip.set_can_source(Box::new(engine::bus::abs()));
    Ok(Machine::new(chip, true))
}

fn cmd_compile(args: &[String]) -> Result<(), String> {
    let mut o = parse_opts(args)?;
    let out_so = o.aot_out.as_ref().ok_or("missing --out <lib.so>")?;
    if o.rpm.is_none() {
        o.rpm = Some(800);
    }
    let mut m = load_bench_machine(&o)?;
    m.enable_coverage();
    m.run(o.warmup_steps);
    let covered = m.covered();
    let disc = discover::discover_firmware(&m, &covered);
    build_so::build_shared_library(&disc, out_so)
}

fn cmd_trace(args: &[String]) -> Result<(), String> {
    let o = parse_opts(args)?;
    let lib_path = o.aot_lib.as_ref().ok_or("missing --aot <lib.so>")?;
    let mut m = load_trace_machine(&o)?;
    let lib = AotLibrary::load(lib_path)?;
    m.aot = Some(Box::new(AotRuntime::new(lib)));

    let t = std::time::Instant::now();
    m.run(o.max);
    let secs = t.elapsed().as_secs_f64();

    println!(
        "executed {} instructions, {} cycles in {secs:.3} s: {:.1} M instructions/s",
        m.cpu.instructions,
        m.cpu.cycles,
        m.cpu.instructions as f64 / secs / 1e6
    );
    println!(
        "PC {:#010X}  SR {:#010X}  VBR {:#010X}  R15 {:#010X}",
        m.cpu.pc, m.cpu.sr, m.cpu.vbr, m.cpu.r[15]
    );
    println!(
        "exceptions {} (last vector {:?}); unmapped accesses {}; flash writes {}",
        m.cpu.exceptions, m.cpu.last_exception, m.chip.unmapped_accesses, m.chip.rom_writes
    );
    Ok(())
}

fn cmd_bench(args: &[String]) -> Result<(), String> {
    let o = parse_opts(args)?;
    let lib_path = o.aot_lib.as_ref().ok_or("missing --aot <lib.so>")?;
    let mut m = load_bench_machine(&o)?;
    let lib = AotLibrary::load(lib_path)?;
    m.aot = Some(Box::new(AotRuntime::new(lib)));

    let t0 = std::time::Instant::now();
    m.run(o.boot);
    let booted = t0.elapsed().as_secs_f64();

    let (c0, i0) = (m.cpu.cycles, m.cpu.instructions);
    let target = c0 + 5 * bridge::link::CYCLES_PER_US * 1_000_000;
    let t = std::time::Instant::now();
    while m.cpu.cycles < target {
        m.run(8_000);
        m.chip.hcan.ch[0].outbox.clear();
    }
    let wall = t.elapsed().as_secs_f64();
    let ecu = (m.cpu.cycles - c0) as f64 / (bridge::link::CYCLES_PER_US as f64 * 1e6);
    let instructions = m.cpu.instructions - i0;
    println!(
        "booted in {booted:.2} s; then {ecu:.3} s of ECU time in {wall:.3} s: real-time factor {:.3}; {} instructions, {:.1} M instructions/s",
        ecu / wall,
        instructions,
        instructions as f64 / wall / 1e6
    );
    Ok(())
}

fn cpus_differ(a: &sh2e::Cpu, b: &sh2e::Cpu) -> bool {
    a.r != b.r
        || a.sr != b.sr
        || a.gbr != b.gbr
        || a.vbr != b.vbr
        || a.mach != b.mach
        || a.macl != b.macl
        || a.pr != b.pr
        || a.pc != b.pc
        || a.fr != b.fr
        || a.fpul != b.fpul
        || a.fpscr != b.fpscr
        || a.sleeping != b.sleeping
        || a.instructions != b.instructions
        || a.cycles != b.cycles
        || a.irq_block() != b.irq_block()
}

fn cmd_verify(args: &[String]) -> Result<(), String> {
    let o = parse_opts(args)?;
    let lib_path = o.aot_lib.as_ref().ok_or("missing --aot <lib.so>")?;
    let use_bench = o.rpm.is_some();
    let mk = |with_aot: bool| -> Result<Machine, String> {
        let mut m = if use_bench {
            load_bench_machine(&o)?
        } else {
            load_trace_machine(&o)?
        };
        if with_aot {
            let lib = AotLibrary::load(lib_path)?;
            m.aot = Some(Box::new(AotRuntime::new(lib)));
        }
        Ok(m)
    };

    let mut m_ref = mk(false)?;
    let mut m_aot = mk(true)?;
    let chunk = 1000u64;
    let mut done = 0u64;

    while done < o.max {
        let n = (o.max - done).min(chunk);
        m_ref.run(n);
        m_aot.run(n);
        if cpus_differ(&m_ref.cpu, &m_aot.cpu) || m_ref.chip.ram() != m_aot.chip.ram() {
            // Binary search smallest `k` in 1..=n where `run(k)` diverges
            let mut lo = 1u64;
            let mut hi = n;
            while lo < hi {
                let mid = (lo + hi) / 2;
                let mut r2 = mk(false)?;
                let mut a2 = mk(true)?;
                while r2.cpu.instructions < done {
                    let s = (done - r2.cpu.instructions).min(chunk);
                    r2.run(s);
                    a2.run(s);
                }
                r2.run(mid);
                a2.run(mid);
                if cpus_differ(&r2.cpu, &a2.cpu) || r2.chip.ram() != a2.chip.ram() {
                    hi = mid;
                } else {
                    lo = mid + 1;
                }
            }
            let mut r3 = mk(false)?;
            let mut a3 = mk(true)?;
            while r3.cpu.instructions < done {
                let s = (done - r3.cpu.instructions).min(chunk);
                r3.run(s);
                a3.run(s);
            }
            let mut r_prev = mk(false)?;
            let mut a_prev = mk(true)?;
            while r_prev.cpu.instructions < done {
                let s = (done - r_prev.cpu.instructions).min(chunk);
                r_prev.run(s);
                a_prev.run(s);
            }
            if lo > 1 {
                r_prev.run(lo - 1);
                a_prev.run(lo - 1);
            }
            let r3_prev = r3.cpu.clone();
            r3.run(lo);
            a3.run(lo);
            let mut trace = String::new();
            let pci = r_prev.cpu.pc;
            let rom = r3.chip.rom();
            let w = if (pci as usize) + 2 <= rom.len() {
                u16::from_be_bytes([rom[pci as usize], rom[pci as usize + 1]])
            } else {
                0
            };
            trace.push_str(&format!(
                "\n    at k-1: ref(pc={:#010x}, insns={}) aot(pc={:#010x}, insns={}) code={w:#06x} (done_pc={:#010x})",
                r_prev.cpu.pc, r_prev.cpu.instructions, a_prev.cpu.pc, a_prev.cpu.instructions, r3_prev.pc
            ));
            return Err(format!(
                "MISMATCH at chunk [{done}..{}], k={lo}:{trace}\n  ref: pc={:#010x} sr={:#010x} pr={:#010x} gbr={:#010x} vbr={:#010x} mach={:#010x} macl={:#010x} fpul={:#010x} fpscr={:#010x} irq_blk={} insns={} cyc={} ram_eq={}\n  aot: pc={:#010x} sr={:#010x} pr={:#010x} gbr={:#010x} vbr={:#010x} mach={:#010x} macl={:#010x} fpul={:#010x} fpscr={:#010x} irq_blk={} insns={} cyc={}\n  ref r={:08x?}\n  aot r={:08x?}\n  ref fr={:08x?}\n  aot fr={:08x?}",
                done + n,
                r3.cpu.pc, r3.cpu.sr, r3.cpu.pr, r3.cpu.gbr, r3.cpu.vbr, r3.cpu.mach, r3.cpu.macl, r3.cpu.fpul, r3.cpu.fpscr, r3.cpu.irq_block(), r3.cpu.instructions, r3.cpu.cycles,
                r3.chip.ram() == a3.chip.ram(),
                a3.cpu.pc, a3.cpu.sr, a3.cpu.pr, a3.cpu.gbr, a3.cpu.vbr, a3.cpu.mach, a3.cpu.macl, a3.cpu.fpul, a3.cpu.fpscr, a3.cpu.irq_block(), a3.cpu.instructions, a3.cpu.cycles,
                r3.cpu.r, a3.cpu.r,
                r3.cpu.fr, a3.cpu.fr,
            ));
        }
        done = m_ref.cpu.instructions;
        if m_ref.cpu.sleeping {
            break;
        }
    }

    println!(
        "verify OK: {} instructions, {} cycles, 0 mismatches (PC={:#010x}, RAM eq={})",
        m_aot.cpu.instructions,
        m_aot.cpu.cycles,
        m_aot.cpu.pc,
        m_ref.chip.ram() == m_aot.chip.ram()
    );
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let rest = args.get(1..).unwrap_or(&[]);
    let res = match args.first().map(String::as_str) {
        Some("compile") => cmd_compile(rest),
        Some("trace") => cmd_trace(rest),
        Some("bench") => cmd_bench(rest),
        Some("verify") => cmd_verify(rest),
        _ => Err(
            "usage:\n  sh705x-aot compile --flash <ecu.bin> [--warmup-steps N] --out <lib.so>\n  sh705x-aot trace   --aot <lib.so> --flash <ecu.bin> --max <N>\n  sh705x-aot bench   --aot <lib.so> --flash <ecu.bin> [--rpm <rpm>]\n  sh705x-aot verify  --aot <lib.so> --flash <ecu.bin> --max <N>"
                .to_string(),
        ),
    };
    match res {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}
