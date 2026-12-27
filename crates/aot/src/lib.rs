//! Ahead-of-time recompiler for the SH7059's firmware.
//!
//! [`compile`] runs the firmware a while in the interpreter to see what it executes and
//! where it jumps, finds the rest of its code from the vectors and branches, writes the
//! code as C and builds it with clang into a shared library for this machine. [`load`]
//! opens that library as a [`sh7059::AotEngine`] for [`sh7059::Machine::run`], which
//! then runs the firmware natively between chip events. It gives the same result as the
//! interpreter, instruction for instruction and cycle for cycle; [`verify`] checks that
//! by running both side by side.
//!
//! What the native code leaves to the interpreter: instructions in RAM, the few it does
//! not translate (`TRAPA`, `SLEEP`, `MAC`, `TAS`...), and an instruction in a delay slot
//! that touches the chip's registers. Register accesses elsewhere go through the chip
//! from the native code, at the cycle the interpreter would make them.
//!
//! This is the one crate of the workspace with `unsafe`: loading the library and calling
//! into it is FFI.

#![allow(missing_docs)] // the C interface's fields mirror the generated header

mod abi;
mod build_so;
mod discover;
mod emit_sh2e;
mod runtime;

use std::path::Path;

use sh7059::{AotEngine, Machine, Model, Sh7059};

pub use abi::{ABI_VERSION, rom_hash};
pub use build_so::{Target, clang, ndk_clang};
pub use runtime::{AotRuntime, Stats};

/// The file extension of a shared library here: `dll`, `so` or `dylib`.
pub const LIBRARY_EXTENSION: &str = std::env::consts::DLL_EXTENSION;

/// Runs `m` for `warmup` instructions to see what the firmware executes and where it
/// jumps, then finds the rest of the code and builds the library at `out` for this
/// machine. Returns a one-line report.
pub fn compile(m: &mut Machine, warmup: u64, out: &Path) -> Result<String, String> {
    compile_for(m, warmup, out, Target::Host)
}

/// The generated code has the SH7059's memory map built in: any other chip is refused.
fn supported(chip: &Sh7059) -> Result<(), String> {
    match chip.model() {
        Model::Sh7059 => Ok(()),
        m => Err(format!(
            "native code is for the SH7059 only, not {}",
            m.name()
        )),
    }
}

/// [`compile`], for `target`: an Android phone's library is built here with the NDK.
pub fn compile_for(
    m: &mut Machine,
    warmup: u64,
    out: &Path,
    target: Target,
) -> Result<String, String> {
    supported(&m.chip)?;
    m.enable_coverage();
    m.run(warmup);
    let covered = m.covered();
    let entered = m.entered();
    let d = discover::discover_firmware(m.chip.rom(), m.cpu.vbr, &covered, &entered);
    build_so::build_shared_library(&d, out, target)
}

/// Opens a library built by [`compile`] for the flash in `chip`.
pub fn load(path: &Path, chip: &Sh7059) -> Result<AotRuntime, String> {
    supported(chip)?;
    let lib = abi::AotLibrary::load(path)?;
    AotRuntime::new(lib, chip)
}

/// Gives `m` the native engine in `path`.
pub fn attach(m: &mut Machine, path: &Path) -> Result<(), String> {
    let engine: Box<dyn AotEngine> = Box::new(load(path, &m.chip)?);
    m.aot = Some(engine);
    Ok(())
}

/// Runs two machines from `make`, one with the library and one without, `chunk`
/// instructions at a time, until `count` instructions or sleep, comparing the CPU and
/// the RAM after every chunk. Returns a report, or where they first differ.
pub fn verify(
    make: &dyn Fn() -> Result<Machine, String>,
    path: &Path,
    count: u64,
    chunk: u64,
) -> Result<String, String> {
    let mut reference = make()?;
    let mut native = make()?;
    attach(&mut native, path)?;
    let chunk = chunk.max(1);
    let start = reference.cpu.instructions;
    while reference.cpu.instructions - start < count {
        let n = chunk.min(count - (reference.cpu.instructions - start));
        reference.run(n);
        native.run(n);
        if let Some(what) = differs(&reference, &native) {
            return Err(format!(
                "differ after instruction {} (chunk of {n}): {what}",
                reference.cpu.instructions
            ));
        }
        if reference.cpu.sleeping && reference.cpu.instructions == native.cpu.instructions {
            // Asleep for good is the end of a run too.
            let before = reference.cpu.instructions;
            reference.run(1);
            native.run(1);
            if reference.cpu.instructions == before {
                break;
            }
        }
    }
    Ok(format!(
        "same state: {} instructions, {} cycles, PC {:#010x}, RAM and registers equal at \
         every {chunk} instructions",
        native.cpu.instructions - start,
        native.cpu.cycles,
        native.cpu.pc
    ))
}

/// The first difference between two machines' CPU state and RAM, if any.
fn differs(a: &Machine, b: &Machine) -> Option<String> {
    let (x, y) = (&a.cpu, &b.cpu);
    let regs = [
        ("PC", x.pc, y.pc),
        ("SR", x.sr, y.sr),
        ("GBR", x.gbr, y.gbr),
        ("VBR", x.vbr, y.vbr),
        ("MACH", x.mach, y.mach),
        ("MACL", x.macl, y.macl),
        ("PR", x.pr, y.pr),
        ("FPUL", x.fpul, y.fpul),
        ("FPSCR", x.fpscr, y.fpscr),
    ];
    for (name, p, q) in regs {
        if p != q {
            return Some(format!("{name} {p:#010x} / {q:#010x}"));
        }
    }
    for i in 0..16 {
        if x.r[i] != y.r[i] {
            return Some(format!("R{i} {:#010x} / {:#010x}", x.r[i], y.r[i]));
        }
        if x.fr[i] != y.fr[i] {
            return Some(format!("FR{i} {:#010x} / {:#010x}", x.fr[i], y.fr[i]));
        }
    }
    if (x.instructions, x.cycles) != (y.instructions, y.cycles) {
        return Some(format!(
            "instructions {} / {}, cycles {} / {}",
            x.instructions, y.instructions, x.cycles, y.cycles
        ));
    }
    if x.sleeping != y.sleeping || x.irq_block() != y.irq_block() {
        return Some("sleep or interrupt blocking".into());
    }
    let (r, s) = (a.chip.ram(), b.chip.ram());
    if let Some(i) = (0..r.len()).find(|&i| r[i] != s[i]) {
        return Some(format!(
            "RAM at {:#010x}: {:#04x} / {:#04x}",
            0xFFFE_8000u32 + i as u32,
            r[i],
            s[i]
        ));
    }
    None
}
