//! [`sh7059::AotEngine`] over a loaded library: moves the CPU state in and out of the
//! native code, and gives it the chip for the accesses it cannot do alone.

use std::ffi::c_void;

use sh2e::{Bus, Cpu, decode::Op};
use sh7059::{AotEngine, ROM_SIZE, Sh7059};

use crate::abi::{
    AotCpu, AotHost, AotLibrary, EXIT_DISPATCH, EXIT_INTERP, EXIT_LIMIT, HOLD_LINE, rom_hash,
};

/// RAM size of the SH7059, which the hold map covers.
const RAM_SIZE: usize = 0x14000;
const RAM_BASE: u32 = 0xFFFE_8000;

/// Counts of why the native code returned, for `AOT_STATS`.
#[derive(Default, Debug, Clone)]
pub struct Stats {
    /// Returns at the instruction limit or a chip event.
    pub limit: u64,
    /// Returns at a PC without native code.
    pub dispatch: u64,
    /// Instructions handed to the interpreter.
    pub interp: u64,
    /// Instructions run by the interpreter between a miss and native code again.
    pub stepped: u64,
}

/// What the callbacks reach through `AotHost::ctx`.
struct Ctx {
    chip: *mut Sh7059,
    /// A core used only to run FPU instructions with the interpreter's own code.
    fpu: Cpu,
}

/// A native engine for one flash image.
pub struct AotRuntime {
    lib: AotLibrary,
    fn_table: Box<[*const c_void]>,
    hold: Box<[u8]>,
    /// The holds the map was built from.
    holds: Vec<(u32, u8)>,
    ctx: Box<Ctx>,
    stats: Option<Stats>,
    /// `AOT_WINDOW=from:to`: native code only for instruction counts in [from, to), the
    /// interpreter elsewhere. For finding, by halving, the native run where a scenario
    /// first parts from the interpreter.
    window: Option<(u64, u64)>,
}

// The raw pointers point into this value's own boxes, into the loaded library, or (only
// while `run` executes) at the chip it was given.
unsafe impl Send for AotRuntime {}

unsafe extern "C" fn fpu_op(host: *mut AotHost, ac: *mut AotCpu, op: u8, code: u16) -> u32 {
    let (host, ac) = unsafe { (&mut *host, &mut *ac) };
    let ctx = unsafe { &mut *host.ctx.cast::<Ctx>() };
    let cpu = &mut ctx.fpu;
    cpu.fr = ac.fr;
    cpu.fpul = ac.fpul;
    cpu.fpscr = ac.fpscr;
    cpu.sr = ac.sr;
    // SAFETY: the emitter passes `op as u8` of an `Op`, which is `repr(u8)`.
    let op: Op = unsafe { std::mem::transmute(op) };
    let raised = cpu.step_fpu_arith(op, code);
    if !raised {
        ac.fr = cpu.fr;
        ac.fpul = cpu.fpul;
        ac.fpscr = cpu.fpscr;
        ac.sr = cpu.sr;
    }
    u32::from(raised)
}

/// After a chip access: hand over to the interpreter if a request is pending or the
/// next event came closer than the native code was told.
fn after_access(host: &mut AotHost, chip: &Sh7059) {
    let next = chip.next_event();
    if chip.pending_level() != 0 || next < host.next_event {
        host.io_stop = 1;
    }
    host.next_event = next;
}

unsafe extern "C" fn mem_read(host: *mut AotHost, addr: u32, size: u32, now: u64) -> u32 {
    let host = unsafe { &mut *host };
    let chip = unsafe { &mut *host.ctx.cast::<Ctx>().as_ref().unwrap_unchecked().chip };
    chip.set_now(now);
    let v = match size {
        1 => u32::from(chip.read8(addr)),
        2 => u32::from(chip.read16(addr)),
        _ => chip.read32(addr),
    };
    after_access(host, chip);
    v
}

unsafe extern "C" fn mem_write(host: *mut AotHost, addr: u32, size: u32, now: u64, v: u32) {
    let host = unsafe { &mut *host };
    let chip = unsafe { &mut *host.ctx.cast::<Ctx>().as_ref().unwrap_unchecked().chip };
    chip.set_now(now);
    match size {
        1 => chip.write8(addr, v as u8),
        2 => chip.write16(addr, v as u16),
        _ => chip.write32(addr, v),
    }
    after_access(host, chip);
}

impl AotRuntime {
    /// An engine for `chip`'s flash. Refuses a library compiled from another image.
    pub fn new(lib: AotLibrary, chip: &Sh7059) -> Result<Self, String> {
        let hash = rom_hash(chip.rom());
        if lib.rom_hash != hash {
            return Err(format!(
                "the native library was compiled from another flash (hash {:016x}, this \
                 one {hash:016x})",
                lib.rom_hash
            ));
        }
        let mut fn_table = vec![std::ptr::null(); ROM_SIZE / 2].into_boxed_slice();
        unsafe { (lib.init_fn_table)(fn_table.as_mut_ptr(), fn_table.len()) };
        Ok(Self {
            lib,
            fn_table,
            hold: vec![0; RAM_SIZE / HOLD_LINE].into_boxed_slice(),
            holds: Vec::new(),
            ctx: Box::new(Ctx {
                chip: std::ptr::null_mut(),
                fpu: Cpu::new(),
            }),
            stats: std::env::var_os("AOT_STATS").map(|_| Stats::default()),
            window: std::env::var("AOT_WINDOW").ok().and_then(|w| {
                let (a, b) = w.split_once(':')?;
                Some((a.parse().ok()?, b.parse().ok()?))
            }),
        })
    }

    /// The counts so far, when `AOT_STATS` was set.
    pub fn stats(&self) -> Option<&Stats> {
        self.stats.as_ref()
    }

    fn native_at(&self, pc: u32) -> bool {
        (pc as usize) < ROM_SIZE && pc & 1 == 0 && !self.fn_table[pc as usize / 2].is_null()
    }

    fn sync_holds(&mut self, chip: &Sh7059) {
        if self.holds == chip.ram_hold {
            return;
        }
        self.hold.fill(0);
        for &(a, _) in &chip.ram_hold {
            let o = a.wrapping_sub(RAM_BASE) as usize;
            if o < RAM_SIZE {
                self.hold[o / HOLD_LINE] = 1;
            }
        }
        self.holds.clone_from(&chip.ram_hold);
    }

    fn pack(cpu: &Cpu) -> AotCpu {
        AotCpu {
            r: cpu.r,
            sr: cpu.sr,
            gbr: cpu.gbr,
            vbr: cpu.vbr,
            mach: cpu.mach,
            macl: cpu.macl,
            pr: cpu.pr,
            pc: cpu.pc,
            fr: cpu.fr,
            fpul: cpu.fpul,
            fpscr: cpu.fpscr,
            instructions: cpu.instructions,
            cycles: cpu.cycles,
            irq_block: u8::from(cpu.irq_block()),
            sleeping: u8::from(cpu.sleeping),
            address_errors: u8::from(cpu.address_errors),
            _pad: [0; 5],
        }
    }

    fn unpack(ac: &AotCpu, cpu: &mut Cpu) {
        cpu.r = ac.r;
        cpu.sr = ac.sr;
        cpu.gbr = ac.gbr;
        cpu.vbr = ac.vbr;
        cpu.mach = ac.mach;
        cpu.macl = ac.macl;
        cpu.pr = ac.pr;
        cpu.pc = ac.pc;
        cpu.fr = ac.fr;
        cpu.fpul = ac.fpul;
        cpu.fpscr = ac.fpscr;
        cpu.instructions = ac.instructions;
        cpu.cycles = ac.cycles;
        cpu.set_irq_block(ac.irq_block != 0);
        cpu.sleeping = ac.sleeping != 0;
    }

    /// One interpreter step, as `Machine::run` takes it.
    #[inline(always)]
    fn step(cpu: &mut Cpu, chip: &mut Sh7059) {
        chip.set_now(cpu.cycles);
        cpu.step(chip);
    }

    /// Where `Machine::run` would stop its inner loop.
    #[inline(always)]
    fn must_stop(cpu: &Cpu, chip: &Sh7059, end: u64) -> bool {
        cpu.cycles >= chip.next_event()
            || cpu.instructions >= end
            || cpu.sleeping
            || chip.pending_level() != 0
    }
}

impl AotEngine for AotRuntime {
    fn run(&mut self, cpu: &mut Cpu, chip: &mut Sh7059, mut end_insns: u64) {
        if let Some((from, to)) = self.window {
            if cpu.instructions < from || cpu.instructions >= to {
                let end = if cpu.instructions < from {
                    end_insns.min(from)
                } else {
                    end_insns
                };
                while !Self::must_stop(cpu, chip, end) {
                    Self::step(cpu, chip);
                }
                return;
            }
            end_insns = end_insns.min(to);
        }
        self.sync_holds(chip);
        self.run_native(cpu, chip, end_insns);
        if let Some((_, to)) = self.window
            && cpu.instructions == to
        {
            eprintln!("AOT_WINDOW: native up to {to}, then PC {:#010x}", cpu.pc);
        }
    }
}

impl AotRuntime {
    fn run_native(&mut self, cpu: &mut Cpu, chip: &mut Sh7059, end_insns: u64) {
        loop {
            let mut ac = Self::pack(cpu);
            self.ctx.chip = std::ptr::from_mut(chip);
            let mut host = AotHost {
                rom: chip.rom().as_ptr(),
                ram: chip.ram_mut().as_mut_ptr(),
                fn_table: self.fn_table.as_ptr(),
                hold: self.hold.as_ptr(),
                next_event: chip.next_event(),
                end_insns,
                exit_reason: EXIT_LIMIT,
                io_stop: 0,
                ctx: std::ptr::from_mut(&mut *self.ctx).cast(),
                fpu_op,
                mem_read,
                mem_write,
            };
            // SAFETY: the library was checked against this flash; `host` and `ac` outlive
            // the call, and the chip is reached only through `ctx` until it returns.
            unsafe { (self.lib.run)(&mut ac, &mut host) };
            self.ctx.chip = std::ptr::null_mut();
            Self::unpack(&ac, cpu);
            match host.exit_reason {
                EXIT_DISPATCH | EXIT_INTERP => {
                    if let Some(s) = self.stats.as_mut() {
                        if host.exit_reason == EXIT_DISPATCH {
                            s.dispatch += 1;
                        } else {
                            s.interp += 1;
                        }
                    }
                    if Self::must_stop(cpu, chip, end_insns) {
                        return;
                    }
                    // The interpreter takes this instruction, and the ones after it until
                    // native code starts again.
                    loop {
                        Self::step(cpu, chip);
                        if let Some(s) = self.stats.as_mut() {
                            s.stepped += 1;
                        }
                        if Self::must_stop(cpu, chip, end_insns) {
                            return;
                        }
                        if self.native_at(cpu.pc) {
                            break;
                        }
                    }
                }
                _ => {
                    if let Some(s) = self.stats.as_mut() {
                        s.limit += 1;
                    }
                    // Short of the event by less than a block: the interpreter finishes.
                    while !Self::must_stop(cpu, chip, end_insns) {
                        Self::step(cpu, chip);
                    }
                    return;
                }
            }
        }
    }
}

impl Drop for AotRuntime {
    fn drop(&mut self) {
        if let Some(s) = &self.stats {
            eprintln!(
                "aot stats: limit {} dispatch-miss {} interpreted {} stepped {}",
                s.limit, s.dispatch, s.interp, s.stepped
            );
        }
    }
}
