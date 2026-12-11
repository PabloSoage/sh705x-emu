//! Safe `sh7059::AotEngine` implementation backed by a loaded `.so`.

use std::collections::HashMap;
use std::ffi::c_void;

use sh2e::{Cpu, decode::Op};
use sh7059::{AotEngine, ROM_SIZE, Sh7059};

use crate::abi::{AotCpu, AotHost, AotLibrary, EXIT_DISPATCH, EXIT_INTERP, EXIT_LIMIT};

const FN_TABLE_LEN: usize = ROM_SIZE / 2;

unsafe extern "C" fn shim_fpu_op(ac_ptr: *mut AotCpu, op_u8: u8, code: u16) -> u32 {
    let ac = unsafe { &mut *ac_ptr };
    let mut cpu = Cpu::new();
    cpu.fr = ac.fr;
    cpu.fpul = ac.fpul;
    cpu.fpscr = ac.fpscr;
    cpu.sr = ac.sr;
    let op: Op = unsafe { std::mem::transmute(op_u8) };
    let exc = cpu.step_fpu_arith(op, code);
    if !exc {
        ac.fr = cpu.fr;
        ac.fpul = cpu.fpul;
        ac.fpscr = cpu.fpscr;
        ac.sr = cpu.sr;
    }
    u32::from(exc)
}

pub struct AotRuntime {
    lib: AotLibrary,
    fn_table: Box<[*const c_void]>,
    stats_enabled: bool,
    stat_limit: u64,
    stat_dispatch: u64,
    stat_interp: u64,
    stat_interp_pcs: HashMap<u32, (u64, u16)>,
    stat_dispatch_pcs: HashMap<u32, u64>,
}

unsafe impl Send for AotRuntime {}

impl AotRuntime {
    pub fn new(lib: AotLibrary) -> Self {
        let mut fn_table = vec![std::ptr::null(); FN_TABLE_LEN].into_boxed_slice();
        unsafe {
            (lib.init_fn_table)(fn_table.as_mut_ptr(), fn_table.len());
        }
        Self {
            lib,
            fn_table,
            stats_enabled: std::env::var_os("AOT_STATS").is_some(),
            stat_limit: 0,
            stat_dispatch: 0,
            stat_interp: 0,
            stat_interp_pcs: HashMap::new(),
            stat_dispatch_pcs: HashMap::new(),
        }
    }

    #[inline(always)]
    fn pack_cpu(cpu: &Cpu) -> AotCpu {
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

    #[inline(always)]
    fn unpack_cpu(ac: &AotCpu, cpu: &mut Cpu) {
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
}

impl AotEngine for AotRuntime {
    fn run(&mut self, cpu: &mut Cpu, chip: &mut Sh7059, end_insns: u64) {
        let mut acpu = Self::pack_cpu(cpu);
        let rom_ptr = chip.rom().as_ptr();
        let ram_ptr = chip.ram_mut().as_mut_ptr();
        let mut host = AotHost {
            rom: rom_ptr,
            ram: ram_ptr,
            fn_table: self.fn_table.as_ptr(),
            next_event: chip.next_event(),
            end_insns,
            exit_reason: EXIT_LIMIT,
            _pad: 0,
            fpu_op: shim_fpu_op,
        };

        loop {
            host.next_event = chip.next_event();
            host.exit_reason = EXIT_LIMIT;
            unsafe {
                (self.lib.sh2e_run)(&mut acpu, &mut host);
            }
            Self::unpack_cpu(&acpu, cpu);
            match host.exit_reason {
                EXIT_LIMIT => {
                    if self.stats_enabled {
                        self.stat_limit += 1;
                    }
                    while cpu.cycles < chip.next_event()
                        && cpu.instructions < end_insns
                        && !cpu.sleeping
                        && chip.pending_level() == 0
                    {
                        chip.set_now(cpu.cycles);
                        cpu.step(chip);
                    }
                    break;
                }
                EXIT_DISPATCH | EXIT_INTERP => {
                    if cpu.cycles >= chip.next_event()
                        || cpu.instructions >= end_insns
                        || cpu.sleeping
                        || chip.pending_level() != 0
                        || !chip.ram_hold_empty()
                    {
                        break;
                    }
                    if self.stats_enabled {
                        if host.exit_reason == EXIT_DISPATCH {
                            self.stat_dispatch += 1;
                            *self.stat_dispatch_pcs.entry(cpu.pc).or_insert(0) += 1;
                        } else {
                            self.stat_interp += 1;
                            let pc = cpu.pc;
                            let rom = chip.rom();
                            let code = if (pc as usize) + 2 <= rom.len() {
                                u16::from_be_bytes([rom[pc as usize], rom[pc as usize + 1]])
                            } else {
                                0
                            };
                            let e = self.stat_interp_pcs.entry(pc).or_insert((0, code));
                            e.0 += 1;
                        }
                    }
                    chip.set_now(cpu.cycles);
                    cpu.step(chip);
                    if cpu.cycles >= chip.next_event()
                        || cpu.instructions >= end_insns
                        || cpu.sleeping
                        || chip.pending_level() != 0
                        || !chip.ram_hold_empty()
                    {
                        break;
                    }
                    acpu = Self::pack_cpu(cpu);
                }
                _ => break,
            }
        }
    }
}

impl Drop for AotRuntime {
    fn drop(&mut self) {
        if self.stats_enabled {
            eprintln!(
                "aot stats: limit_exit={} dispatch_miss={} interp_fallback={}",
                self.stat_limit, self.stat_dispatch, self.stat_interp
            );
            let mut top_d: Vec<(u32, u64)> =
                self.stat_dispatch_pcs.iter().map(|(&k, &v)| (k, v)).collect();
            top_d.sort_by(|a, b| b.1.cmp(&a.1));
            for (pc, cnt) in top_d.into_iter().take(5) {
                eprintln!("  dispatch_miss   pc={pc:#010x} count={cnt}");
            }
            let mut top_i: Vec<(u32, u64, u16)> = self
                .stat_interp_pcs
                .iter()
                .map(|(&k, &(c, w))| (k, c, w))
                .collect();
            top_i.sort_by(|a, b| b.1.cmp(&a.1));
            for (pc, cnt, w) in top_i.into_iter().take(10) {
                eprintln!("  interp_fallback pc={pc:#010x} code={w:#06x} count={cnt}");
            }
        }
    }
}
