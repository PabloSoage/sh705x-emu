//! SH-2A integer extensions, for a [`Cpu`] whose architecture is `Sh2a`.
//!
//! Reference: Renesas REJ09B0051-0300, section 6.3. The legacy SH-2E
//! decode table remains unchanged. Unsupported extensions still raise illegal
//! instruction; this module does not claim complete SH2A-FPU/banked IRQ support.
use crate::cpu::{SR_BO, SR_CS};
use crate::{Bus, Cpu, vector};

/// Length determined from the first halfword (SH-2A 32-bit instruction prefixes).
pub const fn instruction_len(code: u16) -> u32 {
    if code & 0xf00e == 0 || code & 0xf00f == 0x3001 || code & 0xf08f == 0x3009 {
        4
    } else {
        2
    }
}

impl Cpu {
    /// Save the registers banked by an SH-2A interrupt. Returns false if full.
    pub fn save_interrupt_bank(&mut self, vector: u32) -> bool {
        if self.banks.len() >= 15 {
            return false;
        }
        let mut bank = [0; 20];
        bank[..15].copy_from_slice(&self.r[..15]);
        bank[15] = self.gbr;
        bank[16] = self.mach;
        bank[17] = self.macl;
        bank[18] = self.pr;
        bank[19] = vector * 4;
        self.banks.push(bank);
        true
    }

    /// Execute an extension, if recognized; `target` is present in a delay slot.
    pub(crate) fn step_sh2a<B: Bus>(&mut self, bus: &mut B, pc: u32, target: Option<u32>) -> bool {
        let c = bus.fetch16(pc);
        let n = ((c >> 8) & 15) as usize;
        let m = ((c >> 4) & 15) as usize;
        let len = instruction_len(c);
        let mut next = target.unwrap_or(pc.wrapping_add(len));
        let branch =
            c == 0x006b || c & 0xf0ff == 0x007b || c & 0xf0ff == 0x404b || c & 0xff00 == 0x8300;
        let recognized = len == 4
            || branch
            || c & 0xf00f == 0x400c
            || c & 0xf00f == 0x400d
            || matches!(
                c & 0xf0ff,
                0x40f0
                    | 0x40f1
                    | 0x40f4
                    | 0x40f5
                    | 0x4080
                    | 0x4084
                    | 0x4094
                    | 0x0039
                    | 0x404a
                    | 0x004a
                    | 0x408b
                    | 0x409b
                    | 0x40ab
                    | 0x40cb
                    | 0x40db
                    | 0x40eb
                    | 0x4081
                    | 0x4085
                    | 0x4091
                    | 0x4095
            )
            || c == 0x005b
            || c == 0x0068
            || c & 0xfe00 == 0x8600;
        if !recognized {
            return false;
        }
        self.instructions += 1;
        self.cycles += if branch { 3 } else { 1 };
        // Manual 3.7.3: neither do RESBANK, DIVU and DIVS run in a delay slot.
        let no_slot = branch || len == 4 || c == 0x005b || matches!(c & 0xf0ff, 0x4084 | 0x4094);
        if let Some(target) = target
            && no_slot
        {
            self.raise(bus, vector::SLOT_ILLEGAL, target);
            return true;
        }
        if c & 0xf00e == 0 {
            let imm = (((c as u32 >> 4) & 15) << 16) | u32::from(bus.fetch16(pc.wrapping_add(2)));
            let signed = ((imm << 12) as i32 >> 12) as u32;
            self.r[n] = if c & 1 == 0 { signed } else { signed << 8 };
        } else if c & 0xf00f == 0x3001 {
            let second = bus.fetch16(pc.wrapping_add(2));
            let op = second >> 12;
            let disp = u32::from(second & 0xfff);
            let size = match op {
                0 | 4 | 8 => 1,
                1 | 5 | 9 => 2,
                2 | 3 | 6 | 7 => 4,
                _ => 0,
            };
            if size == 0 {
                self.raise(bus, vector::GENERAL_ILLEGAL, pc);
                return true;
            }
            let load = op >= 4;
            let base = if load { self.r[m] } else { self.r[n] };
            let addr = base.wrapping_add(disp * size);
            match op {
                0 => self.wr8(bus, addr, self.r[m]),
                1 => self.wr16(bus, addr, self.r[m]),
                2 => self.wr32(bus, addr, self.r[m]),
                3 => self.wr32(bus, addr, self.fr[m]),
                4 => self.r[n] = self.rd8(bus, addr) as i8 as i32 as u32,
                5 => self.r[n] = self.rd16(bus, addr) as i16 as i32 as u32,
                6 => self.r[n] = self.rd32(bus, addr),
                7 => self.fr[n] = self.rd32(bus, addr),
                8 => self.r[n] = u32::from(self.rd8(bus, addr)),
                9 => self.r[n] = u32::from(self.rd16(bus, addr)),
                _ => unreachable!(),
            }
        } else if c & 0xf08f == 0x3009 {
            let second = bus.fetch16(pc.wrapping_add(2));
            let op = second >> 12;
            let addr = self.r[n].wrapping_add(u32::from(second & 0xfff));
            let bit = (c >> 4) & 7;
            let mask = 1u32 << bit;
            let value = u32::from(self.rd8(bus, addr));
            let b = value & mask != 0;
            let t = self.t() != 0;
            match op {
                0 => self.wr8(bus, addr, value & !mask),
                1 => self.wr8(bus, addr, value | mask),
                2 => self.wr8(bus, addr, (value & !mask) | (u32::from(t) << bit)),
                3 => self.set_t(b),
                4 => self.set_t(t && b),
                5 => self.set_t(t || b),
                6 => self.set_t(t ^ b),
                11 => self.set_t(!b),
                12 => self.set_t(t && !b),
                13 => self.set_t(t || !b),
                _ => {
                    self.raise(bus, vector::GENERAL_ILLEGAL, pc);
                    return true;
                }
            }
        } else if c == 0x005b {
            if self.sr & SR_BO != 0 {
                let mut sp = self.r[15];
                let mut pop = || {
                    let v = self.rd32(bus, sp);
                    sp = sp.wrapping_add(4);
                    v
                };
                let regs: [u32; 19] = std::array::from_fn(|_| pop());
                self.r[..15].copy_from_slice(&regs[..15]);
                [self.pr, self.gbr, self.mach, self.macl] =
                    [regs[15], regs[16], regs[17], regs[18]];
                self.r[15] = sp;
            } else if let Some(bank) = self.banks.pop() {
                self.r[..15].copy_from_slice(&bank[..15]);
                self.gbr = bank[15];
                self.mach = bank[16];
                self.macl = bank[17];
                self.pr = bank[18];
            } else {
                self.raise(bus, 16, pc);
                return true;
            }
        } else if c == 0x006b {
            next = self.pr;
        } else if c & 0xf0ff == 0x007b {
            self.r[0] = self.r[n];
            next = self.pr;
        } else if c & 0xf0ff == 0x404b {
            next = self.r[n];
            self.pr = pc.wrapping_add(2);
        } else if c & 0xff00 == 0x8300 {
            next = self.rd32(bus, self.tbr.wrapping_add(u32::from(c & 255) * 4));
            self.pr = pc.wrapping_add(2);
        } else if c & 0xf00f == 0x400c || c & 0xf00f == 0x400d {
            let count = self.r[m];
            let value = self.r[n];
            self.r[n] = if count as i32 >= 0 {
                value << (count & 31)
            } else if count & 31 == 0 {
                if c & 15 == 12 {
                    ((value as i32) >> 31) as u32
                } else {
                    0
                }
            } else if c & 15 == 12 {
                ((value as i32) >> ((count.wrapping_neg()) & 31)) as u32
            } else {
                value >> ((count.wrapping_neg()) & 31)
            };
        } else if c & 0xff00 == 0x8600 || c & 0xff00 == 0x8700 {
            let reg = ((c >> 4) & 15) as usize;
            let mask = 1 << (c & 7);
            match c & 0xff08 {
                0x8600 => self.r[reg] &= !mask,
                0x8608 => self.r[reg] |= mask,
                0x8700 => self.r[reg] = (self.r[reg] & !mask) | (self.t() << (c & 7)),
                _ => self.set_t(self.r[reg] & mask != 0),
            }
        } else {
            match c & 0xf0ff {
                0x40f0 | 0x40f1 => {
                    if c & 1 == 0 {
                        self.r[15] = self.r[15].wrapping_sub(4);
                        self.wr32(bus, self.r[15], self.pr);
                        for k in (n..15).rev() {
                            self.r[15] = self.r[15].wrapping_sub(4);
                            self.wr32(bus, self.r[15], self.r[k]);
                        }
                    } else {
                        for k in (0..=n).rev() {
                            let value = if k == 15 { self.pr } else { self.r[k] };
                            self.r[15] = self.r[15].wrapping_sub(4);
                            self.wr32(bus, self.r[15], value);
                        }
                    }
                }
                0x40f4 | 0x40f5 => {
                    if c & 1 == 0 {
                        for k in n..15 {
                            self.r[k] = self.rd32(bus, self.r[15]);
                            self.r[15] = self.r[15].wrapping_add(4);
                        }
                        self.pr = self.rd32(bus, self.r[15]);
                        self.r[15] = self.r[15].wrapping_add(4);
                    } else {
                        for k in 0..=n {
                            let value = self.rd32(bus, self.r[15]);
                            self.r[15] = self.r[15].wrapping_add(4);
                            if k == 15 {
                                self.pr = value;
                            } else {
                                self.r[k] = value;
                            }
                        }
                    }
                }
                0x408b | 0x409b | 0x40ab => {
                    let size = match c & 0xff {
                        0x8b => 1,
                        0x9b => 2,
                        _ => 4,
                    };
                    let addr = self.r[n];
                    let value = self.r[0];
                    match size {
                        1 => self.wr8(bus, addr, value),
                        2 => self.wr16(bus, addr, value),
                        _ => self.wr32(bus, addr, value),
                    }
                    self.r[n] = addr.wrapping_add(size);
                }
                0x40cb | 0x40db | 0x40eb => {
                    let size = match c & 0xff {
                        0xcb => 1,
                        0xdb => 2,
                        _ => 4,
                    };
                    let addr = self.r[n].wrapping_sub(size);
                    self.r[n] = addr;
                    self.r[0] = match size {
                        1 => self.rd8(bus, addr) as i8 as i32 as u32,
                        2 => self.rd16(bus, addr) as i16 as i32 as u32,
                        _ => self.rd32(bus, addr),
                    };
                }
                0x4081 | 0x4085 => {
                    let limit = if c & 0xff == 0x81 { 255 } else { 65535 };
                    if self.r[n] > limit {
                        self.r[n] = limit;
                        self.sr |= SR_CS;
                    }
                }
                0x4091 | 0x4095 => {
                    let (lo, hi) = if c & 0xff == 0x91 {
                        (-128, 127)
                    } else {
                        (-32768, 32767)
                    };
                    let value = self.r[n] as i32;
                    let clipped = value.clamp(lo, hi);
                    if value != clipped {
                        self.r[n] = clipped as u32;
                        self.sr |= SR_CS;
                    }
                }
                0x4080 => self.r[n] = self.r[n].wrapping_mul(self.r[0]),
                0x4084 | 0x4094 => {
                    let denominator = self.r[0];
                    if denominator == 0 {
                        self.raise(bus, 17, pc);
                        return true;
                    }
                    if c & 0xff == 0x94 {
                        if self.r[n] == 0x80000000 && denominator == u32::MAX {
                            self.raise(bus, 18, pc);
                            return true;
                        }
                        self.r[n] = ((self.r[n] as i32) / (denominator as i32)) as u32;
                    } else {
                        self.r[n] /= denominator;
                    }
                    self.cycles += 33;
                }
                0x0039 => self.r[n] = self.t() ^ 1,
                0x404a => {
                    self.tbr = self.r[n];
                    self.irq_block = true;
                }
                0x004a => {
                    self.r[n] = self.tbr;
                    self.irq_block = true;
                }
                _ if c == 0x0068 => self.set_t(self.t() == 0),
                _ => unreachable!(),
            }
        }
        self.pc = next;
        if self.addr_error {
            self.addr_error = false;
            self.raise(bus, vector::CPU_ADDRESS_ERROR, next);
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use crate::{
        Architecture, Bus,
        testing::{CODE, STACK, machine},
    };
    #[test]
    fn immediate_width_sign_and_legacy_rejection() {
        let (mut c, mut b) = machine(&[0x0180, 0xf500, 0x0009]);
        c.architecture = Architecture::Sh2a;
        c.step(&mut b);
        assert_eq!(c.r[1], 0xfff8f500);
        assert_eq!(c.pc, CODE + 4);
        assert_eq!(c.instructions, 1);
        let (mut c, mut b) = machine(&[0x0180, 0xf500]);
        c.step(&mut b);
        assert_eq!(c.last_exception, Some(4));
    }
    #[test]
    fn multi_register_stack_roundtrip_includes_pr() {
        let (mut c, mut b) = machine(&[0x48f0, 0x48f4]);
        c.architecture = Architecture::Sh2a;
        for (k, r) in (8..).zip(&mut c.r[8..15]) {
            *r = k * 111;
        }
        c.pr = 0xabcdef00;
        let saved = c.r;
        c.step(&mut b);
        assert_eq!(c.r[15], STACK - 32);
        assert_eq!(b.read32(STACK - 4), c.pr);
        c.r[8..15].fill(0);
        c.pr = 0;
        c.step(&mut b);
        assert_eq!(c.r, saved);
        assert_eq!(c.pr, 0xabcdef00);
    }
    #[test]
    fn no_delay_call_and_return_and_variable_slot_rejection() {
        let (mut c, mut b) = machine(&[0x424b, 0xe001, 0xe002, 0x006b]);
        c.architecture = Architecture::Sh2a;
        c.r[2] = CODE + 6;
        c.step(&mut b);
        assert_eq!(c.pc, CODE + 6);
        assert_eq!(c.pr, CODE + 2);
        c.step(&mut b);
        assert_eq!(c.pc, CODE + 2);
        let (mut c, mut b) = machine(&[0xa001, 0x0100, 0x1234]);
        c.architecture = Architecture::Sh2a;
        c.step(&mut b);
        assert_eq!(c.last_exception, Some(6));
    }
    #[test]
    fn zero_and_large_negative_shifts_are_defined() {
        let (mut c, mut b) = machine(&[0x412c, 0x412d, 0x412c]);
        c.architecture = Architecture::Sh2a;
        c.r[1] = 1;
        c.r[2] = 0;
        c.step(&mut b);
        assert_eq!(c.r[1], 1);
        c.r[2] = 0xffffffe0;
        c.step(&mut b);
        assert_eq!(c.r[1], 0);
        c.r[1] = 0x80000000;
        c.step(&mut b);
        assert_eq!(c.r[1], u32::MAX);
    }
    #[test]
    fn unsigned_displacement_load_and_long_pc() {
        let (mut c, mut b) = machine(&[0x3121, 0x8003, 0x3321, 0x9002]);
        c.architecture = Architecture::Sh2a;
        c.r[2] = 0x200;
        b.write8(0x203, 0xf2);
        b.write16(0x204, 0xf123);
        c.step(&mut b);
        assert_eq!(c.r[1], 0xf2);
        c.step(&mut b);
        assert_eq!(c.r[3], 0xf123);
        assert_eq!(c.pc, CODE + 8);
    }

    fn sh2a(code: &[u16]) -> (crate::Cpu, crate::testing::Flat) {
        let (mut c, b) = machine(code);
        c.architecture = Architecture::Sh2a;
        (c, b)
    }

    #[test]
    fn register_banks_restore_last_in_first_out_and_underflow_raises() {
        let (mut c, mut b) = sh2a(&[0x005b, 0x005b, 0x005b]); // RESBANK x3
        for (r3, pr) in [(1, 0x10), (2, 0x20)] {
            (c.r[3], c.pr, c.gbr, c.mach, c.macl) = (r3, pr, pr + 1, pr + 2, pr + 3);
            assert!(c.save_interrupt_bank(64));
        }
        c.r[3] = 99;
        for (r3, pr) in [(2, 0x20), (1, 0x10)] {
            c.step(&mut b);
            assert_eq!(
                (c.r[3], c.pr, c.gbr, c.mach, c.macl),
                (r3, pr, pr + 1, pr + 2, pr + 3)
            );
            assert_eq!(c.r[15], STACK, "R15 is not banked");
        }
        c.step(&mut b);
        assert_eq!(c.last_exception, Some(16), "bank underflow");
        c.banks.clear();
        for _ in 0..15 {
            assert!(c.save_interrupt_bank(64));
        }
        assert!(!c.save_interrupt_bank(64), "15 banks");
    }

    #[test]
    fn a_16_bit_extension_runs_in_a_delay_slot() {
        let (mut c, mut b) = sh2a(&[0xa002, 0x4180]); // BRA +4; MULR R0,R1
        (c.r[0], c.r[1]) = (6, 7);
        c.step(&mut b);
        assert_eq!((c.r[1], c.pc, c.instructions), (42, CODE + 8, 2));
        // A branch extension there is a slot illegal instruction.
        let (mut c, mut b) = sh2a(&[0xa002, 0x006b]); // BRA; RTS/N
        c.step(&mut b);
        assert_eq!(c.last_exception, Some(6));
    }

    #[test]
    fn resbank_and_divisions_are_illegal_in_a_delay_slot() {
        // Manual 3.7.3; the saved PC is the branch's target.
        for code in [0x005b, 0x4184, 0x4194] {
            let (mut c, mut b) = sh2a(&[0xa002, code]); // BRA +4
            (c.r[0], c.r[1]) = (3, 9);
            assert!(c.save_interrupt_bank(64));
            c.step(&mut b);
            assert_eq!(c.last_exception, Some(6), "{code:04x}");
            assert_eq!(b.read32(STACK - 8), CODE + 8);
            assert_eq!((c.r[1], c.banks.len()), (9, 1), "not executed");
        }
    }

    #[test]
    fn cs_and_bo_survive_an_exception_and_ldc() {
        // RTE; NOP; LDC R1,SR; LDC.L @R2+,SR
        let code = [0x002b, 0x0009, 0x410e, 0x4207];
        for (architecture, kept) in [(Architecture::Sh2a, 0x63f3), (Architecture::Sh2e, 0x03f3)] {
            let (mut c, mut b) = machine(&code);
            c.architecture = architecture;
            c.r[15] = STACK - 8;
            b.write32(STACK - 8, CODE + 4);
            b.write32(STACK - 4, u32::MAX);
            c.step(&mut b);
            assert_eq!((c.sr, c.pc), (kept, CODE + 4), "RTE");
            (c.sr, c.r[1], c.r[2]) = (0, u32::MAX, STACK - 4);
            c.step(&mut b);
            assert_eq!(c.sr, kept, "LDC");
            c.sr = 0;
            c.step(&mut b);
            assert_eq!(c.sr, kept, "LDC.L");
        }
    }

    #[test]
    fn resbank_takes_the_registers_from_the_stack_after_an_overflow() {
        let (mut c, mut b) = sh2a(&[0x005b]);
        assert!(c.save_interrupt_bank(64));
        c.sr |= crate::cpu::SR_BO;
        c.r[15] = STACK - 19 * 4;
        for k in 0..19 {
            b.write32(STACK - 19 * 4 + 4 * k, 100 + k);
        }
        c.step(&mut b);
        assert!(c.r[..15].iter().copied().eq(100..115));
        // Manual 6.3.30: then PR, GBR, MACH and MACL.
        assert_eq!((c.pr, c.gbr, c.mach, c.macl), (115, 116, 117, 118));
        assert_eq!((c.r[15], c.banks.len()), (STACK, 1), "the banks stay");
        assert_ne!(c.sr & crate::cpu::SR_BO, 0, "only RTE and LDC change BO");
    }

    #[test]
    fn division_and_its_exceptions() {
        let (mut c, mut b) = sh2a(&[0x4184, 0x4294]); // DIVU R0,R1; DIVS R0,R2
        (c.r[0], c.r[1], c.r[2]) = (3, 0xffff_ffff, -10i32 as u32);
        c.step(&mut b);
        c.step(&mut b);
        assert_eq!((c.r[1], c.r[2]), (0x5555_5555, -3i32 as u32));
        let (mut c, mut b) = sh2a(&[0x4184]);
        c.step(&mut b);
        assert_eq!(c.last_exception, Some(17), "by zero");
        let (mut c, mut b) = sh2a(&[0x4194]);
        (c.r[0], c.r[1]) = (u32::MAX, 0x8000_0000);
        c.step(&mut b);
        assert_eq!(c.last_exception, Some(18), "overflow");
    }

    #[test]
    fn bit_operations_on_memory_and_registers() {
        // BSET.B #3,@(5,R1); BLD.B; BCLR.B; BLDNOT.B
        let (mut c, mut b) = sh2a(&[
            0x3139, 0x1005, 0x3139, 0x3005, 0x3139, 0x0005, 0x3139, 0xb005,
        ]);
        c.r[1] = 0x200;
        c.step(&mut b);
        assert_eq!(b.read8(0x205), 8);
        c.step(&mut b);
        assert_eq!(c.sr & 1, 1);
        c.step(&mut b);
        assert_eq!(b.read8(0x205), 0);
        c.sr &= !1;
        c.step(&mut b);
        assert_eq!(c.sr & 1, 1, "the bit is clear");
        // BSET #2,R4; BLD #2,R4; BCLR #2,R4; BST #1,R4; NOTT; MOVRT R5
        let (mut c, mut b) = sh2a(&[0x864a, 0x874a, 0x8642, 0x8741, 0x0068, 0x0539]);
        for (r4, t) in [(4, 0), (4, 1), (0, 1), (2, 1), (2, 0)] {
            c.step(&mut b);
            assert_eq!((c.r[4], c.sr & 1), (r4, t));
        }
        c.step(&mut b);
        assert_eq!(c.r[5], 1);
    }

    #[test]
    fn clips_saturate_and_set_cs_only_when_they_change_the_value() {
        // CLIPS.B R1; CLIPS.W R2; CLIPU.B R3; CLIPU.W R4
        let (mut c, mut b) = sh2a(&[0x4191, 0x4295, 0x4381, 0x4485]);
        (c.r[1], c.r[2], c.r[3], c.r[4]) = (100, -40000i32 as u32, 256, 65535);
        for (r, value, clipped) in [
            (1, 100, false),
            (2, -32768i32 as u32, true),
            (3, 255, true),
            (4, 65535, false),
        ] {
            c.sr &= !(1 << 13);
            c.step(&mut b);
            assert_eq!((c.r[r], c.sr >> 13 & 1 == 1), (value, clipped), "R{r}");
        }
    }

    #[test]
    fn table_calls_and_stepping_moves() {
        // JSR/N @@(2,TBR)
        let (mut c, mut b) = sh2a(&[0x8302]);
        c.tbr = 0x200;
        b.write32(0x208, CODE + 0x40);
        c.step(&mut b);
        assert_eq!((c.pc, c.pr), (CODE + 0x40, CODE + 2));
        // MOV.W R0,@R1+; MOV.W @-R1,R0
        let (mut c, mut b) = sh2a(&[0x419b, 0x41db]);
        (c.r[0], c.r[1]) = (0x1234_8001, 0x200);
        c.step(&mut b);
        assert_eq!((c.r[1], b.read16(0x200)), (0x202, 0x8001));
        c.step(&mut b);
        assert_eq!((c.r[1], c.r[0]), (0x200, 0xffff_8001), "sign extended");
    }
}
