//! SH-2A extensions outside the FPU ([`crate::sh2a_fpu`]), for a [`Cpu`] whose architecture is `Sh2a`.
//!
//! Reference: Renesas REJ09B0051-0300, section 6.3. The SH-2E decode table
//! ([`crate::decode`]) remains unchanged: a code [`decode`] does not know goes on to it.
//! A code neither knows raises illegal instruction.
use crate::decode::{Op, m, n};
use crate::{Bus, Cpu, SR_BO, SR_CS, vector};

/// Register banks for interrupts.
pub const BANKS: usize = 15;
/// General registers in a bank: R0 to R14.
pub const BANKED_REGS: usize = 15;
/// The register that is the stack pointer. MOVML and MOVMU transfer PR in its place.
const SP: usize = 15;

/// The registers an interrupt saves in a bank, and RESBANK restores. R15 is not one.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[allow(missing_docs)] // the registers' own names
pub struct Bank {
    pub r: [u32; BANKED_REGS],
    pub gbr: u32,
    pub mach: u32,
    pub macl: u32,
    pub pr: u32,
    /// Vector table address offset of the interrupt. RESBANK does not restore it.
    pub vto: u32,
}

impl Bank {
    /// The register at an entry number of LDBANK and STBANK (manual figure 7.4).
    fn entry(&mut self, number: usize) -> Option<&mut u32> {
        Some(match number {
            0..BANKED_REGS => &mut self.r[number],
            15 => &mut self.mach,
            16 => &mut self.vto,
            17 => &mut self.pr,
            18 => &mut self.gbr,
            19 => &mut self.macl,
            _ => return None,
        })
    }
}

/// One instruction the SH-2A adds, without its operands (those stay in the code bits).
#[allow(missing_docs)] // variant names follow the manual's mnemonics
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sh2aOp {
    // Data transfer. MOVML takes R0..Rn, MOVMU Rn..R14; both put PR in R15's place.
    Movi20,
    Movi20s,
    /// The moves with a 12-bit displacement; the second halfword says which.
    MovDisp12,
    MovBStoreInc,
    MovWStoreInc,
    MovLStoreInc,
    MovBLoadDec,
    MovWLoadDec,
    MovLLoadDec,
    MovmlStore,
    MovmlLoad,
    MovmuStore,
    MovmuLoad,
    Movrt,
    /// Does nothing here: there is no cache.
    Pref,
    // Arithmetic and shifts
    ClipsB,
    ClipsW,
    ClipuB,
    ClipuW,
    Divs,
    Divu,
    Mulr,
    Shad,
    Shld,
    // Bit manipulation
    Bclr,
    Bset,
    Bst,
    Bld,
    /// The bit operations on a byte in memory; the second halfword says which.
    BitMem,
    // Branches without a delay slot
    JsrN,
    JsrNTbr,
    RtsN,
    RtvN,
    // System control
    LdcTbr,
    StcTbr,
    Nott,
    Resbank,
    Ldbank,
    Stbank,
}

impl Sh2aOp {
    /// Two halfwords long instead of one.
    const fn is_long(self) -> bool {
        matches!(
            self,
            Self::Movi20 | Self::Movi20s | Self::MovDisp12 | Self::BitMem
        )
    }

    /// Length of the instruction in bytes.
    pub const fn byte_len(self) -> u32 {
        if self.is_long() { 4 } else { 2 }
    }

    /// Not allowed in a delay slot (manual 3.7.3).
    const fn illegal_in_slot(self) -> bool {
        self.is_long()
            || matches!(
                self,
                Self::JsrN
                    | Self::JsrNTbr
                    | Self::RtsN
                    | Self::RtvN
                    | Self::Resbank
                    | Self::Divs
                    | Self::Divu
            )
    }
}

/// Decodes the first halfword; `None` for a code that is not an SH-2A extension.
pub const fn decode(code: u16) -> Option<Sh2aOp> {
    use Sh2aOp::*;
    // From the most operand bits to none.
    Some(match code & 0xFF00 {
        0x8300 => JsrNTbr,
        0x8600 | 0x8700 => match code & 0xFF08 {
            0x8600 => Bclr,
            0x8608 => Bset,
            0x8700 => Bst,
            _ => Bld,
        },
        _ => match code & 0xF00F {
            0x0000 => Movi20,
            0x0001 => Movi20s,
            0x3001 => MovDisp12,
            // Bit 7 is fixed; the bit number is in 6..4.
            0x3009 if code & 0x0080 == 0 => BitMem,
            0x400C => Shad,
            0x400D => Shld,
            _ => match code & 0xF0FF {
                0x0039 => Movrt,
                0x004A => StcTbr,
                0x007B => RtvN,
                0x0083 => Pref,
                0x404A => LdcTbr,
                0x404B => JsrN,
                0x4080 => Mulr,
                0x4081 => ClipuB,
                0x4084 => Divu,
                0x4085 => ClipuW,
                0x408B => MovBStoreInc,
                0x4091 => ClipsB,
                0x4094 => Divs,
                0x4095 => ClipsW,
                0x409B => MovWStoreInc,
                0x40AB => MovLStoreInc,
                0x40CB => MovBLoadDec,
                0x40DB => MovWLoadDec,
                0x40E1 => Stbank,
                0x40E5 => Ldbank,
                0x40EB => MovLLoadDec,
                0x40F0 => MovmuStore,
                0x40F1 => MovmlStore,
                0x40F4 => MovmuLoad,
                0x40F5 => MovmlLoad,
                _ => match code {
                    0x005B => Resbank,
                    0x0068 => Nott,
                    0x006B => RtsN,
                    _ => return None,
                },
            },
        },
    })
}

/// Minimum execution cycles of the extensions, from tables 2.12 to 2.20 of the SH72531
/// hardware manual, R01UH0267EJ0300 (no wait states, no contention). MOVML and MOVMU take
/// "1 to 16" there: read here as one for each register, counted where they are executed.
const fn base_cycles(op: Sh2aOp) -> u64 {
    use Sh2aOp::*;
    match op {
        Mulr => 2,
        BitMem => 3,
        JsrN | RtsN | RtvN => 3,
        JsrNTbr => 5,
        Ldbank => 6,
        Stbank => 7,
        Resbank => 9,
        Divu => 34,
        Divs => 36,
        MovmlStore | MovmlLoad | MovmuStore | MovmuLoad => 0,
        _ => 1,
    }
}

/// The same for an instruction both architectures have, from the same tables: only some
/// differ from the SH-2E's.
pub(crate) const fn shared_cycles(op: Op) -> u64 {
    match op {
        Op::LdcLGbr | Op::LdcLVbr | Op::StcLGbr | Op::StcLVbr => 1,
        Op::StcSr => 2,
        Op::LdcSr | Op::TasB => 3,
        Op::MacL => 4,
        Op::LdcLSr | Op::Sleep | Op::Trapa => 5,
        Op::Rte => 6,
        Op::Fdiv => 10,
        _ => crate::exec::base_cycles(op),
    }
}

/// SHAD and SHLD: left by a positive count. A negative one shifts right by its two's
/// complement in the low five bits, where 0 stands for 32: only the sign is left, or
/// nothing.
fn shift(value: u32, count: u32, arithmetic: bool) -> u32 {
    if count as i32 >= 0 {
        return value << (count & 31);
    }
    let right = 32 - (count & 31);
    if arithmetic {
        ((value as i32) >> right.min(31)) as u32
    } else {
        value.checked_shr(right).unwrap_or(0)
    }
}

impl Cpu {
    /// Save the registers banked by an SH-2A interrupt. Returns false if full.
    pub fn save_interrupt_bank(&mut self, vector: u32) -> bool {
        let Some(bank) = self.banks.get_mut(self.bank_number) else {
            return false;
        };
        let mut r = [0; BANKED_REGS];
        r.copy_from_slice(&self.r[..BANKED_REGS]);
        *bank = Bank {
            r,
            gbr: self.gbr,
            mach: self.mach,
            macl: self.macl,
            pr: self.pr,
            vto: vector * 4,
        };
        self.bank_number += 1;
        true
    }

    /// The register LDBANK and STBANK mean by `address`: the bank in bits 15..7, the entry
    /// in 6..2 (manual 7.4.2). `None` if there is no such bank or entry. The manual does
    /// not say what happens then: here LDBANK reads 0 and STBANK writes nothing.
    fn bank_entry(&mut self, address: u32) -> Option<&mut u32> {
        let bank = self.banks.get_mut((address >> 7 & 0x1FF) as usize)?;
        bank.entry((address >> 2 & 0x1F) as usize)
    }

    /// Execute an extension, if recognized; `target` is present in a delay slot.
    pub(crate) fn step_sh2a<B: Bus>(&mut self, bus: &mut B, pc: u32, target: Option<u32>) -> bool {
        use Sh2aOp::*;
        let code = bus.fetch16(pc);
        if code >> 12 == 0xF {
            self.step_sh2a_fpu(bus, code, pc, target);
            return true;
        }
        let Some(op) = decode(code) else {
            return false;
        };
        self.instructions += 1;
        self.cycles += base_cycles(op);
        if let Some(target) = target
            && op.illegal_in_slot()
        {
            self.raise(bus, vector::SLOT_ILLEGAL, target);
            return true;
        }
        let after = pc.wrapping_add(op.byte_len());
        let mut next = target.unwrap_or(after);
        // Register fields: Rn in bits 11..8, Rm in bits 7..4.
        let (n, m) = (n(code), m(code));
        match op {
            Movi20 | Movi20s => {
                // Bits 19..16 are in the first halfword, the rest in the second.
                let imm = ((m as u32) << 16) | u32::from(bus.fetch16(pc.wrapping_add(2)));
                let signed = ((imm << 12) as i32 >> 12) as u32;
                self.r[n] = if op == Movi20 { signed } else { signed << 8 };
            }
            MovDisp12 => {
                let second = bus.fetch16(pc.wrapping_add(2));
                if !self.mov_disp12(bus, n, m, second) {
                    self.raise(bus, vector::GENERAL_ILLEGAL, pc);
                    return true;
                }
            }
            BitMem => {
                let second = bus.fetch16(pc.wrapping_add(2));
                if !self.bit_mem(bus, n, m as u32, second) {
                    self.raise(bus, vector::GENERAL_ILLEGAL, pc);
                    return true;
                }
            }
            MovBStoreInc => {
                self.wr8(bus, self.r[n], self.r[0]);
                self.r[n] = self.r[n].wrapping_add(1);
            }
            MovWStoreInc => {
                self.wr16(bus, self.r[n], self.r[0]);
                self.r[n] = self.r[n].wrapping_add(2);
            }
            MovLStoreInc => {
                self.wr32(bus, self.r[n], self.r[0]);
                self.r[n] = self.r[n].wrapping_add(4);
            }
            // The register steps first: with R0 as the pointer, the value read stays.
            MovBLoadDec => {
                self.r[n] = self.r[n].wrapping_sub(1);
                self.r[0] = self.rd8(bus, self.r[n]) as i8 as i32 as u32;
            }
            MovWLoadDec => {
                self.r[n] = self.r[n].wrapping_sub(2);
                self.r[0] = self.rd16(bus, self.r[n]) as i16 as i32 as u32;
            }
            MovLLoadDec => {
                self.r[n] = self.r[n].wrapping_sub(4);
                self.r[0] = self.rd32(bus, self.r[n]);
            }
            MovmlStore => self.push_registers(bus, 0, n),
            MovmlLoad => self.pop_registers(bus, 0, n),
            MovmuStore => self.push_registers(bus, n, SP),
            MovmuLoad => self.pop_registers(bus, n, SP),
            Movrt => self.r[n] = self.t() ^ 1,
            Pref => {}
            ClipsB => self.clip_signed(n, i8::MIN.into(), i8::MAX.into()),
            ClipsW => self.clip_signed(n, i16::MIN.into(), i16::MAX.into()),
            ClipuB => self.clip_unsigned(n, u8::MAX.into()),
            ClipuW => self.clip_unsigned(n, u16::MAX.into()),
            Divs | Divu => {
                let (a, b) = (self.r[n], self.r[0]);
                if b == 0 {
                    self.raise(bus, vector::DIVIDE_BY_ZERO, pc);
                    return true;
                }
                self.r[n] = if op == Divu {
                    a / b
                } else if let Some(q) = (a as i32).checked_div(b as i32) {
                    q as u32
                } else {
                    // H'80000000 / -1 does not fit.
                    self.raise(bus, vector::DIVIDE_OVERFLOW, pc);
                    return true;
                };
            }
            Mulr => self.r[n] = self.r[n].wrapping_mul(self.r[0]),
            Shad | Shld => self.r[n] = shift(self.r[n], self.r[m], op == Shad),
            // On a register: Rn is in bits 7..4 here, the bit number in 2..0.
            Bclr => self.r[m] &= !(1 << (code & 7)),
            Bset => self.r[m] |= 1 << (code & 7),
            Bst => {
                let bit = code & 7;
                self.r[m] = (self.r[m] & !(1 << bit)) | (self.t() << bit);
            }
            Bld => self.set_t(self.r[m] >> (code & 7) & 1 != 0),
            JsrN => {
                next = self.r[n];
                self.pr = after;
            }
            JsrNTbr => {
                // The low byte is the entry in the table at TBR.
                next = self.rd32(bus, self.tbr.wrapping_add(u32::from(code & 0xFF) * 4));
                self.pr = after;
            }
            RtsN => next = self.pr,
            RtvN => {
                self.r[0] = self.r[n];
                next = self.pr;
            }
            LdcTbr => self.tbr = self.r[n],
            StcTbr => self.r[n] = self.tbr,
            Nott => self.set_t(self.t() == 0),
            // After an overflow the registers are on the stack (manual 6.3.30).
            Resbank if self.sr & SR_BO != 0 => {
                // 19 in all.
                self.cycles += 10;
                for k in 0..BANKED_REGS {
                    self.r[k] = self.pop(bus, SP);
                }
                self.pr = self.pop(bus, SP);
                self.gbr = self.pop(bus, SP);
                self.mach = self.pop(bus, SP);
                self.macl = self.pop(bus, SP);
            }
            Resbank => {
                if self.bank_number == 0 {
                    self.raise(bus, vector::BANK_UNDERFLOW, pc);
                    return true;
                }
                self.bank_number -= 1;
                let bank = self.banks[self.bank_number];
                self.r[..BANKED_REGS].copy_from_slice(&bank.r);
                self.gbr = bank.gbr;
                self.mach = bank.mach;
                self.macl = bank.macl;
                self.pr = bank.pr;
            }
            Ldbank => self.r[0] = self.bank_entry(self.r[n]).map_or(0, |entry| *entry),
            Stbank => {
                let value = self.r[0];
                if let Some(entry) = self.bank_entry(self.r[n]) {
                    *entry = value;
                }
            }
        }
        self.pc = next;
        if self.addr_error {
            self.addr_error = false;
            self.raise(bus, vector::CPU_ADDRESS_ERROR, next);
        }
        true
    }

    /// The moves whose second halfword holds the operation in bits 15..12 and a
    /// displacement in 11..0, in units of the operand's size. False if there is no such
    /// operation.
    fn mov_disp12<B: Bus>(&mut self, bus: &mut B, n: usize, m: usize, second: u16) -> bool {
        let disp = u32::from(second & 0x0FFF);
        let (rn, rm) = (self.r[n], self.r[m]);
        let at = |base: u32, size: u32| base.wrapping_add(disp * size);
        let size = self.fmov_size();
        match second >> 12 {
            // MOV.B, MOV.W, MOV.L Rm and FMOV FRm or DRm to @(disp12,Rn)
            0x0 => self.wr8(bus, at(rn, 1), rm),
            0x1 => self.wr16(bus, at(rn, 2), rm),
            0x2 => self.wr32(bus, at(rn, 4), rm),
            0x3 if self.fmov_register(m) => {
                self.cycles += u64::from(size / 4 - 1);
                self.fmov_store(bus, at(rn, size), m);
            }
            // MOV.B, MOV.W, MOV.L and FMOV from @(disp12,Rm), sign extended
            0x4 => self.r[n] = self.rd8(bus, at(rm, 1)) as i8 as i32 as u32,
            0x5 => self.r[n] = self.rd16(bus, at(rm, 2)) as i16 as i32 as u32,
            0x6 => self.r[n] = self.rd32(bus, at(rm, 4)),
            0x7 if self.fmov_register(n) => {
                self.cycles += u64::from(size / 4 - 1);
                self.fmov_load(bus, n, at(rm, size));
            }
            // MOVU.B, MOVU.W: zero extended
            0x8 => self.r[n] = u32::from(self.rd8(bus, at(rm, 1))),
            0x9 => self.r[n] = u32::from(self.rd16(bus, at(rm, 2))),
            _ => return false,
        }
        true
    }

    /// The operations on bit `bit` of the byte at @(disp12,Rn): the second halfword holds
    /// the operation in bits 15..12 and the displacement in 11..0. False if there is no
    /// such operation.
    fn bit_mem<B: Bus>(&mut self, bus: &mut B, n: usize, bit: u32, second: u16) -> bool {
        let addr = self.r[n].wrapping_add(u32::from(second & 0x0FFF));
        let value = u32::from(self.rd8(bus, addr));
        let mask = 1 << bit;
        let (b, t) = (value & mask != 0, self.t() != 0);
        match second >> 12 {
            0x0 => self.wr8(bus, addr, value & !mask), // BCLR.B
            0x1 => self.wr8(bus, addr, value | mask),  // BSET.B
            0x2 => self.wr8(bus, addr, (value & !mask) | (u32::from(t) << bit)), // BST.B
            0x3 => self.set_t(b),                      // BLD.B
            0x4 => self.set_t(t && b),                 // BAND.B
            0x5 => self.set_t(t || b),                 // BOR.B
            0x6 => self.set_t(t ^ b),                  // BXOR.B
            0xB => self.set_t(!b),                     // BLDNOT.B
            0xC => self.set_t(t && !b),                // BANDNOT.B
            0xD => self.set_t(t || !b),                // BORNOT.B
            _ => return false,
        }
        true
    }

    /// Pushes registers `last` down to `first`, with PR in R15's place.
    fn push_registers<B: Bus>(&mut self, bus: &mut B, first: usize, last: usize) {
        for k in (first..=last).rev() {
            let value = if k == SP { self.pr } else { self.r[k] };
            self.cycles += 1;
            self.r[SP] = self.r[SP].wrapping_sub(4);
            self.wr32(bus, self.r[SP], value);
        }
    }

    /// Pops registers `first` up to `last`, with PR in R15's place.
    fn pop_registers<B: Bus>(&mut self, bus: &mut B, first: usize, last: usize) {
        for k in first..=last {
            self.cycles += 1;
            let value = self.rd32(bus, self.r[SP]);
            self.r[SP] = self.r[SP].wrapping_add(4);
            if k == SP {
                self.pr = value;
            } else {
                self.r[k] = value;
            }
        }
    }

    /// CLIPS: SR.CS records that the value did not fit; nothing here clears it.
    fn clip_signed(&mut self, n: usize, min: i32, max: i32) {
        let value = self.r[n] as i32;
        if value != value.clamp(min, max) {
            self.r[n] = value.clamp(min, max) as u32;
            self.sr |= SR_CS;
        }
    }

    /// CLIPU, with SR.CS as in CLIPS.
    fn clip_unsigned(&mut self, n: usize, max: u32) {
        if self.r[n] > max {
            self.r[n] = max;
            self.sr |= SR_CS;
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::{
        Architecture, Bus, SR_BO, SR_CS,
        testing::{CODE, STACK, machine},
        vector,
    };
    #[test]
    fn immediate_width_sign_and_legacy_rejection() {
        let (mut c, mut b) = machine(&[0x0180, 0xf500, 0x0009]); // MOVI20 #H'8F500,R1; NOP
        c.architecture = Architecture::Sh2a;
        c.step(&mut b);
        assert_eq!(c.r[1], 0xfff8f500);
        assert_eq!(c.pc, CODE + 4);
        assert_eq!(c.instructions, 1);
        let (mut c, mut b) = machine(&[0x0180, 0xf500]);
        c.step(&mut b);
        assert_eq!(c.last_exception, Some(vector::GENERAL_ILLEGAL));
    }
    #[test]
    fn multi_register_stack_roundtrip_includes_pr() {
        let (mut c, mut b) = machine(&[0x48f0, 0x48f4]); // MOVMU.L R8,@-R15; MOVMU.L @R15+,R8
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
        // JSR/N @R2; MOV #1,R0; MOV #2,R0; RTS/N
        let (mut c, mut b) = machine(&[0x424b, 0xe001, 0xe002, 0x006b]);
        c.architecture = Architecture::Sh2a;
        c.r[2] = CODE + 6;
        c.step(&mut b);
        assert_eq!(c.pc, CODE + 6);
        assert_eq!(c.pr, CODE + 2);
        c.step(&mut b);
        assert_eq!(c.pc, CODE + 2);
        let (mut c, mut b) = machine(&[0xa001, 0x0100, 0x1234]); // BRA; MOVI20
        c.architecture = Architecture::Sh2a;
        c.step(&mut b);
        assert_eq!(c.last_exception, Some(vector::SLOT_ILLEGAL));
    }
    #[test]
    fn zero_and_large_negative_shifts_are_defined() {
        let (mut c, mut b) = machine(&[0x412c, 0x412d, 0x412c]); // SHAD, SHLD, SHAD R2,R1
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
        // MOVU.B @(3,R2),R1; MOVU.W @(4,R2),R3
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
        assert_eq!(c.last_exception, Some(vector::BANK_UNDERFLOW));
        c.bank_number = 0;
        for _ in 0..super::BANKS {
            assert!(c.save_interrupt_bank(64));
        }
        assert!(!c.save_interrupt_bank(64), "all banks taken");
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
        assert_eq!(c.last_exception, Some(vector::SLOT_ILLEGAL));
    }

    #[test]
    fn resbank_and_divisions_are_illegal_in_a_delay_slot() {
        // Manual 3.7.3; the saved PC is the branch's target.
        for code in [0x005b, 0x4184, 0x4194] {
            let (mut c, mut b) = sh2a(&[0xa002, code]); // BRA +4
            (c.r[0], c.r[1]) = (3, 9);
            assert!(c.save_interrupt_bank(64));
            c.step(&mut b);
            assert_eq!(c.last_exception, Some(vector::SLOT_ILLEGAL), "{code:04x}");
            assert_eq!(b.read32(STACK - 8), CODE + 8);
            assert_eq!((c.r[1], c.bank_number), (9, 1), "not executed");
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
        c.sr |= SR_BO;
        c.r[15] = STACK - 19 * 4;
        for k in 0..19 {
            b.write32(STACK - 19 * 4 + 4 * k, 100 + k);
        }
        c.step(&mut b);
        assert!(c.r[..15].iter().copied().eq(100..115));
        // Manual 6.3.30: then PR, GBR, MACH and MACL.
        assert_eq!((c.pr, c.gbr, c.mach, c.macl), (115, 116, 117, 118));
        assert_eq!((c.r[15], c.bank_number), (STACK, 1), "the banks stay");
        assert_eq!(c.cycles, 19);
        assert_ne!(c.sr & SR_BO, 0, "only RTE and LDC change BO");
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
        assert_eq!(c.last_exception, Some(vector::DIVIDE_BY_ZERO));
        let (mut c, mut b) = sh2a(&[0x4194]);
        (c.r[0], c.r[1]) = (u32::MAX, 0x8000_0000);
        c.step(&mut b);
        assert_eq!(c.last_exception, Some(vector::DIVIDE_OVERFLOW));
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
            c.sr &= !SR_CS;
            c.step(&mut b);
            assert_eq!((c.r[r], c.sr & SR_CS != 0), (value, clipped), "R{r}");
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

    /// Cycles of one instruction at CODE, with every register at an aligned address.
    fn cycles(architecture: Architecture, code: &[u16]) -> u64 {
        let (mut c, mut b) = machine(code);
        c.architecture = architecture;
        c.r = [0x400; 16];
        c.step(&mut b);
        c.cycles
    }

    #[test]
    fn extensions_take_the_manuals_cycles() {
        for (code, expected) in [
            (&[0x4180][..], 2),    // MULR R0,R1
            (&[0x4184], 34),       // DIVU R0,R1
            (&[0x4194], 36),       // DIVS R0,R1
            (&[0x3109, 0], 3),     // BCLR.B #0,@(0,R1)
            (&[0x8610], 1),        // BCLR #0,R1
            (&[0x414b], 3),        // JSR/N @R1
            (&[0x8300], 5),        // JSR/N @@(0,TBR)
            (&[0x006b], 3),        // RTS/N
            (&[0x017b], 3),        // RTV/N R1
            (&[0x0110, 0x100], 1), // MOVI20
            // One a register: R0..R3; R0..R14 and PR; R12..R14 and PR; PR alone
            (&[0x43f1], 4),
            (&[0x4ff5], 16),
            (&[0x4cf0], 4),
            (&[0x4ff4], 1),
        ] {
            assert_eq!(cycles(Architecture::Sh2a, code), expected, "{code:04x?}");
        }
        let (mut c, mut b) = sh2a(&[0x005b]); // RESBANK
        assert!(c.save_interrupt_bank(64));
        c.step(&mut b);
        assert_eq!(c.cycles, 9);
    }

    #[test]
    fn instructions_of_both_architectures_take_each_ones_cycles() {
        for (code, sh2e, sh2a) in [
            (0x4107, 3, 5),   // LDC.L @R1+,SR
            (0x410e, 1, 3),   // LDC R1,SR
            (0x4117, 3, 1),   // LDC.L @R1+,GBR
            (0x4113, 2, 1),   // STC.L GBR,@-R1
            (0x0102, 1, 2),   // STC SR,R1
            (0x012f, 3, 4),   // MAC.L @R2+,@R1+
            (0x411b, 4, 3),   // TAS.B @R1
            (0xc320, 8, 5),   // TRAPA #32
            (0x001b, 3, 5),   // SLEEP
            (0xf123, 13, 10), // FDIV FR2,FR1
            (0x312c, 1, 1),   // ADD R2,R1
        ] {
            assert_eq!(cycles(Architecture::Sh2e, &[code]), sh2e, "{code:04x}");
            assert_eq!(cycles(Architecture::Sh2a, &[code]), sh2a, "{code:04x}");
        }
        // RTE; NOP
        assert_eq!(cycles(Architecture::Sh2e, &[0x002b, 0x0009]), 5);
        assert_eq!(cycles(Architecture::Sh2a, &[0x002b, 0x0009]), 7);
    }

    #[test]
    fn square_root_and_prefetch() {
        // PREF @R1; FSQRT FR1, FR2, FR3, FR4
        let (mut c, mut b) = sh2a(&[0x0183, 0xf16d, 0xf26d, 0xf36d, 0xf46d]);
        for (n, x) in [(1, 9.0f32), (2, 5.0), (3, -0.0), (4, -1.0)] {
            c.fr[n] = x.to_bits();
        }
        c.fpscr = crate::FPSCR_RESET & !1; // RM = 00: to nearest
        let r = c.r;
        for _ in 0..5 {
            c.step(&mut b);
        }
        assert_eq!((c.r, c.exceptions, c.cycles), (r, 0, 1 + 4 * 9));
        assert_eq!(c.fr[1], 3f32.to_bits());
        assert_eq!(c.fr[2], 5f32.sqrt().to_bits());
        assert_eq!(c.fr[3], (-0f32).to_bits());
        assert_eq!(c.fr[4], crate::QNAN);
        // Truncated under RM = 01: the root of 5 rounds up to nearest.
        let (mut c, mut b) = sh2a(&[0xf16d]);
        (c.fpscr, c.fr[1]) = (crate::FPSCR_RESET, 5f32.to_bits());
        c.step(&mut b);
        assert!(5f32.sqrt() as f64 > 5f64.sqrt(), "the host rounds up here");
        assert_eq!(c.fr[1], 5f32.sqrt().to_bits() - 1);
        // An enabled invalid operation leaves FRn and goes through vector 13.
        let (mut c, mut b) = sh2a(&[0xf16d]);
        (c.fpscr, c.fr[1]) = (crate::FPSCR_RESET | 1 << 11, (-1f32).to_bits());
        c.step(&mut b);
        assert_eq!(c.last_exception, Some(vector::FPU));
        assert_eq!(c.fr[1], (-1f32).to_bits());
    }

    #[test]
    fn control_register_transfers_do_not_hold_off_interrupts() {
        // LDS R1,PR; LDC R1,GBR; LDC R1,TBR
        for code in [0x412a, 0x411e, 0x414a] {
            let (mut c, mut b) = sh2a(&[code]);
            c.step(&mut b);
            assert!(c.accepts_interrupt(15), "{code:04x}");
        }
        let (mut c, mut b) = machine(&[0x412a]);
        c.step(&mut b);
        assert!(!c.accepts_interrupt(15), "the SH-2E does");
    }

    #[test]
    fn fpscr_keeps_the_sh2as_writable_bits() {
        let (mut c, mut b) = sh2a(&[0x416a]); // LDS R1,FPSCR
        c.r[1] = u32::MAX;
        c.step(&mut b);
        assert_eq!(c.fpscr, 0x005f_ffff);
    }

    #[test]
    fn ldbank_and_stbank_reach_every_register_of_any_bank() {
        // LDBANK @R1,R0; STBANK R0,@R1
        let (mut c, mut b) = sh2a(&[0x41e5, 0x41e1]);
        for (r, value) in c.r[..15].iter_mut().zip(0x100..) {
            *r = value;
        }
        (c.mach, c.pr, c.gbr, c.macl) = (0x10f, 0x111, 0x112, 0x113);
        for _ in 0..3 {
            assert!(c.save_interrupt_bank(0x110 / 4));
        }
        for entry in 0..20 {
            // Bank 2, as in the manual's example: H'108 is its R2.
            c.pc = CODE;
            c.r[1] = 0x100 + 4 * entry;
            let before = c.cycles;
            c.step(&mut b);
            assert_eq!(c.r[0], 0x100 + entry);
            assert_eq!(c.cycles - before, 6);
            c.r[0] = 0x200 + entry;
            c.step(&mut b);
            assert_eq!(c.cycles - before, 6 + 7);
        }
        let bank = c.banks[2];
        assert!(bank.r.into_iter().eq(0x200..0x20f));
        assert_eq!((bank.mach, bank.vto, bank.pr), (0x20f, 0x210, 0x211));
        assert_eq!((bank.gbr, bank.macl), (0x212, 0x213));
        assert_eq!(c.banks[1].r[2], 0x102, "the other banks stay");
        assert_eq!(c.bank_number, 3);

        // A bank not in use can be reached too; one that does not exist reads as 0.
        for (address, expected) in [(14 << 7, 7), (15 << 7, 0), (14 << 7 | 20 << 2, 0)] {
            (c.pc, c.r[0], c.r[1]) = (CODE + 2, 7, address);
            c.step(&mut b);
            (c.pc, c.r[0]) = (CODE, 1);
            c.step(&mut b);
            assert_eq!(c.r[0], expected, "{address:x}");
        }
        assert_eq!(c.last_exception, None);
    }

    #[test]
    fn resbank_restores_what_stbank_wrote() {
        let (mut c, mut b) = sh2a(&[0x41e1, 0x005b]); // STBANK R0,@R1; RESBANK
        assert!(c.save_interrupt_bank(64));
        (c.r[0], c.r[1]) = (0x1234_5678, 5 << 2);
        c.step(&mut b);
        c.step(&mut b);
        assert_eq!((c.r[5], c.bank_number), (0x1234_5678, 0));
    }
}
