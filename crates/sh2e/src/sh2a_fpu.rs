//! The SH2A-FPU: single and double precision, for a [`Cpu`] whose architecture is `Sh2a`.
//!
//! Reference: Renesas REJ09B0051-0300, sections 2.2.5, 3.7.6, 6.2 and 6.5. What differs
//! from the SH-2E's FPU ([`crate::fpu`]):
//! - FPSCR.PR selects double precision and FPSCR.SZ 64-bit FMOV, both on register pairs
//!   with the high half in the even register;
//! - it rounds to nearest or toward zero, as FPSCR.RM says, and FMAC rounds once;
//! - it also detects overflow, underflow and inexact results;
//! - FNEG and FABS only change the sign bit.
//!
//! Denormals are zeros here too, and a NaN whose highest fraction bit is set is signaling.
//!
//! Results are computed exactly, with integers, and then rounded once: so the flags are
//! exact too, and nothing depends on the host's FPU.
//!
//! Where the manual's text, tables and code disagree, this follows the tables; the places
//! are noted.

use crate::cpu::vector;
use crate::decode::{m, n};
use crate::{Bus, Cpu};

/// FPSCR.QIS: with V enabled, a quiet NaN or an infinity as an operand is invalid too.
const QIS: u32 = 1 << 22;
/// FPSCR.SZ: FMOV transfers a pair of registers.
const SZ: u32 = 1 << 20;
/// FPSCR.PR: double precision.
const PR: u32 = 1 << 19;
/// FPSCR.RM: set rounds toward zero, clear to nearest.
const RM_ZERO: u32 = 1;

// The cause bits of FPSCR. The enable bit is 5 below, and the flag bit 10 below.
const INEXACT: u32 = 1 << 12;
const UNDERFLOW: u32 = 1 << 13;
const OVERFLOW: u32 = 1 << 14;
const DIV_ZERO: u32 = 1 << 15;
const INVALID: u32 = 1 << 16;
/// The whole cause field, with the FPU error the SH-2A never reports.
const CAUSE: u32 = 0x0003_F000;
const CAUSE_TO_ENABLE: u32 = 5;
const CAUSE_TO_FLAG: u32 = 10;

const SIGN: u32 = 0x8000_0000;
const ONE: u32 = 0x3F80_0000;

/// A floating-point format, by its fraction bits and exponent bias.
#[derive(Clone, Copy)]
struct Format {
    fraction: u32,
    bias: i32,
}

const SINGLE: Format = Format {
    fraction: 23,
    bias: 127,
};
const DOUBLE: Format = Format {
    fraction: 52,
    bias: 1023,
};

#[derive(Clone, Copy, PartialEq, Eq)]
enum Class {
    Zero,
    Normal,
    Infinity,
    Quiet,
    Signaling,
}

/// An operand taken apart. A normal one is `mantissa * 2^exponent`.
#[derive(Clone, Copy)]
struct Number {
    class: Class,
    negative: bool,
    mantissa: u128,
    exponent: i32,
}

/// The result of an operation before it is committed.
#[derive(Clone, Copy)]
struct Out {
    bits: u64,
    cause: u32,
    /// Rounded from a computation, not one of the special cases: then enabling O, U or I
    /// is enough to trap.
    computed: bool,
}

impl Out {
    fn exact(bits: u64) -> Self {
        Self {
            bits,
            cause: 0,
            computed: false,
        }
    }
}

impl Format {
    fn sign(self, negative: bool) -> u64 {
        // The exponent field is as wide as the bias, plus one bit.
        let exponent_bits = 33 - (self.bias as u32).leading_zeros();
        u64::from(negative) << (self.fraction + exponent_bits)
    }

    fn infinity(self, negative: bool) -> u64 {
        self.sign(negative) | ((2 * self.bias + 1) as u64) << self.fraction
    }

    /// The quiet NaN of invalid operations: H'7FBFFFFF or H'7FF7FFFF FFFFFFFF.
    fn quiet_nan(self) -> u64 {
        self.infinity(false) | ((1 << (self.fraction - 1)) - 1)
    }

    fn invalid(self) -> Out {
        Out {
            cause: INVALID,
            ..Out::exact(self.quiet_nan())
        }
    }

    fn unpack(self, bits: u64) -> Number {
        let fraction = bits & ((1 << self.fraction) - 1);
        let exponent = (bits >> self.fraction) as i32 & (2 * self.bias + 1);
        let class = if exponent == 0 {
            Class::Zero
        } else if exponent <= 2 * self.bias {
            Class::Normal
        } else if fraction == 0 {
            Class::Infinity
        } else if fraction >> (self.fraction - 1) == 0 {
            Class::Quiet
        } else {
            Class::Signaling
        };
        Number {
            class,
            negative: bits & self.sign(true) != 0,
            mantissa: u128::from(fraction | 1 << self.fraction),
            exponent: exponent - self.bias - self.fraction as i32,
        }
    }

    /// Rounds `mantissa * 2^exponent`, not zero. `rest` says that the exact value is a
    /// little larger, by less than one unit of `mantissa`, which then has bits to spare.
    fn round(self, negative: bool, mantissa: u128, exponent: i32, rest: bool, zero: bool) -> Out {
        let bits = 128 - mantissa.leading_zeros();
        let mut top = exponent + bits as i32 - 1;
        let lowest = 1 - self.bias;
        // Just below the smallest normal number, rounding is to a denormal's precision:
        // up to that normal number, or to a denormal that then becomes zero.
        let precision = self.fraction + 1 - u32::from(top == lowest - 1);
        let (mut kept, inexact);
        if bits > precision {
            let shift = bits - precision;
            kept = mantissa >> shift;
            let lost = mantissa & ((1 << shift) - 1);
            let half = 1 << (shift - 1);
            inexact = lost != 0 || rest;
            let up = lost > half || (lost == half && (rest || kept & 1 != 0));
            if up && !zero {
                kept += 1;
            }
        } else {
            kept = mantissa << (precision - bits);
            inexact = rest;
        }
        if kept >> precision != 0 {
            // Rounded up to the next power of two.
            kept = 0;
            top += 1;
        }
        let mut cause = if inexact { INEXACT } else { 0 };
        let bits = if top > self.bias {
            cause = OVERFLOW | INEXACT;
            // Toward zero, the largest finite number: the one before infinity.
            self.infinity(negative) - u64::from(zero)
        } else if top < lowest {
            cause = UNDERFLOW | INEXACT;
            self.sign(negative)
        } else {
            let fraction = kept as u64 & ((1 << self.fraction) - 1);
            self.sign(negative) | ((top + self.bias) as u64) << self.fraction | fraction
        };
        Out {
            bits,
            cause,
            computed: true,
        }
    }

    /// The sum of two normal numbers, which may have mantissas of any width up to 53 bits.
    fn sum(self, a: Number, b: Number, zero: bool) -> Out {
        let (a, b) = if a.exponent >= b.exponent {
            (a, b)
        } else {
            (b, a)
        };
        let distance = (a.exponent - b.exponent) as u32;
        // Beyond 64 bits apart, only whether something of `b` is left below matters.
        let left = distance.min(64);
        let right = distance - left;
        let x = a.mantissa << left;
        let y = b.mantissa.checked_shr(right).unwrap_or(0);
        let rest = right != 0 && y.checked_shl(right).unwrap_or(0) != b.mantissa;
        let exponent = a.exponent - left as i32;
        if a.negative == b.negative {
            self.round(a.negative, x + y, exponent, rest, zero)
        } else if x > y {
            self.round(a.negative, x - y - u128::from(rest), exponent, rest, zero)
        } else if y > x {
            self.round(b.negative, y - x, exponent, false, zero)
        } else {
            Out {
                computed: true,
                ..Out::exact(0)
            }
        }
    }

    /// `a + b` with neither a NaN; `a_bits` and `b_bits` are their encodings here.
    fn add(self, (a, a_bits): (Number, u64), (b, b_bits): (Number, u64), zero: bool) -> Out {
        match (a.class, b.class) {
            (Class::Infinity, Class::Infinity) if a.negative != b.negative => self.invalid(),
            (Class::Infinity, _) => Out::exact(self.infinity(a.negative)),
            (_, Class::Infinity) => Out::exact(self.infinity(b.negative)),
            (Class::Zero, Class::Zero) => Out::exact(self.sign(a.negative && b.negative)),
            (_, Class::Zero) => Out::exact(a_bits),
            (Class::Zero, _) => Out::exact(b_bits),
            _ => self.sum(a, b, zero),
        }
    }

    fn mul(self, a: Number, b: Number, zero: bool) -> Out {
        let negative = a.negative != b.negative;
        match (a.class, b.class) {
            (Class::Infinity, Class::Zero) | (Class::Zero, Class::Infinity) => self.invalid(),
            (Class::Infinity, _) | (_, Class::Infinity) => Out::exact(self.infinity(negative)),
            (Class::Zero, _) | (_, Class::Zero) => Out::exact(self.sign(negative)),
            _ => self.round(
                negative,
                a.mantissa * b.mantissa,
                a.exponent + b.exponent,
                false,
                zero,
            ),
        }
    }

    fn div(self, a: Number, b: Number, zero: bool) -> Out {
        let negative = a.negative != b.negative;
        match (a.class, b.class) {
            (Class::Infinity, Class::Infinity) | (Class::Zero, Class::Zero) => self.invalid(),
            // Infinity by zero is no division by zero.
            (Class::Infinity, _) => Out::exact(self.infinity(negative)),
            (_, Class::Zero) => Out {
                cause: DIV_ZERO,
                ..Out::exact(self.infinity(negative))
            },
            (Class::Zero, _) | (_, Class::Infinity) => Out::exact(self.sign(negative)),
            _ => {
                let dividend = a.mantissa << 64;
                self.round(
                    negative,
                    dividend / b.mantissa,
                    a.exponent - b.exponent - 64,
                    dividend % b.mantissa != 0,
                    zero,
                )
            }
        }
    }

    fn sqrt(self, a: Number, zero: bool) -> Out {
        match a.class {
            Class::Zero => Out::exact(self.sign(a.negative)),
            _ if a.negative => self.invalid(),
            Class::Infinity => Out::exact(self.infinity(false)),
            _ => {
                // The exponent has to be even to halve it.
                let shift = 64 + (a.exponent & 1);
                let square = a.mantissa << shift;
                let root = square.isqrt();
                let rest = root * root != square;
                self.round(false, root, (a.exponent - shift) / 2, rest, zero)
            }
        }
    }

    /// The operand's place in the order of all numbers; both zeros are 0.
    fn order(self, number: Number, bits: u64) -> i64 {
        let size = (bits & !self.sign(true)) as i64;
        match number.class {
            Class::Zero => 0,
            _ if number.negative => -size,
            _ => size,
        }
    }
}

/// What the instruction leaves to do.
enum End {
    Next,
    Illegal,
    Trap,
}

impl Cpu {
    fn double(&self) -> bool {
        self.fpscr & PR != 0
    }

    fn toward_zero(&self) -> bool {
        self.fpscr & RM_ZERO != 0
    }

    /// The format FPSCR.PR selects.
    fn format(&self) -> Format {
        if self.double() { DOUBLE } else { SINGLE }
    }

    /// FRn or DRn, as FPSCR.PR says.
    fn fp_get(&self, n: usize) -> u64 {
        if self.double() {
            u64::from(self.fr[n]) << 32 | u64::from(self.fr[n + 1])
        } else {
            u64::from(self.fr[n])
        }
    }

    fn fp_set(&mut self, n: usize, bits: u64) {
        if self.double() {
            self.fr[n] = (bits >> 32) as u32;
            self.fr[n + 1] = bits as u32;
        } else {
            self.fr[n] = bits as u32;
        }
    }

    /// Whether these operands make the operation invalid by themselves: a signaling NaN,
    /// or with FPSCR.QIS and V enabled any NaN or infinity.
    fn invalid_operand(&self, operands: &[Number]) -> bool {
        let strict = self.fpscr & QIS != 0 && self.fpscr & (INVALID >> CAUSE_TO_ENABLE) != 0;
        operands.iter().any(|x| match x.class {
            Class::Signaling => true,
            Class::Quiet | Class::Infinity => strict,
            _ => false,
        })
    }

    /// The result if an operand is a NaN or is invalid.
    fn nan_result(&self, format: Format, operands: &[Number]) -> Option<Out> {
        if self.invalid_operand(operands) {
            Some(format.invalid())
        } else if operands.iter().any(|x| x.class == Class::Quiet) {
            Some(Out::exact(format.quiet_nan()))
        } else {
            None
        }
    }

    /// Updates the cause and flag fields; true if the instruction traps. Those of `always`
    /// trap when enabled even if they did not happen, once a result is computed: software
    /// is to look at the cause (manual 6.5.2).
    fn fp_status(&mut self, out: Out, always: u32) -> bool {
        self.fpscr = self.fpscr & !CAUSE | out.cause | out.cause >> CAUSE_TO_FLAG;
        let trapping = out.cause | if out.computed { always } else { 0 };
        self.fpscr & trapping >> CAUSE_TO_ENABLE != 0
    }

    /// Commits a result to FRn or DRn, unless it traps.
    fn fp_finish(&mut self, n: usize, out: Out, always: u32) -> End {
        if self.fp_status(out, always) {
            return End::Trap;
        }
        self.fp_set(n, out.bits);
        End::Next
    }

    /// FR0 x FRm + FRn, rounded once.
    fn fp_mac(&self, n: usize, m: usize) -> Out {
        let get = |k: usize| SINGLE.unpack(u64::from(self.fr[k]));
        let (x, y, addend) = (get(0), get(m), get(n));
        if self.invalid_operand(&[x, y, addend]) {
            return SINGLE.invalid();
        }
        if x.class == Class::Quiet || y.class == Class::Quiet {
            return Out::exact(SINGLE.quiet_nan());
        }
        let class = match (x.class, y.class) {
            // Also when FRn is a quiet NaN.
            (Class::Infinity, Class::Zero) | (Class::Zero, Class::Infinity) => {
                return SINGLE.invalid();
            }
            (Class::Infinity, _) | (_, Class::Infinity) => Class::Infinity,
            (Class::Zero, _) | (_, Class::Zero) => Class::Zero,
            _ => Class::Normal,
        };
        if addend.class == Class::Quiet {
            return Out::exact(SINGLE.quiet_nan());
        }
        let product = Number {
            class,
            negative: x.negative != y.negative,
            mantissa: x.mantissa * y.mantissa,
            exponent: x.exponent + y.exponent,
        };
        let zero = self.toward_zero();
        if class == Class::Normal && addend.class == Class::Zero {
            return SINGLE.round(
                product.negative,
                product.mantissa,
                product.exponent,
                false,
                zero,
            );
        }
        // A product that is zero or infinite only counts by its class and sign. The sign of
        // a zero sum follows the manual's table: its code differs for two negative zeros.
        SINGLE.add((product, 0), (addend, u64::from(self.fr[n])), zero)
    }

    /// FTRC: (result, invalid).
    fn fp_truncate(&self, m: usize) -> (u32, bool) {
        let format = self.format();
        let x = format.unpack(self.fp_get(m));
        let limit = if x.negative { 1 << 31 } else { (1 << 31) - 1 };
        let size = match x.class {
            Class::Zero => 0,
            Class::Normal if x.exponent + (format.fraction as i32) < 32 => {
                if x.exponent < 0 {
                    x.mantissa.checked_shr(-x.exponent as u32).unwrap_or(0)
                } else {
                    x.mantissa << x.exponent
                }
            }
            Class::Normal | Class::Infinity => u128::MAX,
            Class::Quiet | Class::Signaling => return (SIGN, true),
        };
        let value = size.min(limit) as u32;
        (
            if x.negative {
                value.wrapping_neg()
            } else {
                value
            },
            size > limit || self.invalid_operand(&[x]),
        )
    }

    /// The bytes an FMOV transfers.
    pub(crate) fn fmov_size(&self) -> u32 {
        if self.fpscr & SZ != 0 { 8 } else { 4 }
    }

    /// Whether FMOV can name this register: with FPSCR.SZ set, only an even one.
    pub(crate) fn fmov_register(&self, n: usize) -> bool {
        self.fpscr & SZ == 0 || n & 1 == 0
    }

    /// 64-bit data has to be on a multiple of 8 (manual table 3.5).
    fn fmov_aligned(&mut self, addr: u32) -> bool {
        if self.fpscr & SZ != 0 && addr & 7 != 0 && self.address_errors {
            self.addr_error = true;
            return false;
        }
        true
    }

    /// FMOV from memory to FRn or DRn.
    pub(crate) fn fmov_load<B: Bus>(&mut self, bus: &mut B, n: usize, addr: u32) {
        if self.fmov_aligned(addr) {
            self.fr[n] = self.rd32(bus, addr);
            if self.fpscr & SZ != 0 {
                self.fr[n + 1] = self.rd32(bus, addr.wrapping_add(4));
            }
        }
    }

    /// FMOV from FRm or DRm to memory.
    pub(crate) fn fmov_store<B: Bus>(&mut self, bus: &mut B, addr: u32, m: usize) {
        if self.fmov_aligned(addr) {
            self.wr32(bus, addr, self.fr[m]);
            if self.fpscr & SZ != 0 {
                self.wr32(bus, addr.wrapping_add(4), self.fr[m + 1]);
            }
        }
    }

    /// Executes the instruction H'Fxxx at `pc`; `target` is present in a delay slot.
    pub(crate) fn step_sh2a_fpu<B: Bus>(
        &mut self,
        bus: &mut B,
        code: u16,
        pc: u32,
        target: Option<u32>,
    ) {
        self.instructions += 1;
        let next = target.unwrap_or(pc.wrapping_add(2));
        match self.exec_sh2a_fpu(bus, code) {
            End::Next => self.pc = next,
            End::Trap => self.raise(bus, vector::FPU, next),
            End::Illegal => {
                self.cycles += 1;
                match target {
                    Some(target) => self.raise(bus, vector::SLOT_ILLEGAL, target),
                    None => self.raise(bus, vector::GENERAL_ILLEGAL, pc),
                }
            }
        }
        if self.addr_error {
            self.addr_error = false;
            self.raise(bus, vector::CPU_ADDRESS_ERROR, next);
        }
    }

    /// The instructions of manual table 5.9, with its cycles. An odd register where a pair
    /// is meant is not a code of the table, so it is illegal here.
    fn exec_sh2a_fpu<B: Bus>(&mut self, bus: &mut B, code: u16) -> End {
        let (n, m) = (n(code), m(code));
        let double = self.double();
        // For the operations on FPSCR.PR's format.
        let pair = |k: usize| !double || k & 1 == 0;
        let cycles = |single: u64, long: u64| if double { long } else { single };
        match code & 0xF {
            operation @ 0x0..=0x5 => {
                if !pair(n) || !pair(m) {
                    return End::Illegal;
                }
                let format = self.format();
                let (a_bits, b_bits) = (self.fp_get(n), self.fp_get(m));
                let (a, mut b) = (format.unpack(a_bits), format.unpack(b_bits));
                self.cycles += match operation {
                    0..=2 => cycles(1, 6),
                    3 => cycles(10, 23),
                    _ => cycles(1, 2),
                };
                if operation >= 4 {
                    // FCMP/EQ, FCMP/GT. A quiet NaN is unordered: invalid for GT only, as
                    // the manual's code has it.
                    let quiet = a.class == Class::Quiet || b.class == Class::Quiet;
                    let invalid = self.invalid_operand(&[a, b]) || (quiet && operation == 5);
                    let (x, y) = (format.order(a, a_bits), format.order(b, b_bits));
                    let result = if operation == 4 { x == y } else { x > y };
                    self.set_t(result && !quiet && !invalid);
                    let cause = if invalid { INVALID } else { 0 };
                    let out = Out {
                        cause,
                        ..Out::exact(0)
                    };
                    return if self.fp_status(out, 0) {
                        End::Trap
                    } else {
                        End::Next
                    };
                }
                let zero = self.toward_zero();
                let out = match self.nan_result(format, &[a, b]) {
                    Some(out) => out,
                    None => match operation {
                        0 => format.add((a, a_bits), (b, b_bits), zero),
                        1 => {
                            b.negative = !b.negative;
                            format.add((a, a_bits), (b, b_bits ^ format.sign(true)), zero)
                        }
                        2 => format.mul(a, b, zero),
                        _ => format.div(a, b, zero),
                    },
                };
                return self.fp_finish(n, out, OVERFLOW | UNDERFLOW | INEXACT);
            }

            // FMOV, on what FPSCR.SZ selects
            operation @ 0x6..=0xC => {
                let load = matches!(operation, 0x6 | 0x8 | 0x9 | 0xC);
                let store = matches!(operation, 0x7 | 0xA | 0xB | 0xC);
                if (load && !self.fmov_register(n)) || (store && !self.fmov_register(m)) {
                    return End::Illegal;
                }
                let size = self.fmov_size();
                self.cycles += u64::from(size / 4);
                match operation {
                    0x6 => self.fmov_load(bus, n, self.r[0].wrapping_add(self.r[m])),
                    0x7 => self.fmov_store(bus, self.r[0].wrapping_add(self.r[n]), m),
                    0x8 => self.fmov_load(bus, n, self.r[m]),
                    0x9 => {
                        self.fmov_load(bus, n, self.r[m]);
                        self.r[m] = self.r[m].wrapping_add(size);
                    }
                    0xA => self.fmov_store(bus, self.r[n], m),
                    0xB => {
                        self.r[n] = self.r[n].wrapping_sub(size);
                        self.fmov_store(bus, self.r[n], m);
                    }
                    _ => {
                        self.fr[n] = self.fr[m];
                        if size == 8 {
                            self.fr[n + 1] = self.fr[m + 1];
                        }
                    }
                }
            }

            // FMAC, in single precision only
            0xE if !double => {
                self.cycles += 1;
                let out = self.fp_mac(n, m);
                return self.fp_finish(n, out, OVERFLOW | UNDERFLOW | INEXACT);
            }

            0xD => return self.exec_sh2a_fpu_unary(n, m),
            _ => return End::Illegal,
        }
        End::Next
    }

    /// The instructions with one register, H'FnxD: `operation` is x.
    fn exec_sh2a_fpu_unary(&mut self, n: usize, operation: usize) -> End {
        let double = self.double();
        let format = self.format();
        let zero = self.toward_zero();
        // FSTS and FLDS transfer one register whatever FPSCR.PR says, and FSCHG has none.
        if double && n & 1 != 0 && (0x2..0xF).contains(&operation) {
            return End::Illegal;
        }
        // FCNVSD and FCNVDS need FPSCR.PR set; FLDI0, FLDI1 and FSCHG need it clear.
        self.cycles += match operation {
            0x2 | 0x3 if double => 2,
            0x6 if double => 22,
            0x6 => 9,
            0xA | 0xB if double => 2,
            0x0..=0x5 => 1,
            0x8 | 0x9 if !double => 1,
            0xF if n == 3 && !double => 1,
            _ => return End::Illegal,
        };
        match operation {
            // FSTS, FLDS
            0x0 => self.fr[n] = self.fpul,
            0x1 => self.fpul = self.fr[n],
            // FLOAT: a double holds every 32-bit integer, so there only a single can trap.
            0x2 => {
                let value = self.fpul as i32;
                let size = u128::from(value.unsigned_abs());
                let mut out = match size {
                    0 => Out::exact(0),
                    _ => format.round(value < 0, size, 0, false, zero),
                };
                out.computed = !double;
                return self.fp_finish(n, out, INEXACT);
            }
            // FTRC
            0x3 => {
                let (value, invalid) = self.fp_truncate(n);
                let cause = if invalid { INVALID } else { 0 };
                let out = Out {
                    cause,
                    ..Out::exact(0)
                };
                if self.fp_status(out, 0) {
                    return End::Trap;
                }
                self.fpul = value;
            }
            // FNEG, FABS: neither looks at the value nor updates FPSCR.
            0x4 => self.fr[n] ^= SIGN,
            0x5 => self.fr[n] &= !SIGN,
            // FSQRT
            0x6 => {
                let x = format.unpack(self.fp_get(n));
                let out = self
                    .nan_result(format, &[x])
                    .unwrap_or_else(|| format.sqrt(x, zero));
                return self.fp_finish(n, out, INEXACT);
            }
            // FLDI0, FLDI1
            0x8 => self.fr[n] = 0,
            0x9 => self.fr[n] = ONE,
            // FCNVSD: always exact
            0xA => {
                let x = SINGLE.unpack(u64::from(self.fpul));
                let mut out = match (self.nan_result(DOUBLE, &[x]), x.class) {
                    (Some(out), _) => out,
                    (_, Class::Infinity) => Out::exact(DOUBLE.infinity(x.negative)),
                    (_, Class::Zero) => Out::exact(DOUBLE.sign(x.negative)),
                    _ => DOUBLE.round(x.negative, x.mantissa, x.exponent, false, zero),
                };
                out.computed = false;
                return self.fp_finish(n, out, 0);
            }
            // FCNVDS
            0xB => {
                let x = DOUBLE.unpack(self.fp_get(n));
                let out = match (self.nan_result(SINGLE, &[x]), x.class) {
                    (Some(out), _) => out,
                    (_, Class::Infinity) => Out::exact(SINGLE.infinity(x.negative)),
                    (_, Class::Zero) => Out {
                        computed: true,
                        ..Out::exact(SINGLE.sign(x.negative))
                    },
                    _ => SINGLE.round(x.negative, x.mantissa, x.exponent, false, zero),
                };
                if self.fp_status(out, OVERFLOW | UNDERFLOW | INEXACT) {
                    return End::Trap;
                }
                self.fpul = out.bits as u32;
            }
            // FSCHG
            _ => self.fpscr ^= SZ,
        }
        End::Next
    }
}

#[cfg(test)]
#[path = "sh2a_fpu_tests.rs"]
mod tests;
