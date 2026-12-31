use super::*;
use crate::{
    Architecture, Bus, QNAN,
    testing::{CODE, Flat, STACK, machine},
};

const DN: u32 = 1 << 18;
const ENABLE_V: u32 = INVALID >> CAUSE_TO_ENABLE;
const ENABLE_Z: u32 = DIV_ZERO >> CAUSE_TO_ENABLE;
const ENABLE_I: u32 = INEXACT >> CAUSE_TO_ENABLE;
const FLAGS: u32 = 0x7C;
const DOUBLE_NAN: u64 = 0x7FF7_FFFF_FFFF_FFFF;

fn sh2a(code: &[u16], fpscr: u32) -> (Cpu, Flat) {
    let (mut c, b) = machine(code);
    c.architecture = Architecture::Sh2a;
    c.fpscr = DN | fpscr;
    (c, b)
}

/// Runs one instruction, and returns its cause bits.
fn run(c: &mut Cpu, b: &mut Flat, code: u16) -> u32 {
    b.write16(CODE, code);
    c.pc = CODE;
    c.last_exception = None;
    c.step(b);
    c.fpscr & CAUSE
}

/// `code` is an operation on DR2 (the destination) and DR4.
fn double(c: &mut Cpu, b: &mut Flat, code: u16, x: u64, y: u64) -> (u64, u32) {
    c.fpscr |= PR;
    c.fp_set(2, x);
    c.fp_set(4, y);
    let cause = run(c, b, code);
    assert_eq!(c.last_exception, None);
    (c.fp_get(2), cause)
}

/// `code` is an operation on FR2 (the destination) and FR4.
fn single(c: &mut Cpu, b: &mut Flat, code: u16, x: u32, y: u32) -> (u32, u32) {
    c.fpscr &= !PR;
    (c.fr[2], c.fr[4]) = (x, y);
    let cause = run(c, b, code);
    assert_eq!(c.last_exception, None);
    (c.fr[2], cause)
}

/// xorshift64
struct Random(u64);

impl Random {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }

    /// A double with an exponent within `range` of 0, often with few fraction bits.
    fn double(&mut self, range: u64) -> f64 {
        let r = self.next();
        let exponent = 1023 - range + self.next() % (2 * range + 1);
        let mut fraction = r >> 12;
        if r & 3 == 0 {
            fraction &= !0 << (r >> 2 & 63).min(51);
        }
        f64::from_bits(r & 1 << 63 | exponent << 52 | fraction & ((1 << 52) - 1))
    }

    /// The same for a single.
    fn single(&mut self, range: u64) -> f32 {
        let r = self.next() as u32;
        let exponent = (127 - range + self.next() % (2 * range + 1)) as u32;
        let mut fraction = self.next() as u32 & 0x7F_FFFF;
        if r & 3 == 0 {
            fraction &= !0 << (r >> 2 & 31).min(22);
        }
        f32::from_bits(r & SIGN | exponent << 23 | fraction)
    }
}

/// `nearest`, off by `error` (exact - nearest), rounded toward zero.
fn toward_zero(nearest: f64, error: f64) -> f64 {
    if error != 0.0 && (error < 0.0) != (nearest < 0.0) {
        f64::from_bits(nearest.to_bits() - 1)
    } else {
        nearest
    }
}

const FADD: u16 = 0xF240;
const FSUB: u16 = 0xF241;
const FMUL: u16 = 0xF242;
const FDIV: u16 = 0xF243;
const FSQRT: u16 = 0xF26D;

/// The host rounds to nearest, and gives the exact error, so it checks both modes and the
/// inexact flag.
#[test]
fn double_arithmetic_agrees_with_the_host() {
    let (mut c, mut b) = sh2a(&[], 0);
    let mut random = Random(0x1234_5678_9ABC_DEF1);
    for round in 0..200_000 {
        // Close exponents in half of the rounds, for sums that cancel.
        let range = if round & 1 == 0 { 3 } else { 200 };
        let (x, y) = (random.double(range), random.double(range));
        let sum = |x: f64, y: f64| {
            let s = x + y;
            let bb = s - x;
            (s, (x - (s - bb)) + (y - bb))
        };
        let product = x * y;
        let quotient = x / y;
        let remainder = (-quotient).mul_add(y, x);
        let root = x.abs().sqrt();
        for (code, x, (nearest, error)) in [
            (FADD, x, sum(x, y)),
            (FSUB, x, sum(x, -y)),
            (FMUL, x, (product, x.mul_add(y, -product))),
            // Of the sign the error has.
            (
                FDIV,
                x,
                (quotient, if y < 0.0 { -remainder } else { remainder }),
            ),
            (FSQRT, x.abs(), (root, (-root).mul_add(root, x.abs()))),
        ] {
            let cause = if error == 0.0 { 0 } else { INEXACT };
            c.fpscr = DN;
            let got = double(&mut c, &mut b, code, x.to_bits(), y.to_bits());
            assert_eq!(
                got,
                (nearest.to_bits(), cause),
                "{code:x} {x:e} {y:e} nearest"
            );
            c.fpscr = DN | RM_ZERO;
            let got = double(&mut c, &mut b, code, x.to_bits(), y.to_bits());
            let expected = toward_zero(nearest, error).to_bits();
            assert_eq!(got, (expected, cause), "{code:x} {x:e} {y:e} to zero");
        }
    }
}

/// Over the whole range, where results overflow and underflow.
#[test]
fn results_out_of_range_agree_with_the_host() {
    let (mut c, mut b) = sh2a(&[], 0);
    let mut random = Random(0xFEDC_BA98_7654_3211);
    let mut seen = [0; 3];
    for _ in 0..200_000 {
        let (x, y) = (random.double(1022), random.double(1022));
        for (code, exact) in [(FADD, x + y), (FMUL, x * y), (FDIV, x / y)] {
            c.fpscr = DN;
            let (got, cause) = double(&mut c, &mut b, code, x.to_bits(), y.to_bits());
            let (expected, range) = if exact.is_infinite() {
                (exact, OVERFLOW | INEXACT)
            } else if exact.abs() < f64::MIN_POSITIVE {
                (0f64.copysign(exact), UNDERFLOW | INEXACT)
            } else {
                (exact, cause & INEXACT)
            };
            seen[(range >> 13) as usize] += 1;
            assert_eq!((got, cause), (expected.to_bits(), range), "{x:e} {y:e}");
        }
        let (x, y) = (random.single(126), random.single(126));
        for (code, exact) in [(FADD, x + y), (FMUL, x * y), (FDIV, x / y)] {
            c.fpscr = DN;
            let (got, cause) = single(&mut c, &mut b, code, x.to_bits(), y.to_bits());
            let expected = if exact.abs() < f32::MIN_POSITIVE {
                0f32.copysign(exact)
            } else {
                exact
            };
            assert_eq!(got, expected.to_bits(), "{code:x} {x:e} {y:e}");
            assert_eq!(cause & OVERFLOW != 0, exact.is_infinite());
            assert_eq!(cause & UNDERFLOW != 0, expected == 0.0);
        }
    }
    assert!(seen.iter().all(|&n| n > 1000), "{seen:?}");
}

#[test]
fn single_arithmetic_agrees_with_the_host_and_the_sh2e() {
    let (mut c, mut b) = sh2a(&[], 0);
    let mut sh2e = Cpu::new();
    let mut random = Random(0x0F1E_2D3C_4B5A_6978);
    for round in 0..200_000 {
        let range = if round & 1 == 0 { 3 } else { 60 };
        let (x, y) = (random.single(range), random.single(range));
        let (xb, yb) = (x.to_bits(), y.to_bits());
        for (code, nearest, to_zero) in [
            (FADD, x + y, sh2e.fadd_bits(xb, yb)),
            (FSUB, x - y, sh2e.fsub_bits(xb, yb)),
            (FMUL, x * y, sh2e.fmul_bits(xb, yb)),
            (FDIV, x / y, sh2e.fdiv_bits(xb, yb)),
        ] {
            c.fpscr = DN;
            let (got, cause) = single(&mut c, &mut b, code, xb, yb);
            assert_eq!(got, nearest.to_bits(), "{code:x} {x:e} {y:e}");
            c.fpscr = DN | RM_ZERO;
            let zero = single(&mut c, &mut b, code, xb, yb);
            assert_eq!(zero, (to_zero, cause), "{code:x} {x:e} {y:e}");
        }
        // FMAC FR0,FR4,FR2
        let factor = random.single(range);
        c.fr[0] = factor.to_bits();
        c.fpscr = DN;
        let (got, _) = single(&mut c, &mut b, 0xF24E, xb, yb);
        assert_eq!(
            got,
            factor.mul_add(y, x).to_bits(),
            "{factor:e} {y:e} {x:e}"
        );
    }
}

#[test]
fn conversions() {
    let (mut c, mut b) = sh2a(&[], PR);
    // FCNVSD FPUL,DR2; FCNVDS DR2,FPUL
    for value in [1.5f32, -0.1, f32::MAX, f32::MIN_POSITIVE, 0.0, -0.0] {
        c.fpul = value.to_bits();
        assert_eq!(run(&mut c, &mut b, 0xF2AD), 0);
        assert_eq!(c.fp_get(2), f64::from(value).to_bits());
        c.fpul = 0;
        assert_eq!(run(&mut c, &mut b, 0xF2BD), 0);
        assert_eq!(c.fpul, value.to_bits());
    }
    let mut random = Random(77);
    for _ in 0..50_000 {
        let value = random.double(150);
        c.fp_set(2, value.to_bits());
        run(&mut c, &mut b, 0xF2BD);
        let nearest = value as f32;
        let expected = if nearest.abs() < f32::MIN_POSITIVE {
            0f32.copysign(nearest)
        } else {
            nearest
        };
        assert_eq!(c.fpul, expected.to_bits(), "{value:e}");
        // FLOAT FPUL,DR2; FTRC DR2,FPUL; and in single precision
        let integer = random.next() as i32;
        c.fpul = integer as u32;
        assert_eq!(run(&mut c, &mut b, 0xF22D), 0);
        assert_eq!(c.fp_get(2), f64::from(integer).to_bits());
        run(&mut c, &mut b, 0xF23D);
        assert_eq!(c.fpul, integer as u32);
        c.fpscr = DN;
        let cause = run(&mut c, &mut b, 0xF22D);
        assert_eq!(c.fr[2], (integer as f32).to_bits());
        let exact = f64::from(integer as f32) == f64::from(integer);
        assert_eq!(cause, if exact { 0 } else { INEXACT });
        run(&mut c, &mut b, 0xF23D);
        assert_eq!(c.fpul, integer as f32 as i32 as u32);
        c.fpscr = DN | PR;
    }
    for (value, expected, cause) in [
        (-2.9, -2i32 as u32, 0),
        (2_147_483_647.9, i32::MAX as u32, 0),
        (2_147_483_648.0, i32::MAX as u32, INVALID),
        (-2_147_483_648.9, SIGN, 0),
        (-2_147_483_649.0, SIGN, INVALID),
        (f64::INFINITY, i32::MAX as u32, INVALID),
        (f64::NEG_INFINITY, SIGN, INVALID),
        (f64::NAN, SIGN, INVALID),
        (1e-300, 0, 0),
    ] {
        c.fp_set(2, value.to_bits());
        assert_eq!(run(&mut c, &mut b, 0xF23D), cause, "{value}");
        assert_eq!(c.fpul, expected, "{value}");
    }
}

/// The special-case tables of manual 6.5, in double precision.
#[test]
fn double_special_cases() {
    let (mut c, mut b) = sh2a(&[], 0);
    let inf = f64::INFINITY;
    let quiet = f64::from_bits(DOUBLE_NAN);
    let signaling = f64::from_bits(0x7FF8_0000_0000_0000);
    let denormal = f64::from_bits(1);
    let nan = DOUBLE_NAN;
    for (code, x, y, expected, cause) in [
        (FADD, inf, -inf, nan, INVALID),
        (FADD, inf, 1.0, inf.to_bits(), 0),
        (FADD, f64::MAX, -inf, (-inf).to_bits(), 0),
        (FSUB, f64::MAX, inf, (-inf).to_bits(), 0),
        (FSUB, inf, inf, nan, INVALID),
        (FADD, -0.0, -0.0, (-0.0f64).to_bits(), 0),
        (FADD, -0.0, 0.0, 0, 0),
        (FSUB, 1.5, 1.5, 0, 0),
        (FADD, 1.0, denormal, 1f64.to_bits(), 0),
        (FMUL, inf, 0.0, nan, INVALID),
        (FMUL, inf, denormal, nan, INVALID),
        (FMUL, -2.0, 0.0, (-0.0f64).to_bits(), 0),
        (FDIV, 0.0, 0.0, nan, INVALID),
        (FDIV, inf, inf, nan, INVALID),
        (FDIV, -1.0, 0.0, (-inf).to_bits(), DIV_ZERO),
        (FDIV, inf, -0.0, (-inf).to_bits(), 0),
        (FDIV, 1.0, -inf, (-0.0f64).to_bits(), 0),
        (FADD, quiet, 1.0, nan, 0),
        (FMUL, 1.0, signaling, nan, INVALID),
        (FSQRT, -1.0, 0.0, nan, INVALID),
        (FSQRT, -inf, 0.0, nan, INVALID),
        (FSQRT, -0.0, 0.0, (-0.0f64).to_bits(), 0),
        (FSQRT, inf, 0.0, inf.to_bits(), 0),
    ] {
        c.fpscr = DN;
        let got = double(&mut c, &mut b, code, x.to_bits(), y.to_bits());
        assert_eq!(got, (expected, cause), "{code:x} {x} {y}");
        assert_eq!(c.fpscr & FLAGS, cause >> CAUSE_TO_FLAG);
    }
    // Overflow toward zero stops at the largest number.
    c.fpscr = DN | RM_ZERO;
    let max = f64::MAX.to_bits();
    let got = double(&mut c, &mut b, FADD, max, max);
    assert_eq!(got, (max, OVERFLOW | INEXACT));
}

/// The manual's table for FMAC FR0,FR4,FR2.
#[test]
fn fmac_special_cases() {
    let (mut c, mut b) = sh2a(&[], 0);
    let inf = f32::INFINITY;
    let quiet = f32::from_bits(QNAN);
    let signaling = f32::from_bits(0x7FC0_0000);
    let nan = quiet;
    for (fr0, frm, frn, expected, cause) in [
        (0.0, inf, 1.0, nan, INVALID),
        (0.0, inf, quiet, nan, INVALID),
        (inf, 2.0, -inf, nan, INVALID),
        (inf, -2.0, -inf, -inf, 0),
        (2.0, 3.0, -inf, -inf, 0),
        (2.0, 3.0, quiet, nan, 0),
        (2.0, signaling, 1.0, nan, INVALID),
        (0.0, 1.0, 5.0, 5.0, 0),
        (0.0, -1.0, -0.0, -0.0, 0),
        (0.0, 1.0, -0.0, 0.0, 0),
        (2.0, 3.0, 0.0, 6.0, 0),
        (2.0, 3.0, -6.0, 0.0, 0),
        (1e-30, 1e-30, 0.0, 0.0, UNDERFLOW | INEXACT),
        (1e30, 1e30, 1.0, inf, OVERFLOW | INEXACT),
        (1e-30, 1e-30, 1.0, 1.0, INEXACT),
    ] {
        c.fr[0] = f32::to_bits(fr0);
        let got = single(&mut c, &mut b, 0xF24E, frn.to_bits(), frm.to_bits());
        assert_eq!(got, (expected.to_bits(), cause), "{fr0} {frm} {frn}");
    }
}

#[test]
fn rounding_at_the_smallest_normal_number() {
    let (mut c, mut b) = sh2a(&[], 0);
    let min = f32::MIN_POSITIVE.to_bits();
    // (1 - 2^-24) x the smallest: to nearest a denormal's precision, that is the smallest.
    let below = 1f32.to_bits() - 1;
    assert_eq!(
        single(&mut c, &mut b, FMUL, min, below),
        (min, INEXACT),
        "rounded up to a normal number"
    );
    c.fpscr |= RM_ZERO;
    let got = single(&mut c, &mut b, FMUL, min, below);
    assert_eq!(got, (0, UNDERFLOW | INEXACT));
}

#[test]
fn comparisons() {
    let (mut c, mut b) = sh2a(&[], 0);
    let signaling = 0x7FF8_0000_0000_0000;
    let one = 1f64.to_bits();
    let sign = 1 << 63;
    // FCMP/EQ DR4,DR2 and FCMP/GT DR4,DR2 (DR2 > DR4): T and cause
    for (x, y, equal, greater) in [
        (one, one, (true, 0), (false, 0)),
        (one + 1, one, (false, 0), (true, 0)),
        (one | sign, one, (false, 0), (false, 0)),
        (one | sign, (one + 1) | sign, (false, 0), (true, 0)),
        (sign, 0, (true, 0), (false, 0)),
        (1, 0, (true, 0), (false, 0)),
        (f64::INFINITY.to_bits(), one, (false, 0), (true, 0)),
        (DOUBLE_NAN, DOUBLE_NAN, (false, 0), (false, INVALID)),
        (one, signaling, (false, INVALID), (false, INVALID)),
    ] {
        for (code, expected) in [(0xF244, equal), (0xF245, greater)] {
            c.set_t(!expected.0);
            let (_, cause) = double(&mut c, &mut b, code, x, y);
            assert_eq!((c.t() != 0, cause), expected, "{code:x} {x:x} {y:x}");
        }
    }
}

#[test]
fn fneg_and_fabs_only_change_the_sign() {
    let (mut c, mut b) = sh2a(&[], INVALID | FLAGS);
    let before = c.fpscr;
    // A signaling NaN and a denormal stay what they are.
    for bits in [0x7FC1_2345, 1, 0x3F80_0000] {
        c.fr[2] = bits;
        run(&mut c, &mut b, 0xF24D);
        assert_eq!((c.fr[2], c.fpscr), (bits | SIGN, before), "FNEG");
        run(&mut c, &mut b, 0xF25D);
        assert_eq!((c.fr[2], c.fpscr), (bits, before), "FABS");
    }
    // In a pair, the sign is in the even register.
    c.fpscr |= PR;
    c.fp_set(2, 1f64.to_bits() | 0x8000_0000);
    run(&mut c, &mut b, 0xF24D);
    assert_eq!(c.fp_get(2), (-1f64).to_bits() | 0x8000_0000);
}

#[test]
fn fmov_transfers_pairs_with_sz_set() {
    let (mut c, mut b) = sh2a(&[], 0);
    // FSCHG
    run(&mut c, &mut b, 0xF3FD);
    assert_eq!(c.fpscr, DN | SZ);
    let start = |c: &mut Cpu| {
        (c.fr[4], c.fr[5]) = (0x1111_2222, 0x3333_4444);
        (c.fr[2], c.fr[3]) = (0, 0);
        (c.r[0], c.r[1]) = (0x10, 0x2008);
        c.cycles = 0;
    };
    let pair = (0x1111_2222, 0x3333_4444);
    // To memory: @R1, @-R1, @(R0,R1), from DR4
    for (code, addr, r1) in [
        (0xF14A, 0x2008, 0x2008),
        (0xF14B, 0x2000, 0x2000),
        (0xF147, 0x2018, 0x2008),
    ] {
        start(&mut c);
        run(&mut c, &mut b, code);
        assert_eq!((b.read32(addr), b.read32(addr + 4)), pair, "{code:x}");
        assert_eq!((c.r[1], c.cycles, c.last_exception), (r1, 2, None));
    }
    // From memory: @R1, @R1+, @(R0,R1), to DR2; then DR4 to DR2
    for (code, r1) in [
        (0xF218, 0x2008),
        (0xF219, 0x2010),
        (0xF216, 0x2008),
        (0xF24C, 0x2008),
    ] {
        start(&mut c);
        run(&mut c, &mut b, code);
        assert_eq!((c.fr[2], c.fr[3]), pair, "{code:x}");
        assert_eq!((c.r[1], c.cycles, c.last_exception), (r1, 2, None));
    }
    // FMOV.D DR4,@(8,R1); FMOV.D @(8,R1),DR2: the displacement counts in eights.
    start(&mut c);
    b.write16(CODE + 2, 0x3004);
    run(&mut c, &mut b, 0x3141);
    assert_eq!((b.read32(0x2028), b.read32(0x202C)), pair);
    b.write16(CODE + 2, 0x7004);
    run(&mut c, &mut b, 0x3211);
    assert_eq!((c.fr[2], c.fr[3], c.cycles), (pair.0, pair.1, 4));

    // On a multiple of 4 that is not one of 8: an address error, and nothing moves.
    start(&mut c);
    c.r[1] = 0x200C;
    run(&mut c, &mut b, 0xF218);
    assert_eq!(c.last_exception, Some(vector::CPU_ADDRESS_ERROR));
    assert_eq!((c.fr[2], c.fr[3]), (0, 0));
    // With SZ clear again it is one register, and fine.
    c.fpscr &= !SZ;
    run(&mut c, &mut b, 0xF218);
    assert_eq!((c.fr[2], c.fr[3]), (pair.1, 0));
    assert_eq!(c.last_exception, None);
}

#[test]
fn codes_that_need_the_other_precision_or_a_pair_are_illegal() {
    let (mut c, mut b) = sh2a(&[], 0);
    for (fpscr, codes) in [
        // FCNVSD, FCNVDS; H'F7FD is not FSCHG
        (0, &[0xF2AD, 0xF2BD, 0xF7FD, 0xF27D, 0xF24F][..]),
        // FLDI0, FLDI1, FSCHG, FMAC; odd registers
        (
            PR,
            &[
                0xF28D, 0xF29D, 0xF3FD, 0xF24E, 0xF340, 0xF254, 0xF36D, 0xF34D, 0xF3BD,
            ],
        ),
        (SZ, &[0xF31C, 0xF21C, 0xF318, 0xF13A]),
    ] {
        for &code in codes {
            c.fpscr = DN | fpscr;
            let before = c.fr;
            run(&mut c, &mut b, code);
            let expected = Some(vector::GENERAL_ILLEGAL);
            assert_eq!(c.last_exception, expected, "{code:x} {fpscr:x}");
            assert_eq!(b.read32(c.r[15]), CODE, "its own address is saved");
            assert_eq!((c.fr, c.fpscr), (before, DN | fpscr));
        }
    }
    // FLDS and FSTS take any register in both.
    c.fpscr = DN | PR;
    c.fr[3] = 5;
    run(&mut c, &mut b, 0xF31D);
    run(&mut c, &mut b, 0xF50D);
    assert_eq!((c.fpul, c.fr[5], c.last_exception), (5, 5, None));

    // BRA +4; FCNVSD, in the slot with PR clear
    let (mut c, mut b) = sh2a(&[0xA002, 0xF2AD], 0);
    c.step(&mut b);
    assert_eq!(c.last_exception, Some(vector::SLOT_ILLEGAL));
    assert_eq!(b.read32(STACK - 8), CODE + 8);
}

#[test]
fn enabled_exceptions_trap_and_leave_the_destination() {
    let (mut c, mut b) = sh2a(&[], 0);
    let one = 1f32.to_bits();
    let inf = f32::INFINITY.to_bits();
    for (enable, code, x, y, cause, traps) in [
        (ENABLE_V, FMUL, inf, 0, INVALID, true),
        (ENABLE_Z, FDIV, one, 0, DIV_ZERO, true),
        (ENABLE_Z, FMUL, inf, 0, INVALID, false),
        // With O, U or I enabled a computed result traps whatever happened (6.5.2) ...
        (ENABLE_I, FADD, one, one, 0, true),
        (ENABLE_I << 1, FMUL, one, one, 0, true),
        (ENABLE_I << 2, FDIV, one, one, 0, true),
        (ENABLE_I, FSQRT, one, 0, 0, true),
        // ... but not a special case, nor FSQRT for O and U, which it cannot raise.
        (ENABLE_I, FADD, one, 0, 0, false),
        (ENABLE_I, FMUL, inf, one, 0, false),
        (ENABLE_I << 1, FSQRT, one, 0, 0, false),
    ] {
        c.r[15] = STACK;
        c.fpscr = DN | enable;
        (c.fr[2], c.fr[4]) = (x, y);
        assert_eq!(run(&mut c, &mut b, code), cause, "{code:x} {enable:x}");
        assert_eq!(c.fpscr & FLAGS, cause >> CAUSE_TO_FLAG);
        assert_eq!(c.last_exception == Some(vector::FPU), traps, "{code:x}");
        if traps {
            assert_eq!(c.fr[2], x, "unchanged");
            assert_eq!(b.read32(STACK - 8), CODE + 2, "the next instruction");
        }
    }
    // FLOAT: in single precision only.
    for (fpscr, traps) in [(ENABLE_I, true), (ENABLE_I | PR, false)] {
        c.fpscr = DN | fpscr;
        c.fpul = 1;
        run(&mut c, &mut b, 0xF22D);
        assert_eq!(c.last_exception == Some(vector::FPU), traps);
    }
    // The flags add up; the cause is only the last instruction's.
    c.fpscr = DN;
    single(&mut c, &mut b, FDIV, one, 0);
    single(&mut c, &mut b, FDIV, one, 3f32.to_bits());
    let flags = (DIV_ZERO | INEXACT) >> CAUSE_TO_FLAG;
    assert_eq!(c.fpscr, DN | INEXACT | flags);
}

#[test]
fn qis_makes_quiet_nans_and_infinities_invalid() {
    let (mut c, mut b) = sh2a(&[], 0);
    let (one, inf) = (1f32.to_bits(), f32::INFINITY.to_bits());
    for (fpscr, operand, traps) in [
        (QIS | ENABLE_V, QNAN, true),
        (QIS | ENABLE_V, inf, true),
        (QIS | ENABLE_V, one, false),
        (ENABLE_V, QNAN, false),
        (ENABLE_V, inf, false),
        // Only with V enabled.
        (QIS, inf, false),
    ] {
        c.fpscr = DN | fpscr;
        (c.fr[2], c.fr[4]) = (one, operand);
        let cause = run(&mut c, &mut b, FADD);
        assert_eq!(cause, if traps { INVALID } else { 0 });
        assert_eq!(c.last_exception == Some(vector::FPU), traps);
    }
}

#[test]
fn double_precision_cycles() {
    let (mut c, mut b) = sh2a(&[], 0);
    let one = 1f64.to_bits();
    for (code, cycles) in [
        (FADD, 6),
        (FSUB, 6),
        (FMUL, 6),
        (FDIV, 23),
        (FSQRT, 22),
        (0xF244, 2),
        (0xF245, 2),
        (0xF22D, 2),
        (0xF23D, 2),
        (0xF2AD, 2),
        (0xF2BD, 2),
        (0xF24D, 1),
        (0xF25D, 1),
    ] {
        c.cycles = 0;
        double(&mut c, &mut b, code, one, one);
        assert_eq!(c.cycles, cycles, "{code:x}");
    }
}
