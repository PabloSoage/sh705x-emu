//! SH-2E -> C99 static recompiler.

// The emitters pass the instruction's place in its block (PC, counts before it, what to
// undo on a bail) as plain arguments, as the generated code uses each of them.
#![allow(clippy::too_many_arguments)]

use std::collections::BTreeMap;
use std::fmt::Write;
use std::mem::offset_of;

use sh2e::decode::{Op, disp4, imm8, m, n, sdisp12, simm8};

use crate::abi::{ABI_VERSION, AotCpu, AotHost, EXIT_DISPATCH, EXIT_INTERP, EXIT_LIMIT};
use crate::discover::{BasicBlock, Discovery};

const SR_T: u32 = 0x0000_0001;
const SR_S: u32 = 0x0000_0002;
const SR_Q: u32 = 0x0000_0100;
const SR_M: u32 = 0x0000_0200;
const SR_MASK: u32 = 0x0000_03F3;
const FPSCR_FIXED: u32 = 0x0004_0001;
const FPSCR_WRITABLE: u32 = 0x0000_007C;

const fn base_cycles(op: Op) -> u64 {
    match op {
        Op::Bra | Op::Braf | Op::Bsr | Op::Bsrf | Op::Jmp | Op::Jsr | Op::Rts => 2,
        Op::DmulsL | Op::DmuluL | Op::MulL => 2,
        Op::MacL | Op::MacW => 3,
        Op::AndB | Op::OrB | Op::XorB | Op::TstB => 3,
        Op::LdcLSr | Op::LdcLGbr | Op::LdcLVbr | Op::Sleep => 3,
        Op::StcLSr | Op::StcLGbr | Op::StcLVbr => 2,
        Op::TasB | Op::Rte => 4,
        Op::Trapa => 8,
        Op::Fdiv => 13,
        _ => 1,
    }
}

pub fn emit_common_h(d: &Discovery) -> String {
    let mut s = String::with_capacity(16 * 1024);
    let _ = writeln!(
        s,
        r#"#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#ifdef _WIN32
#define AOT_EXPORT __declspec(dllexport)
#else
#define AOT_EXPORT
#endif

#define EXIT_LIMIT    {EXIT_LIMIT}u
#define EXIT_DISPATCH {EXIT_DISPATCH}u
#define EXIT_INTERP   {EXIT_INTERP}u

#define SR_T    0x{SR_T:08x}u
#define SR_S    0x{SR_S:08x}u
#define SR_Q    0x{SR_Q:08x}u
#define SR_M    0x{SR_M:08x}u
#define SR_MASK 0x{SR_MASK:08x}u

#define FPSCR_FIXED    0x{FPSCR_FIXED:08x}u
#define FPSCR_WRITABLE 0x{FPSCR_WRITABLE:08x}u

#define ROM_SIZE 0x180000u
#define RAM_BASE 0xFFFE8000u
#define RAM_SIZE 0x14000u
#define HOLD_SHIFT 6u

typedef struct {{
    uint32_t r[16];
    uint32_t sr;
    uint32_t gbr;
    uint32_t vbr;
    uint32_t mach;
    uint32_t macl;
    uint32_t pr;
    uint32_t pc;
    uint32_t fr[16];
    uint32_t fpul;
    uint32_t fpscr;
    uint64_t instructions;
    uint64_t cycles;
    uint8_t irq_block;
    uint8_t sleeping;
    uint8_t address_errors;
    uint8_t _pad[5];
}} AotCpu;

_Static_assert(offsetof(AotCpu, r) == {off_r}, "r offset");
_Static_assert(offsetof(AotCpu, sr) == {off_sr}, "sr offset");
_Static_assert(offsetof(AotCpu, pc) == {off_pc}, "pc offset");
_Static_assert(offsetof(AotCpu, fr) == {off_fr}, "fr offset");
_Static_assert(offsetof(AotCpu, instructions) == {off_insns}, "insns offset");
_Static_assert(offsetof(AotCpu, cycles) == {off_cycles}, "cycles offset");
_Static_assert(offsetof(AotCpu, irq_block) == {off_irq_block}, "irq_block offset");

typedef struct AotHost AotHost;
struct AotHost {{
    const uint8_t *rom;
    uint8_t *ram;
    const void * const *fn_table;
    const uint8_t *hold;
    uint64_t next_event;
    uint64_t end_insns;
    uint32_t exit_reason;
    uint32_t io_stop;
    void *ctx;
    uint32_t (*fpu_op)(AotHost *host, AotCpu *cpu, uint8_t op, uint16_t code);
    uint32_t (*mem_read)(AotHost *host, uint32_t addr, uint32_t size, uint64_t now);
    void (*mem_write)(AotHost *host, uint32_t addr, uint32_t size, uint64_t now, uint32_t v);
}};

_Static_assert(offsetof(AotHost, rom) == {off_h_rom}, "rom offset");
_Static_assert(offsetof(AotHost, ram) == {off_h_ram}, "ram offset");
_Static_assert(offsetof(AotHost, fn_table) == {off_h_ft}, "fn_table offset");
_Static_assert(offsetof(AotHost, hold) == {off_h_hold}, "hold offset");
_Static_assert(offsetof(AotHost, next_event) == {off_h_ne}, "next_event offset");
_Static_assert(offsetof(AotHost, end_insns) == {off_h_ei}, "end_insns offset");
_Static_assert(offsetof(AotHost, exit_reason) == {off_h_er}, "exit_reason offset");
_Static_assert(offsetof(AotHost, io_stop) == {off_h_stop}, "io_stop offset");
_Static_assert(offsetof(AotHost, mem_write) == {off_h_mw}, "mem_write offset");
_Static_assert(sizeof(AotCpu) == {size_cpu}, "AotCpu size");
_Static_assert(sizeof(AotHost) == {size_host}, "AotHost size");

typedef void (*AotRegionFn)(AotCpu * restrict, AotHost * restrict);

#define LIKELY(x)   __builtin_expect(!!(x), 1)
#define UNLIKELY(x) __builtin_expect(!!(x), 0)

static inline void aot_set_t(AotCpu * restrict cpu, bool v) {{
    if (v) cpu->sr |= SR_T; else cpu->sr &= ~SR_T;
}}

static inline uint32_t aot_sext8(uint8_t v) {{
    return (uint32_t)(int32_t)(int8_t)v;
}}

static inline uint32_t aot_sext16(uint16_t v) {{
    return (uint32_t)(int32_t)(int16_t)v;
}}

/* Memory. RAM and flash are read in place and RAM written in place, except RAM lines
 * with a held byte. The rest goes, in the `x` variants, through the chip as the
 * interpreter's access would at cycle `now`; the plain variants (delay slots) return
 * false instead, and the instruction is left to the interpreter. A misaligned word or
 * longword with address errors on returns false in both: the interpreter raises it. */

static inline bool aot_held(const AotHost * restrict host, uint32_t ram, uint32_t n) {{
    return (host->hold[ram >> HOLD_SHIFT] | host->hold[(ram + n - 1u) >> HOLD_SHIFT]) != 0u;
}}

#define AOT_RD(W, ALIGN, LOAD)                                                              \
static inline bool aot_rd##W(const AotCpu * restrict cpu, const AotHost * restrict host,   \
                             uint32_t addr, uint32_t *out) {{                               \
    if (UNLIKELY(cpu->address_errors && (addr & (ALIGN)))) return false;                    \
    uint32_t ram = addr - RAM_BASE;                                                         \
    if (LIKELY(ram <= RAM_SIZE - (W / 8u))) {{ *out = LOAD(host->ram + ram); return true; }} \
    if (LIKELY(addr <= ROM_SIZE - (W / 8u))) {{ *out = LOAD(host->rom + addr); return true; }}\
    return false;                                                                           \
}}                                                                                          \
static inline bool aot_rd##W##x(const AotCpu * restrict cpu, AotHost * restrict host,      \
                                uint32_t addr, uint32_t *out, uint64_t now) {{             \
    if (LIKELY(aot_rd##W(cpu, host, addr, out))) return true;                               \
    if (UNLIKELY(cpu->address_errors && (addr & (ALIGN)))) return false;                    \
    *out = host->mem_read(host, addr, W / 8u, now);                                         \
    return true;                                                                            \
}}

#define AOT_WR(W, ALIGN, STORE)                                                             \
static inline bool aot_wr##W(const AotCpu * restrict cpu, AotHost * restrict host,         \
                             uint32_t addr, uint32_t v) {{                                  \
    if (UNLIKELY(cpu->address_errors && (addr & (ALIGN)))) return false;                    \
    uint32_t ram = addr - RAM_BASE;                                                         \
    if (LIKELY(ram <= RAM_SIZE - (W / 8u) && !aot_held(host, ram, W / 8u))) {{              \
        STORE(host->ram + ram, v); return true;                                             \
    }}                                                                                      \
    return false;                                                                           \
}}                                                                                          \
static inline bool aot_wr##W##x(const AotCpu * restrict cpu, AotHost * restrict host,      \
                                uint32_t addr, uint32_t v, uint64_t now) {{                \
    if (LIKELY(aot_wr##W(cpu, host, addr, v))) return true;                                 \
    if (UNLIKELY(cpu->address_errors && (addr & (ALIGN)))) return false;                    \
    host->mem_write(host, addr, W / 8u, now, v);                                            \
    return true;                                                                            \
}}

static inline uint32_t aot_ld8(const uint8_t *p) {{ return (uint32_t)*p; }}
static inline uint32_t aot_ld16(const uint8_t *p) {{ uint16_t v; memcpy(&v, p, 2); return (uint32_t)__builtin_bswap16(v); }}
static inline uint32_t aot_ld32(const uint8_t *p) {{ uint32_t v; memcpy(&v, p, 4); return __builtin_bswap32(v); }}
static inline void aot_st8(uint8_t *p, uint32_t v) {{ *p = (uint8_t)v; }}
static inline void aot_st16(uint8_t *p, uint32_t v) {{ uint16_t be = __builtin_bswap16((uint16_t)v); memcpy(p, &be, 2); }}
static inline void aot_st32(uint8_t *p, uint32_t v) {{ uint32_t be = __builtin_bswap32(v); memcpy(p, &be, 4); }}

AOT_RD(8, 0u, aot_ld8)
AOT_RD(16, 1u, aot_ld16)
AOT_RD(32, 3u, aot_ld32)
AOT_WR(8, 0u, aot_st8)
AOT_WR(16, 1u, aot_st16)
AOT_WR(32, 3u, aot_st32)

static inline void aot_div1(AotCpu * restrict cpu, int n, int m) {{
    bool old_q = (cpu->sr & SR_Q) != 0u;
    bool mm = (cpu->sr & SR_M) != 0u;
    bool q = (cpu->r[n] & 0x80000000u) != 0u;
    uint32_t divisor = cpu->r[m];
    uint32_t shifted = (cpu->r[n] << 1) | (cpu->sr & SR_T);
    uint32_t res;
    bool carry;
    if (old_q == mm) {{
        res = shifted - divisor;
        carry = res > shifted;
    }} else {{
        res = shifted + divisor;
        carry = res < shifted;
    }}
    cpu->r[n] = res;
    q = mm ? !(q ^ carry) : (q ^ carry);
    cpu->sr = (cpu->sr & ~SR_Q) | ((uint32_t)q << 8);
    aot_set_t(cpu, q == mm);
}}

static inline void aot_dispatch(AotCpu * restrict cpu, AotHost * restrict host) {{
    if (UNLIKELY(cpu->instructions >= host->end_insns || cpu->cycles >= host->next_event)) {{
        host->exit_reason = EXIT_LIMIT;
        return;
    }}
    uint32_t target_pc = cpu->pc;
    if (LIKELY(target_pc < ROM_SIZE && (target_pc & 1u) == 0u)) {{
        AotRegionFn fn = (AotRegionFn)host->fn_table[target_pc >> 1];
        if (LIKELY(fn != NULL)) {{
            __attribute__((musttail)) return fn(cpu, host);
        }}
    }}
    host->exit_reason = EXIT_DISPATCH;
}}
"#,
        off_r = offset_of!(AotCpu, r),
        off_sr = offset_of!(AotCpu, sr),
        off_pc = offset_of!(AotCpu, pc),
        off_fr = offset_of!(AotCpu, fr),
        off_insns = offset_of!(AotCpu, instructions),
        off_cycles = offset_of!(AotCpu, cycles),
        off_irq_block = offset_of!(AotCpu, irq_block),
        off_h_rom = offset_of!(AotHost, rom),
        off_h_ram = offset_of!(AotHost, ram),
        off_h_ft = offset_of!(AotHost, fn_table),
        off_h_ne = offset_of!(AotHost, next_event),
        off_h_ei = offset_of!(AotHost, end_insns),
        off_h_er = offset_of!(AotHost, exit_reason),
        off_h_hold = offset_of!(AotHost, hold),
        off_h_stop = offset_of!(AotHost, io_stop),
        off_h_mw = offset_of!(AotHost, mem_write),
        size_cpu = std::mem::size_of::<AotCpu>(),
        size_host = std::mem::size_of::<AotHost>(),
    );
    for reg in &d.regions {
        let _ = writeln!(
            s,
            "void aot_reg_{}(AotCpu * restrict cpu, AotHost * restrict host);",
            reg.id
        );
    }
    s
}

pub fn emit_dispatch_c(d: &Discovery) -> String {
    let mut s = String::with_capacity(64 * 1024);
    let _ = writeln!(s, "#include \"common.h\"\n");
    let mut total_entries = 0usize;
    let _ = writeln!(
        s,
        "typedef struct {{ uint32_t pc; const void *fn; }} AotEntry;"
    );
    let _ = writeln!(s, "static const AotEntry AOT_ENTRIES[] = {{");
    for reg in &d.regions {
        for b in &reg.blocks {
            let _ = writeln!(
                s,
                "    {{ 0x{:08x}u, (const void *)aot_reg_{} }},",
                b.start_pc, reg.id
            );
            total_entries += 1;
        }
    }
    if total_entries == 0 {
        let _ = writeln!(s, "    {{ 0u, NULL }}");
    }
    let _ = writeln!(s, "}};\n");
    let _ = writeln!(
        s,
        "AOT_EXPORT void aot_init_fn_table(const void **table, size_t len) {{\n\
             memset((void *)table, 0, len * sizeof(const void *));\n\
             for (size_t i = 0; i < {total_entries}u; i++) {{\n\
                 size_t idx = (size_t)(AOT_ENTRIES[i].pc >> 1);\n\
                 if (idx < len) table[idx] = AOT_ENTRIES[i].fn;\n\
             }}\n\
         }}\n\n\
         AOT_EXPORT void aot_sh2e_run(AotCpu * restrict cpu, AotHost * restrict host) {{\n\
             aot_dispatch(cpu, host);\n\
         }}\n\n\
         AOT_EXPORT uint32_t aot_abi_version(void) {{ return {ABI_VERSION}u; }}\n\n\
         AOT_EXPORT uint64_t aot_rom_hash(void) {{ return 0x{:016x}ull; }}",
        d.rom_hash
    );
    s
}

fn emit_bail(out: &mut String, pc: u32, insns_before: u64, cyc_before: u64) {
    let _ = writeln!(
        out,
        "    cpu->pc = 0x{pc:08x}u; cpu->instructions += {insns_before}ull; cpu->cycles += {cyc_before}ull; cpu->irq_block = 0; host->exit_reason = EXIT_INTERP; return;"
    );
}

fn emit_jump(
    out: &mut String,
    local_blocks: &BTreeMap<u32, usize>,
    pc_to_region: &BTreeMap<u32, usize>,
    target: u32,
    cur_pc: u32,
    insns_after: u64,
    cyc_after: u64,
    irq_block: bool,
) {
    let ib = u8::from(irq_block);
    if target == cur_pc {
        let _ = writeln!(
            out,
            "    cpu->instructions += {insns_after}ull; cpu->cycles += {cyc_after}ull; cpu->pc = 0x{target:08x}u; cpu->irq_block = {ib}; host->exit_reason = EXIT_LIMIT; return;"
        );
        return;
    }
    if local_blocks.contains_key(&target) {
        let _ = writeln!(
            out,
            "    cpu->instructions += {insns_after}ull; cpu->cycles += {cyc_after}ull; cpu->irq_block = {ib}; goto L_{target:08x};"
        );
    } else if let Some(&tid) = pc_to_region.get(&target) {
        let _ = writeln!(
            out,
            "    cpu->instructions += {insns_after}ull; cpu->cycles += {cyc_after}ull; cpu->pc = 0x{target:08x}u; cpu->irq_block = {ib}; __attribute__((musttail)) return aot_reg_{tid}(cpu, host);"
        );
    } else {
        let _ = writeln!(
            out,
            "    cpu->instructions += {insns_after}ull; cpu->cycles += {cyc_after}ull; cpu->pc = 0x{target:08x}u; cpu->irq_block = {ib}; __attribute__((musttail)) return aot_dispatch(cpu, host);"
        );
    }
}

/// The C accessor for a `kind` ("rd" or "wr") of `width` bytes, and what follows the
/// value in its call: with `io` (the cycles before the instruction in its block), the
/// variant that reaches the chip, given the cycle the instruction starts at.
fn accessor(kind: &str, width: u8, io: Option<u64>) -> (String, String) {
    let bits = u32::from(width) * 8;
    match io {
        Some(c) => (
            format!("aot_{kind}{bits}x"),
            format!(", cpu->cycles + {c}ull"),
        ),
        None => (format!("aot_{kind}{bits}"), String::new()),
    }
}

fn emit_ld(
    out: &mut String,
    ea_expr: &str,
    width: u8,
    signed: bool,
    dst: &str,
    bail_pc: u32,
    insns_before: u64,
    cyc_before: u64,
    extra_bail: &str,
    io: Option<u64>,
) {
    let (fn_name, now) = accessor("rd", width, io);
    let val = match (width, signed) {
        (1, true) => "aot_sext8((uint8_t)v)",
        (2, true) => "aot_sext16((uint16_t)v)",
        _ => "v",
    };
    let _ = writeln!(
        out,
        "    {{ uint32_t v; if (UNLIKELY(!{fn_name}(cpu, host, {ea_expr}, &v{now}))) {{"
    );
    if !extra_bail.is_empty() {
        let _ = write!(out, "{extra_bail}");
    }
    emit_bail(out, bail_pc, insns_before, cyc_before);
    let _ = writeln!(out, "    }} {dst} = {val}; }}");
}

fn emit_st(
    out: &mut String,
    ea_expr: &str,
    width: u8,
    val_expr: &str,
    bail_pc: u32,
    insns_before: u64,
    cyc_before: u64,
    extra_bail: &str,
    io: Option<u64>,
) {
    let (fn_name, now) = accessor("wr", width, io);
    let cast = match width {
        1 => "(uint8_t)",
        2 => "(uint16_t)",
        _ => "(uint32_t)",
    };
    let _ = writeln!(
        out,
        "    if (UNLIKELY(!{fn_name}(cpu, host, {ea_expr}, {cast}({val_expr}){now}))) {{"
    );
    if !extra_bail.is_empty() {
        let _ = write!(out, "{extra_bail}");
    }
    emit_bail(out, bail_pc, insns_before, cyc_before);
    let _ = writeln!(out, "    }}");
}

/// What [`emit_simple_op`] did with an instruction.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Emitted {
    /// Not translated: the interpreter runs it.
    No,
    /// Translated, touching only registers, RAM or flash.
    Plain,
    /// Translated with an access that may reach the chip, after which the generated code
    /// must look at `io_stop`.
    Chip,
}

/// Emit a single non-branch SH-2E instruction.
/// Note: `bail_pc` is the PC to resume at on `EXIT_INTERP` (for a delay slot, the branch's PC;
/// `old_pr` restore is emitted by the caller if needed). `chip` lets the instruction's
/// accesses outside RAM and flash go through the chip (not in a delay slot: there the
/// interpreter takes the branch and its slot together).
fn emit_simple_op(
    out: &mut String,
    op: Op,
    code: u16,
    addr: u32,
    bail_pc: u32,
    insns_before: u64,
    cyc_before: u64,
    extra_bail: &str,
    chip: bool,
) -> Emitted {
    let n = n(code);
    let m = m(code);
    let pc4 = addr.wrapping_add(4);
    let imm8u = imm8(code);
    let simm8u = simm8(code);
    let d4 = disp4(code);
    let io = chip.then_some(cyc_before);
    let used = std::cell::Cell::new(false);
    let acc = |kind: &str, width: u8| {
        if io.is_some() {
            used.set(true);
        }
        accessor(kind, width, io)
    };

    let bail = |out: &mut String| {
        if !extra_bail.is_empty() {
            let _ = write!(out, "{extra_bail}");
        }
        emit_bail(out, bail_pc, insns_before, cyc_before);
    };

    macro_rules! emit_ld {
        ($ea:expr, $w:expr, $s:expr, $dst:expr) => {{
            used.set(used.get() || io.is_some());
            emit_ld(
                out,
                $ea,
                $w,
                $s,
                $dst,
                bail_pc,
                insns_before,
                cyc_before,
                extra_bail,
                io,
            )
        }};
    }
    macro_rules! emit_st {
        ($ea:expr, $w:expr, $val:expr) => {{
            used.set(used.get() || io.is_some());
            emit_st(
                out,
                $ea,
                $w,
                $val,
                bail_pc,
                insns_before,
                cyc_before,
                extra_bail,
                io,
            )
        }};
    }

    match op {
        Op::Nop => {}
        Op::MovImm => {
            let _ = writeln!(out, "    cpu->r[{n}] = 0x{simm8u:08x}u;");
        }
        Op::MovWPc => {
            let a = pc4.wrapping_add(imm8u * 2);
            emit_ld(
                out,
                &format!("0x{a:08x}u"),
                2,
                true,
                &format!("cpu->r[{n}]"),
                bail_pc,
                insns_before,
                cyc_before,
                extra_bail,
                None,
            );
        }
        Op::MovLPc => {
            let a = (pc4 & !3).wrapping_add(imm8u * 4);
            emit_ld(
                out,
                &format!("0x{a:08x}u"),
                4,
                false,
                &format!("cpu->r[{n}]"),
                bail_pc,
                insns_before,
                cyc_before,
                extra_bail,
                None,
            );
        }
        Op::Mov => {
            let _ = writeln!(out, "    cpu->r[{n}] = cpu->r[{m}];");
        }
        Op::MovBStore => emit_st!(&format!("cpu->r[{n}]"), 1, &format!("cpu->r[{m}]")),
        Op::MovWStore => emit_st!(&format!("cpu->r[{n}]"), 2, &format!("cpu->r[{m}]")),
        Op::MovLStore => emit_st!(&format!("cpu->r[{n}]"), 4, &format!("cpu->r[{m}]")),
        Op::MovBLoad => emit_ld!(&format!("cpu->r[{m}]"), 1, true, &format!("cpu->r[{n}]")),
        Op::MovWLoad => emit_ld!(&format!("cpu->r[{m}]"), 2, true, &format!("cpu->r[{n}]")),
        Op::MovLLoad => emit_ld!(&format!("cpu->r[{m}]"), 4, false, &format!("cpu->r[{n}]")),
        Op::MovBStoreDec | Op::MovWStoreDec | Op::MovLStoreDec => {
            let size = match op {
                Op::MovBStoreDec => 1u32,
                Op::MovWStoreDec => 2,
                _ => 4,
            };
            let (fn_name, now) = acc("wr", size as u8);
            let cast = match size {
                1 => "(uint8_t)",
                2 => "(uint16_t)",
                _ => "(uint32_t)",
            };
            let _ = writeln!(
                out,
                "    {{ uint32_t v = cpu->r[{m}]; uint32_t a = cpu->r[{n}] - {size}u;"
            );
            let _ = writeln!(
                out,
                "      if (UNLIKELY(!{fn_name}(cpu, host, a, {cast}v{now}))) {{"
            );
            bail(out);
            let _ = writeln!(out, "      }} cpu->r[{n}] = a; }}");
        }
        Op::MovBLoadInc => {
            emit_ld!(&format!("cpu->r[{m}]"), 1, true, &format!("cpu->r[{n}]"));
            if n != m {
                let _ = writeln!(out, "    cpu->r[{m}] += 1u;");
            }
        }
        Op::MovWLoadInc => {
            emit_ld!(&format!("cpu->r[{m}]"), 2, true, &format!("cpu->r[{n}]"));
            if n != m {
                let _ = writeln!(out, "    cpu->r[{m}] += 2u;");
            }
        }
        Op::MovLLoadInc => {
            emit_ld!(&format!("cpu->r[{m}]"), 4, false, &format!("cpu->r[{n}]"));
            if n != m {
                let _ = writeln!(out, "    cpu->r[{m}] += 4u;");
            }
        }
        Op::MovBStoreDisp => emit_st!(&format!("cpu->r[{m}] + {d4}u"), 1, "cpu->r[0]"),
        Op::MovWStoreDisp => emit_st!(&format!("cpu->r[{m}] + {}u", d4 * 2), 2, "cpu->r[0]"),
        Op::MovLStoreDisp => emit_st!(
            &format!("cpu->r[{n}] + {}u", d4 * 4),
            4,
            &format!("cpu->r[{m}]")
        ),
        Op::MovBLoadDisp => emit_ld!(&format!("cpu->r[{m}] + {d4}u"), 1, true, "cpu->r[0]"),
        Op::MovWLoadDisp => emit_ld!(&format!("cpu->r[{m}] + {}u", d4 * 2), 2, true, "cpu->r[0]"),
        Op::MovLLoadDisp => emit_ld!(
            &format!("cpu->r[{m}] + {}u", d4 * 4),
            4,
            false,
            &format!("cpu->r[{n}]")
        ),
        Op::MovBStoreIdx => emit_st!(
            &format!("cpu->r[0] + cpu->r[{n}]"),
            1,
            &format!("cpu->r[{m}]")
        ),
        Op::MovWStoreIdx => emit_st!(
            &format!("cpu->r[0] + cpu->r[{n}]"),
            2,
            &format!("cpu->r[{m}]")
        ),
        Op::MovLStoreIdx => emit_st!(
            &format!("cpu->r[0] + cpu->r[{n}]"),
            4,
            &format!("cpu->r[{m}]")
        ),
        Op::MovBLoadIdx => emit_ld!(
            &format!("cpu->r[0] + cpu->r[{m}]"),
            1,
            true,
            &format!("cpu->r[{n}]")
        ),
        Op::MovWLoadIdx => emit_ld!(
            &format!("cpu->r[0] + cpu->r[{m}]"),
            2,
            true,
            &format!("cpu->r[{n}]")
        ),
        Op::MovLLoadIdx => emit_ld!(
            &format!("cpu->r[0] + cpu->r[{m}]"),
            4,
            false,
            &format!("cpu->r[{n}]")
        ),
        Op::MovBStoreGbr => emit_st!(&format!("cpu->gbr + {imm8u}u"), 1, "cpu->r[0]"),
        Op::MovWStoreGbr => emit_st!(&format!("cpu->gbr + {}u", imm8u * 2), 2, "cpu->r[0]"),
        Op::MovLStoreGbr => emit_st!(&format!("cpu->gbr + {}u", imm8u * 4), 4, "cpu->r[0]"),
        Op::MovBLoadGbr => emit_ld!(&format!("cpu->gbr + {imm8u}u"), 1, true, "cpu->r[0]"),
        Op::MovWLoadGbr => emit_ld!(&format!("cpu->gbr + {}u", imm8u * 2), 2, true, "cpu->r[0]"),
        Op::MovLLoadGbr => emit_ld!(&format!("cpu->gbr + {}u", imm8u * 4), 4, false, "cpu->r[0]"),
        Op::Mova => {
            let a = (pc4 & !3).wrapping_add(imm8u * 4);
            let _ = writeln!(out, "    cpu->r[0] = 0x{a:08x}u;");
        }
        Op::Movt => {
            let _ = writeln!(out, "    cpu->r[{n}] = cpu->sr & SR_T;");
        }
        Op::SwapB => {
            let _ = writeln!(
                out,
                "    {{ uint32_t v = cpu->r[{m}]; cpu->r[{n}] = (v & 0xFFFF0000u) | ((v & 0xFFu) << 8) | ((v >> 8) & 0xFFu); }}"
            );
        }
        Op::SwapW => {
            let _ = writeln!(
                out,
                "    {{ uint32_t v = cpu->r[{m}]; cpu->r[{n}] = (v << 16) | (v >> 16); }}"
            );
        }
        Op::Xtrct => {
            let _ = writeln!(
                out,
                "    cpu->r[{n}] = (cpu->r[{n}] >> 16) | (cpu->r[{m}] << 16);"
            );
        }
        Op::Add => {
            let _ = writeln!(out, "    cpu->r[{n}] += cpu->r[{m}];");
        }
        Op::AddImm => {
            let _ = writeln!(out, "    cpu->r[{n}] += 0x{simm8u:08x}u;");
        }
        Op::Addc => {
            let _ = writeln!(
                out,
                "    {{ uint64_t s = (uint64_t)cpu->r[{n}] + (uint64_t)cpu->r[{m}] + (uint64_t)(cpu->sr & SR_T); cpu->r[{n}] = (uint32_t)s; aot_set_t(cpu, (s >> 32) != 0); }}"
            );
        }
        Op::Addv => {
            let _ = writeln!(
                out,
                "    {{ int32_t a = (int32_t)cpu->r[{n}], b = (int32_t)cpu->r[{m}], r; bool ov = __builtin_add_overflow(a, b, &r); cpu->r[{n}] = (uint32_t)r; aot_set_t(cpu, ov); }}"
            );
        }
        Op::CmpEqImm => {
            let _ = writeln!(out, "    aot_set_t(cpu, cpu->r[0] == 0x{simm8u:08x}u);");
        }
        Op::CmpEq => {
            let _ = writeln!(out, "    aot_set_t(cpu, cpu->r[{n}] == cpu->r[{m}]);");
        }
        Op::CmpHs => {
            let _ = writeln!(out, "    aot_set_t(cpu, cpu->r[{n}] >= cpu->r[{m}]);");
        }
        Op::CmpGe => {
            let _ = writeln!(
                out,
                "    aot_set_t(cpu, (int32_t)cpu->r[{n}] >= (int32_t)cpu->r[{m}]);"
            );
        }
        Op::CmpHi => {
            let _ = writeln!(out, "    aot_set_t(cpu, cpu->r[{n}] > cpu->r[{m}]);");
        }
        Op::CmpGt => {
            let _ = writeln!(
                out,
                "    aot_set_t(cpu, (int32_t)cpu->r[{n}] > (int32_t)cpu->r[{m}]);"
            );
        }
        Op::CmpPl => {
            let _ = writeln!(out, "    aot_set_t(cpu, (int32_t)cpu->r[{n}] > 0);");
        }
        Op::CmpPz => {
            let _ = writeln!(out, "    aot_set_t(cpu, (int32_t)cpu->r[{n}] >= 0);");
        }
        Op::CmpStr => {
            let _ = writeln!(
                out,
                "    {{ uint32_t x = cpu->r[{n}] ^ cpu->r[{m}]; aot_set_t(cpu, !(x & 0xFF000000u) || !(x & 0x00FF0000u) || !(x & 0x0000FF00u) || !(x & 0x000000FFu)); }}"
            );
        }
        Op::Div0s => {
            let _ = writeln!(
                out,
                "    {{ uint32_t q = cpu->r[{n}] >> 31; uint32_t mm = cpu->r[{m}] >> 31; cpu->sr = (cpu->sr & ~(SR_Q | SR_M)) | (q << 8) | (mm << 9); aot_set_t(cpu, q != mm); }}"
            );
        }
        Op::Div0u => {
            let _ = writeln!(out, "    cpu->sr &= ~(SR_Q | SR_M | SR_T);");
        }
        Op::Div1 => {
            let _ = writeln!(out, "    aot_div1(cpu, {n}, {m});");
        }
        Op::DmulsL => {
            let _ = writeln!(
                out,
                "    {{ int64_t p = (int64_t)(int32_t)cpu->r[{n}] * (int64_t)(int32_t)cpu->r[{m}]; cpu->mach = (uint32_t)((uint64_t)p >> 32); cpu->macl = (uint32_t)p; }}"
            );
        }
        Op::DmuluL => {
            let _ = writeln!(
                out,
                "    {{ uint64_t p = (uint64_t)cpu->r[{n}] * (uint64_t)cpu->r[{m}]; cpu->mach = (uint32_t)(p >> 32); cpu->macl = (uint32_t)p; }}"
            );
        }
        Op::Dt => {
            let _ = writeln!(
                out,
                "    cpu->r[{n}] -= 1u; aot_set_t(cpu, cpu->r[{n}] == 0u);"
            );
        }
        Op::ExtsB => {
            let _ = writeln!(out, "    cpu->r[{n}] = aot_sext8((uint8_t)cpu->r[{m}]);");
        }
        Op::ExtsW => {
            let _ = writeln!(out, "    cpu->r[{n}] = aot_sext16((uint16_t)cpu->r[{m}]);");
        }
        Op::ExtuB => {
            let _ = writeln!(out, "    cpu->r[{n}] = cpu->r[{m}] & 0xFFu;");
        }
        Op::ExtuW => {
            let _ = writeln!(out, "    cpu->r[{n}] = cpu->r[{m}] & 0xFFFFu;");
        }
        Op::MulL => {
            let _ = writeln!(out, "    cpu->macl = cpu->r[{n}] * cpu->r[{m}];");
        }
        Op::MulsW => {
            let _ = writeln!(
                out,
                "    cpu->macl = (uint32_t)((int32_t)(int16_t)cpu->r[{n}] * (int32_t)(int16_t)cpu->r[{m}]);"
            );
        }
        Op::MuluW => {
            let _ = writeln!(
                out,
                "    cpu->macl = (cpu->r[{n}] & 0xFFFFu) * (cpu->r[{m}] & 0xFFFFu);"
            );
        }
        Op::Neg => {
            let _ = writeln!(out, "    cpu->r[{n}] = 0u - cpu->r[{m}];");
        }
        Op::Negc => {
            let _ = writeln!(
                out,
                "    {{ uint32_t tmp = 0u - cpu->r[{m}]; uint32_t res = tmp - (cpu->sr & SR_T); cpu->r[{n}] = res; aot_set_t(cpu, 0u < tmp || tmp < res); }}"
            );
        }
        Op::Sub => {
            let _ = writeln!(out, "    cpu->r[{n}] -= cpu->r[{m}];");
        }
        Op::Subc => {
            let _ = writeln!(
                out,
                "    {{ uint32_t t0 = cpu->r[{n}]; uint32_t t1 = t0 - cpu->r[{m}]; uint32_t res = t1 - (cpu->sr & SR_T); cpu->r[{n}] = res; aot_set_t(cpu, t0 < t1 || t1 < res); }}"
            );
        }
        Op::Subv => {
            let _ = writeln!(
                out,
                "    {{ int32_t a = (int32_t)cpu->r[{n}], b = (int32_t)cpu->r[{m}], r; bool ov = __builtin_sub_overflow(a, b, &r); cpu->r[{n}] = (uint32_t)r; aot_set_t(cpu, ov); }}"
            );
        }
        Op::And => {
            let _ = writeln!(out, "    cpu->r[{n}] &= cpu->r[{m}];");
        }
        Op::AndImm => {
            let _ = writeln!(out, "    cpu->r[0] &= 0x{imm8u:08x}u;");
        }
        Op::Or => {
            let _ = writeln!(out, "    cpu->r[{n}] |= cpu->r[{m}];");
        }
        Op::OrImm => {
            let _ = writeln!(out, "    cpu->r[0] |= 0x{imm8u:08x}u;");
        }
        Op::Xor => {
            let _ = writeln!(out, "    cpu->r[{n}] ^= cpu->r[{m}];");
        }
        Op::XorImm => {
            let _ = writeln!(out, "    cpu->r[0] ^= 0x{imm8u:08x}u;");
        }
        Op::Not => {
            let _ = writeln!(out, "    cpu->r[{n}] = ~cpu->r[{m}];");
        }
        Op::Tst => {
            let _ = writeln!(
                out,
                "    aot_set_t(cpu, (cpu->r[{n}] & cpu->r[{m}]) == 0u);"
            );
        }
        Op::TstImm => {
            let _ = writeln!(
                out,
                "    aot_set_t(cpu, (cpu->r[0] & 0x{imm8u:08x}u) == 0u);"
            );
        }
        Op::AndB | Op::OrB | Op::XorB | Op::TstB => {
            let (rd, now) = acc("rd", 1);
            let _ = writeln!(out, "    {{ uint32_t a = cpu->gbr + cpu->r[0]; uint32_t v;");
            let _ = writeln!(out, "      if (UNLIKELY(!{rd}(cpu, host, a, &v{now}))) {{");
            bail(out);
            let _ = writeln!(out, "      }}");
            match op {
                Op::AndB => emit_st!("a", 1, &format!("v & 0x{imm8u:02x}u")),
                Op::OrB => emit_st!("a", 1, &format!("v | 0x{imm8u:02x}u")),
                Op::XorB => emit_st!("a", 1, &format!("v ^ 0x{imm8u:02x}u")),
                _ => {
                    let _ = writeln!(out, "      aot_set_t(cpu, (v & 0x{imm8u:02x}u) == 0u);");
                }
            }
            let _ = writeln!(out, "    }}");
        }
        Op::Rotl => {
            let _ = writeln!(
                out,
                "    {{ uint32_t v = cpu->r[{n}]; aot_set_t(cpu, (v >> 31) != 0u); cpu->r[{n}] = (v << 1) | (v >> 31); }}"
            );
        }
        Op::Rotr => {
            let _ = writeln!(
                out,
                "    {{ uint32_t v = cpu->r[{n}]; aot_set_t(cpu, (v & 1u) != 0u); cpu->r[{n}] = (v >> 1) | (v << 31); }}"
            );
        }
        Op::Rotcl => {
            let _ = writeln!(
                out,
                "    {{ uint32_t v = cpu->r[{n}]; cpu->r[{n}] = (v << 1) | (cpu->sr & SR_T); aot_set_t(cpu, (v >> 31) != 0u); }}"
            );
        }
        Op::Rotcr => {
            let _ = writeln!(
                out,
                "    {{ uint32_t v = cpu->r[{n}]; cpu->r[{n}] = (v >> 1) | ((cpu->sr & SR_T) << 31); aot_set_t(cpu, (v & 1u) != 0u); }}"
            );
        }
        Op::Shal | Op::Shll => {
            let _ = writeln!(
                out,
                "    {{ uint32_t v = cpu->r[{n}]; aot_set_t(cpu, (v >> 31) != 0u); cpu->r[{n}] = v << 1; }}"
            );
        }
        Op::Shar => {
            let _ = writeln!(
                out,
                "    {{ uint32_t v = cpu->r[{n}]; aot_set_t(cpu, (v & 1u) != 0u); cpu->r[{n}] = (uint32_t)((int32_t)v >> 1); }}"
            );
        }
        Op::Shlr => {
            let _ = writeln!(
                out,
                "    {{ uint32_t v = cpu->r[{n}]; aot_set_t(cpu, (v & 1u) != 0u); cpu->r[{n}] = v >> 1; }}"
            );
        }
        Op::Shll2 => {
            let _ = writeln!(out, "    cpu->r[{n}] <<= 2;");
        }
        Op::Shlr2 => {
            let _ = writeln!(out, "    cpu->r[{n}] >>= 2;");
        }
        Op::Shll8 => {
            let _ = writeln!(out, "    cpu->r[{n}] <<= 8;");
        }
        Op::Shlr8 => {
            let _ = writeln!(out, "    cpu->r[{n}] >>= 8;");
        }
        Op::Shll16 => {
            let _ = writeln!(out, "    cpu->r[{n}] <<= 16;");
        }
        Op::Shlr16 => {
            let _ = writeln!(out, "    cpu->r[{n}] >>= 16;");
        }
        Op::Clrt => {
            let _ = writeln!(out, "    cpu->sr &= ~SR_T;");
        }
        Op::Sett => {
            let _ = writeln!(out, "    cpu->sr |= SR_T;");
        }
        Op::Clrmac => {
            let _ = writeln!(out, "    cpu->mach = 0u; cpu->macl = 0u;");
        }
        Op::LdcSr => {
            let _ = writeln!(out, "    cpu->sr = cpu->r[{n}] & SR_MASK;");
        }
        Op::LdcGbr => {
            let _ = writeln!(out, "    cpu->gbr = cpu->r[{n}];");
        }
        Op::LdcVbr => {
            let _ = writeln!(out, "    cpu->vbr = cpu->r[{n}];");
        }
        Op::LdsMach => {
            let _ = writeln!(out, "    cpu->mach = cpu->r[{n}];");
        }
        Op::LdsMacl => {
            let _ = writeln!(out, "    cpu->macl = cpu->r[{n}];");
        }
        Op::LdsPr => {
            let _ = writeln!(out, "    cpu->pr = cpu->r[{n}];");
        }
        Op::LdcLSr | Op::LdcLGbr | Op::LdcLVbr | Op::LdsLMach | Op::LdsLMacl | Op::LdsLPr => {
            let field = match op {
                Op::LdcLSr => "sr",
                Op::LdcLGbr => "gbr",
                Op::LdcLVbr => "vbr",
                Op::LdsLMach => "mach",
                Op::LdsLMacl => "macl",
                _ => "pr",
            };
            let mask = if op == Op::LdcLSr { " & SR_MASK" } else { "" };
            let (rd, now) = acc("rd", 4);
            let _ = writeln!(
                out,
                "    {{ uint32_t v; if (UNLIKELY(!{rd}(cpu, host, cpu->r[{n}], &v{now}))) {{"
            );
            bail(out);
            let _ = writeln!(out, "    }} cpu->r[{n}] += 4u; cpu->{field} = v{mask}; }}");
        }
        Op::StcSr => {
            let _ = writeln!(out, "    cpu->r[{n}] = cpu->sr;");
        }
        Op::StcGbr => {
            let _ = writeln!(out, "    cpu->r[{n}] = cpu->gbr;");
        }
        Op::StcVbr => {
            let _ = writeln!(out, "    cpu->r[{n}] = cpu->vbr;");
        }
        Op::StsMach => {
            let _ = writeln!(out, "    cpu->r[{n}] = cpu->mach;");
        }
        Op::StsMacl => {
            let _ = writeln!(out, "    cpu->r[{n}] = cpu->macl;");
        }
        Op::StsPr => {
            let _ = writeln!(out, "    cpu->r[{n}] = cpu->pr;");
        }
        Op::StcLSr | Op::StcLGbr | Op::StcLVbr | Op::StsLMach | Op::StsLMacl | Op::StsLPr => {
            let field = match op {
                Op::StcLSr => "sr",
                Op::StcLGbr => "gbr",
                Op::StcLVbr => "vbr",
                Op::StsLMach => "mach",
                Op::StsLMacl => "macl",
                _ => "pr",
            };
            let (wr, now) = acc("wr", 4);
            let _ = writeln!(
                out,
                "    {{ uint32_t a = cpu->r[{n}] - 4u; if (UNLIKELY(!{wr}(cpu, host, a, cpu->{field}{now}))) {{"
            );
            bail(out);
            let _ = writeln!(out, "    }} cpu->r[{n}] = a; }}");
        }
        // Fast FPU non-rounding ops
        Op::Flds => {
            let _ = writeln!(out, "    cpu->fpul = cpu->fr[{n}];");
        }
        Op::Fsts => {
            let _ = writeln!(out, "    cpu->fr[{n}] = cpu->fpul;");
        }
        Op::Fldi0 => {
            let _ = writeln!(out, "    cpu->fr[{n}] = 0u;");
        }
        Op::Fldi1 => {
            let _ = writeln!(out, "    cpu->fr[{n}] = 0x3F800000u;");
        }
        Op::Fmov => {
            let _ = writeln!(out, "    cpu->fr[{n}] = cpu->fr[{m}];");
        }
        Op::FmovLoad => emit_ld!(&format!("cpu->r[{m}]"), 4, false, &format!("cpu->fr[{n}]")),
        Op::FmovLoadInc => {
            emit_ld!(&format!("cpu->r[{m}]"), 4, false, &format!("cpu->fr[{n}]"));
            let _ = writeln!(out, "    cpu->r[{m}] += 4u;");
        }
        Op::FmovLoadIdx => emit_ld!(
            &format!("cpu->r[0] + cpu->r[{m}]"),
            4,
            false,
            &format!("cpu->fr[{n}]")
        ),
        Op::FmovStore => emit_st!(&format!("cpu->r[{n}]"), 4, &format!("cpu->fr[{m}]")),
        Op::FmovStoreDec => {
            let (wr, now) = acc("wr", 4);
            let _ = writeln!(
                out,
                "    {{ uint32_t a = cpu->r[{n}] - 4u; if (UNLIKELY(!{wr}(cpu, host, a, cpu->fr[{m}]{now}))) {{"
            );
            bail(out);
            let _ = writeln!(out, "    }} cpu->r[{n}] = a; }}");
        }
        Op::FmovStoreIdx => emit_st!(
            &format!("cpu->r[0] + cpu->r[{n}]"),
            4,
            &format!("cpu->fr[{m}]")
        ),
        Op::LdsFpscr => {
            let _ = writeln!(
                out,
                "    cpu->fpscr = (cpu->r[{n}] & FPSCR_WRITABLE) | FPSCR_FIXED;"
            );
        }
        Op::LdsFpul => {
            let _ = writeln!(out, "    cpu->fpul = cpu->r[{n}];");
        }
        Op::LdsLFpscr => {
            let (rd, now) = acc("rd", 4);
            let _ = writeln!(
                out,
                "    {{ uint32_t v; if (UNLIKELY(!{rd}(cpu, host, cpu->r[{n}], &v{now}))) {{"
            );
            bail(out);
            let _ = writeln!(
                out,
                "    }} cpu->r[{n}] += 4u; cpu->fpscr = (v & FPSCR_WRITABLE) | FPSCR_FIXED; }}"
            );
        }
        Op::LdsLFpul => {
            let (rd, now) = acc("rd", 4);
            let _ = writeln!(
                out,
                "    {{ uint32_t v; if (UNLIKELY(!{rd}(cpu, host, cpu->r[{n}], &v{now}))) {{"
            );
            bail(out);
            let _ = writeln!(out, "    }} cpu->r[{n}] += 4u; cpu->fpul = v; }}");
        }
        Op::StsFpscr => {
            let _ = writeln!(out, "    cpu->r[{n}] = cpu->fpscr;");
        }
        Op::StsFpul => {
            let _ = writeln!(out, "    cpu->r[{n}] = cpu->fpul;");
        }
        Op::StsLFpscr => {
            let (wr, now) = acc("wr", 4);
            let _ = writeln!(
                out,
                "    {{ uint32_t a = cpu->r[{n}] - 4u; if (UNLIKELY(!{wr}(cpu, host, a, cpu->fpscr{now}))) {{"
            );
            bail(out);
            let _ = writeln!(out, "    }} cpu->r[{n}] = a; }}");
        }
        Op::StsLFpul => {
            let (wr, now) = acc("wr", 4);
            let _ = writeln!(
                out,
                "    {{ uint32_t a = cpu->r[{n}] - 4u; if (UNLIKELY(!{wr}(cpu, host, a, cpu->fpul{now}))) {{"
            );
            bail(out);
            let _ = writeln!(out, "    }} cpu->r[{n}] = a; }}");
        }
        Op::Fadd
        | Op::Fsub
        | Op::Fmul
        | Op::Fdiv
        | Op::Fmac
        | Op::FcmpEq
        | Op::FcmpGt
        | Op::Fneg
        | Op::Fabs
        | Op::Ftrc
        | Op::Float => {
            let op_u8 = op as u8;
            let _ = writeln!(
                out,
                "    if (UNLIKELY(host->fpu_op(host, cpu, {op_u8}u, 0x{code:04x}u))) {{"
            );
            bail(out);
            let _ = writeln!(out, "    }}");
        }
        _ => return Emitted::No,
    }
    if used.get() {
        Emitted::Chip
    } else {
        Emitted::Plain
    }
}

fn block_budget(blk: &BasicBlock) -> (u64, u64) {
    let mut insns = 0u64;
    let mut cyc = 0u64;
    for insn in &blk.insns {
        insns += 1;
        cyc += base_cycles(insn.op);
        match insn.op {
            Op::Bt | Op::Bf => cyc += 2,
            Op::Bts | Op::Bfs => {
                insns += 1;
                cyc += 1 + insn.slot.map_or(1, |(_, sop)| base_cycles(sop));
            }
            _ if insn.slot.is_some() => {
                insns += 1;
                cyc += insn.slot.map_or(1, |(_, sop)| base_cycles(sop));
            }
            _ => {}
        }
    }
    (insns, cyc)
}

fn emit_block(
    out: &mut String,
    blk: &BasicBlock,
    local_blocks: &BTreeMap<u32, usize>,
    pc_to_region: &BTreeMap<u32, usize>,
) {
    let _ = writeln!(out, "L_{:08x}:;", blk.start_pc);
    let (max_insns, max_cyc) = block_budget(blk);
    let _ = writeln!(
        out,
        "    if (UNLIKELY(cpu->cycles + {max_cyc}ull >= host->next_event || cpu->instructions + {max_insns}ull > host->end_insns)) {{\n\
             cpu->pc = 0x{:08x}u; host->exit_reason = EXIT_LIMIT; return;\n\
         }}",
        blk.start_pc
    );

    let mut insns_done = 0u64;
    let mut cyc_done = 0u64;
    let mut ended = false;

    for insn in &blk.insns {
        let pc = insn.pc;
        let pc4 = pc.wrapping_add(4);
        let next2 = pc.wrapping_add(2);
        let code = insn.code;
        let op = insn.op;
        let c = base_cycles(op);

        match op {
            Op::Bt | Op::Bf => {
                let target = pc4.wrapping_add(simm8(code) << 1);
                let taken_cond = if op == Op::Bt {
                    "(cpu->sr & SR_T) != 0u"
                } else {
                    "(cpu->sr & SR_T) == 0u"
                };
                let _ = writeln!(out, "    if ({taken_cond}) {{");
                emit_jump(
                    out,
                    local_blocks,
                    pc_to_region,
                    target,
                    pc,
                    insns_done + 1,
                    cyc_done + c + 2,
                    false,
                );
                let _ = writeln!(out, "    }}");
                emit_jump(
                    out,
                    local_blocks,
                    pc_to_region,
                    next2,
                    pc,
                    insns_done + 1,
                    cyc_done + c,
                    false,
                );
                ended = true;
                break;
            }
            Op::Bts | Op::Bfs => {
                let Some((sc, sop)) = insn.slot else {
                    emit_bail(out, pc, insns_done, cyc_done);
                    ended = true;
                    break;
                };
                if sop.illegal_in_slot() {
                    emit_bail(out, pc, insns_done, cyc_done);
                    ended = true;
                    break;
                }
                let target = pc4.wrapping_add(simm8(code) << 1);
                let sc_cyc = base_cycles(sop);
                let taken_cond = if op == Op::Bts {
                    "(cpu->sr & SR_T) != 0u"
                } else {
                    "(cpu->sr & SR_T) == 0u"
                };
                let _ = writeln!(out, "    if ({taken_cond}) {{");
                let mut tmp = String::new();
                if emit_simple_op(
                    &mut tmp,
                    sop,
                    sc,
                    target.wrapping_sub(2),
                    pc,
                    insns_done,
                    cyc_done,
                    "",
                    false,
                ) != Emitted::No
                {
                    let _ = write!(out, "{tmp}");
                    emit_jump(
                        out,
                        local_blocks,
                        pc_to_region,
                        target,
                        pc,
                        insns_done + 2,
                        cyc_done + c + 1 + sc_cyc,
                        sop.blocks_interrupt(),
                    );
                } else {
                    emit_bail(out, pc, insns_done, cyc_done);
                }
                let _ = writeln!(out, "    }}");
                emit_jump(
                    out,
                    local_blocks,
                    pc_to_region,
                    next2,
                    pc,
                    insns_done + 1,
                    cyc_done + c,
                    false,
                );
                ended = true;
                break;
            }
            Op::Bra | Op::Bsr | Op::Braf | Op::Bsrf | Op::Jmp | Op::Jsr | Op::Rts => {
                let Some((sc, sop)) = insn.slot else {
                    emit_bail(out, pc, insns_done, cyc_done);
                    ended = true;
                    break;
                };
                if sop.illegal_in_slot() {
                    emit_bail(out, pc, insns_done, cyc_done);
                    ended = true;
                    break;
                }
                let n = n(code);
                let sc_cyc = base_cycles(sop);
                let is_const_target = matches!(op, Op::Bra | Op::Bsr);
                if is_const_target {
                    let target = pc4.wrapping_add(sdisp12(code) << 1);
                    let extra_bail = if op == Op::Bsr {
                        "        cpu->pr = _old_pr;\n"
                    } else {
                        ""
                    };
                    let mut tmp = String::new();
                    if emit_simple_op(
                        &mut tmp,
                        sop,
                        sc,
                        target.wrapping_sub(2),
                        pc,
                        insns_done,
                        cyc_done,
                        extra_bail,
                        false,
                    ) != Emitted::No
                    {
                        if op == Op::Bsr {
                            let _ = writeln!(
                                out,
                                "    {{ uint32_t _old_pr = cpu->pr; cpu->pr = 0x{pc4:08x}u;"
                            );
                            let _ = write!(out, "{tmp}");
                            emit_jump(
                                out,
                                local_blocks,
                                pc_to_region,
                                target,
                                pc,
                                insns_done + 2,
                                cyc_done + c + sc_cyc,
                                sop.blocks_interrupt(),
                            );
                            let _ = writeln!(out, "    }}");
                        } else {
                            let _ = write!(out, "{tmp}");
                            emit_jump(
                                out,
                                local_blocks,
                                pc_to_region,
                                target,
                                pc,
                                insns_done + 2,
                                cyc_done + c + sc_cyc,
                                sop.blocks_interrupt(),
                            );
                        }
                    } else {
                        emit_bail(out, pc, insns_done, cyc_done);
                    }
                } else {
                    // Dynamic target: compute target BEFORE slot runs, and use dynamic target for PC-relative slot
                    let mut tmp = String::new();
                    // Check if slot is PC-relative (`MovWPc`, `MovLPc`, `Mova`) -> fall back if dynamic target + PC-relative slot
                    let slot_pc_rel = matches!(sop, Op::MovWPc | Op::MovLPc | Op::Mova);
                    if slot_pc_rel {
                        emit_bail(out, pc, insns_done, cyc_done);
                        ended = true;
                        break;
                    }
                    let extra_bail = if matches!(op, Op::Bsrf | Op::Jsr) {
                        "        cpu->pr = _old_pr;\n"
                    } else {
                        ""
                    };
                    if emit_simple_op(
                        &mut tmp, sop, sc, 0, pc, insns_done, cyc_done, extra_bail, false,
                    ) != Emitted::No
                    {
                        let target_expr = match op {
                            Op::Braf | Op::Bsrf => format!("0x{pc4:08x}u + cpu->r[{n}]"),
                            Op::Jmp | Op::Jsr => format!("cpu->r[{n}]"),
                            Op::Rts => "cpu->pr".to_string(),
                            _ => unreachable!(),
                        };
                        let _ = writeln!(out, "    {{ uint32_t _tgt = ({target_expr});");
                        if matches!(op, Op::Bsrf | Op::Jsr) {
                            let _ = writeln!(
                                out,
                                "      uint32_t _old_pr = cpu->pr; cpu->pr = 0x{pc4:08x}u;"
                            );
                        }
                        let _ = write!(out, "{tmp}");
                        let ib = u8::from(sop.blocks_interrupt());
                        let _ = writeln!(
                            out,
                            "      cpu->instructions += {}ull; cpu->cycles += {}ull; cpu->pc = _tgt; cpu->irq_block = {ib}; __attribute__((musttail)) return aot_dispatch(cpu, host); }}",
                            insns_done + 2,
                            cyc_done + c + sc_cyc
                        );
                    } else {
                        emit_bail(out, pc, insns_done, cyc_done);
                    }
                }
                ended = true;
                break;
            }
            Op::Rte => {
                let Some((sc, sop)) = insn.slot else {
                    emit_bail(out, pc, insns_done, cyc_done);
                    ended = true;
                    break;
                };
                if sop.illegal_in_slot() || matches!(sop, Op::MovWPc | Op::MovLPc | Op::Mova) {
                    emit_bail(out, pc, insns_done, cyc_done);
                    ended = true;
                    break;
                }
                let sc_cyc = base_cycles(sop);
                let extra_bail = "        cpu->r[15] = _old_sp; cpu->sr = _old_sr;\n";
                let mut tmp = String::new();
                if emit_simple_op(
                    &mut tmp, sop, sc, 0, pc, insns_done, cyc_done, extra_bail, false,
                ) != Emitted::No
                {
                    let _ = writeln!(
                        out,
                        "    {{ uint32_t _old_sp = cpu->r[15]; uint32_t _old_sr = cpu->sr; uint32_t _tgt, _nsr;\n\
                           if (UNLIKELY(!aot_rd32(cpu, host, _old_sp, &_tgt) || !aot_rd32(cpu, host, _old_sp + 4u, &_nsr))) {{"
                    );
                    emit_bail(out, pc, insns_done, cyc_done);
                    let _ = writeln!(
                        out,
                        "      }} cpu->r[15] = _old_sp + 8u; cpu->sr = _nsr & SR_MASK;"
                    );
                    let _ = write!(out, "{tmp}");
                    let ib = u8::from(sop.blocks_interrupt());
                    let _ = writeln!(
                        out,
                        "      cpu->instructions += {}ull; cpu->cycles += {}ull; cpu->pc = _tgt; cpu->irq_block = {ib}; __attribute__((musttail)) return aot_dispatch(cpu, host); }}",
                        insns_done + 2,
                        cyc_done + c + sc_cyc
                    );
                } else {
                    emit_bail(out, pc, insns_done, cyc_done);
                }
                ended = true;
                break;
            }
            Op::Trapa | Op::Sleep | Op::Illegal => {
                emit_bail(out, pc, insns_done, cyc_done);
                ended = true;
                break;
            }
            _ => {
                let e = emit_simple_op(out, op, code, pc, pc, insns_done, cyc_done, "", true);
                if e == Emitted::No {
                    emit_bail(out, pc, insns_done, cyc_done);
                    ended = true;
                    break;
                }
                insns_done += 1;
                cyc_done += c;
                if e == Emitted::Chip {
                    // The chip may now have a request pending or an event sooner: the
                    // interpreter goes on from the next instruction, as its own loop would
                    // stop there.
                    let ib = u8::from(op.blocks_interrupt());
                    let _ = writeln!(
                        out,
                        "    if (UNLIKELY(host->io_stop)) {{ host->io_stop = 0u; cpu->instructions += {insns_done}ull; cpu->cycles += {cyc_done}ull; cpu->pc = 0x{next2:08x}u; cpu->irq_block = {ib}; host->exit_reason = EXIT_LIMIT; return; }}"
                    );
                }
            }
        }
    }

    if !ended {
        if let Some(last) = blk.insns.last() {
            let fallthrough = last.pc.wrapping_add(2);
            let ib = last.op.blocks_interrupt();
            emit_jump(
                out,
                local_blocks,
                pc_to_region,
                fallthrough,
                last.pc,
                insns_done,
                cyc_done,
                ib,
            );
        }
    }
}

pub fn emit_sh2e_shards(d: &Discovery, num_shards: usize) -> Vec<String> {
    let mut shards = vec![String::from("#include \"common.h\"\n\n"); num_shards.max(1)];
    let n = shards.len();
    for (idx, reg) in d.regions.iter().enumerate() {
        let out = &mut shards[idx % n];
        let mut local_blocks = BTreeMap::new();
        for (bi, b) in reg.blocks.iter().enumerate() {
            local_blocks.insert(b.start_pc, bi);
        }
        let _ = writeln!(
            out,
            "void aot_reg_{}(AotCpu * restrict cpu, AotHost * restrict host) {{",
            reg.id
        );
        if reg.blocks.len() == 1 {
            let _ = writeln!(out, "    goto L_{:08x};", reg.entry_pc);
        } else {
            let _ = writeln!(out, "    switch (cpu->pc) {{");
            for b in &reg.blocks {
                let _ = writeln!(
                    out,
                    "        case 0x{:08x}u: goto L_{:08x};",
                    b.start_pc, b.start_pc
                );
            }
            let _ = writeln!(
                out,
                "        default: host->exit_reason = EXIT_DISPATCH; return;\n    }}"
            );
        }
        for b in &reg.blocks {
            emit_block(out, b, &local_blocks, &d.pc_to_region);
        }
        let _ = writeln!(out, "}}\n");
    }
    shards
}
