//! A synthetic firmware: a small SH-2E program written for this test, so the whole chip
//! (CPU, vectors, interrupt controller, timers, DMA, A/D, CAN, SCI, ATU-II captures on
//! channels 0 and 3) is exercised in CI without a
//! real dump. Each check writes its result to a byte of RAM (1 = passed); the test reads
//! them back.
//!
//! The program is assembled here, by a few helpers that emit the instruction words, so it
//! carries no third-party code and no toolchain.

use sh7059::{Machine, Sh7059};
use std::collections::HashMap;

/// Where the results go: one byte per check, 1 when it passed.
const RESULTS: u32 = 0xFFFF_A000;
/// The interrupt counter the CMT handler increments.
const TICKS: u32 = 0xFFFF_A010;
/// DMA source and destination buffers.
const DMA_SRC: u32 = 0xFFFF_A100;
const DMA_DST: u32 = 0xFFFF_A200;
/// The checks, by result byte.
const CHECKS: [&str; 9] = [
    "reset vectors",
    "CMT interrupts wake SLEEP",
    "DMA memory to memory",
    "A/D single conversion",
    "HCAN0 transmits a mailbox",
    "SCI3 synchronous exchange",
    "ATU-II TI0A input captures",
    "ATU-II TIO3A captures into GR3A",
    "done",
];
const DONE: u32 = 8;
/// The frame the program sends on HCAN0: an OBD request for the engine speed.
const CAN_ID: u32 = 0x7E0;
const CAN_DATA: [u8; 3] = [0x02, 0x01, 0x0C];

const MAIN: u32 = 0x1000;
const CMT_HANDLER: u32 = 0x1800;
const CMTI0_VECTOR: u32 = 188;
const STACK: u32 = 0xFFFF_BFA0;
const AN0_INPUT: u16 = 0x155;
/// The byte the program sends on SCI3, and the one the peer shifts back.
const SCI_TX: u8 = 0xA5;
const SCI_RX: u8 = 0x5A;
/// The two rising edges on TI0A, in CPU cycles: TCNT0 at Pφ (4 cycles a count) must
/// capture them `CAPTURE_GAP / 4` counts apart.
const EDGE0: u64 = 1_000_000;
const CAPTURE_GAP: u64 = 40_000;
/// The two rising edges on TIO3A, the same gap apart: TCNT3 at Pφ must capture them into
/// GR3A `CAPTURE_GAP / 4` counts apart too.
const EDGE3: u64 = 1_100_000;

/// A minimal assembler: instruction words from an origin, labels and branch fix-ups.
struct Asm {
    org: u32,
    w: Vec<u16>,
    labels: HashMap<&'static str, u32>,
    /// (word index, label, displacement bits: 8 for BT/BF, 12 for BRA)
    fixups: Vec<(usize, &'static str, u32)>,
}

impl Asm {
    fn new(org: u32) -> Self {
        Self {
            org,
            w: Vec::new(),
            labels: HashMap::new(),
            fixups: Vec::new(),
        }
    }
    fn pc(&self) -> u32 {
        self.org + 2 * self.w.len() as u32
    }
    fn op(&mut self, w: u16) {
        self.w.push(w);
    }
    fn label(&mut self, l: &'static str) {
        self.labels.insert(l, self.pc());
    }
    /// Rn = v: MOV #imm when it fits, else MOV.L @(disp,PC) with the literal placed right
    /// after, jumped over.
    fn li(&mut self, n: u16, v: u32) {
        if (v as i32) >= -128 && (v as i32) <= 127 {
            self.op(0xE000 | n << 8 | (v as u8 as u16));
            return;
        }
        let pc = self.pc();
        let pool = (pc + 6 + 3) & !3;
        let d = (pool - ((pc & !3) + 4)) / 4;
        self.op(0xD000 | n << 8 | d as u16);
        let bra = self.pc();
        let after = pool + 4;
        self.op(0xA000 | (((after - (bra + 4)) / 2) as u16 & 0xFFF));
        self.op(0x0009); // NOP in the delay slot
        while self.pc() < pool {
            self.op(0x0009);
        }
        self.op((v >> 16) as u16);
        self.op(v as u16);
    }
    fn mov_b_store(&mut self, m: u16, n: u16) {
        self.op(0x2000 | n << 8 | m << 4); // MOV.B Rm,@Rn
    }
    fn mov_w_store(&mut self, m: u16, n: u16) {
        self.op(0x2001 | n << 8 | m << 4);
    }
    fn mov_l_store(&mut self, m: u16, n: u16) {
        self.op(0x2002 | n << 8 | m << 4);
    }
    fn mov_b_load(&mut self, m: u16, n: u16) {
        self.op(0x6000 | n << 8 | m << 4); // MOV.B @Rm,Rn
    }
    fn mov_w_load(&mut self, m: u16, n: u16) {
        self.op(0x6001 | n << 8 | m << 4);
    }
    fn mov_l_load(&mut self, m: u16, n: u16) {
        self.op(0x6002 | n << 8 | m << 4);
    }
    fn extu_w(&mut self, m: u16, n: u16) {
        self.op(0x600D | n << 8 | m << 4); // EXTU.W Rm,Rn
    }
    fn sub(&mut self, m: u16, n: u16) {
        self.op(0x3008 | n << 8 | m << 4); // SUB Rm,Rn: Rn -= Rm
    }
    fn cmp_eq(&mut self, m: u16, n: u16) {
        self.op(0x3000 | n << 8 | m << 4);
    }
    fn add_imm(&mut self, n: u16, i: i8) {
        self.op(0x7000 | n << 8 | (i as u8 as u16));
    }
    fn tst_r0(&mut self, i: u8) {
        self.op(0xC800 | i as u16);
    }
    fn and_r0(&mut self, i: u8) {
        self.op(0xC900 | i as u16);
    }
    fn branch(&mut self, base: u16, l: &'static str, bits: u32) {
        self.fixups.push((self.w.len(), l, bits));
        self.op(base);
    }
    fn bt(&mut self, l: &'static str) {
        self.branch(0x8900, l, 8);
    }
    fn bf(&mut self, l: &'static str) {
        self.branch(0x8B00, l, 8);
    }
    fn bra(&mut self, l: &'static str) {
        self.branch(0xA000, l, 12);
        self.op(0x0009);
    }
    /// Writes 1 to result byte `k`.
    fn pass(&mut self, k: u32) {
        self.li(1, RESULTS + k);
        self.li(0, 1);
        self.mov_b_store(0, 1);
    }
    fn words(mut self) -> (u32, Vec<u16>) {
        for (i, l, bits) in std::mem::take(&mut self.fixups) {
            let at = self.org + 2 * i as u32;
            let t = self.labels[l];
            let d = (t as i64 - (at as i64 + 4)) / 2;
            let mask = (1i64 << bits) - 1;
            assert!(
                d >= -(1 << (bits - 1)) && d < (1 << (bits - 1)),
                "branch to {l} out of range"
            );
            self.w[i] |= (d & mask) as u16;
        }
        (self.org, self.w)
    }
}

fn program() -> Vec<u8> {
    let mut flash = vec![0xFFu8; sh7059::ROM_SIZE];
    let put32 = |f: &mut Vec<u8>, a: u32, v: u32| {
        f[a as usize..a as usize + 4].copy_from_slice(&v.to_be_bytes())
    };
    put32(&mut flash, 0, MAIN);
    put32(&mut flash, 4, STACK);
    put32(&mut flash, CMTI0_VECTOR * 4, CMT_HANDLER);

    let mut a = Asm::new(MAIN);
    // 0: the CPU started at the reset vector with the stack from vector 1.
    a.li(1, STACK);
    a.op(0x60F3); // MOV R15,R0
    a.cmp_eq(1, 0);
    a.bf("no_vectors");
    a.pass(0);
    a.label("no_vectors");

    // 1: CMT0 every 100 counts, its interrupt at level 5; SLEEP until three have come.
    a.li(0, 0);
    a.op(0x400E); // LDC R0,SR: interrupt mask 0
    a.li(1, 0xFFFF_ED12); // IPRJ: CMTI0 in bits 11..8
    a.li(0, 0x0500);
    a.mov_w_store(0, 1);
    a.li(1, 0xFFFF_F716); // CMCOR0
    a.li(0, 100);
    a.mov_w_store(0, 1);
    a.li(1, 0xFFFF_F712); // CMCSR0: CMIE, Pφ/8
    a.li(0, 0x40);
    a.mov_w_store(0, 1);
    a.li(1, 0xFFFF_F710); // CMSTR: start channel 0
    a.li(0, 1);
    a.mov_w_store(0, 1);
    a.li(2, TICKS);
    a.li(3, 3);
    a.label("sleep");
    a.op(0x001B); // SLEEP
    a.mov_l_load(2, 0);
    a.cmp_eq(3, 0);
    a.bf("sleep");
    a.li(1, 0xFFFF_F710); // stop the timer
    a.li(0, 0);
    a.mov_w_store(0, 1);
    a.pass(1);

    // 2: DMA channel 0, auto request, 4 longwords from DMA_SRC to DMA_DST.
    a.li(1, DMA_SRC);
    for k in 0..4u32 {
        a.li(0, 0x1234_5600 + k);
        a.mov_l_store(0, 1);
        a.add_imm(1, 4);
    }
    a.li(1, 0xFFFF_ECC0); // SAR0
    a.li(0, DMA_SRC);
    a.mov_l_store(0, 1);
    a.li(1, 0xFFFF_ECC4); // DAR0
    a.li(0, DMA_DST);
    a.mov_l_store(0, 1);
    a.li(1, 0xFFFF_ECC8); // DMATCR0
    a.li(0, 4);
    a.mov_l_store(0, 1);
    a.li(1, 0xFFFF_ECCC); // CHCR0: auto request, both addresses incremented, longwords, DE
    a.li(0, 0x001F_1121);
    a.mov_l_store(0, 1);
    a.li(1, 0xFFFF_ECB0); // DMAOR: DME
    a.li(0, 1);
    a.mov_w_store(0, 1);
    a.li(1, 0xFFFF_ECCC);
    a.label("dma_wait");
    a.mov_l_load(1, 0);
    a.tst_r0(2); // TE
    a.bt("dma_wait");
    a.li(1, DMA_DST + 12);
    a.mov_l_load(1, 0);
    a.li(2, 0x1234_5603);
    a.cmp_eq(2, 0);
    a.bf("no_dma");
    a.li(1, DMA_DST);
    a.mov_l_load(1, 0);
    a.li(2, 0x1234_5600);
    a.cmp_eq(2, 0);
    a.bf("no_dma");
    a.pass(2);
    a.label("no_dma");

    // 3: A/D0, single mode, AN0: start, wait for ADF, check ADDR0.
    a.li(1, 0xFFFF_F818); // ADCSR0: single, AN0
    a.li(0, 0);
    a.mov_b_store(0, 1);
    a.li(1, 0xFFFF_F819); // ADCR0: ADST
    a.li(0, 0x20);
    a.mov_b_store(0, 1);
    a.li(1, 0xFFFF_F818);
    a.label("ad_wait");
    a.mov_b_load(1, 0);
    a.tst_r0(0x80); // ADF
    a.bt("ad_wait");
    a.li(1, 0xFFFF_F800); // ADDR0
    a.mov_w_load(1, 0);
    a.li(2, ((AN0_INPUT as u32) << 6) as u16 as i16 as i32 as u32);
    a.cmp_eq(2, 0);
    a.bf("no_ad");
    a.pass(3);
    a.label("no_ad");

    // 4: HCAN0 out of reset, mailbox 1 with a standard frame, TXPR, wait for TXACK.
    a.li(1, 0xFFFF_D000); // MCR0: clear the reset request
    a.li(0, 0);
    a.mov_w_store(0, 1);
    a.li(1, 0xFFFF_D120); // mailbox 1 control 0: standard ID in bits 14..4
    a.li(0, CAN_ID << 4);
    a.mov_w_store(0, 1);
    a.li(1, 0xFFFF_D122); // control 1: no extended ID bits
    a.li(0, 0);
    a.mov_w_store(0, 1);
    a.li(1, 0xFFFF_D124); // MBC = 000 (transmit), DLC
    a.li(0, CAN_DATA.len() as u32);
    a.mov_w_store(0, 1);
    a.li(1, 0xFFFF_D128); // data bytes 0..3
    a.li(
        0,
        u32::from_be_bytes([CAN_DATA[0], CAN_DATA[1], CAN_DATA[2], 0]),
    );
    a.mov_l_store(0, 1);
    a.li(1, 0xFFFF_D020); // TXPR1:TXPR0, mailbox 1
    a.li(0, 2);
    a.mov_l_store(0, 1);
    a.li(1, 0xFFFF_D030); // TXACK
    a.label("can_wait");
    a.mov_l_load(1, 0);
    a.tst_r0(2);
    a.bt("can_wait");
    a.pass(4);

    // 5: SCI3, clocked synchronous at BRR 4: one byte out, the peer's byte in RDR.
    a.li(1, 0xFFFF_F018); // SMR3: synchronous, Pφ
    a.li(0, 0x80);
    a.mov_b_store(0, 1);
    a.li(1, 0xFFFF_F019); // BRR3
    a.li(0, 4);
    a.mov_b_store(0, 1);
    a.li(1, 0xFFFF_F01A); // SCR3: TE, RE
    a.li(0, 0x30);
    a.mov_b_store(0, 1);
    a.li(1, 0xFFFF_F01B); // TDR3
    a.li(0, SCI_TX as u32);
    a.mov_b_store(0, 1);
    a.li(1, 0xFFFF_F01C); // SSR3: clear TDRE to send
    a.mov_b_load(1, 0);
    a.and_r0(0x7F);
    a.mov_b_store(0, 1);
    a.label("sci_wait");
    a.mov_b_load(1, 0);
    a.tst_r0(0x40); // RDRF
    a.bt("sci_wait");
    a.li(1, 0xFFFF_F01D); // RDR3
    a.mov_b_load(1, 0);
    a.li(2, SCI_RX as u32);
    a.cmp_eq(2, 0);
    a.bf("no_sci");
    a.pass(5);
    a.label("no_sci");

    // 6: ATU-II channel 0: TCNT0 at Pφ, TI0A captures rising edges into ICR0A. Two
    // captures, ICF0A cleared in between; their difference is the edge interval.
    a.li(1, 0xFFFF_F404); // PSCR1 = 0: φ' = Pφ
    a.li(0, 0);
    a.mov_b_store(0, 1);
    a.li(1, 0xFFFF_F42A); // TIOR0: IO0A = 01, rising edge
    a.li(0, 1);
    a.mov_b_store(0, 1);
    a.li(1, 0xFFFF_F401); // TSTR1: STR0
    a.li(0, 1);
    a.mov_b_store(0, 1);
    a.li(1, 0xFFFF_F42C); // TSR0
    a.li(3, 0xFFFF_F434); // ICR0A
    a.label("icf_wait1");
    a.mov_w_load(1, 0);
    a.tst_r0(1); // ICF0A
    a.bt("icf_wait1");
    a.mov_l_load(3, 4);
    a.and_r0(0xFE); // clear ICF0A
    a.mov_w_store(0, 1);
    a.label("icf_wait2");
    a.mov_w_load(1, 0);
    a.tst_r0(1);
    a.bt("icf_wait2");
    a.mov_l_load(3, 5);
    a.sub(4, 5);
    a.li(2, (CAPTURE_GAP / 4) as u32);
    a.cmp_eq(2, 5);
    a.bf("no_capture");
    a.pass(6);
    a.label("no_capture");

    // 7: ATU-II channel 3: TCNT3 at Pφ, GR3A an input capture of TIO3A's rising edges.
    a.li(1, 0xFFFF_F4AC); // TCR3: φ'
    a.li(0, 0);
    a.mov_b_store(0, 1);
    a.li(1, 0xFFFF_F4AB); // TIOR3A: IO3A = 100, capture on the rising edge
    a.li(0, 0x04);
    a.mov_b_store(0, 1);
    a.li(1, 0xFFFF_F401); // TSTR1: STR0 and STR3
    a.li(0, 0x11);
    a.mov_b_store(0, 1);
    a.li(1, 0xFFFF_F480); // TSR3
    a.li(3, 0xFFFF_F4A2); // GR3A
    a.label("imf_wait1");
    a.mov_w_load(1, 0);
    a.tst_r0(1); // IMF3A
    a.bt("imf_wait1");
    a.mov_w_load(3, 4);
    a.extu_w(4, 4);
    a.and_r0(0xFE); // clear IMF3A
    a.mov_w_store(0, 1);
    a.label("imf_wait2");
    a.mov_w_load(1, 0);
    a.tst_r0(1);
    a.bt("imf_wait2");
    a.mov_w_load(3, 5);
    a.extu_w(5, 5);
    a.sub(4, 5);
    a.extu_w(5, 5); // TCNT3 is 16 bits: the difference modulo 2^16
    a.li(2, (CAPTURE_GAP / 4) as u32);
    a.cmp_eq(2, 5);
    a.bf("no_gr_capture");
    a.pass(7);
    a.label("no_gr_capture");

    a.pass(DONE);
    a.label("end");
    a.bra("end");
    let (org, words) = a.words();
    for (i, w) in words.iter().enumerate() {
        let at = (org + 2 * i as u32) as usize;
        flash[at..at + 2].copy_from_slice(&w.to_be_bytes());
    }

    // The CMT0 handler: clear CMF (read, then write it 0), count, return.
    let mut h = Asm::new(CMT_HANDLER);
    h.op(0x2F06); // MOV.L R0,@-R15
    h.op(0x2F16); // MOV.L R1,@-R15
    h.li(1, 0xFFFF_F712);
    h.mov_w_load(1, 0);
    h.and_r0(0x7F); // CMF = 0
    h.mov_w_store(0, 1);
    h.li(1, TICKS);
    h.mov_l_load(1, 0);
    h.add_imm(0, 1);
    h.mov_l_store(0, 1);
    h.op(0x61F6); // MOV.L @R15+,R1
    h.op(0x60F6); // MOV.L @R15+,R0
    h.op(0x002B); // RTE
    h.op(0x0009);
    let (org, words) = h.words();
    for (i, w) in words.iter().enumerate() {
        let at = (org + 2 * i as u32) as usize;
        flash[at..at + 2].copy_from_slice(&w.to_be_bytes());
    }
    flash
}

#[test]
fn the_synthetic_firmware_passes_every_check() {
    let mut chip = Sh7059::new(&program()).unwrap();
    chip.adc.input[0] = AN0_INPUT;
    chip.sci.ch[3].peer = Box::new(sh7059::sci::Fixed(SCI_RX));
    let edge = |at, pin| sh7059::pins::Edge {
        at,
        pin,
        high: true,
    };
    let (ti0a, tio3a) = (sh7059::pins::Pin::Ti0(0), sh7059::pins::Pin::Tio(3, 0));
    chip.set_stimulus(Box::new(sh7059::pins::Script(
        [
            edge(EDGE0, ti0a),
            edge(EDGE0 + CAPTURE_GAP, ti0a),
            edge(EDGE3, tio3a),
            edge(EDGE3 + CAPTURE_GAP, tio3a),
        ]
        .into(),
    )));
    let mut m = Machine::new(chip, true);
    m.run(3_000_000);
    let failed: Vec<&str> = CHECKS
        .iter()
        .enumerate()
        .filter(|&(k, _)| m.chip.peek(RESULTS + k as u32) != 1)
        .map(|(_, c)| *c)
        .collect();
    assert!(
        failed.is_empty(),
        "failed: {failed:?}; ticks {}",
        m.chip.peek(TICKS + 3)
    );
    // The frame went out on the bus as the mailbox held it.
    let sent: Vec<_> = m.chip.hcan.ch[0].outbox.iter().map(|&(_, f)| f).collect();
    assert_eq!(sent.len(), 1, "{sent:?}");
    let f = sent[0];
    assert_eq!((f.id, f.extended, f.remote), (CAN_ID, false, false));
    assert_eq!(&f.data[..f.dlc as usize], &CAN_DATA);
    assert_eq!(m.chip.sci.ch[3].sent, [SCI_TX]);
    assert_eq!(m.chip.atu.captures, 4);
}
