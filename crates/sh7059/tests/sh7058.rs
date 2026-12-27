//! Synthetic firmware only: no production ECU dump is needed.
use sh2e::Bus;
use sh7059::{Chip, Machine, Model, Region, Stop, sh7058, wdt};

fn word(f: &mut [u8], at: usize, value: u16) {
    f[at..at + 2].copy_from_slice(&value.to_be_bytes());
}
fn long(f: &mut [u8], at: usize, value: u32) {
    f[at..at + 4].copy_from_slice(&value.to_be_bytes());
}
fn image() -> Vec<u8> {
    let mut f = vec![0; sh7058::ROM_SIZE];
    long(&mut f, 0, 0x1000);
    long(&mut f, 4, 0xFFFF_C000);
    long(&mut f, 8, 0x2000);
    long(&mut f, 12, 0xFFFF_B000);
    for start in [0x1000, 0x2000] {
        word(&mut f, start, 0x7001); // ADD #1,R0
        word(&mut f, start + 2, 0xAFFD); // BRA start
        word(&mut f, start + 4, 0x0009); // NOP
    }
    f
}
fn machine() -> Machine {
    Machine::new(Chip::with_model(Model::Sh7058, &image()).unwrap(), true)
}
/// Build actual MOV.L literal loads and register stores, followed by SLEEP.
fn writes_program(writes: &[(u32, u32, usize)]) -> Machine {
    let mut f = image();
    for (k, &(addr, value, size)) in writes.iter().enumerate() {
        let pc = 0x1000 + k * 6;
        let pool = 0x1200 + k * 8;
        word(&mut f, pc, 0xD100 | ((pool - ((pc + 4) & !3)) / 4) as u16);
        word(
            &mut f,
            pc + 2,
            0xD000 | ((pool + 4 - ((pc + 6) & !3)) / 4) as u16,
        );
        word(&mut f, pc + 4, 0x2100 | size.trailing_zeros() as u16);
        long(&mut f, pool, addr);
        long(&mut f, pool + 4, value);
    }
    word(&mut f, 0x1000 + writes.len() * 6, 0x001B);
    Machine::new(Chip::with_model(Model::Sh7058, &f).unwrap(), true)
}

#[test]
fn memory_boundaries_loading_and_cached_instruction_fetch() {
    let mut m = machine();
    for (address, region) in [
        (0, Region::Rom(0)),
        (0xFFFFF, Region::Rom(0xFFFFF)),
        (0x100000, Region::Unmapped),
        (0xFFFEFFFF, Region::Unmapped),
        (0xFFFF0000, Region::Ram(0)),
        (0xFFFFBFFF, Region::Ram(0xBFFF)),
        (0xFFFFC000, Region::Io(0)),
        (u32::MAX, Region::Io(0x3FFF)),
    ] {
        assert_eq!(m.chip.region(address), region);
    }
    assert!(Chip::with_model(Model::Sh7058, &vec![0; sh7059::ROM_SIZE]).is_err());
    assert_eq!(m.cpu.pc, 0x1000);
    assert_eq!(m.cpu.r[15], 0xFFFFC000);
    assert_eq!(m.chip.read16(sh7059::HUDI_SDIR + 2), 0x0B01);
    assert_eq!(m.run_until(3), Stop::Count);
    assert_eq!(m.cpu.r[0], 1);
    // Debugger edits must update the instruction cache as well as the byte view.
    m.chip.poke_rom(0x1001, 2);
    m.run(3);
    assert_eq!(m.cpu.r[0], 3);
    m.cpu.pc = sh7058::RAM_BASE;
    m.chip.write16(sh7058::RAM_BASE, 0xE52A); // MOV #42,R5
    m.step();
    assert_eq!(m.cpu.r[5], 42);
    m.chip.write32(sh7058::RAM_BASE - 4, 42);
    assert_eq!(m.chip.read32(sh7058::RAM_BASE - 4), 0);
    assert!(!m.chip.poke_ram(sh7058::RAM_BASE - 1, 1));
    assert_eq!(m.chip.read32(0xFFFF0000), 0xE52A0000);
}

#[test]
fn startup_registers_match_the_manual() {
    let mut m = machine();
    for r in sh7058::REGISTERS {
        if let Some(value) = r.reset {
            let actual = (0..r.bytes).fold(0u32, |v, i| {
                v << 8 | m.chip.read8(r.address + i as u32) as u32
            });
            assert_eq!(actual, value, "{} (manual p. {})", r.name, r.page);
        }
    }
    for addr in sh7058::ADTRGR {
        assert_eq!(m.chip.read8(addr), 0xFF);
    }
    m.chip.write16(sh7059::HUDI_SDIR, 0);
    assert_eq!(m.chip.read16(sh7059::HUDI_SDIR), 0xE000);
}

#[test]
fn firmware_drives_adc_dma_sci_and_atu() {
    let mut m = writes_program(&[
        (0xFFFF0000, 0x12345678, 4),
        (0xFFFF_ECB0, 1, 2), // DMAOR
        (0xFFFF_ECC0, 0xFFFF0000, 4),
        (0xFFFF_ECC4, 0xFFFF0010, 4),
        (0xFFFF_ECC8, 4, 4),
        (0xFFFF_ECCC, 0x001F0129, 4), // auto, fixed source, increment destination
        (0xFFFF_F819, 0x20, 1),       // A/D0 start
        (0xFFFF_F000, 0x80, 1),       // SCI0 synchronous
        (0xFFFF_F001, 0, 1),          // BRR
        (0xFFFF_F002, 0x30, 1),       // TE/RE
        (0xFFFF_F003, 0x5A, 1),
        (0xFFFF_F004, 0, 1), // TDRE clear starts transmit
        (0xFFFF_F42A, 2, 1), // TI0A falling input capture
        (0xFFFF_F401, 1, 1), // ATU channel 0 start
    ]);
    m.chip.adc.input[0] = 0x155;
    m.chip.sci.ch[0].peer = Box::new(sh7059::sci::Fixed(0xA5));
    m.chip.set_stimulus(Box::new(sh7059::pins::Script(
        std::collections::VecDeque::from([sh7059::pins::Edge {
            at: 2000,
            pin: sh7059::pins::Pin::Ti0(0),
            high: false,
        }]),
    )));
    m.run(43); // register stores and SLEEP; do not wait for perpetual timer overflows
    m.chip.now = 2000;
    m.chip.advance();
    assert_eq!(m.cpu.exceptions, 0);
    for addr in (0xFFFF0010..0xFFFF0020).step_by(4) {
        assert_eq!(m.chip.read32(addr), 0x12345678);
    }
    assert_eq!(m.chip.read32(0xFFFF_ECC8), 0);
    assert_eq!(m.chip.read16(0xFFFF_F800), 0x155 << 6);
    assert_eq!(m.chip.read8(0xFFFF_F005), 0xA5);
    assert_eq!(m.chip.sci.ch[0].sent, [0x5A]);
    assert!(
        m.chip.read32(0xFFFF_F434) > 0,
        "ICR0A captures the running counter"
    );
}

#[test]
fn can_mailbox_round_trip_and_prohibited_mode() {
    let mut m = writes_program(&[
        (0xFFFF_D000, 0, 2),      // leave reset
        (0xFFFF_D120, 0x3210, 2), // mailbox1 standard ID 0x321
        (0xFFFF_D124, 2, 2),      // transmit, DLC2
        (0xFFFF_D128, 0x1234, 2),
        (0xFFFF_D022, 2, 2), // TXPR0 mailbox1
    ]);
    m.run(100);
    let (_, sent) = m.chip.hcan.ch[0].outbox.pop_front().unwrap();
    assert_eq!(sent.id, 0x321);
    assert_eq!(&sent.data[..2], &[0x12, 0x34]);
    let mb = 0xFFFF_D140; // mailbox2
    m.chip.write16(mb, 0x4560);
    m.chip.write16(mb + 4, 0x0200);
    let f = sh7059::hcan::Frame::standard(0x456, &[9, 8]);
    assert_eq!(m.chip.can_deliver(0, &f), Some(2));
    assert_eq!(m.chip.read16(mb + 8), 0x0908);
    m.chip.write16(0xFFFF_D042, 4);
    m.chip.write16(mb + 4, 0x0300);
    assert_eq!(m.chip.can_deliver(0, &f), None);
}

#[test]
fn watchdog_keys_widths_divisors_servicing_and_interval_flags() {
    for (cks, divisor) in wdt::DIVISORS.into_iter().enumerate() {
        let mut m = machine();
        m.chip.write8(wdt::BASE, 0x20);
        m.chip.write32(wdt::BASE, 0xA520);
        m.chip.write16(wdt::BASE, 0xFF20);
        assert_eq!(m.chip.read8(wdt::BASE), 0x18);
        assert_eq!(m.chip.unsupported_accesses, 2);
        m.chip.write16(wdt::BASE, 0xA538 | cks as u16);
        m.chip.now = 255 * divisor;
        assert_eq!(m.chip.read8(wdt::TCNT), 255);
        m.chip.write16(wdt::BASE, 0x5A00); // service
        m.chip.now += 255 * divisor;
        assert_eq!(m.chip.read8(wdt::TCNT), 255);
        assert_eq!(m.chip.read8(wdt::BASE) & 0x80, 0);
        m.chip.write16(0xFFFF_ED16, 0x0050); // IPRL WDT level5
        m.chip.now += divisor;
        m.chip.advance();
        assert_eq!(m.chip.pending, (5, 224));
        // No read of OVF=1 yet: writing zero cannot clear it.
        m.chip.write16(wdt::BASE, 0xA538 | cks as u16);
        assert_eq!(m.chip.pending, (5, 224));
        assert_eq!(m.chip.read8(wdt::BASE) & 0x80, 0x80);
        m.chip.write16(wdt::BASE, 0xA538 | cks as u16);
        assert_eq!(m.chip.pending, (0, 0));
        m.chip.write16(wdt::BASE, 0xA518);
        assert_eq!(m.chip.read8(wdt::TCNT), 0);
    }
}

#[test]
fn watchdog_without_reset_stops_and_latches_overflow() {
    let mut m = machine();
    m.chip.write16(wdt::BASE, 0xA578); // watchdog, fastest clock
    m.chip.now = 512;
    m.chip.advance();
    assert_eq!(m.chip.wdt.output_until, 640);
    assert_eq!(m.chip.wdt.reset, None);
    assert_eq!(m.chip.read8(wdt::BASE), 0x18);
    m.chip.write16(wdt::RSTCSR_WRITE, 0xA500); // no prior flag read
    assert_eq!(m.chip.read8(wdt::RSTCSR_READ), 0x9F);
    m.chip.write16(wdt::RSTCSR_WRITE, 0x5A60); // controls preserve WOVF
    assert_eq!(m.chip.read8(wdt::RSTCSR_READ), 0xFF);
    m.chip.write16(wdt::RSTCSR_WRITE, 0xA500);
    assert_eq!(m.chip.read8(wdt::RSTCSR_READ), 0x7F);
    assert_eq!(m.reset_count, 0);
}

#[test]
fn watchdog_reset_retention_vectors_time_and_debugging() {
    for (control, cause, pc, sp) in [
        (0x5A40, wdt::ResetCause::WatchdogPowerOn, 0x1000, 0xFFFFC000),
        (0x5A60, wdt::ResetCause::WatchdogManual, 0x2000, 0xFFFFB000),
    ] {
        let mut m = machine();
        m.chip.write32(sh7058::RAM_BASE, 0xDEADBEEF);
        m.chip.write16(0xFFFF_F766, 0x1234); // PJIOR
        m.chip.write16(0xFFFF_F76C, 0x5678); // PJDR
        m.chip.write8(sh7058::ADTRGR[0], 0x12);
        m.chip.write16(0xFFFF_F716, 123);
        m.chip.write16(0xFFFF_F710, 1);
        m.chip.write16(0xFFFF_ED12, 0x5000);
        m.chip.write16(wdt::RSTCSR_WRITE, control);
        m.chip.write16(wdt::BASE, 0xA578);
        m.breakpoints.push(pc);
        // The reset entry must be visible before its first instruction executes.
        for _ in 0..2000 {
            if m.reset_count != 0 {
                break;
            }
            assert!(m.step());
        }
        assert_eq!(m.reset_count, 1);
        assert_eq!(m.last_reset, Some(cause));
        assert_eq!(m.cpu.pc, pc);
        assert_eq!(m.cpu.r[15], sp);
        assert!(m.cpu.cycles >= 1024);
        assert!(m.cpu.instructions > 0);
        assert_eq!(m.cpu.sr & 0xF0, 0xF0);
        assert_eq!(m.chip.read32(sh7058::RAM_BASE), 0xDEADBEEF);
        assert_eq!(m.chip.read16(0xFFFF_F766), 0x1234);
        assert_eq!(m.chip.read16(0xFFFF_F76C), 0x5678);
        assert_eq!(m.chip.read16(0xFFFF_ED12), 0);
        assert_eq!(m.chip.read16(sh7059::HUDI_SDIR + 2), 0x0B01);
        if cause == wdt::ResetCause::WatchdogManual {
            assert_eq!(m.chip.read16(0xFFFF_F716), 123);
            assert_eq!(m.chip.read8(sh7058::ADTRGR[0]), 0x12);
        } else {
            assert_eq!(m.chip.read16(0xFFFF_F716), 0xFFFF);
            assert_eq!(m.chip.read8(sh7058::ADTRGR[0]), 0xFF);
        }
        assert_eq!(m.chip.read8(wdt::RSTCSR_READ) & 0x80, 0x80);
        let before = (m.cpu.cycles, m.cpu.instructions);
        m.run(10);
        assert!(m.cpu.cycles > before.0 && m.cpu.instructions > before.1);
    }
}

#[test]
fn firmware_can_enable_watchdog_and_run_across_repeated_resets() {
    let mut m = writes_program(&[(wdt::RSTCSR_WRITE, 0x5A40, 2), (wdt::BASE, 0xA578, 2)]);
    m.run(100);
    assert!(m.reset_count >= 2);
    assert!(m.cpu.instructions >= 100);
    assert_eq!(m.cpu.exceptions, 0);
}

#[test]
fn unsupported_register_accesses_are_bounded_and_have_instruction_context() {
    let mut m = writes_program(&[(0xFFFF_E804, 0x5A, 1)]);
    m.run(10);
    assert_eq!(m.chip.unsupported_accesses, 1);
    assert_eq!(m.chip.unsupported[0].pc, 0x1004);
    assert_eq!(m.chip.unsupported[0].addr, 0xFFFF_E804);
    for i in 0..100 {
        m.chip.read8(0xFFFF_E900 + i);
    }
    assert_eq!(m.chip.unsupported.len(), 64);
}

#[test]
fn the_sh7059s_flash_controller_does_not_answer() {
    // What programs a page past this chip's flash on an SH7059.
    let mut m = machine();
    let ram = vec![0u8; sh7058::RAM_SIZE];
    for (addr, value) in [(0xFFFF_E801, 1), (0xFFFF_E804, 0xA5), (0xFFFF_E800, 1)] {
        m.chip.write8(addr, value);
    }
    assert!(m.chip.ram() == ram, "nothing is copied to RAM");
    m.chip.write8(0xFFFF_E804, 0x5A);
    m.chip.write32(0xFFFF_E810, sh7058::RAM_BASE);
    m.chip.write32(0xFFFF_E814, 0x0010_0000);
    m.chip.write32(0xFFFF_E818, 2);
    m.chip.write32(0xFFFF_E818, 1);
    assert_eq!(m.chip.flash.changes() + m.chip.flash.refused, 0);
    assert!(m.chip.unsupported_accesses >= 8);
    assert!(m.chip.rom() == image());
}

#[test]
fn interval_interrupt_wakes_sleeping_cpu_and_returns() {
    let mut m = writes_program(&[
        (0xFFFF_ED16, 0x0050, 2),
        (wdt::BASE, 0xA53D, 2), // interval mode, φ/1024
    ]);
    // Replace SLEEP with unmask; SLEEP; BRA SLEEP; NOP.
    for (i, code) in [0xE000u16, 0x400E, 0x001B, 0xAFFD, 0x0009]
        .into_iter()
        .enumerate()
    {
        for (j, b) in code.to_be_bytes().into_iter().enumerate() {
            m.chip.poke_rom(0x100C + (2 * i + j) as u32, b);
        }
    }
    for (i, b) in 0x2000u32.to_be_bytes().into_iter().enumerate() {
        m.chip.poke_rom(224 * 4 + i as u32, b);
    }
    // ADD #1,R8; MOV.B @R1,R0 (read OVF); MOV.L literal,R0;
    // MOV.W R0,@R1 (clear OVF); RTE; NOP.
    for (i, code) in [0x7801u16, 0x6010, 0xD03E, 0x2101, 0x002B, 0x0009]
        .into_iter()
        .enumerate()
    {
        for (j, b) in code.to_be_bytes().into_iter().enumerate() {
            m.chip.poke_rom(0x2000 + (2 * i + j) as u32, b);
        }
    }
    for (j, b) in 0xA53Du32.to_be_bytes().into_iter().enumerate() {
        m.chip.poke_rom(0x2100 + j as u32, b);
    }
    for _ in 0..1000 {
        if m.cpu.r[8] >= 3 {
            break;
        }
        assert!(m.step());
    }
    assert_eq!(m.cpu.r[8], 3);
    assert_eq!(m.interrupts[224], 3);
    assert_eq!(m.cpu.exceptions, 3);
    assert_eq!(m.reset_count, 0);
    assert!(m.cpu.cycles >= 3 * 256 * 1024);
}

#[test]
fn watchdog_reset_wins_over_a_simultaneous_timer_interrupt() {
    let mut m = machine();
    m.cpu.sr = 0;
    m.chip.write16(0xFFFF_ED12, 0x0F00); // CMT0 level15
    m.chip.write16(0xFFFF_F716, 15); // 16 counts × 32 cycles = 512
    m.chip.write16(0xFFFF_F712, 0x40);
    m.chip.write16(0xFFFF_F710, 1);
    m.chip.write16(wdt::RSTCSR_WRITE, 0x5A40);
    m.chip.write16(wdt::BASE, 0xA578); // 256 counts × 2 cycles = 512
    for _ in 0..1000 {
        if m.reset_count != 0 {
            break;
        }
        assert!(m.step());
    }
    assert_eq!(m.reset_count, 1);
    assert_eq!(m.interrupts[188], 0);
    assert_eq!(m.cpu.pc, 0x1000);
}

#[test]
fn watchdog_reads_reach_memory_watchpoints() {
    let mut m = writes_program(&[]);
    // MOV.L literal,R1; MOV.B @R1,R0; SLEEP
    for (i, code) in [0xD13Fu16, 0x6010, 0x001B].into_iter().enumerate() {
        for (j, b) in code.to_be_bytes().into_iter().enumerate() {
            m.chip.poke_rom(0x1000 + (i * 2 + j) as u32, b);
        }
    }
    for (j, b) in wdt::BASE.to_be_bytes().into_iter().enumerate() {
        m.chip.poke_rom(0x1100 + j as u32, b);
    }
    m.chip.watch = Some(Box::new(sh7059::debug::Watch::new(
        vec![sh7059::debug::Watchpoint {
            start: wdt::BASE,
            end: wdt::BASE + 1,
            read: true,
            write: false,
            stop: true,
        }],
        4,
    )));
    assert_eq!(m.run_until(10), Stop::Watch);
    let hits = &m.chip.watch.as_ref().unwrap().hits;
    assert_eq!(hits[0].pc, 0x1002);
    assert_eq!(hits[0].value, 0x18);
}
