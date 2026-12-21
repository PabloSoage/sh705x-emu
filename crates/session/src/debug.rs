//! What a debugger front end shows of the machine, the same in the desktop window, the
//! Android app and the MCP server: the CAN frames on HCAN0 and who sent them, an ELM327
//! console over the emulated bus, the disassembly around an address, the registers, a
//! memory window and the interrupts taken.

use crate::Session;
use bridge::elm::Elm327;
use bridge::link::{CYCLES_PER_US, CanLink, VirtualLink};
use sh2e::Cpu;
use sh2e::disasm;
use sh7059::hcan::Frame;
use sh7059::{Machine, Sh7059};
use std::collections::VecDeque;

/// Who put a frame on the bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Origin {
    /// The ECU.
    Ecu,
    /// The diagnostic tool (the ELM327 console).
    Tool,
    /// Another node of the simulated car (the ABS).
    Node,
}

impl Origin {
    /// Short text, as the CAN views show it.
    pub fn arrow(self) -> &'static str {
        match self {
            Origin::Ecu => "ECU  →",
            Origin::Tool => "tool →",
            Origin::Node => "node →",
        }
    }
}

/// One CAN frame seen on HCAN0: when, who sent it, what.
#[derive(Clone, Copy, Debug)]
pub struct CanEvent {
    /// Emulated time, µs.
    pub us: u64,
    /// Who put it on the bus.
    pub from: Origin,
    /// The frame.
    pub frame: Frame,
}

impl CanEvent {
    /// One line: time in ms, origin, identifier, length and data.
    pub fn text(&self) -> String {
        let f = &self.frame;
        let data: Vec<String> = f.data[..f.dlc.min(8) as usize]
            .iter()
            .map(|b| format!("{b:02X}"))
            .collect();
        format!(
            "{:>12.3} ms  {}  {:03X}  [{}]  {}",
            self.us as f64 / 1000.0,
            self.from.arrow(),
            f.id,
            f.dlc,
            data.join(" ")
        )
    }
}

/// The latest frames on HCAN0, oldest first.
#[derive(Clone, Debug)]
pub struct CanLog {
    /// The frames.
    pub events: VecDeque<CanEvent>,
    /// How many are kept.
    pub kept: usize,
}

impl Default for CanLog {
    fn default() -> Self {
        Self {
            events: VecDeque::new(),
            kept: 400,
        }
    }
}

impl CanLog {
    /// Takes what the ECU and the other nodes sent since the last call, in time order.
    pub fn collect(&mut self, m: &mut Machine) {
        let mut bus: Vec<(u64, Origin, Frame)> = m.chip.hcan.ch[0]
            .outbox
            .drain(..)
            .map(|(t, f)| (t, Origin::Ecu, f))
            .chain(m.chip.heard.drain(..).map(|(t, f)| (t, Origin::Node, f)))
            .collect();
        bus.sort_by_key(|e| e.0);
        for (t, from, frame) in bus {
            self.push(CanEvent {
                us: t / CYCLES_PER_US,
                from,
                frame,
            });
        }
    }

    fn push(&mut self, e: CanEvent) {
        self.events.push_back(e);
        while self.events.len() > self.kept {
            self.events.pop_front();
        }
    }
}

/// An ELM327 on the emulated bus, in virtual time, and what was typed and answered.
pub struct Console {
    elm: Elm327,
    /// Commands (`[t s] > line`) and answers, indented.
    pub lines: Vec<String>,
}

impl Default for Console {
    fn default() -> Self {
        let mut elm = Elm327::new();
        elm.echo = false;
        Self {
            elm,
            lines: Vec::new(),
        }
    }
}

impl Console {
    /// Sends one command line, as typed into an ELM327 (`0100`, `ATSH7E0`, `1A90`): the
    /// machine runs while the adapter waits for the answer, and the frames go to `log`.
    /// Returns the answer lines.
    pub fn line(&mut self, ecu: &mut Session, log: &mut CanLog, line: &str) -> Vec<String> {
        let us = ecu.m.cpu.cycles / CYCLES_PER_US;
        let answer = {
            let mut link = LoggingLink {
                inner: VirtualLink::new(&mut ecu.m, 0),
                log,
            };
            self.elm.line(line, &mut link)
        };
        self.lines
            .push(format!("[{:.3} s] > {line}", us as f64 / 1e6));
        let out: Vec<String> = answer
            .trim_end_matches('>')
            .split('\r')
            .map(str::trim_end)
            .filter(|l| !l.trim().is_empty())
            .map(String::from)
            .collect();
        self.lines.extend(out.iter().map(|l| format!("    {l}")));
        // The plants did not follow the exchange: pick up from here.
        ecu.resync();
        out
    }
}

/// A virtual-time link that also records the frames.
struct LoggingLink<'a, 'b> {
    inner: VirtualLink<'a>,
    log: &'b mut CanLog,
}

impl CanLink for LoggingLink<'_, '_> {
    fn send(&mut self, frame: Frame) {
        let us = self.inner.now_us();
        self.log.push(CanEvent {
            us,
            from: Origin::Tool,
            frame,
        });
        self.inner.send(frame);
    }

    fn recv(&mut self, timeout_us: u64) -> Option<Frame> {
        let f = self.inner.recv(timeout_us)?;
        let us = self.inner.now_us();
        self.log.push(CanEvent {
            us,
            from: Origin::Ecu,
            frame: f,
        });
        Some(f)
    }

    fn now_us(&self) -> u64 {
        self.inner.now_us()
    }
}

/// One disassembled instruction.
#[derive(Clone, Debug, PartialEq)]
pub struct Line {
    /// Its address.
    pub addr: u32,
    /// Its code.
    pub code: u16,
    /// The instruction, with the literal a PC-relative load reads (`; = H'…`).
    pub text: String,
}

fn word(chip: &Sh7059, a: u32) -> u16 {
    u16::from_be_bytes([chip.peek(a), chip.peek(a.wrapping_add(1))])
}

/// `count` instructions from `from` (made even), as the chip reads them: flash, RAM or
/// registers.
pub fn disassembly(chip: &Sh7059, from: u32, count: u32) -> Vec<Line> {
    let from = from & !1;
    (0..count)
        .map(|k| {
            let a = from.wrapping_add(2 * k);
            let code = word(chip, a);
            let mut text = disasm::disassemble(code, a);
            match disasm::literal(code, a) {
                Some((l, 4)) => {
                    let v = (word(chip, l) as u32) << 16 | word(chip, l.wrapping_add(2)) as u32;
                    text.push_str(&format!("  ; = H'{v:08X}"));
                }
                Some((l, _)) => text.push_str(&format!("  ; = H'{:04X}", word(chip, l))),
                None => {}
            }
            Line {
                addr: a,
                code,
                text,
            }
        })
        .collect()
}

/// The registers as text: R0–R15, the control and system registers, the SR bits, and the
/// FPU registers.
pub fn registers(c: &Cpu) -> String {
    let mut s = String::new();
    for (k, r) in c.r.iter().enumerate() {
        s.push_str(&format!("R{k:<2} {r:08X}"));
        s.push(if k % 4 == 3 { '\n' } else { ' ' });
    }
    for (name, v) in [
        ("PC", c.pc),
        ("PR", c.pr),
        ("SR", c.sr),
        ("GBR", c.gbr),
        ("VBR", c.vbr),
        ("MACH", c.mach),
        ("MACL", c.macl),
        ("FPUL", c.fpul),
        ("FPSCR", c.fpscr),
    ] {
        s.push_str(&format!("{name:<5} {v:08X}\n"));
    }
    s.push_str(&format!(
        "T={} S={} Q={} M={} I={}{}\n",
        c.sr & 1,
        (c.sr >> 1) & 1,
        (c.sr >> 8) & 1,
        (c.sr >> 9) & 1,
        c.interrupt_mask(),
        if c.sleeping { "  asleep" } else { "" }
    ));
    for (k, f) in c.fr.iter().enumerate() {
        s.push_str(&format!("FR{k:<2} {:>13.6e}", f32::from_bits(*f)));
        s.push(if k % 4 == 3 { '\n' } else { ' ' });
    }
    s
}

/// `len` bytes from `addr`, as the chip reads them (peripheral registers give their last
/// stored value).
pub fn memory(chip: &Sh7059, addr: u32, len: u32) -> Vec<u8> {
    (0..len).map(|k| chip.peek(addr.wrapping_add(k))).collect()
}

/// A hex dump: 16 bytes a line, address, bytes and ASCII.
pub fn hexdump(addr: u32, bytes: &[u8]) -> String {
    bytes
        .chunks(16)
        .enumerate()
        .map(|(row, b)| {
            let hexs: Vec<String> = b.iter().map(|x| format!("{x:02X}")).collect();
            let ascii: String = b
                .iter()
                .map(|&x| {
                    if (0x20..0x7F).contains(&x) {
                        x as char
                    } else {
                        '.'
                    }
                })
                .collect();
            format!(
                "{:08X}  {:<47}  {ascii}",
                addr.wrapping_add(16 * row as u32),
                hexs.join(" ")
            )
        })
        .collect::<Vec<_>>()
        .join("\n")
}

/// The interrupts taken, per vector, for the vectors that have any.
pub fn interrupts(m: &Machine) -> Vec<(usize, u64)> {
    m.interrupts
        .iter()
        .enumerate()
        .filter(|(_, n)| **n > 0)
        .map(|(v, n)| (v, *n))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_hexdump_has_address_bytes_and_text() {
        let d = hexdump(0x100, b"AB\x00");
        assert_eq!(d, format!("00000100  41 42 00{}  AB.", " ".repeat(47 - 8)));
    }

    #[test]
    fn registers_name_every_one() {
        let c = Cpu::default();
        let r = registers(&c);
        for n in ["R0 ", "R15", "PC", "FPSCR", "FR15", "I="] {
            assert!(r.contains(n), "{n} missing in\n{r}");
        }
    }
}
