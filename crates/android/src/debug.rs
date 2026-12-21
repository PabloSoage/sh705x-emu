//! The debug tab, as in the desktop window: the code around the PC (or an address) with
//! its breakpoints, the registers, a memory window, the CAN frames, the interrupts and an
//! ELM327 console. The thread fills a [`DebugView`] while the tab is open; the app reads it
//! as text ([`DebugView::text`]).

use session::Session;
use session::debug::{self, CanLog, Console};

/// Instructions shown in the code view.
pub const CODE_LINES: u32 = 48;
/// Bytes in the memory window.
pub const MEM_WINDOW: u32 = 256;
/// CAN frames sent to the app (the newest).
const CAN_SHOWN: usize = 200;
/// Console lines sent to the app (the newest).
const CONSOLE_SHOWN: usize = 200;

/// What the debug tab shows, as of the last publication.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DebugView {
    /// The PC.
    pub pc: u32,
    /// Instructions executed.
    pub instructions: u64,
    /// The code shown: its first address follows the PC unless an address was asked for.
    pub code: Vec<debug::Line>,
    /// The code follows the PC.
    pub following: bool,
    /// The breakpoints.
    pub breakpoints: Vec<u32>,
    /// The registers, as text.
    pub registers: String,
    /// The memory window's address and its hex dump.
    pub mem_addr: u32,
    /// See [`DebugView::mem_addr`].
    pub mem: String,
    /// The newest CAN frames, as text.
    pub can: Vec<String>,
    /// The ELM327 console.
    pub console: Vec<String>,
    /// Interrupts taken, per vector.
    pub interrupts: Vec<(usize, u64)>,
}

/// What the thread keeps for the debug tab.
pub struct Debugger {
    /// The tab is open: frames are logged and the view published.
    pub on: bool,
    /// The CAN frames.
    pub can: CanLog,
    /// The ELM327 console.
    pub console: Console,
    /// The memory window's address.
    pub mem_addr: u32,
    /// The code view's address, or `None` to follow the PC.
    pub code_at: Option<u32>,
    /// The breakpoints.
    pub breakpoints: Vec<u32>,
}

impl Default for Debugger {
    fn default() -> Self {
        Self {
            on: false,
            can: CanLog::default(),
            console: Console::default(),
            mem_addr: sh7059::RAM_BASE,
            code_at: None,
            breakpoints: Vec::new(),
        }
    }
}

impl Debugger {
    /// The view of `ecu` now.
    pub fn view(&self, ecu: &Session) -> DebugView {
        let m = &ecu.m;
        let pc = m.cpu.pc;
        // A few instructions before the PC, so the one just run shows.
        let from = self.code_at.unwrap_or(pc.saturating_sub(2 * 8));
        let newest = |v: &[String], n: usize| v[v.len().saturating_sub(n)..].to_vec();
        let can: Vec<String> = self.can.events.iter().map(|e| e.text()).collect();
        DebugView {
            pc,
            instructions: m.cpu.instructions,
            code: debug::disassembly(&m.chip, from, CODE_LINES),
            following: self.code_at.is_none(),
            breakpoints: self.breakpoints.clone(),
            registers: debug::registers(&m.cpu),
            mem_addr: self.mem_addr,
            mem: debug::hexdump(
                self.mem_addr,
                &debug::memory(&m.chip, self.mem_addr, MEM_WINDOW),
            ),
            can: newest(&can, CAN_SHOWN),
            console: newest(&self.console.lines, CONSOLE_SHOWN),
            interrupts: debug::interrupts(m),
        }
    }
}

/// Sections of [`DebugView::text`] are separated by this character (ASCII group
/// separator), lines inside a section by newlines and fields by tabs.
pub const SECTION: char = '\u{1d}';

impl DebugView {
    /// As text for the app, seven sections:
    ///
    /// 0. PC, instructions, memory address, following (1/0), breakpoints (comma-separated),
    ///    tab-separated, all numbers in hex but the instructions;
    /// 1. the registers;
    /// 2. the code, a line per instruction: address, code, text;
    /// 3. the memory window's hex dump;
    /// 4. the CAN frames;
    /// 5. the console;
    /// 6. the interrupts, a line per vector: vector, count.
    pub fn text(&self) -> String {
        let head = format!(
            "{:08X}\t{}\t{:08X}\t{}\t{}",
            self.pc,
            self.instructions,
            self.mem_addr,
            u8::from(self.following),
            self.breakpoints
                .iter()
                .map(|b| format!("{b:08X}"))
                .collect::<Vec<_>>()
                .join(",")
        );
        let code = self
            .code
            .iter()
            .map(|l| format!("{:08X}\t{:04X}\t{}", l.addr, l.code, l.text))
            .collect::<Vec<_>>()
            .join("\n");
        let irq = self
            .interrupts
            .iter()
            .map(|(v, n)| format!("{v}\t{n}"))
            .collect::<Vec<_>>()
            .join("\n");
        [
            head,
            self.registers.clone(),
            code,
            self.mem.clone(),
            self.can.join("\n"),
            self.console.join("\n"),
            irq,
        ]
        .join(&SECTION.to_string())
    }
}

/// Addresses in hex, separated by commas, spaces or new lines (`0x` and `H'` allowed).
pub fn parse_addresses(s: &str) -> Result<Vec<u32>, String> {
    s.split([',', ' ', '\n', ';'])
        .map(str::trim)
        .filter(|t| !t.is_empty())
        .map(|t| {
            let h = t
                .trim_start_matches("0x")
                .trim_start_matches("0X")
                .trim_start_matches("H'");
            u32::from_str_radix(h, 16).map_err(|_| format!("'{t}' is not a hex address"))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn addresses_parse_in_hex_with_any_separator() {
        assert_eq!(
            parse_addresses("0x2FE68, 1000 H'FFFEB758").unwrap(),
            vec![0x2FE68, 0x1000, 0xFFFE_B758]
        );
        assert!(parse_addresses("zz").is_err());
        assert_eq!(parse_addresses("  ").unwrap(), Vec::<u32>::new());
    }

    #[test]
    fn the_text_has_seven_sections() {
        let v = DebugView {
            pc: 0x1000,
            instructions: 30,
            breakpoints: vec![0x1000, 0x1004],
            following: true,
            ..DebugView::default()
        };
        let t = v.text();
        let s: Vec<&str> = t.split(SECTION).collect();
        assert_eq!(s.len(), 7);
        assert_eq!(s[0], "00001000\t30\t00000000\t1\t00001000,00001004");
    }
}
