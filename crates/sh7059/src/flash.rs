//! Flash programming and erasing in user program mode (manual section 25, ROM (SH7059)).
//!
//! The chip has no "write this byte" register. A program running from the on-chip RAM
//! picks the programming or the erasing routine (FPCS.PPVS or FECS.EPVB), writes the key
//! H'A5 to FKEY and sets FCCS.SCO; the chip then copies that routine, 3 KB, to the RAM
//! address FTDAR selects. The program calls it at +32 to initialise it (CPU frequency in
//! R4, user branch in R5) and, with FKEY = H'5A, at +16 to program 128 bytes (source in
//! R4, destination in R5) or to erase a block (its number in R4). The result comes back
//! in R0 (FPFR), and the download's in the first byte of the RAM area (DPFR).
//!
//! Renesas does not publish those routines, so what is copied here is a stub of this
//! project's with the same entry points, parameters and results: it hands R4 and R5 to
//! the model through a few addresses the manual reserves, and returns its answer.
//!
//! Simplifications: an operation takes no time beyond the stub's instructions, the user
//! branch is never called, the user boot MAT is not modelled (FMATS is plain storage),
//! and the FWE pin is taken as high, since how the board drives it is not known [SUP].

use crate::{IO_BASE, RAM_SIZE, ROM_SIZE, Sh7059};

/// First register of the flash controller.
pub const BASE: u32 = 0xFFFF_E800;
/// One past the last address the model takes, the stub's ports included.
pub const END: u32 = 0xFFFF_E820;

const FCCS: u32 = 0xFFFF_E800;
const FPCS: u32 = 0xFFFF_E801;
const FECS: u32 = 0xFFFF_E802;
const FKEY: u32 = 0xFFFF_E804;
const FTDAR: u32 = 0xFFFF_E806;
const RAMER: u32 = 0xFFFF_EC26;

/// Where the stub leaves R4 and R5, starts the operation and reads its result: inside
/// H'FFFFE807–H'FFFFEBFF, "system area (access prohibited)" in the register list.
const PORT_R4: u32 = 0xFFFF_E810;
const PORT_R5: u32 = 0xFFFF_E814;
const PORT_GO: u32 = 0xFFFF_E818;
const PORT_RESULT: u32 = 0xFFFF_E81C;

/// Bytes a download writes to RAM.
pub const DOWNLOAD: usize = 3 * 1024;
/// Bytes programmed at a time.
pub const PAGE: usize = 128;
/// Start of each erase block, EB0 to EB15, and the end of the last (figure 25.4).
pub const BLOCKS: [u32; 17] = [
    0x00_0000, 0x00_1000, 0x00_2000, 0x00_3000, 0x00_4000, 0x00_5000, 0x00_6000, 0x00_7000,
    0x00_8000, 0x02_0000, 0x04_0000, 0x06_0000, 0x08_0000, 0x0C_0000, 0x10_0000, 0x14_0000,
    0x18_0000,
];

/// Successful end of an operation.
const OK: u32 = 0;
/// SF: something failed; set along with the reason.
const SF: u32 = 1 << 0;
/// FPFR when programming: destination not on a 128-byte boundary, or not flash.
const WA: u32 = 1 << 1;
/// FPFR when programming: the source is in the flash.
const WD: u32 = 1 << 2;
/// FPFR when initialising: CPU frequency out of range.
const FQ: u32 = 1 << 1;
/// FPFR when erasing: no such block.
const EB: u32 = 1 << 3;
/// FPFR: FKEY is not H'5A.
const FK: u32 = 1 << 4;
/// FPFR: the bytes were not erased.
const EE: u32 = 1 << 5;
/// FPFR: FWE low or the error protection state.
const MD: u32 = 1 << 6;

/// The stub, from the start of the download area: +16 runs the operation, +32 the
/// initialisation. Only R0 changes, as the manual promises.
#[rustfmt::skip]
const STUB: [u16; 34] = [
    0, 0, 0, 0, 0, 0, 0, 0,
    0xA00E, 0xE001, 0x0009, 0x0009, 0x0009, 0x0009, 0x0009, 0x0009, // +16 BRA +48; MOV #1,R0
    0xA006, 0xE002, 0x0009, 0x0009, 0x0009, 0x0009, 0x0009, 0x0009, // +32 BRA +48; MOV #2,R0
    0x2F16, // +48 MOV.L R1,@-R15
    0xD103, //     MOV.L @(+64),R1
    0x2142, //     MOV.L R4,@R1
    0x1151, //     MOV.L R5,@(4,R1)
    0x1102, //     MOV.L R0,@(8,R1)
    0x5013, //     MOV.L @(12,R1),R0
    0x000B, //     RTS
    0x61F6, //     MOV.L @R15+,R1
    0xFFFF, 0xE810, // +64 PORT_R4
];

/// Which routine is in RAM.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Routine {
    Program,
    Erase,
}

/// The flash controller's state beyond its registers.
#[derive(Clone, Debug)]
pub struct Flash {
    /// Level of the FWE pin: programming and erasing need it high.
    pub fwe: bool,
    routine: Option<Routine>,
    ready: bool,
    /// Pages programmed since power-on.
    pub programmed: u64,
    /// Blocks erased since power-on.
    pub erased: u64,
    /// Operations refused with an error since power-on.
    pub refused: u64,
}

impl Default for Flash {
    fn default() -> Self {
        Self {
            fwe: true,
            routine: None,
            ready: false,
            programmed: 0,
            erased: 0,
            refused: 0,
        }
    }
}

impl Flash {
    /// Operations that changed the flash since power-on.
    pub fn changes(&self) -> u64 {
        self.programmed + self.erased
    }
}

impl Sh7059 {
    fn flash_reg(&self, a: u32) -> u8 {
        self.io[(a - IO_BASE) as usize]
    }

    fn set_flash_reg(&mut self, a: u32, v: u8) {
        self.io[(a - IO_BASE) as usize] = v;
    }

    fn port(&self, a: u32) -> u32 {
        let o = (a - IO_BASE) as usize;
        u32::from_be_bytes(self.io[o..o + 4].try_into().expect("4 bytes"))
    }

    /// The registers were written (they already hold the new bytes): FCCS keeps only
    /// SCO, which FKEY guards, and a write to the stub's port runs an operation.
    pub(crate) fn flash_written(&mut self, addr: u32, len: usize) {
        let covers = |a: u32| a.wrapping_sub(addr) < len as u32;
        if covers(FCCS) {
            let sco = self.flash_reg(FCCS) & 1 != 0;
            self.set_flash_reg(FCCS, u8::from(self.flash.fwe) << 7);
            let emulating = self.flash_reg(RAMER + 1) & 8 != 0;
            if sco && self.flash_reg(FKEY) == 0xA5 && !emulating {
                self.flash_download();
            }
        }
        if covers(PORT_GO + 3) {
            let r = match self.port(PORT_GO) {
                1 => self.flash_operate(),
                2 => self.flash_initialise(),
                _ => SF,
            };
            self.flash.refused += u64::from(r != OK);
            let o = (PORT_RESULT - IO_BASE) as usize;
            self.io[o..o + 4].copy_from_slice(&r.to_be_bytes());
        }
    }

    /// FCCS.SCO: copies the chosen routine to RAM and leaves DPFR in its first byte.
    fn flash_download(&mut self) {
        let slot = self.flash_reg(FTDAR);
        let chosen = (self.flash_reg(FPCS) & 1, self.flash_reg(FECS) & 1);
        self.set_flash_reg(FPCS, 0);
        self.set_flash_reg(FECS, 0);
        if slot > 5 {
            self.set_flash_reg(FTDAR, slot | 0x80);
            self.flash.refused += 1;
            return;
        }
        let at = usize::from(slot) * 0x800;
        self.flash.ready = false;
        self.flash.routine = match chosen {
            (1, 0) => Some(Routine::Program),
            (0, 1) => Some(Routine::Erase),
            _ => {
                // SS, more or less than one routine selected.
                self.ram[at] = 0x05;
                self.flash.refused += 1;
                None
            }
        };
        if self.flash.routine.is_some() {
            self.ram[at..at + DOWNLOAD].fill(0);
            for (k, w) in STUB.iter().enumerate() {
                self.ram[at + 2 * k..at + 2 * k + 2].copy_from_slice(&w.to_be_bytes());
            }
        }
    }

    fn flash_initialise(&mut self) -> u32 {
        // 40 to 80 MHz, in hundredths of a MHz (section 29.3.2, table 25.8).
        let f = self.port(PORT_R4) & 0xFFFF;
        self.flash.ready = (4000..=8000).contains(&f);
        if self.flash.ready { OK } else { FQ | SF }
    }

    fn flash_operate(&mut self) -> u32 {
        let (r4, r5) = (self.port(PORT_R4), self.port(PORT_R5));
        let mut r = OK;
        if !self.flash.fwe || self.flash_reg(RAMER + 1) & 8 != 0 {
            r |= MD;
        }
        if self.flash_reg(FKEY) != 0x5A {
            r |= FK;
        }
        match self.flash.routine {
            Some(Routine::Program) => {
                let page = r5 as usize;
                if page % PAGE != 0 || page >= ROM_SIZE {
                    r |= WA;
                }
                if (r4 as usize) < ROM_SIZE {
                    r |= WD;
                }
                if !self.flash.ready {
                    r |= SF;
                }
                if r != OK {
                    return r | SF;
                }
                let mut new = [0u8; PAGE];
                for (k, b) in new.iter_mut().enumerate() {
                    *b = self.peek(r4.wrapping_add(k as u32));
                }
                // Programming only takes bits from 1 to 0.
                let mut bad = false;
                for (k, b) in new.into_iter().enumerate() {
                    let left = self.rom[page + k] & b;
                    bad |= left != b;
                    self.poke_rom((page + k) as u32, left);
                }
                self.flash.programmed += 1;
                if bad { EE | SF } else { OK }
            }
            Some(Routine::Erase) => {
                let block = r4 as usize;
                if block >= BLOCKS.len() - 1 {
                    r |= EB;
                }
                if !self.flash.ready {
                    r |= SF;
                }
                if r != OK {
                    return r | SF;
                }
                for a in BLOCKS[block]..BLOCKS[block + 1] {
                    self.poke_rom(a, 0xFF);
                }
                self.flash.erased += 1;
                OK
            }
            None => SF,
        }
    }

    /// FCCS as it reads after reset: FWE and nothing else.
    pub(crate) fn flash_reset(&mut self) {
        self.set_flash_reg(FCCS, u8::from(self.flash.fwe) << 7);
    }
}

const _: () = assert!(5 * 0x800 + DOWNLOAD <= RAM_SIZE && END > PORT_RESULT);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Machine, RAM_BASE};
    use sh2e::Bus;

    const RAM: u32 = 0xFFFF_0000;
    const SOURCE: u32 = 0xFFFF_1000;

    /// A machine that sleeps in RAM, on a flash full of `fill`.
    fn machine(fill: u8) -> Machine {
        let mut flash = vec![fill; ROM_SIZE];
        flash[..8].copy_from_slice(&[0xFF, 0xFF, 0, 0, 0xFF, 0xFF, 0xBF, 0x00]);
        let mut m = Machine::new(Sh7059::new(&flash).unwrap(), true);
        m.chip.write16(RAM, 0x410B); // JSR @R1
        m.chip.write16(RAM + 2, 0x0009);
        m.chip.write16(RAM + 4, 0x001B); // SLEEP
        m
    }

    fn call(m: &mut Machine, entry: u32, r4: u32, r5: u32) -> u32 {
        m.cpu.pc = RAM;
        m.cpu.sleeping = false;
        (m.cpu.r[1], m.cpu.r[4], m.cpu.r[5]) = (entry, r4, r5);
        m.run(200);
        assert!(m.cpu.sleeping, "the routine came back");
        assert_eq!(
            (m.cpu.r[1], m.cpu.r[4], m.cpu.r[5], m.cpu.r[15]),
            (entry, r4, r5, 0xFFFF_BF00),
            "only R0 changes"
        );
        m.cpu.r[0]
    }

    fn download(m: &mut Machine, erase: bool, slot: u8) -> u32 {
        m.chip.write8(FPCS, u8::from(!erase));
        m.chip.write8(FECS, u8::from(erase));
        m.chip.write8(FTDAR, slot);
        m.chip.write8(FKEY, 0xA5);
        m.chip.write8(FCCS, 1);
        m.chip.write8(FKEY, 0);
        RAM_BASE + u32::from(slot) * 0x800
    }

    #[test]
    fn a_block_is_erased_and_programmed_by_the_manuals_procedure() {
        let mut m = machine(0x00);
        assert_eq!(m.chip.read8(FCCS), 0x80, "FWE high, nothing else");
        for k in 0..PAGE as u32 {
            m.chip.write8(SOURCE + k, k as u8 ^ 0x5C);
        }
        let at = download(&mut m, true, 1);
        assert_eq!(m.chip.read8(at), 0, "DPFR: no error");
        assert_eq!(call(&mut m, at + 32, 8000, 0), OK);
        assert_eq!(call(&mut m, at + 16, 9, 0), FK | SF, "without the key");
        m.chip.write8(FKEY, 0x5A);
        assert_eq!(call(&mut m, at + 16, 16, 0), EB | SF, "there is no EB16");
        assert_eq!(call(&mut m, at + 16, 9, 0), OK);
        let rom = m.chip.rom();
        assert_eq!((rom[0x1_FFFF], rom[0x4_0000]), (0, 0), "neighbours kept");
        assert!(rom[0x2_0000..0x4_0000].iter().all(|&b| b == 0xFF));

        let at = download(&mut m, false, 0);
        assert_eq!(call(&mut m, at + 32, 8000, 0), OK);
        m.chip.write8(FKEY, 0x5A);
        assert_eq!(call(&mut m, at + 16, SOURCE, 0x2_0040), WA | SF);
        assert_eq!(call(&mut m, at + 16, 0x1000, 0x2_0080), WD | SF);
        assert_eq!(call(&mut m, at + 16, SOURCE, 0x2_0080), OK);
        assert_eq!(m.chip.rom()[0x2_0081], 1 ^ 0x5C);
        assert_eq!(m.chip.rom()[0x2_007F], 0xFF);
        assert_eq!(
            call(&mut m, at + 16, SOURCE, 0x5_0000),
            EE | SF,
            "not erased"
        );
        assert_eq!((m.chip.flash.erased, m.chip.flash.programmed), (1, 2));
        // Code fetched from there sees the change: the decoded copy follows.
        assert_eq!(m.chip.fetch16(0x2_0080), 0x5C5D);
    }

    #[test]
    fn a_download_needs_its_key_one_routine_and_a_valid_place() {
        let mut m = machine(0xFF);
        m.chip.write8(RAM_BASE, 0xFF);
        m.chip.write8(FPCS, 1);
        m.chip.write8(FCCS, 1);
        assert_eq!(m.chip.read8(RAM_BASE), 0xFF, "no key: nothing happens");
        m.chip.write8(FECS, 1);
        m.chip.write8(FKEY, 0xA5);
        m.chip.write8(FCCS, 1);
        assert_eq!(m.chip.read8(RAM_BASE), 0x05, "two routines: SS and SF");
        download(&mut m, true, 6);
        assert_eq!(m.chip.read8(FTDAR), 0x86, "TDER");
        m.chip.flash.fwe = false;
        let at = download(&mut m, true, 0);
        assert_eq!(call(&mut m, at + 32, 2000, 0), FQ | SF);
        assert_eq!(call(&mut m, at + 32, 8000, 0), OK);
        m.chip.write8(FKEY, 0x5A);
        assert_eq!(call(&mut m, at + 16, 0, 0), MD | SF, "FWE low");
    }
}
