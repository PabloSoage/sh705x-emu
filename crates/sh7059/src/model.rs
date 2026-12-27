//! Chip specifications. SH7058: REJ09B0046-0300H, tables 1.1 (pp. 2–7),
//! 9.3 (p. 145), 19.2 (p. 697). SH7059: REJ09B0177-0500, table 9.4.

use crate::{IO_BASE, Region};

/// Supported microcontroller, selected explicitly rather than inferred from a dump.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Model {
    /// Original SH7058, not SH7058S.
    Sh7058,
    /// Existing Astra target.
    #[default]
    Sh7059,
}

/// Memory and clock configuration in on-chip ROM enabled mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ChipSpec {
    /// Flash capacity in bytes, starting at address zero.
    pub rom_size: usize,
    /// First RAM address.
    pub ram_base: u32,
    /// RAM capacity in bytes.
    pub ram_size: usize,
    /// CPU clock in Hz (configured, not a measurement of an ECU).
    pub cpu_hz: u64,
    /// Peripheral clock in Hz.
    pub peripheral_hz: u64,
    /// H-UDI status after TRST.
    pub sdsr: u16,
}

impl Model {
    /// Chip name used by command-line arguments.
    pub const fn name(self) -> &'static str {
        match self {
            Self::Sh7058 => "sh7058",
            Self::Sh7059 => "sh7059",
        }
    }

    /// Fixed initial clock configuration: PLL ×8 with 10 MHz EXTAL (section 5.1).
    pub const fn spec(self) -> ChipSpec {
        let (rom_size, ram_base, ram_size, sdsr) = match self {
            Self::Sh7058 => (
                crate::sh7058::ROM_SIZE,
                crate::sh7058::RAM_BASE,
                crate::sh7058::RAM_SIZE,
                0x0B01,
            ),
            Self::Sh7059 => (
                crate::sh7059::ROM_SIZE,
                crate::sh7059::RAM_BASE,
                crate::sh7059::RAM_SIZE,
                crate::sh7059::SDSR,
            ),
        };
        ChipSpec {
            rom_size,
            ram_base,
            ram_size,
            sdsr,
            cpu_hz: 80_000_000,
            peripheral_hz: 20_000_000,
        }
    }
}

impl std::str::FromStr for Model {
    type Err = String;
    fn from_str(value: &str) -> Result<Self, Self::Err> {
        match value {
            "sh7058" => Ok(Self::Sh7058),
            "sh7059" => Ok(Self::Sh7059),
            _ => Err(format!("unknown chip '{value}'; choose sh7058 or sh7059")),
        }
    }
}

impl ChipSpec {
    /// Classifies an address using this chip's actual memory boundaries.
    #[inline(always)]
    pub fn region(self, addr: u32) -> Region {
        if (self.ram_base..self.ram_base + self.ram_size as u32).contains(&addr) {
            Region::Ram((addr - self.ram_base) as usize)
        } else if addr < self.rom_size as u32 {
            Region::Rom(addr as usize)
        } else if addr >= IO_BASE {
            Region::Io((addr - IO_BASE) as usize)
        } else {
            Region::Unmapped
        }
    }
}
