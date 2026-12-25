//! Initial SH7058 hardware definitions from REJ09B0046-0300H Rev. 3.00.
//! Page numbers are printed manual pages, not PDF indices. Definitions do not imply
//! complete behavior; see `docs/reference/sh7058.md` for the support matrix.

/// On-chip flash capacity, table 9.3, p. 145.
pub const ROM_SIZE: usize = 0x10_0000;
/// First on-chip RAM address, table 9.3, p. 145.
pub const RAM_BASE: u32 = 0xFFFF_0000;
/// On-chip RAM capacity, table 9.3, p. 145.
pub const RAM_SIZE: usize = 0xC000;
/// First port/PFC register, table 21.2, pp. 744–745.
pub const PORT_BASE: u32 = 0xFFFF_F720;
/// End (exclusive) of the port/PFC register region, appendix A.
pub const PORT_END: u32 = 0xFFFF_F78A;
/// ADC trigger registers embedded in the port area, table 17.2, p. 624.
pub const ADTRGR: [u32; 3] = [0xFFFF_F76E, 0xFFFF_F72E, 0xFFFF_F72F];

/// A documented hardware block, with an exclusive end address.
#[derive(Clone, Copy, Debug)]
pub struct Block {
    /// Module name in the manual.
    pub name: &'static str,
    /// First mapped address.
    pub start: u32,
    /// One past the last mapped address (holes may exist inside).
    pub end: u32,
    /// Chapter defining its registers and behavior.
    pub section: u8,
}

/// Peripheral address regions, from the module tables and appendix A.
/// PFC and I/O registers share a region; clock ratios are strap selected (section 5).
pub const BLOCKS: &[Block] = &[
    Block {
        name: "HCAN-II",
        start: 0xFFFF_D000,
        end: 0xFFFF_DD00,
        section: 16,
    },
    Block {
        name: "Flash controller",
        start: 0xFFFF_E800,
        end: 0xFFFF_E807,
        section: 23,
    },
    Block {
        name: "UBC",
        start: 0xFFFF_EC00,
        end: 0xFFFF_EC0C,
        section: 8,
    },
    Block {
        name: "WDT",
        start: 0xFFFF_EC10,
        end: 0xFFFF_EC14,
        section: 13,
    },
    Block {
        name: "BSC",
        start: 0xFFFF_EC20,
        end: 0xFFFF_EC28,
        section: 9,
    },
    Block {
        name: "DMAC",
        start: 0xFFFF_ECB0,
        end: 0xFFFF_ED00,
        section: 10,
    },
    Block {
        name: "INTC",
        start: 0xFFFF_ED00,
        end: 0xFFFF_ED1A,
        section: 7,
    },
    Block {
        name: "SCI",
        start: 0xFFFF_F000,
        end: 0xFFFF_F028,
        section: 15,
    },
    Block {
        name: "ATU-II",
        start: 0xFFFF_F400,
        end: 0xFFFF_F700,
        section: 11,
    },
    Block {
        name: "APC",
        start: 0xFFFF_F700,
        end: 0xFFFF_F702,
        section: 12,
    },
    Block {
        name: "Power-down control",
        start: 0xFFFF_F708,
        end: 0xFFFF_F70C,
        section: 25,
    },
    Block {
        name: "CMT",
        start: 0xFFFF_F710,
        end: 0xFFFF_F71E,
        section: 14,
    },
    Block {
        name: "PFC / I/O ports",
        start: PORT_BASE,
        end: PORT_END,
        section: 21,
    },
    Block {
        name: "H-UDI",
        start: 0xFFFF_F7C0,
        end: 0xFFFF_F7C8,
        section: 19,
    },
    Block {
        name: "A/D",
        start: 0xFFFF_F800,
        end: 0xFFFF_F85A,
        section: 17,
    },
    Block {
        name: "MTAD",
        start: 0xFFFF_F860,
        end: 0xFFFF_F87F,
        section: 18,
    },
];

/// Initial register definition. `None` denotes undefined or pin-dependent reset state.
#[derive(Clone, Copy, Debug)]
pub struct Register {
    /// Manual abbreviation.
    pub name: &'static str,
    /// Byte address.
    pub address: u32,
    /// Storage width in bytes; special access protocols still apply.
    pub bytes: usize,
    /// Reset value when documented independently of external pins.
    pub reset: Option<u32>,
    /// Printed manual page containing the register configuration.
    pub page: u16,
}

macro_rules! reg {
    ($name:literal, $address:expr, $bytes:expr, $reset:expr, $page:expr) => {
        Register {
            name: $name,
            address: $address,
            bytes: $bytes,
            reset: $reset,
            page: $page,
        }
    };
}

/// Startup/control registers supplementing the individual peripheral modules' definitions.
/// WDT read addresses are listed here; keyed write aliases are in [`crate::wdt`].
pub const REGISTERS: &[Register] = &[
    reg!("UBARH", 0xFFFF_EC00, 2, Some(0), 127),
    reg!("UBARL", 0xFFFF_EC02, 2, Some(0), 127),
    reg!("UBAMRH", 0xFFFF_EC04, 2, Some(0), 127),
    reg!("UBAMRL", 0xFFFF_EC06, 2, Some(0), 127),
    reg!("UBBR", 0xFFFF_EC08, 2, Some(0), 127),
    reg!("UBCR", 0xFFFF_EC0A, 2, Some(0), 127),
    reg!("TCSR", 0xFFFF_EC10, 1, Some(0x18), 439),
    reg!("TCNT", 0xFFFF_EC11, 1, Some(0), 439),
    reg!("RSTCSR", 0xFFFF_EC13, 1, Some(0x1F), 439),
    reg!("BCR1", 0xFFFF_EC20, 2, Some(0x000F), 143),
    reg!("BCR2", 0xFFFF_EC22, 2, Some(0xFFFF), 143),
    reg!("WCR", 0xFFFF_EC24, 2, Some(0x7777), 143),
    reg!("RAMER", 0xFFFF_EC26, 2, Some(0), 143),
    reg!("CMSTR", 0xFFFF_F710, 2, Some(0), 453),
    reg!("CMCSR0", 0xFFFF_F712, 2, Some(0), 453),
    reg!("CMCNT0", 0xFFFF_F714, 2, Some(0), 453),
    reg!("CMCOR0", 0xFFFF_F716, 2, Some(0xFFFF), 453),
    reg!("CMCSR1", 0xFFFF_F718, 2, Some(0), 453),
    reg!("CMCNT1", 0xFFFF_F71A, 2, Some(0), 453),
    reg!("CMCOR1", 0xFFFF_F71C, 2, Some(0xFFFF), 453),
    reg!("PAIOR", 0xFFFF_F720, 2, Some(0), 744),
    reg!("PACRH", 0xFFFF_F722, 2, Some(0), 744),
    reg!("PACRL", 0xFFFF_F724, 2, Some(0), 744),
    reg!("PADR", 0xFFFF_F726, 2, Some(0), 804),
    reg!("PBDR", 0xFFFF_F738, 2, Some(0), 806),
    reg!("PDDR", 0xFFFF_F746, 2, Some(0), 810),
    reg!("PBIOR", 0xFFFF_F730, 2, Some(0x0000), 744),
    reg!("PBCRH", 0xFFFF_F732, 2, Some(0x0000), 744),
    reg!("PBCRL", 0xFFFF_F734, 2, Some(0x0000), 744),
    reg!("PBIR", 0xFFFF_F736, 2, Some(0x0000), 744),
    reg!("PCIOR", 0xFFFF_F73A, 2, Some(0x0000), 744),
    reg!("PCCR", 0xFFFF_F73C, 2, Some(0x0000), 744),
    reg!("PDIOR", 0xFFFF_F740, 2, Some(0x0000), 744),
    reg!("PDCRH", 0xFFFF_F742, 2, Some(0x0000), 744),
    reg!("PDCRL", 0xFFFF_F744, 2, Some(0x0000), 744),
    reg!("PEIOR", 0xFFFF_F750, 2, Some(0x0000), 744),
    reg!("PECR", 0xFFFF_F752, 2, Some(0x0000), 744),
    reg!("PFIOR", 0xFFFF_F748, 2, Some(0x0000), 744),
    reg!("PFCRH", 0xFFFF_F74A, 2, Some(0x0015), 744),
    reg!("PFCRL", 0xFFFF_F74C, 2, Some(0x5000), 744),
    reg!("PGIOR", 0xFFFF_F760, 2, Some(0x0000), 744),
    reg!("PGCR", 0xFFFF_F762, 2, Some(0x0000), 744),
    reg!("PHIOR", 0xFFFF_F728, 2, Some(0x0000), 744),
    reg!("PHCR", 0xFFFF_F72A, 2, Some(0x0000), 744),
    reg!("PJCRH", 0xFFFF_F768, 2, Some(0x0000), 744),
    reg!("PJCRL", 0xFFFF_F76A, 2, Some(0x0000), 744),
    reg!("PKIOR", 0xFFFF_F770, 2, Some(0x0000), 744),
    reg!("PKCRH", 0xFFFF_F772, 2, Some(0x0000), 744),
    reg!("PKCRL", 0xFFFF_F774, 2, Some(0x0000), 744),
    reg!("PKIR", 0xFFFF_F776, 2, Some(0x0000), 744),
    reg!("PLIOR", 0xFFFF_F756, 2, Some(0x0000), 745),
    reg!("PLCRH", 0xFFFF_F758, 2, Some(0x0000), 745),
    reg!("PLCRL", 0xFFFF_F75A, 2, Some(0x0000), 745),
    reg!("PLIR", 0xFFFF_F75C, 2, Some(0x0000), 745),
    reg!("PJIOR", 0xFFFF_F766, 2, Some(0), 744),
    reg!("PJDR", 0xFFFF_F76C, 2, Some(0), 824),
    reg!("PCDR", 0xFFFF_F73E, 2, Some(0), 808),
    reg!("PEDR", 0xFFFF_F754, 2, Some(0), 813),
    reg!("PFDR", 0xFFFF_F74E, 2, Some(0), 816),
    reg!("PGDR", 0xFFFF_F764, 2, Some(0), 819),
    reg!("PHDR", 0xFFFF_F72C, 2, Some(0), 822),
    reg!("PKDR", 0xFFFF_F778, 2, Some(0), 826),
    reg!("PLDR", 0xFFFF_F75E, 2, Some(0), 828),
    reg!("SDIR", 0xFFFF_F7C0, 2, Some(0xE000), 697),
    reg!("SDSR", 0xFFFF_F7C2, 2, Some(0x0B01), 697),
    reg!("SDDRH", 0xFFFF_F7C4, 2, None, 697),
    reg!("SDDRL", 0xFFFF_F7C6, 2, None, 697),
    reg!("POPCR", 0xFFFF_F700, 2, Some(0), 429),
    reg!("SBYCR", 0xFFFF_EC14, 1, Some(0x1F), 945),
    reg!("SYSCR1", 0xFFFF_F708, 1, Some(1), 945),
    reg!("SYSCR2", 0xFFFF_F70B, 1, Some(1), 945),
    reg!("FCCS", 0xFFFF_E800, 1, None, 844),
    reg!("FPCS", 0xFFFF_E801, 1, Some(0), 844),
    reg!("FECS", 0xFFFF_E802, 1, Some(0), 844),
    reg!("FKEY", 0xFFFF_E804, 1, Some(0), 844),
    reg!("FMATS", 0xFFFF_E805, 1, Some(0), 844),
    reg!("FTDAR", 0xFFFF_E806, 1, Some(0), 844),
];
