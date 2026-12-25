//! SH7059 hardware profile: REJ09B0177-0500, table 9.4 and flash chapter.
//! Existing Astra peripheral behavior is preserved by this profile.

/// On-chip flash capacity (1.5 MB).
pub const ROM_SIZE: usize = 0x18_0000;
/// First on-chip RAM address.
pub const RAM_BASE: u32 = 0xFFFE_8000;
/// On-chip RAM capacity (80 KB).
pub const RAM_SIZE: usize = 0x1_4000;
/// H-UDI status after TRST, table 20.2 and its errata.
pub const SDSR: u16 = 0x0F01;
