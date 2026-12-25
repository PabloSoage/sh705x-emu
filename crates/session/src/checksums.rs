//! The flash's own checksums: what a flashing tool has to correct after a change.
//!
//! This Denso software keeps, for each area of the flash, three big-endian words: first
//! address, last address and a correction that makes the 32-bit words of the area add up
//! to [`TOTAL`]. The boot loader refuses the application when one is wrong.

use std::fmt;

/// What the words of an area and its correction add up to.
pub const TOTAL: u32 = 0x5AA5_A55A;
/// Where the headers are on the A17DTJ's SH7059: the calibration's, twice, the
/// program's and the vector table's.
pub const HEADERS: [usize; 4] = [0x13_FF50, 0x13_FF5C, 0x17_FB80, 0x17_FB8C];

/// One header and what its area gives.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Checksum {
    /// Address of the header.
    pub at: usize,
    /// First and last byte of the area, or `None` when the header describes none.
    pub area: Option<(u32, u32)>,
    /// The correction stored.
    pub stored: u32,
    /// The correction the area needs.
    pub needed: u32,
}

impl Checksum {
    /// Whether the area adds up.
    pub fn good(&self) -> bool {
        self.area.is_some() && self.stored == self.needed
    }
}

impl fmt::Display for Checksum {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Some((first, last)) = self.area else {
            return write!(f, "0x{:06X}  no area there", self.at);
        };
        write!(f, "0x{:06X}  0x{first:06X}-0x{last:06X}  ", self.at)?;
        if self.good() {
            write!(f, "ok")
        } else {
            write!(
                f,
                "WRONG: 0x{:08X}, needs 0x{:08X}",
                self.stored, self.needed
            )
        }
    }
}

/// The checksums of `flash`; empty when none of [`HEADERS`] describes an area, which is
/// other software's layout.
pub fn checksums(flash: &[u8]) -> Vec<Checksum> {
    let word = |a: usize| {
        flash
            .get(a..a + 4)
            .map(|b| u32::from_be_bytes(b.try_into().expect("4 bytes")))
    };
    let all: Vec<Checksum> = HEADERS
        .iter()
        .filter_map(|&at| {
            let (first, last, stored) = (word(at)?, word(at + 4)?, word(at + 8)?);
            let area =
                (first < last && first % 4 == 0 && last % 4 == 3 && (last as usize) < flash.len())
                    .then_some((first, last));
            let sum = area.map_or(0, |(a, b)| {
                flash[a as usize..=b as usize]
                    .chunks(4)
                    .map(|w| u32::from_be_bytes(w.try_into().expect("4 bytes")))
                    .fold(0, u32::wrapping_add)
            });
            Some(Checksum {
                at,
                area,
                stored,
                needed: TOTAL.wrapping_sub(sum),
            })
        })
        .collect();
    if all.iter().any(|c| c.area.is_some()) {
        all
    } else {
        Vec::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_changed_byte_shows_in_its_area_only() {
        let mut flash = vec![0u8; 0x18_0000];
        assert!(checksums(&flash).is_empty(), "no headers, another layout");
        flash[0xC_0000..0xC_0004].copy_from_slice(&[0, 0, 1, 2]);
        for (at, a, b) in [
            (0x13_FF50, 0xC_0000u32, 0x13_FF4Fu32),
            (0x17_FB80, 0x7000, 0xB_FFFF),
        ] {
            flash[at..at + 4].copy_from_slice(&a.to_be_bytes());
            flash[at + 4..at + 8].copy_from_slice(&b.to_be_bytes());
        }
        let c = checksums(&flash);
        assert_eq!((c[0].needed, c[0].good()), (TOTAL - 0x102, false));
        assert_eq!(c[1].area, None);
        for c in c {
            flash[c.at + 8..c.at + 12].copy_from_slice(&c.needed.to_be_bytes());
        }
        let c = checksums(&flash);
        assert!(c[0].good() && c[2].good());
        flash[0x7005] = 1;
        let c = checksums(&flash);
        assert!(c[0].good() && !c[2].good());
        assert!(c[2].to_string().contains("WRONG"), "{}", c[2]);
    }
}
