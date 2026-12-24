//! The firmware releases this project knows, and where each keeps the variables the plants
//! and the front ends read.
//!
//! The RAM layout moves between releases: the Astra's addresses read on another one give
//! unrelated values, or zeros. So a release is recognised by the name its own code carries,
//! and one that is not known has no addresses at all.

/// One firmware release.
#[derive(Debug, PartialEq, Eq)]
pub struct Software {
    /// Its name, as the flash carries it in its code.
    pub id: &'static str,
    /// Where it keeps its variables.
    pub ram: Ram,
    /// The descriptor of its map of injection time, ms, by rail pressure, MPa, and fuel,
    /// mm³. AX36's found by its behaviour; the others by the same instructions around the
    /// place that loads it (0x3FA78), a single match in each [DER].
    pub injection_time: u32,
}

/// Where a release keeps the variables read here: floats in RAM.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ram {
    /// Engine speed, rpm.
    pub rpm: u32,
    /// Net torque, N·m (what 0x1A2D reports).
    pub torque: u32,
    /// The fuel per stroke it asks for, mm³.
    pub quantity: u32,
    /// The idle speed it aims at, rpm.
    pub idle_target: u32,
    /// The EGR position it asks for, % (0x002C).
    pub egr_asked: u32,
    /// The boost it asks for, kPa (0x328A).
    pub boost_asked: u32,
    /// The SCV current it asks for, mA.
    pub scv_asked: u32,
    /// The rail pressure it asks for, MPa (0x308A).
    pub rail_asked: u32,
    /// The SCV command, % (0x323D).
    pub scv_command: u32,
    /// The VGT command, % (0x2041).
    pub vgt_command: u32,
    /// The main injection timing it asks for, degrees before TDC. On AX36 (and AX39, the
    /// same layout) the function at 0x6B818 sums the base timing (four maps by speed and fuel,
    /// blended by the coolant, 0x48004) and six corrections, limits it to −45…20°, and
    /// stores it here; in one mode (FFFF18F0 at 300 or more) it takes another chain's value
    /// instead [DER]. Raising the four base maps by 3° raises this by 3° and moves every
    /// injector pulse 3° earlier (200 µs at 2500 rpm); raising the map of that other chain
    /// moves neither at full load [MED]. AZ03 and AZ07 have the same function, instruction
    /// for instruction, at 0x6CCE8 and 0x6BF3C, storing at FFFF3B24 and FFFF3B20 [DER]; at
    /// full pedal in 4th at 2700 rpm they ask for 6.3° and 4.1° [MED].
    pub soi_asked: Option<u32>,
}

/// The releases known, the project's own first.
///
/// `NCLSW420AX36` is the Astra J's (A17DTJ), where every variable was found by its
/// behaviour [MED]. The others were derived from it [DER]: for every load of a variable's
/// address in its code, the place with the same instructions around it in the other image,
/// and the address loaded there. Every load that could be matched gave the same answer.
/// Torque, rail, boost and VGT were then checked against what the ECU itself reports on
/// diagnostics at seven operating points.
///
/// The exception is the torque, kept twice: where it is computed, and where 0x1A2D takes it
/// from. AZ03's second copy was found by the code that answers 0x1A2D; AZ07 has none, so
/// the first is used there.
pub const KNOWN: &[Software] = &[
    Software {
        id: "NCLSW420AX36",
        injection_time: 0x9_BC30,
        ram: AX,
    },
    Software {
        id: "NCLSW440AX39",
        injection_time: 0x9_BEEC,
        ram: AX,
    },
    Software {
        id: "NCLNP000AZ03",
        injection_time: 0x9_E164,
        ram: Ram {
            rpm: 0xFFFE_B944,
            torque: 0xFFFE_FDE0,
            quantity: 0xFFFE_FA88,
            idle_target: 0xFFFE_FCF4,
            egr_asked: 0xFFFF_1510,
            boost_asked: 0xFFFF_0024,
            scv_asked: 0xFFFE_FB70,
            rail_asked: 0xFFFE_FAB8,
            scv_command: 0xFFFE_FB54,
            vgt_command: 0xFFFE_FF7C,
            soi_asked: Some(0xFFFF_3B24),
        },
    },
    Software {
        id: "NCLNP030AZ07",
        injection_time: 0x9_EA54,
        ram: Ram {
            rpm: 0xFFFE_B944,
            torque: 0xFFFE_FDC8,
            quantity: 0xFFFE_FA88,
            idle_target: 0xFFFE_FCF4,
            egr_asked: 0xFFFF_1508,
            boost_asked: 0xFFFF_0020,
            scv_asked: 0xFFFE_FB70,
            rail_asked: 0xFFFE_FAB8,
            scv_command: 0xFFFE_FB54,
            vgt_command: 0xFFFE_FF78,
            soi_asked: Some(0xFFFF_3B20),
        },
    },
];

/// The layout AX36 and AX39 share.
const AX: Ram = Ram {
    rpm: 0xFFFE_B7E4,
    torque: 0xFFFE_FC4C,
    quantity: 0xFFFE_F8F4,
    idle_target: 0xFFFE_FB60,
    egr_asked: 0xFFFF_1370,
    boost_asked: 0xFFFE_FE84,
    scv_asked: 0xFFFE_F9DC,
    rail_asked: 0xFFFE_F924,
    scv_command: 0xFFFE_F9C0,
    vgt_command: 0xFFFE_FDDC,
    soi_asked: Some(0xFFFF_3974),
};

/// The release of `flash`, if it is one of those known.
pub fn identify(flash: &[u8]) -> Option<&'static Software> {
    KNOWN
        .iter()
        .find(|s| flash.windows(s.id.len()).any(|w| w == s.id.as_bytes()))
}

/// [`identify`], for the flash of a machine.
pub fn of(m: &sh7059::Machine) -> Option<&'static Software> {
    let flash: Vec<u8> = (0..sh7059::ROM_SIZE as u32)
        .map(|a| m.chip.peek(a))
        .collect();
    identify(&flash)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_flash_is_known_by_the_name_it_carries() {
        for s in KNOWN {
            let mut flash = vec![0xFF; 64];
            flash[10..22].copy_from_slice(s.id.as_bytes());
            assert_eq!(identify(&flash), Some(s));
        }
        assert_eq!(identify(&[0xFF; 64]), None);
        assert_eq!(identify(&[]), None);
    }
}
