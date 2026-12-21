//! A watch list of RAM variables, named as an ASAP2 file names them (or by address), each
//! with its history in ECU time, for a front end to list and plot.

use crate::a2l::{Conversion, Datatype, Measurement};
use bridge::link::CYCLES_PER_US;
use sh7059::Machine;
use std::collections::VecDeque;

/// One variable watched.
#[derive(Clone, Debug)]
pub struct Watched {
    /// What it is and how to read it.
    pub var: Measurement,
    /// Drawn on the plot.
    pub plotted: bool,
    /// Its value when last sampled.
    pub value: f64,
    /// (ECU time in ms, value), oldest first.
    pub history: VecDeque<(f64, f64)>,
}

/// The variables watched.
#[derive(Clone, Debug, Default)]
pub struct Watchlist {
    /// In the order they were added.
    pub vars: Vec<Watched>,
    /// ECU time of the last sample, ms.
    last: Option<f64>,
}

impl Watchlist {
    /// ECU time between two samples kept, ms.
    pub const EVERY_MS: f64 = 2.0;
    /// Samples kept per variable: 40 s of ECU time.
    pub const KEPT: usize = 20_000;

    /// Adds a variable, unless one at the same address with the same name is there.
    pub fn add(&mut self, var: Measurement) {
        if self
            .vars
            .iter()
            .any(|w| w.var.address == var.address && w.var.name == var.name)
        {
            return;
        }
        self.vars.push(Watched {
            var,
            plotted: true,
            value: f64::NAN,
            history: VecDeque::new(),
        });
    }

    /// Takes the variable at `i` off the list.
    pub fn remove(&mut self, i: usize) {
        if i < self.vars.len() {
            self.vars.remove(i);
        }
    }

    /// Reads every variable now, and keeps the values if [`Self::EVERY_MS`] of ECU time
    /// have passed since the last sample kept (or time went back: a reset).
    pub fn sample(&mut self, m: &Machine) {
        if self.vars.is_empty() {
            return;
        }
        let now = m.cpu.cycles as f64 / (CYCLES_PER_US as f64 * 1e3);
        let read = |a: u32| m.chip.peek(a);
        let keep = match self.last {
            Some(t) if now < t => {
                for w in &mut self.vars {
                    w.history.clear();
                }
                true
            }
            Some(t) => now - t >= Self::EVERY_MS,
            None => true,
        };
        for w in &mut self.vars {
            w.value = w.var.value(&read);
            if keep {
                if w.history.len() == Self::KEPT {
                    w.history.pop_front();
                }
                w.history.push_back((now, w.value));
            }
        }
        if keep {
            self.last = Some(now);
        }
    }
}

/// A variable at an address with no description: its raw value, of type `datatype`.
pub fn at_address(address: u32, datatype: Datatype) -> Measurement {
    Measurement {
        name: format!("0x{address:08X}"),
        description: String::new(),
        address,
        datatype,
        conversion: Conversion::Identity,
        unit: String::new(),
        big_endian: true,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sh7059::Sh7059;

    #[test]
    fn a_watched_variable_follows_ram_in_ecu_time() {
        let mut flash = vec![0xFFu8; sh7059::ROM_SIZE];
        // reset vector: PC 0x1000, SP at the top of RAM; the program loops on itself
        flash[0..4].copy_from_slice(&0x1000u32.to_be_bytes());
        flash[4..8].copy_from_slice(&0xFFFF_BFFCu32.to_be_bytes());
        flash[0x1000..0x1004].copy_from_slice(&[0xAF, 0xFE, 0x00, 0x09]); // bra self; nop
        let mut m = Machine::new(Sh7059::new(&flash).unwrap(), true);
        let a = sh7059::RAM_BASE + 0x100;
        let mut w = Watchlist::default();
        w.add(at_address(a, Datatype::U16));
        w.add(at_address(a, Datatype::U16)); // the same: not twice
        assert_eq!(w.vars.len(), 1);
        m.chip.poke_ram(a, 0x12);
        m.chip.poke_ram(a + 1, 0x34);
        w.sample(&m);
        assert_eq!(w.vars[0].value, 0x1234 as f64);
        w.sample(&m); // no ECU time has passed: not kept again
        assert_eq!(w.vars[0].history.len(), 1);
        m.run(200_000); // well over 2 ms at about one instruction a cycle or two
        w.sample(&m);
        assert_eq!(w.vars[0].history.len(), 2);
        w.remove(0);
        assert!(w.vars.is_empty());
    }
}
