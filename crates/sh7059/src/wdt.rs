//! Watchdog timer (manual section 13).
//!
//! | Read address | Write | Register | Bits |
//! |---|---|---|---|
//! | `FFFFEC10` (byte) | word `A5xx` to `FFFFEC10` | TCSR | OVF (7), WT/IT (6), TME (5), CKS2..0 (2..0); bits 4 and 3 read 1 |
//! | `FFFFEC11` (byte) | word `5Axx` to `FFFFEC10` | TCNT | 8-bit up-counter |
//! | `FFFFEC13` (byte) | word `A500` / `5Axx` to `FFFFEC12` | RSTCSR | WOVF (7), RSTE (6), RSTS (5); bits 4..0 read 1 |
//!
//! TCNT counts φ/2 to φ/8192 while TME is set. On overflow (H'FF to H'00), in interval
//! timer mode (WT/IT = 0) it sets OVF and requests ITI (vector 224, IPRL bits 7..4); in
//! watchdog mode it sets WOVF, and with RSTE would reset the chip. This model does not
//! reset the chip: it counts the reset it would have made ([`Wdt::resets`]) and, as
//! without RSTE, clears TCNT and TCSR. The Astra's firmware runs it as an interval timer
//! with ITI at level 0.
//!
//! Byte writes, and words without the right key in their upper byte, are ignored (13.2.4).
//! Like the CMT, the counter is not ticked: it keeps the count at a reference cycle.

/// First register address.
pub const BASE: u32 = 0xFFFF_EC10;
/// One past the last register address.
pub const END: u32 = 0xFFFF_EC14;

const OVF: u8 = 0x80;
const WT: u8 = 0x40;
const TME: u8 = 0x20;
const TCSR_FIXED: u8 = 0x18;
const WOVF: u8 = 0x80;
const RSTCSR_WRITABLE: u8 = 0x60;
const RSTCSR_FIXED: u8 = 0x1F;

/// The watchdog timer.
#[derive(Clone, Debug, Default)]
pub struct Wdt {
    /// TCSR without its fixed bits.
    tcsr: u8,
    /// RSTCSR without its fixed bits.
    rstcsr: u8,
    /// TCNT at `base_cycle`.
    cnt: u8,
    /// CPU cycle at which the count was `cnt`.
    base_cycle: u64,
    /// Overflows since power-on.
    pub overflows: u64,
    /// Watchdog-mode overflows with RSTE set: resets the chip would have made.
    pub resets: u64,
}

impl Wdt {
    fn running(&self) -> bool {
        self.tcsr & TME != 0
    }

    /// CPU cycles per count: φ divided by 2, 64, 128, 256, 512, 1024, 4096 or 8192.
    fn cycles_per_count(&self) -> u64 {
        [2, 64, 128, 256, 512, 1024, 4096, 8192][(self.tcsr & 7) as usize]
    }

    /// The count at `now`; overflows up to `now` are taken by [`Wdt::advance`] first.
    fn count_at(&self, now: u64) -> u8 {
        if !self.running() {
            return self.cnt;
        }
        let elapsed = (now - self.base_cycle) / self.cycles_per_count();
        self.cnt.wrapping_add(elapsed as u8)
    }

    /// CPU cycle of the next overflow, if counting.
    fn next_overflow(&self) -> Option<u64> {
        self.running()
            .then(|| self.base_cycle + (0x100 - u64::from(self.cnt)) * self.cycles_per_count())
    }

    fn resync(&mut self, now: u64) {
        if self.running() {
            self.cnt = self.count_at(now);
            self.base_cycle = now - (now - self.base_cycle) % self.cycles_per_count();
        }
    }

    /// Takes the overflows up to `now`.
    pub fn advance(&mut self, now: u64) {
        while let Some(t) = self.next_overflow() {
            if t > now {
                break;
            }
            self.overflows += 1;
            self.cnt = 0;
            self.base_cycle = t;
            if self.tcsr & WT == 0 {
                self.tcsr |= OVF;
            } else {
                self.rstcsr |= WOVF;
                if self.rstcsr & 0x40 != 0 {
                    self.resets += 1;
                }
                // TCNT and TCSR are reset within the WDT (13.2.3, RSTE = 0).
                self.tcsr = 0;
            }
        }
    }

    /// The earliest cycle at which something will happen.
    pub fn next_event(&self) -> u64 {
        self.next_overflow().unwrap_or(u64::MAX)
    }

    /// Whether ITI is requested: an overflow in interval timer mode not yet cleared.
    pub fn requesting(&self) -> bool {
        self.tcsr & (OVF | WT) == OVF
    }

    /// The four register bytes from [`BASE`] as read at `now`.
    pub fn store(&self, now: u64, regs: &mut [u8]) {
        regs[0] = self.tcsr | TCSR_FIXED;
        regs[1] = self.count_at(now);
        regs[2] = 0xFF;
        regs[3] = self.rstcsr | RSTCSR_FIXED;
    }

    /// Takes a write of `bytes` at `addr`.
    pub fn write(&mut self, now: u64, addr: u32, bytes: &[u8]) {
        for (k, word) in bytes.chunks_exact(2).enumerate() {
            let at = addr + 2 * k as u32;
            if at & 1 != 0 {
                continue;
            }
            let (key, data) = (word[0], word[1]);
            match (at, key) {
                (0xFFFF_EC10, 0xA5) => {
                    self.resync(now);
                    let was_running = self.running();
                    // OVF: only cleared, by writing 0 (after reading it set).
                    let ovf = self.tcsr & data & OVF;
                    self.tcsr = (data & (WT | TME | 7)) | ovf;
                    if !self.running() {
                        self.cnt = 0;
                    } else if !was_running {
                        self.base_cycle = now;
                    }
                }
                (0xFFFF_EC10, 0x5A) => {
                    self.cnt = data;
                    self.base_cycle = now;
                }
                (0xFFFF_EC12, 0xA5) if data == 0 => self.rstcsr &= !WOVF,
                (0xFFFF_EC12, 0x5A) => {
                    self.rstcsr = (self.rstcsr & WOVF) | (data & RSTCSR_WRITABLE);
                }
                _ => {}
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn regs(w: &Wdt, now: u64) -> [u8; 4] {
        let mut r = [0; 4];
        w.store(now, &mut r);
        r
    }

    #[test]
    fn the_firmwares_interval_timer_overflows_every_3_3_ms() {
        let mut w = Wdt::default();
        assert_eq!(regs(&w, 0), [0x18, 0, 0xFF, 0x1F], "reset values");
        // As the firmware at 0x077C: RSTCSR 5A1F, TCNT 5A00, TCSR A53D (TME, φ/1024).
        w.write(0, BASE + 2, &[0x5A, 0x1F]);
        w.write(0, BASE, &[0x5A, 0x00]);
        w.write(100, BASE, &[0xA5, 0x3D]);
        assert_eq!(regs(&w, 100)[0], 0x3D);
        let overflow = 100 + 256 * 1024;
        assert_eq!(w.next_event(), overflow);
        assert_eq!(regs(&w, 100 + 1024 * 10)[1], 10);
        w.advance(overflow - 1);
        assert!(!w.requesting());
        w.advance(overflow);
        assert!(w.requesting());
        assert_eq!(regs(&w, overflow)[0], 0xBD, "OVF set");
        // Cleared by writing 0 to OVF; the counter goes on.
        w.write(overflow + 5, BASE, &[0xA5, 0x3D]);
        assert!(!w.requesting());
        assert_eq!(w.next_event(), overflow + 256 * 1024);
        // A byte write is ignored, and so is a word with the wrong key.
        w.write(overflow + 6, BASE, &[0x00]);
        w.write(overflow + 6, BASE, &[0x12, 0x00]);
        assert_eq!(regs(&w, overflow + 6)[0], 0x3D);
    }

    #[test]
    fn watchdog_mode_sets_wovf_and_counts_the_reset_it_would_make() {
        let mut w = Wdt::default();
        w.write(0, BASE + 2, &[0x5A, 0x40]); // RSTE
        w.write(0, BASE, &[0xA5, 0x60]); // WT/IT, TME, φ/2
        w.advance(512);
        assert_eq!((w.overflows, w.resets), (1, 1));
        assert_eq!(regs(&w, 512)[3] & 0x80, 0x80, "WOVF");
        assert!(!w.requesting(), "no ITI in watchdog mode");
        assert_eq!(w.next_event(), u64::MAX, "TCSR cleared: stopped");
        w.write(600, BASE + 2, &[0xA5, 0x00]);
        assert_eq!(regs(&w, 600)[3], 0x5F, "WOVF cleared, RSTE kept");
    }
}
