/// The CPU's view of memory and on-chip peripherals.
///
/// Addresses are physical and data is big-endian, as on the chip. Reads take
/// `&mut self` because reading a peripheral register can have side effects (clearing a
/// status flag, popping a receive buffer).
///
/// Alignment is the CPU's business: it raises an address error before calling the bus
/// with a misaligned word or longword address.
pub trait Bus {
    /// Whether an SH-2A may run on this bus. The bus of a chip that is an SH-2E can say no:
    /// the core then does not look at [`Cpu::architecture`](crate::Cpu::architecture) for
    /// each instruction, and the choice costs that chip nothing.
    const SH2A: bool = true;

    /// Reads one byte.
    fn read8(&mut self, addr: u32) -> u8;
    /// Reads a 16-bit word from an even address.
    fn read16(&mut self, addr: u32) -> u16;
    /// Reads a 32-bit longword from an address that is a multiple of 4.
    fn read32(&mut self, addr: u32) -> u32;
    /// Writes one byte.
    fn write8(&mut self, addr: u32, value: u8);
    /// Writes a 16-bit word to an even address.
    fn write16(&mut self, addr: u32, value: u16);
    /// Writes a 32-bit longword to an address that is a multiple of 4.
    fn write32(&mut self, addr: u32, value: u32);

    /// Fetches an instruction from an even address. Separate from [`Bus::read16`] so an
    /// implementation can give code fetches a fast path, and so instruction fetches do not
    /// trigger peripheral read side effects in tracing.
    #[inline(always)]
    fn fetch16(&mut self, addr: u32) -> u16 {
        self.read16(addr)
    }

    /// Fetches an instruction and decodes it. An implementation can keep the decoding of
    /// code that never changes, such as flash, so the core skips the decode tables.
    #[inline(always)]
    fn fetch_decoded(&mut self, addr: u32) -> (u16, crate::Decoded) {
        let code = self.fetch16(addr);
        (code, crate::predecode(code))
    }
}
