package com.varuna.sh705x

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/** The debug view as `crates/android` writes it (`DebugView::text`, tested there too). */
class DebugDataTest {
    private val sep = DebugData.SECTION.toString()

    @Test
    fun the_sections_read_as_the_native_side_writes_them() {
        val text = listOf(
            "00001000\t30\tFFFF8000\t1\t00001000,0002FE68",
            "R0  00000000 R1  0000000A",
            "00001000\t7101\tADD #H'01,R1\n00001002\tAFFD\tBRA H'00001000",
            "FFFF8000  DE AD BE EF",
            "   12.000 ms  ECU  →  5E8  [8]  00 11",
            "[0.100 s] > 010C\n    41 0C 0B B8",
            "64\t1200\n72\t3",
        ).joinToString(sep)
        val d = DebugData(text)
        assertTrue(d.valid)
        assertEquals(0x1000L, d.pc)
        assertEquals(30L, d.instructions)
        assertEquals(0xFFFF8000L, d.memAddr)
        assertTrue(d.following)
        assertEquals(listOf(0x1000L, 0x2FE68L), d.breakpoints)
        assertEquals(2, d.code.size)
        assertEquals(CodeLine(0x1002L, "AFFD", "BRA H'00001000"), d.code[1])
        assertTrue(d.registers.contains("R1  0000000A"))
        assertEquals(1, d.can.size)
        assertEquals(2, d.console.size)
        assertEquals(listOf(64 to 1200L, 72 to 3L), d.interrupts)
    }

    @Test
    fun nothing_published_is_not_valid() {
        assertFalse(DebugData("").valid)
        val empty = DebugData(List(7) { "" }.joinToString(sep))
        assertTrue(empty.valid)
        assertTrue(empty.breakpoints.isEmpty() && empty.code.isEmpty() && empty.can.isEmpty())
    }
}
