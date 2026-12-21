package com.varuna.sh705x

/** One disassembled instruction. */
data class CodeLine(val addr: Long, val code: String, val text: String)

/**
 * The debug tab's view, as [Native.debugView] gives it: seven sections separated by the
 * ASCII group separator (see `crates/android/src/debug.rs`).
 */
class DebugData(text: String) {
    private val s = text.split(SECTION)

    /** Whether the native side has published a view yet. */
    val valid = s.size == 7

    private val head = s.getOrNull(0)?.split('\t').orEmpty()

    val pc: Long = head.getOrNull(0)?.toLongOrNull(16) ?: 0
    val instructions: Long = head.getOrNull(1)?.toLongOrNull() ?: 0
    val memAddr: Long = head.getOrNull(2)?.toLongOrNull(16) ?: 0
    val following: Boolean = head.getOrNull(3) == "1"
    val breakpoints: List<Long> =
        head.getOrNull(4).orEmpty().split(',').mapNotNull { it.toLongOrNull(16) }

    val registers: String = s.getOrNull(1).orEmpty()

    val code: List<CodeLine> = s.getOrNull(2).orEmpty().lineSequence().mapNotNull { l ->
        val c = l.split('\t', limit = 3)
        if (c.size < 3) null else c[0].toLongOrNull(16)?.let { CodeLine(it, c[1], c[2]) }
    }.toList()

    val memory: String = s.getOrNull(3).orEmpty()
    val can: List<String> = lines(4)
    val console: List<String> = lines(5)

    /** Interrupts taken: vector to count. */
    val interrupts: List<Pair<Int, Long>> = lines(6).mapNotNull { l ->
        val c = l.split('\t')
        val v = c.getOrNull(0)?.toIntOrNull()
        val n = c.getOrNull(1)?.toLongOrNull()
        if (v == null || n == null) null else v to n
    }

    private fun lines(k: Int): List<String> =
        s.getOrNull(k).orEmpty().lines().filter { it.isNotEmpty() }

    companion object {
        const val SECTION = '\u001d'
    }
}
