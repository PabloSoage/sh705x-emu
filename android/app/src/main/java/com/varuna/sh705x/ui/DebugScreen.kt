package com.varuna.sh705x.ui

import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ExperimentalLayoutApi
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.text.KeyboardActions
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.material3.Button
import androidx.compose.material3.FilterChip
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.input.ImeAction
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.varuna.sh705x.DebugData
import com.varuna.sh705x.Native
import com.varuna.sh705x.R
import kotlinx.coroutines.delay

private val PC_LINE = Color(0x403C3C14)
private val BREAKPOINT = Color(0xFFFF8A80)

@Composable
private fun Mono(text: String, color: Color = Color.Unspecified, modifier: Modifier = Modifier) {
    Text(text, fontFamily = FontFamily.Monospace, fontSize = 12.sp, color = color, softWrap = false, modifier = modifier)
}

/**
 * As the desktop window's CPU, code and bottom panels: the code around the PC with its
 * breakpoints, stepping, the registers, a memory window, the CAN frames, the interrupts
 * and an ELM327 console. The bus is logged and the view published only while it is shown.
 */
@OptIn(ExperimentalLayoutApi::class)
@Composable
fun DebugScreen() {
    DisposableEffect(Unit) {
        Native.debug(true)
        onDispose { Native.debug(false) }
    }
    var view by remember { mutableStateOf(DebugData("")) }
    LaunchedEffect(Unit) {
        while (true) {
            DebugData(Native.debugView()).takeIf { it.valid }?.let { view = it }
            delay(100)
        }
    }
    var page by remember { mutableIntStateOf(0) }
    var error by remember { mutableStateOf("") }
    val pages = listOf(
        R.string.debug_code, R.string.debug_cpu, R.string.debug_memory,
        R.string.debug_can, R.string.debug_interrupts, R.string.debug_console,
    )
    FlowRow(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
        pages.forEachIndexed { k, label ->
            FilterChip(selected = page == k, onClick = { page = k }, label = { Text(stringResource(label)) })
        }
    }
    if (error.isNotEmpty()) Text(error, color = MaterialTheme.colorScheme.error)
    val scroll = rememberScrollState()
    when (page) {
        0 -> Code(view) { error = it }
        1 -> Mono(view.registers, modifier = Modifier.horizontalScroll(scroll))
        2 -> Memory(view) { error = it }
        3 -> Lines(view.can, R.string.debug_no_frames)
        4 -> if (view.interrupts.isEmpty()) {
            Text(stringResource(R.string.debug_no_interrupts))
        } else {
            Column { view.interrupts.forEach { (v, n) -> Mono("vector %3d: %d".format(v, n)) } }
        }
        5 -> Console(view)
    }
}

@OptIn(ExperimentalLayoutApi::class)
@Composable
private fun Code(view: DebugData, onError: (String) -> Unit) {
    var at by remember { mutableStateOf("") }
    var bp by remember { mutableStateOf("") }
    Text(stringResource(R.string.debug_at_pc, view.pc, view.instructions), style = MaterialTheme.typography.bodyMedium)
    FlowRow(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        Button(onClick = { Native.step(1) }) { Text(stringResource(R.string.debug_step)) }
        OutlinedButton(onClick = { Native.step(100) }) { Text(stringResource(R.string.debug_step_100)) }
        OutlinedButton(onClick = { Native.step(10_000) }) { Text(stringResource(R.string.debug_step_10000)) }
        FilterChip(
            selected = view.following,
            onClick = { onError(Native.codeAt(if (view.following) "%08X".format(view.pc) else "")) },
            label = { Text(stringResource(R.string.debug_follow_pc)) },
        )
    }
    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        OutlinedTextField(
            value = at, onValueChange = { at = it }, singleLine = true,
            label = { Text(stringResource(R.string.debug_go_to)) },
            keyboardOptions = KeyboardOptions(imeAction = ImeAction.Go),
            keyboardActions = KeyboardActions(onGo = { onError(Native.codeAt(at)) }),
            modifier = Modifier.weight(1f),
        )
        OutlinedTextField(
            value = bp, onValueChange = { bp = it }, singleLine = true,
            label = { Text(stringResource(R.string.debug_add_breakpoint)) },
            keyboardOptions = KeyboardOptions(imeAction = ImeAction.Done),
            keyboardActions = KeyboardActions(onDone = {
                val all = view.breakpoints.map { "%08X".format(it) } + bp
                onError(Native.breakpoints(all.joinToString(",")))
                bp = ""
            }),
            modifier = Modifier.weight(1f),
        )
    }
    Text(
        stringResource(
            R.string.debug_breakpoints,
            if (view.breakpoints.isEmpty()) "—" else view.breakpoints.joinToString(", ") { "%08X".format(it) },
        ),
        style = MaterialTheme.typography.bodySmall,
    )
    val scroll = rememberScrollState()
    Column(Modifier.fillMaxWidth().horizontalScroll(scroll)) {
        view.code.forEach { l ->
            val isBp = l.addr in view.breakpoints
            val line = "%s %08X  %s  %s".format(if (isBp) "●" else " ", l.addr, l.code, l.text)
            Mono(
                line,
                color = if (isBp) BREAKPOINT else Color.Unspecified,
                modifier = Modifier
                    .then(if (l.addr == view.pc) Modifier.background(PC_LINE) else Modifier)
                    .clickable {
                        // A tap toggles a breakpoint, as a click does in the window.
                        val next = if (isBp) view.breakpoints - l.addr else view.breakpoints + l.addr
                        onError(Native.breakpoints(next.joinToString(",") { "%08X".format(it) }))
                    }
                    .padding(vertical = 1.dp),
            )
        }
    }
    Text(stringResource(R.string.debug_tap_hint), style = MaterialTheme.typography.bodySmall)
}

@Composable
private fun Memory(view: DebugData, onError: (String) -> Unit) {
    var at by remember { mutableStateOf("") }
    OutlinedTextField(
        value = at, onValueChange = { at = it }, singleLine = true,
        label = { Text(stringResource(R.string.debug_address)) },
        keyboardOptions = KeyboardOptions(imeAction = ImeAction.Go),
        keyboardActions = KeyboardActions(onGo = { onError(Native.memoryAt(at)) }),
        modifier = Modifier.fillMaxWidth(),
    )
    Text(stringResource(R.string.debug_memory_hint), style = MaterialTheme.typography.bodySmall)
    val scroll = rememberScrollState()
    Mono(view.memory, modifier = Modifier.horizontalScroll(scroll))
}

@Composable
private fun Lines(lines: List<String>, empty: Int, newestFirst: Boolean = true) {
    if (lines.isEmpty()) {
        Text(stringResource(empty))
        return
    }
    val scroll = rememberScrollState()
    // The CAN frames newest first, so they show without scrolling down; the console in
    // order, a command above its answer.
    val shown = if (newestFirst) lines.asReversed() else lines.takeLast(40)
    Column(Modifier.horizontalScroll(scroll)) { shown.forEach { Mono(it) } }
}

@Composable
private fun Console(view: DebugData) {
    var line by remember { mutableStateOf("") }
    val send = {
        Native.elm(line)
        line = ""
    }
    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        OutlinedTextField(
            value = line, onValueChange = { line = it }, singleLine = true,
            label = { Text(stringResource(R.string.debug_command)) },
            keyboardOptions = KeyboardOptions(imeAction = ImeAction.Send),
            keyboardActions = KeyboardActions(onSend = { send() }),
            modifier = Modifier.weight(1f),
        )
        Button(onClick = send) { Text(stringResource(R.string.debug_send)) }
    }
    Text(stringResource(R.string.debug_console_hint), style = MaterialTheme.typography.bodySmall)
    Lines(view.console, R.string.debug_no_console, newestFirst = false)
}
