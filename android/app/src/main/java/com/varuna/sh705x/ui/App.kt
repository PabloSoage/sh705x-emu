package com.varuna.sh705x.ui

import android.content.Context
import android.net.Uri
import android.provider.OpenableColumns
import java.io.File
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ExperimentalLayoutApi
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.aspectRatio
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.safeDrawingPadding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.Card
import androidx.compose.material3.FilterChip
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Slider
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableFloatStateOf
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.Alignment
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.material3.Checkbox
import com.varuna.sh705x.update.AppUpdate
import com.varuna.sh705x.update.UpdateDialog
import androidx.compose.ui.res.stringArrayResource
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.compose.LifecycleEventEffect
import com.varuna.sh705x.Frame
import com.varuna.sh705x.Native
import com.varuna.sh705x.R
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.delay
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext

/** History windows, ms (as the desktop view's). */
private val WINDOWS_MS = doubleArrayOf(10.0, 50.0, 200.0, 1000.0, 5000.0, 20000.0)

/** ECU time per wall-clock time to choose from. */
private val SPEEDS = doubleArrayOf(1.0, 0.1, 0.01, 0.001)

/** Columns a frame asks for: about one per two pixels of a phone's width. */
private const val COLUMNS = 480

/** The traces in each chart, in `session::scope::TRACES` order (as the desktop view's). */
private val PANELS = listOf(
    intArrayOf(0),
    intArrayOf(1, 2, 3),
    intArrayOf(4, 5),
    intArrayOf(6, 9),
    intArrayOf(7, 8),
    intArrayOf(10, 11),
    intArrayOf(12),
    intArrayOf(13),
    intArrayOf(14),
)

/** A dump picked from the phone's storage: its name and bytes, in memory only. */
class Picked(val name: String, val bytes: ByteArray)

/** A native library picked from the phone's storage: its name, size and the app's own copy. */
class PickedLibrary(val name: String, val size: Long, val path: String)

/**
 * Copies the library at [uri] into the app's own storage, where it can be loaded: under a name
 * of its own each time (a library loaded once stays loaded under its path), read-only, and the
 * copies of earlier picks removed.
 */
private suspend fun copyLibrary(context: Context, uri: Uri): PickedLibrary = withContext(Dispatchers.IO) {
    val name = context.contentResolver.query(uri, arrayOf(OpenableColumns.DISPLAY_NAME), null, null, null)
        ?.use { c -> if (c.moveToFirst()) c.getString(0) else null }
        ?: uri.lastPathSegment.orEmpty()
    val dir = File(context.filesDir, "native").apply { mkdirs() }
    dir.listFiles()?.forEach { it.delete() }
    val file = File(dir, "fw-${System.currentTimeMillis()}.so")
    context.contentResolver.openInputStream(uri)?.use { input ->
        file.outputStream().use { input.copyTo(it) }
    }
    file.setReadOnly()
    PickedLibrary(name, file.length(), file.absolutePath)
}

/** A picked file: its display name and bytes. */
internal suspend fun read(context: Context, uri: Uri): Picked = withContext(Dispatchers.IO) {
    val name = context.contentResolver.query(uri, arrayOf(OpenableColumns.DISPLAY_NAME), null, null, null)
        ?.use { c -> if (c.moveToFirst()) c.getString(0) else null }
        ?: uri.lastPathSegment.orEmpty()
    val bytes = context.contentResolver.openInputStream(uri)?.use { it.readBytes() } ?: ByteArray(0)
    Picked(name, bytes)
}

/** The app: the load screen, then the ECU running; [theme] and [onTheme] for the theme row. */
@Composable
fun App(theme: ThemeChoice, onTheme: (ThemeChoice) -> Unit) {
    val context = LocalContext.current
    val scope = rememberCoroutineScope()
    var flash by remember { mutableStateOf<Picked?>(null) }
    var eeprom by remember { mutableStateOf<Picked?>(null) }
    var library by remember { mutableStateOf<PickedLibrary?>(null) }
    var on by remember { mutableStateOf(false) }
    var error by remember { mutableStateOf<String?>(null) }
    var frame by remember { mutableStateOf(Frame.EMPTY) }
    var window by remember { mutableIntStateOf(1) }

    val pickFlash = rememberLauncherForActivityResult(ActivityResultContracts.OpenDocument()) { uri ->
        if (uri != null) scope.launch { flash = read(context, uri) }
    }
    val pickEeprom = rememberLauncherForActivityResult(ActivityResultContracts.OpenDocument()) { uri ->
        if (uri != null) scope.launch { eeprom = read(context, uri) }
    }
    val pickLibrary = rememberLauncherForActivityResult(ActivityResultContracts.OpenDocument()) { uri ->
        if (uri != null) scope.launch { library = copyLibrary(context, uri) }
    }

    // Out of sight, the ECU pauses rather than run on in the background.
    LifecycleEventEffect(Lifecycle.Event.ON_STOP) {
        if (on) Native.run(false)
    }

    LaunchedEffect(on, window) {
        while (on) {
            val f = Frame(Native.frame(WINDOWS_MS[window] * 1000.0, COLUMNS))
            if (f.valid) frame = f
            delay(33)
        }
    }

    Surface(Modifier.fillMaxSize(), color = MaterialTheme.colorScheme.background) {
        Column(
            Modifier
                .safeDrawingPadding()
                .verticalScroll(rememberScrollState())
                .padding(horizontal = 16.dp, vertical = 8.dp),
            verticalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            Text(stringResource(R.string.app_name), style = MaterialTheme.typography.titleLarge)
            if (!on) {
                Load(
                    flash = flash,
                    eeprom = eeprom,
                    library = library,
                    error = error,
                    onFlash = { pickFlash.launch(arrayOf("*/*")) },
                    onEeprom = { pickEeprom.launch(arrayOf("*/*")) },
                    onLibrary = { pickLibrary.launch(arrayOf("*/*")) },
                    onNoLibrary = { library = null },
                    onPowerOn = {
                        val f = flash ?: return@Load
                        scope.launch {
                            val e = withContext(Dispatchers.Default) { Native.open(f.bytes, eeprom?.bytes, library?.path) }
                            if (e.isEmpty()) {
                                // The plugins set to load at power-on.
                                val bad = withContext(Dispatchers.IO) {
                                    Native.pluginsLoadEnabled(context.filesDir.absolutePath + "/plugins-library")
                                }
                                error = bad.ifEmpty { null }
                                on = true
                            } else {
                                error = e
                            }
                        }
                    },
                )
            } else {
                Engine(frame, window, onWindow = { window = it }, onOff = {
                    Native.close()
                    on = false
                    frame = Frame.EMPTY
                })
            }
            ThemeRow(theme, onTheme)
            Updates()
        }
    }

    // Once per process, and only offered, never forced; not over a running ECU.
    var updateDismissed by rememberSaveable { mutableStateOf(false) }
    LaunchedEffect(Unit) {
        if (loadCheckUpdates(context)) AppUpdate.checkOnStart(context.applicationContext)
    }
    (AppUpdate.status as? AppUpdate.Status.Available)?.let { available ->
        if (!updateDismissed && !on) UpdateDialog(available.update, onDismiss = { updateDismissed = true })
    }
}

/** The version, a new release if there is one, a check by hand, and the check at start switched off. */
@Composable
private fun Updates() {
    val context = LocalContext.current
    var showing by remember { mutableStateOf(false) }
    var onStart by remember { mutableStateOf(loadCheckUpdates(context)) }
    Text(stringResource(R.string.updates), style = MaterialTheme.typography.labelLarge)
    Text(
        stringResource(R.string.update_version, AppUpdate.installedVersion(context).ifEmpty { "?" }),
        style = MaterialTheme.typography.bodySmall,
    )
    when (val s = AppUpdate.status) {
        is AppUpdate.Status.Available -> {
            Text(
                stringResource(R.string.update_new, s.update.title),
                style = MaterialTheme.typography.bodyMedium,
                color = MaterialTheme.colorScheme.primary,
            )
            OutlinedButton(onClick = { showing = true }) { Text(stringResource(R.string.update_see)) }
            if (showing) UpdateDialog(s.update, onDismiss = { showing = false })
        }
        AppUpdate.Status.UpToDate -> Text(stringResource(R.string.update_up_to_date), style = MaterialTheme.typography.bodySmall)
        AppUpdate.Status.Failed -> Text(
            stringResource(R.string.update_check_failed),
            color = MaterialTheme.colorScheme.error,
            style = MaterialTheme.typography.bodySmall,
        )
        else -> Unit
    }
    if (AppUpdate.status !is AppUpdate.Status.Available) {
        OutlinedButton(
            onClick = { AppUpdate.check(context.applicationContext) },
            enabled = AppUpdate.status != AppUpdate.Status.Checking,
        ) {
            Text(
                stringResource(
                    if (AppUpdate.status == AppUpdate.Status.Checking) R.string.update_checking else R.string.update_check,
                ),
            )
        }
    }
    Row(verticalAlignment = Alignment.CenterVertically) {
        Checkbox(checked = onStart, onCheckedChange = {
            onStart = it
            saveCheckUpdates(context, it)
        })
        Text(stringResource(R.string.update_check_on_start), style = MaterialTheme.typography.bodySmall)
    }
}

/** Picking the dumps and powering the ECU on. */
@Composable
private fun Load(
    flash: Picked?,
    eeprom: Picked?,
    library: PickedLibrary?,
    error: String?,
    onFlash: () -> Unit,
    onEeprom: () -> Unit,
    onLibrary: () -> Unit,
    onNoLibrary: () -> Unit,
    onPowerOn: () -> Unit,
) {
    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            Text(stringResource(R.string.load_intro), style = MaterialTheme.typography.bodyMedium)
            OutlinedButton(onClick = onFlash) {
                Text(flash?.let { stringResource(R.string.picked, it.name, it.bytes.size) } ?: stringResource(R.string.pick_flash))
            }
            OutlinedButton(onClick = onEeprom) {
                Text(eeprom?.let { stringResource(R.string.picked, it.name, it.bytes.size) } ?: stringResource(R.string.pick_eeprom))
            }
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp), verticalAlignment = Alignment.CenterVertically) {
                OutlinedButton(onClick = onLibrary) {
                    Text(library?.let { stringResource(R.string.picked, it.name, it.size.toInt()) } ?: stringResource(R.string.pick_native))
                }
                if (library != null) OutlinedButton(onClick = onNoLibrary) { Text(stringResource(R.string.native_none)) }
            }
            Text(stringResource(R.string.native_hint), style = MaterialTheme.typography.bodySmall)
            Button(onClick = onPowerOn, enabled = flash != null) { Text(stringResource(R.string.power_on)) }
            error?.let { Text(it, color = MaterialTheme.colorScheme.error) }
            Text(stringResource(R.string.no_firmware), style = MaterialTheme.typography.bodySmall)
        }
    }
}

/** The engine's physics beside the plants: a model, not measured; and its feed to the ECU. */
@Composable
private fun Physics() {
    var lines by remember { mutableStateOf("") }
    var curve by remember { mutableStateOf(emptyList<Float>()) }
    var feed by rememberSaveable { mutableStateOf(false) }
    var shaft by rememberSaveable { mutableStateOf(false) }
    LaunchedEffect(Unit) {
        while (true) {
            lines = Native.physics()
            curve = Native.physicsCurve().split(' ').mapNotNull { it.toFloatOrNull() }
            delay(500)
        }
    }
    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(12.dp)) {
            Text(stringResource(R.string.physics_title), style = MaterialTheme.typography.labelLarge)
            Row(verticalAlignment = Alignment.CenterVertically) {
                Checkbox(checked = feed, onCheckedChange = {
                    feed = it
                    Native.physicsFeed(it)
                })
                Text(stringResource(R.string.physics_feed), style = MaterialTheme.typography.bodySmall)
            }
            Row(verticalAlignment = Alignment.CenterVertically) {
                Checkbox(checked = shaft, onCheckedChange = {
                    shaft = it
                    Native.physicsShaft(it)
                })
                Text(stringResource(R.string.physics_shaft), style = MaterialTheme.typography.bodySmall)
            }
            PressureCurve(curve, stringResource(R.string.physics_curve), stringResource(R.string.physics_tdc))
            Text(lines, fontFamily = FontFamily.Monospace, fontSize = 11.sp)
        }
    }
}

/** The ECU running: status, controls and the engine view. */
@OptIn(ExperimentalLayoutApi::class)
@Composable
private fun Engine(frame: Frame, window: Int, onWindow: (Int) -> Unit, onOff: () -> Unit) {
    var rpm by remember { mutableFloatStateOf(750f) }
    val context = LocalContext.current
    val scope = rememberCoroutineScope()
    // The A/D codes, flat out, and where a recorded drive is (Native.inputs).
    var inputs by remember { mutableStateOf(emptyList<String>()) }
    LaunchedEffect(Unit) {
        while (true) {
            inputs = Native.inputs().split('\n')
            delay(300)
        }
    }
    val flatOut = inputs.getOrNull(32) == "1"
    val drive = inputs.getOrNull(33).orEmpty().split('\t').mapNotNull { it.toDoubleOrNull() }
    var driveNote by remember { mutableStateOf<String?>(null) }
    val pickDrive = rememberLauncherForActivityResult(ActivityResultContracts.OpenDocument()) { uri ->
        if (uri != null) scope.launch {
            val csv = withContext(Dispatchers.IO) {
                context.contentResolver.openInputStream(uri)?.use { it.readBytes().decodeToString() }.orEmpty()
            }
            driveNote = Native.drive(csv).ifEmpty { null }
        }
    }
    var pedal by remember { mutableFloatStateOf(0f) }
    val names = stringArrayResource(R.array.trace_names).toList()
    val units = remember { Native.traces().lines().map { it.substringAfter('\t') } }
    val panels = stringArrayResource(R.array.panels)

    Text(
        stringResource(
            R.string.status,
            frame.nowUs / 1e6,
            frame.rpm,
            frame.realTime,
        ),
        style = MaterialTheme.typography.bodyMedium,
    )
    frame.native?.let { on ->
        Text(
            stringResource(if (on) R.string.native_on else R.string.native_off),
            style = MaterialTheme.typography.bodySmall,
        )
    }
    Native.stop().takeIf { it.isNotEmpty() }?.let {
        Text(stringResource(R.string.stopped_by, it), color = MaterialTheme.colorScheme.error)
    }

    FlowRow(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        Button(onClick = { Native.run(!frame.running) }) {
            Text(stringResource(if (frame.running) R.string.pause else R.string.run))
        }
        OutlinedButton(onClick = { Native.nextTooth() }) { Text(stringResource(R.string.next_tooth)) }
        OutlinedButton(onClick = { Native.nextEdge() }) { Text(stringResource(R.string.next_edge)) }
        OutlinedButton(onClick = {
            Native.preset(true)
            Native.plants(Frame.PLANTS_TURNING)
            Native.run(true)
            rpm = 750f
        }) { Text(stringResource(R.string.idle_on_torque)) }
        OutlinedButton(onClick = { pickDrive.launch(arrayOf("*/*")) }) { Text(stringResource(R.string.recorded_drive)) }
        OutlinedButton(onClick = onOff) { Text(stringResource(R.string.power_off)) }
    }
    if (drive.size == 2) {
        Text(stringResource(R.string.drive_at, drive[0], drive[1]), style = MaterialTheme.typography.bodySmall)
    }
    driveNote?.let { Text(it, color = MaterialTheme.colorScheme.error, style = MaterialTheme.typography.bodySmall) }

    Text(stringResource(R.string.speed), style = MaterialTheme.typography.labelLarge)
    FlowRow(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        for (s in SPEEDS) {
            FilterChip(
                selected = frame.speed == s,
                onClick = { Native.speed(s) },
                label = { Text(if (s == 1.0) stringResource(R.string.real_time) else "×$s") },
            )
        }
        FilterChip(
            selected = flatOut,
            onClick = { Native.flatOut(!flatOut) },
            label = { Text(stringResource(R.string.flat_out)) },
        )
    }

    // The engine, or the maps it reads (traced only while shown: about 6 % slower).
    var tab by remember { mutableIntStateOf(0) }
    FlowRow(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        FilterChip(selected = tab == 0, onClick = { tab = 0 }, label = { Text(stringResource(R.string.tab_engine)) })
        FilterChip(selected = tab == 1, onClick = { tab = 1 }, label = { Text(stringResource(R.string.tab_maps)) })
        FilterChip(selected = tab == 2, onClick = { tab = 2 }, label = { Text(stringResource(R.string.tab_faults)) })
        FilterChip(selected = tab == 3, onClick = { tab = 3 }, label = { Text(stringResource(R.string.tab_scope)) })
        FilterChip(selected = tab == 4, onClick = { tab = 4 }, label = { Text(stringResource(R.string.tab_plugins)) })
        FilterChip(selected = tab == 5, onClick = { tab = 5 }, label = { Text(stringResource(R.string.tab_debug)) })
    }
    // The maps and the codes' tests are traced together, while either tab is open.
    val tracing = tab == 1 || tab == 2
    DisposableEffect(tracing) {
        if (tracing) Native.traceMaps(true)
        onDispose { if (tracing) Native.traceMaps(false) }
    }
    // The pins, while the oscilloscope tab is open.
    val scoping = tab == 3
    DisposableEffect(scoping) {
        if (scoping) Native.scopePins(true)
        onDispose { if (scoping) Native.scopePins(false) }
    }
    if (tab == 5) {
        DebugScreen()
        Spacer(Modifier.height(24.dp))
        return
    }
    if (tab == 4) {
        PluginsScreen()
        Spacer(Modifier.height(24.dp))
        return
    }
    if (tab == 3) {
        ScopeScreen()
        Spacer(Modifier.height(24.dp))
        return
    }
    var openMap by remember { mutableStateOf<Int?>(null) }
    if (tab == 1) {
        MapsScreen(openMap)
        Spacer(Modifier.height(24.dp))
        return
    }
    if (tab == 2) {
        FaultsScreen { d ->
            openMap = d
            tab = 1
        }
        Spacer(Modifier.height(24.dp))
        return
    }

    Text(stringResource(R.string.plants), style = MaterialTheme.typography.labelLarge)
    FlowRow(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        listOf(
            Frame.PLANTS_OFF to R.string.plants_off,
            Frame.PLANTS_HELD to R.string.plants_held,
            Frame.PLANTS_TURNING to R.string.plants_turning,
        ).forEach { (mode, label) ->
            FilterChip(
                selected = frame.plants == mode,
                onClick = { Native.plants(mode) },
                label = { Text(stringResource(label)) },
            )
        }
    }

    if (frame.plants != Frame.PLANTS_OFF) Physics()

    if (frame.plants != Frame.PLANTS_TURNING) {
        Text(stringResource(R.string.engine_speed, rpm), style = MaterialTheme.typography.labelLarge)
        Slider(
            value = rpm,
            onValueChange = {
                rpm = it
                Native.rpm(it.toDouble())
            },
            valueRange = 0f..4500f,
        )
    }
    Text(stringResource(R.string.pedal, pedal), style = MaterialTheme.typography.labelLarge)
    Slider(
        value = pedal,
        onValueChange = {
            pedal = it
            Native.sensor("pedal", it.toDouble())
        },
        valueRange = 0f..100f,
    )

    Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        Wheels(
            frame.crank,
            WheelWords(
                stringResource(R.string.wheel_stopped),
                stringResource(R.string.wheel_tooth),
                stringResource(R.string.wheel_gap),
            ),
            Modifier.weight(1f).aspectRatio(1f),
        )
        Cylinders(
            frame,
            stringArrayResource(R.array.strokes).toList(),
            Modifier.weight(1f).height(170.dp),
        )
    }
    Text(stringResource(R.string.phase_assumed), style = MaterialTheme.typography.bodySmall)

    Text(stringResource(R.string.window), style = MaterialTheme.typography.labelLarge)
    FlowRow(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        WINDOWS_MS.forEachIndexed { k, ms ->
            FilterChip(
                selected = window == k,
                onClick = { onWindow(k) },
                label = { Text(if (ms < 1000) "${ms.toInt()} ms" else "${(ms / 1000).toInt()} s") },
            )
        }
    }

    val windowUs = WINDOWS_MS[window] * 1000.0
    PANELS.forEachIndexed { k, traces ->
        Strip(frame, panels[k], traces, names, units, windowUs)
    }
    Signals(
        frame,
        windowUs,
        SignalWords(
            stringResource(R.string.signals),
            stringResource(R.string.crank),
            stringResource(R.string.cam),
            stringResource(R.string.injector),
        ),
    )
    Text(stringResource(R.string.no_injection), style = MaterialTheme.typography.bodySmall)

    // Every A/D input as a raw code, as the desktop window's "Raw A/D codes".
    var raw by remember { mutableStateOf(false) }
    OutlinedButton(onClick = { raw = !raw }) { Text(stringResource(if (raw) R.string.raw_adc_hide else R.string.raw_adc)) }
    if (raw) {
        for (k in 0 until 32) {
            val code = inputs.getOrNull(k)?.toIntOrNull() ?: 0
            Row(verticalAlignment = Alignment.CenterVertically) {
                Text("AN%-2d %4d".format(k, code), fontFamily = FontFamily.Monospace, fontSize = 12.sp, modifier = Modifier.width(88.dp))
                Slider(
                    value = code.toFloat(),
                    onValueChange = { Native.adc(k, it.toInt()) },
                    valueRange = 0f..1023f,
                    modifier = Modifier.weight(1f),
                )
            }
        }
    }
    Spacer(Modifier.height(24.dp))
}

/** Dark (the default), light, or as the system is. */
@OptIn(ExperimentalLayoutApi::class)
@Composable
private fun ThemeRow(theme: ThemeChoice, onTheme: (ThemeChoice) -> Unit) {
    Text(stringResource(R.string.theme), style = MaterialTheme.typography.labelLarge)
    FlowRow(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        listOf(
            ThemeChoice.DARK to R.string.theme_dark,
            ThemeChoice.LIGHT to R.string.theme_light,
            ThemeChoice.SYSTEM to R.string.theme_system,
        ).forEach { (choice, label) ->
            FilterChip(
                selected = theme == choice,
                onClick = { onTheme(choice) },
                label = { Text(stringResource(label)) },
            )
        }
    }
}
