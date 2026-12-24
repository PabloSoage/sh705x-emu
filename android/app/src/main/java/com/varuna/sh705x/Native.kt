package com.varuna.sh705x

/**
 * The emulated ECU, in `crates/android` (`libsh705x_jni.so`).
 *
 * It runs on a thread of its own on the native side; every call here only sends it an order
 * or reads what it published last, so none of them blocks for long and all can be made from
 * the main thread. [open] is the exception, as it copies the images: call it off the main
 * thread.
 */
object Native {
    init {
        System.loadLibrary("sh705x_jni")
    }

    /** Powers on an ECU on [flash] and [eeprom] (null for none), with the native library at [aot] (null for none), paused: "" or what is wrong. */
    external fun open(flash: ByteArray, eeprom: ByteArray?, aot: String?): String

    /** Ends the running ECU. */
    external fun close()

    /** The traces, one per line: name, a tab, unit (the same order as [Frame]'s). */
    external fun traces(): String

    /** The status and the last [windowUs] of history in up to [columns] columns: see [Frame]. */
    external fun frame(windowUs: Double, columns: Int): DoubleArray

    /** Why the ECU last stopped other than by being paused, or "". */
    external fun stop(): String

    /** Runs or pauses. */
    external fun run(run: Boolean)

    /** ECU time per wall-clock time: 1 is real time, 0.001 a tooth at idle about every second. */
    external fun speed(speed: Double)

    /** The engine speed, rpm (0 stops it); with the engine on its torque, where it goes on from. */
    external fun rpm(rpm: Double)

    /** A sensor by key, in physical units (`pedal` in % of its travel). */
    external fun sensor(key: String, value: Double)

    /** The plants: [Frame.PLANTS_OFF], [Frame.PLANTS_HELD] or [Frame.PLANTS_TURNING]. */
    external fun plants(mode: Int)

    /** The engine's physics beside the plants, as lines of text; empty with the plants off. */
    external fun physics(): String

    /**
     * The last cycle's cylinder pressure: peak bar, peak degree, first degree, degrees between
     * points and then the pressures, separated by spaces; empty with the plants off.
     */
    external fun physicsCurve(): String

    /** Feeds the firmware the coolant and exhaust temperatures of the engine's physics. */
    external fun physicsFeed(on: Boolean)

    /** Takes the boost from the turbocharger's own shaft instead of the car's readings. */
    external fun physicsShaft(on: Boolean)

    /** All sensors and the speed at once: ignition on and still (false) or idling. */
    external fun preset(idle: Boolean)

    /** Paused, runs to the next tooth position (6°). */
    external fun nextTooth()

    /** Paused, runs to the next edge on the input pins (crank, cam or MAF). */
    external fun nextEdge()

    /** Traces the calibration maps the firmware reads, or stops (about 6 % slower while on). */
    external fun traceMaps(on: Boolean)

    /** Stops at the next lookup of map [desc], or no longer (negative). */
    external fun breakOnMap(desc: Int)

    /** How the map trace stands, in one line; empty while the maps are not traced. */
    external fun mapsStatus(): String

    /**
     * The maps read, the latest first, those [filter] matches: one per line,
     * `desc dims nx ny lookups last name`, tab-separated.
     */
    external fun mapList(filter: String): String

    /** One map's numbers: see [MapData]. Empty if the map is not known. */
    external fun mapData(desc: Int): DoubleArray

    /** What is known about a map, in words, one fact per line. */
    external fun mapText(desc: Int): String

    /** The maps a map's inputs come from and that read its result, one hex descriptor per line. */
    external fun mapSources(desc: Int): String

    /** Names the variables the maps read by moving the sensors (a few seconds). */
    external fun nameSensors()

    /** The profiles in an opendash profile file, one name per line. */
    external fun profileNames(text: String): String

    /** Names the variables from profile [index] of an opendash profile file, and the sensors. */
    external fun nameFromProfile(text: String, index: Int)

    /** Adds the map labels in a label file; returns how many. */
    external fun labelMaps(text: String): Int

    /** The fault codes in one line; empty while they are not traced (with the maps) or not known. */
    external fun codesStatus(): String

    /**
     * The codes [filter] matches, only failing or disabled ones if asked: one per line,
     * `index code enabled fails tests last status text`, tab-separated.
     */
    external fun codeList(filter: String, failing: Boolean, disabled: Boolean): String

    /** One code in words, one fact per line. */
    external fun codeText(index: Int): String

    /** The maps a code's tests read, one hex descriptor per line. */
    external fun codeMaps(index: Int): String

    /** Stops at the next test of code [index], or no longer (negative). */
    external fun breakOnTest(index: Int)

    /** Asks the ECU for its confirmed and pending codes. */
    external fun readCodes()

    /** Adds code descriptions from a file (a code, then its text, per line); returns how many. */
    external fun describeCodes(text: String): Int

    /** Watches the pins as waveforms (the oscilloscope), or stops. */
    external fun scopePins(on: Boolean)

    /** The oscilloscope's channels, one name per line. */
    external fun oscChannels(): String

    /**
     * A frame [spanUs] wide of the channels whose bits are set in [mask], held on the last
     * edge of channel [trigger] with [pre] of the window before it, or running free: see
     * [OscFrame].
     */
    external fun oscFrame(spanUs: Double, trigger: Int, rising: Boolean, pre: Double, mask: Int): DoubleArray

    /**
     * The plugins running: per plugin a line `P index name version file heard sent error`,
     * a line `L text` per log line, and `N text` for what the last load did.
     */
    external fun pluginsText(): String

    /** Loads the plugins the library in [dir] loads at power-on: what could not be read. */
    external fun pluginsLoadEnabled(dir: String): String

    /** Loads the installed plugin [file] now: empty, or why not. */
    external fun pluginLoad(dir: String, file: String): String

    /** Unloads the running plugin at [index]. */
    external fun pluginUnload(index: Int)

    /** The plugins installed in [dir]: `file name version enabled description error` a line. */
    external fun pluginsInstalled(dir: String): String

    /** Installs [wasm] as [file] in [dir]: what happened. */
    external fun pluginAdd(dir: String, file: String, wasm: ByteArray): String

    /** Removes [file] from [dir]: empty, or what went wrong. */
    external fun pluginRemove(dir: String, file: String): String

    /** Loads [file] at power-on, or not: empty, or what went wrong. */
    external fun pluginEnable(dir: String, file: String, on: Boolean): String

    /** The sources in [dir], without their tokens: `name kind location ref hasToken` a line. */
    external fun sourcesList(dir: String): String

    /** Adds a source to [dir]: empty, or what is wrong with it. */
    external fun sourceAdd(dir: String, name: String, kind: String, location: String, ref: String, token: String): String

    /** Removes source [index] from [dir]: empty, or what went wrong. */
    external fun sourceRemove(dir: String, index: Int): String

    /** Source [index]'s plugins, `file name version description` a line, or `!` and why not. Network: not on the main thread. */
    external fun sourceIndex(dir: String, index: Int): String

    /** Installs [file] from source [index] into [dir]: what happened. Network: not on the main thread. */
    external fun sourceInstall(dir: String, index: Int, file: String): String

    /** Paused, executes [count] instructions (breakpoints still stop it). */
    external fun step(count: Int)

    /** Replaces the PC breakpoints with the hex addresses in [text]: empty, or what is wrong. */
    external fun breakpoints(text: String): String

    /** Shows memory from the hex address in [text]: empty, or what is wrong. */
    external fun memoryAt(text: String): String

    /** Shows the code from the hex address in [text], or follows the PC if empty: empty, or what is wrong. */
    external fun codeAt(text: String): String

    /** Sends an ELM327 command line over the emulated bus; the answer shows in the console. */
    external fun elm(line: String)

    /** The debug tab is open (the bus logged, the view published) or closed. */
    external fun debug(on: Boolean)

    /** The debug view, read by [DebugData]; empty before one is published. */
    external fun debugView(): String

    /** Sets cell ([i], [j]) of map [desc] to the value in [text] (flash, and its RAM copy if read from one): empty, or what is wrong. */
    external fun setCell(desc: Int, i: Int, j: Int, text: String): String

    /** Puts map [desc] back as loaded: empty, or what went wrong. */
    external fun revertMap(desc: Int): String

    /** Cells of map [desc] changed, or with -1 the maps changed. */
    external fun edited(desc: Int): Int

    /** The flash with the changes (its checksum not recomputed). */
    external fun editedFlash(): ByteArray

    /** Compares the maps with another flash from now on: empty, or why not. */
    external fun compareWith(name: String, bytes: ByteArray): String

    /** The file compared with, or empty. */
    external fun compared(): String

    /** Sets A/D input [channel] to [code] (0 to 1023). */
    external fun adc(channel: Int, code: Int)

    /** The 32 A/D codes a line each, then flat out (1/0), then the drive's time and length (tab) or empty. */
    external fun inputs(): String

    /** Runs flat out, or at the speed set. */
    external fun flatOut(on: Boolean)

    /** Puts a recorded drive (CSV, as the desktop window's --drive) on the inputs and runs: empty, or what is wrong. */
    external fun drive(csv: String): String
}
