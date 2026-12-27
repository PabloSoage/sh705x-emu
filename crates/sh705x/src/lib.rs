//! Command-line front end. The binary is a thin wrapper around [`run`], so every
//! command can be tested without spawning a process.

mod actuators;
mod cal;
mod catalog;
mod maps;
mod plant;
mod rig;

pub(crate) use engine::plants::f32_at;
mod touched;

pub use actuators::ActuatorsOptions;
pub use cal::{A2lOptions, BootOptions, CaldiffOptions, FlashmapOptions};
pub use catalog::CatalogOptions;
pub use maps::{MapsOptions, ReplayOptions};
pub use plant::PlantOptions;
pub use touched::TouchedOptions;

use board::Eeprom;
use sh2e::{Cpu, Vector};
use sh7059::{Machine, Model, Region, Sh7059};
use std::fmt::Write as _;
use std::path::PathBuf;

/// Usage text.
pub const USAGE: &str = "\
chip selection: info, disasm and trace accept --chip sh7058|sh7059 (default sh7059).
SH7058 runs a bare chip: 1 MB flash, no Astra board or simulated engine.

usage: sh705x info  --flash <flash.bin> [--eeprom <eeprom.bin>]
       sh705x disasm --flash <flash.bin> --from <addr> [--count <instructions>]
       sh705x obd   --flash <flash.bin> [--eeprom <eeprom.bin>] [--boot <instructions>]
                    [--adc <channel:code>]... [--rpm <rpm>] [--sensors on|idle|off]
                    [--sensor <key=value>]... [--maf-hz <hz>] [--tio3a <hz>:<duty %>]
                    [--peers abs|car|none] [--pulse-train <pin>@<high µs>:<low µs>,...]...
                    [--status <sci.chip=byte>]...
                    <ELM327 command>...
       sh705x boot  --flash <flash.bin> [the ECU options of obd]
                    [--a2l <file.a2l> --show <name>... [--sample <instructions>]]
       sh705x caldiff --a2l <file.a2l> <a.bin> <b.bin> [--a2l-b <other.a2l>]
                    [--show <object>]...
       sh705x a2l   --a2l <file.a2l> [--show <text>]... [<flash.bin>]
       sh705x flashmap --flash <flash.bin> --out <map.png> [--a2l <file.a2l>]
                    [--width <pixels>] [--per <bytes>] [the ECU options of obd]
       sh705x serve --flash <flash.bin> [--eeprom <eeprom.bin>] [--port <port>]
                    [--adc <channel:code>]... [--flat-out]
       sh705x sm3   --flash <flash.bin> [--eeprom <eeprom.bin>] [--bind <address>]
                    [--port <port>] [--adc <channel:code>]...
                    [--flash-out <flashed.bin>] [--eeprom-out <written.bin>]
       sh705x bench --flash <flash.bin> [--eeprom <eeprom.bin>] [--rpm <rpm>]
                    [--seconds <s>] [--adc <channel:code>]...
       sh705x aot-compile --flash <flash.bin> --out <library> [--warmup <instructions>]
                    [--target host|android-arm64|android-x86_64] [the ECU options of obd]
       sh705x aot-verify --flash <flash.bin> --aot <library> [--max <instructions>]
                    [--chunk <instructions>] [the ECU options of obd]
       sh705x maps  --flash <flash.bin> [--compare <other.bin>] [--eeprom <eeprom.bin>]
                    [--rpm-list 750,1500,...] [--pedal-list 0,25,...] [--sensor <key=value>]...
       sh705x catalog --flash <flash.bin> [--out <maps.csv>] [--2d-only | --3d-only]
                    [--unreferenced]
       sh705x replay --flash <flash.bin> --cells <cells.csv> [--eeprom <eeprom.bin>]
                    [--compare <other.bin>] [--out <per-cell.csv>] [--sensor <key=value>]...
       sh705x touched --flash <flash.bin> [--eeprom <eeprom.bin>] --masters 3d=<hex>,2d=<hex>
                    [--catalog <maps.csv>]... [--compare <other.bin>] [--millis <ms>]
                    [--rpm <rpm>] [--sensor <key=value>]...
       sh705x actuators --flash <flash.bin> [--eeprom <eeprom.bin>] [--rpm <rpm>]
                    [--millis <ms>] [--step <ms>] [--sensor <key=value>]...
       sh705x plant --flash <flash.bin> [--eeprom <eeprom.bin>] [--rpm <rpm>] [--millis <ms>]
                    [--step-us <us>] [--load <N·m>] [--sensor <key=value>]...
                    [--engine-physics <name=value,...>]
       sh705x trace --flash <flash.bin> [--max <instructions>] [--force <addr:mask>]...
                    [--adc <channel:code>]... [--eeprom <eeprom.bin>]
                    [--eeprom-layout <blocks>[le]] [--eeprom-out <eeprom.bin>]
                    [--out <io-trace.txt>] [--no-address-errors] [--history]

commands:
  info    load the images, check them and show the reset vectors and reset state
  disasm  disassemble the flash from an address (hex), with PC-relative literals
  obd     boot the ECU (80 M instructions by default) and send it ELM327 commands;
          --rpm turns a 60-4 crank wheel (TI0A) and a cam (TI0B) at that speed;
          the analog sensors start as a warm engine with the ignition on (--sensors
          on), idling with --rpm (idle), or all at code 0 (off); --sensor sets one in
          physical units, as the ECU reports it (coolant=90, rail=30, battery=13.8...;
          an unknown key lists them all; maf is g/s, a square wave on TI0C); --adc
          sets a raw code and --maf-hz the MAF frequency on top of all that;
          --tio3a puts a PWM signal on TIO3A (PA4), the alternator's F-terminal
          (field duty), which the firmware times on both edges and turns into a
          duty in percent at 0xFFFEB914 and identifier 0x114D; the ABS
          sends its frame 0x1E9 on the bus unless --peers none; --peers car adds the
          car's other nodes as they send standing still; --status 4.1=FF has a status
          chip report a byte (SCI3 chips 0 and 1 on PJ1 and PJ0, SCI4 on PD5 and PD6;
          on SCI4 a set bit is an output stage's fault: 4.1=FF gives P2103);
          --pulse-train TIO4A@500:1500,800:1200 repeats those pulses (µs high, µs
          low, step after step) on an input pin (TI0A-D, TI10, TIO3A-TIO5D), as a PWM
          sensor gives them; more than one pin, more than one --pulse-train;
          --aot <library> runs the firmware natively (see aot-compile), here and in
          every command that boots the ECU
          ('0100', 'ATSH7E0', '1A90'...) over the emulated CAN bus, in virtual time;
          prints each answer as an ELM327 would
  boot    boot the ECU as obd does (--boot instructions, 80 M by default) and show
          variables by the names of an ASAP2 file: --show takes a name, or text in
          names (up to 40 each); --sample prints a line of them every that many
          instructions, as they change; the values at the end in any case
  caldiff compare two flash images object by object, as an ASAP2 file describes them
          (values, curves, maps, blocks, with their axes): which differ, in how many
          cells, by how much; --show prints those objects in full (a>b where they
          differ); --a2l-b describes the second image when it is another release
          (objects matched by name)
  a2l     what an ASAP2 file holds, and with --show the measurements and objects whose
          name or description contains the text; given a flash image, each object's values
          (axes, then a row of cells per point of the second axis)
  flashmap  draw the flash, a pixel for every --per bytes (16), --width pixels a row
          (512): the code the firmware executes in --boot instructions (80 M; 0 marks
          none), the calibration data the A2L describes, the maps found by their
          descriptors (green where the A2L describes them, yellow where it does not),
          other data and erased flash; prints how many bytes of each
  serve   run the ECU in real time and serve an ELM327 on TCP (port 35000 by
          default) for diagnostic apps; --flat-out runs as fast as it can instead
          of following the wall clock
  sm3     run the ECU in real time behind an emulated Scanmatik SM3, for opendash:
          set opendash's adapter address to this machine (port 777 by default;
          binds 0.0.0.0 unless --bind says otherwise); it is a bench too: a tool
          that asks for the boot loader finds the ECU switched off and on, and can
          erase and program its flash and its EEPROMs; --flash-out and --eeprom-out
          keep what it writes, in new files, a second after the last write
  bench   boot the ECU as obd does, then run --seconds (5 by default) of ECU time as
          fast as it goes, and print the real-time factor: ECU time over wall time,
          1.00 being just real time
  aot-compile  run the ECU as obd would (--rpm 800 is a good warm-up) for --warmup
          instructions (100 M) to see what the firmware executes and where it jumps,
          find the rest of its code, write it as C and build it with clang (on the
          PATH, in LLVM's default folder on Windows, or SH705X_CLANG) into a library
          for this machine. --aot <library> then runs the firmware natively, with the
          interpreter's results cycle for cycle; a library only loads with the flash
          it was compiled from. --target android-arm64 (a phone) or android-x86_64
          builds it instead with the NDK's clang (ANDROID_NDK_HOME, or the newest NDK
          in the Android SDK) for the Android app, which loads it on its load screen
  aot-verify  run the ECU from reset with and without --aot side by side for --max
          instructions (100 M), comparing registers and RAM every --chunk (1000)
  maps   boot the ECU at each engine speed and pedal position of a grid (--rpm-list,
          --pedal-list), the engine held there with the plants around it, and read its
          setpoints: fuel asked for, desired rail pressure, boost and air flow, load,
          desired EGR and throttle; with --compare, the same on
          a second flash image and where they differ, to see what a calibration change
          does
  catalog scan the whole flash for every map and curve descriptor, whether the firmware
          reads it at run time or not (the exhaustive catalogue, the way WinOLS walks a
          file), and mark each referenced (a master call loads its descriptor into R4) or
          unreferenced (it parses but nothing reads it): a superset of what `maps`/`touched`
          reach. --out writes it all as CSV; --2d-only / --3d-only and --unreferenced
          narrow the listing
  replay  drive each operating point of a recorded route (--cells, summarised from a
          scanmatik-bench route by tools/route_cells.py) into the firmware and report how
          far the setpoints it computes (rail pressure, boost, VGT, air, torque, desired
          EGR and EGR command) sit from the ones the car logged there, beside a constant
          guess; validates the firmware against a whole drive, not a synthetic grid
          (fuel per stroke is 0 without injection, so it is not compared); --compare
          replays a second flash image too and lists every cell where the two differ;
          --out writes each cell's recorded and computed setpoints as CSV
  touched boot the ECU as obd does, then watch --millis (2000) of ECU time and list every
          calibration map the firmware looks up through the interpolation routines
          given with --masters (3d=<hex>,2d=<hex>: they take the map's descriptor in R4
          and the inputs in FR4 and FR5, and return FR0): calls, input ranges, results;
          --catalog <csv> (Struct_Addr, Size_X, Size_Y, Data_Addr) names each map's size
          and data; --labels <file> (the transferred-tags format) names each map in
          words; --compare <other.bin> marks the maps whose data differ there
  actuators boot the ECU (idling at --rpm, 750 by default) and close the two loops that
          run with the immobiliser shut: the SCV current loop (output 6A fed back on AN1)
          and the EGR position loop (the 7D/7C H-bridge fed back on AN10). The firmware's
          duties drive plant models (engine::plants) stepped every millisecond from power-on;
          prints the trace every --step (50) ms over --millis (3000) and where each loop
          settles
  plant   boot the ECU (at --rpm, 750 by default) and run a simulated engine on the torque
          the firmware asks for: a crank (engine::crank) turns under it against --load
          N·m (12, the warm idling car's), the wheels follow its speed tooth by tooth,
          the MAF reads what it draws, and the SCV and EGR loops close as in actuators;
          every --step-us (1000) µs over --millis (5000). Prints speed, the idle target,
          torque, fuel asked for and air flow, and where the speed settles
  trace   run from reset with modelled peripherals, optionally forcing
          status bits as phase 0 did, and write every register access to --out as
          'pc R|W addr size value' (hex). Prints instructions, cycles and speed.
          --no-address-errors makes misaligned accesses go through, as in Ghidra's
          emulator; only for comparing with it. --history prints the steps before the
          first exception. --adc sets an analog input (AN0-31) to a 10-bit code.
          --eeprom serves an 8 KB dump from the four 93C86 on the board; --eeprom-layout
          says which 2 KB block is each chip (PJ3/SCI3, PJ4/SCI4, PD0/SCI4, PD1/SCI2),
          default 0123, high byte first unless 'le' follows; --eeprom-out saves the
          EEPROM as the run left it";

/// A parsed command line.
#[derive(Debug, PartialEq)]
pub enum Command {
    /// Print the usage text.
    Help,
    /// Load and describe the images.
    Info {
        /// Selected microcontroller.
        model: Model,
        /// Path to the flash image.
        flash: PathBuf,
        /// Path to the EEPROM image, if any.
        eeprom: Option<PathBuf>,
    },
    /// Run from reset and trace register accesses.
    Trace(TraceOptions),
    /// Talk to the ECU as an ELM327, in virtual time.
    Obd(EcuOptions, Vec<String>),
    /// Serve an ELM327 on TCP, in real time.
    Serve(EcuOptions, u16, bool),
    /// Serve an emulated SM3 on TCP, in real time: options, address, port.
    Sm3(EcuOptions, String, u16, Kept),
    /// Measure the real-time factor over this many seconds of ECU time.
    Bench(EcuOptions, u32),
    /// Build the native library: the ECU to warm up with, instructions, output path.
    AotCompile(EcuOptions, u64, PathBuf, aot::Target),
    /// Run the ECU with and without its native library and compare: instructions, and
    /// how many between comparisons.
    AotVerify(EcuOptions, u64, u64),
    /// Read the setpoints over a grid of speed and pedal, for one image or two.
    Maps(MapsOptions),
    /// Catalogue every map and curve descriptor in the flash, read or not.
    Catalog(CatalogOptions),
    /// Replay a recorded route's inputs and compare the firmware's setpoints with it.
    Replay(ReplayOptions),
    /// List the maps the firmware looks up in a scenario.
    Touched(TouchedOptions),
    /// Close the SCV and EGR loops against the firmware and trace them.
    Actuators(ActuatorsOptions),
    /// Run the engine on the firmware's torque demand and trace it.
    Plant(PlantOptions),
    /// Boot the ECU and show variables by name.
    Boot(BootOptions),
    /// Compare two images object by object.
    Caldiff(CaldiffOptions),
    /// Search an ASAP2 file.
    A2l(A2lOptions),
    /// Draw the flash.
    Flashmap(FlashmapOptions),
    /// Disassemble the flash.
    Disasm {
        /// Selected microcontroller.
        model: Model,
        /// Path to the flash image.
        flash: PathBuf,
        /// First address.
        from: u32,
        /// Instructions to show.
        count: u32,
    },
}

/// The ECU to run for `obd` and `serve`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EcuOptions {
    /// Path to the flash image.
    pub flash: PathBuf,
    /// EEPROM dump to serve.
    pub eeprom: Option<PathBuf>,
    /// Where each chip is in the dump.
    pub layout: board::Layout,
    /// A/D inputs: channel and 10-bit code.
    pub adc: Vec<(usize, u16)>,
    /// Instructions to run before talking to it.
    pub boot: u64,
    /// Engine speed of the simulated crank and cam wheels, if the engine turns.
    pub rpm: Option<u32>,
    /// The sensors' starting state: "on" (ignition on, engine still), "idle", or "off"
    /// (every input at code 0); `None` for "idle" with --rpm and "on" without.
    pub sensors: Option<String>,
    /// Sensors set by key, `key=value` in physical units.
    pub sensor: Vec<String>,
    /// Frequency of the MAF's square wave on TI0C, over what the sensors give.
    pub maf_hz: Option<u32>,
    /// A PWM signal on TIO3A: frequency in Hz and duty in percent.
    pub tio3a: Option<(u32, u32)>,
    /// Status chips set to report a byte: channel, chip, byte ([`board::set_status`]).
    pub status: Vec<(usize, usize, u8)>,
    /// Other nodes on the bus: "abs" (the default), "car" or "none".
    pub peers: String,
    /// A native library from `aot-compile` to run the firmware with.
    pub aot: Option<PathBuf>,
    /// Pulse trains on input pins, as given (`pin@high:low,...`, µs).
    pub pulse_trains: Vec<String>,
}

/// AN14 code that wakes the ECU: the firmware reads its ignition input there and stays
/// silent on CAN below code 230 (measured). The board's divider is not known, so this
/// is not a voltage [SUP].
pub const IGNITION_ON: u16 = 600;

/// Instructions run before talking to the ECU: booted. Since the watchdog timer counts,
/// the boot waits on its overflows; on the Astra's flash with its EEPROM the rail
/// pressure (PID 0x23) answers from 60 M on, not at 40 M [MED]; this leaves a margin.
pub const DEFAULT_BOOT: u64 = 80_000_000;

/// Parses `--tio3a hz:duty`: a frequency above 0 and a duty from 0 to 100 percent.
fn parse_pwm(value: &str) -> Result<(u32, u32), String> {
    let bad = || format!("--tio3a wants hz:duty (whole numbers, duty 0-100 %), got '{value}'");
    let (h, d) = value.split_once(':').ok_or_else(bad)?;
    let hz: u32 = h.parse().map_err(|_| bad())?;
    let duty: u32 = d.trim_end_matches('%').parse().map_err(|_| bad())?;
    if hz == 0 || duty > 100 {
        return Err(bad());
    }
    Ok((hz, duty))
}

/// Parses `--pulse-train pin@high_us:low_us,...`: the pin and each step's times, µs.
pub fn parse_pulse_train(value: &str) -> Result<(sh7059::pins::Pin, Vec<(f64, f64)>), String> {
    let bad = || {
        format!(
            "--pulse-train wants pin@high_us:low_us,... (pin TI0A-D, TI10 or TIO3A-TIO5D, \
             times above 0), got '{value}'"
        )
    };
    let (pin, steps) = value.split_once('@').ok_or_else(bad)?;
    let pin = sh7059::pins::Pin::parse(pin).ok_or_else(bad)?;
    let steps = steps
        .split(',')
        .map(|s| {
            let (h, l) = s.split_once(':')?;
            let (h, l): (f64, f64) = (h.trim().parse().ok()?, l.trim().parse().ok()?);
            (h > 0.0 && l > 0.0 && h.is_finite() && l.is_finite()).then_some((h, l))
        })
        .collect::<Option<Vec<_>>>()
        .ok_or_else(bad)?;
    Ok((pin, steps))
}

/// Parses `--adc channel:code`.
fn parse_adc(value: &str) -> Result<(usize, u16), String> {
    let bad = || format!("--adc wants channel:code (0-31:0-1023), got '{value}'");
    let (c, v) = value.split_once(':').ok_or_else(bad)?;
    let c: usize = c.parse().map_err(|_| bad())?;
    let v: u16 = v.parse().map_err(|_| bad())?;
    if c > 31 || v > 1023 {
        return Err(bad());
    }
    Ok((c, v))
}

/// Parses `--status sci.chip=byte`, the byte in hex.
fn parse_status(value: &str) -> Result<(usize, usize, u8), String> {
    let bad = || format!("--status wants sci.chip=byte (4.1=FF), got '{value}'");
    let (at, byte) = value.split_once('=').ok_or_else(bad)?;
    let (sci, n) = at.split_once('.').ok_or_else(bad)?;
    Ok((
        sci.parse().map_err(|_| bad())?,
        n.parse().map_err(|_| bad())?,
        u8::from_str_radix(byte, 16).map_err(|_| bad())?,
    ))
}

/// A command's own options: takes the option and the word after it, and says whether
/// it was one (and so took its value, if it has one).
type ExtraOption<'a> = dyn FnMut(&str, Option<&String>) -> Result<bool, String> + 'a;

/// Parses the options shared by `obd` and `serve`; the rest go back as arguments.
fn parse_ecu(
    cmd: &str,
    rest: &[String],
    extra: &mut ExtraOption,
) -> Result<(EcuOptions, Vec<String>), String> {
    let mut o = EcuOptions {
        flash: PathBuf::new(),
        eeprom: None,
        layout: board::DEFAULT_LAYOUT,
        adc: vec![(14, IGNITION_ON)],
        boot: DEFAULT_BOOT,
        rpm: None,
        sensors: None,
        sensor: Vec::new(),
        maf_hz: None,
        tio3a: None,
        peers: "abs".into(),
        status: Vec::new(),
        aot: None,
        pulse_trains: Vec::new(),
    };
    let (mut flash, mut args) = (None, Vec::new());
    let mut it = rest.iter().peekable();
    while let Some(opt) = it.next() {
        if !opt.starts_with("--") {
            args.push(opt.clone());
            continue;
        }
        if extra(opt, it.peek().copied())? {
            if it.peek().is_some_and(|v| !v.starts_with("--")) {
                it.next();
            }
            continue;
        }
        let value = it.next().ok_or_else(|| format!("{opt} needs a value"))?;
        match opt.as_str() {
            "--flash" => flash = Some(PathBuf::from(value)),
            "--eeprom" => o.eeprom = Some(PathBuf::from(value)),
            "--eeprom-layout" => o.layout = parse_layout(value)?,
            "--adc" => {
                let (c, v) = parse_adc(value)?;
                o.adc.retain(|&(k, _)| k != c);
                o.adc.push((c, v));
            }
            "--boot" => o.boot = value.parse().map_err(|_| format!("bad --boot '{value}'"))?,
            "--rpm" => o.rpm = Some(value.parse().map_err(|_| format!("bad --rpm '{value}'"))?),
            "--maf-hz" => {
                o.maf_hz = Some(
                    value
                        .parse()
                        .map_err(|_| format!("bad --maf-hz '{value}'"))?,
                )
            }
            "--tio3a" => o.tio3a = Some(parse_pwm(value)?),
            "--peers" => {
                if !["abs", "car", "none"].contains(&value.as_str()) {
                    return Err(format!("--peers is abs, car or none, not '{value}'"));
                }
                o.peers = value.clone();
            }
            "--status" => o.status.push(parse_status(value)?),
            "--aot" => o.aot = Some(PathBuf::from(value)),
            "--pulse-train" => {
                parse_pulse_train(value)?;
                o.pulse_trains.push(value.clone());
            }
            "--sensors" => {
                if !["on", "idle", "off"].contains(&value.as_str()) {
                    return Err(format!("--sensors is on, idle or off, not '{value}'"));
                }
                o.sensors = Some(value.clone());
            }
            "--sensor" => {
                engine::sensors::parse(value)?;
                o.sensor.push(value.clone());
            }
            other => return Err(format!("unknown option '{other}'")),
        }
    }
    o.flash = flash.ok_or_else(|| format!("{cmd} needs --flash <flash.bin>"))?;
    Ok((o, args))
}

/// Options of the `trace` command.
#[derive(Debug, PartialEq, Eq)]
pub struct TraceOptions {
    /// Selected microcontroller.
    pub model: Model,
    /// Path to the flash image.
    pub flash: PathBuf,
    /// Instructions to run, delay slots included.
    pub max: u64,
    /// Register bytes and the bits forced to 1 in every read of them.
    pub force: Vec<(u32, u8)>,
    /// Where to write the register access trace.
    pub out: Option<PathBuf>,
    /// Raise CPU address errors (off only to compare with Ghidra).
    pub address_errors: bool,
    /// Keep the last steps and print them at the first exception (slower).
    pub history: bool,
    /// A/D inputs: channel and 10-bit code.
    pub adc: Vec<(usize, u16)>,
    /// EEPROM dump to serve.
    pub eeprom: Option<PathBuf>,
    /// Where each chip is in the dump.
    pub layout: board::Layout,
    /// Where to save the EEPROM at the end.
    pub eeprom_out: Option<PathBuf>,
}

fn hex(s: &str) -> Result<u32, String> {
    u32::from_str_radix(s.trim_start_matches("0x"), 16).map_err(|_| format!("not hex: '{s}'"))
}

/// Parses the arguments that follow the program name.
pub fn parse(args: &[String]) -> Result<Command, String> {
    let mut args = args.to_vec();
    let mut model = Model::Sh7059;
    let mut selected = false;
    while let Some(i) = args.iter().position(|a| a == "--chip") {
        if !matches!(
            args.first().map(String::as_str),
            Some("info" | "disasm" | "trace")
        ) {
            return Err("--chip is supported by info, disasm and trace".into());
        }
        if selected {
            return Err("--chip may only be given once".into());
        }
        model = args
            .get(i + 1)
            .ok_or("--chip needs sh7058 or sh7059")?
            .parse()?;
        args.drain(i..=i + 1);
        selected = true;
    }
    let mut command = parse_default(&args)?;
    match &mut command {
        Command::Info {
            model: chip,
            eeprom,
            ..
        } => {
            *chip = model;
            if model == Model::Sh7058 && eeprom.is_some() {
                return Err("SH7058 bare-chip mode has no Astra EEPROM board".into());
            }
        }
        Command::Disasm { model: chip, .. } => *chip = model,
        Command::Trace(o) => {
            o.model = model;
            if model == Model::Sh7058
                && (o.eeprom.is_some()
                    || o.eeprom_out.is_some()
                    || args.iter().any(|a| a == "--eeprom-layout"))
            {
                return Err("SH7058 bare-chip mode does not accept Astra EEPROM options".into());
            }
        }
        _ => {}
    }
    Ok(command)
}

fn parse_default(args: &[String]) -> Result<Command, String> {
    let Some((cmd, rest)) = args.split_first() else {
        return Ok(Command::Help);
    };
    match cmd.as_str() {
        "-h" | "--help" | "help" => Ok(Command::Help),
        "info" => {
            let (mut flash, mut eeprom) = (None, None);
            let mut it = rest.iter();
            while let Some(opt) = it.next() {
                let slot = match opt.as_str() {
                    "--flash" => &mut flash,
                    "--eeprom" => &mut eeprom,
                    other => return Err(format!("unknown option '{other}'")),
                };
                let value = it.next().ok_or_else(|| format!("{opt} needs a path"))?;
                *slot = Some(PathBuf::from(value));
            }
            let flash = flash.ok_or("info needs --flash <flash.bin>")?;
            Ok(Command::Info {
                model: Model::Sh7059,
                flash,
                eeprom,
            })
        }
        "obd" => {
            let (o, args) = parse_ecu("obd", rest, &mut |_, _| Ok(false))?;
            if args.is_empty() {
                return Err("obd needs at least one ELM327 command, like 0100".into());
            }
            Ok(Command::Obd(o, args))
        }
        "boot" => {
            let (mut a2l, mut show, mut sample) = (None, Vec::new(), 0u64);
            let (ecu, args) = parse_ecu("boot", rest, &mut |opt, value| match opt {
                "--a2l" => {
                    a2l = Some(PathBuf::from(value.ok_or("--a2l needs a file")?));
                    Ok(true)
                }
                "--show" => {
                    show.push(value.ok_or("--show needs a name")?.clone());
                    Ok(true)
                }
                "--sample" => {
                    let v = value.ok_or("--sample needs a number of instructions")?;
                    sample = v
                        .replace('_', "")
                        .parse()
                        .map_err(|_| format!("bad --sample '{v}'"))?;
                    Ok(true)
                }
                _ => Ok(false),
            })?;
            if let Some(a) = args.first() {
                return Err(format!("boot takes no argument '{a}'"));
            }
            if !show.is_empty() && a2l.is_none() {
                return Err("--show needs --a2l <file>".into());
            }
            Ok(Command::Boot(BootOptions {
                ecu,
                a2l,
                show,
                sample,
            }))
        }
        "flashmap" => {
            let (mut a2l, mut out, mut width, mut per) = (None, None, 512usize, 16u32);
            let (ecu, args) = parse_ecu("flashmap", rest, &mut |opt, value| {
                let v = || value.ok_or_else(|| format!("{opt} needs a value"));
                match opt {
                    "--a2l" => a2l = Some(PathBuf::from(v()?)),
                    "--out" => out = Some(PathBuf::from(v()?)),
                    "--width" => {
                        width = v()?.parse().map_err(|_| "bad --width".to_string())?;
                    }
                    "--per" => per = v()?.parse().map_err(|_| "bad --per".to_string())?,
                    _ => return Ok(false),
                }
                Ok(true)
            })?;
            if let Some(a) = args.first() {
                return Err(format!("flashmap takes no argument '{a}'"));
            }
            if width == 0 || per == 0 {
                return Err("--width and --per are above 0".into());
            }
            let out = out.ok_or("flashmap needs --out <map.png>")?;
            Ok(Command::Flashmap(FlashmapOptions {
                ecu,
                a2l,
                out,
                width,
                per,
            }))
        }
        "caldiff" | "a2l" => {
            let (mut a2l, mut a2l_b, mut show, mut files) = (None, None, Vec::new(), Vec::new());
            let mut it = rest.iter();
            while let Some(w) = it.next() {
                let mut value = || it.next().ok_or_else(|| format!("{w} needs a value"));
                match w.as_str() {
                    "--a2l" => a2l = Some(PathBuf::from(value()?)),
                    "--a2l-b" if cmd == "caldiff" => a2l_b = Some(PathBuf::from(value()?)),
                    "--show" => show.push(value()?.clone()),
                    o if o.starts_with("--") => return Err(format!("unknown option '{o}'")),
                    _ => files.push(PathBuf::from(w)),
                }
            }
            let a2l = a2l.ok_or_else(|| format!("{cmd} needs --a2l <file.a2l>"))?;
            if cmd == "a2l" {
                if let Some(f) = files.get(1) {
                    return Err(format!(
                        "a2l takes one image at most, not '{}'",
                        f.display()
                    ));
                }
                let flash = files.pop();
                return Ok(Command::A2l(A2lOptions { a2l, show, flash }));
            }
            let [a, b]: [PathBuf; 2] = files
                .try_into()
                .map_err(|_| "caldiff needs two images: <a.bin> <b.bin>".to_string())?;
            Ok(Command::Caldiff(CaldiffOptions {
                a2l,
                a2l_b,
                a,
                b,
                show,
            }))
        }
        "serve" => {
            let (mut port, mut flat_out) = (35000u16, false);
            let (o, args) = parse_ecu("serve", rest, &mut |opt, value| match opt {
                "--port" => {
                    let v = value.ok_or("--port needs a value")?;
                    port = v.parse().map_err(|_| format!("bad --port '{v}'"))?;
                    Ok(true)
                }
                "--flat-out" => {
                    flat_out = true;
                    Ok(true)
                }
                _ => Ok(false),
            })?;
            if let Some(a) = args.first() {
                return Err(format!("serve takes no argument '{a}'"));
            }
            Ok(Command::Serve(o, port, flat_out))
        }
        "sm3" => {
            let (mut bind, mut port) = ("0.0.0.0".to_string(), 777u16);
            let mut kept = Kept::default();
            let (o, args) = parse_ecu("sm3", rest, &mut |opt, value| match opt {
                "--port" => {
                    let v = value.ok_or("--port needs a value")?;
                    port = v.parse().map_err(|_| format!("bad --port '{v}'"))?;
                    Ok(true)
                }
                "--bind" => {
                    bind = value.ok_or("--bind needs a value")?.clone();
                    Ok(true)
                }
                "--flash-out" => {
                    kept.flash = Some(PathBuf::from(value.ok_or("--flash-out needs a path")?));
                    Ok(true)
                }
                "--eeprom-out" => {
                    kept.eeprom = Some(PathBuf::from(value.ok_or("--eeprom-out needs a path")?));
                    Ok(true)
                }
                _ => Ok(false),
            })?;
            if let Some(a) = args.first() {
                return Err(format!("sm3 takes no argument '{a}'"));
            }
            Ok(Command::Sm3(o, bind, port, kept))
        }
        "bench" => {
            let mut seconds = 5u32;
            let (o, args) = parse_ecu("bench", rest, &mut |opt, value| match opt {
                "--seconds" => {
                    let v = value.ok_or("--seconds needs a value")?;
                    seconds = v.parse().map_err(|_| format!("bad --seconds '{v}'"))?;
                    Ok(true)
                }
                _ => Ok(false),
            })?;
            if let Some(a) = args.first() {
                return Err(format!("bench takes no argument '{a}'"));
            }
            Ok(Command::Bench(o, seconds))
        }
        "aot-compile" => {
            let (mut warmup, mut out, mut target) = (100_000_000u64, None, aot::Target::Host);
            let (o, args) = parse_ecu("aot-compile", rest, &mut |opt, value| match opt {
                "--target" => {
                    target = aot::Target::parse(value.ok_or("--target needs a value")?)?;
                    Ok(true)
                }
                "--warmup" => {
                    let v = value.ok_or("--warmup needs a value")?;
                    warmup = v.parse().map_err(|_| format!("bad --warmup '{v}'"))?;
                    Ok(true)
                }
                "--out" => {
                    out = Some(PathBuf::from(value.ok_or("--out needs a path")?));
                    Ok(true)
                }
                _ => Ok(false),
            })?;
            if let Some(a) = args.first() {
                return Err(format!("aot-compile takes no argument '{a}'"));
            }
            let out = out.ok_or_else(|| {
                format!(
                    "aot-compile needs --out <library.{}>",
                    aot::LIBRARY_EXTENSION
                )
            })?;
            Ok(Command::AotCompile(o, warmup, out, target))
        }
        "aot-verify" => {
            let (mut count, mut chunk) = (100_000_000u64, 1000u64);
            let (o, args) = parse_ecu("aot-verify", rest, &mut |opt, value| match opt {
                "--max" => {
                    let v = value.ok_or("--max needs a value")?;
                    count = v.parse().map_err(|_| format!("bad --max '{v}'"))?;
                    Ok(true)
                }
                "--chunk" => {
                    let v = value.ok_or("--chunk needs a value")?;
                    chunk = v.parse().map_err(|_| format!("bad --chunk '{v}'"))?;
                    Ok(true)
                }
                _ => Ok(false),
            })?;
            if let Some(a) = args.first() {
                return Err(format!("aot-verify takes no argument '{a}'"));
            }
            if o.aot.is_none() {
                return Err("aot-verify needs --aot <library>".into());
            }
            Ok(Command::AotVerify(o, count, chunk))
        }
        "maps" => {
            let mut compare = None;
            let mut rpm = vec![750, 1500, 2000, 2500, 3000, 4000];
            let mut pedal = vec![0, 25, 50, 75, 100];
            let list = |v: Option<&String>, what: &str| -> Result<Vec<u32>, String> {
                let v = v.ok_or_else(|| format!("{what} needs a list, like 1000,2000"))?;
                v.split(',')
                    .map(|x| x.trim().parse().map_err(|_| format!("bad {what} '{v}'")))
                    .collect()
            };
            let (mut o, args) = parse_ecu("maps", rest, &mut |opt, value| match opt {
                "--compare" => {
                    compare = Some(PathBuf::from(value.ok_or("--compare needs a path")?));
                    Ok(true)
                }
                "--rpm-list" => {
                    rpm = list(value, "--rpm-list")?;
                    Ok(true)
                }
                "--pedal-list" => {
                    pedal = list(value, "--pedal-list")?;
                    Ok(true)
                }
                _ => Ok(false),
            })?;
            if let Some(a) = args.first() {
                return Err(format!("maps takes no argument '{a}'"));
            }
            if o.boot == DEFAULT_BOOT {
                // A second and a half: long enough for the setpoints to settle.
                o.boot = 120_000_000;
            }
            Ok(Command::Maps(MapsOptions {
                ecu: o,
                compare,
                rpm,
                pedal,
            }))
        }
        "catalog" => {
            let (mut flash, mut out) = (None, None);
            let (mut only_2d, mut only_3d, mut unreferenced) = (false, false, false);
            let mut it = rest.iter();
            while let Some(opt) = it.next() {
                match opt.as_str() {
                    "--2d-only" => {
                        only_2d = true;
                        continue;
                    }
                    "--3d-only" => {
                        only_3d = true;
                        continue;
                    }
                    "--unreferenced" => {
                        unreferenced = true;
                        continue;
                    }
                    _ => {}
                }
                let value = it.next().ok_or_else(|| format!("{opt} needs a value"))?;
                match opt.as_str() {
                    "--flash" => flash = Some(PathBuf::from(value)),
                    "--out" => out = Some(PathBuf::from(value)),
                    other => return Err(format!("unknown option '{other}'")),
                }
            }
            if only_2d && only_3d {
                return Err("catalog: --2d-only and --3d-only are mutually exclusive".into());
            }
            let dims = if only_2d {
                Some(2)
            } else if only_3d {
                Some(3)
            } else {
                None
            };
            Ok(Command::Catalog(CatalogOptions {
                flash: flash.ok_or("catalog needs --flash <flash.bin>")?,
                out,
                dims,
                unreferenced,
            }))
        }
        "replay" => {
            let (mut cells, mut compare, mut out) = (None, None, None);
            let (mut o, args) = parse_ecu("replay", rest, &mut |opt, value| match opt {
                "--cells" => {
                    cells = Some(PathBuf::from(value.ok_or("--cells needs a path")?));
                    Ok(true)
                }
                "--compare" => {
                    compare = Some(PathBuf::from(value.ok_or("--compare needs a path")?));
                    Ok(true)
                }
                "--out" => {
                    out = Some(PathBuf::from(value.ok_or("--out needs a path")?));
                    Ok(true)
                }
                _ => Ok(false),
            })?;
            if let Some(a) = args.first() {
                return Err(format!("replay takes no argument '{a}'"));
            }
            let cells = cells.ok_or("replay needs --cells <cells.csv>")?;
            if o.boot == DEFAULT_BOOT {
                o.boot = 120_000_000;
            }
            Ok(Command::Replay(ReplayOptions {
                ecu: o,
                cells,
                compare,
                out,
            }))
        }
        "touched" => {
            let (mut masters, mut catalog, mut millis) = (Vec::new(), Vec::new(), 2000u64);
            let mut compare = None;
            let mut labels = Vec::new();
            let (o, args) = parse_ecu("touched", rest, &mut |opt, value| match opt {
                "--masters" => {
                    let v = value.ok_or("--masters needs a list, like 3d=7128,2d=70B4")?;
                    for item in v.split(',') {
                        let bad = || format!("--masters wants 2d=<hex> or 3d=<hex>, got '{item}'");
                        let (d, a) = item.trim().split_once('=').ok_or_else(bad)?;
                        let dims = match d.to_ascii_lowercase().as_str() {
                            "2d" => 2,
                            "3d" => 3,
                            _ => return Err(bad()),
                        };
                        masters.push((hex(a).map_err(|_| bad())?, dims));
                    }
                    Ok(true)
                }
                "--catalog" => {
                    catalog.push(PathBuf::from(value.ok_or("--catalog needs a path")?));
                    Ok(true)
                }
                "--labels" => {
                    labels.push(PathBuf::from(value.ok_or("--labels needs a path")?));
                    Ok(true)
                }
                "--millis" => {
                    let v = value.ok_or("--millis needs a value")?;
                    millis = v.parse().map_err(|_| format!("bad --millis '{v}'"))?;
                    Ok(true)
                }
                "--compare" => {
                    compare = Some(PathBuf::from(value.ok_or("--compare needs a path")?));
                    Ok(true)
                }
                _ => Ok(false),
            })?;
            if let Some(a) = args.first() {
                return Err(format!("touched takes no argument '{a}'"));
            }
            if masters.is_empty() {
                return Err("touched needs --masters, like 3d=7128,2d=70B4".into());
            }
            Ok(Command::Touched(TouchedOptions {
                ecu: o,
                masters,
                catalog,
                labels,
                millis,
                compare,
            }))
        }
        "actuators" => {
            let (mut millis, mut step) = (3000u64, 50u64);
            let (mut o, args) = parse_ecu("actuators", rest, &mut |opt, value| match opt {
                "--millis" => {
                    let v = value.ok_or("--millis needs a value")?;
                    millis = v.parse().map_err(|_| format!("bad --millis '{v}'"))?;
                    Ok(true)
                }
                "--step" => {
                    let v = value.ok_or("--step needs a value")?;
                    step = v.parse().map_err(|_| format!("bad --step '{v}'"))?;
                    Ok(true)
                }
                _ => Ok(false),
            })?;
            if let Some(a) = args.first() {
                return Err(format!("actuators takes no argument '{a}'"));
            }
            if step == 0 {
                return Err("actuators needs --step of at least 1 ms".into());
            }
            if o.rpm.is_none() {
                o.rpm = Some(750);
            }
            Ok(Command::Actuators(ActuatorsOptions {
                ecu: o,
                millis,
                step,
            }))
        }
        "plant" => {
            let mut physics = None;
            let (mut millis, mut step_us, mut load, mut gear) =
                (5000u64, 1000u64, plant::IDLE_LOAD, None);
            let (mut o, args) = parse_ecu("plant", rest, &mut |opt, value| match opt {
                "--millis" => {
                    let v = value.ok_or("--millis needs a value")?;
                    millis = v.parse().map_err(|_| format!("bad --millis '{v}'"))?;
                    Ok(true)
                }
                "--step-us" => {
                    let v = value.ok_or("--step-us needs a value")?;
                    step_us = v.parse().map_err(|_| format!("bad --step-us '{v}'"))?;
                    Ok(true)
                }
                "--engine-physics" => {
                    physics = Some(
                        value
                            .cloned()
                            .ok_or("--engine-physics needs name=value,...")?,
                    );
                    Ok(true)
                }
                "--load" => {
                    let v = value.ok_or("--load needs a value")?;
                    load = v.parse().map_err(|_| format!("bad --load '{v}'"))?;
                    Ok(true)
                }
                "--gear" => {
                    let v = value.ok_or("--gear needs a value")?;
                    let g: u8 = v.parse().map_err(|_| format!("bad --gear '{v}'"))?;
                    if g > 6 {
                        return Err(format!("bad --gear '{v}' (expected 0..=6)"));
                    }
                    gear = Some(g);
                    Ok(true)
                }
                _ => Ok(false),
            })?;
            if let Some(a) = args.first() {
                return Err(format!("plant takes no argument '{a}'"));
            }
            if step_us == 0 || millis * 1000 < step_us {
                return Err("plant needs a --step-us of at least 1, within --millis".into());
            }
            if o.rpm.is_none() {
                o.rpm = Some(750);
            }
            Ok(Command::Plant(PlantOptions {
                ecu: o,
                millis,
                step_us,
                load,
                gear,
                physics,
            }))
        }
        "disasm" => {
            let (mut flash, mut from, mut count) = (None, None, 32);
            let mut it = rest.iter();
            while let Some(opt) = it.next() {
                let value = it.next().ok_or_else(|| format!("{opt} needs a value"))?;
                match opt.as_str() {
                    "--flash" => flash = Some(PathBuf::from(value)),
                    "--from" => from = Some(hex(value)?),
                    "--count" => {
                        count = value
                            .parse()
                            .map_err(|_| format!("bad --count '{value}'"))?
                    }
                    other => return Err(format!("unknown option '{other}'")),
                }
            }
            Ok(Command::Disasm {
                model: Model::Sh7059,
                flash: flash.ok_or("disasm needs --flash <flash.bin>")?,
                from: from.ok_or("disasm needs --from <addr>")? & !1,
                count,
            })
        }
        "trace" => {
            let (mut flash, mut out, mut max, mut force) = (None, None, 3_000_000, Vec::new());
            let (mut address_errors, mut history, mut adc) = (true, false, Vec::new());
            let (mut eeprom, mut eeprom_out, mut layout) = (None, None, board::DEFAULT_LAYOUT);
            let mut it = rest.iter();
            while let Some(opt) = it.next() {
                match opt.as_str() {
                    "--no-address-errors" => {
                        address_errors = false;
                        continue;
                    }
                    "--history" => {
                        history = true;
                        continue;
                    }
                    _ => {}
                }
                let value = it.next().ok_or_else(|| format!("{opt} needs a value"))?;
                match opt.as_str() {
                    "--flash" => flash = Some(PathBuf::from(value)),
                    "--out" => out = Some(PathBuf::from(value)),
                    "--eeprom" => eeprom = Some(PathBuf::from(value)),
                    "--eeprom-out" => eeprom_out = Some(PathBuf::from(value)),
                    "--eeprom-layout" => layout = parse_layout(value)?,
                    "--max" => max = value.parse().map_err(|_| format!("bad --max '{value}'"))?,
                    "--adc" => {
                        let bad =
                            || format!("--adc wants channel:code (0-31:0-1023), got '{value}'");
                        let (c, v) = value.split_once(':').ok_or_else(bad)?;
                        let c: usize = c.parse().map_err(|_| bad())?;
                        let v: u16 = v.parse().map_err(|_| bad())?;
                        if c > 31 || v > 1023 {
                            return Err(bad());
                        }
                        adc.push((c, v));
                    }
                    "--force" => {
                        let (a, m) = value
                            .split_once(':')
                            .ok_or_else(|| format!("--force wants addr:mask, got '{value}'"))?;
                        let mask = hex(m)?;
                        if mask > 0xFF {
                            return Err(format!("--force mask is one byte: '{value}'"));
                        }
                        force.push((hex(a)?, mask as u8));
                    }
                    other => return Err(format!("unknown option '{other}'")),
                }
            }
            let flash = flash.ok_or("trace needs --flash <flash.bin>")?;
            Ok(Command::Trace(TraceOptions {
                model: Model::Sh7059,
                flash,
                max,
                force,
                out,
                address_errors,
                history,
                adc,
                eeprom,
                layout,
                eeprom_out,
            }))
        }
        other => Err(format!("unknown command '{other}'")),
    }
}

/// `0123`, `2301le`...: the dump block of each chip, then `le` for low byte first.
fn parse_layout(v: &str) -> Result<board::Layout, String> {
    let bad = || format!("--eeprom-layout wants four distinct digits 0-3, maybe then 'le': '{v}'");
    let (digits, le) = match v.strip_suffix("le") {
        Some(d) => (d, true),
        None => (v, false),
    };
    let b: Vec<usize> = digits
        .chars()
        .map(|c| c.to_digit(4).map(|d| d as usize))
        .collect::<Option<_>>()
        .ok_or_else(bad)?;
    let mut seen = [false; 4];
    if b.len() != 4 || b.iter().any(|&d| std::mem::replace(&mut seen[d], true)) {
        return Err(bad());
    }
    Ok(board::Layout {
        blocks: [b[0], b[1], b[2], b[3]],
        big_endian: !le,
    })
}

fn read(path: &PathBuf) -> Result<Vec<u8>, String> {
    std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))
}

fn region_name(model: Model, addr: u32) -> &'static str {
    match model.spec().region(addr) {
        Region::Rom(_) => "flash ROM",
        Region::Ram(_) => "RAM",
        Region::Io(_) => "peripheral registers",
        Region::Unmapped => "UNMAPPED",
    }
}

/// Runs a command and returns what it prints.
pub fn run(cmd: &Command) -> Result<String, String> {
    match cmd {
        Command::Help => Ok(USAGE.to_string()),
        Command::Info {
            model,
            flash,
            eeprom,
        } => info(*model, flash, eeprom.as_ref()),
        Command::Trace(opts) => trace(opts),
        Command::Disasm {
            model,
            flash,
            from,
            count,
        } => disasm(*model, flash, *from, *count),
        Command::Obd(o, args) => obd(o, args),
        Command::Serve(o, port, flat_out) => serve(o, *port, *flat_out),
        Command::Sm3(o, bind, port, kept) => sm3(o, bind, *port, kept),
        Command::Bench(o, seconds) => bench(o, *seconds),
        Command::AotCompile(o, warmup, out, target) => aot_compile(o, *warmup, out, *target),
        Command::AotVerify(o, count, chunk) => aot_verify(o, *count, *chunk),
        Command::Maps(o) => maps::maps(o),
        Command::Catalog(o) => catalog::catalog(o),
        Command::Replay(o) => maps::replay(o),
        Command::Touched(o) => touched::touched(o),
        Command::Actuators(o) => actuators::actuators(o),
        Command::Plant(o) => plant::plant(o),
        Command::Boot(o) => cal::boot(o),
        Command::Caldiff(o) => cal::caldiff(o),
        Command::A2l(o) => cal::a2l(o),
        Command::Flashmap(o) => cal::flashmap(o),
    }
}

fn trace(opts: &TraceOptions) -> Result<String, String> {
    let TraceOptions {
        model,
        flash,
        max,
        force,
        out,
        address_errors,
        history,
        adc,
        eeprom,
        layout,
        eeprom_out,
    } = opts;
    let (max, address_errors, history, out) = (*max, *address_errors, *history, out.as_ref());
    let image = read(flash)?;
    let mut chip =
        Sh7059::with_model(*model, &image).map_err(|e| format!("{}: {e}", flash.display()))?;
    for &(a, m) in force.iter() {
        if !matches!(chip.region(a), Region::Io(_)) {
            return Err(format!("--force {a:#010X}: not a peripheral register"));
        }
        chip.force_bits(a, m);
    }
    if out.is_some() {
        chip.trace = Some(Vec::new());
    }
    for &(c, v) in adc {
        chip.adc.input[c] = v;
    }
    if let Some(path) = eeprom {
        let e = Eeprom::new(&read(path)?).map_err(|e| format!("{}: {e}", path.display()))?;
        if e.len() != 4 * board::CHIP_BYTES {
            return Err(format!(
                "{}: {} bytes; the board has four 93C86, 8192 bytes",
                path.display(),
                e.len()
            ));
        }
        board::wire_eeproms(&mut chip, &e, *layout);
    }
    if *model == Model::Sh7059 {
        board::wire_status(&mut chip);
    }
    let mut m = Machine::new(chip, address_errors);
    // The last steps before the first exception, to say where it came from.
    let mut recent = std::collections::VecDeque::with_capacity(32);
    let mut first_exception = None;
    let start = std::time::Instant::now();
    if !history {
        m.run(max);
    }
    while m.cpu.instructions < max {
        if first_exception.is_none() {
            if recent.len() == 32 {
                recent.pop_front();
            }
            recent.push_back((m.cpu.instructions, m.cpu.clone()));
        }
        let before = m.cpu.exceptions;
        if !m.step() {
            break;
        }
        if m.cpu.exceptions != before && first_exception.is_none() {
            first_exception = Some(m.cpu.last_exception);
        }
    }
    let secs = start.elapsed().as_secs_f64();
    let Machine {
        cpu,
        mut chip,
        interrupts,
        reset_count,
        last_reset,
        ..
    } = m;

    let mut o = String::new();
    if let Some(v) = first_exception {
        writeln!(o, "first exception: vector {v:?}; the steps before it:").unwrap();
        for (n, c) in &recent {
            let code = sh2e::Bus::read16(&mut chip, c.pc);
            writeln!(
                o,
                "  {n:>9}  PC {:08X}  {code:04X} {:?}  R0-R7 {:08X?}  R15 {:08X}",
                c.pc,
                sh2e::decode::DECODE[code as usize],
                &c.r[..8],
                c.r[15]
            )
            .unwrap();
        }
    }
    writeln!(
        o,
        "executed {} instructions, {} cycles (minimum counts) in {:.3} s: {:.1} M instructions/s",
        cpu.instructions,
        cpu.cycles,
        secs,
        cpu.instructions as f64 / secs / 1e6
    )
    .unwrap();
    writeln!(
        o,
        "PC 0x{:08X}  SR 0x{:08X}  VBR 0x{:08X}  R15 0x{:08X}{}",
        cpu.pc,
        cpu.sr,
        cpu.vbr,
        cpu.r[15],
        if cpu.sleeping { "  (asleep)" } else { "" }
    )
    .unwrap();
    writeln!(
        o,
        "exceptions {} (last vector {:?}); unmapped accesses {}; flash writes {}",
        cpu.exceptions, cpu.last_exception, chip.unmapped_accesses, chip.rom_writes
    )
    .unwrap();
    writeln!(o, "unverified paths: {:?}", cpu.unverified).unwrap();
    if *model == Model::Sh7058 {
        writeln!(
            o,
            "chip {} · watchdog resets {} (last {:?}) · unsupported accesses {}",
            model.name(),
            reset_count,
            last_reset,
            chip.unsupported_accesses
        )
        .unwrap();
        for a in &chip.unsupported {
            writeln!(
                o,
                "unsupported {:08X} {} {:08X} {}",
                a.pc,
                if a.write { "W" } else { "R" },
                a.addr,
                a.size
            )
            .unwrap();
        }
    }
    let taken: Vec<String> = interrupts
        .iter()
        .enumerate()
        .filter(|(_, n)| **n > 0)
        .map(|(v, n)| format!("vector {v}: {n}"))
        .collect();
    for (k, c) in chip.sci.ch.iter().enumerate() {
        if !c.sent.is_empty() {
            let head: Vec<String> = c.sent.iter().take(16).map(|b| format!("{b:02X}")).collect();
            writeln!(
                o,
                "SCI{k}: {} bytes sent, {} received; first sent: {}",
                c.sent.len(),
                c.received.len(),
                head.join(" ")
            )
            .unwrap();
        }
    }
    writeln!(o, "A/D rounds {:?}", chip.adc.rounds).unwrap();
    for (k, c) in chip.hcan.ch.iter().enumerate() {
        let mut ids =
            std::collections::BTreeMap::<(u32, bool), (u64, u64, sh7059::hcan::Frame)>::new();
        for (t, f) in &c.outbox {
            let e = ids.entry((f.id, f.extended)).or_insert((0, *t, *f));
            e.0 += 1;
        }
        if ids.is_empty() && c.received == 0 {
            continue;
        }
        let list: Vec<String> = ids
            .iter()
            .map(|((id, ext), (n, first, f))| {
                format!(
                    "{}{:X} x{n} (first at cycle {first}: {})",
                    if *ext { "x" } else { "" },
                    id,
                    f.data[..f.dlc as usize]
                        .iter()
                        .map(|b| format!("{b:02X}"))
                        .collect::<Vec<_>>()
                        .join(" ")
                )
            })
            .collect();
        writeln!(
            o,
            "HCAN{k}: {} frames sent: {}; received {}, unmatched {}",
            c.outbox.len(),
            list.join(", "),
            c.received,
            c.unmatched
        )
        .unwrap();
    }
    if eeprom.is_some() {
        let s = board::eeprom_stats(&chip);
        writeln!(
            o,
            "EEPROM words read {:?}, programmed {:?}, refused {:?} (PJ3, PJ4, PD0, PD1)",
            s.iter().map(|x| x.0).collect::<Vec<_>>(),
            s.iter().map(|x| x.1).collect::<Vec<_>>(),
            s.iter().map(|x| x.2).collect::<Vec<_>>()
        )
        .unwrap();
        if let Some(path) = eeprom_out {
            let img = board::eeprom_image(&chip, *layout).expect("EEPROMs wired");
            std::fs::write(path, img).map_err(|e| format!("{}: {e}", path.display()))?;
            writeln!(o, "EEPROM saved to {}", path.display()).unwrap();
        }
    }
    writeln!(
        o,
        "DMA units {}; channels left on a peripheral request (not modelled) {}",
        chip.dmac.transfers, chip.dmac.peripheral_requests
    )
    .unwrap();
    writeln!(
        o,
        "interrupts taken: {}; CMT matches {:?}; sleeping {}",
        if taken.is_empty() {
            "none".to_string()
        } else {
            taken.join(", ")
        },
        chip.cmt.matches,
        cpu.sleeping
    )
    .unwrap();
    if let (Some(path), Some(t)) = (out, chip.trace.as_ref()) {
        let mut text = String::with_capacity(t.len() * 28);
        for a in t {
            writeln!(
                text,
                "{:X} {} {:X} {} {:X}",
                a.pc,
                if a.write { 'W' } else { 'R' },
                a.addr,
                a.size,
                a.value
            )
            .unwrap();
        }
        std::fs::write(path, text).map_err(|e| format!("{}: {e}", path.display()))?;
        writeln!(o, "register accesses {} -> {}", t.len(), path.display()).unwrap();
    }
    Ok(o)
}

/// The sensors `o` describes; `--adc` and `--maf-hz` go on top of these.
fn sensors(o: &EcuOptions) -> Result<engine::sensors::Sensors, String> {
    use engine::sensors::Sensors;
    let mode = o
        .sensors
        .as_deref()
        .unwrap_or(if o.rpm.is_some() { "idle" } else { "on" });
    let mut s = match mode {
        "off" => Sensors { values: Vec::new() },
        "idle" => Sensors::idle(),
        _ => Sensors::ignition_on(),
    };
    for kv in &o.sensor {
        let (k, v) = engine::sensors::parse(kv)?;
        s.set(k, v)?;
    }
    Ok(s)
}

/// Builds and boots the ECU described by `o`.
fn boot(o: &EcuOptions) -> Result<Machine, String> {
    let mut m = power_on(o)?;
    m.run(o.boot);
    Ok(m)
}

/// Builds the ECU described by `o`, at reset, with its native library if it has one.
fn power_on(o: &EcuOptions) -> Result<Machine, String> {
    let image = read(&o.flash)?;
    let eeprom = o.eeprom.as_ref().map(read).transpose()?;
    let mut m = power_on_with(o, &image, eeprom.as_deref())?;
    if let Some(lib) = &o.aot {
        aot::attach(&mut m, lib).map_err(|e| format!("--aot {}: {e}", lib.display()))?;
    }
    Ok(m)
}

/// The ECU as `o` describes it with these images, just powered on and without the
/// native library, which belongs to one flash.
fn power_on_with(o: &EcuOptions, image: &[u8], eeprom: Option<&[u8]>) -> Result<Machine, String> {
    let mut chip = Sh7059::new(image).map_err(|e| format!("{}: {e}", o.flash.display()))?;
    if let (Some(path), Some(bytes)) = (&o.eeprom, eeprom) {
        let e = Eeprom::new(bytes).map_err(|e| format!("{}: {e}", path.display()))?;
        if e.len() != 4 * board::CHIP_BYTES {
            return Err(format!(
                "{}: {} bytes; the board has four 93C86, 8192 bytes",
                path.display(),
                e.len()
            ));
        }
        board::wire_eeproms(&mut chip, &e, o.layout);
    }
    board::wire_status(&mut chip);
    for &(sci, n, v) in &o.status {
        board::set_status(&mut chip, sci, n, v)?;
    }
    let sensors = sensors(o)?;
    for (c, v) in sensors.codes() {
        chip.adc.input[c] = v;
    }
    for &(c, v) in &o.adc {
        chip.adc.input[c] = v;
    }
    let mut pins = sh7059::pins::Merge::default();
    if let Some(rpm) = o.rpm {
        pins.0
            .push(Box::new(engine::wheel::Wheels::new(rpm as f64, 0)));
    }
    if let Some(hz) = o.maf_hz.map(f64::from).or(sensors.maf_hz()) {
        pins.0.push(Box::new(sh7059::pins::SquareWave::new(
            sh7059::pins::Pin::Ti0(2),
            engine::sensors::MAF_KEY,
            hz,
            engine::wheel::CYCLES_PER_S,
            0,
        )));
    }
    if let Some((hz, duty)) = o.tio3a {
        pins.0.push(Box::new(sh7059::pins::Pwm::new(
            sh7059::pins::Pin::Tio(3, 0),
            "tio3a",
            f64::from(hz),
            f64::from(duty) / 100.0,
            engine::wheel::CYCLES_PER_S,
            0,
        )));
    }
    for t in &o.pulse_trains {
        let (pin, steps) = parse_pulse_train(t)?;
        pins.0.push(Box::new(sh7059::pins::PulseTrain::new(
            pin,
            &steps,
            engine::wheel::CYCLES_PER_S,
            0,
        )));
    }
    if !pins.0.is_empty() {
        chip.set_stimulus(Box::new(pins));
    }
    match o.peers.as_str() {
        "abs" => chip.set_can_source(Box::new(engine::bus::abs())),
        "car" => chip.set_can_source(Box::new(engine::bus::car())),
        _ => {}
    }
    Ok(Machine::new(chip, true))
}

/// `aot-compile`: runs the ECU as `o` describes for `warmup` instructions, then builds
/// the native library.
fn aot_compile(
    o: &EcuOptions,
    warmup: u64,
    out: &std::path::Path,
    target: aot::Target,
) -> Result<String, String> {
    let mut plain = o.clone();
    plain.aot = None;
    let mut m = power_on(&plain)?;
    let report = aot::compile_for(&mut m, warmup, out, target)?;
    Ok(format!("{report}\n"))
}

/// `aot-verify`: the ECU as `o` describes, with and without its library, side by side.
fn aot_verify(o: &EcuOptions, count: u64, chunk: u64) -> Result<String, String> {
    let lib = o.aot.clone().ok_or("aot-verify needs --aot <library>")?;
    let mut plain = o.clone();
    plain.aot = None;
    let make = || power_on(&plain);
    let report = aot::verify(&make, &lib, count, chunk)?;
    Ok(format!("{report}\n"))
}

fn bench(o: &EcuOptions, seconds: u32) -> Result<String, String> {
    let t = std::time::Instant::now();
    let mut m = boot(o)?;
    let booted = t.elapsed().as_secs_f64();
    let (c0, i0) = (m.cpu.cycles, m.cpu.instructions);
    let target = c0 + seconds as u64 * bridge::link::CYCLES_PER_US * 1_000_000;
    let t = std::time::Instant::now();
    while m.cpu.cycles < target {
        // As RealTimeEcu does: about 100 µs at a time, the bus emptied in between.
        m.run(8_000);
        m.chip.hcan.ch[0].outbox.clear();
    }
    let wall = t.elapsed().as_secs_f64();
    let ecu = (m.cpu.cycles - c0) as f64 / (bridge::link::CYCLES_PER_US as f64 * 1e6);
    let instructions = m.cpu.instructions - i0;
    Ok(format!(
        "booted in {booted:.2} s; then {ecu:.3} s of ECU time in {wall:.3} s: real-time \
         factor {:.3}; {} instructions, {:.1} M instructions/s\n",
        ecu / wall,
        instructions,
        instructions as f64 / wall / 1e6
    ))
}

fn obd(o: &EcuOptions, args: &[String]) -> Result<String, String> {
    let mut m = boot(o)?;
    let mut link = bridge::link::VirtualLink::new(&mut m, 0);
    let mut elm = bridge::elm::Elm327::new();
    elm.echo = false;
    let mut out = String::new();
    let mut cover: Option<String> = None;
    for a in args {
        // Bench pseudo-commands between the ELM327 lines: @wait=<ms> lets the ECU run,
        // @peek=<hex addr> prints a byte, @cover=<file> records the instructions that run
        // from here on and writes their addresses (hex, one per line) at the end.
        if let Some(ms) = a.strip_prefix("@wait=") {
            let ms: u64 = ms.parse().map_err(|_| format!("bad {a}"))?;
            // The ECU sends frames all the time: wait on virtual time, dropping them.
            let end = bridge::link::CanLink::now_us(&link) + ms * 1000;
            loop {
                let now = bridge::link::CanLink::now_us(&link);
                if now >= end {
                    break;
                }
                let _ = bridge::link::CanLink::recv(&mut link, end - now);
            }
            writeln!(out, "{a}").unwrap();
            continue;
        }
        if let Some(addr) = a.strip_prefix("@peek=") {
            let addr = u32::from_str_radix(addr.trim_start_matches("0x"), 16)
                .map_err(|_| format!("bad {a}"))?;
            writeln!(out, "{a}\n    {:02X}", link.machine.chip.peek(addr)).unwrap();
            continue;
        }
        if let Some(v) = a.strip_prefix("@adc=") {
            // an analog input changed mid-run, e.g. @adc=14:0 turns the key off
            let (c, code) = v.split_once(':').ok_or(format!("bad {a}"))?;
            let c: usize = c.parse().map_err(|_| format!("bad {a}"))?;
            link.machine.chip.adc.input[c] = code.parse().map_err(|_| format!("bad {a}"))?;
            writeln!(out, "{a}").unwrap();
            continue;
        }
        if let Some(path) = a.strip_prefix("@cover=") {
            link.machine.enable_coverage();
            cover = Some(path.to_string());
            writeln!(out, "{a}").unwrap();
            continue;
        }
        let answer = elm.line(a, &mut link);
        let text = answer
            .trim_end_matches('>')
            .trim_end()
            .replace('\r', "\n    ");
        writeln!(out, "{a}\n    {text}").unwrap();
    }
    if let Some(path) = cover {
        let text: String = link
            .machine
            .covered()
            .iter()
            .map(|a| format!("{a:06X}\n"))
            .collect();
        std::fs::write(&path, text).map_err(|e| format!("{path}: {e}"))?;
    }
    Ok(out)
}

fn serve(o: &EcuOptions, port: u16, flat_out: bool) -> Result<String, String> {
    let m = boot(o)?;
    let listener = std::net::TcpListener::bind(("127.0.0.1", port))
        .map_err(|e| format!("port {port}: {e}"))?;
    eprintln!(
        "ELM327 on 127.0.0.1:{port}; ECU running {}",
        if flat_out { "flat out" } else { "in real time" }
    );
    let mut ecu = bridge::link::RealTimeEcu::spawn(m, 0, !flat_out);
    report_speed(ecu.stats.clone());
    bridge::server::serve(listener, &mut ecu, &mut |s| eprintln!("{s}"))
        .map_err(|e| e.to_string())?;
    Ok(String::new())
}

/// Prints, every ten seconds, how the emulation keeps up with the wall clock.
fn report_speed(stats: std::sync::Arc<bridge::link::Stats>) {
    use std::sync::atomic::Ordering::Relaxed;
    std::thread::spawn(move || {
        loop {
            std::thread::sleep(std::time::Duration::from_secs(10));
            let c = stats.cycles.load(Relaxed) as f64;
            let w = stats.wall_us.load(Relaxed) as f64;
            let lag = stats.worst_lag_us.load(Relaxed);
            if w > 0.0 {
                eprintln!(
                    "real-time factor {:.2}, worst lag {:.1} ms",
                    c / bridge::link::CYCLES_PER_US as f64 / w,
                    lag as f64 / 1000.0
                );
            }
        }
    });
}

/// Where `sm3` keeps what a tool writes into the ECU.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Kept {
    /// The flash, once something was erased or programmed.
    pub flash: Option<PathBuf>,
    /// The EEPROMs, laid out as the dump given, once a word was programmed.
    pub eeprom: Option<PathBuf>,
}

/// Writes a whole file or none: beside it first, then over its name.
fn write_whole(path: &std::path::Path, bytes: &[u8]) -> std::io::Result<()> {
    let mut part = path.as_os_str().to_owned();
    part.push(".part");
    std::fs::write(&part, bytes)?;
    std::fs::rename(&part, path)
}

/// Words programmed in the four EEPROMs since power-on.
fn eeprom_writes(m: &Machine) -> u64 {
    board::eeprom_stats(&m.chip).iter().map(|s| s.1).sum()
}

/// The bench of `sm3`: how to switch the ECU on again and where its images go.
fn flash_bench(o: &EcuOptions, kept: &Kept) -> Result<bridge::link::Bench, String> {
    for p in [&kept.flash, &kept.eeprom].into_iter().flatten() {
        if p.exists() {
            return Err(format!(
                "{} already exists; give a new name, nothing is overwritten",
                p.display()
            ));
        }
    }
    let original = read(&o.flash)?;
    let (opts, layout, kept) = (o.clone(), o.layout, kept.clone());
    let mut last_flash = original.clone();
    let mut last_eeprom = o.eeprom.as_ref().map(read).transpose()?;
    Ok(bridge::link::Bench {
        build: Box::new(move |old| {
            let flash = old.chip.rom();
            let eeprom = board::eeprom_image(&old.chip, layout);
            let mut m = power_on_with(&opts, flash, eeprom.as_deref())?;
            if let Some(lib) = opts.aot.as_ref().filter(|_| flash == original) {
                aot::attach(&mut m, lib)?;
            }
            Ok(m)
        }),
        version: Box::new(|m| (m.chip.flash.changes() << 32) + eeprom_writes(m)),
        save: Box::new(move |m| {
            let keep = |what: &str, to: &Option<PathBuf>, bytes: &[u8]| match to {
                None => {
                    eprintln!("{what} changed, not kept: no --{what}-out");
                    true
                }
                Some(p) => match write_whole(p, bytes) {
                    Ok(()) => {
                        eprintln!("{what} changed, kept in {}", p.display());
                        true
                    }
                    Err(e) => {
                        eprintln!("{}: {e}; trying again", p.display());
                        false
                    }
                },
            };
            let mut all = true;
            if m.chip.rom() != last_flash && !keep("flash", &kept.flash, m.chip.rom()) {
                all = false;
            } else if m.chip.rom() != last_flash {
                last_flash = m.chip.rom().to_vec();
                for c in session::checksums::checksums(&last_flash) {
                    eprintln!("  checksum {c}");
                }
            }
            let eeprom = board::eeprom_image(&m.chip, layout);
            if eeprom != last_eeprom
                && let Some(image) = &eeprom
            {
                if keep("eeprom", &kept.eeprom, image) {
                    last_eeprom = eeprom;
                } else {
                    all = false;
                }
            }
            all
        }),
        log: Box::new(|s| eprintln!("{s}")),
    })
}

fn sm3(o: &EcuOptions, bind: &str, port: u16, kept: &Kept) -> Result<String, String> {
    let bench = flash_bench(o, kept)?;
    let m = boot(o)?;
    let listener =
        std::net::TcpListener::bind((bind, port)).map_err(|e| format!("{bind}:{port}: {e}"))?;
    eprintln!("emulated SM3 on {bind}:{port}; point opendash's adapter address here");
    let mut ecu = bridge::link::RealTimeEcu::spawn_bench(m, 0, true, bench);
    report_speed(ecu.stats.clone());
    bridge::sm3::serve(listener, &mut ecu, &mut |s| eprintln!("{s}")).map_err(|e| e.to_string())?;
    Ok(String::new())
}

fn disasm(model: Model, flash: &PathBuf, from: u32, count: u32) -> Result<String, String> {
    let image = read(flash)?;
    let mut chip =
        Sh7059::with_model(model, &image).map_err(|e| format!("{}: {e}", flash.display()))?;
    let mut o = String::new();
    for k in 0..count {
        let pc = from.wrapping_add(2 * k);
        if !matches!(chip.region(pc), Region::Rom(_)) {
            break;
        }
        let code = sh2e::Bus::read16(&mut chip, pc);
        let text = sh2e::disasm::disassemble(code, pc);
        let note = match sh2e::disasm::literal(code, pc) {
            Some((a, 4)) => format!("  ; = H'{:08X}", sh2e::Bus::read32(&mut chip, a)),
            Some((a, _)) => format!("  ; = H'{:04X}", sh2e::Bus::read16(&mut chip, a)),
            None => String::new(),
        };
        writeln!(o, "{pc:08X}  {code:04X}  {text}{note}").unwrap();
    }
    Ok(o)
}

fn info(model: Model, flash: &PathBuf, eeprom: Option<&PathBuf>) -> Result<String, String> {
    if model == Model::Sh7058 && eeprom.is_some() {
        return Err("SH7058 bare-chip mode has no Astra EEPROM board".into());
    }
    let image = read(flash)?;
    let mut chip =
        Sh7059::with_model(model, &image).map_err(|e| format!("{}: {e}", flash.display()))?;
    let mut out = String::new();
    let o = &mut out;

    writeln!(o, "chip    {}", model.name()).unwrap();
    writeln!(o, "flash   {}  {} bytes", flash.display(), image.len()).unwrap();
    writeln!(o, "vectors").unwrap();
    for (v, what) in [
        (Vector::PowerOnPc, "power-on reset PC"),
        (Vector::PowerOnSp, "power-on reset SP"),
        (Vector::ManualPc, "manual reset PC  "),
        (Vector::ManualSp, "manual reset SP  "),
    ] {
        let value = sh2e::Bus::read32(&mut chip, v.address());
        writeln!(
            o,
            "  {}  {what}  0x{value:08X}  {}",
            v as u32,
            region_name(model, value)
        )
        .unwrap();
    }

    let mut cpu = Cpu::new();
    cpu.power_on_reset(&mut chip);
    writeln!(
        o,
        "reset   PC 0x{:08X}  R15 0x{:08X}  SR 0x{:08X}  VBR 0x{:08X}  FPSCR 0x{:08X}",
        cpu.pc, cpu.r[15], cpu.sr, cpu.vbr, cpu.fpscr
    )
    .unwrap();

    for c in session::checksums::checksums(&image) {
        writeln!(o, "checksum {c}").unwrap();
    }

    let mut problems = Vec::new();
    if !matches!(chip.region(cpu.pc), Region::Rom(_)) || cpu.pc % 2 != 0 {
        problems.push(format!(
            "reset PC 0x{:08X} is not an even flash address",
            cpu.pc
        ));
    }
    // The stack grows down: the initial SP may be the address just past the end of RAM.
    if !matches!(chip.region(cpu.r[15].wrapping_sub(4)), Region::Ram(_)) || cpu.r[15] % 4 != 0 {
        problems.push(format!(
            "reset SP 0x{:08X} does not point into RAM",
            cpu.r[15]
        ));
    }

    if let Some(path) = eeprom {
        let e = Eeprom::new(&read(path)?).map_err(|e| format!("{}: {e}", path.display()))?;
        let erased = e.data().iter().filter(|&&b| b == 0xFF).count();
        writeln!(
            o,
            "eeprom  {}  {} bytes, {} erased (0xFF)",
            path.display(),
            e.len(),
            erased
        )
        .unwrap();
    } else {
        writeln!(o, "eeprom  none").unwrap();
    }

    if problems.is_empty() {
        writeln!(o, "check   ok").unwrap();
        Ok(out)
    } else {
        Err(format!("{out}{}", problems.join("\n")))
    }
}

#[cfg(test)]
mod bench_tests {
    use super::*;

    #[test]
    fn the_bench_keeps_what_was_written_and_never_over_a_file() {
        let dir = std::env::temp_dir().join(format!("sh705x-bench-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = |n: &str| dir.join(n);
        let mut flash = vec![0u8; sh7059::ROM_SIZE];
        flash[..8].copy_from_slice(&[0, 0, 0x10, 0, 0xFF, 0xFF, 0xBF, 0xA0]);
        std::fs::write(path("f.bin"), &flash).unwrap();
        std::fs::write(path("e.bin"), vec![0x11u8; 8192]).unwrap();
        let args: Vec<String> = ["sm3", "--flash", "f.bin", "--eeprom", "e.bin"]
            .iter()
            .chain(&["--flash-out", "f2.bin", "--eeprom-out", "e2.bin"])
            .map(|a| match a.strip_suffix(".bin") {
                Some(_) => path(a).display().to_string(),
                None => a.to_string(),
            })
            .collect();
        let Ok(Command::Sm3(o, _, _, kept)) = parse(&args) else {
            panic!("sm3")
        };
        let mut bench = flash_bench(&o, &kept).unwrap();
        let mut m = power_on(&o).unwrap();
        let v = (bench.version)(&m);
        // One word of the first EEPROM, through its three wires: EWEN, then WRITE.
        let sci = board::ASTRA_EEPROMS[0].sci;
        let bus = m.chip.sci.ch[sci].peer.as_any_mut().unwrap();
        let bus = bus
            .downcast_mut::<board::microwire::MicrowireBus>()
            .unwrap();
        for (bits, n) in [(0b1_0011 << 8, 13), (0b101 << 26 | 0xBEEF, 29)] {
            bus.chips[0].select(true);
            for k in (0..n).rev() {
                bus.chips[0].clock(bits >> k & 1 != 0);
            }
            bus.chips[0].select(false);
        }
        assert_ne!((bench.version)(&m), v, "a write shows");
        // The disk refuses: said, and kept the next time.
        std::fs::create_dir(path("e2.bin.part")).unwrap();
        assert!(!(bench.save)(&m), "not kept");
        std::fs::remove_dir(path("e2.bin.part")).unwrap();
        assert!((bench.save)(&m));
        assert!(!path("f2.bin").exists(), "the flash did not change");
        let saved = std::fs::read(path("e2.bin")).unwrap();
        assert_eq!(saved.iter().filter(|&&b| b != 0x11).count(), 2);
        assert!(saved.windows(2).any(|w| w == [0xBE, 0xEF]));
        // Off and on: the word is still there.
        m.chip.poke_rom(0x2000, 0x42);
        let on = (bench.build)(&m).unwrap();
        assert_eq!(board::eeprom_image(&on.chip, o.layout), Some(saved));
        assert!((bench.save)(&on));
        assert_eq!(std::fs::read(path("f2.bin")).unwrap()[0x2000], 0x42);
        let again = flash_bench(&o, &kept).err().unwrap();
        assert!(again.contains("already exists"), "{again}");
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
