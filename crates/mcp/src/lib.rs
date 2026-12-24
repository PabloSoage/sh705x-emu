//! An MCP server (Model Context Protocol, revision 2025-06-18) for the emulated ECU, so
//! that an agent can drive it with tools instead of a command line: power it on on a
//! flash image, run it in ECU time, step it, set breakpoints and watchpoints, read and
//! write memory, disassemble, move the engine and its sensors, talk to it as an ELM327
//! would, read its fault codes and see the CAN bus and the maps it reads.
//!
//! The transport is stdio, one JSON-RPC message per line ([`main`](../sh705x_mcp)); the
//! machine runs only inside a tool call, flat out, so every answer is deterministic for
//! the same calls.

use serde_json::{Value, json};
use session::debug::{self, CanLog, Console};
use session::{Engine, PlantMode, Session};
use sh7059::Stop;
use sh7059::debug::{Watch, Watchpoint};
use std::path::Path;

/// The protocol revision answered.
pub const PROTOCOL: &str = "2025-06-18";
/// Cycles per µs of ECU time.
const CYCLES_PER_US: u64 = bridge::link::CYCLES_PER_US;
/// The longest a single `run` may go, ECU ms: past it the agent calls again.
const MAX_RUN_MS: f64 = 600_000.0;
/// Bytes a single `read_memory` may return.
const MAX_READ: u32 = 4096;
/// Watch hits kept.
const WATCH_LIMIT: usize = 10_000;

/// The powered-on ECU and what the tools keep around it.
struct Ecu {
    s: Session,
    can: CanLog,
    console: Console,
    breakpoints: Vec<u32>,
    /// The interrupt counters over the last second of ECU time.
    rates: debug::InterruptRates,
    /// What an ASAP2 file describes, to read variables by name.
    a2l: Option<session::a2l::Description>,
}

/// The server: at most one ECU at a time.
#[derive(Default)]
pub struct Server {
    ecu: Option<Ecu>,
}

/// A tool's failure, shown to the agent as an error result (not a protocol error).
type ToolResult = Result<String, String>;

impl Server {
    /// Answers one JSON-RPC message; `None` for a notification.
    pub fn handle(&mut self, msg: &Value) -> Option<Value> {
        let id = msg.get("id").cloned();
        let method = msg.get("method").and_then(Value::as_str).unwrap_or("");
        let params = msg.get("params").cloned().unwrap_or(json!({}));
        let id = id?; // notifications (initialized, cancelled) need no answer
        let result = match method {
            "initialize" => Ok(json!({
                "protocolVersion": PROTOCOL,
                "capabilities": { "tools": { "listChanged": false } },
                "serverInfo": {
                    "name": "sh705x-emu",
                    "title": "SH705x ECU emulator",
                    "version": env!("CARGO_PKG_VERSION"),
                },
                "instructions": INSTRUCTIONS,
            })),
            "ping" => Ok(json!({})),
            "tools/list" => Ok(json!({ "tools": tools() })),
            "tools/call" => {
                let name = params.get("name").and_then(Value::as_str).unwrap_or("");
                let args = params.get("arguments").cloned().unwrap_or(json!({}));
                let r = self.call(name, &args);
                Ok(match r {
                    Ok(text) => json!({ "content": [{ "type": "text", "text": text }] }),
                    Err(e) => json!({
                        "content": [{ "type": "text", "text": e }],
                        "isError": true,
                    }),
                })
            }
            _ => Err(json!({ "code": -32601, "message": format!("no method {method}") })),
        };
        Some(match result {
            Ok(r) => json!({ "jsonrpc": "2.0", "id": id, "result": r }),
            Err(e) => json!({ "jsonrpc": "2.0", "id": id, "error": e }),
        })
    }

    /// Runs one tool.
    pub fn call(&mut self, name: &str, a: &Value) -> ToolResult {
        if name == "open" {
            return self.open(a);
        }
        let ecu = self
            .ecu
            .as_mut()
            .ok_or("no ECU powered on: call open first")?;
        match name {
            "close" => {
                self.ecu = None;
                Ok("powered off".into())
            }
            "status" => Ok(status(ecu)),
            "run" => run(ecu, a),
            "step" => {
                let n = num(a, "count").unwrap_or(1.0).max(1.0) as u64;
                let stop = ecu.s.step(n);
                ecu.can.collect(&mut ecu.s.m);
                ecu.rates.sample(&ecu.s.m);
                Ok(format!("{}\n{}", stopped(stop), status(ecu)))
            }
            "registers" => Ok(debug::registers(&ecu.s.m.cpu)),
            "disassemble" => {
                let pc = ecu.s.m.cpu.pc;
                let at = addr(a, "address")?.unwrap_or(pc);
                let count = num(a, "count").unwrap_or(32.0).clamp(1.0, 512.0) as u32;
                let lines = debug::disassembly(&ecu.s.m.chip, at, count);
                Ok(lines
                    .iter()
                    .map(|l| {
                        let mark = match (l.addr == pc, ecu.breakpoints.contains(&l.addr)) {
                            (true, true) => ">●",
                            (true, false) => "> ",
                            (false, true) => " ●",
                            _ => "  ",
                        };
                        format!("{mark} {:08X}  {:04X}  {}", l.addr, l.code, l.text)
                    })
                    .collect::<Vec<_>>()
                    .join("\n"))
            }
            "read_memory" => {
                let at = addr(a, "address")?.ok_or("address is needed")?;
                let len = num(a, "length").unwrap_or(64.0).clamp(1.0, MAX_READ as f64) as u32;
                Ok(debug::hexdump(at, &debug::memory(&ecu.s.m.chip, at, len)))
            }
            "write_memory" => {
                let at = addr(a, "address")?.ok_or("address is needed")?;
                let bytes = hex_bytes(str_arg(a, "bytes").ok_or("bytes is needed")?)?;
                let mut flash = 0;
                for (k, &b) in bytes.iter().enumerate() {
                    let x = at.wrapping_add(k as u32);
                    if ecu.s.m.chip.poke_rom(x, b) {
                        flash += 1;
                    } else {
                        ecu.s.m.chip.poke_ram(x, b);
                    }
                }
                Ok(format!(
                    "wrote {} bytes at {at:08X} ({flash} in the flash)",
                    bytes.len()
                ))
            }
            "breakpoints" => {
                if a.get("clear").and_then(Value::as_bool) == Some(true) {
                    ecu.breakpoints.clear();
                }
                for x in addrs(a, "add")? {
                    if !ecu.breakpoints.contains(&(x & !1)) {
                        ecu.breakpoints.push(x & !1);
                    }
                }
                let gone = addrs(a, "remove")?;
                ecu.breakpoints.retain(|b| !gone.contains(b));
                ecu.breakpoints.sort_unstable();
                ecu.s.set_breakpoints(ecu.breakpoints.clone());
                Ok(format!(
                    "breakpoints: {}",
                    if ecu.breakpoints.is_empty() {
                        "none".into()
                    } else {
                        list(&ecu.breakpoints)
                    }
                ))
            }
            "watch" => watch(ecu, a),
            "watch_hits" => {
                let Some(w) = ecu.s.m.chip.watch.as_mut() else {
                    return Ok("no watchpoints".into());
                };
                let last = num(a, "last").unwrap_or(100.0).max(1.0) as usize;
                let from = w.hits.len().saturating_sub(last);
                let mut out: Vec<String> = w.hits[from..]
                    .iter()
                    .map(|h| {
                        format!(
                            "instr {:>12}  pc {:08X}  {} {:08X} ({} B) = {:0w$X}",
                            h.instruction,
                            h.pc,
                            if h.write { "write" } else { "read " },
                            h.addr,
                            h.size,
                            h.value,
                            w = 2 * h.size as usize
                        )
                    })
                    .collect();
                out.push(format!("{} hits kept, {} dropped", w.hits.len(), w.dropped));
                if a.get("clear").and_then(Value::as_bool) == Some(true) {
                    w.hits.clear();
                    w.dropped = 0;
                }
                Ok(out.join("\n"))
            }
            "set_engine" => set_engine(ecu, a),
            "sensors" => Ok(sensors(ecu)),
            "set_plants" => {
                let mode = match str_arg(a, "mode").unwrap_or("") {
                    "off" => PlantMode::Off,
                    "held" => PlantMode::Held,
                    "turning" => PlantMode::Turning,
                    m => return Err(format!("mode is off, held or turning, not '{m}'")),
                };
                ecu.s.set_plants(mode);
                Ok(format!("plants: {:?}", ecu.s.plant_mode))
            }
            "engine_physics" => {
                match ecu.s.plant.as_ref().and_then(|p| p.thermal.map(|t| (p, t))) {
                    Some((p, t)) => {
                        let mut out =
                            engine::physics::report(p.physics.as_ref(), &t, p.maxima.as_ref());
                        out.push(format!(
                            "  feeding the ECU its temperatures: {}",
                            if ecu.s.physics_feed { "yes" } else { "no" }
                        ));
                        Ok(out.join("\n"))
                    }
                    None => Err("the plants are off: set_plants held or turning first".into()),
                }
            }
            "set_engine_physics" => {
                if let Some(list) = str_arg(a, "constants") {
                    ecu.s.set_physics(list)?;
                }
                if a.get("clear_maxima").and_then(Value::as_bool) == Some(true) {
                    ecu.s.clear_maxima();
                }
                let known: Vec<String> = engine::physics::CONSTANTS
                    .iter()
                    .map(|(k, what)| format!("  {k}: {what}"))
                    .collect();
                Ok(format!("set. The constants:\n{}", known.join("\n")))
            }
            "set_physics_feed" => {
                let on = a
                    .get("on")
                    .and_then(Value::as_bool)
                    .ok_or("on (true or false) is needed")?;
                ecu.s.set_physics_feed(on);
                Ok(format!(
                    "feeding the ECU its coolant and exhaust temperatures: {on}"
                ))
            }
            "elm" => {
                let line = str_arg(a, "command").ok_or("command is needed")?;
                let out = ecu.console.line(&mut ecu.s, &mut ecu.can, line);
                Ok(if out.is_empty() {
                    "(no answer)".into()
                } else {
                    out.join("\n")
                })
            }
            "read_dtcs" => {
                let mut out = Vec::new();
                for (what, sid) in [("confirmed", 0x03u8), ("pending", 0x07)] {
                    let answer = ecu.s.request(&[sid]);
                    let codes = answer
                        .as_deref()
                        .map(session::dtcs::codes_in)
                        .unwrap_or_default();
                    out.push(match answer {
                        None => format!("{what}: no answer"),
                        Some(_) if codes.is_empty() => format!("{what}: none"),
                        Some(_) => format!(
                            "{what}: {}",
                            codes
                                .iter()
                                .map(|&c| {
                                    let code = session::dtcs::code(c);
                                    match session::dtcs::describe(&code) {
                                        Some(d) => format!("{code} ({d})"),
                                        None => code,
                                    }
                                })
                                .collect::<Vec<_>>()
                                .join(", ")
                        ),
                    });
                }
                ecu.can.collect(&mut ecu.s.m);
                Ok(out.join("\n"))
            }
            "can_log" => {
                ecu.can.collect(&mut ecu.s.m);
                let last = num(a, "last").unwrap_or(50.0).max(1.0) as usize;
                let ev = &ecu.can.events;
                let id = addr(a, "id")?;
                let lines: Vec<String> = ev
                    .iter()
                    .filter(|e| id.is_none_or(|i| e.frame.id == i))
                    .map(|e| e.text())
                    .collect();
                let from = lines.len().saturating_sub(last);
                Ok(if lines.is_empty() {
                    "no frames".into()
                } else {
                    lines[from..].join("\n")
                })
            }
            "interrupts" => {
                let rows = ecu.rates.rows(&ecu.s.m);
                if rows.is_empty() {
                    return Ok("none taken".into());
                }
                let mut out = vec!["level vector source         taken  per s".to_string()];
                for i in rows {
                    out.push(format!(
                        "{:5} {:6} {:<14} {:6} {:6.1}",
                        i.level, i.vector, i.name, i.taken, i.per_second
                    ));
                }
                Ok(out.join("\n"))
            }
            "variables" => variables(ecu, a),
            "calibration" => calibration(ecu, a),
            "set_calibration" => set_calibration(ecu, a),
            "faults" => faults(ecu, a),
            "trace_maps" => {
                let on = a.get("on").and_then(Value::as_bool).unwrap_or(true);
                ecu.s.trace_maps(on);
                Ok(match (&ecu.s.maps, on) {
                    (Some(_), true) => "tracing the maps the firmware reads".into(),
                    (None, true) => "no map routines found in this flash".into(),
                    _ => "not tracing".into(),
                })
            }
            "maps" => maps(ecu, a),
            _ => Err(format!("no tool {name}")),
        }
    }

    fn open(&mut self, a: &Value) -> ToolResult {
        let flash_path = str_arg(a, "flash").ok_or("flash (a path to the image) is needed")?;
        let flash = std::fs::read(flash_path).map_err(|e| format!("{flash_path}: {e}"))?;
        let eeprom = match str_arg(a, "eeprom") {
            Some(p) => Some(std::fs::read(p).map_err(|e| format!("{p}: {e}"))?),
            None => None,
        };
        let mut m = session::machine(&flash, eeprom.as_deref(), board::DEFAULT_LAYOUT)?;
        // The nodes on the bus: the ABS (as session wires it), the whole car, or none;
        // plus any periodic frames given, as `sh705x --can`.
        let mut sources: Vec<Box<dyn sh7059::hcan::CanSource>> = Vec::new();
        match str_arg(a, "peers").unwrap_or("abs") {
            "abs" => sources.push(Box::new(engine::bus::abs())),
            "car" => sources.push(Box::new(engine::bus::car())),
            "none" => {}
            p => return Err(format!("peers is abs, car or none, not '{p}'")),
        }
        if let Some(frames) = a.get("can").and_then(Value::as_array) {
            let mut periodic = engine::bus::Periodic(Vec::new());
            for f in frames {
                let s = f.as_str().ok_or("can holds strings like 4E9:0011…@760")?;
                let (frame, period) = engine::bus::parse_periodic(s)?;
                periodic.add(frame, period, 0);
            }
            sources.push(Box::new(periodic));
        }
        m.chip
            .set_can_source(Box::new(engine::bus::Merged(sources)));
        if let Some(lib) = str_arg(a, "aot") {
            aot::attach(&mut m, Path::new(lib)).map_err(|e| format!("aot {lib}: {e}"))?;
        }
        let engine = match str_arg(a, "engine").unwrap_or("ignition") {
            "ignition" => Engine::ignition_on(),
            "idle" => Engine::idle(),
            e => return Err(format!("engine is ignition or idle, not '{e}'")),
        };
        engine.apply(&mut m);
        let s = Session::new(m, engine);
        let known = s.software.map_or("not a known release".to_string(), |sw| {
            format!("known release {}", sw.id)
        });
        self.ecu = Some(Ecu {
            s,
            can: CanLog::default(),
            console: Console::default(),
            breakpoints: Vec::new(),
            rates: debug::InterruptRates::default(),
            a2l: None,
        });
        if let Some(p) = str_arg(a, "a2l") {
            let e = self.ecu.as_mut().expect("just set");
            e.a2l = Some(read_a2l(p)?);
        }
        let ecu = self.ecu.as_ref().expect("just set");
        Ok(format!(
            "powered on {flash_path}{} ({known}); at reset, ignition on\n{}",
            if eeprom.is_some() {
                " with its EEPROM"
            } else {
                ""
            },
            status(ecu)
        ))
    }
}

/// An ASAP2 file, read for values (Latin-1 where it is not UTF-8).
fn read_a2l(path: &str) -> Result<session::a2l::Description, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("{path}: {e}"))?;
    let text = match String::from_utf8(bytes) {
        Ok(t) => t,
        Err(e) => e.into_bytes().iter().map(|&b| b as char).collect(),
    };
    Ok(session::a2l::read(&text))
}

/// RAM variables by the names of the ASAP2 file: each name given, or up to 40 names that
/// contain the text, with their values now.
/// The calibration object `name` of the ASAP2 file, an exact name or the only one whose
/// name contains it.
fn characteristic<'d>(
    d: &'d session::a2l::Description,
    name: &str,
) -> Result<&'d session::a2l::Characteristic, String> {
    if let Some(c) = d.characteristics.iter().find(|c| c.name == name) {
        return Ok(c);
    }
    let low = name.to_lowercase();
    let found: Vec<_> = d
        .characteristics
        .iter()
        .filter(|c| c.name.to_lowercase().contains(&low))
        .collect();
    match found.as_slice() {
        [c] => Ok(c),
        [] => Err(format!("no calibration object matches {name}")),
        many => Err(format!(
            "{} objects match {name}: {}",
            many.len(),
            many.iter()
                .take(20)
                .map(|c| c.name.as_str())
                .collect::<Vec<_>>()
                .join(", ")
        )),
    }
}

fn calibration(ecu: &mut Ecu, a: &Value) -> ToolResult {
    if let Some(p) = str_arg(a, "a2l") {
        ecu.a2l = Some(read_a2l(p)?);
    }
    let d = ecu
        .a2l
        .as_ref()
        .ok_or("no ASAP2 file: give a2l (here or to open)")?;
    let c = characteristic(d, str_arg(a, "name").ok_or("name is needed")?)?;
    let v = c.read(&|x| ecu.s.m.chip.peek(x));
    let num = |x: f64| {
        let t = format!("{x:.4}");
        t.trim_end_matches('0').trim_end_matches('.').to_string()
    };
    let mut out = vec![format!(
        "{} at 0x{:06X} ({:?}, {} cells, {}): {}",
        c.name,
        c.values_at,
        c.datatype,
        c.cells(),
        c.unit,
        c.description
    )];
    for (k, ax) in v.axes.iter().enumerate() {
        let name = ["x", "y", "z"].get(k).copied().unwrap_or("axis");
        out.push(format!(
            "{name}: {}",
            ax.iter().map(|x| num(*x)).collect::<Vec<_>>().join(" ")
        ));
    }
    let nx = v.axes.first().map_or(v.cells.len(), Vec::len).max(1);
    for (row, r) in v.cells.chunks(nx).enumerate() {
        out.push(format!(
            "[{row}] {}",
            r.iter().map(|x| num(*x)).collect::<Vec<_>>().join(" ")
        ));
    }
    Ok(out.join("\n"))
}

/// Writes one cell of a calibration object into the emulated flash (never into a file).
fn set_calibration(ecu: &mut Ecu, a: &Value) -> ToolResult {
    let d = ecu
        .a2l
        .as_ref()
        .ok_or("no ASAP2 file: give a2l to open or calibration")?;
    let c = characteristic(d, str_arg(a, "name").ok_or("name is needed")?)?;
    let x = a.get("x").and_then(Value::as_u64).unwrap_or(0) as usize;
    let y = a.get("y").and_then(Value::as_u64).unwrap_or(0) as usize;
    let value = a
        .get("value")
        .and_then(Value::as_f64)
        .ok_or("value (a number) is needed")?;
    let at = c
        .cell_address(x, y)
        .ok_or_else(|| format!("{} has no cell ({x}, {y})", c.name))?;
    let before =
        c.conversion
            .physical(c.datatype.read(&|q| ecu.s.m.chip.peek(q), at, c.big_endian));
    let (bytes, back) = c.encode(value)?;
    let name = c.name.clone();
    let written: Vec<u32> = (0..bytes.len() as u32).map(|k| at + k).collect();
    for (k, &b) in bytes.iter().enumerate() {
        if !ecu.s.m.chip.poke_rom(at + k as u32, b) {
            return Err(format!("0x{:06X} is not in the flash", at + k as u32));
        }
    }
    if let Some(t) = &ecu.s.maps {
        t.lock()
            .expect("map trace lock")
            .reread(&ecu.s.m.chip, &written);
    }
    Ok(format!(
        "{name} ({x}, {y}) at 0x{at:06X}: {before} -> {back} (in the emulated flash only)"
    ))
}

/// The fault codes' tests as the maps trace sees them.
fn faults(ecu: &mut Ecu, a: &Value) -> ToolResult {
    let t = ecu
        .s
        .maps
        .clone()
        .ok_or("the maps are not traced: call trace_maps first")?;
    let t = t.lock().expect("map trace lock");
    let d = t
        .dtcs
        .as_ref()
        .ok_or("this release's fault code table is not known")?;
    let f = str_arg(a, "filter").unwrap_or("").trim().to_uppercase();
    let failing = a.get("failing").and_then(Value::as_bool).unwrap_or(false);
    let disabled = a.get("disabled").and_then(Value::as_bool).unwrap_or(false);
    let limit = a.get("limit").and_then(Value::as_u64).unwrap_or(50) as usize;
    let tests: u64 = d.tested.values().map(|t| t.tests).sum();
    let mut out = vec![format!(
        "{} codes, {} enabled, {} tested live ({tests} tests); reported: {} confirmed, {} pending",
        d.table.len(),
        d.table.iter().filter(|x| x.enabled()).count(),
        d.tested.len(),
        d.confirmed.len(),
        d.pending.len()
    )];
    out.push("index code   enabled fails/tests last status    text".into());
    let rows = d.table.iter().filter(|x| {
        let t = d.tested.get(&x.index);
        (f.is_empty()
            || x.code().contains(&f)
            || d.text(x.raw).is_some_and(|t| t.to_uppercase().contains(&f)))
            && (!failing || t.is_some_and(|t| t.last == 1))
            && (!disabled || !x.enabled())
    });
    for x in rows.take(limit) {
        let t = d.tested.get(&x.index);
        let status = if d.confirmed.contains(&x.raw) {
            "confirmed"
        } else if d.pending.contains(&x.raw) {
            "pending"
        } else {
            ""
        };
        out.push(format!(
            "{:5} {:6} {:7} {:>5}/{:<5} {:4} {:9} {}",
            x.index,
            x.code(),
            if x.enabled() { "yes" } else { "no" },
            t.map_or(0, |t| t.fails),
            t.map_or(0, |t| t.tests),
            t.map_or("-".into(), |t| t.last.to_string()),
            status,
            d.text(x.raw).unwrap_or_default()
        ));
    }
    Ok(out.join("\n"))
}

fn variables(ecu: &mut Ecu, a: &Value) -> ToolResult {
    if let Some(p) = str_arg(a, "a2l") {
        ecu.a2l = Some(read_a2l(p)?);
    }
    let d = ecu
        .a2l
        .as_ref()
        .ok_or("no ASAP2 file: give a2l (here or to open)")?;
    let names: Vec<String> = match a.get("names") {
        Some(Value::Array(v)) => v
            .iter()
            .filter_map(|x| x.as_str().map(String::from))
            .collect(),
        Some(Value::String(t)) => vec![t.clone()],
        _ => Vec::new(),
    };
    if names.is_empty() {
        return Ok(format!(
            "{} measurements, {} calibration objects; give names (or text in them)",
            d.measurements.len(),
            d.characteristics.len()
        ));
    }
    let read = |x: u32| ecu.s.m.chip.peek(x);
    let mut out = Vec::new();
    for n in &names {
        let found: Vec<&session::a2l::Measurement> = match d.measurement(n) {
            Some(m) => vec![m],
            None => {
                let low = n.to_lowercase();
                d.measurements
                    .iter()
                    .filter(|m| m.name.to_lowercase().contains(&low))
                    .take(40)
                    .collect()
            }
        };
        if found.is_empty() {
            out.push(format!("{n}: no measurement matches"));
        }
        for m in found {
            out.push(format!(
                "{} = {} {}  (0x{:08X} {:?})",
                m.name,
                m.value(&read),
                m.unit,
                m.address,
                m.datatype
            ));
        }
    }
    Ok(out.join("\n"))
}

fn run(ecu: &mut Ecu, a: &Value) -> ToolResult {
    let s = &mut ecu.s;
    let start = s.m.cpu.cycles;
    let end = if let Some(ms) = num(a, "ms") {
        if !(0.0..=MAX_RUN_MS).contains(&ms) {
            return Err(format!("ms is from 0 to {MAX_RUN_MS}"));
        }
        Some(start + (ms * 1000.0) as u64 * CYCLES_PER_US)
    } else {
        None
    };
    let until = num(a, "instructions").map(|n| s.m.cpu.instructions + n.max(0.0) as u64);
    if end.is_none() && until.is_none() {
        return Err("give ms (ECU time) or instructions".into());
    }
    let wall = std::time::Instant::now();
    let mut stop = Stop::Count;
    loop {
        if end.is_some_and(|e| s.m.cpu.cycles >= e)
            || until.is_some_and(|u| s.m.cpu.instructions >= u)
        {
            break;
        }
        // In short slices, as the window does, so the plants step every millisecond.
        let slice = until.map_or(40_000, |u| (u - s.m.cpu.instructions).min(40_000));
        stop = s.run(slice);
        ecu.can.collect(&mut s.m);
        ecu.rates.sample(&s.m);
        if stop != Stop::Count {
            break;
        }
    }
    let ran = (s.m.cpu.cycles - start) as f64 / (CYCLES_PER_US as f64 * 1000.0);
    let secs = wall.elapsed().as_secs_f64();
    Ok(format!(
        "{}; ran {ran:.3} ms of ECU time in {secs:.2} s\n{}",
        stopped(stop),
        status(ecu)
    ))
}

fn stopped(s: Stop) -> String {
    match s {
        Stop::Count => "done".into(),
        Stop::Breakpoint => "stopped at a breakpoint (its instruction has not run)".into(),
        Stop::Watch => "stopped by a watchpoint (the instruction has run)".into(),
        Stop::Asleep => "stopped: the CPU sleeps with nothing to wake it".into(),
    }
}

fn status(ecu: &Ecu) -> String {
    let s = &ecu.s;
    let m = &s.m;
    let mut out = vec![
        format!(
            "ECU time {:.3} ms, {} instructions, PC {:08X}",
            m.cpu.cycles as f64 / (CYCLES_PER_US as f64 * 1000.0),
            m.cpu.instructions,
            m.cpu.pc
        ),
        format!(
            "engine {:.1} rpm, plants {:?}{}",
            s.engine.rpm,
            s.plant_mode,
            s.plant
                .map(|p| format!(", firmware torque {:.1} N·m", p.torque))
                .unwrap_or_default()
        ),
        format!(
            "native code: {}",
            match m.native() {
                None => "no library",
                Some(true) => "in use",
                Some(false) => "off (a breakpoint, watchpoint or trace needs every instruction)",
            }
        ),
    ];
    if !ecu.breakpoints.is_empty() {
        out.push(format!("breakpoints: {}", list(&ecu.breakpoints)));
    }
    if let Some(w) = &m.chip.watch {
        out.push(format!(
            "watchpoints: {}, {} hits",
            w.points.len(),
            w.hits.len()
        ));
    }
    out.join("\n")
}

fn watch(ecu: &mut Ecu, a: &Value) -> ToolResult {
    if a.get("clear").and_then(Value::as_bool) == Some(true) {
        ecu.s.m.chip.watch = None;
        return Ok("no watchpoints".into());
    }
    let start = addr(a, "address")?.ok_or("address is needed (or clear)")?;
    let len = num(a, "length").unwrap_or(1.0).max(1.0) as u32;
    let p = Watchpoint {
        start,
        end: start.wrapping_add(len),
        read: a.get("read").and_then(Value::as_bool).unwrap_or(false),
        write: a.get("write").and_then(Value::as_bool).unwrap_or(true),
        stop: a.get("stop").and_then(Value::as_bool).unwrap_or(false),
    };
    if !p.read && !p.write {
        return Err("watch reads, writes or both".into());
    }
    let w = ecu
        .s
        .m
        .chip
        .watch
        .get_or_insert_with(|| Box::new(Watch::new(Vec::new(), WATCH_LIMIT)));
    w.points.push(p);
    Ok(format!(
        "watching {start:08X}..{:08X} ({}{}{}); {} watchpoints",
        p.end,
        if p.read { "reads " } else { "" },
        if p.write { "writes " } else { "" },
        if p.stop {
            "and stopping"
        } else {
            "without stopping"
        },
        w.points.len()
    ))
}

fn set_engine(ecu: &mut Ecu, a: &Value) -> ToolResult {
    let mut done = Vec::new();
    if let Some(p) = str_arg(a, "preset") {
        match p {
            "ignition" => ecu.s.preset(false),
            "idle" => ecu.s.preset(true),
            p => return Err(format!("preset is ignition or idle, not '{p}'")),
        }
        done.push(format!("preset {p}"));
    }
    if let Some(r) = num(a, "rpm") {
        ecu.s.set_rpm(r);
        done.push(format!("{r} rpm"));
    }
    if let Some(map) = a.get("sensors").and_then(Value::as_object) {
        for (k, v) in map {
            let v = v
                .as_f64()
                .ok_or(format!("sensor {k}: a number in its unit"))?;
            ecu.s.set_sensor(k, v)?;
            done.push(format!("{k} = {v}"));
        }
    }
    if let Some(codes) = a.get("adc").and_then(Value::as_object) {
        for (k, v) in codes {
            let ch: usize = k
                .trim_start_matches("AN")
                .parse()
                .map_err(|_| format!("adc channel {k}: 0 to 31"))?;
            let code = v.as_u64().ok_or(format!("adc {k}: a code 0 to 1023"))?;
            if ch > 31 || code > 1023 {
                return Err(format!("adc {k}: channel 0-31, code 0-1023"));
            }
            ecu.s.m.chip.adc.input[ch] = code as u16;
            done.push(format!("AN{ch} = code {code}"));
        }
    }
    if done.is_empty() {
        return Err("give preset, rpm, sensors or adc".into());
    }
    Ok(done.join(", "))
}

fn sensors(ecu: &Ecu) -> String {
    let mut out: Vec<String> = engine::curves::INPUTS
        .iter()
        .map(|i| {
            let code = ecu.s.m.chip.adc.input[i.channel];
            format!(
                "{:<12} AN{:<2} {:>9.3} {:<5} (code {code:4})  {}",
                i.key,
                i.channel,
                i.value(code),
                i.unit,
                i.name
            )
        })
        .collect();
    let maf = ecu
        .s
        .engine
        .sensor(engine::sensors::MAF_KEY)
        .unwrap_or(f64::NAN);
    out.push(format!(
        "{:<12} TI0C {:>8.3} g/s  mass air flow (a frequency)",
        engine::sensors::MAF_KEY,
        maf
    ));
    out.join("\n")
}

fn maps(ecu: &mut Ecu, a: &Value) -> ToolResult {
    let Some(t) = &ecu.s.maps else {
        return Err("not tracing: call trace_maps first, then run".into());
    };
    let t = t.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    let limit = num(a, "limit").unwrap_or(50.0).max(1.0) as usize;
    let mut seen: Vec<(&u32, &session::maps::Seen)> = t.seen.iter().collect();
    seen.sort_by_key(|s| std::cmp::Reverse(s.1.calls));
    let mut out = vec![format!(
        "{} maps looked up, {} lookups ({} dropped); most called first:",
        t.seen.len(),
        t.total,
        t.dropped
    )];
    for (desc, s) in seen.into_iter().take(limit) {
        let (x, y, z) = s.last;
        let dims = s.map.as_ref().map_or("?".into(), |m| {
            if m.dims() == 3 {
                format!("{}×{}", m.nx(), m.ny())
            } else {
                format!("{}", m.nx())
            }
        });
        out.push(format!(
            "{desc:08X} [{dims}] {:>8} calls  last x={x:.3}{} -> {z:.3}{}",
            s.calls,
            if y.is_nan() {
                String::new()
            } else {
                format!(" y={y:.3}")
            },
            t.title(*desc)
                .map(|n| format!("  ({n})"))
                .unwrap_or_default()
        ));
    }
    Ok(out.join("\n"))
}

fn num(a: &Value, k: &str) -> Option<f64> {
    a.get(k).and_then(Value::as_f64)
}

fn str_arg<'a>(a: &'a Value, k: &str) -> Option<&'a str> {
    a.get(k).and_then(Value::as_str)
}

/// An address given as a number or as hex text (`0xFFFEB758`, `FFFEB758`, `H'…`).
fn parse_addr(v: &Value) -> Result<u32, String> {
    if let Some(n) = v.as_u64() {
        return u32::try_from(n).map_err(|_| format!("{n} is not a 32-bit address"));
    }
    let s = v.as_str().ok_or("an address is a number or hex text")?;
    let h = s
        .trim()
        .trim_start_matches("0x")
        .trim_start_matches("0X")
        .trim_start_matches("H'");
    u32::from_str_radix(h, 16).map_err(|_| format!("'{s}' is not a hex address"))
}

fn addr(a: &Value, k: &str) -> Result<Option<u32>, String> {
    a.get(k).map(parse_addr).transpose()
}

fn addrs(a: &Value, k: &str) -> Result<Vec<u32>, String> {
    match a.get(k) {
        None => Ok(Vec::new()),
        Some(Value::Array(v)) => v.iter().map(parse_addr).collect(),
        Some(v) => Ok(vec![parse_addr(v)?]),
    }
}

fn hex_bytes(s: &str) -> Result<Vec<u8>, String> {
    let h: String = s.chars().filter(|c| !c.is_whitespace()).collect();
    if !h.len().is_multiple_of(2) || h.is_empty() {
        return Err("bytes is hex, two digits a byte".into());
    }
    (0..h.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&h[i..i + 2], 16).map_err(|_| format!("'{h}' is not hex")))
        .collect()
}

fn list(v: &[u32]) -> String {
    v.iter()
        .map(|b| format!("{b:08X}"))
        .collect::<Vec<_>>()
        .join(", ")
}

/// What the server tells the agent at the start.
const INSTRUCTIONS: &str = "Emulated Denso SH705x (SH7058/SH7059) engine ECU. Call open \
with a flash image (and its EEPROM) first; nothing runs between calls. run goes on in ECU \
time, flat out; step runs instructions. Breakpoints, watchpoints and trace_maps make it \
see every instruction (slower; native code off). set_engine moves the crankshaft and the \
sensors (sensors lists keys and units); set_plants turning lets the engine run on the \
firmware's own torque. elm talks to the ECU as an ELM327 would (0100, 03, ATSH7E0, 1A90). \
Addresses are hex text or numbers.";

/// The tools, with their input schemas.
fn tools() -> Value {
    let addr = json!({ "type": ["string", "integer"], "description": "hex text (0xFFFEB758) or a number" });
    json!([
        {
            "name": "open",
            "title": "Power on",
            "description": "Powers on an ECU on a flash image (replacing any open one), at reset, ignition on. Without the car's EEPROM and its immobilizer frame the firmware runs degraded.",
            "inputSchema": { "type": "object", "properties": {
                "flash": { "type": "string", "description": "path to the flash image" },
                "eeprom": { "type": "string", "description": "path to the 8192-byte EEPROM image (the board's four 93C86)" },
                "aot": { "type": "string", "description": "native library built for this flash by sh705x aot-compile" },
                "peers": { "type": "string", "enum": ["abs", "car", "none"], "description": "other nodes on the bus (default abs)" },
                "can": { "type": "array", "items": { "type": "string" }, "description": "periodic frames, id:data@ms, e.g. 1E9:0000000000000000@20" },
                "engine": { "type": "string", "enum": ["ignition", "idle"], "description": "inputs at power-on (default ignition: still)" },
                "a2l": { "type": "string", "description": "an ASAP2 file (.a2l) to read variables by name with" }
            }, "required": ["flash"] }
        },
        { "name": "close", "description": "Powers the ECU off.", "inputSchema": { "type": "object" } },
        { "name": "status", "description": "ECU time, instructions, PC, engine speed, plants, native code, breakpoints and watchpoints.", "inputSchema": { "type": "object" } },
        {
            "name": "run",
            "description": "Runs in ECU time, flat out, until the time or instruction count, a breakpoint or a stopping watchpoint. The plants step every ECU millisecond.",
            "inputSchema": { "type": "object", "properties": {
                "ms": { "type": "number", "description": "ECU milliseconds (up to 600000)" },
                "instructions": { "type": "integer" }
            } }
        },
        {
            "name": "step",
            "description": "Executes instructions one by one (breakpoints still stop), without the plants.",
            "inputSchema": { "type": "object", "properties": { "count": { "type": "integer", "default": 1 } } }
        },
        { "name": "registers", "description": "R0-R15, PC, PR, SR (and its bits), GBR, VBR, MACH/MACL, FPUL, FPSCR, FR0-FR15.", "inputSchema": { "type": "object" } },
        {
            "name": "disassemble",
            "description": "Instructions from an address (default the PC), with the literals PC-relative loads read. > marks the PC, ● a breakpoint.",
            "inputSchema": { "type": "object", "properties": { "address": addr, "count": { "type": "integer", "default": 32 } } }
        },
        {
            "name": "read_memory",
            "description": "A hex dump of flash, RAM or registers (registers give their last stored value).",
            "inputSchema": { "type": "object", "properties": { "address": addr, "length": { "type": "integer", "default": 64, "maximum": 4096 } }, "required": ["address"] }
        },
        {
            "name": "write_memory",
            "description": "Writes bytes to RAM, or to the flash image (calibration changes), never the car.",
            "inputSchema": { "type": "object", "properties": { "address": addr, "bytes": { "type": "string", "description": "hex, e.g. 3F800000" } }, "required": ["address", "bytes"] }
        },
        {
            "name": "breakpoints",
            "description": "Adds, removes or clears PC breakpoints; answers the list.",
            "inputSchema": { "type": "object", "properties": {
                "add": { "type": "array", "items": addr },
                "remove": { "type": "array", "items": addr },
                "clear": { "type": "boolean" }
            } }
        },
        {
            "name": "watch",
            "description": "Watches accesses to an address range (CPU and DMA), optionally stopping run there; or clears all.",
            "inputSchema": { "type": "object", "properties": {
                "address": addr,
                "length": { "type": "integer", "default": 1 },
                "read": { "type": "boolean", "default": false },
                "write": { "type": "boolean", "default": true },
                "stop": { "type": "boolean", "default": false },
                "clear": { "type": "boolean" }
            } }
        },
        {
            "name": "watch_hits",
            "description": "The latest watched accesses: instruction count, PC, address, size, value.",
            "inputSchema": { "type": "object", "properties": { "last": { "type": "integer", "default": 100 }, "clear": { "type": "boolean" } } }
        },
        {
            "name": "set_engine",
            "description": "Engine speed, sensors in physical units (keys from sensors), raw A/D codes, or a preset (ignition: still; idle: 750 rpm, warm).",
            "inputSchema": { "type": "object", "properties": {
                "preset": { "type": "string", "enum": ["ignition", "idle"] },
                "rpm": { "type": "number" },
                "sensors": { "type": "object", "additionalProperties": { "type": "number" }, "description": "e.g. {\"coolant\": 85, \"pedal1\": 20}" },
                "adc": { "type": "object", "additionalProperties": { "type": "integer" }, "description": "raw codes by channel, e.g. {\"AN5\": 300}" }
            } }
        },
        { "name": "sensors", "description": "Every analog input: key, channel, value and unit, code, name; and the MAF.", "inputSchema": { "type": "object" } },
        {
            "name": "set_plants",
            "description": "The plants around the ECU: off; held (actuators answer, crankshaft at the set speed); turning (the engine runs on the firmware's torque).",
            "inputSchema": { "type": "object", "properties": { "mode": { "type": "string", "enum": ["off", "held", "turning"] } }, "required": ["mode"] }
        },
        {
            "name": "engine_physics",
            "description": "What a model of the engine gives on what the firmware asks for (fuel, injection timing, boost), beside the plants: peak cylinder pressure, compression pressure and temperature, combustion phasing (CA10/50/90), lambda, brake torque, efficiency and g/kWh, where the fuel's energy goes, compressor and turbine pressures and temperatures, coolant, oil temperature and pressure, what the exhaust sensors would read. None of it is measured; the ECU measures no cylinder or oil pressure. Needs the plants on.",
            "inputSchema": { "type": "object" }
        },
        {
            "name": "set_engine_physics",
            "description": "Sets constants of the engine model by name, 'compression=16.5,shaft=1' (shaft=1 takes the boost from the turbocharger's own shaft, with its inertia, instead of the car's readings), or clears its highest values; lists the names. They hold until close.",
            "inputSchema": { "type": "object", "properties": {
                "constants": { "type": "string", "description": "name=value,name=value..." },
                "clear_maxima": { "type": "boolean" }
            } }
        },
        {
            "name": "set_physics_feed",
            "description": "Feeds the firmware the coolant and the two exhaust gas temperatures the engine model computes, instead of the sensors as set, so its protections (the fuel cut by exhaust temperature) act on them; false gives the sensors back.",
            "inputSchema": { "type": "object", "properties": { "on": { "type": "boolean" } }, "required": ["on"] }
        },
        {
            "name": "elm",
            "description": "One ELM327 command line over the emulated CAN bus, in ECU time: OBD (0100, 010C, 03, 0902), AT commands (ATSH7E0) and GMLAN/UDS requests (1A90, 22xxxx).",
            "inputSchema": { "type": "object", "properties": { "command": { "type": "string" } }, "required": ["command"] }
        },
        { "name": "read_dtcs", "description": "The confirmed (mode 03) and pending (mode 07) fault codes, with descriptions.", "inputSchema": { "type": "object" } },
        {
            "name": "can_log",
            "description": "The latest frames on HCAN0: ECU time, who sent it (ECU, tool, node), id, data.",
            "inputSchema": { "type": "object", "properties": { "last": { "type": "integer", "default": 50 }, "id": addr } }
        },
        { "name": "interrupts", "description": "Interrupts taken per vector, highest priority first: level, source, count, and rate over the last second of ECU time.", "inputSchema": { "type": "object" } },
        {
            "name": "variables",
            "description": "RAM variables by the names of an ASAP2 file, converted to physical units: each name given, or up to 40 whose name contains the text.",
            "inputSchema": { "type": "object", "properties": {
                "names": { "type": "array", "items": { "type": "string" }, "description": "names, or text in them" },
                "a2l": { "type": "string", "description": "an ASAP2 file to load first (else the one given to open)" }
            } }
        },
        {
            "name": "calibration",
            "description": "A calibration object of the ASAP2 file, read from the emulated flash (so with any change set_calibration made): its axes, then a row of cells per point of the second axis, in physical units.",
            "inputSchema": { "type": "object", "properties": {
                "name": { "type": "string", "description": "its name, or text only it contains" },
                "a2l": { "type": "string", "description": "an ASAP2 file to load first (else the one given to open)" }
            }, "required": ["name"] }
        },
        {
            "name": "set_calibration",
            "description": "Changes one cell of a calibration object, by its ASAP2 name, in the emulated flash only (no file is written): x along the first axis, y along the second, the value in physical units (rounded to what the cell holds). The firmware reads it from then on.",
            "inputSchema": { "type": "object", "properties": {
                "name": { "type": "string" },
                "x": { "type": "integer", "minimum": 0 },
                "y": { "type": "integer", "minimum": 0 },
                "value": { "type": "number" }
            }, "required": ["name", "value"] }
        },
        {
            "name": "faults",
            "description": "The fault codes' tests as the firmware runs them (needs trace_maps on): per code, whether it is enabled, how often it was tested and failed, its last result and whether it is reported confirmed or pending. Filter by text, failing only or disabled only.",
            "inputSchema": { "type": "object", "properties": {
                "filter": { "type": "string" },
                "failing": { "type": "boolean" },
                "disabled": { "type": "boolean" },
                "limit": { "type": "integer", "minimum": 1 }
            } }
        },
        {
            "name": "trace_maps",
            "description": "Starts (or stops) tracing every lookup of the calibration maps through the firmware's interpolation routines.",
            "inputSchema": { "type": "object", "properties": { "on": { "type": "boolean", "default": true } } }
        },
        {
            "name": "maps",
            "description": "The maps looked up while tracing, most called first: descriptor, size, calls, last inputs and result, name if known.",
            "inputSchema": { "type": "object", "properties": { "limit": { "type": "integer", "default": 50 } } }
        }
    ])
}

#[cfg(test)]
mod tests;
