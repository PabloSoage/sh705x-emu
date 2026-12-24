use super::*;

/// A flash whose reset vector goes to a loop at 0x1000: ADD #1,R1; BRA loop; NOP.
fn synthetic() -> std::path::PathBuf {
    synthetic_with(&[0x7101, 0xAFFD, 0x0009], &[])
}

/// A flash with `code` at 0x1000 (the reset vector) and these longwords.
fn synthetic_with(code: &[u16], longs: &[(usize, u32)]) -> std::path::PathBuf {
    use std::sync::atomic::{AtomicU32, Ordering};
    static N: AtomicU32 = AtomicU32::new(0);
    let mut f = vec![0u8; sh7059::ROM_SIZE];
    f[0..4].copy_from_slice(&0x0000_1000u32.to_be_bytes());
    f[4..8].copy_from_slice(&0xFFFF_BFF0u32.to_be_bytes());
    for (i, c) in code.iter().enumerate() {
        f[0x1000 + 2 * i..0x1002 + 2 * i].copy_from_slice(&c.to_be_bytes());
    }
    for &(a, v) in longs {
        f[a..a + 4].copy_from_slice(&v.to_be_bytes());
    }
    let p = std::env::temp_dir().join(format!(
        "sh705x-mcp-test-{}-{}.bin",
        std::process::id(),
        N.fetch_add(1, Ordering::Relaxed)
    ));
    std::fs::write(&p, f).unwrap();
    p
}

fn rpc(s: &mut Server, id: u64, method: &str, params: Value) -> Value {
    s.handle(&json!({ "jsonrpc": "2.0", "id": id, "method": method, "params": params }))
        .expect("a request is answered")
}

/// A tool's text, and whether it was an error.
fn tool(s: &mut Server, name: &str, args: Value) -> (String, bool) {
    let r = rpc(
        s,
        9,
        "tools/call",
        json!({ "name": name, "arguments": args }),
    );
    let res = &r["result"];
    (
        res["content"][0]["text"].as_str().unwrap().to_string(),
        res["isError"].as_bool().unwrap_or(false),
    )
}

fn ok(s: &mut Server, name: &str, args: Value) -> String {
    let (t, err) = tool(s, name, args);
    assert!(!err, "{name} failed: {t}");
    t
}

#[test]
fn it_speaks_the_protocol() {
    let mut s = Server::default();
    let r = rpc(
        &mut s,
        1,
        "initialize",
        json!({ "protocolVersion": PROTOCOL }),
    );
    assert_eq!(r["id"], 1);
    assert_eq!(r["result"]["protocolVersion"], PROTOCOL);
    assert!(r["result"]["capabilities"]["tools"].is_object());
    // A notification gets no answer.
    assert!(
        s.handle(&json!({ "jsonrpc": "2.0", "method": "notifications/initialized" }))
            .is_none()
    );
    assert_eq!(rpc(&mut s, 2, "ping", json!({}))["result"], json!({}));
    let tools = rpc(&mut s, 3, "tools/list", json!({}));
    let names: Vec<&str> = tools["result"]["tools"]
        .as_array()
        .unwrap()
        .iter()
        .map(|t| t["name"].as_str().unwrap())
        .collect();
    for n in ["open", "run", "step", "elm", "read_dtcs", "maps", "watch"] {
        assert!(names.contains(&n), "{n} missing from {names:?}");
    }
    for t in tools["result"]["tools"].as_array().unwrap() {
        assert_eq!(t["inputSchema"]["type"], "object", "{}", t["name"]);
        assert!(t["description"].is_string());
    }
    let r = rpc(&mut s, 4, "no/such", json!({}));
    assert_eq!(r["error"]["code"], -32601);
    // Tools before open say so, as a tool error.
    let (t, err) = tool(&mut s, "status", json!({}));
    assert!(err && t.contains("open"), "{t}");
}

#[test]
fn it_steps_stops_and_reads_the_machine() {
    let mut s = Server::default();
    let p = synthetic();
    let t = ok(
        &mut s,
        "open",
        json!({ "flash": p.to_str().unwrap(), "peers": "none" }),
    );
    assert!(t.contains("PC 00001000"), "{t}");
    let t = ok(&mut s, "step", json!({ "count": 30 }));
    assert!(t.contains("30 instructions"), "{t}");
    // Ten times round the loop: R1 = 10.
    assert!(ok(&mut s, "registers", json!({})).contains("R1  0000000A"));
    let t = ok(
        &mut s,
        "disassemble",
        json!({ "address": "0x1000", "count": 3 }),
    );
    assert!(t.contains("ADD") && t.contains("BRA"), "{t}");
    // A breakpoint on the loop's first instruction stops a run.
    ok(&mut s, "step", json!({}));
    let t = ok(&mut s, "breakpoints", json!({ "add": ["1000"] }));
    assert!(t.contains("00001000"), "{t}");
    let t = ok(&mut s, "run", json!({ "ms": 10 }));
    assert!(t.contains("breakpoint") && t.contains("PC 00001000"), "{t}");
    ok(&mut s, "breakpoints", json!({ "clear": true }));
    // Memory: the reset vector, and a write to RAM read back.
    assert!(
        ok(&mut s, "read_memory", json!({ "address": 0, "length": 8 }))
            .starts_with("00000000  00 00 10 00")
    );
    ok(
        &mut s,
        "write_memory",
        json!({ "address": "FFFF8000", "bytes": "DEADBEEF" }),
    );
    assert!(
        ok(
            &mut s,
            "read_memory",
            json!({ "address": "FFFF8000", "length": 4 })
        )
        .contains("DE AD BE EF")
    );
    // Watchpoints: set, listed, cleared (the stopping kind is tested below).
    let t = ok(
        &mut s,
        "watch",
        json!({ "address": "FFFF8000", "length": 4, "stop": true }),
    );
    assert!(t.contains("1 watchpoints"), "{t}");
    assert!(ok(&mut s, "status", json!({})).contains("watchpoints: 1"));
    ok(&mut s, "watch", json!({ "clear": true }));
    // Sensors in physical units land on their channel as codes.
    ok(
        &mut s,
        "set_engine",
        json!({ "sensors": { "coolant": 20.0 }, "adc": { "AN5": 300 } }),
    );
    let code = engine::sensors::input("coolant").unwrap().code(20.0);
    let t = ok(&mut s, "sensors", json!({}));
    assert!(t.contains(&format!("(code {code:4})")), "{t}");
    assert_eq!(s.ecu.as_ref().unwrap().s.m.chip.adc.input[5], 300);
    // Bad arguments are tool errors, not panics.
    assert!(tool(&mut s, "read_memory", json!({ "address": "zz" })).1);
    assert!(tool(&mut s, "set_plants", json!({ "mode": "fast" })).1);
    assert!(tool(&mut s, "run", json!({})).1);
    ok(&mut s, "close", json!({}));
    let _ = std::fs::remove_file(p);
}

#[test]
fn a_watchpoint_stops_on_the_write() {
    // MOV.L @(lit),R2; loop: ADD #1,R1; MOV.L R1,@R2; BRA loop; NOP — lit = FFFF8000.
    let p = synthetic_with(
        &[0xD203, 0x7101, 0x2212, 0xAFFC, 0x0009],
        &[(0x1010, 0xFFFF_8000)],
    );
    let mut s = Server::default();
    ok(
        &mut s,
        "open",
        json!({ "flash": p.to_str().unwrap(), "peers": "none" }),
    );
    ok(
        &mut s,
        "watch",
        json!({ "address": "0xFFFF8000", "length": 4, "write": true, "stop": true }),
    );
    let t = ok(&mut s, "run", json!({ "ms": 10 }));
    assert!(t.contains("watchpoint"), "{t}");
    let t = ok(&mut s, "watch_hits", json!({}));
    assert!(
        t.contains("pc 00001004  write FFFF8000 (4 B) = 00000001"),
        "{t}"
    );
    let _ = std::fs::remove_file(p);
}

/// On a real flash: it idles, answers OBD through the ELM327, reads its codes, and the
/// maps trace sees lookups.
#[test]
fn on_a_dump_it_idles_and_answers() {
    let Some(flash) = std::env::var("SH705X_FLASH").ok() else {
        eprintln!("SKIPPED (needs a local dump) {}:{}", file!(), line!());
        return;
    };
    let mut s = Server::default();
    let mut open = json!({ "flash": flash, "engine": "idle" });
    if let Ok(e) = std::env::var("SH705X_EEPROM") {
        open["eeprom"] = json!(e);
    }
    let t = ok(&mut s, "open", open);
    assert!(t.contains("known release"), "{t}");
    let t = ok(&mut s, "run", json!({ "ms": 3000 }));
    assert!(t.contains("done"), "{t}");
    // Engine speed, mode 01 PID 0C: 750 rpm is 0x0BB8 quarter-rpm.
    let t = ok(&mut s, "elm", json!({ "command": "010C" }));
    assert!(t.contains("41 0C 0B B8"), "{t}");
    let t = ok(&mut s, "read_dtcs", json!({}));
    assert!(t.contains("confirmed:") && t.contains("pending:"), "{t}");
    assert!(ok(&mut s, "can_log", json!({ "last": 5 })).contains("ECU"));
    ok(&mut s, "trace_maps", json!({}));
    ok(&mut s, "run", json!({ "ms": 200 }));
    let t = ok(&mut s, "maps", json!({ "limit": 5 }));
    assert!(!t.starts_with("0 maps"), "{t}");
    assert!(ok(&mut s, "status", json!({})).contains("native code: no library"));
    // The codes' tests, traced with the maps.
    let t = ok(&mut s, "faults", json!({ "limit": 3 }));
    assert!(t.contains("tested live") && t.lines().count() <= 5, "{t}");
    // The engine's physics with the plants: off, it says so; on, it reads the firmware's
    // injection timing and gives the cylinder and the oil.
    assert!(tool(&mut s, "engine_physics", json!({})).1);
    ok(&mut s, "set_plants", json!({ "mode": "held" }));
    ok(&mut s, "set_physics_feed", json!({ "on": true }));
    ok(
        &mut s,
        "set_engine_physics",
        json!({ "constants": "compression=16,shaft=1" }),
    );
    assert!(
        tool(
            &mut s,
            "set_engine_physics",
            json!({ "constants": "bore=1" })
        )
        .1
    );
    ok(&mut s, "run", json!({ "ms": 300 }));
    let t = ok(&mut s, "engine_physics", json!({}));
    assert!(
        t.contains("the firmware's setpoint")
            && t.contains("peak pressure")
            && t.contains("highest so far"),
        "{t}"
    );
    assert!(
        t.contains("oil") && t.contains("feeding the ECU its temperatures: yes"),
        "{t}"
    );
}

#[test]
fn variables_read_by_their_a2l_names() {
    let f = synthetic();
    let a2l = f.with_extension("a2l");
    std::fs::write(
        &a2l,
        "/begin COMPU_METHOD CM \"\" LINEAR \"%6.1\" \"rpm\" COEFFS_LINEAR 0.5 0 /end COMPU_METHOD
         /begin MEASUREMENT n_eng \"speed\" UWORD CM 0 0 0 8000 ECU_ADDRESS 0xFFFF0000 /end MEASUREMENT",
    )
    .unwrap();
    let mut s = Server::default();
    ok(&mut s, "open", json!({ "flash": f, "a2l": a2l }));
    ok(
        &mut s,
        "write_memory",
        json!({ "address": "0xFFFF0000", "bytes": "0BB8" }),
    );
    let t = ok(&mut s, "variables", json!({ "names": ["eng"] }));
    assert!(t.contains("n_eng = 1500 rpm"), "{t}");
    let t = ok(&mut s, "variables", json!({ "names": ["nothing"] }));
    assert!(t.contains("no measurement matches"), "{t}");
    ok(&mut s, "run", json!({ "ms": 30 }));
    let t = ok(&mut s, "interrupts", json!({}));
    assert!(t.contains("none taken") || t.contains("level"), "{t}");
    let _ = std::fs::remove_file(f);
    let _ = std::fs::remove_file(a2l);
}

/// A calibration object read by its A2L name, one cell changed in the emulated flash and
/// read back; and faults asks for the maps trace first.
#[test]
fn calibration_reads_and_writes_by_name() {
    // A 2 × 2 map of big-endian words at 0x80000: 10, 20, 30, 40.
    let f = synthetic_with(
        &[0x7101, 0xAFFD, 0x0009],
        &[(0x80000, 0x000A_0014), (0x80004, 0x001E_0028)],
    );
    let a2l = f.with_extension("a2l");
    std::fs::write(
        &a2l,
        "/begin MOD_COMMON \"\" BYTE_ORDER MSB_FIRST /end MOD_COMMON
         /begin COMPU_METHOD CM \"\" LINEAR \"%6.1\" \"Nm\" COEFFS_LINEAR 0.5 0 /end COMPU_METHOD
         /begin RECORD_LAYOUT RL FNC_VALUES 1 UWORD ROW_DIR DIRECT /end RECORD_LAYOUT
         /begin CHARACTERISTIC K_map \"a map\" MAP 0x80000 RL 0 CM 0 100
           /begin AXIS_DESCR FIX_AXIS NO_INPUT_QUANTITY NO_COMPU_METHOD 2 0 1 FIX_AXIS_PAR 0 1 2 /end AXIS_DESCR
           /begin AXIS_DESCR FIX_AXIS NO_INPUT_QUANTITY NO_COMPU_METHOD 2 0 1 FIX_AXIS_PAR 0 1 2 /end AXIS_DESCR
         /end CHARACTERISTIC",
    )
    .unwrap();
    let mut s = Server::default();
    ok(&mut s, "open", json!({ "flash": f, "a2l": a2l }));
    let t = ok(&mut s, "calibration", json!({ "name": "K_map" }));
    assert!(t.contains("[0] 5 10") && t.contains("[1] 15 20"), "{t}");
    let t = ok(
        &mut s,
        "set_calibration",
        json!({ "name": "map", "x": 1, "y": 1, "value": 33.2 }),
    );
    assert!(t.contains("20 -> 33"), "{t}");
    let t = ok(&mut s, "calibration", json!({ "name": "K_map" }));
    assert!(t.contains("[1] 15 33"), "{t}");
    assert!(
        tool(
            &mut s,
            "set_calibration",
            json!({ "name": "K_map", "x": 2, "value": 1 })
        )
        .1
    );
    assert!(tool(&mut s, "faults", json!({})).1);
    let _ = std::fs::remove_file(f);
    let _ = std::fs::remove_file(a2l);
}
