//! CLI selection and execution on synthetic SH7058 images.
use sh705x::{parse, run};
use std::path::PathBuf;

fn image() -> PathBuf {
    let path = std::env::temp_dir().join(format!("sh7058-cli-{}.bin", std::process::id()));
    let mut flash = vec![0; sh7059::sh7058::ROM_SIZE];
    flash[..4].copy_from_slice(&0x1000u32.to_be_bytes());
    flash[4..8].copy_from_slice(&0xFFFFC000u32.to_be_bytes());
    for (i, c) in [0x7101u16, 0xAFFD, 0x0009].into_iter().enumerate() {
        flash[0x1000 + 2 * i..0x1002 + 2 * i].copy_from_slice(&c.to_be_bytes());
    }
    std::fs::write(&path, flash).unwrap();
    path
}
fn args(values: &[&str]) -> Vec<String> {
    values.iter().map(|v| v.to_string()).collect()
}

#[test]
fn selected_chip_controls_loading_disassembly_and_execution() {
    let path = image();
    let path = path.to_str().unwrap();
    let info = run(&parse(&args(&["info", "--chip", "sh7058", "--flash", path])).unwrap()).unwrap();
    assert!(info.contains("chip    sh7058"));
    assert!(info.ends_with("check   ok\n"));
    assert!(run(&parse(&args(&["info", "--flash", path])).unwrap()).is_err());
    let disasm = run(&parse(&args(&[
        "disasm", "--chip", "sh7058", "--flash", path, "--from", "1000", "--count", "1",
    ]))
    .unwrap())
    .unwrap();
    assert!(disasm.contains("7101"));
    let trace = run(&parse(&args(&[
        "trace", "--chip", "sh7058", "--flash", path, "--max", "30",
    ]))
    .unwrap())
    .unwrap();
    assert!(trace.contains("chip sh7058"));
    assert!(trace.contains("unsupported accesses 0"));
    assert!(trace.contains("exceptions 0"));
}

#[test]
fn selection_and_board_option_errors_are_explicit() {
    for command in [
        vec!["info", "--chip", "sh7058", "--flash", "x", "--eeprom", "y"],
        vec![
            "trace",
            "--chip",
            "sh7058",
            "--flash",
            "x",
            "--eeprom-layout",
            "0123",
        ],
        vec![
            "trace",
            "--chip",
            "sh7058",
            "--flash",
            "x",
            "--eeprom-out",
            "y",
        ],
        vec!["obd", "--chip", "sh7058", "--flash", "x", "0100"],
        vec!["info", "--chip", "sh7058s", "--flash", "x"],
        vec!["info", "--chip"],
        vec![
            "info", "--chip", "sh7058", "--chip", "sh7059", "--flash", "x",
        ],
    ] {
        assert!(parse(&args(&command)).is_err(), "{command:?}");
    }
}
