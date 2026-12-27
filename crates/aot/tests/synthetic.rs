//! The native library against the interpreter on the synthetic firmware, which touches
//! every peripheral: compiled with clang, then run side by side and compared every few
//! instructions, with and without RAM bytes held. Skips itself (and says so) where there
//! is no clang.

#[path = "../../sh7059/tests/common/synthetic_program.rs"]
mod synthetic_program;

use std::path::PathBuf;
use synthetic_program::*;

fn library(name: &str) -> Option<PathBuf> {
    if aot::clang().is_err() {
        println!("SKIPPED (needs clang) {}:{}", file!(), line!());
        return None;
    }
    let dir = std::env::temp_dir().join(format!("sh705x-aot-test-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let out = dir.join(format!("{name}.{}", aot::LIBRARY_EXTENSION));
    let mut m = machine();
    aot::compile(&mut m, 3_000_000, &out).unwrap();
    Some(out)
}

#[test]
fn the_native_code_runs_the_synthetic_firmware_as_the_interpreter_does() {
    let Some(lib) = library("plain") else { return };
    let report = aot::verify(&|| Ok(machine()), &lib, 3_000_000, 499).unwrap();
    assert!(report.starts_with("same state"), "{report}");

    // And the firmware's own checks pass with it.
    let mut m = machine();
    aot::attach(&mut m, &lib).unwrap();
    m.run(3_000_000);
    assert!(failed(&m).is_empty(), "failed: {:?}", failed(&m));
    assert_eq!(m.chip.atu.captures, 4);
}

#[test]
fn held_ram_stays_held_under_the_native_code() {
    let Some(lib) = library("held") else { return };
    // The tick counter the timer handler increments, held: the handler's stores go
    // through the chip, which keeps the value.
    let held = || {
        let mut m = machine();
        m.chip.ram_hold = vec![(TICKS + 3, 0x5A)];
        Ok(m)
    };
    let report = aot::verify(&held, &lib, 3_000_000, 499).unwrap();
    assert!(report.starts_with("same state"), "{report}");
    let mut m = held().unwrap();
    aot::attach(&mut m, &lib).unwrap();
    m.run(3_000_000);
    assert_eq!(m.chip.peek(TICKS + 3), 0x5A);
}

#[test]
fn a_library_only_loads_with_its_own_flash() {
    let Some(lib) = library("other") else { return };
    let mut image = program();
    image[0x1000] ^= 0xFF;
    let chip = sh7059::Sh7059::new(&image).unwrap();
    let err = aot::load(&lib, &chip).err().expect("refused");
    assert!(err.contains("another flash"), "{err}");
}

#[test]
fn an_sh7058_is_refused_before_anything_is_built_or_opened() {
    let chip = sh7059::Chip::with_model(sh7059::Model::Sh7058, &vec![0; sh7059::sh7058::ROM_SIZE])
        .unwrap();
    let mut m = sh7059::Machine::new(chip, true);
    let nowhere = std::path::Path::new("/no/such/library");
    let err = aot::attach(&mut m, nowhere).unwrap_err();
    assert!(err.contains("sh7058"), "{err}");
    let err = aot::compile(&mut m, 1, nowhere).unwrap_err();
    assert!(err.contains("sh7058"), "{err}");
}
