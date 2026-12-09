//! A PWM signal on TIO3A, measured by the real firmware: it captures GR3A on both edges
//! and reads PA4 in the capture interrupt to add up the time high and the time low.
//!
//! Set SH705X_FLASH to an Astra J (A17DTJ) flash dump to run it. Dumps never enter this
//! repository.

use sh7059::pins::{Pin, Pwm};
use sh7059::{Machine, Sh7059};

/// The two sums the capture interrupt adds the time high and the time low to, and the
/// value computed from them (all read once per task cycle and cleared).
const SUMS: [u32; 2] = [0xFFFE_B918, 0xFFFE_B91C];
const RESULT: u32 = 0xFFFE_B914;

fn read32(m: &Machine, a: u32) -> u32 {
    u32::from_be_bytes([0, 1, 2, 3].map(|k| m.chip.peek(a + k)))
}

fn run_with(flash: &[u8], pwm: Option<(f64, f64)>) -> (u64, [u32; 2], f32) {
    let mut chip = Sh7059::new(flash).unwrap();
    board::wire_status(&mut chip);
    for (c, v) in engine::sensors::Sensors::ignition_on().codes() {
        chip.adc.input[c] = v;
    }
    if let Some((hz, duty)) = pwm {
        chip.set_stimulus(Box::new(Pwm::new(
            Pin::Tio(3, 0),
            "pwm",
            hz,
            duty,
            engine::wheel::CYCLES_PER_S,
            0,
        )));
    }
    let mut m = Machine::new(chip, true);
    let mut most = [0u32; 2];
    // Five seconds of ECU time in 1 ms steps; the sums are cleared each task cycle, so
    // keep the largest seen.
    for _ in 0..5000 {
        m.run(80_000);
        for (k, &a) in SUMS.iter().enumerate() {
            most[k] = most[k].max(read32(&m, a));
        }
    }
    let r = f32::from_bits(read32(&m, RESULT));
    (m.chip.atu.captures, most, r)
}

#[test]
fn the_tio3a_option() {
    let parse = |v: &str| {
        let args: Vec<String> = ["obd", "--flash", "a.bin", "--tio3a", v, "0100"]
            .map(String::from)
            .to_vec();
        sh705x::parse(&args)
    };
    match parse("100:25").unwrap() {
        sh705x::Command::Obd(o, _) => assert_eq!(o.tio3a, Some((100, 25))),
        other => panic!("{other:?}"),
    }
    assert!(parse("100:25%").is_ok());
    for bad in ["0:25", "100:101", "100", "x:5"] {
        assert!(parse(bad).is_err(), "{bad}");
    }
}

#[test]
fn the_firmware_measures_a_pwm_on_tio3a() {
    let Ok(path) = std::env::var("SH705X_FLASH") else {
        eprintln!("SKIPPED (needs a local dump) {}:{}", file!(), line!());
        return;
    };
    let flash = std::fs::read(path).unwrap();
    let (n0, s0, r0) = run_with(&flash, None);
    let (n1, s1, r1) = run_with(&flash, Some((100.0, 0.25)));
    let (n2, s2, r2) = run_with(&flash, Some((100.0, 0.75)));
    eprintln!("none: {n0} captures, sums {s0:?}, result {r0}");
    eprintln!("25 %: {n1} captures, sums {s1:?}, result {r1}");
    eprintln!("75 %: {n2} captures, sums {s2:?}, result {r2}");
    assert_eq!(
        (n0, s0, r0),
        (0, [0, 0], 0.0),
        "no signal, nothing measured"
    );
    assert!(n1 > 0 && n2 > 0, "TIOR3A takes both edges");
    // 100 Hz: 80 000 TCNT3 counts a period; the first sum is the time high.
    assert_eq!(s1, [20_000, 80_000]);
    assert_eq!(s2, [60_000, 80_000]);
    // The firmware's result is the duty in percent.
    assert!((r1 - 25.0).abs() < 0.01, "{r1}");
    assert!((r2 - 75.0).abs() < 0.01, "{r2}");
}
