//! A synthetic firmware: a small SH-2E program written for this test, so the whole chip
//! (CPU, vectors, interrupt controller, timers, DMA, A/D, CAN, SCI, ATU-II captures on
//! channels 0 and 3) is exercised in CI without a real dump. Each check writes its result
//! to a byte of RAM (1 = passed); the test reads them back. The program itself is in
//! `common/synthetic_program.rs`.

#[path = "common/synthetic_program.rs"]
mod synthetic_program;
use synthetic_program::*;

#[test]
fn the_synthetic_firmware_passes_every_check() {
    let mut m = machine();
    m.run(3_000_000);
    let failed = failed(&m);
    assert!(
        failed.is_empty(),
        "failed: {failed:?}; ticks {}",
        m.chip.peek(TICKS + 3)
    );
    // The frame went out on the bus as the mailbox held it.
    let sent: Vec<_> = m.chip.hcan.ch[0].outbox.iter().map(|&(_, f)| f).collect();
    assert_eq!(sent.len(), 1, "{sent:?}");
    let f = sent[0];
    assert_eq!((f.id, f.extended, f.remote), (CAN_ID, false, false));
    assert_eq!(&f.data[..f.dlc as usize], &CAN_DATA);
    assert_eq!(m.chip.sci.ch[3].sent, [SCI_TX]);
    assert_eq!(m.chip.atu.captures, 4);
}
