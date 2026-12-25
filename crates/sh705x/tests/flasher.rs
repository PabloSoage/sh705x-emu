//! A flashing tool against `sh705x sm3`: through the J2534 library, over TCP, it stops
//! the ECU in its own boot loader, loads a program into the RAM, runs it, and the
//! program erases a flash block and writes a page. The result must be in the file
//! `--flash-out` names, and the original must stay as it was.
//!
//! Set SH705X_FLASH and SH705X_EEPROM to the paths of an Astra J (A17DTJ) dump to run
//! it; dumps never enter this repository. The boot loader is the one in the dump.

use bridge::link::{PIN_GROUND, PIN_OFF};
use sh705x_j2534::device::{CAN, CAN_29BIT_ID, Device, Filter, Msg, PASS_FILTER};
use std::io::{BufRead, BufReader};
use std::process::{Child, Command, Stdio};
use std::time::{Duration, Instant};

/// Identifiers of the boot loader's mailboxes, both of 29 bits.
const TO_ECU: u32 = 0x000F_FFFE;
const FROM_ECU: u32 = 0x0000_0021;
/// First byte of every frame once the loader listens.
const NODE: u8 = 0x7A;
/// Where the program goes, and the block and page it changes.
const PROGRAM: u32 = 0xFFFF_2000;
const BLOCK: u8 = 14;
const PAGE: u32 = 0x10_0000;

/// Kills the server when the test ends, however it ends.
struct Server(Child);

impl Drop for Server {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

/// SH-2E code with a literal pool at its end.
#[derive(Default)]
struct Code {
    words: Vec<u16>,
    literals: Vec<(usize, u32)>,
}

impl Code {
    fn op(&mut self, w: &[u16]) {
        self.words.extend(w);
    }
    /// `MOV.L #value,Rn` through the pool.
    fn load(&mut self, n: u16, value: u32) {
        self.literals.push((self.words.len(), value));
        self.words.push(0xD000 | n << 8);
    }
    /// `MOV.B R0,@(at,R8)` with R0 = `v`: a flash controller register.
    fn register(&mut self, at: u16, v: u8) {
        self.op(&[0xE000 | u16::from(v), 0x8080 | at]);
    }
    /// `JSR` to an address, through R1.
    fn call(&mut self, to: u32) {
        self.load(1, to);
        self.op(&[0x410B, 0x0009]);
    }
    fn bytes(mut self) -> Vec<u8> {
        if self.words.len() % 2 == 1 {
            self.words.push(0x0009);
        }
        for (at, v) in std::mem::take(&mut self.literals) {
            let here = (2 * at + 4) & !3;
            self.words[at] |= ((2 * self.words.len() - here) / 4) as u16;
            self.words.extend([(v >> 16) as u16, v as u16]);
        }
        self.words.iter().flat_map(|w| w.to_be_bytes()).collect()
    }
}

/// Erases [`BLOCK`], programs [`PAGE`] with the 128 bytes at `data`, sends the two
/// results OR-ed in one frame of the boot loader, and goes on feeding the watchdog.
fn program(data: u32) -> Vec<u8> {
    let mut c = Code::default();
    c.load(8, 0xFFFF_E800);
    c.op(&[0xE900]); // MOV #0,R9: the errors so far
    for erase in [true, false] {
        c.register(1, u8::from(!erase)); // FPCS
        c.register(2, u8::from(erase)); // FECS
        c.register(6, 0); // FTDAR: H'FFFE8000
        c.register(4, 0xA5); // FKEY
        c.register(0, 1); // FCCS.SCO
        c.register(4, 0);
        c.load(4, 8000); // 80 MHz
        c.op(&[0xE500]);
        c.call(0xFFFE_8020);
        c.op(&[0x290B]); // OR R0,R9
        c.register(4, 0x5A);
        if erase {
            c.op(&[0xE400 | u16::from(BLOCK)]);
        } else {
            c.load(4, data);
            c.load(5, PAGE);
        }
        c.call(0xFFFE_8010);
        c.op(&[0x290B]);
        c.register(4, 0);
    }
    c.load(6, data - 4);
    c.op(&[0x2690]); // MOV.B R9,@R6
    c.op(&[0xE440, 0xE501]);
    c.call(0x04B8); // the boot loader's send: R4 = command, R5 = bytes, R6 = data
    let top = c.words.len();
    c.call(0x0484); // the boot loader's watchdog service
    let back = top as i32 - (c.words.len() as i32 + 2);
    c.op(&[0xA000 | (back as u16 & 0xFFF), 0x0009]);
    c.bytes()
}

struct Tool {
    dev: Device,
    ch: u32,
}

impl Tool {
    fn send(&self, data: &[u8]) {
        let mut d = TO_ECU.to_be_bytes().to_vec();
        d.extend(data);
        d.resize(12, 0);
        let m = Msg {
            protocol: CAN,
            tx_flags: CAN_29BIT_ID,
            data: d,
            ..Msg::default()
        };
        self.dev.write(self.ch, &m).unwrap();
    }

    /// The next frame from the boot loader, without its identifier and first byte.
    fn heard(&self, wait: u64) -> Option<Vec<u8>> {
        let (got, _) = self.dev.read(self.ch, 1, Duration::from_millis(wait));
        let m = got.into_iter().next()?;
        assert_eq!(m.data[..5], [0, 0, 0, FROM_ECU as u8, NODE]);
        assert_ne!(m.rx_status & CAN_29BIT_ID, 0, "a 29-bit identifier");
        Some(m.data[5..].to_vec())
    }

    fn ask(&self, data: &[u8]) -> Vec<u8> {
        let mut d = vec![NODE];
        d.extend(data);
        self.send(&d);
        self.heard(2000).expect("an answer")
    }

    fn point(&self, at: u32) {
        let mut d = vec![0x9C];
        d.extend(at.to_be_bytes());
        assert_eq!(self.ask(&d)[..5], d[..]);
    }
}

#[test]
fn a_tool_flashes_the_emulated_ecu_through_its_own_boot_loader() {
    let (Ok(flash), Ok(eeprom)) = (
        std::env::var("SH705X_FLASH"),
        std::env::var("SH705X_EEPROM"),
    ) else {
        eprintln!("SKIPPED (needs a local dump) {}:{}", file!(), line!());
        return;
    };
    let before = std::fs::read(&flash).unwrap();
    let dir = std::env::temp_dir().join(format!("sh705x-flasher-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let out = dir.join("flashed.bin");
    let port = std::net::TcpListener::bind("127.0.0.1:0")
        .and_then(|l| l.local_addr())
        .unwrap()
        .port()
        .to_string();
    let mut child = Command::new(env!("CARGO_BIN_EXE_sh705x"))
        .args(["sm3", "--flash", &flash, "--eeprom", &eeprom])
        .args(["--bind", "127.0.0.1", "--port", &port, "--flash-out"])
        .arg(&out)
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let mut said = BufReader::new(child.stderr.take().unwrap()).lines();
    let _server = Server(child);
    let first = said.next().unwrap().unwrap();
    assert!(first.contains("emulated SM3"), "{first}");
    std::thread::spawn(move || said.map_while(Result::ok).for_each(|l| eprintln!("{l}")));

    let dev = Device::open(&format!("127.0.0.1:{port}"), None).unwrap();
    let ch = dev.connect(CAN, CAN_29BIT_ID, 500_000).unwrap();
    let only = |id: u32| id.to_be_bytes().to_vec();
    dev.start_filter(
        ch,
        Filter {
            kind: PASS_FILTER,
            mask: only(0x1FFF_FFFF),
            pattern: only(FROM_ECU),
            flow: vec![],
            tx_flags: CAN_29BIT_ID,
        },
    )
    .unwrap();
    let tool = Tool { dev, ch };

    // The ECU runs its application. The tool repeats the request, the bench switches the
    // ECU off and on, and the boot loader answers a query.
    let start = Instant::now();
    let answer = loop {
        assert!(start.elapsed() < Duration::from_secs(20), "no boot loader");
        for _ in 0..5 {
            tool.send(&[0xFF, 0x86]);
            std::thread::sleep(Duration::from_millis(5));
        }
        tool.send(&[NODE, 0x88]);
        if let Some(a) = tool.heard(30) {
            break a;
        }
    };
    assert_eq!(answer[0], 0x8E, "the query's answer, 6 bytes");
    while tool.heard(100).is_some() {}

    // Load, check with the loader's own sum, run.
    let page: Vec<u8> = (0..128u32).map(|k| (k * 7 + 3) as u8).collect();
    let size = program(PROGRAM).len();
    let data = PROGRAM + (size as u32).next_multiple_of(4) + 4;
    let mut image = program(data);
    image.resize((data - PROGRAM) as usize, 0);
    image.extend(&page);
    tool.point(PROGRAM);
    for c in image.chunks(6) {
        let mut d = vec![NODE, 0xA8 + c.len() as u8];
        d.extend(c);
        tool.send(&d);
    }
    tool.point(PROGRAM);
    let mut d = vec![0xB4];
    d.extend((PROGRAM + image.len() as u32).to_be_bytes());
    let sum = image.iter().fold(0u32, |s, &b| {
        let s = s + u32::from(b);
        (s + (s >> 8)) & 0xFF
    });
    assert_eq!(tool.ask(&d)[..2], [0xB1, sum as u8], "the program arrived");
    tool.point(PROGRAM);
    assert_eq!(
        tool.ask(&[0xA0])[..2],
        [0x41, 0x00],
        "no error from the chip"
    );

    // Kept a second later, in the new file only.
    let start = Instant::now();
    while !out.exists() {
        assert!(start.elapsed() < Duration::from_secs(10), "nothing kept");
        std::thread::sleep(Duration::from_millis(50));
    }
    let after = std::fs::read(&out).unwrap();
    let mut want = before.clone();
    want[0x10_0000..0x14_0000].fill(0xFF);
    want[PAGE as usize..PAGE as usize + 128].copy_from_slice(&page);
    assert!(after == want, "one block erased, one page written");
    assert!(std::fs::read(&flash).unwrap() == before, "original intact");

    // The bench cable's way: pin 15 let go switches the ECU off, grounded switches it on.
    tool.dev.pin(15, PIN_OFF).unwrap();
    while tool.heard(100).is_some() {}
    tool.send(&[NODE, 0x88]);
    assert_eq!(tool.heard(300), None, "off");
    tool.dev.pin(15, PIN_GROUND).unwrap();
    let start = Instant::now();
    loop {
        assert!(start.elapsed() < Duration::from_secs(10), "no boot loader");
        tool.send(&[0xFF, 0x86]);
        tool.send(&[NODE, 0x88]);
        if tool.heard(20).is_some() {
            break;
        }
    }
    std::fs::remove_dir_all(&dir).unwrap();
}
