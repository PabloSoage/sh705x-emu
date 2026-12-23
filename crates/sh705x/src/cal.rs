//! What an ASAP2 file (`.a2l`) gives the command line: variables by name while the ECU
//! runs (`boot --a2l --show`), two images compared object by object (`caldiff`), and a
//! search of what the file names (`a2l`).

use crate::{EcuOptions, power_on, read};
use session::a2l::{self, Characteristic, Description, Kind, Measurement};
use std::fmt::Write as _;
use std::path::PathBuf;

/// Measurements or objects `--show` asks for, per pattern: an exact name, or every name
/// containing the text (any case).
const SHOWN_PER_PATTERN: usize = 40;

/// Options of `boot`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BootOptions {
    /// The ECU; it runs `ecu.boot` instructions.
    pub ecu: EcuOptions,
    /// The ASAP2 file the variables are named in.
    pub a2l: Option<PathBuf>,
    /// Variables to show: names, or text in them.
    pub show: Vec<String>,
    /// Instructions between two lines of values; 0 shows them only at the end.
    pub sample: u64,
}

/// Options of `caldiff`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CaldiffOptions {
    /// The ASAP2 file of the first image.
    pub a2l: PathBuf,
    /// The second image's, when it is another release (objects matched by name).
    pub a2l_b: Option<PathBuf>,
    /// The first image.
    pub a: PathBuf,
    /// The second.
    pub b: PathBuf,
    /// Objects to print in full, values and axes: names, or text in them.
    pub show: Vec<String>,
}

/// Options of `a2l`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct A2lOptions {
    /// The file.
    pub a2l: PathBuf,
    /// Text to look for in names and descriptions; none lists counts only.
    pub show: Vec<String>,
    /// A flash image to print the calibration objects' values from.
    pub flash: Option<PathBuf>,
}

pub(crate) fn load(path: &PathBuf) -> Result<Description, String> {
    let bytes = read(path)?;
    // ASAP2 files are often Latin-1: read what is not UTF-8 byte by byte.
    let text = match String::from_utf8(bytes) {
        Ok(t) => t,
        Err(e) => e.into_bytes().iter().map(|&b| b as char).collect(),
    };
    Ok(a2l::read(&text))
}

/// The names that `pats` pick among `names`: an exact match, or up to
/// [`SHOWN_PER_PATTERN`] that contain the text, in any case.
fn pick<'a, T>(
    items: &'a [T],
    name: impl Fn(&T) -> &str,
    pats: &[String],
    what: &str,
) -> Result<Vec<&'a T>, String> {
    let mut out: Vec<&T> = Vec::new();
    for p in pats {
        if let Some(x) = items.iter().find(|x| name(x) == p) {
            out.push(x);
            continue;
        }
        let low = p.to_lowercase();
        let found: Vec<&T> = items
            .iter()
            .filter(|x| name(x).to_lowercase().contains(&low))
            .take(SHOWN_PER_PATTERN)
            .collect();
        if found.is_empty() {
            return Err(format!("--show {p:?}: no {what} matches"));
        }
        out.extend(found);
    }
    Ok(out)
}

fn number(v: f64) -> String {
    if v.is_nan() {
        "NaN".into()
    } else if v == v.trunc() && v.abs() < 1e9 {
        format!("{v}")
    } else {
        format!("{v:.4}")
    }
}

/// `boot`: boots the ECU and shows the variables asked for, every `sample` instructions
/// and at the end.
pub fn boot(o: &BootOptions) -> Result<String, String> {
    let shown: Vec<Measurement> = match &o.a2l {
        Some(p) => {
            let d = load(p)?;
            pick(&d.measurements, |m| m.name.as_str(), &o.show, "measurement")?
                .into_iter()
                .cloned()
                .collect()
        }
        None if o.show.is_empty() => Vec::new(),
        None => return Err("--show needs --a2l <file>".into()),
    };
    let mut m = power_on(&o.ecu)?;
    let mut out = String::new();
    let ms = |m: &sh7059::Machine| m.cpu.cycles as f64 / (bridge::link::CYCLES_PER_US as f64 * 1e3);
    let values = |m: &sh7059::Machine| -> Vec<f64> {
        shown.iter().map(|v| v.value(&|a| m.chip.peek(a))).collect()
    };
    if o.sample > 0 && !shown.is_empty() {
        let _ = write!(out, "instructions\tms");
        for v in &shown {
            let _ = write!(out, "\t{}", v.name);
            if !v.unit.is_empty() {
                let _ = write!(out, " [{}]", v.unit);
            }
        }
        out.push('\n');
        let mut done = 0;
        while done < o.ecu.boot {
            let n = o.sample.min(o.ecu.boot - done);
            m.run(n);
            done += n;
            let _ = write!(out, "{}\t{:.3}", m.cpu.instructions, ms(&m));
            for v in values(&m) {
                let _ = write!(out, "\t{}", number(v));
            }
            out.push('\n');
        }
    } else {
        m.run(o.ecu.boot);
    }
    let _ = writeln!(
        out,
        "booted: {} instructions, {:.3} ms of ECU time; PC 0x{:08X}",
        m.cpu.instructions,
        ms(&m),
        m.cpu.pc
    );
    for (v, x) in shown.iter().zip(values(&m)) {
        let _ = writeln!(
            out,
            "{} = {} {}  (0x{:08X}, {:?})",
            v.name,
            number(x),
            v.unit,
            v.address,
            v.datatype
        );
    }
    Ok(out)
}

fn kind(k: Kind) -> &'static str {
    match k {
        Kind::Value => "value",
        Kind::Curve => "curve",
        Kind::Map => "map",
        Kind::Cuboid => "cuboid",
        Kind::Block => "block",
        Kind::Ascii => "ascii",
    }
}

/// Whether every byte of `c` is inside an image of `len` bytes.
fn inside(c: &Characteristic, len: usize) -> bool {
    c.ranges().iter().all(|&(_, end)| end as usize <= len)
}

/// Prints an object's values in both images: its axes, then its cells, `a>b` where they
/// differ.
fn full(out: &mut String, d: &a2l::Difference) {
    for (k, (p, q)) in d.a.axes.iter().zip(&d.b.axes).enumerate() {
        let axis = ["x", "y", "z"].get(k).copied().unwrap_or("axis");
        let cells: Vec<String> = p
            .iter()
            .zip(q)
            .map(|(x, y)| {
                if x == y {
                    number(*x)
                } else {
                    format!("{}>{}", number(*x), number(*y))
                }
            })
            .collect();
        let _ = writeln!(out, "    {axis}: {}", cells.join(" "));
    }
    let nx = d.a.axes.first().map_or(d.a.cells.len(), Vec::len).max(1);
    for (row, (ra, rb)) in d.a.cells.chunks(nx).zip(d.b.cells.chunks(nx)).enumerate() {
        let cells: Vec<String> = ra
            .iter()
            .zip(rb)
            .map(|(x, y)| {
                if x == y || (x.is_nan() && y.is_nan()) {
                    number(*x)
                } else {
                    format!("{}>{}", number(*x), number(*y))
                }
            })
            .collect();
        let label =
            d.a.axes
                .get(1)
                .and_then(|y| y.get(row))
                .map_or_else(|| format!("{row}"), |y| number(*y));
        let _ = writeln!(out, "    [{label}] {}", cells.join(" "));
    }
}

/// `caldiff`: the calibration objects that differ between two images.
pub fn caldiff(o: &CaldiffOptions) -> Result<String, String> {
    let desc_a = load(&o.a2l)?;
    let desc_b = match &o.a2l_b {
        Some(p) => load(p)?,
        None => desc_a.clone(),
    };
    let (img_a, img_b) = (read(&o.a)?, read(&o.b)?);
    // only objects inside both images
    let fit = |d: &Description, len: usize| Description {
        characteristics: d
            .characteristics
            .iter()
            .filter(|c| inside(c, len))
            .cloned()
            .collect(),
        ..Description::default()
    };
    let (fa, fb) = (fit(&desc_a, img_a.len()), fit(&desc_b, img_b.len()));
    let outside = desc_a.characteristics.len() - fa.characteristics.len();
    let diffs = a2l::compare(&fa, &|x| img_a[x as usize], &fb, &|x| img_b[x as usize]);
    let names_b: std::collections::BTreeSet<&str> =
        fb.characteristics.iter().map(|c| c.name.as_str()).collect();
    let compared = fa
        .characteristics
        .iter()
        .filter(|c| names_b.contains(c.name.as_str()))
        .count();
    let mut out = String::new();
    let _ = writeln!(
        out,
        "{}: {} objects; {} in both images, {} differ{}",
        o.a2l.display(),
        desc_a.characteristics.len(),
        compared,
        diffs.len(),
        if outside > 0 {
            format!(" ({outside} lie outside an image and are left out)")
        } else {
            String::new()
        }
    );
    let by_name: std::collections::BTreeMap<&str, &Characteristic> = fa
        .characteristics
        .iter()
        .map(|c| (c.name.as_str(), c))
        .collect();
    let shown: Vec<&a2l::Difference> = if o.show.is_empty() {
        diffs.iter().collect()
    } else {
        // asked for by name: the objects that differ among those
        let wanted = pick(&fa.characteristics, |c| c.name.as_str(), &o.show, "object")?;
        let wanted: std::collections::BTreeSet<&str> =
            wanted.iter().map(|c| c.name.as_str()).collect();
        let picked: Vec<&a2l::Difference> = diffs
            .iter()
            .filter(|d| wanted.contains(d.name.as_str()))
            .collect();
        for w in &wanted {
            if !picked.iter().any(|d| d.name == *w) {
                let _ = writeln!(out, "{w}: the same in both");
            }
        }
        picked
    };
    for d in shown {
        let c = by_name.get(d.name.as_str());
        let _ = writeln!(
            out,
            "{} ({} at 0x{:06X}): {} of {} cells differ, largest {}{}{}{}",
            d.name,
            c.map_or("?", |c| kind(c.kind)),
            c.map_or(0, |c| c.address),
            d.cells,
            d.a.cells.len(),
            if d.largest >= 0.0 { "+" } else { "" },
            number(d.largest),
            if d.unit.is_empty() {
                String::new()
            } else {
                format!(" {}", d.unit)
            },
            if d.axis_points > 0 {
                format!("; {} axis points differ", d.axis_points)
            } else {
                String::new()
            }
        );
        if !o.show.is_empty() {
            full(&mut out, d);
        }
    }
    Ok(out)
}

/// `a2l`: what the file holds, and the measurements and objects whose name or
/// description contains each text asked for.
pub fn a2l(o: &A2lOptions) -> Result<String, String> {
    let d = load(&o.a2l)?;
    let image = o.flash.as_ref().map(read).transpose()?;
    let mut out = String::new();
    let _ = writeln!(
        out,
        "{}: {} measurements, {} calibration objects, {} axis point objects",
        o.a2l.display(),
        d.measurements.len(),
        d.characteristics.len(),
        d.axis_objects.len()
    );
    for p in &o.show {
        let low = p.to_lowercase();
        let has = |n: &str, desc: &str| {
            n.to_lowercase().contains(&low) || desc.to_lowercase().contains(&low)
        };
        for m in d
            .measurements
            .iter()
            .filter(|m| has(&m.name, &m.description))
        {
            let _ = writeln!(
                out,
                "measurement {} at 0x{:08X} {:?} {} {}",
                m.name, m.address, m.datatype, m.unit, m.description
            );
        }
        for c in d
            .characteristics
            .iter()
            .filter(|c| has(&c.name, &c.description))
        {
            let axes: Vec<String> = c.axes.iter().map(|a| a.count.to_string()).collect();
            let _ = writeln!(
                out,
                "{} {} at 0x{:06X} {:?}{} {} {}",
                kind(c.kind),
                c.name,
                c.address,
                c.datatype,
                if axes.is_empty() {
                    String::new()
                } else {
                    format!(" {}", axes.join("x"))
                },
                c.unit,
                c.description
            );
            if let Some(img) = &image {
                if inside(c, img.len()) {
                    values(&mut out, &c.read(&|x| img[x as usize]));
                } else {
                    let _ = writeln!(out, "    (outside the image)");
                }
            }
        }
    }
    Ok(out)
}

/// Prints an object's values: its axes, then its cells, a row per point of the second
/// axis.
fn values(out: &mut String, v: &a2l::Values) {
    for (k, p) in v.axes.iter().enumerate() {
        let axis = ["x", "y", "z"].get(k).copied().unwrap_or("axis");
        let cells: Vec<String> = p.iter().map(|x| number(*x)).collect();
        let _ = writeln!(out, "    {axis}: {}", cells.join(" "));
    }
    let nx = v.axes.first().map_or(v.cells.len(), Vec::len).max(1);
    for (row, r) in v.cells.chunks(nx).enumerate() {
        let cells: Vec<String> = r.iter().map(|x| number(*x)).collect();
        let label = v
            .axes
            .get(1)
            .and_then(|y| y.get(row))
            .map_or_else(|| format!("{row}"), |y| number(*y));
        let _ = writeln!(out, "    [{label}] {}", cells.join(" "));
    }
}

/// Options of `flashmap`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FlashmapOptions {
    /// The ECU; it runs `ecu.boot` instructions with coverage on (0: no code marked).
    pub ecu: EcuOptions,
    /// The ASAP2 file whose calibration data to mark.
    pub a2l: Option<PathBuf>,
    /// Where to write the picture (PNG).
    pub out: PathBuf,
    /// Pixels per row.
    pub width: usize,
    /// Bytes per pixel.
    pub per: u32,
}

/// `flashmap`: a picture of the flash with the code executed, the A2L's calibration data
/// and the maps found, and how much of each.
pub fn flashmap(o: &FlashmapOptions) -> Result<String, String> {
    use session::flashmap::Class;
    let flash = read(&o.ecu.flash)?;
    let desc = o.a2l.as_ref().map(load).transpose()?;
    let executed = if o.ecu.boot > 0 {
        let mut plain = o.ecu.clone();
        plain.aot = None; // the interpreter sees every instruction
        let mut m = power_on(&plain)?;
        m.enable_coverage();
        m.run(o.ecu.boot);
        m.covered()
    } else {
        Vec::new()
    };
    let catalog = session::maps::catalog(&flash);
    let fm = session::flashmap::build(&flash, &executed, desc.as_ref(), &catalog, o.per, o.width);
    std::fs::write(&o.out, fm.png()).map_err(|e| format!("{}: {e}", o.out.display()))?;
    let mut out = String::new();
    let _ = writeln!(
        out,
        "{}: {}×{} pixels, {} bytes each, row {} bytes",
        o.out.display(),
        fm.width,
        fm.height(),
        fm.per,
        fm.width as u32 * fm.per
    );
    for c in Class::ALL {
        let n = fm.bytes[c as usize];
        let [r, g, b] = c.rgb();
        let _ = writeln!(
            out,
            "  #{r:02X}{g:02X}{b:02X} {:<48} {:>8} bytes {:>5.1} %",
            c.label(),
            n,
            100.0 * n as f64 / flash.len() as f64
        );
    }
    let _ = writeln!(
        out,
        "maps by descriptor: {}; their cells described by the A2L: {}{}",
        fm.maps.0,
        fm.maps.1,
        if desc.is_none() { " (no --a2l)" } else { "" }
    );
    if o.ecu.boot > 0 {
        let _ = writeln!(
            out,
            "code executed in {} instructions: {} instructions' addresses",
            o.ecu.boot,
            executed.len()
        );
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Command, parse};

    fn args(s: &str) -> Vec<String> {
        s.split_whitespace().map(String::from).collect()
    }

    #[test]
    fn the_a2l_commands_parse() {
        let Ok(Command::Boot(b)) = parse(&args(
            "boot --flash f.bin --a2l x.a2l --show n_eng --show rail --sample 1_000_000 \
             --pulse-train TIO4A@500:1500,800:1200",
        )) else {
            panic!("boot")
        };
        assert_eq!((b.show.len(), b.sample), (2, 1_000_000));
        assert_eq!(b.ecu.pulse_trains, ["TIO4A@500:1500,800:1200"]);
        assert!(
            parse(&args("boot --flash f.bin --show n")).is_err(),
            "--show needs --a2l"
        );
        assert!(parse(&args("obd --flash f.bin --pulse-train TIO9A@1:1 0100")).is_err());
        assert!(parse(&args("obd --flash f.bin --pulse-train TI0A@0:1 0100")).is_err());
        let Ok(Command::Caldiff(c)) = parse(&args(
            "caldiff --a2l x.a2l a.bin b.bin --a2l-b y.a2l --show K",
        )) else {
            panic!("caldiff")
        };
        assert_eq!(
            (c.a.to_str(), c.b.to_str(), c.show.len()),
            (Some("a.bin"), Some("b.bin"), 1)
        );
        assert!(parse(&args("caldiff --a2l x.a2l a.bin")).is_err());
        let Ok(Command::A2l(o)) = parse(&args("a2l --a2l x.a2l --show K f.bin")) else {
            panic!("a2l")
        };
        assert_eq!(o.flash.as_deref().and_then(|p| p.to_str()), Some("f.bin"));
        assert!(parse(&args("a2l --a2l x.a2l f.bin g.bin")).is_err());
        assert!(matches!(
            parse(&args("flashmap --flash f.bin --out m.png --boot 0")),
            Ok(Command::Flashmap(FlashmapOptions {
                width: 512,
                per: 16,
                ..
            }))
        ));
        assert!(
            parse(&args("flashmap --flash f.bin")).is_err(),
            "needs --out"
        );
    }

    #[test]
    fn caldiff_names_what_changed() {
        let dir = std::env::temp_dir().join(format!("sh705x-caldiff-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let a2l = dir.join("x.a2l");
        std::fs::write(
            &a2l,
            "/begin RECORD_LAYOUT R FNC_VALUES 1 UBYTE ROW_DIR DIRECT /end RECORD_LAYOUT
             /begin CHARACTERISTIC K \"\" VALUE 0x10 R 0 NO_COMPU_METHOD 0 255 /end CHARACTERISTIC
             /begin CHARACTERISTIC B \"\" VAL_BLK 0x20 R 0 NO_COMPU_METHOD 0 255 NUMBER 4 /end CHARACTERISTIC
             /begin CHARACTERISTIC Far \"\" VALUE 0x900 R 0 NO_COMPU_METHOD 0 255 /end CHARACTERISTIC",
        )
        .unwrap();
        let (a, b) = (dir.join("a.bin"), dir.join("b.bin"));
        let mut img = vec![0u8; 0x40];
        std::fs::write(&a, &img).unwrap();
        img[0x22] = 7;
        std::fs::write(&b, &img).unwrap();
        let o = CaldiffOptions {
            a2l,
            a2l_b: None,
            a,
            b,
            show: vec!["B".into()],
        };
        let t = caldiff(&o).unwrap();
        assert!(
            t.contains("3 objects; 2 in both images, 1 differ (1 lie outside"),
            "{t}"
        );
        assert!(
            t.contains("B (block at 0x000020): 1 of 4 cells differ, largest +7"),
            "{t}"
        );
        assert!(t.contains("[0] 0 0 0>7 0"), "{t}");
        let _ = std::fs::remove_dir_all(dir);
    }
}
