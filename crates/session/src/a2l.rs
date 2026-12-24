//! An ASAP2 file (`.a2l`) read for its values, not only its names: each RAM variable
//! (`MEASUREMENT`) with its data type and conversion, so it can be shown by name while the
//! ECU runs; and each calibration object (`CHARACTERISTIC`: a value, a curve, a map, a
//! block) with where its cells and its axes are, so two images can be compared object by
//! object ([`compare`]).
//!
//! What is read: `MOD_COMMON`'s byte order; `COMPU_METHOD`s `IDENTICAL`, `LINEAR`,
//! `RAT_FUNC` and `TAB_INTP`/`TAB_NOINTP` (through `COMPU_TAB`; a verbal table shows the raw
//! value); `RECORD_LAYOUT`s with `FNC_VALUES`, `AXIS_PTS_X/Y` and their positions (stored in
//! position order, without alignment); `AXIS_DESCR`s `STD_AXIS` (points in the object's
//! own record, or only an index when its layout has none), `COM_AXIS` (an `AXIS_PTS`
//! object), `FIX_AXIS` (`FIX_AXIS_PAR`, `FIX_AXIS_PAR_DIST`, `FIX_AXIS_PAR_LIST`). Arrays of
//! measurements are read as their first element. Anything else is skipped.

use std::collections::BTreeMap;

/// A token: a word or a quoted string.
#[derive(Clone, Debug, PartialEq)]
struct Tok {
    text: String,
    quoted: bool,
}

/// The tokens of an ASAP2 file, with `/* */` and `//` comments left out; in a quoted
/// string `\x` and `""` stand for the character.
fn tokens(text: &str) -> Vec<Tok> {
    let mut out = Vec::new();
    let mut it = text.chars().peekable();
    while let Some(c) = it.next() {
        match c {
            '/' if it.peek() == Some(&'*') => {
                it.next();
                let mut prev = ' ';
                for c in it.by_ref() {
                    if prev == '*' && c == '/' {
                        break;
                    }
                    prev = c;
                }
            }
            '/' if it.peek() == Some(&'/') => {
                for c in it.by_ref() {
                    if c == '\n' {
                        break;
                    }
                }
            }
            '"' => {
                let mut s = String::new();
                while let Some(c) = it.next() {
                    match c {
                        '\\' => {
                            if let Some(n) = it.next() {
                                s.push(n);
                            }
                        }
                        '"' if it.peek() == Some(&'"') => {
                            it.next();
                            s.push('"');
                        }
                        '"' => break,
                        _ => s.push(c),
                    }
                }
                out.push(Tok {
                    text: s,
                    quoted: true,
                });
            }
            c if c.is_whitespace() => {}
            c => {
                let mut s = String::from(c);
                while let Some(&n) = it.peek() {
                    if n.is_whitespace() || n == '"' {
                        break;
                    }
                    s.push(n);
                    it.next();
                }
                out.push(Tok {
                    text: s,
                    quoted: false,
                });
            }
        }
    }
    out
}

/// A `/begin KIND ... /end KIND` block: its words (nested blocks left out) and the blocks
/// inside it.
#[derive(Clone, Debug, Default)]
struct Block {
    kind: String,
    words: Vec<String>,
    children: Vec<Block>,
}

impl Block {
    /// The word after `key` among the block's own words.
    fn after(&self, key: &str) -> Option<&str> {
        self.words_after(key, 1).map(|w| w[0].as_str())
    }

    /// The `n` words after `key`.
    fn words_after(&self, key: &str, n: usize) -> Option<&[String]> {
        let k = self.words.iter().position(|w| w == key)?;
        self.words.get(k + 1..k + 1 + n)
    }

    /// Every block of this kind, at any depth.
    fn all<'a>(&'a self, kind: &str, out: &mut Vec<&'a Block>) {
        for c in &self.children {
            if c.kind == kind {
                out.push(c);
            }
            c.all(kind, out);
        }
    }
}

/// The tree of blocks; the file itself is the root, of no kind.
fn tree(t: &[Tok]) -> Block {
    fn block(t: &[Tok], i: &mut usize, kind: &str) -> Block {
        let mut b = Block {
            kind: kind.into(),
            ..Block::default()
        };
        while *i < t.len() {
            let w = &t[*i];
            if !w.quoted && w.text == "/begin" {
                let k = t.get(*i + 1).map_or("", |k| k.text.as_str()).to_string();
                *i += 2;
                b.children.push(block(t, i, &k));
            } else if !w.quoted && w.text == "/end" {
                *i += 2; // "/end KIND"
                return b;
            } else {
                b.words.push(w.text.clone());
                *i += 1;
            }
        }
        b
    }
    let mut i = 0;
    let mut root = Block::default();
    while i < t.len() {
        let before = i;
        let b = block(t, &mut i, "");
        root.words.extend(b.words);
        root.children.extend(b.children);
        if i == before {
            break;
        }
    }
    root
}

fn number(s: &str) -> Option<f64> {
    match s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        Some(h) => u64::from_str_radix(h, 16).ok().map(|v| v as f64),
        None => s.parse().ok(),
    }
}

fn address(s: &str) -> Option<u32> {
    match s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        Some(h) => u32::from_str_radix(h, 16).ok(),
        None => s.parse().ok(),
    }
}

/// How a value is stored.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Datatype {
    /// `UBYTE`.
    U8,
    /// `SBYTE`.
    I8,
    /// `UWORD`.
    U16,
    /// `SWORD`.
    I16,
    /// `ULONG`.
    U32,
    /// `SLONG`.
    I32,
    /// `A_UINT64`.
    U64,
    /// `A_INT64`.
    I64,
    /// `FLOAT32_IEEE`.
    F32,
    /// `FLOAT64_IEEE`.
    F64,
}

impl Datatype {
    /// The type an ASAP2 keyword names.
    pub fn parse(s: &str) -> Option<Self> {
        Some(match s {
            "UBYTE" => Self::U8,
            "SBYTE" => Self::I8,
            "UWORD" => Self::U16,
            "SWORD" => Self::I16,
            "ULONG" => Self::U32,
            "SLONG" => Self::I32,
            "A_UINT64" => Self::U64,
            "A_INT64" => Self::I64,
            "FLOAT32_IEEE" => Self::F32,
            "FLOAT64_IEEE" => Self::F64,
            _ => return None,
        })
    }

    /// Bytes of one value.
    pub fn bytes(self) -> u32 {
        match self {
            Self::U8 | Self::I8 => 1,
            Self::U16 | Self::I16 => 2,
            Self::U32 | Self::I32 | Self::F32 => 4,
            Self::U64 | Self::I64 | Self::F64 => 8,
        }
    }

    /// The raw value at `at`, most significant byte first if `big`.
    pub fn read(self, read: &dyn Fn(u32) -> u8, at: u32, big: bool) -> f64 {
        let n = self.bytes();
        let mut v = 0u64;
        for k in 0..n {
            let b = read(at.wrapping_add(if big { k } else { n - 1 - k }));
            v = v << 8 | b as u64;
        }
        match self {
            Self::U8 | Self::U16 | Self::U32 | Self::U64 => v as f64,
            Self::I8 => v as u8 as i8 as f64,
            Self::I16 => v as u16 as i16 as f64,
            Self::I32 => v as u32 as i32 as f64,
            Self::I64 => v as i64 as f64,
            Self::F32 => f32::from_bits(v as u32) as f64,
            Self::F64 => f64::from_bits(v),
        }
    }

    /// The bytes that store `raw`, most significant first if `big`: rounded to an integer
    /// for the integer types, and an error if it does not fit.
    pub fn encode(self, raw: f64, big: bool) -> Result<Vec<u8>, String> {
        if !raw.is_finite() {
            return Err("not a number".into());
        }
        let int = |lo: f64, hi: f64| -> Result<u64, String> {
            let r = raw.round();
            if r < lo || r > hi {
                Err(format!("raw {r} is out of {lo}..{hi}"))
            } else {
                Ok(r as i64 as u64)
            }
        };
        let v: u64 = match self {
            Self::U8 => int(0.0, 255.0)?,
            Self::I8 => int(-128.0, 127.0)? & 0xFF,
            Self::U16 => int(0.0, 65535.0)?,
            Self::I16 => int(-32768.0, 32767.0)? & 0xFFFF,
            Self::U32 => int(0.0, 4294967295.0)?,
            Self::I32 => int(-2147483648.0, 2147483647.0)? & 0xFFFF_FFFF,
            Self::U64 => int(0.0, 1.8e19)?,
            Self::I64 => int(-9.2e18, 9.2e18)?,
            Self::F32 => (raw as f32).to_bits() as u64,
            Self::F64 => raw.to_bits(),
        };
        let n = self.bytes() as usize;
        let be: Vec<u8> = (0..n).map(|k| (v >> (8 * (n - 1 - k))) as u8).collect();
        Ok(if big {
            be
        } else {
            be.into_iter().rev().collect()
        })
    }
}

/// How a raw value becomes a physical one.
#[derive(Clone, Debug, PartialEq)]
pub enum Conversion {
    /// The same.
    Identity,
    /// `a × raw + b`.
    Linear {
        /// Factor.
        a: f64,
        /// Offset.
        b: f64,
    },
    /// `raw = (a·p² + b·p + c) / (d·p² + e·p + f)`, solved for `p` when it is linear in it
    /// (a = d = 0, the usual case); otherwise not a number.
    Rational([f64; 6]),
    /// A table of (raw, physical) points, interpolated between them or not.
    Table {
        /// The points, by raw value.
        points: Vec<(f64, f64)>,
        /// Interpolated (`TAB_INTP`).
        interpolate: bool,
    },
}

impl Conversion {
    /// The physical value of `raw`.
    pub fn physical(&self, raw: f64) -> f64 {
        match self {
            Self::Identity => raw,
            Self::Linear { a, b } => a * raw + b,
            Self::Rational([a, b, c, d, e, f]) => {
                if *a == 0.0 && *d == 0.0 {
                    // raw (e p + f) = b p + c
                    (c - raw * f) / (raw * e - b)
                } else {
                    f64::NAN
                }
            }
            Self::Table {
                points,
                interpolate,
            } => {
                let Some(first) = points.first() else {
                    return raw;
                };
                if raw <= first.0 {
                    return first.1;
                }
                for w in points.windows(2) {
                    let ((x0, y0), (x1, y1)) = (w[0], w[1]);
                    if raw <= x1 {
                        return if !interpolate {
                            if raw - x0 < x1 - raw { y0 } else { y1 }
                        } else if x1 == x0 {
                            y0
                        } else {
                            y0 + (y1 - y0) * (raw - x0) / (x1 - x0)
                        };
                    }
                }
                points.last().map_or(raw, |p| p.1)
            }
        }
    }

    /// The raw value that gives `physical`: the inverse of [`Conversion::physical`] (for a
    /// table, interpolated back between its points; NaN outside them or where it has none).
    pub fn raw(&self, physical: f64) -> f64 {
        match self {
            Self::Identity => physical,
            Self::Linear { a, b } => {
                if *a == 0.0 {
                    f64::NAN
                } else {
                    (physical - b) / a
                }
            }
            Self::Rational([a, b, c, d, e, f]) => {
                if *a == 0.0 && *d == 0.0 {
                    let den = e * physical + f;
                    if den == 0.0 {
                        f64::NAN
                    } else {
                        (b * physical + c) / den
                    }
                } else {
                    f64::NAN
                }
            }
            Self::Table { points, .. } => {
                for w in points.windows(2) {
                    let ((x0, y0), (x1, y1)) = (w[0], w[1]);
                    let (lo, hi) = if y0 <= y1 { (y0, y1) } else { (y1, y0) };
                    if (lo..=hi).contains(&physical) {
                        return if y1 == y0 {
                            x0
                        } else {
                            x0 + (x1 - x0) * (physical - y0) / (y1 - y0)
                        };
                    }
                }
                points
                    .iter()
                    .find(|p| p.1 == physical)
                    .map_or(f64::NAN, |p| p.0)
            }
        }
    }
}

/// A RAM variable.
#[derive(Clone, Debug, PartialEq)]
pub struct Measurement {
    /// Its name.
    pub name: String,
    /// What it is, if said.
    pub description: String,
    /// Where it is.
    pub address: u32,
    /// How it is stored.
    pub datatype: Datatype,
    /// How its raw value becomes a physical one.
    pub conversion: Conversion,
    /// Its unit.
    pub unit: String,
    /// Most significant byte first.
    pub big_endian: bool,
}

impl Measurement {
    /// Its physical value, reading memory with `read`.
    pub fn value(&self, read: &dyn Fn(u32) -> u8) -> f64 {
        self.conversion
            .physical(self.datatype.read(read, self.address, self.big_endian))
    }
}

/// What a calibration object is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// One value.
    Value,
    /// Values along one axis.
    Curve,
    /// Values over two axes.
    Map,
    /// Values over three axes or more.
    Cuboid,
    /// A block of values without axes.
    Block,
    /// Text.
    Ascii,
}

/// Where an axis's points are.
#[derive(Clone, Debug, PartialEq)]
pub enum Points {
    /// Stored at an address.
    Stored {
        /// Where the first one is.
        address: u32,
        /// How each is stored.
        datatype: Datatype,
    },
    /// Fixed in the description.
    Fixed(Vec<f64>),
    /// Not known: the cell index stands in.
    Index,
}

/// One axis of a calibration object.
#[derive(Clone, Debug, PartialEq)]
pub struct Axis {
    /// Its points.
    pub count: usize,
    /// Where they are.
    pub points: Points,
    /// How a raw point becomes a physical one.
    pub conversion: Conversion,
    /// Its unit.
    pub unit: String,
}

/// A calibration object.
#[derive(Clone, Debug, PartialEq)]
pub struct Characteristic {
    /// Its name.
    pub name: String,
    /// What it is, if said.
    pub description: String,
    /// What kind of object.
    pub kind: Kind,
    /// Where its record starts.
    pub address: u32,
    /// Where its first value is (after any axis points in the same record).
    pub values_at: u32,
    /// How each value is stored.
    pub datatype: Datatype,
    /// How a raw value becomes a physical one.
    pub conversion: Conversion,
    /// Its unit.
    pub unit: String,
    /// Its axes, x first.
    pub axes: Vec<Axis>,
    /// Values stored column by column (x outer, `COLUMN_DIR`), else row by row.
    pub column_dir: bool,
    /// Values in a block, an ASCII string or an object without axes.
    pub count: usize,
    /// Most significant byte first.
    pub big_endian: bool,
}

/// An object's values as read from an image.
#[derive(Clone, Debug, PartialEq)]
pub struct Values {
    /// The axes' points, x first.
    pub axes: Vec<Vec<f64>>,
    /// The values, x inner: `v[y × nx + x]`.
    pub cells: Vec<f64>,
}

impl Characteristic {
    /// Cells in all.
    pub fn cells(&self) -> usize {
        if self.axes.is_empty() {
            self.count.max(1)
        } else {
            self.axes.iter().map(|a| a.count.max(1)).product()
        }
    }

    /// Bytes from its record's start to the end of its values.
    pub fn bytes(&self) -> u32 {
        self.values_at - self.address + self.cells() as u32 * self.datatype.bytes()
    }

    /// Every byte range it occupies, its axes' own objects included: (start, end).
    pub fn ranges(&self) -> Vec<(u32, u32)> {
        let mut out = vec![(self.address, self.address + self.bytes())];
        for a in &self.axes {
            if let Points::Stored { address, datatype } = a.points {
                let end = address + a.count as u32 * datatype.bytes();
                if address < self.address || address >= self.address + self.bytes() {
                    out.push((address, end));
                }
            }
        }
        out
    }

    /// Where the cell at `x` along the first axis and `y` along the second is stored, if
    /// there is such a cell.
    pub fn cell_address(&self, x: usize, y: usize) -> Option<u32> {
        let n = self.cells();
        let nx = self.axes.first().map_or(n, |a| a.count.max(1));
        let ny = self.axes.get(1).map_or(1, |a| a.count.max(1));
        if x >= nx || y >= ny || y * nx + x >= n {
            return None;
        }
        let s = if self.column_dir && self.axes.len() >= 2 {
            x * ny + y
        } else {
            y * nx + x
        };
        Some(self.values_at + s as u32 * self.datatype.bytes())
    }

    /// The bytes that store `physical` in one of its cells, and the value they give back
    /// (rounded to what the cell can hold).
    pub fn encode(&self, physical: f64) -> Result<(Vec<u8>, f64), String> {
        let raw = self.conversion.raw(physical);
        if !raw.is_finite() {
            return Err(format!(
                "{physical} has no raw value in {}'s conversion",
                self.name
            ));
        }
        let bytes = self.datatype.encode(raw, self.big_endian)?;
        let read = |a: u32| bytes[a as usize];
        let back = self
            .conversion
            .physical(self.datatype.read(&read, 0, self.big_endian));
        Ok((bytes, back))
    }

    /// Its values in the image `read` reads.
    pub fn read(&self, read: &dyn Fn(u32) -> u8) -> Values {
        let big = self.big_endian;
        let axes = self
            .axes
            .iter()
            .map(|a| match &a.points {
                Points::Stored { address, datatype } => (0..a.count as u32)
                    .map(|k| {
                        a.conversion.physical(datatype.read(
                            read,
                            address + k * datatype.bytes(),
                            big,
                        ))
                    })
                    .collect(),
                Points::Fixed(p) => p.clone(),
                Points::Index => (0..a.count).map(|k| k as f64).collect(),
            })
            .collect();
        let n = self.cells();
        let (nx, ny) = (
            self.axes.first().map_or(n, |a| a.count.max(1)),
            self.axes.get(1).map_or(1, |a| a.count.max(1)),
        );
        let size = self.datatype.bytes();
        let cells = (0..n)
            .map(|k| {
                // stored index of the cell at x = k % nx, y = k / nx (deeper axes outer)
                let (x, rest) = (k % nx, k / nx);
                let (y, z) = (rest % ny, rest / ny);
                let s = if self.column_dir && self.axes.len() >= 2 {
                    z * nx * ny + x * ny + y
                } else {
                    k
                };
                self.conversion.physical(self.datatype.read(
                    read,
                    self.values_at + s as u32 * size,
                    big,
                ))
            })
            .collect();
        Values { axes, cells }
    }
}

/// What an ASAP2 file describes, for values.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Description {
    /// RAM variables, in file order.
    pub measurements: Vec<Measurement>,
    /// Calibration objects, in file order.
    pub characteristics: Vec<Characteristic>,
    /// Axis point objects (`AXIS_PTS`) as byte ranges: (name, start, end).
    pub axis_objects: Vec<(String, u32, u32)>,
}

impl Description {
    /// The measurement of this name.
    pub fn measurement(&self, name: &str) -> Option<&Measurement> {
        self.measurements.iter().find(|m| m.name == name)
    }

    /// Every byte range the file says calibration data is at: (start, end, name).
    pub fn calibration_ranges(&self) -> Vec<(u32, u32, &str)> {
        let mut out: Vec<(u32, u32, &str)> = Vec::new();
        for c in &self.characteristics {
            out.push((c.address, c.address + c.bytes(), c.name.as_str()));
        }
        for (n, a, b) in &self.axis_objects {
            out.push((*a, *b, n.as_str()));
        }
        out.sort();
        out
    }
}

/// A record layout: what is stored, in position order.
#[derive(Clone, Debug, Default)]
struct Layout {
    /// (position, what, type): what is "FNC_VALUES", "AXIS_PTS_X", "AXIS_PTS_Y"...
    items: Vec<(u32, String, Datatype)>,
    column_dir: bool,
}

impl Layout {
    fn values(&self) -> Option<Datatype> {
        self.items.iter().find(|i| i.1 == "FNC_VALUES").map(|i| i.2)
    }
}

/// Reads what an ASAP2 file describes. Objects it cannot read are skipped.
pub fn read(text: &str) -> Description {
    let root = tree(&tokens(text));
    let find = |kind: &str| {
        let mut v = Vec::new();
        root.all(kind, &mut v);
        v
    };
    let big = find("MOD_COMMON")
        .first()
        .and_then(|b| b.after("BYTE_ORDER"))
        .is_none_or(|o| o != "MSB_LAST");
    // conversion tables: name -> (points, interpolate)
    let mut tables: BTreeMap<String, (Vec<(f64, f64)>, bool)> = BTreeMap::new();
    for b in find("COMPU_TAB") {
        // COMPU_TAB name "desc" kind n raw phys ...
        let w = &b.words;
        if w.len() < 4 {
            continue;
        }
        let n: usize = w[3].parse().unwrap_or(0);
        let mut pts: Vec<(f64, f64)> = (0..n)
            .filter_map(|k| Some((number(w.get(4 + 2 * k)?)?, number(w.get(5 + 2 * k)?)?)))
            .collect();
        pts.sort_by(|a, b| a.0.total_cmp(&b.0));
        tables.insert(w[0].clone(), (pts, w[2] == "TAB_INTP"));
    }
    // conversions: name -> (conversion, unit)
    let mut convs: BTreeMap<String, (Conversion, String)> = BTreeMap::new();
    for b in find("COMPU_METHOD") {
        // COMPU_METHOD name "desc" kind "format" "unit"
        let w = &b.words;
        if w.len() < 5 {
            continue;
        }
        let unit = if w[4] == "-" {
            String::new()
        } else {
            w[4].clone()
        };
        let c = match w[2].as_str() {
            "LINEAR" => b.words_after("COEFFS_LINEAR", 2).and_then(|c| {
                Some(Conversion::Linear {
                    a: number(&c[0])?,
                    b: number(&c[1])?,
                })
            }),
            "RAT_FUNC" => b.words_after("COEFFS", 6).and_then(|c| {
                let v: Vec<f64> = c.iter().filter_map(|s| number(s)).collect();
                <[f64; 6]>::try_from(v).ok().map(Conversion::Rational)
            }),
            "TAB_INTP" | "TAB_NOINTP" => {
                b.after("COMPU_TAB_REF")
                    .and_then(|t| tables.get(t))
                    .map(|(points, interpolate)| Conversion::Table {
                        points: points.clone(),
                        interpolate: *interpolate,
                    })
            }
            _ => None,
        };
        convs.insert(w[0].clone(), (c.unwrap_or(Conversion::Identity), unit));
    }
    let conv = |name: &str| {
        convs
            .get(name)
            .cloned()
            .unwrap_or((Conversion::Identity, String::new()))
    };
    let mut layouts: BTreeMap<String, Layout> = BTreeMap::new();
    for b in find("RECORD_LAYOUT") {
        let Some(name) = b.words.first() else {
            continue;
        };
        let mut l = Layout::default();
        let w = &b.words;
        for k in 1..w.len() {
            let what = w[k].as_str();
            if matches!(
                what,
                "FNC_VALUES" | "AXIS_PTS_X" | "AXIS_PTS_Y" | "AXIS_PTS_Z"
            ) && let (Some(pos), Some(t)) = (
                w.get(k + 1).and_then(|p| p.parse().ok()),
                w.get(k + 2).and_then(|t| Datatype::parse(t)),
            ) {
                l.items.push((pos, what.to_string(), t));
                if what == "FNC_VALUES" {
                    l.column_dir = w.get(k + 3).is_some_and(|d| d == "COLUMN_DIR");
                }
            }
        }
        l.items.sort_by_key(|i| i.0);
        layouts.insert(name.clone(), l);
    }
    let mut out = Description::default();
    for b in find("MEASUREMENT") {
        // MEASUREMENT name "desc" datatype conversion resolution accuracy lower upper
        let w = &b.words;
        let (Some(name), Some(t), Some(a)) = (
            w.first(),
            w.get(2).and_then(|t| Datatype::parse(t)),
            b.after("ECU_ADDRESS").and_then(address),
        ) else {
            continue;
        };
        let (conversion, unit) = conv(w.get(3).map_or("", String::as_str));
        out.measurements.push(Measurement {
            name: name.clone(),
            description: w.get(1).cloned().unwrap_or_default(),
            address: a,
            datatype: t,
            conversion,
            unit,
            big_endian: big,
        });
    }
    // axis point objects: name -> (address, datatype, count, conversion, unit)
    let mut axis_pts: BTreeMap<String, (u32, Datatype, usize, Conversion, String)> =
        BTreeMap::new();
    for b in find("AXIS_PTS") {
        // AXIS_PTS name "desc" address input deposit maxdiff conversion maxpoints lower upper
        let w = &b.words;
        let (Some(name), Some(a), Some(t), Some(n)) = (
            w.first(),
            w.get(2).and_then(|a| address(a)),
            w.get(4)
                .and_then(|l| layouts.get(l))
                .and_then(|l| l.items.iter().find(|i| i.1.starts_with("AXIS_PTS")))
                .map(|i| i.2),
            w.get(7).and_then(|n| n.parse::<usize>().ok()),
        ) else {
            continue;
        };
        let (c, u) = conv(w.get(6).map_or("", String::as_str));
        out.axis_objects
            .push((name.clone(), a, a + n as u32 * t.bytes()));
        axis_pts.insert(name.clone(), (a, t, n, c, u));
    }
    for b in find("CHARACTERISTIC") {
        // CHARACTERISTIC name "desc" type address deposit maxdiff conversion lower upper
        let w = &b.words;
        if w.len() < 7 {
            continue;
        }
        let kind = match w[2].as_str() {
            "VALUE" => Kind::Value,
            "CURVE" => Kind::Curve,
            "MAP" => Kind::Map,
            "CUBOID" | "CUBE_4" | "CUBE_5" => Kind::Cuboid,
            "VAL_BLK" => Kind::Block,
            "ASCII" => Kind::Ascii,
            _ => continue,
        };
        let (Some(a), Some(layout)) = (address(&w[3]), layouts.get(&w[4])) else {
            continue;
        };
        let Some(datatype) = layout
            .values()
            .or((kind == Kind::Ascii).then_some(Datatype::U8))
        else {
            continue;
        };
        let (conversion, unit) = conv(&w[6]);
        // axes, and how many points each has (for the layout's own axis points)
        let mut axes = Vec::new();
        let names = ["AXIS_PTS_X", "AXIS_PTS_Y", "AXIS_PTS_Z"];
        let descrs: Vec<&Block> = b
            .children
            .iter()
            .filter(|c| c.kind == "AXIS_DESCR")
            .collect();
        for d in &descrs {
            // AXIS_DESCR attribute input conversion maxpoints lower upper
            let dw = &d.words;
            let count: usize = dw.get(3).and_then(|n| n.parse().ok()).unwrap_or(0);
            let (ac, au) = conv(dw.get(2).map_or("", String::as_str));
            let mut axis = Axis {
                count,
                points: Points::Index,
                conversion: ac,
                unit: au,
            };
            match dw.first().map(String::as_str) {
                Some("COM_AXIS" | "RES_AXIS" | "CURVE_AXIS") => {
                    if let Some((pa, pt, pn, pc, pu)) =
                        d.after("AXIS_PTS_REF").and_then(|r| axis_pts.get(r))
                    {
                        axis = Axis {
                            count: *pn,
                            points: Points::Stored {
                                address: *pa,
                                datatype: *pt,
                            },
                            conversion: pc.clone(),
                            unit: pu.clone(),
                        };
                    }
                }
                Some("FIX_AXIS") => {
                    let par = |key| {
                        d.words_after(key, 3).and_then(|p| {
                            Some((number(&p[0])?, number(&p[1])?, number(&p[2])? as usize))
                        })
                    };
                    let pts: Option<Vec<f64>> = if let Some((o, s, n)) = par("FIX_AXIS_PAR") {
                        Some((0..n).map(|k| o + k as f64 * 2f64.powf(s)).collect())
                    } else if let Some((o, dist, n)) = par("FIX_AXIS_PAR_DIST") {
                        Some((0..n).map(|k| o + k as f64 * dist).collect())
                    } else {
                        d.children
                            .iter()
                            .find(|c| c.kind == "FIX_AXIS_PAR_LIST")
                            .map(|l| l.words.iter().filter_map(|s| number(s)).collect())
                    };
                    if let Some(p) = pts {
                        axis.count = p.len();
                        axis.points = Points::Fixed(p);
                    }
                }
                _ => {} // STD_AXIS: placed below with the record
            }
            axes.push(axis);
        }
        // the record: items in position order, axis points (STD_AXIS) before or after
        // the values as the layout says
        let mut at = a;
        let mut values_at = None;
        for (_, what, t) in &layout.items {
            if what == "FNC_VALUES" {
                values_at = Some(at);
                let cells: usize = if axes.is_empty() {
                    1
                } else {
                    axes.iter().map(|x| x.count.max(1)).product()
                };
                at += cells as u32 * t.bytes();
            } else if let Some(k) = names.iter().position(|n| n == what)
                && let Some(axis) = axes.get_mut(k)
                && descrs
                    .get(k)
                    .and_then(|d| d.words.first())
                    .is_some_and(|w| w == "STD_AXIS")
            {
                axis.points = Points::Stored {
                    address: at,
                    datatype: *t,
                };
                at += axis.count as u32 * t.bytes();
            }
        }
        let count = match kind {
            Kind::Block | Kind::Ascii => b
                .after("NUMBER")
                .and_then(|n| n.parse().ok())
                .or_else(|| {
                    b.children
                        .iter()
                        .find(|c| c.kind == "MATRIX_DIM")
                        .map(|m| {
                            m.words
                                .iter()
                                .filter_map(|s| s.parse::<usize>().ok())
                                .product()
                        })
                        .or_else(|| {
                            b.words_after("MATRIX_DIM", 3).map(|m| {
                                m.iter()
                                    .filter_map(|s| s.parse::<usize>().ok())
                                    .filter(|&n| n > 0)
                                    .product()
                            })
                        })
                })
                .unwrap_or(1),
            _ => 1,
        };
        out.characteristics.push(Characteristic {
            name: w[0].clone(),
            description: w[1].clone(),
            kind,
            address: a,
            values_at: values_at.unwrap_or(a),
            datatype,
            conversion,
            unit,
            axes,
            column_dir: layout.column_dir,
            count,
            big_endian: big,
        });
    }
    out
}

/// How one object differs between two images.
#[derive(Clone, Debug, PartialEq)]
pub struct Difference {
    /// The object's name.
    pub name: String,
    /// Its unit.
    pub unit: String,
    /// In the first image.
    pub a: Values,
    /// In the second.
    pub b: Values,
    /// Cells that differ.
    pub cells: usize,
    /// Axis points that differ.
    pub axis_points: usize,
    /// The largest change of a cell, b − a.
    pub largest: f64,
}

/// The objects whose values or axes differ between images `a` and `b`, each read with
/// its own description (`desc_b` for `b`, when the second image is another release: the
/// objects are matched by name). An object only one description has is left out.
pub fn compare(
    desc_a: &Description,
    a: &dyn Fn(u32) -> u8,
    desc_b: &Description,
    b: &dyn Fn(u32) -> u8,
) -> Vec<Difference> {
    let by_name: BTreeMap<&str, &Characteristic> = desc_b
        .characteristics
        .iter()
        .map(|c| (c.name.as_str(), c))
        .collect();
    let same = |x: f64, y: f64| x == y || (x.is_nan() && y.is_nan());
    let mut out = Vec::new();
    for ca in &desc_a.characteristics {
        let Some(cb) = by_name.get(ca.name.as_str()) else {
            continue;
        };
        let (va, vb) = (ca.read(a), cb.read(b));
        let mut cells = va.cells.len().abs_diff(vb.cells.len());
        let mut largest = 0f64;
        for (x, y) in va.cells.iter().zip(&vb.cells) {
            if !same(*x, *y) {
                cells += 1;
                if (y - x).abs() > largest.abs() {
                    largest = y - x;
                }
            }
        }
        let axis_points = va
            .axes
            .iter()
            .zip(&vb.axes)
            .map(|(p, q)| {
                p.len().abs_diff(q.len()) + p.iter().zip(q).filter(|(x, y)| !same(**x, **y)).count()
            })
            .sum::<usize>();
        if cells + axis_points > 0 {
            out.push(Difference {
                name: ca.name.clone(),
                unit: ca.unit.clone(),
                a: va,
                b: vb,
                cells,
                axis_points,
                largest,
            });
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_cell_is_written_back_where_it_is_read() {
        for column_dir in [false, true] {
            let c = Characteristic {
                name: "K".into(),
                description: String::new(),
                kind: Kind::Map,
                address: 0,
                values_at: 0x10,
                datatype: Datatype::I16,
                conversion: Conversion::Linear { a: 0.5, b: -10.0 },
                unit: String::new(),
                axes: vec![
                    Axis {
                        count: 3,
                        points: Points::Index,
                        conversion: Conversion::Identity,
                        unit: String::new(),
                    },
                    Axis {
                        count: 2,
                        points: Points::Index,
                        conversion: Conversion::Identity,
                        unit: String::new(),
                    },
                ],
                column_dir,
                count: 0,
                big_endian: true,
            };
            let mut img = [0u8; 0x20];
            let (bytes, back) = c.encode(-12.2).unwrap();
            assert_eq!(back, -12.0); // the nearest a cell holds: raw -4
            let at = c.cell_address(2, 1).unwrap() as usize;
            img[at..at + 2].copy_from_slice(&bytes);
            let v = c.read(&|a| img[a as usize]);
            assert_eq!(v.cells[5], -12.0);
            assert_eq!(v.cells.iter().filter(|&&x| x == -10.0).count(), 5);
            assert!(c.cell_address(3, 0).is_none());
        }
        assert!(Datatype::U8.encode(300.0, true).is_err());
        assert_eq!(
            Datatype::U16.encode(0x1234 as f64, false).unwrap(),
            vec![0x34, 0x12]
        );
        let t = Conversion::Table {
            points: vec![(0.0, 10.0), (10.0, 30.0)],
            interpolate: true,
        };
        assert_eq!(t.raw(20.0), 5.0);
    }

    const A2L: &str = r#"
ASAP2_VERSION 1 61
/begin PROJECT P ""
 /begin MODULE M ""
  /begin MOD_COMMON "" BYTE_ORDER MSB_FIRST /end MOD_COMMON
  /begin COMPU_METHOD CM_rpm "" LINEAR "%6.1" "rpm" COEFFS_LINEAR 0.5 0 /end COMPU_METHOD
  /begin COMPU_METHOD CM_rat "" RAT_FUNC "%6.1" "°C" COEFFS 0 1 40 0 0 1 /end COMPU_METHOD
  /begin COMPU_METHOD CM_tab "" TAB_INTP "%6.1" "%" COMPU_TAB_REF T1 /end COMPU_METHOD
  /begin COMPU_TAB T1 "" TAB_INTP 2 0 0 100 50 /end COMPU_TAB
  /begin RECORD_LAYOUT RL_u16 FNC_VALUES 1 UWORD ROW_DIR DIRECT /end RECORD_LAYOUT
  /begin RECORD_LAYOUT RL_u8c FNC_VALUES 1 UBYTE COLUMN_DIR DIRECT /end RECORD_LAYOUT
  /begin RECORD_LAYOUT RL_std AXIS_PTS_X 1 UBYTE INDEX_INCR DIRECT
    FNC_VALUES 2 UBYTE ROW_DIR DIRECT /end RECORD_LAYOUT
  /begin RECORD_LAYOUT RL_ax AXIS_PTS_X 1 UWORD INDEX_INCR DIRECT /end RECORD_LAYOUT
  /begin MEASUREMENT n "speed" UWORD CM_rpm 0 0 0 8000 ECU_ADDRESS 0x10 /end MEASUREMENT
  /begin MEASUREMENT t "" SBYTE CM_rat 0 0 -40 200
    /begin IF_DATA X /end IF_DATA
    ECU_ADDRESS 0x12 /end MEASUREMENT
  /begin MEASUREMENT p "" UBYTE CM_tab 0 0 0 100 ECU_ADDRESS 0x13 /end MEASUREMENT
  /begin AXIS_PTS AX "" 0x20 NO_INPUT_QUANTITY RL_ax 0 CM_rpm 3 0 8000 /end AXIS_PTS
  /begin CHARACTERISTIC K "a value" VALUE 0x30 RL_u16 0 CM_rpm 0 100 /end CHARACTERISTIC
  /begin CHARACTERISTIC C "" CURVE 0x40 RL_u16 0 NO_COMPU_METHOD 0 100
    /begin AXIS_DESCR COM_AXIS N CM_rpm 3 0 8000 AXIS_PTS_REF AX /end AXIS_DESCR
  /end CHARACTERISTIC
  /begin CHARACTERISTIC S "" CURVE 0x50 RL_std 0 NO_COMPU_METHOD 0 100
    /begin AXIS_DESCR STD_AXIS N NO_COMPU_METHOD 2 0 255 /end AXIS_DESCR
  /end CHARACTERISTIC
  /begin CHARACTERISTIC MP "" MAP 0x60 RL_u8c 0 NO_COMPU_METHOD 0 100
    /begin AXIS_DESCR FIX_AXIS N NO_COMPU_METHOD 3 0 2 FIX_AXIS_PAR_DIST 0 10 3 /end AXIS_DESCR
    /begin AXIS_DESCR FIX_AXIS N NO_COMPU_METHOD 2 0 2
      /begin FIX_AXIS_PAR_LIST 1 2 /end FIX_AXIS_PAR_LIST /end AXIS_DESCR
  /end CHARACTERISTIC
  /begin CHARACTERISTIC B "" VAL_BLK 0x70 RL_u16 0 NO_COMPU_METHOD 0 100 NUMBER 3 /end CHARACTERISTIC
 /end MODULE
/end PROJECT
"#;

    fn image() -> Vec<u8> {
        let mut f = vec![0u8; 0x80];
        f[0x10..0x12].copy_from_slice(&3000u16.to_be_bytes());
        f[0x12] = 0xF6; // -10 raw → p = raw − 40
        f[0x13] = 50;
        for (k, v) in [100u16, 200, 300].iter().enumerate() {
            f[0x20 + 2 * k..0x22 + 2 * k].copy_from_slice(&v.to_be_bytes());
        }
        f[0x30..0x32].copy_from_slice(&80u16.to_be_bytes());
        for (k, v) in [1u16, 2, 3].iter().enumerate() {
            f[0x40 + 2 * k..0x42 + 2 * k].copy_from_slice(&v.to_be_bytes());
        }
        f[0x50..0x54].copy_from_slice(&[10, 20, 7, 8]);
        // map 3 × 2 stored column by column: x0 (y0 y1), x1 (y0 y1), x2 (y0 y1)
        f[0x60..0x66].copy_from_slice(&[1, 4, 2, 5, 3, 6]);
        f
    }

    #[test]
    fn measurements_convert_their_raw_values() {
        let d = read(A2L);
        let f = image();
        let r = |a: u32| f[a as usize];
        let v = |n: &str| d.measurement(n).unwrap().value(&r);
        assert_eq!(v("n"), 1500.0);
        assert_eq!(v("t"), -50.0);
        assert_eq!(v("p"), 25.0);
        assert_eq!(d.measurement("n").unwrap().unit, "rpm");
        assert_eq!(d.measurements.len(), 3);
    }

    #[test]
    fn characteristics_read_values_and_axes() {
        let d = read(A2L);
        let f = image();
        let r = |a: u32| f[a as usize];
        let get = |n: &str| d.characteristics.iter().find(|c| c.name == n).unwrap();
        assert_eq!(get("K").read(&r).cells, vec![40.0]);
        let c = get("C").read(&r);
        assert_eq!(c.axes, vec![vec![50.0, 100.0, 150.0]]);
        assert_eq!(c.cells, vec![1.0, 2.0, 3.0]);
        let s = get("S");
        assert_eq!(s.values_at, 0x52);
        assert_eq!(
            s.read(&r),
            Values {
                axes: vec![vec![10.0, 20.0]],
                cells: vec![7.0, 8.0]
            }
        );
        let m = get("MP").read(&r);
        assert_eq!(m.axes, vec![vec![0.0, 10.0, 20.0], vec![1.0, 2.0]]);
        assert_eq!(m.cells, vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
        assert_eq!(get("B").cells(), 3);
        // the curve's axis is another object: both ranges
        assert_eq!(get("C").ranges(), vec![(0x40, 0x46), (0x20, 0x26)]);
    }

    #[test]
    fn a_comparison_names_what_changed() {
        let d = read(A2L);
        let a = image();
        let mut b = image();
        b[0x61] = 9; // MP at x0, y1: 4 → 9
        b[0x22..0x24].copy_from_slice(&250u16.to_be_bytes()); // the shared axis of C
        let diffs = compare(&d, &|x| a[x as usize], &d, &|x| b[x as usize]);
        let names: Vec<&str> = diffs.iter().map(|d| d.name.as_str()).collect();
        assert_eq!(names, ["C", "MP"]);
        assert_eq!((diffs[0].cells, diffs[0].axis_points), (0, 1));
        assert_eq!((diffs[1].cells, diffs[1].largest), (1, 5.0));
    }
}
