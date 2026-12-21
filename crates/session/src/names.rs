//! Names for what the maps read and give: variables in RAM, routines whose result is an
//! input, and the maps themselves.
//!
//! Some come with the emulator: what this project found in one calibration
//! ([`Names::builtin`], only when the flash is that release or another one known), and the sensors, found by
//! moving each one and seeing which variable follows ([`crate::Session::find_sensors`]).
//! The rest are loaded from the user's own files at run time and never ship with the
//! emulator: an opendash parameter profile, matched against RAM by asking the emulated
//! ECU for each identifier ([`crate::Session::find_identifiers`]), and map labels.

use engine::software::Software;
use std::collections::BTreeMap;

/// How a name was found.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum How {
    /// Known for this release from this project's own work.
    Calibration,
    /// A sensor moved and this variable followed it.
    Sensor,
    /// An identifier of a parameter profile gave this variable's value, in two engine
    /// states (`sure`) or in one.
    Identifier {
        /// The identifier (a mode 01 PID below 0x100, else a $22 DID).
        pid: u32,
        /// Matched in two states that gave different values.
        sure: bool,
    },
    /// From a label file.
    Label,
}

/// A name, its unit, and how it was found.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Name {
    /// What it is.
    pub text: String,
    /// Its unit, if known.
    pub unit: String,
    /// How it was found.
    pub how: How,
}

impl Name {
    fn new(text: &str, unit: &str, how: How) -> Self {
        Self {
            text: text.into(),
            unit: unit.into(),
            how,
        }
    }
}

/// Every name known.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Names {
    /// Variables, by address.
    pub vars: BTreeMap<u32, Name>,
    /// Routines whose result is an input, by entry address.
    pub routines: BTreeMap<u32, Name>,
    /// Maps, by descriptor.
    pub maps: BTreeMap<u32, Name>,
}

/// The Astra J's release, as its flash names itself.
pub const ASTRA: &str = "NCLSW420AX36";

impl Names {
    /// The names known for `software`: this project's findings for the Astra J's
    /// NCLSW420AX36 (`Denso_SH705x` 18, and resultados fases 8, 9 and 11), and the same
    /// variables where the other releases known keep them (the routines are at the same
    /// addresses in all); none for another.
    pub fn builtin(software: Option<&Software>) -> Self {
        let mut n = Self::default();
        let Some(r) = software.map(|s| s.ram) else {
            return n;
        };
        let c = How::Calibration;
        for (a, text, unit) in [
            (r.rpm, "engine speed", "rpm"),
            (r.torque, "torque asked", "N·m"),
            (r.quantity, "fuel asked per stroke", "mm³"),
            (r.egr_asked, "EGR asked", "%"),
            (r.boost_asked, "boost asked", "kPa"),
            (r.scv_asked, "SCV current asked", "mA"),
            (r.rail_asked, "rail pressure asked", "MPa"),
            (r.scv_command, "SCV command", "%"),
            (r.vgt_command, "VGT command", "%"),
        ] {
            n.vars.insert(a, Name::new(text, unit, c.clone()));
        }
        for (a, text) in [
            (0xD432, "engine speed"),
            (0x7640, "a calibration constant (offset + u8 × scale)"),
            (0x74C4, "min(a, b)"),
            (0x74B4, "max(a, b)"),
        ] {
            n.routines.insert(a, Name::new(text, "", c.clone()));
        }
        n
    }

    /// Adds `other`'s names; a name already there stays.
    pub fn merge(&mut self, other: Names) {
        for (a, v) in other.vars {
            self.vars.entry(a).or_insert(v);
        }
        for (a, v) in other.routines {
            self.routines.entry(a).or_insert(v);
        }
        for (a, v) in other.maps {
            self.maps.entry(a).or_insert(v);
        }
    }
}

/// One parameter of a profile: an identifier and how its bytes become a value.
#[derive(Clone, Debug, PartialEq)]
pub struct Parameter {
    /// Its name.
    pub name: String,
    /// The identifier: a mode 01 PID below 0x100, else a $22 DID.
    pub pid: u32,
    /// Bytes of the value.
    pub bytes: usize,
    /// Value = raw × `scale` + `offset`.
    pub scale: f64,
    /// See [`Parameter::scale`].
    pub offset: f64,
    /// Its unit.
    pub unit: String,
}

impl Parameter {
    /// The value of the bytes that follow the identifier in an answer.
    pub fn value(&self, data: &[u8]) -> Option<f64> {
        let b = data.get(..self.bytes)?;
        let raw = b.iter().fold(0u64, |v, &x| v << 8 | x as u64);
        Some(raw as f64 * self.scale + self.offset)
    }
}

/// A named selection of parameters for one module.
#[derive(Clone, Debug, PartialEq)]
pub struct Profile {
    /// Its name.
    pub name: String,
    /// The module it is for.
    pub module: String,
    /// Its parameters.
    pub parameters: Vec<Parameter>,
}

/// `(X(0)*a)+b` or `(X(0)*a)-b`, as the catalogues write a formula.
fn formula(f: &str) -> Option<(f64, f64)> {
    let f = f.trim().strip_prefix("(X(0)*")?;
    let (a, rest) = f.split_once(')')?;
    let b: f64 = match rest.trim() {
        "" => 0.0,
        r if r.starts_with('+') => r[1..].trim().parse().ok()?,
        r if r.starts_with('-') => -r[1..].trim().parse::<f64>().ok()?,
        _ => return None,
    };
    Some((a.trim().parse().ok()?, b))
}

/// Reads the profiles in an opendash profile file: blocks that start with
/// `opendash-preset 1`, then `module`, `name`, and one `cat:name|pid|bytes|formula|unit`
/// row per parameter. Rows it cannot read are skipped.
pub fn read_profiles(text: &str) -> Vec<Profile> {
    let mut out: Vec<Profile> = Vec::new();
    for line in text.lines() {
        let line = line.trim_end();
        if line.trim() == "opendash-preset 1" {
            out.push(Profile {
                name: String::new(),
                module: String::new(),
                parameters: Vec::new(),
            });
            continue;
        }
        let Some(p) = out.last_mut() else { continue };
        if let Some(v) = line.strip_prefix("module\t") {
            p.module = v.trim().into();
        } else if let Some(v) = line.strip_prefix("name\t") {
            p.name = v.trim().into();
        } else if let Some(row) = line.strip_prefix("cat:") {
            let c: Vec<&str> = row.split('|').collect();
            if let [name, pid, bytes, f, unit] = c[..]
                && let (Ok(pid), Ok(bytes), Some((scale, offset))) =
                    (pid.trim().parse(), bytes.trim().parse(), formula(f))
            {
                p.parameters.push(Parameter {
                    name: name.trim().into(),
                    pid,
                    bytes,
                    scale,
                    offset,
                    unit: unit.trim().into(),
                });
            }
        }
    }
    out.retain(|p| !p.parameters.is_empty());
    out
}

/// Reads map labels in the transferred-tags format (`Denso_SH705x` 17): one map per line,
/// `ref dims | struct data axX axY corrZ | tag; tag; ...  (candidates ...)`, keyed by the
/// struct (the descriptor). The first label of a descriptor wins.
pub fn read_labels(text: &str) -> BTreeMap<u32, Name> {
    let mut out = BTreeMap::new();
    for line in text.lines() {
        let mut parts = line.splitn(3, '|');
        let (Some(_), Some(mid), Some(tags)) = (parts.next(), parts.next(), parts.next()) else {
            continue;
        };
        let Some(desc) = mid
            .split_whitespace()
            .next()
            .and_then(|h| u32::from_str_radix(h, 16).ok())
        else {
            continue;
        };
        let name = tags.split("(candidates").next().unwrap_or(tags).trim();
        if !name.is_empty() {
            out.entry(desc)
                .or_insert_with(|| Name::new(name, "", How::Label));
        }
    }
    out
}

/// What an ASAP2 file (`.a2l`) names, by address: RAM variables (`MEASUREMENT`, at their
/// `ECU_ADDRESS`) and calibration data (`CHARACTERISTIC`: where a map's or a curve's cells
/// are, or a single value). A map is found by the firmware's descriptor, not by where its
/// cells are, so [`crate::Session::import_a2l`] matches the two through the flash's maps.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct A2l {
    /// RAM variables, by address.
    pub vars: BTreeMap<u32, Name>,
    /// Calibration data, by the address of its cells (or of the value).
    pub data: BTreeMap<u32, Name>,
    /// The same file read for values: types, conversions and axes.
    pub description: crate::a2l::Description,
}

/// Whether `text` looks like an ASAP2 file.
pub fn is_a2l(text: &str) -> bool {
    text.contains("ASAP2_VERSION") || text.contains("/begin PROJECT")
}

/// The tokens of an ASAP2 file: words and quoted strings (quotes dropped, `\"` and `""`
/// kept as a quote), with `/* */` and `//` comments left out.
fn a2l_tokens(text: &str) -> Vec<String> {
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
                out.push(s);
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
                out.push(s);
            }
        }
    }
    out
}

fn a2l_number(s: &str) -> Option<u32> {
    match s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        Some(h) => u32::from_str_radix(h, 16).ok(),
        None => s.parse().ok(),
    }
}

/// Reads the variables and calibration data an ASAP2 file names. The unit of each comes
/// from its `COMPU_METHOD`; a description, when there is one, follows the name. Blocks it
/// cannot read are skipped.
pub fn read_a2l(text: &str) -> A2l {
    let mut out = A2l {
        description: crate::a2l::read(text),
        ..A2l::default()
    };
    let t = a2l_tokens(text);
    // units of the conversions: COMPU_METHOD name "desc" kind "format" "unit"
    let mut units: BTreeMap<&str, &str> = BTreeMap::new();
    for i in 0..t.len() {
        if t[i] == "/begin"
            && t.get(i + 1).map(String::as_str) == Some("COMPU_METHOD")
            && let (Some(n), Some(u)) = (t.get(i + 2), t.get(i + 6))
        {
            units.insert(n, u);
        }
    }
    let name = |n: &str, desc: &str, conv: &str| {
        let text = if desc.is_empty() {
            n.to_string()
        } else {
            format!("{n} · {desc}")
        };
        let unit = units.get(conv).copied().filter(|u| *u != "-").unwrap_or("");
        Name::new(&text, unit, How::Label)
    };
    let mut i = 0;
    while i + 1 < t.len() {
        if t[i] != "/begin" {
            i += 1;
            continue;
        }
        let kind = t[i + 1].as_str();
        // the block's own tokens, up to its /end (nested blocks included)
        let (start, mut depth, mut j) = (i + 2, 1, i + 2);
        while j < t.len() && depth > 0 {
            match t[j].as_str() {
                "/begin" => depth += 1,
                "/end" => depth -= 1,
                _ => {}
            }
            j += 1;
        }
        let b = &t[start..j.saturating_sub(1).max(start)];
        match kind {
            // MEASUREMENT name "desc" datatype conversion resolution accuracy lower upper ...
            "MEASUREMENT" if b.len() >= 4 => {
                if let Some(a) = b
                    .iter()
                    .position(|w| w == "ECU_ADDRESS")
                    .and_then(|k| b.get(k + 1))
                    .and_then(|s| a2l_number(s))
                {
                    out.vars
                        .entry(a)
                        .or_insert_with(|| name(&b[0], &b[1], &b[3]));
                }
                i = j;
                continue;
            }
            // CHARACTERISTIC name "desc" type address deposit maxdiff conversion lower upper
            "CHARACTERISTIC" if b.len() >= 7 => {
                if let Some(a) = a2l_number(&b[3]) {
                    out.data
                        .entry(a)
                        .or_insert_with(|| name(&b[0], &b[1], &b[6]));
                }
                i = j;
                continue;
            }
            _ => {}
        }
        i += 2; // a container (PROJECT, MODULE...): read what is inside it
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use engine::software::KNOWN;

    #[test]
    fn an_a2l_names_variables_and_calibration_data() {
        let text = r#"ASAP2_VERSION 1 51
/begin PROJECT P "" /begin MODULE M ""
  /begin COMPU_METHOD CM_rpm "" LINEAR "%6.3" "rpm" COEFFS_LINEAR 1 0 /end COMPU_METHOD
  /* a comment with /begin MEASUREMENT inside */
  /begin MEASUREMENT v_rpm "Engine speed" FLOAT32_IEEE CM_rpm 0 0 0 8000
    ECU_ADDRESS 0xFFFEB7E4 /end MEASUREMENT
  /begin CHARACTERISTIC Rail_Map "" MAP 0x0C2B4C RL 0 CM_rpm 0 100
    /begin AXIS_DESCR STD_AXIS NO_INPUT_QUANTITY CM_rpm 8 0 100 /end AXIS_DESCR
  /end CHARACTERISTIC
  /begin CHARACTERISTIC K "say ""hi""" VALUE 0x0C003D RL 0 CM_x 0 255 /end CHARACTERISTIC
/end MODULE /end PROJECT"#;
        assert!(is_a2l(text));
        let a = read_a2l(text);
        let rpm = &a.vars[&0xFFFE_B7E4];
        assert_eq!(
            (rpm.text.as_str(), rpm.unit.as_str()),
            ("v_rpm · Engine speed", "rpm")
        );
        assert_eq!(a.vars.len(), 1, "the commented block is not read");
        assert_eq!(a.data[&0x0C_2B4C].text, "Rail_Map");
        assert_eq!(a.data[&0x0C_003D].text, "K · say \"hi\"");
    }

    #[test]
    fn a_profile_reads_as_opendash_writes_it() {
        let text = "# comment\nopendash-preset 1\nmodule\tEngine Control Module\nname\tAstra J A17DTJ\n\
                    cat:Desired Fuel Rail Pressure|12426|2|(X(0)*0.01)+0|MPa\n\
                    cat:ECT Sensor|5|1|(X(0)*1)-40|°C\ncat:broken|x|1|?|\n";
        let p = read_profiles(text);
        assert_eq!(p.len(), 1);
        assert_eq!(p[0].name, "Astra J A17DTJ");
        assert_eq!(p[0].parameters.len(), 2);
        let rail = &p[0].parameters[0];
        assert_eq!(
            (rail.pid, rail.bytes, rail.unit.as_str()),
            (12426, 2, "MPa")
        );
        assert_eq!(rail.value(&[0x09, 0x60]), Some(24.0));
        assert_eq!(p[0].parameters[1].value(&[117]), Some(77.0));
    }

    #[test]
    fn labels_read_by_descriptor() {
        let l = read_labels(
            "ref dims | struct data | tags\n000449C4   16x11 | 0009DE14   0011B660    0.000 | Turbo; VNT Duty Cycle  (candidates 4, margin 0.48)\n",
        );
        assert_eq!(l[&0x9DE14].text, "Turbo; VNT Duty Cycle");
    }

    #[test]
    fn builtin_names_are_only_for_their_calibration() {
        let vars = |id: &str| {
            let s = KNOWN.iter().find(|s| s.id == id);
            assert!(s.is_some(), "{id}");
            Names::builtin(s).vars
        };
        assert!(vars(ASTRA).contains_key(&0xFFFE_B7E4));
        let az07 = vars("NCLNP030AZ07");
        assert!(az07.contains_key(&0xFFFE_B944) && !az07.contains_key(&0xFFFE_B7E4));
        assert!(Names::builtin(None).vars.is_empty());
    }
}
