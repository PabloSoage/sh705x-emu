//! Changing the calibration in the emulated ECU, as the desktop window's maps window does:
//! a cell of a map written into the flash image (and into the RAM copy the firmware reads,
//! if it reads one), a map put back as loaded, the changed flash handed back to be saved,
//! and another flash to compare with. Only the emulator's memory changes.

use crate::{Live, Order, lock};
use session::maps::Map;
use std::collections::{BTreeMap, BTreeSet};

/// What the app changed and compares with, kept beside the running ECU.
#[derive(Default)]
pub struct Edits {
    /// The flash as loaded.
    pub original: Vec<u8>,
    /// The flash with the changes.
    pub flash: Vec<u8>,
    /// Cells changed, per map (descriptor).
    pub edited: BTreeMap<u32, BTreeSet<usize>>,
    /// Another flash to compare with: its file name and bytes.
    pub other: Option<(String, Vec<u8>)>,
}

impl Edits {
    /// Edits of `flash` as loaded.
    pub fn new(flash: &[u8]) -> Self {
        Self {
            original: flash.to_vec(),
            flash: flash.to_vec(),
            ..Self::default()
        }
    }

    /// A map read from `bytes` at its descriptor, the shape `like` has.
    fn read(bytes: &[u8], desc: u32, like: &Map) -> Option<Map> {
        let read = |a: u32| bytes.get(a as usize).copied().unwrap_or(0);
        if like.dims() == 3 {
            Map::read3d(&read, desc)
        } else {
            Map::read2d(&read, desc)
        }
    }

    /// Cells of the map whose bytes differ in the compared flash: `None` without one, or
    /// if the map is not stored in the flash.
    pub fn differences(&self, desc: u32, like: &Map) -> Option<usize> {
        let (_, other) = self.other.as_ref()?;
        let stored = Self::read(&self.flash, desc, like)?;
        let w = stored.cell.bytes() as usize;
        let at = stored.z_at as usize;
        let n = stored.z.len();
        let (a, b) = (self.flash.get(at..at + n * w)?, other.get(at..at + n * w)?);
        Some(
            (0..n)
                .filter(|k| a[k * w..k * w + w] != b[k * w..k * w + w])
                .count(),
        )
    }
}

impl Live {
    /// The map traced at `desc` (as the firmware reads it) and as stored in the flash.
    fn maps_of(&self, desc: u32) -> Result<(Map, Map), String> {
        let live = self
            .with_maps(|t| t.seen.get(&desc).and_then(|s| s.map.clone()))
            .flatten()
            .ok_or("the map has not been read yet")?;
        let stored = Edits::read(&lock(&self.edits).flash, desc, &live)
            .ok_or("the map is not stored in the flash")?;
        Ok((live, stored))
    }

    /// Where a map's cells are: in the flash, and where the firmware reads them if elsewhere.
    fn places(live: &Map, stored: &Map) -> Vec<u32> {
        let mut p = vec![stored.z_at];
        if live.z_at != stored.z_at {
            p.push(live.z_at);
        }
        p
    }

    /// Writes `bytes` into the running ECU and the kept flash.
    fn write(&self, writes: Vec<(u32, u8)>) {
        {
            let mut e = lock(&self.edits);
            for &(a, b) in &writes {
                if let Some(x) = e.flash.get_mut(a as usize) {
                    *x = b;
                }
            }
        }
        self.send(Order::Poke(writes));
    }

    /// Sets cell (`i`, `j`) of map `desc` to the value in `text`: an empty string, or what
    /// is wrong with it.
    pub fn set_cell(&self, desc: u32, i: usize, j: usize, text: &str) -> String {
        let (live, stored) = match self.maps_of(desc) {
            Ok(m) => m,
            Err(e) => return e,
        };
        if i >= live.nx() || j >= live.ny().max(1) {
            return "no such cell".into();
        }
        let v = match text.trim().replace(',', ".").parse::<f32>() {
            Ok(v) => v,
            Err(_) => return "not a number".into(),
        };
        let bytes = match live.encode(v) {
            Ok(b) => b,
            Err(e) => return e,
        };
        let k = j * live.nx() + i;
        let w = live.cell.bytes();
        let mut writes = Vec::new();
        for at in Self::places(&live, &stored) {
            let a = at.wrapping_add(k as u32 * w);
            for (n, &b) in bytes.iter().enumerate() {
                writes.push((a.wrapping_add(n as u32), b));
            }
        }
        lock(&self.edits).edited.entry(desc).or_default().insert(k);
        self.write(writes);
        String::new()
    }

    /// Puts map `desc` back as loaded: an empty string, or what went wrong.
    pub fn revert_map(&self, desc: u32) -> String {
        let (live, stored) = match self.maps_of(desc) {
            Ok(m) => m,
            Err(e) => return e,
        };
        let len = stored.z.len() as u32 * stored.cell.bytes();
        let writes: Vec<(u32, u8)> = {
            let e = lock(&self.edits);
            let original = &e.original;
            let mut w = Vec::new();
            for to in Self::places(&live, &stored) {
                for k in 0..len {
                    if let Some(&b) = original.get(stored.z_at.wrapping_add(k) as usize) {
                        w.push((to.wrapping_add(k), b));
                    }
                }
            }
            w
        };
        lock(&self.edits).edited.remove(&desc);
        self.write(writes);
        String::new()
    }

    /// The flash with the changes made (its checksum not recomputed: for the emulator and
    /// for study, not for an ECU).
    pub fn edited_flash(&self) -> Vec<u8> {
        lock(&self.edits).flash.clone()
    }

    /// Maps changed: how many.
    pub fn maps_edited(&self) -> usize {
        lock(&self.edits).edited.len()
    }

    /// Cells of map `desc` changed here.
    pub fn cells_edited(&self, desc: u32) -> usize {
        lock(&self.edits).edited.get(&desc).map_or(0, BTreeSet::len)
    }

    /// Compares the maps with another flash from now on: an empty string, or why not.
    pub fn compare_with(&self, name: &str, bytes: Vec<u8>) -> String {
        let mut e = lock(&self.edits);
        if bytes.len() != e.original.len() {
            return format!(
                "{name}: {} bytes, the flash running has {}",
                bytes.len(),
                e.original.len()
            );
        }
        e.other = Some((name.to_string(), bytes));
        String::new()
    }

    /// The file compared with, or an empty string.
    pub fn compared(&self) -> String {
        lock(&self.edits)
            .other
            .as_ref()
            .map(|(n, _)| n.clone())
            .unwrap_or_default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use session::maps::Cell;

    fn curve(z_at: u32) -> Map {
        Map {
            desc: 0x100,
            cell: Cell::U8,
            scale: 1.0,
            offset: 0.0,
            x: vec![0.0, 1.0, 2.0],
            y: Vec::new(),
            z: vec![1.0, 2.0, 3.0],
            x_at: 0,
            y_at: 0,
            z_at,
        }
    }

    #[test]
    fn a_ram_copy_is_written_too() {
        let flash = curve(0x200);
        assert_eq!(Live::places(&flash, &flash), vec![0x200]);
        let ram = curve(0xFFFF_8000);
        assert_eq!(Live::places(&ram, &flash), vec![0x200, 0xFFFF_8000]);
    }
}
