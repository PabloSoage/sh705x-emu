//! A picture of the flash: what each part holds, a pixel for every few bytes. The code the
//! firmware executed (with coverage on), the calibration data an imported ASAP2 file
//! describes, the maps found by their descriptors ([`crate::maps::catalog`]) and whether
//! the A2L covers them, other data, and erased flash (0xFF).

use crate::a2l::Description;
use crate::maps::Found;

/// What a pixel's bytes hold, by priority: the first that applies.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Class {
    /// An instruction executed.
    Executed,
    /// A catalogued map's axes or cells that the A2L describes too.
    MapInA2l,
    /// A catalogued map's axes or cells the A2L does not describe.
    MapNotInA2l,
    /// Calibration data the A2L describes, not a catalogued map.
    A2lOnly,
    /// Something else, not erased.
    Data,
    /// All 0xFF.
    Erased,
}

impl Class {
    /// Every class, in priority order.
    pub const ALL: [Class; 6] = [
        Class::Executed,
        Class::MapInA2l,
        Class::MapNotInA2l,
        Class::A2lOnly,
        Class::Data,
        Class::Erased,
    ];

    /// Its colour, RGB.
    pub fn rgb(self) -> [u8; 3] {
        match self {
            Class::Executed => [235, 90, 60],
            Class::MapInA2l => [70, 200, 90],
            Class::MapNotInA2l => [240, 210, 60],
            Class::A2lOnly => [60, 160, 230],
            Class::Data => [95, 95, 105],
            Class::Erased => [15, 15, 20],
        }
    }

    /// What it means.
    pub fn label(self) -> &'static str {
        match self {
            Class::Executed => "code executed",
            Class::MapInA2l => "map (descriptor found), described by the A2L",
            Class::MapNotInA2l => "map (descriptor found), not in the A2L",
            Class::A2lOnly => "calibration data the A2L describes",
            Class::Data => "other data or code not executed",
            Class::Erased => "erased (0xFF)",
        }
    }
}

/// The flash as classes, one per `per` bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct FlashMap {
    /// Bytes a pixel stands for.
    pub per: u32,
    /// Pixels per row.
    pub width: usize,
    /// One class per pixel, row by row.
    pub pixels: Vec<Class>,
    /// Bytes of each class, by the byte, not the pixel (in [`Class::ALL`] order).
    pub bytes: [usize; 6],
    /// Maps catalogued, and how many of them the A2L describes (their cells).
    pub maps: (usize, usize),
}

impl FlashMap {
    /// Rows of pixels.
    pub fn height(&self) -> usize {
        self.pixels.len().div_ceil(self.width)
    }

    /// The image as RGB bytes, row by row (`width` × `height`, the tail of the last row
    /// black).
    pub fn rgb(&self) -> Vec<u8> {
        let mut out = vec![0u8; self.width * self.height() * 3];
        for (k, c) in self.pixels.iter().enumerate() {
            out[3 * k..3 * k + 3].copy_from_slice(&c.rgb());
        }
        out
    }

    /// The image as a PNG file (RGB, deflate's stored blocks: no compression, nothing to
    /// depend on).
    pub fn png(&self) -> Vec<u8> {
        let (w, h) = (self.width, self.height());
        let rgb = self.rgb();
        // the scanlines, each after its filter byte (0, none)
        let mut raw = Vec::with_capacity(h * (3 * w + 1));
        for row in rgb.chunks(3 * w) {
            raw.push(0);
            raw.extend_from_slice(row);
        }
        // zlib: header, stored blocks of up to 65535 bytes, Adler-32
        let mut z = vec![0x78, 0x01];
        let blocks: Vec<&[u8]> = raw.chunks(65535).collect();
        for (k, b) in blocks.iter().enumerate() {
            z.push(u8::from(k + 1 == blocks.len()));
            let len = b.len() as u16;
            z.extend_from_slice(&len.to_le_bytes());
            z.extend_from_slice(&(!len).to_le_bytes());
            z.extend_from_slice(b);
        }
        let (mut a, mut bsum) = (1u32, 0u32);
        for &x in &raw {
            a = (a + x as u32) % 65521;
            bsum = (bsum + a) % 65521;
        }
        z.extend_from_slice(&(bsum << 16 | a).to_be_bytes());
        fn crc(data: &[u8]) -> u32 {
            let mut c = !0u32;
            for &b in data {
                c ^= b as u32;
                for _ in 0..8 {
                    c = if c & 1 != 0 {
                        0xEDB8_8320 ^ (c >> 1)
                    } else {
                        c >> 1
                    };
                }
            }
            !c
        }
        let mut out = b"\x89PNG\r\n\x1a\n".to_vec();
        let mut chunk = |kind: &[u8], data: &[u8]| {
            out.extend_from_slice(&(data.len() as u32).to_be_bytes());
            let mut body = kind.to_vec();
            body.extend_from_slice(data);
            out.extend_from_slice(&body);
            out.extend_from_slice(&crc(&body).to_be_bytes());
        };
        let mut ihdr = Vec::new();
        ihdr.extend_from_slice(&(w as u32).to_be_bytes());
        ihdr.extend_from_slice(&(h as u32).to_be_bytes());
        ihdr.extend_from_slice(&[8, 2, 0, 0, 0]); // 8 bits, RGB
        chunk(b"IHDR", &ihdr);
        chunk(b"IDAT", &z);
        chunk(b"IEND", &[]);
        out
    }

    /// The flash address at pixel (x, y).
    pub fn address(&self, x: usize, y: usize) -> u32 {
        ((y * self.width + x) as u32) * self.per
    }
}

/// Classes `flash`, `per` bytes a pixel and `width` pixels a row, with the halfwords in
/// `executed` (flash addresses of instructions run), the calibration data of `a2l`, and
/// the maps in `catalog`.
pub fn build(
    flash: &[u8],
    executed: &[u32],
    a2l: Option<&Description>,
    catalog: &[Found],
    per: u32,
    width: usize,
) -> FlashMap {
    let n = flash.len();
    // one class per byte first
    let mut class = vec![Class::Data; n];
    for (k, b) in flash.iter().enumerate() {
        if *b == 0xFF {
            class[k] = Class::Erased;
        }
    }
    let mut in_a2l = vec![false; n];
    if let Some(d) = a2l {
        for (a, b, _) in d.calibration_ranges() {
            for k in a as usize..(b as usize).min(n) {
                in_a2l[k] = true;
                class[k] = Class::A2lOnly;
            }
        }
    }
    let mut described = 0;
    for f in catalog {
        let m = &f.map;
        let z = m.z.len() as u32 * m.cell.bytes();
        let ranges = [
            (m.x_at, m.x.len() as u32 * 4),
            (m.y_at, m.y.len() as u32 * 4),
            (m.z_at, z),
        ];
        let cells = (m.z_at as usize..(m.z_at + z) as usize).filter(|&k| k < n);
        if a2l.is_some() && cells.clone().any(|k| in_a2l[k]) {
            described += 1;
        }
        for (a, len) in ranges {
            if len == 0 {
                continue;
            }
            for k in a as usize..((a + len) as usize).min(n) {
                class[k] = if in_a2l[k] {
                    Class::MapInA2l
                } else {
                    Class::MapNotInA2l
                };
            }
        }
    }
    for &a in executed {
        if let Some(c) = class.get_mut(a as usize..(a as usize + 2).min(n)) {
            c.fill(Class::Executed);
        }
    }
    let mut bytes = [0usize; 6];
    for c in &class {
        bytes[*c as usize] += 1;
    }
    let pixels = class
        .chunks(per as usize)
        .map(|c| *c.iter().min().expect("a chunk is never empty"))
        .collect();
    FlashMap {
        per,
        width,
        pixels,
        bytes,
        maps: (catalog.len(), described),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn classes_follow_their_priority() {
        let mut flash = vec![0xFFu8; 64];
        flash[0..16].fill(0x11);
        flash[32..48].fill(0x22);
        let a2l = crate::a2l::read(
            "/begin RECORD_LAYOUT R FNC_VALUES 1 UBYTE ROW_DIR DIRECT /end RECORD_LAYOUT
             /begin CHARACTERISTIC K \"\" VAL_BLK 0x20 R 0 NO_COMPU_METHOD 0 1 NUMBER 8 /end CHARACTERISTIC",
        );
        let fm = build(&flash, &[0, 2], Some(&a2l), &[], 8, 4);
        assert_eq!(
            fm.pixels,
            [
                Class::Executed,
                Class::Data,
                Class::Erased,
                Class::Erased,
                Class::A2lOnly,
                Class::Data,
                Class::Erased,
                Class::Erased
            ]
        );
        assert_eq!(fm.height(), 2);
        assert_eq!(fm.bytes[Class::Executed as usize], 4);
        assert_eq!(fm.bytes[Class::A2lOnly as usize], 8);
        assert_eq!(fm.address(1, 1), 40);
        assert_eq!(fm.rgb().len(), 4 * 2 * 3);
        let png = fm.png();
        assert_eq!(&png[..8], b"\x89PNG\r\n\x1a\n");
        assert_eq!(&png[png.len() - 8..png.len() - 4], b"IEND");
    }
}
