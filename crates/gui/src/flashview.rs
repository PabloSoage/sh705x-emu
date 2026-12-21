//! The flash map window: the whole flash as a picture, a pixel for every 16 bytes, with
//! the code executed since it opened, the calibration data the imported ASAP2 files
//! describe, and the maps found by their descriptors, green where the A2L covers them and
//! yellow where it does not. Hovering names the address and the A2L object there; a click
//! shows the code there.

use eframe::egui::{self, Color32, ColorImage, TextureHandle, TextureOptions};
use session::a2l::Description;
use session::flashmap::{Class, FlashMap, build};
use session::maps::Found;
use std::sync::Arc;
use std::time::{Duration, Instant};

/// Bytes a pixel stands for.
const PER: u32 = 16;
/// Pixels a row.
const WIDTH: usize = 512;

/// The window's state.
#[derive(Default)]
pub struct FlashView {
    /// The maps of the flash, found once.
    catalog: Option<Arc<Vec<Found>>>,
    /// The picture, as last built.
    map: Option<FlashMap>,
    texture: Option<TextureHandle>,
    /// What it was built from: instructions covered, A2L objects, flash bytes' address.
    built_from: (usize, usize, usize),
    built_at: Option<Instant>,
}

/// Draws the window's contents. Returns an address clicked, to show the code there.
pub fn show(
    ui: &mut egui::Ui,
    v: &mut FlashView,
    flash: &Arc<Vec<u8>>,
    covered: Option<&Arc<Vec<u32>>>,
    a2l: Option<&Description>,
) -> Option<u32> {
    let catalog = v
        .catalog
        .get_or_insert_with(|| Arc::new(session::maps::catalog(flash)))
        .clone();
    let key = (
        covered.map_or(0, |c| c.len()),
        a2l.map_or(0, |d| d.characteristics.len() + d.axis_objects.len()),
        Arc::as_ptr(flash) as usize,
    );
    let stale = v
        .built_at
        .is_none_or(|t| t.elapsed() > Duration::from_secs(1));
    if v.map.is_none() || (key != v.built_from && stale) {
        let none = Vec::new();
        let m = build(
            flash,
            covered.map_or(&none, |c| c.as_ref()),
            a2l,
            &catalog,
            PER,
            WIDTH,
        );
        let img = ColorImage::from_rgb([m.width, m.height()], &m.rgb());
        v.texture = Some(
            ui.ctx()
                .load_texture("flash-map", img, TextureOptions::NEAREST),
        );
        v.map = Some(m);
        v.built_from = key;
        v.built_at = Some(Instant::now());
    }
    let (Some(m), Some(tex)) = (&v.map, &v.texture) else {
        return None;
    };
    ui.horizontal_wrapped(|ui| {
        for c in Class::ALL {
            let [r, g, b] = c.rgb();
            ui.label(egui::RichText::new("■").color(Color32::from_rgb(r, g, b)));
            ui.label(format!(
                "{} {:.1} %",
                c.label(),
                100.0 * m.bytes[c as usize] as f64 / flash.len() as f64
            ));
        }
    });
    ui.label(format!(
        "{} maps found by their descriptors{}; a row is {} KB, a pixel {PER} bytes. {}",
        m.maps.0,
        if a2l.is_some() {
            format!(", {} of them described by the A2L", m.maps.1)
        } else {
            " (import an A2L to see what it covers)".into()
        },
        WIDTH as u32 * PER / 1024,
        if covered.is_some() {
            "Code: what ran since the window opened."
        } else {
            ""
        }
    ));
    let avail = ui.available_width();
    let scale = (avail / m.width as f32).max(1.0);
    let size = egui::vec2(m.width as f32 * scale, m.height() as f32 * scale);
    let r = ui.add(egui::Image::new((tex.id(), size)).sense(egui::Sense::click()));
    let at = r.hover_pos().map(|p| {
        let x = ((p.x - r.rect.left()) / scale) as usize;
        let y = ((p.y - r.rect.top()) / scale) as usize;
        m.address(x.min(m.width - 1), y)
    });
    if let Some(a) = at
        && (a as usize) < flash.len()
    {
        let k = (a / PER) as usize;
        let class = m.pixels.get(k).copied();
        let name = a2l.and_then(|d| {
            d.calibration_ranges()
                .into_iter()
                .find(|(s, e, _)| *s < a + PER && *e > a)
                .map(|(s, _, n)| format!("{n} (0x{s:06X})"))
        });
        let text = format!(
            "0x{a:06X}: {}{}",
            class.map_or("", Class::label),
            name.map_or_else(String::new, |n| format!("\n{n}"))
        );
        r.clone().on_hover_text_at_pointer(text);
        if r.clicked() {
            return Some(a);
        }
    }
    None
}
