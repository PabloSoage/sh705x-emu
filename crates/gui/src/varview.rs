//! The Variables and Plot tabs: RAM variables by the names of an imported ASAP2 file (or
//! by address), a watch list grown from the window with their values as the ECU runs, and
//! a chart of the watched ones over ECU time.

use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, Sense, Stroke, Vec2};
use session::a2l::{Datatype, Measurement};
use session::watch::{Watchlist, at_address};
use std::sync::Mutex;

/// Matches listed for a search, at most.
const MATCHES: usize = 200;
/// Time windows offered, s of ECU time.
const WINDOWS: [f64; 5] = [1.0, 5.0, 10.0, 20.0, 40.0];
/// Types offered for a variable by address.
const TYPES: [(Datatype, &str); 7] = [
    (Datatype::F32, "f32"),
    (Datatype::U8, "u8"),
    (Datatype::I8, "i8"),
    (Datatype::U16, "u16"),
    (Datatype::I16, "i16"),
    (Datatype::U32, "u32"),
    (Datatype::I32, "i32"),
];
/// Colours of the traces, in turn.
const COLORS: [Color32; 6] = [
    Color32::from_rgb(90, 170, 255),
    Color32::from_rgb(255, 170, 60),
    Color32::from_rgb(110, 210, 110),
    Color32::from_rgb(230, 100, 100),
    Color32::from_rgb(190, 130, 255),
    Color32::from_rgb(220, 220, 90),
];

/// What the viewer has chosen.
pub struct VarView {
    /// Text looked for in the names and descriptions.
    pub find: String,
    /// An address for a variable without a name, hex.
    addr: String,
    /// Its type, an index into [`TYPES`].
    kind: usize,
    /// The plot's window, an index into [`WINDOWS`].
    window: usize,
}

impl Default for VarView {
    fn default() -> Self {
        Self {
            find: String::new(),
            addr: String::new(),
            kind: 0,
            window: 1,
        }
    }
}

fn number(v: f64) -> String {
    if v.is_nan() {
        "—".into()
    } else if v == v.trunc() && v.abs() < 1e9 {
        format!("{v}")
    } else {
        format!("{v:.4}")
    }
}

/// The Variables tab: the watch list, then what the search finds among `known`.
pub fn variables(
    ui: &mut egui::Ui,
    v: &mut VarView,
    known: &[Measurement],
    list: &Mutex<Watchlist>,
) {
    ui.horizontal(|ui| {
        ui.label("Find");
        ui.add(
            egui::TextEdit::singleline(&mut v.find)
                .hint_text("name or description")
                .desired_width(200.0),
        );
        ui.separator();
        ui.label("or address");
        ui.add(
            egui::TextEdit::singleline(&mut v.addr)
                .hint_text("FFFEB7E4")
                .desired_width(80.0),
        );
        egui::ComboBox::from_id_salt("var-type")
            .width(50.0)
            .selected_text(TYPES[v.kind].1)
            .show_ui(ui, |ui| {
                for (k, (_, name)) in TYPES.iter().enumerate() {
                    ui.selectable_value(&mut v.kind, k, *name);
                }
            });
        let a = u32::from_str_radix(v.addr.trim().trim_start_matches("0x"), 16).ok();
        if ui
            .add_enabled(a.is_some(), egui::Button::new("Watch"))
            .clicked()
            && let Some(a) = a
        {
            list.lock()
                .expect("watch lock")
                .add(at_address(a, TYPES[v.kind].0));
        }
    });
    if known.is_empty() {
        ui.weak("Import an ASAP2 file (.a2l) in the maps window, or at the start, to find variables by name.");
    }
    egui::ScrollArea::vertical()
        .id_salt("variables")
        .show(ui, |ui| {
            let mut wl = list.lock().expect("watch lock");
            let mut remove = None;
            egui::Grid::new("watch-grid")
                .striped(true)
                .num_columns(6)
                .show(ui, |ui| {
                    for h in ["plot", "name", "value", "unit", "address", ""] {
                        ui.strong(h);
                    }
                    ui.end_row();
                    for (i, w) in wl.vars.iter_mut().enumerate() {
                        ui.checkbox(&mut w.plotted, "");
                        ui.label(&w.var.name).on_hover_text(&w.var.description);
                        ui.monospace(number(w.value));
                        ui.label(&w.var.unit);
                        ui.monospace(format!("{:08X} {:?}", w.var.address, w.var.datatype));
                        if ui
                            .small_button("×")
                            .on_hover_text("Stop watching")
                            .clicked()
                        {
                            remove = Some(i);
                        }
                        ui.end_row();
                    }
                });
            if let Some(i) = remove {
                wl.remove(i);
            }
            let find = v.find.trim().to_lowercase();
            if find.is_empty() {
                return;
            }
            ui.separator();
            let found: Vec<&Measurement> = known
                .iter()
                .filter(|m| {
                    m.name.to_lowercase().contains(&find)
                        || m.description.to_lowercase().contains(&find)
                })
                .take(MATCHES + 1)
                .collect();
            if found.is_empty() {
                ui.weak("No variable matches.");
            }
            for m in found.iter().take(MATCHES) {
                ui.horizontal(|ui| {
                    if ui.small_button("+").on_hover_text("Watch").clicked() {
                        wl.add((*m).clone());
                    }
                    ui.label(&m.name);
                    ui.weak(format!("{:08X} {}", m.address, m.unit));
                    if !m.description.is_empty() {
                        let d: String = m.description.chars().take(90).collect();
                        ui.weak(d);
                    }
                });
            }
            if found.len() > MATCHES {
                ui.weak(format!("… more than {MATCHES}: narrow the search."));
            }
        });
}

/// The Plot tab: each watched variable that is plotted, over the last window of ECU time.
pub fn plot(ui: &mut egui::Ui, v: &mut VarView, list: &Mutex<Watchlist>) {
    ui.horizontal(|ui| {
        ui.label("Last");
        for (k, w) in WINDOWS.iter().enumerate() {
            ui.selectable_value(&mut v.window, k, format!("{w} s"));
        }
        ui.weak("of ECU time; each variable on its own scale.");
    });
    let wl = list.lock().expect("watch lock");
    let shown: Vec<&session::watch::Watched> = wl.vars.iter().filter(|w| w.plotted).collect();
    if shown.is_empty() {
        ui.weak("Watch variables in the Variables tab to plot them here.");
        return;
    }
    let end = shown
        .iter()
        .filter_map(|w| w.history.back().map(|p| p.0))
        .fold(0.0, f64::max);
    let span = WINDOWS[v.window] * 1000.0;
    let start = end - span;
    let size = ui.available_size();
    let (rect, _) = ui.allocate_exact_size(size, Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 2.0, Color32::from_gray(18));
    let lane = rect.height() / shown.len() as f32;
    let label_w = 170.0;
    let x_of = |t: f64| {
        rect.left() + label_w + ((t - start) / span) as f32 * (rect.width() - label_w - 4.0)
    };
    for (k, w) in shown.iter().enumerate() {
        let color = COLORS[k % COLORS.len()];
        let top = rect.top() + lane * k as f32;
        let r = Rect::from_min_size(Pos2::new(rect.left(), top), Vec2::new(rect.width(), lane));
        if k > 0 {
            p.line_segment(
                [r.left_top(), r.right_top()],
                Stroke::new(1.0, Color32::from_gray(50)),
            );
        }
        let pts: Vec<(f64, f64)> = w
            .history
            .iter()
            .filter(|(t, y)| *t >= start && y.is_finite())
            .copied()
            .collect();
        let (lo, hi) = pts
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), (_, y)| {
                (a.min(*y), b.max(*y))
            });
        let (lo, hi) = if lo.is_finite() {
            if hi - lo < 1e-9 {
                (lo - 1.0, hi + 1.0)
            } else {
                (lo, hi)
            }
        } else {
            (0.0, 1.0)
        };
        let y_of = |y: f64| r.bottom() - 4.0 - ((y - lo) / (hi - lo)) as f32 * (r.height() - 8.0);
        let font = FontId::proportional(11.0);
        p.text(
            Pos2::new(r.left() + 4.0, r.top() + 2.0),
            Align2::LEFT_TOP,
            format!("{} {}", w.var.name, w.var.unit),
            font.clone(),
            color,
        );
        p.text(
            Pos2::new(r.left() + 4.0, r.center().y),
            Align2::LEFT_CENTER,
            number(w.value),
            FontId::monospace(12.0),
            Color32::WHITE,
        );
        p.text(
            Pos2::new(r.left() + label_w - 4.0, r.top() + 2.0),
            Align2::RIGHT_TOP,
            number(hi),
            font.clone(),
            Color32::GRAY,
        );
        p.text(
            Pos2::new(r.left() + label_w - 4.0, r.bottom() - 2.0),
            Align2::RIGHT_BOTTOM,
            number(lo),
            font,
            Color32::GRAY,
        );
        // one point a pixel column at most: the last value in it
        let mut line: Vec<Pos2> = Vec::new();
        for &(t, y) in &pts {
            let q = Pos2::new(x_of(t), y_of(y));
            match line.last_mut() {
                Some(l) if (l.x - q.x).abs() < 0.5 => *l = q,
                _ => line.push(q),
            }
        }
        if line.len() > 1 {
            p.add(egui::Shape::line(line, Stroke::new(1.5, color)));
        }
    }
    p.text(
        Pos2::new(rect.right() - 4.0, rect.bottom() - 2.0),
        Align2::RIGHT_BOTTOM,
        format!("{:.3} s", end / 1000.0),
        FontId::proportional(11.0),
        Color32::GRAY,
    );
}
