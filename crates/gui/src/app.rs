//! The window: controls, registers, code around the PC, memory, CAN, interrupts, the
//! A/D inputs as sliders, and an ELM327 console.

use crate::emu::{Cmd, MEM_WINDOW, Origin, PlantMode, Snapshot};
use eframe::egui::{self, Color32, RichText};
use sh2e::disasm;
use std::sync::mpsc::Sender;
use std::sync::{Arc, Mutex};

/// Which tab the bottom panel shows.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Tab {
    Memory,
    Can,
    Interrupts,
    Console,
    Variables,
    Plot,
}

/// The interface state.
pub struct App {
    shared: Arc<Mutex<Snapshot>>,
    cmds: Sender<Cmd>,
    flash: Arc<Vec<u8>>,
    /// The flash as loaded, before any cell was changed.
    original: Arc<Vec<u8>>,
    breakpoints: Vec<u32>,
    tab: Tab,
    mem_text: String,
    bp_text: String,
    elm_text: String,
    /// Disassembly follows the PC, or stays at `code_at`.
    follow: bool,
    code_at: u32,
    code_text: String,
    /// The engine view's window is open.
    engine_view: bool,
    /// What it shows.
    pub(crate) view: crate::view::Settings,
    /// Asked to power off and go back to the load screen.
    pub back: bool,
    /// The maps window is open (and the maps traced).
    maps_view: bool,
    /// What it shows.
    pub(crate) maps: crate::mapview::MapView,
    /// Every map and curve found by scanning the whole flash (referenced or not), built
    /// once the maps window is first opened.
    catalog: Option<Arc<Vec<session::maps::Found>>>,
    /// The oscilloscope window is open (and the pins watched).
    scope_view: bool,
    /// What it shows.
    scope: crate::oscview::OscView,
    /// The windows opened at the start stand side by side, clear of the code.
    tiled: bool,
    /// Frames left before they open, for the main window to take its size.
    settle: u8,
    /// The plugins window is open.
    pub plugins_view: bool,
    /// Its state.
    plugins: crate::pluginview::PluginView,
    /// The RAM variables the imported ASAP2 files describe, to watch by name.
    pub(crate) a2l_vars: Arc<Vec<session::a2l::Measurement>>,
    /// What the Variables and Plot tabs show.
    pub(crate) vars: crate::varview::VarView,
    /// What the imported ASAP2 files describe, together.
    pub(crate) a2l_desc: Option<Arc<session::a2l::Description>>,
    /// The flash map window is open (and the code run recorded).
    pub(crate) flash_view: bool,
    /// Its state.
    flashmap: crate::flashview::FlashView,
}

impl App {
    /// An interface on the emulation thread behind `shared` and `cmds`.
    pub fn new(shared: Arc<Mutex<Snapshot>>, cmds: Sender<Cmd>, flash: Arc<Vec<u8>>) -> Self {
        let model = shared.lock().expect("snapshot lock").model;
        Self {
            shared,
            cmds,
            original: flash.clone(),
            flash,
            breakpoints: Vec::new(),
            tab: Tab::Console,
            mem_text: format!("{:08X}", model.spec().ram_base),
            bp_text: String::new(),
            elm_text: "0100".to_string(),
            follow: true,
            code_at: 0,
            code_text: String::new(),
            engine_view: false,
            view: Default::default(),
            back: false,
            maps_view: false,
            maps: Default::default(),
            catalog: None,
            scope_view: false,
            scope: Default::default(),
            tiled: false,
            settle: 0,
            plugins_view: false,
            plugins: Default::default(),
            a2l_vars: Arc::default(),
            vars: Default::default(),
            a2l_desc: None,
            flash_view: false,
            flashmap: Default::default(),
        }
    }

    pub(crate) fn send(&self, c: Cmd) {
        let _ = self.cmds.send(c);
    }

    /// Names what an ASAP2 file describes, and keeps its variables to watch by name.
    pub(crate) fn import_a2l(&mut self, a: session::names::A2l) {
        let d = Arc::make_mut(self.a2l_desc.get_or_insert_with(Arc::default));
        d.characteristics
            .extend(a.description.characteristics.iter().cloned());
        d.axis_objects
            .extend(a.description.axis_objects.iter().cloned());
        let vars = Arc::make_mut(&mut self.a2l_vars);
        for m in &a.description.measurements {
            if !vars
                .iter()
                .any(|v| v.name == m.name && v.address == m.address)
            {
                vars.push(m.clone());
            }
        }
        self.send(Cmd::ImportA2l(a));
    }

    /// Opens these windows, side by side to the right of the code.
    pub(crate) fn show(&mut self, engine: bool, maps: bool, scope: bool) {
        self.tiled = engine || maps || scope;
        self.settle = 10;
        self.engine_view = engine;
        self.maps_view = maps;
        self.scope_view = scope;
        if maps {
            self.send(Cmd::TraceMaps(true));
        }
        if scope {
            self.send(Cmd::ScopePins(true));
        }
    }

    /// Where a window starts: `usual`, or tiled, in the part of the screen from (`x0`, `y0`)
    /// to (1, `y1`), as fractions.
    fn place(
        &self,
        ctx: &egui::Context,
        usual: egui::Rect,
        (x0, y0, y1): (f32, f32, f32),
    ) -> egui::Rect {
        if !self.tiled {
            return usual;
        }
        let r = ctx.content_rect();
        let mut max = r.lerp_inside(egui::vec2(0.99, y1));
        // On a wide screen the engine's panel stays in sight too.
        if r.width() >= 1700.0 {
            max.x = r.right() - 310.0;
        }
        egui::Rect::from_min_max(r.lerp_inside(egui::vec2(x0, y0)), max)
    }

    /// Changes calibration bytes in the emulated ECU, and in this side's copy of the
    /// flash and of the maps found in it, so the code view, the catalogue and a saved
    /// flash show the change.
    fn poke(&mut self, writes: Vec<(u32, u8)>) {
        let flash = Arc::make_mut(&mut self.flash);
        let mut touched = Vec::new();
        for &(a, b) in &writes {
            if let Some(x) = flash.get_mut(a as usize) {
                *x = b;
                touched.push(a);
            }
        }
        if let Some(catalog) = self.catalog.as_mut() {
            let flash = &self.flash;
            let read = |a: u32| flash.get(a as usize).copied().unwrap_or(0);
            for f in Arc::make_mut(catalog).iter_mut() {
                let m = &f.map;
                let end = m.z_at.wrapping_add(m.z.len() as u32 * m.cell.bytes());
                if !touched.iter().any(|&a| a >= m.z_at && a < end) {
                    continue;
                }
                let again = if m.dims() == 3 {
                    session::maps::Map::read3d(&read, m.desc)
                } else {
                    session::maps::Map::read2d(&read, m.desc)
                };
                if let Some(again) = again {
                    f.map = again;
                }
            }
        }
        self.send(Cmd::Poke(writes));
    }

    fn word(&self, addr: u32) -> Option<u16> {
        let a = addr as usize;
        (a + 1 < self.flash.len()).then(|| u16::from_be_bytes([self.flash[a], self.flash[a + 1]]))
    }

    fn toggle_breakpoint(&mut self, addr: u32) {
        if let Some(i) = self.breakpoints.iter().position(|&b| b == addr) {
            self.breakpoints.remove(i);
        } else {
            self.breakpoints.push(addr);
        }
        self.send(Cmd::Breakpoints(self.breakpoints.clone()));
    }
}

/// The slow-motion speeds offered.
const SPEEDS: [f64; 4] = [1.0, 0.1, 0.01, 0.001];

fn speed_name(v: f64) -> String {
    format!("×{v}")
}

fn rect(x: f32, y: f32, w: f32, h: f32) -> egui::Rect {
    egui::Rect::from_min_size(egui::pos2(x, y), egui::vec2(w, h))
}

fn hex(s: &str) -> Option<u32> {
    u32::from_str_radix(
        s.trim().trim_start_matches("0x").trim_start_matches("H'"),
        16,
    )
    .ok()
}

impl App {
    /// Draws the whole window from the latest snapshot.
    pub fn draw(&mut self, root: &mut egui::Ui) {
        let s = self.shared.lock().expect("snapshot lock").clone();
        root.ctx()
            .request_repaint_after(std::time::Duration::from_millis(33));
        self.settle = self.settle.saturating_sub(1);
        let windows = self.settle == 0;

        egui::Panel::top("controls").show(root, |ui| {
            ui.horizontal(|ui| {
                if ui
                    .button("⏏ Images…")
                    .on_hover_text("Power off and choose other flash and EEPROM images")
                    .clicked()
                {
                    self.back = true;
                }
                ui.separator();
                if s.running {
                    if ui.button("⏸ Pause").clicked() {
                        self.send(Cmd::Pause);
                    }
                } else if ui.button("▶ Run").clicked() {
                    self.send(Cmd::Run);
                }
                for n in [1u64, 100, 10_000] {
                    if ui
                        .add_enabled(!s.running, egui::Button::new(format!("Step {n}")))
                        .clicked()
                    {
                        self.send(Cmd::Step(n));
                    }
                }
                if ui
                    .add_enabled(
                        !s.running && s.next_edge.is_some(),
                        egui::Button::new("Next edge"),
                    )
                    .on_hover_text("Run until the next crank or cam edge has reached the chip")
                    .clicked()
                {
                    self.send(Cmd::NextEdge);
                }
                if ui
                    .add_enabled(
                        !s.running && s.crank_angle.is_some(),
                        egui::Button::new("Next tooth"),
                    )
                    .on_hover_text("Run until the crankshaft reaches the next 6° tooth position")
                    .clicked()
                {
                    self.send(Cmd::NextTooth);
                }
                ui.add_enabled_ui(s.model == sh7059::Model::Sh7059, |ui| {
                    ui.toggle_value(&mut self.engine_view, "Engine view")
                        .on_hover_text("The wheels, the cylinders and the history of what the firmware asks for and gets");
                });
                if ui
                    .toggle_value(&mut self.scope_view, "Scope")
                    .on_hover_text("The pins as waveforms: crank, cam, MAF, PWM and one-shot outputs")
                    .changed()
                {
                    self.send(Cmd::ScopePins(self.scope_view));
                }
                if ui
                    .toggle_value(&mut self.flash_view, "Flash map")
                    .on_hover_text("The whole flash: code run, the A2L's calibration data, the maps found")
                    .changed()
                {
                    self.send(Cmd::Coverage(self.flash_view));
                }
                ui.toggle_value(&mut self.plugins_view, "Plugins")
                    .on_hover_text("Plugins: WebAssembly modules beside the ECU, on its bus and in its memory");
                ui.add_enabled_ui(s.model == sh7059::Model::Sh7059, |ui| {
                    if ui
                        .toggle_value(&mut self.maps_view, "Maps")
                        .on_hover_text("The calibration maps the firmware reads, as it reads them")
                        .changed()
                    {
                        self.send(Cmd::TraceMaps(self.maps_view));
                    }
                });
                let mut rt = s.real_time;
                if ui.checkbox(&mut rt, "Real time").changed() {
                    self.send(Cmd::RealTime(rt));
                }
                ui.add_enabled_ui(s.real_time, |ui| {
                    egui::ComboBox::from_id_salt("speed")
                        .selected_text(speed_name(s.speed))
                        .show_ui(ui, |ui| {
                            for v in SPEEDS {
                                if ui.selectable_label(s.speed == v, speed_name(v)).clicked() {
                                    self.send(Cmd::Speed(v));
                                }
                            }
                        })
                        .response
                        .on_hover_text("Slow motion: ECU time per wall-clock time");
                });
                ui.separator();
                let ms = s.cpu.cycles as f64 / 80_000.0;
                ui.label(format!(
                    "{} instructions · {:.3} s emulated · ×{:.2} real time",
                    s.cpu.instructions,
                    ms / 1000.0,
                    s.rt_factor
                ));
                ui.label(s.model.name());
                if s.model == sh7059::Model::Sh7058 {
                    ui.label(format!(
                        "WDT resets {} · {:?} · unsupported {}",
                        s.reset_count, s.last_reset, s.unsupported_accesses
                    ));
                }
                if let Some(on) = s.native {
                    let (text, why) = if !on {
                        (
                            RichText::new("native code: off").weak(),
                            "Something has to see every instruction (breakpoints, the \
                             maps view, a plugin's probes): the firmware is interpreted \
                             until it is closed.",
                        )
                    } else {
                        (
                            RichText::new("native code"),
                            "The firmware runs from the library sh705x aot-compile built \
                             for this flash: the same results as interpreted, faster.",
                        )
                    };
                    ui.label(text).on_hover_text(why);
                }
                if let Some(stop) = s.stop {
                    ui.label(RichText::new(format!("stopped: {stop:?}")).color(Color32::YELLOW));
                }
            });
        });

        if self.engine_view && windows && s.model == sh7059::Model::Sh7059 {
            let mut open = true;
            let now_us = s.cpu.cycles as f64 / 80.0;
            let r = self.place(
                root.ctx(),
                rect(200.0, 60.0, 1000.0, 640.0),
                (0.37, 0.05, 0.43),
            );
            egui::Window::new("Engine view")
                .open(&mut open)
                .default_rect(r)
                .vscroll(self.tiled)
                .show(root.ctx(), |ui| {
                    let scope = s.scope.lock().expect("scope lock");
                    crate::view::show(ui, &scope, &mut self.view, now_us);
                });
            self.engine_view = open;
        }

        if self.flash_view {
            let mut open = true;
            let mut clicked = None;
            egui::Window::new("Flash map")
                .open(&mut open)
                .default_size([820.0, 420.0])
                .default_pos([240.0, 90.0])
                .vscroll(true)
                .show(root.ctx(), |ui| {
                    clicked = crate::flashview::show(
                        ui,
                        &mut self.flashmap,
                        &self.flash,
                        s.covered.as_ref(),
                        self.a2l_desc.as_deref(),
                    );
                });
            if let Some(a) = clicked {
                self.follow = false;
                self.code_at = a & !1;
                self.code_text = format!("{:08X}", self.code_at);
            }
            if !open {
                self.flash_view = false;
                self.send(Cmd::Coverage(false));
            }
        }

        if self.plugins_view {
            let mut open = true;
            egui::Window::new("Plugins")
                .open(&mut open)
                .default_size([760.0, 560.0])
                .default_pos([260.0, 80.0])
                .vscroll(true)
                .show(root.ctx(), |ui| {
                    crate::pluginview::show(
                        ui,
                        &s.plugins,
                        s.plugin_note.as_deref(),
                        &mut self.plugins,
                        &self.cmds,
                    );
                });
            self.plugins_view = open;
        }

        if self.scope_view && windows {
            let mut open = true;
            let r = self.place(
                root.ctx(),
                rect(140.0, 70.0, 1150.0, 620.0),
                (0.37, 0.30, 0.95),
            );
            egui::Window::new("Oscilloscope")
                .open(&mut open)
                .default_rect(r)
                .show(root.ctx(), |ui| match &s.osc {
                    Some(o) => {
                        let o = o.lock().expect("oscilloscope lock");
                        crate::oscview::show(ui, &o, &mut self.scope);
                    }
                    None => {
                        ui.label("Starting…");
                    }
                });
            if !open {
                self.scope_view = false;
                self.send(Cmd::ScopePins(false));
            }
        }

        if self.maps_view && windows && s.model == sh7059::Model::Sh7059 {
            // Scan the whole flash once for every map and curve descriptor, the first time
            // the window opens; the browser lists all of them, read by the firmware or not.
            if self.catalog.is_none() {
                let flash = self.flash.clone();
                self.catalog = Some(Arc::new(session::maps::catalog(&flash)));
            }
            let catalog = self.catalog.clone().expect("catalog built");
            let mut open = true;
            let mut actions = Vec::new();
            let r = self.place(
                root.ctx(),
                rect(160.0, 40.0, 1150.0, 720.0),
                (0.37, 0.47, 0.97),
            );
            egui::Window::new("Maps")
                .open(&mut open)
                .default_rect(r)
                .vscroll(self.tiled)
                .show(root.ctx(), |ui| match &s.maps {
                    Some(t) => {
                        let t = t.lock().expect("map trace lock");
                        actions = crate::mapview::show(ui, &t, &mut self.maps, s.watch, &catalog);
                    }
                    None => {
                        ui.label("Finding the interpolation routines in the flash…");
                    }
                });
            for a in actions {
                match a {
                    crate::mapview::Action::GoTo(at) => {
                        self.follow = false;
                        self.code_at = at & !1;
                        self.code_text = format!("{at:08X}");
                    }
                    crate::mapview::Action::Break(d) => {
                        self.send(Cmd::BreakOnMap(d));
                        if d.is_some() {
                            self.send(Cmd::Run);
                        }
                    }
                    crate::mapview::Action::Name(p) => self.send(Cmd::NameVariables(p)),
                    crate::mapview::Action::Labels(l) => self.send(Cmd::LabelMaps(l)),
                    crate::mapview::Action::A2l(a) => self.import_a2l(a),
                    crate::mapview::Action::BreakTest(i) => {
                        self.send(Cmd::BreakOnTest(i));
                        if i.is_some() {
                            self.send(Cmd::Run);
                        }
                    }
                    crate::mapview::Action::ReadCodes => self.send(Cmd::ReadCodes),
                    crate::mapview::Action::Texts(t) => self.send(Cmd::DescribeCodes(t)),
                    crate::mapview::Action::Edit(writes) => self.poke(writes),
                    crate::mapview::Action::Revert(spans) => {
                        let mut writes = Vec::new();
                        for (to, from, n) in spans {
                            for k in 0..n {
                                if let Some(&b) = self.original.get(from.wrapping_add(k) as usize) {
                                    writes.push((to.wrapping_add(k), b));
                                }
                            }
                        }
                        self.poke(writes);
                    }
                    crate::mapview::Action::SaveFlash => {
                        if let Some(path) = rfd::FileDialog::new()
                            .set_title("Save the changed flash")
                            .set_file_name("flash-edited.bin")
                            .save_file()
                        {
                            let _ = std::fs::write(path, self.flash.as_slice());
                        }
                    }
                }
            }
            if !open {
                self.maps_view = false;
                self.send(Cmd::TraceMaps(false));
            }
        }

        egui::Panel::left("registers").show(root, |ui| {
            ui.heading("CPU");
            let c = &s.cpu;
            egui::Grid::new("regs").striped(true).show(ui, |ui| {
                #[allow(clippy::needless_range_loop)] // the index is also the register number
                for k in 0..16 {
                    ui.monospace(format!("R{k}"));
                    ui.monospace(format!("{:08X}", c.r[k]));
                    if k % 2 == 1 {
                        ui.end_row();
                    }
                }
                for (name, v) in [
                    ("PC", c.pc),
                    ("PR", c.pr),
                    ("SR", c.sr),
                    ("GBR", c.gbr),
                    ("VBR", c.vbr),
                    ("MACH", c.mach),
                    ("MACL", c.macl),
                    ("FPUL", c.fpul),
                    ("FPSCR", c.fpscr),
                ] {
                    ui.monospace(name);
                    ui.monospace(format!("{v:08X}"));
                    ui.end_row();
                }
            });
            ui.monospace(format!(
                "T={} S={} Q={} M={} I={}{}",
                c.sr & 1,
                (c.sr >> 1) & 1,
                (c.sr >> 8) & 1,
                (c.sr >> 9) & 1,
                c.interrupt_mask(),
                if c.sleeping { "  asleep" } else { "" }
            ));
            ui.separator();
            ui.label("FPU");
            egui::Grid::new("fregs").show(ui, |ui| {
                #[allow(clippy::needless_range_loop)] // the index is also the register number
                for k in 0..16 {
                    ui.monospace(format!("FR{k}"));
                    ui.monospace(format!("{:.6e}", f32::from_bits(c.fr[k])));
                    if k % 2 == 1 {
                        ui.end_row();
                    }
                }
            });
            ui.separator();
            ui.label("SCI bytes sent / received");
            for (k, (tx, rx)) in s.sci.iter().enumerate() {
                if *tx > 0 {
                    ui.monospace(format!("SCI{k}: {tx} / {rx}"));
                }
            }
        });

        egui::Panel::right("sensors").show(root, |ui| {
            ui.heading(match s.model {
                sh7059::Model::Sh7058 => "Chip inputs",
                sh7059::Model::Sh7059 => "Engine",
            });
            egui::ScrollArea::vertical().show(ui, |ui| {
                if s.model == sh7059::Model::Sh7059 {
                    ui.horizontal(|ui| {
                        if ui.button("Ignition on").clicked() {
                            self.send(Cmd::Preset(false));
                        }
                        if ui.button("Idle").clicked() {
                            self.send(Cmd::Preset(true));
                        }
                    });
                    let mut rpm = s.engine.rpm;
                    ui.horizontal(|ui| {
                        ui.monospace(format!("{:<13}", "rpm"));
                        if ui
                            .add(egui::Slider::new(&mut rpm, 0.0..=5000.0).step_by(10.0))
                            .changed()
                        {
                            self.send(Cmd::Rpm(rpm));
                        }
                    });
                    if let Some(a) = s.crank_angle {
                        let tooth = (a.rem_euclid(360.0) / 6.0) as u32;
                        ui.monospace(format!(
                            "crank {a:6.1}° of 720, tooth {}",
                            if tooth < 56 { format!("{tooth:2} of 56") } else { "gap".into() }
                        ));
                    }
                    if let Some(e) = s.next_edge {
                        let pin = match e.pin {
                            sh7059::pins::Pin::Ti0(0) => "crank (TI0A)".to_string(),
                            sh7059::pins::Pin::Ti0(1) => "cam (TI0B)".to_string(),
                            sh7059::pins::Pin::Ti0(2) => "MAF (TI0C)".to_string(),
                            p => format!("{p:?}"),
                        };
                        ui.monospace(format!(
                            "next: {pin} {} in {:.1} µs",
                            if e.high { "rising" } else { "falling" },
                            e.at.saturating_sub(s.cpu.cycles) as f64 / 80.0
                        ));
                    }
                    ui.label("Plants around the ECU:");
                    ui.horizontal(|ui| {
                        for (mode, name, tip) in [
                            (PlantMode::Off, "Off", "The inputs are what the sensors are set to"),
                            (
                                PlantMode::Held,
                                "Held",
                                "SCV, EGR, fresh air and turbo close their loops; the speed is set here",
                            ),
                            (
                                PlantMode::Turning,
                                "On its torque",
                                "And the engine turns on the firmware's torque against the idling car's load",
                            ),
                        ] {
                            // Its torque is only known on the releases known.
                            if ui
                                .add_enabled_ui(s.known || mode != PlantMode::Turning, |ui| {
                                    ui.selectable_label(s.plant_mode == mode, name)
                                })
                                .inner
                                .on_hover_text(tip)
                                .on_disabled_hover_text("Where this firmware release keeps its torque is not known")
                                .clicked()
                                && s.plant_mode != mode
                            {
                                self.send(Cmd::Plants(mode));
                            }
                        }
                    });
                    if let Some(d) = &s.drive {
                        let pedal = d.pedal.map_or(String::new(), |p| format!(", pedal {p:.0} %"));
                        ui.label(if d.t < 0.0 {
                            format!("Drive: starts in {:.1} s of ECU time", -d.t)
                        } else {
                            format!(
                                "Drive: {:.1} of {:.1} s, {:.0} km/h{pedal}",
                                d.t.min(d.seconds),
                                d.seconds,
                                d.kmh
                            )
                        });
                    }
                    if let Some(p) = &s.plant {
                        let vgt = p.vgt_duty.unwrap_or(0.0) * 100.0;
                        let known = |v: f64, text: String| if v.is_nan() { "-".into() } else { text };
                        egui::Grid::new("plant").show(ui, |ui| {
                            for row in [
                                [
                                    ("torque", known(p.torque, format!("{:.1} N·m", p.torque))),
                                    ("fuel", known(p.quantity, format!("{:.2} mm3", p.quantity))),
                                ],
                                [
                                    ("boost", format!("{:.1} kPa", p.boost)),
                                    ("VGT", format!("{vgt:.1} %")),
                                ],
                                [
                                    ("EGR", format!("{:.1} %", p.egr)),
                                    ("air", format!("{:.2} g/s", p.maf)),
                                ],
                                [("SCV", format!("{:.0} mA", p.scv_ma)), ("", String::new())],
                            ] {
                                for (name, value) in row {
                                    ui.monospace(name);
                                    ui.monospace(value);
                                }
                                ui.end_row();
                            }
                        });
                        physics_panel(ui, p, (s.physics_feed, s.physics_shaft), &mut |c| self.send(c));
                    }
                    ui.label("Sensors as the ECU reports them:");
                    for &(key, value) in &s.engine.sensors.values {
                        let mut v = value;
                        let (range, unit) = sensor_range(key);
                        ui.horizontal(|ui| {
                            ui.monospace(format!("{key:<13}")).on_hover_text(
                                engine::sensors::input(key).map_or("mass air flow", |i| i.name),
                            );
                            if ui
                                .add(egui::Slider::new(&mut v, range).suffix(format!(" {unit}")))
                                .changed()
                            {
                                self.send(Cmd::Sensor(key, v));
                            }
                        });
                    }
                }
                let bare = s.model == sh7059::Model::Sh7058;
                egui::CollapsingHeader::new("Raw A/D codes").default_open(bare).show(ui, |ui| {
                    ui.label(if bare {
                        "10-bit codes (0–1023); no sensor is assigned."
                    } else {
                        "10-bit codes; AN14 is the ignition input (on above 229)."
                    });
                    #[allow(clippy::needless_range_loop)] // the index is also the channel number
                    for k in 0..32 {
                        let mut v = s.adc[k];
                        ui.horizontal(|ui| {
                            ui.monospace(format!("AN{k:<2}"));
                            if ui.add(egui::Slider::new(&mut v, 0..=1023)).changed() {
                                self.send(Cmd::Adc(k, v));
                            }
                        });
                    }
                });
            });
        });

        egui::Panel::bottom("tabs")
            .resizable(true)
            .default_size(260.0)
            .min_size(200.0)
            .show(root, |ui| {
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut self.tab, Tab::Console, "ELM327 console");
                    ui.selectable_value(&mut self.tab, Tab::Can, "CAN");
                    ui.selectable_value(&mut self.tab, Tab::Memory, "Memory");
                    ui.selectable_value(&mut self.tab, Tab::Interrupts, "Interrupts");
                    ui.selectable_value(&mut self.tab, Tab::Variables, "Variables");
                    ui.selectable_value(&mut self.tab, Tab::Plot, "Plot");
                });
                ui.separator();
                match self.tab {
                    Tab::Console => {
                        ui.horizontal(|ui| {
                            let r = ui.text_edit_singleline(&mut self.elm_text);
                            let enter =
                                r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
                            if ui.button("Send").clicked() || enter {
                                self.send(Cmd::Elm(self.elm_text.clone()));
                            }
                            ui.label("e.g. 0100, 010C, 03, 0902, ATSH7E0, 1A92");
                        });
                        egui::ScrollArea::vertical()
                            .id_salt("console")
                            .stick_to_bottom(true)
                            .show(ui, |ui| {
                                for l in &s.console {
                                    ui.monospace(l);
                                }
                            });
                    }
                    Tab::Can => {
                        egui::ScrollArea::vertical()
                            .id_salt("can")
                            .stick_to_bottom(true)
                            .show(ui, |ui| {
                                for e in &s.can {
                                    let text = e.text();
                                    let color = match e.from {
                                        Origin::Ecu => Color32::LIGHT_GRAY,
                                        Origin::Tool => Color32::LIGHT_BLUE,
                                        Origin::Node => Color32::LIGHT_GREEN,
                                    };
                                    ui.monospace(RichText::new(text).color(color));
                                }
                            });
                    }
                    Tab::Memory => {
                        ui.horizontal(|ui| {
                            ui.label("Address");
                            let r = ui.text_edit_singleline(&mut self.mem_text);
                            if r.lost_focus()
                                && let Some(a) = hex(&self.mem_text)
                            {
                                self.send(Cmd::Memory(a & !0xF));
                            }
                            ui.label("(peripheral registers show their last stored value)");
                        });
                        egui::ScrollArea::vertical()
                            .id_salt("memory")
                            .show(ui, |ui| {
                                for row in 0..MEM_WINDOW / 16 {
                                    let a = s.mem_addr.wrapping_add(row * 16);
                                    let b = &s.mem[(row * 16) as usize..(row * 16 + 16) as usize];
                                    let hexs: Vec<String> =
                                        b.iter().map(|x| format!("{x:02X}")).collect();
                                    let ascii: String = b
                                        .iter()
                                        .map(|&x| {
                                            if (0x20..0x7F).contains(&x) {
                                                x as char
                                            } else {
                                                '.'
                                            }
                                        })
                                        .collect();
                                    ui.monospace(format!("{a:08X}  {}  {ascii}", hexs.join(" ")));
                                }
                            });
                    }
                    Tab::Variables => {
                        crate::varview::variables(ui, &mut self.vars, &self.a2l_vars, &s.variables);
                    }
                    Tab::Plot => crate::varview::plot(ui, &mut self.vars, &s.variables),
                    Tab::Interrupts => {
                        egui::ScrollArea::vertical()
                            .id_salt("interrupts")
                            .show(ui, |ui| {
                                ui.label(
                                    "Highest priority first; the rate is over the last second \
                                     of ECU time.",
                                );
                                egui::Grid::new("interrupt-grid")
                                    .striped(true)
                                    .num_columns(5)
                                    .show(ui, |ui| {
                                        for h in ["level", "vector", "source", "taken", "per s"] {
                                            ui.strong(h);
                                        }
                                        ui.end_row();
                                        for i in &s.interrupts {
                                            ui.monospace(i.level.to_string());
                                            ui.monospace(format!("{:3}", i.vector));
                                            ui.monospace(&i.name);
                                            ui.monospace(i.taken.to_string());
                                            ui.monospace(format!("{:.1}", i.per_second));
                                            ui.end_row();
                                        }
                                    });
                            });
                    }
                }
            });

        egui::CentralPanel::default().show(root, |ui| {
            ui.horizontal(|ui| {
                ui.heading("Code");
                ui.checkbox(&mut self.follow, "follow PC");
                ui.label("at");
                let r = ui.text_edit_singleline(&mut self.code_text);
                if r.lost_focus()
                    && let Some(a) = hex(&self.code_text)
                {
                    self.code_at = a & !1;
                    self.follow = false;
                }
                ui.label("breakpoints");
                let r = ui.text_edit_singleline(&mut self.bp_text);
                if r.lost_focus()
                    && let Some(a) = hex(&self.bp_text)
                {
                    self.toggle_breakpoint(a & !1);
                    self.bp_text.clear();
                }
            });
            ui.label(format!(
                "Click an address to toggle a breakpoint. Set: {}",
                self.breakpoints
                    .iter()
                    .map(|b| format!("{b:08X}"))
                    .collect::<Vec<_>>()
                    .join(", ")
            ));
            ui.separator();
            let centre = if self.follow { s.cpu.pc } else { self.code_at };
            let start = centre.saturating_sub(2 * 16);
            egui::ScrollArea::vertical().show(ui, |ui| {
                for k in 0..64u32 {
                    let a = start + 2 * k;
                    let Some(code) = self.word(a) else {
                        ui.monospace(format!("{a:08X}  (not in flash)"));
                        break;
                    };
                    let text = disasm::disassemble(code, a);
                    let note = match disasm::literal(code, a) {
                        Some((l, 4)) => {
                            let v = (self.word(l).unwrap_or(0) as u32) << 16
                                | self.word(l + 2).unwrap_or(0) as u32;
                            format!("  ; = H'{v:08X}")
                        }
                        Some((l, _)) => format!("  ; = H'{:04X}", self.word(l).unwrap_or(0)),
                        None => String::new(),
                    };
                    let bp = self.breakpoints.contains(&a);
                    let line = format!(
                        "{} {a:08X}  {code:04X}  {text}{note}",
                        if bp { "●" } else { " " }
                    );
                    let mut rt = RichText::new(line).monospace();
                    if a == s.cpu.pc {
                        rt = rt.background_color(Color32::from_rgb(60, 60, 20));
                    }
                    if bp {
                        rt = rt.color(Color32::LIGHT_RED);
                    }
                    if ui
                        .add(egui::Label::new(rt).sense(egui::Sense::click()))
                        .clicked()
                    {
                        self.toggle_breakpoint(a);
                    }
                }
            });
        });
    }
}

/// The slider range of a sensor: what its curve can report, and the unit.
fn sensor_range(key: &str) -> (std::ops::RangeInclusive<f64>, &'static str) {
    match engine::sensors::input(key) {
        Some(i) => {
            let lo = i.curve.iter().map(|p| p.1).fold(f64::MAX, f64::min);
            let hi = i.curve.iter().map(|p| p.1).fold(f64::MIN, f64::max);
            (lo..=hi, i.unit)
        }
        None => {
            let hi = engine::curves::MAF.iter().map(|p| p.1).fold(0.0, f64::max);
            (0.0..=hi, "g/s")
        }
    }
}

/// The engine's physics beside the plants: what a model of the cylinder, the turbocharger,
/// the coolant and the oil gives on what the firmware asks for. None of it is measured.
pub(crate) fn physics_panel(
    ui: &mut egui::Ui,
    p: &engine::plants::State,
    (feed, shaft): (bool, bool),
    send: &mut dyn FnMut(Cmd),
) {
    egui::CollapsingHeader::new("Engine physics (a model, not measured)")
        .default_open(true)
        .show(ui, |ui| {
            let mut on = feed;
            if ui
                .checkbox(&mut on, "Feed the ECU its coolant and exhaust temperatures")
                .on_hover_text(
                    "The firmware reads the coolant and the two exhaust temperature sensors \
                     from this model instead of the values set below, so its protections act \
                     on them",
                )
                .changed()
            {
                send(Cmd::PhysicsFeed(on));
            }
            let mut turning = shaft;
            if ui
                .checkbox(&mut turning, "Boost from the turbocharger's own shaft")
                .on_hover_text(
                    "The boost comes from a shaft with its inertia, driven by the exhaust \
                     through the vanes, instead of the car's readings",
                )
                .changed()
            {
                send(Cmd::Physics(format!("shaft={}", turning as u8)));
            }
            let Some(t) = p.thermal else {
                return;
            };
            if let Some(s) = &p.physics {
                pressure_curve(ui, &s.cycle);
            }
            let num = |v: f64, unit: &str, digits: usize| {
                if v.is_finite() {
                    format!("{v:.digits$} {unit}")
                } else {
                    "-".into()
                }
            };
            egui::Grid::new("physics").striped(true).show(ui, |ui| {
                let mut rows: Vec<(&str, String, &str)> = Vec::new();
                if let Some(s) = &p.physics {
                    let c = &s.cycle;
                    let tb = &s.turbo;
                    rows.extend([
                        (
                            "injection",
                            format!("{:.1}° BTDC", s.soi_btdc),
                            if s.soi_from_firmware {
                                "the firmware's setpoint"
                            } else {
                                "assumed"
                            },
                        ),
                        (
                            "compression",
                            num(c.compression_bar, "bar", 1),
                            "at TDC with no fuel",
                        ),
                        (
                            "compression T",
                            num(c.compression_c, "°C", 0),
                            "at TDC with no fuel",
                        ),
                        (
                            "peak pressure",
                            num(c.peak_bar, "bar", 1),
                            "in the cylinder",
                        ),
                        ("at", format!("{:.1}° ATDC", c.peak_deg), ""),
                        (
                            "pressure rise",
                            num(c.rise_bar_per_deg, "bar/°", 1),
                            "steepest",
                        ),
                        ("ignition delay", num(c.delay_deg, "°", 1), ""),
                        (
                            "CA50",
                            format!("{:.1}° ATDC", c.ca50),
                            "half the fuel burnt",
                        ),
                        ("peak gas T", num(c.peak_c, "°C", 0), "mean in the cylinder"),
                        ("lambda", num(c.lambda, "", 2), ""),
                        (
                            "torque",
                            num(s.torque_nm, "N·m", 1),
                            "brake, from the model",
                        ),
                        ("power", num(s.power_kw, "kW", 1), ""),
                        ("efficiency", num(s.efficiency * 100.0, "%", 1), "brake"),
                        ("consumption", num(s.bsfc, "g/kWh", 0), ""),
                        (
                            "to walls",
                            num(s.to_walls * 100.0, "%", 0),
                            "of the fuel's energy",
                        ),
                        ("to exhaust", num(s.to_exhaust * 100.0, "%", 0), ""),
                        ("to friction", num(s.to_friction * 100.0, "%", 0), ""),
                        ("compressor", num(tb.ratio, "", 2), "pressure ratio"),
                        ("turbo speed", num(tb.speed_rpm, "rpm", 0), ""),
                        ("after compr.", num(tb.compressor_out_c, "°C", 0), ""),
                        (
                            "charge air",
                            num(tb.charge_c, "°C", 0),
                            "after the intercooler",
                        ),
                        ("before turbine", num(tb.before_c, "°C", 0), ""),
                        (
                            "back pressure",
                            num(tb.before_kpa, "kPa", 0),
                            "before the turbine",
                        ),
                        ("after turbine", num(tb.after_c, "°C", 0), ""),
                        (
                            "turbine energy",
                            if tb.short {
                                "short".into()
                            } else {
                                "enough".into()
                            },
                            "for the boost there is",
                        ),
                    ]);
                }
                rows.extend([
                    ("coolant", num(t.coolant_c, "°C", 1), "the model's"),
                    ("oil", num(t.oil_c, "°C", 1), "not measured by the ECU"),
                    (
                        "oil pressure",
                        num(t.oil_bar, "bar", 2),
                        "not measured by the ECU",
                    ),
                    ("turbine housing", num(t.turbine_c, "°C", 0), ""),
                    (
                        "EGT1 / EGT2",
                        format!("{:.0} / {:.0} °C", t.egt1_c, t.egt2_c),
                        "what the sensors would read",
                    ),
                    (
                        "thermostat",
                        num(t.thermostat * 100.0, "%", 0),
                        if t.fan { "fan on" } else { "fan off" },
                    ),
                ]);
                rows.push(("piston crown", num(t.piston_c, "°C", 0), ""));
                for (name, value, note) in rows {
                    ui.monospace(name);
                    ui.monospace(value);
                    ui.label(note);
                    ui.end_row();
                }
            });
            if let Some(m) = &p.maxima {
                ui.horizontal(|ui| {
                    ui.strong("Highest so far");
                    if ui.small_button("Clear").clicked() {
                        send(Cmd::ClearMaxima);
                    }
                });
                ui.monospace(format!(
                    "cylinder {:.1} bar, {:.1} bar/°\nbefore the turbine {:.0} °C, EGT1 {:.0} °C\n\
                     housing {:.0} °C, piston {:.0} °C\nturbo {:.0} rpm\noil {:.1} °C, coolant {:.1} °C",
                    m.peak_bar,
                    m.rise_bar_per_deg,
                    m.before_c,
                    m.egt1_c,
                    m.turbine_c,
                    m.piston_c,
                    m.turbo_rpm,
                    m.oil_c,
                    m.coolant_c
                ));
            }
        });
}

/// The cylinder pressure of the last cycle against the crank, its peak marked.
fn pressure_curve(ui: &mut egui::Ui, c: &engine::physics::Cycle) {
    let size = egui::vec2(ui.available_width().min(380.0), 110.0);
    let (rect, response) = ui.allocate_exact_size(size, egui::Sense::hover());
    let paint = ui.painter_at(rect);
    let v = ui.visuals();
    paint.rect_filled(rect, 2.0, v.extreme_bg_color);
    let points: Vec<(f64, f64)> = c.trace.points().collect();
    let (Some(first), Some(last)) = (points.first(), points.last()) else {
        return;
    };
    let top = (c.peak_bar * 1.15).max(10.0);
    let at = |deg: f64, bar: f64| {
        egui::pos2(
            rect.left() + ((deg - first.0) / (last.0 - first.0)) as f32 * rect.width(),
            rect.bottom() - (bar / top) as f32 * rect.height(),
        )
    };
    let tdc = at(0.0, 0.0).x;
    paint.vline(tdc, rect.y_range(), v.widgets.noninteractive.bg_stroke);
    paint.add(egui::Shape::line(
        points.iter().map(|&(d, b)| at(d, b)).collect(),
        egui::Stroke::new(1.5, v.hyperlink_color),
    ));
    paint.circle_filled(at(c.peak_deg, c.peak_bar), 3.0, v.warn_fg_color);
    let font = egui::FontId::proportional(11.0);
    let text = |p, a, t: String| paint.text(p, a, t, font.clone(), v.text_color());
    text(
        rect.left_top() + egui::vec2(4.0, 3.0),
        egui::Align2::LEFT_TOP,
        "cylinder pressure, last cycle".into(),
    );
    text(
        egui::pos2(tdc - 3.0, rect.bottom() - 2.0),
        egui::Align2::RIGHT_BOTTOM,
        "TDC".into(),
    );
    text(
        rect.right_top() + egui::vec2(-4.0, 3.0),
        egui::Align2::RIGHT_TOP,
        format!("{:.0} bar at {:.0}°", c.peak_bar, c.peak_deg),
    );
    if let Some(p) = response.hover_pos() {
        let deg = first.0 + ((p.x - rect.left()) / rect.width()) as f64 * (last.0 - first.0);
        if let Some(q) = points
            .iter()
            .min_by(|a, b| (a.0 - deg).abs().total_cmp(&(b.0 - deg).abs()))
        {
            response.on_hover_text(format!("{:.0}°: {:.1} bar", q.0, q.1));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::emu;
    use sh7059::{Machine, ROM_SIZE, Sh7059};
    use std::sync::mpsc;
    use std::time::{Duration, Instant};

    /// A flash whose reset vector points at an endless loop.
    fn flash() -> Vec<u8> {
        let mut f = vec![0u8; ROM_SIZE];
        f[0..4].copy_from_slice(&0x0000_1000u32.to_be_bytes());
        f[4..8].copy_from_slice(&0xFFFF_BFF0u32.to_be_bytes());
        // loop: ADD #1,R1; BRA loop; NOP
        for (i, c) in [0x7101u16, 0xAFFD, 0x0009].iter().enumerate() {
            f[0x1000 + 2 * i..0x1002 + 2 * i].copy_from_slice(&c.to_be_bytes());
        }
        f
    }

    #[track_caller]
    fn wait_for(shared: &Arc<Mutex<Snapshot>>, what: impl Fn(&Snapshot) -> bool) -> Snapshot {
        let t = Instant::now();
        loop {
            let s = shared.lock().unwrap().clone();
            if what(&s) {
                return s;
            }
            assert!(t.elapsed() < Duration::from_secs(60), "timed out");
            std::thread::sleep(Duration::from_millis(10));
        }
    }

    #[test]
    fn sh7058_gui_steps_debugs_and_ignores_astra_commands() {
        let mut img = flash();
        img.truncate(sh7059::sh7058::ROM_SIZE);
        let m =
            session::machine_with_model(sh7059::Model::Sh7058, &img, None, board::DEFAULT_LAYOUT)
                .unwrap();
        let engine = emu::Engine::bare();
        let shared = Arc::new(Mutex::new(emu::first_snapshot(&m, &engine)));
        let (tx, rx) = mpsc::channel();
        let s2 = shared.clone();
        let t = std::thread::spawn(move || emu::run(m, engine, rx, s2));
        for c in [
            Cmd::Preset(true),
            Cmd::Sensor("coolant", 90.0),
            Cmd::Rpm(2000.0),
            Cmd::Plants(PlantMode::Turning),
            Cmd::TraceMaps(true),
            Cmd::ReadCodes,
            Cmd::Step(30),
        ] {
            tx.send(c).unwrap();
        }
        let snap = wait_for(&shared, |s| s.cpu.instructions >= 30);
        assert_eq!(snap.model, sh7059::Model::Sh7058);
        assert_eq!(snap.mem_addr, sh7059::sh7058::RAM_BASE);
        assert_eq!(snap.adc, [0; 32]);
        assert!(snap.engine.sensors.values.is_empty());
        assert!(snap.maps.is_none() && snap.plant.is_none());
        tx.send(Cmd::Adc(7, 512)).unwrap();
        wait_for(&shared, |s| s.adc[7] == 512);
        tx.send(Cmd::Breakpoints(vec![0x1000])).unwrap();
        tx.send(Cmd::RealTime(false)).unwrap();
        tx.send(Cmd::Run).unwrap();
        let snap = wait_for(&shared, |s| s.stop == Some(sh7059::Stop::Breakpoint));
        assert_eq!(snap.cpu.pc, 0x1000);
        let mut app = App::new(shared, tx.clone(), Arc::new(img));
        assert_eq!(app.mem_text, "FFFF0000");
        let ctx = egui::Context::default();
        for tab in [Tab::Console, Tab::Can, Tab::Memory, Tab::Interrupts] {
            app.tab = tab;
            frame(&ctx, &mut app);
        }
        tx.send(Cmd::Quit).unwrap();
        t.join().unwrap();
    }

    #[test]
    fn the_emulation_thread_steps_runs_and_publishes() {
        let img = flash();
        let m = Machine::new(Sh7059::new(&img).unwrap(), true);
        let engine = emu::Engine::ignition_on();
        let shared = Arc::new(Mutex::new(emu::first_snapshot(&m, &engine)));
        let (tx, rx) = mpsc::channel();
        let s2 = shared.clone();
        let t = std::thread::spawn(move || emu::run(m, engine, rx, s2));
        tx.send(Cmd::Step(30)).unwrap();
        let s = wait_for(&shared, |s| s.cpu.instructions >= 30);
        assert_eq!(s.cpu.instructions, 30);
        assert!(!s.running);
        // A breakpoint on the loop's first instruction stops a run.
        tx.send(Cmd::Breakpoints(vec![0x1000])).unwrap();
        tx.send(Cmd::RealTime(false)).unwrap();
        tx.send(Cmd::Run).unwrap();
        let s = wait_for(&shared, |s| s.stop == Some(sh7059::Stop::Breakpoint));
        assert_eq!(s.stop, Some(sh7059::Stop::Breakpoint));
        assert_eq!(s.cpu.pc, 0x1000);
        // Inputs and the memory window.
        tx.send(Cmd::Adc(7, 512)).unwrap();
        tx.send(Cmd::Memory(0)).unwrap();
        let s = wait_for(&shared, |s| s.adc[7] == 512 && s.mem_addr == 0);
        assert_eq!(&s.mem[..4], &[0, 0, 0x10, 0], "the reset vector, peeked");
        // A sensor in physical units lands on its channel as a code.
        tx.send(Cmd::Sensor("coolant", 20.0)).unwrap();
        let code = engine::sensors::input("coolant").unwrap().code(20.0);
        let s = wait_for(&shared, |s| s.adc[7] == code);
        assert!(s.engine.sensors.values.contains(&("coolant", 20.0)));
        tx.send(Cmd::Preset(true)).unwrap();
        let s = wait_for(&shared, |s| s.engine.rpm == 750.0);
        assert_eq!(s.engine.sensors, engine::sensors::Sensors::idle());
        tx.send(Cmd::Quit).unwrap();
        t.join().unwrap();
    }

    /// One frame with no window: what would go to the GPU is dropped.
    fn frame(ctx: &egui::Context, app: &mut App) {
        let mut out = ctx.run_ui(egui::RawInput::default(), |ui| app.draw(ui));
        out.textures_delta.clear();
        assert!(!out.shapes.is_empty(), "something was drawn");
    }

    #[test]
    fn it_steps_from_one_tooth_to_the_next() {
        let img = flash();
        let mut chip = Sh7059::new(&img).unwrap();
        // The wheel, and a MAF wave much faster than its teeth beside it.
        chip.set_stimulus(Box::new(sh7059::pins::Merge(vec![
            Box::new(engine::wheel::Wheels::new(1000.0, 0)),
            Box::new(sh7059::pins::SquareWave::new(
                sh7059::pins::Pin::Ti0(2),
                engine::sensors::MAF_KEY,
                5000.0,
                engine::wheel::CYCLES_PER_S,
                0,
            )),
        ])));
        let m = Machine::new(chip, true);
        let engine = emu::Engine::ignition_on();
        let shared = Arc::new(Mutex::new(emu::first_snapshot(&m, &engine)));
        let (tx, rx) = mpsc::channel();
        let s2 = shared.clone();
        let t = std::thread::spawn(move || emu::run(m, engine, rx, s2));
        tx.send(Cmd::Step(10)).unwrap();
        let s = wait_for(&shared, |s| s.cpu.instructions == 10);
        let first = s.next_edge.expect("the wheel turns");
        tx.send(Cmd::NextEdge).unwrap();
        let s = wait_for(&shared, |s| s.next_edge.is_some_and(|e| e.at > first.at));
        assert!(s.cpu.cycles >= first.at, "the edge has reached the chip");
        assert!(!s.running);
        // 1000 rpm: 80 000 cycles a 6° tooth.
        let angle = s.crank_angle.unwrap();
        assert!(
            (angle - s.cpu.cycles as f64 / 80_000.0 * 6.0).abs() < 1e-6,
            "{angle}"
        );
        // A tooth at a time, whatever the MAF does in between.
        let before = angle;
        tx.send(Cmd::NextTooth).unwrap();
        let s = wait_for(&shared, |s| {
            s.crank_angle
                .is_some_and(|a| (a / 6.0).floor() > (before / 6.0).floor())
        });
        let after = s.crank_angle.unwrap();
        assert!(
            after - before <= 6.0 + 1e-6 && after % 6.0 < 0.1,
            "{before} -> {after}"
        );
        tx.send(Cmd::Quit).unwrap();
        t.join().unwrap();
    }

    #[test]
    fn slowed_down_it_follows_the_clock_at_that_speed() {
        let img = flash();
        let m = Machine::new(Sh7059::new(&img).unwrap(), true);
        let engine = emu::Engine::ignition_on();
        let shared = Arc::new(Mutex::new(emu::first_snapshot(&m, &engine)));
        let (tx, rx) = mpsc::channel();
        let s2 = shared.clone();
        let t = std::thread::spawn(move || emu::run(m, engine, rx, s2));
        for c in [Cmd::RealTime(true), Cmd::Speed(0.01), Cmd::Run] {
            tx.send(c).unwrap();
        }
        let t0 = Instant::now();
        std::thread::sleep(Duration::from_millis(500));
        tx.send(Cmd::Pause).unwrap();
        let s = wait_for(&shared, |s| !s.running);
        // At most 1/100 of the wall time, a slice of 400 instructions over.
        let ecu_s = s.cpu.cycles as f64 / 80e6;
        assert!(
            ecu_s <= t0.elapsed().as_secs_f64() * 0.01 + 1e-4,
            "{ecu_s} s"
        );
        assert!(ecu_s > 0.0);
        assert_eq!(s.speed, 0.01);
        tx.send(Cmd::Quit).unwrap();
        t.join().unwrap();
    }

    #[test]
    fn every_tab_draws_without_a_window() {
        let img = flash();
        let m = Machine::new(Sh7059::new(&img).unwrap(), true);
        let mut snap = emu::first_snapshot(&m, &emu::Engine::ignition_on());
        snap.console = vec!["> 0100".into(), "    41 00 98 3B 20 13".into()];
        snap.can.push_back(emu::CanEvent {
            us: 12,
            from: Origin::Ecu,
            frame: sh7059::hcan::Frame::standard(0x7E8, &[2, 0x41, 0]),
        });
        snap.interrupts = vec![session::debug::Interrupt {
            vector: 192,
            name: session::debug::vector_name(192),
            level: 9,
            taken: 3,
            per_second: 1000.0,
        }];
        // The plants with the engine's physics at a full-load point, so its panel draws.
        let full = engine::physics::snapshot(
            &engine::physics::Geometry::A17DTJ,
            &engine::physics::Turbo::A17DTJ,
            &engine::physics::Inputs {
                rpm: 2500.0,
                fuel_mm3: 55.0,
                soi_btdc: Some(6.0),
                manifold_kpa: 220.0,
                baro_kpa: 98.0,
                ambient_c: 20.0,
                air_g_s: 75.0,
                egr_share: 0.0,
                rail_mpa: 110.0,
                coolant_c: 90.0,
                ..Default::default()
            },
            95.0,
        );
        snap.plant = Some(engine::plants::State {
            physics: Some(full),
            thermal: Some(engine::physics::Thermal::warm(90.0)),
            maxima: Some(engine::physics::Maxima::default()),
            ..Default::default()
        });
        // Some history for the engine view: the crank turning, an injector pulse.
        {
            let mut sc = snap.scope.lock().unwrap();
            for i in 0..400 {
                sc.samples.push_back(session::scope::Sample {
                    us: i as f64 * 100.0,
                    crank: (i as f32 * 0.45) % 720.0,
                    v: [i as f32; session::scope::TRACES.len()],
                    recorded: [i as f32 / 2.0; session::drive::RECORDED.len()],
                });
            }
            sc.pulses.push_back((8, 1000.0, 1300.0));
        }
        let shared = Arc::new(Mutex::new(snap));
        let (tx, rx) = mpsc::channel();
        let mut app = App::new(shared, tx, Arc::new(img));
        app.breakpoints.push(0x1002);
        app.engine_view = true;
        let ctx = egui::Context::default();
        {
            let mut wl = app.shared.lock().unwrap().variables.lock().unwrap().clone();
            wl.add(session::watch::at_address(
                0xFFFE_B7E4,
                session::a2l::Datatype::F32,
            ));
            for i in 0..100 {
                wl.vars[0]
                    .history
                    .push_back((i as f64 * 2.0, (i % 10) as f64));
            }
            *app.shared.lock().unwrap().variables.lock().unwrap() = wl;
        }
        app.a2l_vars = Arc::new(vec![session::watch::at_address(
            0xFFFE_B000,
            session::a2l::Datatype::U8,
        )]);
        app.vars.find = "fffe".into();
        app.flash_view = true;
        app.a2l_desc = Some(Arc::new(session::a2l::read(&demo_a2l(&app.flash))));
        for tab in [
            Tab::Console,
            Tab::Can,
            Tab::Memory,
            Tab::Interrupts,
            Tab::Variables,
            Tab::Plot,
        ] {
            app.tab = tab;
            for _ in 0..2 {
                frame(&ctx, &mut app);
            }
        }
        // Code past the end of the flash shows as such rather than failing.
        app.follow = false;
        app.code_at = ROM_SIZE as u32 - 4;
        frame(&ctx, &mut app);
        assert!(rx.try_recv().is_err(), "drawing alone sends no order");
    }

    /// The user's flash (`SH705X_FLASH`) on the board as `sh705x-gui` wires it, idling
    /// on its plants flat out, once `secs` seconds of ECU time have gone by; `None`
    /// without a flash.
    fn idling(secs: u64) -> Option<(App, std::thread::JoinHandle<()>)> {
        let Ok(path) = std::env::var("SH705X_FLASH") else {
            eprintln!("SH705X_FLASH not set: skipped");
            return None;
        };
        let img = std::fs::read(path).unwrap();
        let mut chip = Sh7059::new(&img).unwrap();
        session::wire(&mut chip);
        let m = Machine::new(chip, true);
        let engine = emu::Engine::ignition_on();
        let shared = Arc::new(Mutex::new(emu::first_snapshot(&m, &engine)));
        let (tx, rx) = mpsc::channel();
        let s2 = shared.clone();
        let t = std::thread::spawn(move || emu::run(m, engine, rx, s2));
        for c in [
            Cmd::Preset(true),
            Cmd::Plants(emu::PlantMode::Turning),
            Cmd::RealTime(false),
            Cmd::Run,
        ] {
            tx.send(c).unwrap();
        }
        let t0 = Instant::now();
        loop {
            let cycles = shared.lock().unwrap().cpu.cycles;
            if cycles > secs * 80_000_000 {
                break;
            }
            assert!(
                t0.elapsed() < Duration::from_secs(40 * secs),
                "slow: {} M cycles",
                cycles / 1_000_000
            );
            std::thread::sleep(Duration::from_millis(50));
        }
        eprintln!("{secs} s of ECU time in {:?}", t0.elapsed());
        Some((App::new(shared, tx, Arc::new(img)), t))
    }

    #[test]
    fn on_its_torque_the_engine_idles() {
        // Six seconds of ECU time: the idle governor has settled on the simulated engine.
        let Some((app, t)) = idling(6) else {
            eprintln!("SKIPPED (needs a local dump) {}:{}", file!(), line!());
            return;
        };
        let p = app.shared.lock().unwrap().plant.expect("the plants run");
        assert!((p.rpm - 750.0).abs() < 15.0, "{p:?}");
        assert!((p.torque - 12.0).abs() < 3.0, "{p:?}");
        app.send(Cmd::Quit);
        t.join().unwrap();
    }

    #[test]
    fn a_changed_map_is_what_the_firmware_reads() {
        // The boost target, 10 % up in every cell: the lookups after the change give the
        // new map's values, and the map shown is the new one.
        const BOOST: u32 = 0x9DADC;
        let Some((mut app, t)) = idling(2) else {
            eprintln!("SKIPPED (needs a local dump) {}:{}", file!(), line!());
            return;
        };
        app.send(Cmd::TraceMaps(true));
        let seen = |app: &App| {
            let s = app.shared.lock().unwrap();
            let m = s.maps.as_ref()?.lock().unwrap();
            m.seen.get(&BOOST).map(|x| (x.map.clone(), x.calls))
        };
        wait_for(&app.shared, |s| {
            s.maps
                .as_ref()
                .is_some_and(|m| m.lock().unwrap().seen.contains_key(&BOOST))
        });
        let (map, calls) = seen(&app).unwrap();
        let map = map.expect("the boost target reads as a map");
        let mut writes = Vec::new();
        for (k, z) in map.z.iter().enumerate() {
            let bytes = map.encode(z * 1.1).expect("fits");
            let at = map.z_at + k as u32 * map.cell.bytes();
            writes.extend(
                bytes
                    .into_iter()
                    .enumerate()
                    .map(|(n, b)| (at + n as u32, b)),
            );
        }
        app.poke(writes);
        // A few more lookups, all made on the changed map.
        let t0 = Instant::now();
        let (new, _) = loop {
            let (m, n) = seen(&app).unwrap();
            if n > calls + 50 {
                break (m.unwrap(), n);
            }
            assert!(t0.elapsed() < Duration::from_secs(60), "no more lookups");
            std::thread::sleep(Duration::from_millis(20));
        };
        for (a, b) in map.z.iter().zip(&new.z) {
            assert!(
                (b - a * 1.1).abs() <= map.scale.abs() + a.abs() * 1e-3,
                "{a} → {b}"
            );
        }
        let s = app.shared.lock().unwrap();
        let tr = s.maps.as_ref().unwrap().lock().unwrap();
        let last = tr.recent.iter().rev().find(|c| c.r4 == BOOST).unwrap();
        let want = new.interpolate(last.fr4, last.fr5);
        assert!(
            (want - last.fr0).abs() <= 1e-3 * want.abs().max(1.0),
            "the firmware read {} where the changed map gives {want}",
            last.fr0
        );
        drop(tr);
        drop(s);
        app.send(Cmd::Quit);
        t.join().unwrap();
    }

    /// The README's screenshots, `docs/img/gui-*.png`: the user's flash idling on its
    /// plants, an OBD exchange on the console, its CAN traffic and the torque in RAM.
    /// `cargo test -p gui --release -- --ignored screenshots` with `SH705X_FLASH` set
    /// and no EEPROM (no VIN in the pictures).
    /// Idling, with the maps traced and the boost target (0x9DADC) among them, and the
    /// sensors named.
    fn tracing_maps() -> Option<(App, std::thread::JoinHandle<()>)> {
        let (app, t) = idling(2)?;
        app.send(Cmd::TraceMaps(true));
        wait_for(&app.shared, |s| {
            s.maps.as_ref().is_some_and(|m| {
                let m = m.lock().unwrap();
                m.seen.len() > 300 && m.seen.contains_key(&0x9DADC)
            })
        });
        let builtin = {
            let s = app.shared.lock().unwrap();
            let n = s.maps.as_ref().unwrap().lock().unwrap().names.vars.len();
            drop(s);
            n
        };
        app.send(Cmd::NameVariables(None));
        wait_for(&app.shared, |s| {
            s.maps
                .as_ref()
                .is_some_and(|m| m.lock().unwrap().names.vars.len() > builtin)
        });
        Some((app, t))
    }

    /// Idling with the maps and codes traced, the DPF sensor at the top of its range, and
    /// the codes read: P2455 among them.
    fn with_a_fault() -> Option<(App, std::thread::JoinHandle<()>)> {
        let (app, t) = tracing_maps()?;
        app.send(Cmd::Adc(11, 1023));
        // Counted from a snapshot that has it: the one there now may date from before the
        // variables were named, seconds of ECU time ago.
        let start = wait_for(&app.shared, |s| s.adc[11] == 1023).cpu.cycles;
        wait_for(&app.shared, |s| s.cpu.cycles > start + 300_000_000);
        app.send(Cmd::ReadCodes);
        wait_for(&app.shared, |s| {
            s.maps.as_ref().is_some_and(|m| {
                m.lock()
                    .unwrap()
                    .dtcs
                    .as_ref()
                    .is_some_and(|d| d.confirmed.contains(&0x2455) || d.pending.contains(&0x2455))
            })
        });
        Some((app, t))
    }

    #[test]
    fn the_fault_codes_page_draws() {
        let Some((mut app, t)) = with_a_fault() else {
            return;
        };
        app.maps_view = true;
        app.maps.page = crate::mapview::Page::Faults;
        let mut h = egui_kittest::Harness::builder()
            .with_size(egui::vec2(1400.0, 900.0))
            .build_ui_state(|ui, app: &mut App| app.draw(ui), app);
        // A code with maps in its test, one provoked, one never tested.
        for i in [2u16, 120, 197] {
            h.state_mut().maps.faults.selected = Some(i);
            h.run_steps(2);
        }
        h.state().send(Cmd::Quit);
        t.join().unwrap();
    }

    /// Idling with the pins watched for a third of a second.
    fn scoping() -> Option<(App, std::thread::JoinHandle<()>)> {
        let (app, t) = idling(2)?;
        app.send(Cmd::ScopePins(true));
        wait_for(&app.shared, |s| s.osc.is_some());
        let start = app.shared.lock().unwrap().cpu.cycles;
        wait_for(&app.shared, |s| s.cpu.cycles > start + 25_000_000);
        Some((app, t))
    }

    /// Idling with the example plugin (`SH705X_PLUGIN`) running until it has logged, and
    /// the plugins window open on a library of its own: the plugin installed and loaded at
    /// power-on, and a private source (with a made-up token).
    fn with_a_plugin() -> Option<(App, std::thread::JoinHandle<()>)> {
        let Some(wasm) = std::env::var("SH705X_PLUGIN")
            .ok()
            .and_then(|p| std::fs::read(p).ok())
        else {
            eprintln!("SH705X_PLUGIN not set: skipped");
            return None;
        };
        let (mut app, t) = idling(2)?;
        let dir = std::env::temp_dir().join(format!("sh705x-gui-plugins-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let lib = plugins::Library::new(&dir);
        lib.add("abs-node.wasm", &wasm).unwrap();
        lib.set_enabled("abs-node.wasm", true).unwrap();
        lib.save_sources(&[plugins::Source {
            name: "My plugins".into(),
            kind: plugins::Kind::GitHub,
            location: "me/sh705x-plugins".into(),
            reference: "main".into(),
            token: "made-up".into(),
        }])
        .unwrap();
        app.send(Cmd::LoadPlugin(wasm, "abs-node.wasm".into()));
        wait_for(&app.shared, |s| {
            s.plugins.first().is_some_and(|p| p.log.len() >= 2)
        });
        app.plugins = crate::pluginview::PluginView::with_library(lib);
        app.plugins_view = true;
        Some((app, t))
    }

    #[test]
    fn the_plugins_window_draws() {
        let Some((app, t)) = with_a_plugin() else {
            eprintln!("SKIPPED (needs a local dump) {}:{}", file!(), line!());
            return;
        };
        let st = app.shared.lock().unwrap().plugins[0].clone();
        assert_eq!(st.error, None);
        assert!(st.heard > 0 && st.sent > 0, "{st:?}");
        let mut h = egui_kittest::Harness::builder()
            .with_size(egui::vec2(1400.0, 900.0))
            .build_ui_state(|ui, app: &mut App| app.draw(ui), app);
        h.run_steps(3);
        // Unloaded, it is gone.
        h.state().send(Cmd::UnloadPlugin(0));
        wait_for(&h.state().shared, |s| s.plugins.is_empty());
        h.state().send(Cmd::Quit);
        t.join().unwrap();
    }

    #[test]
    fn the_oscilloscope_draws() {
        let Some((mut app, t)) = scoping() else {
            return;
        };
        app.scope_view = true;
        let mut h = egui_kittest::Harness::builder()
            .with_size(egui::vec2(1400.0, 900.0))
            .build_ui_state(|ui, app: &mut App| app.draw(ui), app);
        h.run_steps(3);
        h.state().send(Cmd::Quit);
        t.join().unwrap();
    }

    #[test]
    fn the_maps_window_draws_every_view() {
        let Some((mut app, t)) = tracing_maps() else {
            return;
        };
        app.maps_view = true;
        let mut h = egui_kittest::Harness::builder()
            .with_size(egui::vec2(1400.0, 900.0))
            .build_ui_state(|ui, app: &mut App| app.draw(ui), app);
        // A map in each view, and a curve.
        let curve = {
            let s = h.state().shared.lock().unwrap();
            let m = s.maps.as_ref().unwrap().lock().unwrap();
            *m.seen
                .iter()
                .find(|(_, s)| s.map.as_ref().is_some_and(|m| m.dims() == 2))
                .unwrap()
                .0
        };
        for (desc, mode) in [
            (0x9DADC, crate::mapview::Mode::Heat),
            (0x9DADC, crate::mapview::Mode::Surface),
            (0x9DADC, crate::mapview::Mode::Table),
            (curve, crate::mapview::Mode::Heat),
        ] {
            h.state_mut().maps.selected = Some(desc);
            h.state_mut().maps.mode = mode;
            h.run_steps(2);
        }
        h.state().send(Cmd::Quit);
        t.join().unwrap();
    }

    /// The bytes that put `f` of each chosen cell of `map` in its place.
    fn scaled(map: &session::maps::Map, cells: &[usize], f: f32) -> Vec<(u32, u8)> {
        let mut writes = Vec::new();
        for &k in cells {
            let bytes = map.encode(map.z[k] * f).expect("fits");
            let at = map.z_at + k as u32 * map.cell.bytes();
            writes.extend(
                bytes
                    .into_iter()
                    .enumerate()
                    .map(|(n, b)| (at + n as u32, b)),
            );
        }
        writes
    }

    /// The upper-right quarter of a map: high on both axes.
    fn top_quarter(map: &session::maps::Map) -> Vec<usize> {
        (0..map.z.len())
            .filter(|k| k % map.nx() >= map.nx() / 2 && k / map.nx() >= map.ny() / 2)
            .collect()
    }

    #[test]
    #[ignore = "writes docs/img; needs SH705X_FLASH and a GPU or WARP"]
    fn screenshots_map_tools() {
        const BOOST: u32 = 0x9DADC;
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../docs/img");
        let Some((mut app, t)) = tracing_maps() else {
            return;
        };
        let read = |flash: &[u8], d: u32| {
            session::maps::Map::read3d(&|a| flash.get(a as usize).copied().unwrap_or(0), d).unwrap()
        };
        // A modified file: the boost target 8 % up and the quantity limit 5 % up, both at
        // high speed and load, as a tuner would.
        let mut other = app.flash.to_vec();
        for (d, f) in [(BOOST, 1.08), (0x9B00C, 1.05)] {
            let map = read(&other, d);
            for (a, b) in scaled(&map, &top_quarter(&map), f) {
                other[a as usize] = b;
            }
        }
        app.maps_view = true;
        app.maps.compare_with("modified.bin", other);
        app.maps.only_differences();
        app.maps.selected = Some(BOOST);
        app.maps.mode = crate::mapview::Mode::Diff;
        let mut h = egui_kittest::Harness::builder()
            .with_size(egui::vec2(1400.0, 900.0))
            .build_ui_state(|ui, app: &mut App| app.draw(ui), app);
        h.run_steps(3);
        let path = dir.join("gui-maps-compare.png");
        h.render().unwrap().save(&path).unwrap();
        eprintln!("{}", path.display());
        h.state().send(Cmd::Quit);
        t.join().unwrap();
        // Three cells of the boost target changed in the running ECU, a fourth chosen.
        let Some((mut app, t)) = tracing_maps() else {
            return;
        };
        let map = read(&app.flash, BOOST);
        let row = map.ny() / 2;
        let cells: Vec<usize> = (3..6).map(|i| row * map.nx() + i).collect();
        app.poke(scaled(&map, &cells, 1.1));
        let text = format!("{}", map.at(6, row) * 1.1);
        app.maps_view = true;
        app.maps.selected = Some(BOOST);
        app.maps.mode = crate::mapview::Mode::Table;
        app.maps.edited_cells(BOOST, &cells, (6, row), &text);
        let mut h = egui_kittest::Harness::builder()
            .with_size(egui::vec2(1400.0, 900.0))
            .build_ui_state(|ui, app: &mut App| app.draw(ui), app);
        h.run_steps(3);
        let path = dir.join("gui-maps-edit.png");
        h.render().unwrap().save(&path).unwrap();
        eprintln!("{}", path.display());
        h.state().send(Cmd::Quit);
        t.join().unwrap();
    }

    /// A made-up A2L for the README's picture (see `screenshots`): no real calibration names.
    fn demo_a2l(flash: &[u8]) -> String {
        let mut s = String::from(
            "ASAP2_VERSION 1 51\n/begin PROJECT DEMO \"\" /begin MODULE ECU \"\"\n\
             /begin COMPU_METHOD CM_rpm \"\" LINEAR \"%6.1\" \"rpm\" COEFFS_LINEAR 1 0 /end COMPU_METHOD\n\
             /begin COMPU_METHOD CM_nm \"\" LINEAR \"%6.1\" \"Nm\" COEFFS_LINEAR 1 0 /end COMPU_METHOD\n\
             /begin COMPU_METHOD CM_mpa \"\" LINEAR \"%6.2\" \"MPa\" COEFFS_LINEAR 1 0 /end COMPU_METHOD\n\
             /begin RECORD_LAYOUT RL_f32 FNC_VALUES 1 FLOAT32_IEEE ROW_DIR DIRECT /end RECORD_LAYOUT\n\
             /begin RECORD_LAYOUT RL_u8 FNC_VALUES 1 UBYTE ROW_DIR DIRECT /end RECORD_LAYOUT\n\
             /begin RECORD_LAYOUT RL_s8 FNC_VALUES 1 SBYTE ROW_DIR DIRECT /end RECORD_LAYOUT\n\
             /begin RECORD_LAYOUT RL_u16 FNC_VALUES 1 UWORD ROW_DIR DIRECT /end RECORD_LAYOUT\n\
             /begin RECORD_LAYOUT RL_s16 FNC_VALUES 1 SWORD ROW_DIR DIRECT /end RECORD_LAYOUT\n",
        );
        let ram = engine::software::KNOWN[0].ram;
        for (name, desc, cm, a) in [
            ("nmot", "engine speed", "CM_rpm", ram.rpm),
            ("trq_net", "net torque", "CM_nm", ram.torque),
            ("p_rail_sp", "rail pressure asked", "CM_mpa", ram.rail_asked),
        ] {
            s += &format!(
                "/begin MEASUREMENT {name} \"{desc}\" FLOAT32_IEEE {cm} 0 0 -1e6 1e6 ECU_ADDRESS 0x{a:08X} /end MEASUREMENT\n"
            );
        }
        for f in session::maps::catalog(flash) {
            let m = &f.map;
            let name = match m.desc {
                0x9DADC => "Boost_Target".to_string(),
                0x9DE14 => "VNT_Duty".to_string(),
                d => format!("{}_{:06X}", if m.dims() == 3 { "Map" } else { "Curve" }, d),
            };
            let kind = if m.dims() == 3 { "MAP" } else { "CURVE" };
            let layout = match m.cell {
                session::maps::Cell::Float => "RL_f32",
                session::maps::Cell::U8 => "RL_u8",
                session::maps::Cell::S8 => "RL_s8",
                session::maps::Cell::U16 => "RL_u16",
                session::maps::Cell::S16 => "RL_s16",
            };
            let mut axes = String::new();
            for n in [m.nx(), m.ny()]
                .iter()
                .take(if m.dims() == 3 { 2 } else { 1 })
            {
                axes += &format!(
                    "/begin AXIS_DESCR STD_AXIS NO_INPUT_QUANTITY CM_rpm {n} 0 1 /end AXIS_DESCR "
                );
            }
            s += &format!(
                "/begin CHARACTERISTIC {name} \"demo\" {kind} 0x{:06X} {layout} 0 CM_rpm 0 1 \
                 {axes}/end CHARACTERISTIC\n",
                m.z_at
            );
        }
        s + "/end MODULE /end PROJECT\n"
    }

    #[test]
    #[ignore = "writes docs/img; needs SH705X_FLASH and a GPU or WARP"]
    fn screenshots() {
        let Some((mut app, t)) = idling(6) else {
            return;
        };
        for line in ["ATSP6", "0100", "010C", "0105", "0110", "03", "07"] {
            app.send(Cmd::Elm(line.into()));
        }
        wait_for(&app.shared, |s| {
            s.console.iter().filter(|l| l.contains("] > ")).count() == 7
        });
        app.send(Cmd::Memory(0xFFFE_FC40));
        wait_for(&app.shared, |s| s.mem_addr == 0xFFFE_FC40);
        app.mem_text = "FFFEFC40".into();
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../docs/img");
        std::fs::create_dir_all(&dir).unwrap();
        let mut h = egui_kittest::Harness::builder()
            .with_size(egui::vec2(1400.0, 900.0))
            .build_ui_state(|ui, app: &mut App| app.draw(ui), app);
        for (tab, name) in [
            (Tab::Console, "console"),
            (Tab::Can, "can"),
            (Tab::Memory, "memory"),
        ] {
            h.state_mut().tab = tab;
            h.run_steps(3);
            let path = dir.join(format!("gui-{name}.png"));
            h.render().unwrap().save(&path).unwrap();
            eprintln!("{}", path.display());
        }
        // The engine view, paused at idle: 50 ms of the wheels, the EGR, boost and rail.
        h.state().send(Cmd::Pause);
        wait_for(&h.state().shared, |s| !s.running);
        h.state_mut().engine_view = true;
        h.state_mut().view.window = 1;
        h.state_mut().tab = Tab::Console;
        h.run_steps(3);
        let path = dir.join("gui-engine.png");
        h.render().unwrap().save(&path).unwrap();
        eprintln!("{}", path.display());
        h.state_mut().engine_view = false;
        // Stopped where the firmware takes the first tooth after the gap (0xE854), slowed
        // down, to go on from there an instruction or a tooth at a time.
        let app = h.state_mut();
        let shared = app.shared.clone();
        app.breakpoints = vec![0xE854];
        for c in [Cmd::Breakpoints(vec![0xE854]), Cmd::Run] {
            app.send(c);
        }
        wait_for(&shared, |s| s.stop == Some(sh7059::Stop::Breakpoint));
        for c in [Cmd::RealTime(true), Cmd::Speed(0.001)] {
            app.send(c);
        }
        wait_for(&shared, |s| s.speed == 0.001);
        app.tab = Tab::Interrupts;
        h.run_steps(3);
        let path = dir.join("gui-step.png");
        h.render().unwrap().save(&path).unwrap();
        eprintln!("{}", path.display());
        h.state().send(Cmd::Quit);
        t.join().unwrap();
        // The maps window while idling, the sensors named.
        let Some((mut app, t)) = tracing_maps() else {
            return;
        };
        app.maps_view = true;
        app.maps.selected = Some(0x9DADC);
        let mut h = egui_kittest::Harness::builder()
            .with_size(egui::vec2(1400.0, 900.0))
            .build_ui_state(|ui, app: &mut App| app.draw(ui), app);
        // A map read at engine speed and coolant temperature, both named; and the boost
        // target as a surface.
        for (desc, mode, name) in [
            (0x9DE14, crate::mapview::Mode::Heat, "gui-maps.png"),
            (
                0x9DADC,
                crate::mapview::Mode::Surface,
                "gui-maps-surface.png",
            ),
        ] {
            h.state_mut().maps.selected = Some(desc);
            h.state_mut().maps.mode = mode;
            h.run_steps(3);
            let path = dir.join(name);
            h.render().unwrap().save(&path).unwrap();
            eprintln!("{}", path.display());
        }
        h.state().send(Cmd::Quit);
        t.join().unwrap();
        // An A2L imported. The README's picture must not carry anyone's calibration names, so
        // the A2L is made up here: every map of the flash's catalogue under a placeholder
        // name in a group by its size, the two maps this README names under those names, and
        // three variables of engine::software.
        let Some((mut app, t)) = tracing_maps() else {
            return;
        };
        let a2l = session::names::read_a2l(&demo_a2l(&app.flash));
        let (vars, data) = (a2l.vars.len(), a2l.data.len());
        app.import_a2l(a2l);
        wait_for(&app.shared, |s| {
            s.maps
                .as_ref()
                .is_some_and(|m| m.lock().unwrap().names.maps.len() > 100)
        });
        app.maps_view = true;
        app.maps.selected = Some(0x9DADC);
        app.maps.mode = crate::mapview::Mode::Heat;
        app.maps.note = Some(format!(
            "A2L: {vars} variables, {data} calibration entries read"
        ));
        let mut h = egui_kittest::Harness::builder()
            .with_size(egui::vec2(1400.0, 900.0))
            .build_ui_state(|ui, app: &mut App| app.draw(ui), app);
        h.run_steps(3);
        let path = dir.join("gui-maps-a2l.png");
        h.render().unwrap().save(&path).unwrap();
        eprintln!("{}", path.display());
        // The A2L's variables watched by name and plotted over 5 s of ECU time, and the
        // interrupts by priority with their rates.
        let app = h.state_mut();
        app.maps_view = false;
        let vars = app.shared.lock().unwrap().variables.clone();
        for m in app.a2l_vars.iter() {
            vars.lock().unwrap().add(m.clone());
        }
        app.vars.find = "rail".into();
        wait_for(&app.shared, |s| {
            s.variables
                .lock()
                .unwrap()
                .vars
                .first()
                .is_some_and(|w| w.history.len() > 1500)
        });
        for (tab, name) in [
            (Tab::Variables, "variables"),
            (Tab::Plot, "plot"),
            (Tab::Interrupts, "interrupts"),
        ] {
            h.state_mut().tab = tab;
            h.run_steps(3);
            let path = dir.join(format!("gui-{name}.png"));
            h.render().unwrap().save(&path).unwrap();
            eprintln!("{}", path.display());
        }
        // The flash map: the code run in the next seconds, the A2L's data, the maps.
        let app = h.state_mut();
        app.flash_view = true;
        app.send(Cmd::Coverage(true));
        wait_for(&app.shared, |s| {
            s.covered.as_ref().is_some_and(|c| c.len() > 20_000)
        });
        std::thread::sleep(Duration::from_millis(1100));
        h.run_steps(3);
        std::thread::sleep(Duration::from_millis(1100));
        h.run_steps(3);
        let path = dir.join("gui-flashmap.png");
        h.render().unwrap().save(&path).unwrap();
        eprintln!("{}", path.display());
        h.state().send(Cmd::Quit);
        t.join().unwrap();
        // The fault codes page: the DPF sensor at the top of its range, the codes read,
        // and P0101, whose test reads two maps.
        let Some((mut app, t)) = with_a_fault() else {
            return;
        };
        app.maps_view = true;
        app.maps.page = crate::mapview::Page::Faults;
        app.maps.faults.selected = Some(2);
        let mut h = egui_kittest::Harness::builder()
            .with_size(egui::vec2(1400.0, 900.0))
            .build_ui_state(|ui, app: &mut App| app.draw(ui), app);
        h.run_steps(3);
        let path = dir.join("gui-faults.png");
        h.render().unwrap().save(&path).unwrap();
        eprintln!("{}", path.display());
        h.state().send(Cmd::Quit);
        t.join().unwrap();
        // The oscilloscope at idle: 1 ms a division, held on the crank's rising edge.
        let Some((mut app, t)) = scoping() else {
            return;
        };
        app.scope_view = true;
        let mut h = egui_kittest::Harness::builder()
            .with_size(egui::vec2(1400.0, 900.0))
            .build_ui_state(|ui, app: &mut App| app.draw(ui), app);
        h.run_steps(3);
        let path = dir.join("gui-scope.png");
        h.render().unwrap().save(&path).unwrap();
        eprintln!("{}", path.display());
        h.state().send(Cmd::Quit);
        t.join().unwrap();
        // The plugins window: the example plugin running, installed, and a source.
        let Some((app, t)) = with_a_plugin() else {
            return;
        };
        let mut h = egui_kittest::Harness::builder()
            .with_size(egui::vec2(1400.0, 900.0))
            .build_ui_state(|ui, app: &mut App| app.draw(ui), app);
        h.run_steps(3);
        let path = dir.join("gui-plugins.png");
        h.render().unwrap().save(&path).unwrap();
        eprintln!("{}", path.display());
        h.state().send(Cmd::Quit);
        t.join().unwrap();
    }
}
