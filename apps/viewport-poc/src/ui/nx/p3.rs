//! Civil NX roadmap phase P3: the **Properties** tab — Material and
//! Section dialogs (DB / User / Value / PSC / Tapered with a preview and
//! computed properties), Tapered Section Group, Assign, the Material /
//! Section tables and the Works-tree property branch (drag a material or
//! section onto an element).
//!
//! Every change goes through [`ViewportApp::commit_edit`] (one undo step,
//! saved with the project).  The model logic lives in
//! `viewport_poc::properties` and `EditModel` (`edit_model/props.rs`); this
//! module only edits drafts and commits them.

use crate::ui::dock::DockableWindow;
use std::sync::mpsc;

use egui;

use viewport_poc::app_state::AppMessage;
use viewport_poc::edit_model::{EditModel, MemberId};
use viewport_poc::properties::{
    self as props, DbFamily, JMethod, MaterialId, MaterialProp, MaterialType, PscKind, PscParams,
    SectionId, SectionShape, SectionValues, TimeDependentPlaceholder, UserShape, ValueSection,
    Variation,
};
use viewport_poc::units::{Quantity, UnitSystem};

use super::super::theme;
use super::p2::{fmt_num, unit_drag};
use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

// ── Commands ────────────────────────────────────────────────────────────

/// Properties-tab tools reachable from the ribbon / palette.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PropTool {
    Material,
    Section,
    TaperedGroup,
    Assign,
}

impl PropTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [PropTool; 4] = [
        PropTool::Material,
        PropTool::Section,
        PropTool::TaperedGroup,
        PropTool::Assign,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            PropTool::Material => "Material Properties",
            PropTool::Section => "Section Properties",
            PropTool::TaperedGroup => "Tapered Section Group",
            PropTool::Assign => "Assign Properties",
        }
    }
}

// ── Drafts ──────────────────────────────────────────────────────────────

/// Material dialog draft.
#[derive(Debug, Clone)]
pub struct MaterialDraft {
    /// `Some` when editing an existing material.
    pub editing: Option<MaterialId>,
    pub prop: MaterialProp,
    pub from_db: bool,
    pub standard: String,
    pub grade: String,
}

impl MaterialDraft {
    fn new(model: &EditModel) -> Self {
        let row = props::material_db_lookup("GB 50017-2017", "Q355").expect("bundled row");
        let mut prop = MaterialProp::from_db(model.next_material_id(), row);
        prop.name = "Q355".into();
        MaterialDraft {
            editing: None,
            prop,
            from_db: true,
            standard: row.standard.into(),
            grade: row.grade.into(),
        }
    }

    fn edit(m: &MaterialProp) -> Self {
        MaterialDraft {
            editing: Some(m.id),
            prop: m.clone(),
            from_db: m.kind != MaterialType::User
                && props::material_db_lookup(&m.standard, &m.grade).is_some(),
            standard: m.standard.clone(),
            grade: m.grade.clone(),
        }
    }
}

/// Section dialog tab.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SectionTab {
    #[default]
    DbUser,
    Value,
    Psc,
    Tapered,
}

/// Section dialog draft.
#[derive(Debug, Clone)]
pub struct SectionDraft {
    pub editing: Option<SectionId>,
    pub name: String,
    pub tab: SectionTab,
    /// DB/User tab: `true` = DB, `false` = User.
    pub use_db: bool,
    pub family: DbFamily,
    pub designation: String,
    pub filter: String,
    /// Scroll the DB list to the current designation (once, on open).
    pub scroll_db: bool,
    pub user: UserShape,
    pub value: ValueSection,
    pub psc: PscParams,
    /// Tapered tab: base kind (User kind index or PSC) and i / j shapes.
    pub taper_i: SectionShape,
    pub taper_j: SectionShape,
    pub y_var: Variation,
    pub z_var: Variation,
    /// Effective shear areas (Timoshenko): Auto / Off / User.
    pub shear: viewport_poc::properties::ShearAreaMode,
}

impl SectionDraft {
    fn new(model: &EditModel) -> Self {
        SectionDraft {
            editing: None,
            name: format!("Sect{}", model.next_section_id().0),
            tab: SectionTab::DbUser,
            use_db: true,
            family: DbFamily::EnI,
            designation: "HEB300".into(),
            filter: String::new(),
            scroll_db: true,
            user: UserShape::default_of(4),
            value: ValueSection::default(),
            psc: PscParams::default_of(PscKind::OneCell),
            taper_i: SectionShape::User(UserShape::I {
                h: 0.9,
                b: 0.3,
                tw: 0.012,
                tf: 0.02,
            }),
            taper_j: SectionShape::User(UserShape::I {
                h: 0.5,
                b: 0.3,
                tw: 0.012,
                tf: 0.02,
            }),
            y_var: Variation::Cubic,
            z_var: Variation::Linear,
            shear: viewport_poc::properties::ShearAreaMode::Auto,
        }
    }

    fn edit(model: &EditModel, id: SectionId) -> Option<Self> {
        let s = model.section_prop(id)?;
        let mut d = Self::new(model);
        d.editing = Some(id);
        d.name = s.name.clone();
        d.shear = s.shear;
        match &s.shape {
            SectionShape::Db {
                family,
                designation,
            } => {
                d.tab = SectionTab::DbUser;
                d.use_db = true;
                d.family = *family;
                d.designation = designation.clone();
            }
            SectionShape::User(u) => {
                d.tab = SectionTab::DbUser;
                d.use_db = false;
                d.user = u.clone();
            }
            SectionShape::Value(v) => {
                d.tab = SectionTab::Value;
                d.value = v.clone();
            }
            SectionShape::Psc(p) => {
                d.tab = SectionTab::Psc;
                d.psc = p.clone();
            }
            SectionShape::Tapered { i, j, y_var, z_var } => {
                d.tab = SectionTab::Tapered;
                d.taper_i = (**i).clone();
                d.taper_j = (**j).clone();
                d.y_var = *y_var;
                d.z_var = *z_var;
            }
        }
        Some(d)
    }

    /// The shape the draft currently describes.
    pub fn shape(&self) -> SectionShape {
        match self.tab {
            SectionTab::DbUser if self.use_db => SectionShape::Db {
                family: self.family,
                designation: self.designation.clone(),
            },
            SectionTab::DbUser => SectionShape::User(self.user.clone()),
            SectionTab::Value => SectionShape::Value(self.value.clone()),
            SectionTab::Psc => SectionShape::Psc(self.psc.clone()),
            SectionTab::Tapered => SectionShape::Tapered {
                i: Box::new(self.taper_i.clone()),
                j: Box::new(self.taper_j.clone()),
                y_var: self.y_var,
                z_var: self.z_var,
            },
        }
    }
}

/// Tapered Section Group draft.
#[derive(Debug, Clone)]
pub struct TaperGroupDraft {
    pub name: String,
    pub i: SectionShape,
    pub j: SectionShape,
    pub exponent: f64,
    pub symmetric: bool,
    pub y_var: Variation,
    pub z_var: Variation,
}

impl Default for TaperGroupDraft {
    fn default() -> Self {
        let i = PscParams {
            h: 4.0,
            t_bot: 0.5,
            ..PscParams::default_of(PscKind::OneCell)
        };
        TaperGroupDraft {
            name: "TG1".into(),
            i: SectionShape::Psc(i),
            j: SectionShape::Psc(PscParams::default_of(PscKind::OneCell)),
            exponent: 2.0,
            symmetric: false,
            y_var: Variation::Parabolic,
            z_var: Variation::Linear,
        }
    }
}

/// Assign window draft.
#[derive(Debug, Clone, Default)]
pub struct AssignDraft {
    pub material: Option<MaterialId>,
    pub section: Option<SectionId>,
}

/// A running *Refine J* FEM job.
pub struct FemJob {
    pub section: SectionId,
    pub shape: SectionShape,
    pub rx: mpsc::Receiver<Result<props::FemSectionProps, props::CivilError>>,
    pub started: std::time::Instant,
}

impl std::fmt::Debug for FemJob {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "FemJob(S{})", self.section.0)
    }
}

/// Drag payload from the Works tree.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PropDrag {
    Material(MaterialId),
    Section(SectionId),
}

/// UI state of the P3 windows (in-memory only).
#[derive(Debug, Default)]
pub struct P3State {
    pub material: Option<MaterialDraft>,
    pub section: Option<SectionDraft>,
    pub taper_group: Option<TaperGroupDraft>,
    pub assign: Option<AssignDraft>,
    pub fem: Option<FemJob>,
    /// Material / Section table cell being edited.
    pub cell: Option<super::p2::CellEdit>,
}

// ── App glue ────────────────────────────────────────────────────────────

impl ViewportApp {
    pub(crate) fn open_prop_tool(&mut self, tool: PropTool) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        };
        match tool {
            PropTool::Material => self.p3.material = Some(MaterialDraft::new(model)),
            PropTool::Section => self.p3.section = Some(SectionDraft::new(model)),
            PropTool::TaperedGroup => {
                let mut d = TaperGroupDraft::default();
                let mut k = model.tapered_groups().len() + 1;
                while model
                    .tapered_groups()
                    .iter()
                    .any(|g| g.name == format!("TG{k}"))
                {
                    k += 1;
                }
                d.name = format!("TG{k}");
                self.p3.taper_group = Some(d);
            }
            PropTool::Assign => {
                self.p3.assign = Some(AssignDraft {
                    material: model.materials().first().map(|m| m.id),
                    section: model.sections().first().map(|s| s.id),
                })
            }
        }
    }

    /// Run a model edit on a clone and commit it as one undo step.
    pub(crate) fn commit_prop(
        &mut self,
        label: String,
        f: impl FnOnce(&mut EditModel) -> Result<(), viewport_poc::EditError>,
    ) -> bool {
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return false;
        };
        let mut m = model.clone();
        match f(&mut m) {
            Ok(()) if m.revision() != model.revision() => {
                self.commit_edit(m, label.clone());
                self.messages.push(AppMessage::info(label));
                true
            }
            Ok(()) => true,
            Err(e) => {
                self.messages.push(AppMessage::error(trf!(
                    "{label}: {}",
                    "{label}：{}",
                    e.message()
                )));
                false
            }
        }
    }

    /// Assign a dropped material / section to `target` — or to the whole
    /// element selection when `target` is part of it.
    pub(crate) fn assign_dropped(&mut self, target: MemberId, drag: PropDrag) {
        let mut ids: Vec<MemberId> = self.selected.members().to_vec();
        if !ids.contains(&target) {
            ids = vec![target];
        }
        let (mat, sec) = match drag {
            PropDrag::Material(m) => (Some(m), None),
            PropDrag::Section(s) => (None, Some(s)),
        };
        let what = match drag {
            PropDrag::Material(m) => trf!("material {}", "材料 {}", m.0),
            PropDrag::Section(s) => trf!("section {}", "截面 {}", s.0),
        };
        self.commit_prop(
            trf!(
                "Assign {what} to {} element(s)",
                "将{what}赋予 {} 个单元",
                ids.len()
            ),
            |m| m.assign_properties(&ids, mat, sec),
        );
    }

    fn start_refine_j(&mut self, id: SectionId) {
        if self.p3.fem.is_some() {
            self.messages.push(AppMessage::warning(tr(
                "Refine J: a computation is already running",
            )));
            return;
        }
        let Some(model) = self.project.model.as_ref() else {
            return;
        };
        let Some(s) = model.section_prop(id) else {
            return;
        };
        let nu = model
            .members()
            .iter()
            .find(|m| m.section_id == Some(id))
            .and_then(|m| m.material)
            .and_then(|mid| model.material(mid))
            .map(|m| m.nu)
            .unwrap_or(0.3);
        let shape = s.shape.clone();
        let (tx, rx) = mpsc::channel();
        let job_shape = shape.clone();
        std::thread::spawn(move || {
            let _ = tx.send(props::refine_fem(&job_shape, nu));
        });
        self.p3.fem = Some(FemJob {
            section: id,
            shape,
            rx,
            started: std::time::Instant::now(),
        });
        self.messages.push(AppMessage::info(trf!(
            "Refine (warping FEM: J, Iw, shear centre, shear areas) started for section {}",
            "精化（翘曲 FEM：J、Iw、剪心、剪切面积）已开始，截面 {}",
            id.0
        )));
    }

    /// Collect a finished FEM job (called every frame).
    pub(crate) fn poll_fem(&mut self, ctx: &egui::Context) {
        let Some(job) = self.p3.fem.as_ref() else {
            return;
        };
        match job.rx.try_recv() {
            Err(mpsc::TryRecvError::Empty) => {
                ctx.request_repaint_after(std::time::Duration::from_millis(250))
            }
            Err(mpsc::TryRecvError::Disconnected) => {
                self.p3.fem = None;
                self.messages.push(AppMessage::error(tr(
                    "Refine J: worker stopped unexpectedly",
                )));
            }
            Ok(res) => {
                let job = self.p3.fem.take().unwrap();
                let secs = job.started.elapsed().as_secs_f64();
                match res {
                    Ok(j) => {
                        let same = self
                            .project
                            .model
                            .as_ref()
                            .and_then(|m| m.section_prop(job.section))
                            .is_some_and(|s| s.shape == job.shape);
                        if same {
                            self.commit_prop(
                                trf!(
                                    "Refine J of section {} (FEM, {secs:.1} s)",
                                    "精化 J，截面 {}（FEM，{secs:.1} s）",
                                    job.section.0
                                ),
                                |m| m.set_section_fem(job.section, &j),
                            );
                        } else {
                            self.messages.push(AppMessage::warning(tr(
                                "Refine J: the section changed meanwhile; result discarded",
                            )));
                        }
                    }
                    Err(e) => {
                        let e = props::translate_civil_error(&e);
                        self.messages
                            .push(AppMessage::error(trf!("Refine J: {e}", "精化 J：{e}")))
                    }
                }
            }
        }
    }
}

/// Draw every P3 window.
pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    app.poll_fem(ctx);
    material_window(app, ctx);
    section_window(app, ctx);
    taper_group_window(app, ctx);
    assign_window(app, ctx);
}

// ── Helpers ─────────────────────────────────────────────────────────────

fn qlabel(u: UnitSystem, name: &str, q: Quantity) -> String {
    u.header(name, q)
}

fn val(u: UnitSystem, q: Quantity, si: f64) -> String {
    fmt_num(u.to_display(q, si))
}

/// Section-values grid in display units.
fn values_grid(ui: &mut egui::Ui, id: &str, u: UnitSystem, v: &SectionValues) {
    egui::Grid::new(id)
        .num_columns(2)
        .spacing([12.0, 2.0])
        .striped(true)
        .show(ui, |ui| {
            for (name, q, x) in [
                ("Area", Quantity::Area, v.area),
                ("Iyy (strong)", Quantity::Inertia, v.iy),
                ("Izz (weak)", Quantity::Inertia, v.iz),
                ("Ixx = J", Quantity::Inertia, v.j),
                ("Cy (from left)", Quantity::Length, v.cy),
                ("Cz (from top)", Quantity::Length, v.cz),
                ("Depth", Quantity::Length, v.depth),
                ("Width", Quantity::Length, v.width),
            ] {
                ui.label(trs(qlabel(u, name, q)));
                ui.label(theme::mono(val(u, q, x)));
                ui.end_row();
            }
            ui.label(tr("J method"));
            ui.label(theme::mono(viewport_poc::i18n::tr(v.j_method.label())));
            ui.end_row();
            if v.j_method == JMethod::Fem {
                for (name, q, x) in [
                    ("Iw (warping)", Quantity::Length, v.iw),
                    ("Shear centre y (from centroid)", Quantity::Length, v.sc_y),
                    ("Shear centre z (from centroid)", Quantity::Length, v.sc_z),
                ] {
                    let label = if name.starts_with("Iw") {
                        "Iw (warping, m⁶)".to_string()
                    } else {
                        qlabel(u, name, q)
                    };
                    ui.label(trs(label));
                    ui.label(theme::mono(if name.starts_with("Iw") {
                        format!("{x:.4e}")
                    } else {
                        val(u, q, x)
                    }));
                    ui.end_row();
                }
            }
        });
}

/// *Effective shear area* row of the Section dialog (Timoshenko beam):
/// Auto (FEM after Refine, else estimate) / Off / User with reset.
fn shear_area_row(
    ui: &mut egui::Ui,
    u: UnitSystem,
    shape: &SectionShape,
    v: &SectionValues,
    mode: &mut viewport_poc::properties::ShearAreaMode,
) {
    use viewport_poc::properties::{ShearAreaMode, shear_area_estimate};
    let auto = if v.asy > 0.0 || v.asz > 0.0 {
        Some((v.asy, v.asz, v.j_method == JMethod::Fem))
    } else {
        shear_area_estimate(shape).map(|(a, b)| (a, b, false))
    };
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Effective shear area"));
        let mut k = match mode {
            ShearAreaMode::Auto => 0,
            ShearAreaMode::Off => 1,
            ShearAreaMode::User { .. } => 2,
        };
        let before = k;
        ui.radio_value(&mut k, 0, tr("Auto"));
        ui.radio_value(&mut k, 1, tr("Off"));
        ui.radio_value(&mut k, 2, tr("User"));
        if k != before {
            *mode = match k {
                0 => ShearAreaMode::Auto,
                1 => ShearAreaMode::Off,
                _ => {
                    let (a, b, _) = auto.unwrap_or((0.0, 0.0, false));
                    ShearAreaMode::User { asy: a, asz: b }
                }
            };
        }
        if ui
            .add_enabled(
                *mode != ShearAreaMode::Auto,
                egui::Button::new(tr("Reset")).small(),
            )
            .clicked()
        {
            *mode = ShearAreaMode::Auto;
        }
    });
    match mode {
        ShearAreaMode::User { asy, asz } => {
            ui.horizontal_wrapped(|ui| {
                ui.label("Asy");
                ui.add(
                    unit_drag(asy, u, Quantity::Area)
                        .speed(u.factor(Quantity::Area) * 1e-4)
                        .range(0.0..=1.0e6),
                );
                ui.label("Asz");
                ui.add(
                    unit_drag(asz, u, Quantity::Area)
                        .speed(u.factor(Quantity::Area) * 1e-4)
                        .range(0.0..=1.0e6),
                );
            });
        }
        ShearAreaMode::Auto => {
            if let Some((a, b, fem)) = auto {
                ui.label(theme::small(format!(
                    "Asy {} · Asz {} ({})",
                    val(u, Quantity::Area, a),
                    val(u, Quantity::Area, b),
                    if fem {
                        tr("warping FEM")
                    } else {
                        tr("estimate")
                    }
                )));
            }
        }
        ShearAreaMode::Off => {
            ui.label(theme::small(tr(
                "Shear deformation neglected for this section",
            )));
        }
    }
}

/// Draw the section outline (outer + holes) scaled into a square.
pub fn preview(ui: &mut egui::Ui, shape: &SectionShape, size: f32) {
    let (rect, _) = ui.allocate_exact_size(egui::vec2(size, size), egui::Sense::hover());
    let painter = ui.painter_at(rect);
    painter.rect_stroke(
        rect,
        2.0,
        egui::Stroke::new(1.0_f32, ui.visuals().widgets.noninteractive.bg_stroke.color),
        egui::StrokeKind::Inside,
    );
    let loops = props::preview_loops(shape);
    let Some(first) = loops.first() else {
        painter.text(
            rect.center(),
            egui::Align2::CENTER_CENTER,
            "invalid",
            egui::FontId::proportional(12.0),
            ui.visuals().error_fg_color,
        );
        return;
    };
    let (mut x0, mut x1, mut y0, mut y1) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
    for p in first {
        x0 = x0.min(p[0]);
        x1 = x1.max(p[0]);
        y0 = y0.min(p[1]);
        y1 = y1.max(p[1]);
    }
    let span = (x1 - x0).max(y1 - y0).max(1e-9);
    let s = (size as f64 - 24.0) / span;
    let (cx, cy) = ((x0 + x1) / 2.0, (y0 + y1) / 2.0);
    let to = |p: &[f64; 2]| {
        egui::pos2(
            rect.center().x + ((p[0] - cx) * s) as f32,
            rect.center().y - ((p[1] - cy) * s) as f32,
        )
    };
    let accent = ui.visuals().selection.bg_fill;
    for (k, lp) in loops.iter().enumerate() {
        let pts: Vec<egui::Pos2> = lp.iter().map(to).collect();
        let stroke = egui::Stroke::new(if k == 0 { 2.0_f32 } else { 1.5 }, accent);
        painter.add(egui::Shape::closed_line(pts, stroke));
    }
    // Centroid marker.
    if let Ok(v) = props::compute(shape) {
        let c = to(&[x0 + v.cy, y1 - v.cz]);
        let col = ui.visuals().warn_fg_color;
        painter.line_segment(
            [c - egui::vec2(6.0, 0.0), c + egui::vec2(6.0, 0.0)],
            egui::Stroke::new(1.0_f32, col),
        );
        painter.line_segment(
            [c - egui::vec2(0.0, 6.0), c + egui::vec2(0.0, 6.0)],
            egui::Stroke::new(1.0_f32, col),
        );
    }
}

/// Edit a named-dimension list with length-unit drags.
fn dims_editor(
    ui: &mut egui::Ui,
    id: &str,
    u: UnitSystem,
    dims: &[(&'static str, f64)],
) -> Vec<f64> {
    let mut out: Vec<f64> = dims.iter().map(|d| d.1).collect();
    egui::Grid::new(id)
        .num_columns(2)
        .spacing([8.0, 2.0])
        .show(ui, |ui| {
            for (k, (name, _)) in dims.iter().enumerate() {
                ui.label(trs(*name));
                ui.add(
                    unit_drag(&mut out[k], u, Quantity::Length)
                        .speed(u.factor(Quantity::Length) * 0.001)
                        .range(0.0..=1.0e3),
                );
                ui.end_row();
            }
        });
    out
}

fn user_editor(ui: &mut egui::Ui, id: &str, u: UnitSystem, shape: &mut UserShape) {
    let mut k = shape.kind_index();
    egui::ComboBox::from_id_salt(format!("{id}_kind"))
        .selected_text(trs(UserShape::KINDS[k]))
        .show_ui(ui, |ui| {
            for (i, name) in UserShape::KINDS.iter().enumerate() {
                ui.selectable_value(&mut k, i, trs(*name));
            }
        });
    if k != shape.kind_index() {
        *shape = UserShape::default_of(k);
    }
    let v = dims_editor(ui, id, u, &shape.dims());
    shape.set_dims(&v);
}

fn psc_editor(ui: &mut egui::Ui, id: &str, u: UnitSystem, p: &mut PscParams, kind_fixed: bool) {
    ui.add_enabled_ui(!kind_fixed, |ui| {
        egui::ComboBox::from_id_salt(format!("{id}_psc"))
            .selected_text(trs(p.kind.label()))
            .show_ui(ui, |ui| {
                for k in PscKind::ALL {
                    if ui.selectable_label(p.kind == k, trs(k.label())).clicked() && p.kind != k {
                        *p = PscParams::default_of(k);
                    }
                }
            });
    });
    if p.kind == PscKind::NCell {
        ui.horizontal_wrapped(|ui| {
            ui.label(tr("Cells"));
            ui.add_enabled(
                !kind_fixed,
                egui::DragValue::new(&mut p.cells).range(1..=20),
            );
        });
    }
    let v = dims_editor(ui, id, u, &p.dims());
    p.set_dims(&v);
}

/// i / j shape pair editor (same kind enforced: the j shape follows the
/// i shape's kind).
fn pair_editor(
    ui: &mut egui::Ui,
    id: &str,
    u: UnitSystem,
    i: &mut SectionShape,
    j: &mut SectionShape,
) {
    // Base kind selector: User kinds + PSC kinds.
    let mut base = match i {
        SectionShape::Psc(p) => 100 + PscKind::ALL.iter().position(|k| *k == p.kind).unwrap_or(0),
        SectionShape::User(us) => us.kind_index(),
        _ => 4,
    };
    let base_label = |b: usize| -> String {
        if b >= 100 {
            PscKind::ALL[b - 100].label().into()
        } else {
            trf!("User {}", "用户 {}", UserShape::KINDS[b])
        }
    };
    let before = base;
    egui::ComboBox::from_id_salt(format!("{id}_base"))
        .selected_text(trs(base_label(base)))
        .width(200.0)
        .show_ui(ui, |ui| {
            for b in (0..UserShape::KINDS.len()).chain(100..100 + PscKind::ALL.len()) {
                ui.selectable_value(&mut base, b, trs(base_label(b)));
            }
        });
    if base != before || std::mem::discriminant(i) != std::mem::discriminant(j) {
        let mk = |b: usize| {
            if b >= 100 {
                SectionShape::Psc(PscParams::default_of(PscKind::ALL[b - 100]))
            } else {
                SectionShape::User(UserShape::default_of(b))
            }
        };
        *i = mk(base);
        *j = mk(base);
    }
    ui.columns(2, |cols| {
        for (k, (ui, shape)) in cols.iter_mut().zip([&mut *i, &mut *j]).enumerate() {
            ui.strong(trs(if k == 0 { "i-end" } else { "j-end" }));
            let sid = format!("{id}_{k}");
            match shape {
                SectionShape::User(us) => {
                    let v = dims_editor(ui, &sid, u, &us.dims());
                    us.set_dims(&v);
                }
                SectionShape::Psc(p) => {
                    if p.kind == PscKind::NCell {
                        ui.horizontal_wrapped(|ui| {
                            ui.label(tr("Cells"));
                            ui.add(egui::DragValue::new(&mut p.cells).range(1..=20));
                        });
                    }
                    let v = dims_editor(ui, &sid, u, &p.dims());
                    p.set_dims(&v);
                }
                _ => {}
            }
        }
    });
    // Keep the cell count equal on both ends.
    if let (SectionShape::Psc(a), SectionShape::Psc(b)) = (&*i, &mut *j) {
        b.cells = a.cells;
    }
}

fn var_row(ui: &mut egui::Ui, label: &str, v: &mut Variation) {
    ui.horizontal_wrapped(|ui| {
        ui.label(trs(label));
        for x in Variation::ALL {
            ui.radio_value(v, x, trs(x.label()));
        }
    });
}

// ── Material window ─────────────────────────────────────────────────────

fn material_window(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.p3.material.clone() else {
        return;
    };
    let u = app.display_units();
    let mut open = true;
    let (mut ok, mut apply, mut cancel) = (false, false, false);
    let title = match d.editing {
        Some(id) => trf!("Material Data — {}", "材料数据 — {}", id.0),
        None => tr("Material Data — new").to_string(),
    };
    egui::Window::new(title.clone())
        .id(egui::Id::unique("nx_p3_material"))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(300.0, 140.0))
        .dockable(ctx, egui::Id::unique("nx_p3_material"), title)
        .open(&mut open)
        .show_scrolled(ctx, |ui| {
            egui::Grid::new("p3_mat_head").num_columns(2).spacing([8.0, 3.0]).show(ui, |ui| {
                ui.label(tr("Material ID"));
                ui.label(theme::mono(d.prop.id.0.to_string()));
                ui.end_row();
                ui.label(tr("Name"));
                ui.text_edit_singleline(&mut d.prop.name);
                ui.end_row();
                ui.label(tr("Type of Design"));
                ui.horizontal_wrapped(|ui| {
                    for k in MaterialType::ALL {
                        if ui.radio(d.prop.kind == k, trs(k.label())).clicked() && d.prop.kind != k {
                            d.prop.kind = k;
                            d.from_db = k != MaterialType::User;
                            if let Some(std) = props::material_standards(k).first() {
                                d.standard = std.to_string();
                                d.grade = props::material_grades(std)[0].grade.to_string();
                            }
                        }
                    }
                });
                ui.end_row();
            });
            ui.separator();
            if d.prop.kind != MaterialType::User {
                ui.horizontal_wrapped(|ui| {
                    ui.checkbox(&mut d.from_db, tr("Standard"));
                    ui.add_enabled_ui(d.from_db, |ui| {
                        egui::ComboBox::from_id_salt("p3_mat_std")
                            .selected_text(trs(d.standard.clone()))
                            .width(140.0)
                            .show_ui(ui, |ui| {
                                for s in props::material_standards(d.prop.kind) {
                                    if ui.selectable_label(d.standard == s, trs(s)).clicked() {
                                        d.standard = s.into();
                                        d.grade = props::material_grades(s)[0].grade.into();
                                    }
                                }
                            });
                        ui.label(tr("DB"));
                        egui::ComboBox::from_id_salt("p3_mat_grade")
                            .selected_text(trs(d.grade.clone()))
                            .width(90.0)
                            .show_ui(ui, |ui| {
                                for r in props::material_grades(&d.standard) {
                                    ui.selectable_value(&mut d.grade, r.grade.to_string(), trs(r.grade));
                                }
                            });
                    });
                });
                if d.from_db
                    && let Some(r) = props::material_db_lookup(&d.standard, &d.grade)
                {
                    {
                        // Re-load the row whenever the choice changes.
                        if d.prop.standard != r.standard || d.prop.grade != r.grade {
                            let (id, name_was_grade) = (d.prop.id, d.prop.name == d.prop.grade || d.prop.name.is_empty());
                            let name = d.prop.name.clone();
                            d.prop = MaterialProp::from_db(id, r);
                            if !name_was_grade {
                                d.prop.name = name;
                            }
                        }
                        let col = match r.quality {
                            props::DbQuality::Verified => ui.visuals().text_color(),
                            _ => ui.visuals().warn_fg_color,
                        };
                        ui.label(theme::small(trf!("Data: {} — {}", "数据：{} — {}", viewport_poc::i18n::trs(r.quality.label()), r.source)).color(col))
                            .on_hover_text(trs(r.source));
                        if !r.design.is_empty() {
                            let txt: Vec<String> = r.design.iter().map(|(k, v)| trf!("{k} = {v} MPa", "{k} = {v} MPa")).collect();
                            ui.label(theme::small(txt.join("   ")));
                        }
                        if !r.bands.is_empty() {
                            let mut lo = 0.0;
                            let mut txt = Vec::new();
                            for b in r.bands {
                                txt.push(trf!("t {lo}–{} mm: fd {} / fvd {}", "t {lo}–{} mm：fd {} / fvd {}", b.t_max_mm, b.fd, b.fvd));
                                lo = b.t_max_mm;
                            }
                            ui.label(theme::small(txt.join("   ")));
                        }
                    }
                }
            }
            ui.add_space(4.0);
            ui.add_enabled_ui(!d.from_db || d.prop.kind == MaterialType::User, |ui| {
                egui::Grid::new("p3_mat_vals").num_columns(2).spacing([8.0, 3.0]).show(ui, |ui| {
                    ui.label(trs(qlabel(u, "Modulus of Elasticity", Quantity::Stress)));
                    let before_e = d.prop.e;
                    ui.add(unit_drag(&mut d.prop.e, u, Quantity::Stress).speed(1.0e8));
                    ui.end_row();
                    ui.label(tr("Poisson's Ratio"));
                    let before_nu = d.prop.nu;
                    ui.add(egui::DragValue::new(&mut d.prop.nu).speed(0.005).range(0.0..=0.499));
                    ui.end_row();
                    if d.prop.e != before_e || d.prop.nu != before_nu {
                        d.prop.g = d.prop.e / (2.0 * (1.0 + d.prop.nu));
                    }
                    ui.label(trs(qlabel(u, "Shear Modulus", Quantity::Stress)));
                    ui.add(unit_drag(&mut d.prop.g, u, Quantity::Stress).speed(1.0e8));
                    ui.end_row();
                    ui.label(tr("Density (kg/m³)"));
                    ui.add(egui::DragValue::new(&mut d.prop.density).speed(10.0).range(1.0..=1.0e5));
                    ui.end_row();
                    ui.label(tr("Thermal Coefficient (1/[T])"));
                    ui.add(egui::DragValue::new(&mut d.prop.alpha).speed(1e-7).max_decimals(8));
                    ui.end_row();
                    ui.label(trs(qlabel(u, if d.prop.kind == MaterialType::Concrete { "fck" } else { "fy" }, Quantity::Stress)));
                    ui.add(unit_drag(&mut d.prop.strength, u, Quantity::Stress).speed(1.0e6));
                    ui.end_row();
                });
            });
            ui.separator();
            let mut td = d.prop.time_dependent.is_some();
            ui.checkbox(&mut td, tr("Time Dependent Material (creep / shrinkage) — placeholder"));
            if td && d.prop.time_dependent.is_none() {
                d.prop.time_dependent = Some(TimeDependentPlaceholder {
                    model: "JTG 3362-2018".into(),
                    humidity: 70.0,
                    shrinkage_age: 3.0,
                });
            } else if !td {
                d.prop.time_dependent = None;
            }
            if let Some(t) = d.prop.time_dependent.as_mut() {
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Code"));
                    egui::ComboBox::from_id_salt("p3_td_code").selected_text(trs(t.model.clone())).show_ui(ui, |ui| {
                        for c in ["JTG 3362-2018", "CEB-FIP 1990", "CEB-FIP 2010", "ACI 209"] {
                            ui.selectable_value(&mut t.model, c.to_string(), trs(c));
                        }
                    });
                    ui.label(tr("RH (%)"));
                    ui.add(egui::DragValue::new(&mut t.humidity).range(20.0..=100.0));
                    ui.label(tr("t_s (day)"));
                    ui.add(egui::DragValue::new(&mut t.shrinkage_age).range(0.0..=365.0));
                });
                ui.label(
                    theme::small(tr("Stored with the material; used by the construction-stage / creep phase (not yet implemented)."))
                        .color(ui.visuals().weak_text_color()),
                );
            }
            ui.separator();
            let out = theme::ok_apply_cancel_footer(ui, true);
            ok = out.ok;
            apply = out.apply;
            cancel = out.cancel;
        });
    let mut keep = open && !cancel;
    if ok || apply {
        let prop = d.prop.clone();
        let label = match d.editing {
            Some(id) => trf!(
                "Modify material {} '{}'",
                "修改材料 {} '{}'",
                id.0,
                prop.name
            ),
            None => trf!(
                "Add material {} '{}'",
                "添加材料 {} '{}'",
                prop.id.0,
                prop.name
            ),
        };
        let editing = d.editing;
        let done = app.commit_prop(label, |m| match editing {
            Some(_) => m.update_material(prop),
            None => m.add_material(prop).map(|_| ()),
        });
        if done {
            if ok {
                keep = false;
            } else if let Some(model) = app.project.model.as_ref() {
                // Apply: continue with a fresh "new" draft keeping the type.
                if d.editing.is_none() {
                    let kind = d.prop.kind;
                    let mut nd = MaterialDraft::new(model);
                    nd.prop.kind = kind;
                    nd.prop.id = model.next_material_id();
                    d = nd;
                }
            }
        }
    }
    app.p3.material = keep.then_some(d);
}

// ── Section window ──────────────────────────────────────────────────────

fn section_window(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.p3.section.clone() else {
        return;
    };
    let u = app.display_units();
    let mut open = true;
    let (mut ok, mut apply, mut cancel, mut refine) = (false, false, false, false);
    let fem_running = app
        .p3
        .fem
        .as_ref()
        .map(|j| (j.section, j.started.elapsed().as_secs()));
    let fem_auto = app
        .project
        .model
        .as_ref()
        .is_some_and(|m| m.loads().analysis.structure.section_fem_auto);
    let mut set_auto: Option<bool> = None;
    let mut auto_created: Option<SectionId> = None;
    let title = match d.editing {
        Some(id) => trf!("Section Data — {}", "截面数据 — {}", id.0),
        None => tr("Section Data — new").to_string(),
    };
    egui::Window::new(title.clone())
        .id(egui::Id::unique("nx_p3_section"))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(280.0, 120.0))
        .dockable(ctx, egui::Id::unique("nx_p3_section"), title)
        .open(&mut open)
        .show_scrolled_footer(ctx, false, |ui| {
            ui.horizontal_wrapped(|ui| {
                for (t, l) in [
                    (SectionTab::DbUser, "DB/User"),
                    (SectionTab::Value, "Value"),
                    (SectionTab::Psc, "PSC"),
                    (SectionTab::Tapered, "Tapered"),
                ] {
                    ui.selectable_value(&mut d.tab, t, trs(l));
                }
                for l in ["SRC", "Combined", "Composite", "Steel Girder"] {
                    ui.add_enabled(false, egui::Button::selectable(false, trs(l)))
                        .on_disabled_hover_text(tr("Planned (placeholder)"));
                }
            });
            ui.separator();
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Section ID"));
                ui.label(theme::mono(
                    d.editing.map(|i| i.0).unwrap_or_else(|| app.project.model.as_ref().map(|m| m.next_section_id().0).unwrap_or(1)).to_string(),
                ));
                ui.label(tr("Name"));
                ui.add(egui::TextEdit::singleline(&mut d.name).desired_width(140.0));
            });
            ui.columns(2, |cols| {
                let ui = &mut cols[0];
                match d.tab {
                    SectionTab::DbUser => {
                        ui.horizontal_wrapped(|ui| {
                            ui.radio_value(&mut d.use_db, true, tr("DB"));
                            ui.radio_value(&mut d.use_db, false, tr("User"));
                        });
                        if d.use_db {
                            egui::ComboBox::from_id_salt("p3_db_family")
                                .selected_text(trs(d.family.label()))
                                .width(220.0)
                                .show_ui(ui, |ui| {
                                    for f in DbFamily::ALL {
                                        if ui.selectable_label(d.family == f, trs(f.label())).clicked() && d.family != f {
                                            d.family = f;
                                            d.designation = f.designations()[0].into();
                                        }
                                    }
                                });
                            let q = d.family.designation_quality(&d.designation);
                            ui.label(theme::small(match (q, d.family) {
                                (props::DbQuality::Unverified, props::DbFamily::GbI | props::DbFamily::GbH | props::DbFamily::GbChannel | props::DbFamily::GbAngle) =>
                                    "Legacy key — not a size of the standard (kept so old models open); check before design use",
                                (props::DbQuality::Unverified, _) => "Table not verified against the standard (GB/T 706 Table A.4 unequal angles unavailable) — check before design use",
                                (props::DbQuality::Verified, _) => "Verified: GB/T 706-2016 Annex A / GB/T 11263-2017 Table 1 (tapered flanges, r, r1 modelled; A, I, W, i within 1–2 %)",
                                _ => "Crate table (dimensions only; properties integrated from the outline)",
                            }).color(if q == props::DbQuality::Unverified { ui.visuals().warn_fg_color } else { ui.visuals().weak_text_color() }));
                            ui.add(egui::TextEdit::singleline(&mut d.filter).hint_text(tr("filter")).desired_width(220.0));
                            let filter = d.filter.to_uppercase();
                            egui::ScrollArea::vertical().id_salt("p3_db_list").max_height(160.0).show(ui, |ui| {
                                for des in d.family.designations().iter().filter(|x| x.to_uppercase().contains(filter.as_str())) {
                                    let r = ui.selectable_label(d.designation == *des, trs(*des));
                                    if d.scroll_db && d.designation == *des {
                                        r.scroll_to_me(Some(egui::Align::Center));
                                        d.scroll_db = false;
                                    }
                                    if r.clicked() {
                                        if d.name.starts_with("Sect") || d.family.designations().contains(&d.name.as_str()) {
                                            d.name = des.to_string();
                                        }
                                        d.designation = des.to_string();
                                    }
                                }
                            });
                        } else {
                            user_editor(ui, "p3_user", u, &mut d.user);
                        }
                    }
                    SectionTab::Value => {
                        egui::Grid::new("p3_value").num_columns(2).spacing([8.0, 3.0]).show(ui, |ui| {
                            let v = &mut d.value;
                            for (name, q, x) in [
                                ("Area", Quantity::Area, &mut v.area),
                                ("Iyy", Quantity::Inertia, &mut v.iy),
                                ("Izz", Quantity::Inertia, &mut v.iz),
                                ("Ixx (J)", Quantity::Inertia, &mut v.j),
                                ("Depth (drawing)", Quantity::Length, &mut v.depth),
                                ("Width (drawing)", Quantity::Length, &mut v.width),
                            ] {
                                ui.label(trs(name));
                                ui.add(unit_drag(x, u, q).speed(u.factor(q) * 1e-3).range(0.0..=1.0e6));
                                ui.end_row();
                            }
                        });
                    }
                    SectionTab::Psc => {
                        let fixed = false;
                        psc_editor(ui, "p3_psc", u, &mut d.psc, fixed);
                        ui.label(theme::small(tr("Box: top of deck at 0; webs vertical; haunch = 45° chamfer at the cell's top corners")).color(ui.visuals().weak_text_color()));
                    }
                    SectionTab::Tapered => {
                        let (mut i, mut j) = (d.taper_i.clone(), d.taper_j.clone());
                        pair_editor(ui, "p3_taper", u, &mut i, &mut j);
                        d.taper_i = i;
                        d.taper_j = j;
                        var_row(ui, "Iyy variation", &mut d.y_var);
                        var_row(ui, "Izz variation", &mut d.z_var);
                        ui.label(theme::small(tr("Solver elements are prismatic: the member uses the harmonic-mean equivalent of A, I, J over its length (approximate).")).color(ui.visuals().weak_text_color()));
                    }
                }
                let ui = &mut cols[1];
                let shape = d.shape();
                preview(ui, &shape, 210.0);
                match props::compute(&shape) {
                    Ok(mut v) => {
                        // Show the stored (possibly FEM-refined) J of an unchanged section.
                        if let Some(s) = d.editing.and_then(|id| app.project.model.as_ref()?.section_prop(id).cloned())
                            && s.shape == shape
                        {
                            v = s.values;
                        }
                        values_grid(ui, "p3_sec_vals", u, &v);
                        shear_area_row(ui, u, &shape, &v, &mut d.shear);
                    }
                    Err(e) => {
                        ui.colored_label(
                            ui.visuals().error_fg_color,
                            props::translate_civil_error(&e),
                        );
                    }
                }
            });
            // FEM refine / automatic-FEM rows span the full dialog width
            // (UI-leftovers round: in the right column the checkbox text ran
            // past the dialog edge).
            let shape = d.shape();
            if props::compute(&shape).is_ok() {
                let can_refine = !matches!(shape, SectionShape::Value(_) | SectionShape::Tapered { .. });
                ui.horizontal_wrapped(|ui| {
                    match fem_running {
                        Some((sid, secs)) => {
                            ui.spinner();
                            ui.label(theme::small(trf!("Refine J running for section {} ({secs} s)", "精化 J 正在运行，截面 {}（{secs} s）", sid.0)));
                        }
                        None => {
                            refine = ui
                                .add_enabled(can_refine && d.editing.is_some(), egui::Button::new(tr("Refine J / Iw / shear (FEM)")))
                                .on_hover_text(tr("Warping FEM in the background (typically under a second in release builds): J, Iw, shear centre and effective shear areas. Save the section first."))
                                .on_disabled_hover_text(tr("Available for saved geometric sections"))
                                .clicked();
                        }
                    }
                });
                ui.horizontal_wrapped(|ui| {
                    let mut auto = fem_auto;
                    ui.checkbox(&mut auto, tr("Compute J / Iw / shear areas by FEM after OK"));
                    if ui.add_enabled(!auto, egui::Button::new(tr("Reset")).small()).clicked() {
                        auto = true;
                    }
                    if auto != fem_auto {
                        set_auto = Some(auto);
                    }
                });
                ui.label(theme::small(tr("default on: release timings 0.002–0.08 s for the library shapes; off = closed-form J and estimated shear areas")));
            }
        }, Some(|ui: &mut egui::Ui| {
            let out = theme::ok_apply_cancel_footer(ui, true);
            ok = out.ok;
            apply = out.apply;
            cancel = out.cancel;
        }));
    let mut keep = open && !cancel;
    if ok || apply {
        let shape = d.shape();
        let name = d.name.trim().to_string();
        let editing = d.editing;
        let shear = d.shear;
        let label = match editing {
            Some(id) => trf!("Modify section {} '{name}'", "修改截面 {} '{name}'", id.0),
            None => trf!("Add section '{name}'", "添加截面 '{name}'"),
        };
        let mut created = None;
        let done = app.commit_prop(label, |m| match editing {
            Some(id) => m
                .update_section(id, &name, shape)
                .and_then(|_| m.set_section_shear(id, shear)),
            None => m.add_section(&name, shape).and_then(|id| {
                created = Some(id);
                m.set_section_shear(id, shear)
            }),
        });
        if done {
            if ok {
                keep = false;
            } else if let Some(id) = created {
                d.editing = Some(id);
            }
            auto_created = created;
        }
    }
    if let Some(on) = set_auto {
        app.commit_prop(
            if on {
                tr("Automatic section FEM on").to_string()
            } else {
                tr("Automatic section FEM off").to_string()
            },
            |m| {
                m.set_section_fem_auto(on);
                Ok(())
            },
        );
    }
    // Automatic FEM after OK / Apply (geometric, non-tapered sections whose
    // values are not already from the FEM).
    let auto_id = (ok || apply)
        .then(|| d.editing.or(auto_created))
        .flatten()
        .filter(|&id| {
            app.project.model.as_ref().is_some_and(|m| {
                m.loads().analysis.structure.section_fem_auto
                    && m.section_prop(id).is_some_and(|s| {
                        !matches!(
                            s.shape,
                            SectionShape::Value(_) | SectionShape::Tapered { .. }
                        ) && s.values.j_method != JMethod::Fem
                    })
            })
        });
    if let Some(id) = (refine.then_some(d.editing).flatten()).or(auto_id) {
        app.start_refine_j(id);
    }
    app.p3.section = keep.then_some(d);
}

// ── Tapered Section Group window ────────────────────────────────────────

fn taper_group_window(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.p3.taper_group.clone() else {
        return;
    };
    let u = app.display_units();
    let mut open = true;
    let (mut ok, mut close) = (false, false);
    let n_sel = app.selected.member_count();
    let groups: Vec<(String, usize)> = app
        .project
        .model
        .as_ref()
        .map(|m| {
            m.tapered_groups()
                .iter()
                .map(|g| (g.name.clone(), g.members.len()))
                .collect()
        })
        .unwrap_or_default();
    let mut delete: Option<String> = None;
    egui::Window::new(tr("Tapered Section Group"))
        .id(egui::Id::unique("nx_p3_taper_group"))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(300.0, 130.0))
        .dockable(
            ctx,
            egui::Id::unique("nx_p3_taper_group"),
            tr("Tapered Section Group"),
        )
        .open(&mut open)
        .show_scrolled(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Group Name"));
                ui.add(egui::TextEdit::singleline(&mut d.name).desired_width(100.0));
                ui.label(
                    theme::small(trf!(
                        "Element list: {n_sel} selected element(s), must form one chain",
                        "单元列表：已选择 {n_sel} 个单元，必须构成一条连续链"
                    ))
                    .color(ui.visuals().weak_text_color()),
                );
            });
            ui.separator();
            let (mut i, mut j) = (d.i.clone(), d.j.clone());
            pair_editor(ui, "p3_tg", u, &mut i, &mut j);
            d.i = i;
            d.j = j;
            ui.horizontal_wrapped(|ui| {
                ui.label(tr(
                    "Section shape variation: d(t) = d_i + (d_j − d_i)·t^n,  n =",
                ));
                ui.add(
                    egui::DragValue::new(&mut d.exponent)
                        .speed(0.1)
                        .range(0.1..=10.0),
                );
                ui.checkbox(&mut d.symmetric, tr("Symmetric about mid-chain"));
            });
            var_row(ui, "Iyy variation", &mut d.y_var);
            var_row(ui, "Izz variation", &mut d.z_var);
            ui.horizontal_wrapped(|ui| {
                ui.vertical(|ui| {
                    ui.label(theme::small(tr("i-end")));
                    preview(ui, &d.i, 120.0);
                });
                ui.vertical(|ui| {
                    ui.label(theme::small(tr("j-end")));
                    preview(ui, &d.j, 120.0);
                });
            });
            ui.separator();
            ui.horizontal_wrapped(|ui| {
                ok = ui
                    .add_enabled(n_sel > 0, egui::Button::new(tr("Add")))
                    .clicked();
                close = ui.button(tr("Close")).clicked();
            });
            if !groups.is_empty() {
                ui.separator();
                ui.label(tr("Defined groups"));
                for (name, n) in &groups {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(theme::mono(trf!(
                            "{name}  ({n} elements)",
                            "{name}（{n} 个单元）"
                        )));
                        if ui.small_button(tr("Delete")).clicked() {
                            delete = Some(name.clone());
                        }
                    });
                }
            }
        });
    if ok {
        let ids: Vec<MemberId> = app.selected.members().to_vec();
        let dd = d.clone();
        app.commit_prop(
            trf!("Tapered Section Group '{}'", "变截面组 '{}'", dd.name),
            |m| {
                m.create_tapered_group(
                    &dd.name,
                    &ids,
                    dd.i.clone(),
                    dd.j.clone(),
                    dd.exponent,
                    dd.symmetric,
                    dd.y_var,
                    dd.z_var,
                )
                .map(|_| ())
            },
        );
    }
    if let Some(name) = delete {
        app.commit_prop(
            trf!("Delete tapered group '{name}'", "删除变截面组 '{name}'"),
            |m| m.delete_tapered_group(&name),
        );
    }
    app.p3.taper_group = (open && !close).then_some(d);
}

// ── Assign window ───────────────────────────────────────────────────────

fn assign_window(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.p3.assign.clone() else {
        return;
    };
    let Some(model) = app.project.model.as_ref() else {
        app.p3.assign = None;
        return;
    };
    let mats: Vec<(MaterialId, String)> = model
        .materials()
        .iter()
        .map(|m| (m.id, m.name.clone()))
        .collect();
    let secs: Vec<(SectionId, String)> = model
        .sections()
        .iter()
        .map(|s| (s.id, s.name.clone()))
        .collect();
    let n_sel = app.selected.member_count();
    let mut open = true;
    let (mut apply, mut close) = (false, false);
    egui::Window::new(tr("Assign Material / Section"))
        .id(egui::Id::unique("nx_p3_assign"))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(320.0, 160.0))
        .dockable(ctx, egui::Id::unique("nx_p3_assign"), tr("Assign Material / Section"))
        .open(&mut open)
        .show_scrolled(ctx, |ui| {
            ui.label(theme::small(trf!("{n_sel} selected element(s)", "已选择 {n_sel} 个单元")).color(ui.visuals().weak_text_color()));
            let name = |list: &[(u32, String)], id: Option<u32>| {
                id.and_then(|i| list.iter().find(|x| x.0 == i).map(|x| format!("{} {}", x.0, x.1)))
                    .unwrap_or_else(|| "(unchanged)".into())
            };
            let ml: Vec<(u32, String)> = mats.iter().map(|(i, n)| (i.0, n.clone())).collect();
            let sl: Vec<(u32, String)> = secs.iter().map(|(i, n)| (i.0, n.clone())).collect();
            egui::Grid::new("p3_assign").num_columns(2).show(ui, |ui| {
                ui.label(tr("Material"));
                egui::ComboBox::from_id_salt("p3_assign_mat").selected_text(trs(name(&ml, d.material.map(|x| x.0)))).show_ui(ui, |ui| {
                    ui.selectable_value(&mut d.material, None, tr("(unchanged)"));
                    for (id, n) in &mats {
                        ui.selectable_value(&mut d.material, Some(*id), format!("{} {n}", id.0));
                    }
                });
                ui.end_row();
                ui.label(tr("Section"));
                egui::ComboBox::from_id_salt("p3_assign_sec").selected_text(trs(name(&sl, d.section.map(|x| x.0)))).show_ui(ui, |ui| {
                    ui.selectable_value(&mut d.section, None, tr("(unchanged)"));
                    for (id, n) in &secs {
                        ui.selectable_value(&mut d.section, Some(*id), format!("{} {n}", id.0));
                    }
                });
                ui.end_row();
            });
            ui.label(theme::small(tr("Tip: drag a material or section from Works › Properties onto an element in the tree.")).color(ui.visuals().weak_text_color()));
            ui.horizontal_wrapped(|ui| {
                apply = ui.add_enabled(n_sel > 0, egui::Button::new(tr("Apply"))).clicked();
                close = ui.button(tr("Close")).clicked();
            });
        });
    if apply {
        let ids: Vec<MemberId> = app.selected.members().to_vec();
        let (mat, sec) = (d.material, d.section);
        app.commit_prop(
            trf!(
                "Assign properties to {} element(s)",
                "为 {} 个单元赋予特性",
                ids.len()
            ),
            |m| m.assign_properties(&ids, mat, sec),
        );
    }
    app.p3.assign = (open && !close).then_some(d);
}

// ── Works tree branch ───────────────────────────────────────────────────

/// Works › Properties branch: materials, sections and tapered groups as
/// drag sources.  Returns an edit request (double-click).
pub fn works_properties_branch(ui: &mut egui::Ui, model: &EditModel) -> Option<PropDrag> {
    let mut edit = None;
    egui::CollapsingHeader::new(trf!(
        "Properties ({} material, {} section)",
        "特性（{} 个材料，{} 个截面）",
        model.materials().len(),
        model.sections().len()
    ))
    .id_salt("works_properties")
    .default_open(true)
    .show(ui, |ui| {
        egui::CollapsingHeader::new(trf!(
            "Materials ({})",
            "材料（{}）",
            model.materials().len()
        ))
        .id_salt("works_materials")
        .default_open(true)
        .show(ui, |ui| {
            for m in model.materials() {
                let n = model.members_with_material(m.id).len();
                let id = egui::Id::unique(("drag_mat", m.id.0));
                let r = ui
                    .dnd_drag_source(id, PropDrag::Material(m.id), |ui| {
                        ui.label(format!("{}: {} [{}] ({n})", m.id.0, m.name, m.kind.label()));
                    })
                    .response;
                if r.double_clicked() {
                    edit = Some(PropDrag::Material(m.id));
                }
            }
        });
        egui::CollapsingHeader::new(trf!("Sections ({})", "截面（{}）", model.sections().len()))
            .id_salt("works_sections")
            .default_open(true)
            .show(ui, |ui| {
                for s in model.sections() {
                    let n = model.members_with_section(s.id).len();
                    let id = egui::Id::unique(("drag_sec", s.id.0));
                    let r = ui
                        .dnd_drag_source(id, PropDrag::Section(s.id), |ui| {
                            ui.label(format!(
                                "{}: {} [{} {}] ({n})",
                                s.id.0,
                                s.name,
                                s.shape.type_label(),
                                s.shape.shape_label()
                            ));
                        })
                        .response;
                    if r.double_clicked() {
                        edit = Some(PropDrag::Section(s.id));
                    }
                }
            });
        if !model.tapered_groups().is_empty() {
            egui::CollapsingHeader::new(trf!(
                "Tapered Groups ({})",
                "变截面组（{}）",
                model.tapered_groups().len()
            ))
            .id_salt("works_tgroups")
            .show(ui, |ui| {
                for g in model.tapered_groups() {
                    ui.label(trf!(
                        "{}: {} element(s)",
                        "{}：{} 个单元",
                        g.name,
                        g.members.len()
                    ));
                }
            });
        }
        ui.label(
            theme::small(tr(
                "Drag onto an element (tree) to assign · double-click to edit",
            ))
            .color(ui.visuals().weak_text_color()),
        );
    });
    edit
}

impl ViewportApp {
    /// Open the dialog for an existing library entry.
    pub(crate) fn edit_prop(&mut self, what: PropDrag) {
        let Some(model) = self.project.model.as_ref() else {
            return;
        };
        match what {
            PropDrag::Material(id) => {
                if let Some(m) = model.material(id) {
                    self.p3.material = Some(MaterialDraft::edit(m));
                }
            }
            PropDrag::Section(id) => self.p3.section = SectionDraft::edit(model, id),
        }
    }
}

// ── Property tables ─────────────────────────────────────────────────────

/// Rows of the Material / Section tables: (id, cells).
pub fn property_rows(model: &EditModel, materials: bool) -> (Vec<String>, Vec<(u32, Vec<String>)>) {
    let u = model.settings().units;
    let n = |q: Quantity, v: f64| fmt_num(u.to_display(q, v));
    if materials {
        (
            vec![
                "ID".into(),
                "Name".into(),
                "Type".into(),
                "Standard".into(),
                "Grade".into(),
                u.header("E", Quantity::Stress),
                "ν".into(),
                u.header("G", Quantity::Stress),
                "ρ (kg/m³)".into(),
                "α (1/°C)".into(),
                "Elements".into(),
            ],
            model
                .materials()
                .iter()
                .map(|m| {
                    (
                        m.id.0,
                        vec![
                            m.name.clone(),
                            m.kind.label().into(),
                            m.standard.clone(),
                            m.grade.clone(),
                            n(Quantity::Stress, m.e),
                            fmt_num(m.nu),
                            n(Quantity::Stress, m.g),
                            fmt_num(m.density),
                            fmt_num(m.alpha),
                            model.members_with_material(m.id).len().to_string(),
                        ],
                    )
                })
                .collect(),
        )
    } else {
        (
            vec![
                "ID".into(),
                "Name".into(),
                "Type".into(),
                "Shape".into(),
                u.header(tr("Area"), Quantity::Area),
                u.header(tr("Iyy"), Quantity::Inertia),
                u.header(tr("Izz"), Quantity::Inertia),
                u.header(tr("Ixx (J)"), Quantity::Inertia),
                "J by".into(),
                "Elements".into(),
            ],
            model
                .sections()
                .iter()
                .map(|s| {
                    let v = &s.values;
                    (
                        s.id.0,
                        vec![
                            s.name.clone(),
                            s.shape.type_label().into(),
                            s.shape.shape_label(),
                            n(Quantity::Area, v.area),
                            n(Quantity::Inertia, v.iy),
                            n(Quantity::Inertia, v.iz),
                            n(Quantity::Inertia, v.j),
                            v.j_method.label().into(),
                            model.members_with_section(s.id).len().to_string(),
                        ],
                    )
                })
                .collect(),
        )
    }
}

/// Editable cells: material Name / E / ν / ρ (user-type or edited values),
/// section Name, and A / Iy / Iz / J of Value sections.
pub fn property_cell_editable(model: &EditModel, materials: bool, id: u32, col: usize) -> bool {
    if materials {
        matches!(col, 0 | 4 | 5 | 7)
    } else {
        col == 0
            || (matches!(col, 3..=6)
                && model
                    .section_prop(SectionId(id))
                    .is_some_and(|s| matches!(s.shape, SectionShape::Value(_))))
    }
}

/// Apply a Material / Section table cell edit (display units).
pub fn apply_property_cell(
    model: &EditModel,
    materials: bool,
    id: u32,
    col: usize,
    text: &str,
) -> Result<EditModel, String> {
    let u = model.settings().units;
    let num = || -> Result<f64, String> {
        text.trim()
            .parse::<f64>()
            .map_err(|_| trf!("'{text}' is not a number", "'{text}' 不是数字"))
    };
    let mut m = model.clone();
    let e = |x: viewport_poc::EditError| x.message();
    if materials {
        let mut p = m
            .material(MaterialId(id))
            .ok_or("material not found")?
            .clone();
        match col {
            0 => p.name = text.trim().to_string(),
            4 => {
                p.e = u.from_display(Quantity::Stress, num()?);
                p.g = p.e / (2.0 * (1.0 + p.nu));
            }
            5 => {
                p.nu = num()?;
                p.g = p.e / (2.0 * (1.0 + p.nu));
            }
            7 => p.density = num()?,
            _ => return Err("column is read-only".into()),
        }
        m.update_material(p).map_err(e)?;
    } else {
        let s = m
            .section_prop(SectionId(id))
            .ok_or("section not found")?
            .clone();
        let mut name = s.name.clone();
        let mut shape = s.shape.clone();
        match (col, &mut shape) {
            (0, _) => name = text.trim().to_string(),
            (3, SectionShape::Value(v)) => v.area = u.from_display(Quantity::Area, num()?),
            (4, SectionShape::Value(v)) => v.iy = u.from_display(Quantity::Inertia, num()?),
            (5, SectionShape::Value(v)) => v.iz = u.from_display(Quantity::Inertia, num()?),
            (6, SectionShape::Value(v)) => v.j = u.from_display(Quantity::Inertia, num()?),
            _ => return Err("column is read-only (edit the section in its dialog)".into()),
        }
        if name.is_empty() {
            return Err("name is empty".into());
        }
        m.update_section(SectionId(id), &name, shape).map_err(e)?;
    }
    Ok(m)
}

/// Material / Section table body for the Table window.  Tail round G:
/// `view` / `visible` are the filtered + sorted rows and display
/// columns (original indices; column 0 is the ID, cells are offset by
/// one); header clicks report the display column for sorting.
#[allow(clippy::too_many_arguments)]
pub fn property_table(
    app: &mut ViewportApp,
    ui: &mut egui::Ui,
    materials: bool,
    view: &[usize],
    visible: &[usize],
    sort_marks: &[Option<(usize, bool)>],
    header_click: &mut Option<(usize, bool)>,
) {
    let Some(model) = app.project.model.as_ref() else {
        return;
    };
    let (header, rows) = property_rows(model, materials);
    let editable: Vec<Vec<bool>> = rows
        .iter()
        .map(|(id, cells)| {
            (0..cells.len())
                .map(|c| property_cell_editable(model, materials, *id, c))
                .collect()
        })
        .collect();
    let mut cell = app.p3.cell.clone();
    let mut commit: Option<(u32, usize, String)> = None;
    let mut delete: Option<u32> = None;
    let mut edit: Option<u32> = None;
    let mut add = false;
    ui.horizontal_wrapped(|ui| {
        add = ui
            .button(trs(if materials {
                "Add Material…"
            } else {
                "Add Section…"
            }))
            .clicked();
        ui.label(
            theme::small(tr(
                "Click a white cell to edit · Edit… opens the dialog · Del refuses entries in use",
            ))
            .color(ui.visuals().weak_text_color()),
        );
    });
    let kind = if materials {
        super::panes::TableKind::MaterialLib
    } else {
        super::panes::TableKind::SectionLib
    };
    let mut row_click: Option<(usize, bool)> = None;
    egui::Grid::new(("nx_prop_table", materials))
        .striped(true)
        .num_columns(visible.len() + 2)
        .spacing([12.0, 2.0])
        .show(ui, |ui| {
            for (dc, &col) in visible.iter().enumerate() {
                let mark = sort_marks.get(dc).copied().flatten();
                let label = match mark {
                    Some((prio, false)) => {
                        format!("{} \u{25b2}{prio}", trs(header[col].as_str()))
                    }
                    Some((prio, true)) => {
                        format!("{} \u{25bc}{prio}", trs(header[col].as_str()))
                    }
                    None => trs(header[col].as_str()).to_string(),
                };
                if ui
                    .add(
                        egui::Label::new(egui::RichText::new(label).strong())
                            .sense(egui::Sense::click()),
                    )
                    .on_hover_text(tr(
                        "Click to sort · Shift-click adds a sort key · click again to reverse / clear",
                    ))
                    .clicked()
                {
                    *header_click =
                        Some((dc, ui.input(|i| i.modifiers.shift)));
                }
            }
            ui.label("");
            ui.label("");
            ui.end_row();
            for &r in view {
                let (id, cells) = &rows[r];
                for &col in visible {
                    if col == 0 {
                        let selected = app.table_ui.is_selected(kind, r);
                        if ui
                            .selectable_label(selected, theme::mono(id.to_string()))
                            .clicked()
                        {
                            row_click = Some((
                                r,
                                ui.input(|i| i.modifiers.ctrl || i.modifiers.command),
                            ));
                        }
                        continue;
                    }
                    let c = col - 1;
                    let Some(text) = cells.get(c) else {
                        ui.label("");
                        continue;
                    };
                    let active = cell.as_ref().is_some_and(|e| e.row == *id && e.col == c);
                    if active {
                        let e = cell.as_mut().unwrap();
                        let resp =
                            ui.add(egui::TextEdit::singleline(&mut e.text).desired_width(80.0));
                        if e.focus {
                            resp.request_focus();
                            e.focus = false;
                        }
                        if resp.lost_focus() {
                            if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                                cell = None;
                            } else {
                                commit = Some((*id, c, e.text.clone()));
                            }
                        }
                    } else if editable[r][c] {
                        if ui
                            .add(egui::Label::new(theme::mono(text)).sense(egui::Sense::click()))
                            .on_hover_text(tr("Click to edit"))
                            .clicked()
                        {
                            cell = Some(super::p2::CellEdit {
                                row: *id,
                                col: c,
                                text: text.clone(),
                                focus: true,
                            });
                        }
                    } else {
                        ui.label(theme::mono(text).color(ui.visuals().weak_text_color()));
                    }
                }
                if ui.small_button(tr("Edit…")).clicked() {
                    edit = Some(*id);
                }
                if ui.small_button(tr("Del")).clicked() {
                    delete = Some(*id);
                }
                ui.end_row();
            }
        });
    if let Some((row, toggle)) = row_click {
        app.table_ui.click_row(kind, row, toggle);
    }
    if rows.is_empty() {
        ui.label(theme::small(tr("(empty)")));
    } else if view.is_empty() {
        ui.label(theme::small(tr(
            "(no rows match the filter — Clear filters to show all)",
        )));
    }
    if let Some((id, col, text)) = commit {
        cell = None;
        if let Some(model) = app.project.model.as_ref() {
            let label = trf!(
                "Table: edit {} {id}",
                "表格：编辑{} {id}",
                if materials { "material" } else { "section" }
            );
            match apply_property_cell(model, materials, id, col, &text) {
                Ok(m) if m.revision() != model.revision() => {
                    app.commit_edit(m, label.clone());
                    app.messages.push(AppMessage::info(label));
                }
                Ok(_) => {}
                Err(e) => app
                    .messages
                    .push(AppMessage::error(trf!("{label}: {e}", "{label}：{e}"))),
            }
        }
    }
    app.p3.cell = cell;
    if add {
        app.open_prop_tool(if materials {
            PropTool::Material
        } else {
            PropTool::Section
        });
    }
    if let Some(id) = edit {
        app.edit_prop(if materials {
            PropDrag::Material(MaterialId(id))
        } else {
            PropDrag::Section(SectionId(id))
        });
    }
    if let Some(id) = delete {
        if materials {
            app.commit_prop(trf!("Delete material {id}", "删除材料 {id}"), |m| {
                m.delete_material(MaterialId(id))
            });
        } else {
            app.commit_prop(trf!("Delete section {id}", "删除截面 {id}"), |m| {
                m.delete_section(SectionId(id))
            });
        }
    }
}

// ── Debug-only screenshot scenarios ─────────────────────────────────────

/// `NX_P3_DEMO=<scenario>` (debug builds only) stages a screenshot.
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    use crate::ui::nx::panes::TableKind;
    use crate::ui::status::BottomTab;
    let Ok(scenario) = std::env::var("NX_P3_DEMO") else {
        return;
    };
    app.load_preset(crate::model::PresetModel::Portal);
    app.bottom_dock_collapsed = false;
    app.bottom_tab = BottomTab::Table;
    let mut s = app.display_settings();
    s.units = UnitSystem::new(
        viewport_poc::units::ForceUnit::KN,
        viewport_poc::units::LengthUnit::Mm,
    );
    app.apply_settings(s, "Unit system: kN · mm");
    let ids: Vec<MemberId> = app
        .project
        .model
        .as_ref()
        .unwrap()
        .members()
        .iter()
        .map(|m| m.id)
        .collect();
    app.commit_prop("Add material Q355".into(), |m| {
        m.add_material(MaterialProp::from_db(
            MaterialId(0),
            props::material_db_lookup("GB 50017-2017", "Q355").unwrap(),
        ))
        .map(|_| ())
    });
    app.commit_prop("Add material C50".into(), |m| {
        m.add_material(MaterialProp::from_db(
            MaterialId(0),
            props::material_db_lookup("JTG 3362-2018", "C50").unwrap(),
        ))
        .map(|_| ())
    });
    app.commit_prop("Add section HEB300".into(), |m| {
        m.add_section(
            "HEB300",
            SectionShape::Db {
                family: DbFamily::EnI,
                designation: "HEB300".into(),
            },
        )
        .map(|_| ())
    });
    app.commit_prop("Add section Box".into(), |m| {
        m.add_section("Box 400x300", SectionShape::User(UserShape::default_of(3)))
            .map(|_| ())
    });
    app.commit_prop("Add section PSC".into(), |m| {
        m.add_section(
            "PSC-1Cell",
            SectionShape::Psc(PscParams::default_of(PscKind::OneCell)),
        )
        .map(|_| ())
    });
    app.commit_prop("Assign".into(), |m| {
        m.assign_properties(&ids, Some(MaterialId(1)), Some(SectionId(1)))
    });
    app.table_kind = TableKind::SectionLib;
    if let Some(t) = crate::ui::nx::registry::tab_for_module(crate::ui::module::WorkModule::Section)
    {
        app.nx_tab = t;
    }
    match scenario.as_str() {
        "material" => {
            app.table_kind = TableKind::MaterialLib;
            app.edit_prop(PropDrag::Material(MaterialId(2)));
        }
        "db" => app.edit_prop(PropDrag::Section(SectionId(1))),
        "user" => app.edit_prop(PropDrag::Section(SectionId(2))),
        "value" => {
            app.commit_prop("Add section Value".into(), |m| {
                m.add_section("Value", SectionShape::Value(ValueSection::default()))
                    .map(|_| ())
            });
            app.edit_prop(PropDrag::Section(SectionId(4)));
        }
        "psc" => app.edit_prop(PropDrag::Section(SectionId(3))),
        "tapered" => {
            // The portal's members M0 → M1 → M2 form one chain: haunched
            // (symmetric) PSC group, then keep the window open for the shot.
            app.selected.clear();
            for id in &ids {
                app.selected.add_member(*id);
            }
            app.open_prop_tool(PropTool::TaperedGroup);
            let d = app.p3.taper_group.clone().unwrap();
            app.commit_prop("Tapered Section Group 'TG1'".into(), |m| {
                m.create_tapered_group(
                    "TG1",
                    &ids,
                    d.i.clone(),
                    d.j.clone(),
                    2.0,
                    true,
                    d.y_var,
                    d.z_var,
                )
                .map(|_| ())
            });
            if let Some(d) = app.p3.taper_group.as_mut() {
                d.name = "TG2".into();
                d.symmetric = true;
            }
        }
        "table" => {
            app.table_kind = TableKind::SectionLib;
            app.commit_prop("Add section Value".into(), |m| {
                m.add_section("Value", SectionShape::Value(ValueSection::default()))
                    .map(|_| ())
            });
            app.p3.cell = Some(super::p2::CellEdit {
                row: 4,
                col: 3,
                text: "15000".into(),
                focus: true,
            });
        }
        _ => {}
    }
}

/// Debug-only: give the Table demo a tall dock (needs the egui context).
#[cfg(debug_assertions)]
pub(crate) fn demo_ctx(ctx: &egui::Context) {
    if std::env::var("NX_P3_DEMO").is_ok_and(|s| s == "table" || s == "material") {
        let state = egui::containers::panel::PanelState {
            outer_rect: egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(800.0, 330.0)),
        };
        ctx.data_mut(|d| d.insert_persisted(egui::Id::unique("workspace_output"), state));
    }
}

// ── Tests ───────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;
    use crate::persistence;
    use crate::ui::commands::Command;

    fn app() -> ViewportApp {
        let mut app = ViewportApp::new(
            persistence::AppSettings::default(),
            std::env::temp_dir().join("sp-p3-test-settings.json"),
            None,
        );
        app.load_preset(crate::model::PresetModel::Portal);
        app
    }

    fn model(app: &ViewportApp) -> &EditModel {
        app.project.model.as_ref().unwrap()
    }

    #[test]
    fn material_and_section_edits_are_undoable() {
        let mut app = app();
        let depth = app.history.undo_depth();
        let row = props::material_db_lookup("JTG 3362-2018", "C40").unwrap();
        assert!(app.commit_prop("Add material".into(), |m| {
            m.add_material(MaterialProp::from_db(MaterialId(0), row))
                .map(|_| ())
        }));
        assert!(app.commit_prop("Add section".into(), |m| {
            m.add_section(
                "PSC",
                SectionShape::Psc(PscParams::default_of(PscKind::OneCell)),
            )
            .map(|_| ())
        }));
        assert_eq!(app.history.undo_depth(), depth + 2);
        app.selected.clear();
        let ids: Vec<MemberId> = model(&app).members().iter().map(|m| m.id).collect();
        for id in &ids {
            app.selected.add_member(*id);
        }
        app.assign_dropped(ids[0], PropDrag::Section(SectionId(1)));
        assert_eq!(
            model(&app).members_with_section(SectionId(1)).len(),
            ids.len()
        );
        app.do_undo();
        assert!(model(&app).members_with_section(SectionId(1)).is_empty());
        app.do_undo();
        assert!(model(&app).sections().is_empty());
        app.do_redo();
        assert_eq!(model(&app).sections().len(), 1);
        // Failing edit: error, no history entry.
        let d = app.history.undo_depth();
        assert!(!app.commit_prop("bad".into(), |m| m.delete_material(MaterialId(77))));
        assert_eq!(app.history.undo_depth(), d);
    }

    #[test]
    fn property_tables_render_and_edit() {
        let mut app = app();
        app.commit_prop("m".into(), |m| {
            m.add_material(MaterialProp::user(
                MaterialId(0),
                "Glass",
                7.0e10,
                0.22,
                2500.0,
            ))
            .map(|_| ())
        });
        app.commit_prop("s".into(), |m| {
            m.add_section("V", SectionShape::Value(ValueSection::default()))
                .map(|_| ())
        });
        let (h, rows) = property_rows(model(&app), true);
        assert_eq!(rows[0].1.len() + 1, h.len());
        let (h, rows) = property_rows(model(&app), false);
        assert_eq!(rows[0].1.len() + 1, h.len());
        assert!(property_cell_editable(model(&app), false, 1, 3));
        let m = apply_property_cell(model(&app), false, 1, 3, "0.02").unwrap();
        assert_eq!(m.section_prop(SectionId(1)).unwrap().values.area, 0.02);
        let m = apply_property_cell(model(&app), true, 1, 4, "2.1e11").unwrap();
        assert_eq!(m.material(MaterialId(1)).unwrap().e, 2.1e11);
        assert!(apply_property_cell(model(&app), true, 1, 2, "x").is_err());
    }

    #[test]
    fn commands_open_the_p3_windows() {
        let mut app = app();
        let ctx = egui::Context::default();
        for t in PropTool::ALL {
            app.execute_command(Command::Properties(t), &ctx);
        }
        assert!(app.p3.material.is_some() && app.p3.section.is_some());
        assert!(app.p3.taper_group.is_some() && app.p3.assign.is_some());
        let d = app.p3.section.as_ref().unwrap();
        assert!(props::compute(&d.shape()).is_ok());
    }

    #[test]
    fn section_draft_round_trips_every_shape() {
        let mut app = app();
        let shapes = [
            SectionShape::Db {
                family: DbFamily::EnI,
                designation: "IPE300".into(),
            },
            SectionShape::User(UserShape::default_of(2)),
            SectionShape::Value(ValueSection::default()),
            SectionShape::Psc(PscParams::default_of(PscKind::TwoCell)),
            SectionShape::Tapered {
                i: Box::new(SectionShape::User(UserShape::default_of(4))),
                j: Box::new(SectionShape::User(UserShape::I {
                    h: 0.2,
                    b: 0.2,
                    tw: 0.008,
                    tf: 0.013,
                })),
                y_var: Variation::Parabolic,
                z_var: Variation::Linear,
            },
        ];
        for (k, s) in shapes.iter().enumerate() {
            let sh = s.clone();
            app.commit_prop(format!("s{k}"), |m| m.add_section("x", sh).map(|_| ()));
            let d = SectionDraft::edit(model(&app), SectionId(k as u32 + 1)).unwrap();
            assert_eq!(&d.shape(), s);
        }
    }
}
