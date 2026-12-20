//! Structure tab — general-structure wizards (dialogs only).
//!
//! The geometry comes from the GUI-free generators in
//! [`viewport_poc::wizards`]; this module only holds the dialogs (inputs in
//! display units, preview, material / section pickers, placement options)
//! and commits the result as one undoable edit.

use crate::ViewportApp;
use crate::ui::dock::DockableWindow;
use egui;
use viewport_poc::app_state::AppMessage;
use viewport_poc::edit_model::EditModel;
use viewport_poc::i18n::{tr, trs};
use viewport_poc::properties::{MaterialId, SectionId};
use viewport_poc::trf;
use viewport_poc::units::{Quantity, UnitSystem};
use viewport_poc::wizards::{self as wz, Generated, PlaceOptions, SupportKind};

use super::super::theme;
use super::p2::unit_drag;

/// Structure-tab tools.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum GenTool {
    Beam,
    Column,
    Arch,
    Frame,
    Truss,
    Plate,
    Shell,
    /// Extrude Elements (node → line, line → plate).
    Extrude,
    ProjectNodes,
    DivideUnequal,
    CurveLine,
}

impl GenTool {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [GenTool; 11] = [
        GenTool::Beam,
        GenTool::Column,
        GenTool::Arch,
        GenTool::Frame,
        GenTool::Truss,
        GenTool::Plate,
        GenTool::Shell,
        GenTool::Extrude,
        GenTool::ProjectNodes,
        GenTool::DivideUnequal,
        GenTool::CurveLine,
    ];
    pub const WIZARDS: [GenTool; 7] = [
        GenTool::Beam,
        GenTool::Column,
        GenTool::Arch,
        GenTool::Frame,
        GenTool::Truss,
        GenTool::Plate,
        GenTool::Shell,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            GenTool::Beam => "Beam Wizard",
            GenTool::Column => "Column Wizard",
            GenTool::Arch => "Arch Wizard",
            GenTool::Frame => "Frame Wizard",
            GenTool::Truss => "Truss Wizard",
            GenTool::Plate => "Plate Wizard",
            GenTool::Shell => "Shell Wizard",
            GenTool::Extrude => "Extrude Elements",
            GenTool::ProjectNodes => "Project Nodes",
            GenTool::DivideUnequal => "Divide Element (Unequal)",
            GenTool::CurveLine => "Create Line Elements on Curve",
        }
    }

    pub const fn is_wizard(self) -> bool {
        matches!(
            self,
            GenTool::Beam
                | GenTool::Column
                | GenTool::Arch
                | GenTool::Frame
                | GenTool::Truss
                | GenTool::Plate
                | GenTool::Shell
        )
    }
}

/// Draft of the Node/Element modeling tools (SI values).
#[derive(Debug, Clone, PartialEq)]
pub struct ToolDraft {
    pub step: [f64; 3],
    pub times: u32,
    /// Extrude line elements into plates (off: nodes into lines).
    pub to_plates: bool,
    pub plate_t: f64,
    pub plate_kind: viewport_poc::plate::PlateKind,
    /// Project onto a plane (true) or a line.
    pub to_plane: bool,
    pub plane_point: [f64; 3],
    pub plane_normal: [f64; 3],
    pub use_dir: bool,
    pub dir: [f64; 3],
    pub line_a: [f64; 3],
    pub line_b: [f64; 3],
    pub parts_text: String,
    pub curve_a: [f64; 3],
    pub curve_b: [f64; 3],
    pub rise: f64,
    pub up: [f64; 3],
    pub kind: viewport_poc::edit_model::CurveKind,
    pub n: u32,
    pub material: Option<MaterialId>,
    pub section: Option<SectionId>,
}

impl Default for ToolDraft {
    fn default() -> Self {
        Self {
            step: [0.0, 3.0, 0.0],
            times: 1,
            to_plates: false,
            plate_t: viewport_poc::plate::DEFAULT_THICKNESS,
            plate_kind: viewport_poc::plate::PlateKind::Thin,
            to_plane: true,
            plane_point: [0.0; 3],
            plane_normal: [0.0, 0.0, 1.0],
            use_dir: false,
            dir: [0.0, 0.0, -1.0],
            line_a: [0.0; 3],
            line_b: [1.0, 0.0, 0.0],
            parts_text: "1, 2, 1".into(),
            curve_a: [0.0; 3],
            curve_b: [20.0, 0.0, 0.0],
            rise: 4.0,
            up: [0.0, 0.0, 1.0],
            kind: viewport_poc::edit_model::CurveKind::CircularArc,
            n: 8,
            material: None,
            section: None,
        }
    }
}

/// Dialog draft.  MODELING M3: the seven wizard inputs + placement
/// persist in the project file (`GeneralWizardData`); reopening a
/// wizard refills them, generating saves them (one undo step).
#[derive(Debug, Clone)]
pub struct GenDraft {
    pub tool: GenTool,
    pub beam: wz::BeamInput,
    pub column: wz::ColumnInput,
    pub arch: wz::ArchInput,
    pub frame: wz::FrameInput,
    pub truss: wz::TrussInput,
    pub plate: wz::PlateInput,
    pub shell: wz::ShellInput,
    /// Length lists as typed (display units).
    pub spans_text: String,
    pub heights_text: String,
    pub x_text: String,
    pub y_text: String,
    pub z_text: String,
    pub space_frame: bool,
    pub place: PlaceOptions,
    pub tool_data: ToolDraft,
    pub error: Option<String>,
}

#[derive(Default)]
pub struct GenState {
    pub draft: Option<GenDraft>,
}

impl GenDraft {
    fn new(tool: GenTool, units: UnitSystem) -> Self {
        let l = units.factor(Quantity::Length);
        let beam = wz::BeamInput::default();
        let column = wz::ColumnInput::default();
        let frame = wz::FrameInput::default();
        Self {
            tool,
            spans_text: wz::format_lengths(&beam.spans, l),
            heights_text: wz::format_lengths(&column.heights, l),
            x_text: wz::format_lengths(&frame.x_bays, l),
            y_text: wz::format_lengths(&frame.stories, l),
            z_text: "2@6".to_string(),
            beam,
            column,
            arch: wz::ArchInput::default(),
            frame,
            truss: wz::TrussInput::default(),
            plate: wz::PlateInput::default(),
            shell: wz::ShellInput::default(),
            space_frame: false,
            place: PlaceOptions::default(),
            tool_data: ToolDraft::default(),
            error: None,
        }
    }

    /// Refill from the persisted wizard data (MODELING M3).
    fn from_data(tool: GenTool, units: UnitSystem, data: &wz::GeneralWizardData) -> Self {
        let l = units.factor(Quantity::Length);
        Self {
            tool,
            spans_text: wz::format_lengths(&data.beam.spans, l),
            heights_text: wz::format_lengths(&data.column.heights, l),
            x_text: wz::format_lengths(&data.frame.x_bays, l),
            y_text: wz::format_lengths(&data.frame.stories, l),
            z_text: if data.frame.z_bays.is_empty() {
                "2@6".to_string()
            } else {
                wz::format_lengths(&data.frame.z_bays, l)
            },
            beam: data.beam.clone(),
            column: data.column.clone(),
            arch: data.arch.clone(),
            frame: data.frame.clone(),
            truss: data.truss.clone(),
            plate: data.plate.clone(),
            shell: data.shell.clone(),
            space_frame: !data.frame.z_bays.is_empty(),
            place: data.place.clone(),
            tool_data: ToolDraft::default(),
            error: None,
        }
    }

    /// Snapshot for the project file.  Material / section picks are
    /// not persisted (their ids can dangle across models).
    fn to_data(&self) -> wz::GeneralWizardData {
        let mut place = self.place.clone();
        place.material.clear();
        place.section.clear();
        wz::GeneralWizardData {
            beam: self.beam.clone(),
            column: self.column.clone(),
            arch: self.arch.clone(),
            frame: self.frame.clone(),
            truss: self.truss.clone(),
            plate: self.plate.clone(),
            shell: self.shell.clone(),
            place,
        }
    }

    /// Parse the typed lists and run the generator.
    pub fn generate(&mut self, units: UnitSystem) -> Result<Generated, String> {
        let l = units.factor(Quantity::Length);
        let list = |s: &str| -> Result<Vec<f64>, String> {
            wz::parse_lengths(s)
                .map(|v| v.into_iter().map(|x| x * l).collect())
                .map_err(|e| trf!("Invalid length list ({})", "长度列表无效（{}）", e))
        };
        let r = match self.tool {
            GenTool::Beam => {
                self.beam.spans = list(&self.spans_text)?;
                wz::beam(&self.beam)
            }
            GenTool::Column => {
                self.column.heights = list(&self.heights_text)?;
                wz::column(&self.column)
            }
            GenTool::Arch => wz::arch(&self.arch),
            GenTool::Frame => {
                self.frame.x_bays = list(&self.x_text)?;
                self.frame.stories = list(&self.y_text)?;
                self.frame.z_bays = if self.space_frame {
                    list(&self.z_text)?
                } else {
                    Vec::new()
                };
                wz::frame(&self.frame)
            }
            GenTool::Truss => wz::truss(&self.truss),
            GenTool::Plate => wz::plate(&self.plate),
            GenTool::Shell => wz::shell(&self.shell),
            _ => return Err("not a wizard".into()),
        };
        r.map_err(|e| e.message())
    }
}

impl ViewportApp {
    pub(crate) fn open_general_tool(&mut self, tool: GenTool) {
        let units = self.display_units();
        // Keep the previous inputs when switching between wizards;
        // a fresh draft refills from the project file (MODELING M3).
        match self.general.draft.as_mut() {
            Some(d) => d.tool = tool,
            None => {
                let data = self
                    .project
                    .model
                    .as_ref()
                    .map(|m| m.loads().wizards.clone())
                    .unwrap_or_default();
                self.general.draft = Some(GenDraft::from_data(tool, units, &data));
            }
        }
    }

    /// Generate and insert (one undo step).
    pub(crate) fn apply_general_wizard(&mut self, d: &mut GenDraft) -> bool {
        let units = self.display_units();
        let g = match d.generate(units) {
            Ok(g) => g,
            Err(e) => {
                d.error = Some(e);
                return false;
            }
        };
        let base = self.project.model.clone().unwrap_or_default();
        let ucs = base.settings().active_ucs();
        match wz::place(&base, &g, &d.place, ucs) {
            Ok((mut m, rep)) => {
                // Persist the wizard parameters with the generated
                // model (same undo step; MODELING M3).
                let data = d.to_data();
                if let Err(e) = m.edit_loads(|l| l.wizards = data) {
                    d.error = Some(e.message());
                    return false;
                }
                if let Some(old) = self.project.model.as_ref() {
                    m.ensure_revision_at_least(old.revision() + 1);
                }
                let label = if g.plates.is_empty() {
                    trf!(
                        "{}: {} nodes, {} elements",
                        "{}：{} 个节点，{} 个单元",
                        trs(d.tool.label()),
                        rep.nodes.len(),
                        rep.members.len()
                    )
                } else {
                    trf!(
                        "{}: {} nodes, {} plates",
                        "{}：{} 个节点，{} 个板单元",
                        trs(d.tool.label()),
                        rep.nodes.len(),
                        g.plates.len()
                    )
                };
                if self.commit_edit(m, label.clone()) {
                    self.selected.clear();
                    let msg = if rep.merged > 0 {
                        trf!(
                            "{} ({} merged with existing nodes)",
                            "{}（{} 个与已有节点合并）",
                            label,
                            rep.merged
                        )
                    } else {
                        label
                    };
                    self.messages.push(AppMessage::info(msg));
                    d.error = None;
                    if self.scene.is_some() {
                        self.fit_view();
                    }
                    return true;
                }
                false
            }
            Err(e) => {
                d.error = Some(e.message());
                false
            }
        }
    }
}

impl ViewportApp {
    /// Run a Node/Element modeling tool on the selection (one undo step).
    pub(crate) fn apply_general_tool(
        &mut self,
        tool: GenTool,
        t: &ToolDraft,
    ) -> Result<String, String> {
        use viewport_poc::edit_model::ProjectTarget;
        let mut m = self
            .project
            .model
            .clone()
            .ok_or_else(|| tr("No model loaded").to_string())?;
        let ucs = m.settings().active_ucs();
        let pt = |p: [f64; 3]| ucs.to_global(p);
        let dirv = |v: [f64; 3]| ucs.dir_to_global(v);
        let nodes: Vec<_> = self.selected.nodes().to_vec();
        let members: Vec<_> = self.selected.members().to_vec();
        let err = |e: viewport_poc::edit_model::EditError| trs(e.message().as_str()).to_string();
        let msg = match tool {
            GenTool::Extrude if t.to_plates => {
                let (n, p) = m
                    .extrude_members_to_plates(
                        &members,
                        dirv(t.step),
                        t.times,
                        t.plate_t,
                        t.plate_kind,
                        t.material,
                    )
                    .map_err(err)?;
                trf!(
                    "Extrude: {} nodes, {} plates created",
                    "扩展：已创建 {} 个节点，{} 个板单元",
                    n.len(),
                    p.len()
                )
            }
            GenTool::Extrude => {
                let (n, e) = m
                    .extrude_nodes(&nodes, dirv(t.step), t.times, t.material, t.section)
                    .map_err(err)?;
                trf!(
                    "Extrude: {} nodes, {} elements created",
                    "扩展：已创建 {} 个节点，{} 个单元",
                    n.len(),
                    e.len()
                )
            }
            GenTool::ProjectNodes => {
                let target = if t.to_plane {
                    ProjectTarget::Plane {
                        point: pt(t.plane_point),
                        normal: dirv(t.plane_normal),
                    }
                } else {
                    ProjectTarget::Line {
                        a: pt(t.line_a),
                        b: pt(t.line_b),
                    }
                };
                let k = m
                    .project_nodes(&nodes, target, t.use_dir.then(|| dirv(t.dir)))
                    .map_err(err)?;
                trf!(
                    "Project Nodes: {} nodes moved",
                    "投影节点：已移动 {} 个节点",
                    k
                )
            }
            GenTool::DivideUnequal => {
                if members.is_empty() {
                    return Err(tr("no elements selected").to_string());
                }
                let parts = wz::parse_lengths(&t.parts_text)
                    .map_err(|e| trf!("Invalid length list ({})", "长度列表无效（{}）", e))?;
                let mut total = 0;
                for id in &members {
                    total += m.divide_member_unequal(*id, &parts).map_err(err)?.len();
                }
                trf!("Divide Element: {} pieces", "分割单元：共 {} 段", total)
            }
            GenTool::CurveLine => {
                let (n, e) = m
                    .create_line_on_curve(
                        pt(t.curve_a),
                        pt(t.curve_b),
                        t.rise,
                        dirv(t.up),
                        t.kind,
                        t.n,
                        t.material,
                        t.section,
                    )
                    .map_err(err)?;
                trf!(
                    "Line elements on curve: {} nodes, {} elements",
                    "曲线上建立线单元：{} 个节点，{} 个单元",
                    n.len(),
                    e.len()
                )
            }
            _ => return Err("not a tool".into()),
        };
        if let Some(old) = self.project.model.as_ref() {
            m.ensure_revision_at_least(old.revision() + 1);
        }
        if self.commit_edit(m, msg.clone()) {
            self.messages.push(AppMessage::info(msg.clone()));
        }
        Ok(msg)
    }
}

fn len_row(ui: &mut egui::Ui, label: &str, v: &mut f64, def: f64, units: UnitSystem) {
    ui.label(trs(label));
    ui.add(
        unit_drag(v, units, Quantity::Length)
            .speed(0.05 * units.factor(Quantity::Length))
            .range(1e-6..=1e6),
    );
    if theme::reset_button(ui, *v != def) {
        *v = def;
    }
    ui.end_row();
}

fn int_row(
    ui: &mut egui::Ui,
    label: &str,
    v: &mut u32,
    def: u32,
    range: std::ops::RangeInclusive<u32>,
) {
    ui.label(trs(label));
    ui.add(egui::DragValue::new(v).range(range));
    if theme::reset_button(ui, *v != def) {
        *v = def;
    }
    ui.end_row();
}

fn list_row(ui: &mut egui::Ui, label: &str, text: &mut String, def: &str, units: UnitSystem) {
    ui.label(format!(
        "{} ({})",
        trs(label),
        units.label(Quantity::Length)
    ));
    ui.add(
        egui::TextEdit::singleline(text)
            .desired_width(200.0)
            .hint_text(tr("e.g. 3@6, 8")),
    );
    if theme::reset_button(ui, text != def) {
        *text = def.to_string();
    }
    ui.end_row();
}

fn support_row(ui: &mut egui::Ui, id: &str, label: &str, v: &mut SupportKind, def: SupportKind) {
    ui.label(trs(label));
    egui::ComboBox::from_id_salt(("gen_sup", id))
        .selected_text(trs(v.label()))
        .show_ui(ui, |ui| {
            for k in SupportKind::ALL {
                ui.selectable_value(v, k, trs(k.label()));
            }
        });
    if theme::reset_button(ui, *v != def) {
        *v = def;
    }
    ui.end_row();
}

fn kind_row(
    ui: &mut egui::Ui,
    id: &str,
    v: &mut viewport_poc::plate::PlateKind,
    def: viewport_poc::plate::PlateKind,
) {
    ui.label(tr("Plate type"));
    egui::ComboBox::from_id_salt(id)
        .selected_text(trs(v.label()))
        .show_ui(ui, |ui| {
            for k in viewport_poc::plate::PlateKind::ALL {
                ui.selectable_value(v, k, trs(k.label()));
            }
        });
    if theme::reset_button(ui, *v != def) {
        *v = def;
    }
    ui.end_row();
}

fn check_row(ui: &mut egui::Ui, label: &str, v: &mut bool, def: bool) {
    ui.label(trs(label));
    ui.checkbox(v, "");
    if theme::reset_button(ui, *v != def) {
        *v = def;
    }
    ui.end_row();
}

fn inputs_ui(ui: &mut egui::Ui, d: &mut GenDraft, units: UnitSystem) {
    let l = units.factor(Quantity::Length);
    egui::Grid::new(("gen_inputs", d.tool.label()))
        .num_columns(3)
        .striped(true)
        .show(ui, |ui| match d.tool {
            GenTool::Beam => {
                let def = wz::BeamInput::default();
                list_row(
                    ui,
                    "Span lengths",
                    &mut d.spans_text,
                    &wz::format_lengths(&def.spans, l),
                    units,
                );
                int_row(
                    ui,
                    "Divisions per span",
                    &mut d.beam.div_per_span,
                    def.div_per_span,
                    1..=500,
                );
                support_row(
                    ui,
                    "bs",
                    "Start support",
                    &mut d.beam.support_start,
                    def.support_start,
                );
                support_row(
                    ui,
                    "bm",
                    "Intermediate supports",
                    &mut d.beam.support_mid,
                    def.support_mid,
                );
                support_row(
                    ui,
                    "be",
                    "End support",
                    &mut d.beam.support_end,
                    def.support_end,
                );
            }
            GenTool::Column => {
                let def = wz::ColumnInput::default();
                list_row(
                    ui,
                    "Segment heights",
                    &mut d.heights_text,
                    &wz::format_lengths(&def.heights, l),
                    units,
                );
                int_row(
                    ui,
                    "Divisions per segment",
                    &mut d.column.div_per_segment,
                    def.div_per_segment,
                    1..=500,
                );
                support_row(ui, "cb", "Base support", &mut d.column.base, def.base);
            }
            GenTool::Arch => {
                let def = wz::ArchInput::default();
                ui.label(tr("Shape"));
                egui::ComboBox::from_id_salt("gen_arch_shape")
                    .selected_text(trs(d.arch.shape.label()))
                    .show_ui(ui, |ui| {
                        for s in wz::ArchShape::ALL {
                            ui.selectable_value(&mut d.arch.shape, s, trs(s.label()));
                        }
                    });
                if theme::reset_button(ui, d.arch.shape != def.shape) {
                    d.arch.shape = def.shape;
                }
                ui.end_row();
                len_row(ui, "Span", &mut d.arch.span, def.span, units);
                len_row(ui, "Rise", &mut d.arch.rise, def.rise, units);
                int_row(
                    ui,
                    "Divisions",
                    &mut d.arch.divisions,
                    def.divisions,
                    2..=500,
                );
                support_row(
                    ui,
                    "as",
                    "Springing supports",
                    &mut d.arch.springing,
                    def.springing,
                );
            }
            GenTool::Frame => {
                let def = wz::FrameInput::default();
                list_row(
                    ui,
                    "Bays along X",
                    &mut d.x_text,
                    &wz::format_lengths(&def.x_bays, l),
                    units,
                );
                list_row(
                    ui,
                    "Storey heights (Z)",
                    &mut d.y_text,
                    &wz::format_lengths(&def.stories, l),
                    units,
                );
                check_row(ui, "Space frame (bays along Y)", &mut d.space_frame, false);
                if d.space_frame {
                    list_row(ui, "Bays along Y", &mut d.z_text, "2@6", units);
                }
                int_row(
                    ui,
                    "Beam divisions",
                    &mut d.frame.div_beam,
                    def.div_beam,
                    1..=500,
                );
                int_row(
                    ui,
                    "Column divisions",
                    &mut d.frame.div_column,
                    def.div_column,
                    1..=500,
                );
                support_row(ui, "fb", "Base supports", &mut d.frame.base, def.base);
            }
            GenTool::Truss => {
                let def = wz::TrussInput::default();
                ui.label(tr("Type"));
                egui::ComboBox::from_id_salt("gen_truss_kind")
                    .selected_text(trs(d.truss.kind.label()))
                    .show_ui(ui, |ui| {
                        for k in wz::TrussKind::ALL {
                            ui.selectable_value(&mut d.truss.kind, k, trs(k.label()));
                        }
                    });
                if theme::reset_button(ui, d.truss.kind != def.kind) {
                    d.truss.kind = def.kind;
                }
                ui.end_row();
                len_row(ui, "Span", &mut d.truss.span, def.span, units);
                len_row(ui, "Height", &mut d.truss.height, def.height, units);
                int_row(ui, "Panels", &mut d.truss.panels, def.panels, 2..=200);
                if d.truss.kind == wz::TrussKind::Warren {
                    check_row(
                        ui,
                        "Verticals",
                        &mut d.truss.warren_verticals,
                        def.warren_verticals,
                    );
                }
                check_row(
                    ui,
                    "Pin-jointed web members",
                    &mut d.truss.pin_webs,
                    def.pin_webs,
                );
                support_row(
                    ui,
                    "tl",
                    "Left support",
                    &mut d.truss.support_left,
                    def.support_left,
                );
                support_row(
                    ui,
                    "tr",
                    "Right support",
                    &mut d.truss.support_right,
                    def.support_right,
                );
            }
            GenTool::Plate => {
                let def = wz::PlateInput::default();
                len_row(ui, "Length along X", &mut d.plate.lx, def.lx, units);
                len_row(ui, "Length along Y", &mut d.plate.lz, def.lz, units);
                int_row(ui, "Divisions along X", &mut d.plate.nx, def.nx, 1..=200);
                int_row(ui, "Divisions along Y", &mut d.plate.nz, def.nz, 1..=200);
                len_row(
                    ui,
                    "Thickness",
                    &mut d.plate.thickness,
                    def.thickness,
                    units,
                );
                kind_row(ui, "gen_pk", &mut d.plate.kind, def.kind);
                check_row(
                    ui,
                    "Triangular elements",
                    &mut d.plate.triangles,
                    def.triangles,
                );
                support_row(ui, "pe", "Edge supports", &mut d.plate.edges, def.edges);
            }
            GenTool::Shell => {
                let def = wz::ShellInput::default();
                len_row(ui, "Radius", &mut d.shell.radius, def.radius, units);
                len_row(ui, "Length (X)", &mut d.shell.length, def.length, units);
                ui.label(tr("Opening angle"));
                ui.add(
                    egui::DragValue::new(&mut d.shell.angle_deg)
                        .range(1.0..=360.0)
                        .speed(0.5)
                        .suffix("°"),
                );
                if theme::reset_button(ui, d.shell.angle_deg != def.angle_deg) {
                    d.shell.angle_deg = def.angle_deg;
                }
                ui.end_row();
                int_row(
                    ui,
                    "Divisions along X",
                    &mut d.shell.n_len,
                    def.n_len,
                    1..=200,
                );
                int_row(
                    ui,
                    "Divisions along the arc",
                    &mut d.shell.n_arc,
                    def.n_arc,
                    1..=200,
                );
                len_row(
                    ui,
                    "Thickness",
                    &mut d.shell.thickness,
                    def.thickness,
                    units,
                );
                kind_row(ui, "gen_sk", &mut d.shell.kind, def.kind);
                support_row(
                    ui,
                    "se",
                    "End supports (Roller = diaphragm)",
                    &mut d.shell.ends,
                    def.ends,
                );
                support_row(
                    ui,
                    "ss",
                    "Side edge supports",
                    &mut d.shell.sides,
                    def.sides,
                );
            }
            _ => {}
        });
}

fn vec_row(ui: &mut egui::Ui, label: &str, v: &mut [f64; 3], def: [f64; 3], q: Option<UnitSystem>) {
    ui.label(trs(label));
    ui.horizontal(|ui| {
        for (k, ax) in ["X", "Y", "Z"].iter().enumerate() {
            ui.label(*ax);
            match q {
                Some(units) => {
                    ui.add(
                        unit_drag(&mut v[k], units, Quantity::Length)
                            .speed(0.05 * units.factor(Quantity::Length)),
                    );
                }
                None => {
                    ui.add(egui::DragValue::new(&mut v[k]).speed(0.05).max_decimals(4));
                }
            }
        }
    });
    if theme::reset_button(ui, *v != def) {
        *v = def;
    }
    ui.end_row();
}

fn prop_pickers(ui: &mut egui::Ui, t: &mut ToolDraft, model: Option<&EditModel>) {
    let Some(m) = model else { return };
    ui.label(tr("Material"));
    let cur = t
        .material
        .and_then(|id| m.materials().iter().find(|x| x.id == id))
        .map(|x| x.name.clone());
    egui::ComboBox::from_id_salt("gen_tool_mat")
        .selected_text(cur.unwrap_or_else(|| tr("(default)").to_string()))
        .show_ui(ui, |ui| {
            ui.selectable_value(&mut t.material, None, tr("(default)"));
            for x in m.materials() {
                ui.selectable_value(&mut t.material, Some(x.id), &x.name);
            }
        });
    ui.label("");
    ui.end_row();
    ui.label(tr("Section"));
    let cur = t
        .section
        .and_then(|id| m.sections().iter().find(|x| x.id == id))
        .map(|x| x.name.clone());
    egui::ComboBox::from_id_salt("gen_tool_sec")
        .selected_text(cur.unwrap_or_else(|| tr("(default)").to_string()))
        .show_ui(ui, |ui| {
            ui.selectable_value(&mut t.section, None, tr("(default)"));
            for x in m.sections() {
                ui.selectable_value(&mut t.section, Some(x.id), &x.name);
            }
        });
    ui.label("");
    ui.end_row();
}

/// Node/Element modeling tools (act on the selection).
fn tools_ui(
    ui: &mut egui::Ui,
    tool: GenTool,
    t: &mut ToolDraft,
    model: Option<&EditModel>,
    units: UnitSystem,
    sel: (usize, usize),
) {
    let def = ToolDraft::default();
    let l = Some(units);
    egui::Grid::new(("gen_tool", tool.label()))
        .num_columns(3)
        .striped(true)
        .show(ui, |ui| match tool {
            GenTool::Extrude => {
                ui.label(tr("Selected nodes"));
                ui.label(sel.0.to_string());
                ui.label("");
                ui.end_row();
                check_row(
                    ui,
                    "Line elements → plates (off: nodes → lines)",
                    &mut t.to_plates,
                    def.to_plates,
                );
                if t.to_plates {
                    ui.label(tr("Selected elements"));
                    ui.label(sel.1.to_string());
                    ui.label("");
                    ui.end_row();
                }
                vec_row(ui, "Step (dx, dy, dz)", &mut t.step, def.step, l);
                int_row(ui, "Number of times", &mut t.times, def.times, 1..=1000);
                if t.to_plates {
                    len_row(ui, "Thickness", &mut t.plate_t, def.plate_t, units);
                    kind_row(ui, "gen_ek", &mut t.plate_kind, def.plate_kind);
                }
                prop_pickers(ui, t, model);
            }
            GenTool::ProjectNodes => {
                ui.label(tr("Selected nodes"));
                ui.label(sel.0.to_string());
                ui.label("");
                ui.end_row();
                check_row(
                    ui,
                    "Project onto a plane (off: onto a line)",
                    &mut t.to_plane,
                    def.to_plane,
                );
                if t.to_plane {
                    vec_row(
                        ui,
                        "Point on the plane",
                        &mut t.plane_point,
                        def.plane_point,
                        l,
                    );
                    vec_row(
                        ui,
                        "Plane normal",
                        &mut t.plane_normal,
                        def.plane_normal,
                        None,
                    );
                    check_row(
                        ui,
                        "Project along a direction (off: along the normal)",
                        &mut t.use_dir,
                        def.use_dir,
                    );
                    if t.use_dir {
                        vec_row(ui, "Projection direction", &mut t.dir, def.dir, None);
                    }
                } else {
                    vec_row(ui, "Line point 1", &mut t.line_a, def.line_a, l);
                    vec_row(ui, "Line point 2", &mut t.line_b, def.line_b, l);
                }
            }
            GenTool::DivideUnequal => {
                ui.label(tr("Selected elements"));
                ui.label(sel.1.to_string());
                ui.label("");
                ui.end_row();
                ui.label(tr("Part lengths (relative)"));
                ui.add(
                    egui::TextEdit::singleline(&mut t.parts_text)
                        .desired_width(200.0)
                        .hint_text(tr("e.g. 3@6, 8")),
                );
                if theme::reset_button(ui, t.parts_text != def.parts_text) {
                    t.parts_text = def.parts_text.clone();
                }
                ui.end_row();
            }
            GenTool::CurveLine => {
                ui.label(tr("Shape"));
                egui::ComboBox::from_id_salt("gen_curve_kind")
                    .selected_text(trs(t.kind.label()))
                    .show_ui(ui, |ui| {
                        for k in viewport_poc::edit_model::CurveKind::ALL {
                            ui.selectable_value(&mut t.kind, k, trs(k.label()));
                        }
                    });
                if theme::reset_button(ui, t.kind != def.kind) {
                    t.kind = def.kind;
                }
                ui.end_row();
                vec_row(ui, "Start point", &mut t.curve_a, def.curve_a, l);
                vec_row(ui, "End point", &mut t.curve_b, def.curve_b, l);
                ui.label(tr("Rise"));
                ui.add(
                    unit_drag(&mut t.rise, units, Quantity::Length)
                        .speed(0.05 * units.factor(Quantity::Length)),
                );
                if theme::reset_button(ui, t.rise != def.rise) {
                    t.rise = def.rise;
                }
                ui.end_row();
                vec_row(ui, "Rise direction", &mut t.up, def.up, None);
                int_row(ui, "Number of elements", &mut t.n, def.n, 1..=1000);
                prop_pickers(ui, t, model);
            }
            _ => {}
        });
    let hint = match tool {
        GenTool::Extrude => {
            "Creates line elements from each selected node; existing nodes on the path are reused."
        }
        GenTool::ProjectNodes => "Moves the selected nodes; connected elements follow.",
        GenTool::DivideUnequal => {
            "Each selected element is split into parts proportional to the list (loads and releases carried over)."
        }
        GenTool::CurveLine => {
            "End nodes merge with existing nodes. Negative rise bends the curve the other way."
        }
        _ => "",
    };
    ui.label(theme::small(trs(hint)));
}

/// Material / section per group and placement options.
fn place_ui(
    ui: &mut egui::Ui,
    d: &mut GenDraft,
    g: Option<&Generated>,
    model: Option<&EditModel>,
    units: UnitSystem,
) {
    let groups: Vec<&'static str> = g.map(|g| g.groups.clone()).unwrap_or_default();
    d.place.material.resize(groups.len(), None);
    d.place.section.resize(groups.len(), None);
    let mats: Vec<(MaterialId, String)> = model
        .map(|m| {
            m.materials()
                .iter()
                .map(|x| (x.id, x.name.clone()))
                .collect()
        })
        .unwrap_or_default();
    let secs: Vec<(SectionId, String)> = model
        .map(|m| {
            m.sections()
                .iter()
                .map(|x| (x.id, x.name.clone()))
                .collect()
        })
        .unwrap_or_default();
    ui.label(egui::RichText::new(tr("Properties")).strong());
    if mats.is_empty() && secs.is_empty() {
        ui.label(theme::small(tr("No materials / sections defined yet — default values are used (assign later in Properties).")));
    }
    egui::Grid::new(("gen_props", d.tool.label()))
        .num_columns(3)
        .striped(true)
        .show(ui, |ui| {
            ui.label(theme::small(tr("Group")));
            ui.label(theme::small(tr("Material")));
            ui.label(theme::small(tr("Section")));
            ui.end_row();
            for (k, name) in groups.iter().enumerate() {
                ui.label(trs(*name));
                let cur = d.place.material[k]
                    .and_then(|id| mats.iter().find(|(m, _)| *m == id))
                    .map(|(_, n)| n.clone());
                egui::ComboBox::from_id_salt(("gen_mat", k))
                    .selected_text(cur.unwrap_or_else(|| tr("(default)").to_string()))
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut d.place.material[k], None, tr("(default)"));
                        for (id, n) in &mats {
                            ui.selectable_value(&mut d.place.material[k], Some(*id), n);
                        }
                    });
                let cur = d.place.section[k]
                    .and_then(|id| secs.iter().find(|(s, _)| *s == id))
                    .map(|(_, n)| n.clone());
                egui::ComboBox::from_id_salt(("gen_sec", k))
                    .selected_text(cur.unwrap_or_else(|| tr("(default)").to_string()))
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut d.place.section[k], None, tr("(default)"));
                        for (id, n) in &secs {
                            ui.selectable_value(&mut d.place.section[k], Some(*id), n);
                        }
                    });
                ui.end_row();
            }
        });
    ui.add_space(4.0);
    ui.label(egui::RichText::new(tr("Insertion")).strong());
    ui.horizontal_wrapped(|ui| {
        ui.label(theme::small(tr(
            "Wizard parameters are saved in the project file and refilled on reopen. Regenerating merges into or replaces the whole model as chosen below; previously generated entities are not tracked.",
        )));
        theme::partial_badge(ui);
    });
    let def = PlaceOptions::default();
    egui::Grid::new(("gen_place", d.tool.label()))
        .num_columns(3)
        .show(ui, |ui| {
            ui.label(tr("Insertion point"));
            ui.horizontal(|ui| {
                for (k, ax) in ["X", "Y", "Z"].iter().enumerate() {
                    ui.label(*ax);
                    ui.add(
                        unit_drag(&mut d.place.origin[k], units, Quantity::Length)
                            .speed(0.05 * units.factor(Quantity::Length)),
                    );
                }
                // Snap & views round: pick the insertion point in the viewport.
                super::snapview::pick_button(ui, super::snapview::PickTarget::WizardOrigin);
            });
            if theme::reset_button(ui, d.place.origin != def.origin) {
                d.place.origin = def.origin;
            }
            ui.end_row();
            check_row(
                ui,
                "Place in the active UCS",
                &mut d.place.use_ucs,
                def.use_ucs,
            );
            check_row(
                ui,
                "Replace the current model",
                &mut d.place.replace,
                def.replace,
            );
            if !d.place.replace {
                check_row(ui, "Merge coincident nodes", &mut d.place.merge, def.merge);
                if d.place.merge {
                    ui.label(tr("Merge tolerance"));
                    ui.add(
                        unit_drag(&mut d.place.merge_tol, units, Quantity::Length)
                            .speed(1e-4)
                            .range(0.0..=1.0),
                    );
                    if theme::reset_button(ui, d.place.merge_tol != def.merge_tol) {
                        d.place.merge_tol = def.merge_tol;
                    }
                    ui.end_row();
                }
            }
        });
}

/// 2-D preview of the generated structure (Z up: X right, Z up, Y as an
/// oblique depth axis).
fn preview(ui: &mut egui::Ui, g: &Generated) {
    let size = egui::vec2(ui.available_width().clamp(260.0, 420.0), 190.0);
    let (rect, _) = ui.allocate_exact_size(size, egui::Sense::hover());
    let p = ui.painter_at(rect);
    let vis = ui.visuals();
    p.rect_filled(rect, 4.0, vis.extreme_bg_color);
    let proj = |q: [f64; 3]| -> (f64, f64) { (q[0] + 0.45 * q[1], q[2] + 0.3 * q[1]) };
    let (mut lo, mut hi) = (
        (f64::INFINITY, f64::INFINITY),
        (f64::NEG_INFINITY, f64::NEG_INFINITY),
    );
    for q in &g.nodes {
        let (u, v) = proj(*q);
        lo = (lo.0.min(u), lo.1.min(v));
        hi = (hi.0.max(u), hi.1.max(v));
    }
    let w = (hi.0 - lo.0).max(1e-9);
    let h = (hi.1 - lo.1).max(1e-9);
    let inner = rect.shrink(18.0);
    let s = (inner.width() as f64 / w).min(inner.height() as f64 / h);
    let c = inner.center();
    let mid = ((lo.0 + hi.0) / 2.0, (lo.1 + hi.1) / 2.0);
    let to = |q: [f64; 3]| {
        let (u, v) = proj(q);
        egui::pos2(
            c.x + ((u - mid.0) * s) as f32,
            c.y - ((v - mid.1) * s) as f32,
        )
    };
    let palette = [
        egui::Color32::from_rgb(70, 130, 220),
        egui::Color32::from_rgb(220, 120, 40),
        egui::Color32::from_rgb(60, 170, 90),
        egui::Color32::from_rgb(190, 70, 160),
    ];
    for m in &g.members {
        let col = palette[m.group % palette.len()];
        let (a, b) = (to(g.nodes[m.i]), to(g.nodes[m.j]));
        p.line_segment([a, b], egui::Stroke::new(1.6, col));
        let dir = (b - a).normalized() * 4.0;
        if m.pin_i {
            p.circle_stroke(a + dir, 2.2, egui::Stroke::new(1.0, vis.text_color()));
        }
        if m.pin_j {
            p.circle_stroke(b - dir, 2.2, egui::Stroke::new(1.0, vis.text_color()));
        }
    }
    if let Some(k) = g.plate_group() {
        let col = palette[k % palette.len()];
        for pl in &g.plates {
            let n = if pl.tri { 3 } else { 4 };
            let pts: Vec<egui::Pos2> = pl.nodes[..n].iter().map(|&i| to(g.nodes[i])).collect();
            p.add(egui::Shape::convex_polygon(
                pts.clone(),
                col.gamma_multiply(0.18),
                egui::Stroke::NONE,
            ));
            let mut closed = pts;
            closed.push(closed[0]);
            p.add(egui::Shape::line(closed, egui::Stroke::new(1.0, col)));
        }
    }
    for &(n, k) in &g.supports {
        let at = to(g.nodes[n]);
        let st = egui::Stroke::new(1.2, vis.warn_fg_color);
        match k {
            SupportKind::Fixed => {
                p.rect_stroke(
                    egui::Rect::from_center_size(at + egui::vec2(0.0, 5.0), egui::vec2(12.0, 6.0)),
                    0.0,
                    st,
                    egui::StrokeKind::Middle,
                );
            }
            _ => {
                let pts = vec![
                    at,
                    at + egui::vec2(-6.0, 9.0),
                    at + egui::vec2(6.0, 9.0),
                    at,
                ];
                p.add(egui::Shape::line(pts, st));
                if k == SupportKind::Roller {
                    p.circle_stroke(at + egui::vec2(0.0, 12.0), 2.5, st);
                }
            }
        }
    }
    // Group legend.
    let mut y = rect.top() + 6.0;
    for (k, name) in g.groups.iter().enumerate() {
        p.text(
            egui::pos2(rect.left() + 8.0, y),
            egui::Align2::LEFT_TOP,
            trs(*name),
            egui::FontId::proportional(11.0),
            palette[k % palette.len()],
        );
        y += 13.0;
    }
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.general.draft.take() else {
        return;
    };
    let units = app.display_units();
    let mut open = true;
    let mut apply = false;
    let mut close = false;
    let title = trs(d.tool.label());
    let id = egui::Id::unique(("nx_general", d.tool.label()));
    let model = app.project.model.as_ref();
    let sel = (app.selected.nodes().len(), app.selected.members().len());
    egui::Window::new(title)
        .id(id)
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(820.0, 110.0))
        .dockable(ctx, id, trs(d.tool.label()))
        .open(&mut open)
        .show_scrolled(ctx, |ui| {
            ui.set_max_width(560.0);
            if !d.tool.is_wizard() {
                tools_ui(ui, d.tool, &mut d.tool_data, model, units, sel);
                if let Some(e) = &d.error {
                    ui.colored_label(ui.visuals().error_fg_color, e.as_str());
                }
                ui.separator();
                ui.horizontal(|ui| {
                    if ui.button(tr("Apply")).clicked() {
                        apply = true;
                    }
                    if ui.button(tr("Reset all")).clicked() {
                        d.tool_data = ToolDraft::default();
                    }
                    if ui.button(tr("Close")).clicked() {
                        close = true;
                    }
                });
                return;
            }
            ui.horizontal_wrapped(|ui| {
                for t in GenTool::WIZARDS {
                    ui.selectable_value(&mut d.tool, t, trs(t.label()));
                }
            });
            ui.separator();
            inputs_ui(ui, &mut d, units);
            let res = d.generate(units);
            ui.add_space(4.0);
            match &res {
                Ok(g) => {
                    preview(ui, g);
                    ui.label(theme::small(if g.plates.is_empty() {
                        trf!(
                            "{} nodes, {} elements, {} supports",
                            "{} 个节点，{} 个单元，{} 个支承",
                            g.nodes.len(),
                            g.members.len(),
                            g.supports.len()
                        )
                    } else {
                        trf!(
                            "{} nodes, {} plates, {} supports (plates use the material only; the section picker does not apply)",
                            "{} 个节点，{} 个板单元，{} 个支承（板单元只用材料，截面不适用）",
                            g.nodes.len(),
                            g.plates.len(),
                            g.supports.len()
                        )
                    }));
                }
                Err(e) => {
                    ui.colored_label(ui.visuals().error_fg_color, trs(e.as_str()));
                }
            }
            ui.separator();
            place_ui(ui, &mut d, res.as_ref().ok(), model, units);
            if let Some(e) = &d.error {
                ui.colored_label(ui.visuals().error_fg_color, trs(e.as_str()));
            }
            ui.label(theme::small(tr(
                "Wizard axes: span along X, height along Z (gravity −Z), third direction Y — relative to the insertion point / active UCS.",
            )));
            ui.separator();
            ui.horizontal(|ui| {
                if ui
                    .add_enabled(res.is_ok(), egui::Button::new(tr("Apply")))
                    .on_hover_text(tr("Generates the structure as one undoable step"))
                    .clicked()
                {
                    apply = true;
                }
                if ui.button(tr("Reset all")).clicked() {
                    let tool = d.tool;
                    d = GenDraft::new(tool, units);
                }
                if ui.button(tr("Close")).clicked() {
                    close = true;
                }
            });
        });
    if apply {
        if d.tool.is_wizard() {
            app.apply_general_wizard(&mut d);
        } else {
            let t = d.tool_data.clone();
            match app.apply_general_tool(d.tool, &t) {
                Ok(_) => d.error = None,
                Err(e) => d.error = Some(e),
            }
        }
    }
    if open && !close {
        app.general.draft = Some(d);
    }
}

/// Debug screenshot hook: `NX_GEN=<beam|column|arch|frame|frame3d|truss>[,apply]`
/// opens the wizard (`apply` also generates the model, replacing any
/// loaded one); `NX_GEN_TRUSS=pratt|howe|warren|k` picks the truss type.
#[cfg(debug_assertions)]
pub fn apply_demo(app: &mut ViewportApp) {
    let Ok(v) = std::env::var("NX_GEN") else {
        return;
    };
    let (name, apply) = match v.split_once(',') {
        Some((n, a)) => (n.to_string(), a == "apply"),
        None => (v.clone(), false),
    };
    let tool = match name.as_str() {
        "beam" => GenTool::Beam,
        "column" => GenTool::Column,
        "arch" => GenTool::Arch,
        "frame" | "frame3d" => GenTool::Frame,
        "truss" => GenTool::Truss,
        "plate" => GenTool::Plate,
        "shell" => GenTool::Shell,
        _ => return,
    };
    app.open_general_tool(tool);
    if let Some(mut d) = app.general.draft.take() {
        d.space_frame = name == "frame3d";
        if let Ok(k) = std::env::var("NX_GEN_TRUSS") {
            d.truss.kind = match k.as_str() {
                "howe" => wz::TrussKind::Howe,
                "warren" => wz::TrussKind::Warren,
                "k" => wz::TrussKind::K,
                _ => wz::TrussKind::Pratt,
            };
        }
        if apply {
            d.place.replace = true;
            app.apply_general_wizard(&mut d);
            d.place.replace = false;
            if let Ok(v) = std::env::var("NX_VIEW") {
                let view = match v.as_str() {
                    "front" => viewport_poc::camera::StandardView::Front,
                    "top" => viewport_poc::camera::StandardView::Top,
                    _ => viewport_poc::camera::StandardView::Iso,
                };
                app.camera.set_view(view);
            }
            app.demo_frame_left();
        }
        app.general.draft = Some(d);
    }
    if let Some(t) = crate::ui::nx::registry::tab_named("Structure") {
        app.nx_tab = t;
        app.module = crate::ui::module::WorkModule::Model;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tool_labels_are_unique_and_translated() {
        let mut ids = std::collections::HashSet::new();
        for t in GenTool::ALL {
            assert!(ids.insert(crate::ui::commands::Command::General(t).id()));
            assert!(viewport_poc::i18n::zh(t.label()).is_some(), "{}", t.label());
        }
    }

    #[test]
    fn modeling_tools_apply_in_one_undo_step() {
        let mut app = ViewportApp::new(
            viewport_poc::persistence::AppSettings::default(),
            std::env::temp_dir().join("sp-general-test-settings.json"),
            None,
        );
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(10.0, 0.0, 0.0).unwrap();
        let e = m.add_member(a, b).unwrap();
        app.project.load_model("t".into(), m);
        app.selected.add_node(a);
        app.selected.add_node(b);
        let t = ToolDraft {
            times: 2,
            ..Default::default()
        };
        app.apply_general_tool(GenTool::Extrude, &t).unwrap();
        assert_eq!(app.project.model.as_ref().unwrap().members().len(), 5);
        app.do_undo();
        assert_eq!(app.project.model.as_ref().unwrap().members().len(), 1);
        app.selected.clear();
        app.selected.add_member(e);
        app.apply_general_tool(GenTool::DivideUnequal, &ToolDraft::default())
            .unwrap();
        assert_eq!(app.project.model.as_ref().unwrap().members().len(), 3);
        app.apply_general_tool(GenTool::CurveLine, &ToolDraft::default())
            .unwrap();
        assert_eq!(app.project.model.as_ref().unwrap().members().len(), 3 + 8);
    }

    #[test]
    fn draft_lists_follow_display_units() {
        let units = UnitSystem::new(
            viewport_poc::units::ForceUnit::KN,
            viewport_poc::units::LengthUnit::Mm,
        );
        let mut d = GenDraft::new(GenTool::Beam, units);
        assert_eq!(d.spans_text, "20000, 30000, 20000");
        d.spans_text = "2@5000".into();
        let g = d.generate(units).unwrap();
        assert!((g.bounds().1[0] - 10.0).abs() < 1e-9);
        for t in GenTool::WIZARDS {
            d.tool = t;
            assert!(d.generate(units).is_ok(), "{t:?}");
        }
    }

    /// Every literal passed to `tr` / `trs` in this file has a Chinese entry.
    #[test]
    fn general_dialog_strings_have_zh_entries() {
        let src = include_str!("general.rs");
        let mut missing = Vec::new();
        for pat in ["tr(\"", "trs(\""] {
            let mut from = 0;
            while let Some(p) = src[from..].find(pat) {
                let s = from + p + pat.len();
                let e = s + src[s..].find('"').unwrap();
                let lit = &src[s..e];
                if lit.chars().any(|c| c.is_ascii_alphabetic())
                    && viewport_poc::i18n::zh(lit).is_none()
                {
                    missing.push(lit.to_string());
                }
                from = e;
            }
        }
        // Labels produced by the generators / enums.
        let mut extra: Vec<&str> = Vec::new();
        extra.extend(SupportKind::ALL.iter().map(|k| k.label()));
        extra.extend(wz::ArchShape::ALL.iter().map(|k| k.label()));
        extra.extend(wz::TrussKind::ALL.iter().map(|k| k.label()));
        for t in GenTool::WIZARDS {
            let mut d = GenDraft::new(t, UnitSystem::SI);
            d.space_frame = true;
            extra.extend(d.generate(UnitSystem::SI).unwrap().groups);
        }
        extra.extend(["Span lengths", "Divisions per span", "Start support", "Intermediate supports", "End support",
            "Segment heights", "Divisions per segment", "Base support", "Span", "Rise", "Divisions", "Springing supports",
            "Bays along X", "Storey heights (Z)", "Space frame (bays along Y)", "Bays along Y", "Beam divisions",
            "Column divisions", "Base supports", "Height", "Panels", "Verticals", "Pin-jointed web members",
            "Left support", "Right support", "Place in the active UCS", "Replace the current model", "Merge coincident nodes",
            "Step (dx, dy, dz)", "Number of times", "Project onto a plane (off: onto a line)", "Point on the plane", "Plane normal",
            "Project along a direction (off: along the normal)", "Projection direction", "Line point 1", "Line point 2",
            "Start point", "End point", "Rise direction", "Number of elements", "Divide Element (Unequal)",
            "Creates line elements from each selected node; existing nodes on the path are reused.",
            "Moves the selected nodes; connected elements follow.",
            "Each selected element is split into parts proportional to the list (loads and releases carried over).",
            "End nodes merge with existing nodes. Negative rise bends the curve the other way.",
            "Length along X", "Length along Y", "Divisions along X", "Divisions along Y", "Thickness", "Triangular elements",
            "Edge supports", "Radius", "Length (X)", "Opening angle", "Divisions along the arc", "Plate type",
            "End supports (Roller = diaphragm)", "Side edge supports", "Line elements → plates (off: nodes → lines)",
            "Thin (DKQ / DKT)", "Thick (MITC4 / MITC3)"]);
        extra.extend(
            viewport_poc::edit_model::CurveKind::ALL
                .iter()
                .map(|k| k.label()),
        );
        for s in extra {
            if viewport_poc::i18n::zh(s).is_none() {
                missing.push(s.to_string());
            }
        }
        for msg in wz::ERROR_MESSAGES
            .iter()
            .chain(viewport_poc::edit_model::GEN_OP_ERRORS.iter())
        {
            if viewport_poc::i18n::zh(msg).is_none() {
                missing.push(msg.to_string());
            }
        }
        missing.sort();
        missing.dedup();
        assert!(missing.is_empty(), "missing zh: {missing:?}");
    }
}
