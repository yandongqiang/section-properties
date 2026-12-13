//! Multi-selection **batch edit** (batch-edit round, 2026-12): the
//! inspector's common-properties panel for a multiple selection and the
//! *Batch Modify* dialog (filter within the selection, preview, apply).
//!
//! The logic is GUI-free in `structural_model::edit_model::batch`: fields
//! the selected objects share show their value, differing ones show
//! “Multiple”; only fields the user actually edits are written back, the
//! whole batch is one undo step, and the model is unchanged on error.

use std::hash::{Hash, Hasher};

use crate::ViewportApp;
use crate::ui::dock::DockableWindow;
use egui;
use structural_model::edit_model::batch::{
    self as bt, BatchEdit, BatchFilter, BatchSummary, Common, DEFAULT_THICKNESS_TOL, SupportChange,
};
use structural_model::select::Matched;
use viewport_poc::app_state::AppMessage;
use viewport_poc::edit_model::{EditModel, SupportSpec};
use viewport_poc::i18n::{tr, trs};
use viewport_poc::plate::{DEFAULT_THICKNESS, PlateKind};
use viewport_poc::properties::{MaterialId, SectionId};
use viewport_poc::selection::{SelectionSet, SelectionState};
use viewport_poc::trf;
use viewport_poc::ucs::ProjectSettings;
use viewport_poc::units::{Quantity, UnitSystem};

use super::super::theme;
use super::p2::{fmt_num, unit_drag};

/// Support choice of a batch.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SupportPick {
    #[default]
    Unchanged,
    Fixed,
    Pinned,
    Custom,
    Clear,
}

impl SupportPick {
    pub const ALL: [SupportPick; 5] = [
        SupportPick::Unchanged,
        SupportPick::Fixed,
        SupportPick::Pinned,
        SupportPick::Custom,
        SupportPick::Clear,
    ];
    pub const fn label(self) -> &'static str {
        match self {
            SupportPick::Unchanged => "(keep)",
            SupportPick::Fixed => "Fixed",
            SupportPick::Pinned => "Pinned",
            SupportPick::Custom => "Custom DOFs",
            SupportPick::Clear => "Remove support",
        }
    }
}

/// Edit buffer: `None` = field untouched.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct BatchDraft {
    pub material: Option<MaterialId>,
    pub section: Option<SectionId>,
    pub beta: Option<f64>,
    pub releases: [Option<bool>; 6],
    pub override_tapered: bool,
    /// SI offset along the axes of the active coordinate system.
    pub offset: Option<[f64; 3]>,
    pub support: SupportPick,
    /// Custom support DOFs (Dx Dy Dz Rx Ry Rz).
    pub support_dofs: [bool; 6],
    /// Add the constraints to existing supports instead of replacing them.
    pub support_merge: bool,
    pub thickness: Option<f64>,
    pub plate_material: Option<Option<u32>>,
    pub plate_kind: Option<PlateKind>,
}

impl BatchDraft {
    /// The model-level edit (UCS offset converted to global).
    pub fn to_edit(&self, st: &ProjectSettings) -> BatchEdit {
        let spec = match self.support {
            SupportPick::Fixed => Some(SupportSpec::fixed()),
            SupportPick::Pinned => Some(SupportSpec::pinned()),
            SupportPick::Custom => Some(SupportSpec::custom(
                self.support_dofs.map(|on| on.then_some(0.0)),
            )),
            SupportPick::Unchanged | SupportPick::Clear => None,
        };
        let node_support = match (self.support, spec) {
            (SupportPick::Clear, _) => Some(SupportChange::Clear),
            (_, Some(s)) if self.support_merge => Some(SupportChange::Merge(s)),
            (_, Some(s)) => Some(SupportChange::Replace(s)),
            _ => None,
        };
        BatchEdit {
            member_material: self.material,
            member_section: self.section,
            member_beta: self.beta,
            member_releases: self.releases,
            override_tapered: self.override_tapered,
            node_offset: self
                .offset
                .filter(|d| d.iter().any(|c| *c != 0.0))
                .map(|d| st.active_ucs().dir_to_global(d)),
            node_support,
            plate_thickness: self.thickness,
            plate_material: self.plate_material,
            plate_kind: self.plate_kind,
        }
    }
}

/// Batch Modify dialog state.
#[derive(Debug, Clone)]
pub struct BatchDialog {
    pub want_nodes: bool,
    pub want_members: bool,
    pub want_plates: bool,
    pub use_material: bool,
    pub material: Option<MaterialId>,
    pub use_section: bool,
    pub section: Option<SectionId>,
    pub use_group: bool,
    pub group: String,
    pub use_thickness: bool,
    pub thickness: f64,
    pub thickness_tol: f64,
    pub draft: BatchDraft,
    pub report: Option<String>,
    pub error: Option<String>,
    /// (selection + revision + filter key, targets, their summary): the
    /// filter / summary is only recomputed when one of them changes.
    cache: Option<(u64, Matched, BatchSummary)>,
}

impl Default for BatchDialog {
    fn default() -> Self {
        Self {
            want_nodes: true,
            want_members: true,
            want_plates: true,
            use_material: false,
            material: None,
            use_section: false,
            section: None,
            use_group: false,
            group: String::new(),
            use_thickness: false,
            thickness: DEFAULT_THICKNESS,
            thickness_tol: DEFAULT_THICKNESS_TOL,
            draft: BatchDraft::default(),
            report: None,
            error: None,
            cache: None,
        }
    }
}

impl BatchDialog {
    pub fn filter(&self) -> BatchFilter {
        BatchFilter {
            nodes: self.want_nodes,
            members: self.want_members,
            plates: self.want_plates,
            material: self.use_material.then_some(self.material),
            section: if self.use_section {
                self.section.or(Some(SectionId(u32::MAX)))
            } else {
                None
            },
            structure_group: self.use_group.then(|| self.group.clone()),
            thickness: self.use_thickness.then_some(self.thickness),
            thickness_tol: self.thickness_tol,
        }
    }
}

#[derive(Default)]
pub struct BatchUi {
    /// Inspector draft and the selection key it belongs to.
    pub insp: BatchDraft,
    insp_key: u64,
    /// Summary cache: (selection + model revision key, summary).
    cache: Option<(u64, BatchSummary)>,
    pub dialog: Option<BatchDialog>,
}

impl BatchUi {
    pub fn any_dialog_open(&self) -> bool {
        self.dialog.is_some()
    }
    pub fn close_dialogs(&mut self) {
        self.dialog = None;
    }
}

/// Selection as model ID lists.
pub fn matched_of(set: &SelectionSet) -> Matched {
    Matched {
        nodes: set.nodes().to_vec(),
        members: set.members().to_vec(),
        plates: set.plates().iter().map(|p| p.0).collect(),
    }
}

fn key_of(t: &Matched, rev: u64) -> u64 {
    let mut h = std::collections::hash_map::DefaultHasher::new();
    rev.hash(&mut h);
    t.nodes.hash(&mut h);
    t.members.hash(&mut h);
    t.plates.hash(&mut h);
    h.finish()
}

fn common_text<T: Copy>(c: Common<T>, f: impl Fn(T) -> String) -> String {
    match c {
        Common::Empty => "—".into(),
        Common::Same(v) => f(v),
        Common::Multiple => tr("Multiple").to_string(),
    }
}

fn changed_label(ui: &mut egui::Ui, text: &str, changed: bool) {
    if changed {
        ui.label(
            egui::RichText::new(format!("{} *", trs(text))).color(ui.visuals().hyperlink_color),
        )
        .on_hover_text(tr("Changed — written to every object on Apply"));
    } else {
        ui.label(trs(text));
    }
}

fn keep_btn(ui: &mut egui::Ui) -> bool {
    ui.small_button("✕")
        .on_hover_text(tr("Keep unchanged"))
        .clicked()
}

/// A numeric field: shows the common value / “Multiple” until *Edit* is
/// pressed, then a drag value; ✕ returns it to “unchanged”.
fn num_field(
    ui: &mut egui::Ui,
    slot: &mut Option<f64>,
    common: Common<f64>,
    default: f64,
    show: impl Fn(f64) -> String,
    drag: impl FnOnce(&mut f64) -> egui::DragValue<'_>,
) {
    match slot {
        None => {
            ui.horizontal(|ui| {
                ui.label(common_text(common, &show));
                if ui.small_button(tr("Edit")).clicked() {
                    *slot = Some(common.same().unwrap_or(default));
                }
            });
        }
        Some(v) => {
            let mut clear = false;
            ui.horizontal(|ui| {
                ui.add(drag(v));
                clear = keep_btn(ui);
            });
            if clear {
                *slot = None;
            }
        }
    }
}

fn name_of_mat(m: &EditModel, id: Option<MaterialId>) -> String {
    match id {
        None => tr("(none assigned)").to_string(),
        Some(id) => m
            .material(id)
            .map(|x| x.name.clone())
            .unwrap_or_else(|| format!("#{}", id.0)),
    }
}

fn name_of_sec(m: &EditModel, id: Option<SectionId>) -> String {
    match id {
        None => tr("(none assigned)").to_string(),
        Some(id) => m
            .section_prop(id)
            .map(|x| x.name.clone())
            .unwrap_or_else(|| format!("#{}", id.0)),
    }
}

fn name_of_plate_mat(m: &EditModel, id: Option<u32>) -> String {
    match id {
        None => tr("(default)").to_string(),
        Some(id) => m
            .material(MaterialId(id))
            .map(|x| x.name.clone())
            .unwrap_or_else(|| format!("#{id}")),
    }
}

fn support_text(s: Option<SupportSpec>) -> String {
    match s {
        None => tr("None").to_string(),
        Some(s) => trs(s.label()).to_string(),
    }
}

const REL_NAMES: [&str; 3] = ["Rx", "Ry", "Rz"];
const DOF_NAMES: [&str; 6] = ["Dx", "Dy", "Dz", "Rx", "Ry", "Rz"];

/// The editable common-property fields (shared by the inspector and the
/// dialog).  `salt` keeps widget IDs distinct.
fn fields(
    ui: &mut egui::Ui,
    d: &mut BatchDraft,
    s: &BatchSummary,
    m: &EditModel,
    units: UnitSystem,
    salt: &str,
) {
    let st = *m.settings();
    if s.members > 0 {
        egui::CollapsingHeader::new(trf!("Members ({})", "构件（{}）", s.members))
            .id_salt((salt, "members"))
            .default_open(true)
            .show(ui, |ui| {
                egui::Grid::new((salt, "mgrid")).num_columns(2).striped(true).show(ui, |ui| {
                    changed_label(ui, "Material", d.material.is_some());
                    let text = match d.material {
                        Some(id) => name_of_mat(m, Some(id)),
                        None => common_text(s.member_material, |v| name_of_mat(m, v)),
                    };
                    ui.horizontal(|ui| {
                        egui::ComboBox::from_id_salt((salt, "mmat")).selected_text(text).show_ui(ui, |ui| {
                            for x in m.materials() {
                                if ui.selectable_label(d.material == Some(x.id), &x.name).clicked() {
                                    d.material = Some(x.id);
                                }
                            }
                        });
                        if d.material.is_some() && keep_btn(ui) {
                            d.material = None;
                        }
                    });
                    ui.end_row();

                    changed_label(ui, "Section", d.section.is_some());
                    let text = match d.section {
                        Some(id) => name_of_sec(m, Some(id)),
                        None => common_text(s.member_section, |v| name_of_sec(m, v)),
                    };
                    ui.horizontal(|ui| {
                        egui::ComboBox::from_id_salt((salt, "msec")).selected_text(text).show_ui(ui, |ui| {
                            for x in m.sections() {
                                if ui.selectable_label(d.section == Some(x.id), &x.name).clicked() {
                                    d.section = Some(x.id);
                                }
                            }
                        });
                        if d.section.is_some() && keep_btn(ui) {
                            d.section = None;
                        }
                    });
                    ui.end_row();

                    changed_label(ui, "β angle", d.beta.is_some());
                    num_field(
                        ui,
                        &mut d.beta,
                        s.member_beta,
                        0.0,
                        |v| format!("{}°", fmt_num(v)),
                        |v| egui::DragValue::new(v).speed(1.0).range(-180.0..=180.0).suffix("°"),
                    );
                    ui.end_row();

                    for (end, off) in [("Releases i", 0usize), ("Releases j", 3usize)] {
                        let changed = d.releases[off..off + 3].iter().any(|r| r.is_some());
                        changed_label(ui, end, changed);
                        ui.horizontal(|ui| {
                            for (k, name) in REL_NAMES.iter().enumerate() {
                                let idx = off + k;
                                let common = s.member_releases[idx];
                                let mut on = d.releases[idx].unwrap_or(common.same().unwrap_or(false));
                                let indeterminate = d.releases[idx].is_none() && common.is_multiple();
                                let resp = ui.add(egui::Checkbox::new(&mut on, *name).indeterminate(indeterminate));
                                if resp.clicked() {
                                    d.releases[idx] = Some(if indeterminate { true } else { on });
                                }
                            }
                            if changed && keep_btn(ui) {
                                for r in &mut d.releases[off..off + 3] {
                                    *r = None;
                                }
                            }
                        });
                        ui.end_row();
                    }
                });
                if s.tapered_members > 0 {
                    ui.checkbox(
                        &mut d.override_tapered,
                        trf!(
                            "Also assign the section to {} tapered-group member(s)",
                            "截面也赋予 {} 个变截面组构件",
                            s.tapered_members
                        ),
                    )
                    .on_hover_text(tr(
                        "Off (default): members of a tapered section group keep their generated section and are reported as skipped.",
                    ));
                }
            });
    }
    if s.nodes > 0 {
        egui::CollapsingHeader::new(trf!("Nodes ({})", "节点（{}）", s.nodes))
            .id_salt((salt, "nodes"))
            .default_open(true)
            .show(ui, |ui| {
                egui::Grid::new((salt, "ngrid"))
                    .num_columns(2)
                    .striped(true)
                    .show(ui, |ui| {
                        changed_label(ui, "Move by", d.offset.is_some());
                        match d.offset.as_mut() {
                            None => {
                                if ui.small_button(tr("Edit")).clicked() {
                                    d.offset = Some([0.0; 3]);
                                }
                            }
                            Some(v) => {
                                let mut clear = false;
                                ui.horizontal_wrapped(|ui| {
                                    for (k, c) in v.iter_mut().enumerate() {
                                        ui.label(
                                            st.coord_header(k)
                                                .split(' ')
                                                .next()
                                                .unwrap_or("")
                                                .to_string(),
                                        );
                                        ui.add(
                                            unit_drag(c, units, Quantity::Length)
                                                .speed(0.01 * units.factor(Quantity::Length)),
                                        );
                                    }
                                    clear = keep_btn(ui);
                                });
                                if clear {
                                    d.offset = None;
                                }
                            }
                        }
                        ui.end_row();
                        changed_label(ui, "Support", d.support != SupportPick::Unchanged);
                        ui.vertical(|ui| {
                            ui.label(theme::small(trf!(
                                "Current: {}",
                                "当前：{}",
                                common_text(s.node_support, support_text)
                            )));
                            egui::ComboBox::from_id_salt((salt, "nsup"))
                                .selected_text(trs(d.support.label()))
                                .show_ui(ui, |ui| {
                                    for p in SupportPick::ALL {
                                        ui.selectable_value(&mut d.support, p, trs(p.label()));
                                    }
                                });
                            if d.support == SupportPick::Custom {
                                ui.horizontal_wrapped(|ui| {
                                    for (k, on) in d.support_dofs.iter_mut().enumerate() {
                                        ui.checkbox(on, DOF_NAMES[k]);
                                    }
                                });
                            }
                            if matches!(
                                d.support,
                                SupportPick::Fixed | SupportPick::Pinned | SupportPick::Custom
                            ) {
                                ui.horizontal_wrapped(|ui| {
                                    ui.radio_value(&mut d.support_merge, false, tr("Replace"));
                                    ui.radio_value(
                                        &mut d.support_merge,
                                        true,
                                        tr("Add to existing"),
                                    );
                                });
                            }
                        });
                        ui.end_row();
                    });
                if d.offset.is_some() {
                    ui.label(theme::small(trf!(
                        "Offset along the {} axes, in {}.",
                        "沿 {} 坐标轴偏移，单位 {}。",
                        trs(st.coord_mode.label()),
                        units.label(Quantity::Length)
                    )));
                }
            });
    }
    if s.plates > 0 {
        egui::CollapsingHeader::new(trf!("Plates ({})", "板单元（{}）", s.plates))
            .id_salt((salt, "plates"))
            .default_open(true)
            .show(ui, |ui| {
                egui::Grid::new((salt, "pgrid"))
                    .num_columns(2)
                    .striped(true)
                    .show(ui, |ui| {
                        changed_label(ui, "Thickness", d.thickness.is_some());
                        num_field(
                            ui,
                            &mut d.thickness,
                            s.plate_thickness,
                            DEFAULT_THICKNESS,
                            |v| {
                                format!(
                                    "{} {}",
                                    fmt_num(units.to_display(Quantity::Length, v)),
                                    units.label(Quantity::Length)
                                )
                            },
                            |v| {
                                unit_drag(v, units, Quantity::Length)
                                    .speed(0.001 * units.factor(Quantity::Length))
                                    .range(1e-6..=100.0)
                            },
                        );
                        ui.end_row();
                        changed_label(ui, "Material", d.plate_material.is_some());
                        let text = match d.plate_material {
                            Some(v) => name_of_plate_mat(m, v),
                            None => common_text(s.plate_material, |v| name_of_plate_mat(m, v)),
                        };
                        ui.horizontal(|ui| {
                            egui::ComboBox::from_id_salt((salt, "pmat"))
                                .selected_text(text)
                                .show_ui(ui, |ui| {
                                    if ui
                                        .selectable_label(
                                            d.plate_material == Some(None),
                                            tr("(default)"),
                                        )
                                        .clicked()
                                    {
                                        d.plate_material = Some(None);
                                    }
                                    for x in m.materials() {
                                        if ui
                                            .selectable_label(
                                                d.plate_material == Some(Some(x.id.0)),
                                                &x.name,
                                            )
                                            .clicked()
                                        {
                                            d.plate_material = Some(Some(x.id.0));
                                        }
                                    }
                                });
                            if d.plate_material.is_some() && keep_btn(ui) {
                                d.plate_material = None;
                            }
                        });
                        ui.end_row();
                        changed_label(ui, "Plate type", d.plate_kind.is_some());
                        let text = match d.plate_kind {
                            Some(k) => trs(k.label()).to_string(),
                            None => common_text(s.plate_kind, |k| trs(k.label()).to_string()),
                        };
                        ui.horizontal(|ui| {
                            egui::ComboBox::from_id_salt((salt, "pkind"))
                                .selected_text(text)
                                .show_ui(ui, |ui| {
                                    for k in PlateKind::ALL {
                                        if ui
                                            .selectable_label(
                                                d.plate_kind == Some(k),
                                                trs(k.label()),
                                            )
                                            .clicked()
                                        {
                                            d.plate_kind = Some(k);
                                        }
                                    }
                                });
                            if d.plate_kind.is_some() && keep_btn(ui) {
                                d.plate_kind = None;
                            }
                        });
                        ui.end_row();
                    });
            });
    }
}

impl ViewportApp {
    /// Summary of `t` (cached on the selection + model revision).
    fn batch_summary(&mut self, t: &Matched) -> Option<BatchSummary> {
        let m = self.project.model.as_ref()?;
        let key = key_of(t, m.revision());
        if let Some((k, s)) = &self.batch.cache
            && *k == key
        {
            return Some(s.clone());
        }
        let s = bt::summarize(m, t);
        self.batch.cache = Some((key, s.clone()));
        Some(s)
    }

    /// Apply a batch to `t` as one undo step.  `Ok(message)`.
    pub(crate) fn apply_batch_edit(
        &mut self,
        t: &Matched,
        d: &BatchDraft,
    ) -> Result<String, String> {
        let model = self
            .project
            .model
            .as_ref()
            .ok_or_else(|| tr("No model loaded").to_string())?;
        let e = d.to_edit(model.settings());
        if e.is_empty() {
            return Err(tr("Nothing to change — edit a field first").to_string());
        }
        let mut m = model.clone();
        let rep = m.apply_batch(t, &e).map_err(|err| err.message())?;
        if rep.changed() == 0 {
            let msg = tr("No change: the selected objects already have these values").to_string();
            self.messages.push(AppMessage::info(msg.clone()));
            return Ok(msg);
        }
        let label = trf!(
            "Batch modify: {} node(s), {} member(s), {} plate(s)",
            "批量修改：{} 个节点、{} 个构件、{} 个板单元",
            rep.changed_nodes,
            rep.changed_members,
            rep.changed_plates
        );
        if !self.commit_edit(m, label.clone()) {
            return Err(
                tr("Computation running — editing is locked (cancel to unlock)").to_string(),
            );
        }
        let mut msg = label.clone();
        if !rep.skipped_tapered.is_empty() {
            let ids: Vec<u32> = rep.skipped_tapered.iter().map(|i| i.0).collect();
            let w = trf!(
                "; section not assigned to tapered-group member(s) {}",
                "；变截面组构件 {} 未改截面",
                structural_model::select::format_id_list(&ids)
            );
            msg.push_str(&w);
            self.messages.push(AppMessage::warning(msg.clone()));
        } else {
            self.messages.push(AppMessage::info(msg.clone()));
        }
        Ok(msg)
    }

    /// Open *Batch Modify* (the selection must not be empty).
    pub(crate) fn open_batch_dialog(&mut self) {
        if self.batch.dialog.is_none() {
            self.batch.dialog = Some(BatchDialog::default());
        }
    }
}

/// Inspector panel for a multiple selection: common properties.
pub(crate) fn show_multi_panel(app: &mut ViewportApp, ui: &mut egui::Ui, set: &SelectionSet) {
    let t = matched_of(set);
    let Some(s) = app.batch_summary(&t) else {
        return;
    };
    let key = key_of(&t, 0);
    if app.batch.insp_key != key {
        app.batch.insp_key = key;
        app.batch.insp = BatchDraft::default();
    }
    let units = app.display_units();
    let mut d = std::mem::take(&mut app.batch.insp);
    if let Some(m) = app.project.model.as_ref() {
        ui.label(theme::small(tr("Common properties — differing values show “Multiple”; only edited fields (*) are written.")));
        fields(ui, &mut d, &s, m, units, "insp_batch");
    }
    let dirty = d != BatchDraft::default();
    let mut apply = false;
    ui.horizontal_wrapped(|ui| {
        if ui
            .add_enabled(
                dirty,
                egui::Button::new(trf!("Apply to {} object(s)", "应用到 {} 个对象", set.len())),
            )
            .on_hover_text(tr(
                "Write the edited fields to the whole selection (single undo step)",
            ))
            .clicked()
        {
            apply = true;
        }
        if ui
            .add_enabled(dirty, egui::Button::new(tr("Discard changes")))
            .clicked()
        {
            d = BatchDraft::default();
        }
        if ui
            .button(tr("Batch Modify…"))
            .on_hover_text(tr("Filter within the selection, preview and apply"))
            .clicked()
        {
            app.open_batch_dialog();
        }
    });
    if apply {
        match app.apply_batch_edit(&t, &d) {
            Ok(_) => d = BatchDraft::default(),
            Err(e) => app.messages.push(AppMessage::error(e)),
        }
    }
    app.batch.insp = d;
}

fn dialog_body(
    ui: &mut egui::Ui,
    dl: &mut BatchDialog,
    app: &ViewportApp,
    sel: &Matched,
    units: UnitSystem,
) -> Matched {
    let Some(m) = app.project.model.as_ref() else {
        return Matched::default();
    };
    ui.strong(tr("Filter within the selection"));
    ui.horizontal_wrapped(|ui| {
        ui.checkbox(&mut dl.want_nodes, tr("Nodes"));
        ui.checkbox(&mut dl.want_members, tr("Elements"));
        ui.checkbox(&mut dl.want_plates, tr("Plates"));
    });
    egui::Grid::new("batch_filter")
        .num_columns(2)
        .striped(true)
        .show(ui, |ui| {
            ui.checkbox(&mut dl.use_material, tr("Material"));
            ui.add_enabled_ui(dl.use_material, |ui| {
                egui::ComboBox::from_id_salt("batch_f_mat")
                    .selected_text(name_of_mat(m, dl.material))
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut dl.material, None, tr("(none assigned)"));
                        for x in m.materials() {
                            ui.selectable_value(&mut dl.material, Some(x.id), &x.name);
                        }
                    });
            });
            ui.end_row();
            ui.checkbox(&mut dl.use_section, tr("Section"));
            ui.add_enabled_ui(dl.use_section, |ui| {
                let text = dl
                    .section
                    .map(|s| name_of_sec(m, Some(s)))
                    .unwrap_or_else(|| tr("(choose)").to_string());
                egui::ComboBox::from_id_salt("batch_f_sec")
                    .selected_text(text)
                    .show_ui(ui, |ui| {
                        for x in m.sections() {
                            ui.selectable_value(&mut dl.section, Some(x.id), &x.name);
                        }
                    });
            });
            ui.end_row();
            ui.checkbox(&mut dl.use_group, tr("Structure group"));
            ui.add_enabled_ui(dl.use_group, |ui| {
                let text = if dl.group.is_empty() {
                    tr("(choose)").to_string()
                } else {
                    dl.group.clone()
                };
                egui::ComboBox::from_id_salt("batch_f_grp")
                    .selected_text(text)
                    .show_ui(ui, |ui| {
                        for g in &m.construction().structure_groups {
                            ui.selectable_value(&mut dl.group, g.name.clone(), &g.name);
                        }
                    });
            });
            ui.end_row();
            ui.checkbox(&mut dl.use_thickness, tr("Plate thickness"));
            ui.add_enabled_ui(dl.use_thickness, |ui| {
                ui.horizontal(|ui| {
                    ui.add(
                        unit_drag(&mut dl.thickness, units, Quantity::Length)
                            .speed(0.001 * units.factor(Quantity::Length))
                            .range(0.0..=100.0),
                    );
                    ui.label(tr("±"));
                    ui.add(
                        unit_drag(&mut dl.thickness_tol, units, Quantity::Length)
                            .speed(1e-6 * units.factor(Quantity::Length))
                            .range(0.0..=1.0),
                    );
                    if ui
                        .add_enabled(
                            dl.thickness_tol != DEFAULT_THICKNESS_TOL,
                            egui::Button::new(tr("Reset")).small(),
                        )
                        .on_hover_text(tr("Reset to the default"))
                        .clicked()
                    {
                        dl.thickness_tol = DEFAULT_THICKNESS_TOL;
                    }
                });
            });
            ui.end_row();
        });
    ui.label(theme::small(tr(
        "Every ticked criterion must hold; a criterion that does not apply to a kind excludes it (e.g. Section keeps only members).",
    )));
    let filter = dl.filter();
    let key = {
        let mut h = std::collections::hash_map::DefaultHasher::new();
        key_of(sel, m.revision()).hash(&mut h);
        format!("{filter:?}").hash(&mut h);
        h.finish()
    };
    if dl.cache.as_ref().is_none_or(|c| c.0 != key) {
        let t = bt::filter_targets(m, sel, &filter);
        let s = bt::summarize(m, &t);
        dl.cache = Some((key, t, s));
    }
    let (_, targets, s) = dl.cache.clone().expect("cache filled above");
    ui.label(
        egui::RichText::new(trf!(
            "Will modify {} node(s), {} member(s), {} plate(s) (of {} selected)",
            "将修改 {} 个节点、{} 个构件、{} 个板单元（共选中 {} 个）",
            targets.nodes.len(),
            targets.members.len(),
            targets.plates.len(),
            sel.len()
        ))
        .strong(),
    );
    ui.separator();
    if targets.is_empty() {
        ui.label(theme::small(tr("Nothing matches the filter.")));
    } else {
        fields(ui, &mut dl.draft, &s, m, units, "dlg_batch");
    }
    targets
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut dl) = app.batch.dialog.take() else {
        return;
    };
    let units = app.display_units();
    let sel = matched_of(&app.selected);
    let locked = app.edit_locked();
    let title = trs("Batch Modify").to_string();
    let id = egui::Id::unique("nx_batch_modify");
    let mut open = true;
    let (mut apply, mut close, mut select_only) = (false, false, false);
    let mut targets = Matched::default();
    egui::Window::new(title.clone())
        .id(id)
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(720.0, 200.0))
        .default_width(480.0)
        .dockable(ctx, id, title)
        .open(&mut open)
        .show_scrolled_ro(ctx, |ui| {
            ui.set_max_width(560.0);
            if locked {
                super::super::jobs::lock_banner(ui);
            }
            super::super::jobs::locked_scope(ui, locked, |ui| {
                targets = dialog_body(ui, &mut dl, app, &sel, units);
            });
            if let Some(e) = &dl.error {
                ui.colored_label(ui.visuals().error_fg_color, e.as_str());
            } else if let Some(r) = &dl.report {
                ui.label(theme::small(r.as_str()));
            }
            ui.separator();
            ui.horizontal_wrapped(|ui| {
                let can = !locked && !targets.is_empty() && dl.draft != BatchDraft::default();
                if ui
                    .add_enabled(can, egui::Button::new(tr("Apply")))
                    .on_hover_text(tr("Single undo step"))
                    .clicked()
                {
                    apply = true;
                }
                if ui
                    .add_enabled(
                        !targets.is_empty(),
                        egui::Button::new(tr("Select filtered")),
                    )
                    .on_hover_text(tr("Make the filtered objects the selection"))
                    .clicked()
                {
                    select_only = true;
                }
                if ui.button(tr("Close")).clicked() {
                    close = true;
                }
            });
        });
    if apply {
        match app.apply_batch_edit(&targets, &dl.draft) {
            Ok(r) => {
                dl.report = Some(r);
                dl.error = None;
                dl.draft = BatchDraft::default();
            }
            Err(e) => dl.error = Some(e),
        }
    }
    if select_only {
        let mut states: Vec<SelectionState> = targets
            .nodes
            .iter()
            .map(|&n| SelectionState::Node(n))
            .collect();
        states.extend(targets.members.iter().map(|&e| SelectionState::Member(e)));
        states.extend(
            targets
                .plates
                .iter()
                .map(|&p| SelectionState::Plate(viewport_poc::selection::PlateId(p))),
        );
        app.selected.clear();
        app.selected.extend_states(states);
    }
    if open && !close {
        app.batch.dialog = Some(dl);
    }
}

/// Context-menu entry (shown when the clicked object is part of a multiple
/// selection, or in empty space with a selection).
pub(crate) fn context_menu_item(app: &mut ViewportApp, ui: &mut egui::Ui, target: SelectionState) {
    let show = match target {
        SelectionState::None => !app.selected.is_empty(),
        t => app.selected.contains_state(t) && app.selected.len() > 1,
    };
    if !show {
        return;
    }
    ui.separator();
    if ui
        .button(trf!(
            "Batch Modify ({})…",
            "批量修改（{}）…",
            app.selected.len()
        ))
        .clicked()
    {
        app.open_batch_dialog();
        ui.close();
    }
}

/// Demo model for the screenshot hook: a 3 × 2-bay, 2-storey 3D frame
/// (columns H400, beams H500 / H600 with β 0° / 90°), a slab of plates at
/// the first floor (0.20 m / 0.25 m) and fixed / pinned column bases.
#[cfg(debug_assertions)]
fn demo_model() -> Option<EditModel> {
    use viewport_poc::edit_model::ElementParamChange;
    use viewport_poc::properties::{MaterialProp, SectionShape, UserShape};
    let mut m = EditModel::new();
    let (nx, ny, nz) = (4usize, 3usize, 3usize);
    let (sx, sy, sz) = (6.0, 5.0, 3.6);
    let mut id = vec![];
    for k in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                id.push(
                    m.add_node(i as f64 * sx, j as f64 * sy, k as f64 * sz)
                        .ok()?,
                );
            }
        }
    }
    let at = |i: usize, j: usize, k: usize| id[(k * ny + j) * nx + i];
    let q345 = m
        .add_material(MaterialProp::user(
            MaterialId(1),
            "Q345",
            2.06e11,
            0.3,
            7850.0,
        ))
        .ok()?;
    let c40 = m
        .add_material(MaterialProp::user(
            MaterialId(2),
            "C40",
            3.25e10,
            0.2,
            2500.0,
        ))
        .ok()?;
    let h = |h: f64, b: f64| {
        SectionShape::User(UserShape::I {
            h,
            b,
            tw: 0.012,
            tf: 0.02,
        })
    };
    let col = m.add_section("H400x300", h(0.4, 0.3)).ok()?;
    let b1 = m.add_section("H500x250", h(0.5, 0.25)).ok()?;
    let b2 = m.add_section("H600x300", h(0.6, 0.3)).ok()?;
    let (mut cols, mut bx, mut by) = (vec![], vec![], vec![]);
    for k in 0..nz - 1 {
        for j in 0..ny {
            for i in 0..nx {
                cols.push(m.add_member(at(i, j, k), at(i, j, k + 1)).ok()?);
            }
        }
    }
    for k in 1..nz {
        for j in 0..ny {
            for i in 0..nx - 1 {
                bx.push(m.add_member(at(i, j, k), at(i + 1, j, k)).ok()?);
            }
        }
        for j in 0..ny - 1 {
            for i in 0..nx {
                by.push(m.add_member(at(i, j, k), at(i, j + 1, k)).ok()?);
            }
        }
    }
    m.assign_properties(&cols, Some(q345), Some(col)).ok()?;
    m.assign_properties(&bx, Some(q345), Some(b1)).ok()?;
    m.assign_properties(&by, Some(q345), Some(b2)).ok()?;
    m.change_member_params(
        &by,
        &ElementParamChange {
            beta: Some(90.0),
            ..Default::default()
        },
    )
    .ok()?;
    // Pinned (Rz) beam ends on the first-floor X beams → releases differ.
    let pin = [false, false, true, false, false, true];
    m.change_member_params(
        &bx[..9],
        &ElementParamChange {
            releases: Some(pin),
            ..Default::default()
        },
    )
    .ok()?;
    let mut plates = vec![];
    for j in 0..ny - 1 {
        for i in 0..nx - 1 {
            plates.push(
                m.add_plate(&[
                    at(i, j, 1),
                    at(i + 1, j, 1),
                    at(i + 1, j + 1, 1),
                    at(i, j + 1, 1),
                ])
                .ok()?,
            );
        }
    }
    m.edit_plates(|d| {
        for p in d.plates.iter_mut() {
            p.material = Some(c40.0);
            p.thickness = if p.id % 2 == 0 { 0.20 } else { 0.25 };
        }
    })
    .ok()?;
    for j in 0..ny {
        for i in 0..nx {
            let spec = if i == 0 || i == nx - 1 {
                SupportSpec::fixed()
            } else {
                SupportSpec::pinned()
            };
            m.set_support(at(i, j, 0), spec).ok()?;
        }
    }
    Some(m)
}

/// Debug screenshot hook (batch-edit round): `NX_BATCH_DEMO=members`
/// (all members: section / β differ → “Multiple”), `mixed` (nodes +
/// members + plates), `dialog` (Batch Modify with an Elements + Section
/// filter and a β edit), `after` (the dialog applied).
#[cfg(debug_assertions)]
pub fn apply_demo(app: &mut ViewportApp) {
    let Ok(v) = std::env::var("NX_BATCH_DEMO") else {
        return;
    };
    let Some(m) = demo_model() else { return };
    app.project.load_model("batch-demo".into(), m);
    app.rebuild_scene();
    app.camera.set_view(viewport_poc::camera::StandardView::Iso);
    app.fit_view();
    app.inspector_collapsed = false;
    app.module = super::super::module::WorkModule::Model;
    let m = app.project.model.as_ref().expect("loaded");
    let members: Vec<SelectionState> = m
        .members()
        .iter()
        .map(|e| SelectionState::Member(e.id))
        .collect();
    let mut states = members.clone();
    match v.as_str() {
        "members" => {}
        _ => {
            states = m
                .nodes()
                .iter()
                .filter(|n| n.z == 0.0)
                .take(6)
                .map(|n| SelectionState::Node(n.id))
                .collect();
            states.extend(members.iter().take(16).copied());
            states.extend(
                m.plates()
                    .plates
                    .iter()
                    .map(|p| SelectionState::Plate(viewport_poc::selection::PlateId(p.id))),
            );
        }
    }
    if v == "dialog" || v == "after" {
        states = m
            .members()
            .iter()
            .map(|e| SelectionState::Member(e.id))
            .collect();
        states.extend(
            m.plates()
                .plates
                .iter()
                .map(|p| SelectionState::Plate(viewport_poc::selection::PlateId(p.id))),
        );
    }
    let b2 = m
        .sections()
        .iter()
        .find(|s| s.name == "H600x300")
        .map(|s| s.id);
    app.selected.clear();
    app.selected.extend_states(states);
    if v == "mixed" {
        app.batch.insp_key = key_of(&matched_of(&app.selected), 0);
        app.batch.insp = BatchDraft {
            beta: Some(0.0),
            thickness: Some(0.22),
            ..Default::default()
        };
    }
    if v == "dialog" || v == "after" {
        let mut dl = BatchDialog {
            want_plates: false,
            use_section: true,
            section: b2,
            ..Default::default()
        };
        dl.draft.beta = Some(0.0);
        dl.draft.releases[5] = Some(true);
        if v == "after" {
            let sel = matched_of(&app.selected);
            let t = bt::filter_targets(
                app.project.model.as_ref().expect("loaded"),
                &sel,
                &dl.filter(),
            );
            match app.apply_batch_edit(&t, &dl.draft) {
                Ok(r) => {
                    dl.report = Some(r);
                    dl.draft = BatchDraft::default();
                }
                Err(e) => dl.error = Some(e),
            }
            app.display.show_local_axes = true;
        }
        app.batch.dialog = Some(dl);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use viewport_poc::edit_model::{MemberId, NodeId};

    /// Every literal passed to `tr` / `trs` here, and every enum label, has
    /// a Chinese entry.
    #[test]
    fn zh_coverage() {
        let src = include_str!("batch.rs");
        let mut missing = Vec::new();
        for pat in ["tr(\"", "trs(\""] {
            for (i, _) in src.match_indices(pat) {
                let rest = &src[i + pat.len()..];
                let end = rest.find('"').unwrap();
                let lit = &rest[..end];
                if lit.chars().any(|c| c.is_ascii_alphabetic())
                    && viewport_poc::i18n::zh(lit).is_none()
                {
                    missing.push(lit.to_string());
                }
            }
        }
        let mut extra: Vec<&str> = vec![
            "Material",
            "Section",
            "β angle",
            "Releases i",
            "Releases j",
            "Move by",
            "Support",
            "Thickness",
            "Plate type",
            "Batch Modify",
            "Fixed",
            "Pinned",
            "Free",
            "Custom",
        ];
        extra.extend(SupportPick::ALL.iter().map(|p| p.label()));
        for s in extra {
            if viewport_poc::i18n::zh(s).is_none() {
                missing.push(s.to_string());
            }
        }
        assert!(missing.is_empty(), "missing zh: {missing:?}");
    }

    #[test]
    fn draft_to_edit_converts_ucs_offset_and_support() {
        let st = ProjectSettings {
            ucs: viewport_poc::ucs::Ucs::from_origin_angle([5.0, 0.0, 0.0], 90.0).unwrap(),
            coord_mode: viewport_poc::ucs::CoordMode::Ucs,
            ..Default::default()
        };
        let d = BatchDraft {
            offset: Some([1.0, 0.0, 0.0]),
            support: SupportPick::Pinned,
            support_merge: true,
            ..Default::default()
        };
        let e = d.to_edit(&st);
        let g = e.node_offset.unwrap();
        // UCS x rotated 90° about Z → global +Y; no origin shift for vectors.
        assert!(
            g[0].abs() < 1e-12 && (g[1] - 1.0).abs() < 1e-12 && g[2].abs() < 1e-12,
            "{g:?}"
        );
        assert_eq!(
            e.node_support,
            Some(SupportChange::Merge(SupportSpec::pinned()))
        );
        let d = BatchDraft {
            offset: Some([0.0; 3]),
            support: SupportPick::Clear,
            ..Default::default()
        };
        let e = d.to_edit(&st);
        assert_eq!(e.node_offset, None, "a zero offset is no change");
        assert_eq!(e.node_support, Some(SupportChange::Clear));
        assert!(BatchDraft::default().to_edit(&st).is_empty());
    }

    fn app_grid() -> ViewportApp {
        let mut app = ViewportApp::new(
            viewport_poc::persistence::AppSettings::default(),
            std::env::temp_dir().join("sp-batch-test-settings.json"),
            None,
        );
        let mut m = EditModel::new();
        let mut prev = m.add_node(0.0, 0.0, 0.0).unwrap();
        for i in 1..=120 {
            let n = m.add_node(i as f64, 0.0, 0.0).unwrap();
            m.add_member(prev, n).unwrap();
            prev = n;
        }
        app.project.load_model("t".into(), m);
        app.rebuild_scene();
        app
    }

    #[test]
    fn apply_is_one_undo_step_and_undo_restores_bit_identical_model() {
        let mut app = app_grid();
        let before =
            viewport_poc::persistence::serialize_project(app.project.model.as_ref().unwrap())
                .unwrap();
        let fp = app.project.model.as_ref().unwrap().fingerprint();
        let members: Vec<MemberId> = app
            .project
            .model
            .as_ref()
            .unwrap()
            .members()
            .iter()
            .map(|e| e.id)
            .collect();
        let nodes: Vec<NodeId> = app
            .project
            .model
            .as_ref()
            .unwrap()
            .nodes()
            .iter()
            .take(10)
            .map(|n| n.id)
            .collect();
        let t = Matched {
            members,
            nodes,
            plates: vec![],
        };
        let d = BatchDraft {
            beta: Some(45.0),
            releases: [None, None, Some(true), None, None, None],
            support: SupportPick::Fixed,
            ..Default::default()
        };
        app.apply_batch_edit(&t, &d).unwrap();
        let m = app.project.model.as_ref().unwrap();
        assert_ne!(m.fingerprint(), fp);
        assert!(m.members().iter().all(|e| e.releases[2]));
        assert_eq!(m.supports().len(), 10);
        app.do_undo();
        let m = app.project.model.as_ref().unwrap();
        assert_eq!(m.fingerprint(), fp);
        assert_eq!(
            viewport_poc::persistence::serialize_project(m).unwrap(),
            before
        );
        // A no-change batch records nothing.
        app.do_redo();
        let fp2 = app.project.model.as_ref().unwrap().fingerprint();
        app.apply_batch_edit(&t, &d).unwrap();
        assert_eq!(app.project.model.as_ref().unwrap().fingerprint(), fp2);
        app.do_undo();
        assert_eq!(
            app.project.model.as_ref().unwrap().fingerprint(),
            fp,
            "the no-op batch added no undo step"
        );
    }

    #[test]
    fn apply_refused_while_locked() {
        let mut app = app_grid();
        assert!(app.start_job(crate::ui::jobs::JobKind::Analysis));
        assert!(app.edit_locked());
        let fp = app.project.model.as_ref().unwrap().fingerprint();
        let depth = app.history.undo_depth();
        let t = Matched {
            members: vec![app.project.model.as_ref().unwrap().members()[0].id],
            ..Default::default()
        };
        let d = BatchDraft {
            beta: Some(90.0),
            ..Default::default()
        };
        assert!(app.apply_batch_edit(&t, &d).is_err());
        assert_eq!(app.project.model.as_ref().unwrap().fingerprint(), fp);
        assert_eq!(app.history.undo_depth(), depth);
        app.cancel_job();
    }

    /// App-level timing (run with `--ignored --nocapture`): 5000 members +
    /// 5001 nodes; apply (clone + batch + commit) and the summary.
    #[test]
    #[ignore]
    fn timing_5000_objects() {
        let mut app = ViewportApp::new(
            viewport_poc::persistence::AppSettings::default(),
            std::env::temp_dir().join("sp-batch-test-settings.json"),
            None,
        );
        let mut m = EditModel::new();
        let mut prev = m.add_node(0.0, 0.0, 0.0).unwrap();
        for i in 1..=5000 {
            let n = m.add_node(i as f64, 0.0, 0.0).unwrap();
            m.add_member(prev, n).unwrap();
            prev = n;
        }
        app.project.load_model("t".into(), m);
        let m = app.project.model.as_ref().unwrap();
        let t = Matched {
            members: m.members().iter().map(|e| e.id).collect(),
            nodes: m.nodes().iter().map(|n| n.id).collect(),
            plates: vec![],
        };
        let t0 = std::time::Instant::now();
        let s = app.batch_summary(&t).unwrap();
        let t_sum = t0.elapsed();
        let t0 = std::time::Instant::now();
        let _ = app.batch_summary(&t).unwrap();
        let t_cached = t0.elapsed();
        let d = BatchDraft {
            beta: Some(30.0),
            releases: [None, None, Some(true), None, None, None],
            offset: Some([0.0, 0.0, 0.1]),
            ..Default::default()
        };
        // Breakdown: clone + batch (this round) vs the shared commit path
        // (undo record + result invalidation + scene rebuild, as for every edit).
        let e = d.to_edit(app.project.model.as_ref().unwrap().settings());
        let t0 = std::time::Instant::now();
        let mut m2 = app.project.model.as_ref().unwrap().clone();
        let t_clone = t0.elapsed();
        let t0 = std::time::Instant::now();
        m2.apply_batch(&t, &e).unwrap();
        let t_batch = t0.elapsed();
        let t0 = std::time::Instant::now();
        assert!(app.commit_edit(m2, "t"));
        let t_commit = t0.elapsed();
        app.do_undo();
        let t0 = std::time::Instant::now();
        app.apply_batch_edit(&t, &d).unwrap();
        let t_apply = t0.elapsed();
        println!(
            "BATCH-TIME objects={} summary={:?} cached={:?} clone={:?} batch={:?} commit(scene rebuild)={:?} total apply={:?}",
            s.members + s.nodes,
            t_sum,
            t_cached,
            t_clone,
            t_batch,
            t_commit,
            t_apply
        );
    }

    #[test]
    fn summary_cache_follows_model_revision() {
        let mut app = app_grid();
        let ids: Vec<MemberId> = app
            .project
            .model
            .as_ref()
            .unwrap()
            .members()
            .iter()
            .take(3)
            .map(|e| e.id)
            .collect();
        let t = Matched {
            members: ids,
            ..Default::default()
        };
        let s = app.batch_summary(&t).unwrap();
        assert_eq!(s.member_beta, Common::Same(0.0));
        app.apply_batch_edit(
            &t,
            &BatchDraft {
                beta: Some(30.0),
                ..Default::default()
            },
        )
        .unwrap();
        let s = app.batch_summary(&t).unwrap();
        assert!(
            matches!(s.member_beta, Common::Same(b) if (b - 30.0).abs() < 1e-6),
            "{:?}",
            s.member_beta
        );
    }
}
