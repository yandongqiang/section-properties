//! Civil NX roadmap phase P2: unit system, UCS / GCS, editable Node /
//! Element tables, the Node / Element modeling-operation window and Query.
//!
//! Everything that changes the model goes through
//! [`ViewportApp::commit_edit`], so every edit — including a unit-system or
//! UCS change — is one undo step and is saved with the project.  The pure
//! helpers ([`run_model_op`], [`apply_node_cell`], [`apply_element_cell`],
//! [`query_text`]) hold the logic and are unit-tested without a GUI.

use crate::ui::dock::DockableWindow;
use egui;

use viewport_poc::app_state::AppMessage;
use viewport_poc::edit_model::{
    CopyMode, CopyOptions, EditModel, EditSelection, ElementParamChange, ExtendTarget, MemberEnd,
    MemberId, NodeId, NumberingOrder, TransformMode, TransformSpec,
};
use viewport_poc::project::Vec3;
use viewport_poc::selection::{SelectionSet, SelectionState};
use viewport_poc::ucs::{CoordMode, ProjectSettings, Ucs};
use viewport_poc::units::{ForceUnit, HeatUnit, LengthUnit, Quantity, TemperatureUnit, UnitSystem};

use super::super::theme;
use crate::ViewportApp;
#[cfg(debug_assertions)]
use crate::ui::status::BottomTab;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

// ── Modeling operations ─────────────────────────────────────────────────

/// A Civil NX *Node / Element* tool shown in the operation window.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ModelOp {
    #[default]
    CreateNodes,
    CreateElements,
    TranslateNodes,
    TranslateElements,
    RotateNodes,
    RotateElements,
    MirrorNodes,
    MirrorElements,
    ScaleNodes,
    DivideNodes,
    DivideElements,
    MergeNodes,
    MergeElements,
    IntersectElements,
    RenumberNodes,
    RenumberElements,
    CompactNodes,
    CompactElements,
    RemoveDuplicates,
    ChangeElementParams,
    // MODELING M2: unified selection editing (nodes + elements +
    // plates + solids in one operation, preview + one undo step).
    LinearArray,
    PolarArray,
    MirrorSelection,
    TransformSelection,
    SplitElementAt,
    ExtendTrimElement,
}

impl ModelOp {
    pub const ALL: [ModelOp; 26] = [
        ModelOp::CreateNodes,
        ModelOp::CreateElements,
        ModelOp::TranslateNodes,
        ModelOp::TranslateElements,
        ModelOp::RotateNodes,
        ModelOp::RotateElements,
        ModelOp::MirrorNodes,
        ModelOp::MirrorElements,
        ModelOp::ScaleNodes,
        ModelOp::DivideNodes,
        ModelOp::DivideElements,
        ModelOp::MergeNodes,
        ModelOp::MergeElements,
        ModelOp::IntersectElements,
        ModelOp::RenumberNodes,
        ModelOp::RenumberElements,
        ModelOp::CompactNodes,
        ModelOp::CompactElements,
        ModelOp::RemoveDuplicates,
        ModelOp::ChangeElementParams,
        ModelOp::LinearArray,
        ModelOp::PolarArray,
        ModelOp::MirrorSelection,
        ModelOp::TransformSelection,
        ModelOp::SplitElementAt,
        ModelOp::ExtendTrimElement,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            ModelOp::CreateNodes => "Create Nodes",
            ModelOp::CreateElements => "Create Elements",
            ModelOp::TranslateNodes => "Translate Nodes",
            ModelOp::TranslateElements => "Translate Elements",
            ModelOp::RotateNodes => "Rotate Nodes",
            ModelOp::RotateElements => "Rotate Elements",
            ModelOp::MirrorNodes => "Mirror Nodes",
            ModelOp::MirrorElements => "Mirror Elements",
            ModelOp::ScaleNodes => "Scale Nodes",
            ModelOp::DivideNodes => "Divide Nodes",
            ModelOp::DivideElements => "Divide Elements",
            ModelOp::MergeNodes => "Merge Nodes",
            ModelOp::MergeElements => "Merge Elements",
            ModelOp::IntersectElements => "Intersect Elements",
            ModelOp::RenumberNodes => "Renumbering Node",
            ModelOp::RenumberElements => "Renumbering Element",
            ModelOp::CompactNodes => "Compact Node Numbers",
            ModelOp::CompactElements => "Compact Element Numbers",
            ModelOp::RemoveDuplicates => "Check and Remove Duplicate Elements",
            ModelOp::ChangeElementParams => "Change Element Parameters",
            ModelOp::LinearArray => "Linear Array",
            ModelOp::PolarArray => "Polar Array",
            ModelOp::MirrorSelection => "Mirror Selection",
            ModelOp::TransformSelection => "Transform Selection",
            ModelOp::SplitElementAt => "Split Element at Ratio",
            ModelOp::ExtendTrimElement => "Extend / Trim Element",
        }
    }

    /// Ops whose input is the node selection (vs. the element selection).
    fn needs(self) -> Needs {
        match self {
            ModelOp::CreateNodes
            | ModelOp::CreateElements
            | ModelOp::RenumberNodes
            | ModelOp::RenumberElements
            | ModelOp::CompactNodes
            | ModelOp::CompactElements
            | ModelOp::RemoveDuplicates => Needs::Nothing,
            ModelOp::MergeNodes => Needs::NodesOrAll,
            ModelOp::TranslateNodes
            | ModelOp::RotateNodes
            | ModelOp::MirrorNodes
            | ModelOp::ScaleNodes => Needs::Nodes,
            ModelOp::DivideNodes => Needs::TwoNodes,
            ModelOp::LinearArray
            | ModelOp::PolarArray
            | ModelOp::MirrorSelection
            | ModelOp::TransformSelection => Needs::Selection,
            _ => Needs::Elements,
        }
    }

    fn copyable(self) -> bool {
        matches!(
            self,
            ModelOp::TranslateNodes
                | ModelOp::TranslateElements
                | ModelOp::RotateNodes
                | ModelOp::RotateElements
                | ModelOp::MirrorNodes
                | ModelOp::MirrorElements
                | ModelOp::MirrorSelection
                | ModelOp::TransformSelection
        )
    }

    /// MODELING M2 unified-selection operation.
    pub fn is_m2(self) -> bool {
        matches!(
            self,
            ModelOp::LinearArray
                | ModelOp::PolarArray
                | ModelOp::MirrorSelection
                | ModelOp::TransformSelection
                | ModelOp::SplitElementAt
                | ModelOp::ExtendTrimElement
        )
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Needs {
    Nothing,
    Nodes,
    NodesOrAll,
    TwoNodes,
    Elements,
    /// Any mixed selection (M2).
    Selection,
}

/// Axis of the active coordinate system (for rotation / mirror planes).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Axis {
    X,
    Y,
    #[default]
    Z,
}

impl Axis {
    pub const ALL: [Axis; 3] = [Axis::X, Axis::Y, Axis::Z];
    fn unit(self) -> Vec3 {
        match self {
            Axis::X => [1.0, 0.0, 0.0],
            Axis::Y => [0.0, 1.0, 0.0],
            Axis::Z => [0.0, 0.0, 1.0],
        }
    }
    fn label(self) -> &'static str {
        match self {
            Axis::X => "x",
            Axis::Y => "y",
            Axis::Z => "z",
        }
    }
    fn plane_label(self) -> &'static str {
        match self {
            Axis::X => "y-z plane (normal x)",
            Axis::Y => "z-x plane (normal y)",
            Axis::Z => "x-y plane (normal z)",
        }
    }
}

/// Parameters of the operation window.  All lengths / coordinates are in
/// **display** units and the **active** coordinate system (GCS or UCS).
#[derive(Debug, Clone)]
pub struct ModelOpState {
    pub op: ModelOp,
    pub copy: bool,
    pub times: u32,
    /// Translation / create spacing / point of the new node.
    pub vec: Vec3,
    /// Second point (Create Elements end / rotation centre / scale centre).
    pub point: Vec3,
    pub axis: Axis,
    pub angle_deg: f64,
    /// Mirror plane offset along `axis`.
    pub plane_offset: f64,
    pub divisions: u32,
    pub tolerance: f64,
    pub merge_all: bool,
    pub order: NumberingOrder,
    pub start: u32,
    pub factors: Vec3,
    pub reverse: bool,
    pub set_density: bool,
    pub density: f64,
    pub set_ref_vec: bool,
    pub ref_vec: Vec3,
    /// Set the Civil NX β angle instead of a raw reference vector.
    pub set_beta: bool,
    pub beta: f64,
    pub set_releases: bool,
    pub releases: [bool; 6],
    pub section_from: Option<u32>,
    /// Translate / rotate copies also copy supports and loads (default off).
    pub copy_attrs: bool,
    // ── MODELING M2 (defaults are a GUI choice, status partial;
    //    every value GUI-editable with a reset in the dialog) ──
    /// Copy section / material / thickness / releases.
    pub copy_props: bool,
    /// Copy supports of copied nodes.
    pub copy_boundary: bool,
    /// Copy nodal / member / pressure loads.
    pub copy_loads: bool,
    /// Coincident-node reuse tolerance (display length units).
    pub coincident_tol: f64,
    /// Polar array: `angle_deg` is the total angle (else the step).
    pub total_angle: bool,
    /// Transform Selection kind: 0 move, 1 rotate, 2 scale.
    pub transform_kind: u8,
    /// Split position as a ratio of the element length (0–1).
    pub split_ratio: f64,
    /// Split by distance from node i instead of ratio.
    pub split_by_distance: bool,
    /// Split distance from node i (display length units).
    pub split_distance: f64,
    /// Extend / trim the j end (else the i end).
    pub extend_end_j: bool,
    /// Extend target: 0 distance, 1 plane, 2 point, 3 element.
    pub extend_mode: u8,
    /// Signed extend (+) / trim (−) distance (display length units).
    pub extend_distance: f64,
    /// Target element number for extend-to-element.
    pub extend_element: u32,
    /// Merge Elements collinearity tolerance (degrees, 0 = strict).
    pub merge_angle_tol: f64,
}

impl Default for ModelOpState {
    fn default() -> Self {
        Self {
            op: ModelOp::default(),
            copy: true,
            times: 1,
            vec: [1.0, 0.0, 0.0],
            point: [0.0; 3],
            axis: Axis::Z,
            angle_deg: 90.0,
            plane_offset: 0.0,
            divisions: 2,
            tolerance: 0.001,
            merge_all: true,
            order: NumberingOrder::Xyz,
            // Civil NX numbers from 1.
            start: 1,
            factors: [1.0, 1.0, 1.0],
            reverse: false,
            set_density: false,
            density: 7850.0,
            set_ref_vec: false,
            ref_vec: [0.0, 0.0, 1.0],
            set_beta: false,
            beta: 0.0,
            set_releases: false,
            releases: [false; 6],
            section_from: None,
            copy_attrs: false,
            copy_props: true,
            copy_boundary: true,
            copy_loads: true,
            coincident_tol: 0.001,
            total_angle: false,
            transform_kind: 0,
            split_ratio: 0.5,
            split_by_distance: false,
            split_distance: 1.0,
            extend_end_j: true,
            extend_mode: 0,
            extend_distance: 1.0,
            extend_element: 0,
            merge_angle_tol: 0.0,
        }
    }
}

/// Outcome of a successful operation: the new model, an undo label, a
/// message, and whether IDs were renumbered (selection must be cleared).
#[derive(Debug)]
pub struct OpOutcome {
    pub model: EditModel,
    pub label: String,
    pub message: String,
    pub renumbered: bool,
    pub select: Vec<SelectionState>,
}

/// The mixed selection as the core edit-selection (M2).
pub fn edit_selection(sel: &SelectionSet) -> EditSelection {
    EditSelection {
        nodes: sel.nodes().to_vec(),
        members: sel.members().to_vec(),
        plates: sel.plates().iter().map(|p| p.0).collect(),
        solids: sel.solids().iter().map(|p| p.0).collect(),
    }
}

fn m2_copy_options(st: &ModelOpState, s: &ProjectSettings) -> CopyOptions {
    CopyOptions {
        properties: st.copy_props,
        boundary: st.copy_boundary,
        loads: st.copy_loads,
        coincident_tol: s
            .units
            .from_display(Quantity::Length, st.coincident_tol)
            .max(0.0),
    }
}

/// Transform + mode for the M2 array / mirror / transform ops
/// (display values converted through the active settings).
fn m2_spec(st: &ModelOpState, s: &ProjectSettings) -> Option<(TransformSpec, TransformMode)> {
    let vec_g = s.vector_from_display(st.vec);
    let point_g = s.point_from_display(st.point);
    let axis_g = s.direction_from_display(st.axis.unit());
    let plane_pt = s.point_from_display(scale3(st.axis.unit(), st.plane_offset));
    let copy_or_move = if st.copy {
        TransformMode::Copy { times: st.times }
    } else {
        TransformMode::Move
    };
    match st.op {
        ModelOp::LinearArray => Some((
            TransformSpec::Translate { delta: vec_g },
            TransformMode::Copy { times: st.times },
        )),
        ModelOp::PolarArray => {
            let step = if st.total_angle && st.times > 0 {
                st.angle_deg / f64::from(st.times)
            } else {
                st.angle_deg
            };
            Some((
                TransformSpec::Rotate {
                    center: point_g,
                    axis: axis_g,
                    angle_deg: step,
                },
                TransformMode::Copy { times: st.times },
            ))
        }
        ModelOp::MirrorSelection => Some((
            TransformSpec::Mirror {
                point: plane_pt,
                normal: axis_g,
            },
            if st.copy {
                TransformMode::Copy { times: 1 }
            } else {
                TransformMode::Move
            },
        )),
        ModelOp::TransformSelection => Some((
            match st.transform_kind {
                1 => TransformSpec::Rotate {
                    center: point_g,
                    axis: axis_g,
                    angle_deg: st.angle_deg,
                },
                2 => TransformSpec::Scale {
                    center: point_g,
                    factors: st.factors,
                },
                _ => TransformSpec::Translate { delta: vec_g },
            },
            copy_or_move,
        )),
        _ => None,
    }
}

/// Dry-run preview text for the operation window (M2): runs the op on
/// a clone and reports the outcome + entity-count change, or the
/// validation error.  Nothing is committed.
pub fn preview_model_op(model: &EditModel, st: &ModelOpState, sel: &SelectionSet) -> String {
    match run_model_op(model, st, sel) {
        Ok(out) => {
            let m = &out.model;
            trf!(
                "Preview: {} (nodes {} → {}, elements {} → {}, plates {} → {})",
                "预览：{}（节点 {} → {}，单元 {} → {}，板 {} → {}）",
                out.message,
                model.nodes().len(),
                m.nodes().len(),
                model.members().len(),
                m.members().len(),
                model.plates().plates.len(),
                m.plates().plates.len()
            )
        }
        Err(e) => trf!("Preview: {e}", "预览：{e}"),
    }
}

/// Ghost-preview segments for the viewport overlay (M2 array /
/// mirror / transform ops; empty otherwise).
pub fn m2_ghost_segments(
    model: &EditModel,
    st: &ModelOpState,
    sel: &SelectionSet,
) -> Vec<(Vec3, Vec3)> {
    let Some((spec, mode)) = m2_spec(st, model.settings()) else {
        return Vec::new();
    };
    model
        .transform_preview_segments(&edit_selection(sel), &spec, mode)
        .unwrap_or_default()
}

/// Run `st.op` on a clone of `model` with the given selection (pure).
pub fn run_model_op(
    model: &EditModel,
    st: &ModelOpState,
    sel: &SelectionSet,
) -> Result<OpOutcome, String> {
    let s = *model.settings();
    let u = s.units;
    let nodes: Vec<NodeId> = sel.nodes().to_vec();
    let elems: Vec<MemberId> = sel.members().to_vec();
    match st.op.needs() {
        Needs::Nodes if nodes.is_empty() => return Err("Select one or more nodes".into()),
        Needs::TwoNodes if nodes.len() != 2 => return Err("Select exactly two nodes".into()),
        Needs::Elements if elems.is_empty() => return Err("Select one or more elements".into()),
        Needs::Selection if sel.is_empty() => {
            return Err("Select nodes, elements, plates or solids first".into());
        }
        _ => {}
    }
    let carries = matches!(
        st.op,
        ModelOp::TranslateNodes
            | ModelOp::TranslateElements
            | ModelOp::RotateNodes
            | ModelOp::RotateElements
    );
    let mode = if st.copy && st.copy_attrs && carries {
        CopyMode::CopyWithAttributes { times: st.times }
    } else if st.copy {
        CopyMode::Copy { times: st.times }
    } else {
        CopyMode::Move
    };
    let vec_g = s.vector_from_display(st.vec);
    let point_g = s.point_from_display(st.point);
    let axis_g = s.direction_from_display(st.axis.unit());
    let plane_pt = s.point_from_display(scale3(st.axis.unit(), st.plane_offset));
    let len = |v: f64| u.from_display(Quantity::Length, v);
    let mut m = model.clone();
    let e = |e: viewport_poc::EditError| e.message();
    let what = if st.copy { "Copied" } else { "Moved" };
    let mut renumbered = false;
    let mut select = Vec::new();
    let message = match st.op {
        ModelOp::CreateNodes => {
            let p0 = s.point_from_display(st.vec);
            let mut ids = vec![m.add_node(p0[0], p0[1], p0[2]).map_err(e)?];
            let step = s.vector_from_display(st.point);
            if st.copy && st.times > 0 {
                if viewport_poc::project::length(step) == 0.0 {
                    return Err("Copy distance is zero".into());
                }
                ids.extend(m.translate_nodes(&ids.clone(), step, mode).map_err(e)?);
            }
            select.extend(ids.iter().map(|n| SelectionState::Node(*n)));
            trf!("Created {} node(s)", "已建立 {} 个节点", ids.len())
        }
        ModelOp::CreateElements => {
            let a = s.point_from_display(st.vec);
            let b = s.point_from_display(st.point);
            let na = m.add_node(a[0], a[1], a[2]).map_err(e)?;
            let nb = m.add_node(b[0], b[1], b[2]).map_err(e)?;
            let mut created = m.merge_nodes(None, 1e-6).map_err(e)?;
            let _ = &mut created;
            let find = |m: &EditModel, p: Vec3| {
                m.nodes()
                    .iter()
                    .find(|n| {
                        viewport_poc::project::length(viewport_poc::project::sub(
                            [n.x, n.y, n.z],
                            p,
                        )) <= 1e-6
                    })
                    .map(|n| n.id)
            };
            let (na, nb) = (find(&m, a).unwrap_or(na), find(&m, b).unwrap_or(nb));
            let id = m.add_member(na, nb).map_err(e)?;
            let mut ids = vec![id];
            if st.divisions > 1 {
                ids = m.divide_members(&[id], st.divisions).map_err(e)?;
            }
            select.extend(ids.iter().map(|x| SelectionState::Member(*x)));
            trf!("Created {} element(s)", "已建立 {} 个单元", ids.len())
        }
        ModelOp::TranslateNodes => {
            let n = m.translate_nodes(&nodes, vec_g, mode).map_err(e)?;
            select.extend(n.iter().map(|x| SelectionState::Node(*x)));
            trf!("{what} {} node(s)", "{what} {} 个节点", nodes.len())
        }
        ModelOp::TranslateElements => {
            let n = m.translate_members(&elems, vec_g, mode).map_err(e)?;
            select.extend(n.iter().map(|x| SelectionState::Member(*x)));
            trf!("{what} {} element(s)", "{what} {} 个单元", elems.len())
        }
        ModelOp::RotateNodes => {
            m.rotate_nodes(&nodes, point_g, axis_g, st.angle_deg, mode)
                .map_err(e)?;
            trf!(
                "Rotated {} node(s) by {}°",
                "已旋转 {} 个节点，角度 {}°",
                nodes.len(),
                st.angle_deg
            )
        }
        ModelOp::RotateElements => {
            m.rotate_members(&elems, point_g, axis_g, st.angle_deg, mode)
                .map_err(e)?;
            trf!(
                "Rotated {} element(s) by {}°",
                "已旋转 {} 个单元，角度 {}°",
                elems.len(),
                st.angle_deg
            )
        }
        ModelOp::MirrorNodes => {
            m.mirror_nodes(&nodes, plane_pt, axis_g, st.copy)
                .map_err(e)?;
            trf!("Mirrored {} node(s)", "已镜像 {} 个节点", nodes.len())
        }
        ModelOp::MirrorElements => {
            m.mirror_members(&elems, plane_pt, axis_g, st.copy)
                .map_err(e)?;
            trf!("Mirrored {} element(s)", "已镜像 {} 个单元", elems.len())
        }
        ModelOp::ScaleNodes => {
            // Scaling is about the centre along the *active* system's axes;
            // only axis-aligned factors are supported in a rotated UCS when
            // all three factors are equal.
            let ucs = s.active_ucs();
            if !ucs.is_global()
                && !(st.factors[0] == st.factors[1] && st.factors[1] == st.factors[2])
            {
                return Err(
                    "Non-uniform scaling in a rotated UCS is not supported; use GCS".into(),
                );
            }
            m.scale_nodes(&nodes, point_g, st.factors).map_err(e)?;
            trf!("Scaled {} node(s)", "已缩放 {} 个节点", nodes.len())
        }
        ModelOp::DivideNodes => {
            let n = m
                .divide_nodes(nodes[0], nodes[1], st.divisions)
                .map_err(e)?;
            trf!(
                "Created {} node(s) between N{} and N{}",
                "已建立 {} 个节点，位于 N{} 与 N{} 之间",
                n.len(),
                nodes[0].0,
                nodes[1].0
            )
        }
        ModelOp::DivideElements => {
            let n = m.divide_members(&elems, st.divisions).map_err(e)?;
            select.extend(n.iter().map(|x| SelectionState::Member(*x)));
            trf!(
                "Divided {} element(s) into {} parts",
                "已将 {} 个单元分割为 {} 段",
                elems.len(),
                st.divisions
            )
        }
        ModelOp::MergeNodes => {
            let scope = if st.merge_all || nodes.is_empty() {
                None
            } else {
                Some(nodes.as_slice())
            };
            let removed = m.merge_nodes(scope, len(st.tolerance)).map_err(e)?;
            if removed.is_empty() {
                return Err("No coincident nodes within the tolerance".into());
            }
            trf!("Merged {} node(s)", "已合并 {} 个节点", removed.len())
        }
        ModelOp::MergeElements => {
            let removed = m
                .merge_members_with_tol(&elems, st.merge_angle_tol)
                .map_err(e)?;
            trf!("Merged {} element(s)", "已合并 {} 个单元", removed.len())
        }
        ModelOp::IntersectElements => {
            let n = m.intersect_members(&elems, len(st.tolerance)).map_err(e)?;
            trf!(
                "Intersected elements: {n} new node(s)",
                "交叉分割单元：新增 {n} 个节点"
            )
        }
        ModelOp::RenumberNodes => {
            m.renumber_nodes(st.order, st.start);
            renumbered = true;
            trf!(
                "Renumbered nodes ({}) from {}",
                "节点已重新编号（{}），起始号 {}",
                viewport_poc::i18n::trs(st.order.label()),
                st.start
            )
        }
        ModelOp::RenumberElements => {
            m.renumber_members(st.order, st.start);
            renumbered = true;
            trf!(
                "Renumbered elements ({}) from {}",
                "单元已重新编号（{}），起始号 {}",
                viewport_poc::i18n::trs(st.order.label()),
                st.start
            )
        }
        ModelOp::CompactNodes => {
            m.compact_node_ids(st.start);
            renumbered = true;
            trf!(
                "Compacted node numbers from {}",
                "节点已紧凑编号，起始号 {}",
                st.start
            )
        }
        ModelOp::CompactElements => {
            m.compact_member_ids(st.start);
            renumbered = true;
            trf!(
                "Compacted element numbers from {}",
                "单元已紧凑编号，起始号 {}",
                st.start
            )
        }
        ModelOp::RemoveDuplicates => {
            let r = m.remove_duplicate_members();
            if r.is_empty() {
                return Err("No duplicate elements found".into());
            }
            trf!(
                "Removed {} duplicate element(s)",
                "已删除 {} 个重复单元",
                r.len()
            )
        }
        ModelOp::ChangeElementParams => {
            let change = ElementParamChange {
                reverse: st.reverse,
                ref_vec: st.set_ref_vec.then(|| s.direction_from_display(st.ref_vec)),
                beta: st.set_beta.then_some(st.beta),
                density: st.set_density.then_some(st.density),
                releases: st.set_releases.then_some(st.releases),
                section_from: st.section_from.map(MemberId),
            };
            if !change.reverse
                && change.ref_vec.is_none()
                && change.beta.is_none()
                && change.density.is_none()
                && change.releases.is_none()
                && change.section_from.is_none()
            {
                return Err("Choose at least one parameter to change".into());
            }
            m.change_member_params(&elems, &change).map_err(e)?;
            trf!(
                "Changed parameters of {} element(s)",
                "已修改 {} 个单元的参数",
                elems.len()
            )
        }
        ModelOp::LinearArray
        | ModelOp::PolarArray
        | ModelOp::MirrorSelection
        | ModelOp::TransformSelection => {
            let (spec, tmode) = m2_spec(st, &s).unwrap();
            let out = m
                .transform_selection(&edit_selection(sel), &spec, tmode, m2_copy_options(st, &s))
                .map_err(e)?;
            select.extend(out.nodes.iter().map(|x| SelectionState::Node(*x)));
            select.extend(out.members.iter().map(|x| SelectionState::Member(*x)));
            select.extend(
                out.plates
                    .iter()
                    .map(|x| SelectionState::Plate(viewport_poc::selection::PlateId(*x))),
            );
            select.extend(
                out.solids
                    .iter()
                    .map(|x| SelectionState::Solid(viewport_poc::selection::SolidId(*x))),
            );
            match tmode {
                TransformMode::Move => trf!(
                    "{}: moved {} entit(ies)",
                    "{}：已移动 {} 个实体",
                    trs(st.op.label()),
                    sel.len()
                ),
                TransformMode::Copy { .. } => trf!(
                    "{}: created {} node(s), {} element(s), {} plate(s), {} solid(s); {} duplicate(s) skipped",
                    "{}：新建 {} 个节点、{} 个单元、{} 个板、{} 个实体；跳过 {} 个重复",
                    trs(st.op.label()),
                    out.nodes.len(),
                    out.members.len(),
                    out.plates.len(),
                    out.solids.len(),
                    out.skipped_duplicates
                ),
            }
        }
        ModelOp::SplitElementAt => {
            let mut pieces = Vec::new();
            if st.split_by_distance {
                let d = len(st.split_distance);
                for &id in &elems {
                    let l = m.member_length(id).unwrap_or(0.0);
                    if l <= 0.0 || d <= 0.0 || d >= l {
                        return Err(trf!(
                            "split distance must be inside element M{} (length {})",
                            "分割距离必须位于单元 M{} 内部（长度 {}）",
                            id.0,
                            fmt_num(l)
                        ));
                    }
                    pieces.extend(m.split_members_at_ratio(&[id], d / l).map_err(e)?);
                }
            } else {
                pieces = m
                    .split_members_at_ratio(&elems, st.split_ratio)
                    .map_err(e)?;
            }
            select.extend(pieces.iter().map(|x| SelectionState::Member(*x)));
            trf!(
                "Split {} element(s) into {} piece(s)",
                "已将 {} 个单元分割为 {} 段",
                elems.len(),
                pieces.len()
            )
        }
        ModelOp::ExtendTrimElement => {
            let end = if st.extend_end_j {
                MemberEnd::J
            } else {
                MemberEnd::I
            };
            let target = match st.extend_mode {
                1 => ExtendTarget::Plane {
                    point: plane_pt,
                    normal: axis_g,
                },
                2 => ExtendTarget::Point(point_g),
                3 => ExtendTarget::Element(MemberId(st.extend_element)),
                _ => ExtendTarget::Distance(len(st.extend_distance)),
            };
            for &id in &elems {
                m.extend_trim_member(id, end, target).map_err(e)?;
            }
            trf!(
                "Extended / trimmed {} element(s)",
                "已延伸/修剪 {} 个单元",
                elems.len()
            )
        }
    };
    if m.revision() == model.revision() {
        return Err("Nothing changed".into());
    }
    Ok(OpOutcome {
        model: m,
        label: st.op.label().to_string(),
        message,
        renumbered,
        select,
    })
}

fn scale3(v: Vec3, s: f64) -> Vec3 {
    [v[0] * s, v[1] * s, v[2] * s]
}

// ── Table editing (pure) ────────────────────────────────────────────────

/// Parse a number typed in a table cell.
fn parse_cell(text: &str) -> Result<f64, String> {
    let t = text.trim();
    t.parse::<f64>()
        .ok()
        .filter(|v| v.is_finite())
        .ok_or_else(|| trf!("'{t}' is not a number", "'{t}' 不是数字"))
}

/// Edit coordinate column `axis` (0..3, display units / active system) of
/// node `id`.  Returns the new model, or `None` when unchanged.
pub fn apply_node_cell(
    model: &EditModel,
    id: NodeId,
    axis: usize,
    text: &str,
) -> Result<Option<EditModel>, String> {
    let s = model.settings();
    let n = model
        .node(id)
        .ok_or_else(|| trf!("Node {} not found", "未找到节点 {}", id.0))?;
    let mut d = s.coord_to_display([n.x, n.y, n.z]);
    let v = parse_cell(text)?;
    if (d[axis] - v).abs() <= 1e-12 * v.abs().max(1.0) {
        return Ok(None);
    }
    d[axis] = v;
    let p = s.coord_from_display(d);
    let mut m = model.clone();
    m.update_node(id, p[0], p[1], p[2])
        .map_err(|e| e.message())?;
    // A node move must not collapse an element.
    for mem in m.members() {
        if (mem.node_i == id || mem.node_j == id) && m.member_length(mem.id).unwrap_or(0.0) < 1e-12
        {
            return Err(trf!(
                "Element {} would have zero length",
                "单元 {} 长度将为零",
                mem.id.0
            ));
        }
    }
    Ok((m.revision() != model.revision()).then_some(m))
}

/// Edit element column `col` (0 = Node i, 1 = Node j) of element `id`.
pub fn apply_element_cell(
    model: &EditModel,
    id: MemberId,
    col: usize,
    text: &str,
) -> Result<Option<EditModel>, String> {
    let mem = model
        .member(id)
        .ok_or_else(|| trf!("Element {} not found", "未找到单元 {}", id.0))?;
    let n: u32 = text
        .trim()
        .parse()
        .map_err(|_| trf!("'{}' is not a node number", "'{}' 不是节点号", text.trim()))?;
    let (mut i, mut j) = (mem.node_i, mem.node_j);
    if col == 0 {
        i = NodeId(n);
    } else {
        j = NodeId(n);
    }
    if (i, j) == (mem.node_i, mem.node_j) {
        return Ok(None);
    }
    let mut m = model.clone();
    m.set_member_nodes(id, i, j).map_err(|e| e.message())?;
    Ok(Some(m))
}

/// Add a node from display coordinates.
pub fn table_add_node(
    model: &EditModel,
    texts: &[String; 3],
) -> Result<(EditModel, NodeId), String> {
    let mut d = [0.0; 3];
    for (k, t) in texts.iter().enumerate() {
        d[k] = if t.trim().is_empty() {
            0.0
        } else {
            parse_cell(t)?
        };
    }
    let p = model.settings().coord_from_display(d);
    let mut m = model.clone();
    let id = m.add_node(p[0], p[1], p[2]).map_err(|e| e.message())?;
    Ok((m, id))
}

/// Add an element between two node numbers.
pub fn table_add_element(
    model: &EditModel,
    texts: &[String; 3],
) -> Result<(EditModel, MemberId), String> {
    let parse = |t: &str| {
        t.trim()
            .parse::<u32>()
            .map(NodeId)
            .map_err(|_| trf!("'{}' is not a node number", "'{}' 不是节点号", t.trim()))
    };
    let (i, j) = (parse(&texts[0])?, parse(&texts[1])?);
    let mut m = model.clone();
    let id = m.add_member(i, j).map_err(|e| e.message())?;
    Ok((m, id))
}

// ── Query ───────────────────────────────────────────────────────────────

/// Civil NX *Query Nodes / Elements*: a text report for the selection.
pub fn query_text(model: &EditModel, sel: &SelectionSet) -> String {
    let s = model.settings();
    let u = s.units;
    let lu = u.label(Quantity::Length);
    let mut out = String::new();
    let f = |v: f64, q: Quantity| fmt_num(u.to_display(q, v));
    for &n in sel.nodes() {
        let Some(node) = model.node(n) else { continue };
        let d = s.coord_to_display([node.x, node.y, node.z]);
        out.push_str(&trf!(
            "Node {}  ({}) [{}]: {}, {}, {}\n",
            "节点 {}  （{}）[{}]：{}, {}, {}\n",
            n.0,
            viewport_poc::i18n::trs(s.coord_mode.label()),
            lu,
            fmt_num(d[0]),
            fmt_num(d[1]),
            fmt_num(d[2])
        ));
        let conn: Vec<String> = model
            .members()
            .iter()
            .filter(|m| m.node_i == n || m.node_j == n)
            .map(|m| m.id.0.to_string())
            .collect();
        out.push_str(&trf!(
            "  Connected elements: {}\n",
            "  连接单元：{}\n",
            if conn.is_empty() {
                "-".into()
            } else {
                conn.join(", ")
            }
        ));
        if let Some(sp) = model.support(n) {
            out.push_str(&trf!(
                "  Support: {}\n",
                "  支承：{}\n",
                viewport_poc::i18n::trs(sp.label())
            ));
        }
        for (ln, l, c) in model.nodal_loads_all() {
            if *ln == n {
                out.push_str(&trf!(
                    "  Nodal load [{}] ({}, {}): F = ({}, {}, {})  M = ({}, {}, {})\n",
                    "  节点荷载 [{}]（{}, {}）：F = ({}, {}, {})  M = ({}, {}, {})\n",
                    model.load_case(*c).map(|c| c.name.as_str()).unwrap_or("?"),
                    u.label(Quantity::Force),
                    u.label(Quantity::Moment),
                    f(l.fx, Quantity::Force),
                    f(l.fy, Quantity::Force),
                    f(l.fz, Quantity::Force),
                    f(l.mx, Quantity::Moment),
                    f(l.my, Quantity::Moment),
                    f(l.mz, Quantity::Moment),
                ));
            }
        }
    }
    for &e in sel.members() {
        let Some(m) = model.member(e) else { continue };
        out.push_str(&trf!(
            "Element {}  BEAM  nodes {} → {}  L = {} {}\n",
            "单元 {}  BEAM  节点 {} → {}  L = {} {}\n",
            e.0,
            m.node_i.0,
            m.node_j.0,
            f(model.member_length(e).unwrap_or(0.0), Quantity::Length),
            lu
        ));
        let sec = &m.section;
        out.push_str(&trf!(
            "  E = {} {}  A = {} {}  Iy = {}  Iz = {}  J = {} {}  ρ = {} kg/m³\n",
            "  E = {} {}  A = {} {}  Iy = {}  Iz = {}  J = {} {}  ρ = {} kg/m³\n",
            f(sec.E(), Quantity::Stress),
            u.label(Quantity::Stress),
            f(sec.area(), Quantity::Area),
            u.label(Quantity::Area),
            f(sec.iy(), Quantity::Inertia),
            f(sec.iz(), Quantity::Inertia),
            f(sec.j(), Quantity::Inertia),
            u.label(Quantity::Inertia),
            fmt_num(m.density)
        ));
        out.push_str(&trf!(
            "  β = {}°  Ref vector (GCS): ({}, {}, {})  Releases: {}\n",
            "  β = {}°  参考向量（GCS）：({}, {}, {})  约束释放：{}\n",
            model
                .member_beta(e)
                .map(fmt_num)
                .unwrap_or_else(|| "-".into()),
            fmt_num(m.ref_vec[0]),
            fmt_num(m.ref_vec[1]),
            fmt_num(m.ref_vec[2]),
            EditModel::release_label(m.releases).unwrap_or("-")
        ));
        for (lm, l, _) in model.member_uniform_loads_all() {
            if *lm == e {
                out.push_str(&trf!(
                    "  Uniform load ({}): q = ({}, {}, {})\n",
                    "  均布荷载（{}）：q = ({}, {}, {})\n",
                    u.label(Quantity::ForcePerLength),
                    f(l.qx, Quantity::ForcePerLength),
                    f(l.qy, Quantity::ForcePerLength),
                    f(l.qz, Quantity::ForcePerLength)
                ));
            }
        }
        for (lm, l, _) in model.member_point_loads_all() {
            if *lm == e {
                out.push_str(&trf!(
                    "  Point load at x/L = {} ({}): P = ({}, {}, {})\n",
                    "  集中荷载 x/L = {}（{}）：P = ({}, {}, {})\n",
                    fmt_num(l.xi),
                    u.label(Quantity::Force),
                    f(l.fx, Quantity::Force),
                    f(l.fy, Quantity::Force),
                    f(l.fz, Quantity::Force)
                ));
            }
        }
    }
    if out.is_empty() {
        out.push_str("Select nodes or elements to query.");
    }
    out
}

/// Heading of every nodal-load input.  Nodal loads are always in global
/// (GCS) directions — the Civil NX default — and in UCS mode this is said
/// explicitly so the user does not assume UCS components.
pub(crate) fn nodal_load_heading(app: &ViewportApp, ui: &mut egui::Ui) {
    ui.label(trs(nodal_load_heading_text(
        app.display_settings().coord_mode,
    )));
}

/// Text of [`nodal_load_heading`].
pub(crate) fn nodal_load_heading_text(mode: CoordMode) -> &'static str {
    match mode {
        CoordMode::Gcs => "Nodal load (GCS X/Y/Z):",
        CoordMode::Ucs => "Nodal load (GCS X/Y/Z \u{2014} not UCS):",
    }
}

/// Number format shared with the tables.
pub(crate) fn fmt_num(v: f64) -> String {
    if v == 0.0 {
        return "0".into();
    }
    let a = v.abs();
    if (1e-3..1e6).contains(&a) {
        let s = format!("{v:.4}");
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    } else {
        format!("{v:.4e}")
    }
}

/// A [`egui::DragValue`] over an SI value that shows / accepts it in the
/// current display unit of `q` (with a unit suffix).
pub fn unit_drag<'a>(value: &'a mut f64, units: UnitSystem, q: Quantity) -> egui::DragValue<'a> {
    let f = units.factor(q);
    let suffix = units.label(q);
    egui::DragValue::new(value)
        .custom_formatter(move |v, _| fmt_num(v / f))
        .custom_parser(move |s| s.trim().parse::<f64>().ok().map(|x| x * f))
        .suffix(if suffix.is_empty() {
            String::new()
        } else {
            format!(" {suffix}")
        })
}

// ── App state ───────────────────────────────────────────────────────────

/// Draft of the UCS dialog (display units, GCS coordinates).
#[derive(Debug, Clone)]
pub struct UcsDraft {
    pub three_points: bool,
    pub origin: Vec3,
    pub angle_deg: f64,
    pub on_x: Vec3,
    pub in_xy: Vec3,
    pub activate: bool,
}

/// A table cell being edited.
#[derive(Debug, Clone, PartialEq)]
pub struct CellEdit {
    pub row: u32,
    pub col: usize,
    pub text: String,
    pub focus: bool,
}

/// UI state of the P2 windows (in-memory only).
#[derive(Debug, Clone, Default)]
pub struct P2State {
    pub unit_dialog: Option<UnitSystem>,
    pub ucs_dialog: Option<UcsDraft>,
    pub op_window: Option<ModelOpState>,
    pub query_open: bool,
    pub cell: Option<CellEdit>,
    pub new_row: [String; 3],
    /// M2 preview cache: (state+selection+revision key, text).
    pub preview_cache: Option<(String, String)>,
}

impl ViewportApp {
    fn settings_now(&self) -> ProjectSettings {
        self.project
            .model
            .as_ref()
            .map(|m| *m.settings())
            .unwrap_or_default()
    }

    /// Replace the project display settings as one undo step.
    pub(crate) fn apply_settings(&mut self, s: ProjectSettings, label: &str) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        };
        if *model.settings() == s {
            return;
        }
        let mut m = model.clone();
        m.set_settings(s);
        self.commit_edit(m, label.to_string());
        self.messages.push(AppMessage::info(label.to_string()));
    }

    pub(crate) fn open_unit_dialog(&mut self) {
        self.p2.unit_dialog = Some(self.settings_now().units);
    }

    pub(crate) fn open_ucs_dialog(&mut self) {
        let s = self.settings_now();
        let u = s.units;
        let l = |v: Vec3| v.map(|c| u.to_display(Quantity::Length, c));
        self.p2.ucs_dialog = Some(UcsDraft {
            three_points: false,
            origin: l(s.ucs.origin),
            angle_deg: s.ucs.plan_angle_deg(),
            on_x: l(viewport_poc::project::add(s.ucs.origin, s.ucs.x_axis)),
            in_xy: l(viewport_poc::project::add(s.ucs.origin, s.ucs.y_axis)),
            activate: true,
        });
    }

    pub(crate) fn toggle_coord_system(&mut self) {
        let mut s = self.settings_now();
        s.coord_mode = match s.coord_mode {
            CoordMode::Gcs => CoordMode::Ucs,
            CoordMode::Ucs => CoordMode::Gcs,
        };
        let label = trf!(
            "Coordinate system: {}",
            "坐标系：{}",
            viewport_poc::i18n::trs(s.coord_mode.label())
        );
        self.apply_settings(s, &label);
    }

    pub(crate) fn open_model_op(&mut self, op: ModelOp) {
        let mut st = self.p2.op_window.take().unwrap_or_default();
        st.op = op;
        self.p2.op_window = Some(st);
    }

    /// Apply the operation window's current op to the selection.
    pub(crate) fn apply_model_op(&mut self) {
        let Some(st) = self.p2.op_window.clone() else {
            return;
        };
        let Some(model) = self.project.model.as_ref() else {
            self.messages.push(AppMessage::error(tr("No model loaded")));
            return;
        };
        match run_model_op(model, &st, &self.selected) {
            Ok(out) => {
                self.commit_edit(out.model, out.label);
                if out.renumbered {
                    self.selected.clear();
                } else if !out.select.is_empty() {
                    self.selected.clear();
                    self.selected.extend_states(out.select);
                }
                self.validate_selection();
                self.messages.push(AppMessage::info(out.message));
            }
            Err(e) => self
                .messages
                .push(AppMessage::error(format!("{}: {e}", st.op.label()))),
        }
    }

    /// Commit a table edit (one undo step) or report the validation error.
    fn commit_table(&mut self, r: Result<Option<EditModel>, String>, label: String) {
        match r {
            Ok(Some(m)) => {
                self.commit_edit(m, label.clone());
                self.messages.push(AppMessage::info(label));
            }
            Ok(None) => {}
            Err(e) => self
                .messages
                .push(AppMessage::error(trf!("Table: {e}", "表格：{e}"))),
        }
    }
}

// ── Status bar ──────────────────────────────────────────────────────────

/// Live Civil NX status-bar unit / coordinate-system controls.
pub fn status_units(app: &mut ViewportApp, ui: &mut egui::Ui) {
    if app.project.model.is_none() {
        let weak = ui.visuals().weak_text_color();
        ui.label(theme::body(tr("GCS")).color(weak));
        ui.label(theme::body("m").color(weak));
        ui.label(theme::body("N").color(weak));
        return;
    }
    let s = app.settings_now();
    // Right-to-left layout: rightmost first.
    let mut next = s;
    let cs = ui
        .selectable_label(s.coord_mode == CoordMode::Ucs, trs(s.coord_mode.label()))
        .on_hover_text(tr(
            "Coordinate system for display / input — click to switch GCS ⇄ UCS",
        ));
    if cs.clicked() {
        next.coord_mode = match s.coord_mode {
            CoordMode::Gcs => CoordMode::Ucs,
            CoordMode::Ucs => CoordMode::Gcs,
        };
    }
    egui::ComboBox::from_id_salt("nx_status_length")
        .width(46.0)
        .selected_text(trs(s.units.length.symbol()))
        .show_ui(ui, |ui| {
            for l in LengthUnit::ALL {
                ui.selectable_value(&mut next.units.length, l, trs(l.symbol()));
            }
        })
        .response
        .on_hover_text(tr("Length unit"));
    egui::ComboBox::from_id_salt("nx_status_force")
        .width(46.0)
        .selected_text(trs(s.units.force.symbol()))
        .show_ui(ui, |ui| {
            for f in ForceUnit::ALL {
                ui.selectable_value(&mut next.units.force, f, trs(f.symbol()));
            }
        })
        .response
        .on_hover_text(tr("Force unit"));
    if next != s {
        let label = if next.coord_mode != s.coord_mode {
            trf!(
                "Coordinate system: {}",
                "坐标系：{}",
                viewport_poc::i18n::trs(next.coord_mode.label())
            )
        } else {
            trf!("Unit system: {}", "单位体系：{}", next.units.summary())
        };
        app.apply_settings(next, &label);
    }
}

// ── Windows ─────────────────────────────────────────────────────────────

/// Draw every open P2 window.
pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    unit_dialog(app, ctx);
    ucs_dialog(app, ctx);
    op_window(app, ctx);
    query_window(app, ctx);
}

fn unit_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut draft) = app.p2.unit_dialog else {
        return;
    };
    let mut open = true;
    let mut ok = false;
    let mut cancel = false;
    egui::Window::new(tr("Unit System"))
        .id(egui::Id::unique("nx_unit_dialog"))
        .collapsible(false)
        .resizable(false)
        .dockable(ctx, egui::Id::unique("nx_unit_dialog"), tr("Unit System"))
        .open(&mut open)
        .anchor(egui::Align2::CENTER_CENTER, egui::vec2(0.0, 0.0))
        .show_scrolled(ctx, |ui| {
            egui::Grid::new("nx_unit_grid")
                .num_columns(2)
                .spacing([16.0, 6.0])
                .show(ui, |ui| {
                    ui.label(tr("Length"));
                    unit_radio(ui, &mut draft.length, &LengthUnit::ALL, |u| u.symbol());
                    ui.end_row();
                    ui.label(tr("Force (Mass)"));
                    unit_radio(ui, &mut draft.force, &ForceUnit::ALL, |u| u.symbol());
                    ui.end_row();
                    ui.label(tr("Heat"));
                    unit_radio(ui, &mut draft.heat, &HeatUnit::ALL, |u| u.symbol());
                    ui.end_row();
                    ui.label(tr("Temperature"));
                    unit_radio(ui, &mut draft.temperature, &TemperatureUnit::ALL, |u| {
                        u.symbol()
                    });
                    ui.end_row();
                });
            ui.separator();
            ui.label(
                theme::small(trf!(
                    "Moment {}  ·  Distributed {}  ·  Stress {}  ·  Density kg/m³ (fixed)",
                    "弯矩 {}  ·  分布荷载 {}  ·  应力 {}  ·  密度 kg/m³（固定）",
                    draft.label(Quantity::Moment),
                    draft.label(Quantity::ForcePerLength),
                    draft.label(Quantity::Stress)
                ))
                .color(ui.visuals().weak_text_color()),
            );
            ui.label(
                theme::small(tr(
                    "The model is stored in SI; units change display and input only.",
                ))
                .color(ui.visuals().weak_text_color()),
            );
            ui.horizontal_wrapped(|ui| {
                if ui.button(tr("OK")).clicked() {
                    ok = true;
                }
                if ui.button(tr("Cancel")).clicked() {
                    cancel = true;
                }
                if ui.button(tr("SI (N, m)")).clicked() {
                    draft = UnitSystem::SI;
                }
            });
        });
    if ok {
        let mut s = app.settings_now();
        s.units = draft;
        app.apply_settings(s, &trf!("Unit system: {}", "单位体系：{}", draft.summary()));
    }
    app.p2.unit_dialog = if ok || cancel || !open {
        None
    } else {
        Some(draft)
    };
}

fn unit_radio<T: Copy + PartialEq>(
    ui: &mut egui::Ui,
    value: &mut T,
    all: &[T],
    sym: impl Fn(T) -> &'static str,
) {
    // One line, no wrapping: a wrapping cell inside the Grid overlapped the
    // next row ("kips" over the Heat row; polish-round dialog sweep).
    ui.horizontal(|ui| {
        for &u in all {
            ui.radio_value(value, u, trs(sym(u)));
        }
    });
}

fn vec_row(ui: &mut egui::Ui, label: &str, v: &mut Vec3) {
    vec_row_pick(ui, label, v, None);
}

/// [`vec_row`] with an optional viewport “Pick” button (snap & views
/// round): the picked, snapped point is written into `v`.
fn vec_row_pick(
    ui: &mut egui::Ui,
    label: &str,
    v: &mut Vec3,
    pick: Option<super::snapview::PickTarget>,
) {
    ui.label(trs(label));
    ui.horizontal_wrapped(|ui| {
        for c in v.iter_mut() {
            ui.add(egui::DragValue::new(c).speed(0.1).max_decimals(6));
        }
        if let Some(t) = pick {
            super::snapview::pick_button(ui, t);
        }
    });
    ui.end_row();
}

fn ucs_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    use super::snapview::PickTarget as Pk;
    let Some(mut d) = app.p2.ucs_dialog.clone() else {
        return;
    };
    let units = app.settings_now().units;
    let lu = units.label(Quantity::Length);
    let mut open = true;
    let (mut ok, mut cancel, mut reset) = (false, false, false);
    egui::Window::new(tr("Define UCS"))
        .id(egui::Id::unique("nx_ucs_dialog"))
        .collapsible(false)
        .resizable(false)
        .dockable(ctx, egui::Id::unique("nx_ucs_dialog"), tr("Define UCS"))
        .open(&mut open)
        .anchor(egui::Align2::CENTER_CENTER, egui::vec2(0.0, 0.0))
        .show_scrolled(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.radio_value(&mut d.three_points, false, tr("X-Y plane: origin + angle"));
                ui.radio_value(&mut d.three_points, true, tr("Three points"));
            });
            ui.label(
                theme::small(trf!("Points in GCS ({lu})", "GCS 中的点（{lu}）"))
                    .color(ui.visuals().weak_text_color()),
            );
            egui::Grid::new("nx_ucs_grid")
                .num_columns(2)
                .spacing([12.0, 6.0])
                .show(ui, |ui| {
                    vec_row_pick(ui, "Origin", &mut d.origin, Some(Pk::UcsOrigin));
                    if d.three_points {
                        vec_row_pick(ui, "Point on +x", &mut d.on_x, Some(Pk::UcsOnX));
                        vec_row_pick(
                            ui,
                            "Point in x-y (+y side)",
                            &mut d.in_xy,
                            Some(Pk::UcsInXy),
                        );
                    } else {
                        ui.label(tr("Angle about Z (°)"));
                        ui.add(egui::DragValue::new(&mut d.angle_deg).speed(1.0));
                        ui.end_row();
                    }
                });
            ui.checkbox(&mut d.activate, tr("Switch display / input to UCS"));
            ui.horizontal_wrapped(|ui| {
                ok = ui.button(tr("OK")).clicked();
                cancel = ui.button(tr("Cancel")).clicked();
                reset = ui.button(tr("Reset to GCS")).clicked();
            });
        });
    let si = |v: Vec3| v.map(|c| units.from_display(Quantity::Length, c));
    if ok {
        let ucs = if d.three_points {
            Ucs::from_three_points(si(d.origin), si(d.on_x), si(d.in_xy))
        } else {
            Ucs::from_origin_angle(si(d.origin), d.angle_deg)
        };
        match ucs {
            Ok(ucs) => {
                let mut s = app.settings_now();
                s.ucs = ucs;
                if d.activate {
                    s.coord_mode = CoordMode::Ucs;
                }
                app.apply_settings(s, "Define UCS");
            }
            Err(e) => {
                app.messages
                    .push(AppMessage::error(trf!("Define UCS: {e}", "定义 UCS：{e}")));
                ok = false;
            }
        }
    }
    if reset {
        let mut s = app.settings_now();
        s.ucs = Ucs::GLOBAL;
        s.coord_mode = CoordMode::Gcs;
        app.apply_settings(s, "Reset UCS to GCS");
    }
    app.p2.ucs_dialog = if ok || cancel || reset || !open {
        None
    } else {
        Some(d)
    };
}

fn op_window(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut st) = app.p2.op_window.clone() else {
        return;
    };
    let s = app.settings_now();
    let lu = s.units.label(Quantity::Length);
    let cs = s.coord_mode.label();
    let mut open = true;
    let mut apply = false;
    let mut close = false;
    let sel_txt = trf!(
        "Selection: {} node(s), {} element(s), {} plate(s), {} solid(s)",
        "选择：{} 个节点，{} 个单元，{} 个板，{} 个实体",
        app.selected.node_count(),
        app.selected.member_count(),
        app.selected.plate_count(),
        app.selected.solid_count()
    );
    // M2 dry-run preview (cached by state + selection + revision so a
    // large model is not cloned every frame).
    let preview = if st.op.is_m2() {
        app.project.model.as_ref().map(|model| {
            let key = format!(
                "{st:?}|{:?}|{:?}|{:?}|{:?}|{}",
                app.selected.nodes(),
                app.selected.members(),
                app.selected.plates(),
                app.selected.solids(),
                model.revision()
            );
            if app.p2.preview_cache.as_ref().map(|(k, _)| k) != Some(&key) {
                let text = preview_model_op(model, &st, &app.selected);
                app.p2.preview_cache = Some((key, text));
            }
            app.p2.preview_cache.as_ref().unwrap().1.clone()
        })
    } else {
        None
    };
    egui::Window::new(tr("Node / Element"))
        .id(egui::Id::unique("nx_op_window"))
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(260.0, 140.0))
        .dockable(ctx, egui::Id::unique("nx_op_window"), tr("Node / Element"))
        .open(&mut open)
        .show_scrolled(ctx, |ui| {
            egui::ComboBox::from_id_salt("nx_op_kind")
                .width(240.0)
                .selected_text(trs(st.op.label()))
                .show_ui(ui, |ui| {
                    for op in ModelOp::ALL {
                        ui.selectable_value(&mut st.op, op, trs(op.label()));
                    }
                });
            ui.label(
                theme::small(format!("{sel_txt}  ·  {cs}, {lu}"))
                    .color(ui.visuals().weak_text_color()),
            );
            ui.separator();
            if st.op.copyable() {
                ui.horizontal_wrapped(|ui| {
                    if st.op == ModelOp::MirrorSelection {
                        ui.radio_value(&mut st.copy, true, tr("Keep original (copy)"));
                        ui.radio_value(&mut st.copy, false, tr("Delete original (move)"));
                    } else {
                        ui.radio_value(&mut st.copy, false, tr("Move"));
                        ui.radio_value(&mut st.copy, true, tr("Copy"));
                    }
                    if st.copy
                        && !matches!(
                            st.op,
                            ModelOp::MirrorNodes
                                | ModelOp::MirrorElements
                                | ModelOp::MirrorSelection
                        )
                    {
                        ui.label(tr("Number of times"));
                        ui.add(egui::DragValue::new(&mut st.times).range(1..=1000));
                    }
                });
            }
            if matches!(st.op, ModelOp::LinearArray | ModelOp::PolarArray) {
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Number of copies"));
                    ui.add(egui::DragValue::new(&mut st.times).range(1..=1000));
                });
            }
            egui::Grid::new("nx_op_grid")
                .num_columns(2)
                .spacing([12.0, 6.0])
                .show(ui, |ui| {
                    op_params(ui, &mut st, &lu);
                });
            if let Some(text) = &preview {
                ui.add_space(4.0);
                ui.label(theme::small(text.clone()).color(ui.visuals().weak_text_color()));
            }
            ui.add_space(4.0);
            ui.horizontal_wrapped(|ui| {
                apply = ui.button(tr("Apply")).clicked();
                close = ui.button(tr("Close")).clicked();
                if st.op.is_m2() && ui.button(tr("Reset defaults")).clicked() {
                    let op = st.op;
                    st = ModelOpState {
                        op,
                        ..Default::default()
                    };
                }
            });
        });
    app.p2.op_window = if open && !close { Some(st) } else { None };
    if apply {
        app.apply_model_op();
    }
}

fn op_params(ui: &mut egui::Ui, st: &mut ModelOpState, lu: &str) {
    use super::snapview::PickTarget as Pk;
    match st.op {
        ModelOp::CreateNodes => {
            vec_row_pick(
                ui,
                &trf!("Coordinates ({lu})", "坐标（{lu}）"),
                &mut st.vec,
                Some(Pk::OpVec),
            );
            ui.label(tr("Copies"));
            ui.horizontal_wrapped(|ui| {
                ui.checkbox(&mut st.copy, "");
                ui.add_enabled(st.copy, egui::DragValue::new(&mut st.times).range(1..=1000));
            });
            ui.end_row();
            if st.copy {
                vec_row(
                    ui,
                    &trf!("Distance dx, dy, dz ({lu})", "间距 dx, dy, dz（{lu}）"),
                    &mut st.point,
                );
            }
        }
        ModelOp::CreateElements => {
            vec_row_pick(
                ui,
                &trf!("Node i point ({lu})", "节点 i 坐标（{lu}）"),
                &mut st.vec,
                Some(Pk::OpVecThenPoint),
            );
            vec_row_pick(
                ui,
                &trf!("Node j point ({lu})", "节点 j 坐标（{lu}）"),
                &mut st.point,
                Some(Pk::OpPoint),
            );
            ui.label(tr("Divisions"));
            ui.add(egui::DragValue::new(&mut st.divisions).range(1..=1000));
            ui.end_row();
        }
        ModelOp::TranslateNodes | ModelOp::TranslateElements => {
            vec_row(
                ui,
                &trf!("dx, dy, dz ({lu})", "dx, dy, dz（{lu}）"),
                &mut st.vec,
            );
            copy_attrs_row(ui, st);
        }
        ModelOp::RotateNodes | ModelOp::RotateElements => {
            vec_row_pick(
                ui,
                &trf!("Axis point ({lu})", "轴上一点（{lu}）"),
                &mut st.point,
                Some(Pk::OpPoint),
            );
            axis_row(ui, "Axis", &mut st.axis, false);
            ui.label(tr("Angle (°)"));
            ui.add(egui::DragValue::new(&mut st.angle_deg).speed(1.0));
            ui.end_row();
            copy_attrs_row(ui, st);
        }
        ModelOp::MirrorNodes | ModelOp::MirrorElements => {
            axis_row(ui, "Plane", &mut st.axis, true);
            ui.label(trf!("Plane offset ({lu})", "平面偏移（{lu}）"));
            ui.add(egui::DragValue::new(&mut st.plane_offset).speed(0.1));
            ui.end_row();
        }
        ModelOp::ScaleNodes => {
            vec_row_pick(
                ui,
                &trf!("Centre ({lu})", "中心（{lu}）"),
                &mut st.point,
                Some(Pk::OpPoint),
            );
            vec_row(ui, "Factors x, y, z", &mut st.factors);
        }
        ModelOp::DivideNodes | ModelOp::DivideElements => {
            ui.label(tr("Number of divisions"));
            ui.add(egui::DragValue::new(&mut st.divisions).range(2..=1000));
            ui.end_row();
        }
        ModelOp::MergeNodes => {
            ui.label(trf!("Tolerance ({lu})", "容许误差（{lu}）"));
            ui.add(
                egui::DragValue::new(&mut st.tolerance)
                    .speed(0.001)
                    .range(0.0..=1e6),
            );
            ui.end_row();
            ui.label(tr("Scope"));
            ui.horizontal_wrapped(|ui| {
                ui.radio_value(&mut st.merge_all, true, tr("All nodes"));
                ui.radio_value(&mut st.merge_all, false, tr("Selected nodes"));
            });
            ui.end_row();
        }
        ModelOp::IntersectElements => {
            ui.label(trf!("Tolerance ({lu})", "容许误差（{lu}）"));
            ui.add(
                egui::DragValue::new(&mut st.tolerance)
                    .speed(0.001)
                    .range(0.0..=1e6),
            );
            ui.end_row();
        }
        ModelOp::RenumberNodes | ModelOp::RenumberElements => {
            ui.label(tr("Sort order"));
            egui::ComboBox::from_id_salt("nx_op_order")
                .selected_text(trs(st.order.label()))
                .show_ui(ui, |ui| {
                    for o in NumberingOrder::ALL {
                        ui.selectable_value(&mut st.order, o, trs(o.label()));
                    }
                });
            ui.end_row();
            start_row(ui, &mut st.start);
        }
        ModelOp::CompactNodes | ModelOp::CompactElements => start_row(ui, &mut st.start),
        ModelOp::MergeElements => {
            ui.label(tr("Collinearity tolerance (°)"));
            ui.add(
                egui::DragValue::new(&mut st.merge_angle_tol)
                    .speed(0.1)
                    .range(0.0..=45.0),
            )
            .on_hover_text(tr(
                "0 = strict. Chains whose direction change is within the tolerance merge and straighten.",
            ));
            ui.end_row();
            ui.label("");
            ui.label(theme::small(
                "Joins collinear, same-direction elements with matching properties",
            ));
            ui.end_row();
        }
        ModelOp::RemoveDuplicates => {
            ui.label("");
            ui.label(theme::small(
                "Removes elements that share both end nodes (lowest number kept)",
            ));
            ui.end_row();
        }
        ModelOp::LinearArray => {
            vec_row(
                ui,
                &trf!("Spacing dx, dy, dz ({lu})", "间距 dx, dy, dz（{lu}）"),
                &mut st.vec,
            );
            copy_options_rows(ui, st, lu);
        }
        ModelOp::PolarArray => {
            vec_row_pick(
                ui,
                &trf!("Axis point ({lu})", "轴上一点（{lu}）"),
                &mut st.point,
                Some(Pk::OpPoint),
            );
            axis_row(ui, "Axis", &mut st.axis, false);
            ui.label(tr("Angle (°)"));
            ui.horizontal(|ui| {
                ui.add(egui::DragValue::new(&mut st.angle_deg).speed(1.0));
                ui.checkbox(&mut st.total_angle, tr("Total angle"))
                    .on_hover_text(tr(
                        "On: angle is the total, divided by the number of copies. Off: angle is the step between copies.",
                    ));
            });
            ui.end_row();
            copy_options_rows(ui, st, lu);
        }
        ModelOp::MirrorSelection => {
            axis_row(ui, "Plane", &mut st.axis, true);
            ui.label(trf!("Plane offset ({lu})", "平面偏移（{lu}）"));
            ui.add(egui::DragValue::new(&mut st.plane_offset).speed(0.1));
            ui.end_row();
            copy_options_rows(ui, st, lu);
        }
        ModelOp::TransformSelection => {
            ui.label(tr("Transform"));
            ui.horizontal(|ui| {
                ui.radio_value(&mut st.transform_kind, 0, tr("Move"));
                ui.radio_value(&mut st.transform_kind, 1, tr("Rotate"));
                ui.radio_value(&mut st.transform_kind, 2, tr("Scale"));
            });
            ui.end_row();
            match st.transform_kind {
                1 => {
                    vec_row_pick(
                        ui,
                        &trf!("Axis point ({lu})", "轴上一点（{lu}）"),
                        &mut st.point,
                        Some(Pk::OpPoint),
                    );
                    axis_row(ui, "Axis", &mut st.axis, false);
                    ui.label(tr("Angle (°)"));
                    ui.add(egui::DragValue::new(&mut st.angle_deg).speed(1.0));
                    ui.end_row();
                }
                2 => {
                    vec_row_pick(
                        ui,
                        &trf!("Centre ({lu})", "中心（{lu}）"),
                        &mut st.point,
                        Some(Pk::OpPoint),
                    );
                    vec_row(ui, "Factors x, y, z", &mut st.factors);
                }
                _ => {
                    vec_row(
                        ui,
                        &trf!("dx, dy, dz ({lu})", "dx, dy, dz（{lu}）"),
                        &mut st.vec,
                    );
                }
            }
            copy_options_rows(ui, st, lu);
        }
        ModelOp::SplitElementAt => {
            ui.label(tr("Split by"));
            ui.horizontal(|ui| {
                ui.radio_value(&mut st.split_by_distance, false, tr("Ratio"));
                ui.radio_value(&mut st.split_by_distance, true, tr("Distance from i"));
            });
            ui.end_row();
            if st.split_by_distance {
                ui.label(trf!("Distance ({lu})", "距离（{lu}）"));
                ui.add(
                    egui::DragValue::new(&mut st.split_distance)
                        .speed(0.1)
                        .range(0.0..=1e9),
                );
            } else {
                ui.label(tr("Ratio (0–1)"));
                ui.add(
                    egui::DragValue::new(&mut st.split_ratio)
                        .speed(0.01)
                        .range(0.001..=0.999),
                );
            }
            ui.end_row();
        }
        ModelOp::ExtendTrimElement => {
            ui.label(tr("End"));
            ui.horizontal(|ui| {
                ui.radio_value(&mut st.extend_end_j, false, tr("Node i end"));
                ui.radio_value(&mut st.extend_end_j, true, tr("Node j end"));
            });
            ui.end_row();
            ui.label(tr("Target"));
            ui.horizontal_wrapped(|ui| {
                ui.radio_value(&mut st.extend_mode, 0, tr("Distance"));
                ui.radio_value(&mut st.extend_mode, 1, tr("Plane"));
                ui.radio_value(&mut st.extend_mode, 2, tr("Point"));
                ui.radio_value(&mut st.extend_mode, 3, tr("Element"));
            });
            ui.end_row();
            match st.extend_mode {
                1 => {
                    axis_row(ui, "Plane", &mut st.axis, true);
                    ui.label(trf!("Plane offset ({lu})", "平面偏移（{lu}）"));
                    ui.add(egui::DragValue::new(&mut st.plane_offset).speed(0.1));
                    ui.end_row();
                }
                2 => {
                    vec_row_pick(
                        ui,
                        &trf!("Target point ({lu})", "目标点（{lu}）"),
                        &mut st.point,
                        Some(Pk::OpPoint),
                    );
                }
                3 => {
                    ui.label(tr("Target element"));
                    ui.add(egui::DragValue::new(&mut st.extend_element));
                    ui.end_row();
                }
                _ => {
                    ui.label(trf!("Distance ({lu})", "距离（{lu}）"));
                    ui.add(egui::DragValue::new(&mut st.extend_distance).speed(0.1))
                        .on_hover_text(tr("Positive extends outward, negative trims inward."));
                    ui.end_row();
                }
            }
        }
        ModelOp::ChangeElementParams => {
            ui.label(tr("Direction"));
            ui.checkbox(&mut st.reverse, tr("Reverse (swap i / j)"));
            ui.end_row();
            ui.checkbox(&mut st.set_beta, tr("Beta angle β (°)"));
            // Grid cells stay single-line: wrapped cells overlapped the next
            // row in Chinese (polish-round dialog sweep).
            ui.horizontal(|ui| {
                ui.add_enabled(
                    st.set_beta,
                    egui::DragValue::new(&mut st.beta)
                        .speed(1.0)
                        .range(-180.0..=180.0),
                );
                ui.label(theme::small(tr(
                    "Civil NX: β = 0 → local z up (section depth vertical)",
                )));
            });
            ui.end_row();
            ui.checkbox(
                &mut st.set_ref_vec,
                tr("Reference vector (solver, local x-y plane)"),
            );
            ui.horizontal_wrapped(|ui| {
                for c in st.ref_vec.iter_mut() {
                    ui.add_enabled(st.set_ref_vec, egui::DragValue::new(c).speed(0.1));
                }
            });
            ui.end_row();
            ui.checkbox(&mut st.set_density, tr("Density (kg/m³)"));
            ui.add_enabled(
                st.set_density,
                egui::DragValue::new(&mut st.density).speed(10.0),
            );
            ui.end_row();
            ui.checkbox(&mut st.set_releases, tr("End releases"));
            ui.horizontal(|ui| {
                ui.add_enabled_ui(st.set_releases, |ui| {
                    for (k, name) in ["i-Rx", "i-Ry", "i-Rz"].iter().enumerate() {
                        ui.checkbox(&mut st.releases[k], trs(*name));
                    }
                    for (k, name) in ["j-Rx", "j-Ry", "j-Rz"].iter().enumerate() {
                        ui.checkbox(&mut st.releases[k + 3], trs(*name));
                    }
                });
            });
            ui.end_row();
            let mut use_sec = st.section_from.is_some();
            ui.checkbox(&mut use_sec, tr("Section from element"));
            let mut id = st.section_from.unwrap_or(0);
            ui.add_enabled(use_sec, egui::DragValue::new(&mut id));
            st.section_from = use_sec.then_some(id);
            ui.end_row();
        }
    }
}

/// "Also copy supports and loads" (only meaningful for copies).
fn copy_attrs_row(ui: &mut egui::Ui, st: &mut ModelOpState) {
    ui.label(tr("Attributes"));
    ui.add_enabled(
        st.copy,
        egui::Checkbox::new(&mut st.copy_attrs, tr("Also copy supports and loads")),
    )
    .on_hover_text(tr(
        "New nodes get the source node's support and nodal loads (rotated with the copy); \
         copied elements get the source element's member loads. Off by default.",
    ));
    ui.end_row();
}

/// M2 copy carry-over options (properties / boundary / loads /
/// coincident tolerance), all GUI-editable.
fn copy_options_rows(ui: &mut egui::Ui, st: &mut ModelOpState, lu: &str) {
    ui.label(tr("Copy options"));
    ui.horizontal_wrapped(|ui| {
        ui.checkbox(&mut st.copy_props, tr("Properties"));
        ui.checkbox(&mut st.copy_boundary, tr("Boundary"));
        ui.checkbox(&mut st.copy_loads, tr("Loads"));
    });
    ui.end_row();
    ui.label(trf!("Coincident tolerance ({lu})", "重合容差（{lu}）"));
    ui.add(
        egui::DragValue::new(&mut st.coincident_tol)
            .speed(0.001)
            .range(0.0..=1e6),
    )
    .on_hover_text(tr(
        "Copied nodes this close to an existing node reuse it, so arrays connect.",
    ));
    ui.end_row();
}

fn axis_row(ui: &mut egui::Ui, label: &str, axis: &mut Axis, plane: bool) {
    ui.label(trs(label));
    // Not wrapped (see `unit_radio`): "x-y plane (normal z)" wrapped onto
    // the Plane offset row.
    ui.horizontal(|ui| {
        for a in Axis::ALL {
            ui.radio_value(
                axis,
                a,
                trs(if plane { a.plane_label() } else { a.label() }),
            );
        }
    });
    ui.end_row();
}

fn start_row(ui: &mut egui::Ui, start: &mut u32) {
    ui.label(tr("Start number"));
    ui.add(egui::DragValue::new(start).range(0..=1_000_000));
    ui.end_row();
}

/// M2 ghost preview: dashed segments where array / mirror /
/// transform copies will land, drawn over the scene while the
/// operation window is open on an M2 op.
pub fn viewport_overlay(
    app: &ViewportApp,
    rect: egui::Rect,
    painter: &egui::Painter,
    pal: &theme::ViewportPalette,
) {
    let Some(st) = &app.p2.op_window else { return };
    if !st.op.is_m2() {
        return;
    }
    let Some(model) = app.project.model.as_ref() else {
        return;
    };
    let segs = m2_ghost_segments(model, st, &app.selected);
    if segs.is_empty() {
        return;
    }
    let (w, h) = (rect.width() as f64, rect.height() as f64);
    let stroke = egui::Stroke::new(1.5_f32, pal.selected);
    for (a, b) in segs.iter().take(20_000) {
        let pa = app
            .camera
            .project(*a, w, h)
            .map(|s| egui::pos2(rect.min.x + s.x as f32, rect.min.y + s.y as f32));
        let pb = app
            .camera
            .project(*b, w, h)
            .map(|s| egui::pos2(rect.min.x + s.x as f32, rect.min.y + s.y as f32));
        if let (Some(pa), Some(pb)) = (pa, pb) {
            painter.add(egui::Shape::dashed_line(&[pa, pb], stroke, 6.0, 4.0));
        }
    }
}

fn query_window(app: &mut ViewportApp, ctx: &egui::Context) {
    if !app.p2.query_open {
        return;
    }
    let text = app
        .project
        .model
        .as_ref()
        .map(|m| query_text(m, &app.selected))
        .unwrap_or_else(|| tr("No model loaded").to_string());
    let mut open = true;
    egui::Window::new(tr("Query"))
        .id(egui::Id::unique("nx_query_window"))
        .default_pos(egui::pos2(300.0, 160.0))
        .default_width(420.0)
        .dockable(ctx, egui::Id::unique("nx_query_window"), tr("Query"))
        .open(&mut open)
        .show_scrolled_ro(ctx, |ui| {
            egui::ScrollArea::vertical()
                .max_height(320.0)
                .show(ui, |ui| {
                    ui.label(theme::mono(text));
                });
        });
    app.p2.query_open = open;
}

// ── Editable Node / Element tables ──────────────────────────────────────

/// Editable Node / Element table body.  Tail round G: `view` is the
/// filtered + sorted original row indices and `visible` the display
/// columns (original indices); editing / deleting / selection still
/// work by ID, so they are unaffected by filter and sort.
#[allow(clippy::too_many_arguments)]
pub fn editable_table(
    app: &mut ViewportApp,
    ui: &mut egui::Ui,
    nodes: bool,
    view: &[usize],
    visible: &[usize],
    sort_marks: &[Option<(usize, bool)>],
    header_click: &mut Option<(usize, bool)>,
) {
    let Some(model) = app.project.model.as_ref() else {
        return;
    };
    let s = *model.settings();
    let u = s.units;
    let full_header: Vec<String> = if nodes {
        vec![
            "Node".into(),
            s.coord_header(0),
            s.coord_header(1),
            s.coord_header(2),
        ]
    } else {
        vec![
            "Element".into(),
            "Type".into(),
            "Node i".into(),
            "Node j".into(),
            u.header(tr("Length"), Quantity::Length),
            "Releases".into(),
        ]
    };
    // Display header: visible columns in order + the trailing Del column.
    let mut header: Vec<String> = visible
        .iter()
        .map(|&c| full_header.get(c).cloned().unwrap_or_default())
        .collect();
    header.push(String::new());
    // GUI optimisation round: rows are formatted lazily (only the visible
    // ones) and rendered through a virtualised table, so a 5 000-row model
    // costs the same per frame as a 50-row one.
    let n_rows = view.len();
    let row_at = |i: usize| -> (u32, Vec<String>) {
        if nodes {
            let n = &model.nodes()[i];
            let d = s.coord_to_display([n.x, n.y, n.z]);
            (n.id.0, d.iter().map(|v| fmt_num(*v)).collect())
        } else {
            let m = &model.members()[i];
            (
                m.id.0,
                vec![
                    "BEAM".into(),
                    m.node_i.0.to_string(),
                    m.node_j.0.to_string(),
                    model
                        .member_length(m.id)
                        .map(|l| fmt_num(u.to_display(Quantity::Length, l)))
                        .unwrap_or_default(),
                    EditModel::release_label(m.releases)
                        .unwrap_or("-")
                        .to_string(),
                ],
            )
        }
    };
    // Locked while a background job runs: browsing and row selection stay,
    // cell editing / add / delete are disabled.
    let locked = app.edit_locked();
    let editable = |col: usize| !locked && if nodes { col < 3 } else { col == 1 || col == 2 };
    if locked {
        app.p2.cell = None;
    }
    let mut commit: Option<(u32, usize, String)> = None;
    let mut delete: Option<u32> = None;
    let mut select: Option<(u32, bool)> = None;
    let mut add_clicked = false;
    let mut cell = app.p2.cell.clone();
    let mut new_row = app.p2.new_row.clone();

    // New row (above the table, so it stays reachable however long the
    // table is).
    crate::ui::jobs::locked_scope(ui, locked, |ui| {
        ui.horizontal_wrapped(|ui| {
        ui.label(theme::small(tr("new")));
        let n_inputs = if nodes { 3 } else { 2 };
        for (k, field) in new_row.iter_mut().enumerate().take(n_inputs) {
            ui.add(
                egui::TextEdit::singleline(field)
                    .desired_width(70.0)
                    .hint_text(if nodes { ["x", "y", "z"][k] } else { ["i", "j", ""][k] }),
            );
        }
        if ui.button(tr("Add")).clicked() {
            add_clicked = true;
        }
        ui.label(
            theme::small(tr("Click a cell to edit · Enter / click away to apply · Esc cancels · each edit is one undo step"))
                .color(ui.visuals().weak_text_color()),
        );
    })
    });
    if n_rows == 0 {
        ui.label(theme::small(tr("(empty)")));
    }
    let weak = ui.visuals().weak_text_color();
    let n_cols = header.len();
    let selected_ids: Vec<u32> = view
        .iter()
        .map(|&r| {
            if nodes {
                model.nodes()[r].id.0
            } else {
                model.members()[r].id.0
            }
        })
        .collect();
    crate::ui::vtable::show_ex(
        ui,
        ("nx_edit_table", nodes),
        &header,
        n_rows,
        sort_marks,
        &|r| {
            let id = selected_ids[r];
            let kind = if nodes {
                super::panes::TableKind::Node
            } else {
                super::panes::TableKind::Element
            };
            app.table_ui.is_selected(kind, view[r])
                || if nodes {
                    app.selected.contains_node(NodeId(id))
                } else {
                    app.selected.contains_member(MemberId(id))
                }
        },
        header_click,
        |ui, r, c| {
            let (id, cells) = row_at(view[r]);
            if c == n_cols - 1 {
                if ui
                    .add_enabled(!locked, egui::Button::new(tr("Del")).small())
                    .on_hover_text(tr("Delete row"))
                    .on_disabled_hover_text(tr(crate::ui::jobs::LOCK_REASON))
                    .clicked()
                {
                    delete = Some(id);
                }
                return;
            }
            let orig_col = visible[c];
            if orig_col == 0 {
                let selected = if nodes {
                    app.selected.contains_node(NodeId(id))
                } else {
                    app.selected.contains_member(MemberId(id))
                };
                let resp = ui.selectable_label(selected, theme::mono(id.to_string()));
                if resp.clicked() {
                    select = Some((id, ui.input(|i| i.modifiers.ctrl || i.modifiers.command)));
                }
                return;
            }
            let cc = orig_col - 1;
            let Some(text) = cells.get(cc) else { return };
            let active = cell.as_ref().is_some_and(|e| e.row == id && e.col == cc);
            if active {
                let e = cell.as_mut().unwrap();
                let resp = ui.add(egui::TextEdit::singleline(&mut e.text).desired_width(70.0));
                if e.focus {
                    resp.request_focus();
                    e.focus = false;
                }
                if resp.lost_focus() {
                    if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                        cell = None;
                    } else {
                        commit = Some((id, cc, e.text.clone()));
                    }
                }
            } else if editable(cc) {
                let resp = ui
                    .add(egui::Label::new(theme::mono(text)).sense(egui::Sense::click()))
                    .on_hover_text(tr("Click to edit"));
                if resp.clicked() {
                    cell = Some(CellEdit {
                        row: id,
                        col: cc,
                        text: text.clone(),
                        focus: true,
                    });
                }
            } else {
                ui.label(theme::mono(viewport_poc::i18n::tr_cell(text)).color(weak));
            }
        },
    );
    app.p2.new_row = new_row;
    if add_clicked {
        let Some(model) = app.project.model.as_ref() else {
            return;
        };
        let res = if nodes {
            table_add_node(model, &app.p2.new_row)
                .map(|(m, id)| (m, trf!("Table: add node {}", "表格：添加节点 {}", id.0)))
        } else {
            table_add_element(model, &app.p2.new_row)
                .map(|(m, id)| (m, trf!("Table: add element {}", "表格：添加单元 {}", id.0)))
        };
        match res {
            Ok((m, label)) => {
                app.commit_edit(m, label.clone());
                app.messages.push(AppMessage::info(label));
                app.p2.new_row = Default::default();
            }
            Err(e) => app
                .messages
                .push(AppMessage::error(trf!("Table: {e}", "表格：{e}"))),
        }
    }
    if let Some((id, add)) = select {
        let st = if nodes {
            SelectionState::Node(NodeId(id))
        } else {
            SelectionState::Member(MemberId(id))
        };
        if add {
            app.selected.toggle_state(st);
        } else {
            app.selected.set_single(st);
        }
        // Keep the table-row selection (Copy selected rows) in step,
        // keyed by original row index so filter/sort keep it.
        if let Some(orig) = selected_ids.iter().position(|&x| x == id).map(|i| view[i]) {
            let kind = if nodes {
                super::panes::TableKind::Node
            } else {
                super::panes::TableKind::Element
            };
            app.table_ui.click_row(kind, orig, add);
        }
    }
    if let Some((id, col, text)) = commit {
        cell = None;
        let Some(model) = app.project.model.as_ref() else {
            return;
        };
        let (r, label) = if nodes {
            (
                apply_node_cell(model, NodeId(id), col, &text),
                trf!("Table: edit node {id}", "表格：编辑节点 {id}"),
            )
        } else {
            (
                apply_element_cell(model, MemberId(id), col - 1, &text),
                trf!("Table: edit element {id}", "表格：编辑单元 {id}"),
            )
        };
        app.commit_table(r, label);
    }
    app.p2.cell = cell;
    if let Some(id) = delete {
        let Some(model) = app.project.model.as_ref() else {
            return;
        };
        let mut m = model.clone();
        let r = if nodes {
            m.delete_node_cascade(NodeId(id)).map(|_| ())
        } else {
            m.delete_member(MemberId(id))
        };
        let label = trf!(
            "Table: delete {} {id}",
            "表格：删除{} {id}",
            if nodes { "node" } else { "element" }
        );
        app.commit_table(r.map(|_| Some(m)).map_err(|e| e.message()), label);
        app.validate_selection();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use viewport_poc::model::PresetModel;
    use viewport_poc::units::{ForceUnit, LengthUnit};

    fn beam() -> EditModel {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m
    }

    fn kn_mm(m: &mut EditModel) {
        let mut s = *m.settings();
        s.units = UnitSystem::new(ForceUnit::KN, LengthUnit::Mm);
        m.set_settings(s);
    }

    #[test]
    fn node_cell_edit_uses_display_units_and_ucs() {
        let mut m = beam();
        kn_mm(&mut m);
        let m2 = apply_node_cell(&m, NodeId(1), 1, "250").unwrap().unwrap();
        let n = m2.node(NodeId(1)).unwrap();
        assert!((n.y - 0.25).abs() < 1e-12);
        // Unchanged value → no edit.
        assert!(apply_node_cell(&m, NodeId(1), 0, "4000").unwrap().is_none());
        // Bad input / zero-length are rejected.
        assert!(apply_node_cell(&m, NodeId(1), 0, "abc").is_err());
        assert!(apply_node_cell(&m, NodeId(1), 0, "0").is_err());
        // UCS shifted 1 m in x: x = 0 (UCS) is global x = 1.
        let mut s = *m.settings();
        s.ucs = Ucs::from_origin_angle([1.0, 0.0, 0.0], 0.0).unwrap();
        s.coord_mode = CoordMode::Ucs;
        m.set_settings(s);
        let m3 = apply_node_cell(&m, NodeId(0), 0, "0").unwrap().unwrap();
        assert!((m3.node(NodeId(0)).unwrap().x - 1.0).abs() < 1e-12);
    }

    #[test]
    fn element_cell_edit_validates_connectivity() {
        let mut m = beam();
        let c = m.add_node(0.0, 3.0, 0.0).unwrap();
        let m2 = apply_element_cell(&m, MemberId(0), 1, &c.0.to_string())
            .unwrap()
            .unwrap();
        assert_eq!(m2.member(MemberId(0)).unwrap().node_j, c);
        assert!(
            apply_element_cell(&m, MemberId(0), 1, "0").is_err(),
            "self connection"
        );
        assert!(
            apply_element_cell(&m, MemberId(0), 1, "99").is_err(),
            "missing node"
        );
        assert!(
            apply_element_cell(&m, MemberId(0), 0, "0")
                .unwrap()
                .is_none()
        );
    }

    #[test]
    fn table_add_rows() {
        let mut m = beam();
        kn_mm(&mut m);
        let (m2, id) = table_add_node(&m, &["1000".into(), "".into(), "500".into()]).unwrap();
        let n = m2.node(id).unwrap();
        assert_eq!((n.x, n.y, n.z), (1.0, 0.0, 0.5));
        let (m3, e) =
            table_add_element(&m2, &["0".into(), id.0.to_string(), String::new()]).unwrap();
        assert_eq!(m3.member(e).unwrap().node_j, id);
        assert!(
            table_add_element(&m2, &["0".into(), "1".into(), String::new()]).is_err(),
            "duplicate"
        );
        assert!(table_add_node(&m, &["x".into(), "".into(), "".into()]).is_err());
    }

    fn sel_members(ids: &[u32]) -> SelectionSet {
        let mut s = SelectionSet::default();
        for &i in ids {
            s.add_member(MemberId(i));
        }
        s
    }

    fn sel_nodes(ids: &[u32]) -> SelectionSet {
        let mut s = SelectionSet::default();
        for &i in ids {
            s.add_node(NodeId(i));
        }
        s
    }

    #[test]
    fn every_op_runs_on_a_portal_or_reports_why_not() {
        let model = PresetModel::Portal.build_edit();
        for op in ModelOp::ALL {
            let st = ModelOpState {
                op,
                ..Default::default()
            };
            let sel = match op.needs() {
                Needs::Elements | Needs::Selection => {
                    sel_members(&[model.members()[0].id.0, model.members()[1].id.0])
                }
                Needs::TwoNodes => sel_nodes(&[model.nodes()[0].id.0, model.nodes()[1].id.0]),
                Needs::Nodes | Needs::NodesOrAll => sel_nodes(&[model.nodes()[1].id.0]),
                Needs::Nothing => SelectionSet::default(),
            };
            match run_model_op(&model, &st, &sel) {
                Ok(out) => assert_ne!(out.model.revision(), model.revision(), "{op:?}"),
                Err(e) => assert!(!e.is_empty(), "{op:?}"),
            }
            // Missing selection is always reported, never a silent no-op.
            if !matches!(op.needs(), Needs::Nothing | Needs::NodesOrAll) {
                assert!(
                    run_model_op(&model, &st, &SelectionSet::default()).is_err(),
                    "{op:?}"
                );
            }
        }
    }

    #[test]
    fn translate_copy_in_display_units() {
        let mut m = beam();
        kn_mm(&mut m);
        let st = ModelOpState {
            op: ModelOp::TranslateElements,
            copy: true,
            times: 2,
            vec: [0.0, 0.0, 3000.0],
            ..Default::default()
        };
        let out = run_model_op(&m, &st, &sel_members(&[0])).unwrap();
        assert_eq!(out.model.members().len(), 3);
        assert!(out.model.nodes().iter().any(|n| (n.z - 6.0).abs() < 1e-12));
        assert_eq!(out.select.len(), 2);
    }

    fn beam_with_attrs() -> EditModel {
        use viewport_poc::edit_model::{
            LoadCaseId, MemberUniformLoad3D, NodalLoadSpec, SupportSpec,
        };
        let mut m = beam();
        m.set_support(NodeId(0), SupportSpec::fixed()).unwrap();
        m.set_nodal_load(
            NodeId(1),
            NodalLoadSpec::new(1000.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        )
        .unwrap();
        let _ = LoadCaseId(0);
        m.set_member_uniform_load(
            MemberId(0),
            MemberUniformLoad3D {
                qx: 0.0,
                qy: 0.0,
                qz: -5.0,
            },
        )
        .unwrap();
        m
    }

    #[test]
    fn copy_attributes_checkbox_defaults_off_and_carries_when_on() {
        let m = beam_with_attrs();
        let mut st = ModelOpState {
            op: ModelOp::TranslateElements,
            copy: true,
            times: 1,
            vec: [0.0, 0.0, 3.0],
            ..Default::default()
        };
        assert!(!st.copy_attrs, "default must be off");
        let off = run_model_op(&m, &st, &sel_members(&[0])).unwrap().model;
        assert_eq!(off.supports().len(), 1);
        assert_eq!(off.member_uniform_loads().len(), 1);
        st.copy_attrs = true;
        let on = run_model_op(&m, &st, &sel_members(&[0])).unwrap().model;
        assert_eq!(on.supports().len(), 2);
        assert_eq!(on.member_uniform_loads().len(), 2);
        assert_eq!(on.nodal_loads().len(), 2);
        // Rotating node copies by 90° about Z turns a +X load into +Y.
        let st = ModelOpState {
            op: ModelOp::RotateNodes,
            copy: true,
            copy_attrs: true,
            times: 1,
            axis: Axis::Z,
            angle_deg: 90.0,
            ..Default::default()
        };
        let rot = run_model_op(&m, &st, &sel_nodes(&[1])).unwrap().model;
        let (_, l) = rot
            .nodal_loads()
            .into_iter()
            .find(|(n, _)| n.0 != 1)
            .unwrap();
        assert!(l.fx.abs() < 1e-9 && (l.fy - 1000.0).abs() < 1e-9);
    }

    #[test]
    fn renumber_and_compact_default_start_is_one() {
        assert_eq!(ModelOpState::default().start, 1);
        let m = beam();
        let st = ModelOpState {
            op: ModelOp::CompactNodes,
            ..Default::default()
        };
        let out = run_model_op(&m, &st, &SelectionSet::default()).unwrap();
        let ids: Vec<u32> = out.model.nodes().iter().map(|n| n.id.0).collect();
        assert_eq!(ids, vec![1, 2]);
    }

    #[test]
    fn nodal_load_heading_says_gcs_in_ucs_mode() {
        assert!(nodal_load_heading_text(CoordMode::Ucs).contains("GCS"));
        assert!(nodal_load_heading_text(CoordMode::Ucs).contains("not UCS"));
        assert!(nodal_load_heading_text(CoordMode::Gcs).contains("GCS"));
    }

    #[test]
    fn element_table_counts_every_member_after_copy() {
        // P2 screenshot showed 3 of 6 rows: the table reads the live model
        // every frame (no cache) — the dock was just short.  Guard the count.
        let mut m = viewport_poc::model::PresetModel::Portal.build_edit();
        let n0 = m.members().len();
        let st = ModelOpState {
            op: ModelOp::TranslateElements,
            copy: true,
            vec: [0.0, 0.0, 4.0],
            ..Default::default()
        };
        let ids: Vec<u32> = m.members().iter().map(|x| x.id.0).collect();
        m = run_model_op(&m, &st, &sel_members(&ids)).unwrap().model;
        assert_eq!(m.members().len(), 2 * n0);
        assert_eq!(
            super::super::panes::table_row_count(&m, super::super::panes::TableKind::Element),
            2 * n0
        );
    }

    #[test]
    fn rotate_about_ucs_axis() {
        let mut m = beam();
        let mut s = *m.settings();
        // UCS rotated 90° about Z: UCS z is still global Z.
        s.ucs = Ucs::from_origin_angle([0.0; 3], 90.0).unwrap();
        s.coord_mode = CoordMode::Ucs;
        m.set_settings(s);
        let st = ModelOpState {
            op: ModelOp::RotateNodes,
            copy: false,
            axis: Axis::Z,
            angle_deg: 90.0,
            ..Default::default()
        };
        let out = run_model_op(&m, &st, &sel_nodes(&[1])).unwrap();
        let n = out.model.node(NodeId(1)).unwrap();
        assert!((n.x).abs() < 1e-9 && (n.y - 4.0).abs() < 1e-9);
    }

    #[test]
    fn divide_then_merge_round_trip_and_create_ops() {
        let m = beam();
        let st = ModelOpState {
            op: ModelOp::DivideElements,
            divisions: 4,
            ..Default::default()
        };
        let out = run_model_op(&m, &st, &sel_members(&[0])).unwrap();
        assert_eq!(out.model.members().len(), 4);
        let all: Vec<u32> = out.model.members().iter().map(|e| e.id.0).collect();
        let st = ModelOpState {
            op: ModelOp::MergeElements,
            ..Default::default()
        };
        let back = run_model_op(&out.model, &st, &sel_members(&all)).unwrap();
        assert_eq!(back.model.members().len(), 1);
        // Create Elements reuses existing coincident nodes.
        let st = ModelOpState {
            op: ModelOp::CreateElements,
            vec: [4.0, 0.0, 0.0],
            point: [4.0, 0.0, 3.0],
            divisions: 3,
            ..Default::default()
        };
        let c = run_model_op(&m, &st, &SelectionSet::default()).unwrap();
        assert_eq!(c.model.members().len(), 4);
        assert_eq!(c.model.nodes().len(), 5);
        let st = ModelOpState {
            op: ModelOp::CreateNodes,
            vec: [0.0, 5.0, 0.0],
            copy: true,
            times: 3,
            point: [1.0, 0.0, 0.0],
            ..Default::default()
        };
        assert_eq!(
            run_model_op(&m, &st, &SelectionSet::default())
                .unwrap()
                .model
                .nodes()
                .len(),
            6
        );
    }

    #[test]
    fn query_reports_in_display_units() {
        let mut m = beam();
        kn_mm(&mut m);
        let mut sel = sel_nodes(&[1]);
        sel.add_member(MemberId(0));
        let q = query_text(&m, &sel);
        assert!(q.contains("Node 1  (GCS) [mm]: 4000, 0, 0"), "{q}");
        assert!(q.contains("L = 4000 mm"), "{q}");
        assert!(q.contains("kN/mm²"), "{q}");
    }
}

#[cfg(test)]
mod app_tests {
    use super::*;
    use viewport_poc::persistence;

    fn app() -> ViewportApp {
        let mut app = ViewportApp::new(
            persistence::AppSettings::default(),
            std::env::temp_dir().join("sp-p2-test-settings.json"),
            None,
        );
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.set_support(a, viewport_poc::edit_model::SupportSpec::fixed())
            .unwrap();
        m.set_nodal_load(
            b,
            viewport_poc::edit_model::NodalLoadSpec::new(0.0, 0.0, -1000.0, 0.0, 0.0, 0.0),
        )
        .unwrap();
        app.project.load_model("t".into(), m);
        app.rebuild_scene();
        app
    }

    fn model(app: &ViewportApp) -> &EditModel {
        app.project.model.as_ref().unwrap()
    }

    #[test]
    fn unit_and_ucs_changes_are_undoable_and_keep_results() {
        let mut app = app();
        app.run_solve();
        assert!(app.project.has_results());
        let mut s = *model(&app).settings();
        s.units = UnitSystem::new(ForceUnit::KN, LengthUnit::Mm);
        app.apply_settings(s, "Unit system: kN · mm");
        assert_eq!(model(&app).settings().units.length, LengthUnit::Mm);
        assert_eq!(
            app.project.analysis_status(),
            viewport_poc::app_state::AnalysisStatus::Current,
            "a unit change is not an engineering edit"
        );
        app.toggle_coord_system();
        assert_eq!(model(&app).settings().coord_mode, CoordMode::Ucs);
        app.do_undo();
        assert_eq!(model(&app).settings().coord_mode, CoordMode::Gcs);
        app.do_undo();
        assert_eq!(model(&app).settings().units, UnitSystem::SI);
        app.do_redo();
        assert_eq!(model(&app).settings().units.length, LengthUnit::Mm);
    }

    #[test]
    fn model_op_window_apply_is_one_undo_step() {
        let mut app = app();
        app.open_model_op(ModelOp::DivideElements);
        app.p2.op_window.as_mut().unwrap().divisions = 3;
        app.selected.set_single(SelectionState::Member(MemberId(0)));
        let depth = app.history.undo_depth();
        app.apply_model_op();
        assert_eq!(model(&app).members().len(), 3);
        assert_eq!(app.history.undo_depth(), depth + 1);
        assert_eq!(app.selected.member_count(), 3, "pieces are selected");
        app.do_undo();
        assert_eq!(model(&app).members().len(), 1);
        // Failing op: nothing recorded, error message.
        app.selected.clear();
        app.apply_model_op();
        assert_eq!(app.history.undo_depth(), depth);
        // Renumber clears the selection.
        app.open_model_op(ModelOp::RenumberNodes);
        app.p2.op_window.as_mut().unwrap().start = 10;
        app.selected.set_single(SelectionState::Node(NodeId(0)));
        app.apply_model_op();
        assert!(model(&app).node(NodeId(10)).is_some());
        assert!(app.selected.is_empty());
        app.do_undo();
        assert!(model(&app).node(NodeId(0)).is_some());
    }

    #[test]
    fn table_cell_commit_is_undoable() {
        let mut app = app();
        let r = apply_node_cell(model(&app), NodeId(1), 2, "1.5");
        app.commit_table(r, "Table: edit node 1".into());
        assert_eq!(model(&app).node(NodeId(1)).unwrap().z, 1.5);
        let r = apply_node_cell(model(&app), NodeId(1), 0, "nope");
        app.commit_table(r, "bad".into());
        assert_eq!(
            app.history.undo_labels().last().copied(),
            Some("Table: edit node 1")
        );
        app.do_undo();
        assert_eq!(model(&app).node(NodeId(1)).unwrap().z, 0.0);
    }

    #[test]
    fn commands_open_the_p2_windows() {
        let mut app = app();
        let ctx = egui::Context::default();
        use crate::ui::commands::Command;
        app.execute_command(Command::UnitSystem, &ctx);
        assert!(app.p2.unit_dialog.is_some());
        app.execute_command(Command::DefineUcs, &ctx);
        assert!(app.p2.ucs_dialog.is_some());
        app.execute_command(Command::ModelTool(ModelOp::MergeNodes), &ctx);
        assert_eq!(app.p2.op_window.as_ref().unwrap().op, ModelOp::MergeNodes);
        app.execute_command(Command::Query, &ctx);
        assert!(app.p2.query_open);
        app.execute_command(Command::ToggleElementLabels, &ctx);
        assert!(app.display.show_element_labels);
        app.execute_command(Command::ToggleCoordSystem, &ctx);
        assert_eq!(model(&app).settings().coord_mode, CoordMode::Ucs);
    }

    #[test]
    fn m2_array_mirror_split_extend_via_op_window() {
        let mut m = EditModel::new(); // (0,0,0)-(4,0,0), member 0
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        let mut sel = SelectionSet::default();
        sel.add_member(MemberId(0));
        // Linear array: 2 copies at +Y 3 m.
        let mut st = ModelOpState {
            op: ModelOp::LinearArray,
            times: 2,
            vec: [0.0, 3.0, 0.0],
            ..Default::default()
        };
        let preview = preview_model_op(&m, &st, &sel);
        assert!(preview.contains("1") && preview.contains("3"), "{preview}");
        let out = run_model_op(&m, &st, &sel).unwrap();
        assert_eq!(out.model.members().len(), 3);
        assert_eq!(out.select.len(), 6, "new nodes + members selected");
        assert_eq!(m2_ghost_segments(&m, &st, &sel).len(), 2);
        // Mirror keep original across XZ plane y=2.
        st.op = ModelOp::MirrorSelection;
        st.copy = true;
        st.axis = Axis::Y;
        st.plane_offset = 2.0;
        let out = run_model_op(&m, &st, &sel).unwrap();
        assert_eq!(out.model.members().len(), 2);
        // Split at ratio 0.25.
        st.op = ModelOp::SplitElementAt;
        st.split_ratio = 0.25;
        let out = run_model_op(&m, &st, &sel).unwrap();
        assert_eq!(out.model.members().len(), 2);
        assert!((out.model.member_length(MemberId(0)).unwrap() - 1.0).abs() < 1e-9);
        // Extend j by 2 m.
        st.op = ModelOp::ExtendTrimElement;
        st.extend_mode = 0;
        st.extend_distance = 2.0;
        st.extend_end_j = true;
        let out = run_model_op(&m, &st, &sel).unwrap();
        assert!((out.model.member_length(MemberId(0)).unwrap() - 6.0).abs() < 1e-9);
        // Empty selection is a clear error.
        let empty = SelectionSet::default();
        st.op = ModelOp::LinearArray;
        assert!(run_model_op(&m, &st, &empty).is_err());
    }
}

/// Debug-only screenshot hook: `NX_P2_DEMO=<scenario>` stages a P2 window at
/// startup (units / ucs / table / translate / divide).  Not compiled in
/// release builds.
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    use crate::ui::nx::panes::TableKind;
    let Ok(scenario) = std::env::var("NX_P2_DEMO") else {
        return;
    };
    app.load_preset(crate::model::PresetModel::Portal);
    app.bottom_dock_collapsed = false;
    app.bottom_tab = BottomTab::Table;
    app.table_kind = TableKind::Node;
    let mut s = app.settings_now();
    s.units = UnitSystem::new(ForceUnit::KN, LengthUnit::Mm);
    app.apply_settings(s, "Unit system: kN · mm");
    match scenario.as_str() {
        "units" => app.open_unit_dialog(),
        "ucs" => {
            let mut s = app.settings_now();
            s.ucs = Ucs::from_origin_angle([1.0, 0.0, 0.0], 30.0).unwrap();
            s.coord_mode = CoordMode::Ucs;
            app.apply_settings(s, "Define UCS");
            app.open_ucs_dialog();
        }
        "table" => {
            app.selected.set_single(SelectionState::Node(NodeId(1)));
            app.p2.cell = Some(CellEdit {
                row: 1,
                col: 2,
                text: "3500".into(),
                focus: true,
            });
        }
        "translate" | "divide" => {
            app.display.show_element_labels = true;
            app.table_kind = TableKind::Element;
            let op = if scenario == "translate" {
                ModelOp::TranslateElements
            } else {
                ModelOp::DivideElements
            };
            app.open_model_op(op);
            let ids: Vec<MemberId> = app
                .project
                .model
                .as_ref()
                .unwrap()
                .members()
                .iter()
                .map(|m| m.id)
                .collect();
            app.selected.clear();
            for id in ids {
                app.selected.add_member(id);
            }
            if let Some(st) = app.p2.op_window.as_mut() {
                st.copy = true;
                st.times = 1;
                st.vec = [0.0, 4000.0, 0.0];
                st.divisions = 4;
            }
            app.apply_model_op();
        }
        // MODELING M2 screenshot scenarios: dialog open on the
        // selection with live preview + ghost segments (not applied).
        "array" | "polar" | "mirror" => {
            app.display.show_element_labels = true;
            app.table_kind = TableKind::Element;
            let op = match scenario.as_str() {
                "polar" => ModelOp::PolarArray,
                "mirror" => ModelOp::MirrorSelection,
                _ => ModelOp::LinearArray,
            };
            app.open_model_op(op);
            let ids: Vec<MemberId> = app
                .project
                .model
                .as_ref()
                .unwrap()
                .members()
                .iter()
                .map(|m| m.id)
                .collect();
            app.selected.clear();
            for id in ids {
                app.selected.add_member(id);
            }
            if let Some(st) = app.p2.op_window.as_mut() {
                st.copy = true;
                st.times = 2;
                st.vec = [0.0, 4000.0, 0.0];
                st.angle_deg = 45.0;
                st.axis = if scenario == "mirror" {
                    Axis::X
                } else {
                    Axis::Z
                };
                st.plane_offset = 6000.0;
            }
        }
        _ => {}
    }
}
