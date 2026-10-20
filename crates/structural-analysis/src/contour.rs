//! Nodal contour fields for continuum and shell results.
//!
//! The continuum and shell solvers report stresses/moments at each element's
//! nodes.  A [`ContourField`] builds a single scalar value per model node by
//! averaging the contributions of every element that shares that node — the
//! standard way to smooth element stresses into a continuous field for
//! plotting (colour bands / iso-levels).
//!
//! Field builders are provided for:
//!
//! - plane stress/strain: von Mises stress, displacement magnitude
//! - solid: von Mises stress, displacement magnitude
//! - plate: maximum absolute bending moment, deflection magnitude
//! - shell: membrane von Mises stress, displacement magnitude
//! - **mixed 3-D frame + shells**: [`FrameShellContour`], built from a
//!   [`FrameModel3D`] and its [`FrameAnalysisResult3D`] (additive to the frame
//!   result, which has no shell fields of its own)
//!
//! # Example
//!
//! ```
//! # use structural_analysis::{PlaneModel, PlaneMaterial, PlaneKind};
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! let mut model = PlaneModel::new();
//! let a = model.add_node(0.0, 0.0)?;
//! let b = model.add_node(1.0, 0.0)?;
//! let c = model.add_node(1.0, 1.0)?;
//! let d = model.add_node(0.0, 1.0)?;
//! model.add_quad4(
//!     [a, b, c, d],
//!     PlaneMaterial::new(200e9, 0.3)?,
//!     0.1,
//!     PlaneKind::Stress,
//! )?;
//! model.fix(a, [true, true])?;
//! model.fix(b, [true, true])?;
//! model.nodal_load(c, 0.0, -1000.0)?;
//! model.nodal_load(d, 0.0, -1000.0)?;
//! let result = model.solve()?;
//!
//! let field = structural_analysis::plane_von_mises_field(&model, &result);
//! assert_eq!(field.n_nodes(), 4);
//! assert!(field.max().unwrap() > 0.0);
//! # Ok(())
//! # }
//! ```

use crate::beam_fem::FemError;
use crate::frame3d::{FrameAnalysisResult3D, FrameModel3D};
use crate::plane::{PlaneAnalysisResult, PlaneModel};
use crate::plate::{PlateAnalysisResult, PlateModel};
use crate::shell::{ShellAnalysisResult, ShellElementStress, ShellModel};
use crate::solid::{SolidAnalysisResult, SolidModel};

// ---------------------------------------------------------------------------
// ContourField
// ---------------------------------------------------------------------------

/// A scalar value per model node, smoothed by averaging element contributions.
#[derive(Debug, Clone)]
pub struct ContourField {
    values: Vec<f64>,
    counts: Vec<u32>,
}

impl ContourField {
    /// An empty field with one (unpopulated) entry per node.
    pub fn new(n_nodes: usize) -> Self {
        Self {
            values: vec![0.0; n_nodes],
            counts: vec![0; n_nodes],
        }
    }

    /// Build a field from explicit per-node values (all nodes marked populated).
    pub fn from_values(values: Vec<f64>) -> Self {
        let counts = vec![1u32; values.len()];
        Self { values, counts }
    }

    /// Add a contribution `value` at `node` (out-of-range nodes are ignored).
    fn add(&mut self, node: usize, value: f64) {
        if let Some(slot) = self.values.get_mut(node) {
            *slot += value;
            self.counts[node] += 1;
        }
    }

    /// Average each node's accumulated contributions.
    fn finalize(mut self) -> Self {
        for (v, c) in self.values.iter_mut().zip(&self.counts) {
            if *c > 0 {
                *v /= *c as f64;
            }
        }
        self
    }

    /// Number of nodes (field length).
    pub fn n_nodes(&self) -> usize {
        self.values.len()
    }

    /// Number of nodes (field length), alias of [`n_nodes`](Self::n_nodes).
    pub fn len(&self) -> usize {
        self.values.len()
    }

    /// `true` if the field has no nodes.
    pub fn is_empty(&self) -> bool {
        self.values.is_empty()
    }

    /// `true` if `node` received at least one element contribution.
    pub fn is_populated(&self, node: usize) -> bool {
        self.counts.get(node).is_some_and(|c| *c > 0)
    }

    /// Number of element contributions at `node`.
    pub fn count(&self, node: usize) -> u32 {
        self.counts.get(node).copied().unwrap_or(0)
    }

    /// The smoothed value at `node`, or `None` if the node is unpopulated.
    pub fn value(&self, node: usize) -> Option<f64> {
        if self.is_populated(node) {
            self.values.get(node).copied()
        } else {
            None
        }
    }

    /// All smoothed values (unpopulated entries are 0).
    pub fn values(&self) -> &[f64] {
        &self.values
    }

    /// Minimum value over populated nodes.
    pub fn min(&self) -> Option<f64> {
        self.populated_iter()
            .fold(None, |acc, v| Some(acc.map_or(v, |a: f64| a.min(v))))
    }

    /// Maximum value over populated nodes.
    pub fn max(&self) -> Option<f64> {
        self.populated_iter()
            .fold(None, |acc, v| Some(acc.map_or(v, |a: f64| a.max(v))))
    }

    /// `(min, max)` over populated nodes.
    pub fn range(&self) -> Option<(f64, f64)> {
        match (self.min(), self.max()) {
            (Some(lo), Some(hi)) => Some((lo, hi)),
            _ => None,
        }
    }

    /// `n + 1` evenly spaced iso-levels between the minimum and maximum.
    ///
    /// Returns a single level when the field is uniform, and an empty vector
    /// when there is no populated data.
    pub fn levels(&self, n: usize) -> Vec<f64> {
        match self.range() {
            None => Vec::new(),
            Some((lo, hi)) if (hi - lo).abs() <= f64::EPSILON => vec![lo],
            Some((lo, hi)) if n == 0 => vec![lo, hi],
            Some((lo, hi)) => (0..=n)
                .map(|i| lo + (hi - lo) * i as f64 / n as f64)
                .collect(),
        }
    }

    /// Colour-band index of `node` in `[0, n_bands)`, or `None` if unpopulated
    /// or the field is uniform.
    pub fn band_index(&self, node: usize, n_bands: usize) -> Option<usize> {
        if n_bands == 0 {
            return None;
        }
        let v = self.value(node)?;
        let (lo, hi) = self.range()?;
        if (hi - lo).abs() <= f64::EPSILON {
            return Some(0);
        }
        let t = (v - lo) / (hi - lo);
        Some(((t * n_bands as f64).floor() as usize).min(n_bands - 1))
    }

    fn populated_iter(&self) -> impl Iterator<Item = f64> + '_ {
        self.values
            .iter()
            .zip(&self.counts)
            .filter(|(_, c)| **c > 0)
            .map(|(v, _)| *v)
    }

    /// Include only populated nodes, as `(node_index, value)` pairs.
    pub fn populated_nodes(&self) -> Vec<(usize, f64)> {
        (0..self.len())
            .filter(|&i| self.is_populated(i))
            .map(|i| (i, self.values[i]))
            .collect()
    }

    /// Render the populated nodes as CSV with a `node,value` header.
    ///
    /// Values are written in exponent notation. Only nodes that received an
    /// element contribution are included.
    pub fn to_csv(&self) -> String {
        use std::fmt::Write as _;
        let mut out = String::from("node,value\n");
        for (node, value) in self.populated_nodes() {
            let _ = writeln!(out, "{node},{value:.8e}");
        }
        out
    }
}

// ---------------------------------------------------------------------------
// Builders
// ---------------------------------------------------------------------------

/// Nodal von Mises stress field for a plane model.
pub fn plane_von_mises_field(model: &PlaneModel, result: &PlaneAnalysisResult) -> ContourField {
    let mut field = ContourField::new(model.n_nodes());
    for (el, stress) in model.elements().iter().zip(&result.element_stresses) {
        for (node, s) in el.nodes().iter().zip(&stress.nodes) {
            field.add(*node, s.von_mises());
        }
    }
    field.finalize()
}

/// Nodal displacement-magnitude field for a plane model.
pub fn plane_displacement_field(model: &PlaneModel, result: &PlaneAnalysisResult) -> ContourField {
    let mut field = ContourField::new(model.n_nodes());
    for node in 0..model.n_nodes() {
        if let Some(d) = result.displacement(node) {
            field.add(node, (d[0] * d[0] + d[1] * d[1]).sqrt());
        }
    }
    field.finalize()
}

/// Nodal von Mises stress field for a solid model.
pub fn solid_von_mises_field(model: &SolidModel, result: &SolidAnalysisResult) -> ContourField {
    let mut field = ContourField::new(model.n_nodes());
    for (el, stress) in model.elements().iter().zip(&result.element_stresses) {
        for (node, s) in el.nodes().iter().zip(&stress.nodes) {
            field.add(*node, s.von_mises());
        }
    }
    field.finalize()
}

/// Nodal displacement-magnitude field for a solid model.
pub fn solid_displacement_field(model: &SolidModel, result: &SolidAnalysisResult) -> ContourField {
    let mut field = ContourField::new(model.n_nodes());
    for node in 0..model.n_nodes() {
        if let Some(d) = result.displacement(node) {
            field.add(node, (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt());
        }
    }
    field.finalize()
}

/// Nodal maximum-absolute-bending-moment field for a plate model.
pub fn plate_moment_field(model: &PlateModel, result: &PlateAnalysisResult) -> ContourField {
    let mut field = ContourField::new(model.n_nodes());
    for (el, stress) in model.elements().iter().zip(&result.stresses) {
        for (node, s) in el.nodes.iter().zip(&stress.nodes) {
            field.add(*node, s.mx.abs().max(s.my.abs()).max(s.mxy.abs()));
        }
    }
    field.finalize()
}

/// Nodal deflection-magnitude field for a plate model.
pub fn plate_deflection_field(model: &PlateModel, result: &PlateAnalysisResult) -> ContourField {
    let mut field = ContourField::new(model.n_nodes());
    for node in 0..model.n_nodes() {
        if let Some(w) = result.deflection(node) {
            field.add(node, w.abs());
        }
    }
    field.finalize()
}

/// Nodal membrane von Mises stress field for a shell model.
pub fn shell_von_mises_field(model: &ShellModel, result: &ShellAnalysisResult) -> ContourField {
    let mut field = ContourField::new(model.n_nodes());
    for (el, stress) in model.elements().iter().zip(&result.stresses) {
        for (node, s) in el.nodes.iter().zip(&stress.membrane) {
            field.add(*node, s.von_mises());
        }
    }
    field.finalize()
}

/// Nodal displacement-magnitude field for a shell model (translations only).
pub fn shell_displacement_field(model: &ShellModel, result: &ShellAnalysisResult) -> ContourField {
    let mut field = ContourField::new(model.n_nodes());
    for node in 0..model.n_nodes() {
        if let Some(d) = result.displacement(node) {
            field.add(node, (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt());
        }
    }
    field.finalize()
}

// ---------------------------------------------------------------------------
// Mixed 3-D frame + shells
// ---------------------------------------------------------------------------

/// A scalar contour field over the nodes of a [`FrameModel3D`], built from the
/// membrane stresses / displacements of its flat shell elements.
///
/// [`FrameAnalysisResult3D`] carries no shell fields (frame-only results are
/// required to stay bit-identical), so the shell stresses are recovered on
/// demand by [`FrameModel3D::shell_stresses`] and smoothed here.  Nothing in
/// the frame result or the frame numerics is touched.
///
/// # Averaging policy
///
/// A value at a shared node is the **unweighted arithmetic mean** of the
/// values contributed by every incident shell element, each element counting
/// once per node (element-level values are reported at the element's own
/// nodes, so a node touched by `k` shells gets `(v_1 + … + v_k) / k`).  This
/// is the same accumulation order and weighting
/// [`shell_von_mises_field`] uses for a [`ShellModel`], so a shells-only
/// frame model reproduces that field exactly.
///
/// # Node coverage (NaN policy)
///
/// A node that belongs to **no** shell element has no shell value at all.  It
/// is reported as [`values`](Self::values)`[i] = f64::NAN` with
/// [`has_shell`](Self::has_shell)`[i] = false`, so a consumer cannot mistake
/// it for a zero result; `min`/`max` (and [`finite_range`](Self::finite_range))
/// ignore such nodes.  This matters in a mixed model, where frame members can
/// reach nodes the shells never touch.
///
/// # Errors
///
/// The builders reject a model with no shells and a result whose node/DOF
/// count does not match the model (see the individual functions).
#[derive(Debug, Clone)]
pub struct FrameShellContour {
    /// Value per model node; `NaN` where [`has_shell`](Self::has_shell) is
    /// `false`.
    pub values: Vec<f64>,
    /// Largest finite value (over nodes touched by a shell), or `NaN` if there
    /// is none.
    pub max: f64,
    /// Smallest finite value (over nodes touched by a shell), or `NaN` if
    /// there is none.
    pub min: f64,
    /// `true` for nodes touched by at least one shell element.
    pub has_shell: Vec<bool>,
}

impl FrameShellContour {
    /// Number of nodes (field length).
    pub fn n_nodes(&self) -> usize {
        self.values.len()
    }

    /// Number of nodes (field length), alias of [`n_nodes`](Self::n_nodes).
    pub fn len(&self) -> usize {
        self.values.len()
    }

    /// `true` if the field has no nodes.
    pub fn is_empty(&self) -> bool {
        self.values.is_empty()
    }

    /// The value at `node`, or `None` if the node is not touched by any shell
    /// (and out-of-range nodes).
    pub fn value(&self, node: usize) -> Option<f64> {
        match self.values.get(node).zip(self.has_shell.get(node)) {
            Some((v, true)) => Some(*v),
            _ => None,
        }
    }

    /// `(min, max)` over the **finite** values, ignoring nodes without a shell
    /// (and, defensively, any non-finite entry); `None` if there is none.
    pub fn finite_range(&self) -> Option<(f64, f64)> {
        let mut it = self.values.iter().copied().filter(|v| v.is_finite());
        let first = it.next()?;
        Some(it.fold((first, first), |(lo, hi), v| (lo.min(v), hi.max(v))))
    }
}

/// Build a contour, deriving `min`/`max` from the finite values.
fn contour_from_values(values: Vec<f64>, has_shell: Vec<bool>) -> FrameShellContour {
    let mut contour = FrameShellContour {
        values,
        max: f64::NAN,
        min: f64::NAN,
        has_shell,
    };
    if let Some((lo, hi)) = contour.finite_range() {
        contour.min = lo;
        contour.max = hi;
    }
    contour
}

/// Node coverage and values from per-element contributions.
fn finish_frame_shell_contour(n_nodes: usize, sum: Vec<f64>, count: Vec<u32>) -> FrameShellContour {
    let mut values = vec![f64::NAN; n_nodes];
    let mut has_shell = vec![false; n_nodes];
    for node in 0..n_nodes {
        if count[node] > 0 {
            values[node] = sum[node] / f64::from(count[node]);
            has_shell[node] = true;
        }
    }
    contour_from_values(values, has_shell)
}

/// Reject results that cannot belong to `model`.
fn check_frame_result_shape(
    model: &FrameModel3D,
    result: &FrameAnalysisResult3D,
) -> Result<(), FemError> {
    if result.n_nodes != model.n_nodes() || result.displacements.len() != model.n_dof() {
        return Err(FemError::InvalidInput(format!(
            "result has {} nodes / {} DOF, but the model has {} nodes / {} DOF",
            result.n_nodes,
            result.displacements.len(),
            model.n_nodes(),
            model.n_dof()
        )));
    }
    Ok(())
}

/// Shared element-field builder: validate, recover stresses, smooth.
fn frame_shell_element_field(
    model: &FrameModel3D,
    result: &FrameAnalysisResult3D,
    value: impl Fn(&ShellElementStress, usize) -> f64,
) -> Result<FrameShellContour, FemError> {
    if model.n_shells() == 0 {
        return Err(FemError::InvalidInput(
            "model has no shell elements; a shell contour field needs at least one".to_string(),
        ));
    }
    let stresses = model.shell_stresses(result)?;
    let n = model.n_nodes();
    let mut sum = vec![0.0_f64; n];
    let mut count = vec![0u32; n];
    for (elem, s) in model.shells().iter().zip(&stresses) {
        for i in 0..4 {
            let node = elem.nodes[i];
            sum[node] += value(s, i);
            count[node] += 1;
        }
    }
    Ok(finish_frame_shell_contour(n, sum, count))
}

/// Nodal membrane von Mises stress for the shells of a mixed 3-D frame model.
///
/// Values come from [`FrameModel3D::shell_stresses`] (membrane component
/// `PlaneStress::von_mises`) and are averaged over incident shells — see
/// [`FrameShellContour`] for the weighting and the `NaN` policy.  This is the
/// frame-model counterpart of [`shell_von_mises_field`] and produces identical
/// numbers on the same mesh.
///
/// # Errors
///
/// [`FemError::InvalidInput`] if the model has no shells or `result` does not
/// belong to it; [`FemError::InvalidModel`] for degenerate shell geometry.
pub fn frame_shell_von_mises_field(
    model: &FrameModel3D,
    result: &FrameAnalysisResult3D,
) -> Result<FrameShellContour, FemError> {
    frame_shell_element_field(model, result, |s, i| s.membrane[i].von_mises())
}

/// Nodal von Mises stress of the **membrane** components for the shells of a
/// mixed 3-D frame model.
///
/// The flat-shell element reports membrane stress and bending moments
/// separately, and only the membrane part is a stress (the bending part is a
/// moment resultant per unit width).  This builder names that quantity
/// explicitly; its values are identical to
/// [`frame_shell_von_mises_field`], which exists for parity with
/// [`shell_von_mises_field`].
///
/// # Errors
///
/// Same as [`frame_shell_von_mises_field`].
pub fn frame_shell_membrane_field(
    model: &FrameModel3D,
    result: &FrameAnalysisResult3D,
) -> Result<FrameShellContour, FemError> {
    frame_shell_element_field(model, result, |s, i| s.membrane[i].von_mises())
}

/// Nodal displacement magnitude `|u| = √(ux² + uy² + uz²)` for the nodes of
/// the shells of a mixed 3-D frame model.
///
/// Displacements are nodal, so nothing is averaged; only coverage is decided
/// by the shells.  Nodes without an incident shell are `NaN` with
/// `has_shell = false` — see [`FrameShellContour`].
///
/// # Errors
///
/// [`FemError::InvalidInput`] if the model has no shells or `result` does not
/// belong to it.
pub fn frame_shell_displacement_field(
    model: &FrameModel3D,
    result: &FrameAnalysisResult3D,
) -> Result<FrameShellContour, FemError> {
    if model.n_shells() == 0 {
        return Err(FemError::InvalidInput(
            "model has no shell elements; a shell contour field needs at least one".to_string(),
        ));
    }
    check_frame_result_shape(model, result)?;
    let n = model.n_nodes();
    let mut values = vec![f64::NAN; n];
    let mut has_shell = vec![false; n];
    for elem in model.shells() {
        for &node in &elem.nodes {
            has_shell[node] = true;
            let b = 6 * node;
            let d = &result.displacements[b..b + 3];
            values[node] = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        }
    }
    Ok(contour_from_values(values, has_shell))
}
