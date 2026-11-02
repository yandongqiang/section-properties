//! Display geometry extracted from the editable model.
//!
//! The scene stores only what the renderer needs: node positions, member
//! connectivity, and stable ID mappings for selection.  It never holds a
//! reference to the solver or model, so camera and selection operations
//! cannot mutate the analysis data.

use std::sync::Arc;

use crate::edit_model::{
    EditModel, EditSolidKind, LoadCaseId, MemberId, MemberPointLoad3D, MemberUniformLoad3D,
    NodalLoadSpec, NodeId, ShellId, SolidId, SupportSpec,
};
use crate::project::Vec3;
use structural_analysis::{FemError, FrameAnalysisResult3D, FrameShellContour};

/// Internal section forces along a 3D frame member, in the member's **local**
/// axes (SI units: N and N·m).
///
/// # Sign convention
///
/// The local axes follow the solver convention (`x` along `i → j`,
/// `z = x × ref`, `y = z × x`; right-handed).  The reported values mirror
/// [`structural_analysis::beam_fem::SectionForces`] for the local `x–y`
/// plane and extend the same right-hand convention to the `x–z` plane:
///
/// * [`n`](Self::n) — axial force, **tension positive**.
/// * [`vy`](Self::vy) — shear along local `+y`; satisfies `d(mz)/dx = vy`.
/// * [`vz`](Self::vz) — shear along local `+z`; satisfies `d(my)/dx = vz`.
/// * [`t`](Self::t) — torsion about local `+x`.
/// * [`my`](Self::my) — bending moment about local `+y` (curvature in the
///   local `x–z` plane).
/// * [`mz`](Self::mz) — bending moment about local `+z`, **sagging positive**
///   in the local `x–y` plane.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SectionForces3D {
    pub n: f64,
    pub vy: f64,
    pub vz: f64,
    pub t: f64,
    pub my: f64,
    pub mz: f64,
}

impl SectionForces3D {
    /// Largest absolute value across all six components (0.0 if all empty).
    pub fn max_abs(&self) -> f64 {
        [self.n, self.vy, self.vz, self.t, self.my, self.mz]
            .iter()
            .fold(0.0_f64, |a, &v| a.max(v.abs()))
    }
}

/// Which member-local section force an envelope diagram reports.
///
/// Mirrors the components of [`SectionForces3D`] that the overlay draws.  The
/// sampler is component-wise: an envelope of `Mz` is *not* the envelope of any
/// other component.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DiagramComponent {
    /// Axial force (tension positive).
    N,
    /// Shear along local `+y`.
    Vy,
    /// Shear along local `+z`.
    Vz,
    /// Bending moment about local `+z` (sagging positive).
    Mz,
    /// Bending moment about local `+y`.
    My,
}

impl DiagramComponent {
    /// The scalar this component selects out of one sample.
    pub fn value(self, f: &SectionForces3D) -> f64 {
        match self {
            Self::N => f.n,
            Self::Vy => f.vy,
            Self::Vz => f.vz,
            Self::Mz => f.mz,
            Self::My => f.my,
        }
    }

    /// Short label used by the diagram legend.
    pub const fn label(self) -> &'static str {
        match self {
            Self::N => "N",
            Self::Vy => "Vy",
            Self::Vz => "Vz",
            Self::Mz => "Mz",
            Self::My => "My",
        }
    }
}

/// One retained envelope source: the solved result **and** the loads that
/// produced it.
///
/// An envelope's maximum mixes sources, so the per-position bounds cannot be
/// recovered from the envelope result alone: each source's curve needs that
/// source's end forces (from [`result`](Self::result)) *and* its applied member
/// loads (from [`loads`](Self::loads)).
///
/// # Memory
///
/// Retaining one source costs one [`FrameAnalysisResult3D`] (roughly
/// `12·n_nodes + 12·n_members` floats for displacement, reactions and end
/// forces, plus the geometry snapshot) and one [`MemberLoadSet`]
/// (`n_members` slots plus any point loads).  An envelope over `K` sources on
/// `N` members therefore costs `O(K·N)` — about `K` times one case result.
/// Only envelopes retain sources; linear combinations and load cases store
/// nothing extra.
#[derive(Debug, Clone)]
pub struct EnvelopeDiagramSource {
    /// Position in the envelope's source list — the tie-break order.  Two
    /// sources with the same extreme value are resolved by the lower index.
    pub index: usize,
    /// Source name at solve time (a case or linear-combination name).
    pub name: String,
    /// That source's solved result.
    pub result: FrameAnalysisResult3D,
    /// The loads applied to produce [`result`](Self::result).
    pub loads: MemberLoadSet,
}

impl EnvelopeDiagramSource {
    /// Length of `member` from this source's geometry snapshot.
    pub fn member_length(&self, member: usize) -> Option<f64> {
        member_length_of(&self.result, member)
    }

    /// Section force `component` at normalized position `xi ∈ [0, 1]`.
    ///
    /// Values at a point-load position are the **left-hand limit**: point
    /// loads strictly left of the cut contribute, the load exactly at the cut
    /// does not (the same convention as the single-result sampler).
    pub fn value_at(&self, member: usize, component: DiagramComponent, xi: f64) -> Option<f64> {
        self.forces_at(member, xi).map(|f| component.value(&f))
    }

    /// All six internal-force components of this source at `xi` (same statics
    /// as [`value_at`](Self::value_at), which is a projection of this).
    ///
    /// Used by the design adapter, which needs the whole force vector at one
    /// section rather than a single diagram ordinate.
    pub fn forces_at(&self, member: usize, xi: f64) -> Option<SectionForces3D> {
        let length = self.member_length(member)?;
        let end_forces = self.result.member_end_forces(member).ok()?;
        let uniform = self.loads.uniform.get(member).copied().flatten();
        let point = self
            .loads
            .point
            .get(member)
            .map(Vec::as_slice)
            .unwrap_or(&[]);
        section_forces_at(length, end_forces, xi, uniform, point)
    }
}

/// Every retained source of one envelope, in tie-break order.
///
/// The vector index is the `upper_source` / `lower_source` reported by
/// [`envelope_diagram`] and matches the envelope's own source list exactly.
#[derive(Debug, Clone, Default)]
pub struct EnvelopeDiagramData {
    /// Sources in the same order as the envelope definition.
    pub sources: Vec<EnvelopeDiagramSource>,
}

/// One position of a per-position envelope.
///
/// `upper(x) = max_k f_k(x)` and `lower(x) = min_k f_k(x)` over **all**
/// sources at that same position — not the curve of whichever source governs
/// at an end.  `upper_source` / `lower_source` index the source list (ties keep
/// the earliest source, matching the envelope's own tie-break).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EnvelopeDiagramSample {
    /// Distance from the member's `i` end, in metres.
    pub x: f64,
    /// `max_k f_k(x)`.
    pub upper: f64,
    /// `min_k f_k(x)`.
    pub lower: f64,
    /// Source index of [`upper`](Self::upper).
    pub upper_source: usize,
    /// Source index of [`lower`](Self::lower).
    pub lower_source: usize,
}

/// Sample the per-position envelope of `member` for `component`.
///
/// # Grid
///
/// One **common** grid is built for every source: `samples` equally spaced
/// positions over `[0, L]` (both ends included, exactly the grid the
/// single-result overlay uses) plus every point-load position of every source.
/// A load discontinuity is therefore sampled rather than interpolated across.
/// `samples` is the base resolution; the returned length is the size of the
/// union.  A value sampled exactly at a point load is its left-hand limit
/// (see [`EnvelopeDiagramSource::value_at`]).
///
/// # Errors
///
/// - [`FemError::InvalidInput`] for an empty source list, `samples < 2`, a
///   degenerate member, sources with different member lengths, or a sample that
///   is not finite (never returned silently);
/// - [`FemError::InvalidMember`] when `member` is out of range.
pub fn envelope_diagram(
    sources: &[EnvelopeDiagramSource],
    member: usize,
    component: DiagramComponent,
    samples: usize,
) -> Result<Vec<EnvelopeDiagramSample>, FemError> {
    let first = sources
        .first()
        .ok_or_else(|| FemError::InvalidInput("envelope diagram has no sources".to_string()))?;
    if samples < 2 {
        return Err(FemError::InvalidInput(format!(
            "an envelope diagram needs at least 2 samples per member, got {samples}"
        )));
    }
    let n_members = first.result.n_members;
    if member >= n_members {
        return Err(FemError::InvalidMember(format!(
            "member index {member} out of bounds (max {})",
            n_members.saturating_sub(1)
        )));
    }
    let length = first.member_length(member).ok_or_else(|| {
        FemError::InvalidInput(format!(
            "envelope source 0 has no geometry for member {member}"
        ))
    })?;
    if !length.is_finite() || length <= 1e-12 {
        return Err(FemError::InvalidInput(format!(
            "envelope member {member} has a degenerate length ({length})"
        )));
    }
    for (slot, source) in sources.iter().enumerate().skip(1) {
        if source.result.n_members != n_members {
            return Err(FemError::InvalidInput(format!(
                "envelope source {slot} has {} members, source 0 has {n_members}; \
                 sources must describe the same structure",
                source.result.n_members
            )));
        }
        let other = source.member_length(member).ok_or_else(|| {
            FemError::InvalidInput(format!(
                "envelope source {slot} has no geometry for member {member}"
            ))
        })?;
        if (other - length).abs() > 1e-9 * (1.0 + length) {
            return Err(FemError::InvalidInput(format!(
                "envelope source {slot} has member {member} length {other}, source 0 has {length}; \
                 sources must describe the same structure"
            )));
        }
    }

    // One common grid: uniform base positions plus every point-load position.
    let mut xis: Vec<f64> = (0..samples)
        .map(|s| s as f64 / (samples - 1) as f64)
        .collect();
    for source in sources {
        for load in source.loads.point.get(member).into_iter().flatten() {
            if load.xi.is_finite() {
                xis.push(load.xi.clamp(0.0, 1.0));
            }
        }
    }
    xis.sort_by(f64::total_cmp);
    xis.dedup_by(|a, b| (*a - *b).abs() <= 1e-12);

    let mut out = Vec::with_capacity(xis.len());
    for &xi in &xis {
        let mut upper = f64::NEG_INFINITY;
        let mut lower = f64::INFINITY;
        let mut upper_source = 0usize;
        let mut lower_source = 0usize;
        for (slot, source) in sources.iter().enumerate() {
            let value = source.value_at(member, component, xi).ok_or_else(|| {
                FemError::InvalidInput(format!(
                    "envelope source {slot} could not be sampled at member {member}, x={}",
                    xi * length
                ))
            })?;
            if !value.is_finite() {
                return Err(FemError::InvalidInput(format!(
                    "envelope source {slot} produced a non-finite {} at member {member}, x={}",
                    component.label(),
                    xi * length
                )));
            }
            // Strict comparisons: the earliest source keeps a tie.
            if value > upper {
                upper = value;
                upper_source = slot;
            }
            if value < lower {
                lower = value;
                lower_source = slot;
            }
        }
        out.push(EnvelopeDiagramSample {
            x: xi * length,
            upper,
            lower,
            upper_source,
            lower_source,
        });
    }
    Ok(out)
}

/// Member length from a solved result's geometry snapshot.
pub(crate) fn member_length_of(result: &FrameAnalysisResult3D, member: usize) -> Option<f64> {
    let (ni, nj) = *result.member_nodes.get(member)?;
    let pi = result.node_coords.get(ni)?;
    let pj = result.node_coords.get(nj)?;
    let d = [pj.0 - pi.0, pj.1 - pi.1, pj.2 - pi.2];
    let length = d[0].hypot(d[1]).hypot(d[2]);
    length.is_finite().then_some(length)
}

/// Sample the internal forces of one member of a **solved** frame at
/// normalized position `xi ∈ [0, 1]`.
///
/// This is the display-independent entry point to the same statics the
/// diagram overlay uses ([`section_forces_at`]): the member's local end forces
/// from `result` plus the loads that produced them.  `loads` must be the load
/// set belonging to `result` (a case's own loads, a combination's factored
/// sum, or — for an envelope — the retained sources, which this function does
/// not handle; use [`EnvelopeDiagramSource::forces_at`] for those).
///
/// Returns `None` for an invalid member index, a degenerate member, or a
/// sample that is not finite — never a silently clamped value.
pub fn solved_member_forces(
    result: &FrameAnalysisResult3D,
    member: usize,
    xi: f64,
    loads: &MemberLoadSet,
) -> Option<SectionForces3D> {
    let length = member_length_of(result, member)?;
    let end_forces = result.member_end_forces(member).ok()?;
    let uniform = loads.uniform.get(member).copied().flatten();
    let point = loads.point.get(member).map(Vec::as_slice).unwrap_or(&[]);
    section_forces_at(length, end_forces, xi, uniform, point)
}

/// Recover section forces from a member's local end forces plus its applied
/// loads at normalized position `xi ∈ [0, 1]`.
///
/// The statics are the single source of truth for both samplers (single
/// result and envelope), so an envelope source's curve is recovered with
/// exactly the same formulas the linear/case overlay uses.
///
/// Point loads **strictly left** of the cut contribute; a load exactly at the
/// cut does not, so a sample at a point-load position is the right-hand limit
/// (matching the crate's `element_section_forces`).
fn section_forces_at(
    length: f64,
    g: &[f64; 12],
    xi: f64,
    uniform: Option<MemberUniformLoad3D>,
    point_loads: &[MemberPointLoad3D],
) -> Option<SectionForces3D> {
    if !length.is_finite() || length <= 1e-12 {
        return None;
    }
    if !g.iter().all(|v| v.is_finite()) {
        return None;
    }

    let xi = xi.clamp(0.0, 1.0);
    let x = xi * length;

    // Uniform distributed load in local axes (force per unit length).
    let (qx, qy, qz) = match uniform {
        Some(l) if l.is_finite() => (l.qx, l.qy, l.qz),
        _ => (0.0, 0.0, 0.0),
    };

    let mut sum_fx = 0.0;
    let mut sum_fy = 0.0;
    let mut sum_fz = 0.0;
    let mut mom_y = 0.0; // Σ (x_p − x)·fz
    let mut mom_z = 0.0; // Σ (x_p − x)·fy
    for pl in point_loads {
        if !pl.is_finite() {
            continue;
        }
        let x_p = pl.xi * length;
        if x_p < x {
            sum_fx += pl.fx;
            sum_fy += pl.fy;
            sum_fz += pl.fz;
            mom_y += (x_p - x) * pl.fz;
            mom_z += (x_p - x) * pl.fy;
        }
    }

    // Integrals of the uniform load over [0, x].
    let qx_t = qx * x;
    let qy_t = qy * x;
    let qz_t = qz * x;

    // Local end force at end i: `[fx, fy, fz, mx, my, mz]`.
    let n = -(g[0] + qx_t + sum_fx);
    let vy = g[1] + qy_t + sum_fy;
    let vz = g[2] + qz_t + sum_fz;
    let t = -g[3];
    let my = -g[4] - x * g[2] - 0.5 * qz * x * x + mom_y;
    let mz = -g[5] + x * g[1] + 0.5 * qy * x * x - mom_z;

    Some(SectionForces3D {
        n,
        vy,
        vz,
        t,
        my,
        mz,
    })
}

/// The **resolved** member loads of one displayed result.
///
/// The model stores loads per load case, while the viewport may display a
/// single case or a combination (`Σ factor·case`).  Recovering `M(x)`/`V(x)`
/// needs exactly the loads that were applied to produce the displayed end
/// forces, so this type carries that resolved set (indexed like the scene's
/// members) instead of implicitly reading the *active editing* case.
///
/// It is built by [`MemberLoadSet::from_case`] for a case result and by
/// [`MemberLoadSet::from_terms`] for a combination (each case's loads scaled
/// by its combination factor and summed).  The sampler consumes the instance
/// stored on [`ViewportScene`] via [`ViewportScene::set_diagram_loads`].
///
/// # Envelope sources
///
/// An envelope has no single effective load set, so it leaves `uniform` /
/// `point` empty and instead carries its retained per-source results and loads
/// in [`envelope`](Self::envelope).  That is the channel by which the diagram
/// overlay (which only sees the scene) learns that it must draw two bounds.
#[derive(Debug, Clone, Default)]
pub struct MemberLoadSet {
    /// Uniform distributed load per member (local axes), if any.
    pub uniform: Vec<Option<MemberUniformLoad3D>>,
    /// Point loads per member (local axes), in insertion order.
    pub point: Vec<Vec<MemberPointLoad3D>>,
    /// Envelope-only: the retained sources of the displayed envelope.
    ///
    /// `None` for load cases and linear combinations.  Shared with the stored
    /// [`EnvelopePayload`](crate::app_state::EnvelopePayload) so the per-frame
    /// sync is a cheap `Arc` clone and compares by pointer identity.
    pub envelope: Option<Arc<EnvelopeDiagramData>>,
}

/// Equality ignores the envelope payload's *contents*: the `Arc` is shared
/// with the stored result, so pointer identity is both exact (a re-solve
/// allocates a new one) and cheap enough for the per-frame sync.
impl PartialEq for MemberLoadSet {
    fn eq(&self, other: &Self) -> bool {
        self.uniform == other.uniform
            && self.point == other.point
            && match (&self.envelope, &other.envelope) {
                (None, None) => true,
                (Some(a), Some(b)) => Arc::ptr_eq(a, b),
                _ => false,
            }
    }
}

impl MemberLoadSet {
    /// An empty set sized for `n_members` members.
    pub fn empty(n_members: usize) -> Self {
        Self {
            uniform: vec![None; n_members],
            point: vec![Vec::new(); n_members],
            envelope: None,
        }
    }

    /// The sampler set of a displayed **envelope**: no single effective loads,
    /// but the retained per-source results and loads.
    pub fn from_envelope(data: Arc<EnvelopeDiagramData>) -> Self {
        Self {
            uniform: Vec::new(),
            point: Vec::new(),
            envelope: Some(data),
        }
    }

    /// The retained envelope sources, or `None` for a case / linear
    /// combination.
    pub fn envelope(&self) -> Option<&EnvelopeDiagramData> {
        self.envelope.as_deref()
    }

    /// The loads applied by **one** load case.
    pub fn from_case(model: &EditModel, case: LoadCaseId) -> Self {
        let mut out = Self::empty(model.n_members());
        for (member, load) in model.member_uniform_loads_in(case) {
            if let Some(idx) = model.member_index(member)
                && let Some(slot) = out.uniform.get_mut(idx)
            {
                *slot = Some(load);
            }
        }
        for (member, load) in model.member_point_loads_in(case) {
            if let Some(idx) = model.member_index(member)
                && let Some(slot) = out.point.get_mut(idx)
            {
                slot.push(load);
            }
        }
        out
    }

    /// The effective loads of a combination: `Σ factor·case` per member.
    pub fn from_terms(model: &EditModel, terms: &[(LoadCaseId, f64)]) -> Self {
        let mut out = Self::empty(model.n_members());
        for &(case, factor) in terms {
            out.add_scaled(&Self::from_case(model, case), factor);
        }
        out
    }

    /// Multiply every load component by `factor` in place.
    pub fn scale_in_place(&mut self, factor: f64) {
        if !factor.is_finite() || factor == 1.0 {
            return;
        }
        for load in self.uniform.iter_mut().flatten() {
            load.qx *= factor;
            load.qy *= factor;
            load.qz *= factor;
        }
        for load in self.point.iter_mut().flatten() {
            load.fx *= factor;
            load.fy *= factor;
            load.fz *= factor;
        }
    }

    /// Add `other × factor` into this set (uniform loads sum, point loads are
    /// appended with scaled components — their positions are unchanged).
    pub fn add_scaled(&mut self, other: &Self, factor: f64) {
        if !factor.is_finite() || factor == 0.0 {
            return;
        }
        if self.uniform.len() < other.uniform.len() {
            self.uniform.resize(other.uniform.len(), None);
        }
        if self.point.len() < other.point.len() {
            self.point.resize(other.point.len(), Vec::new());
        }
        for (dst, src) in self.uniform.iter_mut().zip(other.uniform.iter()) {
            let Some(src) = src else { continue };
            let dst = dst.get_or_insert_with(MemberUniformLoad3D::zero);
            dst.qx += factor * src.qx;
            dst.qy += factor * src.qy;
            dst.qz += factor * src.qz;
        }
        for (dst, src) in self.point.iter_mut().zip(other.point.iter()) {
            dst.extend(src.iter().map(|p| {
                MemberPointLoad3D::new(p.xi, factor * p.fx, factor * p.fy, factor * p.fz)
            }));
        }
    }
}

/// Stiffness properties of a member's cross-section, used to derive an
/// equivalent display rectangle (the model stores `A / Iy / Iz / J`, not shape
/// dimensions).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MemberSection {
    /// Cross-sectional area `A` (m²).
    pub area: f64,
    /// Second moment of area about the **local y** axis (m⁴).
    pub iy: f64,
    /// Second moment of area about the **local z** axis (m⁴).
    pub iz: f64,
    /// Torsion constant `J` (m⁴).  Not used by the rectangle derivation today
    /// but carried through for later phases.
    pub j: f64,
    /// Elastic section modulus about the **strong** axis (m³).
    /// `Wy = Iz / c_y` where `c_y` is the extreme fibre distance.
    pub wy: f64,
    /// Elastic section modulus about the **weak** axis (m³).
    pub wz: f64,
}

impl Default for MemberSection {
    /// A deliberately conservative default; only used when a member carries no
    /// usable section (see [`equivalent_rectangle`]).
    fn default() -> Self {
        Self {
            area: 0.0,
            iy: 0.0,
            iz: 0.0,
            j: 0.0,
            wy: 0.0,
            wz: 0.0,
        }
    }
}

/// Smallest full dimension of the equivalent display rectangle (metres) — a
/// thin but non-degenerate floor so a member never collapses to a line.
const MIN_MEMBER_DIM: f64 = 1e-4;
/// Largest full dimension as a fraction of the member length: a member is never
/// drawn thicker than a quarter of its own length, so a wild `I` can't produce
/// an absurd solid.
const MAX_DIM_LENGTH_FRACTION: f64 = 0.25;

/// Derive an equivalent rectangular cross-section, as full dimensions
/// `(dim_y, dim_z)` along the member's **local `y`** and **local `z`** axes.
///
/// # Formula
///
/// The model only stores stiffness (`A`, `Iy`, `Iz`), so we fit a rectangle
/// `b × h` using the *strong* axis.  For a rectangle:
///
/// ```text
/// A = b·h            I = b·h³ / 12
/// ```
///
/// With `Imax = max(Iy, Iz)` we solve for the depth `h` and width `b`:
///
/// ```text
/// h = sqrt(12·Imax / A)      b = A / h
/// ```
///
/// # Axis mapping
///
/// The solver's local axes are `x` along `i → j`, with `Iz = ∫y²dA` governing
/// bending in the local `x–y` plane (deflection along local **y**) and
/// `Iy = ∫z²dA` governing bending in the local `x–z` plane (deflection along
/// local **z**) — see [`ViewportScene::member_local_axes`].  The depth `h`
/// therefore runs along the bending direction of the *strong* axis:
///
/// * `Iz ≥ Iy` → the rectangle is deep along local `y`: `(dim_y, dim_z) = (h, b)`
/// * `Iy >  Iz` → the rectangle is deep along local `z`: `(dim_y, dim_z) = (b, h)`
///
/// # Clamping / invalid input
///
/// Both dimensions are clamped to `[MIN_MEMBER_DIM, max(MIN_MEMBER_DIM,
/// MAX_DIM_LENGTH_FRACTION·L)]` where `L` is the member length (invalid `L`
/// falls back to `1.0`).  If `A`, `Iy` or `Iz` is missing, non-positive or
/// non-finite the function returns a thin square bar (1 % of the length,
/// clamped) — never `NaN`/`∞`.
pub fn equivalent_rectangle(area: f64, iy: f64, iz: f64, length: f64) -> (f64, f64) {
    let len = if length.is_finite() && length > 0.0 {
        length
    } else {
        1.0
    };
    let max_dim = (len * MAX_DIM_LENGTH_FRACTION).max(MIN_MEMBER_DIM);
    let thin = (0.01 * len).clamp(MIN_MEMBER_DIM, max_dim);

    let valid =
        area.is_finite() && area > 0.0 && iy.is_finite() && iy > 0.0 && iz.is_finite() && iz > 0.0;
    if !valid {
        return (thin, thin);
    }

    let (i_max, iz_is_strong) = if iz >= iy { (iz, true) } else { (iy, false) };
    let h = (12.0 * i_max / area).sqrt();
    let b = area / h;
    if !h.is_finite() || !b.is_finite() || h <= 0.0 || b <= 0.0 {
        return (thin, thin);
    }

    let h = h.clamp(MIN_MEMBER_DIM, max_dim);
    let b = b.clamp(MIN_MEMBER_DIM, max_dim);
    if iz_is_strong { (h, b) } else { (b, h) }
}

/// Compute elastic section moduli `(Wy, Wz)` for a member.
///
/// Tries to look up the actual section definition (e.g. "IPE300") and compute
/// real moduli via `SectionProperties`.  Falls back to the equivalent-rectangle
/// approximation when the definition is unavailable or mismatched.
fn compute_section_moduli(
    model: &EditModel,
    member: &crate::edit_model::EditMember,
    area: f64,
    iy: f64,
    iz: f64,
) -> (f64, f64) {
    if let Some(sid) = member.section_id
        && let Some(entry) = model.section(sid)
    {
        if let Some(def) = crate::section_def::SectionDef::from_designation(&entry.name)
            && let Ok((section, geo)) = def.compute_geometry()
        {
            let props = section_properties::SectionProperties::from_section(&section);
            let w_sp_x = props.section_modulus_x();
            let w_sp_y = props.section_modulus_y();
            if w_sp_x.is_finite() && w_sp_x > 0.0 && w_sp_y.is_finite() && w_sp_y > 0.0 {
                // Map section-properties axes to frame local axes by matching I.
                // frame Iz ≈ section Ix  →  Wz = W_sp_x, Wy = W_sp_y
                // frame Iz ≈ section Iy  →  Wz = W_sp_y, Wy = W_sp_x
                let i_sp_x = geo.iy.max(geo.iz);
                let i_sp_y = geo.iy.min(geo.iz);
                let frame_strong = iz.max(iy);
                if (frame_strong - i_sp_x).abs() <= 0.05 * frame_strong {
                    return (w_sp_y, w_sp_x);
                }
                if (frame_strong - i_sp_y).abs() <= 0.05 * frame_strong {
                    return (w_sp_x, w_sp_y);
                }
            }
        }
    }

    // Fallback: equivalent rectangle (no clamping — pure I/c).
    let i_max = iz.max(iy);
    let h = (12.0 * i_max / area).sqrt();
    let b = area / h;
    if !h.is_finite() || !b.is_finite() || h <= 0.0 || b <= 0.0 {
        return (0.0, 0.0);
    }
    if iz >= iy {
        (iy / (b / 2.0), iz / (h / 2.0))
    } else {
        (iy / (h / 2.0), iz / (b / 2.0))
    }
}

/// Grey used for a shell face whose contour has **no data** at a corner.
///
/// Deliberately not part of the blue→red contour ramp (see
/// [`crate::display::magnitude_color`]): painting a no-data node with the
/// ramp's low end would read as "zero stress".  Shared with the painter legend
/// (`ui/viewport.rs`), which shows the same swatch next to a `—` label.
pub const SHELL_NO_DATA_RGB: [u8; 3] = [145, 145, 145];

/// Length of a shell pressure arrow as a fraction of the scene's bounding-box
/// diagonal (see [`ViewportScene::shell_pressure_arrow`]).
pub const SHELL_PRESSURE_ARROW_FRACTION: f64 = 0.25;

/// One shell element as a **display** quad, in the element's node order.
///
/// The four corners are counter-clockwise **seen from
/// [`normal`](Self::normal)**, exactly the order
/// [`EditShell`](crate::edit_model::EditShell) uses, so the two triangles
/// `(0, 1, 2)` and `(0, 2, 3)` are front-facing from the positive side.  The
/// normal is `(p₁ − p₀) × (p₂ − p₀)` normalised — the right-hand rule on the
/// node order — and is **zero** for a degenerate (collinear) quad.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShellQuad {
    /// Stable shell ID (survives edits).
    pub id: ShellId,
    /// Corner indices into [`ViewportScene::node_positions`], in element order.
    pub nodes: [usize; 4],
    /// Undeformed corner positions.
    pub corners: [Vec3; 4],
    /// Unit outward normal from the node order (zero when degenerate).
    pub normal: Vec3,
}

impl ShellQuad {
    /// The two display triangles, `(0, 1, 2)` and `(0, 2, 3)`.
    ///
    /// Both are wound counter-clockwise around [`normal`](Self::normal), and
    /// both carry that one face normal: a flat quad is one plane, so the
    /// display is linear per corner, not an element-internal field.
    pub fn triangles(&self) -> [[Vec3; 3]; 2] {
        [
            [self.corners[0], self.corners[1], self.corners[2]],
            [self.corners[0], self.corners[2], self.corners[3]],
        ]
    }

    /// The quad's four boundary edges (for the selection outline).
    pub fn edges(&self) -> [[Vec3; 2]; 4] {
        let c = self.corners;
        [[c[0], c[1]], [c[1], c[2]], [c[2], c[3]], [c[3], c[0]]]
    }

    /// Centroid (mean of the four corners).
    pub fn centre(&self) -> Vec3 {
        let c = self.corners;
        [
            (c[0][0] + c[1][0] + c[2][0] + c[3][0]) / 4.0,
            (c[0][1] + c[1][1] + c[2][1] + c[3][1]) / 4.0,
            (c[0][2] + c[1][2] + c[2][2] + c[3][2]) / 4.0,
        ]
    }

    /// Planar area of the quad: half the magnitude of the diagonal cross
    /// product `(p₂ − p₀) × (p₃ − p₁)` (zero for a degenerate quad).
    pub fn area(&self) -> f64 {
        let a = [
            self.corners[2][0] - self.corners[0][0],
            self.corners[2][1] - self.corners[0][1],
            self.corners[2][2] - self.corners[0][2],
        ];
        let b = [
            self.corners[3][0] - self.corners[1][0],
            self.corners[3][1] - self.corners[1][1],
            self.corners[3][2] - self.corners[1][2],
        ];
        let cross = [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ];
        0.5 * cross[0].hypot(cross[1]).hypot(cross[2])
    }
}

/// Right-hand unit normal of a quad's node order, or zero if degenerate.
///
/// Uses the first triangle; a quad whose first three corners are collinear but
/// whose second triangle is not falls back to `(p₂ − p₀) × (p₃ − p₀)` so
/// such a quad still gets a usable normal.  Re-used by the GPU renderer for
/// deformed shells, whose corners no longer match
/// [`ShellQuad::corners`].
pub fn quad_normal(corners: &[Vec3; 4]) -> Vec3 {
    let sub = |a: Vec3, b: Vec3| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    let normalise = |n: Vec3| {
        let len = n[0].hypot(n[1]).hypot(n[2]);
        if len.is_finite() && len > 1e-12 {
            [n[0] / len, n[1] / len, n[2] / len]
        } else {
            [0.0; 3]
        }
    };
    let cross = |a: Vec3, b: Vec3| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let n = normalise(cross(
        sub(corners[1], corners[0]),
        sub(corners[2], corners[0]),
    ));
    if n != [0.0; 3] {
        return n;
    }
    normalise(cross(
        sub(corners[2], corners[0]),
        sub(corners[3], corners[0]),
    ))
}

/// Display geometry of a solid element (`Tet4` or `Hex8`).
///
/// Corners are node positions in element order, so a solid feeds the same
/// bounding box / fit-to-view path as shells.  [`triangles`](Self::triangles)
/// returns **outward-facing** boundary triangles (CCW seen from outside), which
/// the GPU renderer draws with back-face culling exactly like member prisms.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolidCell {
    /// Stable solid ID (survives edits).
    pub id: SolidId,
    /// Tet4 or Hex8 (also fixes how many of [`nodes`](Self::nodes) are used).
    pub kind: EditSolidKind,
    /// Node indices into [`ViewportScene::node_positions`], in element order.
    pub nodes: [usize; 8],
    /// Undeformed corner positions (only the first 4 are used for a `Tet4`).
    pub corners: [Vec3; 8],
}

impl SolidCell {
    /// Number of corner nodes: 4 for a `Tet4`, 8 for a `Hex8`.
    pub fn vertex_count(&self) -> usize {
        match self.kind {
            EditSolidKind::Tet4 => 4,
            EditSolidKind::Hex8 => 8,
        }
    }

    /// Used node indices (4 or 8).
    pub fn node_indices(&self) -> &[usize] {
        &self.nodes[..self.vertex_count()]
    }

    /// Used corners (4 or 8).
    pub fn used_corners(&self) -> &[Vec3] {
        &self.corners[..self.vertex_count()]
    }

    /// Centroid (mean of the used corners).
    pub fn centre(&self) -> Vec3 {
        let corners = self.used_corners();
        let mut centre = [0.0; 3];
        for corner in corners {
            for axis in 0..3 {
                centre[axis] += corner[axis];
            }
        }
        let n = corners.len() as f64;
        [centre[0] / n, centre[1] / n, centre[2] / n]
    }

    /// Outward-facing boundary triangles (4 for a `Tet4`, 12 for a `Hex8`).
    ///
    /// Winding follows the element convention: a `Tet4`'s positive volume puts
    /// node 3 above the `0-1-2` base (CCW seen from node 3); a `Hex8`'s bottom
    /// face `0-1-2-3` is CCW seen from the top face `4-5-6-7`.
    pub fn triangles(&self) -> Vec<[Vec3; 3]> {
        let c = &self.corners;
        match self.kind {
            EditSolidKind::Tet4 => vec![
                [c[0], c[2], c[1]],
                [c[0], c[1], c[3]],
                [c[1], c[2], c[3]],
                [c[0], c[3], c[2]],
            ],
            EditSolidKind::Hex8 => {
                let quads = [
                    [0, 3, 2, 1],
                    [4, 5, 6, 7],
                    [0, 1, 5, 4],
                    [1, 2, 6, 5],
                    [2, 3, 7, 6],
                    [3, 0, 4, 7],
                ];
                let mut triangles = Vec::with_capacity(12);
                for [a, b, cnode, d] in quads {
                    triangles.push([c[a], c[b], c[cnode]]);
                    triangles.push([c[a], c[cnode], c[d]]);
                }
                triangles
            }
        }
    }

    /// Boundary edges for the selection outline (6 for a `Tet4`, 12 for a
    /// `Hex8`), deduplicated.
    pub fn boundary_edges(&self) -> Vec<[Vec3; 2]> {
        let c = &self.corners;
        match self.kind {
            EditSolidKind::Tet4 => vec![
                [c[0], c[1]],
                [c[1], c[2]],
                [c[2], c[0]],
                [c[0], c[3]],
                [c[1], c[3]],
                [c[2], c[3]],
            ],
            EditSolidKind::Hex8 => vec![
                [c[0], c[1]],
                [c[1], c[2]],
                [c[2], c[3]],
                [c[3], c[0]],
                [c[4], c[5]],
                [c[5], c[6]],
                [c[6], c[7]],
                [c[7], c[4]],
                [c[0], c[4]],
                [c[1], c[5]],
                [c[2], c[6]],
                [c[3], c[7]],
            ],
        }
    }
}

/// Stable display geometry.
#[derive(Debug, Clone)]
pub struct ViewportScene {
    /// Node positions in world coordinates.
    pub node_positions: Vec<Vec3>,
    /// Stable node ID for each entry (parallel to `node_positions`).
    pub node_ids: Vec<NodeId>,
    /// Member connectivity as `(node_i_idx, node_j_idx)`.
    pub member_nodes: Vec<(usize, usize)>,
    /// Stable member ID for each entry (parallel to `member_nodes`).
    pub member_ids: Vec<MemberId>,
    /// Member reference vectors (one per member).
    pub member_ref_vecs: Vec<Vec3>,
    /// Support spec for each node (parallel to `node_positions`).
    /// `None` means no support (free).
    pub node_supports: Vec<Option<SupportSpec>>,
    /// Nodal load spec for each node (parallel to `node_positions`).
    /// `None` means no load.
    pub node_loads: Vec<Option<NodalLoadSpec>>,
    /// Member uniform load spec for each member (parallel to `member_ids`).
    /// `None` means no load.
    pub member_loads: Vec<Option<MemberUniformLoad3D>>,
    /// Member point loads for each member (parallel to `member_ids`).
    /// Empty Vec means no point loads.
    pub member_point_loads: Vec<Vec<MemberPointLoad3D>>,
    /// Section stiffness properties for each member (parallel to
    /// `member_ids`).  Used by the GPU renderer to size equivalent prisms.
    pub member_sections: Vec<MemberSection>,
    /// Shell elements as display quads (parallel to the model's shells).
    ///
    /// A **scene-side** vector: the shell geometry is derived here rather than
    /// stored on [`ViewportApp`](crate::ViewportApp), whose shape is frozen
    /// (see `ui/actions.rs`).  Corners are node positions, so shells also feed
    /// the bounding box / fit-to-view.
    pub shells: Vec<ShellQuad>,
    /// Pressure (N/m²) on each shell of the **active load case**, parallel to
    /// [`shells`](Self::shells); `None` when that case carries no pressure on
    /// the shell.  A scene-side vector like [`shells`](Self::shells) — the
    /// renderers draw a pressure arrow from it and the shell panel reports it.
    pub shell_pressures: Vec<Option<f64>>,
    /// View-only selected shell, if any.
    ///
    /// [`SelectionSet`](crate::selection::SelectionSet) has no shell variant
    /// yet, so the shell highlight channel lives here.  B4b-2b (shell
    /// create/select) sets this from its pick; a scene rebuild resets it.
    pub selected_shell: Option<ShellId>,
    /// Solid elements as display cells (parallel to the model's solids).
    pub solids: Vec<SolidCell>,
    /// View-only selected solid, if any.
    pub selected_solid: Option<SolidId>,
    /// Loads that produced the currently displayed result, for the
    /// internal-force sampler.  Defaults to the **active load case**; the app
    /// replaces it with the displayed case's or combination's effective set
    /// (see [`ViewportScene::set_diagram_loads`]).
    pub diagram_loads: MemberLoadSet,
}

impl ViewportScene {
    /// Build from an [`EditModel`].
    pub fn from_edit_model(model: &EditModel) -> Self {
        let node_positions: Vec<Vec3> = model.nodes().iter().map(|n| [n.x, n.y, n.z]).collect();
        let node_ids: Vec<NodeId> = model.nodes().iter().map(|n| n.id).collect();

        let member_nodes: Vec<(usize, usize)> = model
            .members()
            .iter()
            .map(|m| {
                (
                    model.node_index(m.node_i).unwrap_or(usize::MAX),
                    model.node_index(m.node_j).unwrap_or(usize::MAX),
                )
            })
            .collect();
        let member_ids: Vec<MemberId> = model.members().iter().map(|m| m.id).collect();
        let member_ref_vecs: Vec<Vec3> = model.members().iter().map(|m| m.ref_vec).collect();

        let node_supports: Vec<Option<SupportSpec>> = model
            .nodes()
            .iter()
            .map(|n| model.support(n.id).copied())
            .collect();

        let node_loads: Vec<Option<NodalLoadSpec>> = model
            .nodes()
            .iter()
            .map(|n| model.nodal_load(n.id).copied())
            .collect();

        let member_loads: Vec<Option<MemberUniformLoad3D>> = model
            .members()
            .iter()
            .map(|m| model.member_uniform_load(m.id).copied())
            .collect();

        let member_point_loads: Vec<Vec<MemberPointLoad3D>> = model
            .members()
            .iter()
            .map(|m| model.member_point_loads_for(m.id))
            .collect();

        let member_sections: Vec<MemberSection> = model
            .members()
            .iter()
            .map(|m| {
                let area = m.section.area();
                let iy = m.section.iy();
                let iz = m.section.iz();
                let j = m.section.j();
                let (wy, wz) = compute_section_moduli(model, m, area, iy, iz);
                MemberSection { area, iy, iz, j, wy, wz }
            })
            .collect();

        // Shell display quads.  A shell whose corners cannot be resolved to
        // scene nodes is skipped (the model validates its own references, so
        // this is defensive only).
        let shells: Vec<ShellQuad> = model
            .shells()
            .iter()
            .filter_map(|shell| {
                let mut nodes = [0usize; 4];
                for (slot, &node) in shell.nodes.iter().enumerate() {
                    nodes[slot] = model.node_index(node)?;
                }
                let corners = [
                    node_positions[nodes[0]],
                    node_positions[nodes[1]],
                    node_positions[nodes[2]],
                    node_positions[nodes[3]],
                ];
                Some(ShellQuad {
                    id: shell.id,
                    nodes,
                    corners,
                    normal: quad_normal(&corners),
                })
            })
            .collect();

        let diagram_loads = MemberLoadSet::from_case(model, model.active_case());

        // Active-case pressures, parallel to the shells (same storage order).
        let shell_pressures: Vec<Option<f64>> = model
            .shells()
            .iter()
            .map(|shell| model.shell_pressure(shell.id))
            .collect();

        // Solid display cells.  Both kinds share one id space; a solid whose
        // nodes cannot be resolved is skipped (defensive, the model validates).
        let mut solids: Vec<SolidCell> = Vec::new();
        for solid in model.solid_tet4s() {
            let mut nodes = [0usize; 8];
            let mut ok = true;
            for (slot, &node) in solid.nodes.iter().enumerate() {
                match model.node_index(node) {
                    Some(index) => nodes[slot] = index,
                    None => {
                        ok = false;
                        break;
                    }
                }
            }
            if !ok {
                continue;
            }
            let mut corners = [[0.0; 3]; 8];
            for slot in 0..4 {
                corners[slot] = node_positions[nodes[slot]];
            }
            solids.push(SolidCell {
                id: solid.id,
                kind: EditSolidKind::Tet4,
                nodes,
                corners,
            });
        }
        for solid in model.solid_hex8s() {
            let mut nodes = [0usize; 8];
            let mut ok = true;
            for (slot, &node) in solid.nodes.iter().enumerate() {
                match model.node_index(node) {
                    Some(index) => nodes[slot] = index,
                    None => {
                        ok = false;
                        break;
                    }
                }
            }
            if !ok {
                continue;
            }
            let mut corners = [[0.0; 3]; 8];
            for slot in 0..8 {
                corners[slot] = node_positions[nodes[slot]];
            }
            solids.push(SolidCell {
                id: solid.id,
                kind: EditSolidKind::Hex8,
                nodes,
                corners,
            });
        }

        Self {
            node_positions,
            node_ids,
            member_nodes,
            member_ids,
            member_ref_vecs,
            node_supports,
            node_loads,
            member_loads,
            member_point_loads,
            member_sections,
            shells,
            shell_pressures,
            selected_shell: None,
            solids,
            selected_solid: None,
            diagram_loads,
        }
    }

    /// Replace the load set the section-force sampler uses.
    ///
    /// Callers that display a solved result pass that result's effective
    /// loads ([`MemberLoadSet::from_case`] or [`MemberLoadSet::from_terms`]),
    /// so a combination's diagrams are sampled with the combination's
    /// factored loads rather than the active editing case's.
    pub fn set_diagram_loads(&mut self, loads: MemberLoadSet) {
        self.diagram_loads = loads;
    }

    /// The load set the section-force sampler currently uses.
    pub fn diagram_loads(&self) -> &MemberLoadSet {
        &self.diagram_loads
    }

    /// Number of nodes.
    pub fn n_nodes(&self) -> usize {
        self.node_positions.len()
    }

    /// Number of members.
    pub fn n_members(&self) -> usize {
        self.member_nodes.len()
    }

    /// Number of shell elements.
    pub fn n_shells(&self) -> usize {
        self.shells.len()
    }

    /// The shell at `index`, if any.
    pub fn shell_quad(&self, index: usize) -> Option<&ShellQuad> {
        self.shells.get(index)
    }

    /// Look up the Vec index for a stable shell ID.
    pub fn shell_index(&self, id: ShellId) -> Option<usize> {
        self.shells.iter().position(|q| q.id == id)
    }

    /// Flat triangle list of every shell quad (two per shell).
    ///
    /// Used by tests and by any renderer that wants the raw triangles; the GPU
    /// path walks [`shells`](Self::shells) directly so it can attach per-corner
    /// contour colours.
    pub fn shell_triangles(&self) -> Vec<[Vec3; 3]> {
        self.shells.iter().flat_map(|q| q.triangles()).collect()
    }

    /// Mark `id` as the (view-only) selected shell, or clear with `None`.
    pub fn set_selected_shell(&mut self, id: Option<ShellId>) {
        self.selected_shell = id;
    }

    /// Pressure (N/m²) on the shell at `index` in the active case.
    pub fn shell_pressure(&self, index: usize) -> Option<f64> {
        self.shell_pressures.get(index).copied().flatten()
    }

    /// World-space arrow (base → tip) visualising the pressure on the shell at
    /// `index`, or `None` when that shell carries no (non-zero) pressure.
    ///
    /// The shaft starts at the quad's centroid and points along
    /// `sign(pressure) · normal` — a positive pressure along the element's
    /// positive normal (its counter-clockwise node order), a negative one
    /// against it.  The length is a fixed fraction of the scene's bounding-box
    /// diagonal, so the glyph stays legible at any model scale.
    pub fn shell_pressure_arrow(&self, index: usize) -> Option<[Vec3; 2]> {
        let quad = self.shells.get(index)?;
        let pressure = self.shell_pressure(index)?;
        if pressure == 0.0 || !pressure.is_finite() {
            return None;
        }
        if quad.normal == [0.0; 3] {
            return None;
        }
        let (min, max) = self.bounding_box();
        let diag = (max[0] - min[0])
            .hypot(max[1] - min[1])
            .hypot(max[2] - min[2])
            .max(1e-9);
        let len = SHELL_PRESSURE_ARROW_FRACTION * diag;
        let base = quad.centre();
        let mut tip = [0.0; 3];
        for axis in 0..3 {
            tip[axis] = base[axis] + pressure.signum() * len * quad.normal[axis];
        }
        Some([base, tip])
    }

    /// Is this shell the selected one?  Always `false` while nothing is
    /// selected — the renderer uses this for the highlight.
    pub fn is_shell_selected(&self, id: ShellId) -> bool {
        self.selected_shell == Some(id)
    }

    /// Number of solid elements.
    pub fn n_solids(&self) -> usize {
        self.solids.len()
    }

    /// The solid at `index`, if any.
    pub fn solid_cell(&self, index: usize) -> Option<&SolidCell> {
        self.solids.get(index)
    }

    /// Look up the Vec index for a stable solid ID.
    pub fn solid_index(&self, id: SolidId) -> Option<usize> {
        self.solids.iter().position(|cell| cell.id == id)
    }

    /// Flat triangle list of every solid's boundary (outward winding).
    pub fn solid_triangles(&self) -> Vec<[Vec3; 3]> {
        self.solids
            .iter()
            .flat_map(|cell| cell.triangles())
            .collect()
    }

    /// Mark `id` as the (view-only) selected solid, or clear with `None`.
    pub fn set_selected_solid(&mut self, id: Option<SolidId>) {
        self.selected_solid = id;
    }

    /// Is this solid the selected one?
    pub fn is_solid_selected(&self, id: SolidId) -> bool {
        self.selected_solid == Some(id)
    }

    /// Look up the Vec index for a stable node ID.
    pub fn node_index(&self, id: NodeId) -> Option<usize> {
        self.node_ids.iter().position(|&nid| nid == id)
    }

    /// Look up the Vec index for a stable member ID.
    pub fn member_index(&self, id: MemberId) -> Option<usize> {
        self.member_ids.iter().position(|&mid| mid == id)
    }

    /// Section stiffness properties for the member at `member_idx`.
    ///
    /// Returns `None` for an out-of-range index or a scene that predates the
    /// section data (empty `member_sections`).
    pub fn member_section(&self, member_idx: usize) -> Option<MemberSection> {
        self.member_sections.get(member_idx).copied()
    }

    /// Axis-aligned bounding box of the display geometry.
    ///
    /// Covers the node positions **and** every shell quad's corners, so a
    /// shells-only model (nodes + shells, no members) is not treated as empty
    /// and fit-to-view has a real extent.  Returns `([0;3],[0;3])` for an
    /// empty scene.
    pub fn bounding_box(&self) -> (Vec3, Vec3) {
        if self.node_positions.is_empty() && self.shells.is_empty() && self.solids.is_empty() {
            return ([0.0; 3], [0.0; 3]);
        }
        let mut min = [f64::INFINITY; 3];
        let mut max = [f64::NEG_INFINITY; 3];
        let mut include = |p: &Vec3| {
            for i in 0..3 {
                if p[i] < min[i] {
                    min[i] = p[i];
                }
                if p[i] > max[i] {
                    max[i] = p[i];
                }
            }
        };
        for p in &self.node_positions {
            include(p);
        }
        for quad in &self.shells {
            for corner in &quad.corners {
                include(corner);
            }
        }
        for cell in &self.solids {
            for corner in cell.used_corners() {
                include(corner);
            }
        }
        (min, max)
    }

    /// Range `[min, max]` of `dot(normal, p)` over the node positions — i.e.
    /// the span a section-cut plane can sweep along `normal`.
    ///
    /// Used to clamp / centre the section-cut offset relative to the model.
    /// Returns `(0, 0)` for an empty scene or a zero / non-finite normal.
    pub fn projection_range(&self, normal: [f64; 3]) -> (f64, f64) {
        let len = (normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]).sqrt();
        if self.node_positions.is_empty() || !len.is_finite() || len <= 1e-12 {
            return (0.0, 0.0);
        }
        let n = [normal[0] / len, normal[1] / len, normal[2] / len];
        let mut min = f64::INFINITY;
        let mut max = f64::NEG_INFINITY;
        for &p in &self.node_positions {
            let d = n[0] * p[0] + n[1] * p[1] + n[2] * p[2];
            if d < min {
                min = d;
            }
            if d > max {
                max = d;
            }
        }
        (min, max)
    }

    /// Compute deformed node positions: `original + scale * displacement`.
    ///
    /// This is a **read-only** operation — it does not modify any stored data.
    /// Non-finite displacements produce the original position.
    pub fn deformed_positions(&self, displacements: &[f64], scale: f64) -> Vec<Vec3> {
        self.node_positions
            .iter()
            .enumerate()
            .map(|(i, &pos)| {
                let base = i * 6;
                if base + 2 >= displacements.len() {
                    return pos;
                }
                let dx = displacements[base];
                let dy = displacements[base + 1];
                let dz = displacements[base + 2];
                if !dx.is_finite() || !dy.is_finite() || !dz.is_finite() {
                    return pos;
                }
                [
                    pos[0] + scale * dx,
                    pos[1] + scale * dy,
                    pos[2] + scale * dz,
                ]
            })
            .collect()
    }

    /// Deformed corners of shell `shell_idx`: `corner + scale · u(node)`.
    ///
    /// # Approximation
    ///
    /// The display uses the **four corner translations only** (a linear /
    /// piecewise-linear corner interpolation across the two triangles).  It is
    /// *not* the flat-shell element's internal displacement field, which also
    /// carries rotations and a Mindlin through-thickness term.  A flat quad
    /// stays flat under corner interpolation, so this is the right level of
    /// detail for a display surface.
    ///
    /// Non-finite or missing DOFs keep the undeformed corner (matching
    /// [`deformed_positions`](Self::deformed_positions)).  Returns `None` only
    /// for an out-of-range shell index.
    pub fn deformed_shell_corners(
        &self,
        shell_idx: usize,
        displacements: &[f64],
        scale: f64,
    ) -> Option<[Vec3; 4]> {
        let quad = self.shells.get(shell_idx)?;
        let mut corners = quad.corners;
        for (slot, &node) in quad.nodes.iter().enumerate() {
            let base = node * 6;
            if base + 2 >= displacements.len() {
                continue;
            }
            let d = [
                displacements[base],
                displacements[base + 1],
                displacements[base + 2],
            ];
            if !d.iter().all(|v| v.is_finite()) || !scale.is_finite() {
                continue;
            }
            for axis in 0..3 {
                corners[slot][axis] = quad.corners[slot][axis] + scale * d[axis];
            }
        }
        Some(corners)
    }

    /// Deformed corners of solid `solid_idx`: `corner + scale · u(node)`.
    ///
    /// Uses the corner translations only (a piecewise-linear display of the
    /// element), like [`deformed_shell_corners`](Self::deformed_shell_corners).
    /// Non-finite or missing DOFs keep the undeformed corner.
    pub fn deformed_solid_corners(
        &self,
        solid_idx: usize,
        displacements: &[f64],
        scale: f64,
    ) -> Option<[Vec3; 8]> {
        let cell = self.solids.get(solid_idx)?;
        let mut corners = cell.corners;
        for slot in 0..cell.vertex_count() {
            let node = cell.nodes[slot];
            let base = node * 6;
            if base + 2 >= displacements.len() {
                continue;
            }
            let d = [
                displacements[base],
                displacements[base + 1],
                displacements[base + 2],
            ];
            if !d.iter().all(|v| v.is_finite()) || !scale.is_finite() {
                continue;
            }
            for axis in 0..3 {
                corners[slot][axis] = cell.corners[slot][axis] + scale * d[axis];
            }
        }
        Some(corners)
    }

    /// Shell contour over this scene's shell nodes, from per-node `values`.
    ///
    /// A node that is **not** a corner of any shell, or whose value is missing
    /// / non-finite, is reported as `values[i] = NaN` with
    /// `has_shell[i] = false` — the [`FrameShellContour`] no-data policy.  A
    /// consumer must skip such a node (see [`FrameShellContour::value`]) and
    /// paint a no-data colour at most; mapping `NaN` to `0.0` would show "no
    /// data" as "zero stress".
    ///
    /// Returns `None` when the scene has no shells (there is then no shell
    /// field to contour).
    pub fn shell_contour(&self, values: &[f64]) -> Option<FrameShellContour> {
        if self.shells.is_empty() {
            return None;
        }
        let n = self.node_positions.len();
        let mut field_values = vec![f64::NAN; n];
        let mut has_shell = vec![false; n];
        for quad in &self.shells {
            for &node in &quad.nodes {
                if node >= n {
                    continue;
                }
                // `has_shell` means "usable shell data at this node": an
                // incident shell with a finite value.  Keeping it false for a
                // non-finite value makes `FrameShellContour::value` the single
                // skip API for consumers.
                if let Some(v) = values.get(node).copied().filter(|v| v.is_finite()) {
                    field_values[node] = v;
                    has_shell[node] = true;
                }
            }
        }
        let mut contour = FrameShellContour {
            values: field_values,
            max: f64::NAN,
            min: f64::NAN,
            has_shell,
        };
        if let Some((lo, hi)) = contour.finite_range() {
            contour.min = lo;
            contour.max = hi;
        }
        Some(contour)
    }

    /// Member midpoint (world coordinates).
    pub fn member_midpoint(&self, member_idx: usize) -> Option<Vec3> {
        let (ni, nj) = self.member_nodes.get(member_idx).copied()?;
        let pi = self.node_positions.get(ni)?;
        let pj = self.node_positions.get(nj)?;
        Some([
            (pi[0] + pj[0]) * 0.5,
            (pi[1] + pj[1]) * 0.5,
            (pi[2] + pj[2]) * 0.5,
        ])
    }

    /// Member length.
    pub fn member_length(&self, member_idx: usize) -> Option<f64> {
        let (ni, nj) = self.member_nodes.get(member_idx).copied()?;
        let pi = self.node_positions.get(ni)?;
        let pj = self.node_positions.get(nj)?;
        let d = [pj[0] - pi[0], pj[1] - pi[1], pj[2] - pi[2]];
        Some(d[0].hypot(d[1]).hypot(d[2]))
    }

    /// Local-axis triple `(x_hat, y_hat, z_hat)` for a member.
    ///
    /// Uses the identical convention to
    /// [`FrameAnalysisResult3D::member_local_axes`] so that diagram offsets
    /// and deformation directions agree with the solver's local end forces:
    /// `x_hat = (p_j − p_i)/L`, `z_hat = (x_hat × ref)/|·|`, `y_hat = z_hat × x_hat`.
    ///
    /// Returns `None` for an invalid member, zero length, or a reference vector
    /// parallel to the member axis.
    #[allow(clippy::type_complexity)]
    pub fn member_local_axes(&self, member_idx: usize) -> Option<([f64; 3], [f64; 3], [f64; 3])> {
        let (ni, nj) = *self.member_nodes.get(member_idx)?;
        let pi = *self.node_positions.get(ni)?;
        let pj = *self.node_positions.get(nj)?;
        let ref_vec = *self.member_ref_vecs.get(member_idx)?;

        let dx = pj[0] - pi[0];
        let dy = pj[1] - pi[1];
        let dz = pj[2] - pi[2];
        let l = dx.hypot(dy).hypot(dz);
        if !l.is_finite() || l <= 1e-12 {
            return None;
        }
        let x_hat = [dx / l, dy / l, dz / l];

        let cross = [
            x_hat[1] * ref_vec[2] - x_hat[2] * ref_vec[1],
            x_hat[2] * ref_vec[0] - x_hat[0] * ref_vec[2],
            x_hat[0] * ref_vec[1] - x_hat[1] * ref_vec[0],
        ];
        let cross_norm = cross[0].hypot(cross[1]).hypot(cross[2]);
        let ref_norm = ref_vec[0].hypot(ref_vec[1]).hypot(ref_vec[2]);
        let tol = 1e-12 * ref_norm.max(1.0);
        if !cross_norm.is_finite() || cross_norm <= tol {
            return None;
        }
        let z_hat = [
            cross[0] / cross_norm,
            cross[1] / cross_norm,
            cross[2] / cross_norm,
        ];
        let y_hat = [
            z_hat[1] * x_hat[2] - z_hat[2] * x_hat[1],
            z_hat[2] * x_hat[0] - z_hat[0] * x_hat[2],
            z_hat[0] * x_hat[1] - z_hat[1] * x_hat[0],
        ];
        Some((x_hat, y_hat, z_hat))
    }

    /// Sample the internal section forces `N / V / M` at normalized position
    /// `xi ∈ [0, 1]` along member `member_idx`, using the scene's currently
    /// resolved [`diagram_loads`](Self::diagram_loads).
    ///
    /// # Method
    ///
    /// The 3D solver exposes only **member-local end forces** (12 values) and
    /// member loads, not a section-force sampler (the crate's
    /// `section_forces` lives on the 2D `FrameAnalysisResult`).  This routine
    /// therefore recovers the internal forces from statics of the left segment
    /// `[0, x]`, using the local end force `g` at end `i` from
    /// [`FrameAnalysisResult3D::member_end_forces`] plus the distributed and
    /// point loads resolved for the **displayed** result.  It reproduces
    /// `beam_fem::BeamSolver::element_section_forces` exactly for the local
    /// `x–y` plane and extends it to the `x–z` plane via the right-hand rule.
    ///
    /// # Errors / edge cases
    ///
    /// Returns `None` if the member index is invalid, has zero length, or has
    /// no end forces in `result`.  Non-finite load components are ignored.
    pub fn member_section_forces(
        &self,
        member_idx: usize,
        xi: f64,
        result: &FrameAnalysisResult3D,
    ) -> Option<SectionForces3D> {
        self.member_section_forces_with_loads(member_idx, xi, result, &self.diagram_loads)
    }

    /// Sample the section forces with an **explicit** load set.
    ///
    /// Identical to [`member_section_forces`](Self::member_section_forces)
    /// except that the resolved loads are passed in, which keeps the
    /// displayed result and its load set visibly coupled (a case's own loads,
    /// or a combination's factored sum).
    pub fn member_section_forces_with_loads(
        &self,
        member_idx: usize,
        xi: f64,
        result: &FrameAnalysisResult3D,
        loads: &MemberLoadSet,
    ) -> Option<SectionForces3D> {
        let uniform = loads.uniform.get(member_idx).copied().flatten();
        let point = loads
            .point
            .get(member_idx)
            .map(Vec::as_slice)
            .unwrap_or(&[]);
        self.section_forces_from_loads(member_idx, xi, result, uniform, point)
    }

    /// Shared statics recovery for the two public samplers.
    fn section_forces_from_loads(
        &self,
        member_idx: usize,
        xi: f64,
        result: &FrameAnalysisResult3D,
        uniform: Option<MemberUniformLoad3D>,
        point_loads: &[MemberPointLoad3D],
    ) -> Option<SectionForces3D> {
        let length = self.member_length(member_idx)?;
        let g = result.member_end_forces(member_idx).ok()?;
        section_forces_at(length, g, xi, uniform, point_loads)
    }

    /// Sample a member's **deformed** shape at normalized position
    /// `xi ∈ [0, 1]`.
    ///
    /// Interpolates the member's nodal translations and rotations using cubic
    /// Hermite shape functions in each bending plane and linear interpolation
    /// axially, then transforms the local displacement back to world axes and
    /// adds `scale ×` displacement to the undeformed point:
    ///
    /// ```text
    /// d(ξ) = (1−ξ)·u_i + ξ·u_j                              (axial, linear)
    /// v(ξ) = H₁ v_i + H₂·L·θz_i + H₃ v_j + H₄·L·θz_j        (x–y plane)
    /// w(ξ) = H₁ w_i − H₂·L·θy_i + H₃ w_j − H₄·L·θy_j        (x–z plane,
    ///                                                        θy = −dw/dx)
    /// ```
    ///
    /// `θz = +dv/dx` and `θy = −dw/dx` are the solver's rotation conventions.
    /// Returns `None` for an invalid member, degenerate axes, or a
    /// displacement vector too short to cover the member's end nodes.
    /// Non-finite nodal DOFs are treated as zero.
    pub fn member_deformed_point(
        &self,
        member_idx: usize,
        xi: f64,
        displacements: &[f64],
        scale: f64,
    ) -> Option<Vec3> {
        let (ni, nj) = *self.member_nodes.get(member_idx)?;
        let pi = *self.node_positions.get(ni)?;
        let pj = *self.node_positions.get(nj)?;
        let length = self.member_length(member_idx)?;
        if !length.is_finite() || length <= 1e-12 {
            return None;
        }
        let (x_hat, y_hat, z_hat) = self.member_local_axes(member_idx)?;

        // Nodal translations and rotations at ends i and j (global).
        let get = |idx: usize| -> Option<([f64; 3], [f64; 3])> {
            let base = idx.checked_mul(6)?;
            if base + 5 >= displacements.len() {
                return None;
            }
            let fin = |v: f64| if v.is_finite() { v } else { 0.0 };
            let u = [
                fin(displacements[base]),
                fin(displacements[base + 1]),
                fin(displacements[base + 2]),
            ];
            let r = [
                fin(displacements[base + 3]),
                fin(displacements[base + 4]),
                fin(displacements[base + 5]),
            ];
            Some((u, r))
        };
        let (u_i, r_i) = get(ni)?;
        let (u_j, r_j) = get(nj)?;

        let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

        // Local nodal components.
        let (au_i, av_i, aw_i) = (dot(u_i, x_hat), dot(u_i, y_hat), dot(u_i, z_hat));
        let (au_j, av_j, aw_j) = (dot(u_j, x_hat), dot(u_j, y_hat), dot(u_j, z_hat));
        let thz_i = dot(r_i, z_hat);
        let thz_j = dot(r_j, z_hat);
        let thy_i = dot(r_i, y_hat);
        let thy_j = dot(r_j, y_hat);

        let xi = xi.clamp(0.0, 1.0);
        let (x2, x3) = (xi * xi, xi * xi * xi);
        let h1 = 1.0 - 3.0 * x2 + 2.0 * x3;
        let h2 = xi - 2.0 * x2 + x3;
        let h3 = 3.0 * x2 - 2.0 * x3;
        let h4 = -x2 + x3;

        let axial = (1.0 - xi) * au_i + xi * au_j;
        let v = h1 * av_i + h2 * (length * thz_i) + h3 * av_j + h4 * (length * thz_j);
        let w = h1 * aw_i - h2 * (length * thy_i) + h3 * aw_j - h4 * (length * thy_j);

        // Local displacement → world vector.
        let disp = [
            axial * x_hat[0] + v * y_hat[0] + w * z_hat[0],
            axial * x_hat[1] + v * y_hat[1] + w * z_hat[1],
            axial * x_hat[2] + v * y_hat[2] + w * z_hat[2],
        ];
        let base = [
            pi[0] + xi * (pj[0] - pi[0]),
            pi[1] + xi * (pj[1] - pi[1]),
            pi[2] + xi * (pj[2] - pi[2]),
        ];
        Some([
            base[0] + scale * disp[0],
            base[1] + scale * disp[1],
            base[2] + scale * disp[2],
        ])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn dummy_scene() -> ViewportScene {
        ViewportScene {
            node_positions: vec![[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 3.0, 0.0]],
            node_ids: vec![NodeId(0), NodeId(1), NodeId(2)],
            member_nodes: vec![(0, 1), (0, 2)],
            member_ids: vec![MemberId(0), MemberId(1)],
            member_ref_vecs: vec![[0.0, 0.0, 1.0], [0.0, 0.0, 1.0]],
            node_supports: vec![None, None, None],
            node_loads: vec![None, None, None],
            member_loads: vec![None, None],
            member_point_loads: vec![vec![], vec![]],
            member_sections: vec![MemberSection::default(), MemberSection::default()],
            shells: vec![],
            shell_pressures: vec![],
            selected_shell: None,
            solids: vec![],
            selected_solid: None,
            diagram_loads: MemberLoadSet::default(),
        }
    }

    #[test]
    fn bounding_box() {
        let s = dummy_scene();
        let (min, max) = s.bounding_box();
        assert_eq!(min, [0.0, 0.0, 0.0]);
        assert_eq!(max, [2.0, 3.0, 0.0]);
    }

    #[test]
    fn empty_bounding_box() {
        let s = ViewportScene {
            node_positions: vec![],
            node_ids: vec![],
            member_nodes: vec![],
            member_ids: vec![],
            member_ref_vecs: vec![],
            node_supports: vec![],
            node_loads: vec![],
            member_loads: vec![],
            member_point_loads: vec![],
            member_sections: vec![],
            shells: vec![],
            shell_pressures: vec![],
            selected_shell: None,
            solids: vec![],
            selected_solid: None,
            diagram_loads: MemberLoadSet::default(),
        };
        let (min, max) = s.bounding_box();
        assert_eq!(min, [0.0; 3]);
        assert_eq!(max, [0.0; 3]);
    }

    #[test]
    fn projection_range_axis_aligned() {
        let s = dummy_scene();
        // Nodes at (0,0,0), (2,0,0), (0,3,0).
        assert_eq!(s.projection_range([1.0, 0.0, 0.0]), (0.0, 2.0));
        assert_eq!(s.projection_range([0.0, 1.0, 0.0]), (0.0, 3.0));
        // Flat along Z: a degenerate [0, 0] span.
        assert_eq!(s.projection_range([0.0, 0.0, 1.0]), (0.0, 0.0));
        // The normal is normalised internally.
        assert_eq!(s.projection_range([0.0, 0.0, 5.0]), (0.0, 0.0));
        assert_eq!(s.projection_range([2.0, 0.0, 0.0]), (0.0, 2.0));
    }

    #[test]
    fn projection_range_empty_and_degenerate() {
        let s = ViewportScene {
            node_positions: vec![],
            node_ids: vec![],
            member_nodes: vec![],
            member_ids: vec![],
            member_ref_vecs: vec![],
            node_supports: vec![],
            node_loads: vec![],
            member_loads: vec![],
            member_point_loads: vec![],
            member_sections: vec![],
            shells: vec![],
            shell_pressures: vec![],
            selected_shell: None,
            solids: vec![],
            selected_solid: None,
            diagram_loads: MemberLoadSet::default(),
        };
        assert_eq!(s.projection_range([1.0, 0.0, 0.0]), (0.0, 0.0));
        let d = dummy_scene();
        assert_eq!(d.projection_range([0.0, 0.0, 0.0]), (0.0, 0.0));
        assert_eq!(d.projection_range([f64::NAN, 0.0, 0.0]), (0.0, 0.0));
    }

    #[test]
    fn deformed_zero_scale_is_original() {
        let s = dummy_scene();
        let disp = vec![
            0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0,
        ];
        let deformed = s.deformed_positions(&disp, 0.0);
        assert_eq!(deformed, s.node_positions);
    }

    #[test]
    fn deformed_nonzero_scale() {
        let s = dummy_scene();
        let disp = vec![
            1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0,
        ];
        let deformed = s.deformed_positions(&disp, 10.0);
        assert_eq!(deformed[0], [10.0, 0.0, 0.0]);
        assert_eq!(deformed[1], [2.0, 0.0, 0.0]);
    }

    #[test]
    fn deformed_does_not_modify_original() {
        let s = dummy_scene();
        let original = s.node_positions.clone();
        let disp = vec![
            1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0,
        ];
        let _ = s.deformed_positions(&disp, 100.0);
        assert_eq!(s.node_positions, original);
    }

    #[test]
    fn non_finite_displacement_returns_original() {
        let s = dummy_scene();
        let disp = vec![
            f64::NAN,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        ];
        let deformed = s.deformed_positions(&disp, 1.0);
        assert_eq!(deformed[0], [0.0, 0.0, 0.0]);
    }

    #[test]
    fn member_length_correct() {
        let s = dummy_scene();
        assert!((s.member_length(0).unwrap() - 2.0).abs() < 1e-15);
        assert!((s.member_length(1).unwrap() - 3.0).abs() < 1e-15);
    }

    #[test]
    fn node_index_lookup() {
        let s = dummy_scene();
        assert_eq!(s.node_index(NodeId(0)), Some(0));
        assert_eq!(s.node_index(NodeId(2)), Some(2));
        assert_eq!(s.node_index(NodeId(99)), None);
    }

    #[test]
    fn member_index_lookup() {
        let s = dummy_scene();
        assert_eq!(s.member_index(MemberId(0)), Some(0));
        assert_eq!(s.member_index(MemberId(99)), None);
    }

    // ── Section-force sampler ──────────────────────────────────────────

    /// Cantilever along +X (so local y = +Y for `ref = (0, 1, 0)`).
    fn cantilever(l: f64) -> (EditModel, crate::edit_model::MemberId) {
        let mut m = EditModel::new();
        let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
        let n1 = m.add_node(l, 0.0, 0.0).unwrap();
        let mem = m.add_member(n0, n1).unwrap();
        m.set_member_ref_vec(mem, [0.0, 1.0, 0.0]).unwrap();
        m.fix_node(n0).unwrap();
        (m, mem)
    }

    /// Uniform local `-y` load (downward): analytical `V_y(x) = q(L−x)`,
    /// `M_z(x) = −q(L−x)²/2`, `N = 0` — the same case as the crate's
    /// `beam_section_forces::test_section_forces_cantilever_udl`.
    #[test]
    fn section_forces_cantilever_udl() {
        let l = 2.0;
        let q = 1000.0;
        let (mut m, mem) = cantilever(l);
        m.set_member_uniform_load(mem, MemberUniformLoad3D::new(0.0, -q, 0.0))
            .unwrap();

        let scene = ViewportScene::from_edit_model(&m);
        let res = m.to_frame_model().unwrap().solve().unwrap();

        for &xi in &[0.0, 0.25, 0.5, 0.75, 1.0] {
            let x = xi * l;
            let f = scene.member_section_forces(0, xi, &res).unwrap();
            assert!(f.n.abs() < 1e-9, "N at xi={xi}: {}", f.n);
            assert!(
                (f.vy - q * (l - x)).abs() < 1e-7 * q * l,
                "Vy at xi={xi}: {} vs {}",
                f.vy,
                q * (l - x)
            );
            assert!(
                (f.mz + q * (l - x).powi(2) / 2.0).abs() < 1e-7 * q * l * l,
                "Mz at xi={xi}: {} vs {}",
                f.mz,
                -q * (l - x).powi(2) / 2.0
            );
            assert!(f.vz.abs() < 1e-9);
            assert!(f.my.abs() < 1e-9);
        }
    }

    /// Axial tip tension: `N(x) = +P` (tension positive) everywhere.
    #[test]
    fn section_forces_cantilever_axial_tension() {
        let l = 2.0;
        let p = 500.0;
        let (mut m, _mem) = cantilever(l);
        let n1 = m.nodes()[1].id;
        m.set_nodal_load(n1, NodalLoadSpec::new(p, 0.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();

        let scene = ViewportScene::from_edit_model(&m);
        let res = m.to_frame_model().unwrap().solve().unwrap();

        for &xi in &[0.0, 0.5, 1.0] {
            let f = scene.member_section_forces(0, xi, &res).unwrap();
            assert!((f.n - p).abs() < 1e-9 * p.max(1.0), "N at xi={xi}: {}", f.n);
            assert!(f.vy.abs() < 1e-9);
            assert!(f.mz.abs() < 1e-9);
        }
    }

    /// Interior point load: shear jumps by the applied load, moment is
    /// continuous. Mirrors the crate's `test_section_forces_interior_point_force`.
    #[test]
    fn section_forces_interior_point_load_jump() {
        let l = 2.0;
        let p = 1000.0;
        let (mut m, _mem) = cantilever(l);
        let mem = m.members()[0].id;
        m.add_member_point_load(mem, MemberPointLoad3D::new(0.5, 0.0, -p, 0.0))
            .unwrap();

        let scene = ViewportScene::from_edit_model(&m);
        let res = m.to_frame_model().unwrap().solve().unwrap();

        // Left of the load: V = +p, M = −p(L/2 − x).
        for &xi in &[0.0, 0.25] {
            let x = xi * l;
            let f = scene.member_section_forces(0, xi, &res).unwrap();
            assert!((f.vy - p).abs() < 1e-6 * p, "Vy left at xi={xi}: {}", f.vy);
            assert!(
                (f.mz + p * (l / 2.0 - x)).abs() < 1e-6 * p * l,
                "Mz left at xi={xi}: {}",
                f.mz
            );
        }
        // Right of the load: the force has been shed; V and M are zero.
        for &xi in &[0.75, 1.0] {
            let f = scene.member_section_forces(0, xi, &res).unwrap();
            assert!(f.vy.abs() < 1e-6 * p, "Vy right at xi={xi}: {}", f.vy);
            assert!(f.mz.abs() < 1e-6 * p * l, "Mz right at xi={xi}: {}", f.mz);
        }
    }

    // ── Combination load set (T2) ──────────────────────────────────────

    /// Two UDL load cases on one cantilever: DL (`q = −1000`) and LL
    /// (`q = −3000`), local `−y`, with the model viewing DL.
    fn two_case_udl_cantilever() -> (EditModel, LoadCaseId, LoadCaseId) {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(2.0, 0.0, 0.0).unwrap();
        let mem = m.add_member(a, b).unwrap();
        m.set_member_ref_vec(mem, [0.0, 1.0, 0.0]).unwrap();
        m.fix_node(a).unwrap();
        m.set_member_uniform_load(mem, MemberUniformLoad3D::new(0.0, -1000.0, 0.0))
            .unwrap();
        let ll = m.add_load_case("LL").unwrap();
        m.set_active_case(ll).unwrap();
        m.set_member_uniform_load(mem, MemberUniformLoad3D::new(0.0, -3000.0, 0.0))
            .unwrap();
        m.set_active_case(LoadCaseId(0)).unwrap();
        (m, LoadCaseId(0), ll)
    }

    fn solve_case(m: &EditModel, case: LoadCaseId) -> FrameAnalysisResult3D {
        m.to_frame_model_for_case(case).unwrap().solve().unwrap()
    }

    /// Halving the only term must halve every sampled ordinate.  The old
    /// sampler read the **active** case's full UDL, so it produced a wrong
    /// (not half) moment even though the end forces were halved.
    #[test]
    fn combination_half_factor_halves_the_diagram_ordinates() {
        let (m, dl, _ll) = two_case_udl_cantilever();
        let res = solve_case(&m, dl);
        let scene = ViewportScene::from_edit_model(&m);

        let full = scene.member_section_forces(0, 0.5, &res).unwrap();
        let half_res = FrameAnalysisResult3D::superpose(&[(&res, 0.5)]).unwrap();
        let half_loads = MemberLoadSet::from_terms(&m, &[(dl, 0.5)]);
        let half = scene
            .member_section_forces_with_loads(0, 0.5, &half_res, &half_loads)
            .unwrap();

        for (got, want) in [
            (half.n, 0.5 * full.n),
            (half.vy, 0.5 * full.vy),
            (half.mz, 0.5 * full.mz),
        ] {
            assert!(
                (got - want).abs() <= 1e-9 * (1.0 + want.abs()),
                "half-factor ordinate {got} != {want}"
            );
        }

        // Using the active case's (unfactored) UDL with the same end forces is
        // demonstrably wrong — this is exactly the old behaviour.
        let naive = scene.member_section_forces(0, 0.5, &half_res).unwrap();
        assert!(
            (naive.mz - half.mz).abs() > 1e-6 * (1.0 + half.mz.abs()),
            "active-case loads must not reproduce the combination: {} vs {}",
            naive.mz,
            half.mz
        );
    }

    /// Mixed factors must sample the factored loads, matching the linear
    /// combination of the individual cases' diagrams.
    #[test]
    fn combination_mixed_factors_use_the_effective_load_set() {
        let (m, dl, ll) = two_case_udl_cantilever();
        let res_dl = solve_case(&m, dl);
        let res_ll = solve_case(&m, ll);
        let scene = ViewportScene::from_edit_model(&m);

        let loads_dl = MemberLoadSet::from_case(&m, dl);
        let loads_ll = MemberLoadSet::from_case(&m, ll);
        let combo_res =
            FrameAnalysisResult3D::superpose(&[(&res_dl, 0.5), (&res_ll, 1.5)]).unwrap();
        let combo_loads = MemberLoadSet::from_terms(&m, &[(dl, 0.5), (ll, 1.5)]);

        let f_dl = scene
            .member_section_forces_with_loads(0, 0.5, &res_dl, &loads_dl)
            .unwrap();
        let f_ll = scene
            .member_section_forces_with_loads(0, 0.5, &res_ll, &loads_ll)
            .unwrap();
        let f_combo = scene
            .member_section_forces_with_loads(0, 0.5, &combo_res, &combo_loads)
            .unwrap();

        for (got, want) in [
            (f_combo.n, 0.5 * f_dl.n + 1.5 * f_ll.n),
            (f_combo.vy, 0.5 * f_dl.vy + 1.5 * f_ll.vy),
            (f_combo.mz, 0.5 * f_dl.mz + 1.5 * f_ll.mz),
        ] {
            assert!(
                (got - want).abs() <= 1e-9 * (1.0 + want.abs()),
                "mixed-factor ordinate {got} != {want}"
            );
        }

        // The active editing case (DL) has a different UDL shape than the
        // combination, so the old active-case path cannot match.
        let naive = scene.member_section_forces(0, 0.5, &combo_res).unwrap();
        assert!(
            (naive.mz - f_combo.mz).abs() > 1e-6 * (1.0 + f_combo.mz.abs()),
            "active-case loads must not reproduce the mixed combination: {} vs {}",
            naive.mz,
            f_combo.mz
        );
    }

    // ── Deformed-shape (Hermite) sampler ───────────────────────────────

    /// A single-element cantilever with a tip load is exactly cubic, so the
    /// Hermite interpolation must reproduce the analytical mid-span deflection
    /// `v(L/2) = 5·P·L³ / (48·E·I_z)`.
    #[test]
    fn deformed_curve_matches_euler_bernoulli_midspan() {
        let l = 2.0;
        let p = 1000.0;
        let e = 200e9;
        let iz = 1e-6; // default section's Iz (x–y plane bending)
        let (mut m, _mem) = cantilever(l);
        let n1 = m.nodes()[1].id;
        m.set_nodal_load(n1, NodalLoadSpec::new(0.0, p, 0.0, 0.0, 0.0, 0.0))
            .unwrap();

        let scene = ViewportScene::from_edit_model(&m);
        let res = m.to_frame_model().unwrap().solve().unwrap();

        let expected = 5.0 * p * l.powi(3) / (48.0 * e * iz);
        let mid = scene
            .member_deformed_point(0, 0.5, &res.displacements, 1.0)
            .unwrap();
        assert!((mid[0] - 1.0).abs() < 1e-12, "x: {}", mid[0]);
        assert!(
            (mid[1] - expected).abs() < 1e-9,
            "midspan deflection: {} vs {}",
            mid[1],
            expected
        );
    }

    /// The curve endpoints must coincide with the nodal deformed positions.
    #[test]
    fn deformed_curve_endpoints_match_nodes() {
        let (mut m, _mem) = cantilever(2.0);
        let n1 = m.nodes()[1].id;
        m.set_nodal_load(n1, NodalLoadSpec::new(1000.0, 500.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();

        let scene = ViewportScene::from_edit_model(&m);
        let res = m.to_frame_model().unwrap().solve().unwrap();
        let scale = 100.0;
        let nodes = scene.deformed_positions(&res.displacements, scale);

        let at0 = scene
            .member_deformed_point(0, 0.0, &res.displacements, scale)
            .unwrap();
        let at1 = scene
            .member_deformed_point(0, 1.0, &res.displacements, scale)
            .unwrap();
        for i in 0..3 {
            assert!((at0[i] - nodes[0][i]).abs() < 1e-12, "end i axis {i}");
            assert!((at1[i] - nodes[1][i]).abs() < 1e-12, "end j axis {i}");
        }
    }

    #[test]
    fn section_forces_rejects_bad_inputs() {
        let (m, _mem) = cantilever(2.0);
        let scene = ViewportScene::from_edit_model(&m);
        let res = m.to_frame_model().unwrap().solve().unwrap();
        assert!(scene.member_section_forces(99, 0.5, &res).is_none());
        assert!(
            scene
                .member_deformed_point(99, 0.5, &res.displacements, 1.0)
                .is_none()
        );
        // Too-short displacement vector.
        assert!(
            scene
                .member_deformed_point(0, 0.5, &[0.0; 3], 1.0)
                .is_none()
        );
    }

    // ── Equivalent-rectangle derivation ───────────────────────────────

    /// `A = b·h`, `I = b·h³/12`: a square section (`Iy = Iz`) must reproduce
    /// itself exactly.  `A = 0.01`, `I = A²/12 = 8.333…e-6` ⇒ `(0.1, 0.1)`.
    #[test]
    fn equivalent_rectangle_square_is_exact() {
        let i = 0.01_f64 * 0.01 / 12.0;
        let (dy, dz) = equivalent_rectangle(0.01, i, i, 10.0);
        assert!((dy - 0.1).abs() < 1e-12, "dim_y = {dy}");
        assert!((dz - 0.1).abs() < 1e-12, "dim_z = {dz}");
    }

    /// The strong axis sets the depth `h = sqrt(12·Imax/A)` and the width is
    /// `A/h`; the deep dimension is mapped to the strong axis' bending
    /// direction (Iz → local y, Iy → local z), and the rectangle reproduces
    /// that strong second moment exactly.
    #[test]
    fn equivalent_rectangle_maps_strong_axis() {
        let a = 0.02_f64;
        let h = (12.0 * 1e-3 / a).sqrt();
        let b = a / h;

        // Case A: Iz > Iy ⇒ the depth `h` runs along local y (Iz = ∫y²dA).
        let (dy, dz) = equivalent_rectangle(a, 1e-5, 1e-3, 10.0);
        assert!((dy - h).abs() < 1e-12, "dim_y {dy} vs h {h}");
        assert!((dz - b).abs() < 1e-12, "dim_z {dz} vs b {b}");
        let iz_back = dz * dy.powi(3) / 12.0;
        assert!((iz_back - 1e-3).abs() < 1e-15, "Iz reproduced = {iz_back}");
        assert!(dy > dz, "strong-axis depth should dominate here");

        // Case B: Iy > Iz ⇒ the depth runs along local z (Iy = ∫z²dA).
        let (dy2, dz2) = equivalent_rectangle(a, 1e-3, 1e-5, 10.0);
        assert!((dz2 - h).abs() < 1e-12, "dim_z {dz2} vs h {h}");
        assert!((dy2 - b).abs() < 1e-12, "dim_y {dy2} vs b {b}");
        let iy_back = dy2 * dz2.powi(3) / 12.0;
        assert!((iy_back - 1e-3).abs() < 1e-15, "Iy reproduced = {iy_back}");
    }

    /// Derivation matches the shipped default section (A=1e-3, Iy=2e-6,
    /// Iz=1e-6): the rectangle's second moment about its strong axis is `Iy`.
    #[test]
    fn equivalent_rectangle_matches_default_section() {
        let (dy, dz) = equivalent_rectangle(1e-3, 2e-6, 1e-6, 3.0);
        // Iy = dim_y·dim_z³/12 (strong axis is local z here).
        let iy = dy * dz.powi(3) / 12.0;
        assert!((iy - 2e-6).abs() < 1e-15, "Iy reproduced = {iy}");
        assert!(dy.is_finite() && dz.is_finite() && dy > 0.0 && dz > 0.0);
    }

    /// Invalid / non-finite / non-positive inputs must yield a thin finite bar,
    /// never NaN or ∞.
    #[test]
    fn equivalent_rectangle_is_nan_safe() {
        for (a, iy, iz) in [
            (f64::NAN, 1e-6, 1e-6),
            (1e-3, f64::NAN, 1e-6),
            (1e-3, 1e-6, f64::INFINITY),
            (0.0, 1e-6, 1e-6),
            (-1.0, 1e-6, 1e-6),
            (1e-3, 0.0, 0.0),
            (1e-3, -2e-6, 1e-6),
        ] {
            let (dy, dz) = equivalent_rectangle(a, iy, iz, 2.0);
            assert!(dy.is_finite() && dz.is_finite(), "inputs {a}/{iy}/{iz}");
            assert!(dy > 0.0 && dz > 0.0);
        }
        // Non-finite length also handled.
        let (dy, dz) = equivalent_rectangle(1e-3, 1e-6, 1e-6, f64::NAN);
        assert!(dy.is_finite() && dz.is_finite() && dy > 0.0);
    }

    /// A wildly large `I` is clamped so the member can't be fatter than a
    /// quarter of its own length.
    #[test]
    fn equivalent_rectangle_clamps_huge_i() {
        let l = 2.0;
        let (dy, dz) = equivalent_rectangle(1e-3, 1e300, 1e300, l);
        assert!(dy <= 0.25 * l + 1e-12, "dim_y {dy}");
        assert!(dz <= 0.25 * l + 1e-12, "dim_z {dz}");
    }

    /// `member_section` reads back the section stored by `from_edit_model`.
    #[test]
    fn member_section_readback() {
        let (m, _mem) = cantilever(2.0);
        let scene = ViewportScene::from_edit_model(&m);
        let s = scene.member_section(0).unwrap();
        assert!((s.area - 1e-3).abs() < 1e-15);
        assert!((s.iy - 2e-6).abs() < 1e-15);
        assert!((s.iz - 1e-6).abs() < 1e-15);
        assert!(scene.member_section(99).is_none());
    }

    // ── Envelope diagrams ──────────────────────────────────────────────

    /// Simply supported beam along +X (pin at `i`, roller at `j`, torsion
    /// restrained at `i`), the classic determinate member for envelope tests.
    fn simply_supported(l: f64) -> (EditModel, crate::edit_model::MemberId) {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(l, 0.0, 0.0).unwrap();
        let mem = m.add_member(a, b).unwrap();
        m.set_member_ref_vec(mem, [0.0, 1.0, 0.0]).unwrap();
        m.set_support(
            a,
            SupportSpec::custom([Some(0.0), Some(0.0), Some(0.0), Some(0.0), None, None]),
        )
        .unwrap();
        m.set_support(b, SupportSpec::pinned()).unwrap();
        (m, mem)
    }

    /// Solve one case and pair it with that case's resolved loads.
    fn envelope_source(
        m: &EditModel,
        case: LoadCaseId,
        index: usize,
        name: &str,
    ) -> EnvelopeDiagramSource {
        let result = m.to_frame_model_for_case(case).unwrap().solve().unwrap();
        EnvelopeDiagramSource {
            index,
            name: name.to_string(),
            result,
            loads: MemberLoadSet::from_case(m, case),
        }
    }

    fn assert_close(actual: f64, expected: f64) {
        let tol = 1e-9 * (1.0 + expected.abs());
        assert!(
            (actual - expected).abs() <= tol,
            "expected {expected}, got {actual} (tol {tol})"
        );
    }

    /// **The anti-pattern test.**  Source A is a UDL over the whole span,
    /// source B a point load at mid-span (`P = 0.75·q·L`).  A governs near both
    /// supports, B governs mid-span.  A renderer that draws the end-governing
    /// source's whole curve would report A at mid-span and be *below* the true
    /// envelope; this fails that bug.
    #[test]
    fn envelope_curve_switches_governing_source_mid_span() {
        let l = 10.0;
        let q = 1000.0;
        let (mut m, mem) = simply_supported(l);
        m.set_member_uniform_load(mem, MemberUniformLoad3D::new(0.0, -q, 0.0))
            .unwrap();
        let b = m.add_load_case("B").unwrap();
        m.set_active_case(b).unwrap();
        let p = 0.75 * q * l;
        m.add_member_point_load(mem, MemberPointLoad3D::new(0.5, 0.0, -p, 0.0))
            .unwrap();
        m.set_active_case(LoadCaseId(0)).unwrap();

        let sources = [
            envelope_source(&m, LoadCaseId(0), 0, "A"),
            envelope_source(&m, b, 1, "B"),
        ];
        let s = envelope_diagram(&sources, 0, DiagramComponent::Mz, 21).unwrap();
        assert_eq!(
            s.len(),
            21,
            "the mid-span point load is already on the grid"
        );
        assert_eq!(s[0].x, 0.0);
        assert_eq!(s[10].x, l / 2.0);
        assert_eq!(s[20].x, l);

        // A governs at both ends (zero moment on a tie, earliest source) …
        assert_eq!(s[0].upper_source, 0);
        assert_eq!(s[20].upper_source, 0);
        // … and B at mid-span.  *This* is what the end-governing-source bug
        // gets wrong: it would keep A and peak at q·L²/8 = 12 500.
        assert_eq!(s[10].upper_source, 1, "mid-span is governed by B");
        assert!(
            s[10].upper > 15_000.0,
            "true envelope {} must exceed A's mid-span {}",
            s[10].upper,
            12_500.0
        );
        assert_close(s[10].upper, p * l / 4.0);
        assert_close(s[10].lower, q * l * l / 8.0);

        // The governing source really switches between adjacent samples.
        let flips: Vec<usize> = s
            .windows(2)
            .enumerate()
            .filter(|(_, w)| w[0].upper_source != w[1].upper_source)
            .map(|(i, _)| i)
            .collect();
        assert_eq!(flips, vec![5, 14], "A→B at x=2.5 and B→A at x=7.5");
    }

    /// No sampled position may sit outside its own sources' range.
    #[test]
    fn envelope_curve_is_never_below_any_source() {
        let l = 10.0;
        let (mut m, mem) = simply_supported(l);
        m.set_member_uniform_load(mem, MemberUniformLoad3D::new(0.0, -1000.0, 0.0))
            .unwrap();
        let b = m.add_load_case("B").unwrap();
        m.set_active_case(b).unwrap();
        m.add_member_point_load(mem, MemberPointLoad3D::new(0.5, 0.0, -7500.0, 0.0))
            .unwrap();
        let c = m.add_load_case("C").unwrap();
        m.set_active_case(c).unwrap();
        m.add_member_point_load(mem, MemberPointLoad3D::new(0.62, 0.0, -3000.0, 0.0))
            .unwrap();
        m.set_active_case(LoadCaseId(0)).unwrap();

        let sources = [
            envelope_source(&m, LoadCaseId(0), 0, "A"),
            envelope_source(&m, b, 1, "B"),
            envelope_source(&m, c, 2, "C"),
        ];
        let s = envelope_diagram(&sources, 0, DiagramComponent::Mz, 21).unwrap();
        for sample in &s {
            let xi = sample.x / l;
            for (k, source) in sources.iter().enumerate() {
                let value = source.value_at(0, DiagramComponent::Mz, xi).unwrap();
                let tol = 1e-9 * (1.0 + value.abs());
                assert!(
                    sample.upper >= value - tol,
                    "upper {} below source {k} ({value}) at x={}",
                    sample.upper,
                    sample.x
                );
                assert!(
                    sample.lower <= value + tol,
                    "lower {} above source {k} ({value}) at x={}",
                    sample.lower,
                    sample.x
                );
            }
        }
    }

    /// Two symmetric point loads: the envelope is known in closed form.
    ///
    /// With `a = L/4` and `a = 3L/4` the exact bounds are
    /// `upper(L/4) = 3PL/16`, `lower(L/4) = PL/16` and both equal `PL/8` at
    /// mid-span.
    #[test]
    fn envelope_curve_matches_a_direct_superposition_check() {
        let l = 10.0;
        let p = 4000.0;
        let (mut m, mem) = simply_supported(l);
        m.add_member_point_load(mem, MemberPointLoad3D::new(0.25, 0.0, -p, 0.0))
            .unwrap();
        let b = m.add_load_case("B").unwrap();
        m.set_active_case(b).unwrap();
        m.add_member_point_load(mem, MemberPointLoad3D::new(0.75, 0.0, -p, 0.0))
            .unwrap();
        m.set_active_case(LoadCaseId(0)).unwrap();

        let sources = [
            envelope_source(&m, LoadCaseId(0), 0, "A"),
            envelope_source(&m, b, 1, "B"),
        ];
        let s = envelope_diagram(&sources, 0, DiagramComponent::Mz, 5).unwrap();
        assert_eq!(s.len(), 5);

        assert_close(s[1].upper, 3.0 * p * l / 16.0);
        assert_close(s[1].lower, p * l / 16.0);
        assert_close(s[2].upper, p * l / 8.0);
        assert_close(s[2].lower, p * l / 8.0);
        // Mirror symmetry about mid-span.
        assert_close(s[3].upper, s[1].upper);
        assert_close(s[3].lower, s[1].lower);
    }

    /// A point load is added to the common grid even when it is off-grid, and
    /// the value there is the documented one-sided (left) limit.
    #[test]
    fn envelope_curve_includes_point_load_positions() {
        let l = 10.0;
        let p = 4000.0;
        let a = 0.37;
        let (mut m, mem) = simply_supported(l);
        m.add_member_point_load(mem, MemberPointLoad3D::new(a, 0.0, -p, 0.0))
            .unwrap();
        let sources = [envelope_source(&m, LoadCaseId(0), 0, "P")];

        let s = envelope_diagram(&sources, 0, DiagramComponent::Vy, 5).unwrap();
        // 5 uniform positions (0, 2.5, 5, 7.5, 10) plus x = 3.7.
        assert_eq!(s.len(), 6);
        let at = s
            .iter()
            .find(|sample| (sample.x - a * l).abs() <= 1e-12)
            .expect("a sample exists at the point-load position");

        let left = sources[0]
            .value_at(0, DiagramComponent::Vy, a - 1e-6)
            .unwrap();
        let right = sources[0]
            .value_at(0, DiagramComponent::Vy, a + 1e-6)
            .unwrap();
        assert_close(at.upper, left);
        assert_close(at.upper, at.lower);
        assert!(
            (right - left).abs() > 0.99 * p,
            "shear must jump by P across the load: {left} → {right}"
        );
    }

    /// One source: both bounds coincide with that source's own curve.
    #[test]
    fn envelope_single_source_curve_equals_that_source() {
        let l = 10.0;
        let (mut m, mem) = simply_supported(l);
        m.set_member_uniform_load(mem, MemberUniformLoad3D::new(0.0, -800.0, 0.0))
            .unwrap();
        let sources = [envelope_source(&m, LoadCaseId(0), 0, "A")];

        let s = envelope_diagram(&sources, 0, DiagramComponent::Mz, 7).unwrap();
        for sample in &s {
            assert_eq!(sample.upper, sample.lower);
            assert_eq!(sample.upper_source, 0);
            assert_eq!(sample.lower_source, 0);
            let value = sources[0]
                .value_at(0, DiagramComponent::Mz, sample.x / l)
                .unwrap();
            assert_close(sample.upper, value);
        }
    }

    /// Malformed requests are rejected, never answered with `NaN` or a panic.
    #[test]
    fn envelope_diagram_rejects_invalid_requests() {
        let (mut m, mem) = simply_supported(10.0);
        m.set_member_uniform_load(mem, MemberUniformLoad3D::new(0.0, -1000.0, 0.0))
            .unwrap();
        let sources = [envelope_source(&m, LoadCaseId(0), 0, "A")];

        assert!(envelope_diagram(&[], 0, DiagramComponent::Mz, 21).is_err());
        assert!(envelope_diagram(&sources, 0, DiagramComponent::Mz, 1).is_err());
        assert!(envelope_diagram(&sources, 99, DiagramComponent::Mz, 21).is_err());
    }

    // ── Shell display geometry (B4b-2a) ───────────────────────────────

    /// Two coplanar quads in the `z = 0` plane sharing the edge `n1–n2`.
    /// Node order is CCW seen from `+z`, so both normals are `+z`.
    fn shell_pair_model() -> (EditModel, [ShellId; 2]) {
        let mut m = EditModel::new();
        let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
        let n1 = m.add_node(1.0, 0.0, 0.0).unwrap();
        let n2 = m.add_node(1.0, 1.0, 0.0).unwrap();
        let n3 = m.add_node(0.0, 1.0, 0.0).unwrap();
        let n4 = m.add_node(2.0, 0.0, 0.0).unwrap();
        let n5 = m.add_node(2.0, 1.0, 0.0).unwrap();
        let a = m.add_shell([n0, n1, n2, n3], None, 0.1).unwrap();
        let b = m.add_shell([n1, n4, n5, n2], None, 0.1).unwrap();
        (m, [a, b])
    }

    fn cross(a: Vec3, b: Vec3) -> Vec3 {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    }

    fn sub(a: Vec3, b: Vec3) -> Vec3 {
        [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
    }

    /// Two shells produce four display triangles, in element node order, each
    /// wound CCW around the quad's right-hand normal.
    #[test]
    fn scene_builds_shell_quads() {
        let (m, [a, b]) = shell_pair_model();
        let scene = ViewportScene::from_edit_model(&m);

        assert_eq!(scene.n_shells(), 2);
        assert_eq!(scene.shell_quad(0).unwrap().id, a);
        assert_eq!(scene.shell_quad(1).unwrap().id, b);
        // Two triangles per shell.
        assert_eq!(scene.shell_triangles().len(), 4);

        let first = scene.shell_quad(0).unwrap();
        assert_eq!(
            first.corners,
            [
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0]
            ],
            "corners keep the element's node order"
        );
        assert_eq!(first.normal, [0.0, 0.0, 1.0], "CCW from +z ⇒ normal +z");
        assert_eq!(scene.shell_quad(1).unwrap().normal, [0.0, 0.0, 1.0]);

        // Every triangle's winding agrees with its face normal.
        for tri in scene.shell_triangles() {
            let n = cross(sub(tri[1], tri[0]), sub(tri[2], tri[0]));
            assert!(
                n[2] > 0.0,
                "triangle {tri:?} is not CCW around the +z normal (got {n:?})"
            );
        }
    }

    /// A shells-only model (no members) has a real bounding box, and
    /// fit-to-view frames that extent rather than collapsing to the origin.
    #[test]
    fn shells_are_included_in_the_bounding_box() {
        let (m, _) = shell_pair_model();
        let scene = ViewportScene::from_edit_model(&m);
        assert_eq!(scene.n_members(), 0, "the fixture is shells-only");

        let (min, max) = scene.bounding_box();
        assert_eq!(min, [0.0, 0.0, 0.0]);
        assert_eq!(max, [2.0, 1.0, 0.0]);

        let cam = crate::camera::Camera3D::fit(min, max);
        assert_eq!(cam.target, [1.0, 0.5, 0.0], "camera centres on the shells");
        assert!(
            cam.distance.is_finite() && cam.distance > 0.0,
            "fit distance must not be degenerate: {}",
            cam.distance
        );
    }

    /// Deformed corners follow the four nodal translations; a pure translation
    /// moves every corner by the same vector.
    #[test]
    fn deformed_shell_uses_corner_displacements() {
        let (m, _) = shell_pair_model();
        let scene = ViewportScene::from_edit_model(&m);
        let n = scene.n_nodes();

        // Pure translation by (0.5, −0.25, 1) at every node.
        let mut translation = vec![0.0; n * 6];
        for i in 0..n {
            translation[i * 6] = 0.5;
            translation[i * 6 + 1] = -0.25;
            translation[i * 6 + 2] = 1.0;
        }
        let scale = 2.0;
        let moved = scene
            .deformed_shell_corners(0, &translation, scale)
            .unwrap();
        let base = scene.shell_quad(0).unwrap().corners;
        for k in 0..4 {
            let want = [
                base[k][0] + scale * 0.5,
                base[k][1] + scale * -0.25,
                base[k][2] + scale * 1.0,
            ];
            assert_eq!(moved[k], want, "corner {k} under uniform translation");
        }

        // A field linear in x: u_x = x ⇒ every x coordinate doubles at scale 1.
        let mut stretch = vec![0.0; n * 6];
        for (i, &p) in scene.node_positions.iter().enumerate() {
            stretch[i * 6] = p[0];
        }
        let stretched = scene.deformed_shell_corners(1, &stretch, 1.0).unwrap();
        let base1 = scene.shell_quad(1).unwrap().corners;
        for k in 0..4 {
            assert!(
                (stretched[k][0] - 2.0 * base1[k][0]).abs() < 1e-15,
                "corner {k} x: {} vs {}",
                stretched[k][0],
                2.0 * base1[k][0]
            );
            assert_eq!(stretched[k][1], base1[k][1]);
            assert_eq!(stretched[k][2], base1[k][2]);
        }

        // A too-short vector keeps the undeformed corners (never NaN).
        let short = scene.deformed_shell_corners(0, &[0.0; 3], 1.0).unwrap();
        assert_eq!(short, base);
        assert!(
            scene
                .deformed_shell_corners(99, &translation, 1.0)
                .is_none()
        );
    }

    /// Exactly the selected shell is flagged; clearing the selection flags none.
    #[test]
    fn selected_shell_is_flagged_for_highlight() {
        let (m, [a, b]) = shell_pair_model();
        let mut scene = ViewportScene::from_edit_model(&m);
        assert!(!scene.is_shell_selected(a) && !scene.is_shell_selected(b));

        scene.set_selected_shell(Some(b));
        assert!(
            !scene.is_shell_selected(a),
            "the other shell stays unselected"
        );
        assert!(
            scene.is_shell_selected(b),
            "exactly the selected shell is flagged"
        );

        scene.set_selected_shell(None);
        assert!(!scene.is_shell_selected(a) && !scene.is_shell_selected(b));
    }

    /// The quad centroid is the mean of the four corners and the area is half
    /// the diagonal cross product (1 m² for the 1 × 1 fixture quads).
    #[test]
    fn shell_quad_centre_and_area() {
        let (m, _) = shell_pair_model();
        let scene = ViewportScene::from_edit_model(&m);
        let quad = scene.shell_quad(0).unwrap();
        assert_eq!(quad.centre(), [0.5, 0.5, 0.0]);
        assert_eq!(quad.area(), 1.0);
        // The second quad spans x ∈ [1, 2], y ∈ [0, 1].
        let second = scene.shell_quad(1).unwrap();
        assert_eq!(second.centre(), [1.5, 0.5, 0.0]);
        assert_eq!(second.area(), 1.0);
    }

    /// Scene shell pressures come from the **active** load case, parallel to
    /// the shells; a case without a pressure reports `None`.
    #[test]
    fn shell_pressures_come_from_the_active_case() {
        let (mut m, [a, _]) = shell_pair_model();
        let second = m.add_load_case("Live").unwrap();
        m.set_active_case(second).unwrap();
        m.set_shell_pressure(a, -2_500.0).unwrap();

        let scene = ViewportScene::from_edit_model(&m);
        assert_eq!(scene.shell_pressure(0), Some(-2_500.0));
        assert_eq!(scene.shell_pressure(1), None);

        // Back on the first case the same shell carries no pressure.
        m.set_active_case(crate::edit_model::LoadCaseId(0)).unwrap();
        let scene = ViewportScene::from_edit_model(&m);
        assert_eq!(scene.shell_pressure(0), None);
    }

    /// The pressure arrow starts at the centroid and points along
    /// `sign(p) · normal`; a zero / absent pressure has no arrow, and a
    /// degenerate quad (zero normal) never produces one either.
    #[test]
    fn shell_pressure_arrow_follows_the_normal_and_sign() {
        let (mut m, [a, _]) = shell_pair_model();
        m.set_shell_pressure(a, 1_000.0).unwrap();
        let scene = ViewportScene::from_edit_model(&m);

        let [base, tip] = scene.shell_pressure_arrow(0).expect("a pressure exists");
        assert_eq!(base, [0.5, 0.5, 0.0], "the shaft starts at the centroid");
        // CCW from +z ⇒ normal +z; a positive pressure points along it.
        assert!(tip[2] > base[2], "positive pressure goes along +normal");
        assert!((tip[0] - base[0]).abs() < 1e-12 && (tip[1] - base[1]).abs() < 1e-12);

        // A negative pressure reverses the arrow.
        m.set_shell_pressure(a, -1_000.0).unwrap();
        let scene = ViewportScene::from_edit_model(&m);
        let [base, tip] = scene.shell_pressure_arrow(0).expect("a pressure exists");
        assert!(tip[2] < base[2], "negative pressure goes against +normal");

        // Zero pressure and no pressure at all: no arrow.
        m.set_shell_pressure(a, 0.0).unwrap();
        let scene = ViewportScene::from_edit_model(&m);
        assert!(scene.shell_pressure_arrow(0).is_none());
        m.clear_shell_pressure(a).unwrap();
        let scene = ViewportScene::from_edit_model(&m);
        assert!(scene.shell_pressure_arrow(0).is_none());
        assert!(scene.shell_pressure_arrow(99).is_none());
    }

    /// The shell contour reports nodes without shells as `NaN` / no-shell and
    /// never as a zero value.
    #[test]
    fn shell_contour_marks_detached_nodes_as_no_data() {
        let (mut m, _) = shell_pair_model();
        let detached = m.add_node(9.0, 9.0, 0.0).unwrap();
        let scene = ViewportScene::from_edit_model(&m);
        let detached_idx = scene.node_index(detached).unwrap();

        let values = vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0, f64::NAN];
        let field = scene.shell_contour(&values).unwrap();

        // The detached node is no-data: NaN, has_shell false, and `value` is
        // `None` (the single skip API) rather than `Some(0.0)`.
        assert!(field.values[detached_idx].is_nan());
        assert!(!field.has_shell[detached_idx]);
        assert_eq!(field.value(detached_idx), None);

        // Every shell corner carries finite data.
        for quad in &scene.shells {
            for &node in &quad.nodes {
                assert!(field.has_shell[node], "shell node {node} lost its data");
                let v = field.value(node).expect("shell node has a value");
                assert!(v.is_finite());
            }
        }
        assert_eq!(field.finite_range(), Some((1.0, 6.0)));
        assert!(scene.shell_contour(&values).is_some());
        assert!(
            ViewportScene::from_edit_model(&EditModel::new())
                .shell_contour(&[])
                .is_none()
        );
    }
}
