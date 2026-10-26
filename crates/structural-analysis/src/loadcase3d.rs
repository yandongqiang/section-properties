//! 3-D frame load cases and combinations, with exact linear superposition.
//!
//! A [`FrameLoadCase3D`] is a named bag of **nodal forces**, [`FrameMemberLoad`]s,
//! [`FrameShellLoad`]s (uniform shell pressures), [`FrameShellBodyLoad`]s
//! (uniform shell body loads along an explicit direction, e.g. self weight) and
//! [`FrameSolidLoad`](crate::FrameSolidLoad)s.  It carries no stiffness information:
//! the supporting [`FrameModel3D`](crate::frame3d::FrameModel3D) owns the
//! geometry, sections, supports and springs.
//!
//! Three ways to obtain a [`FrameAnalysisResult3D`] from cases exist:
//!
//! 1. [`FrameModel3D::prepare`](crate::frame3d::FrameModel3D::prepare) — factor
//!    the reduced stiffness **once**, then back-substitute per case.  This is
//!    the recommended path for more than one case.
//! 2. [`FrameAnalysisResult3D::superpose`] — combine already-computed results
//!    by linearity.  Exact and cheap, but requires **identical topology**
//!    (see its documentation).
//! 3. Applying the loads to the model and calling `solve()` — one full
//!    assembly + factorisation per case.
//!
//! `superpose` and the prepared path are numerically equivalent but not
//! bit-identical: superposition sums the *results* (each of which involved a
//! back-substitution), while the prepared path sums the *right-hand sides*
//! and back-substitutes once.  Both are exact up to floating-point rounding.
//!
//! # Prescribed displacements
//!
//! A case may override the **value** of a displacement prescribed on a DOF
//! that the model already constrains; it may not add a new constraint.  Adding
//! a constraint would change `K_ff` and invalidate a cached factorisation, so
//! it is rejected with [`FemError::InvalidInput`].  This mirrors the 2-D
//! `PreparedFrameAnalysis` contract.
//!
//! # Sign conventions
//!
//! See [`FrameAnalysisResult3D`].  Because every result in a superposition is
//! expressed with the same conventions, `Σ factor · result` is a valid result
//! for the combined loading.

use crate::beam_fem::FemError;
use crate::frame3d::{
    FrameAnalysisResult3D, FrameMemberLoad, FrameShellBodyLoad, FrameShellLoad, FrameSolidLoad,
};

/// A named 3-D frame load case.
///
/// Holds loads only.  Stiffness, supports and springs come from the model the
/// case is solved against, so the same case can be solved on any model that
/// has compatible topology.
///
/// # Nodal forces
///
/// `nodal_forces` stores raw `(node, dof, value)` triples in **global**
/// coordinates, where `dof` is `0..6` = `[ux, uy, uz, rx, ry, rz]`.  Entries
/// at the same node/DOF accumulate.
///
/// # Member loads
///
/// `member_loads` holds [`FrameMemberLoad`]s in the member's **local** axes.
///
/// # Shell pressure loads
///
/// `shell_loads` holds [`FrameShellLoad`]s: a pressure per unit **flat
/// reference** area along each element's own normal (not a follower load).
/// They are turned into consistent nodal loads by the same assembly path the
/// model's own loads use, so a prepared case and a direct solve agree.
///
/// # Shell body loads
///
/// `shell_body_loads` holds [`FrameShellBodyLoad`]s: a force per unit area
/// along an explicit **global direction** — `ρ·g·t` for a self weight, which
/// is *not* a pressure because a wall's normal may be horizontal.  They are
/// turned into consistent nodal loads by the same assembly path the model's
/// own loads use, so a prepared case and a direct solve agree.
///
/// # Solid body loads
///
/// `solid_loads` holds [`FrameSolidLoad`]s: a force per unit volume along a
/// (unit) direction on each solid element.  They are turned into consistent
/// nodal loads by the same assembly path the model's own loads use, so a
/// prepared case and a direct solve agree.
///
/// # Construction
///
/// Fields are public for structural construction; the `add_*` methods are the
/// validated path and reject non-finite values and out-of-range DOFs.
#[derive(Debug, Clone, Default)]
pub struct FrameLoadCase3D {
    /// Case name (used in reports).
    pub name: String,
    /// Nodal loads as `(node, dof, value)` in global coordinates.
    pub nodal_forces: Vec<(usize, usize, f64)>,
    /// Member loads in member-local coordinates.
    pub member_loads: Vec<FrameMemberLoad>,
    /// Uniform pressure loads on the model's shell elements.
    ///
    /// A shell pressure acts along the element's positive local normal (from
    /// its counter-clockwise node order) on the flat reference surface; see
    /// [`FrameShellLoad`].
    pub shell_loads: Vec<FrameShellLoad>,
    /// Uniform body loads on the model's shell elements.
    ///
    /// A shell body load acts along an explicit unit `direction` with
    /// `magnitude` newtons per square metre of flat reference area; it is
    /// **not** a pressure (see [`FrameShellBodyLoad`]).
    pub shell_body_loads: Vec<FrameShellBodyLoad>,
    /// Uniform body loads on the model's solid elements.
    ///
    /// A solid body load acts along a unit `direction` with `magnitude` newtons
    /// per cubic metre on the undeformed element volume; see
    /// [`FrameSolidLoad`].
    pub solid_loads: Vec<FrameSolidLoad>,
    /// Prescribed displacement overrides as `(node, dof, value)`.
    ///
    /// Every `(node, dof)` here must already be constrained in the model at
    /// the time it is solved; the value replaces the model's.
    pub prescribed_displacements: Vec<(usize, usize, f64)>,
}

impl FrameLoadCase3D {
    /// Create an empty case with the given name.
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            nodal_forces: Vec::new(),
            member_loads: Vec::new(),
            shell_loads: Vec::new(),
            shell_body_loads: Vec::new(),
            solid_loads: Vec::new(),
            prescribed_displacements: Vec::new(),
        }
    }

    /// Add a nodal force/moment in global coordinates.
    ///
    /// `dof` is `0..6` (`ux, uy, uz, rx, ry, rz`); `value` is a force (N) for
    /// `0..3` and a moment (N·m) for `3..6`.  Repeated calls at the same
    /// node/DOF accumulate.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `dof > 5` or `value` is not finite.
    /// `node` is not checked here — it is validated against the model when the
    /// case is solved (see [`FemError::InvalidNode`]).
    pub fn add_nodal_load(&mut self, node: usize, dof: usize, value: f64) -> Result<(), FemError> {
        if dof > 5 {
            return Err(FemError::InvalidInput(format!(
                "nodal load dof must be 0..=5, got {dof}"
            )));
        }
        if !value.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "nodal load at node {node}, dof {dof} must be finite, got {value}"
            )));
        }
        self.nodal_forces.push((node, dof, value));
        Ok(())
    }

    /// Add a member load (distributed, point, temperature or prestress).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if any load parameter is non-finite.  The
    /// member index is validated against the model when the case is solved.
    pub fn add_member_load(&mut self, load: FrameMemberLoad) -> Result<(), FemError> {
        load.validate_finite()?;
        if let FrameMemberLoad::PointLoad { xi, .. } = load {
            if !(0.0..=1.0).contains(&xi) {
                return Err(FemError::InvalidInput(format!(
                    "point load position xi must be in [0, 1], got {xi}"
                )));
            }
        }
        self.member_loads.push(load);
        Ok(())
    }

    /// Add a uniform pressure load on a shell element.
    ///
    /// `load.pressure` is in N/m² along the element's positive local normal
    /// (the right-hand-rule normal of its counter-clockwise node order) and
    /// acts on the flat reference surface; it is not a follower load.  The
    /// shell index is validated against the model when the case is solved.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `load.pressure` is not finite.
    pub fn add_shell_load(&mut self, load: FrameShellLoad) -> Result<(), FemError> {
        if !load.pressure.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "shell pressure on shell {} must be finite, got {}",
                load.shell, load.pressure
            )));
        }
        self.shell_loads.push(load);
        Ok(())
    }

    /// Add a uniform **body** load on a shell element.
    ///
    /// Unlike [`add_shell_load`](Self::add_shell_load), the load acts along
    /// `load.direction` (a unit vector, see [`FrameShellBodyLoad::new`]) rather
    /// than the element normal: this is how self weight is applied to a wall.
    /// `load.magnitude` is the force per unit flat reference area (N/m²).  The
    /// shell index is validated against the model when the case is solved.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `load.magnitude`, a direction component is
    /// not finite, or the direction is the zero vector.
    pub fn add_shell_body_load(&mut self, load: FrameShellBodyLoad) -> Result<(), FemError> {
        if !load.magnitude.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "shell body load on shell {} must be finite, got {}",
                load.shell, load.magnitude
            )));
        }
        let mut norm_sq = 0.0;
        for (k, &c) in load.direction.iter().enumerate() {
            if !c.is_finite() {
                return Err(FemError::InvalidInput(format!(
                    "shell body load direction component {k} must be finite, got {c}"
                )));
            }
            norm_sq += c * c;
        }
        if norm_sq == 0.0 {
            return Err(FemError::InvalidInput(
                "shell body load direction must be a non-zero vector".to_string(),
            ));
        }
        self.shell_body_loads.push(load);
        Ok(())
    }

    /// Add a uniform body load on a solid element.
    ///
    /// `load.magnitude` is the force per unit volume (N/m³) along
    /// `load.direction` (expected to be a unit vector; the model's
    /// [`FrameModel3D::add_solid_load`](crate::FrameModel3D::add_solid_load)
    /// normalises on add).  The element index is validated against the model
    /// when the case is solved.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `load.magnitude` or a direction component
    /// is not finite.
    pub fn add_solid_load(&mut self, load: FrameSolidLoad) -> Result<(), FemError> {
        if !load.magnitude.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "solid load on element {} must be finite, got {}",
                load.element, load.magnitude
            )));
        }
        for (k, &c) in load.direction.iter().enumerate() {
            if !c.is_finite() {
                return Err(FemError::InvalidInput(format!(
                    "solid load direction component {k} must be finite, got {c}"
                )));
            }
        }
        self.solid_loads.push(load);
        Ok(())
    }

    /// Override the prescribed displacement on an already-constrained DOF.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `dof > 5` or `value` is not finite.  The
    /// constraint itself is checked at solve time: a DOF that is free in the
    /// model may not be prescribed by a case.
    pub fn add_prescribed_displacement(
        &mut self,
        node: usize,
        dof: usize,
        value: f64,
    ) -> Result<(), FemError> {
        if dof > 5 {
            return Err(FemError::InvalidInput(format!(
                "prescribed displacement dof must be 0..=5, got {dof}"
            )));
        }
        if !value.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "prescribed displacement at node {node}, dof {dof} must be finite, got {value}"
            )));
        }
        self.prescribed_displacements.push((node, dof, value));
        Ok(())
    }
}

/// A linear combination of load cases: `Σ factor · case[case_index]`.
///
/// Case indices refer to the **slice** passed to
/// [`PreparedFrameAnalysis3D::solve_combination`](crate::frame3d::PreparedFrameAnalysis3D::solve_combination),
/// not to any global registry.
#[derive(Debug, Clone, Default)]
pub struct FrameLoadCombination3D {
    /// Combination name (used in reports).
    pub name: String,
    /// Terms as `(case index, factor)`.
    pub terms: Vec<(usize, f64)>,
}

impl FrameLoadCombination3D {
    /// Create an empty combination with the given name.
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            terms: Vec::new(),
        }
    }

    /// Append `factor × cases[case_index]`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `factor` is not finite.
    pub fn add_term(&mut self, case_index: usize, factor: f64) -> Result<(), FemError> {
        if !factor.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "combination term factor must be finite, got {factor}"
            )));
        }
        self.terms.push((case_index, factor));
        Ok(())
    }
}

/// A solved load case.
#[derive(Debug, Clone)]
pub struct FrameCaseResult3D {
    /// The case that produced this result.
    pub case: FrameLoadCase3D,
    /// Displacements, reactions and internal forces.
    pub result: FrameAnalysisResult3D,
    /// The member loads applied (same as `case.member_loads`).
    ///
    /// Stored separately so end-force post-processing does not need to dig
    /// into the case.
    pub member_loads: Vec<FrameMemberLoad>,
}

/// A solved load combination.
#[derive(Debug, Clone)]
pub struct FrameCombinationResult3D {
    /// The combination that produced this result.
    pub combination: FrameLoadCombination3D,
    /// Displacements, reactions and internal forces.
    pub result: FrameAnalysisResult3D,
    /// The **scaled and merged** member loads that were applied.
    pub member_loads: Vec<FrameMemberLoad>,
}

/// All cases and combinations solved by one prepared analysis.
#[derive(Debug, Clone)]
pub struct FrameCaseSet3D {
    /// Per-case results, in the order requested.
    pub cases: Vec<FrameCaseResult3D>,
    /// Per-combination results, in the order requested.
    pub combinations: Vec<FrameCombinationResult3D>,
}

impl FrameCaseSet3D {
    /// Look up a case result by name.
    pub fn case(&self, name: &str) -> Option<&FrameCaseResult3D> {
        self.cases.iter().find(|c| c.case.name == name)
    }

    /// Look up a combination result by name.
    pub fn combination(&self, name: &str) -> Option<&FrameCombinationResult3D> {
        self.combinations
            .iter()
            .find(|c| c.combination.name == name)
    }
}

impl FrameAnalysisResult3D {
    /// Exact linear superposition: `Σ factor · result`.
    ///
    /// Terms are accumulated in the order given, so the result is
    /// deterministic.  Computed as a plain weighted sum — no re-analysis.
    ///
    /// # Topology requirement
    ///
    /// All terms must describe **the same structure**: identical node count,
    /// member count, node coordinates, member connectivity, member reference
    /// vectors and constrained-DOF sets.  This is mandatory, not defensive:
    /// member end forces are expressed in each member's **local** axes, which
    /// are derived from the node coordinates and the reference vector.  If two
    /// terms used different local frames the local end forces would be
    /// superposed across different bases and the result would be silently
    /// wrong.
    ///
    /// # Numeric fields
    ///
    /// `displacements`, `reactions`, `member_end_forces`, `spring_forces` and
    /// `ground_spring_forces` are superposed.  Their lengths must agree across
    /// terms; a mismatch is an error, never a truncated zip.
    ///
    /// # Errors
    ///
    /// - [`FemError::InvalidInput`] for an empty term list, a non-finite
    ///   factor, non-finite node coordinates, incompatible topology, or
    ///   mismatched vector lengths.
    pub fn superpose(terms: &[(&FrameAnalysisResult3D, f64)]) -> Result<Self, FemError> {
        let Some((first, _)) = terms.first().copied() else {
            return Err(FemError::InvalidInput(
                "superpose needs at least one term".to_string(),
            ));
        };

        for (idx, (result, factor)) in terms.iter().enumerate() {
            if !factor.is_finite() {
                return Err(FemError::InvalidInput(format!(
                    "superpose term {idx} has a non-finite factor: {factor}"
                )));
            }
            for (node, &(x, y, z)) in result.node_coords.iter().enumerate() {
                if !x.is_finite() || !y.is_finite() || !z.is_finite() {
                    return Err(FemError::InvalidInput(format!(
                        "superpose term {idx}: node {node} has non-finite coordinates \
                         ({x}, {y}, {z})"
                    )));
                }
            }
        }

        for (idx, (result, _)) in terms.iter().enumerate().skip(1) {
            check_topology(first, result, idx)?;
        }

        let n_displacement = first.displacements.len();
        let n_reaction = first.reactions.len();
        let n_end_force = first.member_end_forces.len();
        let n_spring = first.spring_forces.len();
        let n_ground_spring = first.ground_spring_forces.len();

        for (idx, (result, _)) in terms.iter().enumerate() {
            for (label, got, want) in [
                ("displacements", result.displacements.len(), n_displacement),
                ("reactions", result.reactions.len(), n_reaction),
                (
                    "member_end_forces",
                    result.member_end_forces.len(),
                    n_end_force,
                ),
                ("spring_forces", result.spring_forces.len(), n_spring),
                (
                    "ground_spring_forces",
                    result.ground_spring_forces.len(),
                    n_ground_spring,
                ),
            ] {
                if got != want {
                    return Err(FemError::InvalidInput(format!(
                        "superpose term {idx} has {got} {label}, term 0 has {want}; \
                         results must come from the same structure"
                    )));
                }
            }
        }

        let mut displacements = vec![0.0; n_displacement];
        let mut reactions = vec![0.0; n_reaction];
        let mut member_end_forces = vec![[0.0; 12]; n_end_force];
        let mut spring_forces = vec![[0.0; 6]; n_spring];
        let mut ground_spring_forces = vec![0.0; n_ground_spring];

        for (result, factor) in terms {
            for (acc, &v) in displacements.iter_mut().zip(&result.displacements) {
                *acc += factor * v;
            }
            for (acc, &v) in reactions.iter_mut().zip(&result.reactions) {
                *acc += factor * v;
            }
            for (acc, v) in member_end_forces.iter_mut().zip(&result.member_end_forces) {
                for k in 0..12 {
                    acc[k] += factor * v[k];
                }
            }
            for (acc, v) in spring_forces.iter_mut().zip(&result.spring_forces) {
                for k in 0..6 {
                    acc[k] += factor * v[k];
                }
            }
            for (acc, &v) in ground_spring_forces
                .iter_mut()
                .zip(&result.ground_spring_forces)
            {
                *acc += factor * v;
            }
        }

        Ok(FrameAnalysisResult3D {
            displacements,
            reactions,
            member_end_forces,
            spring_forces,
            ground_spring_forces,
            node_coords: first.node_coords.clone(),
            member_nodes: first.member_nodes.clone(),
            member_ref_vecs: first.member_ref_vecs.clone(),
            constrained_dofs: first.constrained_dofs.clone(),
            n_nodes: first.n_nodes,
            n_members: first.n_members,
        })
    }
}

/// Reject results that do not describe the same physical structure.
///
/// Coordinates and reference vectors are compared **exactly** (allowing
/// `-0.0 == 0.0`); any non-zero difference means the local member axes — and
/// therefore the local end forces — are not comparable.
fn check_topology(
    reference: &FrameAnalysisResult3D,
    other: &FrameAnalysisResult3D,
    term: usize,
) -> Result<(), FemError> {
    if reference.n_nodes != other.n_nodes {
        return Err(FemError::InvalidInput(format!(
            "superpose term {term} has {} nodes, term 0 has {}",
            other.n_nodes, reference.n_nodes
        )));
    }
    if reference.n_members != other.n_members {
        return Err(FemError::InvalidInput(format!(
            "superpose term {term} has {} members, term 0 has {}",
            other.n_members, reference.n_members
        )));
    }
    for (node, (&a, &b)) in reference
        .node_coords
        .iter()
        .zip(&other.node_coords)
        .enumerate()
    {
        if a != b {
            return Err(FemError::InvalidInput(format!(
                "superpose term {term} has node {node} at ({}, {}, {}), term 0 at \
                 ({}, {}, {})",
                b.0, b.1, b.2, a.0, a.1, a.2
            )));
        }
    }
    if reference.member_nodes != other.member_nodes {
        return Err(FemError::InvalidInput(format!(
            "superpose term {term} has different member connectivity than term 0"
        )));
    }
    for (member, (&a, &b)) in reference
        .member_ref_vecs
        .iter()
        .zip(&other.member_ref_vecs)
        .enumerate()
    {
        if a != b {
            return Err(FemError::InvalidInput(format!(
                "superpose term {term} has member {member} ref_vec [{}, {}, {}], term 0 \
                 has [{}, {}, {}]; local end forces would be expressed in different axes",
                b[0], b[1], b[2], a[0], a[1], a[2]
            )));
        }
    }

    let mut reference_dofs = reference.constrained_dofs.clone();
    reference_dofs.sort_unstable();
    let mut other_dofs = other.constrained_dofs.clone();
    other_dofs.sort_unstable();
    if reference_dofs != other_dofs {
        return Err(FemError::InvalidInput(format!(
            "superpose term {term} has a different constrained-DOF set than term 0"
        )));
    }

    Ok(())
}
