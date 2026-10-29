//! **Pushover** (nonlinear static) analysis for 3-D frames.
//!
//! Applies a monotonically increasing lateral load pattern and tracks the
//! formation of plastic hinges, producing the base-shear vs. roof-displacement
//! (capacity) curve.
//!
//! ## Hinge model
//!
//! Bilinear (elastic–perfectly-plastic): when the bending moment at a member
//! end reaches the plastic moment `Mp`, a rotational release is inserted at
//! that end and the global stiffness is re-assembled.  The hinge then rotates
//! freely (no moment increase), redistributing force to other members.
//!
//! ## Algorithm
//!
//! Event-to-event strategy:
//!
//! 1. Build a unit load pattern `F` (normalised so `Σ|F| = 1`).
//! 2. Solve `K u = F` for the current stiffness (including existing hinges).
//! 3. Compute member end moments `M^unit` from `u`.
//! 4. Find the load factor `λ` at which the next unreleased end reaches `Mp`:
//!    `λ = min(Mp / |M^unit|)`.
//! 5. Record the step `(λ, V = λ, Δ = λ · Δ_roof^unit)`.
//! 6. Insert the hinge, re-assemble, and repeat.
//!
//! ## Yield moment
//!
//! `Mp = fy · Wp` where `Wp = √(3·A·I) / 2` — exact for rectangular sections
//! and a reasonable approximation for compact symmetric sections.

use crate::beam_fem::FemError;
use crate::frame3d::{
    Dof3D, EndReleases3D, FrameAnalysisResult3D, FrameModel3D, FrameSection3D, FrameSolver3D,
};
use crate::modal::assemble_lumped_mass;

// ---------------------------------------------------------------------------
// Load pattern
// ---------------------------------------------------------------------------

/// Lateral load distribution for pushover analysis.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PushoverLoadPattern {
    /// Equal force at each free node (ΣF = 1).
    #[default]
    Uniform,
    /// Force proportional to height above the base (triangular).
    Triangular,
    /// Force proportional to `mass × first mode shape` (modal-proportional).
    Modal,
}

impl PushoverLoadPattern {
    /// Short label for the GUI.
    pub const fn label(self) -> &'static str {
        match self {
            Self::Uniform => "Uniform",
            Self::Triangular => "Triangular",
            Self::Modal => "Modal",
        }
    }

    /// All patterns in menu order.
    pub const ALL: [Self; 3] = [Self::Uniform, Self::Triangular, Self::Modal];
}

// ---------------------------------------------------------------------------
// Parameters
// ---------------------------------------------------------------------------

/// Parameters controlling a pushover analysis.
#[derive(Debug, Clone)]
pub struct PushoverParams {
    /// Lateral load distribution.
    pub pattern: PushoverLoadPattern,
    /// Excitation direction: 0 = X, 1 = Y, 2 = Z.
    pub direction: usize,
    /// Target roof displacement (m).  Analysis stops when reached.  0 = ignore.
    pub target_displacement: f64,
    /// Maximum number of hinge formations before stopping.
    pub max_steps: usize,
    /// Steel yield strength `fy` (Pa) for computing `Mp`.
    pub yield_strength: f64,
}

impl Default for PushoverParams {
    fn default() -> Self {
        Self {
            pattern: PushoverLoadPattern::Uniform,
            direction: 0,
            target_displacement: 0.0,
            max_steps: 50,
            yield_strength: 250e6,
        }
    }
}

// ---------------------------------------------------------------------------
// Result types
// ---------------------------------------------------------------------------

/// Record of a plastic hinge formation.
#[derive(Debug, Clone)]
pub struct HingeFormation {
    /// Member index.
    pub member: usize,
    /// 0 = start (i) end, 1 = end (j) end.
    pub end: usize,
    /// 4 = about local y (ry), 5 = about local z (rz).
    pub axis: usize,
    /// Bending moment at formation (N·m).
    pub moment: f64,
    /// Plastic moment capacity (N·m).
    pub yield_moment: f64,
}

/// One point on the pushover curve.
#[derive(Debug, Clone)]
pub struct PushoverStep {
    /// Cumulative load factor `λ`.
    pub load_factor: f64,
    /// Base shear `V = λ` (N, normalised load pattern).
    pub base_shear: f64,
    /// Roof displacement (m) in the excitation direction.
    pub roof_displacement: f64,
    /// Hinges that formed at this step.
    pub hinges: Vec<HingeFormation>,
}

/// Result of a pushover analysis.
#[derive(Debug, Clone)]
pub struct PushoverResult {
    /// Pushover curve points (base shear vs. roof displacement).
    pub steps: Vec<PushoverStep>,
    /// Total number of plastic hinges formed.
    pub n_hinges: usize,
    /// Maximum base shear reached (N).
    pub max_base_shear: f64,
    /// Maximum roof displacement reached (m).
    pub max_displacement: f64,
    /// Whether the structure collapsed (mechanism / singular stiffness).
    pub collapsed: bool,
    /// Whether the target displacement was reached.
    pub target_reached: bool,
    /// Number of nodes.
    pub n_nodes: usize,
    /// Number of members.
    pub n_members: usize,
    /// Excitation direction (0=X, 1=Y, 2=Z).
    pub direction: usize,
    /// Final nodal displacements `[n_nodes][3]` (ux, uy, uz in m).
    pub final_displacements: Vec<[f64; 3]>,
    /// Hinge formation sequence (chronological).
    pub hinge_sequence: Vec<HingeFormation>,
}

// ---------------------------------------------------------------------------
// Solver
// ---------------------------------------------------------------------------

/// Solve a pushover analysis by event-to-event hinge tracking.
///
/// # Errors
///
/// [`FemError::InvalidModel`] for an empty model or one with shell/solid
/// elements; [`FemError::InvalidInput`] for invalid parameters.
pub fn solve_pushover(
    model: &FrameModel3D,
    params: &PushoverParams,
) -> Result<PushoverResult, FemError> {
    if model.n_nodes() == 0 {
        return Err(FemError::InvalidModel("model has no nodes".to_string()));
    }
    if model.n_members() == 0 {
        return Err(FemError::InvalidModel("model has no members".to_string()));
    }
    if model.n_shells() > 0 || model.n_solids() > 0 {
        return Err(FemError::InvalidModel(
            "pushover analysis supports only frame members (no shells/solids)".to_string(),
        ));
    }
    if params.direction > 2 {
        return Err(FemError::InvalidInput(format!(
            "direction must be 0 (X), 1 (Y), or 2 (Z), got {}",
            params.direction
        )));
    }
    if params.yield_strength <= 0.0 {
        return Err(FemError::InvalidInput(
            "yield strength must be positive".to_string(),
        ));
    }
    if params.max_steps == 0 {
        return Err(FemError::InvalidInput(
            "max_steps must be at least 1".to_string(),
        ));
    }

    let dir = params.direction;
    let n_nodes = model.n_nodes();
    let n_members = model.n_members();

    // --- Identify the roof node (max coordinate in the vertical direction). -
    // The vertical direction is Z (2) unless the excitation is Z, in which
    // case the vertical is Y (1).
    let roof_node = (0..n_nodes)
        .map(|i| {
            let c = model.node(i).expect("node in range").coords();
            (i, c.0.max(c.1).max(c.2))
        })
        .max_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal))
        .map(|(i, _)| i)
        .unwrap_or(0);

    // --- Compute yield moments per member per end per axis. ---------------
    // Mp = fy * Wp, Wp = sqrt(3 * A * I) / 2 (rectangular approximation).
    let yield_moments = compute_yield_moments(model, params.yield_strength);

    // --- Build the unit load pattern. --------------------------------------
    let load_pattern = build_load_pattern(model, params, roof_node)?;

    if load_pattern.is_empty() {
        return Err(FemError::InvalidModel(
            "no free nodes in the excitation direction — check supports".to_string(),
        ));
    }

    // --- Event-to-event loop. ----------------------------------------------
    let mut steps: Vec<PushoverStep> = Vec::new();
    let mut hinge_sequence: Vec<HingeFormation> = Vec::new();
    let mut current_releases: Vec<EndReleases3D> = (0..n_members)
        .map(|i| model.member(i).expect("member in range").releases())
        .collect();
    let mut cumulative_lambda = 0.0_f64;
    let mut collapsed = false;
    let mut target_reached = false;
    let mut final_displacements = vec![[0.0_f64; 3]; n_nodes];

    // Record the elastic (no-hinge) first step.

    for step_idx in 0..=params.max_steps {
        // Build a fresh model with current releases and unit pushover load.
        let stage_model = build_stage_model(model, &current_releases, &load_pattern, dir)?;

        let solver = match FrameSolver3D::from_model(&stage_model) {
            Ok(s) => s,
            Err(_) => {
                collapsed = true;
                break;
            }
        };

        let result = match solver.solve() {
            Ok(r) => r,
            Err(_) => {
                collapsed = true;
                break;
            }
        };

        // Roof displacement per unit load.
        let roof_disp_unit = result.displacements[6 * roof_node + dir];

        // Find the next hinge: min λ such that |M| = Mp at some unreleased end.
        let next = find_next_hinge(
            &result,
            &yield_moments,
            &current_releases,
            n_members,
        );

        match next {
            None => {
                // No more hinges can form — structure remains elastic.
                // Push to a large load factor or target displacement.
                let lambda_step = if params.target_displacement > 0.0 && roof_disp_unit.abs() > 1e-15
                {
                    params.target_displacement / roof_disp_unit.abs()
                } else {
                    1e6
                };
                let total_lambda = cumulative_lambda + lambda_step;
                let roof_disp = total_lambda * roof_disp_unit;
                final_displacements = extract_nodal_displacements(&result, n_nodes, total_lambda);
                steps.push(PushoverStep {
                    load_factor: total_lambda,
                    base_shear: total_lambda,
                    roof_displacement: roof_disp,
                    hinges: Vec::new(),
                });
                if params.target_displacement > 0.0 && roof_disp.abs() >= params.target_displacement
                {
                    target_reached = true;
                }
                break;
            }
            Some(hinge) => {
                let lambda_step = hinge.yield_moment / hinge.moment.abs().max(1e-15);
                let total_lambda = cumulative_lambda + lambda_step;
                let roof_disp = total_lambda * roof_disp_unit;

                // Check target displacement.
                if params.target_displacement > 0.0
                    && roof_disp.abs() >= params.target_displacement
                {
                    let lambda_target = params.target_displacement / roof_disp_unit.abs();
                    let total_lambda_target = cumulative_lambda + lambda_target;
                    final_displacements =
                        extract_nodal_displacements(&result, n_nodes, total_lambda_target);
                    steps.push(PushoverStep {
                        load_factor: total_lambda_target,
                        base_shear: total_lambda_target,
                        roof_displacement: total_lambda_target * roof_disp_unit,
                        hinges: Vec::new(),
                    });
                    target_reached = true;
                    break;
                }

                // Record the step.
                let hinge_info = HingeFormation {
                    member: hinge.member,
                    end: hinge.end,
                    axis: hinge.axis,
                    moment: hinge.moment * lambda_step,
                    yield_moment: hinge.yield_moment,
                };

                final_displacements = extract_nodal_displacements(&result, n_nodes, total_lambda);
                steps.push(PushoverStep {
                    load_factor: total_lambda,
                    base_shear: total_lambda,
                    roof_displacement: roof_disp,
                    hinges: vec![hinge_info.clone()],
                });
                hinge_sequence.push(hinge_info);

                // Apply the hinge.
                apply_hinge(&mut current_releases[hinge.member], hinge.end, hinge.axis);
                cumulative_lambda = total_lambda;

                let _ = step_idx; // suppress unused warning
            }
        }
    }

    let max_base_shear = steps.iter().map(|s| s.base_shear).fold(0.0_f64, f64::max);
    let max_displacement = steps
        .iter()
        .map(|s| s.roof_displacement.abs())
        .fold(0.0_f64, f64::max);

    Ok(PushoverResult {
        n_hinges: hinge_sequence.len(),
        max_base_shear,
        max_displacement,
        collapsed,
        target_reached,
        n_nodes,
        n_members,
        direction: dir,
        final_displacements,
        steps,
        hinge_sequence,
    })
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

/// Per-member yield moments for both ends and both bending axes.
struct YieldMoments {
    /// `[n_members][2 ends][2 axes]` — [member][end][0=My, 1=Mz].
    mp: Vec<[[f64; 2]; 2]>,
}

/// Compute `Mp = fy * Wp` for each member, end, and bending axis.
///
/// `Wp = sqrt(3 * A * I) / 2` — exact for rectangular sections.
fn compute_yield_moments(model: &FrameModel3D, fy: f64) -> YieldMoments {
    let n = model.n_members();
    let mut mp = vec![[[0.0_f64; 2]; 2]; n];
    for mi in 0..n {
        let m = model.member(mi).expect("member in range");
        let sec = m.section();
        let area = sec.area();
        let iy = sec.iy();
        let iz = sec.iz();
        let wp_y = (3.0 * area * iy).sqrt() / 2.0;
        let wp_z = (3.0 * area * iz).sqrt() / 2.0;
        let mp_y = fy * wp_y;
        let mp_z = fy * wp_z;
        mp[mi][0][0] = mp_y; // start, My
        mp[mi][0][1] = mp_z; // start, Mz
        mp[mi][1][0] = mp_y; // end, My
        mp[mi][1][1] = mp_z; // end, Mz
    }
    YieldMoments { mp }
}

/// A candidate hinge location.
struct NextHinge {
    member: usize,
    end: usize,
    axis: usize,
    moment: f64,
    yield_moment: f64,
}

/// Find the unreleased member end with the smallest `Mp / |M|` ratio.
///
/// Returns `None` if no end can yield (all moments are zero or all ends
/// are already released).
fn find_next_hinge(
    result: &FrameAnalysisResult3D,
    yields: &YieldMoments,
    releases: &[EndReleases3D],
    n_members: usize,
) -> Option<NextHinge> {
    let mut best: Option<NextHinge> = None;
    let mut best_ratio = f64::MAX;

    for mi in 0..n_members {
        let forces = result.member_end_forces(mi).ok()?;
        let rel = releases[mi];

        // Start end: Mx=forces[3], My=forces[4], Mz=forces[5]
        // End end:   Mx=forces[9], My=forces[10], Mz=forces[11]
        let end_moments = [
            (0, 4, forces[4], rel.start_ry), // start, My
            (0, 5, forces[5], rel.start_rz), // start, Mz
            (1, 10, forces[10], rel.end_ry), // end, My
            (1, 11, forces[11], rel.end_rz), // end, Mz
        ];

        for (end, axis, moment, is_released) in end_moments {
            if is_released {
                continue;
            }
            let m_abs = moment.abs();
            if m_abs < 1e-12 {
                continue;
            }
            let axis_idx = if axis == 4 || axis == 10 { 0 } else { 1 }; // 0=My, 1=Mz
            let mp = yields.mp[mi][end][axis_idx];
            if mp <= 0.0 {
                continue;
            }
            let ratio = mp / m_abs;
            if ratio < best_ratio {
                best_ratio = ratio;
                best = Some(NextHinge {
                    member: mi,
                    end,
                    axis,
                    moment,
                    yield_moment: mp,
                });
            }
        }
    }

    best
}

/// Apply a plastic hinge by releasing the corresponding rotational DOF.
fn apply_hinge(releases: &mut EndReleases3D, end: usize, axis: usize) {
    let is_ry = axis == 4 || axis == 10;
    let is_rz = axis == 5 || axis == 11;
    if end == 0 {
        if is_ry {
            releases.start_ry = true;
        }
        if is_rz {
            releases.start_rz = true;
        }
    } else {
        if is_ry {
            releases.end_ry = true;
        }
        if is_rz {
            releases.end_rz = true;
        }
    }
}

/// Nodal load pattern entry: `(node_index, force)`.
type LoadPattern = Vec<(usize, f64)>;

/// Build the unit lateral load pattern (Σ|F| = 1).
fn build_load_pattern(
    model: &FrameModel3D,
    params: &PushoverParams,
    _roof_node: usize,
) -> Result<LoadPattern, FemError> {
    let dir = params.direction;
    let n = model.n_nodes();
    let fixed = model.restrained_dof_mask();

    // Check which nodes have a free translational DOF in the excitation dir.
    let mut free_nodes: Vec<(usize, f64)> = Vec::new();

    match params.pattern {
        PushoverLoadPattern::Uniform => {
            for i in 0..n {
                let dof = model.dof_index(i, dir);
                if !fixed[dof] {
                    free_nodes.push((i, 1.0));
                }
            }
        }
        PushoverLoadPattern::Triangular => {
            // Height above the minimum node coordinate in the vertical dir.
    let vertical_dir = if dir == 2 { 1 } else { 2 };
            let coords: Vec<(f64, f64, f64)> = (0..n)
                .map(|i| model.node(i).expect("node in range").coords())
                .collect();
            let min_h = coords
                .iter()
                .map(|c| match vertical_dir {
                    0 => c.0,
                    1 => c.1,
                    _ => c.2,
                })
                .fold(f64::MAX, f64::min);
            for i in 0..n {
                let dof = model.dof_index(i, dir);
                if !fixed[dof] {
                    let h = match vertical_dir {
                        0 => coords[i].0,
                        1 => coords[i].1,
                        _ => coords[i].2,
                    } - min_h;
                    free_nodes.push((i, h));
                }
            }
        }
        PushoverLoadPattern::Modal => {
            // F_i = m_i * phi_1_i (mass-proportional first mode shape).
            let mass = assemble_lumped_mass(model);
            let modal = model.modal(1)?;
            let phi = modal
                .mode_shape(0)
                .ok_or_else(|| FemError::InvalidInput("no mode shape returned".to_string()))?;

            for i in 0..n {
                let dof = model.dof_index(i, dir);
                if !fixed[dof] {
                    let m_i = mass[dof];
                    let phi_i = phi[dof];
                    free_nodes.push((i, m_i * phi_i));
                }
            }
        }
    }

    // Normalise so that Σ|F| = 1.
    let total: f64 = free_nodes.iter().map(|(_, f)| f.abs()).sum();
    if total < 1e-15 {
        return Ok(Vec::new());
    }
    for (_, f) in &mut free_nodes {
        *f /= total;
    }

    Ok(free_nodes)
}

/// Build a fresh `FrameModel3D` with the given releases and pushover loads.
///
/// Copies geometry, sections, supports, and mass from `base`, but **not**
/// existing loads — only the pushover load pattern is applied.
fn build_stage_model(
    base: &FrameModel3D,
    releases: &[EndReleases3D],
    load_pattern: &LoadPattern,
    _dir: usize,
) -> Result<FrameModel3D, FemError> {
    let mut m = FrameModel3D::new();

    // Nodes.
    for i in 0..base.n_nodes() {
        let c = base.node(i).expect("node in range").coords();
        m.add_node(c.0, c.1, c.2)?;
    }

    // Members with sections and releases.
    for i in 0..base.n_members() {
        let src = base.member(i).expect("member in range");
        let sec: FrameSection3D = src.section().clone();
        let rv = src.ref_vec();
        let idx = m.add_member(src.node_i(), src.node_j(), sec, rv)?;
        m.set_member_releases(idx, releases[i])?;

        // Copy mass per length.
        let mpl = base.member_mass_per_lengths()[i];
        if mpl > 0.0 {
            m.set_member_mass_per_length(idx, mpl)?;
        }
    }

    // Nodal masses.
    for i in 0..base.n_nodes() {
        let nm = base.nodal_masses()[i];
        if nm[0] > 0.0 || nm[1] > 0.0 || nm[2] > 0.0 {
            m.add_nodal_mass(i, nm[0])?;
        }
    }

    // Supports — copy from the base model's restrained DOF mask.
    let fixed = base.restrained_dof_mask();
    for node in 0..base.n_nodes() {
        for dof in 0..6 {
            let gi = base.dof_index(node, dof);
            if fixed[gi] {
                m.fix_dof(node, Dof3D::ALL[dof], 0.0)?;
            }
        }
    }

    // Apply the pushover load pattern.
    for &(node, force) in load_pattern {
        let mut f = [0.0_f64; 3];
        f[_dir] = force;
        m.add_nodal_load(node, f[0], f[1], f[2], 0.0, 0.0, 0.0)?;
    }

    Ok(m)
}

/// Extract nodal displacements `[n_nodes][3]` from a result, scaled by `λ`.
fn extract_nodal_displacements(
    result: &FrameAnalysisResult3D,
    n_nodes: usize,
    scale: f64,
) -> Vec<[f64; 3]> {
    (0..n_nodes)
        .map(|i| {
            let base = 6 * i;
            [
                scale * result.displacements[base],
                scale * result.displacements[base + 1],
                scale * result.displacements[base + 2],
            ]
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame3d::FrameSection3D;

    fn cantilever_column() -> FrameModel3D {
        let mut m = FrameModel3D::new();
        let e = 200e9;
        let g = e / 2.6;
        let area = 0.01;
        let iy = 8.333e-6;
        let iz = iy;
        let j = 1.667e-5;
        let sec = FrameSection3D::new(e, g, area, iy, iz, j).unwrap();
        let base = m.add_node(0.0, 0.0, 0.0).unwrap();
        let top = m.add_node(0.0, 0.0, 3.0).unwrap();
        m.add_member(base, top, sec, [1.0, 0.0, 0.0]).unwrap();
        m.fix_node(base).unwrap();
        m.set_member_mass_per_length(0, 7850.0 * area).unwrap();
        m
    }

    fn two_story_frame() -> FrameModel3D {
        let mut m = FrameModel3D::new();
        let e = 200e9;
        let g = e / 2.6;
        let sec = FrameSection3D::new(e, g, 0.01, 8.333e-6, 8.333e-6, 1.667e-5).unwrap();
        // Nodes: 0=base, 1=level1, 2=level2
        m.add_node(0.0, 0.0, 0.0).unwrap();
        m.add_node(0.0, 0.0, 3.0).unwrap();
        m.add_node(0.0, 0.0, 6.0).unwrap();
        m.add_member(0, 1, sec, [1.0, 0.0, 0.0]).unwrap();
        m.add_member(1, 2, sec, [1.0, 0.0, 0.0]).unwrap();
        m.fix_node(0).unwrap();
        m.set_member_mass_per_length(0, 7850.0 * 0.01).unwrap();
        m.set_member_mass_per_length(1, 7850.0 * 0.01).unwrap();
        m
    }

    #[test]
    fn pushover_cantilever_produces_curve() {
        let model = cantilever_column();
        let params = PushoverParams {
            pattern: PushoverLoadPattern::Uniform,
            direction: 0,
            target_displacement: 0.0,
            max_steps: 10,
            yield_strength: 250e6,
        };
        let result = solve_pushover(&model, &params).unwrap();
        assert!(result.steps.len() >= 1);
        assert!(result.max_base_shear > 0.0);
        assert!(result.max_displacement > 0.0);
    }

    #[test]
    fn pushover_two_story_forms_hinges() {
        let model = two_story_frame();
        let params = PushoverParams {
            pattern: PushoverLoadPattern::Triangular,
            direction: 0,
            target_displacement: 0.0,
            max_steps: 10,
            yield_strength: 250e6,
        };
        let result = solve_pushover(&model, &params).unwrap();
        assert!(result.steps.len() >= 1);
        // A two-story frame should form at least one hinge before collapse.
        assert!(result.n_hinges >= 1 || result.collapsed || result.steps.len() > 1);
    }

    #[test]
    fn pushover_target_displacement_stops() {
        let model = cantilever_column();
        let params = PushoverParams {
            pattern: PushoverLoadPattern::Uniform,
            direction: 0,
            target_displacement: 0.001, // 1 mm
            max_steps: 20,
            yield_strength: 250e6,
        };
        let result = solve_pushover(&model, &params).unwrap();
        assert!(result.target_reached || result.max_displacement >= 0.001);
    }

    #[test]
    fn pushover_rejects_shells() {
        let mut m = FrameModel3D::new();
        let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
        let n1 = m.add_node(1.0, 0.0, 0.0).unwrap();
        let n2 = m.add_node(1.0, 1.0, 0.0).unwrap();
        let n3 = m.add_node(0.0, 1.0, 0.0).unwrap();
        let mat = crate::shell::ShellMaterial::new(200e9, 0.3).unwrap();
        m.add_shell_quad4([n0, n1, n2, n3], mat, 0.01).unwrap();
        let result = solve_pushover(&m, &PushoverParams::default());
        assert!(result.is_err());
    }

    #[test]
    fn pushover_modal_pattern_works() {
        let model = cantilever_column();
        let params = PushoverParams {
            pattern: PushoverLoadPattern::Modal,
            direction: 0,
            target_displacement: 0.0,
            max_steps: 5,
            yield_strength: 250e6,
        };
        let result = solve_pushover(&model, &params).unwrap();
        assert!(result.steps.len() >= 1);
        assert!(result.max_base_shear > 0.0);
    }

    #[test]
    fn load_pattern_labels() {
        assert_eq!(PushoverLoadPattern::Uniform.label(), "Uniform");
        assert_eq!(PushoverLoadPattern::Triangular.label(), "Triangular");
        assert_eq!(PushoverLoadPattern::Modal.label(), "Modal");
        assert_eq!(PushoverLoadPattern::ALL.len(), 3);
    }
}
