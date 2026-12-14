//! Civil NX P5: Load-tab data (temperatures, trapezoidal / partial beam
//! loads, per-case specified displacements, nodal masses, combination
//! types) and its hand-off to the solver.

use std::collections::HashMap;

use structural_analysis::{Dof3D, FrameModel3D};

use super::{
    EditError, EditMember, EditModel, LoadCaseId, MemberId, NodeId, PARALLEL_TOL, SupportSpec,
};
use crate::loads::{DEFAULT_ALPHA, LoadsData};

fn op(msg: impl Into<String>) -> EditError {
    EditError::InvalidOperation(msg.into())
}

fn build(e: structural_analysis::FemError) -> EditError {
    EditError::FrameModelBuild(format!("{e}"))
}

const DOF_NAMES: [&str; 6] = ["Dx", "Dy", "Dz", "Rx", "Ry", "Rz"];

impl EditModel {
    /// Load-tab (P5) data.
    pub fn loads(&self) -> &LoadsData {
        &self.loads
    }

    /// Loader helper: set *Consider shear deformation* without validation
    /// or a revision bump (old files load with it off).
    pub(crate) fn set_shear_deformation_raw(&mut self, on: bool) {
        self.loads.analysis.structure.shear_deformation = on;
        self.loads.analysis.structure.section_fem_auto = on;
    }

    /// Switch the automatic section FEM (Section dialog; undoable via the
    /// caller's snapshot).
    pub fn set_section_fem_auto(&mut self, on: bool) {
        if self.loads.analysis.structure.section_fem_auto != on {
            self.loads.analysis.structure.section_fem_auto = on;
            self.bump_revision();
        }
    }

    /// Switch *Consider shear deformation* (Structure Type; undoable via
    /// the caller's snapshot).
    pub fn set_shear_deformation(&mut self, on: bool) {
        if self.loads.analysis.structure.shear_deformation != on {
            self.loads.analysis.structure.shear_deformation = on;
            self.bump_revision();
        }
    }

    /// Replace the P5 load data (validated; one revision bump).
    pub fn set_loads(&mut self, mut data: LoadsData) -> Result<(), EditError> {
        data.prune_dyn_terms();
        self.validate_loads(&data)?;
        if data != self.loads {
            self.loads = data;
            self.bump_revision();
        }
        Ok(())
    }

    /// Edit the P5 load data in place (validated; rolled back on error).
    pub fn edit_loads(&mut self, f: impl FnOnce(&mut LoadsData)) -> Result<(), EditError> {
        let mut d = self.loads.clone();
        f(&mut d);
        self.set_loads(d)
    }

    /// Restore the P5 load data (deserialization).  No revision bump.
    pub fn set_loads_parts(&mut self, data: LoadsData) {
        self.loads = data;
    }

    /// Validate P5 load data against this model.
    pub fn validate_loads(&self, data: &LoadsData) -> Result<(), EditError> {
        let nodes: Vec<u32> = self.nodes.iter().map(|n| n.id.0).collect();
        let members: Vec<u32> = self.members.iter().map(|m| m.id.0).collect();
        let cases: Vec<u32> = self.load_cases.iter().map(|c| c.id.0).collect();
        let combos: Vec<u32> = self.combinations.iter().map(|c| c.id.0).collect();
        data.validate(&nodes, &members, &cases, &combos)
            .map_err(op)?;
        data.cable.validate(&nodes, &members, &cases).map_err(op)?;
        for s in &data.settlements {
            self.check_settlement_restrained(NodeId(s.node), &s.disp)?;
        }
        let plates: Vec<u32> = self.plates.plates.iter().map(|p| p.id).collect();
        data.storey
            .validate(&nodes, &members, &cases, &plates)
            .map_err(op)?;
        for g in &data.storey.settlement_groups {
            for n in &g.nodes {
                self.check_settlement_restrained(NodeId(*n), &g.disp)?;
            }
        }
        Ok(())
    }

    fn check_settlement_restrained(
        &self,
        node: NodeId,
        disp: &[Option<f64>; 6],
    ) -> Result<(), EditError> {
        let spec = self.support(node).copied().unwrap_or_default();
        for (a, d) in disp.iter().enumerate() {
            if d.is_some() && spec.dofs()[a].is_none() {
                return Err(op(format!(
                    "specified displacement at node {} {}: the DOF must be restrained by a support",
                    node.0, DOF_NAMES[a]
                )));
            }
        }
        Ok(())
    }

    /// Support spec of `node` in load case `case`: the specified
    /// displacements of that case replace the support's own values.
    pub fn case_support_spec(
        &self,
        node: NodeId,
        spec: SupportSpec,
        case: LoadCaseId,
    ) -> Result<SupportSpec, EditError> {
        let mut out = spec;
        for s in self
            .loads
            .settlements
            .iter()
            .filter(|s| s.case == case.0 && s.node == node.0)
        {
            self.check_settlement_restrained(node, &s.disp)?;
            for (a, dof) in Dof3D::ALL.into_iter().enumerate() {
                if let Some(v) = s.disp[a] {
                    out.set_dof(dof, Some(v));
                }
            }
        }
        // Round 3 settlement groups (same restrained-DOF rule).
        for g in self
            .loads
            .storey
            .settlement_groups
            .iter()
            .filter(|g| g.case == case.0 && g.nodes.contains(&node.0))
        {
            self.check_settlement_restrained(node, &g.disp)?;
            for (a, dof) in Dof3D::ALL.into_iter().enumerate() {
                if let Some(v) = g.disp[a] {
                    out.set_dof(dof, Some(v));
                }
            }
        }
        Ok(out)
    }

    /// Thermal expansion coefficient of a member (its material's, else
    /// [`DEFAULT_ALPHA`]).
    pub fn member_alpha(&self, member: &EditMember) -> f64 {
        member
            .material
            .and_then(|id| self.materials.iter().find(|m| m.id == id))
            .map(|m| m.alpha)
            .unwrap_or(DEFAULT_ALPHA)
    }

    /// Local axes of a member (rows = local x, y, z in global), mirroring
    /// the solver's `FrameElement3D::local_axes`.
    pub fn member_local_axes(&self, member: &EditMember) -> Result<[[f64; 3]; 3], EditError> {
        let a = self
            .node(member.node_i)
            .ok_or(EditError::NodeNotFound(member.node_i))?;
        let b = self
            .node(member.node_j)
            .ok_or(EditError::NodeNotFound(member.node_j))?;
        let d = [b.x - a.x, b.y - a.y, b.z - a.z];
        let len = d[0].hypot(d[1]).hypot(d[2]);
        if len < 1e-12 {
            return Err(EditError::ZeroLengthMember);
        }
        let x = [d[0] / len, d[1] / len, d[2] / len];
        let rv = member.ref_vec;
        let rn = rv[0].hypot(rv[1]).hypot(rv[2]);
        let c = [
            x[1] * rv[2] - x[2] * rv[1],
            x[2] * rv[0] - x[0] * rv[2],
            x[0] * rv[1] - x[1] * rv[0],
        ];
        let cn = c[0].hypot(c[1]).hypot(c[2]);
        if rn < 1e-12 || cn / rn < PARALLEL_TOL {
            return Err(EditError::InvalidRefVec(
                "reference vector parallel to member axis".into(),
            ));
        }
        let z = [c[0] / cn, c[1] / cn, c[2] / cn];
        let y = [
            z[1] * x[2] - z[2] * x[1],
            z[2] * x[0] - z[0] * x[2],
            z[0] * x[1] - z[1] * x[0],
        ];
        Ok([x, y, z])
    }

    /// Partial-span loads of `member` in `case`, resolved into local
    /// components: `(dir 0/1/2, xi1, xi2, q1, q2)` (for diagrams).
    pub fn member_trapezoids_local(
        &self,
        member: MemberId,
        case: LoadCaseId,
    ) -> Vec<crate::edit_model::LocalTrapezoid> {
        let Some(m) = self.member(member) else {
            return Vec::new();
        };
        let Ok(axes) = self.member_local_axes(m) else {
            return Vec::new();
        };
        let mut out = Vec::new();
        for l in self
            .loads
            .trapezoids
            .iter()
            .filter(|l| l.case == case.0 && l.member == member.0)
        {
            let c = l.dir.local_components(&axes);
            for (k, ck) in c.iter().enumerate() {
                if ck.abs() > 1e-14 {
                    out.push((k, l.xi1, l.xi2, l.q1 * ck, l.q2 * ck));
                }
            }
        }
        out
    }

    /// Free thermal strain and curvatures `(ε, κz, κy)` of a member in a
    /// load case (sum of system / element / gradient / section loads).
    pub fn member_thermal(&self, member: &EditMember, case: LoadCaseId) -> (f64, f64, f64) {
        let alpha = self.member_alpha(member);
        let id = member.id.0;
        let c = case.0;
        let l = &self.loads;
        let mut dt = 0.0;
        let (mut kz, mut ky) = (0.0, 0.0);
        for t in l.system_temps.iter().filter(|t| t.case == c) {
            dt += t.final_t - t.initial;
        }
        for t in l
            .element_temps
            .iter()
            .filter(|t| t.case == c && t.member == id)
        {
            dt += t.dt;
        }
        for g in l.gradients.iter().filter(|g| g.case == c && g.member == id) {
            if g.h_y > 0.0 {
                kz -= alpha * g.dt_y / g.h_y;
            }
            if g.h_z > 0.0 {
                ky += alpha * g.dt_z / g.h_z;
            }
        }
        for t in l
            .section_temps
            .iter()
            .filter(|t| t.case == c && t.member == id)
        {
            dt += 0.5 * (t.t_top + t.t_bottom);
            let grad = alpha * (t.t_top - t.t_bottom) / t.h;
            if t.dir == 1 {
                kz -= grad;
            } else {
                ky += grad;
            }
        }
        (alpha * dt, kz, ky)
    }

    /// Hand the P5 loads of `case` to a solver model.
    pub(super) fn apply_p5_loads(
        &self,
        model: &mut FrameModel3D,
        case: LoadCaseId,
        member_idx: &HashMap<MemberId, usize>,
    ) -> Result<(), EditError> {
        // Specified displacements on nodes without a (restraining) support.
        for s in self.loads.settlements.iter().filter(|s| s.case == case.0) {
            self.check_settlement_restrained(NodeId(s.node), &s.disp)?;
        }
        for member in &self.members {
            let idx = *member_idx
                .get(&member.id)
                .ok_or(EditError::MemberNotFound(member.id))?;
            for (k, x1, x2, q1, q2) in self.member_trapezoids_local(member.id, case) {
                model
                    .add_trapezoid_load(idx, k, x1, x2, q1, q2)
                    .map_err(build)?;
            }
            let (eps, kz, ky) = self.member_thermal(member, case);
            if eps != 0.0 || kz != 0.0 || ky != 0.0 {
                model.add_thermal_load(idx, eps, kz, ky).map_err(build)?;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use crate::edit_model::{EditModel, LoadCaseId, SupportSpec};
    use crate::loads::*;
    use structural_analysis::{Dof3D, FrameSolver3D};

    fn clamped() -> EditModel {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.set_support(a, SupportSpec::fixed()).unwrap();
        m.set_support(b, SupportSpec::fixed()).unwrap();
        m
    }

    fn solve(m: &EditModel, case: LoadCaseId) -> structural_analysis::FrameAnalysisResult3D {
        FrameSolver3D::from_model(&m.to_frame_model_for_case(case).unwrap())
            .unwrap()
            .solve()
            .unwrap()
    }

    #[test]
    fn temperatures_reach_the_solver_per_case() {
        let mut m = clamped();
        let t = m.add_load_case("T+").unwrap();
        let mid = m.members()[0].id.0;
        m.edit_loads(|d| {
            d.system_temps.push(SystemTemperature {
                case: t.0,
                initial: 10.0,
                final_t: 30.0,
            });
            d.element_temps.push(ElementTemperature {
                case: t.0,
                member: mid,
                dt: 5.0,
            });
        })
        .unwrap();
        let s = m.members()[0].section;
        let r = solve(&m, t);
        let f = r.member_end_forces(0).unwrap();
        let want = s.E() * s.area() * DEFAULT_ALPHA * 25.0;
        assert!((f[0] - want).abs() < 1e-9 * want, "{} vs {want}", f[0]);
        // The DL case carries no temperature.
        let r0 = solve(&m, LoadCaseId(0));
        assert!(r0.member_end_forces(0).unwrap()[0].abs() < 1e-9);
        // Deleting the case drops its loads.
        m.delete_load_case(t).unwrap();
        assert!(m.loads().is_empty());
    }

    #[test]
    fn settlement_is_per_case_and_must_be_restrained() {
        let mut m = clamped();
        let s = m.add_load_case("SM").unwrap();
        let b = m.nodes()[1].id.0;
        m.edit_loads(|d| {
            d.settlements.push(SpecifiedDisplacement {
                case: s.0,
                node: b,
                disp: [None, Some(-0.01), None, None, None, None],
            })
        })
        .unwrap();
        let r = solve(&m, s);
        assert!((r.displacement(1, Dof3D::Uy).unwrap() + 0.01).abs() < 1e-15);
        let r0 = solve(&m, LoadCaseId(0));
        assert_eq!(r0.displacement(1, Dof3D::Uy).unwrap(), 0.0);
        // A DOF without a support is rejected.
        m.set_support(m.nodes()[1].id, SupportSpec::pinned())
            .unwrap();
        let bad = m.edit_loads(|d| {
            d.settlements.push(SpecifiedDisplacement {
                case: 0,
                node: b,
                disp: [None, None, None, None, None, Some(0.01)],
            })
        });
        assert!(bad.is_err());
        // Removing the support afterwards makes the solve fail clearly.
        m.clear_support(m.nodes()[1].id).unwrap();
        let err = m.to_frame_model_for_case(s).unwrap_err().message();
        assert!(err.contains("restrained by a support"), "{err}");
    }

    #[test]
    fn global_trapezoid_on_inclined_member() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 4.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.set_support(a, SupportSpec::fixed()).unwrap();
        m.set_support(b, SupportSpec::fixed()).unwrap();
        let mid = m.members()[0].id.0;
        m.edit_loads(|d| {
            d.trapezoids.push(TrapezoidLoad {
                case: 0,
                member: mid,
                dir: LoadDir::GlobalY,
                xi1: 0.0,
                xi2: 1.0,
                q1: -1.0e3,
                q2: -1.0e3,
            })
        })
        .unwrap();
        let r = solve(&m, LoadCaseId(0));
        // Total vertical reaction = q·L (load per member length).
        let ry = r.reaction(0, Dof3D::Uy).unwrap() + r.reaction(1, Dof3D::Uy).unwrap();
        assert!((ry - 5.0e3).abs() < 1e-6, "{ry}");
    }
}
