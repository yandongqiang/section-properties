//! Civil NX P4: boundary data (springs, links, end offsets, node local
//! axes) and the tapered-member hand-off to the solver.

use std::collections::HashMap;

use structural_analysis::{FrameModel3D, FrameSection3D, Link3D, Taper3D, TaperVariation};

use super::{EditError, EditMember, EditModel, NodeId};
use crate::boundary::BoundaryData;
use crate::properties::{self, SectionShape, Variation, translate_civil_error};

fn op(msg: impl Into<String>) -> EditError {
    EditError::InvalidOperation(msg.into())
}

fn build(e: structural_analysis::FemError) -> EditError {
    EditError::FrameModelBuild(format!("{e}"))
}

fn variation(v: Variation) -> TaperVariation {
    match v {
        Variation::Linear => TaperVariation::Linear,
        Variation::Parabolic => TaperVariation::Parabolic,
        Variation::Cubic => TaperVariation::Cubic,
    }
}

impl EditModel {
    /// Boundary-tab data.
    pub fn boundary(&self) -> &BoundaryData {
        &self.boundary
    }

    /// Replace the boundary data (validated; one revision bump).
    pub fn set_boundary(&mut self, data: BoundaryData) -> Result<(), EditError> {
        self.validate_boundary(&data)?;
        if data != self.boundary {
            self.boundary = data;
            self.bump_revision();
        }
        Ok(())
    }

    /// Edit the boundary data in place (validated; rolled back on error).
    pub fn edit_boundary(&mut self, f: impl FnOnce(&mut BoundaryData)) -> Result<(), EditError> {
        let mut d = self.boundary.clone();
        f(&mut d);
        self.set_boundary(d)
    }

    /// Restore the boundary data (deserialization).  No revision bump.
    pub fn set_boundary_parts(&mut self, data: BoundaryData) {
        self.boundary = data;
    }

    /// Validate boundary data against this model's nodes / members /
    /// plates (B1a: surface-spring definitions reference plates).
    pub fn validate_boundary(&self, data: &BoundaryData) -> Result<(), EditError> {
        let nodes: Vec<u32> = self.nodes.iter().map(|n| n.id.0).collect();
        let members: Vec<u32> = self.members.iter().map(|m| m.id.0).collect();
        let plates: Vec<u32> = self.plates.plates.iter().map(|p| p.id).collect();
        data.validate(&nodes, &members, &plates).map_err(op)?;
        for o in &data.end_offsets {
            let m = self
                .members
                .iter()
                .find(|m| m.id.0 == o.member)
                .ok_or_else(|| op("element missing"))?;
            let (pi, pj) = self.member_points(m)?;
            let len = (0..3).map(|k| (pj[k] - pi[k]).powi(2)).sum::<f64>().sqrt();
            let (a, b) = o.lengths(pi, pj);
            if a + b >= 0.99 * len {
                return Err(op(format!(
                    "element {}: end offsets leave no flexible length",
                    o.member
                )));
            }
        }
        Ok(())
    }

    fn member_points(&self, m: &EditMember) -> Result<([f64; 3], [f64; 3]), EditError> {
        let a = self
            .node(m.node_i)
            .ok_or(EditError::NodeNotFound(m.node_i))?;
        let b = self
            .node(m.node_j)
            .ok_or(EditError::NodeNotFound(m.node_j))?;
        Ok(([a.x, a.y, a.z], [b.x, b.y, b.z]))
    }

    /// Non-prismatic solver data for a member whose section is *Tapered*:
    /// the member's own section carries the i-end values, the j-end
    /// values are computed from the j shape.
    pub fn member_taper(&self, member: &EditMember) -> Result<Option<Taper3D>, EditError> {
        let Some(sid) = member.section_id else {
            return Ok(None);
        };
        let Some(sec) = self.sections.iter().find(|s| s.id == sid) else {
            return Ok(None);
        };
        let SectionShape::Tapered {
            j, y_var, z_var, ..
        } = &sec.shape
        else {
            return Ok(None);
        };
        let vj = properties::compute(j)
            .map_err(|e| EditError::InvalidSection(translate_civil_error(&e)))?;
        let s = member.section;
        let mut section_j = FrameSection3D::new(s.E(), s.G(), vj.area, vj.iy, vj.iz, vj.j)
            .map_err(|e| EditError::InvalidSection(format!("{e:?}")))?;
        // Timoshenko: j-end shear areas (Auto: estimate of the j shape;
        // User: the same areas at both ends; Off / option off: none).
        let ai = self.member_shear_areas(member);
        if ai.iter().any(|a| *a > 0.0) {
            let aj = match sec.shear {
                properties::ShearAreaMode::Auto => {
                    properties::shear_area_estimate(j).map_or([0.0; 2], |(a, b)| [a, b])
                }
                _ => ai,
            };
            section_j = section_j
                .with_shear_areas(aj[0], aj[1])
                .map_err(|e| EditError::InvalidSection(format!("{e:?}")))?;
        }
        Ok(Some(Taper3D {
            section_j,
            var_y: variation(*y_var),
            var_z: variation(*z_var),
        }))
    }

    /// Hand the boundary data to a solver model.
    pub(super) fn apply_boundary(
        &self,
        model: &mut FrameModel3D,
        id_to_idx: &HashMap<NodeId, usize>,
    ) -> Result<(), EditError> {
        let b = &self.boundary;
        let idx = |n: u32| {
            id_to_idx
                .get(&NodeId(n))
                .copied()
                .ok_or(EditError::NodeNotFound(NodeId(n)))
        };
        for a in &b.node_axes {
            model
                .set_node_axes(idx(a.node)?, a.matrix())
                .map_err(build)?;
        }
        for s in &b.point_springs {
            model
                .add_point_spring(idx(s.node)?, s.k, s.kind.to_solver())
                .map_err(build)?;
        }
        for s in &b.general_springs {
            model
                .add_general_spring(idx(s.node)?, s.k, s.kind.to_solver())
                .map_err(build)?;
        }
        // B1a surface springs: expand after the manual point/general
        // springs (the expansion's `spring_index` invariant), before
        // links.  Vertical normal on a node without local axes takes
        // the point-spring path; everything else is the rank-1
        // general spring k·n·nᵀ, rotated into the node DOF axes
        // (R rows = local axes) as k·(R n)(R n)ᵀ when the node has
        // local axes — so a raft node with local axes still gets a
        // true global-Z spring, not a local-z one.
        for g in self.surface_spring_expansion()? {
            let ni = idx(g.node)?;
            let vertical = g.n[0].abs() < 1e-12 && g.n[1].abs() < 1e-12;
            if vertical && model.node_axes(ni).is_none() {
                model
                    .add_point_spring(ni, [0.0, 0.0, g.k, 0.0, 0.0, 0.0], g.kind.to_solver())
                    .map_err(build)?;
            } else {
                let m = match model.node_axes(ni) {
                    Some(r) => [
                        r[0][0] * g.n[0] + r[0][1] * g.n[1] + r[0][2] * g.n[2],
                        r[1][0] * g.n[0] + r[1][1] * g.n[1] + r[1][2] * g.n[2],
                        r[2][0] * g.n[0] + r[2][1] * g.n[1] + r[2][2] * g.n[2],
                    ],
                    None => g.n,
                };
                let mut k = [[0.0; 6]; 6];
                for a in 0..3 {
                    for c in 0..3 {
                        k[a][c] = g.k * m[a] * m[c];
                    }
                }
                model
                    .add_general_spring(ni, k, g.kind.to_solver())
                    .map_err(build)?;
            }
        }
        // B1b soil springs (m-method): expand after the B1a surface
        // springs (the expansion's `spring_index` invariant), before
        // links.  Global X/Y springs: point-spring path on nodes
        // without local axes; with local axes the diagonal global
        // matrix is rotated into the node DOF axes as R·diag·Rᵀ
        // (R rows = local axes), so SDx/SDy never silently become
        // local-axis springs.
        for g in self.soil_spring_expansion()? {
            let ni = idx(g.node)?;
            match model.node_axes(ni) {
                None => {
                    model
                        .add_point_spring(
                            ni,
                            [g.k.0, g.k.1, 0.0, 0.0, 0.0, 0.0],
                            g.kind.to_solver(),
                        )
                        .map_err(build)?;
                }
                Some(r) => {
                    let d = [g.k.0, g.k.1, 0.0];
                    let mut k = [[0.0; 6]; 6];
                    for a in 0..3 {
                        for c in 0..3 {
                            k[a][c] = (0..3).map(|t| r[a][t] * d[t] * r[c][t]).sum();
                        }
                    }
                    model
                        .add_general_spring(ni, k, g.kind.to_solver())
                        .map_err(build)?;
                }
            }
        }
        for l in &b.elastic_links {
            model
                .add_link(Link3D::Elastic {
                    node_i: idx(l.node_i)?,
                    node_j: idx(l.node_j)?,
                    k: l.k,
                    ref_vec: l.ref_vec,
                    only: l.kind.to_solver(),
                })
                .map_err(build)?;
        }
        for d in &b.seismic_devices {
            // F3: equivalent-linear stiffness at the design
            // displacement (partial: bilinear backbone is in the
            // design check, not the nonlinear solver yet).
            model
                .add_link(Link3D::Elastic {
                    node_i: idx(d.node_i)?,
                    node_j: idx(d.node_j)?,
                    k: d.solver_k(),
                    ref_vec: [0.0, 0.0, 1.0],
                    only: structural_analysis::SpringDirection::Linear,
                })
                .map_err(build)?;
        }
        for r in &b.rigid_links {
            for &s in &r.slaves {
                model
                    .add_link(Link3D::Rigid {
                        master: idx(r.master)?,
                        slave: idx(s)?,
                        dofs: r.dofs,
                    })
                    .map_err(build)?;
            }
        }
        for o in &b.end_offsets {
            let Some(mi) = self.members.iter().position(|m| m.id.0 == o.member) else {
                return Err(op(format!("element {} does not exist", o.member)));
            };
            let (pi, pj) = self.member_points(&self.members[mi])?;
            model
                .set_member_offsets(mi, o.global_vectors(pi, pj))
                .map_err(build)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use crate::boundary::{EndOffset, OffsetCoord, PointSpring, SpringKind};
    use crate::edit_model::{EditModel, SupportSpec};
    use structural_analysis::Dof3D;

    fn cantilever() -> (
        EditModel,
        crate::edit_model::NodeId,
        crate::edit_model::NodeId,
    ) {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.set_support(a, SupportSpec::fixed()).unwrap();
        (m, a, b)
    }

    #[test]
    fn point_spring_and_offsets_reach_the_solver() {
        let (mut m, _a, b) = cantilever();
        let before = m.revision();
        m.edit_boundary(|d| {
            d.point_springs.push(PointSpring {
                node: b.0,
                k: [0.0, 0.0, 1.0e6, 0.0, 0.0, 0.0],
                kind: SpringKind::Linear,
            })
        })
        .unwrap();
        assert!(m.revision() > before);
        let fm = m.to_frame_model().unwrap();
        assert_eq!(fm.springs().len(), 1);
        // Offsets that eat the whole element are rejected.
        let mid = m.members()[0].id.0;
        let bad = m.edit_boundary(|d| {
            d.end_offsets.push(EndOffset {
                member: mid,
                coord: OffsetCoord::Element,
                i: [2.0, 0.0, 0.0],
                j: [1.5, 0.0, 0.0],
            })
        });
        assert!(bad.is_err());
        assert!(m.boundary().end_offsets.is_empty(), "rolled back");
        m.edit_boundary(|d| {
            d.end_offsets.push(EndOffset {
                member: mid,
                coord: OffsetCoord::Element,
                i: [0.3, 0.0, 0.0],
                j: [0.0; 3],
            })
        })
        .unwrap();
        let fm = m.to_frame_model().unwrap();
        assert_eq!(fm.member(0).unwrap().offsets()[0], [0.3, 0.0, 0.0]);
        // Deleting the node removes its spring.
        m.delete_node_cascade(b).unwrap();
        assert!(m.boundary().point_springs.is_empty() && m.boundary().end_offsets.is_empty());
        let _ = Dof3D::Ux;
    }
}
