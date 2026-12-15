//! Roadmap round 3 solver hand-off: floor-load distribution to edge
//! beams (trapezoidal solver loads), plane / hydrostatic / earth
//! pressures lumped to plate nodes, group temperatures, settlement
//! groups and rigid-diaphragm constraints.  Data lives in
//! [`crate::storey::StoreyData`] inside `LoadsData`.

use std::collections::HashMap;

use structural_analysis::{FrameModel3D, Link3D};

use super::{EditError, EditModel, LoadCaseId, MemberId, NodeId};
use crate::loads::LoadDir;
use crate::storey::{FloorDistribution, FloorPart, PanelEdge, distribute_floor, polygon_area};

fn op(msg: impl Into<String>) -> EditError {
    EditError::InvalidOperation(msg.into())
}

fn build(e: structural_analysis::FemError) -> EditError {
    EditError::FrameModelBuild(format!("{e}"))
}

/// Edge geometry of a panel: `(fixed coordinate value, axis of the
/// fixed coordinate, start, end)` with the running coordinate going
/// start → end.
fn edge_geom(rect: [f64; 4], edge: PanelEdge) -> (f64, usize, f64, f64) {
    let [x1, y1, x2, y2] = rect;
    match edge {
        PanelEdge::XMin => (x1, 0, y1, y2),
        PanelEdge::XMax => (x2, 0, y1, y2),
        PanelEdge::YMin => (y1, 1, x1, x2),
        PanelEdge::YMax => (y2, 1, x1, x2),
    }
}

fn profile_q(profile: &[(f64, f64)], t: f64) -> f64 {
    if t <= profile[0].0 {
        return profile[0].1;
    }
    for w in profile.windows(2) {
        if t <= w[1].0 {
            let span = w[1].0 - w[0].0;
            if span < 1e-12 {
                return w[1].1;
            }
            return w[0].1 + (w[1].1 - w[0].1) * (t - w[0].0) / span;
        }
    }
    profile[profile.len() - 1].1
}

impl EditModel {
    /// Beams found along each distributed edge of a floor panel:
    /// `(edge, member ids)` — the GUI preview / validation surface.
    pub fn floor_edge_beams(&self, assign_id: u32) -> Vec<(PanelEdge, Vec<u32>)> {
        let data = &self.loads.storey;
        let Some(a) = data.floor_loads.iter().find(|f| f.id == assign_id) else {
            return Vec::new();
        };
        let lx = a.rect[2] - a.rect[0];
        let ly = a.rect[3] - a.rect[1];
        distribute_floor(lx, ly, 1.0, a.distribution, data.yield_factor)
            .into_iter()
            .map(|e| {
                let beams = self
                    .edge_beam_segments(a.rect, a.z, e.edge)
                    .into_iter()
                    .map(|(mid, _, _)| mid)
                    .collect();
                (e.edge, beams)
            })
            .collect()
    }

    /// Members collinear with a panel edge at height `z`, as
    /// `(member id, t_i, t_j)` with t the edge parameter of each end
    /// (may lie outside 0..1; overlap is applied by the caller).
    fn edge_beam_segments(&self, rect: [f64; 4], z: f64, edge: PanelEdge) -> Vec<(u32, f64, f64)> {
        let (fixed, axis, start, end) = edge_geom(rect, edge);
        let run = 1 - axis;
        let len = end - start;
        let mut out = Vec::new();
        for m in &self.members {
            let (Some(a), Some(b)) = (self.node(m.node_i), self.node(m.node_j)) else {
                continue;
            };
            let pa = [a.x, a.y, a.z];
            let pb = [b.x, b.y, b.z];
            if (pa[2] - z).abs() > 0.01 || (pb[2] - z).abs() > 0.01 {
                continue;
            }
            if (pa[axis] - fixed).abs() > 0.01 || (pb[axis] - fixed).abs() > 0.01 {
                continue;
            }
            let ta = (pa[run] - start) / len;
            let tb = (pb[run] - start) / len;
            if ta.max(tb) < 0.0 || ta.min(tb) > 1.0 || (ta - tb).abs() < 1e-9 {
                continue;
            }
            out.push((m.id.0, ta, tb));
        }
        out
    }

    /// Hand the round-3 loads of `case` to a solver model.
    pub(super) fn apply_storey_loads(
        &self,
        model: &mut FrameModel3D,
        case: LoadCaseId,
        member_idx: &HashMap<MemberId, usize>,
        id_to_idx: &HashMap<NodeId, usize>,
    ) -> Result<(), EditError> {
        let data = &self.loads.storey;
        // ── Floor loads ──
        for a in &data.floor_loads {
            let Some(ty) = data.floor_type(a.type_id) else {
                continue;
            };
            let mut parts: Vec<f64> = Vec::new();
            if a.part != FloorPart::LiveOnly && a.dead_case == case.0 {
                parts.push(ty.dead);
            }
            if a.part != FloorPart::DeadOnly && a.live_case == case.0 {
                parts.push(ty.live);
            }
            let q: f64 = parts.iter().sum();
            if q == 0.0 {
                continue;
            }
            let lx = a.rect[2] - a.rect[0];
            let ly = a.rect[3] - a.rect[1];
            if a.distribution == FloorDistribution::PlatePressure {
                // Lump q·A_plate to the plate nodes (−Z).
                let mut any = false;
                for p in &self.plates.plates {
                    let pts: Vec<[f64; 3]> = p
                        .nodes
                        .iter()
                        .filter_map(|n| self.node(NodeId(*n)).map(|n| [n.x, n.y, n.z]))
                        .collect();
                    if pts.len() != p.nodes.len() || pts.is_empty() {
                        continue;
                    }
                    let c = [
                        pts.iter().map(|p| p[0]).sum::<f64>() / pts.len() as f64,
                        pts.iter().map(|p| p[1]).sum::<f64>() / pts.len() as f64,
                        pts.iter().map(|p| p[2]).sum::<f64>() / pts.len() as f64,
                    ];
                    if c[0] < a.rect[0] - 0.01
                        || c[0] > a.rect[2] + 0.01
                        || c[1] < a.rect[1] - 0.01
                        || c[1] > a.rect[3] + 0.01
                        || (c[2] - a.z).abs() > 0.01
                    {
                        continue;
                    }
                    any = true;
                    let fz = -q * polygon_area(&pts) / pts.len() as f64;
                    for n in &p.nodes {
                        let idx = *id_to_idx
                            .get(&NodeId(*n))
                            .ok_or(EditError::NodeNotFound(NodeId(*n)))?;
                        model
                            .add_nodal_load(idx, 0.0, 0.0, fz, 0.0, 0.0, 0.0)
                            .map_err(build)?;
                    }
                }
                if !any {
                    return Err(op(format!(
                        "floor load {}: no plate inside the panel for plate-pressure distribution",
                        a.id
                    )));
                }
                continue;
            }
            for e in distribute_floor(lx, ly, q, a.distribution, data.yield_factor) {
                let segs = self.edge_beam_segments(a.rect, a.z, e.edge);
                if segs.is_empty() {
                    return Err(op(format!(
                        "floor load {}: no beam along the {:?} panel edge at z = {}",
                        a.id, e.edge, a.z
                    )));
                }
                for (mid, ta, tb) in segs {
                    let member = self
                        .member(MemberId(mid))
                        .ok_or(EditError::MemberNotFound(MemberId(mid)))?;
                    let axes = self.member_local_axes(member)?;
                    // Global −Z resolved into local components.
                    let c = LoadDir::GlobalZ.local_components(&axes);
                    let idx = *member_idx
                        .get(&MemberId(mid))
                        .ok_or(EditError::MemberNotFound(MemberId(mid)))?;
                    // Overlap of the member's edge-parameter span with
                    // the panel edge [0, 1], subdivided at profile
                    // breakpoints.
                    let lo = ta.min(tb).max(0.0);
                    let hi = ta.max(tb).min(1.0);
                    if hi - lo < 1e-12 {
                        continue;
                    }
                    let mut cuts: Vec<f64> = vec![lo, hi];
                    for (t, _) in &e.profile {
                        if *t > lo && *t < hi {
                            cuts.push(*t);
                        }
                    }
                    cuts.sort_by(|x, y| x.partial_cmp(y).unwrap());
                    let xi_of = |t: f64| (t - ta) / (tb - ta);
                    for w in cuts.windows(2) {
                        let (t0, t1) = (w[0], w[1]);
                        let (q0, q1) = (profile_q(&e.profile, t0), profile_q(&e.profile, t1));
                        if q0 == 0.0 && q1 == 0.0 {
                            continue;
                        }
                        let (mut xi1, mut xi2, mut qa, mut qb) = (xi_of(t0), xi_of(t1), q0, q1);
                        if xi1 > xi2 {
                            std::mem::swap(&mut xi1, &mut xi2);
                            std::mem::swap(&mut qa, &mut qb);
                        }
                        for (k, ck) in c.iter().enumerate() {
                            if ck.abs() > 1e-14 {
                                model
                                    .add_trapezoid_load(idx, k, xi1, xi2, -qa * ck, -qb * ck)
                                    .map_err(build)?;
                            }
                        }
                    }
                }
            }
        }
        // ── Plane / hydrostatic / earth pressures ──
        for l in data.plane_loads.iter().filter(|l| l.case == case.0) {
            let dir = l.unit_dir();
            for &pid in &l.plates {
                let Some(p) = self.plates.plate(pid) else {
                    continue;
                };
                let pts: Vec<[f64; 3]> = p
                    .nodes
                    .iter()
                    .filter_map(|n| self.node(NodeId(*n)).map(|n| [n.x, n.y, n.z]))
                    .collect();
                if pts.len() != p.nodes.len() || pts.is_empty() {
                    continue;
                }
                let share = polygon_area(&pts) / pts.len() as f64;
                for (n, pt) in p.nodes.iter().zip(&pts) {
                    let mag = l.pressure_at(*pt) * share;
                    if mag == 0.0 {
                        continue;
                    }
                    let idx = *id_to_idx
                        .get(&NodeId(*n))
                        .ok_or(EditError::NodeNotFound(NodeId(*n)))?;
                    model
                        .add_nodal_load(
                            idx,
                            mag * dir[0],
                            mag * dir[1],
                            mag * dir[2],
                            0.0,
                            0.0,
                            0.0,
                        )
                        .map_err(build)?;
                }
            }
        }
        // ── Group temperatures ──
        for g in data.temp_groups.iter().filter(|g| g.case == case.0) {
            for &mid in &g.members {
                let Some(member) = self.member(MemberId(mid)) else {
                    continue;
                };
                let alpha = self.member_alpha(member);
                let eps = alpha * g.dt;
                let ky = if g.h > 0.0 {
                    alpha * g.dt_grad / g.h
                } else {
                    0.0
                };
                if eps != 0.0 || ky != 0.0 {
                    let idx = *member_idx
                        .get(&MemberId(mid))
                        .ok_or(EditError::MemberNotFound(MemberId(mid)))?;
                    model.add_thermal_load(idx, eps, 0.0, ky).map_err(build)?;
                }
            }
        }
        Ok(())
    }

    /// Rigid-diaphragm constraints of the defined storeys (in-plane
    /// UX/UY/RZ exact rigid links from the floor centroid node).
    pub(super) fn apply_diaphragms(
        &self,
        model: &mut FrameModel3D,
        id_to_idx: &HashMap<NodeId, usize>,
    ) -> Result<(), EditError> {
        let data = &self.loads.storey;
        for s in data.storeys.iter().filter(|s| s.rigid_diaphragm) {
            let floor = data.floor_nodes(self, s.id);
            if floor.len() < 2 {
                continue;
            }
            let pts: Vec<(u32, [f64; 3])> = floor
                .iter()
                .filter_map(|n| self.node(NodeId(*n)).map(|x| (*n, [x.x, x.y, x.z])))
                .collect();
            if pts.len() < 2 {
                continue;
            }
            let cen = [
                pts.iter().map(|p| p.1[0]).sum::<f64>() / pts.len() as f64,
                pts.iter().map(|p| p.1[1]).sum::<f64>() / pts.len() as f64,
            ];
            let master = pts
                .iter()
                .min_by(|a, b| {
                    let da = (a.1[0] - cen[0]).hypot(a.1[1] - cen[1]);
                    let db = (b.1[0] - cen[0]).hypot(b.1[1] - cen[1]);
                    da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
                })
                .unwrap()
                .0;
            let midx = *id_to_idx
                .get(&NodeId(master))
                .ok_or(EditError::NodeNotFound(NodeId(master)))?;
            for (n, _) in &pts {
                if *n == master {
                    continue;
                }
                let sidx = *id_to_idx
                    .get(&NodeId(*n))
                    .ok_or(EditError::NodeNotFound(NodeId(*n)))?;
                model
                    .add_link(Link3D::Rigid {
                        master: midx,
                        slave: sidx,
                        dofs: [true, true, false, false, false, true],
                    })
                    .map_err(build)?;
            }
        }
        Ok(())
    }
}

impl EditModel {
    /// Set the nodal load at a node in a specific case (copy-storey).
    pub fn set_nodal_load_in(
        &mut self,
        id: NodeId,
        spec: super::NodalLoadSpec,
        case: LoadCaseId,
    ) -> Result<(), EditError> {
        if self.nodes().iter().all(|n| n.id != id) {
            return Err(EditError::NodeNotFound(id));
        }
        if !spec.is_finite() {
            return Err(EditError::NonFiniteCoordinate);
        }
        if let Some((_, existing, _)) = self
            .nodal_loads
            .iter_mut()
            .find(|(nid, _, c)| *nid == id && *c == case)
        {
            *existing = spec;
        } else {
            self.nodal_loads.push((id, spec, case));
        }
        self.bump_revision();
        Ok(())
    }

    /// Set the uniform load on a member in a specific case.
    pub fn set_member_uniform_load_in(
        &mut self,
        id: MemberId,
        load: super::MemberUniformLoad3D,
        case: LoadCaseId,
    ) -> Result<(), EditError> {
        if self.members().iter().all(|m| m.id != id) {
            return Err(EditError::MemberNotFound(id));
        }
        if !load.is_finite() {
            return Err(EditError::NonFiniteLoad);
        }
        if let Some((_, existing, _)) = self
            .member_uniform_loads
            .iter_mut()
            .find(|(mid, _, c)| *mid == id && *c == case)
        {
            *existing = load;
        } else {
            self.member_uniform_loads.push((id, load, case));
        }
        self.bump_revision();
        Ok(())
    }

    /// Add a point load on a member in a specific case.
    pub fn add_member_point_load_in(
        &mut self,
        id: MemberId,
        load: super::MemberPointLoad3D,
        case: LoadCaseId,
    ) -> Result<(), EditError> {
        if self.members().iter().all(|m| m.id != id) {
            return Err(EditError::MemberNotFound(id));
        }
        if !load.is_finite() {
            return Err(EditError::NonFiniteLoad);
        }
        if !(0.0..=1.0).contains(&load.xi) {
            return Err(EditError::InvalidLoadPosition);
        }
        self.member_point_loads.push((id, load, case));
        self.bump_revision();
        Ok(())
    }
}
