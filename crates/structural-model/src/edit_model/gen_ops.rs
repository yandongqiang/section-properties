//! General-structure modeling operations (Civil NX *Node/Element*):
//! Extrude Elements (node → line), unequal Divide Element, Project Nodes and
//! Create Line Elements on Curve.  GUI-free; every operation works on the
//! model in place and the caller commits a clone as one undo step.

use super::{EditError, EditModel, MemberId, NodeId};
use crate::project::{Vec3, add, dot, length, normalize, scale, sub};
use crate::properties::{MaterialId, SectionId};

/// Target of [`EditModel::project_nodes`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ProjectTarget {
    /// Plane through `point` with normal `normal`.
    Plane { point: Vec3, normal: Vec3 },
    /// Infinite line through `a` and `b` (closest point).
    Line { a: Vec3, b: Vec3 },
}

/// Curve shape of [`EditModel::create_line_on_curve`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CurveKind {
    #[default]
    CircularArc,
    Parabola,
}

impl CurveKind {
    pub const ALL: [CurveKind; 2] = [CurveKind::CircularArc, CurveKind::Parabola];
    pub const fn label(self) -> &'static str {
        match self {
            CurveKind::CircularArc => "Circular arc",
            CurveKind::Parabola => "Parabola",
        }
    }
}

fn op_err(msg: &str) -> EditError {
    EditError::InvalidOperation(msg.into())
}

impl EditModel {
    fn assign_opt(
        &mut self,
        ids: &[MemberId],
        mat: Option<MaterialId>,
        sec: Option<SectionId>,
    ) -> Result<(), EditError> {
        if !ids.is_empty() && (mat.is_some() || sec.is_some()) {
            self.assign_properties(ids, mat, sec)?;
        }
        Ok(())
    }

    /// *Extrude Elements* (node → line): from every node, `times` line
    /// elements of step `step` (m).  Existing nodes at the new positions
    /// are reused.  Returns the new nodes and elements.
    pub fn extrude_nodes(
        &mut self,
        ids: &[NodeId],
        step: Vec3,
        times: u32,
        mat: Option<MaterialId>,
        sec: Option<SectionId>,
    ) -> Result<(Vec<NodeId>, Vec<MemberId>), EditError> {
        if ids.is_empty() {
            return Err(op_err("no nodes selected"));
        }
        if !(1..=1000).contains(&times) {
            return Err(op_err("number of times must be 1–1000"));
        }
        if !step.iter().all(|v| v.is_finite()) || length(step) < 1e-9 {
            return Err(op_err("the extrusion step must be a non-zero vector"));
        }
        let mut nodes = Vec::new();
        let mut members = Vec::new();
        for &id in ids {
            let mut prev = id;
            let p0 = self.node_pos(id)?;
            for k in 1..=times {
                let p = add(p0, scale(step, f64::from(k)));
                let before = self.nodes.len();
                let n = self.node_at_or_new(p);
                if self.nodes.len() > before {
                    nodes.push(n);
                }
                match self.add_member(prev, n) {
                    Ok(m) => members.push(m),
                    Err(EditError::DuplicateMember) => {}
                    Err(e) => return Err(e),
                }
                prev = n;
            }
        }
        self.assign_opt(&members, mat, sec)?;
        self.bump_revision();
        Ok((nodes, members))
    }

    /// *Extrude Elements* (line → plate): sweep every line element `times`
    /// times by `step` into 4-node plates (thickness `t`, formulation
    /// `kind`, optional material).  The line elements stay.  Returns the
    /// new nodes and plate numbers.
    #[allow(clippy::too_many_arguments)]
    pub fn extrude_members_to_plates(
        &mut self,
        ids: &[MemberId],
        step: Vec3,
        times: u32,
        t: f64,
        kind: crate::plate::PlateKind,
        mat: Option<MaterialId>,
    ) -> Result<(Vec<NodeId>, Vec<u32>), EditError> {
        if ids.is_empty() {
            return Err(op_err("no elements selected"));
        }
        if !(1..=1000).contains(&times) {
            return Err(op_err("number of times must be 1–1000"));
        }
        if !step.iter().all(|v| v.is_finite()) || length(step) < 1e-9 {
            return Err(op_err("the extrusion step must be a non-zero vector"));
        }
        if !(t.is_finite() && t > 0.0) {
            return Err(op_err("every length must be a positive number"));
        }
        let mut new_nodes = Vec::new();
        let mut quads: Vec<[NodeId; 4]> = Vec::new();
        for &id in ids {
            let m = self
                .member(id)
                .ok_or(EditError::MemberNotFound(id))?
                .clone();
            let (pa, pb) = (self.node_pos(m.node_i)?, self.node_pos(m.node_j)?);
            if length(crate::project::cross(sub(pb, pa), step))
                < 1e-9 * length(sub(pb, pa)) * length(step)
            {
                return Err(op_err("the extrusion step is parallel to an element"));
            }
            let (mut a, mut b) = (m.node_i, m.node_j);
            for k in 1..=times {
                let mut at = |p: Vec3| {
                    let before = self.nodes.len();
                    let n = self.node_at_or_new(add(p, scale(step, f64::from(k))));
                    if self.nodes.len() > before {
                        new_nodes.push(n);
                    }
                    n
                };
                let (a2, b2) = (at(pa), at(pb));
                quads.push([a, b, b2, a2]);
                a = a2;
                b = b2;
            }
        }
        let mut d = self.plates.clone();
        let mut out = Vec::new();
        for q in quads {
            let id = d.alloc_id();
            d.plates.push(crate::plate::EditPlate {
                id,
                nodes: q.iter().map(|n| n.0).collect(),
                thickness: t,
                material: mat.map(|m| m.0),
                kind,
            });
            out.push(id);
        }
        self.set_plates(d)?;
        self.bump_revision();
        Ok((new_nodes, out))
    }

    /// *Divide Element* with unequal parts: split element `id` into pieces
    /// proportional to `parts` (any positive lengths; normalised to the
    /// element length).  Returns all pieces (original first).
    pub fn divide_member_unequal(
        &mut self,
        id: MemberId,
        parts: &[f64],
    ) -> Result<Vec<MemberId>, EditError> {
        if parts.len() < 2 || parts.len() > 1000 {
            return Err(op_err("give 2–1000 part lengths"));
        }
        if parts.iter().any(|x| !(x.is_finite() && *x > 0.0)) {
            return Err(op_err("every length must be a positive number"));
        }
        let m = self
            .member(id)
            .ok_or(EditError::MemberNotFound(id))?
            .clone();
        let a = self.node_pos(m.node_i)?;
        let b = self.node_pos(m.node_j)?;
        let total: f64 = parts.iter().sum();
        let mut acc = 0.0;
        let mut ts = Vec::new();
        for x in &parts[..parts.len() - 1] {
            acc += x;
            ts.push(acc / total);
        }
        let nodes: Vec<NodeId> = ts
            .iter()
            .map(|&t| self.node_at_or_new(crate::project::lerp(a, b, t)))
            .collect();
        if nodes.contains(&m.node_i) || nodes.contains(&m.node_j) || {
            let mut s = nodes.clone();
            s.dedup();
            s.len() != nodes.len()
        } {
            return Err(op_err("a part is too short to divide"));
        }
        let out = self.split_member_at(id, &ts, &nodes);
        self.bump_revision();
        Ok(out)
    }

    /// *Project Nodes*: move nodes onto a plane (along `dir`, or the plane
    /// normal when `None`) or onto a line (closest point).  Returns the
    /// number of nodes moved.
    pub fn project_nodes(
        &mut self,
        ids: &[NodeId],
        target: ProjectTarget,
        dir: Option<Vec3>,
    ) -> Result<usize, EditError> {
        if ids.is_empty() {
            return Err(op_err("no nodes selected"));
        }
        let mut moved = 0;
        for &id in ids {
            let p = self.node_pos(id)?;
            let q = match target {
                ProjectTarget::Plane { point, normal } => {
                    if length(normal) < 1e-12 {
                        return Err(op_err("the plane normal must be non-zero"));
                    }
                    let n = normalize(normal);
                    let d = match dir {
                        Some(d) if length(d) > 1e-12 => normalize(d),
                        Some(_) => return Err(op_err("the projection direction must be non-zero")),
                        None => n,
                    };
                    let den = dot(d, n);
                    if den.abs() < 1e-9 {
                        return Err(op_err("the projection direction is parallel to the plane"));
                    }
                    let t = dot(sub(point, p), n) / den;
                    add(p, scale(d, t))
                }
                ProjectTarget::Line { a, b } => {
                    let ab = sub(b, a);
                    let l2 = dot(ab, ab);
                    if l2 < 1e-18 {
                        return Err(op_err("the line points must differ"));
                    }
                    add(a, scale(ab, dot(sub(p, a), ab) / l2))
                }
            };
            if length(sub(q, p)) > 1e-12 {
                self.update_node(id, q[0], q[1], q[2])?;
                moved += 1;
            }
        }
        Ok(moved)
    }

    /// *Create Line Elements on Curve*: `n` elements from `a` to `b` along a
    /// circular arc or parabola whose crown is offset by `rise` (m, may be
    /// negative) in the direction `up` (projected normal to the chord).
    /// End nodes merge with existing nodes.  Returns new nodes / elements.
    #[allow(clippy::too_many_arguments)]
    pub fn create_line_on_curve(
        &mut self,
        a: Vec3,
        b: Vec3,
        rise: f64,
        up: Vec3,
        kind: CurveKind,
        n: u32,
        mat: Option<MaterialId>,
        sec: Option<SectionId>,
    ) -> Result<(Vec<NodeId>, Vec<MemberId>), EditError> {
        let pts = curve_points(a, b, rise, up, kind, n)?;
        let mut nodes = Vec::new();
        let mut ids = Vec::new();
        for p in &pts {
            let before = self.nodes.len();
            let id = self.node_at_or_new(*p);
            if self.nodes.len() > before {
                nodes.push(id);
            }
            ids.push(id);
        }
        let mut members = Vec::new();
        for w in ids.windows(2) {
            members.push(self.add_member(w[0], w[1])?);
        }
        self.assign_opt(&members, mat, sec)?;
        self.bump_revision();
        Ok((nodes, members))
    }
}

/// Points of [`EditModel::create_line_on_curve`] (both ends included).
pub fn curve_points(
    a: Vec3,
    b: Vec3,
    rise: f64,
    up: Vec3,
    kind: CurveKind,
    n: u32,
) -> Result<Vec<Vec3>, EditError> {
    if !(1..=1000).contains(&n) {
        return Err(op_err("number of elements must be 1–1000"));
    }
    let chord = sub(b, a);
    let l = length(chord);
    if l < 1e-9 {
        return Err(op_err("the line points must differ"));
    }
    let ex = scale(chord, 1.0 / l);
    let upn = sub(up, scale(ex, dot(up, ex)));
    if length(upn) < 1e-9 {
        return Err(op_err(
            "the rise direction must not be parallel to the chord",
        ));
    }
    let ey = normalize(upn);
    if !rise.is_finite() {
        return Err(op_err("the rise must be a finite number"));
    }
    let f = rise.abs();
    if rise == 0.0 {
        return Ok((0..=n)
            .map(|k| add(a, scale(chord, f64::from(k) / f64::from(n))))
            .collect());
    }
    let shape = match kind {
        CurveKind::CircularArc => crate::wizards::ArchShape::Circular,
        CurveKind::Parabola => crate::wizards::ArchShape::Parabolic,
    };
    if kind == CurveKind::CircularArc && f > l / 2.0 + 1e-12 {
        return Err(op_err("circular arch: rise must not exceed half the span"));
    }
    let p = crate::wizards::ArchInput {
        span: l,
        rise: f,
        divisions: n.max(1),
        shape,
        ..Default::default()
    };
    let s = rise.signum();
    Ok(crate::wizards::arch_points(&p)
        .into_iter()
        // Arch points: span along x, rise along z (Z-up wizard frame).
        .map(|q| add(a, add(scale(ex, q[0]), scale(ey, s * q[2]))))
        .collect())
}

/// Every error message of this module (translated by the GUI).
pub const GEN_OP_ERRORS: [&str; 16] = [
    "the extrusion step is parallel to an element",
    "no nodes selected",
    "number of times must be 1–1000",
    "the extrusion step must be a non-zero vector",
    "give 2–1000 part lengths",
    "every length must be a positive number",
    "a part is too short to divide",
    "the plane normal must be non-zero",
    "the projection direction must be non-zero",
    "the projection direction is parallel to the plane",
    "the line points must differ",
    "number of elements must be 1–1000",
    "the rise direction must not be parallel to the chord",
    "the rise must be a finite number",
    "circular arch: rise must not exceed half the span",
    "no elements selected",
];

#[cfg(test)]
mod tests {
    use super::*;

    fn line() -> (EditModel, NodeId, NodeId, MemberId) {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(10.0, 0.0, 0.0).unwrap();
        let e = m.add_member(a, b).unwrap();
        (m, a, b, e)
    }

    #[test]
    fn extrude_nodes_builds_columns_and_reuses_nodes() {
        let (mut m, a, b, _) = line();
        let (nodes, mem) = m
            .extrude_nodes(&[a, b], [0.0, 3.0, 0.0], 2, None, None)
            .unwrap();
        assert_eq!(nodes.len(), 4);
        assert_eq!(mem.len(), 4);
        assert!((m.node(nodes[1]).unwrap().y - 6.0).abs() < 1e-12);
        // Extruding again over the same path adds nothing new.
        let (n2, m2) = m
            .extrude_nodes(&[a], [0.0, 3.0, 0.0], 2, None, None)
            .unwrap();
        assert!(n2.is_empty() && m2.is_empty());
        assert!(m.extrude_nodes(&[a], [0.0; 3], 1, None, None).is_err());
    }

    #[test]
    fn extrude_lines_to_plates() {
        let (mut m, _, _, e) = line();
        let (nodes, plates) = m
            .extrude_members_to_plates(
                &[e],
                [0.0, 0.0, 2.0],
                3,
                0.1,
                crate::plate::PlateKind::Thin,
                None,
            )
            .unwrap();
        assert_eq!(nodes.len(), 6);
        assert_eq!(plates.len(), 3);
        assert_eq!(m.plates().free_edges().len(), 8);
        assert!(
            m.extrude_members_to_plates(
                &[e],
                [1.0, 0.0, 0.0],
                1,
                0.1,
                crate::plate::PlateKind::Thin,
                None
            )
            .is_err()
        );
    }

    #[test]
    fn unequal_divide_places_nodes_by_ratio() {
        let (mut m, _, _, e) = line();
        let pieces = m.divide_member_unequal(e, &[1.0, 2.0, 2.0]).unwrap();
        assert_eq!(pieces.len(), 3);
        let mut xs: Vec<f64> = m.nodes().iter().map(|n| n.x).collect();
        xs.sort_by(f64::total_cmp);
        assert_eq!(xs.len(), 4);
        assert!((xs[1] - 2.0).abs() < 1e-12 && (xs[2] - 6.0).abs() < 1e-12);
        assert!(m.divide_member_unequal(pieces[0], &[1.0]).is_err());
        assert!(m.divide_member_unequal(pieces[0], &[1.0, -1.0]).is_err());
    }

    #[test]
    fn project_nodes_to_plane_and_line() {
        let mut m = EditModel::new();
        let n = m.add_node(1.0, 5.0, 2.0).unwrap();
        // Onto plane y = 0 along the normal.
        let k = m
            .project_nodes(
                &[n],
                ProjectTarget::Plane {
                    point: [0.0; 3],
                    normal: [0.0, 1.0, 0.0],
                },
                None,
            )
            .unwrap();
        assert_eq!(k, 1);
        let p = m.node(n).unwrap();
        assert!((p.x - 1.0).abs() < 1e-12 && p.y.abs() < 1e-12 && (p.z - 2.0).abs() < 1e-12);
        // Onto plane x + y = 4 along −Y.
        m.update_node(n, 1.0, 5.0, 2.0).unwrap();
        m.project_nodes(
            &[n],
            ProjectTarget::Plane {
                point: [4.0, 0.0, 0.0],
                normal: [1.0, 1.0, 0.0],
            },
            Some([0.0, -1.0, 0.0]),
        )
        .unwrap();
        let p = m.node(n).unwrap();
        assert!((p.x - 1.0).abs() < 1e-12 && (p.y - 3.0).abs() < 1e-12);
        // Onto the X axis.
        m.project_nodes(
            &[n],
            ProjectTarget::Line {
                a: [0.0; 3],
                b: [1.0, 0.0, 0.0],
            },
            None,
        )
        .unwrap();
        let p = m.node(n).unwrap();
        assert!((p.x - 1.0).abs() < 1e-12 && p.y.abs() < 1e-12 && p.z.abs() < 1e-12);
        assert!(
            m.project_nodes(
                &[n],
                ProjectTarget::Plane {
                    point: [0.0; 3],
                    normal: [0.0, 1.0, 0.0]
                },
                Some([1.0, 0.0, 0.0])
            )
            .is_err()
        );
    }

    #[test]
    fn curve_lines_follow_arc_and_parabola() {
        let a = [0.0, 0.0, 0.0];
        let b = [0.0, 0.0, 20.0];
        // Parabola in the Z–Y plane, rise 5 up.
        let pts = curve_points(a, b, 5.0, [0.0, 1.0, 0.0], CurveKind::Parabola, 10).unwrap();
        assert_eq!(pts.len(), 11);
        assert!((pts[5][1] - 5.0).abs() < 1e-9 && (pts[5][2] - 10.0).abs() < 1e-9);
        assert!((pts[2][1] - 4.0 * 5.0 * 4.0 * 16.0 / 400.0).abs() < 1e-9);
        // Circular arc, sagging (negative rise).
        let pts = curve_points(a, b, -4.0, [0.0, 1.0, 0.0], CurveKind::CircularArc, 8).unwrap();
        let r = (100.0 + 16.0) / 8.0;
        for q in &pts {
            let d = (q[2] - 10.0).hypot(q[1] - (r - 4.0));
            assert!((d - r).abs() < 1e-9);
        }
        assert!(curve_points(a, b, 1.0, [0.0, 0.0, 1.0], CurveKind::Parabola, 4).is_err());
        let (mut m, x0, _, _) = line();
        let (nodes, mem) = m
            .create_line_on_curve(
                [0.0; 3],
                [10.0, 0.0, 0.0],
                2.0,
                [0.0, 1.0, 0.0],
                CurveKind::Parabola,
                6,
                None,
                None,
            )
            .unwrap();
        // The end nodes merge with the existing line's nodes.
        assert_eq!(nodes.len(), 5);
        assert_eq!(mem.len(), 6);
        assert!(
            m.members()
                .iter()
                .any(|e| e.node_i == x0 && mem.contains(&e.id))
        );
    }
}
