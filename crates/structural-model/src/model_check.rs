//! Model checker (quick-wins round): GUI-free structural sanity checks
//! over an [`EditModel`], reported by category with the offending
//! object so the dialog can select it in the viewport.
//!
//! Categories: isolated nodes, zero-length / degenerate elements,
//! duplicate nodes (within an editable tolerance), duplicate elements
//! (same nodes + type), dangling material / section links (a `None`
//! link is *not* missing — it means the default values), nodes with
//! elements but no connectivity path to a support, and member ends not
//! shared with anything else.  The last two are **hints**, not proofs
//! of a mechanism: connectivity says nothing about releases, element
//! types or DOF-by-DOF restraint, and a free cantilever tip is a
//! legitimate unshared end.  The check is read-only.

use std::collections::{HashMap, HashSet};

use crate::edit_model::{EditModel, NodeId};
use crate::solid::SolidKind;

/// Checker options.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ModelCheckOptions {
    /// Duplicate-node tolerance (m): nodes closer than this are
    /// reported as a duplicate pair.  Also the zero-length threshold
    /// for members.  Default `1e-6` m — well below modelling
    /// precision, above float noise on metre-scale coordinates.
    pub duplicate_tolerance: f64,
}

impl Default for ModelCheckOptions {
    fn default() -> Self {
        ModelCheckOptions {
            duplicate_tolerance: 1.0e-6,
        }
    }
}

/// What a check row points at (click selects it in the viewport).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CheckObject {
    Node(u32),
    Member(u32),
    Plate(u32),
    Solid(u32),
}

/// The numbers / other IDs behind a finding; the dialog formats it in
/// the UI language.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CheckDetail {
    /// Isolated node coordinates.
    Coords([f64; 3]),
    /// Member length (m).
    Length(f64),
    /// Plate area (m²).
    Area(f64),
    /// Solid volume (m³, signed).
    Volume(f64),
    /// Element references a node that does not exist.
    MissingEndNode,
    /// Duplicate of node `other`, `dist` metres away.
    DuplicatePair {
        other: u32,
        dist: f64,
    },
    /// Same nodes + type as element `first`.
    SameNodesAs(u32),
    MaterialNotFound(u32),
    SectionNotFound(u32),
    /// Non-positive section values.
    InvalidSection {
        e: f64,
        area: f64,
    },
    /// Component of this many nodes has no support.
    ComponentNoSupport(usize),
    /// This member end node is not shared.
    UnsharedEnd(u32),
}

/// One finding.
#[derive(Debug, Clone, PartialEq)]
pub struct CheckIssue {
    pub object: CheckObject,
    pub detail: CheckDetail,
}

/// The seven categories, in dialog order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CheckCategory {
    IsolatedNodes,
    DegenerateElements,
    DuplicateNodes,
    DuplicateElements,
    DanglingLinks,
    NoPathToSupport,
    UnsharedMemberEnds,
}

impl CheckCategory {
    pub const ALL: [CheckCategory; 7] = [
        CheckCategory::IsolatedNodes,
        CheckCategory::DegenerateElements,
        CheckCategory::DuplicateNodes,
        CheckCategory::DuplicateElements,
        CheckCategory::DanglingLinks,
        CheckCategory::NoPathToSupport,
        CheckCategory::UnsharedMemberEnds,
    ];

    /// English label (the string-table key).
    pub const fn label(self) -> &'static str {
        match self {
            CheckCategory::IsolatedNodes => "Isolated nodes (no elements)",
            CheckCategory::DegenerateElements => "Zero-length / degenerate elements",
            CheckCategory::DuplicateNodes => "Duplicate nodes (within tolerance)",
            CheckCategory::DuplicateElements => "Duplicate elements (same nodes + type)",
            CheckCategory::DanglingLinks => "Missing material / section links",
            CheckCategory::NoPathToSupport => "No path to support (hint)",
            CheckCategory::UnsharedMemberEnds => "Member ends not shared (hint)",
        }
    }

    /// The hint categories do not prove a defect.
    pub const fn is_hint(self) -> bool {
        matches!(
            self,
            CheckCategory::NoPathToSupport | CheckCategory::UnsharedMemberEnds
        )
    }
}

/// A full checker report: one issue list per category.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ModelCheckReport {
    pub isolated_nodes: Vec<CheckIssue>,
    pub degenerate_elements: Vec<CheckIssue>,
    pub duplicate_nodes: Vec<CheckIssue>,
    pub duplicate_elements: Vec<CheckIssue>,
    pub dangling_links: Vec<CheckIssue>,
    pub no_path_to_support: Vec<CheckIssue>,
    pub unshared_member_ends: Vec<CheckIssue>,
}

impl ModelCheckReport {
    pub fn issues(&self, category: CheckCategory) -> &[CheckIssue] {
        match category {
            CheckCategory::IsolatedNodes => &self.isolated_nodes,
            CheckCategory::DegenerateElements => &self.degenerate_elements,
            CheckCategory::DuplicateNodes => &self.duplicate_nodes,
            CheckCategory::DuplicateElements => &self.duplicate_elements,
            CheckCategory::DanglingLinks => &self.dangling_links,
            CheckCategory::NoPathToSupport => &self.no_path_to_support,
            CheckCategory::UnsharedMemberEnds => &self.unshared_member_ends,
        }
    }

    /// Findings in the non-hint categories.
    pub fn defect_count(&self) -> usize {
        CheckCategory::ALL
            .iter()
            .filter(|c| !c.is_hint())
            .map(|c| self.issues(*c).len())
            .sum()
    }

    pub fn hint_count(&self) -> usize {
        CheckCategory::ALL
            .iter()
            .filter(|c| c.is_hint())
            .map(|c| self.issues(*c).len())
            .sum()
    }

    pub fn total(&self) -> usize {
        self.defect_count() + self.hint_count()
    }
}

fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    let d = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
}

/// Run every check over `model` (read-only).
pub fn check_model(model: &EditModel, options: ModelCheckOptions) -> ModelCheckReport {
    let tol = if options.duplicate_tolerance.is_finite() && options.duplicate_tolerance > 0.0 {
        options.duplicate_tolerance
    } else {
        ModelCheckOptions::default().duplicate_tolerance
    };
    let pos: HashMap<u32, [f64; 3]> = model
        .nodes()
        .iter()
        .map(|n| (n.id.0, [n.x, n.y, n.z]))
        .collect();
    let mut report = ModelCheckReport::default();

    // Connectivity: node -> set of element keys touching it, plus the
    // node-node adjacency used for the support-path analysis.  Element
    // keys are (kind tag, id) so sharing can be counted per node.
    let mut touching: HashMap<u32, HashSet<(u8, u32)>> = HashMap::new();
    let mut adjacency: HashMap<u32, HashSet<u32>> = HashMap::new();
    let connect = |nodes: &[u32],
                   key: (u8, u32),
                   touching: &mut HashMap<u32, HashSet<(u8, u32)>>,
                   adjacency: &mut HashMap<u32, HashSet<u32>>| {
        for &n in nodes {
            touching.entry(n).or_default().insert(key);
            for &m in nodes {
                if m != n {
                    adjacency.entry(n).or_default().insert(m);
                }
            }
        }
    };
    for m in model.members() {
        connect(
            &[m.node_i.0, m.node_j.0],
            (0, m.id.0),
            &mut touching,
            &mut adjacency,
        );
    }
    for p in &model.plates().plates {
        connect(&p.nodes, (1, p.id), &mut touching, &mut adjacency);
    }
    for s in &model.solids().solids {
        connect(&s.nodes, (2, s.id), &mut touching, &mut adjacency);
    }
    // Links connect nodes too (they are not elements, but a node held
    // only by a rigid/elastic link is not isolated).
    for l in &model.boundary().elastic_links {
        connect(
            &[l.node_i, l.node_j],
            (3, l.id),
            &mut touching,
            &mut adjacency,
        );
    }
    for d in &model.boundary().seismic_devices {
        connect(
            &[d.node_i, d.node_j],
            (3, d.id),
            &mut touching,
            &mut adjacency,
        );
    }
    for (i, r) in model.boundary().rigid_links.iter().enumerate() {
        let mut nodes = vec![r.master];
        nodes.extend_from_slice(&r.slaves);
        connect(&nodes, (4, i as u32), &mut touching, &mut adjacency);
    }

    // 1. Isolated nodes.
    for n in model.nodes() {
        if !touching.contains_key(&n.id.0) {
            report.isolated_nodes.push(CheckIssue {
                object: CheckObject::Node(n.id.0),
                detail: CheckDetail::Coords([n.x, n.y, n.z]),
            });
        }
    }

    // 2. Zero-length / degenerate elements.
    for m in model.members() {
        let (Some(&a), Some(&b)) = (pos.get(&m.node_i.0), pos.get(&m.node_j.0)) else {
            report.degenerate_elements.push(CheckIssue {
                object: CheckObject::Member(m.id.0),
                detail: CheckDetail::MissingEndNode,
            });
            continue;
        };
        let len = dist(a, b);
        if m.node_i == m.node_j || len <= tol {
            report.degenerate_elements.push(CheckIssue {
                object: CheckObject::Member(m.id.0),
                detail: CheckDetail::Length(len),
            });
        }
    }
    for p in &model.plates().plates {
        let mut uniq = p.nodes.clone();
        uniq.sort_unstable();
        uniq.dedup();
        let area2 = plate_area2(model, &p.nodes);
        if uniq.len() != p.nodes.len() || area2 <= tol * tol {
            report.degenerate_elements.push(CheckIssue {
                object: CheckObject::Plate(p.id),
                detail: CheckDetail::Area(area2 / 2.0),
            });
        }
    }
    for s in &model.solids().solids {
        let mut uniq = s.nodes.clone();
        uniq.sort_unstable();
        uniq.dedup();
        let volume = solid_volume(model, s.kind, &s.nodes);
        if uniq.len() != s.nodes.len() || volume.abs() <= tol * tol * tol {
            report.degenerate_elements.push(CheckIssue {
                object: CheckObject::Solid(s.id),
                detail: CheckDetail::Volume(volume),
            });
        }
    }

    // 3. Duplicate nodes within tolerance (spatial hash, cell = tol).
    {
        let cell = |v: f64| (v / tol).floor() as i64;
        let mut grid: HashMap<(i64, i64, i64), Vec<u32>> = HashMap::new();
        for n in model.nodes() {
            let (cx, cy, cz) = (cell(n.x), cell(n.y), cell(n.z));
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if let Some(ids) = grid.get(&(cx + dx, cy + dy, cz + dz)) {
                            for &other in ids {
                                let d = dist([n.x, n.y, n.z], pos[&other]);
                                if d <= tol {
                                    report.duplicate_nodes.push(CheckIssue {
                                        object: CheckObject::Node(other),
                                        detail: CheckDetail::DuplicatePair {
                                            other: n.id.0,
                                            dist: d,
                                        },
                                    });
                                }
                            }
                        }
                    }
                }
            }
            grid.entry((cx, cy, cz)).or_default().push(n.id.0);
        }
        report.duplicate_nodes.sort_by_key(|i| match i.object {
            CheckObject::Node(id) => id,
            _ => 0,
        });
    }

    // 4. Duplicate elements (same node set + type; members unordered).
    {
        let mut seen: HashMap<(u8, Vec<u32>), u32> = HashMap::new();
        let mut dup = |tag: u8, mut nodes: Vec<u32>, id: u32, object: CheckObject| {
            nodes.sort_unstable();
            match seen.get(&(tag, nodes.clone())) {
                Some(&first) => report.duplicate_elements.push(CheckIssue {
                    object,
                    detail: CheckDetail::SameNodesAs(first),
                }),
                None => {
                    seen.insert((tag, nodes), id);
                }
            }
        };
        for m in model.members() {
            dup(
                0,
                vec![m.node_i.0, m.node_j.0],
                m.id.0,
                CheckObject::Member(m.id.0),
            );
        }
        for p in &model.plates().plates {
            // Node count is part of the type (tri vs quad).
            dup(
                10 + p.nodes.len() as u8,
                p.nodes.clone(),
                p.id,
                CheckObject::Plate(p.id),
            );
        }
        for s in &model.solids().solids {
            let tag = 20
                + match s.kind {
                    SolidKind::Hex8 => 0,
                    SolidKind::Wedge6 => 1,
                    SolidKind::Tet4 => 2,
                    SolidKind::Tet10 => 3,
                };
            dup(tag, s.nodes.clone(), s.id, CheckObject::Solid(s.id));
        }
    }

    // 5. Dangling material / section links.  `None` = default values,
    // not a defect; a link to a deleted property is.
    {
        let materials: HashSet<u32> = model.materials().iter().map(|m| m.id.0).collect();
        let sections: HashSet<u32> = model.sections().iter().map(|s| s.id.0).collect();
        for m in model.members() {
            if let Some(mat) = m.material
                && !materials.contains(&mat.0)
            {
                report.dangling_links.push(CheckIssue {
                    object: CheckObject::Member(m.id.0),
                    detail: CheckDetail::MaterialNotFound(mat.0),
                });
            }
            if let Some(sec) = m.section_id
                && !sections.contains(&sec.0)
            {
                report.dangling_links.push(CheckIssue {
                    object: CheckObject::Member(m.id.0),
                    detail: CheckDetail::SectionNotFound(sec.0),
                });
            }
            let sec = &m.section;
            if !(sec.E() > 0.0 && sec.area() > 0.0 && sec.iy() > 0.0 && sec.iz() > 0.0) {
                report.dangling_links.push(CheckIssue {
                    object: CheckObject::Member(m.id.0),
                    detail: CheckDetail::InvalidSection {
                        e: sec.E(),
                        area: sec.area(),
                    },
                });
            }
        }
        for p in &model.plates().plates {
            if let Some(mat) = p.material
                && !materials.contains(&mat)
            {
                report.dangling_links.push(CheckIssue {
                    object: CheckObject::Plate(p.id),
                    detail: CheckDetail::MaterialNotFound(mat),
                });
            }
        }
        for s in &model.solids().solids {
            if let Some(mat) = s.material
                && !materials.contains(&mat)
            {
                report.dangling_links.push(CheckIssue {
                    object: CheckObject::Solid(s.id),
                    detail: CheckDetail::MaterialNotFound(mat),
                });
            }
        }
    }

    // Supported nodes: a support with at least one constrained DOF, or
    // a point / general spring to ground.
    let mut supported: HashSet<u32> = HashSet::new();
    for (id, spec) in model.supports() {
        if spec.n_constrained() > 0 {
            supported.insert(id.0);
        }
    }
    for s in &model.boundary().point_springs {
        if s.k.iter().any(|k| *k != 0.0) {
            supported.insert(s.node);
        }
    }
    for s in &model.boundary().general_springs {
        if s.k.iter().flatten().any(|k| *k != 0.0) {
            supported.insert(s.node);
        }
    }

    // 6. No path to support (hint): connected components of the
    // element/link graph that contain elements but no supported node.
    {
        let mut visited: HashSet<u32> = HashSet::new();
        for n in model.nodes() {
            if visited.contains(&n.id.0) || !touching.contains_key(&n.id.0) {
                continue;
            }
            // BFS one component.
            let mut component = Vec::new();
            let mut stack = vec![n.id.0];
            visited.insert(n.id.0);
            while let Some(cur) = stack.pop() {
                component.push(cur);
                if let Some(next) = adjacency.get(&cur) {
                    for &m in next {
                        if visited.insert(m) {
                            stack.push(m);
                        }
                    }
                }
            }
            if component.iter().any(|id| supported.contains(id)) {
                continue;
            }
            component.sort_unstable();
            let size = component.len();
            for id in component {
                report.no_path_to_support.push(CheckIssue {
                    object: CheckObject::Node(id),
                    detail: CheckDetail::ComponentNoSupport(size),
                });
            }
        }
    }

    // 7. Member ends not shared (hint): an end node touched by this
    // member only, with no support / spring / link holding it.
    for m in model.members() {
        for end in [m.node_i, m.node_j] {
            let shared = touching
                .get(&end.0)
                .is_some_and(|keys| keys.iter().any(|k| *k != (0, m.id.0)));
            if !shared && !supported.contains(&end.0) {
                report.unshared_member_ends.push(CheckIssue {
                    object: CheckObject::Member(m.id.0),
                    detail: CheckDetail::UnsharedEnd(end.0),
                });
            }
        }
    }

    report
}

/// Twice the plate area (Newell), 0 when a node is missing.
fn plate_area2(model: &EditModel, nodes: &[u32]) -> f64 {
    let pts: Option<Vec<[f64; 3]>> = nodes
        .iter()
        .map(|id| model.node(NodeId(*id)).map(|n| [n.x, n.y, n.z]))
        .collect();
    let Some(pts) = pts else { return 0.0 };
    let mut n = [0.0; 3];
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        n[0] += a[1] * b[2] - a[2] * b[1];
        n[1] += a[2] * b[0] - a[0] * b[2];
        n[2] += a[0] * b[1] - a[1] * b[0];
    }
    (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt()
}

/// Signed solid volume from the corner nodes (tet / wedge / hex
/// decomposition); 0 when a node is missing.  Magnitude only matters
/// here (degeneracy), so a fan decomposition is enough.
fn solid_volume(model: &EditModel, kind: SolidKind, nodes: &[u32]) -> f64 {
    let corners = match kind {
        SolidKind::Tet10 => 4,
        _ => nodes.len(),
    };
    let pts: Option<Vec<[f64; 3]>> = nodes
        .iter()
        .take(corners)
        .map(|id| model.node(NodeId(*id)).map(|n| [n.x, n.y, n.z]))
        .collect();
    let Some(pts) = pts else { return 0.0 };
    let tet = |a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]| {
        let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let w = [d[0] - a[0], d[1] - a[1], d[2] - a[2]];
        (u[0] * (v[1] * w[2] - v[2] * w[1]) - u[1] * (v[0] * w[2] - v[2] * w[0])
            + u[2] * (v[0] * w[1] - v[1] * w[0]))
            / 6.0
    };
    match kind {
        SolidKind::Tet4 | SolidKind::Tet10 if pts.len() >= 4 => tet(pts[0], pts[1], pts[2], pts[3]),
        SolidKind::Wedge6 if pts.len() >= 6 => {
            // Prism = 3 tets fan from corner 0.
            tet(pts[0], pts[1], pts[2], pts[5])
                + tet(pts[0], pts[1], pts[5], pts[4])
                + tet(pts[0], pts[4], pts[5], pts[3])
        }
        SolidKind::Hex8 if pts.len() >= 8 => {
            // Fan of tets around the 0-6 diagonal (exact for a
            // parallelepiped, a magnitude estimate otherwise).
            tet(pts[0], pts[1], pts[2], pts[6])
                + tet(pts[0], pts[2], pts[3], pts[6])
                + tet(pts[0], pts[3], pts[7], pts[6])
                + tet(pts[0], pts[7], pts[4], pts[6])
                + tet(pts[0], pts[4], pts[5], pts[6])
                + tet(pts[0], pts[5], pts[1], pts[6])
        }
        _ => 0.0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::edit_model::SupportSpec;
    use crate::plate::EditPlate;
    use crate::properties::MaterialId;
    use crate::solid::{EditSolid, SolidIntegration};

    /// Synthetic model carrying one defect of every category.
    fn defective_model() -> EditModel {
        let mut m = EditModel::new();
        let n = |m: &mut EditModel, x: f64, y: f64, z: f64| m.add_node(x, y, z).unwrap();
        // Clean supported frame part: two columns + beam.
        let a = n(&mut m, 0.0, 0.0, 0.0);
        let b = n(&mut m, 4.0, 0.0, 0.0);
        let c = n(&mut m, 0.0, 0.0, 3.0);
        let d = n(&mut m, 4.0, 0.0, 3.0);
        m.add_member(a, c).unwrap();
        m.add_member(b, d).unwrap();
        m.add_member(c, d).unwrap();
        m.set_support(a, SupportSpec::fixed()).unwrap();
        m.set_support(b, SupportSpec::fixed()).unwrap();
        // Isolated node.
        let _iso = n(&mut m, 10.0, 10.0, 0.0);
        // Duplicate node pair (5e-7 m apart < 1e-6 tolerance), both
        // isolated too — that is fine, categories overlap honestly.
        let _dup1 = n(&mut m, 20.0, 0.0, 0.0);
        let _dup2 = n(&mut m, 20.0 + 5.0e-7, 0.0, 0.0);
        // Floating member: no path to support + unshared ends.
        let e = n(&mut m, 0.0, 5.0, 0.0);
        let f = n(&mut m, 3.0, 5.0, 0.0);
        let floating = m.add_member(e, f).unwrap();
        // Dangling links on the floating member: assign real library
        // entries, then restore an empty library (the add/assign APIs
        // refuse unknown IDs, deletion refuses used entries).
        let mat = m
            .add_material(crate::properties::MaterialProp::from_db(
                MaterialId(0),
                crate::properties::material_db_lookup("JTG 3362-2018", "C50").unwrap(),
            ))
            .unwrap();
        let sec = m
            .add_section(
                "Box",
                crate::properties::SectionShape::User(crate::properties::UserShape::default_of(4)),
            )
            .unwrap();
        m.assign_properties(&[floating], Some(mat), Some(sec))
            .unwrap();
        m.set_property_parts(Vec::new(), Vec::new(), Vec::new());
        // Zero-length member: create it, then move its end onto the
        // other end (update_node does not re-validate member length).
        let g = n(&mut m, 8.0, 0.0, 0.0);
        let h = n(&mut m, 9.0, 0.0, 0.0);
        let _zero = m.add_member(g, h).unwrap();
        m.update_node(h, 8.0, 0.0, 0.0).unwrap();
        let mut plates = m.plates().clone();
        plates.plates.push(EditPlate {
            id: 41,
            nodes: vec![a.0, b.0, d.0, c.0],
            thickness: 0.2,
            material: Some(777),
            kind: Default::default(),
        });
        plates.plates.push(EditPlate {
            id: 42,
            nodes: vec![c.0, d.0, b.0, a.0],
            thickness: 0.2,
            material: None,
            kind: Default::default(),
        });
        plates.plates.push(EditPlate {
            id: 43,
            nodes: vec![a.0, a.0, b.0],
            thickness: 0.2,
            material: None,
            kind: Default::default(),
        });
        m.set_plates_parts(plates);
        let mut solids = m.solids().clone();
        solids.solids.push(EditSolid {
            id: 51,
            kind: SolidKind::Tet4,
            nodes: vec![a.0, b.0, c.0, a.0],
            material: None,
            integration: SolidIntegration::Full,
        });
        m.set_solids_parts(solids);
        m
    }

    #[test]
    fn every_defect_category_is_detected() {
        let m = defective_model();
        let r = check_model(&m, ModelCheckOptions::default());
        // Isolated: the lone node + the duplicate pair.
        assert_eq!(r.isolated_nodes.len(), 3, "{:?}", r.isolated_nodes);
        // Degenerate: zero-length member, repeated-node plate, tet.
        assert_eq!(
            r.degenerate_elements.len(),
            3,
            "{:?}",
            r.degenerate_elements
        );
        // The duplicate pair, plus the zero-length member's coincident
        // ends (categories overlap honestly).
        assert_eq!(r.duplicate_nodes.len(), 2, "{:?}", r.duplicate_nodes);
        // Duplicate plate 42 (same node set as 41).
        assert_eq!(r.duplicate_elements.len(), 1, "{:?}", r.duplicate_elements);
        assert_eq!(r.duplicate_elements[0].object, CheckObject::Plate(42));
        // Dangling: member material + section, plate material.
        assert_eq!(r.dangling_links.len(), 3, "{:?}", r.dangling_links);
        // No path: floating member's two nodes + the zero-length
        // member's two nodes (its own unsupported component).
        assert_eq!(r.no_path_to_support.len(), 4, "{:?}", r.no_path_to_support);
        // Unshared ends: both floating ends + both zero-length ends.
        assert_eq!(
            r.unshared_member_ends.len(),
            4,
            "{:?}",
            r.unshared_member_ends
        );
        assert!(r.defect_count() > 0 && r.hint_count() == 8);
    }

    #[test]
    fn clean_demo_model_reports_zero() {
        let m = crate::model::PresetModel::Portal.build_edit();
        let r = check_model(&m, ModelCheckOptions::default());
        assert_eq!(r.total(), 0, "{r:?}");
    }

    #[test]
    fn duplicate_tolerance_is_editable() {
        let mut m = EditModel::new();
        m.add_node(0.0, 0.0, 0.0).unwrap();
        m.add_node(0.001, 0.0, 0.0).unwrap();
        let r = check_model(&m, ModelCheckOptions::default());
        assert!(r.duplicate_nodes.is_empty(), "1 mm apart, tol 1e-6");
        let r = check_model(
            &m,
            ModelCheckOptions {
                duplicate_tolerance: 0.01,
            },
        );
        assert_eq!(r.duplicate_nodes.len(), 1);
    }
}
