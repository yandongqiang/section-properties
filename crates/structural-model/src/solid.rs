//! Solid elements of the editable model (Civil NX *Solid* elements and
//! *Pressure Loads* on solid faces).  GUI-free model data; the element
//! itself is `structural_analysis::SolidElement3D`.
//!
//! Node ordering (same convention as the solver element):
//! * Hex8: bottom quad counter-clockwise seen from above, then the top
//!   quad in the same order.
//! * Wedge6: bottom triangle counter-clockwise, then the top triangle.
//! * Tet4: base triangle counter-clockwise seen from the apex side, apex
//!   last (positive volume).
//! * Tet10: Tet4 corners, then mid-edge nodes of edges
//!   (0-1, 1-2, 2-0, 0-3, 1-3, 2-3).

use serde::{Deserialize, Serialize};

/// Solid element type (Civil NX solid element kinds).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum SolidKind {
    /// 8-node hexahedron.
    #[default]
    Hex8,
    /// 6-node wedge (triangular prism).
    Wedge6,
    /// 4-node tetrahedron.
    Tet4,
    /// 10-node tetrahedron.
    Tet10,
}

impl SolidKind {
    pub const ALL: [SolidKind; 4] = [
        SolidKind::Hex8,
        SolidKind::Wedge6,
        SolidKind::Tet4,
        SolidKind::Tet10,
    ];
    pub const fn label(self) -> &'static str {
        match self {
            SolidKind::Hex8 => "Hexahedron (8-node)",
            SolidKind::Wedge6 => "Wedge (6-node)",
            SolidKind::Tet4 => "Tetrahedron (4-node)",
            SolidKind::Tet10 => "Tetrahedron (10-node)",
        }
    }
    pub const fn node_count(self) -> usize {
        match self {
            SolidKind::Hex8 => 8,
            SolidKind::Wedge6 => 6,
            SolidKind::Tet4 => 4,
            SolidKind::Tet10 => 10,
        }
    }
    /// Kind inferred from a node count, if any.
    pub const fn from_node_count(n: usize) -> Option<SolidKind> {
        match n {
            8 => Some(SolidKind::Hex8),
            6 => Some(SolidKind::Wedge6),
            4 => Some(SolidKind::Tet4),
            10 => Some(SolidKind::Tet10),
            _ => None,
        }
    }
    /// Faces as node-index lists (outward orientation for the documented
    /// node ordering).  Tet10 faces list corner nodes only.
    pub fn faces(self) -> &'static [&'static [usize]] {
        match self {
            // bottom, top, then four sides
            SolidKind::Hex8 => &[
                &[0, 3, 2, 1],
                &[4, 5, 6, 7],
                &[0, 1, 5, 4],
                &[1, 2, 6, 5],
                &[2, 3, 7, 6],
                &[3, 0, 4, 7],
            ],
            SolidKind::Wedge6 => &[
                &[0, 2, 1],
                &[3, 4, 5],
                &[0, 1, 4, 3],
                &[1, 2, 5, 4],
                &[2, 0, 3, 5],
            ],
            // Face i is opposite corner i (solver convention).
            SolidKind::Tet4 | SolidKind::Tet10 => &[&[1, 2, 3], &[0, 3, 2], &[0, 1, 3], &[0, 2, 1]],
        }
    }
}

/// Numerical integration rule of a solid element.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum SolidIntegration {
    /// Full integration (Hex8: 2×2×2 Gauss).
    #[default]
    Full,
    /// Reduced integration (Hex8: 1 point).  Cheaper and less locking in
    /// bending, but hourglass-prone: the solver adds hourglass
    /// stabilisation and the GUI warns (partial).
    Reduced,
}

impl SolidIntegration {
    pub const ALL: [SolidIntegration; 2] = [SolidIntegration::Full, SolidIntegration::Reduced];
    pub const fn label(self) -> &'static str {
        match self {
            SolidIntegration::Full => "Full integration",
            SolidIntegration::Reduced => "Reduced integration (hourglass-stabilised)",
        }
    }
}

/// One solid element.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EditSolid {
    pub id: u32,
    pub kind: SolidKind,
    pub nodes: Vec<u32>,
    /// Material ID (`None` = the default member material values).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<u32>,
    #[serde(default)]
    pub integration: SolidIntegration,
}

/// Uniform pressure (N/m²) on one face of one solid in one load case.
/// Positive pressure acts into the solid (against the outward face
/// normal).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SolidFacePressure {
    pub solid: u32,
    pub face: u32,
    pub case: u32,
    pub p: f64,
}

/// All solid data of a model.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct SolidData {
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub solids: Vec<EditSolid>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub pressures: Vec<SolidFacePressure>,
    pub next_id: u32,
}

impl SolidData {
    pub fn is_empty(&self) -> bool {
        self.solids.is_empty() && self.pressures.is_empty()
    }

    /// Next free solid number (solids are numbered from 1, like plates).
    pub fn alloc_id(&mut self) -> u32 {
        let id = self.next_id.max(1);
        self.next_id = id + 1;
        id
    }

    pub fn solid(&self, id: u32) -> Option<&EditSolid> {
        self.solids.iter().find(|s| s.id == id)
    }

    /// Remove solids using node `n` (and their loads).
    pub fn remove_node(&mut self, n: u32) {
        let gone: Vec<u32> = self
            .solids
            .iter()
            .filter(|s| s.nodes.contains(&n))
            .map(|s| s.id)
            .collect();
        self.remove_solids(&gone);
    }

    pub fn remove_solids(&mut self, ids: &[u32]) {
        self.solids.retain(|s| !ids.contains(&s.id));
        self.pressures.retain(|l| !ids.contains(&l.solid));
    }

    pub fn remove_case(&mut self, case: u32) {
        self.pressures.retain(|l| l.case != case);
    }

    /// Re-point nodes; solids that collapse (repeated nodes) are removed.
    pub fn remap_nodes(&mut self, f: impl Fn(u32) -> u32) {
        for s in &mut self.solids {
            for n in &mut s.nodes {
                *n = f(*n);
            }
        }
        let bad: Vec<u32> = self
            .solids
            .iter()
            .filter(|s| {
                let mut v = s.nodes.clone();
                v.sort_unstable();
                v.dedup();
                v.len() != s.nodes.len()
            })
            .map(|s| s.id)
            .collect();
        self.remove_solids(&bad);
    }

    /// Faces used by exactly one solid (Civil NX *Free Face*), as
    /// `(solid id, face index, node IDs)` with outward orientation.
    pub fn free_faces(&self) -> Vec<(u32, u32, Vec<u32>)> {
        let mut count: std::collections::BTreeMap<Vec<u32>, usize> = Default::default();
        for s in &self.solids {
            for face in s.kind.faces() {
                let mut key: Vec<u32> = face.iter().map(|&i| s.nodes[i]).collect();
                key.sort_unstable();
                *count.entry(key).or_insert(0) += 1;
            }
        }
        let mut out = Vec::new();
        for s in &self.solids {
            for (fi, face) in s.kind.faces().iter().enumerate() {
                let nodes: Vec<u32> = face.iter().map(|&i| s.nodes[i]).collect();
                let mut key = nodes.clone();
                key.sort_unstable();
                if count.get(&key) == Some(&1) {
                    out.push((s.id, fi as u32, nodes));
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(id: u32, base: u32) -> EditSolid {
        EditSolid {
            id,
            kind: SolidKind::Hex8,
            nodes: (base..base + 8).collect(),
            material: None,
            integration: SolidIntegration::Full,
        }
    }

    #[test]
    fn free_faces_of_two_hexes() {
        let mut d = SolidData::default();
        // Two unit cubes side by side sharing the x=1 face (nodes 1,2,6,5
        // of the first = 0,3,7,4 of the second in shared numbering).
        let mut a = hex(1, 0);
        a.nodes = vec![0, 1, 2, 3, 4, 5, 6, 7];
        let mut b = hex(2, 0);
        b.nodes = vec![1, 8, 9, 2, 5, 10, 11, 6];
        d.solids = vec![a, b];
        // 6+6 faces, shared face counted twice -> 10 free.
        assert_eq!(d.free_faces().len(), 10);
        d.remap_nodes(|n| if n == 8 { 1 } else { n });
        assert_eq!(d.solids.len(), 1);
    }

    #[test]
    fn old_files_without_solids_deserialize() {
        let d: SolidData = serde_json::from_str("{}").unwrap();
        assert!(d.is_empty());
        let s: EditSolid =
            serde_json::from_str(r#"{"id":3,"kind":"Tet4","nodes":[1,2,3,4]}"#).unwrap();
        assert_eq!(s.integration, SolidIntegration::Full);
        assert_eq!(SolidKind::from_node_count(6), Some(SolidKind::Wedge6));
        assert_eq!(SolidKind::from_node_count(5), None);
    }
}
