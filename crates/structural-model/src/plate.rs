//! Plate / shell elements of the editable model (Civil NX *Plate*
//! elements, *Thickness* and *Pressure Loads*).  GUI-free model data; the
//! element itself is `structural_analysis::ShellElement3D`.

use serde::{Deserialize, Serialize};

/// Plate bending formulation (Civil NX *Thick* / *Thin* plate type).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum PlateKind {
    /// Kirchhoff (DKQ / DKT).
    #[default]
    Thin,
    /// Mindlin–Reissner (MITC4 / MITC3).
    Thick,
}

impl PlateKind {
    pub const ALL: [PlateKind; 2] = [PlateKind::Thin, PlateKind::Thick];
    pub const fn label(self) -> &'static str {
        match self {
            PlateKind::Thin => "Thin (DKQ / DKT)",
            PlateKind::Thick => "Thick (MITC4 / MITC3)",
        }
    }
}

/// Default plate thickness (m).
pub const DEFAULT_THICKNESS: f64 = 0.2;

/// One plate element (3 or 4 node IDs, counter-clockwise seen from the top
/// face = local +z).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EditPlate {
    pub id: u32,
    pub nodes: Vec<u32>,
    /// Thickness (m).
    pub thickness: f64,
    /// Material ID (`None` = the default member material values).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<u32>,
    #[serde(default)]
    pub kind: PlateKind,
}

/// Direction of a plate pressure load.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum PressureDir {
    /// Normal to the plate (local +z).
    #[default]
    LocalZ,
    GlobalX,
    GlobalY,
    GlobalZ,
}

impl PressureDir {
    pub const ALL: [PressureDir; 4] = [
        PressureDir::LocalZ,
        PressureDir::GlobalX,
        PressureDir::GlobalY,
        PressureDir::GlobalZ,
    ];
    pub const fn label(self) -> &'static str {
        match self {
            PressureDir::LocalZ => "Local z (normal)",
            PressureDir::GlobalX => "Global X",
            PressureDir::GlobalY => "Global Y",
            PressureDir::GlobalZ => "Global Z",
        }
    }
    pub fn solver(self) -> structural_analysis::ShellLoadDir {
        use structural_analysis::ShellLoadDir as D;
        match self {
            PressureDir::LocalZ => D::LocalZ,
            PressureDir::GlobalX => D::GlobalX,
            PressureDir::GlobalY => D::GlobalY,
            PressureDir::GlobalZ => D::GlobalZ,
        }
    }
}

/// Uniform pressure (N/m², per true area) on one plate in one load case.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PlatePressure {
    pub plate: u32,
    pub case: u32,
    pub p: f64,
    #[serde(default)]
    pub dir: PressureDir,
}

/// All plate data of a model.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct PlateData {
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub plates: Vec<EditPlate>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub pressures: Vec<PlatePressure>,
    pub next_id: u32,
}

impl PlateData {
    pub fn is_empty(&self) -> bool {
        self.plates.is_empty() && self.pressures.is_empty()
    }

    /// Next free plate number (plates are numbered from 1, like elements).
    pub fn alloc_id(&mut self) -> u32 {
        let id = self.next_id.max(1);
        self.next_id = id + 1;
        id
    }

    pub fn plate(&self, id: u32) -> Option<&EditPlate> {
        self.plates.iter().find(|p| p.id == id)
    }

    /// Remove plates using node `n` (and their loads).
    pub fn remove_node(&mut self, n: u32) {
        let gone: Vec<u32> = self
            .plates
            .iter()
            .filter(|p| p.nodes.contains(&n))
            .map(|p| p.id)
            .collect();
        self.remove_plates(&gone);
    }

    pub fn remove_plates(&mut self, ids: &[u32]) {
        self.plates.retain(|p| !ids.contains(&p.id));
        self.pressures.retain(|l| !ids.contains(&l.plate));
    }

    pub fn remove_case(&mut self, case: u32) {
        self.pressures.retain(|l| l.case != case);
    }

    /// Re-point nodes; plates that collapse (repeated nodes) are removed.
    pub fn remap_nodes(&mut self, f: impl Fn(u32) -> u32) {
        for p in &mut self.plates {
            for n in &mut p.nodes {
                *n = f(*n);
            }
        }
        let bad: Vec<u32> = self
            .plates
            .iter()
            .filter(|p| {
                let mut v = p.nodes.clone();
                v.sort_unstable();
                v.dedup();
                v.len() != p.nodes.len()
            })
            .map(|p| p.id)
            .collect();
        self.remove_plates(&bad);
    }

    /// Edges used by exactly one plate (Civil NX *Free Edge*), as node-ID
    /// pairs.
    pub fn free_edges(&self) -> Vec<(u32, u32)> {
        let mut count: std::collections::BTreeMap<(u32, u32), (usize, (u32, u32))> =
            Default::default();
        for p in &self.plates {
            let n = p.nodes.len();
            for k in 0..n {
                let (a, b) = (p.nodes[k], p.nodes[(k + 1) % n]);
                let e = count.entry((a.min(b), a.max(b))).or_insert((0, (a, b)));
                e.0 += 1;
            }
        }
        count
            .into_values()
            .filter(|(c, _)| *c == 1)
            .map(|(_, e)| e)
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn free_edges_of_a_2x1_patch() {
        let mut d = PlateData::default();
        d.plates.push(EditPlate {
            id: 0,
            nodes: vec![0, 1, 4, 3],
            thickness: 0.2,
            material: None,
            kind: PlateKind::Thin,
        });
        d.plates.push(EditPlate {
            id: 1,
            nodes: vec![1, 2, 5, 4],
            thickness: 0.2,
            material: None,
            kind: PlateKind::Thin,
        });
        // 2×1 quads: 7 boundary edges, the shared 1–4 edge is interior.
        let e = d.free_edges();
        assert_eq!(e.len(), 6);
        assert!(!e.iter().any(|&(a, b)| (a.min(b), a.max(b)) == (1, 4)));
        d.remap_nodes(|n| if n == 4 { 1 } else { n });
        assert!(d.plates.is_empty());
    }

    #[test]
    fn old_files_without_plates_deserialize() {
        let d: PlateData = serde_json::from_str("{}").unwrap();
        assert!(d.is_empty());
        let p: EditPlate =
            serde_json::from_str(r#"{"id":3,"nodes":[1,2,3],"thickness":0.1}"#).unwrap();
        assert_eq!(p.kind, PlateKind::Thin);
    }
}
