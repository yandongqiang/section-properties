//! Solid elements of the editable model, structured mesh generation
//! (Civil NX *Map-Mesh* / *Auto-Mesh* subset, *Extrude Elements*
//! plate → solid) and mesh-quality checks (GUI-free).

use std::collections::HashMap;

use structural_analysis::{FrameModel3D, SolidElement3D};

use super::{DEFAULT_DENSITY, EditError, EditModel, LoadCaseId, NodeId};
use crate::mesh_gen;
use crate::solid::{EditSolid, SolidData, SolidIntegration, SolidKind};

/// Default solid material (same as the default member: steel).
pub const DEFAULT_SOLID_E: f64 = 200e9;
pub const DEFAULT_SOLID_NU: f64 = 0.25;

/// Counts preview of a mesh generation (shown before applying).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MeshCounts {
    pub nodes: usize,
    pub plates: usize,
    pub solids: usize,
}

fn op_err(msg: String) -> EditError {
    EditError::InvalidOperation(msg)
}

impl EditModel {
    /// Solid data (elements + face pressure loads).
    pub fn solids(&self) -> &SolidData {
        &self.solids
    }

    /// Replace the solid data (validated, undoable through the caller).
    pub fn set_solids(&mut self, data: SolidData) -> Result<(), EditError> {
        self.validate_solids(&data)?;
        if data != self.solids {
            self.solids = data;
            self.bump_revision();
        }
        Ok(())
    }

    /// Edit the solid data through a closure (validated).
    pub fn edit_solids(&mut self, f: impl FnOnce(&mut SolidData)) -> Result<(), EditError> {
        let mut d = self.solids.clone();
        f(&mut d);
        self.set_solids(d)
    }

    /// Restore solid data (deserialization; no revision bump).
    pub fn set_solids_parts(&mut self, data: SolidData) {
        self.solids = data;
    }

    /// Check references and values.
    pub fn validate_solids(&self, d: &SolidData) -> Result<(), EditError> {
        let bad = |s: String| Err(EditError::InvalidOperation(s));
        let mut ids = std::collections::HashSet::new();
        for s in &d.solids {
            if !ids.insert(s.id) {
                return bad(format!("duplicate solid number {}", s.id));
            }
            if s.nodes.len() != s.kind.node_count() {
                return bad(format!(
                    "solid {} ({}) must have {} nodes",
                    s.id,
                    s.kind.label(),
                    s.kind.node_count()
                ));
            }
            let mut v = s.nodes.clone();
            v.sort_unstable();
            v.dedup();
            if v.len() != s.nodes.len() {
                return bad(format!("solid {} repeats a node", s.id));
            }
            for n in &s.nodes {
                if self.node(NodeId(*n)).is_none() {
                    return bad(format!("solid {}: node {} does not exist", s.id, n));
                }
            }
            if let Some(m) = s.material
                && self.material(crate::properties::MaterialId(m)).is_none()
            {
                return bad(format!("solid {}: material {} does not exist", s.id, m));
            }
            if s.id >= d.next_id {
                return bad(format!(
                    "solid {}: number not below the next free number",
                    s.id
                ));
            }
        }
        for l in &d.pressures {
            let Some(s) = d.solid(l.solid) else {
                return bad(format!("pressure load on missing solid {}", l.solid));
            };
            if l.face as usize >= s.kind.faces().len() {
                return bad(format!(
                    "pressure load on face {} of solid {} ({} faces)",
                    l.face,
                    l.solid,
                    s.kind.faces().len()
                ));
            }
            if self.load_case(LoadCaseId(l.case)).is_none() {
                return bad(format!("pressure load in missing load case {}", l.case));
            }
            if !l.p.is_finite() {
                return bad("pressure must be finite".into());
            }
        }
        Ok(())
    }

    /// Add a solid on existing nodes (kind from the node count).
    pub fn add_solid(&mut self, nodes: &[NodeId]) -> Result<u32, EditError> {
        let kind = SolidKind::from_node_count(nodes.len()).ok_or_else(|| {
            op_err("a solid needs 4 (tet), 6 (wedge), 8 (hex) or 10 (tet10) nodes".into())
        })?;
        let mut d = self.solids.clone();
        let id = d.alloc_id();
        d.solids.push(EditSolid {
            id,
            kind,
            nodes: nodes.iter().map(|n| n.0).collect(),
            material: None,
            integration: SolidIntegration::Full,
        });
        self.set_solids(d)?;
        Ok(id)
    }

    /// Material values `(E, ν, ρ)` of a solid.
    pub fn solid_material(&self, s: &EditSolid) -> (f64, f64, f64) {
        match s
            .material
            .and_then(|m| self.material(crate::properties::MaterialId(m)))
        {
            Some(m) => (m.e, m.nu, m.density),
            None => (DEFAULT_SOLID_E, DEFAULT_SOLID_NU, DEFAULT_DENSITY),
        }
    }

    /// Add the solids (and their loads of `case`) to a solver model.
    pub(super) fn add_solids_to_frame_model(
        &self,
        model: &mut FrameModel3D,
        id_to_idx: &HashMap<NodeId, usize>,
        case: LoadCaseId,
        self_weight: Option<[f64; 3]>,
    ) -> Result<(), EditError> {
        let build = |e: structural_analysis::FemError| EditError::FrameModelBuild(format!("{e}"));
        let mut index = HashMap::new();
        for s in &self.solids.solids {
            let (e, nu, rho) = self.solid_material(s);
            let idx: Vec<usize> = s
                .nodes
                .iter()
                .map(|n| {
                    id_to_idx
                        .get(&NodeId(*n))
                        .copied()
                        .ok_or(EditError::NodeNotFound(NodeId(*n)))
                })
                .collect::<Result<_, _>>()?;
            let el = match s.kind {
                SolidKind::Hex8 => SolidElement3D::hex8(
                    [
                        idx[0], idx[1], idx[2], idx[3], idx[4], idx[5], idx[6], idx[7],
                    ],
                    e,
                    nu,
                    rho,
                ),
                SolidKind::Wedge6 => SolidElement3D::wedge6(
                    [idx[0], idx[1], idx[2], idx[3], idx[4], idx[5]],
                    e,
                    nu,
                    rho,
                ),
                SolidKind::Tet4 => {
                    SolidElement3D::tet4([idx[0], idx[1], idx[2], idx[3]], e, nu, rho)
                }
                SolidKind::Tet10 => SolidElement3D::tet10(
                    [
                        idx[0], idx[1], idx[2], idx[3], idx[4], idx[5], idx[6], idx[7], idx[8],
                        idx[9],
                    ],
                    e,
                    nu,
                    rho,
                ),
            }
            .map_err(build)?
            .with_integration(match s.integration {
                SolidIntegration::Full => structural_analysis::SolidIntegration::Full,
                SolidIntegration::Reduced => structural_analysis::SolidIntegration::Reduced,
            });
            let k = model
                .add_solid(el)
                .map_err(|e| EditError::FrameModelBuild(format!("solid {}: {e}", s.id)))?;
            index.insert(s.id, k);
        }
        for l in self.solids.pressures.iter().filter(|l| l.case == case.0) {
            if let Some(&k) = index.get(&l.solid) {
                model
                    .add_solid_face_pressure(k, l.face as usize, l.p)
                    .map_err(build)?;
            }
        }
        if let Some(sw) = self_weight
            && !self.solids.solids.is_empty()
        {
            // L1: factor × direction vector (default -Z x 1) times g.
            model
                .add_solid_self_weight(sw.map(|c| c * self.gravity()))
                .map_err(build)?;
        }
        Ok(())
    }

    pub(super) fn node_ids_at(
        &mut self,
        pts: &[[f64; 3]],
        created: &mut Vec<NodeId>,
    ) -> Vec<NodeId> {
        pts.iter()
            .map(|p| {
                let before = self.nodes.len();
                let n = self.node_at_or_new(*p);
                if self.nodes.len() > before {
                    created.push(n);
                }
                n
            })
            .collect()
    }

    /// *Map-Mesh 4-Node Area* (structured subset): bilinear quad mesh
    /// between four corner nodes (counter-clockwise), `nx × ny`
    /// divisions with optional bias grading; existing nodes at grid
    /// positions are reused.  Returns the new nodes and plate numbers.
    #[allow(clippy::too_many_arguments)]
    pub fn generate_area_mesh(
        &mut self,
        corners: [NodeId; 4],
        nx: usize,
        ny: usize,
        bias_u: f64,
        bias_v: f64,
        thickness: f64,
        kind: crate::plate::PlateKind,
        material: Option<u32>,
        triangles: bool,
    ) -> Result<(Vec<NodeId>, Vec<u32>), EditError> {
        let pts: Vec<[f64; 3]> = corners
            .iter()
            .map(|c| self.node_pos(*c))
            .collect::<Result<_, _>>()?;
        let mesh =
            mesh_gen::generate_quad_mesh([pts[0], pts[1], pts[2], pts[3]], nx, ny, bias_u, bias_v)
                .map_err(|e| op_err(e.to_string()))?;
        let mut created = Vec::new();
        let ids = self.node_ids_at(&mesh.nodes, &mut created);
        let mut d = self.plates.clone();
        let mut out = Vec::new();
        let mut push = |d: &mut crate::plate::PlateData, nodes: Vec<u32>| {
            let id = d.alloc_id();
            d.plates.push(crate::plate::EditPlate {
                id,
                nodes,
                thickness,
                material,
                kind,
            });
            out.push(id);
        };
        if triangles {
            let tris = mesh_gen::split_quad_mesh_to_tris(&mesh, mesh_gen::QuadDiagonal::Main);
            for t in tris.tris {
                push(&mut d, t.iter().map(|&i| ids[i].0).collect());
            }
        } else {
            for q in &mesh.quads {
                push(&mut d, q.iter().map(|&i| ids[i].0).collect());
            }
        }
        self.set_plates(d)?;
        self.bump_revision();
        Ok((created, out))
    }

    /// Structured hex mesh of a box volume (`origin` + three axis
    /// vectors), `n` divisions and bias grading per axis.  Returns the
    /// new nodes and solid numbers.
    pub fn generate_box_mesh(
        &mut self,
        origin: [f64; 3],
        axes: [[f64; 3]; 3],
        n: [usize; 3],
        bias: [f64; 3],
        material: Option<u32>,
        integration: SolidIntegration,
    ) -> Result<(Vec<NodeId>, Vec<u32>), EditError> {
        let mesh = mesh_gen::generate_hex_mesh_box(origin, axes, n[0], n[1], n[2], bias)
            .map_err(|e| op_err(e.to_string()))?;
        let mut created = Vec::new();
        let ids = self.node_ids_at(&mesh.nodes, &mut created);
        let mut d = self.solids.clone();
        let mut out = Vec::new();
        for h in &mesh.hexes {
            let id = d.alloc_id();
            d.solids.push(EditSolid {
                id,
                kind: SolidKind::Hex8,
                nodes: h.iter().map(|&i| ids[i].0).collect(),
                material,
                integration,
            });
            out.push(id);
        }
        self.set_solids(d)?;
        self.bump_revision();
        Ok((created, out))
    }

    /// *Extrude Elements* (plate → solid): sweep plates along `step`
    /// (total vector) in `layers` layers; quads become hexes, triangles
    /// wedges.  The plates stay.  Returns the new nodes and solid numbers.
    pub fn extrude_plates_to_solids(
        &mut self,
        plate_ids: &[u32],
        step: [f64; 3],
        layers: usize,
        material: Option<u32>,
        integration: SolidIntegration,
    ) -> Result<(Vec<NodeId>, Vec<u32>), EditError> {
        if plate_ids.is_empty() {
            return Err(op_err("no plates selected".into()));
        }
        if !(1..=1000).contains(&layers) {
            return Err(op_err("layers must be 1–1000".into()));
        }
        // Collect the plate nodes in a local index space.
        let mut local: Vec<NodeId> = Vec::new();
        let mut quads: Vec<[usize; 4]> = Vec::new();
        let mut tris: Vec<[usize; 3]> = Vec::new();
        for pid in plate_ids {
            let p = self
                .plates()
                .plate(*pid)
                .ok_or_else(|| op_err(format!("plate {pid} does not exist")))?
                .clone();
            let idx: Vec<usize> = p
                .nodes
                .iter()
                .map(|n| match local.iter().position(|x| x.0 == *n) {
                    Some(i) => i,
                    None => {
                        local.push(NodeId(*n));
                        local.len() - 1
                    }
                })
                .collect();
            if idx.len() == 4 {
                quads.push([idx[0], idx[1], idx[2], idx[3]]);
            } else {
                tris.push([idx[0], idx[1], idx[2]]);
            }
        }
        let pts: Vec<[f64; 3]> = local
            .iter()
            .map(|n| self.node_pos(*n))
            .collect::<Result<_, _>>()?;
        let mesh = mesh_gen::extrude_surface_mesh(&pts, &quads, &tris, step, layers, 1.0)
            .map_err(|e| op_err(e.to_string()))?;
        self.place_layered_mesh(&mesh, &local, material, integration)
    }

    /// Revolve plates about an axis into solids (quad → hex, tri →
    /// wedge), `angle_deg` total in `divisions` steps.  The plates stay.
    #[allow(clippy::too_many_arguments)]
    pub fn revolve_plates_to_solids(
        &mut self,
        plate_ids: &[u32],
        axis_point: [f64; 3],
        axis_dir: [f64; 3],
        angle_deg: f64,
        divisions: usize,
        material: Option<u32>,
        integration: SolidIntegration,
    ) -> Result<(Vec<NodeId>, Vec<u32>), EditError> {
        if plate_ids.is_empty() {
            return Err(op_err("no plates selected".into()));
        }
        if !(1..=1000).contains(&divisions) {
            return Err(op_err("divisions must be 1–1000".into()));
        }
        let mut local: Vec<NodeId> = Vec::new();
        let mut quads: Vec<[usize; 4]> = Vec::new();
        let mut tris: Vec<[usize; 3]> = Vec::new();
        for pid in plate_ids {
            let p = self
                .plates()
                .plate(*pid)
                .ok_or_else(|| op_err(format!("plate {pid} does not exist")))?
                .clone();
            let idx: Vec<usize> = p
                .nodes
                .iter()
                .map(|n| match local.iter().position(|x| x.0 == *n) {
                    Some(i) => i,
                    None => {
                        local.push(NodeId(*n));
                        local.len() - 1
                    }
                })
                .collect();
            if idx.len() == 4 {
                quads.push([idx[0], idx[1], idx[2], idx[3]]);
            } else {
                tris.push([idx[0], idx[1], idx[2]]);
            }
        }
        let pts: Vec<[f64; 3]> = local
            .iter()
            .map(|n| self.node_pos(*n))
            .collect::<Result<_, _>>()?;
        let mesh = mesh_gen::revolve_surface_mesh(
            &pts,
            &quads,
            &tris,
            axis_point,
            axis_dir,
            angle_deg.to_radians(),
            divisions,
            1.0,
        )
        .map_err(|e| op_err(e.to_string()))?;
        self.place_layered_mesh(&mesh, &local, material, integration)
    }

    fn place_layered_mesh(
        &mut self,
        mesh: &mesh_gen::LayeredMesh,
        base: &[NodeId],
        material: Option<u32>,
        integration: SolidIntegration,
    ) -> Result<(Vec<NodeId>, Vec<u32>), EditError> {
        // Layer 0 reuses the source plate nodes; later layers reuse
        // coincident existing nodes.
        let mut created = Vec::new();
        let mut ids: Vec<NodeId> = Vec::with_capacity(mesh.nodes.len());
        for (i, p) in mesh.nodes.iter().enumerate() {
            if i < base.len() {
                ids.push(base[i]);
            } else {
                let before = self.nodes.len();
                let n = self.node_at_or_new(*p);
                if self.nodes.len() > before {
                    created.push(n);
                }
                ids.push(n);
            }
        }
        let mut d = self.solids.clone();
        let mut out = Vec::new();
        for h in &mesh.hexes {
            let nodes: Vec<u32> = h.iter().map(|&i| ids[i].0).collect();
            let mut v = nodes.clone();
            v.sort_unstable();
            v.dedup();
            if v.len() != 8 {
                continue; // collapsed (e.g. revolve seam merged)
            }
            let id = d.alloc_id();
            d.solids.push(EditSolid {
                id,
                kind: SolidKind::Hex8,
                nodes,
                material,
                integration,
            });
            out.push(id);
        }
        for w in &mesh.wedges {
            let nodes: Vec<u32> = w.iter().map(|&i| ids[i].0).collect();
            let mut v = nodes.clone();
            v.sort_unstable();
            v.dedup();
            if v.len() != 6 {
                continue;
            }
            let id = d.alloc_id();
            d.solids.push(EditSolid {
                id,
                kind: SolidKind::Wedge6,
                nodes,
                material,
                integration,
            });
            out.push(id);
        }
        if out.is_empty() {
            return Err(op_err("no solids generated (degenerate sweep)".into()));
        }
        self.set_solids(d)?;
        self.bump_revision();
        Ok((created, out))
    }

    /// Mesh-quality report over the model's plates and solids at the
    /// default thresholds.
    pub fn mesh_quality(&self, worst: usize) -> ModelMeshQuality {
        self.mesh_quality_with(worst, mesh_gen::QualityThresholds::default())
    }

    /// Mesh-quality report at caller-edited `thresholds` (quick-wins
    /// round: the Mesh Quality dialog edits them and persists them in
    /// the project file): worst elements first (aspect ratio /
    /// skewness / Jacobian / warpage), failing counts and per-row
    /// `failing` flags all judged against `thresholds`.
    pub fn mesh_quality_with(
        &self,
        worst: usize,
        th: mesh_gen::QualityThresholds,
    ) -> ModelMeshQuality {
        let pos = |id: u32| {
            self.node(NodeId(id))
                .map(|n| [n.x, n.y, n.z])
                .unwrap_or([0.0; 3])
        };
        // Plates: quads and triangles both assessed (mesh-deepening
        // round; triangles were previously counted only). Wedges
        // remain counted only (partial).
        let mut nodes: Vec<[f64; 3]> = Vec::new();
        let mut index: HashMap<u32, usize> = HashMap::new();
        let mut idx = |id: u32, nodes: &mut Vec<[f64; 3]>| {
            *index.entry(id).or_insert_with(|| {
                nodes.push(pos(id));
                nodes.len() - 1
            })
        };
        let mut quads: Vec<[usize; 4]> = Vec::new();
        let mut quad_ids: Vec<u32> = Vec::new();
        let mut tris: Vec<[usize; 3]> = Vec::new();
        let mut tri_ids: Vec<u32> = Vec::new();
        for p in &self.plates().plates {
            if p.nodes.len() == 4 {
                quads.push([
                    idx(p.nodes[0], &mut nodes),
                    idx(p.nodes[1], &mut nodes),
                    idx(p.nodes[2], &mut nodes),
                    idx(p.nodes[3], &mut nodes),
                ]);
                quad_ids.push(p.id);
            } else if p.nodes.len() == 3 {
                tris.push([
                    idx(p.nodes[0], &mut nodes),
                    idx(p.nodes[1], &mut nodes),
                    idx(p.nodes[2], &mut nodes),
                ]);
                tri_ids.push(p.id);
            }
        }
        // Minimum-angle histogram over all plates (9 bins of 10°).
        let mut angle_histogram = [0usize; 9];
        let mut min_angle_deg = f64::INFINITY;
        let mut angle_sum = 0.0;
        let mut angle_count = 0usize;
        if let Ok(all) = mesh_gen::assess_quads(&nodes, &quads) {
            for q in &all {
                let a = q
                    .corner_angles_deg
                    .iter()
                    .copied()
                    .fold(f64::INFINITY, f64::min);
                angle_histogram[((a / 10.0).floor() as usize).min(8)] += 1;
                min_angle_deg = min_angle_deg.min(a);
                angle_sum += a;
                angle_count += 1;
            }
        }
        if let Ok(all) = mesh_gen::assess_triangles(&nodes, &tris) {
            for q in &all {
                let a = q.min_angle_deg;
                angle_histogram[((a / 10.0).floor() as usize).min(8)] += 1;
                min_angle_deg = min_angle_deg.min(a);
                angle_sum += a;
                angle_count += 1;
            }
        }
        let tr_report = mesh_gen::tri_quality_report(&nodes, &tris, th, worst).unwrap_or(
            mesh_gen::QualityReport {
                thresholds: th,
                total_elements: 0,
                valid_elements: 0,
                failing_elements: 0,
                worst: Vec::new(),
            },
        );
        let qr = mesh_gen::quad_quality_report(&nodes, &quads, th, worst).unwrap_or(
            mesh_gen::QualityReport {
                thresholds: th,
                total_elements: 0,
                valid_elements: 0,
                failing_elements: 0,
                worst: Vec::new(),
            },
        );
        let mut hexes: Vec<[usize; 8]> = Vec::new();
        let mut hex_ids: Vec<u32> = Vec::new();
        let mut tets: Vec<[usize; 4]> = Vec::new();
        let mut tet_ids: Vec<u32> = Vec::new();
        for s in &self.solids.solids {
            match s.kind {
                SolidKind::Hex8 => {
                    let mut h = [0usize; 8];
                    for (k, n) in s.nodes.iter().enumerate() {
                        h[k] = idx(*n, &mut nodes);
                    }
                    hexes.push(h);
                    hex_ids.push(s.id);
                }
                SolidKind::Tet4 | SolidKind::Tet10 => {
                    let mut t = [0usize; 4];
                    for k in 0..4 {
                        t[k] = idx(s.nodes[k], &mut nodes);
                    }
                    tets.push(t);
                    tet_ids.push(s.id);
                }
                SolidKind::Wedge6 => {}
            }
        }
        let hr = mesh_gen::hex_quality_report(&nodes, &hexes, th, worst).unwrap_or(
            mesh_gen::QualityReport {
                thresholds: th,
                total_elements: 0,
                valid_elements: 0,
                failing_elements: 0,
                worst: Vec::new(),
            },
        );
        let tr = mesh_gen::tet_quality_report(&nodes, &tets, th, worst).unwrap_or(
            mesh_gen::QualityReport {
                thresholds: th,
                total_elements: 0,
                valid_elements: 0,
                failing_elements: 0,
                worst: Vec::new(),
            },
        );
        ModelMeshQuality {
            thresholds: th,
            quad_total: qr.total_elements,
            quad_failing: qr.failing_elements,
            quad_worst: qr
                .worst
                .iter()
                .map(|q| QualityRow {
                    kind: "Plate",
                    id: quad_ids[q.element],
                    aspect: q.aspect_ratio,
                    skewness: q.skewness,
                    jacobian: q.min_normalized_jacobian,
                    warpage: q.warpage_ratio,
                    min_angle_deg: q
                        .corner_angles_deg
                        .iter()
                        .copied()
                        .fold(f64::INFINITY, f64::min),
                    valid: q.valid,
                    failing: q.fails(&th),
                })
                .collect(),
            tri_total: tr_report.total_elements,
            tri_failing: tr_report.failing_elements,
            tri_worst: tr_report
                .worst
                .iter()
                .map(|q| QualityRow {
                    kind: "Plate (tri)",
                    id: tri_ids[q.element],
                    aspect: q.aspect_ratio,
                    skewness: f64::NAN,
                    jacobian: q.mean_ratio,
                    warpage: f64::NAN,
                    min_angle_deg: q.min_angle_deg,
                    valid: q.valid,
                    failing: q.fails(&th),
                })
                .collect(),
            angle_histogram,
            min_angle_deg: if angle_count > 0 { min_angle_deg } else { 0.0 },
            mean_min_angle_deg: if angle_count > 0 {
                angle_sum / angle_count as f64
            } else {
                0.0
            },
            hex_total: hr.total_elements,
            hex_failing: hr.failing_elements,
            hex_worst: hr
                .worst
                .iter()
                .map(|q| QualityRow {
                    kind: "Solid (hex)",
                    id: hex_ids[q.element],
                    aspect: q.aspect_ratio,
                    skewness: f64::NAN,
                    jacobian: q.min_scaled_jacobian,
                    warpage: q.warped_face_ratio,
                    min_angle_deg: f64::NAN,
                    valid: q.valid,
                    failing: q.fails(&th),
                })
                .collect(),
            tet_total: tr.total_elements,
            tet_failing: tr.failing_elements,
            tet_worst: tr
                .worst
                .iter()
                .map(|q| QualityRow {
                    kind: "Solid (tet)",
                    id: tet_ids[q.element],
                    aspect: q.aspect_ratio,
                    skewness: f64::NAN,
                    jacobian: f64::NAN,
                    warpage: f64::NAN,
                    min_angle_deg: f64::NAN,
                    valid: q.valid,
                    failing: q.fails(&th),
                })
                .collect(),
        }
    }
}

/// One worst-element row of [`ModelMeshQuality`].
#[derive(Debug, Clone, PartialEq)]
pub struct QualityRow {
    pub kind: &'static str,
    pub id: u32,
    pub aspect: f64,
    pub skewness: f64,
    /// Quad normalised Jacobian / hex scaled Jacobian; for triangle
    /// plates the mean-ratio quality (mesh-deepening round).
    pub jacobian: f64,
    pub warpage: f64,
    /// Minimum corner angle in degrees (plates; `NaN` for solids).
    pub min_angle_deg: f64,
    pub valid: bool,
    /// Invalid or violating the report's thresholds (the dialog's
    /// edited values, not necessarily the defaults).
    pub failing: bool,
}

/// Mesh-quality summary of a model (plates + solids).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ModelMeshQuality {
    /// Thresholds this report was judged against.
    pub thresholds: mesh_gen::QualityThresholds,
    pub quad_total: usize,
    pub quad_failing: usize,
    pub quad_worst: Vec<QualityRow>,
    /// Triangle plates, assessed since the mesh-deepening round
    /// (aspect / minimum angle / mean ratio).
    pub tri_total: usize,
    pub tri_failing: usize,
    pub tri_worst: Vec<QualityRow>,
    /// Minimum-corner-angle histogram over all plates: 9 bins of
    /// 10° (`[0,10), …, [80,90]`).
    pub angle_histogram: [usize; 9],
    /// Smallest / mean plate minimum corner angle (degrees).
    pub min_angle_deg: f64,
    pub mean_min_angle_deg: f64,
    pub hex_total: usize,
    pub hex_failing: usize,
    pub hex_worst: Vec<QualityRow>,
    pub tet_total: usize,
    pub tet_failing: usize,
    pub tet_worst: Vec<QualityRow>,
}

impl ModelMeshQuality {
    fn all_rows(&self) -> Vec<&QualityRow> {
        self.quad_worst
            .iter()
            .chain(&self.tri_worst)
            .chain(&self.hex_worst)
            .chain(&self.tet_worst)
            .collect()
    }

    /// Markdown quality report (mesh-deepening round): counts,
    /// thresholds, minimum-angle histogram and the worst-element
    /// table. Bilingual headings, numbers language-independent.
    pub fn to_markdown(&self) -> String {
        let th = &self.thresholds;
        let mut s = String::new();
        s.push_str("# Mesh quality report / 网格质量报告\n\n");
        s.push_str(&format!(
            "- Quad plates / 四边形板: {} ({} failing / 不合格)\n- Triangle plates / 三角形板: {} ({} failing)\n- Hex solids / 六面体: {} ({} failing)\n- Tet solids / 四面体: {} ({} failing)\n",
            self.quad_total,
            self.quad_failing,
            self.tri_total,
            self.tri_failing,
            self.hex_total,
            self.hex_failing,
            self.tet_total,
            self.tet_failing
        ));
        s.push_str(&format!(
            "- Plate minimum angle / 板最小角: min {:.2}°, mean {:.2}°\n",
            self.min_angle_deg, self.mean_min_angle_deg
        ));
        s.push_str(&format!(
            "- Thresholds / 阈值: aspect ≤ {:.3}, quad skewness ≤ {:.3}, warpage ≤ {:.3}, quad Jacobian ≥ {:.3}, hex Jacobian ≥ {:.3}, tri angle ≥ {:.2}°, tri mean ratio ≥ {:.3}\n\n",
            th.max_aspect_ratio,
            th.max_skewness,
            th.max_warpage_ratio,
            th.min_normalized_jacobian,
            th.min_scaled_jacobian,
            th.min_tri_angle_deg,
            th.min_tri_mean_ratio
        ));
        s.push_str(
            "## Minimum-angle histogram / 最小角直方图\n\n| Bin (deg) | Plates |\n|---|---|\n",
        );
        for (i, n) in self.angle_histogram.iter().enumerate() {
            s.push_str(&format!("| {}–{} | {} |\n", i * 10, i * 10 + 10, n));
        }
        s.push_str("\n## Worst elements / 最差单元\n\n| Element | Aspect | Skewness | Jacobian / mean ratio | Warpage | Min angle (deg) | Valid | Failing |\n|---|---|---|---|---|---|---|---|\n");
        let fmt = |v: f64| {
            if v.is_finite() {
                format!("{v:.4}")
            } else {
                "—".to_string()
            }
        };
        for r in self.all_rows() {
            s.push_str(&format!(
                "| {} {} | {} | {} | {} | {} | {} | {} | {} |\n",
                r.kind,
                r.id,
                fmt(r.aspect),
                fmt(r.skewness),
                fmt(r.jacobian),
                fmt(r.warpage),
                fmt(r.min_angle_deg),
                if r.valid { "OK" } else { "NG" },
                if r.failing { "NG" } else { "OK" }
            ));
        }
        s.push_str("\nWedge solids are counted only, not assessed (partial). / 楔形体仅计数未评估（partial）。\n");
        s
    }

    /// CSV of the worst-element rows.
    pub fn to_csv(&self) -> String {
        let mut s = String::from(
            "kind,id,aspect,skewness,jacobian_or_mean_ratio,warpage,min_angle_deg,valid,failing\n",
        );
        let fmt = |v: f64| {
            if v.is_finite() {
                format!("{v:.6}")
            } else {
                String::new()
            }
        };
        for r in self.all_rows() {
            s.push_str(&format!(
                "{},{},{},{},{},{},{},{},{}\n",
                r.kind,
                r.id,
                fmt(r.aspect),
                fmt(r.skewness),
                fmt(r.jacobian),
                fmt(r.warpage),
                fmt(r.min_angle_deg),
                r.valid,
                r.failing
            ));
        }
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::edit_model::SupportSpec;
    use crate::plate::PlateKind;
    use crate::solid::SolidFacePressure;

    /// Box mesh 4×1×1 cantilever-ish tension: fix x=0 face, pressure on
    /// x=L face (face 3, ξ+), σxx = −p in the interior, reaction = p·A.
    #[test]
    fn box_mesh_pressure_through_edit_model() {
        let mut m = EditModel::new();
        let (nodes, solids) = m
            .generate_box_mesh(
                [0.0, 0.0, 0.0],
                [[2.0, 0.0, 0.0], [0.0, 0.5, 0.0], [0.0, 0.0, 0.5]],
                [4, 1, 1],
                [1.0, 1.0, 1.0],
                None,
                SolidIntegration::Full,
            )
            .unwrap();
        assert_eq!(solids.len(), 4);
        assert_eq!(m.nodes().len(), 5 * 2 * 2);
        let _ = nodes;
        for n in m.nodes().to_vec() {
            if n.x == 0.0 {
                m.set_support(n.id, SupportSpec::fixed()).unwrap();
            }
        }
        let case = m.active_case().0;
        let p = 1.0e6;
        m.edit_solids(|d| {
            // Last hex (x in [1.5,2]) face 3 is the x=2 end face.
            d.pressures.push(SolidFacePressure {
                solid: solids[3],
                face: 3,
                case,
                p,
            });
        })
        .unwrap();
        let r = m.to_frame_model().unwrap().solve().unwrap();
        assert_eq!(r.solid_results.len(), 4);
        // Interior hex centroid σxx ≈ −p (uniaxial, free sides).
        let sxx = r.solid_results[1].at_centroid.stress[0];
        assert!((sxx + p).abs() / p < 0.02, "sxx {sxx}");
        let sum: f64 = (0..m.nodes().len()).map(|i| r.reactions[i * 6]).sum();
        assert!((sum - p * 0.25).abs() < 1e-6 * p, "reaction {sum}");
        // Persistence round trip + old-file absence.
        let json = crate::persistence::serialize_project(&m).unwrap();
        let back = crate::persistence::deserialize_project(&json).unwrap();
        assert_eq!(back.solids(), m.solids());
        assert!(
            !crate::persistence::serialize_project(&EditModel::new())
                .unwrap()
                .contains("solids")
        );
        // Deleting a node removes its solids.
        let victim = m.solids().solids[0].nodes[0];
        m.delete_node_cascade(NodeId(victim)).unwrap();
        assert!(m.solids().solids.len() < 4);
    }

    #[test]
    fn area_mesh_and_extrude_to_solids() {
        let mut m = EditModel::new();
        let c: Vec<NodeId> = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [2.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ]
        .iter()
        .map(|p| m.add_node(p[0], p[1], p[2]).unwrap())
        .collect();
        let (_, plates) = m
            .generate_area_mesh(
                [c[0], c[1], c[2], c[3]],
                4,
                2,
                1.0,
                1.0,
                0.2,
                PlateKind::Thin,
                None,
                false,
            )
            .unwrap();
        assert_eq!(plates.len(), 8);
        assert_eq!(m.nodes().len(), 5 * 3);
        let (_, solids) = m
            .extrude_plates_to_solids(&plates, [0.0, 0.0, 0.6], 3, None, SolidIntegration::Full)
            .unwrap();
        assert_eq!(solids.len(), 24);
        assert_eq!(m.nodes().len(), 5 * 3 * 4);
        // Free faces: box 2×1×0.6 surface quads = 2*(8 + 4*3 + 2*3) = 52.
        assert_eq!(m.solids().free_faces().len(), 52);
        let q = m.mesh_quality(5);
        assert_eq!(q.hex_total, 24);
        assert_eq!(q.hex_failing, 0);
        assert_eq!(q.quad_total, 8);
    }

    /// Quick-wins round: a distorted (6:1) plate fails at the default
    /// aspect threshold and passes when the dialog's edited threshold
    /// is relaxed — counts and the worst-row flag both follow.
    #[test]
    fn mesh_quality_edited_thresholds_flip_failing() {
        let mut m = EditModel::new();
        let c: Vec<NodeId> = [
            [0.0, 0.0, 0.0],
            [6.0, 0.0, 0.0],
            [6.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ]
        .iter()
        .map(|p| m.add_node(p[0], p[1], p[2]).unwrap())
        .collect();
        m.add_plate(&c).unwrap();
        let q = m.mesh_quality(5);
        assert_eq!((q.quad_total, q.quad_failing), (1, 1));
        assert!(q.quad_worst[0].valid && q.quad_worst[0].failing);
        let relaxed = mesh_gen::QualityThresholds {
            max_aspect_ratio: 10.0,
            ..Default::default()
        };
        let q = m.mesh_quality_with(5, relaxed);
        assert_eq!(q.thresholds, relaxed);
        assert_eq!(q.quad_failing, 0);
        assert!(!q.quad_worst[0].failing);
    }
}
