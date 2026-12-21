//! Free triangular meshing into the editable model, triangle-mesh
//! quality optimisation (flips + smoothing of existing plates),
//! ZZ-style adaptive marking and conforming refinement
//! (mesh-deepening round). The pure algorithms live in
//! [`crate::free_mesh`]; this module maps them onto model nodes and
//! plate elements. Every mutating call is one undo step through the
//! caller's `commit_prop` closure, like the structured mesh calls.

use std::collections::{HashMap, HashSet};

use super::{EditError, EditModel, NodeId};
use crate::free_mesh::{self, FreeMesh, FreeMeshInput, FreeMeshSettings};
use crate::mesh_gen;
use crate::plate::{EditPlate, PlateKind};

fn op_err(msg: String) -> EditError {
    EditError::InvalidOperation(msg)
}

fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn norm3(a: [f64; 3]) -> f64 {
    dot3(a, a).sqrt()
}
fn dist3(a: [f64; 3], b: [f64; 3]) -> f64 {
    norm3(sub3(a, b))
}

/// Quality summary of a set of triangle plates (before / after
/// optimisation).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct TriQualitySummary {
    pub elements: usize,
    pub min_angle_deg: f64,
    pub mean_min_angle_deg: f64,
    pub mean_ratio_min: f64,
    pub mean_ratio_mean: f64,
}

/// Outcome of [`EditModel::optimize_triangle_plates`].
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct OptimizeReport {
    pub plates: usize,
    pub flips: usize,
    pub moved_nodes: usize,
    pub before: TriQualitySummary,
    pub after: TriQualitySummary,
}

/// Outcome of [`EditModel::refine_plates`].
#[derive(Debug, Clone, PartialEq, Default)]
pub struct RefineReport {
    pub created_nodes: Vec<NodeId>,
    /// New plate numbers created by subdivision / conversion.
    pub new_plates: Vec<u32>,
    /// Plate numbers removed (subdivided parents).
    pub removed_plates: Vec<u32>,
    /// Edges split (conforming closure included).
    pub split_edges: usize,
}

/// One adaptive-refinement row (ZZ-style indicator, partial).
#[derive(Debug, Clone, PartialEq)]
pub struct AdaptiveRow {
    pub plate: u32,
    /// Relative error indicator η_e / ‖σ*‖.
    pub indicator: f64,
    /// Centroid von Mises stress (max of the two faces).
    pub centroid_von_mises: f64,
    pub marked: bool,
}

impl EditModel {
    fn pos_of(&self, id: u32) -> [f64; 3] {
        self.node(NodeId(id))
            .map(|n| [n.x, n.y, n.z])
            .unwrap_or([0.0; 3])
    }

    /// *Auto-Mesh Planar Area* (free mesh): triangulate the planar
    /// region `input` (working-plane coordinates, holes and
    /// point/line refinement zones) and create triangle plates on
    /// the plane `origin + u·x + v·y` (`u`, `v` orthonormalised;
    /// they must be near-perpendicular). Existing nodes at generated
    /// positions are reused. Returns the new nodes, the new plate
    /// numbers and the generated mesh (statistics / preview).
    #[allow(clippy::too_many_arguments)]
    pub fn generate_free_mesh_plates(
        &mut self,
        origin: [f64; 3],
        u_axis: [f64; 3],
        v_axis: [f64; 3],
        input: &FreeMeshInput,
        settings: &FreeMeshSettings,
        thickness: f64,
        kind: PlateKind,
        material: Option<u32>,
    ) -> Result<(Vec<NodeId>, Vec<u32>, FreeMesh), EditError> {
        let (lu, lv) = (norm3(u_axis), norm3(v_axis));
        if !(lu > 0.0 && lv > 0.0) || origin.iter().any(|c| !c.is_finite()) {
            return Err(op_err("working plane axes must be non-zero".into()));
        }
        let u = [u_axis[0] / lu, u_axis[1] / lu, u_axis[2] / lu];
        let v_raw = [v_axis[0] / lv, v_axis[1] / lv, v_axis[2] / lv];
        if dot3(u, v_raw).abs() > 1e-6 {
            return Err(op_err("working plane axes must be perpendicular".into()));
        }
        let mesh =
            free_mesh::generate_free_mesh(input, settings).map_err(|e| op_err(e.to_string()))?;
        let pts: Vec<[f64; 3]> = mesh
            .points
            .iter()
            .map(|p| {
                [
                    origin[0] + u[0] * p[0] + v_raw[0] * p[1],
                    origin[1] + u[1] * p[0] + v_raw[1] * p[1],
                    origin[2] + u[2] * p[0] + v_raw[2] * p[1],
                ]
            })
            .collect();
        let mut created = Vec::new();
        let ids = self.node_ids_at(&pts, &mut created);
        let mut d = self.plates.clone();
        let mut out = Vec::new();
        for t in &mesh.tris {
            let id = d.alloc_id();
            d.plates.push(EditPlate {
                id,
                nodes: t.iter().map(|&i| ids[i].0).collect(),
                thickness,
                material,
                kind,
            });
            out.push(id);
        }
        self.set_plates(d)?;
        self.bump_revision();
        Ok((created, out, mesh))
    }

    fn tri_summary(&self, plate_ids: &[u32]) -> TriQualitySummary {
        let mut nodes: Vec<[f64; 3]> = Vec::new();
        let mut index: HashMap<u32, usize> = HashMap::new();
        let mut tris: Vec<[usize; 3]> = Vec::new();
        for pid in plate_ids {
            let Some(p) = self.plates().plate(*pid) else {
                continue;
            };
            if p.nodes.len() != 3 {
                continue;
            }
            let mut t = [0usize; 3];
            for (k, &n) in p.nodes.iter().enumerate() {
                t[k] = *index.entry(n).or_insert_with(|| {
                    nodes.push(self.pos_of(n));
                    nodes.len() - 1
                });
            }
            tris.push(t);
        }
        let assessed = mesh_gen::assess_triangles(&nodes, &tris).unwrap_or_default();
        if assessed.is_empty() {
            return TriQualitySummary::default();
        }
        let n = assessed.len() as f64;
        TriQualitySummary {
            elements: assessed.len(),
            min_angle_deg: assessed
                .iter()
                .map(|q| q.min_angle_deg)
                .fold(f64::INFINITY, f64::min),
            mean_min_angle_deg: assessed.iter().map(|q| q.min_angle_deg).sum::<f64>() / n,
            mean_ratio_min: assessed
                .iter()
                .map(|q| q.mean_ratio)
                .fold(f64::INFINITY, f64::min),
            mean_ratio_mean: assessed.iter().map(|q| q.mean_ratio).sum::<f64>() / n,
        }
    }

    /// Quality optimisation of the model's triangle plates:
    /// alternating edge flips and Laplacian/optimisation smoothing.
    /// Only improving changes are accepted (global minimum mean
    /// ratio / minimum angle never get worse). Boundary nodes and
    /// nodes used by members, quad plates, solids or supports stay
    /// fixed; flips only join plates with identical thickness /
    /// material / kind. One undo step through the caller.
    pub fn optimize_triangle_plates(
        &mut self,
        iterations: usize,
    ) -> Result<OptimizeReport, EditError> {
        let tri_ids: Vec<u32> = self
            .plates()
            .plates
            .iter()
            .filter(|p| p.nodes.len() == 3)
            .map(|p| p.id)
            .collect();
        if tri_ids.is_empty() {
            return Err(op_err("no triangle plates to optimise".into()));
        }
        let before = self.tri_summary(&tri_ids);
        // Local index space.
        let mut local: Vec<u32> = Vec::new();
        let mut index: HashMap<u32, usize> = HashMap::new();
        let mut tris: Vec<[usize; 3]> = Vec::new();
        for pid in &tri_ids {
            let p = self.plates().plate(*pid).unwrap().clone();
            let mut t = [0usize; 3];
            for (k, &n) in p.nodes.iter().enumerate() {
                t[k] = *index.entry(n).or_insert_with(|| {
                    local.push(n);
                    local.len() - 1
                });
            }
            tris.push(t);
        }
        let mut points: Vec<[f64; 3]> = local.iter().map(|&n| self.pos_of(n)).collect();
        // Fixed: boundary-edge nodes + nodes referenced elsewhere.
        let mut edge_count: HashMap<[usize; 2], usize> = HashMap::new();
        for t in &tris {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                *edge_count
                    .entry(if a < b { [a, b] } else { [b, a] })
                    .or_insert(0) += 1;
            }
        }
        let mut fixed = vec![false; local.len()];
        for (e, &n) in &edge_count {
            if n == 1 {
                fixed[e[0]] = true;
                fixed[e[1]] = true;
            }
        }
        let mut referenced: HashSet<u32> = HashSet::new();
        for m in self.members() {
            referenced.insert(m.node_i.0);
            referenced.insert(m.node_j.0);
        }
        for (id, _) in self.supports() {
            referenced.insert(id.0);
        }
        for p in &self.plates().plates {
            if p.nodes.len() != 3 {
                referenced.extend(p.nodes.iter().copied());
            }
        }
        for s in &self.solids().solids {
            referenced.extend(s.nodes.iter().copied());
        }
        for (i, &n) in local.iter().enumerate() {
            if referenced.contains(&n) {
                fixed[i] = true;
            }
        }
        // Plate property signature per triangle (flips need equality).
        let signature: Vec<(u64, Option<u32>, PlateKind)> = tri_ids
            .iter()
            .map(|pid| {
                let p = self.plates().plate(*pid).unwrap();
                (p.thickness.to_bits(), p.material, p.kind)
            })
            .collect();

        let quality = |points: &[[f64; 3]], t: [usize; 3]| -> (f64, f64) {
            let p = [points[t[0]], points[t[1]], points[t[2]]];
            let q = mesh_gen::tri_mean_ratio(p);
            let mut min_angle = f64::INFINITY;
            for k in 0..3 {
                let a = sub3(p[(k + 2) % 3], p[k]);
                let b = sub3(p[(k + 1) % 3], p[k]);
                let (la, lb) = (norm3(a), norm3(b));
                let ang = if la > 0.0 && lb > 0.0 {
                    (dot3(a, b) / (la * lb))
                        .clamp(-1.0, 1.0)
                        .acos()
                        .to_degrees()
                } else {
                    0.0
                };
                min_angle = min_angle.min(ang);
            }
            (q, min_angle)
        };
        let worst = |points: &[[f64; 3]], ts: &[[usize; 3]]| -> (f64, f64) {
            ts.iter()
                .map(|&t| quality(points, t))
                .fold((f64::INFINITY, f64::INFINITY), |acc, q| {
                    (acc.0.min(q.0), acc.1.min(q.1))
                })
        };
        let improves = |new: (f64, f64), old: (f64, f64)| {
            new.0 > old.0 + 1e-12 || ((new.0 - old.0).abs() <= 1e-12 && new.1 > old.1 + 1e-9)
        };

        let mut total_flips = 0usize;
        let mut total_moved = 0usize;
        for _ in 0..iterations.max(1) {
            // Flip pass.
            let mut edge_map: HashMap<[usize; 2], Vec<usize>> = HashMap::new();
            for (i, t) in tris.iter().enumerate() {
                for k in 0..3 {
                    let (a, b) = (t[k], t[(k + 1) % 3]);
                    edge_map
                        .entry(if a < b { [a, b] } else { [b, a] })
                        .or_default()
                        .push(i);
                }
            }
            let mut flips = 0usize;
            let mut touched: HashSet<usize> = HashSet::new();
            for (e, adj) in edge_map.iter() {
                if adj.len() != 2
                    || touched.contains(&adj[0])
                    || touched.contains(&adj[1])
                    || signature[adj[0]] != signature[adj[1]]
                {
                    continue;
                }
                let (t1, t2) = (tris[adj[0]], tris[adj[1]]);
                let opp = |t: [usize; 3]| *t.iter().find(|&&v| v != e[0] && v != e[1]).unwrap();
                let (c, d) = (opp(t1), opp(t2));
                // Keep the pair's orientation: new triangles wound
                // like the old pair's average normal.
                let normal = |t: [usize; 3]| {
                    cross3(
                        sub3(points[t[1]], points[t[0]]),
                        sub3(points[t[2]], points[t[0]]),
                    )
                };
                let avg = {
                    let (n1, n2) = (normal(t1), normal(t2));
                    [n1[0] + n2[0], n1[1] + n2[1], n1[2] + n2[2]]
                };
                let orient_like = |t: [usize; 3]| -> Option<[usize; 3]> {
                    let n = normal(t);
                    if norm3(n) == 0.0 {
                        None
                    } else if dot3(n, avg) >= 0.0 {
                        Some(t)
                    } else {
                        Some([t[0], t[2], t[1]])
                    }
                };
                let (Some(n1), Some(n2)) = (orient_like([e[0], c, d]), orient_like([e[1], d, c]))
                else {
                    continue;
                };
                let area = |t: [usize; 3]| 0.5 * norm3(normal(t));
                let old_area = area(t1) + area(t2);
                let new_area = area(n1) + area(n2);
                if (new_area - old_area).abs() > 1e-9 * old_area.max(1e-300) {
                    continue; // non-convex quad
                }
                if improves(worst(&points, &[n1, n2]), worst(&points, &[t1, t2])) {
                    tris[adj[0]] = n1;
                    tris[adj[1]] = n2;
                    touched.insert(adj[0]);
                    touched.insert(adj[1]);
                    flips += 1;
                }
            }
            // Smoothing pass.
            let mut incident: Vec<Vec<usize>> = vec![Vec::new(); points.len()];
            let mut neighbours: Vec<HashSet<usize>> = vec![HashSet::new(); points.len()];
            for (i, t) in tris.iter().enumerate() {
                for &v in t {
                    incident[v].push(i);
                    for &w in t {
                        if w != v {
                            neighbours[v].insert(w);
                        }
                    }
                }
            }
            let mut moved = 0usize;
            for v in 0..points.len() {
                if fixed[v] || incident[v].is_empty() || neighbours[v].is_empty() {
                    continue;
                }
                let incident_tris: Vec<[usize; 3]> = incident[v].iter().map(|&i| tris[i]).collect();
                let old_q = worst(&points, &incident_tris);
                let nbrs: Vec<usize> = neighbours[v].iter().copied().collect();
                let centroid = {
                    let mut s = [0.0; 3];
                    for &w in &nbrs {
                        for k in 0..3 {
                            s[k] += points[w][k];
                        }
                    }
                    [
                        s[0] / nbrs.len() as f64,
                        s[1] / nbrs.len() as f64,
                        s[2] / nbrs.len() as f64,
                    ]
                };
                let origin = points[v];
                let mut best: Option<([f64; 3], (f64, f64))> = None;
                for f in [1.0, 0.5, 0.25] {
                    let cand = [
                        origin[0] + f * (centroid[0] - origin[0]),
                        origin[1] + f * (centroid[1] - origin[1]),
                        origin[2] + f * (centroid[2] - origin[2]),
                    ];
                    if dist3(cand, origin) == 0.0 {
                        continue;
                    }
                    points[v] = cand;
                    let degenerate = incident_tris.iter().any(|&t| {
                        0.5 * norm3(cross3(
                            sub3(points[t[1]], points[t[0]]),
                            sub3(points[t[2]], points[t[0]]),
                        )) == 0.0
                    });
                    if !degenerate {
                        let q = worst(&points, &incident_tris);
                        if improves(q, old_q)
                            && best.as_ref().is_none_or(|(_, bq)| improves(q, *bq))
                        {
                            best = Some((cand, q));
                        }
                    }
                }
                match best {
                    Some((cand, _)) => {
                        points[v] = cand;
                        moved += 1;
                    }
                    None => points[v] = origin,
                }
            }
            total_flips += flips;
            total_moved += moved;
            if flips == 0 && moved == 0 {
                break;
            }
        }

        // Apply: node positions + flipped connectivity.
        for (i, &n) in local.iter().enumerate() {
            if let Some(node) = self.nodes.iter_mut().find(|x| x.id.0 == n) {
                node.x = points[i][0];
                node.y = points[i][1];
                node.z = points[i][2];
            }
        }
        let mut d = self.plates.clone();
        for (i, pid) in tri_ids.iter().enumerate() {
            if let Some(p) = d.plates.iter_mut().find(|p| p.id == *pid) {
                p.nodes = tris[i].iter().map(|&v| local[v]).collect();
            }
        }
        self.set_plates(d)?;
        self.bump_revision();
        let after = self.tri_summary(&tri_ids);
        Ok(OptimizeReport {
            plates: tri_ids.len(),
            flips: total_flips,
            moved_nodes: total_moved,
            before,
            after,
        })
    }

    /// ZZ-style adaptive indicators for every plate from shell
    /// results (aligned with `plates()` storage order, as in the
    /// plate results dialog). Quad plates are split on a diagonal
    /// for the indicator only. Simplified recovery — a marking
    /// indicator, not an error bound (partial).
    pub fn adaptive_indicators(
        &self,
        shell_results: &[structural_analysis::ShellResult],
        fraction: f64,
    ) -> Result<Vec<AdaptiveRow>, EditError> {
        let plates = &self.plates().plates;
        if shell_results.len() != plates.len() || plates.is_empty() {
            return Err(op_err(
                "no shell results for the current plates — run the analysis".into(),
            ));
        }
        // Local node index space over plate nodes.
        let mut index: HashMap<u32, usize> = HashMap::new();
        let mut node_ids: Vec<u32> = Vec::new();
        for p in plates {
            for &n in &p.nodes {
                index.entry(n).or_insert_with(|| {
                    node_ids.push(n);
                    node_ids.len() - 1
                });
            }
        }
        let mut tris: Vec<[usize; 3]> = Vec::new();
        let mut areas: Vec<f64> = Vec::new();
        let mut nodal: Vec<[f64; 3]> = Vec::new();
        let mut parent: Vec<usize> = Vec::new();
        for (pi, p) in plates.iter().enumerate() {
            let sr = &shell_results[pi];
            let values: Vec<f64> = sr
                .at_nodes
                .iter()
                .map(|q| q.value(structural_analysis::ShellComponent::VonMisesMax))
                .collect();
            let idx: Vec<usize> = p.nodes.iter().map(|n| index[n]).collect();
            let corners: Vec<[usize; 3]> = if idx.len() == 3 {
                vec![[0, 1, 2]]
            } else {
                vec![[0, 1, 2], [0, 2, 3]]
            };
            for c in corners {
                let t = [idx[c[0]], idx[c[1]], idx[c[2]]];
                let pts = [
                    self.pos_of(p.nodes[c[0]]),
                    self.pos_of(p.nodes[c[1]]),
                    self.pos_of(p.nodes[c[2]]),
                ];
                let area = 0.5 * norm3(cross3(sub3(pts[1], pts[0]), sub3(pts[2], pts[0])));
                tris.push(t);
                areas.push(area);
                nodal.push([
                    values.get(c[0]).copied().unwrap_or(0.0),
                    values.get(c[1]).copied().unwrap_or(0.0),
                    values.get(c[2]).copied().unwrap_or(0.0),
                ]);
                parent.push(pi);
            }
        }
        let eta = free_mesh::zz_indicators(node_ids.len(), &tris, &areas, &nodal);
        let mut per_plate = vec![0.0f64; plates.len()];
        for (e, &pi) in parent.iter().enumerate() {
            per_plate[pi] += eta[e] * eta[e];
        }
        for v in &mut per_plate {
            *v = v.sqrt();
        }
        let marked = free_mesh::mark_above_fraction(&per_plate, fraction);
        let mut rows: Vec<AdaptiveRow> = plates
            .iter()
            .enumerate()
            .map(|(pi, p)| AdaptiveRow {
                plate: p.id,
                indicator: per_plate[pi],
                centroid_von_mises: shell_results[pi]
                    .at_centroid
                    .value(structural_analysis::ShellComponent::VonMisesMax),
                marked: marked[pi],
            })
            .collect();
        rows.sort_by(|a, b| {
            b.indicator
                .partial_cmp(&a.indicator)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        Ok(rows)
    }

    /// Conforming refinement of the marked plates (longest-edge
    /// bisection with Rivara-style closure — no hanging nodes).
    /// Marked quads are first split into two triangles; unmarked
    /// neighbours caught by the closure (including quads sharing a
    /// split edge, converted likewise) are subdivided too.
    /// Children inherit thickness / material / kind and pressure
    /// loads. One undo step through the caller.
    pub fn refine_plates(&mut self, marked_ids: &[u32]) -> Result<RefineReport, EditError> {
        if marked_ids.is_empty() {
            return Err(op_err("no plates marked for refinement".into()));
        }
        // Working set: triangles with their source plate.
        #[derive(Clone)]
        struct Work {
            nodes: [u32; 3],
            source: u32,
            marked: bool,
        }
        let mut work: Vec<Work> = Vec::new();
        let mut converted: HashSet<u32> = HashSet::new();
        for p in &self.plates().plates {
            let marked = marked_ids.contains(&p.id);
            if p.nodes.len() == 3 {
                work.push(Work {
                    nodes: [p.nodes[0], p.nodes[1], p.nodes[2]],
                    source: p.id,
                    marked,
                });
            } else if marked {
                converted.insert(p.id);
                work.push(Work {
                    nodes: [p.nodes[0], p.nodes[1], p.nodes[2]],
                    source: p.id,
                    marked: true,
                });
                work.push(Work {
                    nodes: [p.nodes[0], p.nodes[2], p.nodes[3]],
                    source: p.id,
                    marked: true,
                });
            }
        }
        if work.iter().all(|w| !w.marked) {
            return Err(op_err("marked plates do not exist".into()));
        }
        // Closure loop: convert quads that share a split edge.
        let refined = loop {
            // Local node index space (model node ids as indices via map).
            let mut index: HashMap<u32, usize> = HashMap::new();
            let mut ids: Vec<u32> = Vec::new();
            let tris: Vec<[usize; 3]> = work
                .iter()
                .map(|w| {
                    let mut t = [0usize; 3];
                    for (k, &n) in w.nodes.iter().enumerate() {
                        t[k] = *index.entry(n).or_insert_with(|| {
                            ids.push(n);
                            ids.len() - 1
                        });
                    }
                    t
                })
                .collect();
            let marked: Vec<bool> = work.iter().map(|w| w.marked).collect();
            let positions: Vec<[f64; 3]> = ids.iter().map(|&n| self.pos_of(n)).collect();
            let refined =
                free_mesh::conforming_refine_with_lengths(ids.len(), &tris, &marked, |a, b| {
                    dist3(positions[a], positions[b])
                });
            let split: HashSet<[u32; 2]> = refined
                .split_edges
                .iter()
                .map(|e| {
                    let (a, b) = (ids[e[0]], ids[e[1]]);
                    if a < b { [a, b] } else { [b, a] }
                })
                .collect();
            // Quads (not yet converted) touching a split edge?
            let mut to_convert: Vec<u32> = Vec::new();
            for p in &self.plates().plates {
                if p.nodes.len() != 4 || converted.contains(&p.id) {
                    continue;
                }
                let touches = (0..4).any(|k| {
                    let (a, b) = (p.nodes[k], p.nodes[(k + 1) % 4]);
                    split.contains(&if a < b { [a, b] } else { [b, a] })
                });
                if touches {
                    to_convert.push(p.id);
                }
            }
            if to_convert.is_empty() {
                break (refined, ids);
            }
            for pid in to_convert {
                let p = self.plates().plate(pid).unwrap().clone();
                converted.insert(pid);
                // Mark the child containing a split edge.
                for nodes in [
                    [p.nodes[0], p.nodes[1], p.nodes[2]],
                    [p.nodes[0], p.nodes[2], p.nodes[3]],
                ] {
                    let marked = (0..3).any(|k| {
                        let (a, b) = (nodes[k], nodes[(k + 1) % 3]);
                        split.contains(&if a < b { [a, b] } else { [b, a] })
                    });
                    work.push(Work {
                        nodes,
                        source: pid,
                        marked,
                    });
                }
            }
        };
        let (refined, ids) = refined;
        // Create midpoint nodes.
        let mut created = Vec::new();
        let mut midpoint_ids: Vec<NodeId> = Vec::new();
        for e in &refined.split_edges {
            let (a, b) = (self.pos_of(ids[e[0]]), self.pos_of(ids[e[1]]));
            let mid = [
                (a[0] + b[0]) / 2.0,
                (a[1] + b[1]) / 2.0,
                (a[2] + b[2]) / 2.0,
            ];
            let before = self.nodes.len();
            let id = self.node_at_or_new(mid);
            if self.nodes.len() > before {
                created.push(id);
            }
            midpoint_ids.push(id);
        }
        let node_id_of = |v: usize| -> u32 {
            if v < ids.len() {
                ids[v]
            } else {
                midpoint_ids[v - ids.len()].0
            }
        };
        // Children per working triangle.
        let mut children: Vec<Vec<[u32; 3]>> = vec![Vec::new(); work.len()];
        for (child, &parent) in refined.tris.iter().zip(&refined.parents) {
            children[parent].push([
                node_id_of(child[0]),
                node_id_of(child[1]),
                node_id_of(child[2]),
            ]);
        }
        // A source plate is replaced when any of its working
        // triangles subdivided or it was converted from a quad.
        let mut replaced: HashSet<u32> = converted.clone();
        for (i, w) in work.iter().enumerate() {
            if children[i].len() > 1 {
                replaced.insert(w.source);
            }
        }
        let mut d = self.plates.clone();
        let old_pressures = d.pressures.clone();
        d.plates.retain(|p| !replaced.contains(&p.id));
        d.pressures.retain(|l| !replaced.contains(&l.plate));
        let mut new_plates = Vec::new();
        // B1a: parent plate -> child plates, for surface-spring
        // definition inheritance (like the pressure loads below).
        let mut child_map: std::collections::HashMap<u32, Vec<u32>> =
            std::collections::HashMap::new();
        for (i, w) in work.iter().enumerate() {
            if !replaced.contains(&w.source) {
                continue; // untouched original stays
            }
            let src = self.plates().plate(w.source).unwrap().clone();
            for child in &children[i] {
                let id = d.alloc_id();
                d.plates.push(EditPlate {
                    id,
                    nodes: child.to_vec(),
                    thickness: src.thickness,
                    material: src.material,
                    kind: src.kind,
                });
                new_plates.push(id);
                child_map.entry(w.source).or_default().push(id);
                for l in old_pressures.iter().filter(|l| l.plate == w.source) {
                    let mut load = *l;
                    load.plate = id;
                    d.pressures.push(load);
                }
            }
        }
        let removed_plates: Vec<u32> = replaced.iter().copied().collect();
        // B1a: capture definitions before `set_plates` cleans the
        // replaced parents out of them, then restore with every
        // child plate inheriting its parent's definition.
        let saved_defs = self.boundary.surface_springs.clone();
        self.set_plates(d)?;
        if !saved_defs.is_empty() {
            self.boundary.surface_springs = saved_defs
                .into_iter()
                .map(|mut def| {
                    let mut plates: Vec<u32> = Vec::new();
                    for p in def.plates.drain(..) {
                        match child_map.get(&p) {
                            Some(kids) => plates.extend(kids.iter().copied()),
                            None => plates.push(p),
                        }
                    }
                    plates.dedup();
                    def.plates = plates;
                    def
                })
                .filter(|def| !def.plates.is_empty())
                .collect();
        }
        self.bump_revision();
        Ok(RefineReport {
            created_nodes: created,
            new_plates,
            removed_plates,
            split_edges: refined.split_edges.len(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::edit_model::SupportSpec;
    use crate::free_mesh::{FreeMeshInput, RefinementPoint};
    use crate::plate::{PlatePressure, PressureDir};

    fn cantilever_free(size: f64) -> (EditModel, f64) {
        // Plate strip 2.0 × 1.0 in XY, thickness 0.05, fixed at x=0,
        // uniform pressure; returns model + mean tip deflection.
        let mut m = EditModel::new();
        let input = FreeMeshInput {
            outer: vec![[0.0, 0.0], [2.0, 0.0], [2.0, 1.0], [0.0, 1.0]],
            ..Default::default()
        };
        let settings = FreeMeshSettings {
            target_size: size,
            ..Default::default()
        };
        let (_, plates, mesh) = m
            .generate_free_mesh_plates(
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                &input,
                &settings,
                0.05,
                PlateKind::Thin,
                None,
            )
            .unwrap();
        assert!((mesh.stats.area - 2.0).abs() < 1e-9);
        for n in m.nodes().to_vec() {
            if n.x.abs() < 1e-12 {
                m.set_support(n.id, SupportSpec::fixed()).unwrap();
            }
        }
        let case = m.active_case().0;
        m.edit_plates(|d| {
            for &pid in &plates {
                d.pressures.push(PlatePressure {
                    plate: pid,
                    case,
                    p: -10_000.0,
                    dir: PressureDir::GlobalZ,
                });
            }
        })
        .unwrap();
        let r = m.to_frame_model().unwrap().solve().unwrap();
        let tip: Vec<f64> = m
            .nodes()
            .iter()
            .enumerate()
            .filter(|(_, n)| (n.x - 2.0).abs() < 1e-9)
            .map(|(i, _)| -r.displacements[i * 6 + 2])
            .collect();
        assert!(!tip.is_empty());
        let mean_tip = tip.iter().sum::<f64>() / tip.len() as f64;
        (m, mean_tip)
    }

    #[test]
    fn free_mesh_cantilever_converges_towards_structured() {
        // Reference: fine structured quad mesh, same strip/load.
        let reference = {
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
                    40,
                    20,
                    1.0,
                    1.0,
                    0.05,
                    PlateKind::Thin,
                    None,
                    false,
                )
                .unwrap();
            for n in m.nodes().to_vec() {
                if n.x.abs() < 1e-12 {
                    m.set_support(n.id, SupportSpec::fixed()).unwrap();
                }
            }
            let case = m.active_case().0;
            m.edit_plates(|d| {
                for &pid in &plates {
                    d.pressures.push(PlatePressure {
                        plate: pid,
                        case,
                        p: -10_000.0,
                        dir: PressureDir::GlobalZ,
                    });
                }
            })
            .unwrap();
            let r = m.to_frame_model().unwrap().solve().unwrap();
            let tip: Vec<f64> = m
                .nodes()
                .iter()
                .enumerate()
                .filter(|(_, n)| (n.x - 2.0).abs() < 1e-9)
                .map(|(i, _)| -r.displacements[i * 6 + 2])
                .collect();
            tip.iter().sum::<f64>() / tip.len() as f64
        };
        let (_, coarse) = cantilever_free(0.5);
        let (_, medium) = cantilever_free(0.25);
        let (_, fine) = cantilever_free(0.125);
        println!(
            "cantilever tip: structured ref {reference:.6}, free 0.5 {coarse:.6}, 0.25 {medium:.6}, 0.125 {fine:.6}"
        );
        // Trend: error shrinks with refinement; fine within 5 % of
        // the structured reference (DKT triangles vs DKQ quads —
        // honest tolerance, not an exact match claim).
        let err = |w: f64| (w - reference).abs() / reference;
        assert!(
            err(fine) < err(coarse),
            "coarse {} fine {}",
            err(coarse),
            err(fine)
        );
        assert!(err(fine) < 0.05, "fine err {}", err(fine));
        assert!(medium > 0.0 && fine > 0.0);
    }

    #[test]
    fn generate_with_hole_and_refinement_into_model() {
        let mut m = EditModel::new();
        let input = FreeMeshInput {
            outer: vec![[0.0, 0.0], [4.0, 0.0], [4.0, 3.0], [0.0, 3.0]],
            holes: vec![vec![[1.5, 1.0], [2.5, 1.0], [2.5, 2.0], [1.5, 2.0]]],
            refinement_points: vec![RefinementPoint {
                at: [0.5, 0.5],
                size: 0.15,
                radius: 1.0,
            }],
            ..Default::default()
        };
        let (_, plates, mesh) = m
            .generate_free_mesh_plates(
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                &input,
                &FreeMeshSettings::default(),
                0.2,
                PlateKind::Thick,
                None,
            )
            .unwrap();
        assert_eq!(plates.len(), mesh.stats.elements);
        assert!((mesh.stats.area - 11.0).abs() < 1e-9);
        assert!(m.plates().plates.iter().all(|p| p.nodes.len() == 3));
        assert!(m.nodes().iter().all(|n| (n.z - 1.0).abs() < 1e-12));
        // Quality report now assesses the triangles.
        let q = m.mesh_quality(5);
        assert_eq!(q.tri_total, plates.len());
        assert_eq!(q.quad_total, 0);
    }

    #[test]
    fn optimize_and_refine_round_trip() {
        let (mut m, _) = cantilever_free(0.5);
        let report = m.optimize_triangle_plates(5).unwrap();
        assert!(report.after.mean_ratio_min >= report.before.mean_ratio_min - 1e-12);
        assert!(report.after.min_angle_deg >= report.before.min_angle_deg - 1e-9);
        // Adaptive indicators from a fresh solve mark the root region.
        let r = m.to_frame_model().unwrap().solve().unwrap();
        let rows = m.adaptive_indicators(&r.shell_results, 0.3).unwrap();
        assert_eq!(rows.len(), m.plates().plates.len());
        let marked: Vec<u32> = rows.iter().filter(|x| x.marked).map(|x| x.plate).collect();
        assert!(!marked.is_empty() && marked.len() < rows.len());
        let plates_before = m.plates().plates.len();
        let nodes_before = m.nodes().len();
        let refine = m.refine_plates(&marked).unwrap();
        assert!(m.plates().plates.len() > plates_before);
        assert!(m.nodes().len() > nodes_before);
        assert!(!refine.new_plates.is_empty());
        // Pressure loads inherited: every plate still loaded.
        let case = m.active_case().0;
        let loaded: HashSet<u32> = m
            .plates()
            .pressures
            .iter()
            .filter(|l| l.case == case)
            .map(|l| l.plate)
            .collect();
        assert_eq!(loaded.len(), m.plates().plates.len());
        // Refined model still solves.
        let r2 = m.to_frame_model().unwrap().solve().unwrap();
        assert_eq!(r2.shell_results.len(), m.plates().plates.len());
    }

    #[test]
    fn refine_marked_quad_converts_and_closes() {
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
                2,
                1,
                1.0,
                1.0,
                0.2,
                PlateKind::Thin,
                None,
                false,
            )
            .unwrap();
        let report = m.refine_plates(&[plates[0]]).unwrap();
        assert!(!report.new_plates.is_empty());
        // No hanging nodes: every interior edge shared twice.
        let mut edge_count: HashMap<[u32; 2], usize> = HashMap::new();
        for p in &m.plates().plates {
            for k in 0..p.nodes.len() {
                let (a, b) = (p.nodes[k], p.nodes[(k + 1) % p.nodes.len()]);
                *edge_count
                    .entry(if a < b { [a, b] } else { [b, a] })
                    .or_insert(0) += 1;
            }
        }
        assert!(edge_count.values().all(|&n| n == 1 || n == 2));
    }
}
