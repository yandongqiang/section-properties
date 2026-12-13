//! Whole-model **DXF** wireframe export / import (import/export round,
//! 2026-12): nodes as `POINT`, members as `LINE` on `BEAMS` / `TRUSS`
//! layers, plates as `3DFACE` on `PLATES`, and optionally the deformed
//! shape as `LINE` on `DEFORMED`.  ASCII DXF (R12 subset, metres).
//!
//! The section-level DXF writer in `section-properties::io::dxf`
//! draws section outlines; a model wireframe shares nothing but the
//! group-code layout, so this is a separate small writer (documented
//! deviation from "reuse the writer layer": there is no shared layer
//! to reuse without refactoring the section writer).
//!
//! Import reads `LINE` / `POINT` entities back into nodes + members
//! (endpoints merged within a tolerance), skipping the `DEFORMED`
//! layer.  Sections/materials/supports/loads are not in a wireframe
//! DXF: imported members get steel defaults, stated in the report.

use std::collections::HashMap;

use structural_analysis::FrameSection3D;

use crate::edit_model::{EditMember, EditModel, EditNode, MemberId, NodeId};
use crate::mgt::ImportReport;

fn pair(out: &mut String, code: i32, value: &str) {
    out.push_str(&format!("{code:3}\n{value}\n"));
}

fn num(v: f64) -> String {
    format!("{v:.10}")
}

/// Export options.
#[derive(Debug, Clone, Copy, Default)]
pub struct DxfOptions {
    /// Also write the deformed shape (needs `displacements`).
    pub deformed: bool,
    /// Deformed-shape magnification.
    pub deformed_scale: f64,
}

/// Export the model wireframe.  `displacements` is the solver vector
/// (6 per node, model order) used when `options.deformed` is set.
pub fn export_dxf(model: &EditModel, options: DxfOptions, displacements: Option<&[f64]>) -> String {
    let mut out = String::new();
    pair(&mut out, 0, "SECTION");
    pair(&mut out, 2, "HEADER");
    pair(&mut out, 9, "$ACADVER");
    pair(&mut out, 1, "AC1009");
    pair(&mut out, 9, "$INSUNITS");
    pair(&mut out, 70, "6"); // metres
    pair(&mut out, 0, "ENDSEC");

    pair(&mut out, 0, "SECTION");
    pair(&mut out, 2, "TABLES");
    pair(&mut out, 0, "TABLE");
    pair(&mut out, 2, "LAYER");
    let layers = [
        ("NODES", 7),
        ("BEAMS", 5),
        ("TRUSS", 3),
        ("PLATES", 2),
        ("DEFORMED", 1),
    ];
    pair(&mut out, 70, &layers.len().to_string());
    for (name, colour) in layers {
        pair(&mut out, 0, "LAYER");
        pair(&mut out, 2, name);
        pair(&mut out, 70, "0");
        pair(&mut out, 62, &colour.to_string());
        pair(&mut out, 6, "CONTINUOUS");
    }
    pair(&mut out, 0, "ENDTAB");
    pair(&mut out, 0, "ENDSEC");

    pair(&mut out, 0, "SECTION");
    pair(&mut out, 2, "ENTITIES");
    let coord =
        |id: NodeId| -> [f64; 3] { model.node(id).map(|n| [n.x, n.y, n.z]).unwrap_or([0.0; 3]) };
    for n in model.nodes() {
        pair(&mut out, 0, "POINT");
        pair(&mut out, 8, "NODES");
        pair(&mut out, 10, &num(n.x));
        pair(&mut out, 20, &num(n.y));
        pair(&mut out, 30, &num(n.z));
    }
    let line = |out: &mut String, layer: &str, a: [f64; 3], b: [f64; 3]| {
        pair(out, 0, "LINE");
        pair(out, 8, layer);
        pair(out, 10, &num(a[0]));
        pair(out, 20, &num(a[1]));
        pair(out, 30, &num(a[2]));
        pair(out, 11, &num(b[0]));
        pair(out, 21, &num(b[1]));
        pair(out, 31, &num(b[2]));
    };
    for m in model.members() {
        let layer = if m.releases.iter().all(|r| *r) {
            "TRUSS"
        } else {
            "BEAMS"
        };
        line(&mut out, layer, coord(m.node_i), coord(m.node_j));
    }
    for p in &model.plates().plates {
        let pts: Vec<[f64; 3]> = p.nodes.iter().map(|n| coord(NodeId(*n))).collect();
        if pts.len() >= 3 {
            pair(&mut out, 0, "3DFACE");
            pair(&mut out, 8, "PLATES");
            for k in 0..4 {
                let pt = pts[k.min(pts.len() - 1)];
                pair(&mut out, 10 + k as i32, &num(pt[0]));
                pair(&mut out, 20 + k as i32, &num(pt[1]));
                pair(&mut out, 30 + k as i32, &num(pt[2]));
            }
        }
    }
    if options.deformed {
        if let Some(disp) = displacements {
            let scale = if options.deformed_scale == 0.0 {
                1.0
            } else {
                options.deformed_scale
            };
            let index: HashMap<NodeId, usize> = model
                .nodes()
                .iter()
                .enumerate()
                .map(|(i, n)| (n.id, i))
                .collect();
            let moved = |id: NodeId| -> [f64; 3] {
                let c = coord(id);
                let i = index.get(&id).copied().unwrap_or(0);
                [
                    c[0] + scale * disp.get(6 * i).copied().unwrap_or(0.0),
                    c[1] + scale * disp.get(6 * i + 1).copied().unwrap_or(0.0),
                    c[2] + scale * disp.get(6 * i + 2).copied().unwrap_or(0.0),
                ]
            };
            for m in model.members() {
                line(&mut out, "DEFORMED", moved(m.node_i), moved(m.node_j));
            }
        }
    }
    pair(&mut out, 0, "ENDSEC");
    pair(&mut out, 0, "EOF");
    out
}

/// Import a wireframe DXF: `LINE` endpoints (and `POINT`s) become
/// nodes merged within `tol` metres; lines become members with steel
/// default section/material.  `DEFORMED`-layer lines are skipped.
pub fn import_dxf(text: &str, tol: f64) -> Result<(EditModel, ImportReport), String> {
    let tol = if tol > 0.0 { tol } else { 1.0e-6 };
    // Group-code/value pairs.
    let lines: Vec<&str> = text.lines().collect();
    let mut pairs: Vec<(i32, String)> = Vec::new();
    let mut i = 0;
    while i + 1 < lines.len() {
        if let Ok(code) = lines[i].trim().parse::<i32>() {
            pairs.push((code, lines[i + 1].trim().to_string()));
            i += 2;
        } else {
            i += 1;
        }
    }
    let mut report = ImportReport::default();
    let mut nodes: Vec<EditNode> = Vec::new();
    let node_at = |nodes: &mut Vec<EditNode>, p: [f64; 3]| -> NodeId {
        for n in nodes.iter() {
            if (n.x - p[0]).abs() <= tol && (n.y - p[1]).abs() <= tol && (n.z - p[2]).abs() <= tol {
                return n.id;
            }
        }
        let id = NodeId(nodes.len() as u32);
        nodes.push(EditNode {
            id,
            x: p[0],
            y: p[1],
            z: p[2],
        });
        id
    };
    let mut members: Vec<EditMember> = Vec::new();
    let section = FrameSection3D::new(206.0e9, 79.0e9, 1.0e-3, 2.0e-6, 1.0e-6, 3.0e-6)
        .map_err(|e| format!("{e:?}"))?;
    let mut entity = String::new();
    let mut layer = String::new();
    let mut p1 = [0.0f64; 3];
    let mut p2 = [0.0f64; 3];
    let mut have_p2 = false;
    let flush = |entity: &str,
                 layer: &str,
                 p1: [f64; 3],
                 p2: [f64; 3],
                 have_p2: bool,
                 nodes: &mut Vec<EditNode>,
                 members: &mut Vec<EditMember>,
                 report: &mut ImportReport| {
        match entity {
            "POINT" => {
                node_at(nodes, p1);
            }
            "LINE" if have_p2 => {
                if layer.eq_ignore_ascii_case("DEFORMED") {
                    return;
                }
                let a = node_at(nodes, p1);
                let b = node_at(nodes, p2);
                if a == b {
                    report.warnings.push("zero-length LINE skipped".into());
                    return;
                }
                if members
                    .iter()
                    .any(|m| (m.node_i == a && m.node_j == b) || (m.node_i == b && m.node_j == a))
                {
                    report.warnings.push("duplicate LINE skipped".into());
                    return;
                }
                let truss = layer.eq_ignore_ascii_case("TRUSS");
                members.push(EditMember {
                    id: MemberId(members.len() as u32),
                    node_i: a,
                    node_j: b,
                    ref_vec: [0.0, 0.0, 1.0],
                    section,
                    density: 7850.0,
                    releases: if truss { [true; 6] } else { [false; 6] },
                    material: None,
                    section_id: None,
                });
            }
            _ => {}
        }
    };
    for (code, value) in &pairs {
        match *code {
            0 => {
                flush(
                    &entity,
                    &layer,
                    p1,
                    p2,
                    have_p2,
                    &mut nodes,
                    &mut members,
                    &mut report,
                );
                entity = value.to_ascii_uppercase();
                layer = String::new();
                p1 = [0.0; 3];
                p2 = [0.0; 3];
                have_p2 = false;
            }
            8 => layer = value.clone(),
            10 => p1[0] = value.parse().unwrap_or(0.0),
            20 => p1[1] = value.parse().unwrap_or(0.0),
            30 => p1[2] = value.parse().unwrap_or(0.0),
            11 => {
                p2[0] = value.parse().unwrap_or(0.0);
                have_p2 = true;
            }
            21 => p2[1] = value.parse().unwrap_or(0.0),
            31 => p2[2] = value.parse().unwrap_or(0.0),
            _ => {}
        }
    }
    flush(
        &entity,
        &layer,
        p1,
        p2,
        have_p2,
        &mut nodes,
        &mut members,
        &mut report,
    );
    if nodes.is_empty() {
        return Err("no POINT/LINE entities found in DXF".into());
    }
    report.nodes = nodes.len();
    report.members = members.len();
    report.warnings.push(
        "wireframe import: members get steel default section/material; supports/loads not in DXF"
            .into(),
    );
    let model = EditModel::from_parts(
        nodes.clone(),
        members.clone(),
        Vec::new(),
        vec![Default::default()],
        Vec::new(),
        crate::edit_model::LoadCaseId(0),
        Vec::new(),
        Vec::new(),
        Vec::new(),
        1,
        0,
        nodes.len() as u32,
        members.len() as u32,
    );
    Ok((model, report))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::PresetModel;

    #[test]
    fn portal_dxf_round_trip() {
        let model = PresetModel::Portal.build_edit();
        let dxf = export_dxf(&model, DxfOptions::default(), None);
        assert!(dxf.contains("AC1009"));
        assert_eq!(dxf.matches("\nLINE\n").count(), model.n_members());
        assert_eq!(dxf.matches("\nPOINT\n").count(), model.n_nodes());
        let (_back, report) = import_dxf(&dxf, 1e-6).unwrap();
        assert_eq!(report.nodes, model.n_nodes());
        assert_eq!(report.members, model.n_members());
    }

    #[test]
    fn deformed_layer_written_and_skipped_on_import() {
        let model = PresetModel::Portal.build_edit();
        let disp = vec![0.01; 6 * model.n_nodes()];
        let dxf = export_dxf(
            &model,
            DxfOptions {
                deformed: true,
                deformed_scale: 10.0,
            },
            Some(&disp),
        );
        assert!(dxf.contains("DEFORMED"));
        assert_eq!(dxf.matches("\nLINE\n").count(), model.n_members() * 2);
        let (_, report) = import_dxf(&dxf, 1e-6).unwrap();
        assert_eq!(report.members, model.n_members());
        assert_eq!(report.nodes, model.n_nodes());
    }

    #[test]
    fn import_tolerance_merges_endpoints() {
        let dxf = "  0\nSECTION\n  2\nENTITIES\n  0\nLINE\n  8\nBEAMS\n 10\n0.0\n 20\n0.0\n 30\n0.0\n 11\n4.0\n 21\n0.0\n 31\n0.0\n  0\nLINE\n  8\nBEAMS\n 10\n4.0000001\n 20\n0.0\n 30\n0.0\n 11\n4.0\n 21\n0.0\n 31\n3.0\n  0\nENDSEC\n  0\nEOF\n";
        let (m, report) = import_dxf(dxf, 1e-4).unwrap();
        assert_eq!(report.nodes, 3);
        assert_eq!(report.members, 2);
        assert_eq!(m.n_nodes(), 3);
        assert!(import_dxf("  0\nEOF\n", 1e-6).is_err());
    }
}
