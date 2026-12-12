//! Shared helpers of the Y-up → Z-up conversion evidence (crate-restructure
//! round, Part 1.5).  This file is compiled by **two** builds:
//!
//! * the last Y-up build (`afee0c0`, as `tests/zup_old_dump.rs`), which
//!   builds the demo models in the old Y-up frame, writes them as
//!   format-version-4 project files and dumps their results;
//! * the Z-up build (`tests/zup_conversion.rs`), which opens those old files
//!   (auto-converted on load), re-solves them and compares.
//!
//! The result dump is a list of `key<TAB>kind<TAB>numbers` lines.  `kind`
//! says how the numbers transform under the rotation
//! (x, y, z)_old → (x, −z, y)_new:
//!
//! * `node6` — per-node 6-vectors (displacements, reactions): rotated;
//! * `env_max` / `env_min` — per-node 6-vector envelopes: rotated, and a
//!   component whose sign flips swaps max ↔ −min;
//! * `abs6` — per-node / per-mode 6-vectors of magnitudes (SRSS, effective
//!   mass): permuted, no sign;
//! * `vec3` — plain 3-vectors (camber, shell axes / centroids): rotated;
//! * `inv` — frame-invariant numbers (member end forces in local axes,
//!   frequencies, cable forces, PSC rows, backward residuals …): equal.

#![allow(dead_code)]

use std::fmt::Write as _;

use structural_analysis::frame3d::FrameAnalysisResult3D;
use structural_model::EditModel;
use structural_model::app_state::{AnalysisResult, Project};

pub fn solve(name: &str, m: EditModel) -> Project {
    let mut p = Project::empty();
    p.load_model(name.into(), m);
    p.solve().unwrap();
    p
}

fn nums(v: impl IntoIterator<Item = f64>) -> String {
    let mut s = String::new();
    for x in v {
        write!(s, "{x:?} ").unwrap();
    }
    s
}

/// Every number in a `Debug` string (frame-invariant structures).
pub fn debug_floats(s: &str) -> Vec<f64> {
    let b = s.as_bytes();
    let mut out = Vec::new();
    let mut i = 0;
    while i < b.len() {
        let c = b[i];
        let starts =
            c.is_ascii_digit() || (c == b'-' && i + 1 < b.len() && b[i + 1].is_ascii_digit());
        let prev_ident = i > 0 && (b[i - 1].is_ascii_alphanumeric() || b[i - 1] == b'_');
        if starts && !prev_ident {
            let st = i;
            i += 1;
            while i < b.len()
                && (b[i].is_ascii_digit()
                    || b[i] == b'.'
                    || b[i] == b'e'
                    || ((b[i] == b'-' || b[i] == b'+') && b[i - 1] == b'e'))
            {
                i += 1;
            }
            if let Ok(x) = s[st..i].trim_end_matches('.').parse::<f64>() {
                out.push(x);
            }
        } else {
            i += 1;
        }
    }
    out
}

fn frame(out: &mut String, tag: &str, r: &FrameAnalysisResult3D) {
    writeln!(
        out,
        "{tag}.d\tnode6\t{}",
        nums(r.displacements.iter().copied())
    )
    .unwrap();
    writeln!(out, "{tag}.r\tnode6\t{}", nums(r.reactions.iter().copied())).unwrap();
    writeln!(
        out,
        "{tag}.f\tinv\t{}",
        nums(r.member_end_forces.iter().flatten().copied())
    )
    .unwrap();
    if !r.shell_results.is_empty() {
        // Local axes / centroid are global vectors (rotate); the values are
        // in the element's local axes (invariant).
        let sr = &r.shell_results;
        writeln!(
            out,
            "{tag}.shell_axes\tvec3\t{}",
            nums(
                sr.iter()
                    .flat_map(|e| e.local_axes.iter().flatten().copied())
            )
        )
        .unwrap();
        writeln!(
            out,
            "{tag}.shell_c\tvec3\t{}",
            nums(sr.iter().flat_map(|e| e.centroid))
        )
        .unwrap();
        let vals = sr
            .iter()
            .map(|e| {
                format!(
                    "{} {} {:?} {:?}",
                    e.thickness, e.warpage, e.at_centroid, e.at_nodes
                )
            })
            .collect::<String>();
        writeln!(out, "{tag}.shell\tinv\t{}", nums(debug_floats(&vals))).unwrap();
    }
}

fn envelope(out: &mut String, tag: &str, max: &FrameAnalysisResult3D, min: &FrameAnalysisResult3D) {
    writeln!(
        out,
        "{tag}.dmax\tenv_max\t{}",
        nums(max.displacements.iter().copied())
    )
    .unwrap();
    writeln!(
        out,
        "{tag}.dmin\tenv_min\t{}",
        nums(min.displacements.iter().copied())
    )
    .unwrap();
    writeln!(
        out,
        "{tag}.rmax\tenv_max\t{}",
        nums(max.reactions.iter().copied())
    )
    .unwrap();
    writeln!(
        out,
        "{tag}.rmin\tenv_min\t{}",
        nums(min.reactions.iter().copied())
    )
    .unwrap();
    writeln!(
        out,
        "{tag}.fmax\tinv\t{}",
        nums(max.member_end_forces.iter().flatten().copied())
    )
    .unwrap();
    writeln!(
        out,
        "{tag}.fmin\tinv\t{}",
        nums(min.member_end_forces.iter().flatten().copied())
    )
    .unwrap();
}

/// Result dump of a solved project (plus PSC / backward when `extra`).
pub fn dump(p: &Project, psc: bool, backward: bool) -> String {
    let an: &AnalysisResult = p.analysis.as_ref().unwrap();
    let model = p.model.as_ref().unwrap();
    let mut s = String::new();
    for c in &an.cases {
        frame(&mut s, &format!("case[{}]", c.name), &c.result);
    }
    for c in &an.combinations {
        // Envelope combinations (moving load) store max / min per component.
        match &c.min {
            Some(m) => envelope(&mut s, &format!("combo[{}]", c.name), &c.result, m),
            None => frame(&mut s, &format!("combo[{}]", c.name), &c.result),
        }
    }
    let d = &an.dynamics;
    if let Some(m) = &d.modal {
        writeln!(s, "modal.omega\tinv\t{}", nums(m.omega.iter().copied())).unwrap();
        writeln!(
            s,
            "modal.effm\tabs6\t{}",
            nums(m.effective_mass.iter().flatten().copied())
        )
        .unwrap();
        writeln!(
            s,
            "modal.total\tabs6\t{}",
            nums(m.total_mass.iter().copied())
        )
        .unwrap();
    }
    if let Some(b) = &d.buckling {
        writeln!(s, "buckling\tinv\t{}", nums(b.factors.iter().copied())).unwrap();
    }
    for r in &d.spectrum {
        writeln!(
            s,
            "rs[{}].d\tabs6\t{}",
            r.name,
            nums(r.result.displacements.iter().copied())
        )
        .unwrap();
        writeln!(
            s,
            "rs[{}].r\tabs6\t{}",
            r.name,
            nums(r.result.reactions.iter().copied())
        )
        .unwrap();
        writeln!(
            s,
            "rs[{}].f\tinv\t{}",
            r.name,
            nums(r.result.member_end_forces.iter().flatten().copied())
        )
        .unwrap();
    }
    if let Some(mv) = &an.moving {
        for c in &mv.cases {
            envelope(&mut s, &format!("moving[{}]", c.name), &c.max, &c.min);
            writeln!(
                s,
                "moving[{}].mu\tinv\t{}",
                c.name,
                nums([c.mu, c.l0, c.longitudinal])
            )
            .unwrap();
        }
    }
    if let Some(st) = &an.stages {
        for (n, r) in &st.cs_cases {
            frame(&mut s, &format!("cs[{n}]"), r);
        }
        writeln!(
            s,
            "cs.losses\tinv\t{}",
            nums(debug_floats(&format!("{:?}", st.tendon_losses)))
        )
        .unwrap();
    }
    if let Some(c) = &an.cable {
        for nl in &c.nonlinear {
            frame(&mut s, &format!("cable[{}]", nl.name), &nl.result);
            writeln!(
                s,
                "cable[{}].forces\tinv\t{}",
                nl.name,
                nums(debug_floats(&format!("{:?}", nl.cables)))
            )
            .unwrap();
            writeln!(
                s,
                "cable[{}].iters\tinv\t{}",
                nl.name,
                nums(nl.iterations.iter().map(|&k| k as f64))
            )
            .unwrap();
        }
    }
    if psc {
        let r = structural_model::psc_design::run(model, an).unwrap();
        writeln!(s, "psc.count\tinv\t{} {}", r.rows.len(), r.n_ng()).unwrap();
        writeln!(
            s,
            "psc.rows\tinv\t{}",
            nums(debug_floats(&format!("{:?}", r.rows)))
        )
        .unwrap();
    }
    if backward {
        let out = model.run_backward(&an.cases).unwrap();
        writeln!(
            s,
            "bw.closure\tinv\t{}",
            nums(debug_floats(&format!("{:?}", out.closure)))
        )
        .unwrap();
        writeln!(
            s,
            "bw.factors\tinv\t{}",
            nums(out.factors.iter().map(|f| f.1))
        )
        .unwrap();
        writeln!(
            s,
            "bw.residuals\tinv\t{}",
            nums(debug_floats(&format!("{:?}", out.residuals)))
        )
        .unwrap();
        writeln!(
            s,
            "bw.cables\tinv\t{}",
            nums(debug_floats(&format!("{:?}", out.cables)))
        )
        .unwrap();
        writeln!(
            s,
            "bw.camber\tvec3\t{}",
            nums(out.camber.iter().flat_map(|c| c.2))
        )
        .unwrap();
        frame(&mut s, "bw.final", &out.forward_final);
    }
    s
}

/// One parsed dump line.
pub struct Entry {
    pub key: String,
    pub kind: String,
    pub v: Vec<f64>,
}

pub fn parse(s: &str) -> Vec<Entry> {
    s.lines()
        .filter(|l| !l.is_empty())
        .map(|l| {
            let mut it = l.splitn(3, '\t');
            let key = it.next().unwrap().to_string();
            let kind = it.next().unwrap().to_string();
            let v = it
                .next()
                .unwrap_or("")
                .split_whitespace()
                .map(|x| x.parse().unwrap())
                .collect();
            Entry { key, kind, v }
        })
        .collect()
}
