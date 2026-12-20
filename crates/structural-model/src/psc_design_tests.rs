//! P9 PSC design: demo bridge end to end, persistence, P8 follow-ups.

use super::*;
use crate::app_state::Project;

fn solved() -> (Project, PscResults) {
    let m = p9_demo_bridge();
    let mut p = Project::empty();
    p.load_model("p9".into(), m);
    p.solve().unwrap();
    let r = run(p.model.as_ref().unwrap(), p.analysis.as_ref().unwrap()).unwrap();
    (p, r)
}

#[test]
fn demo_bridge_design_runs_every_check() {
    let (p, r) = solved();
    let model = p.model.as_ref().unwrap();
    assert!(!r.rows.is_empty());
    for t in 0..=6u8 {
        assert!(
            r.rows.iter().any(|x| x.check.table() == t) || t == 5,
            "table {t} empty; warnings {:?}",
            r.warnings
        );
    }
    for k in [
        PscCheck::Flexure,
        PscCheck::Shear,
        PscCheck::ShearSection,
        PscCheck::CrackNormal,
        PscCheck::CrackNormalLong,
        PscCheck::PrincipalTension,
        PscCheck::Compression,
        PscCheck::PrincipalCompression,
        PscCheck::TendonStress,
        PscCheck::ConstructionCompression,
        PscCheck::ConstructionTension,
        PscCheck::Deflection,
    ] {
        assert!(
            r.rows.iter().any(|x| x.check == k),
            "{k:?} missing; warnings {:?}",
            r.warnings
        );
    }
    // Every element end has a flexure row; ratios finite or flagged.
    let n = model.members().len();
    assert!(
        r.rows
            .iter()
            .filter(|x| x.check == PscCheck::Flexure)
            .count()
            >= 2 * n
    );
    for x in &r.rows {
        assert!(x.demand.is_finite() && x.capacity.is_finite(), "{x:?}");
    }
    // Three spans → three deflection rows with L/600 limits 50, 66.7, 50 mm.
    let d: Vec<&PscRow> = r
        .rows
        .iter()
        .filter(|x| x.check == PscCheck::Deflection)
        .collect();
    assert_eq!(d.len(), 3, "{d:?}");
    assert!((d[1].capacity - 40_000.0 / 600.0).abs() < 1e-6);
    // Tendon stress: σpe ≤ 0.75 fpk at least, reported against 0.65 fpk.
    for x in r.rows.iter().filter(|x| x.check == PscCheck::TendonStress) {
        assert!((x.capacity - 0.65 * 1860.0).abs() < 1e-6, "{x:?}");
        assert!(x.demand > 800.0 && x.demand < 1395.0, "{x:?}");
    }
    let md = r.report_markdown(&model.loads().psc);
    assert!(md.contains("## Flexural strength") && md.contains("| Elem |"));
    let ratios = r.member_ratios();
    assert_eq!(ratios.len(), n);
    eprintln!(
        "rows {} NG {} warnings {:?}",
        r.rows.len(),
        r.n_ng(),
        r.warnings
    );
}

#[test]
fn flexure_row_matches_a_hand_calculation_of_the_same_section() {
    // Recompute the governing sagging flexure capacity of the mid-span
    // element of span 2 with the crate function directly.
    let (p, r) = solved();
    let model = p.model.as_ref().unwrap();
    let data = &model.loads().psc;
    let row = r
        .rows
        .iter()
        .filter(|x| x.check == PscCheck::Flexure && x.tag == "+M")
        .max_by(|a, b| a.demand.total_cmp(&b.demand))
        .unwrap();
    let sec = model
        .section_prop(SectionId(data.design_sections[0].1))
        .unwrap();
    let ds = design_section(&sec.shape, false).unwrap();
    let g = ds.gross();
    // The box: ~2.5 m deep, A of the default 1-cell PSC box.
    assert!((g.h() - 2500.0).abs() < 1e-6);
    assert!(row.capacity > 0.0 && row.demand > 0.0);
    // Without tendons the capacity would be fsd·As·(h0 − x/2) ≈ 330·12000·~2.4 m.
    let rc_only = 330.0 * 12_000.0 * 2.4e3 / 1e6;
    assert!(row.capacity > 2.0 * rc_only, "{row:?}");
}

#[test]
fn psc_data_round_trips_and_old_files_default() {
    let m = p9_demo_bridge();
    let s = serde_json::to_string(&m.loads().psc).unwrap();
    let back: PscDesignData = serde_json::from_str(&s).unwrap();
    assert_eq!(&back, &m.loads().psc);
    let old: crate::loads::LoadsData = serde_json::from_str("{}").unwrap();
    assert!(old.psc.is_default());
    assert_eq!(
        CoeffMirror::default().to_crate(),
        DesignCoefficients::default()
    );
    assert_eq!(
        CoeffMirror::default().fields_mut().len(),
        DesignCoefficients::provenance().len()
    );
    assert_eq!(
        D60Factors::default().clone().fields_mut().len(),
        D60Factors::provenance().len()
    );
    assert_eq!(grade_fcu("C50"), Some(50.0));
    assert_eq!(
        grade_fcu("S355"),
        None.or(Some(355.0)).filter(|v| *v <= 120.0)
    );
}

#[test]
fn d60_generator_is_idempotent() {
    let mut m = p9_demo_bridge();
    let n0 = m.combinations().len();
    generate_d60(&mut m).unwrap();
    assert_eq!(m.combinations().len(), n0);
    let p = &m.loads().psc;
    assert_eq!(
        (p.uls.len(), p.frequent.len(), p.deflection.len()),
        (2, 2, 2)
    );
}

#[test]
fn auto_notional_size_from_the_section() {
    let mut m = p9_demo_bridge();
    let sid = m.loads().psc.design_sections[0].1;
    let ds = design_section(&m.section_prop(SectionId(sid)).unwrap().shape, false).unwrap();
    // Value-section members keep the manual h (400 mm).
    let mem = m.members()[0].clone();
    let (td, from) = m.construction().member_td(&m, &mem).unwrap();
    assert!(td.h_auto && from.is_none() && td.h_mm == 400.0);
    // Give the members the box section: h = 2A/u (inner factor 1.0 / 0.5).
    let ids: Vec<MemberId> = m.members().iter().map(|x| x.id).collect();
    m.assign_properties(&ids, None, Some(SectionId(sid)))
        .unwrap();
    let mem = m.members()[0].clone();
    let (td, from) = m.construction().member_td(&m, &mem).unwrap();
    assert_eq!(from, Some(sid));
    assert!((td.h_mm - ds.notional_thickness(1.0)).abs() < 1e-9);
    m.edit_loads(|l| l.stage.td_materials[0].inner_perimeter_factor = 0.5)
        .unwrap();
    let (td2, _) = m.construction().member_td(&m, &mem).unwrap();
    assert!((td2.h_mm - ds.notional_thickness(0.5)).abs() < 1e-9 && td2.h_mm > td.h_mm);
    // Manual override.
    m.edit_loads(|l| l.stage.td_materials[0].h_auto = false)
        .unwrap();
    assert_eq!(m.construction().member_td(&m, &mem).unwrap().0.h_mm, 400.0);
    // Old files: h_auto absent → off.
    let t: crate::prestress_data::TdMaterial = serde_json::from_str("{\"name\":\"x\"}").unwrap();
    assert!(!t.h_auto && t.inner_perimeter_factor == 1.0);
}

#[test]
fn sigma_pc_with_permanent_loads_changes_sigma_l6() {
    let m = crate::stage::p8_demo_bridge();
    let loss = |m: &EditModel| -> f64 {
        let (_, rows) = m.staged_model().unwrap().unwrap();
        rows.iter().map(|r| r.losses[4]).sum::<f64>() / rows.len() as f64
    };
    let base = loss(&m);
    let mut m2 = m.clone();
    m2.edit_loads(|l| {
        for t in &mut l.stage.tendons.properties {
            t.sigma_pc_permanent = true;
        }
    })
    .unwrap();
    let with = loss(&m2);
    // Tendons sag below the centroid in the spans: the dead load relieves
    // the pre-compression at the tendon level → smaller σl6.
    assert!(with < base, "σl6 base {base} with permanent {with}");
    eprintln!(
        "mean σl6: prestress only {:.2} MPa, + permanent {:.2} MPa",
        base / 1e6,
        with / 1e6
    );
}

/// Debug dump of the demo design (run with `-- --ignored --nocapture`).
#[test]
#[ignore]
fn dump_demo() {
    let (p, r) = solved();
    let an = p.analysis.as_ref().unwrap();
    for c in &an.combinations {
        let mx = c
            .result
            .displacements
            .iter()
            .fold(0.0f64, |a, b| a.max(b.abs()));
        let mn = c.min.as_ref().map_or(0.0, |m| {
            m.displacements.iter().fold(0.0f64, |a, b| a.max(b.abs()))
        });
        eprintln!(
            "combo {} {} maxdisp {mx:.5} min {mn:.5}",
            c.combination.0, c.name
        );
    }
    if let Some(mv) = &an.moving {
        let m = p.model.as_ref().unwrap();
        let ni = m
            .nodes()
            .iter()
            .position(|n| (n.x - 50.0).abs() < 1e-6)
            .unwrap();
        for c in &mv.cases {
            eprintln!(
                "MV {} uy max {:.6} min {:.6} | node50",
                c.name,
                c.max.displacements[6 * ni + 1],
                c.min.displacements[6 * ni + 1]
            );
        }
        let dl = &an.cases[0].result;
        eprintln!("DL case uy {:.6}", dl.displacements[6 * ni + 1]);
        let ix = an.cases[0].result.member_end_forces.len();
        eprintln!("members {ix}");
        let fm = m.to_frame_model().unwrap();
        let mm = &m.members()[0];
        let (a, b) = (m.node(mm.node_i).unwrap(), m.node(mm.node_j).unwrap());
        eprintln!(
            "ref {:?} axes {:?} sec iy {} iz {}",
            mm.ref_vec,
            fm.member(0)
                .unwrap()
                .local_axes((a.x, a.y, a.z), (b.x, b.y, b.z))
                .unwrap(),
            mm.section.iy(),
            mm.section.iz()
        );
        eprintln!(
            "case0 sw {} name {}",
            m.load_cases()[0].self_weight,
            m.load_cases()[0].name
        );
    }
    eprintln!(
        "defl ids {:?}",
        p.model.as_ref().unwrap().loads().psc.deflection
    );
    let mut kinds: Vec<PscCheck> = Vec::new();
    for x in &r.rows {
        if !kinds.contains(&x.check) {
            kinds.push(x.check);
        }
    }
    for k in kinds {
        let rows: Vec<&PscRow> = r.rows.iter().filter(|x| x.check == k).collect();
        let g = rows
            .iter()
            .max_by(|a, b| a.ratio().total_cmp(&b.ratio()))
            .unwrap();
        let ng = rows.iter().filter(|x| !x.ok()).count();
        eprintln!(
            "{:?}: n {} NG {} gov e{} {} {} {} d {:.3} c {:.3} {} | {}",
            k,
            rows.len(),
            ng,
            g.member,
            g.part,
            g.tag,
            g.load,
            g.demand,
            g.capacity,
            g.unit,
            g.detail
        );
    }
    for x in r.rows.iter().filter(|x| x.member == 10 && x.part == "I") {
        eprintln!(
            "  e10 I {:?} {} {} d {:.3} c {:.3} | {}",
            x.check, x.tag, x.load, x.demand, x.capacity, x.detail
        );
    }
}

fn run_model(m: EditModel) -> (Project, PscResults) {
    let mut p = Project::empty();
    p.load_model("p9".into(), m);
    p.solve().unwrap();
    let r = run(p.model.as_ref().unwrap(), p.analysis.as_ref().unwrap()).unwrap();
    (p, r)
}

fn ng_by_check(r: &PscResults) -> Vec<(PscCheck, usize, f64)> {
    let mut out: Vec<(PscCheck, usize, f64)> = Vec::new();
    for x in &r.rows {
        let ratio = if x.capacity > 0.0 {
            x.demand / x.capacity
        } else {
            0.0
        };
        let ng = !x.ok();
        match out.iter_mut().find(|o| o.0 == x.check) {
            Some(o) => {
                o.1 += usize::from(ng);
                o.2 = o.2.max(ratio);
            }
            None => out.push((x.check, usize::from(ng), ratio)),
        }
    }
    out
}

#[test]
fn continuity_tendons_change_the_ng_count() {
    let (_, without) = run_model(p9_demo_bridge_with(false));
    let (_, with) = run_model(p9_demo_bridge_with(true));
    eprintln!(
        "NG without continuity: {} {:?}",
        without.n_ng(),
        ng_by_check(&without)
    );
    eprintln!(
        "NG with continuity:    {} {:?}",
        with.n_ng(),
        ng_by_check(&with)
    );
    // Hogging over the piers is relieved: fewer flexure / top-fibre NGs.
    assert!(
        with.n_ng() < without.n_ng(),
        "{} vs {}",
        with.n_ng(),
        without.n_ng()
    );
}

#[test]
fn shear_positions_follow_clause_5_2_8() {
    let m = p9_demo_bridge();
    let mut d = m.loads().psc.clone();
    let (pos, skip) = shear_positions(&m, &d).unwrap();
    // End supports at 0 / 100 m: 1-1 at h/2 (box depth 2.5 m → 1.25 m),
    // snapped conservatively to the support-side end (5 m elements → the
    // support node itself).
    let ends: Vec<&ShearPosition> = pos.iter().filter(|p| p.kind.starts_with("1-1")).collect();
    assert_eq!(ends.len(), 2, "{pos:?}");
    assert!(
        (ends[0].target - 1.25).abs() < 1e-9 && ends[0].station.abs() < 1e-9,
        "{ends:?}"
    );
    assert!(
        (ends[1].target - 98.75).abs() < 1e-9 && (ends[1].station - 100.0).abs() < 1e-9,
        "{ends:?}"
    );
    // Interior supports (30, 70 m): 2-3 h/2 on both sides.
    assert_eq!(
        pos.iter().filter(|p| p.kind.starts_with("2-3")).count(),
        4,
        "{pos:?}"
    );
    // Nothing lies strictly inside h/2 = 1.25 m except the support nodes,
    // which are the snapped positions themselves.
    assert!(skip.is_empty(), "{skip:?}");
    // A 6 m diaphragm half-width moves the interior positions outwards.
    d.diaphragm_half = 6.0;
    let (pos2, _) = shear_positions(&m, &d).unwrap();
    let dia: Vec<&ShearPosition> = pos2.iter().filter(|p| p.kind.starts_with("2-1")).collect();
    assert_eq!(dia.len(), 4);
    for p in dia {
        // 30 − 6 = 24 → element end at 25; 30 + 6 = 36 → 35.
        assert!((p.station - p.target).abs() <= 1.0 + 1e-9, "{p:?}");
    }
    let (_, skip2) = shear_positions(&m, &d).unwrap();
    // Support nodes (30, 70) are inside the 6 m diaphragm zone → skipped.
    assert!(!skip2.is_empty());
}

#[test]
fn construction_strength_follows_concrete_age() {
    let (_, r) = run_model(p9_demo_bridge());
    let rows: Vec<&PscRow> = r
        .rows
        .iter()
        .filter(|x| x.check == PscCheck::ConstructionCompression)
        .collect();
    assert!(!rows.is_empty());
    assert!(
        rows.iter().all(|x| x.detail.contains("βcc")),
        "{:?}",
        rows[0].detail
    );
    // Fixed ratio when switched off.
    let mut m = p9_demo_bridge();
    m.edit_loads(|l| l.psc.strength_by_age = false).unwrap();
    let (_, r2) = run_model(m);
    assert!(
        r2.rows
            .iter()
            .filter(|x| x.check == PscCheck::ConstructionCompression)
            .all(|x| x.detail.contains("fixed 0.80"))
    );
    // MC90 βcc(7 d), s = 0.25 (N cement): exp(0.25·(1 − √(28/7))) = 0.7788.
    let td = crate::prestress_data::TdMaterial::default();
    assert!((td.mc90().beta_cc(7.0) - (0.25f64 * (1.0 - 2.0)).exp()).abs() < 1e-12);
}

/// P10 follow-up, item 2: §7.2.8 is a reinforcement-ratio requirement.  The
/// row reports required ρ (demand) vs provided ρ = A's/A (capacity, %), so
/// a too-small ρ gives a finite ratio instead of ∞.  The old demo rebar
/// (12 000 mm², ρ = 0.181 %) fails the 7-day CS2 bottom tension at 8 ends;
/// the P9 demo now has 14 000 mm² (ρ = 0.211 %) and passes.
#[test]
fn construction_tension_is_a_reinforcement_ratio_check() {
    let mut m = p9_demo_bridge_with(true);
    m.edit_loads(|l| l.psc.rebar[0].bottom_as = 12_000.0)
        .unwrap();
    let (_, old) = run_model(m);
    let ng: Vec<&PscRow> = old
        .rows
        .iter()
        .filter(|x| x.check == PscCheck::ConstructionTension && !x.ok())
        .collect();
    assert_eq!(ng.len(), 8, "{ng:?}");
    for x in &ng {
        assert_eq!(x.unit, "%");
        assert!((x.demand - 0.2).abs() < 1e-12, "{x:?}");
        assert!(x.capacity > 0.17 && x.capacity < 0.19, "{x:?}");
        assert!(x.ratio().is_finite() && x.ratio() < 1.2, "{x:?}");
        assert!(
            x.tag == "bottom" && x.load.contains("CS2") && x.detail.contains("A's ≥"),
            "{x:?}"
        );
    }
    let (_, now) = run_model(p9_demo_bridge_with(true));
    assert!(
        now.rows
            .iter()
            .filter(|x| x.check == PscCheck::ConstructionTension)
            .all(|x| x.ok())
    );
}

/// P10 follow-up, item 1: with σcon = 0.75fpk and ~14 % losses σpe is
/// already ≈ 0.65fpk, so §7.1.5 fails at every tendon apex — span tendons
/// (14 ends) and, with C1/C2, also the pier tops (+4).  Not a calculation
/// error: the P9 demo now uses σcon = 0.72fpk and passes.
#[test]
fn demo_tendon_stress_follows_the_jacking_stress() {
    let at = |cont: bool, con: f64| {
        let mut m = p9_demo_bridge_with(cont);
        m.edit_loads(|l| l.stage.tendons.properties[0].con_ratio = con)
            .unwrap();
        let (_, r) = run_model(m);
        r.rows
            .iter()
            .filter(|x| x.check == PscCheck::TendonStress && !x.ok())
            .count()
    };
    // F4 station-varying losses: apex sigma_pc is above the mean,
    // so l6 there is larger and fewer apexes fail (14 -> 10).
    assert_eq!(at(false, 0.75), 10);
    assert_eq!(at(true, 0.75), 12);
    assert_eq!(at(true, 0.72), 0);
}

/// P10b, yan 2026-12-09: §7.1.5 σp option — hand calculation.  Simply
/// supported post-tensioned beam b×h = 0.5×1.0 m, L = 20 m, tendon 0.35 m
/// below the centroid; self weight g = 12.5 kN/m acting at tensioning,
/// later q = 20 kN/m.  I = bh³/12 = 0.0416667 m⁴; Mg = gL²/8 = 625 kN·m,
/// Mq = 1000 kN·m; concrete tension at the tendon σ = M·0.35/I: 5.25 and
/// 8.40 MPa.  αEp = 1.95e5/3.45e4 = 5.6522.
/// Literal: σp = 5.6522·(5.25 + 8.40) = 77.152 MPa; excluding the effects
/// at tensioning: σp = 5.6522·8.40 = 47.478 MPa.
#[test]
fn tendon_sigma_p_option_hand_calculation() {
    let i = 0.5 * 1.0f64.powi(3) / 12.0;
    let s = |m: f64| -m * 1e-3 * 0.35 / i; // MPa, compression + (tension −)
    let (sg, sq) = (s(625.0), s(1000.0));
    assert!((sg + 5.25).abs() < 1e-9 && (sq + 8.4).abs() < 1e-9);
    let a = 1.95e5 / 3.45e4;
    let lit = sigma_p_715(a, sg + sq, 0.0);
    let exc = sigma_p_715(a, sg + sq, sg);
    eprintln!("σp literal {lit:.3} MPa, excluding self weight at tensioning {exc:.3} MPa");
    assert!((lit - 77.152).abs() < 1e-3, "{lit}");
    assert!((exc - 47.478).abs() < 1e-3, "{exc}");
    // Compression at the tendon gives no increment.
    assert_eq!(sigma_p_715(a, 3.0, 0.0), 0.0);
    assert_eq!(PscDesignData::default().tendon_sigma_p, 0);
    let old: PscDesignData = serde_json::from_str("{}").unwrap();
    assert_eq!(old.tendon_sigma_p, 0);
}

/// P9 demo under both σp options; every row names the option.  Option 1
/// can also raise σp where the effects at tensioning compressed the
/// concrete at the tendon (hogging self weight over the piers).
#[test]
fn demo_tendon_stress_under_both_sigma_p_options() {
    let at = |opt: u8| {
        let mut m = p9_demo_bridge();
        m.edit_loads(|l| l.psc.tendon_sigma_p = opt).unwrap();
        let (_, r) = run_model(m);
        r.rows
            .into_iter()
            .filter(|x| x.check == PscCheck::TendonStress)
            .collect::<Vec<_>>()
    };
    let (a, b) = (at(0), at(1));
    assert_eq!(a.len(), b.len());
    let stat = |v: &[PscRow]| {
        let max = v.iter().map(|x| x.demand / x.capacity).fold(0.0, f64::max);
        let ng = v.iter().filter(|x| !x.ok()).count();
        (max, ng)
    };
    let mut dmax: f64 = 0.0;
    let mut dmin: f64 = 0.0;
    for (x, y) in a.iter().zip(&b) {
        assert!(x.detail.contains("literal (7.1.5)"), "{}", x.detail);
        assert!(
            y.detail.contains("excl. effects at tensioning"),
            "{}",
            y.detail
        );
        dmax = dmax.max(x.demand - y.demand);
        dmin = dmin.min(x.demand - y.demand);
    }
    let (ra, na) = stat(&a);
    let (rb, nb) = stat(&b);
    eprintln!(
        "P9 demo §7.1.5 tendon stress: {} rows; literal max ratio {ra:.4}, NG {na}; excl. at tensioning max ratio {rb:.4}, NG {nb}; σ change −{dmax:.2} … +{:.2} MPa",
        a.len(),
        -dmin
    );
    assert!(dmax > 0.0);
    // σcon 0.72fpk demo passes; at 0.75fpk compare the NG counts.
    let ng75 = |opt: u8| {
        let mut m = p9_demo_bridge();
        m.edit_loads(|l| {
            l.psc.tendon_sigma_p = opt;
            l.stage.tendons.properties[0].con_ratio = 0.75;
        })
        .unwrap();
        let (_, r) = run_model(m);
        let v: Vec<PscRow> = r
            .rows
            .into_iter()
            .filter(|x| x.check == PscCheck::TendonStress)
            .collect();
        stat(&v)
    };
    let (r0, n0) = ng75(0);
    let (r1, n1) = ng75(1);
    eprintln!(
        "P9 demo σcon 0.75fpk: literal max ratio {r0:.4} NG {n0}; excl. max ratio {r1:.4} NG {n1}"
    );
}

#[test]
fn section_basis_and_shear_flag_persist_and_old_data_defaults() {
    // PSC data saved before the §6.1.5 option: gross section.
    let mut v = serde_json::to_value(&p9_demo_bridge().loads().psc).unwrap();
    assert_eq!(v["section_basis"], 3);
    v.as_object_mut().unwrap().remove("section_basis");
    let old: PscDesignData = serde_json::from_value(v).unwrap();
    assert_eq!(old.section_basis, 0);
    // Project round trip keeps both options (format 5).
    let mut m = p9_demo_bridge();
    m.edit_loads(|l| l.psc.section_basis = 1).unwrap();
    m.set_shear_deformation(false);
    let back = crate::persistence::deserialize_project(
        &crate::persistence::serialize_project(&m).unwrap(),
    )
    .unwrap();
    assert_eq!(back.loads().psc.section_basis, 1);
    assert!(!back.loads().analysis.structure.shear_deformation);
    let mut m2 = p9_demo_bridge();
    m2.set_shear_deformation(true);
    let back2 = crate::persistence::deserialize_project(
        &crate::persistence::serialize_project(&m2).unwrap(),
    )
    .unwrap();
    assert!(back2.loads().analysis.structure.shear_deformation);
}

#[test]
fn torsion_and_eccentric_rows_on_a_cantilever_column() {
    let m = psc_column_demo();
    let mut p = Project::empty();
    p.load_model("col".into(), m);
    p.solve().unwrap();
    let r = run(p.model.as_ref().unwrap(), p.analysis.as_ref().unwrap()).unwrap();
    for k in [
        PscCheck::Torsion,
        PscCheck::TorsionSection,
        PscCheck::ShearTorsion,
        PscCheck::TorsionMinStirrup,
        PscCheck::TorsionMinLong,
        PscCheck::EccentricCompression,
        PscCheck::AxialStability,
        PscCheck::BiaxialEccentric,
    ] {
        assert!(
            r.rows.iter().any(|x| x.check == k),
            "{k:?} missing; rows {:?}",
            r.rows
                .iter()
                .map(|x| (x.check, x.demand, x.capacity))
                .collect::<Vec<_>>()
        );
    }
    // No placeholder torsion row any more; torque demand is 80 kN·m.
    let t = r
        .rows
        .iter()
        .filter(|x| x.check == PscCheck::Torsion)
        .max_by(|x, y| x.demand.total_cmp(&y.demand))
        .unwrap();
    assert!((t.demand - 80.0).abs() < 1.0, "{t:?}");
    assert!(t.capacity > 80.0, "{t:?}");
    // Interaction curve stored with demand points near Nc = 1800 kN.
    assert!(!r.interaction.is_empty());
    assert!(
        r.interaction
            .iter()
            .flat_map(|c| c.demands.iter())
            .any(|(n, _)| (n - 1800.0).abs() < 5.0),
        "{:?}",
        r.interaction
    );
    let md = r.report_markdown(&p.model.as_ref().unwrap().loads().psc);
    assert!(md.contains("N-M interaction curves"), "{md}");
    // Design-table CSV path includes the new rows.
    let table = crate::results_export::psc_design_table(&r);
    assert!(table.rows.iter().any(|row| row[3].contains("Torsion")));
    assert!(table.rows.iter().any(|row| row[3].contains("Eccentric")));
}

#[test]
fn torsion_eccentric_data_defaults_for_old_files() {
    // Old PSC data without the new fields: switches default on,
    // eff_length_factor 1.0, Ast1/Astl 0.
    let d: PscDesignData = serde_json::from_str("{}").unwrap();
    assert!(d.checks.torsion && d.checks.eccentric);
    assert_eq!(d.eff_length_factor, 1.0);
    let r: SectionRebar = serde_json::from_str("{}").unwrap();
    assert_eq!((r.ast1, r.astl), (0.0, 0.0));
    // Coefficient mirror carries the new partial coefficients.
    let c = CoeffMirror::default();
    assert_eq!(c.torsion_conc, 0.35);
    assert_eq!(c.to_crate(), DesignCoefficients::default());
}
