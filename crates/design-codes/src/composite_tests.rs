use super::*;

/// Demo girder used for every hand check below:
/// top flange 500×24, web 1936×16, bottom flange 800×40 (h_s = 2000),
/// deck b_eff = 3000 × t_c = 250, no haunch.
/// E_s = 206000, f_y = 345; E_c = 34500, f_ck = 32.4, f_cd = 22.4,
/// f_cu,k = 50, f_td = 1.83 (C50-style values).
fn demo() -> CompositeSection {
    CompositeSection {
        top_flange: Plate {
            width: 500.0,
            thickness: 24.0,
        },
        web_height: 1936.0,
        web_thickness: 16.0,
        web_count: 1,
        bottom_flange: Plate {
            width: 800.0,
            thickness: 40.0,
        },
        deck_beff: 3000.0,
        deck_thickness: 250.0,
        haunch_height: 0.0,
        es: 206000.0,
        fy: 345.0,
        ec: 34500.0,
        fck: 32.4,
        fcd: 22.4,
        fcu_k: 50.0,
        ftd: 1.83,
    }
}

fn approx(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} vs {b} (tol {tol})");
}
fn rel(a: f64, b: f64, rtol: f64) {
    assert!((a - b).abs() <= rtol * b.abs(), "{a} vs {b} (rtol {rtol})");
}

#[test]
fn provenance_all_partial_and_defaults_match() {
    let prov = CompositeCoefficients::provenance();
    assert_eq!(prov.len(), 23);
    assert!(prov.iter().all(|p| p.status == VerificationStatus::Partial));
    let d = CompositeCoefficients::default();
    let get = |k: &str| prov.iter().find(|p| p.key == k).unwrap().default;
    assert_eq!(get("creep_phi"), d.creep_phi);
    assert_eq!(get("stud_concrete_coeff"), 0.43);
    assert_eq!(get("stud_steel_coeff"), 0.7);
    assert_eq!(get("shrinkage_strain"), 3.0e-4);
}

#[test]
fn validate_rejects_bad_input() {
    let mut sec = demo();
    assert!(sec.validate().is_ok());
    sec.web_count = 3;
    assert!(sec.validate().is_err());
    sec = demo();
    sec.deck_thickness = 0.0;
    assert!(sec.validate().is_err());
}

#[test]
fn effective_width_candidates() {
    // span 30 m: L/6 = 5000; spacing 3200; b_top + 12 t_c = 500+3000 = 3500;
    // physical 3200 → 3200, spacing governs (first of the tie).
    let sec = demo();
    let coeff = CompositeCoefficients::default();
    let ew = effective_width(
        &sec,
        &EffectiveWidthInput {
            span: 30000.0,
            girder_spacing: 3200.0,
            deck_width: 3200.0,
        },
        &coeff,
    );
    approx(ew.by_span, 5000.0, 1e-9);
    approx(ew.by_deck_thickness, 3500.0, 1e-9);
    approx(ew.beff, 3200.0, 1e-9);
    assert_eq!(ew.governing, EffectiveWidthGoverning::Spacing);
    // Short span 15 m: L/6 = 2500 governs.
    let ew = effective_width(
        &sec,
        &EffectiveWidthInput {
            span: 15000.0,
            girder_spacing: 3200.0,
            deck_width: 3200.0,
        },
        &coeff,
    );
    approx(ew.beff, 2500.0, 1e-9);
    assert_eq!(ew.governing, EffectiveWidthGoverning::Span);
}

#[test]
fn transformed_section_hand_calc() {
    // Steel: A = 800·40 + 1936·16 + 500·24 = 32000 + 30976 + 12000 = 74976.
    // ȳ = (32000·20 + 30976·1008 + 12000·1988)/74976
    //   = 55 719 808/74 976 = 743.17 mm.
    // I = Σ(bh³/12 + A·d²) = 4.7183e10 mm⁴ (parallel-axis hand sum).
    // n0 = 206000/34500 = 5.9710; deck transformed width 3000/5.9710 =
    // 502.43, area 125 607; A_tr = 200 583;
    // ȳ = (55 719 808 + 125 607·2125)/200 583 = 1608.48 mm; I = 1.3749e11.
    // nL = n0·(1 + 2.0·0.8) = 2.6·n0 = 15.5246; deck area 3000·250/15.5246
    // = 48 310; A_tr = 123 286; ȳ = 1284.65 mm; I = 1.0353e11.
    let sec = demo();
    let coeff = CompositeCoefficients::default();
    let set = section_set(&sec, &coeff);

    approx(set.steel.area, 74976.0, 1e-6);
    approx(set.steel.centroid_y, 743.1686, 1e-3);
    rel(set.steel.inertia, 4.718284e10, 1e-5);
    rel(set.steel.w_steel_bottom, 6.348875e7, 1e-5);
    assert!(set.steel.modular_ratio.is_none());
    approx(set.steel.q_deck, 0.0, 1e-9);

    approx(set.short_term.modular_ratio.unwrap(), 5.971014, 1e-5);
    approx(set.short_term.area, 200582.80, 0.05);
    approx(set.short_term.centroid_y, 1608.4842, 1e-3);
    rel(set.short_term.inertia, 1.374874e11, 1e-5);
    rel(set.short_term.q_deck, 6.487790e7, 1e-5);

    approx(set.long_term.modular_ratio.unwrap(), 15.524638, 1e-5);
    approx(set.long_term.area, 123286.31, 0.05);
    approx(set.long_term.centroid_y, 1284.6456, 1e-3);
    rel(set.long_term.inertia, 1.035337e11, 1e-5);

    // NA rises steel → short-term, then drops back as creep sheds deck.
    approx(set.na_migration_steel_to_short, 865.3156, 1e-3);
    approx(set.na_migration_short_to_long, -323.8386, 1e-3);
    assert!(set.long_term.centroid_y > set.steel.centroid_y);
}

#[test]
fn staged_stresses_simply_supported_analytic() {
    // Simply supported L = 30 m, M = wL²/8 → w = 8M/900 (kN/m, M in kN·m):
    // M1 = 800 (w = 7.111), M2 = 1200 (10.667), M3 = 900 (8.0),
    // M4 = 1500 (13.333) kN·m.
    // Stage 1 on steel alone: σ_bot = −800e6/6.3489e7 = −12.60 (tension),
    // σ_top = +800e6/3.7541e7 = +21.31 (compression).  Stage 2 = 1.5×.
    // Stage 3 on long-term (ȳ = 1284.65, I = 1.0353e11, nL = 15.5246):
    // σ_bot = 900e6·(−1284.65)/1.0353e11 = −11.17;
    // deck top = 900e6·(2250−1284.65)/1.0353e11/15.5246 = +0.541.
    // Stage 4 on short-term (ȳ = 1608.48, I = 1.3749e11, n0 = 5.9710):
    // σ_bot = −17.55, deck top = +1.172.
    // Cumulative mechanical: bot −60.22, top +63.76, deck 1.116/1.713.
    let sec = demo();
    let coeff = CompositeCoefficients::default();
    let l2 = 30.0_f64.powi(2);
    let m = |w: f64| w * l2 / 8.0 * 1.0e6; // kN/m → N·mm
    let moments = StageMoments {
        m_steel_erection: m(7.111111),
        m_wet_deck: m(10.666667),
        m_superimposed_dead: m(8.0),
        m_live: m(13.333333),
    };
    let r = staged_stresses(&sec, &moments, &coeff);
    approx(r.stages[0].stresses.steel_bottom, -12.601, 0.01);
    approx(r.stages[0].stresses.steel_top, 21.310, 0.01);
    approx(r.stages[0].stresses.deck_top, 0.0, 1e-12);
    approx(r.stages[1].stresses.steel_bottom, -18.901, 0.01);
    approx(r.stages[2].stresses.steel_bottom, -11.167, 0.01);
    approx(r.stages[2].stresses.deck_top, 0.541, 0.005);
    approx(r.stages[3].stresses.steel_bottom, -17.549, 0.01);
    approx(r.stages[3].stresses.deck_top, 1.172, 0.005);
    approx(r.cumulative_mechanical.steel_bottom, -60.218, 0.02);
    approx(r.cumulative_mechanical.steel_top, 63.765, 0.02);
    approx(r.cumulative_mechanical.deck_bottom, 1.116, 0.005);
    approx(r.cumulative_mechanical.deck_top, 1.713, 0.005);
    // Total = mechanical + shrinkage (deck pulled into tension).
    assert!(r.cumulative_total.deck_top < r.cumulative_mechanical.deck_top);
    assert!(r.cumulative_total.steel_bottom > r.cumulative_mechanical.steel_bottom);
}

#[test]
fn shrinkage_signs_and_magnitude() {
    // ε_sh = 300 µε, E_c,eff = 34500/(1+0.8·2) = 13269 MPa,
    // F = 3e-4·13269·750000 = 2.9856e6 N at deck centroid y = 2125,
    // e = 2125 − 1284.65 = 840.35 mm, M_eq = −2.509e9 N·mm (hogging).
    // Deck restraint stress −ε·E_c,eff = −3.981 MPa, relieved by F/A_tr
    // and hogging bending → deck top −3.928, deck bottom −3.538 (tension).
    // Steel: hogging + axial compression → top +6.881, bottom +55.348.
    let sec = demo();
    let coeff = CompositeCoefficients::default();
    let sh = shrinkage_stresses(&sec, &coeff);
    approx(sh.ec_eff, 13269.23, 0.1);
    rel(sh.restraint_force, 2.9856e6, 1e-4);
    approx(sh.eccentricity, 840.35, 0.05);
    assert!(sh.equivalent_moment < 0.0);
    approx(sh.stresses.deck_top, -3.928, 0.01);
    approx(sh.stresses.deck_bottom, -3.538, 0.01);
    approx(sh.stresses.steel_top, 6.881, 0.01);
    approx(sh.stresses.steel_bottom, 55.348, 0.02);
    // Signs: deck in tension but relieved below the full restraint stress;
    // steel in compression, bottom more than top (hogging).
    assert!(sh.stresses.deck_top < 0.0 && sh.stresses.deck_top > -3.981);
    assert!(sh.stresses.steel_bottom > sh.stresses.steel_top);
    assert!(sh.stresses.steel_top > 0.0);
}

#[test]
fn temperature_gradient_self_equilibrating() {
    // ΔT = +15 °C deck top over steel, linear through deck, α = 1e-5.
    // Hand integration (thermal force/moment over deck, short-term NA
    // 1608.48): steel bottom +2.998, steel top −12.760 (tension),
    // deck bottom −2.137, deck top +2.708 (hot fibre compressed).
    // Full curvature restraint: steel stress uniform −9.675.
    let sec = demo();
    let coeff = CompositeCoefficients::default();
    let free = temperature_stresses(
        &sec,
        &TemperatureGradient {
            delta_t: 15.0,
            curvature_restraint: 0.0,
        },
        &coeff,
    );
    approx(free.stresses.steel_bottom, 2.998, 0.01);
    approx(free.stresses.steel_top, -12.760, 0.01);
    approx(free.stresses.deck_bottom, -2.137, 0.01);
    approx(free.stresses.deck_top, 2.708, 0.01);
    assert!(free.free_curvature > 0.0);
    let restrained = temperature_stresses(
        &sec,
        &TemperatureGradient {
            delta_t: 15.0,
            curvature_restraint: 1.0,
        },
        &coeff,
    );
    approx(restrained.stresses.steel_bottom, -9.675, 0.01);
    approx(restrained.stresses.steel_top, -9.675, 0.01);
    // Reversed gradient flips every sign.
    let cold = temperature_stresses(
        &sec,
        &TemperatureGradient {
            delta_t: -15.0,
            curvature_restraint: 0.0,
        },
        &coeff,
    );
    approx(cold.stresses.deck_top, -2.708, 0.01);
    approx(cold.stresses.steel_top, 12.760, 0.01);
}

#[test]
fn plastic_moment_hand_calc_web_case() {
    // C_c = f_cd·b_eff·t_c = 22.4·3000·250 = 16.80e6 N.
    // Equilibrium: A_above − A_below = −C_c/f_y = −48 696 mm², A_a = 74 976
    // → A_above = 13 140 mm² = top flange 12 000 + web 1140 → NA
    // 1140/16 = 71.26 mm below the top flange, y_NA = 1904.74 mm (web).
    // M about NA: concrete 16.80e6·(2125−1904.74) = 3.700e9;
    // top flange 12000·345·83.26 = 0.345e9; web above ≈ 0.014e9;
    // web below 29 836·345·932.37 = 9.597e9;
    // bottom flange 32000·345·1884.74 = 20.808e9 → M = 34.464e9 N·mm.
    let sec = demo();
    let coeff = CompositeCoefficients::default();
    let p = plastic_moment_full(&sec, &coeff);
    assert_eq!(p.case, PlasticNaCase::InWeb);
    approx(p.na_y, 1904.739, 0.01);
    approx(p.na_depth_from_deck_top, 345.261, 0.01);
    rel(p.concrete_force, 16.80e6, 1e-9);
    rel(p.moment_capacity, 3.446383e10, 1e-5);
    // Equilibrium residual and longitudinal shear = C_c (C_c < f_y·A_a).
    let resid = p.concrete_force + p.steel_compression_force - p.steel_tension_force;
    assert!(resid.abs() < 1.0, "residual {resid}");
    rel(p.longitudinal_shear_force, 16.80e6, 1e-9);
    assert!(p.longitudinal_shear_force < sec.fy * sec.steel_area());
}

#[test]
fn plastic_moment_deck_and_flange_cases() {
    let coeff = CompositeCoefficients::default();
    // Strong deck: b_eff 6000 × 300 → C_c,max = 40.32e6 > f_y·A_a =
    // 345·74976 = 25.867e6 → NA in deck at block depth
    // 25.867e6/(22.4·6000) = 192.46 mm, C_c = f_y·A_a.
    let mut sec = demo();
    sec.deck_beff = 6000.0;
    sec.deck_thickness = 300.0;
    let p = plastic_moment_full(&sec, &coeff);
    assert_eq!(p.case, PlasticNaCase::InDeck);
    approx(p.na_depth_from_deck_top, 192.46, 0.05);
    rel(p.concrete_force, 345.0 * 74976.0, 1e-6);
    rel(p.steel_compression_force, 0.0, 1e-9);
    // Heavy top flange 800×40: A_a = 94 976, A_above = (94976−48696)/2
    // = 23 140 < 32 000 → NA inside the top flange.
    let mut sec = demo();
    sec.top_flange = Plate {
        width: 800.0,
        thickness: 40.0,
    };
    let p = plastic_moment_full(&sec, &coeff);
    assert_eq!(p.case, PlasticNaCase::InTopFlange);
    assert!(p.na_y > sec.steel_depth() - 40.0 && p.na_y < sec.steel_depth());
}

#[test]
fn steel_plastic_and_partial_connection() {
    // Equal-area NA: A_a/2 = 37 488 = bottom flange 32 000 + web 5488
    // → y_NA = 40 + 5488/16 = 383 mm.  Z_pl = 5.2118e7 mm³,
    // M_pl,steel = 345·Z_pl = 1.7981e10 N·mm.
    let sec = demo();
    let coeff = CompositeCoefficients::default();
    let sp = steel_plastic_moment(&sec);
    approx(sp.na_y, 383.0, 0.01);
    rel(sp.plastic_modulus, 5.211838e7, 1e-5);
    rel(sp.moment_capacity, 1.798084e10, 1e-5);

    // η = 0.5 linear: midpoint of 1.7981e10 and 3.4464e10 = 2.6222e10.
    let half = plastic_moment_partial(&sec, 0.5, &coeff);
    rel(half.moment_capacity, 2.622234e10, 1e-5);
    // Monotonic in η, anchored at both ends, clamped outside [0, 1].
    let ms: Vec<f64> = [0.0, 0.25, 0.5, 0.75, 1.0]
        .iter()
        .map(|&eta| plastic_moment_partial(&sec, eta, &coeff).moment_capacity)
        .collect();
    assert!(ms.windows(2).all(|w| w[1] > w[0]));
    rel(ms[0], sp.moment_capacity, 1e-12);
    rel(
        plastic_moment_partial(&sec, 1.5, &coeff).moment_capacity,
        ms[4],
        1e-12,
    );
    rel(
        plastic_moment_partial(&sec, -0.2, &coeff).moment_capacity,
        ms[0],
        1e-12,
    );
}

#[test]
fn hogging_capacity_hand_calc() {
    // Rebar 6000 mm² × 360 = 2.16e6 N at y = 2175.
    // A_below − A_above = T_r/f_y = 6260.9 → A_below = 40 618 mm²
    // = bottom flange 32 000 + web 8618 → y_NA = 40 + 8618/16 = 578.65.
    // Moment about NA (hand sum) = 2.1640e10 N·mm.
    let sec = demo();
    let h = plastic_moment_hogging(
        &sec,
        &HoggingInput {
            rebar_area: 6000.0,
            rebar_fsd: 360.0,
            rebar_y: 2175.0,
        },
    );
    assert!(h.rebar_yields);
    approx(h.na_y, 578.652, 0.01);
    rel(h.moment_capacity, 2.164026e10, 1e-5);
    // Excessive rebar cannot be balanced: capped, flagged.
    let h = plastic_moment_hogging(
        &sec,
        &HoggingInput {
            rebar_area: 200000.0,
            rebar_fsd: 360.0,
            rebar_y: 2175.0,
        },
    );
    assert!(!h.rebar_yields);
    rel(h.rebar_force, sec.fy * sec.steel_area(), 1e-12);
}

#[test]
fn web_shear_and_ltb() {
    // A_w = 1936·16 = 30 976; τ_y = 345/√3 = 199.19 MPa;
    // V_Rd = 199.19·30976 = 6.170e6 N.
    let sec = demo();
    let coeff = CompositeCoefficients::default();
    let v = web_shear_capacity(&sec, &coeff);
    approx(v.web_area, 30976.0, 1e-9);
    approx(v.shear_yield_stress, 199.186, 0.01);
    rel(v.capacity, 6.170e6, 1e-3);

    // L_b = 6 m: I_y = 24·500³/12 + 40·800³/12 + 1936·16³/12 = 1.9573e9;
    // J = (500·24³ + 800·40³ + 1936·16³)/3 = 2.2014e7;
    // C_w = (I_y,top·I_y,bot/(I_y,top+I_y,bot))·1968² = 8.4454e14;
    // M_cr = π/6000·√(E·I_y·G·J + (πE/6000)²·I_y·C_w) = 7.3927e10.
    // λ_LT = √(1.7981e10/7.3927e10) = 0.493; χ_LT ≈ 0.887.
    let ltb = ltb_check(&sec, 6000.0, &coeff);
    rel(ltb.iy, 1.957327e9, 1e-5);
    rel(ltb.torsion_j, 2.201395e7, 1e-5);
    rel(ltb.warping_cw, 8.445436e14, 1e-4);
    rel(ltb.m_cr, 7.39275e10, 1e-4);
    approx(ltb.lambda_lt, 0.493, 0.005);
    approx(ltb.chi_lt, 0.887, 0.005);
    assert!(ltb.moment_capacity < steel_plastic_moment(&sec).moment_capacity);
    // Longer unbraced length → lower M_cr and χ.
    let long = ltb_check(&sec, 20000.0, &coeff);
    assert!(long.m_cr < ltb.m_cr && long.chi_lt < ltb.chi_lt);
    // Very short length → χ capped at 1.
    approx(ltb_check(&sec, 1000.0, &coeff).chi_lt, 1.0, 1e-12);
}

#[test]
fn stud_capacity_hand_calc() {
    // d = 22: A_s = π·22²/4 = 380.13 mm².
    // Concrete: 0.43·380.13·√(34500·32.4) = 0.43·380.13·1057.26 = 172 817 N.
    // Steel (f_u = 400): 0.7·380.13·400 = 106 437 N → steel governs.
    let sec = demo();
    let coeff = CompositeCoefficients::default();
    let stud = StudInput {
        diameter: 22.0,
        fu: 400.0,
    };
    let cap = stud_capacity(&sec, &stud, &coeff);
    approx(cap.area, 380.133, 0.01);
    approx(cap.concrete_mode, 172817.0, 5.0);
    approx(cap.steel_mode, 106437.0, 5.0);
    approx(cap.capacity, 106437.0, 5.0);
    assert_eq!(cap.governing, StudGoverning::SteelShear);
    // Stronger stud steel f_u = 800: steel mode 0.7·380.13·800 = 212 874
    // > 172 817, concrete governs.
    let cap = stud_capacity(
        &sec,
        &StudInput {
            diameter: 22.0,
            fu: 800.0,
        },
        &coeff,
    );
    assert_eq!(cap.governing, StudGoverning::ConcreteCrushing);
    approx(cap.capacity, 172817.0, 5.0);
    // Resistance factor divides the capacity.
    let mut coeff2 = coeff;
    coeff2.stud_resistance_factor = 1.25;
    approx(
        stud_capacity(&sec, &stud, &coeff2).capacity,
        106437.0 / 1.25,
        5.0,
    );
}

#[test]
fn shear_flow_required_studs_and_spacing() {
    // Short-term Q_c = 6.4878e7, I = 1.3749e11 → q(V = 1000 kN)
    // = 1e6·6.4878e7/1.3749e11 = 471.88 N/mm.
    // Full connection over a shear span: V_l = 16.80e6 N,
    // n = 16.80e6/106 437 = 157.84 → 158 studs.
    // Spacing: 3 per row at 200 mm → q_cap = 3·106437/200 = 1596.6 N/mm,
    // ratio 471.88/1596.6 = 0.296; s_max = min(6·250, 800) = 800 mm.
    let sec = demo();
    let coeff = CompositeCoefficients::default();
    let set = section_set(&sec, &coeff);
    let q = shear_flow(&set.short_term, 1.0e6);
    approx(q, 471.883, 0.05);
    approx(shear_flow(&set.steel, 1.0e6), 0.0, 1e-12);

    let p = plastic_moment_full(&sec, &coeff);
    let cap = stud_capacity(
        &sec,
        &StudInput {
            diameter: 22.0,
            fu: 400.0,
        },
        &coeff,
    );
    let req = required_studs(p.longitudinal_shear_force, cap.capacity);
    approx(req.exact, 157.84, 0.05);
    assert_eq!(req.count, 158);
    approx(
        degree_of_connection(req.count as f64, cap.capacity, p.longitudinal_shear_force),
        158.0 / 157.84,
        0.01,
    );

    let chk = stud_spacing_check(&sec, q, 3, 200.0, cap.capacity, &coeff);
    approx(chk.q_capacity, 1596.6, 0.5);
    approx(chk.ratio, 0.296, 0.005);
    approx(chk.max_spacing, 800.0, 1e-9);
    assert!(chk.spacing_ok);
    assert!(!stud_spacing_check(&sec, q, 3, 900.0, cap.capacity, &coeff).spacing_ok);
}

#[test]
fn deck_longitudinal_shear_and_fatigue() {
    // q = 471.88 N/mm over 2 planes → 235.94 N/mm per plane.
    // Capacity: f_td·t_c = 1.83·250 = 457.5 plus transverse rebar
    // 0.5 mm²/mm × 360 = 180 → 637.5 N/mm; ratio = 0.370.
    let sec = demo();
    let coeff = CompositeCoefficients::default();
    let chk = deck_longitudinal_shear(
        &sec,
        &DeckShearInput {
            q_demand: 471.883,
            shear_planes: 2.0,
            transverse_reinf_per_length: 0.5,
            reinf_fsd: 360.0,
        },
        &coeff,
    );
    approx(chk.v_demand_per_plane, 235.94, 0.05);
    approx(chk.v_capacity_per_plane, 637.5, 1e-9);
    approx(chk.ratio, 0.370, 0.005);

    // Fatigue: Δσ = 60 vs category 80 → 0.75; at N = 16e6,
    // allowable = 80·(2/16)^(1/3) = 40 → ratio 1.5.
    approx(fatigue_check(60.0, None, &coeff).ratio, 0.75, 1e-12);
    let f = fatigue_check(60.0, Some(16.0e6), &coeff);
    approx(f.allowable, 40.0, 1e-9);
    approx(f.ratio, 1.5, 1e-9);
    // Stud stress range: Δq·s/(n·A_s) = 200·200/(3·380.13) = 35.07 MPa.
    approx(
        stud_stress_range(
            200.0,
            200.0,
            3,
            &StudInput {
                diameter: 22.0,
                fu: 400.0,
            },
        ),
        35.075,
        0.01,
    );
}

#[test]
fn box_girder_variant_sanity() {
    // Two webs: steel area grows by one web (30 976), Bredt J dwarfs the
    // open-section J, web shear area doubles.
    let coeff = CompositeCoefficients::default();
    let mut sec = demo();
    sec.web_count = 2;
    assert!(sec.validate().is_ok());
    approx(sec.steel_area(), 74976.0 + 30976.0, 1e-9);
    approx(
        web_shear_capacity(&sec, &coeff).web_area,
        2.0 * 30976.0,
        1e-9,
    );
    let ltb_box = ltb_check(&sec, 6000.0, &coeff);
    let ltb_i = ltb_check(&demo(), 6000.0, &coeff);
    assert!(ltb_box.torsion_j > 10.0 * ltb_i.torsion_j);
    assert!(ltb_box.m_cr > ltb_i.m_cr);
    // Haunch enters the elastic section (area up, NA up) but not ULS.
    let mut sec_h = demo();
    sec_h.haunch_height = 100.0;
    let set_h = section_set(&sec_h, &coeff);
    let set = section_set(&demo(), &coeff);
    assert!(set_h.short_term.area > set.short_term.area);
    assert!(set_h.short_term.centroid_y > set.short_term.centroid_y);
    rel(
        plastic_moment_full(&sec_h, &coeff).concrete_force,
        plastic_moment_full(&demo(), &coeff).concrete_force,
        1e-9,
    );
}
