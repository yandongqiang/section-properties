use super::*;

fn close(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} vs {b} (tol {tol})");
}

#[test]
fn k_limits_braced_and_unbraced() {
    let coef = Coefficients::default();
    let fixed = coef.alpha_fixed;
    // Fixed–fixed: K = 0.5 braced, 1.0 unbraced.
    close(k_from_alpha(fixed, fixed, true, &coef).0, 0.5, 1e-6);
    close(k_from_alpha(fixed, fixed, false, &coef).0, 1.0, 1e-4);
    // Pinned–pinned braced: K = 1.0.
    close(k_from_alpha(0.0, 0.0, true, &coef).0, 1.0, 1e-6);
    // Fixed–pinned braced: K ≈ 0.699 (tan ρ = ρ, ρ = 4.4934).
    close(
        k_from_alpha(fixed, 0.0, true, &coef).0,
        std::f64::consts::PI / 4.493_409_457_909_064,
        1e-6,
    );
    // Fixed–pinned unbraced: K = 2.0 exactly (sway mode with the
    // pinned end free to rotate, inflection at the fixed end).
    let (k_fp, capped) = k_from_alpha(fixed, 0.0, false, &coef);
    assert!(!capped, "K = {k_fp}");
    close(k_fp, 2.0, 1e-4);
    // Pinned–pinned unbraced: mechanism → capped.
    let (k_pp, capped) = k_from_alpha(0.0, 0.0, false, &coef);
    assert!(capped && k_pp == coef.k_max, "K = {k_pp}");
}

#[test]
fn k_alignment_chart_midpoints() {
    let coef = Coefficients::default();
    // ψ = 1 both ends (Σi_beam = Σi_col = i_column): α = 4 braced.
    // Alignment chart G = 1: K ≈ 0.71 braced.
    let r = k_factor(1.0, 1.0, 1.0, 1.0, 1.0, false, false, true, &coef);
    close(r.psi_a, 1.0, 1e-12);
    close(r.alpha_a, 4.0, 1e-12);
    assert!(r.k > 0.68 && r.k < 0.74, "braced K = {}", r.k);
    // Unbraced: α = 6; chart G = 1: K ≈ 1.31.
    let r = k_factor(1.0, 1.0, 1.0, 1.0, 1.0, false, false, false, &coef);
    close(r.alpha_a, 6.0, 1e-12);
    assert!(r.k > 1.25 && r.k < 1.38, "unbraced K = {}", r.k);
    // Stiffer beams → smaller K (monotone in ψ).
    let k1 = k_factor(0.5, 0.5, 1.0, 1.0, 1.0, false, false, true, &coef).k;
    let k2 = k_factor(2.0, 2.0, 1.0, 1.0, 1.0, false, false, true, &coef).k;
    assert!(k2 < k1, "{k2} !< {k1}");
    // ψ arithmetic: Σi_beam/Σi_col.
    close(psi(3.0, 2.0), 1.5, 1e-12);
    assert!(psi(1.0, 0.0).is_infinite());
}

#[test]
fn provenance_all_partial() {
    let prov = Coefficients::provenance();
    assert_eq!(prov.len(), 8);
    assert!(prov.iter().all(|q| q.status == VerificationStatus::Partial));
}
