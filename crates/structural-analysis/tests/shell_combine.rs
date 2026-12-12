//! Linear combination of shell results (load-case superposition).

use structural_analysis::{
    ShellPointResult, ShellResult, ShellStressResultants, combine_shell_results,
};

fn res(mx: f64, nx: f64) -> ShellResult {
    let r = ShellStressResultants {
        mx,
        nx,
        ..Default::default()
    };
    let p = ShellPointResult::from_resultants(r, 0.2);
    ShellResult {
        nodes: vec![0, 1, 2],
        thickness: 0.2,
        at_centroid: p,
        at_nodes: vec![p; 3],
        ..Default::default()
    }
}

#[test]
fn combination_is_linear_in_resultants_and_recomputes_stresses() {
    let a = vec![res(10.0, 0.0)];
    let b = vec![res(-4.0, 100.0)];
    let c = combine_shell_results(&[(&a, 1.5), (&b, 2.0)]);
    let r = c[0].at_centroid.resultants;
    assert!((r.mx - 7.0).abs() < 1e-12 && (r.nx - 200.0).abs() < 1e-12);
    // σx,top = N/t + 6M/t² recomputed from the combined resultants.
    let sx = 200.0 / 0.2 + 6.0 * 7.0 / 0.04;
    assert!((c[0].at_nodes[2].top.sx - sx).abs() < 1e-9);
    assert!((c[0].at_centroid.top.von_mises - sx.abs()).abs() < 1e-9);
    // Mismatched topology → empty.
    let d = vec![res(1.0, 0.0), res(1.0, 0.0)];
    assert!(combine_shell_results(&[(&a, 1.0), (&d, 1.0)]).is_empty());
}
