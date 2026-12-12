//! Y-up → Z-up conversion of old project files (format versions 1–4).
//!
//! Until format version 4 the application's global vertical was **+Y**
//! (gravity −Y).  From version 5 it is **+Z** (gravity −Z), as in Midas
//! Civil NX.  An old file is converted on load by the proper rotation
//!
//! ```text
//! R: (x, y, z)_old → (x, −z, y)_new        (rotation of +90° about X)
//! ```
//!
//! applied to everything stored in *global* coordinates, so the model looks
//! the same (only "up" is now +Z) and the results are physically identical:
//! displacements and reactions come out rotated by `R`, element forces (in
//! element local axes) are unchanged.
//!
//! Converted: node coordinates; member and elastic-link reference vectors
//! (so the element local axes rotate with the model); nodal loads, supports
//! (DOF masks and prescribed values), settlements, point / general springs
//! of nodes **without** node local axes (with node local axes those act in
//! the node frame, which itself rotates); node local axes; rigid-link DOF
//! sets; global end offsets; nodal masses; trapezoidal loads and plate
//! pressures in a global direction; response-spectrum directions; the
//! planar *Structure Type*; ULF displacement / reaction constraints; P10c
//! closure adjustment forces; the UCS.  Element-local data (member loads,
//! temperatures, tendon profiles, lane eccentricity — defined by `t × up`,
//! which rotates consistently) need no change.

/// Rotate a global vector (or translation / axial-vector triple).
pub const fn rot(v: [f64; 3]) -> [f64; 3] {
    [v[0], -v[2], v[1]]
}

/// Rotate a 6-component global array `[t; r]` (force + moment,
/// displacement + rotation): both triples transform with `R` (proper
/// rotation, so axial vectors transform like polar ones).
pub const fn rot6(v: [f64; 6]) -> [f64; 6] {
    [v[0], -v[2], v[1], v[3], -v[5], v[4]]
}

/// Rotate a 6-component array of optional values (supports, settlements).
pub fn rot6_opt(v: [Option<f64>; 6]) -> [Option<f64>; 6] {
    let neg = |o: Option<f64>| o.map(|x| -x);
    [v[0], neg(v[2]), v[1], v[3], neg(v[5]), v[4]]
}

/// Permute a 6-component array of non-directional magnitudes (diagonal
/// spring stiffness, masses, DOF flags): Y ↔ Z, no sign.
pub fn perm6<T: Copy>(v: [T; 6]) -> [T; 6] {
    [v[0], v[2], v[1], v[3], v[5], v[4]]
}

/// Transform a symmetric 6×6 stiffness `K' = T K Tᵀ`, `T = diag(R, R)`.
pub fn rot66(k: [[f64; 6]; 6]) -> [[f64; 6]; 6] {
    // T as a signed permutation: row i of T has a single entry `s[i]` at
    // column `p[i]`.
    const P: [usize; 6] = [0, 2, 1, 3, 5, 4];
    const S: [f64; 6] = [1.0, -1.0, 1.0, 1.0, -1.0, 1.0];
    let mut o = [[0.0; 6]; 6];
    for i in 0..6 {
        for j in 0..6 {
            o[i][j] = S[i] * S[j] * k[P[i]][P[j]];
        }
    }
    o
}

/// Map a global DOF/component index 0..5 and return `(new index, sign)`.
pub const fn rot_comp(c: usize) -> (usize, f64) {
    match c {
        1 => (2, 1.0),
        2 => (1, -1.0),
        4 => (5, 1.0),
        5 => (4, -1.0),
        c => (c, 1.0),
    }
}

/// Node local-axis angles `[αX, αY, αZ]` (degrees, rotation Rz·Ry·Rx, see
/// [`crate::boundary::NodeAxes::matrix`]) of the rotated frame.
pub fn rot_node_angles(angles_deg: [f64; 3]) -> [f64; 3] {
    let m = crate::boundary::NodeAxes {
        node: 0,
        angles_deg,
    }
    .matrix();
    // Rows of `m` = local axes; rotated axes; columns of r = local axes.
    let a = [rot(m[0]), rot(m[1]), rot(m[2])];
    let r = |i: usize, j: usize| a[j][i];
    // r = Rz(c)·Ry(b)·Rx(a): r20 = −sin b, r21 = cos b sin a, r22 = cos b cos a,
    // r10 = sin c cos b, r00 = cos c cos b.
    let b = (-r(2, 0)).clamp(-1.0, 1.0).asin();
    let (aa, c) = if b.cos().abs() > 1e-9 {
        (r(2, 1).atan2(r(2, 2)), r(1, 0).atan2(r(0, 0)))
    } else {
        // Gimbal lock: put everything into αX.
        ((-r(1, 2)).atan2(r(1, 1)), 0.0)
    };
    let tidy = |x: f64| {
        let d = x.to_degrees();
        let r = d.round();
        if (d - r).abs() < 1e-9 { r + 0.0 } else { d }
    };
    [tidy(aa), tidy(b), tidy(c)]
}

/// Convert a model loaded from a Y-up file (format ≤ 4) to Z-up in place.
pub fn convert_y_up_model(model: &mut crate::edit_model::EditModel) {
    model.rotate_y_up_to_z_up();
}

/// One-line notice shown after an old file was converted.
pub fn notice() -> String {
    nx_i18n::trf!(
        "Converted from the old Y-up coordinate system to Z-up (gravity −Z, as Civil NX); saving writes the new format.",
        "已从旧的 Y 向上坐标系转换为 Z 向上（重力 −Z，与 Civil NX 一致）；保存时将写入新格式。"
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rotation_is_proper_and_consistent() {
        // e_y → e_z, e_z → −e_y.
        assert_eq!(rot([0.0, 1.0, 0.0]), [0.0, 0.0, 1.0]);
        assert_eq!(rot([0.0, 0.0, 1.0]), [0.0, -1.0, 0.0]);
        // Cross product preserved (proper rotation).
        let (a, b) = ([0.3, -1.2, 0.7], [2.0, 0.5, -0.4]);
        let cr = |u: [f64; 3], v: [f64; 3]| {
            [
                u[1] * v[2] - u[2] * v[1],
                u[2] * v[0] - u[0] * v[2],
                u[0] * v[1] - u[1] * v[0],
            ]
        };
        assert_eq!(rot(cr(a, b)), cr(rot(a), rot(b)));
        for c in 0..6 {
            let mut e = [0.0; 6];
            e[c] = 1.0;
            let (n, s) = rot_comp(c);
            assert_eq!(rot6(e)[n], s);
        }
    }

    #[test]
    fn node_angles_round_trip_through_matrices() {
        for ang in [
            [0.0, 0.0, 0.0],
            [30.0, 0.0, 0.0],
            [10.0, 20.0, 30.0],
            [0.0, 0.0, 45.0],
            [-15.0, 60.0, 5.0],
        ] {
            let m = crate::boundary::NodeAxes {
                node: 0,
                angles_deg: ang,
            }
            .matrix();
            let n = crate::boundary::NodeAxes {
                node: 0,
                angles_deg: rot_node_angles(ang),
            }
            .matrix();
            for i in 0..3 {
                let want = rot(m[i]);
                for j in 0..3 {
                    assert!(
                        (n[i][j] - want[j]).abs() < 1e-12,
                        "{ang:?}: {n:?} vs rotated {m:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn general_spring_transform_matches_diagonal_rule() {
        let mut k = [[0.0; 6]; 6];
        for (i, row) in k.iter_mut().enumerate() {
            row[i] = (i + 1) as f64;
        }
        k[1][4] = 7.0;
        k[4][1] = 7.0;
        let o = rot66(k);
        let d: [f64; 6] = std::array::from_fn(|i| o[i][i]);
        assert_eq!(d, perm6([1.0, 2.0, 3.0, 4.0, 5.0, 6.0]));
        // Old (Uy, Ry) coupling → new (Uz, Rz), both signs +.
        assert_eq!(o[2][5], 7.0);
    }
}
