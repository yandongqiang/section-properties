//! GUI-free direct-modeling (M1) geometry: work planes, draw preferences,
//! typed coordinate input and segment readouts.
//!
//! The viewport owns mouse input and rendering; everything that decides
//! *where* a drawn point lands and *what* a typed entry means lives here
//! so it is unit-tested without a window.  Reference behaviour (left-click
//! place, right-click / Enter finish, Esc cancel, snap toggles, work
//! plane) follows the common SAP2000 / Tekla / MIDAS Civil NX drawing
//! convention approved for the M1 round; exact default values are a GUI
//! choice, status **partial**, and every value is GUI-editable with a
//! reset (see [`DrawPrefs`]).

use serde::{Deserialize, Serialize};

use crate::plate::DEFAULT_THICKNESS;
use crate::ucs::Ucs;

/// A point in global coordinates (m).
pub type Vec3 = [f64; 3];

/// The plane mouse drawing happens on.  `offset` (in [`DrawPrefs`]) is
/// the signed distance of the plane from the global origin along its
/// normal: elevation for XY, the Y of an XZ elevation, the X of a YZ
/// elevation (Z-up coordinates throughout).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum WorkPlane {
    /// Horizontal plan plane (normal +Z); offset = elevation.
    #[default]
    Xy,
    /// Vertical plane (normal +Y); offset = Y position.
    Xz,
    /// Vertical plane (normal +X); offset = X position.
    Yz,
}

impl WorkPlane {
    pub const ALL: [WorkPlane; 3] = [WorkPlane::Xy, WorkPlane::Xz, WorkPlane::Yz];

    pub const fn label(self) -> &'static str {
        match self {
            WorkPlane::Xy => "XY (plan)",
            WorkPlane::Xz => "XZ (elevation)",
            WorkPlane::Yz => "YZ (elevation)",
        }
    }

    /// Short axis-pair label (`XY` / `XZ` / `YZ`).
    pub const fn short(self) -> &'static str {
        match self {
            WorkPlane::Xy => "XY",
            WorkPlane::Xz => "XZ",
            WorkPlane::Yz => "YZ",
        }
    }

    /// The work plane as a [`Ucs`] at signed `offset` along its normal,
    /// so the existing snap machinery (grid rounding, ray intersection)
    /// works unchanged.  Local axes: XY → (X, Y), XZ → (X, Z),
    /// YZ → (Y, Z); the local +z (normal) is X×Y / X×Z=−Y / Y×Z=X.
    pub fn ucs(self, offset: f64) -> Ucs {
        match self {
            WorkPlane::Xy => Ucs {
                origin: [0.0, 0.0, offset],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 1.0, 0.0],
            },
            WorkPlane::Xz => Ucs {
                origin: [0.0, offset, 0.0],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 0.0, 1.0],
            },
            WorkPlane::Yz => Ucs {
                origin: [offset, 0.0, 0.0],
                x_axis: [0.0, 1.0, 0.0],
                y_axis: [0.0, 0.0, 1.0],
            },
        }
    }

    /// Global coordinate index of the plane normal (the offset axis).
    pub const fn normal_axis(self) -> usize {
        match self {
            WorkPlane::Xy => 2,
            WorkPlane::Xz => 1,
            WorkPlane::Yz => 0,
        }
    }
}

/// Persisted direct-modeling preferences (GUI settings file, key
/// `"draw"`).  Additive: absent → defaults; written only when different.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct DrawPrefs {
    /// Active work plane.
    pub plane: WorkPlane,
    /// Work-plane offset along its normal (m); elevation for XY.
    pub offset: f64,
    /// Section assigned to newly drawn beams (`None` = model default).
    /// A stale ID (not in the open model) is ignored at draw time.
    pub section_id: Option<u32>,
    /// Material assigned to newly drawn beams / plates (`None` =
    /// model default).  A stale ID is ignored at draw time.
    pub material_id: Option<u32>,
    /// Thickness of newly drawn plates (m).
    pub plate_thickness: f64,
    /// A drawn point this close (m) to an existing node reuses it
    /// instead of creating a duplicate node.
    pub coincident_tol: f64,
    /// Draw the work-plane grid / axes overlay while modeling.
    pub show_plane: bool,
}

impl DrawPrefs {
    pub const DEFAULT_OFFSET: f64 = 0.0;
    pub const DEFAULT_COINCIDENT_TOL: f64 = 1e-6;
    /// Status of the defaults for the GUI.
    pub const DEFAULTS_STATUS: &'static str = "partial";

    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }

    /// Clamp out-of-range values from a hand-edited settings file.
    pub fn sanitized(mut self) -> Self {
        if !self.offset.is_finite() {
            self.offset = Self::DEFAULT_OFFSET;
        }
        if !(self.plate_thickness.is_finite() && (1e-6..=10.0).contains(&self.plate_thickness)) {
            self.plate_thickness = DEFAULT_THICKNESS;
        }
        if !(self.coincident_tol.is_finite() && (0.0..=1.0).contains(&self.coincident_tol)) {
            self.coincident_tol = Self::DEFAULT_COINCIDENT_TOL;
        }
        self
    }

    /// The active work plane as a [`Ucs`].
    pub fn ucs(&self) -> Ucs {
        self.plane.ucs(self.offset)
    }
}

impl Default for DrawPrefs {
    fn default() -> Self {
        Self {
            plane: WorkPlane::Xy,
            offset: Self::DEFAULT_OFFSET,
            section_id: None,
            material_id: None,
            plate_thickness: DEFAULT_THICKNESS,
            coincident_tol: Self::DEFAULT_COINCIDENT_TOL,
            show_plane: true,
        }
    }
}

/// What a typed coordinate entry means (the draw coordinate box).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CoordInput {
    /// `x, y, z` — absolute point (global, display units converted by
    /// the caller before parsing is *not* done: values are metres here).
    Absolute(Vec3),
    /// `@dx, dy, dz` — offset from the previous drawn point.
    Relative(Vec3),
    /// A single number — length from the previous point towards the
    /// current cursor direction (or along plane +u without a cursor).
    Length(f64),
}

/// Parse the draw coordinate box.  Separators: comma, semicolon or
/// whitespace.  Errors are short English messages (the GUI translates
/// the fixed ones; the value echo stays as typed).
pub fn parse_coord_input(text: &str) -> Result<CoordInput, String> {
    let t = text.trim();
    if t.is_empty() {
        return Err("empty coordinate input".into());
    }
    let (relative, body) = match t.strip_prefix('@') {
        Some(rest) => (true, rest.trim()),
        None => (false, t),
    };
    let parts: Vec<&str> = body
        .split(|c: char| c == ',' || c == ';' || c.is_whitespace())
        .filter(|s| !s.is_empty())
        .collect();
    let nums: Result<Vec<f64>, String> = parts
        .iter()
        .map(|s| {
            s.parse::<f64>()
                .ok()
                .filter(|v| v.is_finite())
                .ok_or_else(|| format!("not a number: {s}"))
        })
        .collect();
    let nums = nums?;
    match nums.len() {
        1 if !relative => {
            if nums[0] <= 0.0 {
                Err("length must be positive".into())
            } else {
                Ok(CoordInput::Length(nums[0]))
            }
        }
        3 => {
            let p = [nums[0], nums[1], nums[2]];
            Ok(if relative {
                CoordInput::Relative(p)
            } else {
                CoordInput::Absolute(p)
            })
        }
        _ => Err("enter x, y, z — or @dx, dy, dz — or a length".into()),
    }
}

/// Resolve a typed entry to a global point.  `prev` is the previous
/// drawn point (chain start / last polygon vertex); `cursor` is the
/// current snapped cursor point, used only for the direction of a
/// length entry.  `plane` supplies the fallback direction (+u).
pub fn resolve_coord_input(
    input: CoordInput,
    prev: Option<Vec3>,
    cursor: Option<Vec3>,
    plane: &Ucs,
) -> Result<Vec3, String> {
    match input {
        CoordInput::Absolute(p) => Ok(p),
        CoordInput::Relative(d) => {
            let base = prev.ok_or("no previous point for a relative entry")?;
            Ok([base[0] + d[0], base[1] + d[1], base[2] + d[2]])
        }
        CoordInput::Length(len) => {
            let base = prev.ok_or("no previous point for a length entry")?;
            let dir = cursor
                .map(|c| sub(c, base))
                .filter(|d| length(*d) > 1e-12)
                .map(normalize)
                .unwrap_or(plane.x_axis);
            Ok([
                base[0] + dir[0] * len,
                base[1] + dir[1] * len,
                base[2] + dir[2] * len,
            ])
        }
    }
}

/// Length / angle readout for the rubber-band segment `a → b`:
/// `(length m, angle in the work plane in degrees, delta)`.  The angle
/// is measured from the plane +u axis towards +v, in (−180, 180].
pub fn segment_readout(a: Vec3, b: Vec3, plane: &Ucs) -> (f64, f64, Vec3) {
    let d = sub(b, a);
    let len = length(d);
    let local = plane.dir_to_local(d);
    let angle = local[1].atan2(local[0]).to_degrees();
    (len, angle, d)
}

/// Fan triangulation of a polygon with more than 4 vertices into
/// triangles `(0, i, i+1)` (plate elements hold 3–4 nodes).  A 3- or
/// 4-vertex polygon stays one plate.  Concave polygons are *not*
/// ear-clipped (partial): the fan can cover area outside a concave
/// outline, which the GUI notes.
pub fn plate_pieces(n: usize) -> Vec<Vec<usize>> {
    match n {
        0..=2 => Vec::new(),
        3 | 4 => vec![(0..n).collect()],
        _ => (1..n - 1).map(|i| vec![0, i, i + 1]).collect(),
    }
}

/// Signed area vector magnitude ×2 of a polygon (Newell): near zero for
/// collinear / degenerate outlines.
pub fn polygon_double_area(pts: &[Vec3]) -> f64 {
    let mut n = [0.0; 3];
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        n[0] += (a[1] - b[1]) * (a[2] + b[2]);
        n[1] += (a[2] - b[2]) * (a[0] + b[0]);
        n[2] += (a[0] - b[0]) * (a[1] + b[1]);
    }
    length(n)
}

/// The existing node coincident with `p` within `tol` (nearest wins),
/// from `(id, position)` pairs.
pub fn coincident_node(p: Vec3, nodes: &[(u32, Vec3)], tol: f64) -> Option<u32> {
    let mut best: Option<(f64, u32)> = None;
    for &(id, q) in nodes {
        let d = length(sub(p, q));
        if d <= tol && best.is_none_or(|(bd, _)| d < bd) {
            best = Some((d, id));
        }
    }
    best.map(|(_, id)| id)
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn length(v: Vec3) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

fn normalize(v: Vec3) -> Vec3 {
    let l = length(v);
    if l > 0.0 {
        [v[0] / l, v[1] / l, v[2] / l]
    } else {
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn work_plane_ucs_axes_and_offset() {
        // XY at elevation 3: local (1, 2) → global (1, 2, 3), normal +Z.
        let u = WorkPlane::Xy.ucs(3.0);
        assert_eq!(u.to_global([1.0, 2.0, 0.0]), [1.0, 2.0, 3.0]);
        assert_eq!(u.z_axis(), [0.0, 0.0, 1.0]);
        // XZ at Y=4: local (1, 2) → (1, 4, 2); normal X×Z = −Y.
        let u = WorkPlane::Xz.ucs(4.0);
        assert_eq!(u.to_global([1.0, 2.0, 0.0]), [1.0, 4.0, 2.0]);
        assert_eq!(u.z_axis(), [0.0, -1.0, 0.0]);
        // YZ at X=5: local (1, 2) → (5, 1, 2); normal Y×Z = +X.
        let u = WorkPlane::Yz.ucs(5.0);
        assert_eq!(u.to_global([1.0, 2.0, 0.0]), [5.0, 1.0, 2.0]);
        assert_eq!(u.z_axis(), [1.0, 0.0, 0.0]);
        // Round trip on every plane.
        for plane in WorkPlane::ALL {
            let u = plane.ucs(1.5);
            let p = u.to_global([2.0, -3.0, 0.0]);
            let l = u.to_local(p);
            assert!((l[0] - 2.0).abs() < 1e-12 && (l[1] + 3.0).abs() < 1e-12 && l[2].abs() < 1e-12);
        }
    }

    #[test]
    fn draw_prefs_serde_defaults_and_sanitize() {
        let p: DrawPrefs = serde_json::from_str(r#"{"plane":"Xz","offset":2.5}"#).unwrap();
        assert_eq!(p.plane, WorkPlane::Xz);
        assert_eq!(p.offset, 2.5);
        assert_eq!(p.plate_thickness, DEFAULT_THICKNESS);
        assert!(DrawPrefs::default().is_default());
        let bad = DrawPrefs {
            offset: f64::NAN,
            plate_thickness: -1.0,
            coincident_tol: 5.0,
            ..Default::default()
        }
        .sanitized();
        assert_eq!(bad, DrawPrefs::default());
    }

    #[test]
    fn coord_input_parsing_and_resolution() {
        let plane = WorkPlane::Xy.ucs(0.0);
        assert_eq!(
            parse_coord_input("1, 2, 3").unwrap(),
            CoordInput::Absolute([1.0, 2.0, 3.0])
        );
        assert_eq!(
            parse_coord_input("@1;0;0.5").unwrap(),
            CoordInput::Relative([1.0, 0.0, 0.5])
        );
        assert_eq!(parse_coord_input(" 4.5 ").unwrap(), CoordInput::Length(4.5));
        assert!(parse_coord_input("").is_err());
        assert!(parse_coord_input("1,2").is_err());
        assert!(parse_coord_input("-3").is_err());
        assert!(parse_coord_input("a,b,c").is_err());
        // Relative / length need a previous point.
        assert!(
            resolve_coord_input(CoordInput::Relative([1.0, 0.0, 0.0]), None, None, &plane).is_err()
        );
        let p = resolve_coord_input(
            CoordInput::Relative([1.0, 2.0, 0.0]),
            Some([10.0, 0.0, 3.0]),
            None,
            &plane,
        )
        .unwrap();
        assert_eq!(p, [11.0, 2.0, 3.0]);
        // Length follows the cursor direction (here +Y), else plane +u.
        let p = resolve_coord_input(
            CoordInput::Length(2.0),
            Some([0.0, 0.0, 0.0]),
            Some([0.0, 5.0, 0.0]),
            &plane,
        )
        .unwrap();
        assert_eq!(p, [0.0, 2.0, 0.0]);
        let p = resolve_coord_input(CoordInput::Length(2.0), Some([1.0, 1.0, 0.0]), None, &plane)
            .unwrap();
        assert_eq!(p, [3.0, 1.0, 0.0]);
    }

    #[test]
    fn readout_pieces_area_and_coincidence() {
        let plane = WorkPlane::Xy.ucs(0.0);
        let (len, ang, d) = segment_readout([0.0, 0.0, 0.0], [3.0, 4.0, 0.0], &plane);
        assert!((len - 5.0).abs() < 1e-12);
        assert!((ang - 53.13010235415598).abs() < 1e-9);
        assert_eq!(d, [3.0, 4.0, 0.0]);
        // On XZ the angle is measured from +X towards +Z.
        let (_, ang, _) =
            segment_readout([0.0, 0.0, 0.0], [0.0, 0.0, 2.0], &WorkPlane::Xz.ucs(0.0));
        assert!((ang - 90.0).abs() < 1e-12);
        assert_eq!(plate_pieces(3), vec![vec![0, 1, 2]]);
        assert_eq!(plate_pieces(4), vec![vec![0, 1, 2, 3]]);
        assert_eq!(
            plate_pieces(5),
            vec![vec![0, 1, 2], vec![0, 2, 3], vec![0, 3, 4]]
        );
        assert!(plate_pieces(2).is_empty());
        let square = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [2.0, 2.0, 0.0],
            [0.0, 2.0, 0.0],
        ];
        assert!((polygon_double_area(&square) - 8.0).abs() < 1e-12);
        let line = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]];
        assert!(polygon_double_area(&line) < 1e-12);
        let nodes = [(7, [0.0, 0.0, 0.0]), (9, [1.0, 0.0, 0.0])];
        assert_eq!(
            coincident_node([0.0000005, 0.0, 0.0], &nodes, 1e-6),
            Some(7)
        );
        assert_eq!(coincident_node([0.5, 0.0, 0.0], &nodes, 1e-6), None);
    }
}
