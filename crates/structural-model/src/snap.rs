//! GUI-free snapping for points entered with the mouse (snap & views
//! round, 2026-12).
//!
//! Civil NX: "When nodes or elements are being entered with the mouse, Snap
//! automatically sets the mouse-click point to the closest grid, node or
//! element" — Point Grid Snap, Line Grid Snap, Node Snap, Element Snap
//! (mid-point of a line element) and Snap All; the point grid lies on the
//! UCS x–y plane (GCS X–Y when no UCS is set).  Source: midas Civil
//! *Getting Started* (Preferences Setting › Snap) and the online manual
//! page *View › Grids/Snap › Grids* — status **verified-secondary**.  Line
//! grids are not implemented (no Define Line Grid yet).  The Civil NX
//! default on/off state of each snap is not documented: the defaults below
//! (all on) are a GUI choice, status **partial**, editable and resettable.
//!
//! The viewport projects nodes / element mid-points with its camera and
//! intersects the cursor ray with the work plane; everything here is pure
//! so the rules are unit-tested without a window.  Snapping only decides
//! where a *new* point goes — it never moves an existing node.

use serde::{Deserialize, Serialize};

use crate::dxf_model::UnderlaySnap;
use crate::ucs::Ucs;

pub type Vec2 = [f64; 2];
pub type Vec3 = [f64; 3];

/// Persisted snap settings (GUI settings file, key `"snap"`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SnapPrefs {
    /// Master switch (status bar "SNAP", F9).
    pub enabled: bool,
    /// Node snap.
    pub node: bool,
    /// Element end-point snap (M1 direct modeling): nodes that are a
    /// member end.  Either this or `node` enables node candidates;
    /// with only this on, isolated nodes do not snap.
    pub endpoint: bool,
    /// Work-plane axis snap (M1): a point within half a grid spacing
    /// of a plane axis (u = 0 / v = 0) is pulled onto the axis.
    pub axis: bool,
    /// Element snap: mid-point of a line element.
    pub midpoint: bool,
    /// Point-grid snap on the UCS x–y plane.
    pub grid: bool,
    /// Point-grid spacing along UCS x (m).
    pub grid_dx: f64,
    /// Point-grid spacing along UCS y (m).
    pub grid_dy: f64,
    /// Capture radius for node / mid-point snap (screen points).
    pub aperture_px: f64,
    /// DXF underlay snap (M4a): endpoints / mid-points / intersections
    /// of the reference linework.  Additive settings field — absent in
    /// older files → on (the struct-level serde default).
    pub underlay: bool,
}

impl SnapPrefs {
    /// Default grid spacing (m): the ground grid's 1 m cells, so the drawn
    /// grid and the snap grid coincide out of the box.
    pub const DEFAULT_GRID: f64 = 1.0;
    /// Default capture radius: the same 12 px as click picking.
    pub const DEFAULT_APERTURE: f64 = 12.0;
    /// Status of the defaults for the GUI.
    pub const DEFAULTS_STATUS: &'static str = "partial";

    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }

    /// Clamp out-of-range values from a hand-edited settings file.
    pub fn sanitized(mut self) -> Self {
        let ok = |v: f64| v.is_finite() && (1e-6..=1e6).contains(&v);
        if !ok(self.grid_dx) {
            self.grid_dx = Self::DEFAULT_GRID;
        }
        if !ok(self.grid_dy) {
            self.grid_dy = Self::DEFAULT_GRID;
        }
        if !(self.aperture_px.is_finite() && (2.0..=64.0).contains(&self.aperture_px)) {
            self.aperture_px = Self::DEFAULT_APERTURE;
        }
        self
    }

    /// Any individual snap switched on (and the master switch on)?
    pub fn any_active(&self) -> bool {
        self.enabled
            && (self.node
                || self.endpoint
                || self.axis
                || self.midpoint
                || self.grid
                || self.underlay)
    }
}

impl Default for SnapPrefs {
    fn default() -> Self {
        Self {
            enabled: true,
            node: true,
            endpoint: true,
            axis: true,
            midpoint: true,
            grid: true,
            grid_dx: Self::DEFAULT_GRID,
            grid_dy: Self::DEFAULT_GRID,
            aperture_px: Self::DEFAULT_APERTURE,
            underlay: true,
        }
    }
}

/// What a snapped point snapped to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SnapKind {
    /// An existing node (its ID).
    Node(u32),
    /// The mid-point of a line element (its ID).
    Midpoint(u32),
    /// A point-grid intersection on the work plane.
    Grid,
    /// On a work-plane axis (u = 0 or v = 0).
    Axis,
    /// The free cursor point on the work plane (no snap applied).
    Free,
    /// A DXF underlay point (M4a tracing).
    Underlay(UnderlaySnap),
}

impl SnapKind {
    pub const fn label(self) -> &'static str {
        match self {
            SnapKind::Node(_) => "Node",
            SnapKind::Midpoint(_) => "Mid-point",
            SnapKind::Grid => "Grid",
            SnapKind::Axis => "Axis",
            SnapKind::Free => "Free",
            SnapKind::Underlay(k) => k.label(),
        }
    }
}

/// A resolved point (global, m).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SnapResult {
    pub point: Vec3,
    pub kind: SnapKind,
}

/// A snap candidate projected to the screen.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Candidate {
    pub id: u32,
    pub screen: Vec2,
    pub world: Vec3,
}

/// An underlay snap candidate projected to the screen (M4a).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UnderlayCandidate {
    pub screen: Vec2,
    pub world: Vec3,
    pub kind: UnderlaySnap,
}

/// Round the work-plane point `p` (global) to the nearest point-grid
/// intersection of `ucs` with spacings `dx`, `dy` (grid origin = UCS
/// origin, on the UCS x–y plane).
pub fn round_to_grid(p: Vec3, ucs: &Ucs, dx: f64, dy: f64) -> Vec3 {
    let l = ucs.to_local(p);
    let r = |v: f64, s: f64| {
        if s > 0.0 && s.is_finite() {
            (v / s).round() * s
        } else {
            v
        }
    };
    ucs.to_global([r(l[0], dx), r(l[1], dy), 0.0])
}

/// Intersect the cursor ray `origin + t·dir` with the UCS x–y plane.
/// `None` when the ray is (nearly) parallel to it.
pub fn ray_work_plane(origin: Vec3, dir: Vec3, ucs: &Ucs) -> Option<Vec3> {
    let n = ucs.z_axis();
    let denom = n[0] * dir[0] + n[1] * dir[1] + n[2] * dir[2];
    let len = (dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]).sqrt();
    if !denom.is_finite() || denom.abs() <= 1e-9 * len.max(1e-300) {
        return None;
    }
    let d = [
        ucs.origin[0] - origin[0],
        ucs.origin[1] - origin[1],
        ucs.origin[2] - origin[2],
    ];
    let t = (n[0] * d[0] + n[1] * d[1] + n[2] * d[2]) / denom;
    t.is_finite().then(|| {
        [
            origin[0] + t * dir[0],
            origin[1] + t * dir[1],
            origin[2] + t * dir[2],
        ]
    })
}

fn nearest(cursor: Vec2, cands: &[Candidate], radius: f64) -> Option<Candidate> {
    let mut best: Option<(f64, Candidate)> = None;
    for c in cands {
        let d = (c.screen[0] - cursor[0]).hypot(c.screen[1] - cursor[1]);
        if d <= radius && best.is_none_or(|(bd, _)| d < bd) {
            best = Some((d, *c));
        }
    }
    best.map(|(_, c)| c)
}

fn nearest_underlay(
    cursor: Vec2,
    cands: &[UnderlayCandidate],
    radius: f64,
    midpoints_only: bool,
) -> Option<UnderlayCandidate> {
    let mut best: Option<(f64, UnderlayCandidate)> = None;
    for c in cands {
        if (c.kind == UnderlaySnap::Midpoint) != midpoints_only {
            continue;
        }
        let d = (c.screen[0] - cursor[0]).hypot(c.screen[1] - cursor[1]);
        if d <= radius && best.is_none_or(|(bd, _)| d < bd) {
            best = Some((d, *c));
        }
    }
    best.map(|(_, c)| c)
}

/// Resolve the point under the cursor.
///
/// Priority (when the master switch is on): a **node** within the capture
/// radius, else an element **mid-point** within the radius, else the
/// **grid** point nearest to the work-plane hit, else the free work-plane
/// hit.  With the master switch off only the free hit is used.  `None`
/// when nothing applies (no candidate and the ray misses the work plane).
pub fn resolve(
    cursor: Vec2,
    nodes: &[Candidate],
    midpoints: &[Candidate],
    plane_hit: Option<Vec3>,
    ucs: &Ucs,
    prefs: &SnapPrefs,
) -> Option<SnapResult> {
    resolve_ext(cursor, nodes, midpoints, &[], plane_hit, ucs, prefs)
}

/// [`resolve`] plus DXF underlay candidates (M4a).  Priority: node,
/// then underlay endpoint/intersection, then element mid-point, then
/// underlay mid-point, then grid/axis/free — tracing a drawing beats
/// the grid, but an existing node always wins so chains connect.
pub fn resolve_ext(
    cursor: Vec2,
    nodes: &[Candidate],
    midpoints: &[Candidate],
    underlay: &[UnderlayCandidate],
    plane_hit: Option<Vec3>,
    ucs: &Ucs,
    prefs: &SnapPrefs,
) -> Option<SnapResult> {
    if prefs.enabled {
        if (prefs.node || prefs.endpoint)
            && let Some(c) = nearest(cursor, nodes, prefs.aperture_px)
        {
            return Some(SnapResult {
                point: c.world,
                kind: SnapKind::Node(c.id),
            });
        }
        if prefs.underlay
            && let Some(c) = nearest_underlay(cursor, underlay, prefs.aperture_px, false)
        {
            return Some(SnapResult {
                point: c.world,
                kind: SnapKind::Underlay(c.kind),
            });
        }
        if prefs.midpoint
            && let Some(c) = nearest(cursor, midpoints, prefs.aperture_px)
        {
            return Some(SnapResult {
                point: c.world,
                kind: SnapKind::Midpoint(c.id),
            });
        }
        if prefs.underlay
            && let Some(c) = nearest_underlay(cursor, underlay, prefs.aperture_px, true)
        {
            return Some(SnapResult {
                point: c.world,
                kind: SnapKind::Underlay(c.kind),
            });
        }
        if let Some(p) = plane_hit {
            // Base point: grid-rounded when grid snap is on, else free.
            let (mut point, mut kind) = if prefs.grid {
                (
                    round_to_grid(p, ucs, prefs.grid_dx, prefs.grid_dy),
                    SnapKind::Grid,
                )
            } else {
                (p, SnapKind::Free)
            };
            // Axis snap (M1): within half a grid spacing of a plane
            // axis, pull that local coordinate onto the axis.  Runs
            // with grid snap off too; the tolerance follows the
            // GUI-editable grid spacing.
            if prefs.axis {
                let l = ucs.to_local(p);
                let mut local = ucs.to_local(point);
                let mut hit = false;
                if l[0].abs() <= prefs.grid_dx.abs() * 0.5 && local[0] != 0.0 {
                    local[0] = 0.0;
                    hit = true;
                }
                if l[1].abs() <= prefs.grid_dy.abs() * 0.5 && local[1] != 0.0 {
                    local[1] = 0.0;
                    hit = true;
                }
                // Grid rounding already lands on the axis: still label
                // it Axis so the feedback names what was caught.
                if !hit
                    && ((local[0] == 0.0 && l[0].abs() <= prefs.grid_dx.abs() * 0.5)
                        || (local[1] == 0.0 && l[1].abs() <= prefs.grid_dy.abs() * 0.5))
                    && kind == SnapKind::Grid
                {
                    hit = true;
                }
                if hit {
                    point = ucs.to_global([local[0], local[1], 0.0]);
                    kind = SnapKind::Axis;
                }
            }
            if kind != SnapKind::Free {
                return Some(SnapResult { point, kind });
            }
        }
    }
    plane_hit.map(|p| SnapResult {
        point: p,
        kind: SnapKind::Free,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn c(id: u32, s: Vec2, w: Vec3) -> Candidate {
        Candidate {
            id,
            screen: s,
            world: w,
        }
    }

    #[test]
    fn grid_rounding_in_gcs_and_rotated_ucs() {
        let g = round_to_grid([1.26, -0.74, 0.0], &Ucs::GLOBAL, 0.5, 0.25);
        assert!((g[0] - 1.5).abs() < 1e-12 && (g[1] + 0.75).abs() < 1e-12 && g[2] == 0.0);
        // UCS rotated 90° about Z, origin (10, 0, 5): local x = global Y.
        let u = Ucs::from_origin_angle([10.0, 0.0, 5.0], 90.0).unwrap();
        let p = u.to_global([2.2, 3.9, 0.0]);
        let r = u.to_local(round_to_grid(p, &u, 1.0, 1.0));
        assert!((r[0] - 2.0).abs() < 1e-9 && (r[1] - 4.0).abs() < 1e-9 && r[2].abs() < 1e-9);
    }

    #[test]
    fn ray_hits_work_plane_or_is_parallel() {
        let p = ray_work_plane([1.0, 2.0, 10.0], [0.0, 0.0, -1.0], &Ucs::GLOBAL).unwrap();
        assert_eq!(p, [1.0, 2.0, 0.0]);
        assert!(ray_work_plane([0.0, 0.0, 1.0], [1.0, 0.0, 0.0], &Ucs::GLOBAL).is_none());
    }

    #[test]
    fn priority_node_then_midpoint_then_grid_then_free() {
        let prefs = SnapPrefs::default();
        let nodes = [c(7, [100.0, 100.0], [1.0, 1.0, 0.0])];
        let mids = [c(3, [104.0, 100.0], [1.5, 1.0, 0.0])];
        let hit = Some([1.43, 0.96, 0.0]);
        let u = Ucs::GLOBAL;
        // Mid-point is nearer, but a node inside the radius wins.
        let r = resolve([103.0, 100.0], &nodes, &mids, hit, &u, &prefs).unwrap();
        assert_eq!(r.kind, SnapKind::Node(7));
        // Node + end-point snap off → mid-point.
        let r = resolve(
            [103.0, 100.0],
            &nodes,
            &mids,
            hit,
            &u,
            &SnapPrefs {
                node: false,
                endpoint: false,
                ..prefs
            },
        )
        .unwrap();
        assert_eq!(r.kind, SnapKind::Midpoint(3));
        // Far from both → grid.
        let r = resolve([300.0, 300.0], &nodes, &mids, hit, &u, &prefs).unwrap();
        assert_eq!((r.kind, r.point), (SnapKind::Grid, [1.0, 1.0, 0.0]));
        // Grid off → free; master off → free even on a node.
        let r = resolve(
            [300.0, 300.0],
            &nodes,
            &mids,
            hit,
            &u,
            &SnapPrefs {
                grid: false,
                ..prefs
            },
        )
        .unwrap();
        assert_eq!((r.kind, r.point), (SnapKind::Free, [1.43, 0.96, 0.0]));
        let r = resolve(
            [100.0, 100.0],
            &nodes,
            &mids,
            hit,
            &u,
            &SnapPrefs {
                enabled: false,
                ..prefs
            },
        )
        .unwrap();
        assert_eq!(r.kind, SnapKind::Free);
        // Ray parallel to the work plane, nothing near → none.
        assert!(resolve([300.0, 300.0], &nodes, &mids, None, &u, &prefs).is_none());
        // Radius is respected (13 px > 12 px).
        let r = resolve(
            [113.0, 100.0],
            &nodes,
            &[],
            hit,
            &u,
            &SnapPrefs {
                grid: false,
                ..prefs
            },
        )
        .unwrap();
        assert_eq!(r.kind, SnapKind::Free);
    }

    #[test]
    fn axis_and_endpoint_snap_m1() {
        let u = Ucs::GLOBAL;
        // Near the v axis (x within half spacing), grid off: pulled to x=0.
        let prefs = SnapPrefs {
            grid: false,
            ..SnapPrefs::default()
        };
        let r = resolve([0.0, 0.0], &[], &[], Some([0.3, 2.7, 0.0]), &u, &prefs).unwrap();
        assert_eq!((r.kind, r.point), (SnapKind::Axis, [0.0, 2.7, 0.0]));
        // Axis off: free point unchanged.
        let prefs = SnapPrefs {
            grid: false,
            axis: false,
            ..SnapPrefs::default()
        };
        let r = resolve([0.0, 0.0], &[], &[], Some([0.3, 2.7, 0.0]), &u, &prefs).unwrap();
        assert_eq!(r.kind, SnapKind::Free);
        // Grid on near an axis: labelled Axis, other coord grid-rounded.
        let r = resolve(
            [0.0, 0.0],
            &[],
            &[],
            Some([0.3, 2.7, 0.0]),
            &u,
            &SnapPrefs::default(),
        )
        .unwrap();
        assert_eq!((r.kind, r.point), (SnapKind::Axis, [0.0, 3.0, 0.0]));
        // Endpoint-only still catches node candidates.
        let prefs = SnapPrefs {
            node: false,
            endpoint: true,
            ..SnapPrefs::default()
        };
        let nodes = [c(5, [10.0, 10.0], [1.0, 1.0, 0.0])];
        let r = resolve([11.0, 10.0], &nodes, &[], Some([0.0, 0.0, 0.0]), &u, &prefs).unwrap();
        assert_eq!(r.kind, SnapKind::Node(5));
        // Old settings JSON without the new fields defaults them on.
        let p: SnapPrefs = serde_json::from_str(r#"{"node":false}"#).unwrap();
        assert!(!p.node && p.endpoint && p.axis);
    }

    #[test]
    fn underlay_priority_node_then_endpoint_then_midpoint() {
        let ucs = Ucs::default();
        let prefs = SnapPrefs::default();
        let uc = |x: f64, kind: UnderlaySnap| UnderlayCandidate {
            screen: [x, 0.0],
            world: [x, 0.0, 0.0],
            kind,
        };
        // Node beats a closer underlay endpoint.
        let r = resolve_ext(
            [0.0, 0.0],
            &[c(7, [5.0, 0.0], [5.0, 0.0, 0.0])],
            &[],
            &[uc(1.0, UnderlaySnap::Endpoint)],
            Some([0.0, 0.0, 0.0]),
            &ucs,
            &prefs,
        )
        .unwrap();
        assert_eq!(r.kind, SnapKind::Node(7));
        // Underlay endpoint beats element mid-point and grid.
        let r = resolve_ext(
            [0.0, 0.0],
            &[],
            &[c(3, [2.0, 0.0], [2.0, 0.0, 0.0])],
            &[uc(4.0, UnderlaySnap::Intersection)],
            Some([0.0, 0.0, 0.0]),
            &ucs,
            &prefs,
        )
        .unwrap();
        assert_eq!(r.kind, SnapKind::Underlay(UnderlaySnap::Intersection));
        // Element mid-point beats underlay mid-point; underlay
        // mid-point beats grid.  Toggle off → grid.
        let r = resolve_ext(
            [0.0, 0.0],
            &[],
            &[c(3, [6.0, 0.0], [6.0, 0.0, 0.0])],
            &[uc(1.0, UnderlaySnap::Midpoint)],
            Some([0.0, 0.0, 0.0]),
            &ucs,
            &prefs,
        )
        .unwrap();
        assert_eq!(r.kind, SnapKind::Midpoint(3));
        let r = resolve_ext(
            [0.0, 0.0],
            &[],
            &[],
            &[uc(1.0, UnderlaySnap::Midpoint)],
            Some([0.0, 0.0, 0.0]),
            &ucs,
            &prefs,
        )
        .unwrap();
        assert_eq!(r.kind, SnapKind::Underlay(UnderlaySnap::Midpoint));
        let off = SnapPrefs {
            underlay: false,
            ..prefs
        };
        let r = resolve_ext(
            [0.0, 0.0],
            &[],
            &[],
            &[uc(1.0, UnderlaySnap::Endpoint)],
            Some([0.2, 0.0, 0.0]),
            &ucs,
            &off,
        )
        .unwrap();
        // Falls through to grid/axis (the point lies on the axis).
        assert_eq!(r.kind, SnapKind::Axis);
    }

    #[test]
    fn prefs_sanitize_and_serde_defaults() {
        let p = SnapPrefs {
            grid_dx: -1.0,
            grid_dy: f64::NAN,
            aperture_px: 500.0,
            ..SnapPrefs::default()
        }
        .sanitized();
        assert_eq!(p, SnapPrefs::default());
        let p: SnapPrefs = serde_json::from_str(r#"{"grid":false}"#).unwrap();
        assert!(!p.grid && p.node && p.grid_dx == 1.0);
        assert!(SnapPrefs::default().any_active());
        assert!(
            !SnapPrefs {
                enabled: false,
                ..Default::default()
            }
            .any_active()
        );
    }
}
