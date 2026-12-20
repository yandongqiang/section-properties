//! GUI-free selection helpers (interaction & selection round, 2026-12):
//! ID-list parsing (`1,3,5-9`), screen-space polygon / rectangle tests,
//! ray–triangle intersection for picking plate faces, coordinate / 3-point
//! planes, and model filters (by ID, material, section, group, plate
//! thickness, plane).
//!
//! Everything here is pure: the viewport projects positions with its
//! camera and feeds the 2-D / ray data in, so the rules are unit-tested
//! without a window.  The selection *state* itself lives in the GUI crate
//! (`viewport_poc::selection`).

use crate::edit_model::{EditModel, MemberId, NodeId};
use crate::properties::{MaterialId, SectionId};

pub type Vec2 = [f64; 2];
pub type Vec3 = [f64; 3];

// ── ID lists ──────────────────────────────────────────────────────────

/// Why an ID list could not be parsed.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum IdListError {
    /// A token that is neither a number nor a range (`a-b`, `a to b`,
    /// `a-bbyc` / `a to b by c` steps).
    BadToken(String),
    /// A range step of zero.
    ZeroStep(String),
    /// More than [`MAX_IDS`] IDs (guards against `1-4000000000`).
    TooMany,
}

/// Upper bound on the number of IDs one list may expand to.
pub const MAX_IDS: usize = 1_000_000;

impl IdListError {
    /// Bilingual message (ZH / EN by the current UI language).
    pub fn message(&self) -> String {
        match self {
            IdListError::BadToken(t) => {
                nx_i18n::trf!("'{t}' is not a number or range", "“{t}” 不是数字或范围")
            }
            IdListError::ZeroStep(t) => {
                nx_i18n::trf!("'{t}': step must be positive", "“{t}”：步长必须为正")
            }
            IdListError::TooMany => nx_i18n::trf!(
                "too many IDs (max {MAX_IDS})",
                "编号过多（最多 {MAX_IDS} 个）"
            ),
        }
    }
}

/// Parse a Civil NX style ID list: numbers and ranges separated by commas,
/// semicolons or blanks — `1,3,5-9`, `10to20`, `1-9by2` / `1 to 9 by 2`.
/// Returns the IDs sorted ascending and deduplicated.  An empty or blank
/// string yields an empty list.
pub fn parse_id_list(text: &str) -> Result<Vec<u32>, IdListError> {
    let mut out: Vec<u32> = Vec::new();
    // Join "a to b" / "a by c" written with blanks into one token first.
    let norm = text
        .to_ascii_lowercase()
        .replace(" to ", "to")
        .replace(" by ", "by")
        .replace(" - ", "-");
    for tok in norm
        .split(|c: char| c == ',' || c == ';' || c.is_whitespace())
        .filter(|s| !s.is_empty())
    {
        let bad = || IdListError::BadToken(tok.to_string());
        let (range, step) = match tok.split_once("by") {
            Some((r, s)) => (r, Some(s.trim().parse::<u32>().map_err(|_| bad())?)),
            None => (tok, None),
        };
        if step == Some(0) {
            return Err(IdListError::ZeroStep(tok.to_string()));
        }
        let ends = range.split_once("to").or_else(|| range.split_once('-'));
        match ends {
            Some((a, b)) => {
                let a: u32 = a.trim().parse().map_err(|_| bad())?;
                let b: u32 = b.trim().parse().map_err(|_| bad())?;
                let (lo, hi) = (a.min(b), a.max(b));
                let s = step.unwrap_or(1) as usize;
                let n = ((hi - lo) as usize) / s + 1;
                if out.len() + n > MAX_IDS {
                    return Err(IdListError::TooMany);
                }
                out.extend((lo..=hi).step_by(s));
            }
            None => {
                if step.is_some() {
                    return Err(bad());
                }
                out.push(range.trim().parse().map_err(|_| bad())?);
                if out.len() > MAX_IDS {
                    return Err(IdListError::TooMany);
                }
            }
        }
    }
    out.sort_unstable();
    out.dedup();
    Ok(out)
}

/// Compact a sorted ID list back to text (`1,3,5-9`).
pub fn format_id_list(ids: &[u32]) -> String {
    let mut v = ids.to_vec();
    v.sort_unstable();
    v.dedup();
    let mut parts = Vec::new();
    let mut i = 0;
    while i < v.len() {
        let mut j = i;
        while j + 1 < v.len() && v[j + 1] == v[j] + 1 {
            j += 1;
        }
        parts.push(if j > i + 1 {
            format!("{}-{}", v[i], v[j])
        } else if j == i + 1 {
            format!("{},{}", v[i], v[j])
        } else {
            v[i].to_string()
        });
        i = j + 1;
    }
    parts.join(",")
}

// ── Region rules ──────────────────────────────────────────────────────

/// How an element is matched against a screen region (box / polygon).
///
/// [`Window`](Self::Window) (default): an element is selected when **all**
/// its projected nodes are inside the region (members: both ends; plates:
/// all corners).  [`Crossing`](Self::Crossing): Civil NX's right-to-left
/// box — elements completely inside **or intersecting the border** are
/// selected (snap & views round; see [`segment_hits_region`] /
/// [`polygon_hits_region`]).  [`matches`](Self::matches) is the corner-only
/// fallback used when a corner cannot be projected.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RegionRule {
    #[default]
    Window,
    Crossing,
}

impl RegionRule {
    /// Does an element whose projected corners are `inside` (one flag per
    /// corner; `None` = corner not projectable, e.g. behind the camera) match?
    pub fn matches(self, inside: impl IntoIterator<Item = Option<bool>>) -> bool {
        let mut any = false;
        let mut all = true;
        let mut n = 0;
        for f in inside {
            n += 1;
            match f {
                Some(true) => any = true,
                _ => all = false,
            }
        }
        n > 0
            && match self {
                RegionRule::Window => all,
                RegionRule::Crossing => any,
            }
    }
}

/// Is `p` inside the closed polygon `poly` (even–odd rule; boundary points
/// count as inside within `1e-9`)?  Fewer than 3 vertices never contain.
pub fn point_in_polygon(p: Vec2, poly: &[Vec2]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (a, b) = (poly[i], poly[j]);
        if point_segment_dist(p, a, b) <= 1e-9 {
            return true;
        }
        if (a[1] > p[1]) != (b[1] > p[1]) {
            let x = a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]);
            if p[0] < x {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

/// Distance from `p` to the segment `a–b` (2-D).
pub fn point_segment_dist(p: Vec2, a: Vec2, b: Vec2) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 {
        (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let (cx, cy) = (a[0] + t * dx, a[1] + t * dy);
    (p[0] - cx).hypot(p[1] - cy)
}

/// Do the closed 2-D segments `a–b` and `c–d` intersect (touching counts)?
pub fn segments_intersect(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> bool {
    fn orient(p: Vec2, q: Vec2, r: Vec2) -> f64 {
        (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    }
    fn on_seg(p: Vec2, q: Vec2, r: Vec2) -> bool {
        r[0] >= p[0].min(q[0]) - 1e-12
            && r[0] <= p[0].max(q[0]) + 1e-12
            && r[1] >= p[1].min(q[1]) - 1e-12
            && r[1] <= p[1].max(q[1]) + 1e-12
    }
    let (d1, d2, d3, d4) = (
        orient(c, d, a),
        orient(c, d, b),
        orient(a, b, c),
        orient(a, b, d),
    );
    if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0))
        && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0))
    {
        return true;
    }
    (d1 == 0.0 && on_seg(c, d, a))
        || (d2 == 0.0 && on_seg(c, d, b))
        || (d3 == 0.0 && on_seg(a, b, c))
        || (d4 == 0.0 && on_seg(a, b, d))
}

/// The closed outline of a screen region as a vertex loop: a rectangle
/// `[min, max]` or a polygon.
fn region_loop(rect: Option<(Vec2, Vec2)>, poly: &[Vec2]) -> Vec<Vec2> {
    match rect {
        Some((lo, hi)) => vec![lo, [hi[0], lo[1]], hi, [lo[0], hi[1]]],
        None => poly.to_vec(),
    }
}

/// Crossing rule for a member: is the projected segment `a–b` inside the
/// region (rectangle `rect` or polygon `poly`) or does it cross its border?
/// `inside` tests a point against the region.
pub fn segment_hits_region(
    a: Vec2,
    b: Vec2,
    rect: Option<(Vec2, Vec2)>,
    poly: &[Vec2],
    inside: impl Fn(Vec2) -> bool,
) -> bool {
    if inside(a) || inside(b) {
        return true;
    }
    let lp = region_loop(rect, poly);
    let n = lp.len();
    (0..n).any(|i| segments_intersect(a, b, lp[i], lp[(i + 1) % n]))
}

/// Crossing rule for a plate: does the projected outline `corners` lie
/// inside the region, cross its border, or contain the region (a small box
/// drawn inside one plate selects it)?
pub fn polygon_hits_region(
    corners: &[Vec2],
    rect: Option<(Vec2, Vec2)>,
    poly: &[Vec2],
    inside: impl Fn(Vec2) -> bool,
) -> bool {
    if corners.iter().any(|&c| inside(c)) {
        return true;
    }
    let lp = region_loop(rect, poly);
    let (n, m) = (corners.len(), lp.len());
    for i in 0..n {
        let (a, b) = (corners[i], corners[(i + 1) % n]);
        if (0..m).any(|j| segments_intersect(a, b, lp[j], lp[(j + 1) % m])) {
            return true;
        }
    }
    // Region entirely inside the plate outline.
    lp.first().is_some_and(|&p| point_in_polygon(p, corners))
}

/// Axis-aligned bounds of a polygon `(min, max)`; `None` when empty.
pub fn polygon_bounds(poly: &[Vec2]) -> Option<(Vec2, Vec2)> {
    let first = *poly.first()?;
    Some(poly.iter().fold((first, first), |(lo, hi), p| {
        (
            [lo[0].min(p[0]), lo[1].min(p[1])],
            [hi[0].max(p[0]), hi[1].max(p[1])],
        )
    }))
}

// ── Ray picking ───────────────────────────────────────────────────────

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn norm(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}

/// Möller–Trumbore ray–triangle intersection (two-sided).  Returns the ray
/// parameter `t ≥ 0` of the hit (`origin + t·dir`), or `None`.
pub fn ray_triangle(origin: Vec3, dir: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Option<f64> {
    let e1 = sub(b, a);
    let e2 = sub(c, a);
    let pv = cross(dir, e2);
    let det = dot(e1, pv);
    let scale = norm(e1) * norm(e2) * norm(dir);
    if !det.is_finite() || det.abs() <= 1e-14 * scale.max(1e-300) {
        return None;
    }
    let inv = 1.0 / det;
    let tv = sub(origin, a);
    let u = dot(tv, pv) * inv;
    const EPS: f64 = 1e-9;
    if !(-EPS..=1.0 + EPS).contains(&u) {
        return None;
    }
    let qv = cross(tv, e1);
    let v = dot(dir, qv) * inv;
    if v < -EPS || u + v > 1.0 + EPS {
        return None;
    }
    let t = dot(e2, qv) * inv;
    (t >= 0.0).then_some(t)
}

/// Ray against a 3- or 4-node plate (quad split along 0–2).  Returns the
/// nearest `t`.
pub fn ray_plate(origin: Vec3, dir: Vec3, corners: &[Vec3]) -> Option<f64> {
    match corners.len() {
        3 => ray_triangle(origin, dir, corners[0], corners[1], corners[2]),
        4 => {
            let t1 = ray_triangle(origin, dir, corners[0], corners[1], corners[2]);
            let t2 = ray_triangle(origin, dir, corners[0], corners[2], corners[3]);
            match (t1, t2) {
                (Some(a), Some(b)) => Some(a.min(b)),
                (a, b) => a.or(b),
            }
        }
        _ => None,
    }
}

// ── Planes ────────────────────────────────────────────────────────────

/// A coordinate plane of the global system (Z up).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CoordPlane {
    /// Horizontal plane `z = offset` (plan).
    #[default]
    XY,
    /// Vertical plane `y = offset` (elevation).
    XZ,
    /// Vertical plane `x = offset`.
    YZ,
}

impl CoordPlane {
    pub const ALL: [CoordPlane; 3] = [CoordPlane::XY, CoordPlane::XZ, CoordPlane::YZ];
    pub const fn label(self) -> &'static str {
        match self {
            CoordPlane::XY => "XY plane (Z = offset)",
            CoordPlane::XZ => "XZ plane (Y = offset)",
            CoordPlane::YZ => "YZ plane (X = offset)",
        }
    }
    /// Unit normal.
    pub const fn normal(self) -> Vec3 {
        match self {
            CoordPlane::XY => [0.0, 0.0, 1.0],
            CoordPlane::XZ => [0.0, 1.0, 0.0],
            CoordPlane::YZ => [1.0, 0.0, 0.0],
        }
    }
}

/// A plane `n·x = d` with unit normal `n`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Plane {
    pub normal: Vec3,
    pub d: f64,
}

/// Why a plane could not be built from three points.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PlaneError {
    /// The three points are (nearly) collinear or coincident.
    Collinear,
}

impl Plane {
    /// Coordinate plane at `offset` along its normal.
    pub fn coord(p: CoordPlane, offset: f64) -> Self {
        Plane {
            normal: p.normal(),
            d: offset,
        }
    }

    /// Plane through three points.
    pub fn through(a: Vec3, b: Vec3, c: Vec3) -> Result<Self, PlaneError> {
        let n = cross(sub(b, a), sub(c, a));
        let ln = norm(n);
        let scale = norm(sub(b, a)).max(norm(sub(c, a))).max(1e-300);
        if !ln.is_finite() || ln <= 1e-10 * scale * scale {
            return Err(PlaneError::Collinear);
        }
        let n = [n[0] / ln, n[1] / ln, n[2] / ln];
        Ok(Plane {
            normal: n,
            d: dot(n, a),
        })
    }

    /// Unsigned distance from `p`.
    pub fn distance(&self, p: Vec3) -> f64 {
        (dot(self.normal, p) - self.d).abs()
    }

    /// Is `p` on the plane within `tol`?
    pub fn contains(&self, p: Vec3, tol: f64) -> bool {
        self.distance(p) <= tol.max(0.0)
    }
}

// ── Model filters ─────────────────────────────────────────────────────

/// IDs matched in a model, per entity kind (sorted ascending).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Matched {
    pub nodes: Vec<NodeId>,
    pub members: Vec<MemberId>,
    pub plates: Vec<u32>,
}

impl Matched {
    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty() && self.members.is_empty() && self.plates.is_empty()
    }
    pub fn len(&self) -> usize {
        self.nodes.len() + self.members.len() + self.plates.len()
    }
}

/// Result of an ID filter: matched IDs plus IDs not present in the model.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct ByIdResult {
    pub matched: Matched,
    pub missing_nodes: Vec<u32>,
    pub missing_members: Vec<u32>,
    pub missing_plates: Vec<u32>,
}

/// Select by explicit ID lists (any list may be empty).
pub fn by_ids(model: &EditModel, nodes: &[u32], members: &[u32], plates: &[u32]) -> ByIdResult {
    let mut r = ByIdResult::default();
    let node_ids: std::collections::HashSet<u32> = model.nodes().iter().map(|n| n.id.0).collect();
    let member_ids: std::collections::HashSet<u32> =
        model.members().iter().map(|e| e.id.0).collect();
    for &n in nodes {
        if node_ids.contains(&n) {
            r.matched.nodes.push(NodeId(n));
        } else {
            r.missing_nodes.push(n);
        }
    }
    for &m in members {
        if member_ids.contains(&m) {
            r.matched.members.push(MemberId(m));
        } else {
            r.missing_members.push(m);
        }
    }
    let plate_ids: std::collections::HashSet<u32> =
        model.plates().plates.iter().map(|p| p.id).collect();
    for &p in plates {
        if plate_ids.contains(&p) {
            r.matched.plates.push(p);
        } else {
            r.missing_plates.push(p);
        }
    }
    r
}

/// What a property filter matches on.
#[derive(Debug, Clone, PartialEq)]
pub enum PropertyFilter {
    /// Members with this material and plates with this material
    /// (`None` = elements without an assigned material).
    Material(Option<MaterialId>),
    /// Members using this section.
    Section(SectionId),
    /// Members listed in this structure group.
    StructureGroup(String),
    /// Nodes listed in this boundary group.
    BoundaryGroup(String),
    /// Plates with this thickness (within `tol`, metres).
    PlateThickness { thickness: f64, tol: f64 },
}

/// Select by a property filter.
pub fn by_property(model: &EditModel, f: &PropertyFilter) -> Matched {
    let mut m = Matched::default();
    match f {
        PropertyFilter::Material(mat) => {
            m.members = model
                .members()
                .iter()
                .filter(|e| e.material == *mat)
                .map(|e| e.id)
                .collect();
            m.plates = model
                .plates()
                .plates
                .iter()
                .filter(|p| p.material == mat.map(|x| x.0))
                .map(|p| p.id)
                .collect();
        }
        PropertyFilter::Section(s) => {
            m.members = model
                .members()
                .iter()
                .filter(|e| e.section_id == Some(*s))
                .map(|e| e.id)
                .collect();
        }
        PropertyFilter::StructureGroup(name) => {
            if let Some(g) = model
                .construction()
                .structure_groups
                .iter()
                .find(|g| &g.name == name)
            {
                m.members = g
                    .ids
                    .iter()
                    .map(|&i| MemberId(i))
                    .filter(|&i| model.member(i).is_some())
                    .collect();
            }
        }
        PropertyFilter::BoundaryGroup(name) => {
            if let Some(g) = model
                .construction()
                .boundary_groups
                .iter()
                .find(|g| &g.name == name)
            {
                m.nodes = g
                    .ids
                    .iter()
                    .map(|&i| NodeId(i))
                    .filter(|&i| model.node(i).is_some())
                    .collect();
            }
        }
        PropertyFilter::PlateThickness { thickness, tol } => {
            m.plates = model
                .plates()
                .plates
                .iter()
                .filter(|p| (p.thickness - thickness).abs() <= tol.max(0.0))
                .map(|p| p.id)
                .collect();
        }
    }
    m.nodes.sort_unstable();
    m.members.sort_unstable();
    m.plates.sort_unstable();
    m
}

/// Distinct plate thicknesses in the model (ascending, merged within 1e-9 m).
pub fn plate_thicknesses(model: &EditModel) -> Vec<f64> {
    let mut v: Vec<f64> = model.plates().plates.iter().map(|p| p.thickness).collect();
    v.sort_by(|a, b| a.total_cmp(b));
    v.dedup_by(|a, b| (*a - *b).abs() <= 1e-9);
    v
}

/// Everything lying on `plane` within `tol`: nodes on it, members whose
/// both ends are on it, plates whose all corners are on it.
pub fn on_plane(model: &EditModel, plane: &Plane, tol: f64) -> Matched {
    let mut m = Matched::default();
    let on_set: std::collections::HashSet<u32> = model
        .nodes()
        .iter()
        .filter(|n| plane.contains([n.x, n.y, n.z], tol))
        .map(|n| n.id.0)
        .collect();
    let on = |id: u32| on_set.contains(&id);
    m.nodes = on_set.iter().map(|&i| NodeId(i)).collect();
    m.members = model
        .members()
        .iter()
        .filter(|e| on(e.node_i.0) && on(e.node_j.0))
        .map(|e| e.id)
        .collect();
    m.plates = model
        .plates()
        .plates
        .iter()
        .filter(|p| !p.nodes.is_empty() && p.nodes.iter().all(|&n| on(n)))
        .map(|p| p.id)
        .collect();
    m.nodes.sort_unstable();
    m.members.sort_unstable();
    m.plates.sort_unstable();
    m
}

// ── Rule selector (MODELING M3) ───────────────────────────────────────

/// Default angle (degrees from vertical / horizontal) within which a
/// member counts as a column / beam.  A GUI default (editable,
/// resettable), not a code value.
pub const DEFAULT_ORIENTATION_TOL_DEG: f64 = 10.0;

/// Member orientation class for the rule selector.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MemberOrientation {
    /// Near-vertical (within the angle tolerance of ±Z).
    #[default]
    Column,
    /// Near-horizontal (within the angle tolerance of the XY plane).
    Beam,
    /// Neither column nor beam (diagonal / brace).
    Diagonal,
}

impl MemberOrientation {
    pub const ALL: [MemberOrientation; 3] = [
        MemberOrientation::Column,
        MemberOrientation::Beam,
        MemberOrientation::Diagonal,
    ];
    pub const fn label(self) -> &'static str {
        match self {
            MemberOrientation::Column => "Columns (near-vertical)",
            MemberOrientation::Beam => "Beams (near-horizontal)",
            MemberOrientation::Diagonal => "Diagonals (neither)",
        }
    }
    /// Classify a member direction (`dz` = vertical component,
    /// `len` = length) under an angle tolerance in degrees.
    pub fn classify(dz: f64, len: f64, tol_deg: f64) -> MemberOrientation {
        if len <= 0.0 {
            return MemberOrientation::Diagonal;
        }
        let sin_tol = tol_deg.to_radians().sin();
        let vertical = (dz.abs() / len) >= (1.0 - sin_tol * sin_tol).sqrt();
        let horizontal = (dz.abs() / len) <= sin_tol;
        if vertical {
            MemberOrientation::Column
        } else if horizontal {
            MemberOrientation::Beam
        } else {
            MemberOrientation::Diagonal
        }
    }
}

/// Rule-selector criteria (MODELING M3): enabled criteria combine
/// with AND.  Storey / grid criteria match nodes, members and plates;
/// orientation / length criteria match members only (nodes and plates
/// drop out when either is enabled).  The result is a plain selection
/// set feeding Batch Modify and the M2 edit operations.
#[derive(Debug, Clone, PartialEq)]
pub struct RuleFilter {
    /// Storey id (assignment incl. manual overrides).
    pub storey: Option<u32>,
    /// Grid-line id (entities on the line within `tol`).
    pub grid: Option<u32>,
    pub orientation: Option<MemberOrientation>,
    /// Member length range (m), either end open.
    pub min_length: Option<f64>,
    pub max_length: Option<f64>,
    /// Grid-capture tolerance (m).
    pub tol: f64,
    /// Column / beam angle tolerance (degrees, 0 ≤ tol < 45).
    pub orientation_tol_deg: f64,
}

impl Default for RuleFilter {
    fn default() -> Self {
        RuleFilter {
            storey: None,
            grid: None,
            orientation: None,
            min_length: None,
            max_length: None,
            tol: crate::storey::DEFAULT_DRIVE_TOL,
            orientation_tol_deg: DEFAULT_ORIENTATION_TOL_DEG,
        }
    }
}

impl RuleFilter {
    pub fn any_enabled(&self) -> bool {
        self.storey.is_some()
            || self.grid.is_some()
            || self.orientation.is_some()
            || self.min_length.is_some()
            || self.max_length.is_some()
    }
}

/// Select by rule (storey / grid line / orientation / length range).
pub fn by_rule(model: &EditModel, f: &RuleFilter) -> Result<Matched, String> {
    use nx_i18n::trf;
    if !f.any_enabled() {
        return Err(trf!(
            "enable at least one rule (storey / grid / orientation / length)",
            "请至少启用一条规则（楼层/轴线/朝向/长度）"
        ));
    }
    if !(f.tol.is_finite() && (0.0..=10.0).contains(&f.tol)) {
        return Err(trf!(
            "rule tolerance must be within 0–10 m",
            "规则容差必须在 0–10 m 内"
        ));
    }
    if !(f.orientation_tol_deg.is_finite() && (0.0..45.0).contains(&f.orientation_tol_deg)) {
        return Err(trf!(
            "orientation angle tolerance must be within 0–45 degrees",
            "朝向角度容差必须在 0–45° 内"
        ));
    }
    for (v, name) in [(f.min_length, "min"), (f.max_length, "max")] {
        if let Some(v) = v
            && !(v.is_finite() && v >= 0.0)
        {
            return Err(trf!(
                "{name} length must be finite and non-negative",
                "{name} 长度必须为有限非负值"
            ));
        }
    }
    if let (Some(lo), Some(hi)) = (f.min_length, f.max_length)
        && lo > hi
    {
        return Err(trf!(
            "min length must not exceed max length",
            "最小长度不能大于最大长度"
        ));
    }
    let data = &model.loads().storey;
    if let Some(sid) = f.storey
        && data.storey(sid).is_none()
    {
        return Err(trf!("storey {sid} does not exist", "楼层 {sid} 不存在"));
    }
    let grid_nodes: Option<std::collections::HashSet<u32>> = match f.grid {
        Some(gid) => {
            let g = data
                .grids
                .iter()
                .find(|g| g.id == gid)
                .ok_or_else(|| trf!("grid line {gid} does not exist", "轴线 {gid} 不存在"))?;
            Some(
                crate::storey::nodes_on_grid(model, g, f.tol)
                    .into_iter()
                    .collect(),
            )
        }
        None => None,
    };
    let member_only = f.orientation.is_some() || f.min_length.is_some() || f.max_length.is_some();
    let mut m = Matched::default();
    if !member_only {
        for n in model.nodes() {
            if let Some(sid) = f.storey
                && data.node_storey_of(model, n.id.0) != Some(sid)
            {
                continue;
            }
            if let Some(set) = &grid_nodes
                && !set.contains(&n.id.0)
            {
                continue;
            }
            m.nodes.push(n.id);
        }
        for p in &model.plates().plates {
            if let Some(sid) = f.storey
                && data.plate_storey_of(model, p.id) != Some(sid)
            {
                continue;
            }
            if let Some(set) = &grid_nodes
                && !p.nodes.iter().all(|n| set.contains(n))
            {
                continue;
            }
            m.plates.push(p.id);
        }
    }
    for e in model.members() {
        if let Some(sid) = f.storey
            && data.member_storey_of(model, e.id.0) != Some(sid)
        {
            continue;
        }
        if let Some(set) = &grid_nodes
            && !(set.contains(&e.node_i.0) && set.contains(&e.node_j.0))
        {
            continue;
        }
        let (Some(a), Some(b)) = (model.node(e.node_i), model.node(e.node_j)) else {
            continue;
        };
        let len = (b.x - a.x).hypot(b.y - a.y).hypot(b.z - a.z);
        if let Some(want) = f.orientation
            && MemberOrientation::classify(b.z - a.z, len, f.orientation_tol_deg) != want
        {
            continue;
        }
        if f.min_length.is_some_and(|lo| len < lo) || f.max_length.is_some_and(|hi| len > hi) {
            continue;
        }
        m.members.push(e.id);
    }
    m.nodes.sort_unstable();
    m.members.sort_unstable();
    m.plates.sort_unstable();
    Ok(m)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn id_list_basic_and_ranges() {
        assert_eq!(parse_id_list("1,3,5-9").unwrap(), vec![1, 3, 5, 6, 7, 8, 9]);
        assert_eq!(parse_id_list("  ").unwrap(), Vec::<u32>::new());
        assert_eq!(parse_id_list("9-5; 7 2").unwrap(), vec![2, 5, 6, 7, 8, 9]);
        assert_eq!(parse_id_list("10to12").unwrap(), vec![10, 11, 12]);
        assert_eq!(parse_id_list("10 to 12").unwrap(), vec![10, 11, 12]);
        assert_eq!(parse_id_list("1-9by2").unwrap(), vec![1, 3, 5, 7, 9]);
        assert_eq!(parse_id_list("1 to 9 by 4").unwrap(), vec![1, 5, 9]);
        assert_eq!(parse_id_list("3,3,1-3").unwrap(), vec![1, 2, 3]);
        assert_eq!(parse_id_list("4 - 6").unwrap(), vec![4, 5, 6]);
    }

    #[test]
    fn id_list_errors() {
        assert!(matches!(parse_id_list("a"), Err(IdListError::BadToken(_))));
        assert!(matches!(
            parse_id_list("1-x"),
            Err(IdListError::BadToken(_))
        ));
        assert!(matches!(parse_id_list("-3"), Err(IdListError::BadToken(_))));
        assert!(matches!(
            parse_id_list("1-9by0"),
            Err(IdListError::ZeroStep(_))
        ));
        assert!(matches!(
            parse_id_list("5by2"),
            Err(IdListError::BadToken(_))
        ));
        assert_eq!(parse_id_list("1-4000000000"), Err(IdListError::TooMany));
    }

    #[test]
    fn id_list_format_round_trip() {
        for s in ["1,3,5-9", "2", "1,2", "1-3,7,9-12", ""] {
            let ids = parse_id_list(s).unwrap();
            assert_eq!(format_id_list(&ids), s);
        }
    }

    #[test]
    fn polygon_containment() {
        let sq = [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]];
        assert!(point_in_polygon([5.0, 5.0], &sq));
        assert!(point_in_polygon([0.0, 5.0], &sq)); // edge
        assert!(point_in_polygon([10.0, 10.0], &sq)); // vertex
        assert!(!point_in_polygon([10.1, 5.0], &sq));
        // Concave "U": the notch is outside.
        let u = [
            [0.0, 0.0],
            [9.0, 0.0],
            [9.0, 9.0],
            [6.0, 9.0],
            [6.0, 3.0],
            [3.0, 3.0],
            [3.0, 9.0],
            [0.0, 9.0],
        ];
        assert!(!point_in_polygon([4.5, 6.0], &u));
        assert!(point_in_polygon([1.5, 6.0], &u));
        assert!(point_in_polygon([4.5, 1.5], &u));
        // Degenerate.
        assert!(!point_in_polygon([0.0, 0.0], &sq[..2]));
        assert_eq!(polygon_bounds(&u), Some(([0.0, 0.0], [9.0, 9.0])));
    }

    #[test]
    fn region_rules() {
        assert!(RegionRule::Window.matches([Some(true), Some(true), Some(true)]));
        assert!(!RegionRule::Window.matches([Some(true), Some(false), Some(true)]));
        assert!(!RegionRule::Window.matches([Some(true), None]));
        assert!(RegionRule::Crossing.matches([Some(false), Some(true)]));
        assert!(!RegionRule::Crossing.matches([Some(false), None]));
        assert!(!RegionRule::Window.matches(std::iter::empty()));
    }

    #[test]
    fn ray_triangle_hits_and_misses() {
        let (a, b, c) = ([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
        let t = ray_triangle([0.2, 0.2, 5.0], [0.0, 0.0, -1.0], a, b, c).unwrap();
        assert!((t - 5.0).abs() < 1e-12);
        // Back side (two-sided).
        let t = ray_triangle([0.2, 0.2, -2.0], [0.0, 0.0, 1.0], a, b, c).unwrap();
        assert!((t - 2.0).abs() < 1e-12);
        // Outside the triangle.
        assert!(ray_triangle([0.8, 0.8, 5.0], [0.0, 0.0, -1.0], a, b, c).is_none());
        // Behind the origin.
        assert!(ray_triangle([0.2, 0.2, 5.0], [0.0, 0.0, 1.0], a, b, c).is_none());
        // Parallel.
        assert!(ray_triangle([0.2, 0.2, 5.0], [1.0, 0.0, 0.0], a, b, c).is_none());
        // Quad: point in the second triangle, nearest of two stacked plates.
        let q = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [2.0, 2.0, 0.0],
            [0.0, 2.0, 0.0],
        ];
        let t = ray_plate([0.3, 1.8, 3.0], [0.0, 0.0, -1.0], &q).unwrap();
        assert!((t - 3.0).abs() < 1e-12);
        assert!(ray_plate([2.5, 1.0, 3.0], [0.0, 0.0, -1.0], &q).is_none());
        assert!(ray_plate([0.0, 0.0, 0.0], [0.0, 0.0, -1.0], &q[..2]).is_none());
    }

    #[test]
    fn planes() {
        let p = Plane::coord(CoordPlane::XY, 3.0);
        assert!(p.contains([5.0, -2.0, 3.0005], 1e-3));
        assert!(!p.contains([5.0, -2.0, 3.01], 1e-3));
        let p = Plane::through([0.0, 0.0, 0.0], [1.0, 0.0, 1.0], [0.0, 1.0, 0.0]).unwrap();
        assert!(p.distance([2.0, 5.0, 2.0]) < 1e-12);
        assert!((p.distance([0.0, 0.0, 1.0]) - 1.0 / 2f64.sqrt()).abs() < 1e-12);
        assert_eq!(
            Plane::through([0.0; 3], [1.0, 1.0, 1.0], [2.0, 2.0, 2.0]),
            Err(PlaneError::Collinear)
        );
        assert_eq!(
            Plane::through([0.0; 3], [0.0; 3], [1.0, 0.0, 0.0]),
            Err(PlaneError::Collinear)
        );
    }

    fn model_with_plates() -> EditModel {
        let mut m = EditModel::new();
        // 2×1 plates in the XY plane at z = 0, plus a column up to z = 3.
        let mut ids = Vec::new();
        for (x, y) in [
            (0.0, 0.0),
            (1.0, 0.0),
            (2.0, 0.0),
            (0.0, 1.0),
            (1.0, 1.0),
            (2.0, 1.0),
        ] {
            ids.push(m.add_node(x, y, 0.0).unwrap());
        }
        let top = m.add_node(0.0, 0.0, 3.0).unwrap();
        let beam = m.add_member(ids[0], ids[1]).unwrap();
        let col = m.add_member(ids[0], top).unwrap();
        let p1 = m.add_plate(&[ids[0], ids[1], ids[4], ids[3]]).unwrap();
        let p2 = m.add_plate(&[ids[1], ids[2], ids[5], ids[4]]).unwrap();
        m.edit_plates(|d| d.plates.iter_mut().find(|p| p.id == p2).unwrap().thickness = 0.35)
            .unwrap();
        let _ = (beam, col, p1);
        m
    }

    #[test]
    fn plane_filter_selects_nodes_members_plates() {
        let m = model_with_plates();
        let r = on_plane(&m, &Plane::coord(CoordPlane::XY, 0.0), 1e-6);
        assert_eq!(r.nodes.len(), 6);
        assert_eq!(r.members.len(), 1); // the beam, not the column
        assert_eq!(r.plates.len(), 2);
        let r = on_plane(&m, &Plane::coord(CoordPlane::XZ, 0.0), 1e-6);
        assert_eq!(r.nodes.len(), 4); // y = 0 incl. column top
        assert_eq!(r.members.len(), 2);
        assert!(r.plates.is_empty());
        let r = on_plane(&m, &Plane::coord(CoordPlane::XY, 0.01), 1e-3);
        assert!(r.is_empty());
        let r = on_plane(&m, &Plane::coord(CoordPlane::XY, 0.0005), 1e-3);
        assert_eq!(r.len(), 9);
    }

    #[test]
    fn id_and_property_filters() {
        let m = model_with_plates();
        let n0 = m.nodes()[0].id.0;
        let n1 = m.nodes()[1].id.0;
        let e1 = m.members()[1].id.0;
        let p0 = m.plates().plates[0].id;
        let r = by_ids(&m, &[n0, n1, 999], &[e1], &[p0, 777]);
        assert_eq!(r.matched.nodes, vec![NodeId(n0), NodeId(n1)]);
        assert_eq!(r.missing_nodes, vec![999]);
        assert_eq!(r.matched.members, vec![MemberId(e1)]);
        assert_eq!(r.matched.plates, vec![p0]);
        assert_eq!(r.missing_plates, vec![777]);
        let t = by_property(
            &m,
            &PropertyFilter::PlateThickness {
                thickness: 0.35,
                tol: 1e-6,
            },
        );
        assert_eq!(t.plates.len(), 1);
        assert_eq!(plate_thicknesses(&m), vec![0.2, 0.35]);
        // No material assigned anywhere: Material(None) picks all members + plates.
        let all = by_property(&m, &PropertyFilter::Material(None));
        assert_eq!((all.members.len(), all.plates.len()), (2, 2));
        assert!(by_property(&m, &PropertyFilter::StructureGroup("none".into())).is_empty());
    }

    #[test]
    fn crossing_geometry() {
        let rect = Some(([0.0, 0.0], [10.0, 10.0]));
        let inside = |p: Vec2| (0.0..=10.0).contains(&p[0]) && (0.0..=10.0).contains(&p[1]);
        // Fully inside, one end inside, crossing through, outside.
        assert!(segment_hits_region(
            [1.0, 1.0],
            [2.0, 2.0],
            rect,
            &[],
            inside
        ));
        assert!(segment_hits_region(
            [5.0, 5.0],
            [20.0, 5.0],
            rect,
            &[],
            inside
        ));
        assert!(segment_hits_region(
            [-5.0, 5.0],
            [15.0, 5.0],
            rect,
            &[],
            inside
        ));
        assert!(!segment_hits_region(
            [-5.0, -5.0],
            [-1.0, 20.0],
            rect,
            &[],
            inside
        ));
        assert!(segments_intersect(
            [0.0, 0.0],
            [2.0, 2.0],
            [0.0, 2.0],
            [2.0, 0.0]
        ));
        assert!(!segments_intersect(
            [0.0, 0.0],
            [1.0, 0.0],
            [0.0, 1.0],
            [1.0, 1.0]
        ));
        assert!(segments_intersect(
            [0.0, 0.0],
            [2.0, 0.0],
            [1.0, 0.0],
            [3.0, 0.0]
        )); // collinear overlap
        // Plate: crossing the border; containing the box; disjoint.
        let sq = |x: f64, y: f64, s: f64| vec![[x, y], [x + s, y], [x + s, y + s], [x, y + s]];
        assert!(polygon_hits_region(&sq(8.0, 8.0, 5.0), rect, &[], inside));
        assert!(polygon_hits_region(
            &sq(-5.0, -5.0, 30.0),
            rect,
            &[],
            inside
        ));
        assert!(!polygon_hits_region(
            &sq(20.0, 20.0, 5.0),
            rect,
            &[],
            inside
        ));
        // Polygon region (triangle): a segment crossing one edge.
        let tri = vec![[0.0, 0.0], [10.0, 0.0], [0.0, 10.0]];
        let tin = |p: Vec2| point_in_polygon(p, &tri);
        assert!(segment_hits_region([6.0, 6.0], [2.0, 2.0], None, &tri, tin));
        assert!(segment_hits_region(
            [-1.0, 5.0],
            [8.0, 5.0],
            None,
            &tri,
            tin
        ));
        assert!(!segment_hits_region(
            [6.0, 6.0],
            [9.0, 9.0],
            None,
            &tri,
            tin
        ));
    }

    #[test]
    fn rule_selector_storey_grid_orientation_length() {
        // MODELING M3 on the storey demo: 3 storeys, 2x2 bays of 6 m.
        let m = crate::storey::storey_demo();
        // By storey F3: 9 columns + 12 beams; nodes of the F3 band
        // (z = 7.2 level plus the top level) = 18.
        let f = RuleFilter {
            storey: Some(3),
            ..Default::default()
        };
        let r = by_rule(&m, &f).unwrap();
        assert_eq!(r.members.len(), 21);
        assert_eq!(r.nodes.len(), 18);
        // By grid X "2" (id 2, x = 6): 12 nodes; members with both
        // ends on the line: columns 3 cols x 3 storeys = 9, Y-beams
        // 2 per level x 3 levels = 6.
        let f = RuleFilter {
            grid: Some(2),
            ..Default::default()
        };
        let r = by_rule(&m, &f).unwrap();
        assert_eq!(r.nodes.len(), 12);
        assert_eq!(r.members.len(), 15);
        // Orientation: columns 27, beams 36, diagonals 0 (member-only:
        // nodes/plates drop out).
        for (o, want) in [
            (MemberOrientation::Column, 27),
            (MemberOrientation::Beam, 36),
            (MemberOrientation::Diagonal, 0),
        ] {
            let f = RuleFilter {
                orientation: Some(o),
                ..Default::default()
            };
            let r = by_rule(&m, &f).unwrap();
            assert_eq!(r.members.len(), want, "{o:?}");
            assert!(r.nodes.is_empty() && r.plates.is_empty());
        }
        // Length: columns are 3.6 m, beams 6 m.
        let f = RuleFilter {
            max_length: Some(4.0),
            ..Default::default()
        };
        assert_eq!(by_rule(&m, &f).unwrap().members.len(), 27);
        let f = RuleFilter {
            min_length: Some(5.0),
            max_length: Some(7.0),
            ..Default::default()
        };
        assert_eq!(by_rule(&m, &f).unwrap().members.len(), 36);
        // AND combination: columns of F2 and above via storey F2 only
        // (9) intersected with length <= 4 keeps the 9 columns.
        let f = RuleFilter {
            storey: Some(2),
            orientation: Some(MemberOrientation::Column),
            ..Default::default()
        };
        assert_eq!(by_rule(&m, &f).unwrap().members.len(), 9);
        // Grid + orientation: columns on axis 2 = 9.
        let f = RuleFilter {
            grid: Some(2),
            orientation: Some(MemberOrientation::Column),
            ..Default::default()
        };
        assert_eq!(by_rule(&m, &f).unwrap().members.len(), 9);
        // Validation: nothing enabled, unknown ids, bad ranges.
        assert!(by_rule(&m, &RuleFilter::default()).is_err());
        let f = RuleFilter {
            storey: Some(99),
            ..Default::default()
        };
        assert!(by_rule(&m, &f).is_err());
        let f = RuleFilter {
            grid: Some(99),
            ..Default::default()
        };
        assert!(by_rule(&m, &f).is_err());
        let f = RuleFilter {
            min_length: Some(7.0),
            max_length: Some(5.0),
            ..Default::default()
        };
        assert!(by_rule(&m, &f).is_err());
        let f = RuleFilter {
            orientation: Some(MemberOrientation::Beam),
            orientation_tol_deg: 45.0,
            ..Default::default()
        };
        assert!(by_rule(&m, &f).is_err());
    }

    #[test]
    fn orientation_classification() {
        // 45-degree brace is diagonal at the default 10-degree tol,
        // a column when the tol is widened past 45 (capped < 45 in
        // by_rule; classify itself is pure).
        assert_eq!(
            MemberOrientation::classify(1.0, 2.0_f64.sqrt(), 10.0),
            MemberOrientation::Diagonal
        );
        assert_eq!(
            MemberOrientation::classify(3.6, 3.6, 10.0),
            MemberOrientation::Column
        );
        assert_eq!(
            MemberOrientation::classify(0.0, 6.0, 10.0),
            MemberOrientation::Beam
        );
        // 5 degrees off vertical: column at tol 10, diagonal at tol 2.
        let dz = 10.0 * 5.0_f64.to_radians().cos();
        assert_eq!(
            MemberOrientation::classify(dz, 10.0, 10.0),
            MemberOrientation::Column
        );
        assert_eq!(
            MemberOrientation::classify(dz, 10.0, 2.0),
            MemberOrientation::Diagonal
        );
    }
}
