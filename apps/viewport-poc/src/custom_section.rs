//! Custom numeric cross-section built from user-entered nodes.
//!
//! This is the pure-logic core behind the future **section property
//! calculator** window: the user types an outer contour (and optional holes)
//! as lists of 2-D nodes, and this module maps them onto the real
//! `section-properties` crate — it never re-implements a solver.
//!
//! # Units
//!
//! * Node coordinates are entered and stored in **millimetres** (the usual
//!   drawing unit in this domain), matching [`SectionDef`](crate::section_def::SectionDef)
//!   and the rest of the GUI (mm in).
//! * They are converted to **metres** before they reach the crate
//!   ([`MM`]), and every computed property is returned in **SI base units**
//!   (`m²`, `m⁴`, `Pa`).
//!
//! # Axis mapping
//!
//! Identical to [`SectionDef`](crate::section_def::SectionDef): the crate's
//! 2-D `(x, y)` plane maps to a member's local `(y, z)` section plane, so the
//! crate's `ix` is reported as `Iy` and `iy` as `Iz`.
//!
//! # Cost
//!
//! Geometry ([`CustomSectionDef::compute_geometry`]) and meshing
//! ([`CustomSectionDef::generate_mesh`]) are cheap.  The St. Venant torsion
//! constant `J` ([`CustomSectionDef::compute_torsion`]) goes through the
//! crate's warping FEM and its cost grows very steeply with the boundary
//! vertex count — it is **not** called by anything in this module, only
//! explicitly by the caller.

use section_properties::geometry::{Point, Polygon};
use section_properties::{DxfImportOptions, DxfUnit, Section, SectionProperties};

use crate::section_def::{
    GeometryProperties, SectionMaterial, TorsionProperties, static_moments_about,
};

/// Millimetre → metre conversion factor.
pub const MM: f64 = 1.0e-3;

/// A user-defined cross-section: an outer contour plus optional holes.
///
/// All coordinates are in **millimetres**; see the module docs for the unit
/// convention.
#[derive(Debug, Clone, PartialEq)]
pub struct CustomSectionDef {
    /// Outer boundary, at least 3 nodes, in mm.
    pub outer: Vec<[f64; 2]>,
    /// Hole boundaries (each ≥ 3 nodes), in mm.  Holes may be listed in any
    /// order; orientation is normalised by the crate.
    pub holes: Vec<Vec<[f64; 2]>>,
    /// Material used for the elastic stiffness terms (`E·A`, `E·I`, `G·J`).
    pub material: SectionMaterial,
    /// Display name (used by the calculator window; not persisted).
    pub name: String,
}

impl Default for CustomSectionDef {
    /// A 200 × 100 mm solid rectangle — a usable starting point for the
    /// calculator window.
    fn default() -> Self {
        Self {
            outer: vec![[0.0, 0.0], [200.0, 0.0], [200.0, 100.0], [0.0, 100.0]],
            holes: Vec::new(),
            material: SectionMaterial::default(),
            name: "Custom".to_string(),
        }
    }
}

/// Result of meshing a custom section: the crate mesh plus its quality metrics.
#[derive(Debug, Clone)]
pub struct MeshSummary {
    /// The generated triangular mesh (SI metres).
    pub mesh: section_properties::mesh::Mesh,
    /// Quality metrics for the mesh (angles in degrees).
    pub quality: section_properties::mesh::MeshQuality,
}

impl MeshSummary {
    /// Number of mesh nodes.
    pub fn n_nodes(&self) -> usize {
        self.mesh.n_nodes()
    }

    /// Number of triangular elements.
    pub fn n_elements(&self) -> usize {
        self.mesh.n_elements()
    }

    /// Number of outer-boundary nodes.
    pub fn n_boundary_nodes(&self) -> usize {
        self.mesh.boundary_nodes.len()
    }

    /// Number of hole boundaries carrying at least one node.
    pub fn n_hole_loops(&self) -> usize {
        self.mesh
            .hole_boundary_nodes
            .iter()
            .filter(|ring| !ring.is_empty())
            .count()
    }

    /// A one-line warning when the mesh looks poor — most often the
    /// "fan"/ear-clipping fallback around a hole, which produces sliver
    /// elements.  `None` when the mesh looks reasonable.
    pub fn quality_warning(&self) -> Option<String> {
        if self.n_elements() == 0 {
            return Some("mesh has no elements".to_string());
        }
        if self.quality.min_angle < 1.0 {
            return Some(format!(
                "degenerate elements (min angle {:.2}\u{00b0}) \u{2014} the fan fallback \
                 around a hole may be the cause",
                self.quality.min_angle
            ));
        }
        if self.quality.max_aspect_ratio > 50.0 {
            return Some(format!(
                "highly stretched elements (aspect ratio {:.1}) \u{2014} refine or \
                 simplify the contour",
                self.quality.max_aspect_ratio
            ));
        }
        None
    }
}

impl CustomSectionDef {
    /// Build the crate [`Section`], converting mm → m and validating topology.
    ///
    /// Uses [`Section::new_validated`], so overlapping/nested holes, holes
    /// outside the outer contour, and a degenerate outline are all rejected
    /// with a readable message rather than panicking.
    pub fn build_section(&self) -> Result<Section, String> {
        if self.outer.len() < 3 {
            return Err(format!(
                "outer boundary needs at least 3 nodes, got {}",
                self.outer.len()
            ));
        }
        for (i, hole) in self.holes.iter().enumerate() {
            if hole.len() < 3 {
                return Err(format!(
                    "hole {i} needs at least 3 nodes, got {}",
                    hole.len()
                ));
            }
        }

        let outer = polygon_mm(&self.outer);
        let holes: Vec<Polygon> = self.holes.iter().map(|h| polygon_mm(h)).collect();

        let section = Section::new_validated(outer, holes)?;

        // Guard against a net area that collapses (e.g. a hole as large as the
        // outer contour): property/FEM code would divide by zero.
        let area = section.area();
        if !area.is_finite() || area <= 0.0 {
            return Err(format!(
                "resulting section has non-positive area (A = {area:.3e} m\u{00b2})"
            ));
        }
        Ok(section)
    }

    /// Fast path: geometry, centroid and second moments (no FEM).
    ///
    /// Mirrors [`SectionDef::compute_geometry`](crate::section_def::SectionDef::compute_geometry)
    /// — same return type, same axis mapping, same material handling — so the
    /// two section kinds report identical quantities.
    pub fn compute_geometry(&self) -> Result<(Section, GeometryProperties), String> {
        let section = self.build_section()?;
        let material = checked_material(&self.material)?;

        let geo = SectionProperties::from_section(&section);
        let centroid = section
            .try_centroid()
            .ok_or_else(|| "section area is too small to locate the centroid".to_string())?;
        let principal = geo.principal_properties();

        // Axis mapping (see module docs): Iy = ixx, Iz = iyy.
        let iy = geo.ix;
        let iz = geo.iy;
        let e = material.youngs_modulus;
        let (sy, sz) = static_moments_about(&section, [centroid.x, centroid.y]);

        let props = GeometryProperties {
            area: geo.area,
            iy,
            iz,
            ixy: geo.ixy,
            sy,
            sz,
            i11: principal.i11,
            i22: principal.i22,
            phi: principal.phi,
            cx: centroid.x,
            cy: centroid.y,
            youngs_modulus: e,
            shear_modulus: material.shear_modulus,
            poissons_ratio: material.poissons_ratio,
            ea: e * geo.area,
            eiy: e * iy,
            eiz: e * iz,
        };
        Ok((section, props))
    }

    /// Triangulate the section (fast) and report the mesh + its quality.
    ///
    /// The element size is derived from the section's own bounding box via the
    /// crate's [`MeshControl`](section_properties::mesh::MeshControl), so any
    /// section size is handled without hand-tuning.
    pub fn generate_mesh(&self) -> Result<MeshSummary, String> {
        let section = self.build_section()?;
        let (min_x, max_x, min_y, max_y) = section.bounds();
        let max_dim = (max_x - min_x).max(max_y - min_y);
        let params = section_properties::mesh::mesh_params_from_control(
            section_properties::mesh::MeshControl::Normal,
            max_dim,
            0.0,
            false,
        );
        let mesh = section_properties::mesh::triangulate_section(&section, params);
        if mesh.n_elements() == 0 {
            return Err("mesh generation produced no elements".to_string());
        }
        let quality = mesh.quality_metrics();
        Ok(MeshSummary { mesh, quality })
    }

    /// **Slow**: St. Venant torsion constant `J` and warping constant `Iw`.
    ///
    /// The crate solves a warping FEM whose cost grows very steeply with the
    /// boundary vertex count (a smooth multi-vertex outline can take minutes).
    /// Nothing in this module calls it — the calculator window must invoke it
    /// explicitly (and on a background thread).  Errors are propagated; no
    /// default is ever substituted.
    pub fn compute_torsion(&self) -> Result<TorsionProperties, String> {
        let section = self.build_section()?;
        let material = checked_material(&self.material)?;
        let warping = section_properties::WarpingProperties::try_from_section(
            &section,
            material.poissons_ratio,
        )
        .map_err(|e| format!("warping/torsion analysis failed: {e}"))?;
        Ok(TorsionProperties {
            j: warping.j,
            iw: warping.iw,
            gj: material.shear_modulus * warping.j,
        })
    }

    /// Import a custom section from DXF text.
    ///
    /// The drawing's length unit is read from its `$INSUNITS` header; a
    /// **unitless** drawing is assumed to be in **millimetres** (the GUI's
    /// drawing unit).  For an explicit unit — or to override a missing / wrong
    /// header — use [`import_dxf_with_unit`](Self::import_dxf_with_unit).
    pub fn import_dxf(text: &str) -> Result<CustomSectionDef, String> {
        Self::import_dxf_with_unit(text, DxfImportUnit::DetectAssumeMm)
    }

    /// Import a custom section from DXF text, interpreting the coordinates in
    /// `unit`.
    ///
    /// The file's closed contours are read with the crate importer
    /// ([`section_properties::from_dxf_with_options`], given a
    /// [`DxfImportOptions`] built from the resolved unit) and then
    /// **re-classified** by [`classify_loops`], because the crate's "first
    /// polyline = outer" heuristic is unreliable: a DXF that stores a hole
    /// before the outer contour would otherwise come back with the outer and
    /// hole roles swapped.  The crate scales the coordinates to **metres**;
    /// they are then converted to **mm**.
    ///
    /// When the crate importer does not understand the file, a minimal
    /// panic-free reader ([`fallback_dxf_loops`]) is used instead, with the
    /// same unit scale applied to its raw coordinates.
    ///
    /// The result is validated with [`Section::new_validated`] (via
    /// [`build_section`](Self::build_section)) so a malformed drawing fails
    /// loudly instead of producing a bogus section.
    pub fn import_dxf_with_unit(
        text: &str,
        unit: DxfImportUnit,
    ) -> Result<CustomSectionDef, String> {
        let detected = read_insunits(text).and_then(DxfUnit::from_insunits);
        let resolved = unit.resolve(detected);
        let loops = read_dxf_loops(text, resolved)?;
        let (outer, holes) = classify_loops(&loops)?;
        let def = CustomSectionDef {
            outer: metres_to_mm(&outer),
            holes: holes.iter().map(|h| metres_to_mm(h)).collect(),
            material: SectionMaterial::default(),
            name: "DXF import".to_string(),
        };
        def.build_section()?; // authoritative topology validation
        Ok(def)
    }
}

/// How the calculator's DXF import decides a drawing's length unit.
///
/// The GUI works in **millimetres**, so [`DxfImportUnit::Millimetres`] is the
/// default.  The two `Detect*` choices read the file's `$INSUNITS` header —
/// the unit the drawing program recorded — and fall back to a named unit for
/// a **unitless** drawing, so a drawing without a header is surfaced as an
/// explicit "assume mm / assume m" choice rather than being guessed silently.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DxfImportUnit {
    /// Always millimetres (the GUI's drawing unit) — the default.
    #[default]
    Millimetres,
    /// Always centimetres.
    Centimetres,
    /// Always metres (the crate's base unit).
    Metres,
    /// Always inches.
    Inches,
    /// Always feet.
    Feet,
    /// Read `$INSUNITS`; a unitless drawing is assumed to be millimetres.
    DetectAssumeMm,
    /// Read `$INSUNITS`; a unitless drawing is assumed to be metres.
    DetectAssumeMetres,
}

impl DxfImportUnit {
    /// Every choice, in picker order.
    pub const ALL: [DxfImportUnit; 7] = [
        DxfImportUnit::Millimetres,
        DxfImportUnit::Centimetres,
        DxfImportUnit::Metres,
        DxfImportUnit::Inches,
        DxfImportUnit::Feet,
        DxfImportUnit::DetectAssumeMm,
        DxfImportUnit::DetectAssumeMetres,
    ];

    /// i18n key for this choice's picker label (both languages resolve through
    /// [`viewport_poc::i18n::t`](crate::i18n::t)).
    pub const fn key(self) -> &'static str {
        match self {
            DxfImportUnit::Millimetres => "dxf.unit.mm",
            DxfImportUnit::Centimetres => "dxf.unit.cm",
            DxfImportUnit::Metres => "dxf.unit.m",
            DxfImportUnit::Inches => "dxf.unit.in",
            DxfImportUnit::Feet => "dxf.unit.ft",
            DxfImportUnit::DetectAssumeMm => "dxf.unit.detect_mm",
            DxfImportUnit::DetectAssumeMetres => "dxf.unit.detect_m",
        }
    }

    /// Whether this choice reads the file's `$INSUNITS` header.
    pub const fn detects(self) -> bool {
        matches!(
            self,
            DxfImportUnit::DetectAssumeMm | DxfImportUnit::DetectAssumeMetres
        )
    }

    /// Resolve to the concrete [`DxfUnit`] for a file whose `$INSUNITS`
    /// header is `detected` (`None` when the header is absent or unitless).
    pub fn resolve(self, detected: Option<DxfUnit>) -> DxfUnit {
        match self {
            DxfImportUnit::Millimetres => DxfUnit::Millimetres,
            DxfImportUnit::Centimetres => DxfUnit::Centimetres,
            DxfImportUnit::Metres => DxfUnit::Metres,
            DxfImportUnit::Inches => DxfUnit::Inches,
            DxfImportUnit::Feet => DxfUnit::Feet,
            DxfImportUnit::DetectAssumeMm => detected.unwrap_or(DxfUnit::Millimetres),
            DxfImportUnit::DetectAssumeMetres => detected.unwrap_or(DxfUnit::Metres),
        }
    }
}

/// Read the DXF `$INSUNITS` header variable, if present.
///
/// DXF stores it as a `9`/`$INSUNITS` name pair followed by a `70`/`<code>`
/// value pair in the HEADER section; this scans the flat line stream for
/// exactly that sequence.  `None` when the variable is absent (an untyped or
/// pre-R2000 drawing) — callers must then fall back to an explicit unit.
pub fn read_insunits(text: &str) -> Option<i32> {
    let lines: Vec<&str> = text.lines().collect();
    let mut i = 0;
    while i + 3 < lines.len() {
        if lines[i].trim() == "9"
            && lines[i + 1].trim().eq_ignore_ascii_case("$INSUNITS")
            && lines[i + 2].trim() == "70"
        {
            if let Ok(code) = lines[i + 3].trim().parse::<i32>() {
                return Some(code);
            }
        }
        i += 1;
    }
    None
}

/// Read the closed polylines of a DXF as loops **in metres**.
///
/// Primary path: the crate's [`section_properties::from_dxf_with_options`]
/// with a [`DxfImportOptions`] built from `unit`, so a drawing authored in
/// millimetres / inches / … is scaled to metres by the importer.  When that
/// fails (or yields nothing) a minimal `LWPOLYLINE` / `POLYLINE`+`VERTEX`
/// reader over the same code/value stream is used, with the same unit scale
/// applied to its raw coordinates.  Both paths return the same shape: one
/// `Vec<[x, y]>` per closed loop, in file order, in metres.
fn read_dxf_loops(text: &str, unit: DxfUnit) -> Result<Vec<Vec<[f64; 2]>>, String> {
    if let Ok(sections) =
        section_properties::from_dxf_with_options(text, DxfImportOptions::from_unit(unit))
    {
        let mut loops: Vec<Vec<[f64; 2]>> = Vec::new();
        for s in &sections {
            loops.push(loop_points(&s.outer.vertices));
            for h in &s.holes {
                loops.push(loop_points(&h.vertices));
            }
        }
        if !loops.is_empty() {
            return Ok(loops);
        }
    }
    // Fallback (only when the crate importer does not understand the file):
    // the minimal reader, with the unit applied to its raw coordinates.
    let scale = unit.scale_to_metres();
    let raw = fallback_dxf_loops(text)?;
    Ok(raw
        .iter()
        .map(|l| l.iter().map(|p| [p[0] * scale, p[1] * scale]).collect())
        .collect())
}

/// Minimal, panic-free DXF reader: collects closed `LWPOLYLINE` (and old-style
/// `POLYLINE` + `VERTEX`) outlines.  Ignores every other entity, so the
/// centroid/axes `LINE`/`TEXT` entities the exporter emits are skipped.
fn fallback_dxf_loops(text: &str) -> Result<Vec<Vec<[f64; 2]>>, String> {
    // DXF is a flat (code, value) line stream.  Pair them up leniently: a
    // dangling final code is ignored rather than causing a hard failure.
    let lines: Vec<&str> = text.lines().collect();
    let mut loops: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut current: Vec<[f64; 2]> = Vec::new();
    let mut pending_x: Option<f64> = None;
    let mut in_lwpoly = false;
    let mut in_poly = false;
    let mut in_vertex = false;

    let flush = |loops: &mut Vec<Vec<[f64; 2]>>, current: &mut Vec<[f64; 2]>| {
        if current.len() >= 3 {
            loops.push(std::mem::take(current));
        } else {
            current.clear();
        }
    };

    let mut i = 0;
    while i + 1 < lines.len() {
        let code = lines[i].trim();
        let value = lines[i + 1].trim();
        i += 2;

        match code {
            "0" => {
                let value_upper = value.to_ascii_uppercase();
                match value_upper.as_str() {
                    "LWPOLYLINE" => {
                        flush(&mut loops, &mut current);
                        in_lwpoly = true;
                        in_poly = false;
                        in_vertex = true; // coords are inline
                        pending_x = None;
                    }
                    "POLYLINE" => {
                        flush(&mut loops, &mut current);
                        in_lwpoly = false;
                        in_poly = true;
                        in_vertex = false; // coords arrive via VERTEX
                        pending_x = None;
                    }
                    "VERTEX" => {
                        if in_poly {
                            in_vertex = true;
                            pending_x = None;
                        }
                    }
                    "SEQEND" => {
                        flush(&mut loops, &mut current);
                        in_poly = false;
                        in_vertex = false;
                    }
                    _ => {
                        // Any other entity ends the current loop.
                        flush(&mut loops, &mut current);
                        in_lwpoly = false;
                        in_poly = false;
                        in_vertex = false;
                        pending_x = None;
                    }
                }
            }
            "10" if in_lwpoly || in_vertex => {
                pending_x = value.parse::<f64>().ok();
            }
            "20" if in_lwpoly || in_vertex => {
                if let (Some(x), Ok(y)) = (pending_x.take(), value.parse::<f64>()) {
                    current.push([x, y]);
                }
            }
            _ => {}
        }
    }
    flush(&mut loops, &mut current);

    if loops.is_empty() {
        Err("no closed polylines found in the DXF".to_string())
    } else {
        Ok(loops)
    }
}

/// Classify a set of closed loops into an outer contour and its holes.
///
/// The outer contour is chosen as the loop whose bounding box **contains every
/// other loop's** bounding box (ties broken by the tightest bbox, then the
/// smallest polygon area, then input order) — a containment/area rule that
/// does not depend on the order the loops appeared in the file.  Every
/// remaining loop must lie inside that contour; a loop that escapes it, or two
/// loops where neither encloses the other, is an error.
///
/// `loops` are in whatever consistent length unit the caller used.
pub fn classify_loops(
    loops: &[Vec<[f64; 2]>],
) -> Result<(Vec<[f64; 2]>, Vec<Vec<[f64; 2]>>), String> {
    if loops.is_empty() {
        return Err("no closed loops to classify".to_string());
    }
    for (i, l) in loops.iter().enumerate() {
        if l.len() < 3 {
            return Err(format!("loop {i} has fewer than 3 nodes"));
        }
    }
    if loops.len() == 1 {
        return Ok((loops[0].clone(), Vec::new()));
    }

    let boxes: Vec<Bounds> = loops.iter().map(|l| Bounds::of(l)).collect();

    // Candidate outer contours: bboxes that contain every other bbox.
    let mut candidates: Vec<usize> = (0..loops.len())
        .filter(|&i| (0..loops.len()).all(|j| i == j || boxes[i].contains(&boxes[j])))
        .collect();
    if candidates.is_empty() {
        return Err(
            "no loop encloses the others \u{2014} cannot identify the outer boundary".to_string(),
        );
    }
    // Prefer the tightest enclosure (smallest bbox area, then smallest area).
    candidates.sort_by(|&a, &b| {
        let by_box = boxes[a]
            .area()
            .partial_cmp(&boxes[b].area())
            .unwrap_or(std::cmp::Ordering::Equal);
        by_box
            .then_with(|| {
                abs_area(&loops[a])
                    .partial_cmp(&abs_area(&loops[b]))
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
            .then_with(|| a.cmp(&b))
    });
    let outer_idx = candidates[0];

    // Every other loop must be inside the outer contour.
    let mut holes: Vec<Vec<[f64; 2]>> = Vec::new();
    for (i, l) in loops.iter().enumerate() {
        if i == outer_idx {
            continue;
        }
        if !l.iter().all(|p| point_in_polygon(*p, &loops[outer_idx])) {
            return Err(format!("loop {i} is not contained by the outer boundary"));
        }
        holes.push(l.clone());
    }
    Ok((loops[outer_idx].clone(), holes))
}

/// Build a crate [`Polygon`] from mm coordinates, converting to metres.
fn polygon_mm(nodes: &[[f64; 2]]) -> Polygon {
    Polygon::new(
        nodes
            .iter()
            .map(|p| Point::new(p[0] * MM, p[1] * MM))
            .collect(),
    )
}

/// Extract `[x, y]` pairs from crate points (metres).
fn loop_points(vertices: &[Point]) -> Vec<[f64; 2]> {
    vertices.iter().map(|p| [p.x, p.y]).collect()
}

/// Convert a loop from metres to millimetres.
fn metres_to_mm(loop_m: &[[f64; 2]]) -> Vec<[f64; 2]> {
    loop_m.iter().map(|p| [p[0] / MM, p[1] / MM]).collect()
}

/// Validate a material selection, returning the resolved crate material.
fn checked_material(
    material: &SectionMaterial,
) -> Result<section_properties::material::Material, String> {
    let m = material.material();
    if m.is_valid() {
        Ok(m)
    } else {
        Err(format!(
            "invalid material: E = {:.4e} Pa, \u{03bd} = {:.4}, G = {:.4e} Pa",
            m.youngs_modulus, m.poissons_ratio, m.shear_modulus
        ))
    }
}

/// An axis-aligned bounding box, used for the containment classification.
#[derive(Debug, Clone, Copy)]
struct Bounds {
    min_x: f64,
    max_x: f64,
    min_y: f64,
    max_y: f64,
}

impl Bounds {
    fn of(nodes: &[[f64; 2]]) -> Self {
        let mut b = Self {
            min_x: f64::INFINITY,
            max_x: f64::NEG_INFINITY,
            min_y: f64::INFINITY,
            max_y: f64::NEG_INFINITY,
        };
        for p in nodes {
            b.min_x = b.min_x.min(p[0]);
            b.max_x = b.max_x.max(p[0]);
            b.min_y = b.min_y.min(p[1]);
            b.max_y = b.max_y.max(p[1]);
        }
        b
    }

    /// Whether this box contains `other` (touching edges allowed).
    fn contains(&self, other: &Bounds) -> bool {
        self.min_x <= other.min_x
            && self.max_x >= other.max_x
            && self.min_y <= other.min_y
            && self.max_y >= other.max_y
    }

    fn area(&self) -> f64 {
        (self.max_x - self.min_x) * (self.max_y - self.min_y)
    }
}

/// Absolute (unsigned) polygon area via the shoelace formula.
fn abs_area(nodes: &[[f64; 2]]) -> f64 {
    let n = nodes.len();
    let mut sum = 0.0;
    for i in 0..n {
        let p1 = nodes[i];
        let p2 = nodes[(i + 1) % n];
        sum += p1[0] * p2[1] - p2[0] * p1[1];
    }
    (0.5 * sum).abs()
}

/// Even-odd ray-casting point-in-polygon test (boundary-agnostic; a vertex
/// exactly on an edge is treated as inside-or-outside deterministically).
///
/// Implemented locally (rather than via [`Polygon::contains_point`]) because
/// the classifier must stay panic-free on a possibly degenerate input loop —
/// `Polygon::new` rejects near-zero-area polygons.
fn point_in_polygon(p: [f64; 2], poly: &[[f64; 2]]) -> bool {
    let n = poly.len();
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (xi, yi) = (poly[i][0], poly[i][1]);
        let (xj, yj) = (poly[j][0], poly[j][1]);
        let crosses = (yi > p[1]) != (yj > p[1]) && p[0] < (xj - xi) * (p[1] - yi) / (yj - yi) + xi;
        if crosses {
            inside = !inside;
        }
        j = i;
    }
    inside
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rect_nodes(w: f64, h: f64) -> Vec<[f64; 2]> {
        vec![[0.0, 0.0], [w, 0.0], [w, h], [0.0, h]]
    }

    #[test]
    fn rectangle_from_four_nodes_area_and_centroid() {
        let def = CustomSectionDef {
            outer: rect_nodes(200.0, 100.0),
            holes: Vec::new(),
            ..CustomSectionDef::default()
        };
        let (section, p) = def.compute_geometry().expect("rectangle should compute");

        // A = 200 × 100 mm² = 0.02 m²
        assert!((p.area - 0.02).abs() < 1e-12, "A = {}", p.area);
        // Centroid at (100, 50) mm = (0.1, 0.05) m.
        assert!((p.cx - 0.1).abs() < 1e-12, "cx = {}", p.cx);
        assert!((p.cy - 0.05).abs() < 1e-12, "cy = {}", p.cy);
        // ixx = b·h³/12 = 0.2·0.1³/12 → Iy ; iyy = h·b³/12 → Iz.
        let ixx = 0.2 * 0.1_f64.powi(3) / 12.0;
        let iyy = 0.1 * 0.2_f64.powi(3) / 12.0;
        assert!((p.iy - ixx).abs() < 1e-15, "Iy = {}", p.iy);
        assert!((p.iz - iyy).abs() < 1e-15, "Iz = {}", p.iz);
        // The stored outline round-trips through the crate at metre scale.
        assert!((section.width() - 0.2).abs() < 1e-12);
        assert!((section.height() - 0.1).abs() < 1e-12);
    }

    #[test]
    fn square_with_square_hole_has_net_area() {
        let def = CustomSectionDef {
            outer: rect_nodes(200.0, 200.0),
            holes: vec![vec![
                [50.0, 50.0],
                [150.0, 50.0],
                [150.0, 150.0],
                [50.0, 150.0],
            ]],
            ..CustomSectionDef::default()
        };
        let (_, p) = def
            .compute_geometry()
            .expect("hollow square should compute");
        // (200² − 100²) mm² = 30000 mm² = 0.03 m²
        assert!((p.area - 0.03).abs() < 1e-12, "A = {}", p.area);
        // Doubly symmetric: centroid at the middle, no product of inertia.
        assert!((p.cx - 0.1).abs() < 1e-12);
        assert!((p.cy - 0.1).abs() < 1e-12);
        assert!(p.ixy.abs() < 1e-15);
    }

    #[test]
    fn hole_outside_outer_is_rejected() {
        let def = CustomSectionDef {
            outer: rect_nodes(100.0, 100.0),
            holes: vec![vec![
                [200.0, 200.0],
                [220.0, 200.0],
                [220.0, 220.0],
                [200.0, 220.0],
            ]],
            ..CustomSectionDef::default()
        };
        let err = def.build_section().unwrap_err();
        assert!(
            err.contains("outside outer boundary"),
            "unexpected error: {err}"
        );
        assert!(def.compute_geometry().is_err());
    }

    #[test]
    fn degenerate_input_is_rejected_not_panicked() {
        let def = CustomSectionDef {
            outer: vec![[0.0, 0.0], [100.0, 0.0]],
            holes: Vec::new(),
            ..CustomSectionDef::default()
        };
        assert!(def.build_section().is_err());
    }

    #[test]
    fn mesh_from_section_with_hole_has_elements_and_boundaries() {
        let def = CustomSectionDef {
            outer: rect_nodes(200.0, 200.0),
            holes: vec![vec![
                [50.0, 50.0],
                [150.0, 50.0],
                [150.0, 150.0],
                [50.0, 150.0],
            ]],
            ..CustomSectionDef::default()
        };
        let summary = def.generate_mesh().expect("mesh should generate");
        assert!(summary.n_elements() > 0, "no elements");
        assert!(summary.n_nodes() >= 8, "nodes = {}", summary.n_nodes());
        // Both the outer boundary and the hole ring are populated.
        assert!(
            summary.n_boundary_nodes() >= 4,
            "boundary nodes = {}",
            summary.n_boundary_nodes()
        );
        assert!(
            summary.n_hole_loops() >= 1,
            "hole rings = {}",
            summary.n_hole_loops()
        );
        assert!(summary.quality.min_angle > 0.0);
    }

    #[test]
    fn classify_loops_picks_enclosing_loop_as_outer_regardless_of_order() {
        let outer = rect_nodes(100.0, 100.0);
        let hole = vec![[40.0, 40.0], [60.0, 40.0], [60.0, 60.0], [40.0, 60.0]];

        // Hole first — the crate's "first = outer" heuristic would swap them.
        let (o, hs) = classify_loops(&[hole.clone(), outer.clone()]).unwrap();
        assert_eq!(hs.len(), 1);
        assert_eq!(o, outer);
        assert_eq!(hs[0], hole);

        // Outer first — the conventional order also works.
        let (o2, hs2) = classify_loops(&[outer.clone(), hole.clone()]).unwrap();
        assert_eq!(o2, outer);
        assert_eq!(hs2[0], hole);
    }

    #[test]
    fn classify_loops_rejects_disjoint_loops() {
        let a = rect_nodes(10.0, 10.0);
        let b = vec![
            [100.0, 100.0],
            [110.0, 100.0],
            [110.0, 110.0],
            [100.0, 110.0],
        ];
        assert!(classify_loops(&[a, b]).is_err());
    }

    #[test]
    fn dxf_round_trip_recovers_contours() {
        // Build a crate section in metres (DXF export unit), export it, then
        // import it back as a custom definition.
        let outer = Polygon::new(vec![
            Point::new(0.0, 0.0),
            Point::new(0.2, 0.0),
            Point::new(0.2, 0.2),
            Point::new(0.0, 0.2),
        ]);
        let hole = Polygon::new(vec![
            Point::new(0.05, 0.05),
            Point::new(0.15, 0.05),
            Point::new(0.15, 0.15),
            Point::new(0.05, 0.15),
        ]);
        let original = Section::new(outer, vec![hole]);
        let original_area = original.area();

        let dxf =
            section_properties::to_dxf(&original, section_properties::DxfExportOptions::default());
        let def = CustomSectionDef::import_dxf(&dxf).expect("DXF should import");

        assert_eq!(def.outer.len(), 4, "outer contour lost in round trip");
        assert_eq!(def.holes.len(), 1, "hole lost in round trip");

        let rebuilt = def.build_section().unwrap();
        let rel = (rebuilt.area() - original_area).abs() / original_area;
        assert!(rel < 1e-4, "area changed by {rel} (round trip)");
    }

    #[test]
    fn dxf_import_of_empty_text_errors() {
        assert!(CustomSectionDef::import_dxf("").is_err());
        // Text with no polylines must not silently yield a section.
        assert!(CustomSectionDef::import_dxf("  0\nSECTION\n  2\nENTITIES\n").is_err());
    }

    /// A metre-typed rectangle section (the numbers are the *drawn* values).
    fn metre_rect(w: f64, h: f64) -> Section {
        Section::new(
            Polygon::new(vec![
                Point::new(0.0, 0.0),
                Point::new(w, 0.0),
                Point::new(w, h),
                Point::new(0.0, h),
            ]),
            Vec::new(),
        )
    }

    fn export_dxf(section: &Section, units: &str) -> String {
        section_properties::to_dxf(
            section,
            section_properties::DxfExportOptions {
                units: units.to_string(),
                ..Default::default()
            },
        )
    }

    #[test]
    fn read_insunits_reads_the_header() {
        // Default export declares metres ($INSUNITS = 6).
        let m = export_dxf(&metre_rect(0.2, 0.1), "m");
        assert_eq!(read_insunits(&m), Some(6));
        assert_eq!(
            read_insunits(&m).and_then(DxfUnit::from_insunits),
            Some(DxfUnit::Metres)
        );

        // A millimetre export declares $INSUNITS = 4.
        let mm = export_dxf(&metre_rect(200.0, 100.0), "mm");
        assert_eq!(read_insunits(&mm), Some(4));
        assert_eq!(
            read_insunits(&mm).and_then(DxfUnit::from_insunits),
            Some(DxfUnit::Millimetres)
        );

        // A file with no header at all reports nothing.
        assert_eq!(read_insunits("  0\nSECTION\n  2\nENTITIES\n"), None);
    }

    /// The bug: a **millimetre** drawing must come back at 200 × 100 mm, not
    /// 0.2 × 0.1 (which is what the old hardcoded metre assumption produced).
    #[test]
    fn millimetre_drawing_imports_at_millimetre_dimensions() {
        // The drawing stores 200 / 100 (mm numbers) and declares $INSUNITS = 4.
        let dxf = export_dxf(&metre_rect(200.0, 100.0), "mm");
        let def = CustomSectionDef::import_dxf(&dxf).expect("mm DXF should import");

        // The stored nodes are the mm numbers, not the metre-scaled ones.
        assert!(
            def.outer
                .iter()
                .any(|p| (p[0] - 200.0).abs() < 1e-6 && p[1].abs() < 1e-6),
            "outer = {:?}",
            def.outer
        );

        let (section, props) = def.compute_geometry().expect("geometry");
        assert!(
            (section.width() - 0.2).abs() < 1e-9,
            "width {} (expected 0.2 m)",
            section.width()
        );
        assert!(
            (section.height() - 0.1).abs() < 1e-9,
            "height {} (expected 0.1 m)",
            section.height()
        );
        // A = 200 × 100 mm² = 0.02 m² — the *original* mm section's area.
        assert!((props.area - 0.02).abs() < 1e-12, "A = {}", props.area);
    }

    /// A metre drawing ($INSUNITS = 6) still behaves exactly as before.
    #[test]
    fn metre_drawing_still_behaves_as_before() {
        let dxf = export_dxf(&metre_rect(0.2, 0.1), "m");
        let def = CustomSectionDef::import_dxf(&dxf).expect("m DXF should import");
        let section = def.build_section().unwrap();
        assert!(
            (section.width() - 0.2).abs() < 1e-9,
            "width {}",
            section.width()
        );
        assert!(
            (section.height() - 0.1).abs() < 1e-9,
            "height {}",
            section.height()
        );
        assert!(
            (section.area() - 0.02).abs() < 1e-12,
            "A = {}",
            section.area()
        );
    }

    /// The explicit override wins over the header: the same mm drawing read as
    /// metres comes out exactly 1000× smaller — proving the unit is a real
    /// choice, not a hidden guess.
    #[test]
    fn explicit_override_beats_the_header() {
        let dxf = export_dxf(&metre_rect(200.0, 100.0), "mm");
        let as_mm = CustomSectionDef::import_dxf_with_unit(&dxf, DxfImportUnit::Millimetres)
            .unwrap()
            .build_section()
            .unwrap();
        let as_m = CustomSectionDef::import_dxf_with_unit(&dxf, DxfImportUnit::Metres)
            .unwrap()
            .build_section()
            .unwrap();
        assert!(
            (as_m.width() / as_mm.width() - 1000.0).abs() < 1e-3,
            "ratio {}",
            as_m.width() / as_mm.width()
        );

        // Same for an explicit centimetre choice on an mm drawing (10× larger).
        let as_cm = CustomSectionDef::import_dxf_with_unit(&dxf, DxfImportUnit::Centimetres)
            .unwrap()
            .build_section()
            .unwrap();
        assert!((as_cm.width() / as_mm.width() - 10.0).abs() < 1e-6);
    }

    /// A **unitless** drawing is surfaced (not guessed): the two detect
    /// choices disagree by the mm↔m factor, and both are honoured.
    #[test]
    fn unitless_drawing_surfaces_the_mm_or_m_choice() {
        let dxf = export_dxf(&metre_rect(0.2, 0.1), "m");
        // Overwrite the $INSUNITS code (the first `70` pair) with 0 = unitless.
        let unitless = dxf.replacen(" 70\n6\n", " 70\n0\n", 1);
        assert_eq!(read_insunits(&unitless), Some(0));
        assert_eq!(
            read_insunits(&unitless).and_then(DxfUnit::from_insunits),
            None
        );

        let as_mm =
            CustomSectionDef::import_dxf_with_unit(&unitless, DxfImportUnit::DetectAssumeMm)
                .unwrap()
                .build_section()
                .unwrap();
        let as_m =
            CustomSectionDef::import_dxf_with_unit(&unitless, DxfImportUnit::DetectAssumeMetres)
                .unwrap()
                .build_section()
                .unwrap();
        // Areas differ by (1000²) = 1e6; the check is on the ratio.
        assert!(
            (as_mm.area() / as_m.area() - 1e-6).abs() / 1e-6 < 1e-3,
            "area ratio {}",
            as_mm.area() / as_m.area()
        );
    }

    #[test]
    fn dxf_unit_choice_labels_and_resolution() {
        // Every choice has a distinct i18n key and resolves to a concrete unit.
        let mut keys: Vec<&str> = DxfImportUnit::ALL.iter().map(|u| u.key()).collect();
        let n = keys.len();
        keys.sort();
        keys.dedup();
        assert_eq!(keys.len(), n, "each DXF unit choice needs its own key");
        for unit in DxfImportUnit::ALL {
            let resolved = unit.resolve(Some(DxfUnit::Centimetres));
            assert!(resolved.scale_to_metres() > 0.0);
        }
        // The detect choices honour the header; the fixed ones ignore it.
        assert_eq!(
            DxfImportUnit::DetectAssumeMetres.resolve(Some(DxfUnit::Inches)),
            DxfUnit::Inches
        );
        assert_eq!(
            DxfImportUnit::Millimetres.resolve(Some(DxfUnit::Inches)),
            DxfUnit::Millimetres
        );
        assert_eq!(
            DxfImportUnit::DetectAssumeMm.resolve(None),
            DxfUnit::Millimetres
        );
        assert_eq!(
            DxfImportUnit::DetectAssumeMetres.resolve(None),
            DxfUnit::Metres
        );
    }
}
