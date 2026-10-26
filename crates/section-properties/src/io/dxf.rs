//! DXF import/export for section geometry.
//!
//! Export writes the section outer boundary and holes as `LWPOLYLINE`
//! entities compatible with AutoCAD, BricsCAD, and other CAD software.
//! Import reads `LWPOLYLINE`, old-style `POLYLINE`/`VERTEX`, `LINE`, `ARC`
//! and `CIRCLE` entities, tessellating arcs (DXF group code `42` *bulge*, and
//! `ARC`/`CIRCLE` entities) into polylines and chaining endpoint-sharing
//! entities into closed contours.
//!
//! # Units
//!
//! Geometry in this crate is expressed in **metres** (the SI base unit — see
//! [`crate::section_library`]).  Export therefore writes `$INSUNITS = 6`
//! (metres) and emits coordinates already in metres.
//!
//! [`from_dxf`] interprets every DXF coordinate as **metres**, matching the
//! export side.  Real drawings are frequently authored in millimetres, though,
//! so [`from_dxf_with_options`] accepts a [`DxfImportOptions`] carrying an
//! explicit `scale_to_metres` factor.  Use [`DxfImportOptions::from_unit`] with
//! [`DxfUnit::Millimetres`] to import a millimetre drawing without a silent
//! 1000× error.  The default factor is `1.0`, i.e. today's metre behaviour.

use crate::geometry::{Point, Polygon};
use crate::section::Section;
use crate::section_properties::SectionProperties;

/// DXF export options.
#[derive(Debug, Clone)]
pub struct DxfExportOptions {
    /// Layer name for outer boundary
    pub outer_layer: String,
    /// Layer name for holes
    pub hole_layer: String,
    /// Layer name for centroid marker
    pub centroid_layer: String,
    /// Layer name for principal axes
    pub axes_layer: String,
    /// Color for outer boundary (ACI 1-255)
    pub outer_color: DxfColor,
    /// Color for holes
    pub hole_color: DxfColor,
    /// Color for centroid
    pub centroid_color: DxfColor,
    /// Color for axes
    pub axes_color: DxfColor,
    /// Lineweight (0 = default, 1-211 = 0.01-2.11mm)
    pub lineweight: i16,
    /// Include centroid marker
    pub include_centroid: bool,
    /// Include principal axes
    pub include_axes: bool,
    /// Axis length factor (multiple of section height)
    pub axis_length_factor: f64,
    /// Unit: "m", "mm", "cm", "in"
    pub units: String,
    /// Precision for coordinates
    pub precision: usize,
}

impl Default for DxfExportOptions {
    fn default() -> Self {
        Self {
            outer_layer: "SECTION_OUTER".to_string(),
            hole_layer: "SECTION_HOLES".to_string(),
            centroid_layer: "SECTION_CENTROID".to_string(),
            axes_layer: "SECTION_AXES".to_string(),
            outer_color: DxfColor::ByLayer,
            hole_color: DxfColor::ByLayer,
            centroid_color: DxfColor::Red,
            axes_color: DxfColor::Green,
            lineweight: 0,
            include_centroid: true,
            include_axes: true,
            axis_length_factor: 0.5,
            units: "m".to_string(),
            precision: 6,
        }
    }
}

/// DXF color specification.
#[derive(Debug, Clone, Copy)]
pub enum DxfColor {
    ByLayer,
    ByBlock,
    Red,
    Yellow,
    Green,
    Cyan,
    Blue,
    Magenta,
    White,
    Custom(u8),
}

impl DxfColor {
    fn to_aci(&self) -> i16 {
        match self {
            DxfColor::ByLayer => 256,
            DxfColor::ByBlock => 0,
            DxfColor::Red => 1,
            DxfColor::Yellow => 2,
            DxfColor::Green => 3,
            DxfColor::Cyan => 4,
            DxfColor::Blue => 5,
            DxfColor::Magenta => 6,
            DxfColor::White => 7,
            DxfColor::Custom(c) => *c as i16,
        }
    }
}

/// Export a section to DXF format.
pub fn to_dxf(section: &Section, options: DxfExportOptions) -> String {
    let mut dxf = String::new();

    // HEADER section
    dxf.push_str(&header_section(&options));

    // TABLES section (layers)
    dxf.push_str(&tables_section(&options));

    // ENTITIES section
    dxf.push_str("  0\nSECTION\n  2\nENTITIES\n");

    // Outer boundary
    dxf.push_str(&entity_polyline(
        &section.outer.vertices,
        &options.outer_layer,
        options.outer_color,
        options.lineweight,
        true,
        options.precision,
    ));

    // Holes
    for hole in &section.holes {
        dxf.push_str(&entity_polyline(
            &hole.vertices,
            &options.hole_layer,
            options.hole_color,
            options.lineweight,
            true,
            options.precision,
        ));
    }

    // Centroid marker
    if options.include_centroid {
        let props = SectionProperties::from_section(section);
        dxf.push_str(&entity_centroid_marker(&props.centroid, &options));
    }

    // Principal axes
    if options.include_axes {
        let props = SectionProperties::from_section(section);
        dxf.push_str(&entity_principal_axes(&props, &options));
    }

    dxf.push_str("  0\nENDSEC\n  0\nEOF\n");

    dxf
}

fn header_section(options: &DxfExportOptions) -> String {
    let mut s = String::new();
    s.push_str("  0\nSECTION\n  2\nHEADER\n");

    // Units
    let insunits = match options.units.as_str() {
        "mm" => 4,
        "cm" => 5,
        "m" => 6,
        "in" => 1,
        _ => 6,
    };
    s.push_str(&format!("  9\n$INSUNITS\n 70\n{}\n", insunits));

    // Precision
    s.push_str(&format!("  9\n$LUPREC\n 70\n{}\n", options.precision));

    s.push_str("  0\nENDSEC\n");
    s
}

fn tables_section(options: &DxfExportOptions) -> String {
    let mut s = String::new();
    s.push_str("  0\nSECTION\n  2\nTABLES\n");

    // LAYER table
    s.push_str("  0\nTABLE\n  2\nLAYER\n 70\n4\n"); // 4 layers

    for (name, color) in &[
        (&options.outer_layer, options.outer_color),
        (&options.hole_layer, options.hole_color),
        (&options.centroid_layer, options.centroid_color),
        (&options.axes_layer, options.axes_color),
    ] {
        s.push_str("  0\nLAYER\n");
        s.push_str(&format!("  2\n{}\n", name));
        s.push_str(" 70\n     0\n"); // Not frozen/locked
        s.push_str(&format!(" 62\n{}\n", color.to_aci()));
        s.push_str(&format!(" 370\n{}\n", options.lineweight.max(0)));
    }

    s.push_str("  0\nENDTAB\n");
    s.push_str("  0\nENDSEC\n");
    s
}

fn entity_polyline(
    vertices: &[Point],
    layer: &str,
    color: DxfColor,
    lineweight: i16,
    closed: bool,
    precision: usize,
) -> String {
    let mut s = String::new();

    s.push_str("  0\nLWPOLYLINE\n");
    s.push_str(&format!("  8\n{}\n", layer));
    s.push_str(&format!(" 62\n{}\n", color.to_aci()));
    s.push_str(&format!(" 370\n{}\n", lineweight.max(0)));
    s.push_str(" 90\n"); // Number of vertices
    s.push_str(&format!("{}\n", vertices.len()));
    s.push_str(" 70\n"); // Closed flag
    s.push_str(&format!("{}\n", if closed { 1 } else { 0 }));

    let fmt_val = |v: f64| format!("{:.p$e}", v, p = precision);
    for v in vertices {
        s.push_str(" 10\n");
        s.push_str(&format!("{}\n", fmt_val(v.x)));
        s.push_str(" 20\n");
        s.push_str(&format!("{}\n", fmt_val(v.y)));
    }

    s
}

fn entity_centroid_marker(centroid: &Point, options: &DxfExportOptions) -> String {
    let mut s = String::new();
    let size = 0.01; // 10mm marker

    // Crosshair lines
    let points = [
        (centroid.x - size, centroid.y, centroid.x + size, centroid.y),
        (centroid.x, centroid.y - size, centroid.x, centroid.y + size),
    ];

    for (x1, y1, x2, y2) in points {
        s.push_str("  0\nLINE\n");
        s.push_str(&format!("  8\n{}\n", options.centroid_layer));
        s.push_str(&format!(" 62\n{}\n", options.centroid_color.to_aci()));
        s.push_str(&format!(" 10\n{:.6}\n", x1));
        s.push_str(&format!(" 20\n{:.6}\n", y1));
        s.push_str(&format!(" 11\n{:.6}\n", x2));
        s.push_str(&format!(" 21\n{:.6}\n", y2));
    }

    s
}

fn entity_principal_axes(props: &SectionProperties, options: &DxfExportOptions) -> String {
    let mut s = String::new();

    let (_i1, _i2, angle) = props.principal_moments();
    let cx = props.centroid.x;
    let cy = props.centroid.y;

    // Length based on section size
    let length = (props.ix + props.iy).sqrt() * options.axis_length_factor;

    // Principal axis 1 (major)
    let dx1 = angle.cos() * length;
    let dy1 = angle.sin() * length;

    // Principal axis 2 (minor)
    let dx2 = (angle + std::f64::consts::FRAC_PI_2).cos() * length;
    let dy2 = (angle + std::f64::consts::FRAC_PI_2).sin() * length;

    // Axis 1 line
    s.push_str("  0\nLINE\n");
    s.push_str(&format!("  8\n{}\n", options.axes_layer));
    s.push_str(&format!(" 62\n{}\n", options.axes_color.to_aci()));
    s.push_str(" 48\n0.5\n"); // Dashed linetype scale
    s.push_str(&format!(" 10\n{:.6}\n", cx - dx1));
    s.push_str(&format!(" 20\n{:.6}\n", cy - dy1));
    s.push_str(&format!(" 11\n{:.6}\n", cx + dx1));
    s.push_str(&format!(" 21\n{:.6}\n", cy + dy1));

    // Axis 2 line
    s.push_str("  0\nLINE\n");
    s.push_str(&format!("  8\n{}\n", options.axes_layer));
    s.push_str(&format!(" 62\n{}\n", options.axes_color.to_aci()));
    s.push_str(&format!(" 10\n{:.6}\n", cx - dx2));
    s.push_str(&format!(" 20\n{:.6}\n", cy - dy2));
    s.push_str(&format!(" 11\n{:.6}\n", cx + dx2));
    s.push_str(&format!(" 21\n{:.6}\n", cy + dy2));

    // Labels (TEXT entities)
    s.push_str(&entity_text(
        cx + dx1 * 1.1,
        cy + dy1 * 1.1,
        "U",
        0.02,
        &options.axes_layer,
        options.axes_color,
    ));
    s.push_str(&entity_text(
        cx + dx2 * 1.1,
        cy + dy2 * 1.1,
        "V",
        0.02,
        &options.axes_layer,
        options.axes_color,
    ));

    s
}

fn entity_text(x: f64, y: f64, text: &str, height: f64, layer: &str, color: DxfColor) -> String {
    format!(
        "  0\nTEXT\n  8\n{}\n 62\n{}\n 10\n{:.6}\n 20\n{:.6}\n 40\n{:.6}\n  1\n{}\n",
        layer,
        color.to_aci(),
        x,
        y,
        height,
        text
    )
}

// ---------------------------------------------------------------------------
// Import
// ---------------------------------------------------------------------------

/// Tessellation sagitta tolerance, as a fraction of the arc radius.
///
/// The tessellated polyline approximates the true arc with straight chords;
/// the maximum deviation (sagitta) is `ARC_SAGITTA_FRACTION * radius`.  At
/// `0.005` (0.5 %) the mid-chord error is at most 0.5 % of the radius, which
/// needs ~32 chords for a full circle — smooth enough for display and the
/// section properties, coarse enough not to explode the downstream warping
/// FEM (whose cost grows quickly with vertex count).
pub const ARC_SAGITTA_FRACTION: f64 = 0.005;

/// Minimum number of chord segments used to tessellate one arc.
pub const MIN_ARC_SEGMENTS: usize = 2;

/// Maximum number of chord segments used to tessellate one arc.
///
/// A full circle needs ~32 chords at [`ARC_SAGITTA_FRACTION`]; the cap bounds
/// the vertex count for pathological input (a near-2π bulge, or a caller who
/// requests an extremely fine tolerance).
pub const MAX_ARC_SEGMENTS: usize = 512;

/// Relative endpoint-matching tolerance used when chaining entities into loops.
///
/// The effective tolerance is [`CHAIN_RELATIVE_TOLERANCE`] times the larger
/// bounding-box dimension of the imported geometry, so a drawing authored in
/// millimetres and one in metres behave identically.
pub const CHAIN_RELATIVE_TOLERANCE: f64 = 1e-6;

/// A length unit as recorded in a DXF `$INSUNITS` header variable.
///
/// Used to build a [`DxfImportOptions`] with the right metre conversion when
/// the drawing is not already in metres.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DxfUnit {
    /// Unitless — treated as metres.
    Unitless,
    /// Inches (1 in = 0.0254 m).
    Inches,
    /// Feet (1 ft = 0.3048 m).
    Feet,
    /// Millimetres (1 mm = 0.001 m).
    Millimetres,
    /// Centimetres (1 cm = 0.01 m).
    Centimetres,
    /// Metres — the crate's base unit (factor 1.0).
    Metres,
}

impl DxfUnit {
    /// Multiplicative factor converting this unit to metres.
    pub const fn scale_to_metres(self) -> f64 {
        match self {
            DxfUnit::Unitless => 1.0,
            DxfUnit::Inches => 0.0254,
            DxfUnit::Feet => 0.3048,
            DxfUnit::Millimetres => 0.001,
            DxfUnit::Centimetres => 0.01,
            DxfUnit::Metres => 1.0,
        }
    }

    /// Map a DXF `$INSUNITS` code to a unit (returns `None` for codes the
    /// importer does not understand, including `0` = unitless).
    pub fn from_insunits(code: i32) -> Option<Self> {
        match code {
            1 => Some(DxfUnit::Inches),
            2 => Some(DxfUnit::Feet),
            4 => Some(DxfUnit::Millimetres),
            5 => Some(DxfUnit::Centimetres),
            6 => Some(DxfUnit::Metres),
            _ => None,
        }
    }
}

/// Options controlling [`from_dxf_with_options`].
///
/// The defaults reproduce historical behaviour: coordinates are interpreted as
/// metres, arcs are tessellated at [`ARC_SAGITTA_FRACTION`], and chaining uses
/// an automatic tolerance.
#[derive(Debug, Clone, Copy)]
pub struct DxfImportOptions {
    /// Factor applied to every imported coordinate to convert it to metres.
    ///
    /// Default `1.0` (the DXF is in metres, like this crate's own export).
    /// For a millimetre drawing use `0.001`, or
    /// [`DxfImportOptions::from_unit`] with [`DxfUnit::Millimetres`].
    pub scale_to_metres: f64,
    /// Sagitta tolerance as a fraction of arc radius (see
    /// [`ARC_SAGITTA_FRACTION`]).
    pub arc_sagitta_fraction: f64,
    /// Minimum chord count per arc; clamped to at least 1.
    pub min_arc_segments: usize,
    /// Maximum chord count per arc; clamped to at least `min_arc_segments`.
    pub max_arc_segments: usize,
    /// Absolute endpoint-matching tolerance in metres for chaining.
    ///
    /// `0.0` (the default) selects an automatic tolerance of
    /// [`CHAIN_RELATIVE_TOLERANCE`] times the drawing extent.
    pub chain_tolerance: f64,
}

impl Default for DxfImportOptions {
    fn default() -> Self {
        Self {
            scale_to_metres: 1.0,
            arc_sagitta_fraction: ARC_SAGITTA_FRACTION,
            min_arc_segments: MIN_ARC_SEGMENTS,
            max_arc_segments: MAX_ARC_SEGMENTS,
            chain_tolerance: 0.0,
        }
    }
}

impl DxfImportOptions {
    /// Options that convert a drawing authored in `unit` to metres.
    pub fn from_unit(unit: DxfUnit) -> Self {
        Self {
            scale_to_metres: unit.scale_to_metres(),
            ..Self::default()
        }
    }
}

/// Import DXF and extract closed polylines as sections.
///
/// Coordinates are interpreted as **metres** (the crate's base unit, matching
/// [`to_dxf`]).  For a drawing in another unit, or to tune the arc
/// tessellation, use [`from_dxf_with_options`].
///
/// The first closed contour found becomes the section outer boundary and the
/// remainder become holes; callers that need robust outer/hole classification
/// should re-classify (as the GUI does).  DXF entities that are not contour
/// geometry (`TEXT`, `DIMENSION`, isolated axis `LINE`s, …) are ignored, while
/// an `INSERT` block reference — and any chained run of geometry that fails to
/// close — is reported as an error rather than silently dropped.
pub fn from_dxf(dxf_content: &str) -> Result<Vec<Section>, crate::io::DxfImportError> {
    from_dxf_with_options(dxf_content, DxfImportOptions::default())
}

/// Import DXF with explicit [`DxfImportOptions`].
///
/// See [`from_dxf`] for the parsing rules; this entry point adds an explicit
/// unit scale and tessellation/chaining controls.
pub fn from_dxf_with_options(
    dxf_content: &str,
    options: DxfImportOptions,
) -> Result<Vec<Section>, crate::io::DxfImportError> {
    use crate::io::DxfImportError;

    let pairs = pair_lines(dxf_content);
    let scale = options.scale_to_metres;

    // Already-closed contours (closed LWPOLYLINE/POLYLINE, CIRCLE, or a run of
    // entities that chains closed) and open runs awaiting chaining.
    let mut closed_loops: Vec<Vec<Point>> = Vec::new();
    let mut open_chains: Vec<Vec<Point>> = Vec::new();

    let mut i = 0;
    while i < pairs.len() {
        if pairs[i].0 != "0" {
            i += 1;
            continue;
        }
        let etype = pairs[i].1.to_ascii_uppercase();
        match etype.as_str() {
            "LWPOLYLINE" => {
                let end = next_entity(&pairs, i + 1);
                let (verts, closed) = parse_lwpolyline(&pairs[i + 1..end]);
                let pts = scale_points(tessellate_vertices(&verts, closed, &options), scale);
                push_contour(&mut closed_loops, &mut open_chains, pts, closed);
                i = end;
            }
            "POLYLINE" => {
                let (closed, mut k) = parse_polyline_header(&pairs, i + 1);
                let mut verts: Vec<Vertex> = Vec::new();
                while k < pairs.len() && pairs[k].0 == "0" {
                    match pairs[k].1.to_ascii_uppercase().as_str() {
                        "VERTEX" => {
                            let end = next_entity(&pairs, k + 1);
                            if let Some(v) = parse_vertex(&pairs[k + 1..end]) {
                                verts.push(v);
                            }
                            k = end;
                        }
                        "SEQEND" => {
                            k = next_entity(&pairs, k + 1);
                            break;
                        }
                        _ => break,
                    }
                }
                let pts = scale_points(tessellate_vertices(&verts, closed, &options), scale);
                push_contour(&mut closed_loops, &mut open_chains, pts, closed);
                i = k;
            }
            "ARC" => {
                let end = next_entity(&pairs, i + 1);
                let f = collect_fields(&pairs[i + 1..end]);
                if let (Some(cx), Some(cy), Some(r), Some(a0), Some(a1)) =
                    (f.x, f.y, f.r, f.a0, f.a1)
                {
                    if let Some(pts) = tessellate_arc_entity(cx, cy, r, a0, a1, &options) {
                        open_chains.push(scale_points(pts, scale));
                    }
                }
                i = end;
            }
            "CIRCLE" => {
                let end = next_entity(&pairs, i + 1);
                let f = collect_fields(&pairs[i + 1..end]);
                if let (Some(cx), Some(cy), Some(r)) = (f.x, f.y, f.r) {
                    if r.is_finite() && r > 0.0 {
                        let pts = tessellate_arc(cx, cy, r, 0.0, 360.0, &options);
                        closed_loops.push(scale_points(pts, scale));
                    }
                }
                i = end;
            }
            "LINE" => {
                let end = next_entity(&pairs, i + 1);
                let f = collect_fields(&pairs[i + 1..end]);
                if let (Some(x1), Some(y1), Some(x2), Some(y2)) = (f.x, f.y, f.x2, f.y2) {
                    open_chains.push(scale_points(
                        vec![Point::new(x1, y1), Point::new(x2, y2)],
                        scale,
                    ));
                }
                i = end;
            }
            "INSERT" => {
                return Err(DxfImportError::ParseError(
                    "INSERT (block reference) entities are not supported by the DXF importer; \
                     explode the block before exporting"
                        .to_string(),
                ));
            }
            _ => {
                // TEXT, DIMENSION, SOLID, ENDSEC, … — not contour geometry.
                i = next_entity(&pairs, i + 1);
            }
        }
    }

    // Chain endpoint-sharing runs into closed loops.
    let extent = drawing_extent(&closed_loops, &open_chains);
    let tol = if options.chain_tolerance > 0.0 {
        options.chain_tolerance
    } else {
        (extent * CHAIN_RELATIVE_TOLERANCE).max(1e-12)
    };
    let (chained_loops, leftover) = chain_and_close(open_chains, tol);

    // A leftover run of >2 points is a contour that almost closed — report it.
    // Isolated 2-point runs are construction/axis lines and are ignored.
    let partials = leftover.iter().filter(|c| c.len() > 2).count();
    if partials > 0 {
        return Err(DxfImportError::ParseError(format!(
            "open geometry: {partials} chained run(s) could not be closed into a loop \
             (check for a missing segment or a gap larger than the chaining tolerance)"
        )));
    }

    let mut loops = closed_loops;
    loops.extend(chained_loops);

    let polygons: Vec<Polygon> = loops.iter().filter_map(|l| make_polygon(l)).collect();
    if polygons.is_empty() {
        return Err(DxfImportError::NoClosedPolylines);
    }

    // First contour = outer, rest = holes (callers needing robust classification
    // re-derive it; see the GUI's classify_loops).
    let mut iter = polygons.into_iter();
    let outer = iter.next().expect("non-empty");
    let holes = iter.collect();
    Ok(vec![Section::new(outer, holes)])
}

/// A polyline vertex as read from a DXF (`x`, `y`, and the bulge of the segment
/// that leaves this vertex towards the next).
#[derive(Debug, Clone, Copy)]
struct Vertex {
    x: f64,
    y: f64,
    bulge: f64,
}

/// Single-valued entity fields (used for `ARC`, `CIRCLE`, `LINE`).
#[derive(Default)]
struct Fields {
    x: Option<f64>,
    y: Option<f64>,
    x2: Option<f64>,
    y2: Option<f64>,
    r: Option<f64>,
    a0: Option<f64>,
    a1: Option<f64>,
}

/// Pair up a DXF's flat code/value line stream.
///
/// A dangling trailing code line is ignored rather than causing a hard error.
fn pair_lines(dxf: &str) -> Vec<(&str, &str)> {
    let mut pairs = Vec::new();
    let mut it = dxf.lines();
    while let Some(code) = it.next() {
        match it.next() {
            Some(value) => pairs.push((code.trim(), value.trim())),
            None => break,
        }
    }
    pairs
}

/// Index of the next `0`-code line at or after `from` (or `pairs.len()`).
fn next_entity(pairs: &[(&str, &str)], from: usize) -> usize {
    let mut k = from;
    while k < pairs.len() {
        if pairs[k].0 == "0" {
            return k;
        }
        k += 1;
    }
    pairs.len()
}

/// Read the single-valued fields of an entity body.
fn collect_fields(body: &[(&str, &str)]) -> Fields {
    let mut f = Fields::default();
    for (code, value) in body {
        let parsed = value.parse::<f64>().ok();
        match *code {
            "10" => f.x = parsed,
            "20" => f.y = parsed,
            "11" => f.x2 = parsed,
            "21" => f.y2 = parsed,
            "40" => f.r = parsed,
            "50" => f.a0 = parsed,
            "51" => f.a1 = parsed,
            _ => {}
        }
    }
    f
}

/// Parse an `LWPOLYLINE` body (inline `10`/`20`/`42` per vertex) into
/// vertices and its closed flag (group code `70`, bit 1).
fn parse_lwpolyline(body: &[(&str, &str)]) -> (Vec<Vertex>, bool) {
    let mut verts: Vec<Vertex> = Vec::new();
    let mut closed = false;
    for (code, value) in body {
        match *code {
            "10" => verts.push(Vertex {
                x: value.parse().unwrap_or(f64::NAN),
                y: f64::NAN,
                bulge: 0.0,
            }),
            "20" => {
                if let Some(v) = verts.last_mut() {
                    if let Ok(y) = value.parse() {
                        v.y = y;
                    }
                }
            }
            "42" => {
                if let Some(v) = verts.last_mut() {
                    if let Ok(b) = value.parse() {
                        v.bulge = b;
                    }
                }
            }
            "70" => {
                if let Ok(flags) = value.parse::<i32>() {
                    closed = flags & 1 != 0;
                }
            }
            _ => {}
        }
    }
    verts.retain(|v| v.x.is_finite() && v.y.is_finite());
    (verts, closed)
}

/// Read a `POLYLINE` header: its closed flag and the index just past the header
/// (the first following `VERTEX`/`SEQEND`).
fn parse_polyline_header(pairs: &[(&str, &str)], from: usize) -> (bool, usize) {
    let end = next_entity(pairs, from);
    let mut closed = false;
    for (code, value) in &pairs[from..end] {
        if *code == "70" {
            if let Ok(flags) = value.parse::<i32>() {
                closed = flags & 1 != 0;
            }
        }
    }
    (closed, end)
}

/// Parse one old-style `VERTEX` body.
fn parse_vertex(body: &[(&str, &str)]) -> Option<Vertex> {
    let f = collect_fields(body);
    let mut bulge = 0.0;
    for (code, value) in body {
        if *code == "42" {
            if let Ok(b) = value.parse() {
                bulge = b;
            }
        }
    }
    match (f.x, f.y) {
        (Some(x), Some(y)) if x.is_finite() && y.is_finite() => Some(Vertex { x, y, bulge }),
        _ => None,
    }
}

/// Scale every coordinate by `s`.
fn scale_points(points: Vec<Point>, s: f64) -> Vec<Point> {
    if s == 1.0 {
        points
    } else {
        points
            .into_iter()
            .map(|p| Point::new(p.x * s, p.y * s))
            .collect()
    }
}

/// Route a tessellated contour to the closed-loop or open-chain bucket.
fn push_contour(
    closed: &mut Vec<Vec<Point>>,
    open: &mut Vec<Vec<Point>>,
    pts: Vec<Point>,
    is_closed: bool,
) {
    if pts.len() < 2 {
        return;
    }
    if is_closed {
        closed.push(pts);
    } else {
        open.push(pts);
    }
}

/// Largest bounding-box dimension across all collected points (0 if none).
fn drawing_extent(closed: &[Vec<Point>], open: &[Vec<Point>]) -> f64 {
    let (mut min_x, mut max_x, mut min_y, mut max_y) = (
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
    );
    for p in closed.iter().chain(open.iter()).flatten() {
        min_x = min_x.min(p.x);
        max_x = max_x.max(p.x);
        min_y = min_y.min(p.y);
        max_y = max_y.max(p.y);
    }
    if !min_x.is_finite() {
        return 0.0;
    }
    (max_x - min_x).max(max_y - min_y)
}

/// Number of chord segments needed for an arc of total angle `theta_abs`
/// (radians) at the configured sagitta fraction, clamped to the configured
/// bounds.  Independent of radius because the tolerance is relative.
fn segment_count(theta_abs: f64, options: &DxfImportOptions) -> usize {
    let frac = options.arc_sagitta_fraction.clamp(1e-9, 1.0);
    // Sagitta s = R(1 - cos(alpha/2)); with s = frac*R, alpha = 2*acos(1-frac).
    let alpha = 2.0 * (1.0 - frac).acos();
    let min = options.min_arc_segments.max(1);
    let max = options.max_arc_segments.max(min);
    if !theta_abs.is_finite() || theta_abs <= 0.0 || alpha <= 0.0 {
        return min;
    }
    let n = (theta_abs / alpha).ceil();
    let n = if n.is_finite() && n >= 1.0 {
        n as usize
    } else {
        max
    };
    n.clamp(min, max)
}

/// Tessellate a circular arc into a polyline of `n + 1` points.
///
/// Angles are in degrees; `sweep_deg` is signed (positive = counter-clockwise).
fn tessellate_arc(
    cx: f64,
    cy: f64,
    radius: f64,
    start_deg: f64,
    sweep_deg: f64,
    options: &DxfImportOptions,
) -> Vec<Point> {
    let theta = sweep_deg.to_radians();
    let n = segment_count(theta.abs(), options);
    let a0 = start_deg.to_radians();
    let mut pts = Vec::with_capacity(n + 1);
    for k in 0..=n {
        let a = a0 + theta * (k as f64) / (n as f64);
        pts.push(Point::new(cx + radius * a.cos(), cy + radius * a.sin()));
    }
    pts
}

/// Build an `ARC` entity's polyline from its raw fields; `None` if degenerate.
fn tessellate_arc_entity(
    cx: f64,
    cy: f64,
    r: f64,
    a0: f64,
    a1: f64,
    options: &DxfImportOptions,
) -> Option<Vec<Point>> {
    if !r.is_finite() || r <= 0.0 || !a0.is_finite() || !a1.is_finite() {
        return None;
    }
    let raw = a1 - a0;
    if raw.abs() < 1e-9 {
        // Zero-length arc: nothing to contribute.
        return None;
    }
    let mut sweep = raw.rem_euclid(360.0);
    if sweep < 1e-9 {
        // A full turn (e.g. start 0 / end 360) normalises to 360.
        sweep = 360.0;
    }
    Some(tessellate_arc(cx, cy, r, a0, sweep, options))
}

/// Tessellate a polyline described by vertices carrying bulges.
///
/// Each segment from vertex `i` to `i + 1` is a circular arc when
/// `bulge = tan(theta / 4)` is non-zero (`theta` is the signed included angle,
/// positive = counter-clockwise), otherwise a straight chord.
fn tessellate_vertices(verts: &[Vertex], closed: bool, options: &DxfImportOptions) -> Vec<Point> {
    let n = verts.len();
    if n == 0 {
        return Vec::new();
    }
    let seg_count = if closed { n } else { n - 1 };
    let mut out = Vec::new();
    out.push(Point::new(verts[0].x, verts[0].y));
    for i in 0..seg_count {
        let j = (i + 1) % n;
        let p0 = Point::new(verts[i].x, verts[i].y);
        let p1 = Point::new(verts[j].x, verts[j].y);
        append_bulge_segment(&mut out, p0, p1, verts[i].bulge, options);
    }
    out
}

/// Append the interior points of one segment (from `p0` towards `p1`, ending at
/// `p1`) to `out`.  `p0` itself must already be present.
fn append_bulge_segment(
    out: &mut Vec<Point>,
    p0: Point,
    p1: Point,
    bulge: f64,
    options: &DxfImportOptions,
) {
    let theta = 4.0 * bulge.atan();
    if bulge.abs() < 1e-12 || !theta.is_finite() || theta.abs() < 1e-12 {
        out.push(p1);
        return;
    }

    let dx = p1.x - p0.x;
    let dy = p1.y - p0.y;
    let chord = (dx * dx + dy * dy).sqrt();
    if chord < 1e-15 {
        // Zero-length chord with a bulge is degenerate; drop it.
        return;
    }

    let n = segment_count(theta.abs(), options);
    let half = theta / 2.0;
    let r = chord / (2.0 * half.sin()); // signed radius
    let mid = Point::new((p0.x + p1.x) / 2.0, (p0.y + p1.y) / 2.0);
    let (ux, uy) = (dx / chord, dy / chord);
    // Left normal of the chord; centre sits `r*cos(half)` along it.
    let off = r * half.cos();
    let center = Point::new(mid.x - uy * off, mid.y + ux * off);
    let radius = r.abs();

    let phi0 = (p0.y - center.y).atan2(p0.x - center.x);
    for k in 1..=n {
        let a = phi0 + theta * (k as f64) / (n as f64);
        out.push(Point::new(
            center.x + radius * a.cos(),
            center.y + radius * a.sin(),
        ));
    }
}

/// Merge endpoint-sharing open chains, then split into closed loops and the
/// leftover open runs.
fn chain_and_close(mut chains: Vec<Vec<Point>>, tol: f64) -> (Vec<Vec<Point>>, Vec<Vec<Point>>) {
    loop {
        let mut merged = false;
        'outer: for i in 0..chains.len() {
            if is_closed_chain(&chains[i], tol) {
                continue;
            }
            for j in (i + 1)..chains.len() {
                if let Some(joined) = join_chains(&chains[i], &chains[j], tol) {
                    chains[i] = joined;
                    chains.remove(j);
                    merged = true;
                    break 'outer;
                }
            }
        }
        if !merged {
            break;
        }
    }

    let mut loops = Vec::new();
    let mut open = Vec::new();
    for c in chains {
        if c.len() >= 3 && is_closed_chain(&c, tol) {
            loops.push(c);
        } else {
            open.push(c);
        }
    }
    (loops, open)
}

/// Whether a chain's two endpoints coincide within `tol`.
fn is_closed_chain(c: &[Point], tol: f64) -> bool {
    c.len() >= 2 && points_close(c[0], *c.last().unwrap(), tol)
}

/// Endpoint distance within `tol`.
fn points_close(a: Point, b: Point, tol: f64) -> bool {
    (a.x - b.x).hypot(a.y - b.y) <= tol
}

/// Join two open chains at any coincident endpoint pair; `None` if they do not
/// share an endpoint.
fn join_chains(a: &[Point], b: &[Point], tol: f64) -> Option<Vec<Point>> {
    if a.is_empty() || b.is_empty() {
        return None;
    }
    let (af, al) = (a[0], *a.last().unwrap());
    let (bf, bl) = (b[0], *b.last().unwrap());

    if points_close(al, bf, tol) {
        return Some(concat(a, &b[1..]));
    }
    if points_close(al, bl, tol) {
        return Some(concat(
            a,
            &b[..b.len() - 1].iter().rev().copied().collect::<Vec<_>>(),
        ));
    }
    if points_close(af, bl, tol) {
        return Some(concat(b, &a[1..]));
    }
    if points_close(af, bf, tol) {
        let rev_b: Vec<Point> = b.iter().rev().copied().collect();
        return Some(concat(&rev_b, &a[1..]));
    }
    None
}

/// Concatenate a chain with the tail of another.
fn concat(head: &[Point], tail: &[Point]) -> Vec<Point> {
    let mut v = Vec::with_capacity(head.len() + tail.len());
    v.extend_from_slice(head);
    v.extend_from_slice(tail);
    v
}

/// Build a `Polygon` from a loop, or `None` if it is degenerate (so the
/// panicking [`Polygon::new`] is never reached from the import path).
fn make_polygon(pts: &[Point]) -> Option<Polygon> {
    let mut dedup: Vec<Point> = Vec::with_capacity(pts.len());
    for p in pts {
        if !p.x.is_finite() || !p.y.is_finite() {
            return None;
        }
        if dedup.last().map_or(true, |q| *q != *p) {
            dedup.push(*p);
        }
    }
    if dedup.len() > 1 && dedup[0] == *dedup.last().unwrap() {
        dedup.pop();
    }
    if dedup.len() < 3 {
        return None;
    }
    // Shoelace area guard (> Polygon::new's EPSILON floor) so its assert holds.
    let mut area2 = 0.0;
    for i in 0..dedup.len() {
        let a = dedup[i];
        let b = dedup[(i + 1) % dedup.len()];
        area2 += a.x * b.y - b.x * a.y;
    }
    if (area2 * 0.5).abs() <= 1e-12 {
        return None;
    }
    Some(Polygon::new(dedup))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::{Point, Polygon};
    use crate::section::Section;
    use crate::section_library::ParametricSection;
    use crate::section_library::steel::ISection;

    #[test]
    fn dxf_export_i_section() {
        let i = ISection::from_designation("IPE300").unwrap();
        let section = i.build();

        let dxf = to_dxf(&section, DxfExportOptions::default());

        assert!(dxf.contains("SECTION"));
        assert!(dxf.contains("HEADER"));
        assert!(dxf.contains("TABLES"));
        assert!(dxf.contains("ENTITIES"));
        assert!(dxf.contains("LWPOLYLINE"));
        assert!(dxf.contains("SECTION_OUTER"));
        assert!(dxf.contains("ENDSEC"));
        assert!(dxf.contains("EOF"));
    }

    #[test]
    fn dxf_with_holes() {
        let outer = Polygon::new(vec![
            Point::new(-0.1, -0.1),
            Point::new(0.1, -0.1),
            Point::new(0.1, 0.1),
            Point::new(-0.1, 0.1),
        ]);
        let hole = Polygon::new(vec![
            Point::new(-0.02, -0.02),
            Point::new(-0.02, 0.02),
            Point::new(0.02, 0.02),
            Point::new(0.02, -0.02),
        ]);
        let section = Section::new(outer, vec![hole]);

        let dxf = to_dxf(&section, DxfExportOptions::default());

        // Should have 2 polylines
        let polyline_count = dxf.matches("LWPOLYLINE").count();
        assert_eq!(polyline_count, 2);
    }

    #[test]
    fn dxf_layers() {
        let i = ISection::from_designation("IPE300").unwrap();
        let section = i.build();

        let options = DxfExportOptions {
            outer_layer: "MY_OUTER".to_string(),
            hole_layer: "MY_HOLES".to_string(),
            ..Default::default()
        };

        let dxf = to_dxf(&section, options);

        assert!(dxf.contains("MY_OUTER"));
        assert!(dxf.contains("MY_HOLES"));
    }

    // --- import regression tests -------------------------------------------

    /// Regression for the off-by-one that made `from_dxf` reject the crate's own
    /// output: the parser started at the entity *value* line and then mis-paired
    /// the following code/value lines, consuming the `370` lineweight `0` as an
    /// "end of entity" code.
    #[test]
    fn dxf_self_roundtrip_preserves_contours() {
        let i = ISection::from_designation("IPE300").unwrap();
        let section = i.build();

        let dxf = to_dxf(&section, DxfExportOptions::default());
        let imported = from_dxf(&dxf).expect("crate DXF output must be importable");

        assert_eq!(imported.len(), 1);
        let got = &imported[0];
        assert_eq!(
            got.outer.vertices.len(),
            section.outer.vertices.len(),
            "outer vertex count"
        );
        assert_eq!(got.holes.len(), section.holes.len(), "hole count");

        let a0 = section.area();
        let a1 = got.area();
        assert!((a1 - a0).abs() / a0 < 1e-6, "area {a1} vs {a0}");

        let (x0a, x1a, y0a, y1a) = section.bounds();
        let (x0b, x1b, y0b, y1b) = got.bounds();
        let tol = 1e-6;
        assert!((x0a - x0b).abs() < tol, "min_x");
        assert!((x1a - x1b).abs() < tol, "max_x");
        assert!((y0a - y0b).abs() < tol, "min_y");
        assert!((y1a - y1b).abs() < tol, "max_y");
    }

    #[test]
    fn dxf_self_roundtrip_with_holes() {
        let outer = Polygon::new(vec![
            Point::new(-0.1, -0.1),
            Point::new(0.1, -0.1),
            Point::new(0.1, 0.1),
            Point::new(-0.1, 0.1),
        ]);
        let hole = Polygon::new(vec![
            Point::new(-0.02, -0.02),
            Point::new(-0.02, 0.02),
            Point::new(0.02, 0.02),
            Point::new(0.02, -0.02),
        ]);
        let section = Section::new(outer, vec![hole]);

        let dxf = to_dxf(&section, DxfExportOptions::default());
        let imported = from_dxf(&dxf).expect("DXF with holes must import");

        assert_eq!(imported[0].holes.len(), 1);
        assert!((imported[0].area() - section.area()).abs() < 1e-12);
    }

    /// Four straight sides carrying a 90° bulge each: a rounded square whose
    /// area is the unit square plus four circular segments.
    #[test]
    fn dxf_bulge_rounded_rectangle() {
        let b = (std::f64::consts::FRAC_PI_4 / 2.0).tan(); // tan(pi/8): 90° corner
        let dxf = format!(
            "  0\nSECTION\n  2\nENTITIES\n\
             0\nLWPOLYLINE\n  8\n0\n 90\n4\n 70\n1\n\
             10\n0.0\n 20\n0.0\n 42\n{b}\n\
             10\n1.0\n 20\n0.0\n 42\n{b}\n\
             10\n1.0\n 20\n1.0\n 42\n{b}\n\
             10\n0.0\n 20\n1.0\n 42\n{b}\n\
             0\nENDSEC\n  0\nEOF\n"
        );

        let imported = from_dxf(&dxf).expect("bulged polyline must import");
        let poly = &imported[0].outer;

        // Analytic area: unit square + 4 quarter-circle segments (r = 1/sqrt2).
        let r = 1.0 / 2.0_f64.sqrt();
        let seg = 0.5 * r * r * (std::f64::consts::FRAC_PI_2 - 1.0);
        let expected = 1.0 + 4.0 * seg;

        // ~8 chords per 90° corner at the 0.5 % sagitta rule.
        let n = poly.vertices.len();
        assert!((24..=48).contains(&n), "unexpected vertex count {n}");
        let area = poly.area();
        assert!(
            (area - expected).abs() / expected < 0.01,
            "rounded-rect area {area} vs {expected}"
        );
        // Bulges point outward, so the rounded square is strictly larger than
        // the straight-sided square.
        assert!(area > 1.0);
    }

    /// Two `ARC` entities sharing endpoints chain into a closed circle.
    #[test]
    fn dxf_arc_entities_chain_into_circle() {
        let dxf = "  0\nSECTION\n  2\nENTITIES\n\
             0\nARC\n 10\n0.0\n 20\n0.0\n 40\n1.0\n 50\n0.0\n 51\n180.0\n\
             0\nARC\n 10\n0.0\n 20\n0.0\n 40\n1.0\n 50\n180.0\n 51\n360.0\n\
             0\nENDSEC\n  0\nEOF\n";

        let imported = from_dxf(dxf).expect("two arcs must chain into a circle");
        let area = imported[0].outer.area();
        assert!(
            (area - std::f64::consts::PI).abs() / std::f64::consts::PI < 0.01,
            "arc circle area {area} vs pi"
        );
    }

    #[test]
    fn dxf_circle_entity() {
        let dxf = "  0\nSECTION\n  2\nENTITIES\n\
             0\nCIRCLE\n 10\n0.0\n 20\n0.0\n 40\n1.0\n\
             0\nENDSEC\n  0\nEOF\n";

        let imported = from_dxf(dxf).expect("circle must import");
        let poly = &imported[0].outer;
        let n = poly.vertices.len();
        assert!((24..=48).contains(&n), "unexpected circle vertex count {n}");
        let area = poly.area();
        assert!(
            (area - std::f64::consts::PI).abs() / std::f64::consts::PI < 0.01,
            "circle area {area} vs pi"
        );
    }

    /// Separate `LINE` entities that share endpoints chain into one loop.
    #[test]
    fn dxf_lines_chain_into_closed_loop() {
        let dxf = "  0\nSECTION\n  2\nENTITIES\n\
             0\nLINE\n 10\n0.0\n 20\n0.0\n 11\n1.0\n 21\n0.0\n\
             0\nLINE\n 10\n1.0\n 20\n0.0\n 11\n1.0\n 21\n1.0\n\
             0\nLINE\n 10\n1.0\n 20\n1.0\n 11\n0.0\n 21\n1.0\n\
             0\nLINE\n 10\n0.0\n 20\n1.0\n 11\n0.0\n 21\n0.0\n\
             0\nENDSEC\n  0\nEOF\n";

        let imported = from_dxf(dxf).expect("square of lines must chain closed");
        assert_eq!(imported[0].outer.vertices.len(), 4);
        assert!((imported[0].outer.area() - 1.0).abs() < 1e-9);
    }

    /// Chained geometry that cannot close is reported, not silently dropped.
    #[test]
    fn dxf_unclosed_geometry_is_an_error() {
        let dxf = "  0\nSECTION\n  2\nENTITIES\n\
             0\nLINE\n 10\n0.0\n 20\n0.0\n 11\n1.0\n 21\n0.0\n\
             0\nLINE\n 10\n1.0\n 20\n0.0\n 11\n1.0\n 21\n1.0\n\
             0\nLINE\n 10\n1.0\n 20\n1.0\n 11\n0.0\n 21\n1.0\n\
             0\nENDSEC\n  0\nEOF\n";

        let err = from_dxf(dxf).expect_err("open run must be rejected");
        let msg = err.to_string();
        assert!(msg.contains("open"), "unexpected message: {msg}");
    }

    /// Isolated axis/centroid `LINE`s (no shared endpoints) are ignored.
    #[test]
    fn dxf_isolated_axis_lines_are_ignored() {
        let dxf = "  0\nSECTION\n  2\nENTITIES\n\
             0\nLWPOLYLINE\n  8\n0\n 90\n4\n 70\n1\n\
             10\n0.0\n 20\n0.0\n 10\n1.0\n 20\n0.0\n\
             10\n1.0\n 20\n1.0\n 10\n0.0\n 20\n1.0\n\
             0\nLINE\n 10\n-0.01\n 20\n0.0\n 11\n0.01\n 21\n0.0\n\
             0\nLINE\n 10\n0.0\n 20\n-0.01\n 11\n0.0\n 21\n0.01\n\
             0\nENDSEC\n  0\nEOF\n";

        let imported = from_dxf(dxf).expect("axis lines must be ignored");
        assert_eq!(imported[0].outer.vertices.len(), 4);
        assert!((imported[0].outer.area() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn dxf_insert_is_reported_as_unsupported() {
        let dxf = "  0\nSECTION\n  2\nENTITIES\n\
             0\nINSERT\n  2\nMYBLOCK\n 10\n0.0\n 20\n0.0\n\
             0\nENDSEC\n  0\nEOF\n";

        let err = from_dxf(dxf).expect_err("INSERT must be unsupported");
        assert!(err.to_string().contains("INSERT"), "{err}");
    }

    /// A millimetre drawing must be scaled explicitly, not silently mis-read.
    #[test]
    fn dxf_units_scale_is_explicit() {
        // 1000 mm × 1000 mm square.
        let dxf = "  0\nSECTION\n  2\nENTITIES\n\
             0\nLWPOLYLINE\n  8\n0\n 90\n4\n 70\n1\n\
             10\n0.0\n 20\n0.0\n 10\n1000.0\n 20\n0.0\n\
             10\n1000.0\n 20\n1000.0\n 10\n0.0\n 20\n1000.0\n\
             0\nENDSEC\n  0\nEOF\n";

        // Default: metres — the same numbers interpreted as a 1000 m square.
        let as_metres = from_dxf(dxf).unwrap();
        assert!((as_metres[0].area() - 1.0e6).abs() < 1.0);

        // Explicit millimetre conversion → 1 m².
        let as_mm =
            from_dxf_with_options(dxf, DxfImportOptions::from_unit(DxfUnit::Millimetres)).unwrap();
        assert!((as_mm[0].area() - 1.0).abs() < 1e-9);

        assert_eq!(DxfUnit::from_insunits(4), Some(DxfUnit::Millimetres));
        assert_eq!(DxfUnit::from_insunits(6), Some(DxfUnit::Metres));
        assert_eq!(DxfUnit::from_insunits(99), None);
    }
}
