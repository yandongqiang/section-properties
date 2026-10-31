//! Minimal IFC (ISO 16739) STEP-file importer/exporter (P35).
//!
//! Handles IfcBeam / IfcColumn with IfcExtrudedAreaSolid geometry,
//! IfcRectangleProfileDef / IfcIShapeProfileDef sections, and IfcMaterial.
//! No external dependencies — the STEP physical file (ISO 10303-21) is
//! parsed directly.

use std::collections::HashMap;
use std::fmt::Write;

use structural_model::{MaterialId, SectionId};
use viewport_poc::edit_model::{EditModel, MemberId, NodeId};

// ── STEP value tree ───────────────────────────────────────────────────

/// A parsed STEP parameter value.
#[derive(Debug, Clone, PartialEq)]
enum StepValue {
    /// Entity reference `#id`.
    Ref(u32),
    /// String literal `'text'`.
    Str(String),
    /// Enumeration `.ENUM.`.
    Enum(String),
    /// `$` (null / not provided).
    Null,
    /// Ordered list `(a, b, …)`.
    List(Vec<StepValue>),
    /// Real number.
    Real(f64),
    /// Integer.
    Int(i64),
}

impl StepValue {
    fn as_ref(&self) -> Option<u32> {
        match self {
            StepValue::Ref(id) => Some(*id),
            _ => None,
        }
    }
    fn as_str(&self) -> Option<&str> {
        match self {
            StepValue::Str(s) => Some(s),
            _ => None,
        }
    }
    fn as_real(&self) -> Option<f64> {
        match self {
            StepValue::Real(r) => Some(*r),
            StepValue::Int(i) => Some(*i as f64),
            _ => None,
        }
    }
    fn as_list(&self) -> Option<&[StepValue]> {
        match self {
            StepValue::List(v) => Some(v),
            _ => None,
        }
    }
}

/// A parsed STEP entity: `#id = NAME(args);`.
#[derive(Debug, Clone)]
struct StepEntity {
    id: u32,
    name: String,
    args: Vec<StepValue>,
}

// ── STEP parser ───────────────────────────────────────────────────────

/// Parse a STEP physical file into a list of entities.
fn parse_step(text: &str) -> Vec<StepEntity> {
    let data = extract_data_section(text);
    let mut entities = Vec::new();
    let mut chars = data.chars().peekable();
    while let Some(&c) = chars.peek() {
        if c == '#' {
            if let Some(e) = parse_entity(&mut chars) {
                entities.push(e);
            }
        } else {
            chars.next();
        }
    }
    entities
}

/// Extract the DATA; … ENDSEC; section body.
fn extract_data_section(text: &str) -> &str {
    let start = text.find("DATA;").map(|i| i + 5);
    if let Some(s) = start {
        let end = text[s..].find("ENDSEC;").map(|i| s + i).unwrap_or(text.len());
        &text[s..end]
    } else {
        text
    }
}

/// Parse one entity starting at `#`.
fn parse_entity(chars: &mut std::iter::Peekable<std::str::Chars>) -> Option<StepEntity> {
    chars.next(); // consume '#'
    let id = parse_number(chars)? as u32;
    skip_ws(chars);
    if chars.next() != Some('=') {
        return None;
    }
    skip_ws(chars);
    let name = parse_name(chars)?;
    skip_ws(chars);
    if chars.next() != Some('(') {
        return None;
    }
    let args = parse_args(chars);
    skip_ws(chars);
    while chars.peek().is_some_and(|&c| c != ';' && c != '\n') {
        chars.next();
    }
    chars.next(); // consume ';' or '\n'
    Some(StepEntity { id, name, args })
}

fn skip_ws(chars: &mut std::iter::Peekable<std::str::Chars>) {
    while chars.peek().is_some_and(|&c| c.is_whitespace()) {
        chars.next();
    }
}

fn parse_number(chars: &mut std::iter::Peekable<std::str::Chars>) -> Option<f64> {
    let mut s = String::new();
    while let Some(&c) = chars.peek() {
        if c.is_ascii_digit() || c == '.' || c == '-' || c == '+' || c == 'e' || c == 'E' {
            s.push(c);
            chars.next();
        } else {
            break;
        }
    }
    s.parse().ok()
}

fn parse_name(chars: &mut std::iter::Peekable<std::str::Chars>) -> Option<String> {
    let mut s = String::new();
    while let Some(&c) = chars.peek() {
        if c.is_ascii_alphanumeric() || c == '_' {
            s.push(c);
            chars.next();
        } else {
            break;
        }
    }
    if s.is_empty() { None } else { Some(s) }
}

fn parse_args(chars: &mut std::iter::Peekable<std::str::Chars>) -> Vec<StepValue> {
    let mut args = Vec::new();
    loop {
        skip_ws(chars);
        match chars.peek() {
            Some(&')') => {
                chars.next();
                break;
            }
            None => break,
            _ => {
                args.push(parse_value(chars));
                skip_ws(chars);
                if chars.peek() == Some(&',') {
                    chars.next();
                }
            }
        }
    }
    args
}

fn parse_value(chars: &mut std::iter::Peekable<std::str::Chars>) -> StepValue {
    skip_ws(chars);
    match chars.peek() {
        Some(&'#') => {
            chars.next();
            let n = parse_number(chars).unwrap_or(0.0) as u32;
            StepValue::Ref(n)
        }
        Some('\'') => {
            chars.next();
            let mut s = String::new();
            while let Some(&c) = chars.peek() {
                if c == '\'' {
                    chars.next();
                    if chars.peek() == Some(&'\'') {
                        s.push('\'');
                        chars.next();
                    } else {
                        break;
                    }
                } else {
                    s.push(c);
                    chars.next();
                }
            }
            StepValue::Str(s)
        }
        Some(&'.') => {
            chars.next();
            let mut s = String::new();
            while let Some(&c) = chars.peek() {
                if c == '.' {
                    chars.next();
                    break;
                }
                s.push(c);
                chars.next();
            }
            StepValue::Enum(s)
        }
        Some(&'$') => {
            chars.next();
            StepValue::Null
        }
        Some(&'(') => {
            chars.next();
            let list = parse_args(chars);
            StepValue::List(list)
        }
        _ => {
            let n = parse_number(chars);
            match n {
                Some(f) if f.fract() == 0.0 && f.abs() < 1e18 => StepValue::Int(f as i64),
                Some(f) => StepValue::Real(f),
                None => {
                    chars.next();
                    StepValue::Null
                }
            }
        }
    }
}

// ── Entity lookup ─────────────────────────────────────────────────────

type EntityMap = HashMap<u32, StepEntity>;

fn build_map(entities: &[StepEntity]) -> EntityMap {
    entities.iter().map(|e| (e.id, e.clone())).collect()
}

/// Get the coordinates from an IfcCartesianPoint.
fn cartesian_point(map: &EntityMap, id: u32) -> Option<[f64; 3]> {
    let e = map.get(&id)?;
    if e.name != "IFCCARTESIANPOINT" {
        return None;
    }
    let coords = e.args.first()?.as_list()?;
    let x = coords.first()?.as_real().unwrap_or(0.0);
    let y = coords.get(1)?.as_real().unwrap_or(0.0);
    let z = coords.get(2).and_then(|v| v.as_real()).unwrap_or(0.0);
    Some([x, y, z])
}

/// Get the direction vector from an IfcDirection.
fn direction(map: &EntityMap, id: u32) -> Option<[f64; 3]> {
    let e = map.get(&id)?;
    if e.name != "IFCDIRECTION" {
        return None;
    }
    let coords = e.args.first()?.as_list()?;
    let x = coords.first()?.as_real().unwrap_or(0.0);
    let y = coords.get(1)?.as_real().unwrap_or(0.0);
    let z = coords.get(2).and_then(|v| v.as_real()).unwrap_or(0.0);
    Some([x, y, z])
}

/// Resolve an IfcLocalPlacement → IfcAxis2Placement3D → origin point.
fn placement_origin(map: &EntityMap, id: u32) -> Option<[f64; 3]> {
    let e = map.get(&id)?;
    match e.name.as_str() {
        "IFCLOCALPLACEMENT" => {
            let axis_ref = e.args.get(1)?.as_ref()?;
            placement_axis3d(map, axis_ref)
        }
        _ => None,
    }
}

/// Resolve an IfcAxis2Placement3D → origin point.
fn placement_axis3d(map: &EntityMap, id: u32) -> Option<[f64; 3]> {
    let e = map.get(&id)?;
    if e.name != "IFCAXIS2PLACEMENT3D" {
        return None;
    }
    let pt_ref = e.args.first()?.as_ref()?;
    cartesian_point(map, pt_ref)
}

/// Extract extrusion info from an IfcExtrudedAreaSolid.
struct Extrusion {
    profile_id: u32,
    dir: [f64; 3],
    depth: f64,
}

fn extruded_area_solid(map: &EntityMap, id: u32) -> Option<Extrusion> {
    let e = map.get(&id)?;
    if e.name != "IFCEXTRUDEDAREASOLID" {
        return None;
    }
    let profile_id = e.args.first()?.as_ref()?;
    let dir_ref = e.args.get(2)?.as_ref()?;
    let dir = direction(map, dir_ref)?;
    let depth = e.args.get(3)?.as_real()?;
    Some(Extrusion {
        profile_id,
        dir,
        depth,
    })
}

/// Section dimensions extracted from IFC profile definitions.
#[derive(Debug, Clone)]
pub(crate) enum IfcProfile {
    Rectangular { width: f64, depth: f64 },
    IShape {
        overall_width: f64,
        overall_depth: f64,
        web_thickness: f64,
        flange_thickness: f64,
    },
}

fn profile_def(map: &EntityMap, id: u32) -> Option<IfcProfile> {
    let e = map.get(&id)?;
    match e.name.as_str() {
        "IFCRECTANGLEPROFILEDEF" => {
            let width = e.args.get(3)?.as_real().unwrap_or(0.0);
            let depth = e.args.get(4)?.as_real().unwrap_or(0.0);
            Some(IfcProfile::Rectangular { width, depth })
        }
        "IFCISHAPEPROFILEDEF" => {
            let overall_width = e.args.get(3)?.as_real().unwrap_or(0.0);
            let overall_depth = e.args.get(4)?.as_real().unwrap_or(0.0);
            let web_thickness = e.args.get(5)?.as_real().unwrap_or(0.0);
            let flange_thickness = e.args.get(6)?.as_real().unwrap_or(0.0);
            Some(IfcProfile::IShape {
                overall_width,
                overall_depth,
                web_thickness,
                flange_thickness,
            })
        }
        _ => None,
    }
}

/// Compute section properties (A, Iy, Iz, J) from a profile.
fn section_properties(profile: &IfcProfile) -> (f64, f64, f64, f64) {
    match *profile {
        IfcProfile::Rectangular { width, depth } => {
            let a = width * depth;
            let iy = width * depth.powi(3) / 12.0;
            let iz = depth * width.powi(3) / 12.0;
            let j = {
                let min = width.min(depth);
                let max = width.max(depth);
                min.powi(3) * max / 3.0
            };
            (a, iy, iz, j)
        }
        IfcProfile::IShape {
            overall_width,
            overall_depth,
            web_thickness,
            flange_thickness,
        } => {
            let bf = overall_width;
            let h = overall_depth;
            let tw = web_thickness;
            let tf = flange_thickness;
            let a = 2.0 * bf * tf + (h - 2.0 * tf) * tw;
            let iy = bf * h.powi(3) / 12.0 - (bf - tw) * (h - 2.0 * tf).powi(3) / 12.0;
            let iz = tf * bf.powi(3) / 6.0 + (h - 2.0 * tf) * tw.powi(3) / 12.0;
            let j = {
                let s1 = 2.0 * bf * tf.powi(3) / 3.0;
                let s2 = (h - 2.0 * tf) * tw.powi(3) / 3.0;
                s1 + s2
            };
            (a, iy, iz, j)
        }
    }
}

// ── Helpers ───────────────────────────────────────────────────────────

/// Follow representation → IfcProductDefinitionShape → IfcShapeRepresentation →
/// IfcExtrudedAreaSolid and return the first extrusion found.
fn find_extrusion(map: &EntityMap, shape_ref: u32) -> Option<Extrusion> {
    let shape = map.get(&shape_ref)?;
    if shape.name != "IFCPRODUCTDEFINITIONSHAPE" {
        return None;
    }
    let reps = shape.args.get(2)?.as_list()?;
    for rep_ref in reps {
        let rep_id = rep_ref.as_ref()?;
        let rep = map.get(&rep_id)?;
        if rep.name != "IFCSHAPEREPRESENTATION" {
            continue;
        }
        let items = rep.args.get(3)?.as_list()?;
        for item_ref in items {
            let item_id = item_ref.as_ref()?;
            if let Some(ext) = extruded_area_solid(map, item_id) {
                return Some(ext);
            }
        }
    }
    None
}

/// Get-or-create a node at `pos`, deduplicating by rounded coordinates.
fn get_or_add_node(
    model: &mut EditModel,
    cache: &mut HashMap<[u64; 3], NodeId>,
    pos: [f64; 3],
) -> Result<NodeId, String> {
    let key = [
        (pos[0] * 1e6).round() as i64 as u64,
        (pos[1] * 1e6).round() as i64 as u64,
        (pos[2] * 1e6).round() as i64 as u64,
    ];
    if let Some(&id) = cache.get(&key) {
        return Ok(id);
    }
    let id = model
        .add_node(pos[0], pos[1], pos[2])
        .map_err(|e| e.message())?;
    cache.insert(key, id);
    Ok(id)
}

// ── Importer ──────────────────────────────────────────────────────────

/// Import an IFC STEP file into an EditModel.
///
/// Extracts IfcBeam and IfcColumn elements with their placements,
/// extruded solid geometry, profile definitions, and materials.
pub(crate) fn import_ifc(text: &str) -> Result<EditModel, String> {
    let entities = parse_step(text);
    let map = build_map(&entities);
    let mut model = EditModel::new();

    // Collect materials (default steel — IFC material properties are complex).
    let mut material_map: HashMap<u32, MaterialId> = HashMap::new();
    for e in &entities {
        if e.name == "IFCMATERIAL" {
            let name = e
                .args
                .first()
                .and_then(|v| v.as_str())
                .unwrap_or("Material");
            let mat_id = model
                .add_material(name, 210e9, 81e9, 7850.0)
                .map_err(|e| e.message())?;
            material_map.insert(e.id, mat_id);
        }
    }

    // Collect profiles.
    let mut profile_map: HashMap<u32, SectionId> = HashMap::new();
    for e in &entities {
        if let Some(p) = profile_def(&map, e.id) {
            let (a, iy, iz, j) = section_properties(&p);
            let name = match &p {
                IfcProfile::Rectangular { width, depth } => {
                    format!("Rect {:.0}x{:.0}mm", width * 1000.0, depth * 1000.0)
                }
                IfcProfile::IShape {
                    overall_depth, ..
                } => format!("I-section {:.0}mm", overall_depth * 1000.0),
            };
            let sid = model
                .add_section(name, a, iy, iz, j)
                .map_err(|e| e.message())?;
            profile_map.insert(e.id, sid);
        }
    }

    // Collect beams and columns.
    let mut node_cache: HashMap<[u64; 3], NodeId> = HashMap::new();
    for e in &entities {
        let is_beam = e.name == "IFCBEAM";
        let is_column = e.name == "IFCCOLUMN";
        if !is_beam && !is_column {
            continue;
        }
        // IFCBEAM('guid', #history, 'name', 'desc', $, #placement, #representation, $)
        let placement_ref = e.args.get(5).and_then(|v| v.as_ref());
        let shape_ref = e.args.get(6).and_then(|v| v.as_ref());
        let Some(placement_ref) = placement_ref else {
            continue;
        };
        let origin = match placement_origin(&map, placement_ref) {
            Some(p) => p,
            None => continue,
        };

        let mut extrusion: Option<Extrusion> = None;
        if let Some(shape_ref) = shape_ref {
            extrusion = find_extrusion(&map, shape_ref);
        }
        let Some(ext) = extrusion else {
            continue;
        };

        let end = [
            origin[0] + ext.dir[0] * ext.depth,
            origin[1] + ext.dir[1] * ext.depth,
            origin[2] + ext.dir[2] * ext.depth,
        ];

        let ni = get_or_add_node(&mut model, &mut node_cache, origin)?;
        let nj = get_or_add_node(&mut model, &mut node_cache, end)?;
        let mid = model.add_member(ni, nj).map_err(|e| e.message())?;

        // Assign section if found.
        if let Some(&sid) = profile_map.get(&ext.profile_id) {
            model.assign_section(mid, sid).map_err(|e| e.message())?;
        }
        // Assign material if found (look up via beam's association — skipped for simplicity).
        let _ = &material_map;
    }

    if model.nodes().is_empty() {
        return Err(
            "No IfcBeam or IfcColumn elements with extruded solid geometry found".into(),
        );
    }
    Ok(model)
}

// ── Exporter ──────────────────────────────────────────────────────────

/// Export an EditModel to an IFC STEP file string.
pub(crate) fn export_ifc(model: &EditModel) -> String {
    let mut out = String::with_capacity(8192);
    let mut id = 1u32;
    let mut next = || {
        let v = id;
        id += 1;
        v
    };

    // ── HEADER ──
    out.push_str("ISO-10303-21;\n");
    out.push_str("HEADER;\n");
    out.push_str(
        "FILE_DESCRIPTION(('ViewDefinition [StructuralAnalysis#AnalysisView]'),'2;1');\n",
    );
    out.push_str(
        "FILE_NAME('export.ifc','2026-10-31T00:00:00',('viewport-poc'),(''),'viewport-poc','viewport-poc','');\n",
    );
    out.push_str("FILE_SCHEMA(('IFC4'));\n");
    out.push_str("ENDSEC;\n");
    out.push_str("DATA;\n");

    // ── Boilerplate ──
    let owner_hist = next();
    let proj = next();
    let geom_ctx = next();
    let unit_assign = next();
    let axis2 = next();
    let unit_len = next();
    let unit_ang = next();
    let origin = next();
    let z_axis = next();
    let x_axis = next();

    writeln!(
        out,
        "#{} = IFCOWNERHISTORY($,$,.READWRITE.,$,$,$,$,$);",
        owner_hist
    )
    .unwrap();
    writeln!(
        out,
        "#{} = IFCPROJECT('guid',#{},'Viewport Export',$,$,$,$,(#{}),#{});",
        proj, owner_hist, geom_ctx, unit_assign
    )
    .unwrap();
    writeln!(
        out,
        "#{} = IFCGEOMETRICREPRESENTATIONCONTEXT($,'Model',3,1.0E-5,#{});",
        geom_ctx, axis2
    )
    .unwrap();
    writeln!(
        out,
        "#{} = IFCUNITASSIGNMENT((#{},#{}));",
        unit_assign, unit_len, unit_ang
    )
    .unwrap();
    writeln!(
        out,
        "#{} = IFCSIUNIT(*,.LENGTHUNIT.,$,.METRE.);",
        unit_len
    )
    .unwrap();
    writeln!(
        out,
        "#{} = IFCSIUNIT(*,.PLANEANGLEUNIT.,$,.RADIAN.);",
        unit_ang
    )
    .unwrap();
    writeln!(out, "#{} = IFCCARTESIANPOINT((0.0,0.0,0.0));", origin).unwrap();
    writeln!(out, "#{} = IFCDIRECTION((0.0,0.0,1.0));", z_axis).unwrap();
    writeln!(out, "#{} = IFCDIRECTION((1.0,0.0,0.0));", x_axis).unwrap();
    writeln!(
        out,
        "#{} = IFCAXIS2PLACEMENT3D(#{},#{},#{});",
        axis2, origin, z_axis, x_axis
    )
    .unwrap();

    // ── Materials ──
    let mut mat_ids: HashMap<MaterialId, u32> = HashMap::new();
    for mat in model.materials() {
        let mid = next();
        writeln!(out, "#{} = IFCMATERIAL('{}');", mid, escape_str(&mat.name)).unwrap();
        mat_ids.insert(mat.id, mid);
    }

    // ── Sections (as rectangle profiles) ──
    let mut sec_ids: HashMap<SectionId, u32> = HashMap::new();
    for sec in model.sections() {
        let a = sec.area;
        let iy = sec.iy;
        // For rectangle: Iy = w*d^3/12, A = w*d => d = sqrt(12*Iy/A), w = A/d
        let d = (12.0 * iy / a).max(0.01);
        let w = if d > 0.0 { a / d } else { 0.01 };
        let pid = next();
        let plac = next();
        let prof_pt = next();
        writeln!(out, "#{} = IFCCARTESIANPOINT((0.0,0.0));", prof_pt).unwrap();
        writeln!(out, "#{} = IFCAXIS2PLACEMENT2D(#{});", plac, prof_pt).unwrap();
        writeln!(
            out,
            "#{} = IFCRECTANGLEPROFILEDEF(.AREA.,'{}',#{},{:.6},{:.6});",
            pid,
            escape_str(&sec.name),
            plac,
            w,
            d
        )
        .unwrap();
        sec_ids.insert(sec.id, pid);
    }

    // ── Nodes ──
    let mut node_ids: HashMap<NodeId, u32> = HashMap::new();
    for n in model.nodes() {
        let pt = next();
        writeln!(
            out,
            "#{} = IFCCARTESIANPOINT(({:.6},{:.6},{:.6}));",
            pt, n.x, n.y, n.z
        )
        .unwrap();
        node_ids.insert(n.id, pt);
    }

    // ── Members as IfcBeam ──
    for m in model.members() {
        let ni = m.node_i;
        let nj = m.node_j;
        let Some(&pt_i) = node_ids.get(&ni) else {
            continue;
        };
        if node_ids.get(&nj).is_none() {
            continue;
        }
        let n_i = model.node(ni).unwrap();
        let n_j = model.node(nj).unwrap();
        let dx = n_j.x - n_i.x;
        let dy = n_j.y - n_i.y;
        let dz = n_j.z - n_i.z;
        let length = dx.hypot(dy).hypot(dz);
        if length < 1e-12 {
            continue;
        }
        let dir = [dx / length, dy / length, dz / length];

        // Resolve profile (use section table or create a default).
        let prof_id = if let Some(sid) = m.section_id {
            *sec_ids.get(&sid).unwrap_or(&0)
        } else {
            let pid = next();
            let plac = next();
            let prof_pt = next();
            writeln!(out, "#{} = IFCCARTESIANPOINT((0.0,0.0));", prof_pt).unwrap();
            writeln!(out, "#{} = IFCAXIS2PLACEMENT2D(#{});", plac, prof_pt).unwrap();
            writeln!(
                out,
                "#{} = IFCRECTANGLEPROFILEDEF(.AREA.,'Default',#{},0.200000,0.300000);",
                pid, plac
            )
            .unwrap();
            pid
        };

        let beam_dir = next();
        let beam_axis3d = next();
        let beam_placement = next();
        let solid_pos = next();
        let solid = next();
        let rep = next();
        let pds = next();
        let beam = next();

        writeln!(
            out,
            "#{} = IFCDIRECTION(({:.6},{:.6},{:.6}));",
            beam_dir, dir[0], dir[1], dir[2]
        )
        .unwrap();
        writeln!(
            out,
            "#{} = IFCAXIS2PLACEMENT3D(#{},#{},#{});",
            beam_axis3d, pt_i, z_axis, x_axis
        )
        .unwrap();
        writeln!(
            out,
            "#{} = IFCLOCALPLACEMENT($,#{});",
            beam_placement, beam_axis3d
        )
        .unwrap();
        writeln!(
            out,
            "#{} = IFCAXIS2PLACEMENT3D(#{},#{},#{});",
            solid_pos, origin, z_axis, x_axis
        )
        .unwrap();
        writeln!(
            out,
            "#{} = IFCEXTRUDEDAREASOLID(#{},#{},#{},{:.6});",
            solid, prof_id, solid_pos, beam_dir, length
        )
        .unwrap();
        writeln!(
            out,
            "#{} = IFCSHAPEREPRESENTATION($,'Body','SweptSolid',(#{}));",
            rep, solid
        )
        .unwrap();
        writeln!(out, "#{} = IFCPRODUCTDEFINITIONSHAPE($,$,(#{}));", pds, rep).unwrap();
        writeln!(
            out,
            "#{} = IFCBEAM('{}',#{},'M{}',$,$,#{},#{},$);",
            beam,
            format_guid(m.id),
            owner_hist,
            m.id.0,
            beam_placement,
            pds
        )
        .unwrap();
    }

    let _ = mat_ids;
    out.push_str("ENDSEC;\n");
    out.push_str("END-ISO-10303-21;\n");
    out
}

fn escape_str(s: &str) -> String {
    s.replace('\'', "''")
}

fn format_guid(id: MemberId) -> String {
    format!("{:032X}", id.0 as u64)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_simple_step() {
        let text = "DATA;\n#1 = IFCCARTESIANPOINT((0.0,0.0,0.0));\n#2 = IFCDIRECTION((0.0,0.0,1.0));\nENDSEC;\n";
        let entities = parse_step(text);
        assert_eq!(entities.len(), 2);
        assert_eq!(entities[0].name, "IFCCARTESIANPOINT");
        assert_eq!(entities[1].name, "IFCDIRECTION");
    }

    #[test]
    fn parse_entity_with_refs() {
        let text = "DATA;\n#10 = IFCBEAM('guid',#2,'Beam',$,$,#21,#22,$);\nENDSEC;\n";
        let entities = parse_step(text);
        assert_eq!(entities.len(), 1);
        assert_eq!(entities[0].id, 10);
        assert_eq!(entities[0].args[1], StepValue::Ref(2));
        assert_eq!(entities[0].args[2], StepValue::Str("Beam".into()));
    }

    #[test]
    fn parse_null_value() {
        let text = "DATA;\n#1 = IFCTEST($,$);\nENDSEC;\n";
        let entities = parse_step(text);
        assert_eq!(entities[0].args[0], StepValue::Null);
    }

    #[test]
    fn parse_enum_value() {
        let text = "DATA;\n#1 = IFCTEST(.AREA.);\nENDSEC;\n";
        let entities = parse_step(text);
        assert_eq!(entities[0].args[0], StepValue::Enum("AREA".into()));
    }

    #[test]
    fn cartesian_point_extraction() {
        let text = "DATA;\n#1 = IFCCARTESIANPOINT((1.0,2.0,3.0));\nENDSEC;\n";
        let entities = parse_step(text);
        let map = build_map(&entities);
        let pt = cartesian_point(&map, 1).unwrap();
        assert_eq!(pt, [1.0, 2.0, 3.0]);
    }

    #[test]
    fn rectangular_section_properties() {
        let p = IfcProfile::Rectangular {
            width: 0.2,
            depth: 0.3,
        };
        let (a, iy, iz, _j) = section_properties(&p);
        assert!((a - 0.06).abs() < 1e-12, "area: {a}");
        assert!((iy - 0.2 * 0.3_f64.powi(3) / 12.0).abs() < 1e-12);
        assert!((iz - 0.3 * 0.2_f64.powi(3) / 12.0).abs() < 1e-12);
    }

    #[test]
    fn ishape_section_properties() {
        let p = IfcProfile::IShape {
            overall_width: 0.1,
            overall_depth: 0.2,
            web_thickness: 0.01,
            flange_thickness: 0.01,
        };
        let (a, _iy, _iz, _j) = section_properties(&p);
        let expected = 2.0 * 0.1 * 0.01 + (0.2 - 2.0 * 0.01) * 0.01;
        assert!((a - expected).abs() < 1e-12, "area: {a} vs {expected}");
    }

    #[test]
    fn import_minimal_beam() {
        let ifc = "ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('test'),'2;1');
FILE_NAME('test.ifc','2026-01-01',(''),(''),'','','');
FILE_SCHEMA(('IFC4'));
ENDSEC;
DATA;
#1 = IFCOWNERHISTORY($,$,.READWRITE.,$,$,$,$,$);
#6 = IFCCARTESIANPOINT((0.0,0.0,0.0));
#7 = IFCDIRECTION((0.0,0.0,1.0));
#8 = IFCDIRECTION((1.0,0.0,0.0));
#9 = IFCAXIS2PLACEMENT3D(#6,#7,#8);
#10 = IFCLOCALPLACEMENT($,#9);
#11 = IFCDIRECTION((1.0,0.0,0.0));
#12 = IFCCARTESIANPOINT((0.0,0.0));
#13 = IFCAXIS2PLACEMENT2D(#12);
#14 = IFCRECTANGLEPROFILEDEF(.AREA.,'Rect',#13,0.2,0.3);
#15 = IFCAXIS2PLACEMENT3D(#6,#7,#8);
#16 = IFCEXTRUDEDAREASOLID(#14,#15,#11,4.0);
#17 = IFCSHAPEREPRESENTATION($,'Body','SweptSolid',(#16));
#18 = IFCPRODUCTDEFINITIONSHAPE($,$,(#17));
#19 = IFCBEAM('guid',#1,'Beam1',$,$,#10,#18,$);
ENDSEC;
END-ISO-10303-21;\n";
        let model = import_ifc(ifc).unwrap();
        assert_eq!(model.nodes().len(), 2);
        assert_eq!(model.members().len(), 1);
        assert_eq!(model.sections().len(), 1);
    }

    #[test]
    fn export_produces_valid_step() {
        let mut model = EditModel::new();
        let a = model.add_node(0.0, 0.0, 0.0).unwrap();
        let b = model.add_node(4.0, 0.0, 0.0).unwrap();
        model.add_member(a, b).unwrap();
        let ifc = export_ifc(&model);
        assert!(ifc.starts_with("ISO-10303-21;"));
        assert!(ifc.contains("END-ISO-10303-21;"));
        assert!(ifc.contains("IFCBEAM"));
        assert!(ifc.contains("IFCCARTESIANPOINT"));
        assert!(ifc.contains("IFCEXTRUDEDAREASOLID"));
    }

    #[test]
    fn round_trip_preserves_geometry() {
        let mut model = EditModel::new();
        let a = model.add_node(0.0, 0.0, 0.0).unwrap();
        let b = model.add_node(5.0, 0.0, 0.0).unwrap();
        model.add_member(a, b).unwrap();
        let ifc = export_ifc(&model);
        let imported = import_ifc(&ifc).unwrap();
        assert_eq!(imported.nodes().len(), 2);
        assert_eq!(imported.members().len(), 1);
    }
}
