//! **IFC4** (STEP Part 21 text) export of the model (import/export
//! round, 2026-12): `IfcProject / Site / Building / BuildingStorey`
//! spatial structure, members as `IfcBeam` / `IfcColumn` / `IfcMember`
//! with rectangular-profile extruded solids, plates as `IfcPlate` with
//! a shell surface model, and `IfcMaterial` associations.
//!
//! **Partial**: no external IFC validator is available here, so the
//! output is checked only by our own structural test (entity counts,
//! every `#id` reference resolves, required spatial entities present).
//! Profile shapes are rectangles from the section depth/width (the
//! real profile outline is not exported), placements carry the member
//! axis, and there are no property sets, types, or openings.  The UI
//! labels it partial.  (Entity mapping rewritten from scratch; the
//! legacy main's `ifc.rs` was reference only.)

use std::collections::{HashMap, HashSet};

use crate::edit_model::EditModel;

/// Deterministic 22-character IFC GUID from a counter (IFC compressed
/// GUID alphabet; not a real UUID — uniqueness within the file only).
fn guid(n: u64) -> String {
    const ALPHABET: &[u8] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz_$";
    let mut v = n
        .wrapping_mul(0x9E37_79B9_7F4A_7C15)
        .wrapping_add(0x1234_5678);
    let mut s = String::with_capacity(22);
    for _ in 0..22 {
        s.push(ALPHABET[(v % 64) as usize] as char);
        v /= 64;
        if v == 0 {
            v = n.wrapping_add(7);
        }
    }
    s
}

fn esc(s: &str) -> String {
    s.replace('\\', "\\\\").replace('\'', "''")
}

fn num(v: f64) -> String {
    if v == 0.0 {
        return "0.".into();
    }
    let s = format!("{v:.10e}");
    let (m, e) = s.split_once('e').unwrap();
    let m = m.trim_end_matches('0').trim_end_matches('.');
    format!("{m}E{e}")
}

struct Writer {
    lines: Vec<String>,
    next: u32,
    guid_counter: u64,
}

impl Writer {
    fn new() -> Self {
        Writer {
            lines: Vec::new(),
            next: 1,
            guid_counter: 1,
        }
    }
    fn add(&mut self, body: String) -> u32 {
        let id = self.next;
        self.next += 1;
        self.lines.push(format!("#{id}={body};"));
        id
    }
    fn guid(&mut self) -> String {
        self.guid_counter += 1;
        guid(self.guid_counter)
    }
    fn point(&mut self, p: [f64; 3]) -> u32 {
        self.add(format!(
            "IFCCARTESIANPOINT(({},{},{}))",
            num(p[0]),
            num(p[1]),
            num(p[2])
        ))
    }
    fn direction(&mut self, d: [f64; 3]) -> u32 {
        self.add(format!(
            "IFCDIRECTION(({},{},{}))",
            num(d[0]),
            num(d[1]),
            num(d[2])
        ))
    }
}

fn unit(v: [f64; 3]) -> [f64; 3] {
    let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if l > 0.0 {
        [v[0] / l, v[1] / l, v[2] / l]
    } else {
        [0.0, 0.0, 1.0]
    }
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Export the model as IFC4 STEP text.  Returns the text and warnings
/// (e.g. members whose profile had to be estimated).
pub fn export_ifc(model: &EditModel, project_name: &str) -> (String, Vec<String>) {
    let mut warnings = Vec::new();
    let mut w = Writer::new();

    // Owner history.
    let person = w.add("IFCPERSON($,$,'SectionProperties',$,$,$,$,$)".into());
    let org = w.add("IFCORGANIZATION($,'SectionProperties',$,$,$)".into());
    let person_org = w.add(format!("IFCPERSONANDORGANIZATION(#{person},#{org},$)"));
    let app = w.add(format!(
        "IFCAPPLICATION(#{org},'1.0','SectionProperties','SectionProperties')"
    ));
    let owner = w.add(format!(
        "IFCOWNERHISTORY(#{person_org},#{app},$,.ADDED.,$,$,$,0)"
    ));

    // Units: SI metre / newton / radian.
    let len_unit = w.add("IFCSIUNIT(*,.LENGTHUNIT.,$,.METRE.)".into());
    let force_unit = w.add("IFCSIUNIT(*,.FORCEUNIT.,$,.NEWTON.)".into());
    let angle_unit = w.add("IFCSIUNIT(*,.PLANEANGLEUNIT.,$,.RADIAN.)".into());
    let units = w.add(format!(
        "IFCUNITASSIGNMENT((#{len_unit},#{force_unit},#{angle_unit}))"
    ));

    // Geometric representation context (3D, world coordinates).
    let origin = w.point([0.0, 0.0, 0.0]);
    let z_dir = w.direction([0.0, 0.0, 1.0]);
    let x_dir = w.direction([1.0, 0.0, 0.0]);
    let world = w.add(format!("IFCAXIS2PLACEMENT3D(#{origin},#{z_dir},#{x_dir})"));
    let context = w.add(format!(
        "IFCGEOMETRICREPRESENTATIONCONTEXT($,'Model',3,1.E-5,#{world},$)"
    ));

    let project_guid = w.guid();
    let project = w.add(format!(
        "IFCPROJECT('{project_guid}',#{owner},'{}',$,$,$,$,(#{context}),#{units})",
        esc(project_name)
    ));

    // Spatial structure: site > building > storey.
    let site_placement = {
        let p = w.point([0.0, 0.0, 0.0]);
        let a = w.add(format!("IFCAXIS2PLACEMENT3D(#{p},$,$)"));
        w.add(format!("IFCLOCALPLACEMENT($,#{a})"))
    };
    let g = w.guid();
    let site = w.add(format!(
        "IFCSITE('{g}',#{owner},'Site',$,$,#{site_placement},$,$,.ELEMENT.,$,$,$,$,$)"
    ));
    let g = w.guid();
    let building = w.add(format!(
        "IFCBUILDING('{g}',#{owner},'Building',$,$,#{site_placement},$,$,.ELEMENT.,$,$,$)"
    ));
    let g = w.guid();
    let storey = w.add(format!(
        "IFCBUILDINGSTOREY('{g}',#{owner},'Storey 1',$,$,#{site_placement},$,$,.ELEMENT.,0.)"
    ));
    for (parent, child) in [(project, site), (site, building), (building, storey)] {
        let g = w.guid();
        w.add(format!(
            "IFCRELAGGREGATES('{g}',#{owner},$,$,#{parent},(#{child}))"
        ));
    }

    // Materials.
    let mut material_ids: HashMap<u32, u32> = HashMap::new(); // model id -> ifc id
    for m in model.materials() {
        let id = w.add(format!("IFCMATERIAL('{}',$,$)", esc(&m.name)));
        material_ids.insert(m.id.0, id);
    }
    let default_material = if material_ids.is_empty() {
        Some(w.add("IFCMATERIAL('Steel (default)',$,$)".into()))
    } else {
        None
    };

    let coord = |id: crate::edit_model::NodeId| -> [f64; 3] {
        model.node(id).map(|n| [n.x, n.y, n.z]).unwrap_or([0.0; 3])
    };
    let mut elements: Vec<u32> = Vec::new();
    let mut by_material: HashMap<u32, Vec<u32>> = HashMap::new();
    let mut estimated = 0usize;

    for m in model.members() {
        let a = coord(m.node_i);
        let b = coord(m.node_j);
        let axis = unit([b[0] - a[0], b[1] - a[1], b[2] - a[2]]);
        let length = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2) + (b[2] - a[2]).powi(2)).sqrt();
        // Placement: Z along the member, X = the member reference
        // vector (local y, the profile-width direction) made
        // perpendicular to the axis, so the profile XDim/YDim line
        // up with the section width/depth and our own IFC import
        // (M4b) round-trips the orientation.  (Before M4b X was
        // ref × axis, which put the width vertical.)
        let refv = m.ref_vec;
        let x_raw = [
            refv[0] - axis[0] * (refv[0] * axis[0] + refv[1] * axis[1] + refv[2] * axis[2]),
            refv[1] - axis[1] * (refv[0] * axis[0] + refv[1] * axis[1] + refv[2] * axis[2]),
            refv[2] - axis[2] * (refv[0] * axis[0] + refv[1] * axis[1] + refv[2] * axis[2]),
        ];
        let x_dir_v = if x_raw.iter().all(|v| v.abs() < 1e-9) {
            unit(cross([0.0, 0.0, 1.0], axis))
        } else {
            unit(x_raw)
        };
        let loc = w.point(a);
        let z = w.direction(axis);
        let x = w.direction(x_dir_v);
        let placement3d = w.add(format!("IFCAXIS2PLACEMENT3D(#{loc},#{z},#{x})"));
        let placement = w.add(format!(
            "IFCLOCALPLACEMENT(#{site_placement},#{placement3d})"
        ));

        // Rectangular profile from section depth/width (estimated when
        // the member has no linked section).
        let (depth, width) = match m.section_id.and_then(|id| model.section_prop(id)) {
            Some(p) if p.values.depth > 0.0 && p.values.width > 0.0 => {
                (p.values.depth, p.values.width)
            }
            _ => {
                estimated += 1;
                (
                    (12.0 * m.section.iy() / m.section.area()).sqrt(),
                    (12.0 * m.section.iz() / m.section.area()).sqrt(),
                )
            }
        };
        let profile_pos = {
            let p2 = w.add("IFCCARTESIANPOINT((0.,0.))".into());
            w.add(format!("IFCAXIS2PLACEMENT2D(#{p2},$)"))
        };
        let profile = w.add(format!(
            "IFCRECTANGLEPROFILEDEF(.AREA.,$,#{profile_pos},{},{})",
            num(width),
            num(depth)
        ));
        let solid_pos = {
            let p = w.point([0.0, 0.0, 0.0]);
            w.add(format!("IFCAXIS2PLACEMENT3D(#{p},$,$)"))
        };
        let extrude_dir = w.direction([0.0, 0.0, 1.0]);
        let solid = w.add(format!(
            "IFCEXTRUDEDAREASOLID(#{profile},#{solid_pos},#{extrude_dir},{})",
            num(length)
        ));
        let shape_rep = w.add(format!(
            "IFCSHAPEREPRESENTATION(#{context},'Body','SweptSolid',(#{solid}))"
        ));
        let product_shape = w.add(format!("IFCPRODUCTDEFINITIONSHAPE($,$,(#{shape_rep}))"));

        let vertical = axis[2].abs() > 0.9;
        let horizontal = axis[2].abs() < 0.1;
        let kind = if vertical {
            "IFCCOLUMN"
        } else if horizontal {
            "IFCBEAM"
        } else {
            "IFCMEMBER"
        };
        let name = match m.section_id.and_then(|id| model.section_prop(id)) {
            Some(p) => format!("M{} {}", m.id.0, p.name),
            None => format!("M{}", m.id.0),
        };
        let g = w.guid();
        let elem = w.add(format!(
            "{kind}('{g}',#{owner},'{}',$,$,#{placement},#{product_shape},$,.NOTDEFINED.)",
            esc(&name)
        ));
        elements.push(elem);
        let mat = m
            .material
            .and_then(|id| material_ids.get(&id.0).copied())
            .or(default_material);
        if let Some(mat) = mat {
            by_material.entry(mat).or_default().push(elem);
        }
    }

    for p in &model.plates().plates {
        let pts: Vec<[f64; 3]> = p
            .nodes
            .iter()
            .map(|n| coord(crate::edit_model::NodeId(*n)))
            .collect();
        if pts.len() < 3 {
            continue;
        }
        let point_ids: Vec<u32> = pts.iter().map(|pt| w.point(*pt)).collect();
        let loop_refs: Vec<String> = point_ids.iter().map(|id| format!("#{id}")).collect();
        let poly = w.add(format!("IFCPOLYLOOP(({}))", loop_refs.join(",")));
        let bound = w.add(format!("IFCFACEOUTERBOUND(#{poly},.T.)"));
        let face = w.add(format!("IFCFACE((#{bound}))"));
        let shell = w.add(format!("IFCOPENSHELL((#{face}))"));
        let surface = w.add(format!("IFCSHELLBASEDSURFACEMODEL((#{shell}))"));
        let shape_rep = w.add(format!(
            "IFCSHAPEREPRESENTATION(#{context},'Body','SurfaceModel',(#{surface}))"
        ));
        let product_shape = w.add(format!("IFCPRODUCTDEFINITIONSHAPE($,$,(#{shape_rep}))"));
        let g = w.guid();
        let elem = w.add(format!(
            "IFCPLATE('{g}',#{owner},'P{} t={}',$,$,#{site_placement},#{product_shape},$,.NOTDEFINED.)",
            p.id,
            num(p.thickness)
        ));
        elements.push(elem);
        let mat = p
            .material
            .and_then(|id| material_ids.get(&id).copied())
            .or(default_material);
        if let Some(mat) = mat {
            by_material.entry(mat).or_default().push(elem);
        }
    }

    if !elements.is_empty() {
        let refs: Vec<String> = elements.iter().map(|id| format!("#{id}")).collect();
        let g = w.guid();
        w.add(format!(
            "IFCRELCONTAINEDINSPATIALSTRUCTURE('{g}',#{owner},$,$,({}),#{storey})",
            refs.join(",")
        ));
    }
    for (mat, elems) in &by_material {
        let refs: Vec<String> = elems.iter().map(|id| format!("#{id}")).collect();
        let g = w.guid();
        w.add(format!(
            "IFCRELASSOCIATESMATERIAL('{g}',#{owner},$,$,({}),#{mat})",
            refs.join(",")
        ));
    }
    if estimated > 0 {
        warnings.push(format!(
            "{estimated} member profile(s) estimated as rectangles from A/I (no linked section)"
        ));
    }
    warnings.push(
        "IFC export is partial: rectangular profiles only, no property sets; not validated by an external IFC checker"
            .into(),
    );

    let mut out = String::new();
    out.push_str("ISO-10303-21;\nHEADER;\n");
    out.push_str("FILE_DESCRIPTION(('ViewDefinition [ReferenceView]'),'2;1');\n");
    out.push_str(&format!(
        "FILE_NAME('{}','2026-12-13T00:00:00',(''),(''),'SectionProperties','SectionProperties','');\n",
        esc(project_name)
    ));
    out.push_str("FILE_SCHEMA(('IFC4'));\nENDSEC;\nDATA;\n");
    for line in &w.lines {
        out.push_str(line);
        out.push('\n');
    }
    out.push_str("ENDSEC;\nEND-ISO-10303-21;\n");
    (out, warnings)
}

/// Structural self-check of IFC STEP text: every `#id` reference
/// resolves to a defined entity and the required spatial entities are
/// present.  Returns entity counts by type.  (Not an IFC validator.)
pub fn validate_ifc(text: &str) -> Result<HashMap<String, usize>, String> {
    let mut defined: HashSet<u32> = HashSet::new();
    let mut counts: HashMap<String, usize> = HashMap::new();
    let mut refs: Vec<u32> = Vec::new();
    for line in text.lines() {
        let line = line.trim();
        if !line.starts_with('#') {
            continue;
        }
        let Some((lhs, rhs)) = line.split_once('=') else {
            return Err(format!("malformed entity line: {line}"));
        };
        let id: u32 = lhs[1..]
            .parse()
            .map_err(|_| format!("malformed entity id: {line}"))?;
        if !defined.insert(id) {
            return Err(format!("duplicate entity id #{id}"));
        }
        let ty = rhs.split('(').next().unwrap_or("").trim().to_string();
        *counts.entry(ty).or_insert(0) += 1;
        // References: #<digits> outside the definition id.  String
        // literals could contain '#', but our writer never emits one.
        let bytes = rhs.as_bytes();
        let mut i = 0;
        while i < bytes.len() {
            if bytes[i] == b'#' {
                let mut j = i + 1;
                while j < bytes.len() && bytes[j].is_ascii_digit() {
                    j += 1;
                }
                if j > i + 1 {
                    refs.push(rhs[i + 1..j].parse().unwrap());
                }
                i = j;
            } else {
                i += 1;
            }
        }
    }
    for r in refs {
        if !defined.contains(&r) {
            return Err(format!("unresolved reference #{r}"));
        }
    }
    for required in [
        "IFCPROJECT",
        "IFCSITE",
        "IFCBUILDING",
        "IFCBUILDINGSTOREY",
        "IFCUNITASSIGNMENT",
        "IFCGEOMETRICREPRESENTATIONCONTEXT",
    ] {
        if !counts.contains_key(required) {
            return Err(format!("missing {required}"));
        }
    }
    Ok(counts)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::PresetModel;

    #[test]
    fn portal_ifc_structure_valid() {
        let model = PresetModel::Portal.build_edit();
        let (text, warnings) = export_ifc(&model, "Portal");
        assert!(text.contains("FILE_SCHEMA(('IFC4'))"));
        let counts = validate_ifc(&text).unwrap();
        // Portal: 2 columns + 1 beam.
        assert_eq!(counts.get("IFCCOLUMN"), Some(&2), "{counts:?}");
        assert_eq!(counts.get("IFCBEAM"), Some(&1));
        assert_eq!(counts.get("IFCPROJECT"), Some(&1));
        assert!(counts.contains_key("IFCMATERIAL"));
        assert!(warnings.iter().any(|w| w.contains("partial")));
    }

    #[test]
    fn plate_and_diagonal_member() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        let c = m.add_node(4.0, 3.0, 2.0).unwrap();
        let d = m.add_node(0.0, 3.0, 0.0).unwrap();
        m.add_member(a, c).unwrap(); // diagonal -> IfcMember
        let mut plates = m.plates().clone();
        plates.plates.push(crate::plate::EditPlate {
            id: 1,
            nodes: vec![a.0, b.0, c.0, d.0],
            thickness: 0.2,
            material: None,
            kind: Default::default(),
        });
        plates.next_id = 2;
        m.set_plates(plates).unwrap();
        let (text, _) = export_ifc(&m, "X");
        let counts = validate_ifc(&text).unwrap();
        assert_eq!(counts.get("IFCMEMBER"), Some(&1));
        assert_eq!(counts.get("IFCPLATE"), Some(&1));
        assert_eq!(counts.get("IFCFACE"), Some(&1));
    }

    #[test]
    fn validator_catches_broken_refs() {
        let bad = "DATA;\n#1=IFCPROJECT('g',#99,'x',$,$,$,$,$,$);\nENDSEC;\n";
        assert!(validate_ifc(bad).is_err());
        let dup = "#1=IFCSITE();\n#1=IFCSITE();\n";
        assert!(validate_ifc(dup).is_err());
    }

    #[test]
    fn guids_are_22_chars_and_unique() {
        let mut seen = HashSet::new();
        for n in 1..500u64 {
            let g = guid(n);
            assert_eq!(g.len(), 22);
            assert!(seen.insert(g));
        }
    }
}
