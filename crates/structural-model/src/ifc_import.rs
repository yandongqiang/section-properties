//! **IFC import, bounded subset** (MODELING M4b item ⑤, decision 6):
//! STEP Part 21 text parsing of `IfcBeam` / `IfcColumn` /
//! `IfcMember` (axis placement + extruded rectangular / circular /
//! I / hollow profiles → analysis members with created sections),
//! `IfcPlate` (shell surface or extrusion → plate), and the trivial
//! `IfcSlab` / `IfcWall` extrusion cases.  `IfcLocalPlacement`
//! chains and `IfcAxis2Placement3D` are composed; the length unit
//! comes from `IfcSIUnit` (prefixes) or a conversion-based unit;
//! material names come from `IfcRelAssociatesMaterial`.  Everything
//! else is counted in the skipped/unsupported report — nothing is
//! dropped silently.  Our own [`crate::ifc::export_ifc`] output
//! round-trips (tested).
//!
//! **Partial** (labelled in the dialog, the report and the
//! registry): real profile outlines beyond the parametric set above,
//! property sets, types, openings / boolean clipping, curved axes
//! and structural-analysis-view entities (`IfcStructuralCurveMember`
//! …) are not imported; material elastic values are defaults by
//! name heuristic (steel, or concrete when the name says so) and are
//! GUI-editable after import; no real Revit sample has calibrated
//! this subset yet.  Preview = the report of building the model
//! without committing it; the caller commits replace/merge as one
//! undo step (same path as DXF).

use std::collections::{HashMap, HashSet};

use serde::{Deserialize, Serialize};

use crate::edit_model::{EditMember, EditModel, EditNode, MemberId, NodeId, civil_nx_ref_vec};
use crate::mgt::ImportReport;
use crate::plate::EditPlate;
use crate::properties::{
    MaterialId, MaterialProp, SectionId, SectionProp, SectionShape, UserShape,
};
use crate::table_import::NodeMerger;

/// Status of the M4b IFC-import defaults (GUI choices).
pub const IFC_IMPORT_STATUS: &str = "partial";
/// Default endpoint merge tolerance (mm, GUI-editable; same default
/// as DXF / table import).
pub const DEFAULT_IFC_TOL_MM: f64 = 1.0;
/// Default plate thickness (m) when the file carries none
/// (GUI-editable after import in the plate table; reported).
pub const DEFAULT_IFC_PLATE_T: f64 = 0.2;

/// Persisted IFC-import preferences (local app settings, key
/// `"ifc_import"`; additive, written only when non-default).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct IfcImportPrefs {
    /// Endpoint merge tolerance (mm).
    pub tol_mm: f64,
    /// Extra scale multiplier on top of the file unit (1 = trust
    /// the file; for files whose unit declaration is wrong).
    pub extra_scale: f64,
}

impl Default for IfcImportPrefs {
    fn default() -> Self {
        Self {
            tol_mm: DEFAULT_IFC_TOL_MM,
            extra_scale: 1.0,
        }
    }
}

impl IfcImportPrefs {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }

    pub fn sanitized(mut self) -> Self {
        if !(self.tol_mm.is_finite() && (0.0..=10_000.0).contains(&self.tol_mm)) {
            self.tol_mm = DEFAULT_IFC_TOL_MM;
        }
        if !(self.extra_scale.is_finite() && self.extra_scale > 0.0 && self.extra_scale <= 1.0e6) {
            self.extra_scale = 1.0;
        }
        self
    }
}

/// Options for one IFC import / preview.
#[derive(Debug, Clone, PartialEq)]
pub struct IfcImportOptions {
    pub tol_m: f64,
    pub extra_scale: f64,
}

impl Default for IfcImportOptions {
    fn default() -> Self {
        Self {
            tol_m: DEFAULT_IFC_TOL_MM / 1000.0,
            extra_scale: 1.0,
        }
    }
}

impl IfcImportOptions {
    pub fn from_prefs(prefs: &IfcImportPrefs) -> Self {
        Self {
            tol_m: prefs.tol_mm / 1000.0,
            extra_scale: prefs.extra_scale,
        }
    }
}

/// Import preview / report: what the file contains and what will
/// happen to it — nothing is skipped silently.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct IfcPreview {
    /// Schema from `FILE_SCHEMA` (e.g. `IFC4`, `IFC2X3`).
    pub schema: String,
    /// Length unit as declared (`METRE`, `MILLI METRE`, …).
    pub unit_name: String,
    /// Scale from file units to metres actually used (file unit ×
    /// the GUI extra scale).
    pub unit_scale: f64,
    /// Product entity counts by type (beams, doors, …).
    pub entity_counts: Vec<(String, usize)>,
    /// Members / plates / nodes / sections / materials that will be
    /// created.
    pub members: usize,
    pub plates: usize,
    pub nodes: usize,
    pub sections: usize,
    pub materials: usize,
    /// Everything not imported, by reason.
    pub skipped: Vec<(String, usize)>,
    pub warnings: Vec<String>,
}

// ── STEP Part 21 parsing ─────────────────────────────────────────────

#[derive(Debug, Clone, PartialEq)]
enum Arg {
    Ref(u32),
    Str(String),
    /// Enumeration literal without the dots (`.METRE.` → `METRE`).
    Enum(String),
    Num(f64),
    List(Vec<Arg>),
    /// Typed value `IFCLENGTHMEASURE(1.5)`.
    Typed(String, Vec<Arg>),
    Null,
    Star,
}

impl Arg {
    fn as_ref(&self) -> Option<u32> {
        match self {
            Arg::Ref(id) => Some(*id),
            _ => None,
        }
    }
    fn as_str(&self) -> Option<&str> {
        match self {
            Arg::Str(s) => Some(s),
            _ => None,
        }
    }
    fn as_num(&self) -> Option<f64> {
        match self {
            Arg::Num(v) => Some(*v),
            Arg::Typed(_, args) => args.first().and_then(Arg::as_num),
            _ => None,
        }
    }
    fn as_list(&self) -> Option<&[Arg]> {
        match self {
            Arg::List(items) => Some(items),
            _ => None,
        }
    }
}

#[derive(Debug, Clone)]
struct Entity {
    ty: String,
    args: Vec<Arg>,
}

struct StepFile {
    schema: String,
    entities: HashMap<u32, Entity>,
    /// Entity ids in file order (deterministic import order).
    order: Vec<u32>,
}

/// Strip `/* … */` comments outside string literals.
fn strip_comments(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    let mut chars = text.chars().peekable();
    let mut in_str = false;
    while let Some(c) = chars.next() {
        if in_str {
            out.push(c);
            if c == '\'' {
                if chars.peek() == Some(&'\'') {
                    out.push(chars.next().unwrap());
                } else {
                    in_str = false;
                }
            }
        } else if c == '\'' {
            in_str = true;
            out.push(c);
        } else if c == '/' && chars.peek() == Some(&'*') {
            chars.next();
            let mut prev = '\0';
            for c in chars.by_ref() {
                if prev == '*' && c == '/' {
                    break;
                }
                prev = c;
            }
            out.push(' ');
        } else {
            out.push(c);
        }
    }
    out
}

struct ArgParser<'a> {
    chars: std::iter::Peekable<std::str::Chars<'a>>,
}

impl ArgParser<'_> {
    fn skip_ws(&mut self) {
        while self.chars.peek().is_some_and(|c| c.is_whitespace()) {
            self.chars.next();
        }
    }

    fn value(&mut self) -> Result<Arg, String> {
        self.skip_ws();
        match self.chars.peek().copied() {
            Some('$') => {
                self.chars.next();
                Ok(Arg::Null)
            }
            Some('*') => {
                self.chars.next();
                Ok(Arg::Star)
            }
            Some('#') => {
                self.chars.next();
                let mut s = String::new();
                while self.chars.peek().is_some_and(|c| c.is_ascii_digit()) {
                    s.push(self.chars.next().unwrap());
                }
                s.parse()
                    .map(Arg::Ref)
                    .map_err(|_| "bad entity reference".to_string())
            }
            Some('\'') => {
                self.chars.next();
                let mut s = String::new();
                loop {
                    match self.chars.next() {
                        None => return Err("unterminated string".into()),
                        Some('\'') => {
                            if self.chars.peek() == Some(&'\'') {
                                self.chars.next();
                                s.push('\'');
                            } else {
                                break;
                            }
                        }
                        Some(c) => s.push(c),
                    }
                }
                Ok(Arg::Str(decode_step_string(&s)))
            }
            Some('.') => {
                // Enumeration .NAME. or a number like .5
                let mut look = self.chars.clone();
                look.next();
                if look.peek().is_some_and(|c| c.is_ascii_digit()) {
                    return self.number();
                }
                self.chars.next();
                let mut s = String::new();
                while let Some(&c) = self.chars.peek() {
                    if c == '.' {
                        break;
                    }
                    s.push(c);
                    self.chars.next();
                }
                self.chars.next(); // closing dot
                Ok(Arg::Enum(s))
            }
            Some('(') => {
                self.chars.next();
                let mut items = Vec::new();
                loop {
                    self.skip_ws();
                    if self.chars.peek() == Some(&')') {
                        self.chars.next();
                        break;
                    }
                    items.push(self.value()?);
                    self.skip_ws();
                    match self.chars.next() {
                        Some(',') => {}
                        Some(')') => break,
                        other => return Err(format!("expected ',' or ')' in list, got {other:?}")),
                    }
                }
                Ok(Arg::List(items))
            }
            Some(c) if c.is_ascii_alphabetic() || c == '_' => {
                let mut name = String::new();
                while self
                    .chars
                    .peek()
                    .is_some_and(|c| c.is_ascii_alphanumeric() || *c == '_')
                {
                    name.push(self.chars.next().unwrap());
                }
                self.skip_ws();
                if self.chars.peek() == Some(&'(') {
                    // Typed value: parse the parenthesised args.
                    match self.value()? {
                        Arg::List(args) => Ok(Arg::Typed(name.to_ascii_uppercase(), args)),
                        _ => Err("typed value without argument list".into()),
                    }
                } else {
                    // Bare keyword (TRUE/FALSE in some writers).
                    Ok(Arg::Enum(name.to_ascii_uppercase()))
                }
            }
            Some(_) => self.number(),
            None => Err("unexpected end of entity".into()),
        }
    }

    fn number(&mut self) -> Result<Arg, String> {
        let mut s = String::new();
        while self
            .chars
            .peek()
            .is_some_and(|c| c.is_ascii_digit() || matches!(c, '+' | '-' | '.' | 'E' | 'e'))
        {
            s.push(self.chars.next().unwrap());
        }
        s.parse::<f64>()
            .map(Arg::Num)
            .map_err(|_| format!("bad number \"{s}\""))
    }
}

/// Decode the common STEP string escapes (`\X2\…\X0\` UTF-16 hex,
/// `\X\HH` latin-1); anything else is left as written (partial).
fn decode_step_string(s: &str) -> String {
    if !s.contains('\\') {
        return s.to_string();
    }
    let mut out = String::new();
    let mut rest = s;
    while let Some(pos) = rest.find('\\') {
        out.push_str(&rest[..pos]);
        let tail = &rest[pos..];
        if let Some(hex) = tail.strip_prefix("\\X2\\") {
            if let Some(end) = hex.find("\\X0\\") {
                let units: Vec<u16> = (0..end)
                    .step_by(4)
                    .filter_map(|i| u16::from_str_radix(hex.get(i..i + 4)?, 16).ok())
                    .collect();
                out.push_str(&String::from_utf16_lossy(&units));
                rest = &hex[end + 4..];
                continue;
            }
        }
        if let Some(hex) = tail.strip_prefix("\\X\\")
            && let Some(byte) = hex.get(..2).and_then(|h| u8::from_str_radix(h, 16).ok())
        {
            out.push(byte as char);
            rest = &hex[2..];
            continue;
        }
        out.push('\\');
        rest = &tail[1..];
    }
    out.push_str(rest);
    out
}

fn parse_step(text: &str) -> Result<StepFile, String> {
    let text = strip_comments(text.strip_prefix('\u{feff}').unwrap_or(text));
    let mut schema = String::new();
    if let Some(pos) = text.to_ascii_uppercase().find("FILE_SCHEMA") {
        let tail = &text[pos..];
        if let Some(start) = tail.find('\'')
            && let Some(end) = tail[start + 1..].find('\'')
        {
            schema = tail[start + 1..start + 1 + end].to_string();
        }
    }
    // Split into statements at ';' outside strings.
    let mut statements = Vec::new();
    let mut cur = String::new();
    let mut in_str = false;
    let mut chars = text.chars().peekable();
    while let Some(c) = chars.next() {
        if in_str {
            cur.push(c);
            if c == '\'' {
                if chars.peek() == Some(&'\'') {
                    cur.push(chars.next().unwrap());
                } else {
                    in_str = false;
                }
            }
        } else if c == '\'' {
            in_str = true;
            cur.push(c);
        } else if c == ';' {
            statements.push(std::mem::take(&mut cur));
        } else {
            cur.push(c);
        }
    }
    let mut entities = HashMap::new();
    let mut order = Vec::new();
    for stmt in statements {
        let stmt = stmt.trim();
        if !stmt.starts_with('#') {
            continue;
        }
        let Some((lhs, rhs)) = stmt.split_once('=') else {
            continue;
        };
        let Ok(id) = lhs[1..].trim().parse::<u32>() else {
            continue;
        };
        let rhs = rhs.trim();
        // Complex entity instance (#1=(A(...)B(...))) — not in our
        // subset; counted as skipped by type name COMPLEX.
        if rhs.starts_with('(') {
            entities.insert(
                id,
                Entity {
                    ty: "COMPLEX".into(),
                    args: Vec::new(),
                },
            );
            order.push(id);
            continue;
        }
        let Some(open) = rhs.find('(') else { continue };
        let ty = rhs[..open].trim().to_ascii_uppercase();
        let mut parser = ArgParser {
            chars: rhs[open..].chars().peekable(),
        };
        let args = match parser.value() {
            Ok(Arg::List(args)) => args,
            _ => continue,
        };
        if entities.insert(id, Entity { ty, args }).is_none() {
            order.push(id);
        }
    }
    if entities.is_empty() {
        return Err("no IFC entities found (not a STEP Part 21 file?)".into());
    }
    Ok(StepFile {
        schema,
        entities,
        order,
    })
}

// ── Geometry helpers ─────────────────────────────────────────────────

type V3 = [f64; 3];

fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn scale_v(a: V3, s: f64) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn unit_v(a: V3) -> Option<V3> {
    let l = dot(a, a).sqrt();
    (l > 0.0 && l.is_finite()).then(|| scale_v(a, 1.0 / l))
}

/// Rigid transform: origin + orthonormal basis columns (x, y, z).
#[derive(Debug, Clone, Copy)]
struct Xform {
    origin: V3,
    basis: [V3; 3],
}

impl Xform {
    fn identity() -> Self {
        Self {
            origin: [0.0; 3],
            basis: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        }
    }
    fn point(&self, p: V3) -> V3 {
        add(
            self.origin,
            add(
                scale_v(self.basis[0], p[0]),
                add(scale_v(self.basis[1], p[1]), scale_v(self.basis[2], p[2])),
            ),
        )
    }
    fn dir(&self, d: V3) -> V3 {
        add(
            scale_v(self.basis[0], d[0]),
            add(scale_v(self.basis[1], d[1]), scale_v(self.basis[2], d[2])),
        )
    }
    /// `self ∘ inner` (apply inner first).
    fn compose(&self, inner: &Xform) -> Xform {
        Xform {
            origin: self.point(inner.origin),
            basis: [
                self.dir(inner.basis[0]),
                self.dir(inner.basis[1]),
                self.dir(inner.basis[2]),
            ],
        }
    }
}

// ── Entity interpretation ────────────────────────────────────────────

struct Ctx<'a> {
    step: &'a StepFile,
    /// File-unit → metre scale (unit × extra scale).
    scale: f64,
}

impl Ctx<'_> {
    fn entity(&self, arg: &Arg) -> Option<&Entity> {
        self.step.entities.get(&arg.as_ref()?)
    }

    /// IfcCartesianPoint → scaled coordinates (2D points get z = 0).
    fn point(&self, arg: &Arg) -> Option<V3> {
        let e = self.entity(arg)?;
        if e.ty != "IFCCARTESIANPOINT" {
            return None;
        }
        let coords = e.args.first()?.as_list()?;
        let g = |i: usize| coords.get(i).and_then(Arg::as_num).unwrap_or(0.0) * self.scale;
        Some([g(0), g(1), g(2)])
    }

    /// IfcDirection → unit vector (unscaled).
    fn direction(&self, arg: &Arg) -> Option<V3> {
        let e = self.entity(arg)?;
        if e.ty != "IFCDIRECTION" {
            return None;
        }
        let ratios = e.args.first()?.as_list()?;
        let g = |i: usize| ratios.get(i).and_then(Arg::as_num).unwrap_or(0.0);
        unit_v([g(0), g(1), g(2)])
    }

    /// IfcAxis2Placement3D → transform (scaled origin).
    fn axis2_3d(&self, arg: &Arg) -> Option<Xform> {
        let e = self.entity(arg)?;
        if e.ty != "IFCAXIS2PLACEMENT3D" {
            return None;
        }
        let origin = self.point(e.args.first()?)?;
        let z = e
            .args
            .get(1)
            .and_then(|a| self.direction(a))
            .unwrap_or([0.0, 0.0, 1.0]);
        let x_hint = e
            .args
            .get(2)
            .and_then(|a| self.direction(a))
            // Default RefDirection (IFC: chosen so the placement is
            // as close to the world axes as possible).
            .unwrap_or(if z[0].abs() < 0.9 {
                [1.0, 0.0, 0.0]
            } else {
                [0.0, 1.0, 0.0]
            });
        // Orthonormalise: y = z × x, x = y × z.
        let y = unit_v(cross(z, x_hint))?;
        let x = cross(y, z);
        Some(Xform {
            origin,
            basis: [x, y, z],
        })
    }

    /// IfcLocalPlacement chain → world transform.  Depth-capped;
    /// a broken link falls back to identity (reported by caller via
    /// the `ok` flag).
    fn placement(&self, arg: &Arg) -> (Xform, bool) {
        let mut chain = Vec::new();
        let mut cur = arg.clone();
        let mut ok = true;
        for _ in 0..32 {
            let Some(e) = self.entity(&cur) else {
                ok = false;
                break;
            };
            if e.ty != "IFCLOCALPLACEMENT" {
                ok = false;
                break;
            }
            match e.args.get(1).and_then(|a| self.axis2_3d(a)) {
                Some(xf) => chain.push(xf),
                None => {
                    ok = false;
                    chain.push(Xform::identity());
                }
            }
            match e.args.first() {
                Some(parent @ Arg::Ref(_)) => cur = parent.clone(),
                _ => break,
            }
        }
        let mut world = Xform::identity();
        for xf in chain.iter().rev() {
            world = world.compose(xf);
        }
        (world, ok)
    }
}

/// SI prefix → factor.
fn si_prefix(prefix: &str) -> Option<f64> {
    Some(match prefix {
        "EXA" => 1.0e18,
        "PETA" => 1.0e15,
        "TERA" => 1.0e12,
        "GIGA" => 1.0e9,
        "MEGA" => 1.0e6,
        "KILO" => 1.0e3,
        "HECTO" => 1.0e2,
        "DECA" => 1.0e1,
        "DECI" => 1.0e-1,
        "CENTI" => 1.0e-2,
        "MILLI" => 1.0e-3,
        "MICRO" => 1.0e-6,
        "NANO" => 1.0e-9,
        _ => return None,
    })
}

/// Length unit from IfcUnitAssignment: (display name, scale to m).
/// Falls back to metres with a warning when undeclared.
fn length_unit(step: &StepFile) -> (String, f64, Option<String>) {
    for id in &step.order {
        let e = &step.entities[id];
        if e.ty != "IFCUNITASSIGNMENT" {
            continue;
        }
        let Some(units) = e.args.first().and_then(Arg::as_list) else {
            continue;
        };
        for u in units {
            let Some(unit) = u.as_ref().and_then(|id| step.entities.get(&id)) else {
                continue;
            };
            match unit.ty.as_str() {
                // IfcSIUnit(Dimensions, UnitType, Prefix, Name)
                "IFCSIUNIT" => {
                    let is_length =
                        matches!(unit.args.get(1), Some(Arg::Enum(s)) if s == "LENGTHUNIT");
                    if !is_length {
                        continue;
                    }
                    let prefix = match unit.args.get(2) {
                        Some(Arg::Enum(s)) => Some(s.clone()),
                        _ => None,
                    };
                    let name = match unit.args.get(3) {
                        Some(Arg::Enum(s)) => s.clone(),
                        _ => "METRE".into(),
                    };
                    if name != "METRE" {
                        return (
                            name.clone(),
                            1.0,
                            Some(format!(
                                "SI length unit {name} is not METRE; assuming metres (partial)"
                            )),
                        );
                    }
                    let factor = prefix.as_deref().and_then(si_prefix).unwrap_or(1.0);
                    let display = match &prefix {
                        Some(p) => format!("{p} METRE"),
                        None => "METRE".into(),
                    };
                    return (display, factor, None);
                }
                // IfcConversionBasedUnit(Dimensions, UnitType, Name,
                // ConversionFactor: IfcMeasureWithUnit(Value, Unit))
                "IFCCONVERSIONBASEDUNIT" => {
                    let is_length =
                        matches!(unit.args.get(1), Some(Arg::Enum(s)) if s == "LENGTHUNIT");
                    if !is_length {
                        continue;
                    }
                    let name = unit
                        .args
                        .get(2)
                        .and_then(Arg::as_str)
                        .unwrap_or("conversion unit")
                        .to_string();
                    let factor = unit
                        .args
                        .get(3)
                        .and_then(|a| a.as_ref())
                        .and_then(|id| step.entities.get(&id))
                        .and_then(|m| m.args.first().and_then(Arg::as_num));
                    if let Some(f) = factor.filter(|f| *f > 0.0 && f.is_finite()) {
                        return (name, f, None);
                    }
                    return (
                        name,
                        1.0,
                        Some("conversion-based length unit without a factor; assuming metres (partial)".into()),
                    );
                }
                _ => {}
            }
        }
    }
    (
        "METRE (assumed)".into(),
        1.0,
        Some("no length unit declared; assuming metres — use the extra scale if the model is the wrong size".into()),
    )
}

/// A parametric profile resolved to a section shape.
struct Profile {
    shape: SectionShape,
    /// Dedup key (kind + dims in mm, rounded).
    key: String,
    /// Generated section name when the profile carries none.
    auto_name: String,
    name: Option<String>,
    /// Profile position offset in profile-plane metres (x, y).
    offset: [f64; 2],
}

impl Ctx<'_> {
    fn profile_offset(&self, arg: Option<&Arg>) -> [f64; 2] {
        // IfcAxis2Placement2D(Location: IfcCartesianPoint, RefDirection)
        let Some(e) = arg.and_then(|a| self.entity(a)) else {
            return [0.0, 0.0];
        };
        if e.ty != "IFCAXIS2PLACEMENT2D" {
            return [0.0, 0.0];
        }
        match e.args.first().and_then(|a| self.point(a)) {
            Some(p) => [p[0], p[1]],
            None => [0.0, 0.0],
        }
    }

    /// Resolve a profile entity; `Err(reason)` for unsupported types
    /// (counted in the skipped report by the caller).
    fn profile(&self, arg: &Arg) -> Result<Profile, String> {
        let e = self
            .entity(arg)
            .ok_or_else(|| "profile reference unresolved".to_string())?;
        let name = e
            .args
            .get(1)
            .and_then(Arg::as_str)
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(str::to_string);
        let offset = self.profile_offset(e.args.get(2));
        let dim = |i: usize| -> Result<f64, String> {
            e.args
                .get(i)
                .and_then(Arg::as_num)
                .map(|v| v * self.scale)
                .filter(|v| *v > 0.0 && v.is_finite())
                .ok_or_else(|| format!("{} dimension {} missing/invalid", e.ty, i))
        };
        let mm = |v: f64| (v * 1000.0).round() as i64;
        let (shape, key, auto_name) = match e.ty.as_str() {
            // IfcRectangleProfileDef(Type, Name, Position, XDim, YDim)
            "IFCRECTANGLEPROFILEDEF" => {
                let (b, h) = (dim(3)?, dim(4)?);
                (
                    SectionShape::User(UserShape::SolidRect { b, h }),
                    format!("rect{}x{}", mm(b), mm(h)),
                    format!("IFC Rect {}x{}", mm(b), mm(h)),
                )
            }
            // IfcCircleProfileDef(Type, Name, Position, Radius)
            "IFCCIRCLEPROFILEDEF" => {
                let d = dim(3)? * 2.0;
                (
                    SectionShape::User(UserShape::SolidCircle { d }),
                    format!("circle{}", mm(d)),
                    format!("IFC Circle D{}", mm(d)),
                )
            }
            // IfcCircleHollowProfileDef(..., Radius, WallThickness)
            "IFCCIRCLEHOLLOWPROFILEDEF" => {
                let (d, t) = (dim(3)? * 2.0, dim(4)?);
                (
                    SectionShape::User(UserShape::Pipe { d, t }),
                    format!("pipe{}x{}", mm(d), mm(t)),
                    format!("IFC Pipe {}x{}", mm(d), mm(t)),
                )
            }
            // IfcRectangleHollowProfileDef(..., XDim, YDim,
            // WallThickness, ...) — box with tw = tf = wall.
            "IFCRECTANGLEHOLLOWPROFILEDEF" => {
                let (b, h, t) = (dim(3)?, dim(4)?, dim(5)?);
                (
                    SectionShape::User(UserShape::Box { b, h, tw: t, tf: t }),
                    format!("box{}x{}x{}", mm(b), mm(h), mm(t)),
                    format!("IFC Box {}x{}x{}", mm(b), mm(h), mm(t)),
                )
            }
            // IfcIShapeProfileDef(..., OverallWidth, OverallDepth,
            // WebThickness, FlangeThickness, ...)
            "IFCISHAPEPROFILEDEF" => {
                let (b, h, tw, tf) = (dim(3)?, dim(4)?, dim(5)?, dim(6)?);
                (
                    SectionShape::User(UserShape::I { h, b, tw, tf }),
                    format!("i{}x{}x{}x{}", mm(h), mm(b), mm(tw), mm(tf)),
                    format!("IFC I {}x{}x{}x{}", mm(h), mm(b), mm(tw), mm(tf)),
                )
            }
            other => return Err(format!("profile {other}")),
        };
        Ok(Profile {
            shape,
            key,
            auto_name,
            name,
            offset,
        })
    }
}

/// Material name for an element from IfcRelAssociatesMaterial.
/// Handles IfcMaterial, IfcMaterialList (first), and layer-set
/// usages (first layer's material); deeper structures → None.
fn material_names(step: &StepFile) -> HashMap<u32, String> {
    fn material_name(step: &StepFile, arg: &Arg, depth: usize) -> Option<String> {
        if depth > 4 {
            return None;
        }
        let e = step.entities.get(&arg.as_ref()?)?;
        match e.ty.as_str() {
            "IFCMATERIAL" => e.args.first().and_then(Arg::as_str).map(str::to_string),
            "IFCMATERIALLIST" => e
                .args
                .first()
                .and_then(Arg::as_list)
                .and_then(|items| items.first())
                .and_then(|a| material_name(step, a, depth + 1)),
            // IfcMaterialLayerSetUsage(ForLayerSet, ...)
            "IFCMATERIALLAYERSETUSAGE" => e
                .args
                .first()
                .and_then(|a| material_name(step, a, depth + 1)),
            // IfcMaterialLayerSet(MaterialLayers, ...)
            "IFCMATERIALLAYERSET" => e
                .args
                .first()
                .and_then(Arg::as_list)
                .and_then(|items| items.first())
                .and_then(|a| material_name(step, a, depth + 1)),
            // IfcMaterialLayer(Material, ...)
            "IFCMATERIALLAYER" => e
                .args
                .first()
                .and_then(|a| material_name(step, a, depth + 1)),
            // IfcMaterialProfileSetUsage / IfcMaterialProfileSet /
            // IfcMaterialProfile(Material, ...)
            "IFCMATERIALPROFILESETUSAGE" | "IFCMATERIALPROFILE" => e
                .args
                .first()
                .and_then(|a| material_name(step, a, depth + 1)),
            "IFCMATERIALPROFILESET" => e
                .args
                .get(2)
                .and_then(Arg::as_list)
                .and_then(|items| items.first())
                .and_then(|a| material_name(step, a, depth + 1)),
            _ => None,
        }
    }
    let mut out = HashMap::new();
    for id in &step.order {
        let e = &step.entities[id];
        if e.ty != "IFCRELASSOCIATESMATERIAL" {
            continue;
        }
        // (GlobalId, Owner, Name, Description, RelatedObjects,
        //  RelatingMaterial)
        let Some(name) = e.args.get(5).and_then(|a| material_name(step, a, 0)) else {
            continue;
        };
        if let Some(objects) = e.args.get(4).and_then(Arg::as_list) {
            for obj in objects {
                if let Some(obj_id) = obj.as_ref() {
                    out.entry(obj_id).or_insert_with(|| name.clone());
                }
            }
        }
    }
    out
}

/// Default elastic values by material-name heuristic (partial —
/// GUI-editable after import, reported in the preview warnings).
fn material_defaults(name: &str) -> (f64, f64, f64) {
    let lower = name.to_ascii_lowercase();
    let concrete = lower.contains("concrete")
        || name.contains("混凝土")
        || (lower.starts_with('c')
            && lower[1..].chars().take(2).all(|c| c.is_ascii_digit())
            && lower.len() >= 3);
    if concrete {
        (30.0e9, 0.2, 2500.0)
    } else {
        (206.0e9, 0.3, 7850.0)
    }
}

// ── Representation extraction ────────────────────────────────────────

/// One representation item with its representation identifier
/// (`Body` / `Axis` / …).
struct RepItem<'a> {
    identifier: String,
    entity: &'a Entity,
}

fn rep_items<'a>(ctx: &'a Ctx<'a>, product: &Entity) -> Vec<RepItem<'a>> {
    let mut out = Vec::new();
    let Some(shape) = product.args.get(6).and_then(|a| ctx.entity(a)) else {
        return out;
    };
    if shape.ty != "IFCPRODUCTDEFINITIONSHAPE" {
        return out;
    }
    let Some(reps) = shape.args.get(2).and_then(Arg::as_list) else {
        return out;
    };
    for rep_arg in reps {
        let Some(rep) = ctx.entity(rep_arg) else {
            continue;
        };
        if rep.ty != "IFCSHAPEREPRESENTATION" {
            continue;
        }
        let identifier = rep
            .args
            .get(1)
            .and_then(Arg::as_str)
            .unwrap_or("")
            .to_string();
        if let Some(items) = rep.args.get(3).and_then(Arg::as_list) {
            for item in items {
                if let Some(e) = ctx.entity(item) {
                    out.push(RepItem {
                        identifier: identifier.clone(),
                        entity: e,
                    });
                }
            }
        }
    }
    out
}

/// Polyline points (world, via `placement`) from an IfcPolyline.
fn polyline_points(ctx: &Ctx, e: &Entity, placement: &Xform) -> Option<Vec<V3>> {
    if e.ty != "IFCPOLYLINE" {
        return None;
    }
    let pts = e.args.first()?.as_list()?;
    let mut out = Vec::new();
    for p in pts {
        out.push(placement.point(ctx.point(p)?));
    }
    (out.len() >= 2).then_some(out)
}

/// An extruded-area solid resolved in world coordinates.
struct Extrusion {
    /// Start point of the profile plane origin (world).
    start: V3,
    /// Unit extrusion direction (world).
    dir: V3,
    /// Extrusion depth (m).
    depth: f64,
    /// World directions of the profile-plane x / y axes.
    profile_axes: [V3; 2],
    profile_arg: Arg,
}

fn extrusion(ctx: &Ctx, e: &Entity, placement: &Xform) -> Option<Extrusion> {
    if e.ty != "IFCEXTRUDEDAREASOLID" {
        return None;
    }
    // (SweptArea, Position, ExtrudedDirection, Depth)
    let profile_arg = e.args.first()?.clone();
    let solid = e
        .args
        .get(1)
        .and_then(|a| ctx.axis2_3d(a))
        .unwrap_or_else(Xform::identity);
    let local_dir = e
        .args
        .get(2)
        .and_then(|a| ctx.direction(a))
        .unwrap_or([0.0, 0.0, 1.0]);
    let depth = e.args.get(3).and_then(Arg::as_num)? * ctx.scale;
    if !(depth > 0.0 && depth.is_finite()) {
        return None;
    }
    let world = placement.compose(&solid);
    Some(Extrusion {
        start: world.origin,
        dir: unit_v(world.dir(local_dir))?,
        depth,
        profile_axes: [world.basis[0], world.basis[1]],
        profile_arg,
    })
}

/// Shell surface polygons (world) from an
/// IfcShellBasedSurfaceModel / IfcFaceBasedSurfaceModel item.
fn shell_polygons(ctx: &Ctx, e: &Entity, placement: &Xform) -> Vec<Vec<V3>> {
    let mut out = Vec::new();
    if !matches!(
        e.ty.as_str(),
        "IFCSHELLBASEDSURFACEMODEL" | "IFCFACEBASEDSURFACEMODEL"
    ) {
        return out;
    }
    let Some(shells) = e.args.first().and_then(Arg::as_list) else {
        return out;
    };
    for shell_arg in shells {
        let Some(shell) = ctx.entity(shell_arg) else {
            continue;
        };
        if !matches!(shell.ty.as_str(), "IFCOPENSHELL" | "IFCCLOSEDSHELL") {
            continue;
        }
        let Some(faces) = shell.args.first().and_then(Arg::as_list) else {
            continue;
        };
        for face_arg in faces {
            let Some(face) = ctx.entity(face_arg) else {
                continue;
            };
            if face.ty != "IFCFACE" {
                continue;
            }
            let Some(bounds) = face.args.first().and_then(Arg::as_list) else {
                continue;
            };
            for bound_arg in bounds {
                let Some(bound) = ctx.entity(bound_arg) else {
                    continue;
                };
                if !matches!(bound.ty.as_str(), "IFCFACEOUTERBOUND" | "IFCFACEBOUND") {
                    continue;
                }
                let Some(loop_e) = bound.args.first().and_then(|a| ctx.entity(a)) else {
                    continue;
                };
                if loop_e.ty != "IFCPOLYLOOP" {
                    continue;
                }
                let Some(pts) = loop_e.args.first().and_then(Arg::as_list) else {
                    continue;
                };
                let mut poly = Vec::new();
                for p in pts {
                    if let Some(w) = ctx.point(p) {
                        poly.push(placement.point(w));
                    }
                }
                // Drop a repeated closing point.
                if poly.len() > 3
                    && let (Some(first), Some(last)) = (poly.first(), poly.last())
                    && dot(sub(*first, *last), sub(*first, *last)) < 1.0e-18
                {
                    poly.pop();
                }
                if poly.len() >= 3 {
                    out.push(poly);
                }
            }
        }
    }
    out
}

/// Profile outline points (profile-plane metres) for an arbitrary
/// closed profile with a polyline outer curve.
fn arbitrary_profile_points(ctx: &Ctx, arg: &Arg) -> Option<Vec<[f64; 2]>> {
    let e = ctx.entity(arg)?;
    if e.ty != "IFCARBITRARYCLOSEDPROFILEDEF" {
        return None;
    }
    // (ProfileType, ProfileName, OuterCurve)
    let curve = ctx.entity(e.args.get(2)?)?;
    if curve.ty != "IFCPOLYLINE" {
        return None;
    }
    let pts = curve.args.first()?.as_list()?;
    let mut out = Vec::new();
    for p in pts {
        let w = ctx.point(p)?;
        out.push([w[0], w[1]]);
    }
    if out.len() > 3 && out.first() == out.last() {
        out.pop();
    }
    (out.len() >= 3).then_some(out)
}

// ── Build ────────────────────────────────────────────────────────────

const PRODUCT_TYPES: &[&str] = &[
    "IFCBEAM",
    "IFCCOLUMN",
    "IFCMEMBER",
    "IFCPLATE",
    "IFCSLAB",
    "IFCWALL",
    "IFCWALLSTANDARDCASE",
    "IFCDOOR",
    "IFCWINDOW",
    "IFCOPENINGELEMENT",
    "IFCSTAIR",
    "IFCSTAIRFLIGHT",
    "IFCRAILING",
    "IFCFOOTING",
    "IFCPILE",
    "IFCCURTAINWALL",
    "IFCROOF",
    "IFCRAMP",
    "IFCCOVERING",
    "IFCBUILDINGELEMENTPROXY",
    "IFCFURNISHINGELEMENT",
    "IFCSTRUCTURALCURVEMEMBER",
    "IFCSTRUCTURALSURFACEMEMBER",
    "IFCREINFORCINGBAR",
    "IFCTENDON",
    "IFCCHIMNEY",
    "IFCSHADINGDEVICE",
    "IFCELEMENTASSEMBLY",
    "IFCVIRTUALELEMENT",
    "COMPLEX",
];

const MEMBER_TYPES: &[&str] = &["IFCBEAM", "IFCCOLUMN", "IFCMEMBER"];
const PLATE_TYPES: &[&str] = &["IFCPLATE", "IFCSLAB", "IFCWALL", "IFCWALLSTANDARDCASE"];

fn bump(counts: &mut Vec<(String, usize)>, key: &str) {
    if let Some((_, n)) = counts.iter_mut().find(|(k, _)| k == key) {
        *n += 1;
    } else {
        counts.push((key.to_string(), 1));
    }
}

struct Builder {
    nodes: Vec<EditNode>,
    merger: NodeMerger,
    members: Vec<EditMember>,
    plates: Vec<EditPlate>,
    sections: Vec<SectionProp>,
    section_by_key: HashMap<String, SectionId>,
    materials: Vec<MaterialProp>,
    material_by_name: HashMap<String, MaterialId>,
    skipped: Vec<(String, usize)>,
    warnings: Vec<String>,
    default_thickness: usize,
    estimated_profiles: usize,
}

impl Builder {
    fn node_at(&mut self, p: V3) -> NodeId {
        if let Some(idx) = self.merger.find(p) {
            return NodeId(idx as u32);
        }
        let idx = self.merger.push(p);
        debug_assert_eq!(idx, self.nodes.len());
        self.nodes.push(EditNode {
            id: NodeId(idx as u32),
            x: p[0],
            y: p[1],
            z: p[2],
        });
        NodeId(idx as u32)
    }

    fn section_id(&mut self, profile: &Profile) -> Option<SectionId> {
        if let Some(id) = self.section_by_key.get(&profile.key) {
            return Some(*id);
        }
        let id = SectionId(self.sections.len() as u32 + 1);
        let name = profile
            .name
            .clone()
            .unwrap_or_else(|| profile.auto_name.clone());
        // A profile name already used for different dims gets a
        // suffix so names stay unique in the library.
        let name = if self.sections.iter().any(|s| s.name == name) {
            format!("{name} ({})", profile.auto_name)
        } else {
            name
        };
        match SectionProp::new(id, &name, profile.shape.clone()) {
            Ok(prop) => {
                self.sections.push(prop);
                self.section_by_key.insert(profile.key.clone(), id);
                Some(id)
            }
            Err(_) => None,
        }
    }

    fn material_id(&mut self, name: &str) -> MaterialId {
        let key = name.to_ascii_lowercase();
        if let Some(id) = self.material_by_name.get(&key) {
            return *id;
        }
        let id = MaterialId(self.materials.len() as u32 + 1);
        let (e, nu, density) = material_defaults(name);
        self.materials
            .push(MaterialProp::user(id, name, e, nu, density));
        self.material_by_name.insert(key, id);
        id
    }

    fn add_plate_polygon(
        &mut self,
        poly: &[V3],
        thickness: f64,
        material: Option<MaterialId>,
    ) -> usize {
        // Fan-triangulate polygons with more than 4 corners
        // (reported by the caller when it happens).
        let ids: Vec<u32> = poly.iter().map(|p| self.node_at(*p).0).collect();
        let mut made = 0;
        let chunks: Vec<Vec<u32>> = if ids.len() <= 4 {
            vec![ids]
        } else {
            (1..ids.len() - 1)
                .map(|i| vec![ids[0], ids[i], ids[i + 1]])
                .collect()
        };
        for nodes in chunks {
            if nodes.iter().collect::<HashSet<_>>().len() < 3 {
                continue;
            }
            let id = self.plates.len() as u32;
            self.plates.push(EditPlate {
                id,
                nodes,
                thickness,
                material: material.map(|m| m.0),
                kind: Default::default(),
            });
            made += 1;
        }
        made
    }
}

/// Parse the plate thickness our own exporter writes into the plate
/// name (`P3 t=0.2`); external files rarely carry it.
fn thickness_from_name(name: &str) -> Option<f64> {
    let pos = name.find("t=")?;
    let tail = &name[pos + 2..];
    let num: String = tail
        .chars()
        .take_while(|c| c.is_ascii_digit() || matches!(c, '.' | 'e' | 'E' | '-' | '+'))
        .collect();
    num.parse::<f64>()
        .ok()
        .filter(|v| *v > 0.0 && v.is_finite())
}

fn build(step: &StepFile, options: &IfcImportOptions) -> (EditModel, IfcPreview) {
    let (unit_name, unit_factor, unit_warning) = length_unit(step);
    let extra = if options.extra_scale > 0.0 && options.extra_scale.is_finite() {
        options.extra_scale
    } else {
        1.0
    };
    let ctx = Ctx {
        step,
        scale: unit_factor * extra,
    };
    let mat_names = material_names(step);
    let mut preview = IfcPreview {
        schema: if step.schema.is_empty() {
            "(unknown)".into()
        } else {
            step.schema.clone()
        },
        unit_name,
        unit_scale: ctx.scale,
        ..Default::default()
    };
    if let Some(w) = unit_warning {
        preview.warnings.push(w);
    }
    for id in &step.order {
        let ty = &step.entities[id].ty;
        if PRODUCT_TYPES.contains(&ty.as_str()) {
            bump(&mut preview.entity_counts, ty);
        }
    }

    let mut b = Builder {
        nodes: Vec::new(),
        merger: NodeMerger::new(options.tol_m),
        members: Vec::new(),
        plates: Vec::new(),
        sections: Vec::new(),
        section_by_key: HashMap::new(),
        materials: Vec::new(),
        material_by_name: HashMap::new(),
        skipped: Vec::new(),
        warnings: Vec::new(),
        default_thickness: 0,
        estimated_profiles: 0,
    };
    let mut placement_fallbacks = 0usize;
    let mut fan_triangulated = 0usize;

    for id in &step.order {
        let e = &step.entities[id];
        let is_member = MEMBER_TYPES.contains(&e.ty.as_str());
        let is_plate = PLATE_TYPES.contains(&e.ty.as_str());
        if !is_member && !is_plate {
            if PRODUCT_TYPES.contains(&e.ty.as_str()) {
                bump(&mut b.skipped, &format!("{} (not imported)", e.ty));
            }
            continue;
        }
        let name = e
            .args
            .get(2)
            .and_then(Arg::as_str)
            .unwrap_or("")
            .to_string();
        let (placement, placement_ok) = match e.args.get(5) {
            Some(arg @ Arg::Ref(_)) => ctx.placement(arg),
            _ => (Xform::identity(), false),
        };
        if !placement_ok {
            placement_fallbacks += 1;
        }
        let items = rep_items(&ctx, e);
        let material = mat_names.get(id).map(|n| b.material_id(n));

        if is_member {
            // Axis: an 'Axis' polyline wins; else the Body extrusion.
            let mut axis: Option<(V3, V3)> = None;
            let mut extr: Option<Extrusion> = None;
            for item in &items {
                if item.identifier.eq_ignore_ascii_case("axis")
                    && axis.is_none()
                    && let Some(pts) = polyline_points(&ctx, item.entity, &placement)
                {
                    axis = Some((pts[0], *pts.last().unwrap()));
                }
                if extr.is_none() {
                    extr = extrusion(&ctx, item.entity, &placement);
                }
            }
            let mut profile: Option<Profile> = None;
            if let Some(ex) = &extr {
                match ctx.profile(&ex.profile_arg) {
                    Ok(p) => profile = Some(p),
                    Err(reason) => bump(&mut b.skipped, &reason),
                }
            }
            let (start, end, ref_hint) = match (axis, &extr) {
                (Some((a, z)), _) => (a, z, None),
                (None, Some(ex)) => {
                    let offset = profile.as_ref().map_or([0.0, 0.0], |p| p.offset);
                    let shift = add(
                        scale_v(ex.profile_axes[0], offset[0]),
                        scale_v(ex.profile_axes[1], offset[1]),
                    );
                    let a = add(ex.start, shift);
                    (
                        a,
                        add(a, scale_v(ex.dir, ex.depth)),
                        Some(ex.profile_axes[0]),
                    )
                }
                (None, None) => {
                    bump(
                        &mut b.skipped,
                        &format!("{} without axis/extrusion geometry", e.ty),
                    );
                    continue;
                }
            };
            let ni = b.node_at(start);
            let nj = b.node_at(end);
            if ni == nj {
                bump(
                    &mut b.skipped,
                    &format!("{} zero-length after merging", e.ty),
                );
                continue;
            }
            let section_id = profile.as_ref().and_then(|p| b.section_id(p));
            if section_id.is_none() {
                b.estimated_profiles += 1;
            }
            // Solver values follow the resolved library entries (the
            // same sync assign_properties performs).
            let (mut ee, mut gg, mut area, mut iy, mut iz, mut jj) =
                (206.0e9, 79.0e9, 1.0e-3, 2.0e-6, 1.0e-6, 3.0e-6);
            let mut density = 7850.0;
            if let Some(mid) = material
                && let Some(mat) = b.materials.iter().find(|m| m.id == mid)
            {
                ee = mat.e;
                gg = mat.g;
                density = mat.density;
            }
            if let Some(sid) = section_id
                && let Some(sec) = b.sections.iter().find(|s| s.id == sid)
            {
                area = sec.values.area;
                iy = sec.values.iy;
                iz = sec.values.iz;
                jj = sec.values.j;
            }
            let axis_dir = sub(end, start);
            let ref_vec = ref_hint
                .and_then(|hint| {
                    let a = unit_v(axis_dir)?;
                    unit_v(sub(hint, scale_v(a, dot(hint, a))))
                })
                .or_else(|| civil_nx_ref_vec(axis_dir, 0.0))
                .unwrap_or([0.0, 0.0, 1.0]);
            let section = structural_analysis::FrameSection3D::new(ee, gg, area, iy, iz, jj)
                .unwrap_or_else(|_| {
                    structural_analysis::FrameSection3D::new(
                        206.0e9, 79.0e9, 1.0e-3, 2.0e-6, 1.0e-6, 3.0e-6,
                    )
                    .unwrap()
                });
            let mid = MemberId(b.members.len() as u32);
            b.members.push(EditMember {
                id: mid,
                node_i: ni,
                node_j: nj,
                ref_vec,
                section,
                density,
                releases: [false; 6],
                material,
                section_id,
            });
            continue;
        }

        // Plates / slabs / walls.
        let mut made = 0usize;
        for item in &items {
            for poly in shell_polygons(&ctx, item.entity, &placement) {
                let thickness = thickness_from_name(&name).unwrap_or_else(|| {
                    b.default_thickness += 1;
                    DEFAULT_IFC_PLATE_T
                });
                if poly.len() > 4 {
                    fan_triangulated += 1;
                }
                made += b.add_plate_polygon(&poly, thickness, material);
            }
        }
        if made == 0 {
            // Extrusion form.
            let extr = items
                .iter()
                .find_map(|item| extrusion(&ctx, item.entity, &placement));
            if let Some(ex) = extr {
                if let Some(outline) = arbitrary_profile_points(&ctx, &ex.profile_arg) {
                    // Slab/plate outline in the profile plane; the
                    // plate sits at the extrusion start plane and
                    // the depth is the thickness.
                    let poly: Vec<V3> = outline
                        .iter()
                        .map(|p| {
                            add(
                                ex.start,
                                add(
                                    scale_v(ex.profile_axes[0], p[0]),
                                    scale_v(ex.profile_axes[1], p[1]),
                                ),
                            )
                        })
                        .collect();
                    if poly.len() > 4 {
                        fan_triangulated += 1;
                    }
                    made += b.add_plate_polygon(&poly, ex.depth, material);
                } else if let Ok(profile) = ctx.profile(&ex.profile_arg) {
                    // Rectangular profile: slab/plate → outline
                    // plate; wall → vertical plate on the long
                    // footprint direction.
                    if let SectionShape::User(UserShape::SolidRect { b: w, h }) = profile.shape {
                        let (ox, oy) = (profile.offset[0], profile.offset[1]);
                        let corner = |u: f64, v: f64| {
                            add(
                                ex.start,
                                add(
                                    scale_v(ex.profile_axes[0], ox + u),
                                    scale_v(ex.profile_axes[1], oy + v),
                                ),
                            )
                        };
                        if e.ty.starts_with("IFCWALL") {
                            let (long, thick, along_x) =
                                if w >= h { (w, h, true) } else { (h, w, false) };
                            let (a, z) = if along_x {
                                (corner(-long / 2.0, 0.0), corner(long / 2.0, 0.0))
                            } else {
                                (corner(0.0, -long / 2.0), corner(0.0, long / 2.0))
                            };
                            let up = scale_v(ex.dir, ex.depth);
                            made += b.add_plate_polygon(
                                &[a, z, add(z, up), add(a, up)],
                                thick,
                                material,
                            );
                        } else {
                            let poly = vec![
                                corner(-w / 2.0, -h / 2.0),
                                corner(w / 2.0, -h / 2.0),
                                corner(w / 2.0, h / 2.0),
                                corner(-w / 2.0, h / 2.0),
                            ];
                            made += b.add_plate_polygon(&poly, ex.depth, material);
                        }
                    } else {
                        bump(
                            &mut b.skipped,
                            &format!("{} with non-rectangular extrusion profile", e.ty),
                        );
                    }
                } else {
                    bump(
                        &mut b.skipped,
                        &format!("{} with unsupported extrusion profile", e.ty),
                    );
                }
            }
        }
        if made == 0 {
            bump(
                &mut b.skipped,
                &format!("{} without shell/extrusion geometry", e.ty),
            );
        }
    }

    if placement_fallbacks > 0 {
        b.warnings.push(format!(
            "{placement_fallbacks} element(s) had no usable placement; identity assumed (partial)"
        ));
    }
    if b.default_thickness > 0 {
        b.warnings.push(format!(
            "{} plate(s) had no thickness in the file; {} m assumed (edit in the plate table)",
            b.default_thickness, DEFAULT_IFC_PLATE_T
        ));
    }
    if b.estimated_profiles > 0 {
        b.warnings.push(format!(
            "{} member(s) without a supported profile keep the steel default section (partial)",
            b.estimated_profiles
        ));
    }
    if fan_triangulated > 0 {
        b.warnings.push(format!(
            "{fan_triangulated} polygon(s) with >4 corners fan-triangulated into plate elements"
        ));
    }
    if !b.materials.is_empty() {
        b.warnings.push(
            "material elastic values are defaults by name (steel, or concrete when the name says so); edit them in the material table (partial)"
                .into(),
        );
    }
    b.warnings.push(
        "IFC import is partial: axis + parametric profiles only; property sets, openings, curved axes and analysis-view entities are not imported"
            .into(),
    );

    preview.members = b.members.len();
    preview.plates = b.plates.len();
    preview.nodes = b.nodes.len();
    preview.sections = b.sections.len();
    preview.materials = b.materials.len();
    preview.skipped = b.skipped;
    preview.warnings.extend(b.warnings);

    let n_nodes = b.nodes.len() as u32;
    let n_members = b.members.len() as u32;
    let mut model = EditModel::from_parts(
        b.nodes,
        b.members,
        Vec::new(),
        vec![Default::default()],
        Vec::new(),
        crate::edit_model::LoadCaseId(0),
        Vec::new(),
        Vec::new(),
        Vec::new(),
        1,
        0,
        n_nodes,
        n_members,
    );
    model.set_property_parts(b.materials, b.sections, Vec::new());
    let mut plate_data = crate::plate::PlateData::default();
    plate_data.next_id = b.plates.len() as u32;
    plate_data.plates = b.plates;
    model.set_plates_parts(plate_data);
    (model, preview)
}

/// Preview an IFC file (builds the model internally and reports;
/// nothing is committed).
pub fn preview_ifc(text: &str, options: &IfcImportOptions) -> Result<IfcPreview, String> {
    let step = parse_step(text)?;
    Ok(build(&step, options).1)
}

/// Import an IFC file into a model (replace/merge is the caller's
/// commit, one undo step — same path as DXF).
pub fn import_ifc(
    text: &str,
    options: &IfcImportOptions,
) -> Result<(EditModel, ImportReport, IfcPreview), String> {
    let step = parse_step(text)?;
    let (model, preview) = build(&step, options);
    if preview.members == 0 && preview.plates == 0 {
        return Err(
            "no importable IFC elements found (IfcBeam/IfcColumn/IfcMember/IfcPlate/IfcSlab/IfcWall with axis or extrusion geometry)"
                .into(),
        );
    }
    let mut report = ImportReport {
        nodes: preview.nodes,
        members: preview.members,
        plates: preview.plates,
        materials: preview.materials,
        sections: preview.sections,
        ..Default::default()
    };
    for (reason, n) in &preview.skipped {
        report.warnings.push(format!("skipped {n} × {reason}"));
    }
    report.warnings.extend(preview.warnings.iter().cloned());
    Ok((model, report, preview))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::PresetModel;

    /// Hand-written minimal IFC4 in millimetres: one beam (I
    /// profile), one column (rect profile, placement chain through a
    /// storey offset), one slab (arbitrary profile extrusion), one
    /// door (skipped + reported), materials via association.
    const MINI_IFC: &str = "\
ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('ViewDefinition [ReferenceView]'),'2;1');
FILE_NAME('mini','2026-12-20T00:00:00',(''),(''),'test','test','');
FILE_SCHEMA(('IFC4'));
ENDSEC;
DATA;
#1=IFCPROJECT('0aBcDeFgHiJkLmNoPqRsTu',$,'Mini',$,$,$,$,$,#2);
#2=IFCUNITASSIGNMENT((#3));
#3=IFCSIUNIT(*,.LENGTHUNIT.,.MILLI.,.METRE.);
/* beam: placement at origin, Z along +X (axis), X = +Y (width) */
#10=IFCCARTESIANPOINT((0.,0.,3600.));
#11=IFCDIRECTION((1.,0.,0.));
#12=IFCDIRECTION((0.,1.,0.));
#13=IFCAXIS2PLACEMENT3D(#10,#11,#12);
#14=IFCLOCALPLACEMENT($,#13);
#15=IFCCARTESIANPOINT((0.,0.));
#16=IFCAXIS2PLACEMENT2D(#15,$);
#17=IFCISHAPEPROFILEDEF(.AREA.,'H400x200',#16,200.,400.,8.,13.);
#18=IFCCARTESIANPOINT((0.,0.,0.));
#19=IFCAXIS2PLACEMENT3D(#18,$,$);
#20=IFCDIRECTION((0.,0.,1.));
#21=IFCEXTRUDEDAREASOLID(#17,#19,#20,6000.);
#22=IFCSHAPEREPRESENTATION($,'Body','SweptSolid',(#21));
#23=IFCPRODUCTDEFINITIONSHAPE($,$,(#22));
#24=IFCBEAM('1aBcDeFgHiJkLmNoPqRsTu',$,'Beam B1',$,$,#14,#23,$,.BEAM.);
/* column: storey placement z=0, column placement chained */
#30=IFCCARTESIANPOINT((6000.,0.,0.));
#31=IFCAXIS2PLACEMENT3D(#30,$,$);
#32=IFCLOCALPLACEMENT($,#31);
#33=IFCCARTESIANPOINT((0.,0.,0.));
#34=IFCDIRECTION((0.,0.,1.));
#35=IFCDIRECTION((1.,0.,0.));
#36=IFCAXIS2PLACEMENT3D(#33,#34,#35);
#37=IFCLOCALPLACEMENT(#32,#36);
#38=IFCRECTANGLEPROFILEDEF(.AREA.,$,#16,400.,400.);
#39=IFCEXTRUDEDAREASOLID(#38,#19,#20,3600.);
#40=IFCSHAPEREPRESENTATION($,'Body','SweptSolid',(#39));
#41=IFCPRODUCTDEFINITIONSHAPE($,$,(#40));
#42=IFCCOLUMN('2aBcDeFgHiJkLmNoPqRsTu',$,'Column C1',$,$,#37,#41,$,.COLUMN.);
/* slab: arbitrary closed profile, 200 thick */
#50=IFCCARTESIANPOINT((0.,0.));
#51=IFCCARTESIANPOINT((6000.,0.));
#52=IFCCARTESIANPOINT((6000.,4000.));
#53=IFCCARTESIANPOINT((0.,4000.));
#54=IFCPOLYLINE((#50,#51,#52,#53,#50));
#55=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#54);
#56=IFCCARTESIANPOINT((0.,0.,3400.));
#57=IFCAXIS2PLACEMENT3D(#56,$,$);
#58=IFCLOCALPLACEMENT($,#57);
#59=IFCEXTRUDEDAREASOLID(#55,#19,#20,200.);
#60=IFCSHAPEREPRESENTATION($,'Body','SweptSolid',(#59));
#61=IFCPRODUCTDEFINITIONSHAPE($,$,(#60));
#62=IFCSLAB('3aBcDeFgHiJkLmNoPqRsTu',$,'Slab S1',$,$,#58,#61,$,.FLOOR.);
/* door: counted + skipped */
#70=IFCDOOR('4aBcDeFgHiJkLmNoPqRsTu',$,'Door D1',$,$,$,$,$,2100.,900.);
/* materials */
#80=IFCMATERIAL('Q355',$,$);
#81=IFCRELASSOCIATESMATERIAL('5aBcDeFgHiJkLmNoPqRsTu',$,$,$,(#24),#80);
#82=IFCMATERIAL('C40 concrete',$,$);
#83=IFCRELASSOCIATESMATERIAL('6aBcDeFgHiJkLmNoPqRsTu',$,$,$,(#42,#62),#82);
ENDSEC;
END-ISO-10303-21;
";

    #[test]
    fn mini_ifc_mm_units_profiles_and_skipped() {
        let (model, report, preview) = import_ifc(MINI_IFC, &IfcImportOptions::default()).unwrap();
        assert_eq!(preview.schema, "IFC4");
        assert_eq!(preview.unit_name, "MILLI METRE");
        assert!((preview.unit_scale - 0.001).abs() < 1e-12);
        assert_eq!(preview.members, 2, "{preview:?}");
        assert_eq!(preview.plates, 1);
        assert_eq!(preview.sections, 2);
        assert_eq!(preview.materials, 2);
        assert!(
            preview
                .skipped
                .iter()
                .any(|(k, n)| k.contains("IFCDOOR") && *n == 1),
            "{preview:?}"
        );
        assert_eq!(report.members, 2);
        // Beam from (0,0,3.6) to (6,0,3.6); column (6,0,0)->(6,0,3.6)
        // sharing the beam end node.
        assert_eq!(model.n_nodes(), 7, "4 slab + 3 frame nodes");
        let beam = &model.members()[0];
        let (a, b) = (
            model.node(beam.node_i).unwrap(),
            model.node(beam.node_j).unwrap(),
        );
        assert!((a.z - 3.6).abs() < 1e-9 && (b.x - 6.0).abs() < 1e-9);
        let col = &model.members()[1];
        assert_eq!(col.node_j, beam.node_j, "coincident nodes merged");
        // I profile dims in metres.
        let sec = model.section_prop(beam.section_id.unwrap()).unwrap();
        assert_eq!(sec.name, "H400x200");
        assert!((sec.values.depth - 0.4).abs() < 1e-9);
        assert!((sec.values.width - 0.2).abs() < 1e-9);
        // Materials: steel vs concrete defaults by name.
        let steel = model.material(beam.material.unwrap()).unwrap();
        assert!((steel.e - 206.0e9).abs() < 1.0);
        let conc = model.material(col.material.unwrap()).unwrap();
        assert!((conc.e - 30.0e9).abs() < 1.0);
        // Slab plate thickness = extrusion depth.
        let plate = &model.plates().plates[0];
        assert!((plate.thickness - 0.2).abs() < 1e-9);
        assert_eq!(plate.nodes.len(), 4);
    }

    #[test]
    fn own_export_round_trip_portal() {
        let original = PresetModel::Portal.build_edit();
        let (text, _) = crate::ifc::export_ifc(&original, "Portal");
        let (model, _, preview) = import_ifc(&text, &IfcImportOptions::default()).unwrap();
        assert_eq!(preview.members, original.n_members(), "{preview:?}");
        assert_eq!(model.n_nodes(), original.n_nodes());
        // Same node coordinate set (mm rounding).
        let coords = |m: &EditModel| {
            let mut v: Vec<(i64, i64, i64)> = m
                .nodes()
                .iter()
                .map(|n| {
                    (
                        (n.x * 1000.0).round() as i64,
                        (n.y * 1000.0).round() as i64,
                        (n.z * 1000.0).round() as i64,
                    )
                })
                .collect();
            v.sort();
            v
        };
        assert_eq!(coords(&model), coords(&original));
        // Member lengths preserved.
        let lengths = |m: &EditModel| {
            let mut v: Vec<i64> = m
                .members()
                .iter()
                .map(|mb| {
                    let a = m.node(mb.node_i).unwrap();
                    let b = m.node(mb.node_j).unwrap();
                    (((b.x - a.x).powi(2) + (b.y - a.y).powi(2) + (b.z - a.z).powi(2)).sqrt()
                        * 1000.0)
                        .round() as i64
                })
                .collect();
            v.sort();
            v
        };
        assert_eq!(lengths(&model), lengths(&original));
    }

    #[test]
    fn own_export_round_trip_plate() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        let c = m.add_node(4.0, 3.0, 0.0).unwrap();
        let d = m.add_node(0.0, 3.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        let mut plates = m.plates().clone();
        plates.plates.push(EditPlate {
            id: 1,
            nodes: vec![a.0, b.0, c.0, d.0],
            thickness: 0.25,
            material: None,
            kind: Default::default(),
        });
        plates.next_id = 2;
        m.set_plates(plates).unwrap();
        let (text, _) = crate::ifc::export_ifc(&m, "X");
        let (model, _, preview) = import_ifc(&text, &IfcImportOptions::default()).unwrap();
        assert_eq!(preview.members, 1, "{preview:?}");
        assert_eq!(preview.plates, 1);
        assert!((model.plates().plates[0].thickness - 0.25).abs() < 1e-9);
    }

    #[test]
    fn axis_polyline_and_wall_and_bad_file() {
        // Axis-representation beam (Revit-style) + wall extrusion.
        let text = "\
ISO-10303-21;
HEADER;
FILE_SCHEMA(('IFC2X3'));
ENDSEC;
DATA;
#1=IFCUNITASSIGNMENT((#2));
#2=IFCSIUNIT(*,.LENGTHUNIT.,$,.METRE.);
#10=IFCCARTESIANPOINT((0.,0.,0.));
#11=IFCAXIS2PLACEMENT3D(#10,$,$);
#12=IFCLOCALPLACEMENT($,#11);
#13=IFCCARTESIANPOINT((0.,0.,3.));
#14=IFCCARTESIANPOINT((5.,0.,3.));
#15=IFCPOLYLINE((#13,#14));
#16=IFCSHAPEREPRESENTATION($,'Axis','Curve3D',(#15));
#17=IFCPRODUCTDEFINITIONSHAPE($,$,(#16));
#18=IFCBEAM('g',$,'B',$,$,#12,#17,$);
#20=IFCCARTESIANPOINT((0.,0.));
#21=IFCAXIS2PLACEMENT2D(#20,$);
#22=IFCRECTANGLEPROFILEDEF(.AREA.,$,#21,5.,0.2);
#23=IFCDIRECTION((0.,0.,1.));
#24=IFCEXTRUDEDAREASOLID(#22,#11,#23,3.);
#25=IFCSHAPEREPRESENTATION($,'Body','SweptSolid',(#24));
#26=IFCPRODUCTDEFINITIONSHAPE($,$,(#25));
#27=IFCWALL('g',$,'W',$,$,#12,#26,$);
ENDSEC;
END-ISO-10303-21;
";
        let (model, _, preview) = import_ifc(text, &IfcImportOptions::default()).unwrap();
        assert_eq!(preview.schema, "IFC2X3");
        assert_eq!(preview.members, 1, "{preview:?}");
        assert_eq!(preview.plates, 1);
        // Axis-only beam: steel default section, reported.
        assert!(model.members()[0].section_id.is_none());
        assert!(preview.warnings.iter().any(|w| w.contains("steel default")));
        // Wall plate: 5 m long, 3 m high, 0.2 thick.
        let plate = &model.plates().plates[0];
        assert!((plate.thickness - 0.2).abs() < 1e-9);
        let zs: Vec<f64> = plate
            .nodes
            .iter()
            .map(|n| model.node(NodeId(*n)).unwrap().z)
            .collect();
        assert!(zs.iter().any(|z| (*z - 3.0).abs() < 1e-9));

        assert!(import_ifc("not an ifc file", &IfcImportOptions::default()).is_err());
        assert!(preview_ifc(MINI_IFC, &IfcImportOptions::default()).is_ok());
    }

    #[test]
    fn prefs_round_trip_and_sanitize() {
        let p = IfcImportPrefs {
            tol_mm: 2.0,
            extra_scale: 0.001,
        };
        let back: IfcImportPrefs =
            serde_json::from_str(&serde_json::to_string(&p).unwrap()).unwrap();
        assert_eq!(p, back);
        let bad: IfcImportPrefs = serde_json::from_str(r#"{"tol_mm":-5,"extra_scale":0}"#).unwrap();
        assert!(bad.sanitized().is_default());
        let empty: IfcImportPrefs = serde_json::from_str("{}").unwrap();
        assert!(empty.is_default());
    }
}
