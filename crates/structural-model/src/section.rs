//! First-class section objects.
//!
//! A [`Section`] is either a catalogue/database profile, a parametric shape,
//! or a custom polygon with holes. Members reference sections by [`crate::SectionId`]
//! only; no area or inertia is baked into members.
//!
//! All dimensions and properties are SI: lengths in m, areas in m², second
//! moments in m⁴, torsion constants in m⁴.

use crate::ids::SectionId;
use serde::{Deserialize, Serialize};

/// A 2-D point used by [`PolygonSection`], in metres.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Point2 {
    pub x: f64,
    pub y: f64,
}

impl Point2 {
    /// Creates a point in metres.
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }
}

/// Properties available for a database/catalogue section.
///
/// `area`, `iy` and `iz` are required because every catalogue profile provides
/// them. Everything a catalogue may omit (notably `j` and `cw`) is optional.
///
/// | Field | Meaning | Unit |
/// |---|---|---|
/// | `area` | Cross-sectional area | m² |
/// | `iy` | Second moment about local y | m⁴ |
/// | `iz` | Second moment about local z | m⁴ |
/// | `j` | Torsion constant | m⁴ |
/// | `cw` | Warping constant | m⁶ |
/// | `asy` | Shear area, local y | m² |
/// | `asz` | Shear area, local z | m² |
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SectionProperties {
    pub area: f64,
    pub iy: f64,
    pub iz: f64,
    #[serde(default)]
    pub j: Option<f64>,
    #[serde(default)]
    pub cw: Option<f64>,
    #[serde(default)]
    pub asy: Option<f64>,
    #[serde(default)]
    pub asz: Option<f64>,
}

impl SectionProperties {
    /// Creates properties with the three required values.
    pub const fn new(area: f64, iy: f64, iz: f64) -> Self {
        Self {
            area,
            iy,
            iz,
            j: None,
            cw: None,
            asy: None,
            asz: None,
        }
    }

    /// Sets the torsion constant `J` in m⁴.
    pub const fn with_torsion_constant(mut self, j: f64) -> Self {
        self.j = Some(j);
        self
    }

    /// Sets the warping constant `Cw` in m⁶.
    pub const fn with_warping_constant(mut self, cw: f64) -> Self {
        self.cw = Some(cw);
        self
    }

    /// Sets both shear areas in m².
    pub const fn with_shear_areas(mut self, asy: f64, asz: f64) -> Self {
        self.asy = Some(asy);
        self.asz = Some(asz);
        self
    }
}

/// A profile taken from a section catalogue.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DatabaseSection {
    /// Catalogue/library name, e.g. `"AISC"`.
    pub library: String,
    /// Profile designation, e.g. `"W12x26"`.
    pub profile: String,
    pub properties: SectionProperties,
}

impl DatabaseSection {
    /// Creates a database profile.
    pub fn new(
        library: impl Into<String>,
        profile: impl Into<String>,
        properties: SectionProperties,
    ) -> Self {
        Self {
            library: library.into(),
            profile: profile.into(),
            properties,
        }
    }
}

/// Parametric shape vocabulary, mirroring the shapes already used by the
/// `section-properties` crate.
///
/// This crate implements the data model only: it does not compute section
/// properties from these dimensions. Dimensions are in metres.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ParametricShape {
    /// Solid rectangle. `width` is along local y, `height` along local z.
    Rectangle { width: f64, height: f64 },
    /// Solid circle. `diameter` in m.
    Circle { diameter: f64 },
    /// Circular hollow section (tube/pipe).
    Tube {
        outer_diameter: f64,
        wall_thickness: f64,
    },
    /// I or H profile. `height` is overall depth, `width` is flange width.
    I {
        height: f64,
        width: f64,
        web_thickness: f64,
        flange_thickness: f64,
    },
    /// Channel profile. `height` is overall depth, `width` is overall flange width.
    Channel {
        height: f64,
        width: f64,
        web_thickness: f64,
        flange_thickness: f64,
    },
    /// Equal or unequal angle. Legs and thickness in m.
    Angle {
        leg_a: f64,
        leg_b: f64,
        thickness: f64,
    },
    /// T profile. `height` is overall depth, `width` is flange width.
    Tee {
        height: f64,
        width: f64,
        web_thickness: f64,
        flange_thickness: f64,
    },
    /// Rectangular hollow section (box).
    Box {
        width: f64,
        height: f64,
        wall_thickness: f64,
    },
}

impl ParametricShape {
    /// All shape dimensions as `(name, value)` pairs. Used by validation.
    pub(crate) fn dimensions(&self) -> Vec<(&'static str, f64)> {
        match *self {
            ParametricShape::Rectangle { width, height } => {
                vec![("width", width), ("height", height)]
            }
            ParametricShape::Circle { diameter } => vec![("diameter", diameter)],
            ParametricShape::Tube {
                outer_diameter,
                wall_thickness,
            } => vec![
                ("outer_diameter", outer_diameter),
                ("wall_thickness", wall_thickness),
            ],
            ParametricShape::I {
                height,
                width,
                web_thickness,
                flange_thickness,
            }
            | ParametricShape::Channel {
                height,
                width,
                web_thickness,
                flange_thickness,
            }
            | ParametricShape::Tee {
                height,
                width,
                web_thickness,
                flange_thickness,
            } => vec![
                ("height", height),
                ("width", width),
                ("web_thickness", web_thickness),
                ("flange_thickness", flange_thickness),
            ],
            ParametricShape::Angle {
                leg_a,
                leg_b,
                thickness,
            } => vec![("leg_a", leg_a), ("leg_b", leg_b), ("thickness", thickness)],
            ParametricShape::Box {
                width,
                height,
                wall_thickness,
            } => vec![
                ("width", width),
                ("height", height),
                ("wall_thickness", wall_thickness),
            ],
        }
    }
}

/// A custom polygon with optional holes.
///
/// The outer ring must have at least three vertices and non-zero area. Each
/// hole must also have at least three vertices and non-zero area. Winding
/// direction is not significant, and hole containment is not checked at this
/// stage.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PolygonSection {
    pub outer: Vec<Point2>,
    #[serde(default)]
    pub holes: Vec<Vec<Point2>>,
}

impl PolygonSection {
    /// Creates a polygon section.
    pub fn new(outer: Vec<Point2>, holes: Vec<Vec<Point2>>) -> Self {
        Self { outer, holes }
    }
}

/// The geometric definition of a section.
///
/// The JSON representation is an externally tagged enum:
///
/// ```json
/// {"database": {"library": "AISC", "profile": "W12x26", "properties": {"area": 0.00494, "iy": 0.0000568, "iz": 0.00000191}}}
/// {"parametric": {"rectangle": {"width": 0.2, "height": 0.1}}}
/// {"polygon": {"outer": [{"x": 0.0, "y": 0.0}], "holes": []}}
/// ```
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SectionShape {
    /// A catalogue profile with directly supplied properties.
    Database(DatabaseSection),
    /// A parametric shape (dimensions only; no derived properties).
    Parametric(ParametricShape),
    /// A custom outer ring plus holes.
    Polygon(PolygonSection),
}

/// A first-class section object with a stable id and a name.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Section {
    pub id: SectionId,
    pub name: String,
    pub shape: SectionShape,
}

impl Section {
    /// Creates a section with an explicit id.
    pub fn new(id: SectionId, name: impl Into<String>, shape: SectionShape) -> Self {
        Self {
            id,
            name: name.into(),
            shape,
        }
    }

    /// Creates a catalogue/database section.
    pub fn database(
        id: SectionId,
        name: impl Into<String>,
        library: impl Into<String>,
        profile: impl Into<String>,
        properties: SectionProperties,
    ) -> Self {
        Self::new(
            id,
            name,
            SectionShape::Database(DatabaseSection::new(library, profile, properties)),
        )
    }

    /// Creates a parametric section.
    pub fn parametric(id: SectionId, name: impl Into<String>, shape: ParametricShape) -> Self {
        Self::new(id, name, SectionShape::Parametric(shape))
    }

    /// Creates a custom polygon section.
    pub fn polygon(
        id: SectionId,
        name: impl Into<String>,
        outer: Vec<Point2>,
        holes: Vec<Vec<Point2>>,
    ) -> Self {
        Self::new(
            id,
            name,
            SectionShape::Polygon(PolygonSection::new(outer, holes)),
        )
    }
}
