//! Civil NX section shapes (roadmap phase P3, moved here from the app in
//! the crate-restructure round): standard DB shapes, parametric *User*
//! shapes, *Value* sections, PSC box / T / I girders and tapered sections.
//!
//! All values are SI (m).  Section geometry is built as crate [`Section`]
//! polygons and integrated by [`SectionProperties`]; nothing here re-derives
//! area or second moments.  The only closed-form code is the
//! **torsion-constant estimate** (circle / tube exact, Roark rectangles for
//! open profiles, Bredt–Batho shear-flow for single and multi-cell boxes),
//! because the warping FEM is far slower; it stays available as an explicit
//! *Refine J* action ([`refine_j_fem`]).
//!
//! # Axis convention
//!
//! As in [`super::section_def`]: the section is drawn in the crate's x–y
//! plane with y up; member **Iy = crate Ixx** (strong axis for an upright I)
//! and member **Iz = crate Iyy**.
//!
//! # Data provenance
//!
//! [`DB_SHAPES`] lists the steel-shape tables per family with a
//! [`DbQuality`] flag (see [`DbFamily::quality`]).
//!
//! User-facing validation failures are [`CivilError`] keys + parameters;
//! the application layer translates them (this crate is language-free).

use serde::{Deserialize, Serialize};

pub use super::CivilError;
use crate::section_library::ParametricSection;
use crate::section_library::primitive::{
    CircularHollowSection, CircularSection, RectangularSection,
};
use crate::section_library::steel::{
    AngleSection, ChannelSection, ISection, RectangularHollowSection, TeeSection,
};
use crate::{Point, Polygon, Section, SectionProperties, WarpingProperties};

// ── Section shapes ──────────────────────────────────────────────────────

/// How far a database row was checked.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DbQuality {
    /// Checked against the published standard text.
    Verified,
    /// Code values not re-checked against the standard text here.
    Partial,
    /// Known or suspected discrepancies with the standard.
    Unverified,
}

impl DbQuality {
    pub const fn label(self) -> &'static str {
        match self {
            DbQuality::Verified => "verified",
            DbQuality::Partial => "partial",
            DbQuality::Unverified => "unverified",
        }
    }
}

/// Families of the crate's steel-shape tables.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DbFamily {
    /// IPE / HEA / HEB (EN 10365) and W (approximate metric).
    EnI,
    /// UK UB / UC (BS 4-1).
    UkI,
    /// GB/T 706-2016 hot-rolled I-beams.
    GbI,
    /// GB/T 11263-2017 HW / HM / HN.
    GbH,
    /// UPN channels.
    EnChannel,
    /// GB/T 706-2016 channels.
    GbChannel,
    /// Angles: EN 10056 L and GB/T 706 unequal-leg LUA (Table A.4 not
    /// verified).
    Angle,
    /// GB/T 706-2016 equal-leg angles (Table A.3, verified).
    GbAngle,
}

impl DbFamily {
    pub const ALL: [DbFamily; 8] = [
        DbFamily::EnI,
        DbFamily::UkI,
        DbFamily::GbI,
        DbFamily::GbH,
        DbFamily::EnChannel,
        DbFamily::GbChannel,
        DbFamily::GbAngle,
        DbFamily::Angle,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            DbFamily::EnI => "EN  IPE / HEA / HEB / W",
            DbFamily::UkI => "BS  UB / UC",
            DbFamily::GbI => "GB/T 706  I (工字钢)",
            DbFamily::GbH => "GB/T 11263  HW / HM / HN",
            DbFamily::EnChannel => "EN  UPN",
            DbFamily::GbChannel => "GB/T 706  C (槽钢)",
            DbFamily::GbAngle => "GB/T 706  ∠ equal (等边角钢)",
            DbFamily::Angle => "EN L / GB LUA angles",
        }
    }

    /// How far the crate table for this family was checked.  Since P4 the
    /// GB/T 706 I / channel / equal-angle rows and the GB/T 11263 HW/HM/HN
    /// rows are rebuilt from the standards' tables, with the 1:6 / 1:10
    /// tapered flanges and r / r1 modelled, and tested against the tabulated
    /// A, Ix, Iy, Wx, ix (see `section_library::gb_steel`).  The unequal
    /// angles (Table A.4) could not be verified.
    pub const fn quality(self) -> DbQuality {
        match self {
            DbFamily::EnI | DbFamily::UkI | DbFamily::EnChannel => DbQuality::Partial,
            DbFamily::GbI | DbFamily::GbH | DbFamily::GbChannel | DbFamily::GbAngle => {
                DbQuality::Verified
            }
            DbFamily::Angle => DbQuality::Unverified,
        }
    }

    /// Quality of one designation: legacy keys of the GB families that are
    /// not sizes of the standard (`I600A`, `C75`, `HM100X100`, `LA35X3` …)
    /// still resolve for old files but are reported unverified.
    pub fn designation_quality(self, designation: &str) -> DbQuality {
        use crate::section_library::gb_steel::is_gb_standard_designation;
        match self {
            DbFamily::GbI | DbFamily::GbH | DbFamily::GbChannel | DbFamily::GbAngle => {
                if is_gb_standard_designation(designation) {
                    DbQuality::Verified
                } else {
                    DbQuality::Unverified
                }
            }
            DbFamily::Angle if is_gb_standard_designation(designation) => DbQuality::Verified,
            f => f.quality(),
        }
    }

    /// Designations of this family accepted by the crate.
    pub fn designations(self) -> &'static [&'static str] {
        DB_SHAPES
            .iter()
            .find(|(f, _)| *f == self)
            .map(|(_, v)| *v)
            .unwrap_or(&[])
    }
}

/// Designations accepted by the crate's `from_designation` tables
/// (a representative subset per family; every entry is tested to resolve).
pub const DB_SHAPES: &[(DbFamily, &[&str])] = &[
    (
        DbFamily::EnI,
        &[
            "IPE80", "IPE100", "IPE120", "IPE140", "IPE160", "IPE180", "IPE200", "IPE220",
            "IPE240", "IPE270", "IPE300", "IPE330", "IPE360", "IPE400", "IPE450", "IPE500",
            "IPE550", "IPE600", "HEA100", "HEA120", "HEA140", "HEA160", "HEA180", "HEA200",
            "HEA220", "HEA240", "HEA260", "HEA280", "HEA300", "HEA320", "HEA340", "HEA360",
            "HEA400", "HEA450", "HEA500", "HEA550", "HEA600", "HEB100", "HEB120", "HEB140",
            "HEB160", "HEB180", "HEB200", "HEB220", "HEB240", "HEB260", "HEB280", "HEB300",
            "HEB320", "HEB340", "HEB360", "HEB400", "HEB450", "HEB500", "HEB550", "HEB600",
            "W150X14", "W200X19", "W250X28", "W310X39", "W360X51", "W410X60", "W460X74", "W530X92",
            "W610X113",
        ],
    ),
    (
        DbFamily::UkI,
        &[
            "UB152X89X16",
            "UB178X102X19",
            "UB203X102X23",
            "UB254X102X25",
            "UB254X146X31",
            "UB305X102X28",
            "UB305X127X37",
            "UB305X165X40",
            "UB356X127X39",
            "UB406X140X39",
            "UB406X178X54",
            "UB457X152X52",
            "UB457X191X67",
            "UB533X210X82",
            "UB610X229X101",
            "UB686X254X125",
            "UB762X267X134",
            "UB838X292X176",
            "UB914X305X201",
            "UC152X152X23",
            "UC152X152X30",
            "UC152X152X37",
            "UC203X203X46",
            "UC203X203X52",
            "UC203X203X60",
            "UC203X203X71",
            "UC203X203X86",
            "UC254X254X73",
            "UC254X254X89",
            "UC254X254X107",
            "UC254X254X132",
            "UC254X254X167",
            "UC305X305X97",
            "UC305X305X118",
            "UC305X305X137",
            "UC305X305X158",
            "UC305X305X198",
            "UC305X305X240",
            "UC305X305X283",
        ],
    ),
    (
        DbFamily::GbI,
        &[
            "I10", "I12", "I12.6", "I14", "I16", "I18", "I20a", "I20b", "I22a", "I22b", "I24a",
            "I24b", "I25a", "I25b", "I27a", "I27b", "I28a", "I28b", "I30a", "I30b", "I30c", "I32a",
            "I32b", "I32c", "I36a", "I36b", "I36c", "I40a", "I40b", "I40c", "I45a", "I45b", "I45c",
            "I50a", "I50b", "I50c", "I55a", "I55b", "I55c", "I56a", "I56b", "I56c", "I63a", "I63b",
            "I63c",
        ],
    ),
    (
        DbFamily::GbH,
        &[
            "HW100X100X6X8",
            "HW125X125X6.5X9",
            "HW150X150X7X10",
            "HW175X175X7.5X11",
            "HW200X200X8X12",
            "HW200X204X12X12",
            "HW244X252X11X11",
            "HW250X250X9X14",
            "HW250X255X14X14",
            "HW294X302X12X12",
            "HW300X300X10X15",
            "HW300X305X15X15",
            "HW338X351X13X13",
            "HW344X348X10X16",
            "HW344X354X16X16",
            "HW350X350X12X19",
            "HW350X357X19X19",
            "HW388X402X15X15",
            "HW394X398X11X18",
            "HW394X405X18X18",
            "HW400X400X13X21",
            "HW400X408X21X21",
            "HW414X405X18X28",
            "HW428X407X20X35",
            "HW458X417X30X50",
            "HW498X432X45X70",
            "HW492X465X15X20",
            "HW502X465X15X25",
            "HW502X470X20X25",
            "HM148X100X6X9",
            "HM194X150X6X9",
            "HM244X175X7X11",
            "HM294X200X8X12",
            "HM298X201X9X14",
            "HM340X250X9X14",
            "HM390X300X10X16",
            "HM440X300X11X18",
            "HM482X300X11X15",
            "HM488X300X11X18",
            "HM544X300X11X15",
            "HM550X300X11X18",
            "HM582X300X12X17",
            "HM588X300X12X20",
            "HM594X302X14X23",
            "HN100X50X5X7",
            "HN125X60X6X8",
            "HN150X75X5X7",
            "HN175X90X5X8",
            "HN198X99X4.5X7",
            "HN200X100X5.5X8",
            "HN248X124X5X8",
            "HN250X125X6X9",
            "HN298X149X5.5X8",
            "HN300X150X6.5X9",
            "HN346X174X6X9",
            "HN350X175X7X11",
            "HN400X150X8X13",
            "HN396X199X7X11",
            "HN400X200X8X13",
            "HN446X150X7X12",
            "HN450X151X8X14",
            "HN446X199X8X12",
            "HN450X200X9X14",
            "HN496X199X9X14",
            "HN500X200X10X16",
            "HN506X201X11X19",
            "HN546X199X9X14",
            "HN550X200X10X16",
            "HN596X199X10X15",
            "HN600X200X11X17",
            "HN606X201X12X20",
            "HN646X299X10X15",
            "HN650X300X11X17",
            "HN656X301X12X20",
            "HN692X300X13X20",
            "HN700X300X13X24",
            "HN734X299X12X16",
            "HN742X300X13X20",
            "HN750X300X13X24",
            "HN758X303X16X28",
            "HN792X300X14X22",
            "HN800X300X14X26",
            "HN834X298X14X19",
            "HN842X299X15X23",
            "HN850X300X16X27",
            "HN858X301X17X31",
            "HN890X299X15X23",
            "HN900X300X16X28",
            "HN912X302X18X34",
            "HN970X297X16X21",
            "HN980X298X17X26",
            "HN990X298X17X31",
            "HN1000X300X19X36",
            "HN1008X302X21X40",
        ],
    ),
    (
        DbFamily::EnChannel,
        &[
            "UPN50", "UPN65", "UPN80", "UPN100", "UPN120", "UPN140", "UPN160", "UPN180", "UPN200",
            "UPN220", "UPN240", "UPN260", "UPN280", "UPN300", "UPN320", "UPN350", "UPN380",
            "UPN400",
        ],
    ),
    (
        DbFamily::GbChannel,
        &[
            "[5", "[6.3", "[6.5", "[8", "[10", "[12", "[12.6", "[14a", "[14b", "[16a", "[16b",
            "[18a", "[18b", "[20a", "[20b", "[22a", "[22b", "[24a", "[24b", "[24c", "[25a", "[25b",
            "[25c", "[27a", "[27b", "[27c", "[28a", "[28b", "[28c", "[30a", "[30b", "[30c", "[32a",
            "[32b", "[32c", "[36a", "[36b", "[36c", "[40a", "[40b", "[40c",
        ],
    ),
    (
        DbFamily::Angle,
        &[
            "L50X50X5",
            "L60X60X6",
            "L70X70X7",
            "L80X80X8",
            "L90X90X9",
            "L100X100X10",
            "L120X120X12",
            "L150X150X15",
            "L200X200X20",
            "L100X65X8",
            "L150X90X10",
            "L200X100X12",
            "LUA63X40X6",
            "LUA100X63X8",
            "LUA125X80X10",
            "LUA160X100X12",
            "LUA200X125X16",
        ],
    ),
    (
        DbFamily::GbAngle,
        &[
            "∠20×3",
            "∠20×4",
            "∠25×3",
            "∠25×4",
            "∠30×3",
            "∠30×4",
            "∠36×3",
            "∠36×4",
            "∠36×5",
            "∠40×3",
            "∠40×4",
            "∠40×5",
            "∠45×3",
            "∠45×4",
            "∠45×5",
            "∠45×6",
            "∠50×3",
            "∠50×4",
            "∠50×5",
            "∠50×6",
            "∠56×3",
            "∠56×4",
            "∠56×5",
            "∠56×6",
            "∠56×7",
            "∠56×8",
            "∠60×5",
            "∠60×6",
            "∠60×7",
            "∠60×8",
            "∠63×4",
            "∠63×5",
            "∠63×6",
            "∠63×7",
            "∠63×8",
            "∠63×10",
            "∠70×4",
            "∠70×5",
            "∠70×6",
            "∠70×7",
            "∠70×8",
            "∠75×5",
            "∠75×6",
            "∠75×7",
            "∠75×8",
            "∠75×9",
            "∠75×10",
            "∠80×5",
            "∠80×6",
            "∠80×7",
            "∠80×8",
            "∠80×9",
            "∠80×10",
            "∠90×6",
            "∠90×7",
            "∠90×8",
            "∠90×9",
            "∠90×10",
            "∠90×12",
            "∠100×6",
            "∠100×7",
            "∠100×8",
            "∠100×9",
            "∠100×10",
            "∠100×12",
            "∠100×14",
            "∠100×16",
            "∠110×7",
            "∠110×8",
            "∠110×10",
            "∠110×12",
            "∠110×14",
            "∠125×8",
            "∠125×10",
            "∠125×12",
            "∠125×14",
            "∠125×16",
            "∠140×10",
            "∠140×12",
            "∠140×14",
            "∠140×16",
            "∠150×8",
            "∠150×10",
            "∠150×12",
            "∠150×14",
            "∠150×15",
            "∠150×16",
            "∠160×10",
            "∠160×12",
            "∠160×14",
            "∠160×16",
            "∠180×12",
            "∠180×14",
            "∠180×16",
            "∠180×18",
            "∠200×14",
            "∠200×16",
            "∠200×18",
            "∠200×20",
            "∠200×24",
            "∠220×16",
            "∠220×18",
            "∠220×20",
            "∠220×22",
            "∠220×24",
            "∠220×26",
            "∠250×18",
            "∠250×20",
            "∠250×22",
            "∠250×24",
            "∠250×26",
            "∠250×28",
            "∠250×30",
            "∠250×32",
            "∠250×35",
        ],
    ),
];

/// Parametric (Civil NX *User*) steel / solid shapes.  Dimensions in m.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum UserShape {
    SolidRect {
        b: f64,
        h: f64,
    },
    SolidCircle {
        d: f64,
    },
    Pipe {
        d: f64,
        t: f64,
    },
    /// Rectangular box: width, height, web and flange thickness.
    Box {
        b: f64,
        h: f64,
        tw: f64,
        tf: f64,
    },
    /// Doubly-symmetric I / H.
    I {
        h: f64,
        b: f64,
        tw: f64,
        tf: f64,
    },
    Channel {
        h: f64,
        b: f64,
        tw: f64,
        tf: f64,
    },
    /// Angle with legs h (vertical) and b (horizontal), thickness t.
    Angle {
        h: f64,
        b: f64,
        t: f64,
    },
    /// T: overall height, flange width, web and flange thickness.
    Tee {
        h: f64,
        b: f64,
        tw: f64,
        tf: f64,
    },
}

impl UserShape {
    pub const KINDS: [&'static str; 8] = [
        "Solid Rectangle",
        "Solid Round",
        "Pipe",
        "Box",
        "I-Section (H)",
        "Channel",
        "Angle",
        "T-Section",
    ];

    /// Default shape of kind index `k` (see [`UserShape::KINDS`]).
    pub fn default_of(k: usize) -> UserShape {
        match k {
            0 => UserShape::SolidRect { b: 0.3, h: 0.5 },
            1 => UserShape::SolidCircle { d: 0.5 },
            2 => UserShape::Pipe { d: 0.3, t: 0.01 },
            3 => UserShape::Box {
                b: 0.3,
                h: 0.4,
                tw: 0.012,
                tf: 0.016,
            },
            4 => UserShape::I {
                h: 0.4,
                b: 0.2,
                tw: 0.008,
                tf: 0.013,
            },
            5 => UserShape::Channel {
                h: 0.2,
                b: 0.075,
                tw: 0.007,
                tf: 0.011,
            },
            6 => UserShape::Angle {
                h: 0.1,
                b: 0.1,
                t: 0.01,
            },
            _ => UserShape::Tee {
                h: 0.2,
                b: 0.2,
                tw: 0.008,
                tf: 0.012,
            },
        }
    }

    pub fn kind_index(&self) -> usize {
        match self {
            UserShape::SolidRect { .. } => 0,
            UserShape::SolidCircle { .. } => 1,
            UserShape::Pipe { .. } => 2,
            UserShape::Box { .. } => 3,
            UserShape::I { .. } => 4,
            UserShape::Channel { .. } => 5,
            UserShape::Angle { .. } => 6,
            UserShape::Tee { .. } => 7,
        }
    }

    /// Named dimensions (label, value) for editing; same order as
    /// [`UserShape::set_dims`].
    pub fn dims(&self) -> Vec<(&'static str, f64)> {
        match *self {
            UserShape::SolidRect { b, h } => vec![("B", b), ("H", h)],
            UserShape::SolidCircle { d } => vec![("D", d)],
            UserShape::Pipe { d, t } => vec![("D", d), ("tw", t)],
            UserShape::Box { b, h, tw, tf } => vec![("B", b), ("H", h), ("tw", tw), ("tf", tf)],
            UserShape::I { h, b, tw, tf }
            | UserShape::Channel { h, b, tw, tf }
            | UserShape::Tee { h, b, tw, tf } => vec![("H", h), ("B", b), ("tw", tw), ("tf", tf)],
            UserShape::Angle { h, b, t } => vec![("H", h), ("B", b), ("t", t)],
        }
    }

    /// Replace the dimensions in [`UserShape::dims`] order.
    pub fn set_dims(&mut self, v: &[f64]) {
        let g = |i: usize| v.get(i).copied().unwrap_or(0.0);
        *self = match self {
            UserShape::SolidRect { .. } => UserShape::SolidRect { b: g(0), h: g(1) },
            UserShape::SolidCircle { .. } => UserShape::SolidCircle { d: g(0) },
            UserShape::Pipe { .. } => UserShape::Pipe { d: g(0), t: g(1) },
            UserShape::Box { .. } => UserShape::Box {
                b: g(0),
                h: g(1),
                tw: g(2),
                tf: g(3),
            },
            UserShape::I { .. } => UserShape::I {
                h: g(0),
                b: g(1),
                tw: g(2),
                tf: g(3),
            },
            UserShape::Channel { .. } => UserShape::Channel {
                h: g(0),
                b: g(1),
                tw: g(2),
                tf: g(3),
            },
            UserShape::Tee { .. } => UserShape::Tee {
                h: g(0),
                b: g(1),
                tw: g(2),
                tf: g(3),
            },
            UserShape::Angle { .. } => UserShape::Angle {
                h: g(0),
                b: g(1),
                t: g(2),
            },
        };
    }
}

/// Civil NX *Value* section: properties typed in directly.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ValueSection {
    pub area: f64,
    pub iy: f64,
    pub iz: f64,
    pub j: f64,
    /// Overall depth / width, for drawing a placeholder outline only.
    pub depth: f64,
    pub width: f64,
    /// Effective shear areas along member local y / z (m²); `0` = not
    /// given (shear deformation neglected in that direction, as Civil NX).
    #[serde(default)]
    pub asy: f64,
    #[serde(default)]
    pub asz: f64,
}

impl Default for ValueSection {
    fn default() -> Self {
        ValueSection {
            area: 0.01,
            iy: 1.0e-4,
            iz: 5.0e-5,
            j: 2.0e-5,
            depth: 0.3,
            width: 0.2,
            asy: 0.0,
            asz: 0.0,
        }
    }
}

/// PSC (prestressed concrete) section types.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum PscKind {
    /// Single-cell box (PSC-1Cell).
    OneCell,
    /// Two-cell box (PSC-2Cell).
    TwoCell,
    /// n-cell box (PSC-nCell).
    NCell,
    /// T girder (PSC-T).
    T,
    /// I girder (PSC-I).
    I,
}

impl PscKind {
    pub const ALL: [PscKind; 5] = [
        PscKind::OneCell,
        PscKind::TwoCell,
        PscKind::NCell,
        PscKind::T,
        PscKind::I,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            PscKind::OneCell => "PSC-1Cell",
            PscKind::TwoCell => "PSC-2Cell",
            PscKind::NCell => "PSC-nCell",
            PscKind::T => "PSC-T",
            PscKind::I => "PSC-I",
        }
    }
}

/// Parametric PSC section (m).  Box types use every field; T / I use the
/// subset documented per field.  The section is symmetric about its
/// vertical axis.
///
/// ```text
///  |<------------------ b_top ------------------>|
///  +---------------------------------------------+  -
///  |cant. tip t_cant       top slab t_top        |  |
///   \_______      ________________     _______/     |
///           |    |  cell (haunch) |   |             h
///           |    |________________|   |             |
///           |_________________________|  t_bot      |
///           |<------- b_bot -------->|              -
/// ```
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PscParams {
    pub kind: PscKind,
    /// Number of cells (box types; forced to 1 / 2 for 1Cell / 2Cell).
    pub cells: u32,
    /// Overall depth.
    pub h: f64,
    /// Top-flange (deck) width.
    pub b_top: f64,
    /// Bottom width (box: bottom slab; I: bottom flange; T: unused).
    pub b_bot: f64,
    /// Top slab / top flange thickness.
    pub t_top: f64,
    /// Bottom slab / bottom flange thickness (T: unused).
    pub t_bot: f64,
    /// Web thickness (every web).
    pub t_web: f64,
    /// Cantilever tip thickness (box only; `≤ t_top`, root = `t_top`).
    pub t_cant: f64,
    /// 45° haunch size at the cell's top corners (box only, 0 = none).
    pub haunch: f64,
}

impl PscParams {
    /// Representative defaults per type (a 3 m deep highway box etc.).
    pub fn default_of(kind: PscKind) -> PscParams {
        match kind {
            PscKind::OneCell | PscKind::TwoCell | PscKind::NCell => PscParams {
                kind,
                cells: match kind {
                    PscKind::TwoCell => 2,
                    PscKind::NCell => 3,
                    _ => 1,
                },
                h: 2.5,
                b_top: if kind == PscKind::OneCell { 12.0 } else { 16.0 },
                b_bot: if kind == PscKind::OneCell { 6.5 } else { 11.0 },
                t_top: 0.28,
                t_bot: 0.25,
                t_web: 0.45,
                t_cant: 0.2,
                haunch: 0.3,
            },
            PscKind::T => PscParams {
                kind,
                cells: 0,
                h: 1.8,
                b_top: 2.4,
                b_bot: 0.0,
                t_top: 0.2,
                t_bot: 0.0,
                t_web: 0.2,
                t_cant: 0.0,
                haunch: 0.0,
            },
            PscKind::I => PscParams {
                kind,
                cells: 0,
                h: 1.6,
                b_top: 0.8,
                b_bot: 0.6,
                t_top: 0.18,
                t_bot: 0.22,
                t_web: 0.2,
                t_cant: 0.0,
                haunch: 0.0,
            },
        }
    }

    fn n_cells(&self) -> u32 {
        match self.kind {
            PscKind::OneCell => 1,
            PscKind::TwoCell => 2,
            PscKind::NCell => self.cells.max(1),
            _ => 0,
        }
    }

    fn validate(&self) -> Result<(), CivilError> {
        let pos = |l: &str, v: f64| {
            if v.is_finite() && v > 0.0 {
                Ok(())
            } else {
                Err(CivilError::keyed("{} must be positive", vec![l.into()]))
            }
        };
        pos("H", self.h)?;
        pos("B top", self.b_top)?;
        pos("t top", self.t_top)?;
        pos("t web", self.t_web)?;
        match self.kind {
            PscKind::OneCell | PscKind::TwoCell | PscKind::NCell => {
                pos("B bottom", self.b_bot)?;
                pos("t bottom", self.t_bot)?;
                pos("t cantilever", self.t_cant)?;
                if self.b_bot > self.b_top {
                    return Err("bottom width exceeds the deck width".into());
                }
                if self.t_cant > self.t_top {
                    return Err("cantilever tip thicker than the top slab".into());
                }
                if self.t_top + self.t_bot >= self.h {
                    return Err("slabs leave no cell height".into());
                }
                let n = self.n_cells() as f64;
                let clear = (self.b_bot - (n + 1.0) * self.t_web) / n;
                if clear <= 0.0 {
                    return Err("webs leave no cell width".into());
                }
                if self.haunch < 0.0
                    || 2.0 * self.haunch >= clear.min(self.h - self.t_top - self.t_bot)
                {
                    return Err("haunch too large for the cell".into());
                }
                if self.cells > 20 {
                    return Err("at most 20 cells".into());
                }
            }
            PscKind::T => {
                if self.t_web > self.b_top || self.t_top >= self.h {
                    return Err("web wider than the flange or flange deeper than H".into());
                }
            }
            PscKind::I => {
                pos("B bottom", self.b_bot)?;
                pos("t bottom", self.t_bot)?;
                if self.t_web > self.b_top.min(self.b_bot) || self.t_top + self.t_bot >= self.h {
                    return Err("inconsistent I-girder dimensions".into());
                }
            }
        }
        Ok(())
    }

    /// Named dimensions for the editor (label, value).
    pub fn dims(&self) -> Vec<(&'static str, f64)> {
        match self.kind {
            PscKind::T => vec![
                ("H", self.h),
                ("B top", self.b_top),
                ("t top", self.t_top),
                ("t web", self.t_web),
            ],
            PscKind::I => vec![
                ("H", self.h),
                ("B top", self.b_top),
                ("t top", self.t_top),
                ("B bottom", self.b_bot),
                ("t bottom", self.t_bot),
                ("t web", self.t_web),
            ],
            _ => vec![
                ("H", self.h),
                ("B top", self.b_top),
                ("B bottom", self.b_bot),
                ("t top", self.t_top),
                ("t bottom", self.t_bot),
                ("t web", self.t_web),
                ("t cantilever", self.t_cant),
                ("haunch", self.haunch),
            ],
        }
    }

    /// Replace the dimensions in [`PscParams::dims`] order.
    pub fn set_dims(&mut self, v: &[f64]) {
        let g = |i: usize| v.get(i).copied().unwrap_or(0.0);
        match self.kind {
            PscKind::T => {
                self.h = g(0);
                self.b_top = g(1);
                self.t_top = g(2);
                self.t_web = g(3);
            }
            PscKind::I => {
                self.h = g(0);
                self.b_top = g(1);
                self.t_top = g(2);
                self.b_bot = g(3);
                self.t_bot = g(4);
                self.t_web = g(5);
            }
            _ => {
                self.h = g(0);
                self.b_top = g(1);
                self.b_bot = g(2);
                self.t_top = g(3);
                self.t_bot = g(4);
                self.t_web = g(5);
                self.t_cant = g(6);
                self.haunch = g(7);
            }
        }
    }
}

/// Moment-of-inertia variation along a tapered member (Civil NX: Linear /
/// Parabolic / Cubic for Iyy and Izz).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum Variation {
    #[default]
    Linear,
    Parabolic,
    Cubic,
}

impl Variation {
    pub const ALL: [Variation; 3] = [Variation::Linear, Variation::Parabolic, Variation::Cubic];

    pub const fn label(self) -> &'static str {
        match self {
            Variation::Linear => "Linear",
            Variation::Parabolic => "Parabolic",
            Variation::Cubic => "Cubic",
        }
    }

    pub const fn order(self) -> i32 {
        match self {
            Variation::Linear => 1,
            Variation::Parabolic => 2,
            Variation::Cubic => 3,
        }
    }

    /// `I(x) = (Ii^(1/n) + (Ij^(1/n) − Ii^(1/n))·x)^n`, `x ∈ [0, 1]`.
    pub fn interpolate(self, ii: f64, ij: f64, x: f64) -> f64 {
        let n = self.order() as f64;
        let (a, b) = (ii.powf(1.0 / n), ij.powf(1.0 / n));
        (a + (b - a) * x).powf(n)
    }
}

/// A section's shape definition.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum SectionShape {
    /// Standard steel shape from the crate tables.
    Db {
        family: DbFamily,
        designation: String,
    },
    User(UserShape),
    Value(ValueSection),
    Psc(PscParams),
    /// Tapered: i- and j-end shapes (same kind) with Iy / Iz variation.
    Tapered {
        i: Box<SectionShape>,
        j: Box<SectionShape>,
        y_var: Variation,
        z_var: Variation,
    },
}

impl SectionShape {
    /// Civil NX section-type column (`"DB"`, `"User"`, …).
    pub fn type_label(&self) -> &'static str {
        match self {
            SectionShape::Db { .. } => "DB",
            SectionShape::User(_) => "User",
            SectionShape::Value(_) => "Value",
            SectionShape::Psc(_) => "PSC",
            SectionShape::Tapered { .. } => "Tapered",
        }
    }

    /// Shape column (`"H"`, `"Box"`, `"PSC-1Cell"`, …).
    pub fn shape_label(&self) -> String {
        match self {
            SectionShape::Db { designation, .. } => designation.clone(),
            SectionShape::User(u) => UserShape::KINDS[u.kind_index()].to_string(),
            SectionShape::Value(_) => "Value".into(),
            SectionShape::Psc(p) => p.kind.label().into(),
            SectionShape::Tapered { i, .. } => format!("Tapered {}", i.shape_label()),
        }
    }
}

/// How the torsion constant `J` was obtained.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum JMethod {
    /// Exact closed form (circle, tube).
    Exact,
    /// Thin / thick-walled estimate (Roark rectangles, Bredt–Batho cells).
    #[default]
    Estimate,
    /// Crate warping FEM (*Refine J*).
    Fem,
    /// Typed in (Value section).
    User,
    /// Equivalent prismatic value of a tapered section.
    Tapered,
}

impl JMethod {
    pub const fn label(self) -> &'static str {
        match self {
            JMethod::Exact => "exact",
            JMethod::Estimate => "estimate",
            JMethod::Fem => "FEM",
            JMethod::User => "user",
            JMethod::Tapered => "i-end (tapered)",
        }
    }
}

/// Computed properties of a section (SI, member axes).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
pub struct SectionValues {
    pub area: f64,
    /// Strong-axis second moment (member Iy = crate Ixx).
    pub iy: f64,
    /// Weak-axis second moment (member Iz = crate Iyy).
    pub iz: f64,
    pub j: f64,
    pub j_method: JMethod,
    /// Centroid measured from the top-left of the bounding box (m).
    pub cy: f64,
    pub cz: f64,
    pub depth: f64,
    pub width: f64,
    /// Effective shear area for shear along member local y (m²): estimate
    /// from [`shear_area_estimate`], or the warping FEM after *Refine*.
    #[serde(default)]
    pub asy: f64,
    /// Effective shear area for shear along member local z (m²).
    #[serde(default)]
    pub asz: f64,
    /// Warping constant `Iw` (m⁶); `0` until the warping FEM ran.
    #[serde(default)]
    pub iw: f64,
    /// Shear centre relative to the centroid along member y / z (m); only
    /// meaningful after the warping FEM ([`JMethod::Fem`]).
    #[serde(default)]
    pub sc_y: f64,
    #[serde(default)]
    pub sc_z: f64,
}

/// Results of the warping FEM (*Refine*): exact-in-the-limit torsion,
/// warping and shear properties in member axes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FemSectionProps {
    pub j: f64,
    pub iw: f64,
    pub sc_y: f64,
    pub sc_z: f64,
    pub asy: f64,
    pub asz: f64,
}

// ── Geometry ────────────────────────────────────────────────────────────

fn poly(pts: &[(f64, f64)]) -> Polygon {
    Polygon::new(pts.iter().map(|&(x, y)| Point::new(x, y)).collect())
}

fn require(cond: bool, msg: &str) -> Result<(), CivilError> {
    if cond { Ok(()) } else { Err(msg.into()) }
}

fn positive(vals: &[(&str, f64)]) -> Result<(), CivilError> {
    for (l, v) in vals {
        if !v.is_finite() || *v <= 0.0 {
            return Err(CivilError::keyed("{} must be positive", vec![(*l).into()]));
        }
    }
    Ok(())
}

/// Crate geometry of a DB shape.
pub fn db_section(family: DbFamily, designation: &str) -> Result<Section, CivilError> {
    let d = designation.trim();
    let missing = || CivilError::plain(format!("'{d}' is not in the section database"));
    Ok(match family {
        DbFamily::EnI | DbFamily::UkI | DbFamily::GbI | DbFamily::GbH => {
            ISection::from_designation(d).ok_or_else(missing)?.build()
        }
        DbFamily::EnChannel | DbFamily::GbChannel => ChannelSection::from_designation(d)
            .ok_or_else(missing)?
            .build(),
        DbFamily::Angle | DbFamily::GbAngle => AngleSection::from_designation(d)
            .ok_or_else(missing)?
            .build(),
    })
}

/// Crate geometry of a parametric user shape (validated first: the crate
/// constructors panic on bad input).
pub fn user_section(u: &UserShape) -> Result<Section, CivilError> {
    Ok(match *u {
        UserShape::SolidRect { b, h } => {
            positive(&[("B", b), ("H", h)])?;
            RectangularSection::new(b, h).build()
        }
        UserShape::SolidCircle { d } => {
            positive(&[("D", d)])?;
            CircularSection::new(d / 2.0).build()
        }
        UserShape::Pipe { d, t } => {
            positive(&[("D", d), ("t", t)])?;
            require(2.0 * t < d, "wall thickness must be less than D/2")?;
            CircularHollowSection::new(d / 2.0, d / 2.0 - t).build()
        }
        UserShape::Box { b, h, tw, tf } => {
            positive(&[("B", b), ("H", h), ("tw", tw), ("tf", tf)])?;
            require(2.0 * tw < b && 2.0 * tf < h, "walls leave no hollow")?;
            if (tw - tf).abs() < 1e-12 {
                RectangularHollowSection::new(b, h, tw, 0.0, 0.0).build()
            } else {
                let (x, y) = (b / 2.0, h / 2.0);
                Section::new(
                    poly(&[(-x, -y), (x, -y), (x, y), (-x, y)]),
                    vec![poly(&[
                        (-x + tw, -y + tf),
                        (x - tw, -y + tf),
                        (x - tw, y - tf),
                        (-x + tw, y - tf),
                    ])],
                )
            }
        }
        UserShape::I { h, b, tw, tf } => {
            positive(&[("H", h), ("B", b), ("tw", tw), ("tf", tf)])?;
            require(tw < b && 2.0 * tf < h, "inconsistent I dimensions")?;
            ISection::new(h, b, tw, tf, 0.0).build()
        }
        UserShape::Channel { h, b, tw, tf } => {
            positive(&[("H", h), ("B", b), ("tw", tw), ("tf", tf)])?;
            require(tw < b && 2.0 * tf < h, "inconsistent channel dimensions")?;
            ChannelSection::new(h, b, tw, tf, 0.0, 0.0).build()
        }
        UserShape::Angle { h, b, t } => {
            positive(&[("H", h), ("B", b), ("t", t)])?;
            require(t < h && t < b, "thickness must be less than the legs")?;
            AngleSection::new(h, b, t, 0.0, 0.0).build()
        }
        UserShape::Tee { h, b, tw, tf } => {
            positive(&[("H", h), ("B", b), ("tw", tw), ("tf", tf)])?;
            require(tw < b && tf < h, "inconsistent T dimensions")?;
            TeeSection::new(h, b, tw, tf, 0.0).build()
        }
    })
}

/// Crate geometry of a PSC section (top of deck at y = 0, axis x = 0).
pub fn psc_section(p: &PscParams) -> Result<Section, CivilError> {
    p.validate()?;
    let (h, bt, bb) = (p.h, p.b_top / 2.0, p.b_bot / 2.0);
    match p.kind {
        PscKind::T => {
            let w = p.t_web / 2.0;
            Ok(Section::new(
                poly(&[
                    (-bt, 0.0),
                    (bt, 0.0),
                    (bt, -p.t_top),
                    (w, -p.t_top),
                    (w, -h),
                    (-w, -h),
                    (-w, -p.t_top),
                    (-bt, -p.t_top),
                ]),
                vec![],
            ))
        }
        PscKind::I => {
            let w = p.t_web / 2.0;
            let yb = -h + p.t_bot;
            Ok(Section::new(
                poly(&[
                    (-bt, 0.0),
                    (bt, 0.0),
                    (bt, -p.t_top),
                    (w, -p.t_top),
                    (w, yb),
                    (bb, yb),
                    (bb, -h),
                    (-bb, -h),
                    (-bb, yb),
                    (-w, yb),
                    (-w, -p.t_top),
                    (-bt, -p.t_top),
                ]),
                vec![],
            ))
        }
        _ => {
            let outer = poly(&[
                (-bt, 0.0),
                (bt, 0.0),
                (bt, -p.t_cant),
                (bb, -p.t_top),
                (bb, -h),
                (-bb, -h),
                (-bb, -p.t_top),
                (-bt, -p.t_cant),
            ]);
            let n = p.n_cells();
            let clear = (p.b_bot - (n as f64 + 1.0) * p.t_web) / n as f64;
            let (yt, yb) = (-p.t_top, -h + p.t_bot);
            let c = p.haunch;
            let mut holes = Vec::new();
            for k in 0..n {
                let x0 = -bb + p.t_web + k as f64 * (clear + p.t_web);
                let x1 = x0 + clear;
                holes.push(if c > 0.0 {
                    poly(&[
                        (x0, yb),
                        (x1, yb),
                        (x1, yt - c),
                        (x1 - c, yt),
                        (x0 + c, yt),
                        (x0, yt - c),
                    ])
                } else {
                    poly(&[(x0, yb), (x1, yb), (x1, yt), (x0, yt)])
                });
            }
            Ok(Section::new(outer, holes))
        }
    }
}

/// Crate geometry of a non-tapered, non-value shape (`None` for Value).
pub fn shape_section(shape: &SectionShape) -> Result<Option<Section>, CivilError> {
    Ok(match shape {
        SectionShape::Db {
            family,
            designation,
        } => Some(db_section(*family, designation)?),
        SectionShape::User(u) => Some(user_section(u)?),
        SectionShape::Psc(p) => Some(psc_section(p)?),
        SectionShape::Value(_) => None,
        SectionShape::Tapered { i, .. } => shape_section(i)?,
    })
}

/// Preview loops (outer first, then holes) in metres.  A Value section is
/// drawn as its depth × width box.
pub fn preview_loops(shape: &SectionShape) -> Vec<Vec<[f64; 2]>> {
    match shape {
        SectionShape::Value(v) => {
            let (x, y) = (v.width / 2.0, v.depth / 2.0);
            vec![vec![[-x, -y], [x, -y], [x, y], [-x, y]]]
        }
        _ => shape_section(shape)
            .ok()
            .flatten()
            .map(|s| super::section_def::outline(&s))
            .unwrap_or_default(),
    }
}

// ── Torsion estimate ────────────────────────────────────────────────────

/// Roark: `J = a b³ [1/3 − 0.21 (b/a)(1 − b⁴ / 12a⁴)]`, `a ≥ b`.
pub fn j_rect(p: f64, q: f64) -> f64 {
    let (a, b) = if p >= q { (p, q) } else { (q, p) };
    if a <= 0.0 || b <= 0.0 {
        return 0.0;
    }
    a * b.powi(3) * (1.0 / 3.0 - 0.21 * (b / a) * (1.0 - b.powi(4) / (12.0 * a.powi(4))))
}

/// Bredt–Batho torsion constant of `n` equal cells side by side, on the
/// wall mid-lines: `hm` cell height, `wm` cell width (web centre to web
/// centre), slab thicknesses `t_top`/`t_bot`, web `t_web`.
///
/// Unit twist and unit G: for cell i, `q_i·δ_ii − q_{i−1}·δ_w − q_{i+1}·δ_w = 2 A`,
/// `δ_ii = wm/t_top + wm/t_bot + 2·hm/t_web`, `δ_w = hm/t_web`;
/// `J = 2 Σ q_i A`.
pub fn j_multicell(n: usize, hm: f64, wm: f64, t_top: f64, t_bot: f64, t_web: f64) -> f64 {
    if n == 0 {
        return 0.0;
    }
    let a = hm * wm;
    let dii = wm / t_top + wm / t_bot + 2.0 * hm / t_web;
    let dw = hm / t_web;
    // Tridiagonal solve (Thomas): -dw q_{i-1} + dii q_i - dw q_{i+1} = 2A.
    let mut c = vec![0.0; n];
    let mut d = vec![0.0; n];
    for i in 0..n {
        let (bi, ai, ci) = (
            dii,
            if i > 0 { -dw } else { 0.0 },
            if i + 1 < n { -dw } else { 0.0 },
        );
        let denom = bi - ai * if i > 0 { c[i - 1] } else { 0.0 };
        c[i] = ci / denom;
        d[i] = (2.0 * a - ai * if i > 0 { d[i - 1] } else { 0.0 }) / denom;
    }
    let mut q = vec![0.0; n];
    for i in (0..n).rev() {
        q[i] = d[i] - if i + 1 < n { c[i] * q[i + 1] } else { 0.0 };
    }
    2.0 * a * q.iter().sum::<f64>()
}

/// Torsion constant estimate for a shape (`None` → no estimate).
fn j_estimate(shape: &SectionShape) -> Option<(f64, JMethod)> {
    use std::f64::consts::PI;
    let open_i = |h: f64, b: f64, tw: f64, tf: f64| 2.0 * j_rect(b, tf) + j_rect(h - 2.0 * tf, tw);
    match shape {
        SectionShape::User(u) => Some(match *u {
            UserShape::SolidRect { b, h } => (j_rect(b, h), JMethod::Estimate),
            UserShape::SolidCircle { d } => (PI * d.powi(4) / 32.0, JMethod::Exact),
            UserShape::Pipe { d, t } => (
                PI * (d.powi(4) - (d - 2.0 * t).powi(4)) / 32.0,
                JMethod::Exact,
            ),
            UserShape::Box { b, h, tw, tf } => (
                j_multicell(1, h - tf, b - tw, tf, tf, tw),
                JMethod::Estimate,
            ),
            UserShape::I { h, b, tw, tf } => (open_i(h, b, tw, tf), JMethod::Estimate),
            UserShape::Channel { h, b, tw, tf } => (
                2.0 * j_rect(b, tf) + j_rect(h - 2.0 * tf, tw),
                JMethod::Estimate,
            ),
            UserShape::Angle { h, b, t } => (j_rect(h, t) + j_rect(b - t, t), JMethod::Estimate),
            UserShape::Tee { h, b, tw, tf } => {
                (j_rect(b, tf) + j_rect(h - tf, tw), JMethod::Estimate)
            }
        }),
        SectionShape::Db {
            family,
            designation,
        } => {
            let d = designation.as_str();
            match family {
                DbFamily::EnI | DbFamily::UkI | DbFamily::GbI | DbFamily::GbH => {
                    let s = ISection::from_designation(d)?;
                    Some((
                        open_i(
                            s.height,
                            s.flange_width,
                            s.web_thickness,
                            s.flange_thickness,
                        ),
                        JMethod::Estimate,
                    ))
                }
                DbFamily::EnChannel | DbFamily::GbChannel => {
                    let s = ChannelSection::from_designation(d)?;
                    Some((
                        open_i(
                            s.height,
                            s.flange_width,
                            s.web_thickness,
                            s.flange_thickness,
                        ),
                        JMethod::Estimate,
                    ))
                }
                DbFamily::Angle | DbFamily::GbAngle => {
                    let s = AngleSection::from_designation(d)?;
                    Some((
                        j_rect(s.leg_a, s.thickness) + j_rect(s.leg_b - s.thickness, s.thickness),
                        JMethod::Estimate,
                    ))
                }
            }
        }
        SectionShape::Psc(p) => Some(match p.kind {
            PscKind::T => (
                j_rect(p.b_top, p.t_top) + j_rect(p.h - p.t_top, p.t_web),
                JMethod::Estimate,
            ),
            PscKind::I => (
                j_rect(p.b_top, p.t_top)
                    + j_rect(p.b_bot, p.t_bot)
                    + j_rect(p.h - p.t_top - p.t_bot, p.t_web),
                JMethod::Estimate,
            ),
            _ => {
                let n = p.n_cells() as usize;
                let hm = p.h - p.t_top / 2.0 - p.t_bot / 2.0;
                let wm = (p.b_bot - p.t_web) / n as f64;
                let cells = j_multicell(n, hm, wm, p.t_top, p.t_bot, p.t_web);
                // Open cantilevers (mean thickness) add Σ b t³ / 3.
                let cant = (p.b_top - p.b_bot) / 2.0;
                let tm = (p.t_top + p.t_cant) / 2.0;
                (cells + 2.0 * j_rect(cant, tm), JMethod::Estimate)
            }
        }),
        SectionShape::Value(_) | SectionShape::Tapered { .. } => None,
    }
}

// ── Computation ─────────────────────────────────────────────────────────

/// Integrate a crate section (A, Iy, Iz, centroid, bounding box).
fn integrate(section: &Section) -> Result<SectionValues, CivilError> {
    let area = section.area();
    if !area.is_finite() || area <= 0.0 {
        return Err(CivilError::keyed(
            "section has non-positive area ({} m²)",
            vec![format!("{area:.3e}")],
        ));
    }
    let g = SectionProperties::from_section(section);
    let c = section
        .try_centroid()
        .ok_or_else(|| CivilError::plain("cannot locate the centroid"))?;
    let (xmin, xmax, ymin, ymax) = section.bounds();
    Ok(SectionValues {
        area: g.area,
        iy: g.ix,
        iz: g.iy,
        j: 0.0,
        j_method: JMethod::Estimate,
        cy: c.x - xmin,
        cz: ymax - c.y,
        depth: ymax - ymin,
        width: xmax - xmin,
        ..Default::default()
    })
}

/// Compute the values of a shape (fast: polygon integration + J estimate).
pub fn compute(shape: &SectionShape) -> Result<SectionValues, CivilError> {
    match shape {
        SectionShape::Value(v) => {
            positive(&[("A", v.area), ("Iy", v.iy), ("Iz", v.iz), ("J", v.j)])?;
            Ok(SectionValues {
                area: v.area,
                iy: v.iy,
                iz: v.iz,
                j: v.j,
                j_method: JMethod::User,
                cy: v.width / 2.0,
                cz: v.depth / 2.0,
                depth: v.depth,
                width: v.width,
                asy: v.asy.max(0.0),
                asz: v.asz.max(0.0),
                ..Default::default()
            })
        }
        SectionShape::Tapered { i, j, y_var, z_var } => {
            if std::mem::discriminant(&**i) != std::mem::discriminant(&**j)
                || matches!(**i, SectionShape::Tapered { .. })
            {
                return Err(
                    "i and j sections of a tapered section must be the same (non-tapered) type"
                        .into(),
                );
            }
            // The solver has a real non-prismatic element (P4): the section
            // row carries the i-end values; `EditModel::member_taper` adds the
            // j end and the Iy / Iz variation for the analysis.
            let vi = compute(i)?;
            compute(j)?;
            let _ = (y_var, z_var);
            Ok(SectionValues {
                j_method: JMethod::Tapered,
                ..vi
            })
        }
        _ => {
            let section = shape_section(shape)?.ok_or_else(|| CivilError::plain("no geometry"))?;
            let mut v = integrate(&section)?;
            let (j, m) =
                j_estimate(shape).ok_or_else(|| CivilError::plain("no torsion estimate"))?;
            if !j.is_finite() || j <= 0.0 {
                return Err("torsion estimate failed".into());
            }
            v.j = j;
            v.j_method = m;
            if let Some((asy, asz)) = shear_area_estimate(shape) {
                v.asy = asy;
                v.asz = asz;
            }
            Ok(v)
        }
    }
}

/// Effective shear areas `(Asy, Asz)` (shear along member local y = section
/// width, local z = section depth) by the usual engineering estimates:
/// solid rectangle κ = 5/6, solid circle 0.9 A, thin tube A/2, webs carry
/// the shear along the depth (`Σ h·tw`), flanges the shear along the width
/// (`5/6 Σ b·tf`; box walls `2·b·tf`).  The warping FEM (*Refine*) replaces
/// them with the exact energy-equivalent areas.  `None` for tapered.
pub fn shear_area_estimate(shape: &SectionShape) -> Option<(f64, f64)> {
    let k = 5.0 / 6.0;
    let i_like = |h: f64, b: f64, tw: f64, tf: f64| (k * 2.0 * b * tf, h * tw);
    match shape {
        SectionShape::User(u) => Some(match *u {
            UserShape::SolidRect { b, h } => (k * b * h, k * b * h),
            UserShape::SolidCircle { d } => {
                let a = std::f64::consts::PI * d * d / 4.0;
                (0.9 * a, 0.9 * a)
            }
            UserShape::Pipe { d, t } => {
                let a = std::f64::consts::PI * (d * d - (d - 2.0 * t).powi(2)) / 4.0;
                (0.5 * a, 0.5 * a)
            }
            UserShape::Box { b, h, tw, tf } => (2.0 * b * tf, 2.0 * h * tw),
            UserShape::I { h, b, tw, tf } | UserShape::Channel { h, b, tw, tf } => {
                i_like(h, b, tw, tf)
            }
            UserShape::Angle { h, b, t } => (b * t, h * t),
            UserShape::Tee { h, b, tw, tf } => (k * b * tf, h * tw),
        }),
        SectionShape::Db {
            family,
            designation,
        } => {
            let d = designation.as_str();
            match family {
                DbFamily::EnI | DbFamily::UkI | DbFamily::GbI | DbFamily::GbH => {
                    let s = ISection::from_designation(d)?;
                    Some(i_like(
                        s.height,
                        s.flange_width,
                        s.web_thickness,
                        s.flange_thickness,
                    ))
                }
                DbFamily::EnChannel | DbFamily::GbChannel => {
                    let s = ChannelSection::from_designation(d)?;
                    Some(i_like(
                        s.height,
                        s.flange_width,
                        s.web_thickness,
                        s.flange_thickness,
                    ))
                }
                DbFamily::Angle | DbFamily::GbAngle => {
                    let s = AngleSection::from_designation(d)?;
                    Some((s.leg_b * s.thickness, s.leg_a * s.thickness))
                }
            }
        }
        SectionShape::Psc(p) => Some(match p.kind {
            PscKind::T => (k * p.b_top * p.t_top, p.h * p.t_web),
            PscKind::I => (k * (p.b_top * p.t_top + p.b_bot * p.t_bot), p.h * p.t_web),
            _ => {
                let webs = p.n_cells() as f64 + 1.0;
                (
                    k * (p.b_top * p.t_top + p.b_bot * p.t_bot),
                    webs * p.h * p.t_web,
                )
            }
        }),
        SectionShape::Value(v) => Some((v.asy.max(0.0), v.asz.max(0.0))),
        SectionShape::Tapered { .. } => None,
    }
}

/// Warping FEM of a geometric section: `J`, `Iw`, shear centre and shear
/// areas (member axes: crate x → local y, crate y → local z).
pub fn refine_fem(shape: &SectionShape, nu: f64) -> Result<FemSectionProps, CivilError> {
    let section = match shape {
        SectionShape::Value(_) | SectionShape::Tapered { .. } => {
            return Err("Refine needs a geometric (non-tapered) section".into());
        }
        _ => shape_section(shape)?.ok_or_else(|| CivilError::plain("no geometry"))?,
    };
    let w = WarpingProperties::try_from_section(&section, nu)
        .map_err(|e| CivilError::keyed("warping FEM failed: {}", vec![e.to_string()]))?;
    // `shear_center` is in section coordinates (sectionproperties
    // convention); report it from the centroid (crate x → local y, y → z).
    let c = crate::section_properties::SectionProperties::try_from_section(&section)
        .map_err(|e| CivilError::keyed("section properties failed: {}", vec![e.to_string()]))?
        .centroid;
    Ok(FemSectionProps {
        j: w.j,
        iw: w.iw,
        sc_y: w.shear_center.x - c.x,
        sc_z: w.shear_center.y - c.y,
        asy: w.ay,
        asz: w.az,
    })
}

/// Slow, exact-in-the-limit torsion constant by the crate's warping FEM.
/// Seconds to minutes; the GUI runs it on a worker thread.
pub fn refine_j_fem(shape: &SectionShape, nu: f64) -> Result<f64, CivilError> {
    let section = match shape {
        SectionShape::Value(_) | SectionShape::Tapered { .. } => {
            return Err("Refine J needs a geometric (non-tapered) section".into());
        }
        _ => shape_section(shape)?.ok_or_else(|| CivilError::plain("no geometry"))?,
    };
    WarpingProperties::try_from_section(&section, nu)
        .map(|w| w.j)
        .map_err(|e| CivilError::keyed("warping FEM failed: {}", vec![e.to_string()]))
}

// ── Tapered section group ───────────────────────────────────────────────

/// Interpolate every dimension of two same-kind shapes at `t ∈ [0, 1]`.
pub fn interpolate_shape(
    i: &SectionShape,
    j: &SectionShape,
    t: f64,
) -> Result<SectionShape, CivilError> {
    let mix = |a: &[(&str, f64)], b: &[(&str, f64)]| -> Vec<f64> {
        a.iter()
            .zip(b)
            .map(|((_, x), (_, y))| x + (y - x) * t)
            .collect()
    };
    match (i, j) {
        (SectionShape::User(a), SectionShape::User(b)) if a.kind_index() == b.kind_index() => {
            let mut s = a.clone();
            s.set_dims(&mix(&a.dims(), &b.dims()));
            Ok(SectionShape::User(s))
        }
        (SectionShape::Psc(a), SectionShape::Psc(b)) if a.kind == b.kind && a.cells == b.cells => {
            let mut s = a.clone();
            s.set_dims(&mix(&a.dims(), &b.dims()));
            Ok(SectionShape::Psc(s))
        }
        (SectionShape::Value(a), SectionShape::Value(b)) => Ok(SectionShape::Value(ValueSection {
            area: a.area + (b.area - a.area) * t,
            iy: a.iy + (b.iy - a.iy) * t,
            iz: a.iz + (b.iz - a.iz) * t,
            j: a.j + (b.j - a.j) * t,
            depth: a.depth + (b.depth - a.depth) * t,
            width: a.width + (b.width - a.width) * t,
            asy: a.asy + (b.asy - a.asy) * t,
            asz: a.asz + (b.asz - a.asz) * t,
        })),
        _ => Err("i and j shapes must be the same User / PSC / Value kind".into()),
    }
}

/// Chain parameter of each element end for a group of `lengths`, mapped
/// by the exponent / symmetry: returns `n + 1` values in `[0, 1]`.
pub fn group_parameters(lengths: &[f64], exponent: f64, symmetric: bool) -> Vec<f64> {
    let total: f64 = lengths.iter().sum();
    let mut s = vec![0.0];
    let mut acc = 0.0;
    for l in lengths {
        acc += l;
        s.push(if total > 0.0 { acc / total } else { 0.0 });
    }
    s.into_iter()
        .map(|u| {
            // Symmetric: i-shape at both ends, j-shape at mid-chain.
            let u = if symmetric {
                1.0 - (2.0 * u - 1.0).abs()
            } else {
                u
            };
            u.clamp(0.0, 1.0).powf(exponent.max(1e-6))
        })
        .collect()
}

// ── Tests ───────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64, rel: f64) -> bool {
        (a - b).abs() <= rel * a.abs().max(b.abs())
    }

    #[test]
    fn every_db_designation_resolves() {
        for (family, list) in DB_SHAPES {
            for d in *list {
                let s = SectionShape::Db {
                    family: *family,
                    designation: d.to_string(),
                };
                let v = compute(&s).unwrap_or_else(|e| panic!("{d}: {e}"));
                assert!(v.area > 0.0 && v.iy > 0.0 && v.iz > 0.0 && v.j > 0.0, "{d}");
            }
        }
    }

    #[test]
    fn db_ipe300_matches_crate_and_published_area() {
        let v = compute(&SectionShape::Db {
            family: DbFamily::EnI,
            designation: "IPE300".into(),
        })
        .unwrap();
        let crate_p =
            SectionProperties::from_section(&ISection::from_designation("IPE300").unwrap().build());
        assert!(close(v.area, crate_p.area, 1e-12));
        assert!(close(v.iy, crate_p.ix, 1e-12));
        // Published EN value A = 53.81 cm², Iy = 8356 cm⁴ (fillets included).
        assert!(close(v.area, 53.81e-4, 0.01), "A = {}", v.area);
        assert!(close(v.iy, 8356e-8, 0.01), "Iy = {}", v.iy);
    }

    #[test]
    fn gb_i20a_matches_gb706_table_a1() {
        // GB/T 706-2016 Table A.1: I20a A = 35.55 cm², Ix = 2370 cm⁴,
        // Iy = 158 cm⁴ (1:6 tapered flanges, r = 9, r1 = 4.5 mm).
        for key in ["I20a", "I200A"] {
            let v = compute(&SectionShape::Db {
                family: DbFamily::GbI,
                designation: key.into(),
            })
            .unwrap();
            assert!(close(v.area, 35.55e-4, 0.01), "{key} A = {}", v.area);
            assert!(close(v.iy, 2370e-8, 0.015), "{key} Iy = {}", v.iy);
            assert!(close(v.iz, 158e-8, 0.02), "{key} Iz = {}", v.iz);
        }
        assert_eq!(DbFamily::GbI.quality(), DbQuality::Verified);
        assert_eq!(DbFamily::GbChannel.quality(), DbQuality::Verified);
        assert_eq!(DbFamily::GbH.quality(), DbQuality::Verified);
        // Non-standard legacy keys stay resolvable but are reported.
        assert!(!crate::section_library::gb_steel::is_gb_standard_designation("I600A"));
    }

    #[test]
    fn user_shapes_match_hand_values() {
        let r = compute(&SectionShape::User(UserShape::SolidRect { b: 0.3, h: 0.5 })).unwrap();
        assert!(close(r.area, 0.15, 1e-12));
        assert!(close(r.iy, 0.3 * 0.5f64.powi(3) / 12.0, 1e-9));
        assert!(close(r.iz, 0.5 * 0.3f64.powi(3) / 12.0, 1e-9));
        // Roark, a/b = 5/3: β ≈ 0.209 → J = β a b³.
        assert!(close(r.j, j_rect(0.5, 0.3), 1e-12));
        assert!(close(r.j, 0.5 * 0.027 * 0.2087, 0.01));

        let i = compute(&SectionShape::User(UserShape::I {
            h: 0.4,
            b: 0.2,
            tw: 0.008,
            tf: 0.013,
        }))
        .unwrap();
        let hand_a = 2.0 * 0.2 * 0.013 + (0.4 - 0.026) * 0.008;
        assert!(close(i.area, hand_a, 1e-9));
        let hand_iy = (0.2 * 0.4f64.powi(3) - (0.2 - 0.008) * (0.4f64 - 0.026).powi(3)) / 12.0;
        assert!(close(i.iy, hand_iy, 1e-6));
        let thin = (2.0 * 0.2 * 0.013f64.powi(3) + 0.374 * 0.008f64.powi(3)) / 3.0;
        assert!(close(i.j, thin, 0.06), "J {} vs thin-walled {}", i.j, thin);

        let p = compute(&SectionShape::User(UserShape::Pipe { d: 0.3, t: 0.01 })).unwrap();
        assert_eq!(p.j_method, JMethod::Exact);
        assert!(close(p.j, p.iy + p.iz, 0.01));

        let bx = compute(&SectionShape::User(UserShape::Box {
            b: 0.3,
            h: 0.4,
            tw: 0.012,
            tf: 0.016,
        }))
        .unwrap();
        let hand = (0.3 * 0.4f64.powi(3) - 0.276 * 0.368f64.powi(3)) / 12.0;
        assert!(close(bx.iy, hand, 1e-9));
        // Bredt single cell: 4 Am² / Σ s/t.
        let (hm, wm): (f64, f64) = (0.4 - 0.016, 0.3 - 0.012);
        let bredt = 4.0 * (hm * wm).powi(2) / (2.0 * wm / 0.016 + 2.0 * hm / 0.012);
        assert!(close(bx.j, bredt, 1e-9));

        for k in 0..UserShape::KINDS.len() {
            compute(&SectionShape::User(UserShape::default_of(k))).unwrap();
        }
        assert!(compute(&SectionShape::User(UserShape::Pipe { d: 0.1, t: 0.06 })).is_err());
    }

    #[test]
    fn value_section_passes_through() {
        let v = compute(&SectionShape::Value(ValueSection::default())).unwrap();
        assert_eq!(v.area, 0.01);
        assert_eq!(v.j_method, JMethod::User);
        assert!(
            compute(&SectionShape::Value(ValueSection {
                j: 0.0,
                ..Default::default()
            }))
            .is_err()
        );
    }

    #[test]
    fn psc_box_geometry_matches_hand_area_and_centroid() {
        let p = PscParams {
            haunch: 0.0,
            ..PscParams::default_of(PscKind::OneCell)
        };
        let v = compute(&SectionShape::Psc(p.clone())).unwrap();
        // Hand area: deck incl. cantilevers + webs + bottom slab.
        let cant = (p.b_top - p.b_bot) / 2.0;
        let a_cant = 2.0 * cant * (p.t_top + p.t_cant) / 2.0;
        let a_core = p.b_bot * p.h - (p.b_bot - 2.0 * p.t_web) * (p.h - p.t_top - p.t_bot);
        assert!(
            close(v.area, a_cant + a_core, 1e-9),
            "{} vs {}",
            v.area,
            a_cant + a_core
        );
        assert!(close(v.width, p.b_top, 1e-12) && close(v.depth, p.h, 1e-12));
        assert!(
            v.cz > 0.0 && v.cz < p.h / 2.0,
            "box centroid sits high: {}",
            v.cz
        );
        // Symmetric: centroid on the axis.
        assert!(close(v.cy, p.b_top / 2.0, 1e-9));

        // Two-cell: one more web than one-cell of the same outline.
        let two = PscParams {
            kind: PscKind::TwoCell,
            cells: 2,
            ..p.clone()
        };
        let v2 = compute(&SectionShape::Psc(two)).unwrap();
        let extra = p.t_web * (p.h - p.t_top - p.t_bot);
        assert!(close(v2.area - v.area, extra, 1e-6));
        // n-cell torsion grows with internal webs but stays near the 1-cell
        // value (internal webs carry little shear flow).
        assert!(v2.j > v.j * 0.95 && v2.j < v.j * 1.3);
        for k in PscKind::ALL {
            compute(&SectionShape::Psc(PscParams::default_of(k))).unwrap();
        }
        let bad = PscParams {
            b_bot: 20.0,
            ..PscParams::default_of(PscKind::OneCell)
        };
        assert!(compute(&SectionShape::Psc(bad)).is_err());
    }

    #[test]
    fn multicell_bredt_reduces_to_single_cell() {
        let j1 = j_multicell(1, 2.0, 5.0, 0.3, 0.25, 0.4);
        let bredt = 4.0 * (2.0f64 * 5.0).powi(2) / (5.0 / 0.3 + 5.0 / 0.25 + 2.0 * 2.0 / 0.4);
        assert!(close(j1, bredt, 1e-12));
        // Two identical cells joined by a shared web: stiffer than two
        // separate cells' sum minus nothing — check against a direct solve.
        let (hm, wm, t1, t2, tw): (f64, f64, f64, f64, f64) = (2.0, 2.5, 0.3, 0.25, 0.4);
        let a = hm * wm;
        let dii = wm / t1 + wm / t2 + 2.0 * hm / tw;
        let dw = hm / tw;
        let q = 2.0 * a / (dii - dw);
        assert!(close(
            j_multicell(2, hm, wm, t1, t2, tw),
            4.0 * q * a,
            1e-12
        ));
    }

    #[test]
    fn tapered_interpolation() {
        assert!(close(
            Variation::Linear.interpolate(1.0, 3.0, 0.5),
            2.0,
            1e-12
        ));
        // Parabolic: sqrt varies linearly.
        assert!(close(
            Variation::Parabolic.interpolate(1.0, 9.0, 0.5),
            4.0,
            1e-12
        ));
        assert!(close(
            Variation::Cubic.interpolate(1.0, 27.0, 0.5),
            8.0,
            1e-12
        ));
        let sh = SectionShape::Tapered {
            i: Box::new(SectionShape::User(UserShape::I {
                h: 0.6,
                b: 0.2,
                tw: 0.01,
                tf: 0.015,
            })),
            j: Box::new(SectionShape::User(UserShape::I {
                h: 0.3,
                b: 0.2,
                tw: 0.01,
                tf: 0.015,
            })),
            y_var: Variation::Cubic,
            z_var: Variation::Linear,
        };
        let v = compute(&sh).unwrap();
        assert_eq!(v.j_method, JMethod::Tapered);
        // Since P4 the row carries the i-end values (the solver element is
        // genuinely non-prismatic).
        let vi = compute(&SectionShape::User(UserShape::I {
            h: 0.6,
            b: 0.2,
            tw: 0.01,
            tf: 0.015,
        }))
        .unwrap();
        assert!(close(v.iy, vi.iy, 1e-12) && close(v.area, vi.area, 1e-12));
        let mixed = SectionShape::Tapered {
            i: Box::new(SectionShape::User(UserShape::SolidRect { b: 0.3, h: 0.5 })),
            j: Box::new(SectionShape::Value(ValueSection::default())),
            y_var: Variation::Linear,
            z_var: Variation::Linear,
        };
        assert!(compute(&mixed).is_err());
    }

    #[test]
    fn tapered_group_parameters_and_shape_interpolation() {
        let t = group_parameters(&[1.0, 1.0, 2.0], 1.0, false);
        assert_eq!(t, vec![0.0, 0.25, 0.5, 1.0]);
        let s = group_parameters(&[1.0, 1.0, 1.0, 1.0], 2.0, true);
        assert!(close(s[2], 1.0, 1e-12) && s[0] == 0.0 && s[4] == 0.0);
        assert!(close(s[1], 0.25, 1e-12));
        let i = SectionShape::Psc(PscParams::default_of(PscKind::OneCell));
        let mut jp = PscParams::default_of(PscKind::OneCell);
        jp.h = 5.0;
        let j = SectionShape::Psc(jp);
        match interpolate_shape(&i, &j, 0.5).unwrap() {
            SectionShape::Psc(p) => assert!(close(p.h, 3.75, 1e-12)),
            _ => unreachable!(),
        }
        let other = SectionShape::Psc(PscParams::default_of(PscKind::T));
        assert!(interpolate_shape(&i, &other, 0.5).is_err());
    }
}
