//! User coordinate system (Civil NX *Project › Coordinate System*) and the
//! per-project display settings ([`ProjectSettings`]).
//!
//! Node coordinates are always stored in the global coordinate system
//! (GCS).  When the coordinate mode is [`CoordMode::Ucs`] the UI shows and
//! accepts coordinates in the active [`Ucs`] and converts at the edge with
//! [`ProjectSettings::coord_to_display`] / [`ProjectSettings::coord_from_display`].

use serde::{Deserialize, Serialize};

use crate::project::{Vec3, add, cross, dot, length, normalize, scale, sub};
use crate::units::{Quantity, UnitSystem};

/// A right-handed orthonormal user coordinate system.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Ucs {
    /// Origin in global coordinates (m).
    pub origin: Vec3,
    /// Unit x axis in global coordinates.
    pub x_axis: Vec3,
    /// Unit y axis in global coordinates (orthogonal to `x_axis`).
    pub y_axis: Vec3,
}

impl Default for Ucs {
    fn default() -> Self {
        Self::GLOBAL
    }
}

impl std::hash::Hash for Ucs {
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        for v in [self.origin, self.x_axis, self.y_axis] {
            for c in v {
                c.to_bits().hash(state);
            }
        }
    }
}

impl Ucs {
    /// The identity UCS (coincides with the GCS).
    pub const GLOBAL: Ucs = Ucs {
        origin: [0.0; 3],
        x_axis: [1.0, 0.0, 0.0],
        y_axis: [0.0, 1.0, 0.0],
    };

    /// Build from an origin and a rotation about the global Z axis (degrees)
    /// — Civil NX's *X-Y plane* UCS with an angle.
    pub fn from_origin_angle(origin: Vec3, angle_deg: f64) -> Result<Self, String> {
        if !origin.iter().all(|c| c.is_finite()) || !angle_deg.is_finite() {
            return Err("UCS origin and angle must be finite".into());
        }
        let a = angle_deg.to_radians();
        Ok(Self {
            origin,
            x_axis: [a.cos(), a.sin(), 0.0],
            y_axis: [-a.sin(), a.cos(), 0.0],
        })
    }

    /// Build from three points: the origin, a point on the +x axis and a
    /// point in the x-y plane (on the +y side).
    pub fn from_three_points(origin: Vec3, on_x: Vec3, in_xy: Vec3) -> Result<Self, String> {
        let all = [origin, on_x, in_xy];
        if !all.iter().flatten().all(|c| c.is_finite()) {
            return Err("UCS points must be finite".into());
        }
        let dx = sub(on_x, origin);
        if length(dx) < 1e-12 {
            return Err("The x-axis point coincides with the origin".into());
        }
        let x = normalize(dx);
        let v = sub(in_xy, origin);
        let z = cross(x, v);
        if length(z) < 1e-12 * length(v).max(1.0) {
            return Err("The three points are collinear".into());
        }
        let z = normalize(z);
        let y = cross(z, x);
        Ok(Self {
            origin,
            x_axis: x,
            y_axis: y,
        })
    }

    pub fn z_axis(&self) -> Vec3 {
        cross(self.x_axis, self.y_axis)
    }

    /// Rotation angle of the x axis about global Z, in degrees (for display).
    pub fn plan_angle_deg(&self) -> f64 {
        self.x_axis[1].atan2(self.x_axis[0]).to_degrees()
    }

    pub fn is_global(&self) -> bool {
        *self == Self::GLOBAL
    }

    /// Global point → UCS coordinates.
    pub fn to_local(&self, p: Vec3) -> Vec3 {
        let d = sub(p, self.origin);
        [
            dot(d, self.x_axis),
            dot(d, self.y_axis),
            dot(d, self.z_axis()),
        ]
    }

    /// UCS coordinates → global point.
    pub fn to_global(&self, l: Vec3) -> Vec3 {
        add(
            self.origin,
            add(
                add(scale(self.x_axis, l[0]), scale(self.y_axis, l[1])),
                scale(self.z_axis(), l[2]),
            ),
        )
    }

    /// Global direction → UCS components (no translation).
    pub fn dir_to_local(&self, v: Vec3) -> Vec3 {
        [
            dot(v, self.x_axis),
            dot(v, self.y_axis),
            dot(v, self.z_axis()),
        ]
    }

    /// UCS direction → global components (no translation).
    pub fn dir_to_global(&self, v: Vec3) -> Vec3 {
        add(
            add(scale(self.x_axis, v[0]), scale(self.y_axis, v[1])),
            scale(self.z_axis(), v[2]),
        )
    }
}

/// Which system coordinates are shown/entered in.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum CoordMode {
    #[default]
    Gcs,
    Ucs,
}

impl CoordMode {
    pub fn label(self) -> &'static str {
        match self {
            CoordMode::Gcs => "GCS",
            CoordMode::Ucs => "UCS",
        }
    }
}

/// Per-project display settings saved with the model.  Changing them never
/// changes engineering data.
#[derive(Debug, Clone, Copy, PartialEq, Hash, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct ProjectSettings {
    pub units: UnitSystem,
    pub ucs: Ucs,
    pub coord_mode: CoordMode,
}

impl ProjectSettings {
    /// The UCS in effect for coordinate display (identity in GCS mode).
    pub fn active_ucs(&self) -> Ucs {
        match self.coord_mode {
            CoordMode::Gcs => Ucs::GLOBAL,
            CoordMode::Ucs => self.ucs,
        }
    }

    /// Global SI point → displayed coordinates (active system + length unit).
    pub fn coord_to_display(&self, p: Vec3) -> Vec3 {
        let l = self.active_ucs().to_local(p);
        l.map(|c| self.units.to_display(Quantity::Length, c))
    }

    /// Displayed coordinates → global SI point.
    pub fn coord_from_display(&self, d: Vec3) -> Vec3 {
        let l = d.map(|c| self.units.from_display(Quantity::Length, c));
        self.active_ucs().to_global(l)
    }

    /// Displayed direction / offset → global SI vector (no origin shift).
    pub fn vector_from_display(&self, d: Vec3) -> Vec3 {
        let l = d.map(|c| self.units.from_display(Quantity::Length, c));
        self.active_ucs().dir_to_global(l)
    }

    /// Displayed direction (unitless) → global direction.
    pub fn direction_from_display(&self, d: Vec3) -> Vec3 {
        self.active_ucs().dir_to_global(d)
    }

    /// Displayed point → global SI point (alias of [`coord_from_display`]).
    pub fn point_from_display(&self, d: Vec3) -> Vec3 {
        self.coord_from_display(d)
    }

    /// Coordinate column header such as `"X (mm)"` / `"x (mm)"` in UCS.
    pub fn coord_header(&self, axis: usize) -> String {
        let name = match (self.coord_mode, axis) {
            (CoordMode::Gcs, 0) => "X",
            (CoordMode::Gcs, 1) => "Y",
            (CoordMode::Gcs, _) => "Z",
            (CoordMode::Ucs, 0) => "x (UCS)",
            (CoordMode::Ucs, 1) => "y (UCS)",
            (CoordMode::Ucs, _) => "z (UCS)",
        };
        self.units.header(name, Quantity::Length)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::units::{ForceUnit, LengthUnit};

    fn near(a: Vec3, b: Vec3) -> bool {
        (0..3).all(|i| (a[i] - b[i]).abs() < 1e-9)
    }

    #[test]
    fn angle_ucs_round_trip() {
        let u = Ucs::from_origin_angle([10.0, 5.0, 2.0], 90.0).unwrap();
        // Global (10, 6, 2) is 1 m along UCS x.
        assert!(near(u.to_local([10.0, 6.0, 2.0]), [1.0, 0.0, 0.0]));
        assert!(near(u.to_global([0.0, 1.0, 3.0]), [9.0, 5.0, 5.0]));
        let p = [3.3, -7.1, 0.4];
        assert!(near(u.to_global(u.to_local(p)), p));
        assert!((u.plan_angle_deg() - 90.0).abs() < 1e-9);
    }

    #[test]
    fn three_point_ucs_is_orthonormal() {
        let u = Ucs::from_three_points([1.0, 1.0, 0.0], [2.0, 2.0, 0.0], [0.0, 2.0, 5.0]).unwrap();
        assert!((length(u.x_axis) - 1.0).abs() < 1e-12);
        assert!((length(u.y_axis) - 1.0).abs() < 1e-12);
        assert!(dot(u.x_axis, u.y_axis).abs() < 1e-12);
        assert!(near(u.to_local([1.0, 1.0, 0.0]), [0.0; 3]));
        let p = [4.0, -2.0, 9.0];
        assert!(near(u.to_global(u.to_local(p)), p));
        assert!(Ucs::from_three_points([0.0; 3], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]).is_err());
        assert!(Ucs::from_three_points([0.0; 3], [0.0; 3], [2.0, 1.0, 0.0]).is_err());
    }

    #[test]
    fn settings_convert_coordinates_with_units_and_ucs() {
        let mut s = ProjectSettings::default();
        assert!(near(s.coord_to_display([1.0, 2.0, 3.0]), [1.0, 2.0, 3.0]));
        s.units = UnitSystem::new(ForceUnit::KN, LengthUnit::Mm);
        assert!(near(
            s.coord_to_display([1.0, 2.0, 3.0]),
            [1000.0, 2000.0, 3000.0]
        ));
        s.ucs = Ucs::from_origin_angle([1.0, 0.0, 0.0], 0.0).unwrap();
        // UCS defined but GCS mode: no shift.
        assert!(near(
            s.coord_to_display([1.0, 0.0, 0.0]),
            [1000.0, 0.0, 0.0]
        ));
        s.coord_mode = CoordMode::Ucs;
        assert!(near(s.coord_to_display([1.0, 0.0, 0.0]), [0.0, 0.0, 0.0]));
        assert!(near(
            s.coord_from_display([500.0, 0.0, 0.0]),
            [1.5, 0.0, 0.0]
        ));
        assert!(near(
            s.vector_from_display([500.0, 0.0, 0.0]),
            [0.5, 0.0, 0.0]
        ));
        assert_eq!(s.coord_header(0), "x (UCS) (mm)");
    }

    #[test]
    fn settings_serde_default_for_old_files() {
        let s: ProjectSettings = serde_json::from_str("{}").unwrap();
        assert_eq!(s, ProjectSettings::default());
        let t = ProjectSettings {
            coord_mode: CoordMode::Ucs,
            ucs: Ucs::from_origin_angle([1.0, 2.0, 3.0], 30.0).unwrap(),
            ..Default::default()
        };
        let j = serde_json::to_string(&t).unwrap();
        assert_eq!(serde_json::from_str::<ProjectSettings>(&j).unwrap(), t);
    }
}
