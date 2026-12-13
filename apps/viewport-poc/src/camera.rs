//! Orbit / pan / zoom camera with perspective or orthographic (parallel)
//! projection.
//!
//! Orthographic mode (view-options round): the visible half-height at the
//! target is `distance · tan(fov / 2)` in both modes, so toggling the
//! projection keeps the apparent size of the model at the target and zoom /
//! pan keep working through `distance`.  In ortho the eye used for the
//! projection is pulled back to at least 1.5× the model diagonal
//! ([`Camera3D::depth_extent`]) so zooming in never clips geometry in front
//! of the target.

use crate::project::{self, Vec3};

/// Result of projecting a 3-D point to screen space.
#[derive(Debug, Clone, Copy)]
pub struct ScreenPos {
    /// Screen X in pixels.
    pub x: f64,
    /// Screen Y in pixels.
    pub y: f64,
    /// Camera-space depth (positive = in front of camera).
    pub depth: f64,
}

/// Standard preset viewpoints (MIDAS-style view buttons).
///
/// The eye direction is derived from the camera's spherical parameters
/// (`azimuth`, `elevation`); see [`Camera3D::eye`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StandardView {
    /// Isometric: azimuth 45°, elevation 30°.
    Iso,
    /// Front: eye on −Y looking towards +Y (the XZ plane, `+Z` up, X right).
    Front,
    /// Top: eye (almost) directly above, looking down `−Z`.
    Top,
    /// Right: eye on +X looking towards −X (the YZ plane, `+Z` up).
    Right,
    /// Back: eye on +Y looking towards −Y.
    Back,
    /// Left: eye on −X looking towards +X.
    Left,
    /// Bottom: eye (almost) directly below, looking up `+Z`.
    Bottom,
    /// Front–top edge: azimuth 90°, elevation 45° (between `Front` and `Top`).
    FrontTop,
    /// Front–right edge: azimuth 45°, elevation 0° (between `Front` and `Right`).
    FrontRight,
    /// Front–left edge: azimuth 135°, elevation 0° (between `Front` and `Left`).
    FrontLeft,
    /// Front–bottom edge: azimuth 90°, elevation −45° (between `Front` and `Bottom`).
    FrontBottom,
    /// Back–top edge: azimuth −90°, elevation 45° (between `Back` and `Top`).
    BackTop,
    /// Back–right edge: azimuth −45°, elevation 0° (between `Back` and `Right`).
    BackRight,
    /// Back–left edge: azimuth −135°, elevation 0° (between `Back` and `Left`).
    BackLeft,
    /// Back–bottom edge: azimuth −90°, elevation −45° (between `Back` and `Bottom`).
    BackBottom,
    /// Top–right edge: azimuth 0°, elevation 45° (between `Top` and `Right`).
    TopRight,
    /// Top–left edge: azimuth 180°, elevation 45° (between `Top` and `Left`).
    TopLeft,
    /// Bottom–right edge: azimuth 0°, elevation −45° (between `Bottom` and `Right`).
    BottomRight,
    /// Bottom–left edge: azimuth 180°, elevation −45° (between `Bottom` and `Left`).
    BottomLeft,
}

impl StandardView {
    /// All presets in display order.
    pub const ALL: [StandardView; 4] = [
        StandardView::Iso,
        StandardView::Front,
        StandardView::Top,
        StandardView::Right,
    ];

    /// The seven views of the view-tab strip (view-options round), in strip
    /// order: Iso, Front, Back, Left, Right, Top, Bottom.
    pub const ALL_SEVEN: [StandardView; 7] = [
        StandardView::Iso,
        StandardView::Front,
        StandardView::Back,
        StandardView::Left,
        StandardView::Right,
        StandardView::Top,
        StandardView::Bottom,
    ];

    /// The six axis-aligned cube faces, the twelve mid-edge views and `Iso` —
    /// the full set exposed by the view-cube gizmo (faces + edges + corner).
    /// Deliberately a superset of [`ALL`](Self::ALL): the View menu keeps
    /// showing the four primary presets.
    pub const CUBE: [StandardView; 19] = [
        StandardView::Iso,
        StandardView::Front,
        StandardView::Back,
        StandardView::Left,
        StandardView::Right,
        StandardView::Top,
        StandardView::Bottom,
        StandardView::FrontTop,
        StandardView::FrontRight,
        StandardView::FrontLeft,
        StandardView::FrontBottom,
        StandardView::BackTop,
        StandardView::BackRight,
        StandardView::BackLeft,
        StandardView::BackBottom,
        StandardView::TopRight,
        StandardView::TopLeft,
        StandardView::BottomRight,
        StandardView::BottomLeft,
    ];

    /// The twelve mid-edge views (Phase P7-2): 45° two-axis views, one per
    /// cube edge, reachable by clicking an edge of the view-cube gizmo.
    pub const EDGES: [StandardView; 12] = [
        StandardView::FrontTop,
        StandardView::FrontRight,
        StandardView::FrontLeft,
        StandardView::FrontBottom,
        StandardView::BackTop,
        StandardView::BackRight,
        StandardView::BackLeft,
        StandardView::BackBottom,
        StandardView::TopRight,
        StandardView::TopLeft,
        StandardView::BottomRight,
        StandardView::BottomLeft,
    ];

    /// Short label for GUI buttons.
    pub const fn label(self) -> &'static str {
        match self {
            StandardView::Iso => "Iso",
            StandardView::Front => "Front",
            StandardView::Top => "Top",
            StandardView::Right => "Right",
            StandardView::Back => "Back",
            StandardView::Left => "Left",
            StandardView::Bottom => "Bottom",
            StandardView::FrontTop => "Front-Top",
            StandardView::FrontRight => "Front-Right",
            StandardView::FrontLeft => "Front-Left",
            StandardView::FrontBottom => "Front-Bottom",
            StandardView::BackTop => "Back-Top",
            StandardView::BackRight => "Back-Right",
            StandardView::BackLeft => "Back-Left",
            StandardView::BackBottom => "Back-Bottom",
            StandardView::TopRight => "Top-Right",
            StandardView::TopLeft => "Top-Left",
            StandardView::BottomRight => "Bottom-Right",
            StandardView::BottomLeft => "Bottom-Left",
        }
    }

    /// `(azimuth, elevation)` in radians for this preset.
    ///
    /// `Top` / `Bottom` are kept just inside `±π/2` so that the
    /// `forward × world_up` cross product in [`Camera3D::basis`] stays
    /// well-conditioned (it degenerates when the view direction is exactly
    /// parallel to the world up axis).
    ///
    /// The twelve mid-edge views use exact `±45°` steps: their eye direction
    /// has two non-zero components of equal magnitude (see
    /// [`StandardView::eye_dir`]).
    pub const fn angles(self) -> (f64, f64) {
        match self {
            StandardView::Iso => (std::f64::consts::FRAC_PI_4, std::f64::consts::FRAC_PI_6),
            StandardView::Front => (std::f64::consts::FRAC_PI_2, 0.0),
            StandardView::Back => (-std::f64::consts::FRAC_PI_2, 0.0),
            StandardView::Right => (0.0, 0.0),
            StandardView::Left => (std::f64::consts::PI, 0.0),
            StandardView::Top => (std::f64::consts::FRAC_PI_2, 1.55),
            StandardView::Bottom => (std::f64::consts::FRAC_PI_2, -1.55),
            StandardView::FrontTop => (std::f64::consts::FRAC_PI_2, std::f64::consts::FRAC_PI_4),
            StandardView::FrontRight => (std::f64::consts::FRAC_PI_4, 0.0),
            StandardView::FrontLeft => (3.0 * std::f64::consts::FRAC_PI_4, 0.0),
            StandardView::FrontBottom => {
                (std::f64::consts::FRAC_PI_2, -std::f64::consts::FRAC_PI_4)
            }
            StandardView::BackTop => (-std::f64::consts::FRAC_PI_2, std::f64::consts::FRAC_PI_4),
            StandardView::BackRight => (-std::f64::consts::FRAC_PI_4, 0.0),
            StandardView::BackLeft => (-3.0 * std::f64::consts::FRAC_PI_4, 0.0),
            StandardView::BackBottom => {
                (-std::f64::consts::FRAC_PI_2, -std::f64::consts::FRAC_PI_4)
            }
            StandardView::TopRight => (0.0, std::f64::consts::FRAC_PI_4),
            StandardView::TopLeft => (std::f64::consts::PI, std::f64::consts::FRAC_PI_4),
            StandardView::BottomRight => (0.0, -std::f64::consts::FRAC_PI_4),
            StandardView::BottomLeft => (std::f64::consts::PI, -std::f64::consts::FRAC_PI_4),
        }
    }

    /// Unit eye direction (target → eye) for this preset.
    ///
    /// Mirrors the spherical-to-Cartesian mapping in [`Camera3D::eye`], so a
    /// face preset has exactly one non-zero component and a mid-edge preset
    /// (see [`EDGES`](Self::EDGES)) has exactly two, each `±1/√2`.
    pub fn eye_dir(self) -> Vec3 {
        let (az, el) = self.angles();
        let ce = el.cos();
        [ce * az.cos(), -ce * az.sin(), el.sin()]
    }
}

/// Orbit camera with spherical-coordinate parameterisation.
#[derive(Debug, Clone)]
pub struct Camera3D {
    /// Look-at target.
    pub target: Vec3,
    /// Horizontal angle (radians, 0 = +X, π/2 = −Y, i.e. the Front view
    /// looks along +Y with X to the right and Z up, as Civil NX).
    pub azimuth: f64,
    /// Vertical angle (radians, 0 = XY plane, +π/2 = +Z, looking down).
    pub elevation: f64,
    /// Distance from target to eye.
    pub distance: f64,
    /// Vertical field-of-view (radians).
    pub fov: f64,
    /// Near clipping plane.
    pub near: f64,
    /// Far clipping plane.
    pub far: f64,
    /// Orthographic (parallel) projection instead of perspective.
    pub ortho: bool,
    /// Model size (bounding-box diagonal) for the orthographic depth range;
    /// `0` = unknown.  Set by [`frame`](Self::frame) and refreshed by the
    /// viewport every frame.
    pub depth_extent: f64,
}

impl Default for Camera3D {
    fn default() -> Self {
        Self {
            target: [0.0, 0.0, 0.0],
            azimuth: std::f64::consts::FRAC_PI_4,
            elevation: std::f64::consts::FRAC_PI_6,
            distance: 10.0,
            fov: std::f64::consts::FRAC_PI_3,
            near: 0.01,
            far: 1e4,
            ortho: false,
            depth_extent: 0.0,
        }
    }
}

impl Camera3D {
    /// Create a camera and frame the given bounding box.
    pub fn fit(min: Vec3, max: Vec3) -> Self {
        let mut cam = Self::default();
        cam.frame(min, max);
        cam
    }

    /// Re-frame the given bounding box **keeping the current projection**
    /// (orthographic/perspective + FOV) and orientation.  Used when a new
    /// model is loaded: [`fit`](Self::fit) would reset the projection to
    /// the default, discarding the user's perspective choice.
    pub fn refit(&mut self, min: Vec3, max: Vec3) {
        let ortho = self.ortho;
        let fov = self.fov;
        self.frame(min, max);
        self.ortho = ortho;
        self.fov = fov;
    }

    /// Aim at the centre of a bounding box and pull back far enough to see it,
    /// **keeping the current orientation**.  Shared by [`fit`](Self::fit) and
    /// the "Fit / Zoom Extents" command.
    pub fn frame(&mut self, min: Vec3, max: Vec3) {
        let center = [
            (min[0] + max[0]) * 0.5,
            (min[1] + max[1]) * 0.5,
            (min[2] + max[2]) * 0.5,
        ];
        let size = [
            (max[0] - min[0]).max(1e-6),
            (max[1] - min[1]).max(1e-6),
            (max[2] - min[2]).max(1e-6),
        ];
        let diag = size[0].hypot(size[1]).hypot(size[2]).max(1.0);
        self.target = center;
        self.distance = diag * 2.5;
        self.depth_extent = diag;
    }

    /// Tight, orientation-aware framing (view tabs): aim at the box centre and
    /// choose the distance so that all eight corners of the box fit inside the
    /// view with a small margin, for the current orientation and projection.
    /// `aspect` = viewport width / height.
    pub fn frame_tight(&mut self, min: Vec3, max: Vec3, aspect: f64) {
        const MARGIN: f64 = 1.08;
        let center = [
            (min[0] + max[0]) * 0.5,
            (min[1] + max[1]) * 0.5,
            (min[2] + max[2]) * 0.5,
        ];
        let diag = (max[0] - min[0])
            .hypot(max[1] - min[1])
            .hypot(max[2] - min[2]);
        self.target = center;
        self.depth_extent = diag.max(1.0);
        let aspect = if aspect.is_finite() && aspect > 1e-6 {
            aspect
        } else {
            1.0
        };
        let (forward, right, up) = self.basis();
        let t = (self.fov * 0.5).tan();
        let mut need: f64 = 0.0;
        for i in 0..8 {
            let c = [
                if i & 1 == 0 { min[0] } else { max[0] },
                if i & 2 == 0 { min[1] } else { max[1] },
                if i & 4 == 0 { min[2] } else { max[2] },
            ];
            let rel = project::sub(c, center);
            let x = project::dot(rel, right).abs() * MARGIN;
            let y = project::dot(rel, up).abs() * MARGIN;
            // Half-height needed at this corner's depth.
            let hh = y.max(x / aspect);
            if self.ortho {
                need = need.max(hh / t);
            } else {
                // Corner depth relative to the target along the view
                // direction: visible half-height at depth D + zf is
                // (D + zf)·t, so D ≥ hh / t − zf.
                let zf = project::dot(rel, forward);
                need = need.max(hh / t - zf);
            }
        }
        if !need.is_finite() || need <= 0.0 {
            need = diag.max(1.0);
        }
        self.distance = need.clamp(0.1, 1e5);
    }

    /// Whether the orientation equals the preset `view` (within `1e-9` rad,
    /// azimuth modulo a full turn) — the active-view highlight of the view
    /// tabs.
    pub fn is_view(&self, view: StandardView) -> bool {
        let (az, el) = view.angles();
        let tau = std::f64::consts::TAU;
        let mut d = (self.azimuth - az) % tau;
        if d > std::f64::consts::PI {
            d -= tau;
        } else if d < -std::f64::consts::PI {
            d += tau;
        }
        d.abs() < 1e-9 && (self.elevation - el).abs() < 1e-9
    }

    /// Visible half-height (world units) at the target: the same in both
    /// projections, so toggling keeps the apparent size there.
    pub fn half_height(&self) -> f64 {
        self.distance * (self.fov * 0.5).tan()
    }

    /// Distance from the target to the eye used by the projection: the orbit
    /// distance in perspective; in orthographic at least 1.5× the model
    /// diagonal so nothing in front of the target is clipped.
    pub fn projection_distance(&self) -> f64 {
        if self.ortho {
            self.distance.max(1.5 * self.depth_extent).max(1.0)
        } else {
            self.distance
        }
    }

    /// Eye position used by the projection ([`eye`](Self::eye) in
    /// perspective; pulled back along the view direction in orthographic).
    pub fn render_eye(&self) -> Vec3 {
        if !self.ortho {
            return self.eye();
        }
        let (forward, _, _) = self.basis();
        project::sub(
            self.target,
            project::scale(forward, self.projection_distance()),
        )
    }

    /// Near / far planes of the projection (ortho widens far so the whole
    /// model behind the target stays inside the depth range).
    pub fn near_far(&self) -> (f64, f64) {
        if self.ortho {
            let far = (self.projection_distance() + 2.0 * self.depth_extent).max(self.far);
            (self.near, far)
        } else {
            (self.near, self.far)
        }
    }

    /// Projection scale factor used by the shaders to convert a clip-space
    /// `w` into world-per-pixel (`wpp = w · 2 / (focal · height_px)`):
    /// `1 / tan(fov / 2)` in perspective, `1 / half_height` in orthographic
    /// (where `w = 1`).
    pub fn focal_factor(&self) -> f64 {
        if self.ortho {
            1.0 / self.half_height().max(1e-9)
        } else {
            1.0 / (self.fov * 0.5).tan()
        }
    }

    /// Orthographic linear-depth mapping `depth = z_clip · a + b` (camera
    /// distance from the clip-space `z`), `None` in perspective (there the
    /// clip-space `w` is the depth).
    pub fn ortho_depth_map(&self) -> Option<(f64, f64)> {
        if !self.ortho {
            return None;
        }
        let (n, f) = self.near_far();
        Some(((f - n) * 0.5, (f + n) * 0.5))
    }

    /// World units per screen pixel at camera depth `depth` for a viewport
    /// `height_px` pixels high.
    pub fn world_per_px(&self, depth: f64, height_px: f64) -> f64 {
        let h = height_px.max(1.0);
        if self.ortho {
            2.0 * self.half_height() / h
        } else {
            depth.max(1e-9) * 2.0 * (self.fov * 0.5).tan() / h
        }
    }

    /// Apply a standard preset orientation, keeping the current target and
    /// distance.
    pub fn set_view(&mut self, view: StandardView) {
        let (az, el) = view.angles();
        self.azimuth = az;
        self.elevation = el;
    }

    /// Reset to default orientation while keeping the target.
    pub fn reset(&mut self) {
        self.azimuth = std::f64::consts::FRAC_PI_4;
        self.elevation = std::f64::consts::FRAC_PI_6;
        self.distance = 10.0;
    }

    /// Eye position in world coordinates.
    pub fn eye(&self) -> Vec3 {
        let ce = self.elevation.cos();
        [
            self.target[0] + self.distance * ce * self.azimuth.cos(),
            self.target[1] - self.distance * ce * self.azimuth.sin(),
            self.target[2] + self.distance * self.elevation.sin(),
        ]
    }

    /// Camera basis vectors: (forward, right, up).
    pub fn basis(&self) -> (Vec3, Vec3, Vec3) {
        let eye = self.eye();
        let forward = project::normalize(project::sub(self.target, eye));
        let world_up = [0.0, 0.0, 1.0]; // Z up (Civil NX)
        let right = project::normalize(project::cross(forward, world_up));
        let up = project::cross(right, forward);
        (forward, right, up)
    }

    /// Orbit: change azimuth / elevation.
    pub fn orbit(&mut self, delta_az: f64, delta_el: f64) {
        self.azimuth += delta_az;
        self.elevation = (self.elevation + delta_el).clamp(-1.55, 1.55);
    }

    /// Pan: slide the target in the camera plane so the **model follows the
    /// cursor** (grab metaphor).
    ///
    /// `dx` / `dy` are screen-space drag deltas with egui's axis convention
    /// (y grows *downward*): a rightward drag moves the target along `−right`
    /// and a downward drag moves it along `+up`.
    pub fn pan(&mut self, dx: f64, dy: f64) {
        let (_, right, up) = self.basis();
        self.target = project::sub(self.target, project::scale(right, dx));
        self.target = project::add(self.target, project::scale(up, dy));
    }

    /// Zoom: scale distance.
    pub fn zoom(&mut self, factor: f64) {
        self.distance = (self.distance * factor).clamp(0.1, 1e5);
    }

    /// Eye position, look-at target and camera up vector, as a single triple.
    ///
    /// This is the world-space look-at frame used to build
    /// [`view_projection`](Self::view_projection); it mirrors the internal
    /// [`basis`](Self::basis) computation so both agree exactly.
    pub fn eye_target_up(&self) -> (Vec3, Vec3, Vec3) {
        let (_, _, up) = self.basis();
        (self.eye(), self.target, up)
    }

    /// Column-major `4×4` view-projection matrix for OpenGL (`mat4` in GLSL).
    ///
    /// Produces the same perspective mapping as [`project`](Self::project):
    /// applying `mvp * vec4(p, 1)` and dividing by `w` yields clip space whose
    /// `x`/`y` map to NDC identically (the `y` axis points up, as in
    /// OpenGL).  The camera looks down its own `−Z` after the view transform,
    /// and clip-space `z` lies in `[-1, 1]` for points between `near` and
    /// `far`.
    ///
    /// `aspect` is `width / height` of the target viewport.
    ///
    /// The matrix is returned as a flat `[f32; 16]` in **column-major** order,
    /// ready for `glUniformMatrix4fv` with `transpose = false`.
    pub fn view_projection(&self, aspect: f64) -> [f32; 16] {
        let (forward, right, up) = self.basis();
        let eye = self.render_eye();

        // World → camera.  Columns of the 3×3 part are the camera axes; the
        // third row is `-forward` so the camera looks down OpenGL's `−Z`.
        let view: [f64; 16] = [
            right[0],
            up[0],
            -forward[0],
            0.0,
            right[1],
            up[1],
            -forward[1],
            0.0,
            right[2],
            up[2],
            -forward[2],
            0.0,
            -project::dot(right, eye),
            -project::dot(up, eye),
            project::dot(forward, eye),
            1.0,
        ];

        let (n, far) = self.near_far();
        let proj: [f64; 16] = if self.ortho {
            let hh = self.half_height().max(1e-9);
            [
                1.0 / (aspect * hh),
                0.0,
                0.0,
                0.0,
                0.0,
                1.0 / hh,
                0.0,
                0.0,
                0.0,
                0.0,
                -2.0 / (far - n),
                0.0,
                0.0,
                0.0,
                -(far + n) / (far - n),
                1.0,
            ]
        } else {
            let f = 1.0 / (self.fov * 0.5).tan();
            [
                f / aspect,
                0.0,
                0.0,
                0.0,
                0.0,
                f,
                0.0,
                0.0,
                0.0,
                0.0,
                (far + n) / (n - far),
                -1.0,
                0.0,
                0.0,
                (2.0 * far * n) / (n - far),
                0.0,
            ]
        };

        let mvp = mul4_col_major(&proj, &view);
        let mut out = [0.0_f32; 16];
        for (o, &v) in out.iter_mut().zip(mvp.iter()) {
            *o = v as f32;
        }
        out
    }

    /// Project a world-space point to screen coordinates.
    ///
    /// Returns `None` if the point is behind the camera or outside the
    /// near/far range.
    pub fn project(&self, point: Vec3, width: f64, height: f64) -> Option<ScreenPos> {
        if !point[0].is_finite() || !point[1].is_finite() || !point[2].is_finite() {
            return None;
        }
        let eye = self.render_eye();
        let (forward, right, up) = self.basis();
        let rel = project::sub(point, eye);
        let z = project::dot(rel, forward);
        let (near, far) = self.near_far();
        if z < near || z > far {
            return None;
        }
        let x = project::dot(rel, right);
        let y = project::dot(rel, up);
        let aspect = width / height;
        let (x_ndc, y_ndc) = if self.ortho {
            let hh = self.half_height().max(1e-9);
            (x / (hh * aspect), y / hh)
        } else {
            let f = 1.0 / (self.fov * 0.5).tan();
            (f * x / (z * aspect), f * y / z)
        };
        let sx = (x_ndc + 1.0) * 0.5 * width;
        let sy = (1.0 - y_ndc) * 0.5 * height;
        Some(ScreenPos {
            x: sx,
            y: sy,
            depth: z,
        })
    }

    /// World-space pick ray through screen point `(sx, sy)` of a
    /// `width × height` viewport: `(origin, unit direction)`.  The inverse
    /// of [`project`](Self::project) — orthographic rays are parallel to
    /// the view direction, perspective rays start at the eye.  Used to pick
    /// plate faces (interaction & selection round).
    pub fn screen_ray(&self, sx: f64, sy: f64, width: f64, height: f64) -> (Vec3, Vec3) {
        let (forward, right, up) = self.basis();
        let eye = self.render_eye();
        let aspect = width / height.max(1.0);
        let x_ndc = sx / width.max(1.0) * 2.0 - 1.0;
        let y_ndc = 1.0 - sy / height.max(1.0) * 2.0;
        if self.ortho {
            let hh = self.half_height().max(1e-9);
            let origin = project::add(
                project::add(eye, project::scale(right, x_ndc * hh * aspect)),
                project::scale(up, y_ndc * hh),
            );
            (origin, forward)
        } else {
            let t = (self.fov * 0.5).tan();
            let dir = project::add(
                project::add(forward, project::scale(right, x_ndc * t * aspect)),
                project::scale(up, y_ndc * t),
            );
            (eye, project::normalize(dir))
        }
    }

    /// The persistent camera state (Previous View / Named View; snap &
    /// views round).
    pub fn state(&self) -> structural_model::views::ViewState {
        structural_model::views::ViewState {
            target: self.target,
            azimuth: self.azimuth,
            elevation: self.elevation,
            distance: self.distance,
            fov: self.fov,
            ortho: self.ortho,
        }
    }

    /// Restore a saved state (projection and FOV included).  Invalid
    /// states are ignored; returns whether it was applied.
    pub fn apply_state(&mut self, s: &structural_model::views::ViewState) -> bool {
        if !s.is_valid() {
            return false;
        }
        self.target = s.target;
        self.azimuth = s.azimuth;
        self.elevation = s
            .elevation
            .clamp(-std::f64::consts::FRAC_PI_2, std::f64::consts::FRAC_PI_2);
        self.distance = s.distance.clamp(0.1, 1e5);
        self.fov = s.fov;
        self.ortho = s.ortho;
        true
    }

    /// Zoom Window: make the screen rectangle `(x0, y0)–(x1, y1)` (pixels
    /// of a `width × height` viewport) fill the view, keeping the
    /// orientation and projection.  The new target is where the ray
    /// through the rectangle centre meets the plane through the current
    /// target perpendicular to the view direction; the distance shrinks
    /// by the larger of the width / height ratios so the whole rectangle
    /// stays visible.  Rectangles smaller than 4 px are ignored (`false`).
    pub fn zoom_window(
        &mut self,
        x0: f64,
        y0: f64,
        x1: f64,
        y1: f64,
        width: f64,
        height: f64,
    ) -> bool {
        let (rw, rh) = ((x1 - x0).abs(), (y1 - y0).abs());
        if !(rw >= 4.0 || rh >= 4.0) || width < 1.0 || height < 1.0 {
            return false;
        }
        let (cx, cy) = ((x0 + x1) * 0.5, (y0 + y1) * 0.5);
        let (forward, _, _) = self.basis();
        let (o, d) = self.screen_ray(cx, cy, width, height);
        let denom = project::dot(d, forward);
        if denom.abs() < 1e-12 {
            return false;
        }
        let t = project::dot(project::sub(self.target, o), forward) / denom;
        let hit = project::add(o, project::scale(d, t));
        if !hit.iter().all(|v| v.is_finite()) {
            return false;
        }
        let factor = (rw / width).max(rh / height).max(1e-6);
        self.target = hit;
        self.distance = (self.distance * factor).clamp(0.1, 1e5);
        true
    }

    /// [`project`](Self::project) with the camera basis / eye / focal
    /// factor computed once — for loops over thousands of points (viewport
    /// ID labels; polish round, item 4).  Bit-identical results.
    pub fn projector(&self, width: f64, height: f64) -> Projector {
        let (forward, right, up) = self.basis();
        let (near, far) = self.near_far();
        Projector {
            eye: self.render_eye(),
            forward,
            right,
            up,
            near,
            far,
            f: 1.0 / (self.fov * 0.5).tan(),
            ortho_hh: if self.ortho {
                Some(self.half_height().max(1e-9))
            } else {
                None
            },
            width,
            height,
        }
    }
}

/// Pre-computed [`Camera3D::project`] (see [`Camera3D::projector`]).
#[derive(Debug, Clone, Copy)]
pub struct Projector {
    eye: Vec3,
    forward: Vec3,
    right: Vec3,
    up: Vec3,
    near: f64,
    far: f64,
    f: f64,
    ortho_hh: Option<f64>,
    width: f64,
    height: f64,
}

impl Projector {
    /// Same as [`Camera3D::project`] for the captured camera and size.
    #[inline]
    pub fn project(&self, point: Vec3) -> Option<ScreenPos> {
        if !point[0].is_finite() || !point[1].is_finite() || !point[2].is_finite() {
            return None;
        }
        let rel = project::sub(point, self.eye);
        let z = project::dot(rel, self.forward);
        if z < self.near || z > self.far {
            return None;
        }
        let x = project::dot(rel, self.right);
        let y = project::dot(rel, self.up);
        let aspect = self.width / self.height;
        let (x_ndc, y_ndc) = match self.ortho_hh {
            Some(hh) => (x / (hh * aspect), y / hh),
            None => (self.f * x / (z * aspect), self.f * y / z),
        };
        Some(ScreenPos {
            x: (x_ndc + 1.0) * 0.5 * self.width,
            y: (1.0 - y_ndc) * 0.5 * self.height,
            depth: z,
        })
    }
}

/// Multiply two column-major `4×4` matrices: `a * b` (`a` applied after `b`).
fn mul4_col_major(a: &[f64; 16], b: &[f64; 16]) -> [f64; 16] {
    let mut out = [0.0_f64; 16];
    for c in 0..4 {
        for r in 0..4 {
            let mut sum = 0.0;
            for k in 0..4 {
                sum += a[k * 4 + r] * b[c * 4 + k];
            }
            out[c * 4 + r] = sum;
        }
    }
    out
}

/// Apply a column-major `4×4` matrix to a point, returning clip-space `(x,y,z,w)`.
#[cfg(test)]
fn apply4(m: &[f32; 16], p: Vec3) -> [f64; 4] {
    let g = |i: usize| m[i] as f64;
    [
        g(0) * p[0] + g(4) * p[1] + g(8) * p[2] + g(12),
        g(1) * p[0] + g(5) * p[1] + g(9) * p[2] + g(13),
        g(2) * p[0] + g(6) * p[1] + g(10) * p[2] + g(14),
        g(3) * p[0] + g(7) * p[1] + g(11) * p[2] + g(15),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn projector_matches_project_bit_for_bit() {
        let mut c = Camera3D::default();
        c.orbit(0.7, 0.3);
        c.zoom(0.8);
        let pr = c.projector(1280.0, 720.0);
        for p in [
            [0.0, 0.0, 0.0],
            [3.5, -2.0, 7.25],
            [100.0, 40.0, -3.0],
            [1e9, 0.0, 0.0],
            [f64::NAN, 0.0, 0.0],
        ] {
            let a = c
                .project(p, 1280.0, 720.0)
                .map(|s| (s.x.to_bits(), s.y.to_bits(), s.depth.to_bits()));
            let b = pr
                .project(p)
                .map(|s| (s.x.to_bits(), s.y.to_bits(), s.depth.to_bits()));
            assert_eq!(a, b, "{p:?}");
        }
    }

    #[test]
    fn zoom_window_fills_view_in_both_projections() {
        for ortho in [true, false] {
            let mut c = Camera3D {
                ortho,
                ..Camera3D::default()
            };
            c.orbit(0.4, 0.2);
            let (w, h) = (1000.0, 600.0);
            // A point visible at (700, 200) and a rectangle around it.
            let (o, d) = c.screen_ray(700.0, 200.0, w, h);
            let (f, _, _) = c.basis();
            let t = project::dot(project::sub(c.target, o), f) / project::dot(d, f);
            let p = project::add(o, project::scale(d, t));
            let before = c.distance;
            assert!(c.zoom_window(650.0, 170.0, 750.0, 230.0, w, h));
            // The rectangle centre is now the screen centre …
            let s = c.project(p, w, h).unwrap();
            assert!(
                (s.x - 500.0).abs() < 1e-6 && (s.y - 300.0).abs() < 1e-6,
                "{ortho} {s:?}"
            );
            // … and the 100 px wide rectangle now spans the full width.
            assert!((c.distance / before - 0.1).abs() < 1e-12);
            assert_eq!(c.ortho, ortho);
            // Tiny rectangles are ignored.
            let st = c.state();
            assert!(!c.zoom_window(10.0, 10.0, 12.0, 11.0, w, h));
            assert_eq!(c.state(), st);
        }
    }

    #[test]
    fn state_round_trip_includes_projection() {
        let mut c = Camera3D::default();
        c.orbit(1.0, 0.5);
        c.pan(2.0, -1.0);
        c.ortho = true;
        c.fov = 0.9;
        let s = c.state();
        let mut d = Camera3D::default();
        assert!(d.apply_state(&s));
        assert_eq!(d.state(), s);
        let bad = structural_model::views::ViewState {
            distance: f64::NAN,
            ..s
        };
        assert!(!d.apply_state(&bad));
        assert_eq!(d.state(), s);
    }

    #[test]
    fn center_projects_to_screen_center() {
        let cam = Camera3D::default();
        let w = 800.0;
        let h = 600.0;
        let p = cam.project(cam.target, w, h).unwrap();
        assert!((p.x - w * 0.5).abs() < 1e-9);
        assert!((p.y - h * 0.5).abs() < 1e-9);
    }

    #[test]
    fn behind_camera_returns_none() {
        let mut cam = Camera3D::default();
        cam.target = [0.0, 0.0, 0.0];
        let eye = cam.eye();
        let behind = project::scale(eye, 2.0);
        assert!(cam.project(behind, 800.0, 600.0).is_none());
    }

    #[test]
    fn non_finite_returns_none() {
        let cam = Camera3D::default();
        assert!(cam.project([f64::NAN, 0.0, 0.0], 800.0, 600.0).is_none());
        assert!(
            cam.project([f64::INFINITY, 0.0, 0.0], 800.0, 600.0)
                .is_none()
        );
    }

    #[test]
    fn orbit_changes_eye() {
        let mut cam = Camera3D::default();
        let eye0 = cam.eye();
        cam.orbit(0.5, 0.0);
        let eye1 = cam.eye();
        assert!(project::sub(eye0, eye1) != [0.0; 3]);
    }

    /// Both drag axes must follow the cursor (grab metaphor): a positive
    /// azimuth drift moves geometry to the right on screen, a positive
    /// elevation drift moves it down (`+Z` probe; screen y grows downward).
    #[test]
    fn orbit_moves_screen_with_the_cursor() {
        let (w, h) = (800.0, 600.0);
        let mut cam = Camera3D::default();
        let fx = cam.project([0.0, -1.0, 0.0], w, h).unwrap();
        cam.orbit(0.05, 0.0);
        let after_az = cam.project([0.0, -1.0, 0.0], w, h).unwrap();
        assert!(
            after_az.x > fx.x,
            "rightward orbit must move the model right: {} -> {}",
            fx.x,
            after_az.x
        );

        let mut cam = Camera3D::default();
        let fy = cam.project([0.0, 0.0, 1.0], w, h).unwrap();
        cam.orbit(0.0, 0.05);
        let after_el = cam.project([0.0, 0.0, 1.0], w, h).unwrap();
        assert!(
            after_el.y > fy.y,
            "downward orbit must move the model down: {} -> {}",
            fy.y,
            after_el.y
        );
    }

    /// Pan uses egui's screen axes (y grows downward): a rightward drag moves
    /// the target along `−right`, a downward drag along `+up`, so the model
    /// tracks the cursor instead of sliding away from it.
    #[test]
    fn pan_moves_target_with_the_cursor() {
        let mut cam = Camera3D::default();
        let (_, right, up) = cam.basis();
        cam.pan(1.0, 1.0);
        let moved = cam.target;
        assert!(
            project::dot(moved, right) < 0.0,
            "rightward drag should move target −right, got {moved:?}"
        );
        assert!(
            project::dot(moved, up) > 0.0,
            "downward drag should move target +up, got {moved:?}"
        );
    }

    #[test]
    fn zoom_changes_distance() {
        let mut cam = Camera3D::default();
        let d0 = cam.distance;
        cam.zoom(0.5);
        assert!((cam.distance - d0 * 0.5).abs() < 1e-15);
    }

    #[test]
    fn fit_uses_bounding_box() {
        let cam = Camera3D::fit([0.0, 0.0, 0.0], [4.0, 3.0, 0.0]);
        assert!((cam.target[0] - 2.0).abs() < 1e-15);
        assert!((cam.target[1] - 1.5).abs() < 1e-15);
    }

    #[test]
    fn refit_keeps_projection_and_orientation() {
        let mut cam = Camera3D::default();
        cam.ortho = true;
        cam.fov = 0.8;
        cam.set_view(StandardView::Front);
        cam.refit([-2.0, -1.0, 0.0], [2.0, 1.0, 10.0]);
        assert!(cam.ortho, "refit must keep orthographic");
        assert!((cam.fov - 0.8).abs() < 1e-15, "refit must keep FOV");
        assert_eq!(cam.azimuth, StandardView::Front.angles().0);
        assert!((cam.target[2] - 5.0).abs() < 1e-15);
        assert!(cam.distance > 0.0);
    }

    #[test]
    fn frame_keeps_orientation() {
        let mut cam = Camera3D::default();
        let (az0, el0) = (cam.azimuth, cam.elevation);
        cam.frame([-1.0, -2.0, -3.0], [1.0, 2.0, 3.0]);
        assert_eq!(cam.azimuth, az0);
        assert_eq!(cam.elevation, el0);
        assert!((cam.target[0]).abs() < 1e-15);
        assert!(cam.distance > 0.0);
    }

    #[test]
    fn frame_matches_fit() {
        let (min, max) = ([0.0, 0.0, 0.0], [4.0, 3.0, 2.0]);
        let fitted = Camera3D::fit(min, max);
        let mut framed = Camera3D::default();
        framed.frame(min, max);
        assert!((fitted.target[0] - framed.target[0]).abs() < 1e-15);
        assert!((fitted.target[1] - framed.target[1]).abs() < 1e-15);
        assert!((fitted.distance - framed.distance).abs() < 1e-15);
    }

    #[test]
    fn set_view_updates_angles_only() {
        let mut cam = Camera3D::default();
        cam.target = [1.0, 2.0, 3.0];
        cam.distance = 42.0;
        cam.set_view(StandardView::Front);
        assert_eq!(cam.azimuth, StandardView::Front.angles().0);
        assert_eq!(cam.elevation, StandardView::Front.angles().1);
        assert_eq!(cam.target, [1.0, 2.0, 3.0]);
        assert_eq!(cam.distance, 42.0);
    }

    #[test]
    fn all_presets_produce_finite_basis() {
        for view in StandardView::ALL {
            let mut cam = Camera3D::default();
            cam.set_view(view);
            let (f, r, u) = cam.basis();
            for v in [f, r, u] {
                assert!(v[0].is_finite() && v[1].is_finite() && v[2].is_finite());
            }
        }
    }

    #[test]
    fn view_cube_presets_are_finite_and_distinct() {
        assert_eq!(StandardView::CUBE.len(), 19);
        let mut seen: Vec<[i64; 2]> = Vec::new();
        for view in StandardView::CUBE {
            let mut cam = Camera3D::default();
            cam.set_view(view);
            let (f, r, u) = cam.basis();
            for v in [f, r, u] {
                assert!(v.iter().all(|c| c.is_finite()), "{view:?} non-finite basis");
            }
            // Each preset must point somewhere distinct (angles rounded).
            let (az, el) = view.angles();
            let key = [(az * 1000.0) as i64, (el * 1000.0) as i64];
            assert!(!seen.contains(&key), "duplicate angles for {view:?}");
            seen.push(key);
        }
    }

    #[test]
    fn top_and_bottom_look_oppositely() {
        let mut top = Camera3D::default();
        top.set_view(StandardView::Top);
        let mut bottom = Camera3D::default();
        bottom.set_view(StandardView::Bottom);
        let (ft, _, _) = top.basis();
        let (fb, _, _) = bottom.basis();
        assert!(ft[2] < -0.9, "Top should look down (−Z), got {ft:?}");
        assert!(fb[2] > 0.9, "Bottom should look up (+Z), got {fb:?}");
    }

    #[test]
    fn top_view_is_not_degenerate_and_looks_down() {
        let mut cam = Camera3D::default();
        cam.set_view(StandardView::Top);
        let (forward, _, _) = cam.basis();
        // Looking downward: forward points towards −Z (Z up).
        assert!(forward[2] < -0.9);
    }

    /// Z up (Civil NX): Front looks along +Y with X to the right and Z up;
    /// Top looks down −Z with X to the right and Y up the screen.
    #[test]
    fn front_and_top_views_follow_civil_nx_z_up() {
        let mut cam = Camera3D::default();
        cam.set_view(StandardView::Front);
        let (f, r, u) = cam.basis();
        assert!(
            f[1] > 0.999 && r[0] > 0.999 && u[2] > 0.999,
            "{f:?} {r:?} {u:?}"
        );
        cam.set_view(StandardView::Top);
        let (f, r, u) = cam.basis();
        assert!(
            f[2] < -0.99 && r[0] > 0.999 && u[1] > 0.99,
            "{f:?} {r:?} {u:?}"
        );
        // Iso: eye at +X, −Y, +Z.
        let e = StandardView::Iso.eye_dir();
        assert!(e[0] > 0.0 && e[1] < 0.0 && e[2] > 0.0, "{e:?}");
    }

    // ── Mid-edge view snaps (Phase P7-2) ─────────────────────────────────

    /// The six face presets look along exactly one world axis.
    ///
    /// `Top` / `Bottom` are deliberately kept just inside `±π/2` (elevation
    /// 1.55) so the camera basis stays well-conditioned; their off-axis
    /// component is therefore small (~2.6°) but not exactly zero.
    #[test]
    fn face_views_look_along_one_axis() {
        for view in [
            StandardView::Front,
            StandardView::Back,
            StandardView::Left,
            StandardView::Right,
            StandardView::Top,
            StandardView::Bottom,
        ] {
            let d = view.eye_dir();
            let big = d.iter().filter(|c| c.abs() > 0.9).count();
            assert_eq!(big, 1, "{view:?} should have one dominant axis: {d:?}");
            for c in d {
                assert!(
                    c.abs() > 0.9 || c.abs() < 0.05,
                    "{view:?} stray component {c} in {d:?}"
                );
            }
        }
    }

    /// Every mid-edge preset is a 45° two-axis view: the unit eye direction
    /// has exactly two non-zero components, each of magnitude `1/√2`, and the
    /// third is (up to floating-point) zero.
    #[test]
    fn edge_views_are_45_degree_two_axis_views() {
        assert_eq!(StandardView::EDGES.len(), 12);
        let half = std::f64::consts::FRAC_PI_4.cos(); // 1/√2
        for view in StandardView::EDGES {
            let d = view.eye_dir();
            let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            assert!(
                (len - 1.0).abs() < 1e-12,
                "{view:?} not a unit vector: {d:?}"
            );
            let big = d.iter().filter(|c| c.abs() > 0.5).count();
            assert_eq!(big, 2, "{view:?} should have two non-zero axes: {d:?}");
            let zero = d.iter().filter(|c| c.abs() < 1e-9).count();
            assert_eq!(zero, 1, "{view:?} should have one zero axis: {d:?}");
            for c in d {
                assert!(
                    c.abs() < 1e-9 || (c.abs() - half).abs() < 1e-9,
                    "{view:?} component {c} is not 0 or ±1/√2"
                );
            }
        }
    }

    /// No edge preset coincides with a face preset or `Iso`, and all twelve
    /// are mutually distinct — so every cube edge snaps somewhere new.
    #[test]
    fn edge_views_are_distinct_from_faces_and_each_other() {
        let mut seen: Vec<[i64; 2]> = Vec::new();
        for edge in StandardView::EDGES {
            for other in StandardView::CUBE {
                if matches!(
                    other,
                    StandardView::Iso
                        | StandardView::Front
                        | StandardView::Back
                        | StandardView::Left
                        | StandardView::Right
                        | StandardView::Top
                        | StandardView::Bottom
                ) {
                    assert_ne!(
                        edge.angles(),
                        other.angles(),
                        "{edge:?} collides with face {other:?}"
                    );
                }
            }
            let (az, el) = edge.angles();
            let key = [(az * 1000.0) as i64, (el * 1000.0) as i64];
            assert!(!seen.contains(&key), "duplicate edge angles for {edge:?}");
            seen.push(key);
        }
        assert_eq!(seen.len(), 12);
    }

    /// `set_view` applies an edge preset's angles (target/distance untouched),
    /// and the resulting basis is well-conditioned.
    #[test]
    fn set_view_applies_edge_presets() {
        for view in StandardView::EDGES {
            let mut cam = Camera3D::default();
            cam.target = [1.0, 2.0, 3.0];
            cam.distance = 42.0;
            cam.set_view(view);
            assert_eq!(cam.azimuth, view.angles().0);
            assert_eq!(cam.elevation, view.angles().1);
            assert_eq!(cam.target, [1.0, 2.0, 3.0]);
            assert_eq!(cam.distance, 42.0);
            let (f, r, u) = cam.basis();
            for v in [f, r, u] {
                assert!(v.iter().all(|c| c.is_finite()), "{view:?} non-finite basis");
            }
        }
    }

    // ── View-projection matrix ──────────────────────────────────────────

    /// The GL matrix must reproduce the painter's `project()` exactly: apply
    /// `mvp`, divide by `w`, map NDC → screen, and compare.
    #[test]
    fn view_projection_matches_project() {
        let w = 800.0;
        let h = 600.0;
        let aspect = w / h;
        let mvp = Camera3D::default().view_projection(aspect);
        let cam = Camera3D::default();

        for p in [
            [0.0, 0.0, 0.0],
            [1.0, 2.0, 3.0],
            [-2.5, 0.5, 4.0],
            [0.3, -1.2, -0.7],
        ] {
            let clip = apply4(&mvp, p);
            assert!(clip[3] > 0.0, "point {p:?} behind camera");
            let ndc_x = clip[0] / clip[3];
            let ndc_y = clip[1] / clip[3];
            let sx = (ndc_x + 1.0) * 0.5 * w;
            let sy = (1.0 - ndc_y) * 0.5 * h;
            let expected = cam.project(p, w, h).unwrap();
            assert!((sx - expected.x).abs() < 1e-3, "x {sx} vs {}", expected.x);
            assert!((sy - expected.y).abs() < 1e-3, "y {sy} vs {}", expected.y);
            // Camera-space depth is the clip-space w.
            assert!((clip[3] - expected.depth).abs() < 1e-3);
        }
    }

    /// Near/far planes must map to clip-space `z = ∓1`.
    #[test]
    fn view_projection_depth_range() {
        let cam = Camera3D::default();
        let mvp = cam.view_projection(1.0);
        let (forward, _, _) = cam.basis();
        let eye = cam.eye();
        for (dist, want) in [(cam.near, -1.0), (cam.far, 1.0)] {
            let p = project::add(eye, project::scale(forward, dist));
            let clip = apply4(&mvp, p);
            let ndc_z = clip[2] / clip[3];
            assert!(
                (ndc_z - want).abs() < 1e-2,
                "dist {dist}: ndc_z {ndc_z} vs {want}"
            );
        }
    }

    /// `eye_target_up` must agree with the internal basis accessors.
    #[test]
    fn eye_target_up_agrees_with_basis() {
        let cam = Camera3D::default();
        let (eye, target, up) = cam.eye_target_up();
        assert_eq!(eye, cam.eye());
        assert_eq!(target, cam.target);
        let (_, _, up2) = cam.basis();
        assert_eq!(up, up2);
    }

    /// The perspective divide must be finite for every preset view.
    #[test]
    fn view_projection_finite_for_all_presets() {
        for view in StandardView::ALL {
            let mut cam = Camera3D::default();
            cam.set_view(view);
            let m = cam.view_projection(4.0 / 3.0);
            assert!(
                m.iter().all(|v| v.is_finite()),
                "{view:?} produced non-finite"
            );
        }
    }

    // ── Orthographic projection (view-options round) ────────────────────

    fn ortho_cam() -> Camera3D {
        let mut c = Camera3D::default();
        c.frame([-20.0, -5.0, 0.0], [20.0, 5.0, 12.0]);
        c.set_view(StandardView::Iso);
        c.ortho = true;
        c
    }

    /// Inverse of the orthographic `project` (screen + depth → world).
    fn ortho_unproject(c: &Camera3D, s: ScreenPos, w: f64, h: f64) -> Vec3 {
        let (forward, right, up) = c.basis();
        let hh = c.half_height();
        let x = ((s.x / w) * 2.0 - 1.0) * hh * (w / h);
        let y = (1.0 - (s.y / h) * 2.0) * hh;
        let eye = c.render_eye();
        project::add(
            project::add(
                project::add(eye, project::scale(forward, s.depth)),
                project::scale(right, x),
            ),
            project::scale(up, y),
        )
    }

    #[test]
    fn screen_ray_passes_through_projected_points() {
        for ortho in [true, false] {
            let mut c = ortho_cam();
            c.ortho = ortho;
            let (w, h) = (1280.0, 720.0);
            for p in [[0.0, 0.0, 0.0], [20.0, 5.0, 12.0], [3.0, -4.0, 7.5]] {
                let s = c.project(p, w, h).expect("visible");
                let (o, d) = c.screen_ray(s.x, s.y, w, h);
                // Distance from p to the ray line.
                let v = project::sub(p, o);
                let t = project::dot(v, d);
                let closest = project::add(o, project::scale(d, t));
                let err = project::dot(project::sub(p, closest), project::sub(p, closest)).sqrt();
                assert!(err < 1e-6, "ortho={ortho} {p:?}: {err}");
                assert!(t > 0.0);
            }
        }
    }

    #[test]
    fn ortho_project_unproject_round_trip_and_matrix() {
        let c = ortho_cam();
        let (w, h) = (1280.0, 720.0);
        let mvp = c.view_projection(w / h);
        let pr = c.projector(w, h);
        let (a, b) = c.ortho_depth_map().unwrap();
        for p in [
            [0.0, 0.0, 0.0],
            [20.0, 5.0, 12.0],
            [-20.0, -5.0, 0.0],
            [3.0, -4.0, 7.5],
        ] {
            let s = c.project(p, w, h).expect("visible");
            let back = ortho_unproject(&c, s, w, h);
            for k in 0..3 {
                assert!((back[k] - p[k]).abs() < 1e-9, "{p:?} -> {back:?}");
            }
            let s2 = pr.project(p).unwrap();
            assert_eq!(
                (s.x.to_bits(), s.y.to_bits()),
                (s2.x.to_bits(), s2.y.to_bits())
            );
            let clip = apply4(&mvp, p);
            assert!((clip[3] - 1.0).abs() < 1e-12, "ortho w must be 1");
            let sx = (clip[0] + 1.0) * 0.5 * w;
            let sy = (1.0 - clip[1]) * 0.5 * h;
            assert!((sx - s.x).abs() < 1e-2 && (sy - s.y).abs() < 1e-2);
            // Linear depth recovered from clip z (prepass / SSAO path).
            let depth = clip[2] * a + b;
            assert!(
                (depth - s.depth).abs() < 1e-2 * s.depth.max(1.0),
                "{depth} vs {}",
                s.depth
            );
        }
    }

    /// Parallel projection: equal world offsets map to equal screen offsets
    /// regardless of depth (no perspective foreshortening).
    #[test]
    fn ortho_has_no_foreshortening() {
        let mut c = ortho_cam();
        c.set_view(StandardView::Front);
        let (w, h) = (800.0, 600.0);
        let near = c.project([0.0, -5.0, 0.0], w, h).unwrap();
        let near2 = c.project([1.0, -5.0, 0.0], w, h).unwrap();
        let far = c.project([0.0, 5.0, 0.0], w, h).unwrap();
        let far2 = c.project([1.0, 5.0, 0.0], w, h).unwrap();
        assert!(((near2.x - near.x) - (far2.x - far.x)).abs() < 1e-9);
        assert!((near.x - far.x).abs() < 1e-9 && near.depth < far.depth);
        assert!((c.world_per_px(1.0, h) - c.world_per_px(1e3, h)).abs() < 1e-15);
    }

    /// Toggling the projection keeps the apparent size at the target.
    #[test]
    fn toggling_projection_preserves_apparent_size_at_target() {
        let mut c = ortho_cam();
        c.ortho = false;
        let (w, h) = (1000.0, 700.0);
        let (_, right, up) = c.basis();
        let probe = |c: &Camera3D, d: Vec3| {
            let a = c.project(c.target, w, h).unwrap();
            let b = c.project(project::add(c.target, d), w, h).unwrap();
            (b.x - a.x, b.y - a.y)
        };
        let dx = project::scale(right, 0.01);
        let dy = project::scale(up, 0.01);
        let (px, _) = probe(&c, dx);
        let (_, py) = probe(&c, dy);
        c.ortho = true;
        let (ox, _) = probe(&c, dx);
        let (_, oy) = probe(&c, dy);
        assert!((px - ox).abs() < 1e-6 * px.abs().max(1.0), "{px} vs {ox}");
        assert!((py - oy).abs() < 1e-6 * py.abs().max(1.0), "{py} vs {oy}");
        // Target stays at the screen centre in both modes.
        let t = c.project(c.target, w, h).unwrap();
        assert!((t.x - w * 0.5).abs() < 1e-9 && (t.y - h * 0.5).abs() < 1e-9);
        // World-per-pixel at the target agrees too.
        let wpp_o = c.world_per_px(0.0, h);
        c.ortho = false;
        let wpp_p = c.world_per_px(c.distance, h);
        assert!((wpp_o - wpp_p).abs() < 1e-12 * wpp_p.max(1.0));
    }

    /// Zooming far in under ortho must not clip geometry in front of the
    /// target (the projection eye is pulled back).
    #[test]
    fn ortho_zoom_in_keeps_near_geometry() {
        let mut c = ortho_cam();
        c.distance = 0.5;
        let (forward, _, _) = c.basis();
        let front = project::sub(c.target, project::scale(forward, 15.0));
        let back = project::add(c.target, project::scale(forward, 15.0));
        assert!(c.project(front, 800.0, 600.0).is_some());
        assert!(c.project(back, 800.0, 600.0).is_some());
        c.ortho = false;
        assert!(
            c.project(front, 800.0, 600.0).is_none(),
            "perspective eye is in front"
        );
    }

    /// Fit (frame and tight frame) contains every bounding-box corner, in
    /// both projections and for every preset.
    #[test]
    fn fit_contains_bbox_in_both_projections() {
        let (min, max) = ([-200.0, -12.0, -30.0], [200.0, 12.0, 110.0]);
        let (w, h) = (1280.0, 760.0);
        for ortho in [false, true] {
            for view in StandardView::ALL_SEVEN {
                for tight in [false, true] {
                    let mut c = Camera3D {
                        ortho,
                        ..Default::default()
                    };
                    c.set_view(view);
                    if tight {
                        c.frame_tight(min, max, w / h);
                    } else {
                        c.frame(min, max);
                    }
                    for i in 0..8 {
                        let p = [
                            if i & 1 == 0 { min[0] } else { max[0] },
                            if i & 2 == 0 { min[1] } else { max[1] },
                            if i & 4 == 0 { min[2] } else { max[2] },
                        ];
                        let s = c.project(p, w, h).unwrap_or_else(|| {
                            panic!("{view:?} ortho={ortho} corner {p:?} clipped")
                        });
                        assert!(
                            (-0.5..=w + 0.5).contains(&s.x) && (-0.5..=h + 0.5).contains(&s.y),
                            "{view:?} ortho={ortho} tight={tight}: {p:?} -> ({}, {})",
                            s.x,
                            s.y
                        );
                    }
                    if tight {
                        // Tight fit actually fills the view: the projected
                        // extent reaches the 8 % margin on the limiting axis
                        // (in perspective the two axes cannot both hit the
                        // margin at once, because near corners are magnified).
                        let mut ext: [f64; 4] = [f64::MAX, f64::MIN, f64::MAX, f64::MIN];
                        for i in 0..8 {
                            let p = [
                                if i & 1 == 0 { min[0] } else { max[0] },
                                if i & 2 == 0 { min[1] } else { max[1] },
                                if i & 4 == 0 { min[2] } else { max[2] },
                            ];
                            let s = c.project(p, w, h).unwrap();
                            ext = [
                                ext[0].min(s.x),
                                ext[1].max(s.x),
                                ext[2].min(s.y),
                                ext[3].max(s.y),
                            ];
                        }
                        let fill = ((ext[1] - ext[0]) / w).max((ext[3] - ext[2]) / h);
                        assert!(fill > 0.6, "{view:?} ortho={ortho}: fill {fill}");
                        // …and it is tighter than the loose `frame()` fit.
                        let mut loose = Camera3D {
                            ortho,
                            ..Default::default()
                        };
                        loose.set_view(view);
                        loose.frame(min, max);
                        let mut lext: [f64; 4] = [f64::MAX, f64::MIN, f64::MAX, f64::MIN];
                        for i in 0..8 {
                            let p = [
                                if i & 1 == 0 { min[0] } else { max[0] },
                                if i & 2 == 0 { min[1] } else { max[1] },
                                if i & 4 == 0 { min[2] } else { max[2] },
                            ];
                            let s = loose.project(p, w, h).unwrap();
                            lext = [
                                lext[0].min(s.x),
                                lext[1].max(s.x),
                                lext[2].min(s.y),
                                lext[3].max(s.y),
                            ];
                        }
                        let lfill = ((lext[1] - lext[0]) / w).max((lext[3] - lext[2]) / h);
                        assert!(
                            fill > lfill,
                            "{view:?} ortho={ortho}: tight {fill} not > loose {lfill}"
                        );
                    }
                }
            }
        }
    }

    /// Exact-match test for the active view highlight.
    #[test]
    fn is_view_matches_presets_only() {
        let mut c = Camera3D::default();
        for v in StandardView::ALL_SEVEN {
            c.set_view(v);
            assert!(c.is_view(v));
            for o in StandardView::ALL_SEVEN {
                if o != v {
                    assert!(!c.is_view(o), "{v:?} also matched {o:?}");
                }
            }
        }
        c.set_view(StandardView::Front);
        c.orbit(0.01, 0.0);
        assert!(!c.is_view(StandardView::Front));
    }

    /// Bottom looks up +Z (eye below the target).
    #[test]
    fn bottom_view_looks_up() {
        let mut c = Camera3D::default();
        c.set_view(StandardView::Bottom);
        let (f, _, _) = c.basis();
        assert!(f[2] > 0.99, "{f:?}");
        assert!(c.eye()[2] < c.target[2]);
    }
}
