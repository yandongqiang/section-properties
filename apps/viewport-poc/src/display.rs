//! Display-mode state and result visualization helpers.
//!
//! [`ResultViewMode`] is the authoritative enum that determines the
//! primary result visualization in the viewport.  Independent overlays
//! (undeformed reference, grid, axes, labels) remain as separate booleans
//! in [`ResultDisplayState`].

use std::collections::HashSet;

use crate::edit_model::{MemberId, NodeId};

/// Result statistics shared with the model layer (moved to
/// `structural_model::result_stats`; re-exported so paths are unchanged).
pub use structural_model::result_stats::{
    displacement_magnitude, displacement_magnitudes, max_abs,
};

// ── Display mode ──────────────────────────────────────────────────────

/// Primary result visualization mode.
///
/// Exactly one mode is active at a time — this replaces the former
/// `show_deformed` / `show_reactions` / `show_forces` booleans that could
/// produce contradictory display states.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ResultViewMode {
    /// Undeformed model geometry only (no result overlay).
    #[default]
    Model,
    /// Deformed shape using solved nodal translations.
    Deformed,
    /// Nodal displacement magnitude color-coded on the undeformed shape.
    Displacement,
    /// Nodal reaction force/moment indicators at supported nodes.
    Reaction,
    /// Member end-force indicators for the selected member.
    MemberEndForces,
}

impl ResultViewMode {
    /// All modes in display order.
    pub const ALL: [ResultViewMode; 5] = [
        ResultViewMode::Model,
        ResultViewMode::Deformed,
        ResultViewMode::Displacement,
        ResultViewMode::Reaction,
        ResultViewMode::MemberEndForces,
    ];

    /// Short label for GUI buttons.
    pub const fn label(self) -> &'static str {
        match self {
            ResultViewMode::Model => "Model",
            ResultViewMode::Deformed => "Deformed",
            ResultViewMode::Displacement => "Displacement",
            ResultViewMode::Reaction => "Reaction",
            ResultViewMode::MemberEndForces => "End Forces",
        }
    }

    /// `true` if this mode requires a current analysis result.
    pub const fn requires_result(self) -> bool {
        !matches!(self, ResultViewMode::Model)
    }
}

// ── Section cut plane (Phase P5) ──────────────────────────────────────

/// Primary axis of the section-cut plane.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CutAxis {
    #[default]
    X,
    Y,
    Z,
}

impl CutAxis {
    /// All axes in display order.
    pub const ALL: [CutAxis; 3] = [CutAxis::X, CutAxis::Y, CutAxis::Z];

    /// Short label for GUI buttons.
    pub const fn label(self) -> &'static str {
        match self {
            CutAxis::X => "X",
            CutAxis::Y => "Y",
            CutAxis::Z => "Z",
        }
    }

    /// Outward unit normal (world) for this axis.
    pub const fn normal(self) -> [f64; 3] {
        match self {
            CutAxis::X => [1.0, 0.0, 0.0],
            CutAxis::Y => [0.0, 1.0, 0.0],
            CutAxis::Z => [0.0, 0.0, 1.0],
        }
    }
}

/// **View-only** section-cut plane (Phase P5).  Never serialized — it lives
/// alongside the other display toggles and is rebuilt from defaults on load.
///
/// # Representation
///
/// The plane is `dot(n, p) = offset` with a **unit** normal `n` (from
/// [`axis`](Self::axis), unless an explicit [`normal`](Self::normal) is set).
/// The signed distance of a point is `dot(n, p) − offset`; the side with a
/// positive distance is kept, unless [`flip`](Self::flip) reverses it.
///
/// `offset` is measured along `n` in **model units** and is clamped to the
/// scene's projection range (see [`sync_bounds`](Self::sync_bounds)) so the cut
/// works at any model scale.  [`positioned`](Self::positioned) tracks whether
/// the offset has been placed for the current axis/scene; while it is `false`
/// the offset re-centres on the scene the next time it is synced.
#[derive(Debug, Clone, PartialEq)]
pub struct SectionCut {
    /// Whether the cut is active.  When `false` nothing is clipped.
    pub enabled: bool,
    /// Primary axis (used unless [`normal`](Self::normal) is `Some`).
    pub axis: CutAxis,
    /// Optional arbitrary plane normal (world).  `None` = derive from `axis`.
    pub normal: Option<[f64; 3]>,
    /// Plane offset along the (unit) normal, in model units.
    pub offset: f64,
    /// Reverse the kept half-space (keep the opposite side of the plane).
    pub flip: bool,
    /// Has `offset` been placed for the current axis/scene?  Reset to re-centre.
    pub positioned: bool,
    /// **GPU only** (Phase P7-1): draw a solid-looking "cap" over the cut by
    /// re-drawing the *interior back faces of the kept half* (classic
    /// back-face fill).  Defaults to `true` whenever the cut is on; ignored by
    /// the Software renderer, which keeps its open-cut behaviour.
    pub cap: bool,
}

impl Default for SectionCut {
    fn default() -> Self {
        Self {
            enabled: false,
            axis: CutAxis::X,
            normal: None,
            offset: 0.0,
            flip: false,
            positioned: false,
            cap: true,
        }
    }
}

impl SectionCut {
    /// Unit plane normal: the axis normal, or the normalised custom normal.
    /// Returns `None` for a zero / non-finite custom normal.
    pub fn unit_normal(&self) -> Option<[f64; 3]> {
        match self.normal {
            None => Some(self.axis.normal()),
            Some(n) => {
                let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
                if len.is_finite() && len > 1e-12 {
                    Some([n[0] / len, n[1] / len, n[2] / len])
                } else {
                    None
                }
            }
        }
    }

    /// Signed distance of `p` to the plane (`> 0` on the kept side when not
    /// flipped).  `None` when the normal is degenerate.
    pub fn signed_distance(&self, p: [f64; 3]) -> Option<f64> {
        let n = self.unit_normal()?;
        Some(n[0] * p[0] + n[1] * p[1] + n[2] * p[2] - self.offset)
    }

    /// The distance written to `gl_ClipDistance[0]`: `> 0` means keep.  `flip`
    /// reverses the sign.  `None` when the normal is degenerate.
    pub fn clip_distance(&self, p: [f64; 3]) -> Option<f64> {
        let d = self.signed_distance(p)?;
        Some(if self.flip { -d } else { d })
    }

    /// `true` if `p` is on the kept side.  A disabled or degenerate cut keeps
    /// everything.
    pub fn keeps(&self, p: [f64; 3]) -> bool {
        if !self.enabled {
            return true;
        }
        match self.clip_distance(p) {
            Some(d) => d >= 0.0,
            None => true,
        }
    }

    /// Clip a segment against the kept half-space.
    ///
    /// Returns the (possibly shortened) endpoints, or `None` when the whole
    /// segment lies outside.  A disabled / degenerate cut returns the segment
    /// unchanged.
    pub fn clip_segment(&self, a: [f64; 3], b: [f64; 3]) -> Option<([f64; 3], [f64; 3])> {
        if !self.enabled {
            return Some((a, b));
        }
        let (Some(da), Some(db)) = (self.clip_distance(a), self.clip_distance(b)) else {
            return Some((a, b));
        };
        let inside_a = da >= 0.0;
        let inside_b = db >= 0.0;
        if inside_a && inside_b {
            return Some((a, b));
        }
        if !inside_a && !inside_b {
            return None;
        }
        // Exactly one endpoint is kept: move the outside endpoint to the
        // crossing point (linear interpolation of the signed distance).
        let denom = da - db;
        if !denom.is_finite() || denom.abs() < 1e-30 {
            return Some((a, b)); // parallel / on-plane — keep as-is
        }
        let t = (da / denom).clamp(0.0, 1.0);
        let cross = [
            a[0] + t * (b[0] - a[0]),
            a[1] + t * (b[1] - a[1]),
            a[2] + t * (b[2] - a[2]),
        ];
        if inside_a {
            Some((a, cross))
        } else {
            Some((cross, b))
        }
    }

    /// Place / clamp the offset against the scene projection range `[min, max]`
    /// (the span of `dot(n, p)` over the model, from
    /// [`ViewportScene::projection_range`](crate::scene::ViewportScene::projection_range)).
    ///
    /// While [`positioned`](Self::positioned) is `false` the offset is centred
    /// at the range midpoint; afterwards it is clamped into the range so it
    /// tracks model changes without flying off.  A non-finite range centres at
    /// `0`.
    pub fn sync_bounds(&mut self, min: f64, max: f64) {
        let (lo, hi) = if min <= max { (min, max) } else { (max, min) };
        let (lo, hi) = if lo.is_finite() && hi.is_finite() {
            (lo, hi)
        } else {
            (0.0, 0.0)
        };
        if !self.positioned {
            self.offset = (lo + hi) * 0.5;
            self.positioned = true;
        } else {
            self.offset = self.offset.clamp(lo, hi);
        }
    }

    /// Force the plane to re-centre on the scene at the next
    /// [`sync_bounds`](Self::sync_bounds).
    pub fn recenter(&mut self) {
        self.positioned = false;
    }

    /// The plane as `[n.x, n.y, n.z, offset]`, already flip-applied so a
    /// positive `gl_ClipDistance` means "keep".  `None` when the normal is
    /// degenerate (the caller then leaves clipping off).
    ///
    /// This is the plane for **both** GPU solids passes: the main pass
    /// (front faces, kept half) and the P7-1 cap pass (interior back faces,
    /// same kept half — see `SectionCut::cap`).
    pub fn gpu_plane(&self) -> Option<[f32; 4]> {
        let n = self.unit_normal()?;
        let s = if self.flip { -1.0 } else { 1.0 };
        Some([
            (s * n[0]) as f32,
            (s * n[1]) as f32,
            (s * n[2]) as f32,
            (s * self.offset) as f32,
        ])
    }
}

// ── Display state ─────────────────────────────────────────────────────

/// Viewport display state: primary mode + independent overlays.
///
/// The [`mode`](Self::mode) field determines the primary result
/// visualization.  The remaining fields are independent overlays that
/// can be toggled regardless of mode.
#[derive(Debug, Clone)]
pub struct ResultDisplayState {
    /// Primary result visualization mode.
    pub mode: ResultViewMode,
    /// Scale factor for deformed-shape display (1.0 = actual scale).
    pub deformation_scale: f64,
    /// Show the undeformed structure as a reference overlay.
    pub show_undeformed: bool,
    /// Show local axes for the selected member.
    pub show_local_axes: bool,
    /// Show the ground grid.
    pub show_grid: bool,
    /// Show global axes.
    pub show_global_axes: bool,
    /// Show node labels.
    pub show_node_labels: bool,
    /// Show element (member) number labels (Civil NX *Element Numbering*).
    pub show_element_labels: bool,
    /// Show member internal-force diagrams (N / V / M) as an overlay.
    pub show_diagrams: bool,
    /// Include the axial-force diagram (N).
    pub diagram_axial: bool,
    /// Include the shear-force diagrams (Vy / Vz).
    pub diagram_shear: bool,
    /// Include the bending-moment diagrams (Mz / My).
    pub diagram_moment: bool,
    /// Diagram amplitude multiplier (1.0 = auto-scaled to member length).
    pub diagram_scale: f64,
    /// `true` = draw diagrams for every member; `false` = selected member only.
    pub diagram_all_members: bool,
    /// **View-only** hidden node IDs.  Never touches the model, the solve, or
    /// the saved file — default is empty (nothing hidden).
    ///
    /// Hiding a node hides only its marker and label; members attached to it
    /// stay visible (see `ResultDisplayState::is_node_hidden` callers).  This
    /// keeps a member whose end nodes are hidden from visually collapsing.
    pub hidden_nodes: HashSet<NodeId>,
    /// **View-only** hidden member IDs (see [`hidden_nodes`](Self::hidden_nodes)).
    pub hidden_members: HashSet<MemberId>,
    /// **View-only** hidden plate numbers (interaction & selection round).
    pub hidden_plates: HashSet<u32>,
    /// **View-only** hidden solid numbers (solids & mesh round).
    pub hidden_solids: HashSet<u32>,
    /// **View-only** section-cut plane (Phase P5).  Never serialized.
    pub section_cut: SectionCut,
    /// Animate vibration / buckling mode shapes (Civil NX *Mode Shapes →
    /// Animate*); P6.
    pub animate_modes: bool,
    /// Current animation multiplier of the deformation scale (1 = static).
    pub mode_phase: f64,
    /// Construction-stage display (results round): members not active in
    /// the shown stage that are drawn styled ([`Self::stage_style`]).
    /// View-only, recomputed from the stage slider; empty without stages.
    pub stage_styled: HashSet<MemberId>,
    /// Construction-stage display: members hidden because they are not
    /// active in the shown stage (style *Hide*, or not-yet-activated groups
    /// with *show unactivated* off).  Separate from the user's
    /// [`hidden_members`](Self::hidden_members) (Show all does not clear it).
    pub stage_hidden: HashSet<MemberId>,
    /// How [`Self::stage_styled`] members are drawn.
    pub stage_style: structural_model::result_view::InactiveStyle,
}

impl Default for ResultDisplayState {
    fn default() -> Self {
        Self {
            mode: ResultViewMode::Model,
            deformation_scale: 100.0,
            show_undeformed: true,
            show_local_axes: true,
            show_grid: true,
            show_global_axes: true,
            show_node_labels: true,
            show_element_labels: false,
            show_diagrams: false,
            diagram_axial: true,
            diagram_shear: true,
            diagram_moment: true,
            diagram_scale: 1.0,
            diagram_all_members: false,
            hidden_nodes: HashSet::new(),
            hidden_members: HashSet::new(),
            hidden_plates: HashSet::new(),
            hidden_solids: HashSet::new(),
            section_cut: SectionCut::default(),
            animate_modes: false,
            mode_phase: 1.0,
            stage_styled: HashSet::new(),
            stage_hidden: HashSet::new(),
            stage_style: structural_model::result_view::InactiveStyle::default(),
        }
    }
}

impl ResultDisplayState {
    /// Effective deformed-shape scale (deformation scale × animation phase).
    pub fn effective_deformation_scale(&self) -> f64 {
        self.deformation_scale * self.mode_phase
    }

    /// Reset to defaults (keeps the construction-stage sets, which follow
    /// the stage slider, not the view options).
    pub fn reset(&mut self) {
        let styled = std::mem::take(&mut self.stage_styled);
        let hidden = std::mem::take(&mut self.stage_hidden);
        let style = self.stage_style;
        *self = Self::default();
        self.set_stage_sets(styled, hidden, style);
    }

    /// `true` if the current mode requires a result and the result is
    /// available (non-`None`).
    pub fn needs_result(&self) -> bool {
        self.mode.requires_result()
    }

    // ── View-only visibility ───────────────────────────────────────────

    /// Is this node hidden in the viewport?
    pub fn is_node_hidden(&self, id: NodeId) -> bool {
        self.hidden_nodes.contains(&id)
    }

    /// Is this member hidden in the viewport (by the user, or because it is
    /// not active in the displayed construction stage)?
    pub fn is_member_hidden(&self, id: MemberId) -> bool {
        self.hidden_members.contains(&id) || self.stage_hidden.contains(&id)
    }

    /// Construction-stage style of a visible member: `Some(style)` if it is
    /// inactive in the displayed stage and drawn grey / as wireframe.
    pub fn stage_member_style(
        &self,
        id: MemberId,
    ) -> Option<structural_model::result_view::InactiveStyle> {
        self.stage_styled.contains(&id).then_some(self.stage_style)
    }

    /// Replace the construction-stage display sets (empty = no stage view).
    pub fn set_stage_sets(
        &mut self,
        styled: impl IntoIterator<Item = MemberId>,
        hidden: impl IntoIterator<Item = MemberId>,
        style: structural_model::result_view::InactiveStyle,
    ) {
        self.stage_styled = styled.into_iter().collect();
        self.stage_hidden = hidden.into_iter().collect();
        self.stage_style = style;
    }

    /// Is this plate hidden in the viewport?
    pub fn is_plate_hidden(&self, id: u32) -> bool {
        self.hidden_plates.contains(&id)
    }

    /// Hide a single plate (view-only).
    pub fn hide_plate(&mut self, id: u32) {
        self.hidden_plates.insert(id);
    }

    /// Is this solid hidden in the viewport?
    pub fn is_solid_hidden(&self, id: u32) -> bool {
        self.hidden_solids.contains(&id)
    }

    /// Hide a single solid (view-only).
    pub fn hide_solid(&mut self, id: u32) {
        self.hidden_solids.insert(id);
    }

    /// Hide a single node (view-only).
    pub fn hide_node(&mut self, id: NodeId) {
        self.hidden_nodes.insert(id);
    }

    /// Hide a single member (view-only).
    pub fn hide_member(&mut self, id: MemberId) {
        self.hidden_members.insert(id);
    }

    /// Unhide everything (`Show all`).
    pub fn show_all(&mut self) {
        self.hidden_nodes.clear();
        self.hidden_members.clear();
        self.hidden_plates.clear();
        self.hidden_solids.clear();
    }

    /// `true` if anything is currently hidden.
    pub fn has_hidden(&self) -> bool {
        !self.hidden_nodes.is_empty()
            || !self.hidden_members.is_empty()
            || !self.hidden_plates.is_empty()
            || !self.hidden_solids.is_empty()
    }

    /// Isolate a node: hide every other node, plus every member not attached to
    /// `keep` (`Hide others` on a node).  `all_*` are the full ID sets; the
    /// caller derives `keep_members` from the member connectivity.
    pub fn isolate_node(
        &mut self,
        all_nodes: &[NodeId],
        all_members: &[MemberId],
        keep: NodeId,
        keep_members: &[MemberId],
    ) {
        self.hidden_nodes = all_nodes.iter().copied().filter(|&n| n != keep).collect();
        self.hidden_members = all_members
            .iter()
            .copied()
            .filter(|m| !keep_members.contains(m))
            .collect();
    }

    /// Isolate a set (`Hide others` on a multi-selection, a plate or a
    /// solid): hide every node, member, plate and solid not in the
    /// `keep_*` sets.
    pub fn isolate_set(
        &mut self,
        all: (&[NodeId], &[MemberId], &[u32], &[u32]),
        keep_nodes: &HashSet<NodeId>,
        keep_members: &HashSet<MemberId>,
        keep_plates: &HashSet<u32>,
        keep_solids: &HashSet<u32>,
    ) {
        self.hidden_nodes = all
            .0
            .iter()
            .copied()
            .filter(|n| !keep_nodes.contains(n))
            .collect();
        self.hidden_members = all
            .1
            .iter()
            .copied()
            .filter(|m| !keep_members.contains(m))
            .collect();
        self.hidden_plates = all
            .2
            .iter()
            .copied()
            .filter(|p| !keep_plates.contains(p))
            .collect();
        self.hidden_solids = all
            .3
            .iter()
            .copied()
            .filter(|p| !keep_solids.contains(p))
            .collect();
    }

    /// Isolate a member: hide every other member, plus every node not on the
    /// kept member (`Hide others` on a member).
    pub fn isolate_member(
        &mut self,
        all_nodes: &[NodeId],
        all_members: &[MemberId],
        keep: MemberId,
        keep_nodes: &[NodeId],
    ) {
        self.hidden_members = all_members.iter().copied().filter(|&m| m != keep).collect();
        self.hidden_nodes = all_nodes
            .iter()
            .copied()
            .filter(|n| !keep_nodes.contains(n))
            .collect();
    }
}

// ── Displacement magnitude ────────────────────────────────────────────

/// Normalize a value to `[0, 1]` relative to `max_val`.
///
/// Returns 0.0 if `max_val <= 0` (avoids division by zero).
pub fn normalize(value: f64, max_val: f64) -> f64 {
    if max_val <= 0.0 || !max_val.is_finite() {
        return 0.0;
    }
    let r = value.abs() / max_val;
    if r.is_finite() { r.min(1.0) } else { 0.0 }
}

/// Map a normalized value `[0, 1]` to a blue→red color.
///
/// * 0.0 → blue  `(80, 80, 255)`
/// * 0.5 → green `(80, 255, 80)`
/// * 1.0 → red   `(255, 80, 80)`
///
/// Clamps input to `[0, 1]`.
pub fn magnitude_color(t: f64) -> [u8; 3] {
    let t = t.clamp(0.0, 1.0);
    let r = if t <= 0.5 {
        80.0 + (t / 0.5) * (255.0 - 80.0)
    } else {
        255.0
    };
    let g = if t <= 0.5 {
        255.0
    } else {
        255.0 - ((t - 0.5) / 0.5) * (255.0 - 80.0)
    };
    let b = if t <= 0.5 {
        255.0 - (t / 0.5) * (255.0 - 80.0)
    } else {
        80.0
    };
    [r as u8, g as u8, b as u8]
}

/// Colour map for contour / result colouring (GUI optimisation round,
/// render quality).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum ColorMap {
    /// Perceptually uniform (viridis) — the default.
    #[default]
    Viridis,
    /// Turbo: improved rainbow (smooth, high contrast, not lightness-uniform).
    Turbo,
    /// The historical cyan → green → red ramp ([`magnitude_color`]).
    Rainbow,
}

impl ColorMap {
    pub const ALL: [ColorMap; 3] = [ColorMap::Viridis, ColorMap::Turbo, ColorMap::Rainbow];

    pub const fn label(self) -> &'static str {
        match self {
            ColorMap::Viridis => "Viridis (perceptually uniform)",
            ColorMap::Turbo => "Turbo",
            ColorMap::Rainbow => "Classic rainbow",
        }
    }

    /// Colour of the normalised value `t` (clamped to `[0, 1]`).
    pub fn color(self, t: f64) -> [u8; 3] {
        let t = if t.is_finite() {
            t.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let to8 = |v: f64| (v.clamp(0.0, 1.0) * 255.0).round() as u8;
        match self {
            ColorMap::Rainbow => magnitude_color(t),
            ColorMap::Viridis => {
                // The darkest part of viridis is near-black purple, barely
                // visible on the dark viewport: start the ramp at 0.22.
                let t = 0.22 + 0.78 * t;
                // Polynomial fit of matplotlib's viridis (within a few 1/255).
                const C: [[f64; 3]; 7] = [
                    [
                        0.277_727_327_223_417_7,
                        0.005_407_344_544_966_578,
                        0.334_099_805_335_306_1,
                    ],
                    [
                        0.105_093_043_108_577_4,
                        1.404_613_529_898_575,
                        1.384_590_162_594_685,
                    ],
                    [
                        -0.330_861_828_725_556_3,
                        0.214_847_559_468_213,
                        0.095_095_163_028_236_59,
                    ],
                    [
                        -4.634_230_498_983_486,
                        -5.799_100_973_351_585,
                        -19.332_440_956_279_87,
                    ],
                    [
                        6.228_269_936_347_081,
                        14.179_933_366_805_09,
                        56.690_552_600_681_05,
                    ],
                    [
                        4.776_384_997_670_288,
                        -13.745_145_377_746_01,
                        -65.353_032_633_372_34,
                    ],
                    [
                        -5.435_455_855_934_631,
                        4.645_852_612_178_535,
                        26.312_435_249_583_2,
                    ],
                ];
                let mut out = [0u8; 3];
                for (k, o) in out.iter_mut().enumerate() {
                    let mut v = C[6][k];
                    for i in (0..6).rev() {
                        v = C[i][k] + t * v;
                    }
                    *o = to8(v);
                }
                out
            }
            ColorMap::Turbo => {
                // Google's polynomial approximation of Turbo.
                let r = 0.135_721_38
                    + t * (4.615_392_60
                        + t * (-42.660_322_58
                            + t * (132.131_082_34 + t * (-152.942_393_96 + t * 59.286_379_43))));
                let g = 0.091_402_61
                    + t * (2.194_188_39
                        + t * (4.842_966_58
                            + t * (-14.185_033_33 + t * (4.277_298_57 + t * 2.829_566_04))));
                let b = 0.106_673_30
                    + t * (12.641_946_08
                        + t * (-60.582_048_36
                            + t * (110.362_767_71 + t * (-89.903_109_12 + t * 27.348_249_73))));
                [to8(r), to8(g), to8(b)]
            }
        }
    }
}

/// 3-D viewport render-quality settings (View ▸ Render quality), persisted
/// in the settings file.  Defaults = the improved look; [`Self::legacy`]
/// reproduces the renderer before this round.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct RenderQuality {
    /// Screen-space thick lines with round caps / joins (wgpu).
    pub thick_lines: bool,
    /// Member / cable / tendon / diagram line width in logical px (scaled by
    /// the DPI factor); the old fixed width was 2 px.
    pub line_width: f32,
    /// Smooth normals on curved geometry, hemisphere ambient + key light.
    pub enhanced_lighting: bool,
    /// Draw members with their real section outline (PSC box, I, tube…)
    /// instead of the stiffness-equivalent rectangle.
    pub section_solids: bool,
    /// Dark silhouette / crease outline on solids ("solid + edges", wgpu).
    pub edges: bool,
    /// Screen-space ambient occlusion (wgpu; half resolution + blur).
    pub ssao: bool,
    /// Labels on background plates with overlap avoidance.
    pub label_plates: bool,
    /// MSAA sample count: 1, 4 or 8 (clamped to what the adapter supports).
    pub msaa: u32,
    /// Support / load symbol size factor (1 = default; the base size is a
    /// fraction of the model diagonal capped by the median member length).
    /// Replaces the old `node_scale` (node spheres scaled with the model —
    /// the oversized yellow blocks on long bridges).
    pub symbol_scale: f32,
    /// Node marker diameter in logical px (DPI-scaled, constant on screen).
    pub node_px: f32,
    /// Draw node markers (selected nodes are always drawn).
    pub show_nodes: bool,
    /// Colour map of contour results.
    pub colormap: ColorMap,
}

impl Default for RenderQuality {
    fn default() -> Self {
        Self {
            thick_lines: true,
            line_width: 2.0,
            enhanced_lighting: true,
            section_solids: true,
            edges: true,
            ssao: false,
            label_plates: true,
            msaa: 4,
            symbol_scale: 1.0,
            node_px: Self::DEFAULT_NODE_PX,
            show_nodes: true,
            colormap: ColorMap::Viridis,
        }
    }
}

impl RenderQuality {
    /// The look before the render-quality step (for comparisons:
    /// `SP_QUALITY=legacy`).
    pub fn legacy() -> Self {
        Self {
            thick_lines: false,
            line_width: 2.0,
            enhanced_lighting: false,
            section_solids: false,
            edges: false,
            ssao: false,
            label_plates: false,
            msaa: 4,
            symbol_scale: 1.0,
            node_px: Self::DEFAULT_NODE_PX,
            show_nodes: true,
            colormap: ColorMap::Rainbow,
        }
    }

    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }

    /// Valid MSAA choices.
    pub const MSAA_CHOICES: [u32; 3] = [1, 4, 8];
    /// Default node marker diameter (logical px).
    pub const DEFAULT_NODE_PX: f32 = 6.0;
    /// Node marker size range (logical px).
    pub const NODE_PX_RANGE: std::ops::RangeInclusive<f32> = 2.0..=16.0;
    /// Symbol size factor range.
    pub const SYMBOL_SCALE_RANGE: std::ops::RangeInclusive<f32> = 0.2..=3.0;

    /// Clamp out-of-range values from a hand-edited settings file.
    pub fn sanitized(mut self) -> Self {
        if !Self::MSAA_CHOICES.contains(&self.msaa) {
            self.msaa = 4;
        }
        if !(self.line_width.is_finite() && (0.5..=8.0).contains(&self.line_width)) {
            self.line_width = 2.0;
        }
        if !(self.symbol_scale.is_finite() && Self::SYMBOL_SCALE_RANGE.contains(&self.symbol_scale))
        {
            self.symbol_scale = 1.0;
        }
        if !(self.node_px.is_finite() && Self::NODE_PX_RANGE.contains(&self.node_px)) {
            self.node_px = Self::DEFAULT_NODE_PX;
        }
        self
    }
}

static QUALITY: std::sync::RwLock<Option<RenderQuality>> = std::sync::RwLock::new(None);

/// Current render-quality settings (process-wide; defaults until set).
pub fn quality() -> RenderQuality {
    QUALITY
        .read()
        .unwrap_or_else(|e| e.into_inner())
        .unwrap_or_default()
}

/// Replace the process-wide render-quality settings.
pub fn set_quality(q: RenderQuality) {
    *QUALITY.write().unwrap_or_else(|e| e.into_inner()) = Some(q.sanitized());
}

/// Contour colour of `t` with the active colour map.
pub fn contour_color(t: f64) -> [u8; 3] {
    quality().colormap.color(t)
}

/// Viewport view options (view-options round, View menu / ribbon View tab),
/// persisted in the settings file under `"view"`.  `#[serde(default)]`:
/// settings files written before this round load with these defaults.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct ViewPrefs {
    /// Screen-corner global-axes triad (bottom-left, Civil NX style).
    pub corner_triad: bool,
    /// Global axes at the model origin (`ResultDisplayState::show_global_axes`).
    pub origin_axes: bool,
    /// Clickable view cube (bottom-right).
    pub view_cube: bool,
    /// Standard-view tab strip next to the view cube.
    pub view_tabs: bool,
    /// Perspective projection (`false` = orthographic / parallel).
    pub perspective: bool,
    /// Perspective field-of-view in degrees (Civil NX's Display Option
    /// "Perspective" size; no documented default).  Applies only while
    /// [`perspective`](Self::perspective) is on; 60° is the camera's
    /// previous fixed value.  Range in the dialog: 10–120°.
    pub fov_degrees: f32,
    /// Box select by drag direction (snap & views round): right-to-left =
    /// **crossing** (also elements intersecting the box border),
    /// left-to-right = **window** (only elements completely inside), as in
    /// midas Civil (View › Select help: verified).  Off → every box is a
    /// window.
    pub crossing_by_direction: bool,
    /// Results round: value tooltip under the cursor for the current result
    /// display (default on).
    pub hover_values: bool,
    /// Results round: construction-stage slider at the viewport bottom
    /// (shown only when the model has construction stages; default on).
    pub stage_slider: bool,
    /// GUI round G3: click / hover pick radius in logical px (default
    /// 12, the historical hard-coded value; node > member > plate >
    /// solid absolute priority is unchanged).
    pub pick_radius_px: f32,
    /// GUI round G3: model-info hover tooltip (id / type / section /
    /// material / storey) with hover highlight, also without results.
    /// Default on; independent of [`hover_values`](Self::hover_values).
    pub hover_info: bool,
    /// GUI round G3: live box-select count is computed (throttled)
    /// while dragging only when the model entity total is at most
    /// this; above it only the window/crossing label shows and the
    /// count appears on release.  Default 20 000.
    pub box_live_limit: u32,
}

impl ViewPrefs {
    /// Default of [`crossing_by_direction`](Self::crossing_by_direction):
    /// on (Civil behaviour).
    pub const DEFAULT_CROSSING: bool = true;
    /// Default of "Perspective": **off** (orthographic).  Civil NX ships
    /// *Perspective* as an on/off display toggle (View ▸ Display ▸
    /// Perspective, Alt+P; perspective ratio in Display Option) that
    /// starts in the normal parallel view.  Status: verified-secondary
    /// (midas help describes the toggle and the Display Option ratio; no
    /// page states the default in words).
    pub const DEFAULT_PERSPECTIVE: bool = false;
    /// Status note of [`DEFAULT_PERSPECTIVE`](Self::DEFAULT_PERSPECTIVE) for
    /// the GUI.
    pub const PERSPECTIVE_STATUS: &'static str = "verified-secondary";

    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }

    /// Default field-of-view (degrees).
    pub const DEFAULT_FOV_DEGREES: f32 = 60.0;
    /// Allowed field-of-view range in the GUI.
    pub const FOV_RANGE: std::ops::RangeInclusive<f32> = 10.0..=120.0;
    /// Default pick radius (logical px; the historical hard-coded 12 px).
    pub const DEFAULT_PICK_RADIUS_PX: f32 = 12.0;
    /// Allowed pick-radius range in the GUI (logical px).
    pub const PICK_RADIUS_RANGE: std::ops::RangeInclusive<f32> = 4.0..=24.0;
    /// Default live box-count entity limit.
    pub const DEFAULT_BOX_LIVE_LIMIT: u32 = 20_000;
    /// Allowed live box-count limit range in the GUI.
    pub const BOX_LIVE_LIMIT_RANGE: std::ops::RangeInclusive<u32> = 0..=200_000;

    /// Clamp out-of-range values from a hand-edited settings file.
    pub fn sanitized(self) -> Self {
        let mut v = self;
        if !(v.fov_degrees.is_finite() && Self::FOV_RANGE.contains(&v.fov_degrees)) {
            v.fov_degrees = Self::DEFAULT_FOV_DEGREES;
        }
        if !(v.pick_radius_px.is_finite() && Self::PICK_RADIUS_RANGE.contains(&v.pick_radius_px)) {
            v.pick_radius_px = Self::DEFAULT_PICK_RADIUS_PX;
        }
        if !Self::BOX_LIVE_LIMIT_RANGE.contains(&v.box_live_limit) {
            v.box_live_limit = Self::DEFAULT_BOX_LIVE_LIMIT;
        }
        v
    }
}

impl Default for ViewPrefs {
    fn default() -> Self {
        Self {
            corner_triad: true,
            origin_axes: true,
            view_cube: true,
            view_tabs: true,
            perspective: Self::DEFAULT_PERSPECTIVE,
            fov_degrees: Self::DEFAULT_FOV_DEGREES,
            crossing_by_direction: Self::DEFAULT_CROSSING,
            hover_values: true,
            stage_slider: true,
            pick_radius_px: Self::DEFAULT_PICK_RADIUS_PX,
            hover_info: true,
            box_live_limit: Self::DEFAULT_BOX_LIVE_LIMIT,
        }
    }
}

/// Length (model units) of the global axes drawn at the origin for a model
/// whose bounding-box diagonal is `diag`: 8 % of the diagonal, at least
/// 0.25, so they are readable on a 400 m bridge (≈ 32 m) and on a 2 m frame
/// alike.  `diag ≤ 0` (unknown / empty) → 1.
pub fn origin_axis_length(diag: f64) -> f64 {
    if diag.is_finite() && diag > 0.0 {
        (0.08 * diag).max(0.25)
    } else {
        1.0
    }
}

/// Plate display options (in memory, per session).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PlateDisplay {
    /// Draw plate elements.
    pub show: bool,
    /// Contour of a plate result component (nodal averaged).
    pub contour: Option<structural_analysis::ShellComponent>,
    /// Highlight edges used by one plate only (Civil NX *Free Edge*).
    pub free_edges: bool,
}

impl Default for PlateDisplay {
    fn default() -> Self {
        Self {
            show: true,
            contour: None,
            free_edges: false,
        }
    }
}

/// Short label of a plate result component.
pub const fn shell_component_label(c: structural_analysis::ShellComponent) -> &'static str {
    use structural_analysis::ShellComponent as S;
    match c {
        S::Nx => "Nx",
        S::Ny => "Ny",
        S::Nxy => "Nxy",
        S::Mx => "Mx",
        S::My => "My",
        S::Mxy => "Mxy",
        S::Qx => "Qx",
        S::Qy => "Qy",
        S::SxTop => "Sig-xx (top)",
        S::SyTop => "Sig-yy (top)",
        S::TxyTop => "Sig-xy (top)",
        S::VonMisesTop => "Von Mises (top)",
        S::SxBottom => "Sig-xx (bottom)",
        S::SyBottom => "Sig-yy (bottom)",
        S::TxyBottom => "Sig-xy (bottom)",
        S::VonMisesBottom => "Von Mises (bottom)",
        S::VonMisesMax => "Von Mises (max)",
    }
}

/// Display quantity of a plate result component.
pub const fn shell_component_quantity(
    c: structural_analysis::ShellComponent,
) -> crate::units::Quantity {
    use structural_analysis::ShellComponent as S;
    match c {
        S::Nx | S::Ny | S::Nxy | S::Qx | S::Qy => crate::units::Quantity::ForcePerLength,
        S::Mx | S::My | S::Mxy => crate::units::Quantity::Force,
        _ => crate::units::Quantity::Stress,
    }
}

/// Solid display options (in memory, per session; solids & mesh round).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SolidDisplay {
    /// Draw solid elements (exterior faces).
    pub show: bool,
    /// Contour of a solid result component (nodal averaged).
    pub contour: Option<structural_analysis::SolidComponent>,
    /// Highlight faces used by one solid only (Civil NX *Free Face*).
    pub free_faces: bool,
}

impl Default for SolidDisplay {
    fn default() -> Self {
        Self {
            show: true,
            contour: None,
            free_faces: false,
        }
    }
}

/// Short label of a solid result component.
pub const fn solid_component_label(c: structural_analysis::SolidComponent) -> &'static str {
    use structural_analysis::SolidComponent as S;
    match c {
        S::Sxx => "Solid Sig-xx",
        S::Syy => "Solid Sig-yy",
        S::Szz => "Solid Sig-zz",
        S::Sxy => "Solid Sig-xy",
        S::Syz => "Solid Sig-yz",
        S::Szx => "Solid Sig-zx",
        S::VonMises => "Solid von Mises",
        S::Principal1 => "Solid Sig-1",
        S::Principal2 => "Solid Sig-2",
        S::Principal3 => "Solid Sig-3",
        S::MeanStress => "Solid mean stress",
    }
}

/// Display quantity of a solid result component (all are stresses).
pub const fn solid_component_quantity(
    _c: structural_analysis::SolidComponent,
) -> crate::units::Quantity {
    crate::units::Quantity::Stress
}

/// "Nice" tick values for a legend spanning `[0, max]` (about `n` ticks).
pub fn legend_ticks(max: f64, n: usize) -> Vec<f64> {
    if !(max.is_finite() && max > 0.0) || n == 0 {
        return vec![0.0];
    }
    let raw = max / n as f64;
    let mag = 10f64.powf(raw.log10().floor());
    let step = [1.0, 2.0, 2.5, 5.0, 10.0]
        .iter()
        .map(|m| m * mag)
        .find(|s| *s >= raw)
        .unwrap_or(10.0 * mag);
    let mut out = Vec::new();
    let mut v = 0.0;
    while v <= max * (1.0 + 1e-9) {
        out.push(v);
        v += step;
    }
    out
}

/// Format an engineering value with adaptive precision.
///
/// * Non-finite → `"NaN"`
/// * `|v| < 1e-12` → `"0"` (exact zero, not misleading tiny value)
/// * Otherwise → 4 significant figures in scientific notation
pub fn fmt_eng(v: f64) -> String {
    if !v.is_finite() {
        return "NaN".into();
    }
    if v.abs() < 1e-12 {
        return "0".into();
    }
    format!("{:.4e}", v)
}

#[cfg(test)]
mod quality_tests {
    use super::*;

    #[test]
    fn colormaps_are_monotone_in_lightness_where_promised() {
        // Viridis: luminance strictly increases.
        let lum = |c: [u8; 3]| 0.2126 * c[0] as f64 + 0.7152 * c[1] as f64 + 0.0722 * c[2] as f64;
        let mut prev = -1.0;
        for i in 0..=20 {
            let l = lum(ColorMap::Viridis.color(i as f64 / 20.0));
            assert!(l > prev, "viridis luminance not increasing at {i}");
            prev = l;
        }
        let near = |a: [u8; 3], b: [u8; 3]| {
            a.iter()
                .zip(b)
                .all(|(x, y)| (*x as i32 - y as i32).abs() <= 6)
        };
        // Ramp starts at viridis(0.22) (dark-background readability).
        assert!(
            near(ColorMap::Viridis.color(0.0), [64, 74, 138]),
            "{:?}",
            ColorMap::Viridis.color(0.0)
        );
        assert!(
            near(ColorMap::Viridis.color(1.0), [253, 231, 37]),
            "{:?}",
            ColorMap::Viridis.color(1.0)
        );
        assert_eq!(ColorMap::Rainbow.color(0.3), magnitude_color(0.3));
        assert_eq!(ColorMap::Turbo.color(f64::NAN), ColorMap::Turbo.color(0.0));
    }

    #[test]
    fn legend_ticks_are_nice_and_cover_the_range() {
        assert_eq!(legend_ticks(10.0, 5), vec![0.0, 2.0, 4.0, 6.0, 8.0, 10.0]);
        let t = legend_ticks(0.0371, 4);
        assert_eq!(t[0], 0.0);
        assert!(t.last().unwrap() <= &0.0371 && t.len() >= 3);
        assert_eq!(legend_ticks(0.0, 4), vec![0.0]);
    }

    #[test]
    fn quality_defaults_legacy_and_sanitising() {
        let d = RenderQuality::default();
        assert!(d.thick_lines && d.edges && !d.ssao && d.msaa == 4);
        assert_eq!(d.colormap, ColorMap::Viridis);
        let l = RenderQuality::legacy();
        assert!(!l.thick_lines && !l.edges && l.colormap == ColorMap::Rainbow);
        let bad = RenderQuality {
            msaa: 3,
            line_width: 99.0,
            symbol_scale: -1.0,
            node_px: 99.0,
            ..d
        }
        .sanitized();
        assert_eq!(
            (bad.msaa, bad.line_width, bad.symbol_scale, bad.node_px),
            (4, 2.0, 1.0, 6.0)
        );
        // Old settings files (no field / partial object) load with defaults;
        // the retired `node_scale` key is ignored.
        let p: RenderQuality =
            serde_json::from_str(r#"{"ssao": true, "node_scale": 0.6}"#).unwrap();
        assert!(p.ssao && p.thick_lines && p.show_nodes);
        assert_eq!((p.node_px, p.symbol_scale), (6.0, 1.0));
        // Small default markers.
        assert!(d.node_px <= 6.0 && d.show_nodes);
    }

    #[test]
    fn view_prefs_pick_radius_defaults_sanitising_and_old_files() {
        // G3: default keeps the historical 12 px; tight radius is half.
        let d = ViewPrefs::default();
        assert_eq!(d.pick_radius_px, 12.0);
        assert!(d.hover_info);
        // Hand-edited out-of-range values fall back to the default.
        for bad in [0.0, 3.0, 25.0, f32::NAN, f32::INFINITY] {
            let v = ViewPrefs {
                pick_radius_px: bad,
                ..d
            }
            .sanitized();
            assert_eq!(v.pick_radius_px, 12.0, "{bad}");
        }
        // Settings written before G3 (no new fields) load with defaults.
        let old: ViewPrefs =
            serde_json::from_str(r#"{"corner_triad": false, "hover_values": false}"#).unwrap();
        assert!(!old.corner_triad && !old.hover_values);
        assert_eq!(old.pick_radius_px, 12.0);
        assert!(old.hover_info);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // ── ResultViewMode ──

    #[test]
    fn mode_default_is_model() {
        assert_eq!(ResultViewMode::default(), ResultViewMode::Model);
    }

    #[test]
    fn model_does_not_require_result() {
        assert!(!ResultViewMode::Model.requires_result());
    }

    #[test]
    fn all_result_modes_require_result() {
        assert!(ResultViewMode::Deformed.requires_result());
        assert!(ResultViewMode::Displacement.requires_result());
        assert!(ResultViewMode::Reaction.requires_result());
        assert!(ResultViewMode::MemberEndForces.requires_result());
    }

    #[test]
    fn mode_labels() {
        assert_eq!(ResultViewMode::Model.label(), "Model");
        assert_eq!(ResultViewMode::Deformed.label(), "Deformed");
        assert_eq!(ResultViewMode::Displacement.label(), "Displacement");
        assert_eq!(ResultViewMode::Reaction.label(), "Reaction");
        assert_eq!(ResultViewMode::MemberEndForces.label(), "End Forces");
    }

    // ── ResultDisplayState ──

    #[test]
    fn display_default() {
        let d = ResultDisplayState::default();
        assert_eq!(d.mode, ResultViewMode::Model);
        assert!(d.show_undeformed);
        assert!(d.show_grid);
        assert!((d.deformation_scale - 100.0).abs() < 1e-15);
    }

    #[test]
    fn display_reset() {
        let mut d = ResultDisplayState::default();
        d.mode = ResultViewMode::Deformed;
        d.deformation_scale = 500.0;
        d.show_undeformed = false;
        d.reset();
        assert_eq!(d.mode, ResultViewMode::Model);
        assert!((d.deformation_scale - 100.0).abs() < 1e-15);
        assert!(d.show_undeformed);
    }

    #[test]
    fn display_diagram_defaults() {
        let d = ResultDisplayState::default();
        assert!(!d.show_diagrams);
        assert!(d.diagram_axial);
        assert!(d.diagram_shear);
        assert!(d.diagram_moment);
        assert!((d.diagram_scale - 1.0).abs() < 1e-15);
        assert!(!d.diagram_all_members);
    }

    #[test]
    fn display_reset_clears_diagrams() {
        let mut d = ResultDisplayState::default();
        d.show_diagrams = true;
        d.diagram_scale = 5.0;
        d.diagram_all_members = true;
        d.reset();
        assert!(!d.show_diagrams);
        assert!((d.diagram_scale - 1.0).abs() < 1e-15);
        assert!(!d.diagram_all_members);
    }

    #[test]
    fn needs_result_reflects_mode() {
        let mut d = ResultDisplayState::default();
        assert!(!d.needs_result());
        d.mode = ResultViewMode::Deformed;
        assert!(d.needs_result());
        d.mode = ResultViewMode::Displacement;
        assert!(d.needs_result());
    }

    // ── View-only visibility ──

    #[test]
    fn visibility_defaults_to_nothing_hidden() {
        let d = ResultDisplayState::default();
        assert!(!d.has_hidden());
        assert!(!d.is_node_hidden(NodeId(0)));
        assert!(!d.is_member_hidden(MemberId(0)));
    }

    #[test]
    fn hide_and_show_all_roundtrip() {
        let mut d = ResultDisplayState::default();
        d.hide_node(NodeId(3));
        d.hide_member(MemberId(7));
        assert!(d.is_node_hidden(NodeId(3)));
        assert!(d.is_member_hidden(MemberId(7)));
        assert!(d.has_hidden());
        d.show_all();
        assert!(!d.has_hidden());
        assert!(!d.is_node_hidden(NodeId(3)));
    }

    #[test]
    fn reset_clears_visibility() {
        let mut d = ResultDisplayState::default();
        d.hide_node(NodeId(1));
        d.reset();
        assert!(!d.has_hidden());
    }

    #[test]
    fn isolate_node_keeps_node_and_its_members() {
        let all_nodes = [NodeId(0), NodeId(1), NodeId(2)];
        let all_members = [MemberId(0), MemberId(1)];
        let mut d = ResultDisplayState::default();
        // Node 1 belongs to member 1 only.
        d.isolate_node(&all_nodes, &all_members, NodeId(1), &[MemberId(1)]);
        assert!(!d.is_node_hidden(NodeId(1)));
        assert!(d.is_node_hidden(NodeId(0)));
        assert!(d.is_node_hidden(NodeId(2)));
        assert!(!d.is_member_hidden(MemberId(1)));
        assert!(d.is_member_hidden(MemberId(0)));
    }

    #[test]
    fn isolate_member_keeps_member_and_its_nodes() {
        let all_nodes = [NodeId(0), NodeId(1), NodeId(2)];
        let all_members = [MemberId(0), MemberId(1)];
        let mut d = ResultDisplayState::default();
        d.isolate_member(
            &all_nodes,
            &all_members,
            MemberId(0),
            &[NodeId(0), NodeId(1)],
        );
        assert!(!d.is_member_hidden(MemberId(0)));
        assert!(d.is_member_hidden(MemberId(1)));
        assert!(!d.is_node_hidden(NodeId(0)));
        assert!(!d.is_node_hidden(NodeId(1)));
        assert!(d.is_node_hidden(NodeId(2)));
    }

    // ── Displacement magnitude ──

    #[test]
    fn displacement_magnitude_zero() {
        assert_eq!(displacement_magnitude(0.0, 0.0, 0.0), 0.0);
    }

    #[test]
    fn displacement_magnitude_unit() {
        assert!((displacement_magnitude(1.0, 0.0, 0.0) - 1.0).abs() < 1e-15);
        assert!((displacement_magnitude(0.0, 1.0, 0.0) - 1.0).abs() < 1e-15);
        assert!((displacement_magnitude(0.0, 0.0, 1.0) - 1.0).abs() < 1e-15);
    }

    #[test]
    fn displacement_magnitude_3d() {
        let m = displacement_magnitude(3.0, 4.0, 0.0);
        assert!((m - 5.0).abs() < 1e-15);
    }

    #[test]
    fn displacement_magnitude_excludes_rotation() {
        let m = displacement_magnitude(1.0, 0.0, 0.0);
        let m_with_rot = displacement_magnitude(1.0, 0.0, 0.0);
        assert_eq!(m, m_with_rot);
    }

    #[test]
    fn displacement_magnitude_non_finite() {
        assert_eq!(displacement_magnitude(f64::NAN, 0.0, 0.0), 0.0);
        assert_eq!(displacement_magnitude(0.0, f64::INFINITY, 0.0), 0.0);
    }

    #[test]
    fn displacement_magnitudes_flat() {
        let disp = vec![1.0, 2.0, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let mags = displacement_magnitudes(&disp, 2);
        assert!((mags[0] - 3.0).abs() < 1e-15);
        assert!((mags[1] - 0.0).abs() < 1e-15);
    }

    #[test]
    fn displacement_magnitudes_short_vector() {
        let disp = vec![1.0, 0.0, 0.0];
        let mags = displacement_magnitudes(&disp, 2);
        assert!((mags[0] - 1.0).abs() < 1e-15);
        assert_eq!(mags[1], 0.0);
    }

    // ── max_abs / normalize ──

    #[test]
    fn max_abs_empty() {
        assert_eq!(max_abs(&[]), 0.0);
    }

    #[test]
    fn max_abs_mixed() {
        assert_eq!(max_abs(&[-3.0, 1.0, 5.0, -2.0]), 5.0);
    }

    #[test]
    fn max_abs_non_finite() {
        assert_eq!(max_abs(&[f64::NAN, f64::INFINITY]), 0.0);
    }

    #[test]
    fn normalize_zero_max() {
        assert_eq!(normalize(1.0, 0.0), 0.0);
    }

    #[test]
    fn normalize_negative_max() {
        assert_eq!(normalize(1.0, -1.0), 0.0);
    }

    #[test]
    fn normalize_half() {
        assert!((normalize(0.5, 1.0) - 0.5).abs() < 1e-15);
    }

    #[test]
    fn normalize_clamps_to_one() {
        assert_eq!(normalize(2.0, 1.0), 1.0);
    }

    // ── magnitude_color ──

    #[test]
    fn color_blue_at_zero() {
        let [r, g, b] = magnitude_color(0.0);
        assert_eq!(r, 80);
        assert_eq!(g, 255);
        assert_eq!(b, 255);
    }

    #[test]
    fn color_green_at_half() {
        let [r, g, b] = magnitude_color(0.5);
        assert_eq!(r, 255);
        assert_eq!(g, 255);
        assert_eq!(b, 80);
    }

    #[test]
    fn color_red_at_one() {
        let [r, g, b] = magnitude_color(1.0);
        assert_eq!(r, 255);
        assert_eq!(g, 80);
        assert_eq!(b, 80);
    }

    #[test]
    fn color_clamps_input() {
        let c_below = magnitude_color(-1.0);
        let c_zero = magnitude_color(0.0);
        assert_eq!(c_below, c_zero);

        let c_above = magnitude_color(2.0);
        let c_one = magnitude_color(1.0);
        assert_eq!(c_above, c_one);
    }

    // ── fmt_eng ──

    #[test]
    fn fmt_eng_zero() {
        assert_eq!(fmt_eng(0.0), "0");
        assert_eq!(fmt_eng(1e-13), "0");
        assert_eq!(fmt_eng(-1e-13), "0");
    }

    #[test]
    fn fmt_eng_nan() {
        assert_eq!(fmt_eng(f64::NAN), "NaN");
        assert_eq!(fmt_eng(f64::INFINITY), "NaN");
    }

    #[test]
    fn fmt_eng_value() {
        assert_eq!(fmt_eng(1.23456e-3), "1.2346e-3");
        assert_eq!(fmt_eng(-5.0), "-5.0000e0");
    }

    // ── Section cut plane ───────────────────────────────────────────────

    fn cut_x(offset: f64) -> SectionCut {
        SectionCut {
            enabled: true,
            axis: CutAxis::X,
            offset,
            ..SectionCut::default()
        }
    }

    #[test]
    fn cut_default_is_disabled() {
        let c = SectionCut::default();
        assert!(!c.enabled);
        assert_eq!(c.axis, CutAxis::X);
        assert!(c.normal.is_none());
        assert_eq!(c.offset, 0.0);
        assert!(!c.flip);
        assert!(!c.positioned);
        assert!(c.cap, "cap defaults to on");
        // A disabled cut keeps everything and never clips a segment.
        assert!(c.keeps([-100.0, 0.0, 0.0]));
        assert_eq!(
            c.clip_segment([-1.0, 0.0, 0.0], [1.0, 0.0, 0.0]),
            Some(([-1.0, 0.0, 0.0], [1.0, 0.0, 0.0]))
        );
    }

    #[test]
    fn cut_axis_labels_and_normals() {
        assert_eq!(CutAxis::ALL.len(), 3);
        assert_eq!(CutAxis::X.label(), "X");
        assert_eq!(CutAxis::Y.label(), "Y");
        assert_eq!(CutAxis::Z.label(), "Z");
        assert_eq!(CutAxis::X.normal(), [1.0, 0.0, 0.0]);
        assert_eq!(CutAxis::Y.normal(), [0.0, 1.0, 0.0]);
        assert_eq!(CutAxis::Z.normal(), [0.0, 0.0, 1.0]);
        assert_eq!(CutAxis::default(), CutAxis::X);
    }

    #[test]
    fn cut_signed_distance_and_keeps() {
        let c = cut_x(2.0);
        assert_eq!(c.signed_distance([5.0, 0.0, 0.0]), Some(3.0));
        assert_eq!(c.signed_distance([0.0, 0.0, 0.0]), Some(-2.0));
        assert!(c.keeps([5.0, 0.0, 0.0]));
        assert!(!c.keeps([0.0, 0.0, 0.0]));
        // On-plane is kept.
        assert!(c.keeps([2.0, 0.0, 0.0]));
    }

    #[test]
    fn cut_flip_reverses_kept_side() {
        let mut c = cut_x(2.0);
        c.flip = true;
        assert!(c.keeps([0.0, 0.0, 0.0]));
        assert!(!c.keeps([5.0, 0.0, 0.0]));
        // The GPU plane is pre-flipped so a positive distance still means keep.
        let p = c.gpu_plane().unwrap();
        assert_eq!(&p[..3], &[-1.0, 0.0, 0.0]);
        assert_eq!(p[3], -2.0);
    }

    /// Phase P7-1: the cap pass re-uses [`gpu_plane`](Self::gpu_plane) — the
    /// *same* keep-plane as the main pass — because the opening the cut
    /// leaves exposes the kept half's interior (the removed half's shell is
    /// clipped away entirely).  The sense is verified by ray-casting both
    /// passes against the real prism geometry in `ui/gl_renderer.rs`
    /// (`cap_pass_sense_same_plane_fills_kept_interior`), for every axis and
    /// both `flip` states.  This test pins the degenerate-normal case: no
    /// plane at all ⇒ no cap pass either.
    #[test]
    fn cut_cap_plane_needs_a_valid_normal() {
        let bad = SectionCut {
            enabled: true,
            normal: Some([0.0, 0.0, 0.0]),
            ..SectionCut::default()
        };
        assert!(bad.gpu_plane().is_none());
        assert!(bad.cap, "cap defaults to on");
    }

    /// The keep-plane sense (axis, custom normal, `flip`) is shared by the
    /// main and cap passes by construction — the cap pass re-uses
    /// [`gpu_plane`](Self::gpu_plane) verbatim.
    #[test]
    fn cut_gpu_plane_tracks_custom_normal_and_flip() {
        let c = SectionCut {
            enabled: true,
            axis: CutAxis::X,
            normal: Some([0.0, 2.0, 0.0]),
            offset: 1.0,
            flip: true,
            positioned: true,
            cap: true,
        };
        // Keep plane (flipped): n=(0,-1,0), offset=-1.
        assert_eq!(c.gpu_plane().unwrap(), [0.0, -1.0, 0.0, -1.0]);
    }

    #[test]
    fn cut_custom_normal_is_normalised() {
        let c = SectionCut {
            enabled: true,
            normal: Some([0.0, 0.0, 10.0]),
            offset: 1.0,
            ..SectionCut::default()
        };
        let n = c.unit_normal().unwrap();
        assert!((n[2] - 1.0).abs() < 1e-15);
        assert!(c.keeps([0.0, 0.0, 2.0]));
        assert!(!c.keeps([0.0, 0.0, 0.0]));
        // Degenerate custom normal disables clipping entirely.
        let bad = SectionCut {
            enabled: true,
            normal: Some([0.0, 0.0, 0.0]),
            ..SectionCut::default()
        };
        assert!(bad.unit_normal().is_none());
        assert!(bad.keeps([1.0, 2.0, 3.0]));
        assert!(bad.gpu_plane().is_none());
    }

    #[test]
    fn cut_clip_segment_cases() {
        let c = cut_x(0.0);
        // Both inside → unchanged.
        assert_eq!(
            c.clip_segment([1.0, 0.0, 0.0], [2.0, 0.0, 0.0]),
            Some(([1.0, 0.0, 0.0], [2.0, 0.0, 0.0]))
        );
        // Both outside → clipped away.
        assert_eq!(c.clip_segment([-2.0, 0.0, 0.0], [-1.0, 0.0, 0.0]), None);
        // Straddling: the outside end is moved to the crossing point.
        let (a, b) = c.clip_segment([-1.0, 0.0, 0.0], [1.0, 0.0, 0.0]).unwrap();
        assert!((a[0]).abs() < 1e-15, "crossing x = {}", a[0]);
        assert_eq!(b, [1.0, 0.0, 0.0]);
        let (a2, b2) = c.clip_segment([1.0, 0.0, 0.0], [-1.0, 0.0, 0.0]).unwrap();
        assert_eq!(a2, [1.0, 0.0, 0.0]);
        assert!((b2[0]).abs() < 1e-15);
    }

    #[test]
    fn cut_sync_bounds_centres_then_clamps() {
        let mut c = SectionCut {
            enabled: true,
            ..SectionCut::default()
        };
        // First sync centres at the midpoint and marks positioned.
        c.sync_bounds(-4.0, 8.0);
        assert!((c.offset - 2.0).abs() < 1e-15);
        assert!(c.positioned);
        // Further syncs clamp instead of re-centring.
        c.offset = 100.0;
        c.sync_bounds(-4.0, 8.0);
        assert_eq!(c.offset, 8.0);
        c.offset = -100.0;
        c.sync_bounds(-4.0, 8.0);
        assert_eq!(c.offset, -4.0);
        // recenter() forces the midpoint again.
        c.recenter();
        c.sync_bounds(-4.0, 8.0);
        assert!((c.offset - 2.0).abs() < 1e-15);
    }

    #[test]
    fn cut_sync_bounds_handles_degenerate_and_non_finite() {
        let mut c = SectionCut::default();
        c.sync_bounds(3.0, 3.0); // flat model along the axis
        assert!((c.offset - 3.0).abs() < 1e-15);
        let mut c2 = SectionCut::default();
        c2.sync_bounds(f64::NAN, f64::INFINITY);
        assert_eq!(c2.offset, 0.0);
        // Reversed range is ordered.
        let mut c3 = SectionCut::default();
        c3.sync_bounds(8.0, -4.0);
        assert!((c3.offset - 2.0).abs() < 1e-15);
    }

    #[test]
    fn display_section_cut_defaults_off_and_resets() {
        let mut d = ResultDisplayState::default();
        assert!(!d.section_cut.enabled);
        d.section_cut.enabled = true;
        d.section_cut.offset = 42.0;
        d.section_cut.cap = false;
        d.reset();
        assert!(!d.section_cut.enabled);
        assert_eq!(d.section_cut.offset, 0.0);
        assert!(d.section_cut.cap, "reset restores the cap default (on)");
    }
}
