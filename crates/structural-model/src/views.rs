//! GUI-free view bookkeeping (snap & views round, 2026-12): the camera
//! state of a view, **Named View** (saved with the project) and the
//! **Previous View** history.
//!
//! Civil NX lists *Previous View* and *Named View* in View › View and
//! *Zoom* with a window option (midas Gen/Civil NX online manual index:
//! "Initial View, Previous View, Redraw, View Point, Pan, Zoom, Rotate,
//! Named View, …") — command names verified-secondary; the exact dialog
//! layout and the history depth are not documented, so the 20-entry limit
//! is a GUI choice (partial).

use serde::{Deserialize, Serialize};

/// Orbit-camera state (the persistent part of the viewport camera).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ViewState {
    pub target: [f64; 3],
    pub azimuth: f64,
    pub elevation: f64,
    pub distance: f64,
    /// Vertical field of view (radians; used in perspective).
    pub fov: f64,
    /// Orthographic (parallel) projection.
    pub ortho: bool,
}

impl ViewState {
    /// Same view within a small tolerance (relative to the distance for
    /// positions, 1e-9 rad for angles).
    pub fn approx_eq(&self, o: &ViewState) -> bool {
        let scale = self.distance.abs().max(o.distance.abs()).max(1e-9);
        let close = |a: f64, b: f64, tol: f64| (a - b).abs() <= tol;
        self.ortho == o.ortho
            && (0..3).all(|k| close(self.target[k], o.target[k], 1e-9 * scale))
            && close(self.distance, o.distance, 1e-9 * scale)
            && close(self.azimuth, o.azimuth, 1e-9)
            && close(self.elevation, o.elevation, 1e-9)
            && close(self.fov, o.fov, 1e-9)
    }

    /// All numbers finite and the distance / FOV positive.
    pub fn is_valid(&self) -> bool {
        self.target.iter().all(|v| v.is_finite())
            && self.azimuth.is_finite()
            && self.elevation.is_finite()
            && self.distance.is_finite()
            && self.distance > 0.0
            && self.fov.is_finite()
            && self.fov > 0.0
            && self.fov < std::f64::consts::PI
    }
}

/// A saved, named view.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NamedView {
    pub name: String,
    pub view: ViewState,
}

/// Why a named-view edit was refused.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum NamedViewError {
    EmptyName,
    Duplicate(String),
    NotFound(String),
    InvalidView,
}

impl NamedViewError {
    pub fn message(&self) -> String {
        match self {
            NamedViewError::EmptyName => nx_i18n::trf!("The name is empty", "名称为空"),
            NamedViewError::Duplicate(n) => {
                nx_i18n::trf!("A view named '{n}' already exists", "已存在名为“{n}”的视图")
            }
            NamedViewError::NotFound(n) => {
                nx_i18n::trf!("No view named '{n}'", "没有名为“{n}”的视图")
            }
            NamedViewError::InvalidView => nx_i18n::trf!("Invalid camera state", "相机状态无效"),
        }
    }
}

/// Per-project view data, stored in the project file under `"views"`
/// (additive: older files load with none, and an empty set is not
/// written, so saving a project without named views is byte-identical to
/// before).
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct ProjectViews {
    pub named: Vec<NamedView>,
    /// View Options for C.S. (results round; not written at defaults).
    #[serde(skip_serializing_if = "crate::result_view::CsViewOptions::is_default")]
    pub cs: crate::result_view::CsViewOptions,
    /// Edited legends per result mode (results round; only non-default
    /// entries are kept, an empty map is not written).
    #[serde(skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub legends: crate::result_view::Legends,
    /// Table-window filter / sort / column preferences per table kind
    /// (tail round G; only non-default entries are kept, an empty map
    /// is not written, so older files load with none).
    #[serde(skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub tables: crate::table_view::TablePrefsMap,
    /// Capture / animation settings (tail round H; not written at
    /// defaults, older files load with defaults).
    #[serde(skip_serializing_if = "crate::capture::CaptureSettings::is_default")]
    pub capture: crate::capture::CaptureSettings,
    /// Mesh-quality thresholds (quick-wins round; edited in the Mesh
    /// Quality dialog, not written at defaults, older files load with
    /// defaults).
    #[serde(skip_serializing_if = "crate::mesh_gen::QualityThresholds::is_default")]
    pub mesh_quality: crate::mesh_gen::QualityThresholds,
    /// Free-mesh / adaptive settings (mesh-deepening round; edited
    /// in the Auto-Mesh / Adaptive dialogs, not written at defaults,
    /// older files load with defaults).
    #[serde(skip_serializing_if = "crate::free_mesh::FreeMeshSettings::is_default")]
    pub free_mesh: crate::free_mesh::FreeMeshSettings,
    /// DXF underlay references (MODELING M4a): path + transform only,
    /// read-only tracing layer, not part of the model / undo stack.
    /// Additive: older files load with none, empty is not written.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub underlays: Vec<crate::dxf_model::UnderlayRef>,
    /// Post-processing visualisation settings (PP1: contour lines,
    /// extrema markers, probe / section sampling; not written at
    /// defaults, older files load with defaults).
    #[serde(skip_serializing_if = "crate::result_view::PostVizSettings::is_default")]
    pub post_viz: crate::result_view::PostVizSettings,
    /// Report / drawing-atlas / rebar-drawing settings (PP3; not
    /// written at defaults, older files load with defaults).
    #[serde(skip_serializing_if = "crate::report::ReportSettings::is_default")]
    pub report: crate::report::ReportSettings,
    /// Dual-model comparison settings (PP4a: reference path + case
    /// mapping + tolerances only — results/diffs never stored; not
    /// written at defaults, older files load with defaults).
    #[serde(skip_serializing_if = "crate::model_compare::CompareSettings::is_default")]
    pub compare: crate::model_compare::CompareSettings,
    /// External-comparison + sanity settings (PP4b: table reading,
    /// external units, floors, sanity thresholds, column-mapping
    /// preset by header name; not written at defaults).
    #[serde(
        skip_serializing_if = "crate::external_compare::ExternalCompareViewSettings::is_default"
    )]
    pub external: crate::external_compare::ExternalCompareViewSettings,
}

impl ProjectViews {
    pub fn is_empty(&self) -> bool {
        self.named.is_empty()
            && self.cs.is_default()
            && self.legends.values().all(|l| l.is_default())
            && self.tables.values().all(|t| t.is_default())
            && self.capture.is_default()
            && self.mesh_quality.is_default()
            && self.free_mesh.is_default()
            && self.underlays.is_empty()
            && self.post_viz.is_default()
            && self.report.is_default()
            && self.compare.is_default()
            && self.external.is_default()
    }

    /// Legend of a result mode (default when never edited).
    pub fn legend(&self, key: &str) -> crate::result_view::LegendSettings {
        self.legends.get(key).copied().unwrap_or_default()
    }

    /// Store a legend; default settings remove the entry so an unedited
    /// project stays byte-identical.
    pub fn set_legend(&mut self, key: &str, l: crate::result_view::LegendSettings) {
        if l.is_default() {
            self.legends.remove(key);
        } else {
            self.legends.insert(key.to_string(), l);
        }
    }

    /// Table preferences of a table kind (default when never edited).
    pub fn table_prefs(&self, key: &str) -> crate::table_view::TablePrefs {
        self.tables.get(key).cloned().unwrap_or_default()
    }

    /// Store table preferences; default preferences remove the entry so
    /// an unedited project stays byte-identical.
    pub fn set_table_prefs(&mut self, key: &str, prefs: crate::table_view::TablePrefs) {
        if prefs.is_default() {
            self.tables.remove(key);
        } else {
            self.tables.insert(key.to_string(), prefs);
        }
    }

    pub fn get(&self, name: &str) -> Option<&NamedView> {
        self.named.iter().find(|v| v.name == name)
    }

    /// Save `view` under `name`; an existing view of that name is replaced
    /// (Civil-style "Modify").  Returns `true` when it replaced one.
    pub fn save(&mut self, name: &str, view: ViewState) -> Result<bool, NamedViewError> {
        let name = name.trim();
        if name.is_empty() {
            return Err(NamedViewError::EmptyName);
        }
        if !view.is_valid() {
            return Err(NamedViewError::InvalidView);
        }
        if let Some(v) = self.named.iter_mut().find(|v| v.name == name) {
            v.view = view;
            return Ok(true);
        }
        self.named.push(NamedView {
            name: name.to_string(),
            view,
        });
        Ok(false)
    }

    pub fn rename(&mut self, old: &str, new: &str) -> Result<(), NamedViewError> {
        let new = new.trim();
        if new.is_empty() {
            return Err(NamedViewError::EmptyName);
        }
        if new != old && self.get(new).is_some() {
            return Err(NamedViewError::Duplicate(new.to_string()));
        }
        let v = self
            .named
            .iter_mut()
            .find(|v| v.name == old)
            .ok_or_else(|| NamedViewError::NotFound(old.to_string()))?;
        v.name = new.to_string();
        Ok(())
    }

    pub fn remove(&mut self, name: &str) -> Result<(), NamedViewError> {
        let before = self.named.len();
        self.named.retain(|v| v.name != name);
        if self.named.len() == before {
            return Err(NamedViewError::NotFound(name.to_string()));
        }
        Ok(())
    }

    /// First free name `"{prefix} 1"`, `"{prefix} 2"`, …
    pub fn next_name(&self, prefix: &str) -> String {
        (1..)
            .map(|k| format!("{prefix} {k}"))
            .find(|n| self.get(n).is_none())
            .unwrap_or_default()
    }

    /// Drop entries with invalid numbers (hand-edited files).
    pub fn sanitized(mut self) -> Self {
        self.named
            .retain(|v| v.view.is_valid() && !v.name.trim().is_empty());
        self.tables = self
            .tables
            .into_iter()
            .map(|(k, v)| (k, v.sanitized()))
            .filter(|(k, v)| !k.trim().is_empty() && !v.is_default())
            .collect();
        self.capture = self.capture.sanitized();
        self.report = self.report.clone().sanitized();
        self.compare = self.compare.clone().sanitised();
        self.external = self.external.clone().sanitised();
        self.mesh_quality = self.mesh_quality.sanitized();
        self.underlays = self
            .underlays
            .into_iter()
            .filter(|u| !u.path.trim().is_empty())
            .map(|u| u.sanitized())
            .collect();
        self
    }
}

/// Previous-View history.
///
/// The viewport reports the camera every frame with
/// [`observe`](Self::observe); while a gesture is in progress (`idle =
/// false`) nothing is recorded.  When the camera comes to rest at a view
/// different from the last settled one, the last settled view is pushed.
/// [`previous`](Self::previous) pops it back.  Bounded (oldest dropped).
#[derive(Debug, Clone)]
pub struct ViewHistory {
    stack: Vec<ViewState>,
    settled: Option<ViewState>,
    limit: usize,
}

impl Default for ViewHistory {
    fn default() -> Self {
        Self::new(Self::DEFAULT_LIMIT)
    }
}

impl ViewHistory {
    /// History depth (GUI choice; Civil NX does not document one).
    pub const DEFAULT_LIMIT: usize = 20;

    pub fn new(limit: usize) -> Self {
        Self {
            stack: Vec::new(),
            settled: None,
            limit: limit.max(1),
        }
    }

    pub fn len(&self) -> usize {
        self.stack.len()
    }

    pub fn is_empty(&self) -> bool {
        self.stack.is_empty()
    }

    /// Forget everything (new / opened project).  The next observed view
    /// becomes the settled one without a push.
    pub fn clear(&mut self) {
        self.stack.clear();
        self.settled = None;
    }

    /// Report the current camera; `idle` = no gesture in progress.
    pub fn observe(&mut self, now: ViewState, idle: bool) {
        if !idle || !now.is_valid() {
            return;
        }
        match self.settled {
            None => self.settled = Some(now),
            Some(s) if s.approx_eq(&now) => {}
            Some(s) => {
                self.stack.push(s);
                if self.stack.len() > self.limit {
                    let extra = self.stack.len() - self.limit;
                    self.stack.drain(..extra);
                }
                self.settled = Some(now);
            }
        }
    }

    /// Pop the previous view (the caller applies it).  The popped view
    /// becomes the settled one, so applying it does not push again.
    pub fn previous(&mut self) -> Option<ViewState> {
        let v = self.stack.pop()?;
        self.settled = Some(v);
        Some(v)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn v(d: f64) -> ViewState {
        ViewState {
            target: [0.0, 0.0, 0.0],
            azimuth: 0.5,
            elevation: 0.3,
            distance: d,
            fov: 1.0,
            ortho: true,
        }
    }

    #[test]
    fn history_records_settled_views_only() {
        let mut h = ViewHistory::new(3);
        h.observe(v(10.0), true);
        assert!(h.is_empty());
        // A gesture through 11, 12 … settles at 13: one push (10).
        h.observe(v(11.0), false);
        h.observe(v(12.0), false);
        h.observe(v(13.0), true);
        assert_eq!(h.len(), 1);
        h.observe(v(13.0), true); // unchanged: nothing
        assert_eq!(h.len(), 1);
        // Previous → 10; applying it does not push.
        assert_eq!(h.previous(), Some(v(10.0)));
        h.observe(v(10.0), true);
        assert!(h.is_empty());
        assert_eq!(h.previous(), None);
        // Bounded at 3 (oldest dropped).
        for d in [20.0, 21.0, 22.0, 23.0, 24.0] {
            h.observe(v(d), true);
        }
        assert_eq!(h.len(), 3);
        assert_eq!(h.previous(), Some(v(23.0)));
        assert_eq!(h.previous(), Some(v(22.0)));
        assert_eq!(h.previous(), Some(v(21.0)));
        assert_eq!(h.previous(), None);
        // Projection change alone is a view change.
        let mut h = ViewHistory::default();
        h.observe(v(5.0), true);
        h.observe(
            ViewState {
                ortho: false,
                ..v(5.0)
            },
            true,
        );
        assert_eq!(h.previous(), Some(v(5.0)));
        h.clear();
        assert!(h.is_empty());
    }

    #[test]
    fn named_views_edit_and_roundtrip() {
        let mut p = ProjectViews::default();
        assert_eq!(p.next_name("View"), "View 1");
        assert_eq!(p.save("View 1", v(10.0)), Ok(false));
        assert_eq!(p.save(" View 1 ", v(12.0)), Ok(true)); // replaced
        assert_eq!(p.get("View 1").unwrap().view, v(12.0));
        assert_eq!(p.next_name("View"), "View 2");
        assert_eq!(p.save("", v(1.0)), Err(NamedViewError::EmptyName));
        assert_eq!(
            p.save(
                "bad",
                ViewState {
                    distance: f64::NAN,
                    ..v(1.0)
                }
            ),
            Err(NamedViewError::InvalidView)
        );
        p.save("Pier 2", v(3.0)).unwrap();
        assert_eq!(
            p.rename("View 1", "Pier 2"),
            Err(NamedViewError::Duplicate("Pier 2".into()))
        );
        p.rename("View 1", "Deck").unwrap();
        assert!(p.get("Deck").is_some() && p.get("View 1").is_none());
        let json = serde_json::to_string(&p).unwrap();
        let back: ProjectViews = serde_json::from_str(&json).unwrap();
        assert_eq!(back, p);
        p.remove("Deck").unwrap();
        assert_eq!(
            p.remove("Deck"),
            Err(NamedViewError::NotFound("Deck".into()))
        );
        assert_eq!(p.named.len(), 1);
    }
}
