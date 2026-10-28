//! Layout preset capture / restore (Phase P7-3, C2).
//!
//! The persisted [`LayoutPrefs`](viewport_poc::persistence::LayoutPrefs)
//! (panel widths, dock height, collapsed flags) live in the settings file;
//! this module is the runtime bridge between the panels and that file:
//!
//! * the resizable panels publish their live size here every frame
//!   ([`publish_tree_width`], [`publish_inspector_width`],
//!   [`publish_dock_height`]) and read the restored size back when computing
//!   their default width / height ([`restored_tree_width`] etc.);
//! * the application loop composes the current layout with [`capture`],
//!   compares it against [`last_saved`] and persists it on change / exit.
//!
//! The transport is egui's own data map (`Context::data`), keyed under
//! `"layout/…"`, so no extra state has to be threaded through
//! [`ViewportApp`](crate::ViewportApp).

use viewport_poc::persistence::LayoutPrefs;

/// egui data key marking the one-time initial window fit as done.
const KEY_WINDOW_FITTED: &str = "layout/window_fitted";
/// egui data key holding the layout restored from disk.
const KEY_RESTORED: &str = "layout/restored";
/// egui data key holding the layout last written to disk.
const KEY_LAST_SAVED: &str = "layout/last_saved";
/// egui data keys holding the live panel sizes published each frame.
const KEY_TREE_W: &str = "layout/tree_w";
const KEY_INSPECTOR_W: &str = "layout/inspector_w";
const KEY_DOCK_H: &str = "layout/dock_h";

thread_local! {
    /// Most recent dock height published on this thread.
    ///
    /// [`publish_dock_height`] already stores the value in egui's data map,
    /// which is readable only with a `Context`.  Project save runs on the UI
    /// thread without a `Context`, so the same value is mirrored here.  A
    /// thread-local (rather than a global) keeps the UI thread's value
    /// isolated and makes the value deterministic in per-thread tests.
    static PUBLISHED_DOCK_HEIGHT: std::cell::Cell<Option<f32>> =
        const { std::cell::Cell::new(None) };
}

/// Store the layout restored from disk so the panels can size themselves
/// from it on the first frames.
pub fn install_restored(ctx: &egui::Context, layout: LayoutPrefs) {
    ctx.data_mut(|d| {
        d.insert_persisted(egui::Id::new(KEY_RESTORED), layout);
        // Seed the "last saved" snapshot so an unchanged layout produces no
        // write on startup.
        d.insert_persisted(egui::Id::new(KEY_LAST_SAVED), layout);
    });
}

/// Publish the live width of the left model-tree panel (called every frame).
pub fn publish_tree_width(ctx: &egui::Context, width: f32) {
    ctx.data_mut(|d| d.insert_persisted(egui::Id::new(KEY_TREE_W), width));
}

/// Publish the live width of the right inspector panel (called every frame).
pub fn publish_inspector_width(ctx: &egui::Context, width: f32) {
    ctx.data_mut(|d| d.insert_persisted(egui::Id::new(KEY_INSPECTOR_W), width));
}

/// Publish the live height of the bottom Messages / Results dock.
pub fn publish_dock_height(ctx: &egui::Context, height: f32) {
    ctx.data_mut(|d| d.insert_persisted(egui::Id::new(KEY_DOCK_H), height));
    PUBLISHED_DOCK_HEIGHT.with(|cell| cell.set(Some(height)));
}

/// The dock height most recently published on this thread.
///
/// This is the value project save writes into `app.dock.height`; it is the
/// same number [`publish_dock_height`] hands to the layout preset, available
/// without a `Context`.  `None` before the dock has ever been drawn.
pub fn published_dock_height() -> Option<f32> {
    PUBLISHED_DOCK_HEIGHT.with(std::cell::Cell::get)
}

/// Restored width of the model-tree panel, if one was persisted.
pub fn restored_tree_width(ctx: &egui::Context) -> Option<f32> {
    restored(ctx).and_then(|l| l.tree_width)
}

/// Restored width of the inspector panel, if one was persisted.
pub fn restored_inspector_width(ctx: &egui::Context) -> Option<f32> {
    restored(ctx).and_then(|l| l.inspector_width)
}

/// Restored height of the bottom dock, if one was persisted.
pub fn restored_dock_height(ctx: &egui::Context) -> Option<f32> {
    restored(ctx).and_then(|l| l.dock_height)
}

/// Compose the current layout: the live panel sizes published this frame
/// (falling back to the restored values for a collapsed panel, which
/// publishes nothing), plus the live collapsed flags.
pub fn capture(
    ctx: &egui::Context,
    tree_collapsed: bool,
    inspector_collapsed: bool,
    dock_collapsed: bool,
) -> LayoutPrefs {
    let restored = restored(ctx);
    let published = |key: &str| ctx.data_mut(|d| d.get_persisted::<f32>(egui::Id::new(key)));
    LayoutPrefs {
        tree_width: published(KEY_TREE_W).or_else(|| restored.and_then(|l| l.tree_width)),
        inspector_width: published(KEY_INSPECTOR_W)
            .or_else(|| restored.and_then(|l| l.inspector_width)),
        dock_height: published(KEY_DOCK_H).or_else(|| restored.and_then(|l| l.dock_height)),
        tree_collapsed,
        inspector_collapsed,
        dock_collapsed,
        // The active workspace tab / right-panel mode are *view state* owned by
        // `ViewportApp`; the app loop writes them onto the captured preset (see
        // `main.rs`) before persisting, so they default to "unset" here.
        ..LayoutPrefs::default()
    }
}

/// The layout last written to disk, if any.
pub fn last_saved(ctx: &egui::Context) -> Option<LayoutPrefs> {
    ctx.data_mut(|d| d.get_persisted(egui::Id::new(KEY_LAST_SAVED)))
}

/// Record `layout` as the last one written to disk.
pub fn set_last_saved(ctx: &egui::Context, layout: LayoutPrefs) {
    ctx.data_mut(|d| d.insert_persisted(egui::Id::new(KEY_LAST_SAVED), layout));
}

/// Clamp a desired window size to fit an available monitor area.
///
/// Shrinks only — a size that already fits is returned unchanged — and never
/// goes below `min`, so the minimum usable window always wins even when the
/// available area is smaller than it.
pub fn clamp_window_size(desired: [f32; 2], available: [f32; 2], min: [f32; 2]) -> [f32; 2] {
    [
        desired[0].clamp(min[0], available[0].max(min[0])),
        desired[1].clamp(min[1], available[1].max(min[1])),
    ]
}

/// Fit the window to the monitor it opened on, once, on the first frame the
/// geometry is known.
///
/// eframe clamps the initial size to the *largest* connected monitor (and only
/// because a too-large window can crash on Linux); a size that fits a large
/// screen but not the small high-DPI (or multi-monitor) one the window
/// actually lands on otherwise opens with its status line / inspector
/// off-screen.  This performs a single corrective resize + re-centre, then
/// never runs again, so it can never fight the user's own resizing.
pub fn fit_window_to_monitor(ctx: &egui::Context, min: [f32; 2], margin: f32) {
    if ctx.data_mut(|d| {
        d.get_temp::<bool>(egui::Id::new(KEY_WINDOW_FITTED))
            .unwrap_or(false)
    }) {
        return;
    }
    let (monitor, inner) = ctx.input(|i| (i.viewport().monitor_size, i.viewport().inner_rect));
    let (Some(monitor), Some(inner)) = (monitor, inner) else {
        // Geometry is not known yet this frame; leave the flag unset so the
        // fit is retried once the window reports its monitor and rect.
        return;
    };
    // A maximized window already fills the screen; shrinking it would be wrong.
    if ctx.input(|i| i.viewport().maximized.unwrap_or(false)) {
        ctx.data_mut(|d| d.insert_temp(egui::Id::new(KEY_WINDOW_FITTED), true));
        return;
    }
    let available = [
        (monitor.x - margin).max(min[0]),
        (monitor.y - margin).max(min[1]),
    ];
    let current = [inner.width(), inner.height()];
    let fitted = clamp_window_size(current, available, min);
    if (fitted[0] - current[0]).abs() > 0.5 || (fitted[1] - current[1]).abs() > 0.5 {
        ctx.send_viewport_cmd(egui::ViewportCommand::InnerSize(egui::vec2(
            fitted[0], fitted[1],
        )));
        // Re-centre the *fitted* size on the same monitor, so a shrink never
        // leaves the window hanging off an edge.
        ctx.send_viewport_cmd(egui::ViewportCommand::OuterPosition(egui::pos2(
            ((monitor.x - fitted[0]) / 2.0).max(0.0),
            ((monitor.y - fitted[1]) / 2.0).max(0.0),
        )));
    }
    ctx.data_mut(|d| d.insert_temp(egui::Id::new(KEY_WINDOW_FITTED), true));
}

/// The layout restored from disk, if any.
fn restored(ctx: &egui::Context) -> Option<LayoutPrefs> {
    ctx.data_mut(|d| d.get_persisted(egui::Id::new(KEY_RESTORED)))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The panel geometry must survive a publish → capture round-trip through
    /// egui's data map, and the collapsed flags must flow through untouched.
    #[test]
    fn capture_reflects_published_sizes_and_flags() {
        egui::__run_test_ctx(|ctx| {
            install_restored(ctx, LayoutPrefs::default());
            assert_eq!(
                capture(ctx, false, false, false),
                LayoutPrefs::default(),
                "nothing published yet → capture equals the restored (empty) preset"
            );

            publish_tree_width(ctx, 240.0);
            publish_inspector_width(ctx, 300.0);
            publish_dock_height(ctx, 130.0);
            let captured = capture(ctx, true, true, false);
            assert_eq!(captured.tree_width, Some(240.0));
            assert_eq!(captured.inspector_width, Some(300.0));
            assert_eq!(captured.dock_height, Some(130.0));
            assert!(captured.tree_collapsed);
            assert!(captured.inspector_collapsed);
            assert!(!captured.dock_collapsed);

            set_last_saved(ctx, captured);
            assert_eq!(last_saved(ctx), Some(captured));
        });
    }

    /// A collapsed panel publishes nothing, so `capture` must fall back to
    /// the restored value instead of dropping the size.
    #[test]
    fn capture_falls_back_to_restored_when_panel_hidden() {
        egui::__run_test_ctx(|ctx| {
            let restored_layout = LayoutPrefs {
                tree_width: Some(220.0),
                inspector_width: Some(310.0),
                dock_height: Some(120.0),
                tree_collapsed: false,
                inspector_collapsed: true,
                dock_collapsed: true,
                ..LayoutPrefs::default()
            };
            install_restored(ctx, restored_layout);

            // Only the tree publishes (the inspector / dock are collapsed).
            publish_tree_width(ctx, 260.0);
            let captured = capture(ctx, true, true, true);
            assert_eq!(captured.tree_width, Some(260.0), "live value wins");
            assert_eq!(
                captured.inspector_width,
                Some(310.0),
                "collapsed panel keeps its restored width"
            );
            assert_eq!(captured.dock_height, Some(120.0));
            assert!(captured.tree_collapsed);
        });
    }

    /// The window-fit clamp shrinks only, keeps the fitting axis untouched,
    /// and never goes below the minimum size.
    #[test]
    fn clamp_window_size_shrinks_only_and_respects_the_floor() {
        let min = [700.0, 450.0];
        assert_eq!(
            clamp_window_size([1200.0, 800.0], [1880.0, 1040.0], min),
            [1200.0, 800.0],
            "a size that fits is returned unchanged"
        );
        assert_eq!(
            clamp_window_size([1200.0, 836.0], [1240.0, 680.0], min),
            [1200.0, 680.0],
            "only the overflowing axis is shrunk"
        );
        assert_eq!(
            clamp_window_size([1200.0, 800.0], [600.0, 400.0], min),
            [700.0, 450.0],
            "the minimum size wins when the monitor is smaller"
        );
    }

    /// With no viewport geometry (the headless harness) the fit must simply do
    /// nothing rather than panic.
    #[test]
    fn fit_window_to_monitor_is_a_no_op_without_geometry() {
        egui::__run_test_ctx(|ctx| {
            fit_window_to_monitor(ctx, [700.0, 450.0], 40.0);
        });
    }

    /// The restored sizes must be readable individually — this is what the
    /// panels call to size themselves.
    #[test]
    fn restored_accessors_read_the_installed_preset() {
        egui::__run_test_ctx(|ctx| {
            install_restored(
                ctx,
                LayoutPrefs {
                    tree_width: Some(200.0),
                    inspector_width: None,
                    dock_height: Some(150.0),
                    tree_collapsed: false,
                    inspector_collapsed: false,
                    dock_collapsed: false,
                    ..LayoutPrefs::default()
                },
            );
            assert_eq!(restored_tree_width(ctx), Some(200.0));
            assert_eq!(restored_inspector_width(ctx), None);
            assert_eq!(restored_dock_height(ctx), Some(150.0));
        });
    }
}
