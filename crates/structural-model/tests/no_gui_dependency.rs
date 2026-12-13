//! Layering guard: the GUI-free crates must not depend on egui / eframe /
//! winit / wgpu.  Reads the manifests (no `cargo` invocation needed), so it
//! also runs offline; `scripts/check-no-egui.sh` checks the full resolved
//! tree with `cargo tree`.

use std::path::Path;

#[test]
fn gui_free_crates_have_no_gui_dependencies() {
    let crates = Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
    for c in [
        "nx-i18n",
        "section-properties",
        "structural-analysis",
        "design-codes",
        "structural-model",
    ] {
        let manifest = std::fs::read_to_string(crates.join(c).join("Cargo.toml")).unwrap();
        // Only [dependencies] count; an optional feature-gated egui (nx-i18n)
        // is allowed as long as it is optional.
        let deps = manifest.split("[dependencies]").nth(1).unwrap_or("");
        let deps = deps.split("\n[").next().unwrap_or("");
        for line in deps.lines() {
            let name = line.split('=').next().unwrap_or("").trim();
            if [
                "egui",
                "eframe",
                "epaint",
                "winit",
                "wgpu",
                "egui_dock",
                "egui_extras",
            ]
            .contains(&name)
            {
                assert!(
                    line.contains("optional = true"),
                    "{c} depends on GUI crate: {line}"
                );
            }
        }
        let deps_path_ok = !deps.contains("viewport-poc");
        assert!(deps_path_ok, "{c} must not depend on the app");
    }
}
