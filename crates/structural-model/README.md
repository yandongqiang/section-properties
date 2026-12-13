# structural-model

The Civil NX model layer. It does not use a GUI.

* `edit_model`: nodes, elements, plates, materials and sections, boundaries, loads, groups. It also covers construction-stage, moving-load and cable data, plus editing and generation operations.
* `edit_history`, `units`, `ucs`, `wizards`: undo, unit system, user coordinate systems, structure wizards.
* `persistence`: the `.saproject` format (versioned JSON). Older versions are migrated on load.
* `app_state::Project` and `stage`, `moving`, `dynamics`, `cable`, `backward`, `psc_design`, `prestress_data`: the analysis assembly. These convert a model into solver input and turn solver output back into result records.

Layering: `nx-i18n`, `section-properties`, `structural-analysis` and `design-codes` feed into `structural-model`, which feeds into `viewport-poc` (the GUI).

This crate must not depend on egui. Two checks enforce this: `scripts/check-no-egui.sh` (which runs `cargo tree`) and `tests/no_gui_dependency.rs`.
