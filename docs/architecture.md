# Architecture: workspace crates

This document describes the crate layout after the 2026-12 crate-restructure round. The decision was to stay in one repository and split it into several crates.

## Dependency graph

```text
                 nx-i18n  (language switch, string table, trf!)
                    │
                    ▼
            section-properties  (cross-section FEM + civil:: Civil NX section layer)
               │            │
               ▼            ▼
   structural-analysis   design-codes
   (frame / shell /      (JTG 3362 PSC checks, creep, prestress losses,
    dynamics / moving /   JTG D60 moving-load values, material DB)
    stages / cables)        │
               │            │
               └─────┬──────┘
                     ▼
             structural-model  (editable model, wizards, units/UCS,
                     │          .saproject format, analysis assembly)
                     ▼
               viewport-poc  (egui GUI: ribbon, dock, dialogs, viewport,
                              GUI settings file)
```

There are no cycles. `structural-analysis` has a **dev-only** dependency on `design-codes`, used by the JTG D60 values in its P7 moving-load integration test. `design-codes` does not depend on `structural-analysis`, so no cycle exists.

## Crates

| Crate | Responsibility | Depends on | egui |
|---|---|---|---|
| `crates/nx-i18n` | `Lang` / `set_lang` / `is_zh`, the Chinese table keyed by English text (`tr`), and the bilingual `trf!` macro. The egui `Tr` impls sit behind the optional `egui` feature. | none | optional; GUI only |
| `crates/section-properties` | General cross-section analysis: geometric and warping FEM, plastic, cold-formed, fire, and the section library. **`civil`**, new: Civil NX section shapes (DB/User/Value/PSC/tapered), torsion estimates, the *Section* module definitions, and extrusion outlines. | nx-i18n | no |
| `crates/structural-analysis` | Solvers only: 2-D/3-D frame, shell (DKQ/DKT/MITC4/MITC3), modal, response spectrum, buckling, moving-load influence, construction stages, cables, backward analysis kernels. | section-properties | no |
| `crates/design-codes` | Code data and checks: `psc_design`, `time_dependent`, `prestress`, `jtg_d60`, `materials`. Every value has a default and a verification status. | section-properties | no |
| `crates/structural-model` | Model layer: `edit_model` (+ ops, gen_ops, plates, props, loads, boundary), `edit_history`, `units`, `ucs`, `wizards`, `plate`, `properties` (IDs, materials, `SectionProp`, `TaperedGroup`), `persistence` (project format V1–V5), `zup` (Y-up → Z-up conversion), and the analysis assembly (`app_state::Project`, `stage`, `moving`, `dynamics`, `cable`, `backward`, `psc_design`, `prestress_data`, `loads`, `model`, `progress`, `result_stats`). | nx-i18n, section-properties, structural-analysis, design-codes | no |
| `apps/viewport-poc` | The GUI. `main.rs` and `ui/` (egui/eframe/egui_dock/wgpu), plus GUI-free viewport helpers: `camera`, `scene`, `selection`, `display`, `commands`. `persistence` = model `persistence::*` plus GUI settings and layout. | all above | yes |

## Compatibility

* The app re-exports every moved module under its old name (`viewport_poc::edit_model`, `viewport_poc::properties`, `viewport_poc::i18n`, `viewport_poc::trf!`, …), so the GUI code and the app's integration tests are unchanged.
* `properties` in structural-model re-exports `section_properties::civil::shapes::*` and `design_codes::materials::*`, so `properties::SectionShape`, `properties::MATERIAL_DB` and similar paths still work.
* No serde type, field or variant name changed. Project files of every format version load as before.

## Global axes: Z up (format version 5)

* Since format version 5 the global system is **Z up** as in Civil NX: gravity, self weight, loads → masses and cable weight act along −Z (`edit_model::GRAVITY_DIR`, `VERTICAL_AXIS = 2`); wizards build in the X–Y plan; Civil NX β = 0 gives a non-vertical member local z in the vertical plane pointing up (+Z) and a vertical member local z = global X. Structure Type plane options: 3-D (default), X–Z (vertical), Y–Z, X–Y (horizontal).
* Files of format ≤ 4 were **Y up**. `persistence::deserialize_loaded_project` rotates them on open with (x, y, z)_old → (x, −z, y)_new (`zup` + `EditModel::rotate_y_up_to_z_up`): nodes, member / link reference vectors, UCS, node local axes (vector form), support / spring / settlement / mass DOF permutations, general-spring matrices, rigid-link DOF masks, global end offsets, global load directions (GlobalY ↔ GlobalZ with sign), plate pressure, Structure Type plane, RS directions, ULF displacement / reaction components (bound flipped on a sign change) and closure-adjustment forces. `LoadedProject::converted_from_y_up` makes the GUI show a one-line notice and mark the project modified; saving writes version 5.
* `structural-analysis` keeps its solvers frame-agnostic; the only vertical-axis-aware piece, the nonlinear cable, takes `CableNlOptions::vertical_axis` (1 = Y, default for the solver crate; 2 = Z, used by the model layer).
* Evidence: `crates/structural-model/tests/zup_conversion.rs` (fixtures under `tests/fixtures/zup`, written by the last Y-up build with `tests/zup_old_dump.rs`).

## Section-library extras (Part 2)

* **Timoshenko beam** (`structural_analysis::frame3d`): `FrameSection3D::with_shear_areas(asy, asz)`; shear-flexible members are assembled by exact flexibility inversion (the tapered path with constant or linearly varying G·As), members without shear areas are bit-identical Euler-Bernoulli. Mass and geometric stiffness stay EB (no shear / rotary inertia).
* **Shear areas** (`section_properties::civil::shapes`): `shear_area_estimate` (closed-form per shape), `refine_fem` (warping FEM: J, Iw, shear centre from the centroid, FEM shear areas; crate x → local y, crate y → local z). The model stores them per section (`SectionProp.shear`: Auto / Off / User) and applies them when Structure Type *Consider shear deformation* is on (default; files < v5 load off) — `EditModel::member_shear_areas`.
* **Automatic section FEM**: `StructureType::section_fem_auto` (default on, files < v5 off); the GUI runs `refine_fem` on a worker after Section OK / Apply.
* **PSC net / transformed section** (`design_codes::stage_section`): `ElasticComposite` with ducts as holes and steel as `(α − 1)·Ec` components; `PscDesignData::section_basis` 0 gross / 1 net / 2 transformed / 3 JTG 3362 §6.1.5 (prestress and construction-stage actions on net, service actions on transformed; new data default, old data 0). Ultimate checks keep the gross outline.

## Guards

* `scripts/check-no-egui.sh` runs `cargo tree -p <crate> -e normal` for every GUI-free crate. The check fails on egui/eframe/epaint/winit/wgpu/glow.
* `crates/structural-model/tests/no_gui_dependency.rs` checks the same rule from the manifests. It runs as part of `cargo test`.
* The CJK font-glyph test (`apps/viewport-poc/src/ui/fonts.rs`) scans the app sources and the source trees of the GUI-free crates whose strings reach the screen.

## Running the tests

```sh
cargo test -p viewport-poc                                # GUI + integration tests (debug)
cargo test -p structural-model -- --skip backward::       # model layer (debug)
cargo test -p structural-model --release backward::       # backward CS (slow in debug)
cargo test -p design-codes -p nx-i18n
cargo test -p structural-analysis --release
# Y-up → Z-up evidence over every demo (needs old dumps, see zup_conversion.rs):
# NX_ZUP_DIR=<dir> cargo test -p structural-model --release --test zup_conversion -- --include-ignored
cargo test -p section-properties --release
# Evidence (ignored, release): Timoshenko demo deltas / PSC section basis / FEM timing
# cargo test -p structural-model --release --test shear_demo_deltas -- --ignored --nocapture
# cargo test -p structural-model --release --test psc_basis_deltas -- --ignored --nocapture
# cargo run -p section-properties --release --example refine_fem_timing
scripts/check-no-egui.sh
```
