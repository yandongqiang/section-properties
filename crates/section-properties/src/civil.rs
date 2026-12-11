//! Civil NX section layer (moved from the `viewport-poc` app in the
//! crate-restructure round, 2026-12).
//!
//! * [`shapes`] — Civil NX *Section* definitions: DB / User / Value / PSC /
//!   tapered shapes, their crate geometry, torsion estimates and computed
//!   member-axis values.
//! * [`section_def`] — the *Section* work module's standard shapes (mm input)
//!   and their property / warping computation.
//! * [`solid`] — extrusion outline (outer + holes) of a shape for 3-D
//!   rendering of real section solids.
//!
//! Everything here is GUI-free.  User-facing validation messages are
//! bilingual (`nx-i18n` language switch); numbers never depend on it.

pub mod section_def;
pub mod shapes;
pub mod solid;
