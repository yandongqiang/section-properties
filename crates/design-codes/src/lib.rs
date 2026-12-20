//! # design-codes
//!
//! Code-specific data and checks, separated from the general solvers in
//! `structural-analysis` and from the model in `structural-model`
//! (crate-restructure round, 2026-12).  Nothing here depends on a GUI or on
//! the model; inputs are plain numbers / section values, outputs are plain
//! results that callers map onto their own records.
//!
//! | Module | Content |
//! |---|---|
//! | [`psc_design`] | JTG 3362-2018 PSC member checks (flexure, shear, cracking, principal / service stresses, construction, crack width, deflection) with GUI-editable coefficients |
//! | [`time_dependent`] | JTG 3362 Annex C / CEB-FIP 1990 creep and shrinkage, parameter metadata ([`time_dependent::ParamInfo`]) |
//! | [`prestress`] | JTG 3362 §6.2 tendon losses (friction, anchorage, elastic shortening, relaxation, creep/shrinkage) |
//! | [`jtg_d60`] | JTG D60-2015 moving-load values (lane load, vehicle, impact factor, lane factors) |
//! | [`gb50010`] | GB 50010-2010 (2015 ed.) RC member checks (flexure, axial/eccentric compression and tension, shear, torsion, crack width, deflection stiffness) |
//! | [`materials`] | Bundled material database with verification status |
//! | [`gb50011`] | GB 50011-2010 seismic parameters, grade, global/capacity/detailing checks (partial values) |
//! | [`timber`] | GB 50005-2017 + EN 1995-1-1 timber member checks |
//! | [`connections`] | GB 50017-2017 Ch. 11 + AISC 360 Ch. J connection checks |
//! | [`composite`] | JTG/T D64-01 / GB 50917 style steel–concrete composite bridge girder checks (transformed section, staged stresses, plastic capacity, studs; all coefficients partial) |
//! | [`src_design`] | SRC （型钢混凝土） JGJ 138 style member checks (fibre N–M, shear superposition, axial ratio; all coefficients partial) |
//! | [`plate_rc`] | Plate/shell/wall RC: Wood–Armer design moments, required As, crack width, punching (GB 50010 §6.5 style), wall strip; all coefficients partial |
//! | [`bridge_design`] | Bridge deepening: steel fatigue S–N/Miner, stiffeners & local stability, JTG 3362 style crack width + deck crack, bearing/joint helpers (all coefficients partial) |
//! | [`frame_length`] | Frame column effective-length K from joint stiffness ratios ψ (GB 50010 §6.2.20 style, stability functions) |
//!
//! Every code value carries a default (the code value) and a verification
//! status; the app exposes each one for editing.

pub mod aisc360;
pub mod bridge_design;
pub mod composite;
pub mod connections;
pub mod en1993;
pub mod frame_length;
pub mod gb50010;
pub mod gb50011;
pub mod gb50017;
pub mod isolation;
pub mod jtg_d60;
pub mod materials;
pub mod plate_rc;
pub mod prestress;
pub mod psc_design;
pub mod src_design;
pub mod stage_section;
pub mod steel_member;
pub mod timber;
pub mod time_dependent;
