//! MIDAS Civil NX-style application shell.
//!
//! The shell replicates the Civil NX layout: an application (**File**) button
//! plus the main ribbon tabs (View, Structure, Node/Element, Property,
//! Boundary, Load, Analysis, Results, PSC, Pushover, Design, Rating, Query,
//! Tools), the left **Tree Menu** (Menu / Tables / Group / Works), the
//! **Properties** window (the existing inspector), the **Table** and
//! **Message** windows in the bottom dock, and a status bar with unit and
//! coordinate read-outs.
//!
//! Every ribbon command is declared exactly once in [`registry`], tagged with
//! its implementation status:
//!
//! * [`registry::Status::Done`] — wired to an existing [`Command`](super::commands::Command);
//! * [`registry::Status::Partial`] — wired, but narrower than Civil NX (the
//!   note says how);
//! * [`registry::Status::Todo`] — a visible placeholder: dimmed, tooltip
//!   "Not implemented", and clicking it opens the placeholder dialog and logs
//!   a message instead of doing anything.
//!
//! The feature map (`SectionProperties-CivilNX-功能对照表.md`) is generated
//! from the registry: `NX_MAP_OUT=<file> cargo test -p viewport-poc
//! dump_nx_feature_map -- --ignored`.

pub mod about;
pub mod analysis;
pub mod batch;
pub mod bridge;
pub mod bridgedesign;
pub mod building;
pub mod capture;
pub mod checker;
pub mod composite;
pub mod concrete;
pub mod connections;
pub mod general;
pub mod io;
pub mod p10;
pub mod p10b;
pub mod p2;
pub mod p3;
pub mod p4;
pub mod p5;
pub mod p6;
pub mod p7;
pub mod p8;
pub mod p9;
pub mod panes;
pub mod plate;
pub mod registry;
pub mod report;
pub mod results_view;
pub mod ribbon;
pub mod seismic;
pub mod select;
pub mod snapview;
pub mod solid;
pub mod steel;
pub mod steel_intl;
pub mod storey;
pub mod tables;
pub mod timber;
