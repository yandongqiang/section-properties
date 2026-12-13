//! Civil NX *Design › Connection Design*: steel member-end connection
//! checks to GB 50017-2017 Chapter 11 and ANSI/AISC 360 Chapter J
//! basics (legacy-rewrite round 4, 2026-12; legacy-main reference
//! only).
//!
//! [`ConnectionData`] (saved in `LoadsData::connections`) holds the
//! chosen code/method, editable coefficients, design combinations and
//! per-connection layout summaries (member + end + kind + weld/bolt
//! data).  [`run`] extracts end forces (N, V, M) at each connection
//! from every strength combination (max/min sides) and keeps the
//! governing row per connection and check kind.  Seismic connection
//! detailing is deferred explicitly (registry/report note).

use std::collections::HashMap;

use design_codes::connections::{self, ConnForces, ConnKind, ConnLayout};
use serde::{Deserialize, Serialize};

use crate::app_state::AnalysisResult;
use crate::edit_model::EditModel;
use crate::steel_intl_design::member_forces;
use nx_i18n::trf;

macro_rules! coeff_mirror {
    ($name:ident, $coeff:ident, [$($f:ident),* $(,)?]) => {
        #[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
        #[serde(default)]
        pub struct $name { $(pub $f: f64,)* }
        impl Default for $name {
            fn default() -> Self { Self::from(connections::$coeff::default()) }
        }
        impl From<connections::$coeff> for $name {
            fn from(c: connections::$coeff) -> Self { Self { $($f: c.$f,)* } }
        }
        impl $name {
            pub fn to_crate(&self) -> connections::$coeff {
                connections::$coeff { $($f: self.$f,)* }
            }
            pub fn fields_mut(&mut self) -> Vec<(&'static str, &mut f64)> {
                vec![$((stringify!($f), &mut self.$f),)*]
            }
        }
    };
}

coeff_mirror!(
    GbConnCoeffMirror,
    GbConnCoefficients,
    [
        beta_f,
        throat_factor,
        crater_hf,
        max_len_hf,
        min_len_hf,
        min_len_mm,
        bolt_ae_ratio,
        mu,
        slip_factor,
        friction_tension_factor,
        pretension_override_kn,
        hole_factor,
    ]
);

coeff_mirror!(
    AiscConnCoeffMirror,
    AiscConnCoefficients,
    [
        fexx,
        phi,
        omega,
        weld_factor,
        throat_factor,
        bearing_lc_factor,
        bearing_cap_factor,
        fu_override,
    ]
);

/// Connection design code.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConnCode {
    Gb50017,
    Aisc,
}

impl ConnCode {
    pub fn label(self) -> &'static str {
        match self {
            ConnCode::Gb50017 => "GB 50017-2017 Ch. 11",
            ConnCode::Aisc => "ANSI/AISC 360 Ch. J",
        }
    }
}

/// One member-end connection definition.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ConnParam {
    pub member: u32,
    /// 0 = i end, 1 = j end.
    pub end: u8,
    /// ConnKind index (0 fillet, 1 butt, 2 ordinary, 3 friction).
    pub kind: u8,
    /// GB steel grade (Q235…) / AISC Fu source grade name.
    pub steel_grade: String,
    /// GB ordinary grade (4.6…) / HS grade (8.8/10.9) / AISC group.
    pub bolt_grade: String,
    /// AISC threads excluded from shear plane.
    pub threads_excluded: bool,
    pub weld_size: f64,
    pub weld_len_side: f64,
    pub weld_len_front: f64,
    pub butt_t: f64,
    pub butt_len: f64,
    pub bolt_d: f64,
    pub bolt_count: u32,
    pub shear_planes: f64,
    pub bearing_t: f64,
    pub clear_dist: f64,
    pub friction_surfaces: f64,
    pub exclude: bool,
}

impl Default for ConnParam {
    fn default() -> Self {
        let l = ConnLayout::default();
        Self {
            member: 0,
            end: 0,
            kind: 0,
            steel_grade: "Q345".into(),
            bolt_grade: "8.8".into(),
            threads_excluded: false,
            weld_size: l.weld_size,
            weld_len_side: l.weld_len_side,
            weld_len_front: l.weld_len_front,
            butt_t: l.butt_t,
            butt_len: l.butt_len,
            bolt_d: l.bolt_d,
            bolt_count: l.bolt_count,
            shear_planes: l.shear_planes,
            bearing_t: l.bearing_t,
            clear_dist: l.clear_dist,
            friction_surfaces: l.friction_surfaces,
            exclude: false,
        }
    }
}

impl ConnParam {
    pub fn layout(&self) -> ConnLayout {
        ConnLayout {
            kind: ConnKind::from_u8(self.kind),
            weld_size: self.weld_size,
            weld_len_side: self.weld_len_side,
            weld_len_front: self.weld_len_front,
            butt_t: self.butt_t,
            butt_len: self.butt_len,
            bolt_d: self.bolt_d,
            bolt_count: self.bolt_count,
            shear_planes: self.shear_planes,
            bearing_t: self.bearing_t,
            clear_dist: self.clear_dist,
            friction_surfaces: self.friction_surfaces,
        }
    }
    pub fn end_label(&self) -> &'static str {
        if self.end == 1 { "j" } else { "i" }
    }
}

/// Connection design input.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ConnectionData {
    /// 0 = GB 50017 Ch. 11, 1 = AISC 360 Ch. J.
    pub code: u8,
    /// AISC method: 0 = LRFD, 1 = ASD.
    pub method: u8,
    pub gb_coeff: GbConnCoeffMirror,
    pub aisc_coeff: AiscConnCoeffMirror,
    /// Strength combination ids; empty = all combinations.
    pub combos_uls: Vec<u32>,
    pub connections: Vec<ConnParam>,
}

impl ConnectionData {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }
    pub fn conn_code(&self) -> ConnCode {
        if self.code == 1 {
            ConnCode::Aisc
        } else {
            ConnCode::Gb50017
        }
    }
    pub fn validate(&self) -> Result<(), String> {
        for c in &self.connections {
            if c.bolt_count == 0 && c.kind >= 2 {
                return Err(trf!(
                    "member {member} connection: bolt count must be positive",
                    "构件 {member} 连接：螺栓数量必须为正",
                    member = c.member
                ));
            }
        }
        Ok(())
    }
}

// ── Results ──────────────────────────────────────────────────────────────

#[derive(Debug, Clone, PartialEq)]
pub struct ConnRow {
    pub member: u32,
    pub end: u8,
    pub kind: &'static str,
    pub label: &'static str,
    pub clause: &'static str,
    pub ratio: f64,
    pub demand: f64,
    pub capacity: f64,
    pub combo: String,
    pub detail: Vec<(&'static str, f64)>,
}

impl ConnRow {
    pub fn ok(&self) -> bool {
        self.ratio <= 1.0
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct ConnSummary {
    pub member: u32,
    pub end: u8,
    pub kind_label: String,
    pub governing_label: String,
    pub governing_clause: String,
    pub ratio: f64,
    pub combo: String,
    pub warnings: Vec<String>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct ConnResults {
    pub code_label: String,
    pub rows: Vec<ConnRow>,
    pub connections: Vec<ConnSummary>,
    pub warnings: Vec<String>,
    pub n_skipped: usize,
}

impl ConnResults {
    pub fn n_ng(&self) -> usize {
        self.connections.iter().filter(|c| c.ratio > 1.0).count()
    }
    /// Governing ratio per member (max over its connections) for the
    /// viewport colour map.
    pub fn member_ratios(&self) -> HashMap<u32, f64> {
        let mut out: HashMap<u32, f64> = HashMap::new();
        for c in &self.connections {
            let e = out.entry(c.member).or_insert(0.0);
            *e = e.max(c.ratio);
        }
        out
    }
    pub fn report_markdown(&self, _data: &ConnectionData) -> String {
        let mut s = String::new();
        s.push_str(&format!(
            "# Connection design check — {}\n\n",
            self.code_label
        ));
        s.push_str(
            "Connection layouts are user-summarised (weld size/lengths, bolt \
             diameter/count/planes); bolt-group eccentricity and prying \
             beyond the stated interaction formulas are not modelled. \
             Seismic connection detailing is deferred.\n\n",
        );
        s.push_str(&format!(
            "Connections checked: {} · NG: {} · skipped: {}\n\n",
            self.connections.len(),
            self.n_ng(),
            self.n_skipped
        ));
        s.push_str(
            "| Member | End | Type | Governing check | Clause | Ratio | Combination | Result |\n",
        );
        s.push_str("|---|---|---|---|---|---|---|---|\n");
        for c in &self.connections {
            s.push_str(&format!(
                "| {} | {} | {} | {} | {} | {:.3} | {} | {} |\n",
                c.member,
                if c.end == 1 { "j" } else { "i" },
                c.kind_label,
                c.governing_label,
                c.governing_clause,
                c.ratio,
                c.combo,
                if c.ratio <= 1.0 { "OK" } else { "**NG**" }
            ));
        }
        s.push_str("\n## Governing rows per check\n\n");
        s.push_str("| Member | End | Check | Clause | Demand | Capacity | Ratio | Combination |\n");
        s.push_str("|---|---|---|---|---|---|---|---|\n");
        for r in &self.rows {
            s.push_str(&format!(
                "| {} | {} | {} | {} | {:.4} | {:.4} | {:.3} | {} |\n",
                r.member,
                if r.end == 1 { "j" } else { "i" },
                r.label,
                r.clause,
                r.demand,
                r.capacity,
                r.ratio,
                r.combo
            ));
        }
        let mut warns: Vec<&str> = self.warnings.iter().map(|w| w.as_str()).collect();
        for c in &self.connections {
            for w in &c.warnings {
                if !warns.contains(&w.as_str()) {
                    warns.push(w.as_str());
                }
            }
        }
        if !warns.is_empty() {
            s.push_str("\n## Warnings\n\n");
            for w in warns {
                s.push_str(&format!("- {w}\n"));
            }
        }
        s.push_str(
            "\nNotes: butt-weld and bearing strength values are partial \
             (2003-edition table / single source) — re-check against \
             GB 50017-2017 Tables 4.4.5/4.4.6 and Table 11.4.2-1 (μ). \
             End-plate/base-plate design, fatigue and seismic detailing \
             are not modelled in this round.\n",
        );
        s
    }
}

/// Fu (MPa) of the connected steel for AISC bearing, by grade name.
fn steel_fu(name: &str) -> f64 {
    match name {
        "Q235" => 370.0,
        "Q345" => 470.0,
        "Q390" => 490.0,
        "Q420" => 520.0,
        "Q460" => 550.0,
        "A36" => 400.0,
        "A572 Gr.50" | "A992" => 450.0,
        "S235" => 360.0,
        "S355" => 490.0,
        "S460" => 540.0,
        _ => 450.0,
    }
}

/// Run the connection design check.
pub fn run(model: &EditModel, an: &AnalysisResult) -> Result<ConnResults, String> {
    let data = &model.loads().connections;
    data.validate()?;
    let code = data.conn_code();
    let gb_c = data.gb_coeff.to_crate();
    let aisc_c = data.aisc_coeff.to_crate();
    let uls: Vec<_> = an
        .combinations
        .iter()
        .filter(|c| data.combos_uls.is_empty() || data.combos_uls.contains(&c.combination.0))
        .collect();
    if uls.is_empty() {
        return Err(trf!(
            "no design combinations: define load combinations first",
            "没有设计组合：请先定义荷载组合"
        ));
    }
    let mut out = ConnResults {
        code_label: code.label().to_string(),
        ..Default::default()
    };
    if data.connections.is_empty() {
        out.warnings.push(trf!(
            "no connections defined (add member-end connections first)",
            "尚未定义连接（请先添加构件端连接）"
        ));
        return Ok(out);
    }
    for conn in &data.connections {
        if conn.exclude {
            out.n_skipped += 1;
            continue;
        }
        let Some(mi) = model.members().iter().position(|m| m.id.0 == conn.member) else {
            out.n_skipped += 1;
            continue;
        };
        let len_m = model.member_length(model.members()[mi].id).unwrap_or(0.0);
        let layout = conn.layout();
        let mut best: HashMap<&'static str, ConnRow> = HashMap::new();
        let mut warnings: Vec<String> = Vec::new();
        for combo in &uls {
            let sides: Vec<(&structural_analysis::FrameAnalysisResult3D, String)> = match &combo.min
            {
                Some(mn) => vec![
                    (&combo.result, format!("{} (max)", combo.name)),
                    (mn, format!("{} (min)", combo.name)),
                ],
                None => vec![(&combo.result, combo.name.clone())],
            };
            for (r, label) in sides {
                if mi >= r.member_end_forces.len() {
                    continue;
                }
                let forces = member_forces(r, mi, len_m);
                let fc = &forces[if conn.end == 1 { 2 } else { 0 }];
                let cf = ConnForces {
                    n: fc.n,
                    v: (fc.v_major.powi(2) + fc.v_minor.powi(2)).sqrt(),
                    m: fc.m_major,
                };
                let (checks, warns) = match code {
                    ConnCode::Gb50017 => {
                        let steel = connections::gb_conn_steel(&conn.steel_grade)
                            .unwrap_or(&connections::GB_CONN_STEELS[1]);
                        connections::gb_check_connection(
                            &layout,
                            &cf,
                            steel,
                            &conn.bolt_grade,
                            &gb_c,
                        )
                    }
                    ConnCode::Aisc => connections::aisc_check_connection(
                        &layout,
                        &cf,
                        &conn.bolt_grade,
                        conn.threads_excluded,
                        steel_fu(&conn.steel_grade),
                        data.method == 0,
                        &aisc_c,
                    ),
                };
                for w in warns {
                    let w = w.to_string();
                    if !warnings.contains(&w) {
                        warnings.push(w);
                    }
                }
                for c in &checks {
                    let row = ConnRow {
                        member: conn.member,
                        end: conn.end,
                        kind: c.kind,
                        label: c.label,
                        clause: c.clause,
                        ratio: c.ratio,
                        demand: c.demand,
                        capacity: c.capacity,
                        combo: label.clone(),
                        detail: c.detail.clone(),
                    };
                    match best.get(c.kind) {
                        Some(old) if old.ratio >= row.ratio => {}
                        _ => {
                            best.insert(c.kind, row);
                        }
                    }
                }
            }
        }
        let mut rows: Vec<ConnRow> = best.into_values().collect();
        rows.sort_by_key(|r| r.kind);
        let governing = rows
            .iter()
            .max_by(|a, b| a.ratio.total_cmp(&b.ratio))
            .cloned();
        out.connections.push(ConnSummary {
            member: conn.member,
            end: conn.end,
            kind_label: layout.kind.label().to_string(),
            governing_label: governing
                .as_ref()
                .map_or("—".into(), |g| g.label.to_string()),
            governing_clause: governing
                .as_ref()
                .map_or("—".into(), |g| g.clause.to_string()),
            ratio: governing.as_ref().map_or(0.0, |g| g.ratio),
            combo: governing.map_or(String::new(), |g| g.combo),
            warnings,
        });
        out.rows.append(&mut rows);
    }
    Ok(out)
}

/// Add default connections (both ends, fillet weld) for the given
/// members that do not have one yet.  Returns how many were added.
pub fn add_default_connections(data: &mut ConnectionData, members: &[u32]) -> usize {
    let mut added = 0;
    for &member in members {
        for end in [0u8, 1] {
            if !data
                .connections
                .iter()
                .any(|c| c.member == member && c.end == end)
            {
                data.connections.push(ConnParam {
                    member,
                    end,
                    ..Default::default()
                });
                added += 1;
            }
        }
    }
    added
}

#[cfg(test)]
#[path = "connection_design_tests.rs"]
mod tests;
