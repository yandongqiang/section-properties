//! B1a: **surface (face) springs** — Winkler foundation springs on
//! plates (Civil NX *Surface Spring Supports*) with a real
//! compression-only active-set iteration in the linear static cases.
//!
//! Model: a [`SurfaceSpringDef`] names a set of plates, a subgrade
//! modulus `k_s` (N/m³), a direction and a one-sided kind (default
//! compression-only).  At assembly every (definition, plate, node)
//! expands to one rank-1 normal spring `k_i = k_s·A_i`,
//! `A_i = ∫N_i dA` the shape-function lumped area (same Gauss rule
//! and projected geometry as the shell pressure loads, so uniform
//! settlement `w` gives uniform pressure `p = k_s·w`).  Vertical
//! springs on nodes without local axes go through the point-spring
//! path (`SDz`); every other case is a general spring `k_i·n·nᵀ`,
//! transformed into the node DOF axes when the node has local axes
//! (`R·(k n nᵀ)·Rᵀ = k·(R n)(R n)ᵀ`).
//!
//! Sign convention (pinned): `n` points **from the soil into the
//! structure**; penetration `δ = −n·u`; compression-only is active
//! iff `n·u < 0`; soil pressure `p = −k_s·(n·u)` is compression
//! positive.  `GlobalZ` fixes `n = +Z` (`flip` → `−Z`); `PlateNormal`
//! takes the plate local +z from the node winding (`flip` reverses
//! it), so the soil side never drifts with an unrelated edit — it is
//! exactly the winding the user sees, plus the explicit flip.
//!
//! Iteration (in `app_state::compute_analysis`, merged with the
//! cable tension-only set iteration when both are on): per load
//! case, lifted generated springs keep `slack_factor` of their
//! stiffness (whole-matrix scaling is exact for a rank-1 normal
//! spring), with a hysteresis band on `n·u`, active-set oscillation
//! detection and a per-case report.  Manual point / general springs
//! and elastic links stay linear even when marked one-sided (B2);
//! dynamics / response spectrum / moving load / construction stages
//! / nonlinear paths use the bidirectional springs (stages reject
//! shells anyway) — all labelled partial in the UI and the report.
//! Tangential friction springs are not generated (partial).

use std::collections::{HashMap, HashSet};

use nx_i18n::trf;
use structural_analysis::{ShellElement3D, ShellFormulation};

use crate::boundary::{SpringKind, SurfaceSpringDef, SurfaceSpringDirection};
use crate::edit_model::{EditError, EditModel, NodeId};
use crate::plate::PlateKind;

/// One subgrade-modulus preset tier.  The values are order-of-
/// magnitude tiers from secondary sources / memory — **partial**,
/// not verified against a printed standard; selecting a tier only
/// fills the editable `k_s` of the definition being edited.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KsPreset {
    pub label: &'static str,
    /// Subgrade modulus (N/m³).
    pub ks: f64,
    /// Row quality (material-library style): always `partial` here.
    pub quality: &'static str,
    pub source: &'static str,
}

/// `k_s` preset tiers (partial/secondary — re-check against the
/// printed standard / site investigation before design use).
pub const KS_PRESETS: [KsPreset; 5] = [
    KsPreset {
        label: "Soft soil (partial)",
        ks: 8.0e6,
        quality: "partial",
        source: "secondary sources / memory — re-check against the printed standard",
    },
    KsPreset {
        label: "General soil (partial)",
        ks: 2.0e7,
        quality: "partial",
        source: "secondary sources / memory — re-check against the printed standard",
    },
    KsPreset {
        label: "Stiff / hard soil (partial)",
        ks: 4.0e7,
        quality: "partial",
        source: "secondary sources / memory — re-check against the printed standard",
    },
    KsPreset {
        label: "Dense gravel / weathered rock (partial)",
        ks: 8.0e7,
        quality: "partial",
        source: "secondary sources / memory — re-check against the printed standard",
    },
    KsPreset {
        label: "Rock (partial)",
        ks: 2.0e8,
        quality: "partial",
        source: "secondary sources / memory — re-check against the printed standard",
    },
];

/// Legend key of the soil-pressure cloud (vertical legend, right).
pub const SOIL_PRESSURE_LEGEND_KEY: &str = "soil:pressure";

/// One generated spring of the expansion (per definition / plate /
/// node).  `spring_index` is its index in the solver model's spring
/// list: manual point + general springs are assembled first, then
/// the generated springs in expansion order (an invariant pinned by
/// tests), which is what the iteration scales.
#[derive(Debug, Clone, PartialEq)]
pub struct GeneratedSurfaceSpring {
    pub def_id: u32,
    pub def_name: String,
    pub plate: u32,
    pub node: u32,
    /// Node position in model storage order (= solver node index).
    pub node_index: usize,
    /// Unit normal, soil → structure (global axes).
    pub n: [f64; 3],
    /// Lumped nodal area `A_i` of this plate at this node (m²).
    pub area: f64,
    /// Subgrade modulus of the definition (N/m³).
    pub ks: f64,
    /// Spring stiffness `k_i = k_s·A_i` (N/m).
    pub k: f64,
    pub kind: SpringKind,
    pub spring_index: usize,
}

impl GeneratedSurfaceSpring {
    /// `n·u` of this spring's node in a displacement vector (global
    /// axes, 6 DOF per node in storage order).
    pub fn n_dot_u(&self, displacements: &[f64]) -> f64 {
        let b = self.node_index * 6;
        (0..3)
            .map(|a| self.n[a] * displacements.get(b + a).copied().unwrap_or(0.0))
            .sum()
    }
}

/// One-sided activity with a hysteresis band: an active spring
/// lifts only when `n·u` crosses `+band` (compression-only), a
/// lifted one re-engages only below `−band`; tension-only mirrors.
/// `Linear` is always active.
pub fn spring_active(kind: SpringKind, n_dot_u: f64, was_active: bool, band: f64) -> bool {
    match kind {
        SpringKind::Linear => true,
        SpringKind::CompressionOnly => {
            if was_active {
                n_dot_u <= band
            } else {
                n_dot_u < -band
            }
        }
        SpringKind::TensionOnly => {
            if was_active {
                n_dot_u >= -band
            } else {
                n_dot_u > band
            }
        }
    }
}

/// Soil-pressure row of one (definition, node): aggregated over the
/// definition's plates at that node.  Only generated surface
/// springs are counted (manual springs never enter the soil
/// pressure).  `pressure` is compression positive; a negative value
/// is tension — in a converged compression-only case lifted rows
/// report exactly 0 and `lifted` is set instead.
#[derive(Debug, Clone, PartialEq)]
pub struct SoilPressureRow {
    pub def_id: u32,
    pub def_name: String,
    pub node: u32,
    pub node_index: usize,
    /// Tributary area of the definition at this node (m²).
    pub area: f64,
    /// Soil pressure (Pa, compression +).
    pub pressure: f64,
    /// Normal spring force `p·A` (N; exact for coplanar plates).
    pub force: f64,
    /// At least one generated spring here is lifted (inactive).
    pub lifted: bool,
    /// Every generated spring here is lifted.
    pub fully_lifted: bool,
}

impl SoilPressureRow {
    /// Status token for tables: `contact` / `lifted` / `tension`.
    pub fn status(&self) -> &'static str {
        if self.fully_lifted {
            "lifted"
        } else if self.pressure < 0.0 {
            "tension"
        } else if self.lifted {
            "partially lifted"
        } else {
            "contact"
        }
    }
}

/// Per-case surface-spring outcome (iteration log + soil pressure).
#[derive(Debug, Clone, PartialEq)]
pub struct SurfaceSpringCaseReport {
    pub case: u32,
    pub name: String,
    /// Active-set iterations run (0 = not iterated).
    pub iterations: usize,
    pub converged: bool,
    /// The active set cycled (reported, result flagged).
    pub oscillated: bool,
    /// Nodes with at least one lifted generated spring, sorted.
    pub lifted_nodes: Vec<u32>,
    /// Lifted generated springs (expansion indices).
    pub lifted: Vec<usize>,
    pub pressures: Vec<SoilPressureRow>,
}

/// Surface-spring report of a whole analysis.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SurfaceSpringReport {
    pub cases: Vec<SurfaceSpringCaseReport>,
    /// `(combination id, rows)`; `None` = cleared (envelope / Abs /
    /// SRSS / interval combinations have no concurrent soil
    /// pressure, same rule as plate results).
    pub combo_pressures: Vec<(u32, Option<Vec<SoilPressureRow>>)>,
    /// The one-sided iteration ran (switch on + one-sided defs).
    pub iterated: bool,
    /// One-sided definitions exist but the switch is off.
    pub switch_off: bool,
    /// Manual one-sided springs/links exist (analysed linear, B2).
    pub manual_one_sided: bool,
    /// Generated springs in the expansion (all-lifted check).
    pub total_springs: usize,
}

impl SurfaceSpringReport {
    pub fn is_empty(&self) -> bool {
        self.cases.is_empty() && !self.manual_one_sided
    }

    /// Soil-pressure rows of a case / combination result.
    pub fn pressures_of(
        &self,
        kind: crate::app_state::ActiveResult,
        id: u32,
    ) -> Option<&[SoilPressureRow]> {
        use crate::app_state::ActiveResult as A;
        match kind {
            A::Case => self
                .cases
                .iter()
                .find(|c| c.case == id)
                .map(|c| c.pressures.as_slice()),
            A::Combination => self
                .combo_pressures
                .iter()
                .find(|(c, _)| *c == id)
                .and_then(|(_, r)| r.as_deref()),
            _ => None,
        }
    }

    /// Solver-log / Problems lines `(is_warning, text)`.
    pub fn messages(&self) -> Vec<(bool, String)> {
        let mut out = Vec::new();
        for c in &self.cases {
            if c.iterations > 0 || !c.lifted_nodes.is_empty() || !c.converged {
                out.push((
                    !c.converged,
                    trf!(
                        "Surface springs, case '{}': {} iteration(s), {} lifted node(s){}{}",
                        "面弹簧，工况“{}”：迭代 {} 次，脱开节点 {} 个{}{}",
                        c.name,
                        c.iterations,
                        c.lifted_nodes.len(),
                        if c.lifted_nodes.is_empty() {
                            String::new()
                        } else {
                            format!(
                                " ({})",
                                c.lifted_nodes
                                    .iter()
                                    .take(8)
                                    .map(|n| format!("N{n}"))
                                    .collect::<Vec<_>>()
                                    .join(", ")
                            )
                        },
                        if c.converged {
                            String::new()
                        } else if c.oscillated {
                            trf!(
                                " — NOT converged (active set oscillates; result flagged, check ks / band / load)",
                                "——未收敛（接触集合振荡；结果已标注，请检查 ks/容差带/荷载）"
                            )
                        } else {
                            trf!(
                                " — NOT converged (iteration cap; result flagged)",
                                "——未收敛（达到迭代上限；结果已标注）"
                            )
                        }
                    ),
                ));
            }
        }
        for c in &self.cases {
            if self.total_springs > 0 && c.lifted.len() == self.total_springs {
                out.push((
                    true,
                    trf!(
                        "Surface springs, case '{}': ALL springs lifted — no soil contact; the slack stiffness alone holds the structure, displacements are meaningless (overturning / uplift).",
                        "面弹簧，工况“{}”：全部弹簧脱开——无土体接触；仅靠脱开残余刚度维持，位移无意义（倾覆/上浮）。",
                        c.name
                    ),
                ));
            }
        }
        if self.iterated {
            out.push((
                false,
                trf!(
                    "Compression-only surface springs iterated per load case: combinations superpose the per-case contact states and are not exact (analyse such a combination as one load case). Dynamics / response spectrum / moving load / stages / nonlinear use bidirectional springs (partial).",
                    "仅受压面弹簧逐工况迭代：组合按各工况接触状态叠加、非精确解（如需精确请将组合作为单一工况分析）。动力/反应谱/移动荷载/施工阶段/非线性按双向弹簧计算（partial）。"
                ),
            ));
        }
        if self.switch_off {
            out.push((
                true,
                trf!(
                    "Surface springs are marked compression/tension-only but the iteration switch is OFF — analysed as linear; negative soil pressure is a tension (lift-off) indicator, not a redistributed contact state.",
                    "面弹簧标记为仅受压/仅受拉，但迭代开关已关闭——按线性计算；土压力负值只是拉力（脱开）指示，并非脱开重分布后的接触状态。"
                ),
            ));
        }
        // Tension rows without iteration (linear kind or switch off).
        if !self.iterated {
            let worst = self
                .cases
                .iter()
                .flat_map(|c| c.pressures.iter())
                .map(|r| r.pressure)
                .fold(0.0_f64, f64::min);
            if worst < 0.0 {
                out.push((
                    true,
                    trf!(
                        "Soil pressure is negative (min {:.1} kPa) — tension / lift-off indicator only; enable the compression-only iteration for a redistributed contact state.",
                        "土压力出现负值（最小 {:.1} kPa）——仅为拉力/脱开指示；启用仅受压迭代后才得到脱开重分布的接触状态。",
                        worst / 1e3
                    ),
                ));
            }
        }
        if self.manual_one_sided {
            out.push((
                true,
                trf!(
                    "Manual point/general springs or elastic links marked compression/tension-only are analysed as linear (generic one-sided iteration is B2); only generated surface springs iterate.",
                    "手工点/通用弹簧或弹性连接标记的仅受压/仅受拉仍按线性计算（通用单向迭代为 B2）；只有生成的面弹簧参与迭代。"
                ),
            ));
        }
        out
    }
}

/// Nodal soil-pressure field in node storage order (NaN = no face
/// spring at the node).  A node shared by several definitions shows
/// the area-weighted mean; the table keeps the per-definition rows.
pub fn soil_pressure_field(rows: &[SoilPressureRow], n_nodes: usize) -> Vec<f64> {
    let mut sum = vec![0.0; n_nodes];
    let mut area = vec![0.0; n_nodes];
    for r in rows {
        if r.node_index < n_nodes {
            sum[r.node_index] += r.pressure * r.area;
            area[r.node_index] += r.area;
        }
    }
    (0..n_nodes)
        .map(|i| {
            if area[i] > 0.0 {
                sum[i] / area[i]
            } else {
                f64::NAN
            }
        })
        .collect()
}

/// Automatic legend range of the soil-pressure field: finite
/// min/max with `lo = min(0, lo)` so the zero (lift-off boundary)
/// is always on the scale and a small tension zone is not
/// compressed away.  `None` without finite values.
pub fn soil_pressure_range(values: &[f64]) -> Option<(f64, f64)> {
    let (lo, hi) = values
        .iter()
        .filter(|x| x.is_finite())
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), &x| {
            (a.min(x), b.max(x))
        });
    if !lo.is_finite() {
        return None;
    }
    let lo = lo.min(0.0);
    let hi = if hi > lo { hi } else { lo + 1.0 };
    Some((lo, hi))
}

impl EditModel {
    /// Surface-spring definitions.
    pub fn surface_springs(&self) -> &[SurfaceSpringDef] {
        &self.boundary().surface_springs
    }

    /// Expand the definitions to generated springs (definition /
    /// plate / node order).  A missing plate or degenerate plate
    /// geometry is an explicit error naming the plate — never a
    /// silent skip.
    pub fn surface_spring_expansion(&self) -> Result<Vec<GeneratedSurfaceSpring>, EditError> {
        let b = self.boundary();
        let offset = b.point_springs.len() + b.general_springs.len();
        let mut out = Vec::new();
        for def in &b.surface_springs {
            for &pid in &def.plates {
                let plate = self.plates().plate(pid).ok_or_else(|| {
                    EditError::InvalidOperation(trf!(
                        "surface spring {}: plate {} does not exist",
                        "面弹簧 {}：板单元 {} 不存在",
                        def.id,
                        pid
                    ))
                })?;
                let coords: Vec<[f64; 3]> = plate
                    .nodes
                    .iter()
                    .map(|&n| {
                        self.node(NodeId(n))
                            .map(|q| [q.x, q.y, q.z])
                            .ok_or(EditError::NodeNotFound(NodeId(n)))
                    })
                    .collect::<Result<_, _>>()?;
                let (e, nu, rho) = self.plate_material(plate);
                let form = match plate.kind {
                    PlateKind::Thin => ShellFormulation::Thin,
                    PlateKind::Thick => ShellFormulation::Thick,
                };
                let idx: Vec<usize> = (0..coords.len()).collect();
                let el = if coords.len() == 4 {
                    ShellElement3D::quad(
                        [idx[0], idx[1], idx[2], idx[3]],
                        plate.thickness,
                        e,
                        nu,
                        rho,
                        form,
                    )
                } else if coords.len() == 3 {
                    ShellElement3D::tri([idx[0], idx[1], idx[2]], plate.thickness, e, nu, rho, form)
                } else {
                    return Err(EditError::InvalidOperation(trf!(
                        "surface spring {}: plate {} must have 3 or 4 nodes",
                        "面弹簧 {}：板单元 {} 必须有 3 或 4 个节点",
                        def.id,
                        pid
                    )));
                }
                .map_err(|err| {
                    EditError::InvalidOperation(trf!(
                        "surface spring {}: plate {}: {err}",
                        "面弹簧 {}：板单元 {}：{err}",
                        def.id,
                        pid
                    ))
                })?;
                let areas = el.lumped_areas(&coords).map_err(|err| {
                    EditError::InvalidOperation(trf!(
                        "surface spring {}: plate {}: {err}",
                        "面弹簧 {}：板单元 {}：{err}",
                        def.id,
                        pid
                    ))
                })?;
                let n = match def.direction {
                    SurfaceSpringDirection::GlobalZ => {
                        [0.0, 0.0, if def.flip { -1.0 } else { 1.0 }]
                    }
                    SurfaceSpringDirection::PlateNormal => {
                        let ez = el
                            .geometry(&coords)
                            .map_err(|err| {
                                EditError::InvalidOperation(trf!(
                                    "surface spring {}: plate {}: {err}",
                                    "面弹簧 {}：板单元 {}：{err}",
                                    def.id,
                                    pid
                                ))
                            })?
                            .axes[2];
                        if def.flip {
                            [-ez[0], -ez[1], -ez[2]]
                        } else {
                            ez
                        }
                    }
                };
                for (j, &node) in plate.nodes.iter().enumerate() {
                    let node_index = self
                        .node_index(NodeId(node))
                        .ok_or(EditError::NodeNotFound(NodeId(node)))?;
                    out.push(GeneratedSurfaceSpring {
                        def_id: def.id,
                        def_name: def.name.clone(),
                        plate: pid,
                        node,
                        node_index,
                        n,
                        area: areas[j],
                        ks: def.ks,
                        k: def.ks * areas[j],
                        kind: def.kind,
                        spring_index: offset + out.len(),
                    });
                }
            }
        }
        Ok(out)
    }

    /// Soil-pressure rows of a displacement vector.  `lifted` holds
    /// expansion indices of inactive generated springs (their
    /// pressure contribution is 0); `None` = every spring active
    /// (linear recovery, negative = tension indicator).
    pub fn soil_pressure_rows(
        &self,
        expansion: &[GeneratedSurfaceSpring],
        displacements: &[f64],
        lifted: Option<&HashSet<usize>>,
    ) -> Vec<SoilPressureRow> {
        let mut map: HashMap<(u32, u32), SoilPressureRow> = HashMap::new();
        let mut order: Vec<(u32, u32)> = Vec::new();
        let mut active_count: HashMap<(u32, u32), usize> = HashMap::new();
        for (i, g) in expansion.iter().enumerate() {
            let key = (g.def_id, g.node);
            if !map.contains_key(&key) {
                order.push(key);
                map.insert(
                    key,
                    SoilPressureRow {
                        def_id: g.def_id,
                        def_name: g.def_name.clone(),
                        node: g.node,
                        node_index: g.node_index,
                        area: 0.0,
                        pressure: 0.0,
                        force: 0.0,
                        lifted: false,
                        fully_lifted: false,
                    },
                );
            }
            let is_lifted = lifted.is_some_and(|s| s.contains(&i));
            let row = map.get_mut(&key).unwrap();
            row.area += g.area;
            if is_lifted {
                row.lifted = true;
            } else {
                *active_count.entry(key).or_insert(0) += 1;
                // F = -k_i (n·u); p contribution over the row area.
                row.force += -g.k * g.n_dot_u(displacements);
            }
        }
        order
            .into_iter()
            .map(|key| {
                let mut row = map.remove(&key).unwrap();
                row.fully_lifted = active_count.get(&key).copied().unwrap_or(0) == 0;
                row.pressure = if row.area > 0.0 {
                    row.force / row.area
                } else {
                    0.0
                };
                row
            })
            .collect()
    }
}

#[cfg(test)]
#[path = "surface_spring_tests.rs"]
mod tests;
