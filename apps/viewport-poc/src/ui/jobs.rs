//! Background analysis jobs (GUI optimisation round, item 4).
//!
//! Long computations run on a worker thread so the UI stays responsive:
//!
//! * [`JobKind::Analysis`] — the full solve (static cases, P-Δ, eigen /
//!   buckling / spectrum, moving load, construction stages, nonlinear
//!   cables, combinations) via [`viewport_poc::app_state::compute_analysis`];
//! * [`JobKind::Backward`] — backward construction-stage analysis (re-solving
//!   first when the analysis is stale);
//! * [`JobKind::PscDesign`] — PSC design checks (likewise).
//!
//! ULF and cable-force tuning are fast once an analysis exists; when it is
//! stale their dialogs start an `Analysis` job and replay the request when
//! it finishes (see `p10` / `p10b`).
//!
//! The worker owns a **clone** of the model (and of the current analysis
//! when it is reused), so the project is never touched off the UI thread.
//! **Model editing is locked while a job runs** (yan, 2026-12-10: “编辑改成
//! 运行时锁定”).  Every model-mutating path refuses with
//! [`LOCK_REASON`]: the single commit point [`ViewportApp::commit_edit`],
//! undo / redo, New / Open / Clear / presets, and the command layer
//! ([`Command::edits_model`](super::commands::Command::edits_model)); the
//! tool dialogs, editable tables, inspector edit sections and status-bar
//! unit / UCS switches are drawn disabled with the lock tooltip.  Viewing,
//! selection, camera, table browsing, result browsing, render quality,
//! docking and the UI language stay available.  Unit / UCS switches are
//! locked too: they are saved in the project and recorded in the undo
//! history, i.e. they are model edits.
//!
//! *Cancel* flags the worker (it stops at its next checkpoint) and detaches
//! it immediately — the lock is released at once and nothing is applied, so
//! the model and the previous results stay exactly as they were.  On
//! completion the results are applied first and the lock is released in the
//! same frame.  The revision check that used to discard a result after an
//! edit is kept only as a defensive assertion.  The pattern follows the
//! existing *Refine J* FEM job (`p3::FemJob`).

use std::sync::Arc;
use std::sync::mpsc;
use std::time::Instant;

use viewport_poc::app_state::{AnalysisResult, AnalysisStatus, AppMessage};
use viewport_poc::backward::BackwardOutput;
use viewport_poc::bridge_design::BridgeResults;
use viewport_poc::building_design::BuildingResults;
use viewport_poc::composite_design::CompositeResults;
use viewport_poc::concrete_design::ConcreteResults;
use viewport_poc::connection_design::ConnResults;
use viewport_poc::progress::{self, JobShared};
use viewport_poc::psc_design::PscResults;
use viewport_poc::seismic_design::SeismicResults;
use viewport_poc::steel_design::SteelResults;
use viewport_poc::steel_intl_design::IntlResults;
use viewport_poc::timber_design::TimberResults;
use viewport_poc::trf;

use crate::ViewportApp;

/// Tooltip / message shown on every control locked during a run.
pub const LOCK_REASON: &str = "Computation running — editing is locked (cancel to unlock)";

fn lock_key() -> egui::Id {
    egui::Id::unique("job_edit_lock")
}

/// Publish this frame's lock state (called once per frame after `poll_job`).
pub(crate) fn publish_lock(ctx: &egui::Context, locked: bool) {
    ctx.data_mut(|d| d.insert_temp(lock_key(), locked));
}

/// Whether model editing is locked (as published this frame).
pub(crate) fn is_locked(ctx: &egui::Context) -> bool {
    ctx.data(|d| d.get_temp::<bool>(lock_key()))
        .unwrap_or(false)
}

/// One-line banner telling the user why a panel is greyed out.
pub(crate) fn lock_banner(ui: &mut egui::Ui) {
    ui.label(
        super::theme::small(viewport_poc::i18n::tr(LOCK_REASON)).color(ui.visuals().warn_fg_color),
    );
}

/// Draw `f` disabled (greyed, with the lock tooltip) when `locked`.
pub(crate) fn locked_scope<R>(
    ui: &mut egui::Ui,
    locked: bool,
    f: impl FnOnce(&mut egui::Ui) -> R,
) -> R {
    if !locked {
        return f(ui);
    }
    let r = ui.add_enabled_ui(false, f);
    r.response
        .on_disabled_hover_text(viewport_poc::i18n::tr(LOCK_REASON));
    r.inner
}

/// What a job computes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JobKind {
    Analysis,
    Backward,
    PscDesign,
    SteelDesign,
    ConcreteDesign,
    SteelIntlDesign,
    TimberDesign,
    SeismicDesign,
    CompositeDesign,
    BuildingDesign,
    BridgeDesign,
    ConnectionDesign,
    AnalysisRound,
    /// PP4a: solve the reference model for dual-model comparison
    /// (serial reuse of the single job slot; editing locked).
    ModelCompare,
}

impl JobKind {
    /// English label (translated at display time).
    pub const fn label(self) -> &'static str {
        match self {
            JobKind::Analysis => "Analysis",
            JobKind::Backward => "Backward CS analysis",
            JobKind::PscDesign => "PSC design",
            JobKind::SteelDesign => "Steel design",
            JobKind::ConcreteDesign => "RC design",
            JobKind::SteelIntlDesign => "Steel design (AISC/EC3)",
            JobKind::TimberDesign => "Timber design",
            JobKind::SeismicDesign => "Seismic design",
            JobKind::CompositeDesign => "Composite design",
            JobKind::BuildingDesign => "Building design",
            JobKind::BridgeDesign => "Bridge design",
            JobKind::ConnectionDesign => "Connection design",
            JobKind::AnalysisRound => "Analysis (time history / pushover / harmonic)",
            JobKind::ModelCompare => "Reference model analysis",
        }
    }
}

/// Extra output of a job besides a (possibly) fresh analysis.
enum Output {
    None,
    Backward(Box<BackwardOutput>),
    Psc(Box<PscResults>),
    Steel(Box<SteelResults>),
    Concrete(Box<ConcreteResults>),
    SteelIntl(Box<IntlResults>),
    Timber(Box<TimberResults>),
    Seismic(Box<SeismicResults>),
    Composite(Box<CompositeResults>),
    Building(Box<BuildingResults>),
    Bridge(Box<BridgeResults>),
    Connections(Box<ConnResults>),
    AnalysisRound(Box<viewport_poc::analysis_round::AnalysisRoundOutput>),
    Compare(Box<super::nx::results_view::CompareSession>),
}

type Payload = Result<(Option<Box<AnalysisResult>>, Output), String>;

/// A running job.
pub struct Job {
    pub kind: JobKind,
    /// Model revision the job started from.
    pub revision: u64,
    pub shared: Arc<JobShared>,
    rx: mpsc::Receiver<Payload>,
    pub started: Instant,
}

impl std::fmt::Debug for Job {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Job({:?} @ rev {})", self.kind, self.revision)
    }
}

impl ViewportApp {
    /// Whether a background job is running.
    pub(crate) fn job_running(&self) -> bool {
        self.job.is_some()
    }

    /// Whether model editing is locked (a background job is running).
    pub(crate) fn edit_locked(&self) -> bool {
        self.job_running()
    }

    /// Refuse a model edit while locked: pushes the lock warning (once per
    /// burst — repeated attempts do not flood the Messages dock) and returns
    /// `true` when the caller must not proceed.
    pub(crate) fn refuse_if_locked(&mut self, what: &str) -> bool {
        if !self.edit_locked() {
            return false;
        }
        let text = trf!(
            "{}: {}",
            "{}：{}",
            viewport_poc::i18n::trs(what),
            viewport_poc::i18n::tr(LOCK_REASON)
        );
        if self.messages.last().map(|m| m.text.as_str()) != Some(text.as_str()) {
            self.messages.push(AppMessage::warning(text));
        }
        true
    }

    /// Start `kind` on a worker thread.  Returns `false` (with a message)
    /// when another job is still running or there is no model.
    pub(crate) fn start_job(&mut self, kind: JobKind) -> bool {
        if let Some(j) = &self.job {
            self.messages.push(AppMessage::warning(trf!(
                "{} is still running — wait for it or cancel it first.",
                "{}仍在运行——请等待完成或先取消。",
                viewport_poc::i18n::tr(j.kind.label())
            )));
            return false;
        }
        let Some(model) = self.project.model.clone() else {
            self.messages
                .push(AppMessage::error(viewport_poc::i18n::tr("No model loaded")));
            return false;
        };
        let backend = self.project.solver_backend();
        let reuse = (kind != JobKind::Analysis
            && self.project.analysis_status() == AnalysisStatus::Current)
            .then(|| self.project.analysis.clone())
            .flatten();
        let revision = model.revision();
        let analysis_request = if kind == JobKind::AnalysisRound {
            self.analysis_round.request.take()
        } else {
            None
        };
        let compare_pending = if kind == JobKind::ModelCompare {
            self.results_view.compare_pending.take()
        } else {
            None
        };
        let shared = Arc::new(JobShared::default());
        let (tx, rx) = mpsc::channel();
        let worker = shared.clone();
        std::thread::Builder::new()
            .name(format!("job-{kind:?}"))
            .spawn(move || {
                let payload: Payload = progress::run_job(worker, || {
                    let fresh = match reuse {
                        Some(_) => None,
                        None => Some(Box::new(viewport_poc::app_state::compute_analysis(
                            &model, backend,
                        )?)),
                    };
                    let an: &AnalysisResult = match (&fresh, &reuse) {
                        (Some(a), _) => a,
                        (None, Some(a)) => a,
                        (None, None) => unreachable!(),
                    };
                    let out = match kind {
                        JobKind::Analysis => Output::None,
                        JobKind::Backward => {
                            progress::phase(0.0, 1.0, "Backward CS analysis")?;
                            Output::Backward(Box::new(model.run_backward(&an.cases)?))
                        }
                        JobKind::PscDesign => {
                            progress::phase(0.0, 1.0, "PSC design")?;
                            Output::Psc(Box::new(viewport_poc::psc_design::run(&model, an)?))
                        }
                        JobKind::SteelDesign => {
                            progress::phase(0.0, 1.0, "Steel design")?;
                            Output::Steel(Box::new(viewport_poc::steel_design::run(&model, an)?))
                        }
                        JobKind::ConcreteDesign => {
                            progress::phase(0.0, 1.0, "RC design")?;
                            Output::Concrete(Box::new(viewport_poc::concrete_design::run(
                                &model, an,
                            )?))
                        }
                        JobKind::SteelIntlDesign => {
                            progress::phase(0.0, 1.0, "Steel design (AISC/EC3)")?;
                            Output::SteelIntl(Box::new(viewport_poc::steel_intl_design::run(
                                &model, an,
                            )?))
                        }
                        JobKind::TimberDesign => {
                            progress::phase(0.0, 1.0, "Timber design")?;
                            Output::Timber(Box::new(viewport_poc::timber_design::run(&model, an)?))
                        }
                        JobKind::SeismicDesign => {
                            progress::phase(0.0, 1.0, "Seismic design")?;
                            Output::Seismic(Box::new(viewport_poc::seismic_design::run(
                                &model, an,
                            )?))
                        }
                        JobKind::CompositeDesign => {
                            progress::phase(0.0, 1.0, "Composite design")?;
                            Output::Composite(Box::new(viewport_poc::composite_design::run(
                                &model, an,
                            )?))
                        }
                        JobKind::BuildingDesign => {
                            progress::phase(0.0, 1.0, "Building design")?;
                            Output::Building(Box::new(viewport_poc::building_design::run(
                                &model, an,
                            )?))
                        }
                        JobKind::BridgeDesign => {
                            progress::phase(0.0, 1.0, "Bridge design")?;
                            Output::Bridge(Box::new(viewport_poc::bridge_design::run(&model, an)?))
                        }
                        JobKind::ConnectionDesign => {
                            progress::phase(0.0, 1.0, "Connection design")?;
                            Output::Connections(Box::new(viewport_poc::connection_design::run(
                                &model, an,
                            )?))
                        }
                        JobKind::AnalysisRound => {
                            progress::phase(0.0, 1.0, "Analysis")?;
                            let out = match &analysis_request {
                                Some(super::nx::analysis::AnalysisRequest::TimeHistory(rec)) => {
                                    viewport_poc::analysis_round::run_time_history(
                                        &model,
                                        rec.clone(),
                                    )?
                                }
                                Some(super::nx::analysis::AnalysisRequest::Harmonic) => {
                                    viewport_poc::analysis_round::run_harmonic(&model)?
                                }
                                Some(super::nx::analysis::AnalysisRequest::Pushover) => {
                                    viewport_poc::analysis_round::run_pushover(&model)?
                                }
                                Some(super::nx::analysis::AnalysisRequest::Optimize) => {
                                    viewport_poc::analysis_round::AnalysisRoundOutput::Optimize {
                                        proposal: Box::new(
                                            viewport_poc::section_optimize::optimize_sections(
                                                &model,
                                                &model.loads().optimize.clone(),
                                            )?,
                                        ),
                                    }
                                }
                                Some(super::nx::analysis::AnalysisRequest::Nonlinear) => {
                                    viewport_poc::analysis_round::AnalysisRoundOutput::Nonlinear {
                                        output: Box::new(viewport_poc::nonlinear::run_nonlinear(
                                            &model,
                                        )?),
                                    }
                                }
                                None => return Err("no analysis request".to_string()),
                            };
                            Output::AnalysisRound(Box::new(out))
                        }
                        JobKind::ModelCompare => {
                            progress::phase(0.0, 1.0, "Reference model analysis")?;
                            let Some((path, ref_model)) = compare_pending else {
                                return Err("no reference model".to_string());
                            };
                            let ref_analysis =
                                viewport_poc::app_state::compute_analysis(&ref_model, backend)?;
                            Output::Compare(Box::new(super::nx::results_view::CompareSession {
                                path,
                                model: ref_model,
                                analysis: ref_analysis,
                            }))
                        }
                    };
                    progress::step(1.0, "done")?;
                    Ok((fresh, out))
                });
                // The receiver may be gone (cancelled / app closed): ignore.
                let _ = tx.send(payload);
            })
            .expect("spawn job thread");
        self.job = Some(Job {
            kind,
            revision,
            shared,
            rx,
            started: Instant::now(),
        });
        self.messages.push(AppMessage::info(trf!(
            "{} started in the background.",
            "{}已在后台开始。",
            viewport_poc::i18n::tr(kind.label())
        )));
        true
    }

    /// Cancel the running job: the worker is flagged and detached, nothing
    /// is applied (the model and existing results are unchanged).
    pub(crate) fn cancel_job(&mut self) {
        if let Some(j) = self.job.take() {
            j.shared.cancel();
            self.job_followup = None;
            self.messages.push(AppMessage::warning(trf!(
                "{} cancelled — model and results unchanged.",
                "{}已取消——模型和结果保持不变。",
                viewport_poc::i18n::tr(j.kind.label())
            )));
        }
    }

    /// Collect a finished job (called once per frame).
    pub(crate) fn poll_job(&mut self, ctx: &egui::Context) {
        let Some(job) = self.job.as_ref() else { return };
        let payload = match job.rx.try_recv() {
            Err(mpsc::TryRecvError::Empty) => {
                ctx.request_repaint_after(std::time::Duration::from_millis(100));
                return;
            }
            Err(mpsc::TryRecvError::Disconnected) => Err("worker stopped unexpectedly".to_string()),
            Ok(p) => p,
        };
        let job = self.job.take().unwrap();
        let label = viewport_poc::i18n::tr(job.kind.label()).to_string();
        let secs = job.started.elapsed().as_secs_f64();
        eprintln!(
            "[viewport-poc] job {:?} ended after {secs:.1} s: {}",
            job.kind,
            match &payload {
                Ok(_) => "ok".to_string(),
                Err(e) => format!("error: {e}"),
            }
        );
        let current = self.project.model.as_ref().map(|m| m.revision());
        match payload {
            Err(e) if e == progress::CANCELLED => {}
            Err(e) => {
                self.job_followup = None;
                if job.kind == JobKind::Analysis {
                    self.project.mark_solve_failed(e.clone());
                }
                self.messages.push(AppMessage::error(trf!(
                    "{label} failed: {e}",
                    "{label}失败：{e}"
                )));
                self.job_error = Some((job.kind, e));
            }
            // Defensive only: editing is locked during a run, so the
            // revision cannot change.  Never install a mismatching result.
            Ok(_) if current != Some(job.revision) => {
                debug_assert!(false, "model revision changed while editing was locked");
                self.job_followup = None;
                self.messages.push(AppMessage::warning(trf!(
                    "{label}: the model was edited while it ran — result discarded; run it again.",
                    "{label}：运行期间模型已被修改——结果已丢弃，请重新运行。"
                )));
            }
            Ok((fresh, out)) => {
                if let Some(a) = fresh {
                    self.project.install_analysis(*a);
                    self.report_analysis_messages();
                }
                self.job_error = None;
                match out {
                    Output::None => {}
                    Output::Backward(o) => {
                        self.apply_backward_output(*o);
                        self.p10b.error = None;
                        self.open_table(super::nx::panes::TableKind::BackwardCable);
                    }
                    Output::Psc(r) => {
                        let n = r.n_ng();
                        self.p9.results = Some((job.revision, *r));
                        self.p9.show_map = true;
                        self.messages.push(AppMessage::info(trf!(
                            "PSC design done: {n} NG row(s)",
                            "PSC设计完成：{n} 行不满足 (NG)"
                        )));
                        self.open_table(super::nx::panes::TableKind::PscFlexure);
                    }
                    Output::Steel(r) => {
                        let n = r.n_ng();
                        self.steel.results = Some((job.revision, *r));
                        self.steel.show_map = true;
                        self.messages.push(AppMessage::info(trf!(
                            "Steel design done: {n} NG member(s)",
                            "钢结构设计完成：{n} 个构件 NG"
                        )));
                        self.open_table(super::nx::panes::TableKind::SteelResult);
                    }
                    Output::Concrete(r) => {
                        let n = r.n_ng();
                        self.concrete.results = Some((job.revision, *r));
                        self.concrete.show_map = true;
                        self.messages.push(AppMessage::info(trf!(
                            "RC design done: {n} NG member(s)",
                            "混凝土设计完成：{n} 个构件 NG"
                        )));
                        self.open_table(super::nx::panes::TableKind::ConcreteResult);
                    }
                    Output::SteelIntl(r) => {
                        let n = r.n_ng();
                        self.steel_intl.results = Some((job.revision, *r));
                        self.steel_intl.show_map = true;
                        self.messages.push(AppMessage::info(trf!(
                            "Steel design (AISC/EC3) done: {n} NG member(s)",
                            "钢结构设计（AISC/EC3）完成：{n} 个构件 NG"
                        )));
                        self.open_table(super::nx::panes::TableKind::SteelIntlResult);
                    }
                    Output::Timber(r) => {
                        let n = r.n_ng();
                        self.timber.results = Some((job.revision, *r));
                        self.timber.show_map = true;
                        self.messages.push(AppMessage::info(trf!(
                            "Timber design done: {n} NG member(s)",
                            "木结构设计完成：{n} 个构件 NG"
                        )));
                        self.open_table(super::nx::panes::TableKind::TimberResult);
                    }
                    Output::Seismic(r) => {
                        let n = r.n_ng();
                        self.seismic.results = Some((job.revision, *r));
                        self.seismic.show_map = true;
                        self.messages.push(AppMessage::info(trf!(
                            "Seismic design done: {n} NG check(s)",
                            "抗震设计完成：{n} 项 NG"
                        )));
                        self.open_table(super::nx::panes::TableKind::SeismicResult);
                    }
                    Output::Composite(r) => {
                        let n = r.n_ng();
                        self.composite.results = Some((job.revision, *r));
                        self.composite.show_map = true;
                        self.messages.push(AppMessage::info(trf!(
                            "Composite design done: {n} NG member(s)",
                            "组合结构设计完成：{n} 个构件 NG"
                        )));
                        self.open_table(super::nx::panes::TableKind::CompositeResult);
                    }
                    Output::Building(r) => {
                        let n = r.n_ng();
                        self.building.results = Some((job.revision, *r));
                        self.building.show_map = true;
                        self.messages.push(AppMessage::info(trf!(
                            "Building design done: {n} NG item(s)",
                            "建筑设计完成：{n} 项 NG"
                        )));
                        self.open_table(super::nx::panes::TableKind::SrcResult);
                    }
                    Output::Bridge(r) => {
                        let n = r.n_ng();
                        self.bridge_design.results = Some((job.revision, *r));
                        self.bridge_design.show_map = true;
                        self.messages.push(AppMessage::info(trf!(
                            "Bridge design done: {n} NG item(s)",
                            "桥梁设计完成：{n} 项 NG"
                        )));
                        self.open_table(super::nx::panes::TableKind::BridgeResult);
                    }
                    Output::AnalysisRound(o) => {
                        self.messages.push(AppMessage::info(o.summary()));
                        self.analysis_round.output = Some((job.revision, *o));
                    }
                    Output::Connections(r) => {
                        let n = r.n_ng();
                        self.connections.results = Some((job.revision, *r));
                        self.connections.show_map = true;
                        self.messages.push(AppMessage::info(trf!(
                            "Connection design done: {n} NG connection(s)",
                            "连接设计完成：{n} 个连接 NG"
                        )));
                        self.open_table(super::nx::panes::TableKind::ConnectionResult);
                    }
                    Output::Compare(session) => {
                        self.messages.push(AppMessage::info(trf!(
                            "Reference model solved: {}",
                            "参考模型已求解：{}",
                            session.path.display()
                        )));
                        self.results_view.compare = Some(*session);
                        self.results_view.compare_session_gen =
                            self.results_view.compare_session_gen.wrapping_add(1);
                        self.results_view.compare_cur = None;
                        self.results_view.compare_ref = None;
                        self.results_view.compare_dialog = true;
                        self.refresh_compare();
                    }
                }
                self.messages
                    .push(AppMessage::info(if job.kind == JobKind::Analysis {
                        trf!(
                            "Analysis complete ({secs:.1} s).",
                            "分析完成（用时 {secs:.1} 秒）。"
                        )
                    } else {
                        trf!(
                            "{label} finished in {secs:.1} s.",
                            "{label}完成，用时 {secs:.1} 秒。"
                        )
                    }));
                if let Some(f) = self.job_followup.take() {
                    self.run_followup(f);
                }
            }
        }
    }

    /// Run `kind`'s request now if the analysis is current, otherwise start an
    /// analysis job and replay `then` when it finishes.
    pub(crate) fn after_analysis(&mut self, then: Followup) {
        if self.project.analysis_status() == AnalysisStatus::Current {
            self.run_followup(then);
        } else if self.start_job(JobKind::Analysis) {
            self.job_followup = Some(then);
        }
    }

    fn run_followup(&mut self, f: Followup) {
        match f {
            Followup::OpenTuning(i) => self.open_tuning(i),
            Followup::Ulf { combo, apply } => {
                if let Some(d) = self.p10.draft.as_mut() {
                    d.pending_ulf = Some((combo, apply));
                }
            }
        }
    }
}

/// Block until the running job (if any) is collected — tests only.
#[cfg(test)]
pub(crate) fn finish(app: &mut ViewportApp) {
    let ctx = egui::Context::default();
    let t0 = Instant::now();
    while app.job_running() && t0.elapsed().as_secs() < 300 {
        app.poll_job(&ctx);
        std::thread::sleep(std::time::Duration::from_millis(2));
    }
}

/// Request replayed after an analysis job.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Followup {
    /// Open the cable-force tuning dialog for ULF group `i`.
    OpenTuning(usize),
    /// Re-run the ULF dialog action (with its combination / apply flags).
    Ulf { combo: bool, apply: bool },
}

/// Status-line widget: progress bar, phase, elapsed time and Cancel.
pub fn status_widget(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let Some(job) = app.job.as_ref() else { return };
    let p = job.shared.progress();
    let frac = p.fraction;
    let secs = job.started.elapsed().as_secs();
    let label = viewport_poc::i18n::tr(job.kind.label());
    ui.add(
        egui::ProgressBar::new(frac)
            .desired_width(140.0)
            .animate(true)
            .text(format!("{:.0}%", frac * 100.0)),
    );
    let mut text = label.to_string();
    if !p.phase.is_empty() && p.phase != job.kind.label() && p.phase != "done" {
        text.push_str(" \u{b7} ");
        text.push_str(viewport_poc::i18n::tr(&p.phase));
    }
    if let Some((inner, pct)) = &p.inner {
        text.push_str(&format!(" \u{b7} {} {pct}%", viewport_poc::i18n::tr(inner)));
    }
    text.push_str(&format!(" \u{b7} {secs} s"));
    ui.label(super::theme::small(text))
        .on_hover_text(viewport_poc::i18n::tr(
            "Runs in the background; model editing is locked until it finishes or is cancelled.",
        ));
    ui.label(
        super::theme::small(viewport_poc::i18n::tr("Editing locked"))
            .color(ui.visuals().warn_fg_color),
    )
    .on_hover_text(viewport_poc::i18n::tr(LOCK_REASON));
    if ui.small_button(viewport_poc::i18n::tr("Cancel")).clicked() {
        app.cancel_job();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use viewport_poc::model::PresetModel;
    use viewport_poc::persistence;

    fn app_with_preset() -> ViewportApp {
        let mut app = ViewportApp::new(
            persistence::AppSettings::default(),
            std::env::temp_dir().join("viewport-poc-unused-settings.json"),
            None,
        );
        app.load_preset(PresetModel::Portal);
        app
    }

    fn wait(app: &mut ViewportApp) {
        let ctx = egui::Context::default();
        let t0 = Instant::now();
        while app.job_running() && t0.elapsed().as_secs() < 120 {
            app.poll_job(&ctx);
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        assert!(!app.job_running(), "job did not finish");
    }

    #[test]
    fn background_analysis_matches_the_synchronous_solve() {
        let mut a = app_with_preset();
        a.run_solve();
        let sync = a.project.analysis.as_ref().unwrap().cases[0]
            .result
            .displacements
            .clone();
        let mut b = app_with_preset();
        assert!(b.start_job(JobKind::Analysis));
        assert!(!b.start_job(JobKind::Analysis), "only one job at a time");
        wait(&mut b);
        assert_eq!(b.project.analysis_status(), AnalysisStatus::Current);
        let bg = &b.project.analysis.as_ref().unwrap().cases[0]
            .result
            .displacements;
        assert_eq!(&sync, bg);
    }

    #[test]
    fn cancel_leaves_model_and_results_unchanged() {
        let mut app = app_with_preset();
        let fp = app.project.model.as_ref().unwrap().fingerprint();
        let before = app.project.analysis.as_ref().unwrap().cases[0]
            .result
            .displacements
            .clone();
        assert!(app.start_job(JobKind::Analysis));
        app.cancel_job();
        assert!(!app.job_running());
        // Give a late worker the chance to finish: nothing may be applied.
        std::thread::sleep(std::time::Duration::from_millis(200));
        app.poll_job(&egui::Context::default());
        assert_eq!(
            app.project.analysis.as_ref().unwrap().cases[0]
                .result
                .displacements,
            before
        );
        assert_eq!(app.project.model.as_ref().unwrap().fingerprint(), fp);
    }

    #[test]
    fn an_edit_during_the_run_is_refused_and_the_result_applies() {
        let mut app = app_with_preset();
        let depth = app.history.undo_depth();
        let fp = app.project.model.as_ref().unwrap().fingerprint();
        assert!(app.start_job(JobKind::Analysis));
        assert!(app.edit_locked());
        let mut m = app.project.model.clone().unwrap();
        m.add_node(9.0, 9.0, 9.0).unwrap();
        assert!(
            !app.commit_edit(m, "test edit"),
            "commit must be refused while locked"
        );
        assert_eq!(app.project.model.as_ref().unwrap().fingerprint(), fp);
        assert_eq!(app.history.undo_depth(), depth);
        assert!(app.messages.iter().any(|m| m.text.contains("locked")));
        wait(&mut app);
        assert!(!app.edit_locked(), "completion unlocks");
        assert_eq!(app.project.analysis_status(), AnalysisStatus::Current);
        // Unlocked again: the same edit now commits.
        let mut m = app.project.model.clone().unwrap();
        m.add_node(9.0, 9.0, 9.0).unwrap();
        assert!(app.commit_edit(m, "test edit"));
        assert_eq!(app.history.undo_depth(), depth + 1);
    }

    #[test]
    fn locked_run_result_equals_the_synchronous_solve() {
        let mut a = app_with_preset();
        a.run_solve();
        let sync = a.project.analysis.as_ref().unwrap().cases[0]
            .result
            .displacements
            .clone();
        let mut b = app_with_preset();
        assert!(b.start_job(JobKind::Analysis));
        // Attempted edits / undo during the run change nothing.
        let mut m = b.project.model.clone().unwrap();
        m.add_node(1.0, 2.0, 3.0).unwrap();
        b.commit_edit(m, "x");
        b.do_undo();
        wait(&mut b);
        let bg = &b.project.analysis.as_ref().unwrap().cases[0]
            .result
            .displacements;
        assert_eq!(&sync, bg);
    }

    #[test]
    fn undo_and_redo_are_blocked_while_running() {
        let mut app = app_with_preset();
        wait(&mut app);
        let mut m = app.project.model.clone().unwrap();
        m.add_node(5.0, 5.0, 5.0).unwrap();
        assert!(app.commit_edit(m, "add"));
        let fp_edit = app.project.model.as_ref().unwrap().fingerprint();
        assert!(app.start_job(JobKind::Analysis));
        app.do_undo();
        assert_eq!(
            app.project.model.as_ref().unwrap().fingerprint(),
            fp_edit,
            "undo blocked"
        );
        app.cancel_job();
        assert!(!app.edit_locked(), "cancel unlocks immediately");
        app.do_undo();
        let fp_undone = app.project.model.as_ref().unwrap().fingerprint();
        assert_ne!(fp_undone, fp_edit);
        assert!(app.start_job(JobKind::Analysis));
        app.do_redo();
        assert_eq!(
            app.project.model.as_ref().unwrap().fingerprint(),
            fp_undone,
            "redo blocked"
        );
        wait(&mut app);
        app.do_redo();
        assert_eq!(app.project.model.as_ref().unwrap().fingerprint(), fp_edit);
    }

    #[test]
    fn mutating_commands_are_disabled_with_the_lock_reason() {
        use super::super::commands::Command;
        let mut app = app_with_preset();
        wait(&mut app);
        let mut m = app.project.model.clone().unwrap();
        m.add_node(5.0, 5.0, 5.0).unwrap();
        app.commit_edit(m, "add");
        assert!(app.start_job(JobKind::Analysis));
        let ctx = egui::Context::default();
        for cmd in Command::ALL {
            let r = app.command_disabled_reason(cmd);
            if cmd.edits_model() {
                assert_eq!(r, Some(LOCK_REASON), "{cmd:?} must be locked");
            } else {
                assert_ne!(r, Some(LOCK_REASON), "{cmd:?} must stay available");
            }
        }
        let fp = app.project.model.as_ref().unwrap().fingerprint();
        for cmd in [
            Command::Undo,
            Command::New,
            Command::ClearProject,
            Command::ToggleCoordSystem,
        ] {
            app.execute_command(cmd, &ctx);
        }
        assert!(app.project.model.is_some());
        assert_eq!(app.project.model.as_ref().unwrap().fingerprint(), fp);
        // Read-only commands still run.
        app.execute_command(Command::ToggleGrid, &ctx);
        app.execute_command(Command::Fit, &ctx);
        app.cancel_job();
        assert_eq!(app.command_disabled_reason(Command::Undo), None);
    }

    #[test]
    fn loading_a_preset_is_refused_while_running() {
        let mut app = app_with_preset();
        let fp = app.project.model.as_ref().unwrap().fingerprint();
        assert!(app.start_job(JobKind::Analysis));
        app.load_preset(PresetModel::Grid3x3);
        assert_eq!(app.project.model.as_ref().unwrap().fingerprint(), fp);
        app.cancel_job();
    }
}
