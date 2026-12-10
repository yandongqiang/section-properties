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
//! Results are applied on completion only if the model revision is still the
//! one the job started from; an edit made meanwhile **invalidates** the run
//! (the result is discarded with a message — editing stays possible, nothing
//! is blocked).  *Cancel* flags the worker (it stops at its next checkpoint)
//! and detaches it immediately: nothing is applied, so the model and the
//! previous results stay exactly as they were.  The pattern follows the
//! existing *Refine J* FEM job (`p3::FemJob`).

use std::sync::Arc;
use std::sync::mpsc;
use std::time::Instant;

use viewport_poc::app_state::{AnalysisResult, AnalysisStatus, AppMessage};
use viewport_poc::backward::BackwardOutput;
use viewport_poc::progress::{self, JobShared};
use viewport_poc::psc_design::PscResults;
use viewport_poc::trf;

use crate::ViewportApp;

/// What a job computes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JobKind {
    Analysis,
    Backward,
    PscDesign,
}

impl JobKind {
    /// English label (translated at display time).
    pub const fn label(self) -> &'static str {
        match self {
            JobKind::Analysis => "Analysis",
            JobKind::Backward => "Backward CS analysis",
            JobKind::PscDesign => "PSC design",
        }
    }
}

/// Extra output of a job besides a (possibly) fresh analysis.
enum Output {
    None,
    Backward(Box<BackwardOutput>),
    Psc(Box<PscResults>),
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
            self.messages.push(AppMessage::error(viewport_poc::i18n::tr("No model loaded")));
            return false;
        };
        let backend = self.project.solver_backend();
        let reuse = (kind != JobKind::Analysis
            && self.project.analysis_status() == AnalysisStatus::Current)
            .then(|| self.project.analysis.clone())
            .flatten();
        let revision = model.revision();
        let shared = Arc::new(JobShared::default());
        let (tx, rx) = mpsc::channel();
        let worker = shared.clone();
        std::thread::Builder::new()
            .name(format!("job-{kind:?}"))
            .spawn(move || {
                let payload: Payload = progress::run_job(worker, || {
                    let fresh = match reuse {
                        Some(_) => None,
                        None => Some(Box::new(viewport_poc::app_state::compute_analysis(&model, backend)?)),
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
            Ok(_) if current != Some(job.revision) => {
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
                }
                self.messages.push(AppMessage::info(if job.kind == JobKind::Analysis {
                    trf!("Analysis complete ({secs:.1} s).", "分析完成（用时 {secs:.1} 秒）。")
                } else {
                    trf!("{label} finished in {secs:.1} s.", "{label}完成，用时 {secs:.1} 秒。")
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
    let edited = app.project.model.as_ref().map(|m| m.revision()) != Some(job.revision);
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
            "Runs in the background; the model can still be edited (an edit discards the result).",
        ));
    if edited {
        ui.label(
            super::theme::small(viewport_poc::i18n::tr("model edited — result will be discarded"))
                .color(ui.visuals().warn_fg_color),
        );
    }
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
        let sync = a.project.analysis.as_ref().unwrap().cases[0].result.displacements.clone();
        let mut b = app_with_preset();
        assert!(b.start_job(JobKind::Analysis));
        assert!(!b.start_job(JobKind::Analysis), "only one job at a time");
        wait(&mut b);
        assert_eq!(b.project.analysis_status(), AnalysisStatus::Current);
        let bg = &b.project.analysis.as_ref().unwrap().cases[0].result.displacements;
        assert_eq!(&sync, bg);
    }

    #[test]
    fn cancel_leaves_model_and_results_unchanged() {
        let mut app = app_with_preset();
        let fp = app.project.model.as_ref().unwrap().fingerprint();
        let before = app.project.analysis.as_ref().unwrap().cases[0].result.displacements.clone();
        assert!(app.start_job(JobKind::Analysis));
        app.cancel_job();
        assert!(!app.job_running());
        // Give a late worker the chance to finish: nothing may be applied.
        std::thread::sleep(std::time::Duration::from_millis(200));
        app.poll_job(&egui::Context::default());
        assert_eq!(app.project.analysis.as_ref().unwrap().cases[0].result.displacements, before);
        assert_eq!(app.project.model.as_ref().unwrap().fingerprint(), fp);
    }

    #[test]
    fn an_edit_during_the_run_discards_the_result() {
        let mut app = app_with_preset();
        assert!(app.start_job(JobKind::Analysis));
        // Bump the revision as any edit would.
        let mut m = app.project.model.clone().unwrap();
        m.add_node(9.0, 9.0, 9.0).unwrap();
        app.commit_edit(m, "test edit");
        wait(&mut app);
        assert_ne!(
            app.project.analysis_status(),
            AnalysisStatus::Current,
            "a result computed for the old revision must not be installed"
        );
        assert!(app.messages.iter().any(|m| m.text.contains("discarded")));
    }
}
