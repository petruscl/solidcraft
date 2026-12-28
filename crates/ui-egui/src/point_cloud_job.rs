//! Merging and exporting point clouds from the window: off its thread when they take longer than
//! the app waits, with how far they are and a Cancel. A canceled merge changes nothing, and a
//! canceled export leaves no half-written file.
//!
//! Showing another design leaves the work running. An export runs on its own copy and is told of
//! wherever it ends. A merge that is ready waits apart, without holding other work back, and is
//! applied once its design is shown again, unless that design was closed. One that failed says so
//! at once.

use std::sync::Arc;
use std::sync::mpsc::{Receiver, TryRecvError};

use serde_json::Value;
use solidcraft_engine::ComputedCommands;
use solidcraft_engine::doc::progress::Progress;

use crate::{SolveApp, ui_kit};

enum Reply {
    /// A change to the design, worked out on a copy and still to be accepted.
    Changed(Box<Result<ComputedCommands, String>>),
    /// A command that leaves the design as it is, already run on a copy.
    Answered(Result<Value, String>),
}

type Done = Box<dyn FnOnce(&mut SolveApp, Result<Value, String>)>;

/// The command running off the window thread.
pub(crate) struct Job {
    /// The design it was asked of.
    session: u64,
    id: &'static str,
    params: Value,
    title: String,
    progress: Arc<Progress>,
    rx: Receiver<Reply>,
    /// The worker's reply, once its design is not the one shown.
    ready: Option<Reply>,
    done: Done,
}

impl Drop for Job {
    /// Let go (its design was closed, or the app): the worker stops at its next step.
    fn drop(&mut self) {
        self.progress.cancel();
    }
}

impl Job {
    #[cfg(test)]
    pub(crate) fn cancel(&self) {
        self.progress.cancel();
    }
}

/// Runs `id` and hands its reply to `done`: here and now where nothing runs off the window thread,
/// else on a copy of the session, with a progress card when it takes longer than the app waits.
pub(crate) fn start(app: &mut SolveApp, id: &'static str, params: Value, title: String, done: Done) {
    let Some(wait) = app.apply_off_thread else {
        let result = app.run(id, params);
        done(app, result);
        return;
    };
    if app.tree.cloud_job.is_some() || app.file_load_holds() || app.file_picker.is_some() || app.saving.is_some() {
        done(app, Err("a file operation is in progress".into()));
        return;
    }
    let progress = Arc::new(Progress::default());
    let copy = app.session.scratch();
    let commands = vec![(id.to_string(), params.clone())];
    // What leaves the design as it is: an export, and a fit that neither creates nor colors.
    let answers = id == "pointcloud.export"
        || (id == "pointcloud.fit_feature" && params.get("create").is_none() && params.get("color").is_none());
    let work = move || {
        if answers {
            let mut copy = copy;
            let params = commands.first().map(|c| c.1.clone()).unwrap_or_default();
            Reply::Answered(copy.execute(id, &params).map_err(|e| e.to_string()))
        } else {
            Reply::Changed(Box::new(copy.compute_commands(&commands, None).map_err(|e| e.to_string())))
        }
    };
    let scope = solidcraft_engine::io::vfs::current_scope();
    let Some(rx) = crate::control_job::spawn(scope, progress.clone(), work) else {
        // Without threads (the web) it runs here.
        let result = app.run(id, params);
        done(app, result);
        return;
    };
    let job = Job { session: app.session.uid, id, params, title, progress, rx, ready: None, done };
    if !wait.is_zero()
        && let Ok(reply) = job.rx.recv_timeout(wait)
    {
        finish(app, job, reply);
    } else {
        app.tree.cloud_job = Some(job);
    }
}

fn finish(app: &mut SolveApp, mut job: Job, reply: Reply) {
    let canceled = job.progress.is_cancelled();
    let done = std::mem::replace(&mut job.done, Box::new(|_, _| {}));
    let (id, params) = (job.id, std::mem::take(&mut job.params));
    let result = match reply {
        // A fit canceled after it was worked out is canceled all the same.
        Reply::Answered(_) if canceled && id == "pointcloud.fit_feature" => Err(tr!(app, "ui.point_cloud_fit.canceled").to_string()),
        // Canceled after the work was done, before it was accepted: still nothing changes.
        Reply::Changed(prepared) if canceled => Err(prepared.err().unwrap_or_default()),
        Reply::Changed(prepared) => (*prepared).and_then(|prepared| {
            app.finish_render_preparation(id, &params, |session| {
                let mut replies = session.accept_commands(prepared).map_err(|e| e.to_string())?;
                replies.pop().map(|(_, reply)| reply).ok_or_else(|| "nothing was computed".to_string())
            })
        }),
        Reply::Answered(result) if job.session == app.session.uid => app.finish_render_preparation(id, &params, |_| result),
        // Another design is shown: the reply is told of, and nothing of it is recorded there.
        Reply::Answered(result) => result,
    };
    match result {
        // An export says itself which files a canceled run had already written.
        Err(error) if canceled => {
            let said = if id == "pointcloud.merge" { tr!(app, "ui.point_cloud_job.merge_canceled").to_string() } else { error };
            app.set_status(said, false);
        }
        result => done(app, result),
    }
}

/// Whether a merge or an export is under way, or a merge waits for its design.
pub(crate) fn pending(app: &SolveApp) -> bool {
    app.tree.cloud_job.is_some() || !app.tree.cloud_ready.is_empty()
}

/// Applies the merges that waited for the design now shown, and drops those whose design closed.
fn deliver(app: &mut SolveApp, ctx: &egui::Context) {
    for mut job in std::mem::take(&mut app.tree.cloud_ready) {
        if job.session == app.session.uid {
            if let Some(reply) = job.ready.take() {
                finish(app, job, reply);
                ctx.request_repaint();
            }
        } else if crate::documents::render_owner(app, job.session).is_none() {
            app.set_status(tr!(app, "ui.point_cloud_job.merge_closed").to_string(), false);
        } else {
            app.tree.cloud_ready.push(job);
        }
    }
}

/// Takes the worker's reply once it is there, and draws the progress card until then.
pub(crate) fn show(app: &mut SolveApp, ctx: &egui::Context) {
    deliver(app, ctx);
    let Some(mut job) = app.tree.cloud_job.take() else { return };
    let here = job.session == app.session.uid;
    let merge = job.id == "pointcloud.merge";
    // A fit is about the design shown: showing another lets it go.
    if !here && job.id == "pointcloud.fit_feature" {
        return;
    }
    let closed = !here && merge && crate::documents::render_owner(app, job.session).is_none();
    if closed {
        app.set_status(tr!(app, "ui.point_cloud_job.merge_closed").to_string(), false);
        return;
    }
    match job.rx.try_recv() {
        Ok(reply) => {
            // A change can only be applied to the design it was worked out for.
            if here || matches!(reply, Reply::Answered(_)) || job.progress.is_cancelled() {
                finish(app, job, reply);
            } else if let Reply::Changed(prepared) = &reply
                && let Err(error) = prepared.as_ref()
            {
                let said = tr!(app, "ui.point_cloud_job.merge_failed", error = error.as_str()).to_string();
                app.set_status(said, true);
            } else {
                app.set_status(tr!(app, "ui.point_cloud_job.merge_waiting").to_string(), false);
                job.ready = Some(reply);
                app.tree.cloud_ready.push(job);
            }
            ctx.request_repaint();
            return;
        }
        Err(TryRecvError::Disconnected) => {
            app.set_status(tr!(app, "ui.point_cloud_job.failed").to_string(), true);
            return;
        }
        Err(TryRecvError::Empty) => {}
    }
    let canceled = job.progress.is_cancelled();
    let item = job.progress.item();
    let mut cancel = false;
    let id = egui::Id::unique(("point_cloud_job", ctx.viewport_id()));
    ui_kit::Container::new(ctx, ui_kit::Surface::Window).modal(id).show(ctx, |ui| {
        ui.set_width(340.0);
        ui.heading(job.title.as_str());
        if let Some((_, done, total)) = &item
            && *total > 0
        {
            ui_kit::progress(ui, "point_cloud_job", *done as f32 / *total as f32);
        } else {
            ui.spinner();
        }
        let label = if canceled { tr!(app, "ui.point_cloud_job.canceling") } else { tr!(app, "ui.cancel") };
        cancel = ui.add_enabled_ui(!canceled, |ui| ui_kit::button(ui, label, ui_kit::Button::Small).clicked()).inner
            || ui.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Escape));
    });
    if cancel {
        job.progress.cancel();
    }
    ctx.request_repaint_after(std::time::Duration::from_millis(100));
    app.tree.cloud_job = Some(job);
}

/// What a file just inserted as a cloud lacks or had wrong, to say after its name. `None` when
/// there is nothing to say.
pub(crate) fn insert_notice(app: &SolveApp, result: &Value) -> Option<String> {
    let list = |key: &str| result[key].as_array().into_iter().flatten().filter_map(Value::as_str).collect::<Vec<_>>();
    let name = result["name"].as_str()?;
    result["cloud"].as_u64().or_else(|| result["cloud"].as_str().and_then(|v| v.parse().ok()))?;
    let (missing, warnings) = (list("missing"), list("warnings"));
    if missing.is_empty() && warnings.is_empty() {
        return None;
    }
    let mut said = tr!(app, "ui.point_cloud_insert.done", name = name).to_string();
    if !missing.is_empty() {
        said.push(' ');
        said.push_str(&tr!(app, "ui.point_cloud_insert.missing", what = missing.join(", ").as_str()));
    }
    for warning in warnings {
        said.push(' ');
        said.push_str(warning);
    }
    Some(said)
}

#[cfg(test)]
#[path = "point_cloud_job_tests.rs"]
mod tests;
