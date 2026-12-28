//! A plugin run waits for an opened design's rebuild beside the window. Taken while the handler
//! runs, the rebuilt model would discard its result, though the user changed nothing. The request's
//! parameters (face picks among them) are of the design as it was asked, so a run whose design was
//! edited while it waited is refused.

use solidcraft_control::ControlRequest;

use crate::SolveApp;

/// The design a waiting run was asked on.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Asked {
    serial: u64,
    design: Design,
}

#[derive(Clone, Debug, PartialEq)]
struct Design {
    session: u64,
    document: String,
    revision: u64,
}

fn design(app: &mut SolveApp) -> Design {
    Design { session: app.session.uid, document: app.session.document_id.clone(), revision: app.session.design_revision() }
}

/// Records the design a request is asked on, while a rebuild is pending.
pub(crate) fn note(app: &mut SolveApp, serial: u64) {
    if app.session.rechecking() && !app.plugin_asked.iter().any(|a| a.serial == serial) {
        // Requests that were cancelled leave theirs behind.
        if app.plugin_asked.len() >= 64 {
            app.plugin_asked.remove(0);
        }
        let design = design(app);
        app.plugin_asked.push(Asked { serial, design });
    }
}

/// Refuses a run, when its turn comes, on a design the user edited since it was asked.
pub(crate) fn check(app: &mut SolveApp, serial: u64) -> Result<(), String> {
    let Some(at) = app.plugin_asked.iter().position(|a| a.serial == serial) else { return Ok(()) };
    let asked = app.plugin_asked.remove(at).design;
    if asked == design(app) { Ok(()) } else { Err(tr!(app, "ui.plugin_edited_while_waiting").to_owned()) }
}

/// Takes the pending rebuild if it is ready. What it changes of the design is not the user's: a
/// run asked on the design before it is asked on the design after.
pub(crate) fn take(app: &mut SolveApp) -> Vec<String> {
    #[cfg(test)]
    if HELD_BACK.get() {
        return Vec::new();
    }
    if app.plugin_asked.is_empty() {
        return app.session.settle_recheck(false);
    }
    let before = design(app);
    let said = app.session.settle_recheck(false);
    let after = design(app);
    rebase(&mut app.plugin_asked, &before, &after);
    said
}

/// Moves the runs asked on `before` to `after`. One asked on an older design stays, to be refused.
fn rebase(asked: &mut [Asked], before: &Design, after: &Design) {
    for a in asked.iter_mut().filter(|a| a.design == *before) {
        a.design = after.clone();
    }
}

fn is_plugin_run(req: &ControlRequest) -> bool {
    matches!(req.method.as_str(), "engine.execute" | "command")
        && req.params.get("command").and_then(serde_json::Value::as_str).is_some_and(|c| c.eq_ignore_ascii_case("plugin.run"))
}

/// Whether a rebuild is pending that the window can take now. An editor or a sketch holds it off,
/// so a run beside one is not discarded by it and need not wait.
fn pending(app: &SolveApp) -> bool {
    app.session.recheck_can_settle()
        && app.pending_feature_edit.is_none()
        && app.editing_state.is_none()
        && app.applying.is_none()
        && app.dialog.as_ref().is_none_or(|d| d.editing.is_none())
}

/// Whether `req` must stay held for the rebuild.
pub(crate) fn holds(app: &SolveApp, req: &ControlRequest) -> bool {
    is_plugin_run(req) && pending(app)
}

/// Takes the rebuild for a run waiting on it, without waiting for the window to be idle, and says
/// that the run waits while it is not ready.
pub(crate) fn settle(app: &mut SolveApp, ctx: &egui::Context) {
    let waiting: Vec<u64> =
        [app.control_held.front(), app.chat_jobs.held.front()].into_iter().flatten().filter(|r| is_plugin_run(r)).map(|r| r.serial).collect();
    if waiting.is_empty() || !pending(app) {
        return;
    }
    app.session.draw_recheck_at(crate::prefs::drawn_quality(app));
    app.session.begin_recheck();
    for serial in waiting {
        note(app, serial);
    }
    let said = take(app);
    if !said.is_empty() {
        app.set_status(said.join(" "), false);
    } else if pending(app) {
        app.set_status(tr!(app, "ui.plugin_waiting_rebuild").to_owned(), false);
        ctx.request_repaint_after(std::time::Duration::from_millis(100));
    }
}

#[cfg(test)]
thread_local! {
    /// Keeps the rebuild from being taken, so a test can edit while a run waits.
    static HELD_BACK: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

#[cfg(test)]
#[path = "plugin_rebuild_wait_tests.rs"]
mod tests;
