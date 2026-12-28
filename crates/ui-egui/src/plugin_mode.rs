//! A temporary mode a plugin's entry declares (`x-solidcraft-mode`): while it is on, the mode's
//! ribbon takes the place of the workspace's, the Browser and the orbit gizmo are off the screen,
//! and Finish or Cancel ends it. Cancel puts the point clouds back where they were on entry.
//! Everything here lives in memory: nothing about the mode reaches the preferences or the
//! remembered layout.

use serde_json::json;
use solidcraft_engine::plugin::Entry;
use solidcraft_engine::plugin::ui::RibbonGroup;

use crate::SolveApp;
use crate::plugin_menu::Listed;

#[derive(Debug)]
pub(crate) struct Mode {
    pub plugin: String,
    approval: String,
    pub title: String,
    pub groups: Vec<RibbonGroup>,
    pub session: u64,
    workspace: Option<String>,
    /// The design as it was on entry, for Cancel.
    checkpoint: u64,
    pub hide_browser: bool,
    pub hide_gizmo: bool,
    /// The entry that takes the last pick back, as the mode's picking entry named it, the picks
    /// last shown and the runs still to answer. They outlive Pick Points, so that Esc still takes
    /// a point back with it off.
    escape: Option<String>,
    picks: usize,
    waiting: Vec<u64>,
}

/// How a mode ends.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum End {
    /// Keep what was done.
    Finish,
    /// Put the clouds back.
    Cancel,
}

/// The mode on the design shown.
pub(crate) fn current(app: &SolveApp) -> Option<&Mode> {
    app.plugin_menu.mode.as_ref().filter(|mode| mode.session == app.session.uid)
}

/// The mode entry's button: enter the mode, or finish it when it is already on.
pub(crate) fn toggle(app: &mut SolveApp, plugin: &Listed, entry: &Entry) {
    if app.plugin_menu.mode.is_some() {
        end(app, End::Finish);
        return;
    }
    let Some(declared) = entry.mode() else { return };
    if app.tool.is_some() || app.dialog.is_some() {
        app.set_status(tr!(app, "ui.plugin_dialog_finish_tool").to_owned(), true);
        return;
    }
    // Its ribbon stands in for the plugin's workspace, so there must be one to stand in for.
    let workspace = crate::plugin_workspaces::active_id(app).filter(|_| crate::plugin_workspaces::active_plugin(app) == Some(plugin.id.as_str()));
    let Some(workspace) = workspace.map(str::to_owned) else {
        app.set_status(tr!(app, "ui.plugin_workspace.unavailable").to_owned(), true);
        return;
    };
    crate::plugin_cloud_pick::end(app);
    let checkpoint = app.session.internal_checkpoint();
    app.plugin_menu.mode = Some(Mode {
        plugin: plugin.id.clone(),
        approval: plugin.approval.clone(),
        title: crate::plugin_menu::command_title(plugin, entry),
        groups: declared.groups,
        session: app.session.uid,
        workspace: Some(workspace),
        checkpoint,
        hide_browser: true,
        hide_gizmo: true,
        escape: None,
        picks: 0,
        waiting: Vec::new(),
    });
    if let Some(start) = declared.start {
        crate::plugin_menu::choose_ribbon(app, &format!("{}{}:{start}", crate::plugin_menu::RIBBON_PREFIX, plugin.id));
    }
}

/// Keeps what Esc needs of a picking of the mode's plugin that is ending.
pub(crate) fn keep_picks(app: &mut SolveApp, plugin: &str, escape: Option<String>, picks: usize, waiting: &[u64]) {
    let Some(mode) = app.plugin_menu.mode.as_mut().filter(|m| m.session == app.session.uid && m.plugin == plugin) else { return };
    if escape.is_some() {
        mode.escape = escape;
        mode.picks = picks;
        mode.waiting.extend_from_slice(waiting);
    }
}

/// A reply listed `picks` markers: that many picks are left, shown or not.
pub(crate) fn note_picks(app: &mut SolveApp, picks: usize) {
    if let Some(mode) = app.plugin_menu.mode.as_mut().filter(|m| m.session == app.session.uid) {
        mode.picks = picks;
    }
}

/// With Pick Points off, takes the last pick back by running the entry that does. Returns whether
/// there was one to take, or a run still under way.
pub(crate) fn take_back(app: &mut SolveApp) -> bool {
    let Some(mode) = current(app) else { return false };
    let Some(entry) = &mode.escape else { return false };
    if !mode.waiting.is_empty() {
        return true;
    }
    if mode.picks == 0 {
        return false;
    }
    let (command, approval) = (format!("{}.{entry}", mode.plugin), mode.approval.clone());
    if let Err(reason) = crate::plugin_menu::run_panel(app, command, json!({"approval": approval, "params": {}})) {
        app.set_status(reason, true);
    } else if let Some(serial) = crate::plugin_menu::last_panel_run(app)
        && let Some(mode) = &mut app.plugin_menu.mode
    {
        mode.waiting.push(serial);
    }
    true
}

/// The reply to a run the mode awaits, with Pick Points off.
pub(crate) fn finished(app: &mut SolveApp, serial: u64, reply: &serde_json::Value) {
    let Some(mode) = &mut app.plugin_menu.mode else { return };
    let Some(at) = mode.waiting.iter().position(|s| *s == serial) else { return };
    mode.waiting.remove(at);
    if reply["ok"] != json!(true) {
        // Nothing can be taken back this way: the next Esc leaves the mode.
        mode.picks = 0;
        return;
    }
    if let Some(markers) = reply["result"]["result"]["markers"].as_array() {
        mode.picks = markers.len();
    }
    if let Some(status) = crate::plugin_cloud_pick::entry_status(reply) {
        app.set_localized_status(status, false);
    }
}

/// The picks the mode remembers and the runs it awaits.
#[cfg(test)]
pub(crate) fn picks(app: &SolveApp) -> (usize, Vec<u64>) {
    app.plugin_menu.mode.as_ref().map_or((0, Vec::new()), |m| (m.picks, m.waiting.clone()))
}

/// Leave the mode, and the picking inside it.
pub(crate) fn end(app: &mut SolveApp, how: End) {
    let Some(mode) = app.plugin_menu.mode.take() else { return };
    crate::plugin_cloud_pick::end(app);
    // The checkpoint of a design not at hand goes with that design.
    if mode.session != app.session.uid {
        return;
    }
    if how == End::Cancel {
        let failed = match app.run("pointcloud.restore", json!({ "checkpoint": mode.checkpoint })) {
            Err(error) => Some(error),
            Ok(reply) => reply["unrestored"]
                .as_array()
                .filter(|names| !names.is_empty())
                .map(|names| names.iter().filter_map(serde_json::Value::as_str).collect::<Vec<_>>().join(", "))
                .map(|names| tr!(app, "ui.plugin_mode_not_restored", clouds = names.as_str()).to_owned()),
        };
        if let Some(error) = failed {
            // The mode stays: not every cloud is where it was.
            app.set_status(error, true);
            app.plugin_menu.mode = Some(mode);
            return;
        }
    }
    app.session.drop_checkpoint(mode.checkpoint);
    let key = match how {
        End::Finish => tr!(app, "ui.plugin_mode_finished", name = mode.title.as_str()),
        End::Cancel => tr!(app, "ui.plugin_mode_cancelled", name = mode.title.as_str()),
    };
    app.set_status(key, false);
}

/// Another design is about to be shown: what was done stays.
pub(crate) fn leave_document(app: &mut SolveApp) {
    if current(app).is_some() {
        end(app, End::Finish);
    }
}

/// Cancels the mode on Esc, unless a tool, a dialog or an outline being drawn takes it first.
/// Only [`crate::toolbar::shortcuts`] calls it, after what else may own the key.
pub(crate) fn cancel_on_escape(app: &mut SolveApp, ctx: &egui::Context) -> bool {
    if current(app).is_none()
        || crate::plugin_cloud_pick::drawing(app)
        || app.tool.is_some()
        || app.dialog.is_some()
        || !ctx.input(|i| i.key_pressed(egui::Key::Escape))
    {
        return false;
    }
    end(app, End::Cancel);
    app.esc_handled = true;
    app.last_escape = None;
    true
}

/// Ends the mode when what it belongs to is gone: the workspace left, the plugin disabled, failed
/// or replaced, or the design closed. What was done stays.
pub(crate) fn tick(app: &mut SolveApp) {
    let Some(mode) = &app.plugin_menu.mode else { return };
    // Another window drawing its own design leaves the mode alone.
    if mode.session != app.session.uid {
        return;
    }
    let gone = !crate::plugins::enabled(app, &mode.plugin)
        || app.plugin_menu.listed.iter().any(|p| p.id == mode.plugin && p.approval != mode.approval)
        || mode.workspace.as_deref() != crate::plugin_workspaces::active_id(app);
    if gone {
        end(app, End::Finish);
    }
}

#[cfg(test)]
#[path = "plugin_mode_tests.rs"]
mod tests;
