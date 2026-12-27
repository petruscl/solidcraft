//! Switching workspace from the keyboard and command search.
//!
//! `ui.workspace_selector` opens the workspace switcher with the current workspace highlighted,
//! and each workspace has a command of its own, `ui.workspace.<id>`, so it can be found in
//! command search and given a key. The built-in ones are registered commands; a plugin's
//! workspaces are only known once it is installed, so their commands are made here.

use std::collections::BTreeMap;
use std::sync::Mutex;

use serde_json::{Value, json};
use solidcraft_engine::{CommandSpec, EngineError, Session};

use crate::SolveApp;
use crate::context_menu::{self, Target};
use crate::ui_kit::Item;

pub(crate) const SELECTOR: &str = "ui.workspace_selector";
const PREFIX: &str = "ui.workspace.";
/// The most plugin workspaces given a command in one run of the app.
const MAX_MADE: usize = 64;

/// Whether `id` is the command of one workspace.
pub(crate) fn is_switch(id: &str) -> bool {
    id.starts_with(PREFIX)
}

/// A workspace's command id, from the id of its row in the switcher (a `/` would split the
/// command's search result path).
fn command_id(row: &str) -> String {
    row.replace('/', ":")
}

fn refuse(_: &mut Session, _: &Value) -> solidcraft_engine::Result<Value> {
    Err(EngineError::Other("a workspace command runs in the app".into()))
}

/// The commands made for plugin workspaces, by id and label. A command lives for the whole run,
/// as registered ones do, so there is a bound on how many are made.
static MADE: Mutex<BTreeMap<(String, String), &'static CommandSpec>> = Mutex::new(BTreeMap::new());

fn made(id: String, label: String, icon: &str) -> Option<&'static CommandSpec> {
    let mut all = MADE.lock().unwrap_or_else(|e| e.into_inner());
    if let Some(spec) = all.get(&(id.clone(), label.clone())) {
        return Some(spec);
    }
    if all.len() >= MAX_MADE {
        return None;
    }
    let spec = CommandSpec::new(String::leak(id.clone()), String::leak(label.clone()), refuse).icon(String::leak(icon.to_string()));
    let spec: &'static CommandSpec = Box::leak(Box::new(spec));
    all.insert((id, label), spec);
    Some(spec)
}

/// Every command the window knows: the registered ones, then those of the plugin workspaces.
pub(crate) fn specs(app: &SolveApp) -> Vec<&'static CommandSpec> {
    let mut all = solidcraft_engine::command_specs();
    all.extend(crate::plugin_workspaces::choices(app).into_iter().filter_map(|(row, name, icon)| {
        let name = tr!(app, "ui.workspace_named", name = name.as_str());
        made(command_id(&row), name, &icon)
    }));
    all
}

/// The command `id`, registered or a plugin workspace's (once [`specs`] has listed it).
pub(crate) fn find(id: &str) -> Option<&'static CommandSpec> {
    solidcraft_engine::find_command(id).or_else(|| {
        if !is_switch(id) {
            return None;
        }
        let all = MADE.lock().unwrap_or_else(|e| e.into_inner());
        all.iter().find(|((made, _), _)| made == id).map(|(_, spec)| *spec)
    })
}

/// The switcher's row for the workspace command `id`, as the switcher shows it now.
pub(crate) fn row(app: &SolveApp, id: &str) -> Option<Item> {
    context_menu::items(app, &Target::Workspace).into_iter().find(|item| command_id(&item.id) == id)
}

/// Run a workspace's command: enter it, or say why it can't be entered now.
pub(crate) fn switch(app: &mut SolveApp, id: &str) {
    let Some(item) = row(app, id) else {
        app.set_status(tr!(app, "ui.plugin_workspace.unknown").to_string(), true);
        return;
    };
    if !item.enabled {
        app.set_status(tr!(app, "ui.plugin_workspace.unavailable").to_string(), true);
        return;
    }
    let workspace = item.params.as_ref().and_then(|p| p.get("workspace")).cloned().unwrap_or_else(|| json!(""));
    if let Err(error) = crate::workspace::enter(app, workspace.as_str().unwrap_or_default()) {
        app.set_status(error, true);
    }
}

/// `ui.workspace_selector`: the switcher's menu, the keyboard's cursor on the current workspace.
/// Again while it is open closes it.
pub(crate) fn open_selector(app: &mut SolveApp) {
    if app.viewport.context_menu.is_some() && app.menu.target == Target::Workspace {
        context_menu::close(app);
        return;
    }
    app.menu.select_current = true;
    match app.shell.cards.first().copied() {
        Some(button) => context_menu::toggle_for(app, button, button.left_bottom(), Target::Workspace),
        None => {
            let at = app.viewport.rect.map_or(egui::Pos2::ZERO, |r| r.left_top());
            context_menu::open_for(app, at, Target::Workspace);
        }
    }
}

#[cfg(test)]
#[path = "workspace_keys_tests.rs"]
mod tests;
