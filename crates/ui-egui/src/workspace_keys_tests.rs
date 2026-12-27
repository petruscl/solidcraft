use serde_json::json;

use super::*;
use crate::scenario::Harness;

fn shown(h: &mut Harness) -> serde_json::Value {
    h.call("ui.workspace", json!({}))["result"]["workspace"].clone()
}

fn open(app: &SolveApp) -> bool {
    app.viewport.context_menu.is_some() && app.menu.target == Target::Workspace
}

#[test]
fn the_selector_opens_on_the_current_workspace_and_arrows_and_enter_switch() {
    let mut h = Harness::new();
    h.app.preferences.workspace_follows_view = false;
    h.call("ui.resize", json!({"width":1400,"height":1000}));
    let key = crate::keymap::effective(&h.app, SELECTOR).unwrap();
    assert_eq!(key, "Ctrl+Alt+K");
    crate::keymap::press(&mut h.app, &key, false);
    h.frames(2);
    assert!(open(&h.app));
    // Escape closes it with nothing changed.
    h.step(&json!({"key":"Escape"})).unwrap();
    h.frames(2);
    assert!(!open(&h.app));
    assert_eq!(shown(&mut h), json!("design"));
    // Down and Enter go to the next workspace.
    h.app.start(SELECTOR);
    h.frames(2);
    h.step(&json!({"key":"ArrowDown"})).unwrap();
    h.step(&json!({"key":"Enter"})).unwrap();
    h.frames(2);
    assert!(!open(&h.app));
    assert_eq!(shown(&mut h), json!("drawing"));
    // Up from there goes back.
    h.app.start(SELECTOR);
    h.frames(2);
    h.step(&json!({"key":"ArrowUp"})).unwrap();
    h.step(&json!({"key":"Enter"})).unwrap();
    h.frames(2);
    assert_eq!(shown(&mut h), json!("design"));
}

#[test]
fn each_workspace_is_found_in_command_search_and_takes_a_key() {
    let mut h = Harness::new();
    h.app.preferences.workspace_follows_view = false;
    h.call("ui.resize", json!({"width":1400,"height":1000}));
    let found: Vec<&str> = crate::modules::command_search::search(&h.app, "workspace:").into_iter().map(|row| row.0).collect();
    for id in ["ui.workspace.design", "ui.workspace.drawing", "ui.workspace.render"] {
        assert!(found.contains(&id), "{id} in {found:?}");
    }
    crate::keymap::bind(&mut h.app, "ui.workspace.render", "Ctrl+Alt+J", false).unwrap();
    crate::keymap::press(&mut h.app, "Ctrl+Alt+J", false);
    h.frames(2);
    assert_eq!(shown(&mut h), json!("render"));
}
