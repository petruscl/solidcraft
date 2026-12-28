#![allow(clippy::unwrap_used, clippy::indexing_slicing)]

use serde_json::json;

use crate::plugin_menu::open_entry;
use crate::plugin_menu::tests::{entry, listed};
use crate::plugin_mode::End;
use crate::scenario::Harness;

const WORKSPACE: &str = "plugin:align/clouds";

/// Two clouds, and a plugin with a workspace whose entries are a mode, a pick and an export.
fn harness() -> Harness {
    let mut h = Harness::new();
    for (name, x) in [("A", 0), ("B", 500)] {
        let file = std::env::temp_dir().join(format!("plugin-mode-{name}-{}-{:?}.xyz", std::process::id(), std::thread::current().id()));
        std::fs::write(&file, format!("{x} 0 0\n{} 0 0\n{x} 40 0\n", x + 40)).unwrap();
        h.app.run("pointcloud.insert", json!({"path": file, "units": "mm", "name": name})).unwrap();
        std::fs::remove_file(&file).unwrap();
    }
    let mut mode = entry("register", "edit", json!([]));
    mode.input_schema = json!({"type":"object","x-solidcraft-mode":{"groups":[{"name":"Pairs","entries":["pick"]}],"start":"pick"}});
    let mut pick = entry("pick", "edit", json!([]));
    pick.input_schema = json!({"type":"object","x-solidcraft-cloud-pick":true,"x-solidcraft-cloud-escape":"back","properties":{"pick":{"type":"object"},"start":{"type":"boolean"}}});
    let back = entry("back", "edit", json!([]));
    let mut export = entry("export", "edit", json!([]));
    export.input_schema = json!({"type":"object","x-solidcraft-host-command":"pointcloud.export"});
    let mut area = entry("polygon", "edit", json!([]));
    area.input_schema = json!({"type":"object","x-solidcraft-cloud-area":"polygon"});
    let mut form = entry("form", "edit", json!([]));
    form.input_schema = json!({"type":"object","properties":{"note":{"type":"string"}}});
    let mut plugin = listed("align", vec![mode, pick, export, area, form, back]);
    plugin.declarations.workspaces = vec![
        serde_json::from_value(json!({"id":"clouds","name":"Point Clouds","icon":"import","applies_to":["part","assembly"],"builtin_panels":["browser"],"ribbon":[{"name":"Home","groups":[{"name":"Pairs","entries":["register","export"]}]}]})).unwrap(),
    ];
    crate::plugin_workspaces::discovered(&mut h.app, std::slice::from_ref(&plugin));
    h.app.plugin_menu.listed = vec![plugin];
    h.app.plugin_menu.loaded = true;
    h.app.home.open = false;
    h.settle();
    crate::workspace::enter(&mut h.app, WORKSPACE).unwrap();
    h.settle();
    h
}

fn x_of_first(h: &Harness) -> f64 {
    h.app.session.doc.point_clouds[0].transform[3][0]
}

fn move_first(h: &mut Harness) {
    let cloud = h.app.session.doc.point_clouds[0].id;
    h.app.run("pointcloud.edit", json!({"cloud": cloud, "matrix": [1, 0, 0, 100, 0, 1, 0, 0, 0, 0, 1, 0]})).unwrap();
}

fn assert_over(h: &Harness) {
    assert!(h.app.plugin_menu.mode.is_none() && h.app.plugin_menu.cloud_pick.is_none());
    assert!(!h.app.docs.views.is_tiled(), "the single view is back");
    assert!(!crate::plugin_cloud_pick::hides_browser(&h.app) && !crate::plugin_cloud_pick::hides_gizmo(&h.app));
}

#[test]
fn cancel_puts_the_clouds_back_and_finish_keeps_them_with_the_browser_open_or_closed() {
    for browser in [true, false] {
        let mut h = harness();
        h.app.ui.show_browser = browser;
        h.settle();
        open_entry(&mut h.app, 0, 0);
        h.settle();
        assert!(h.app.plugin_menu.mode.is_some() && h.app.plugin_menu.cloud_pick.is_some(), "the start entry is pressed");
        assert!(crate::plugin_cloud_pick::hides_browser(&h.app) && crate::plugin_cloud_pick::hides_gizmo(&h.app));
        assert_eq!(h.app.ui.show_browser, browser, "nothing remembered changes");
        crate::plugin_cloud_pick::toggle_hidden(&mut h.app, [true, false]);
        assert!(!crate::plugin_cloud_pick::hides_browser(&h.app));

        move_first(&mut h);
        let second = h.app.session.doc.point_clouds[1].id;
        h.app.run("pointcloud.edit", json!({"cloud": second, "name": "Renamed"})).unwrap();
        let depth = h.app.session.undo.len();
        crate::plugin_mode::end(&mut h.app, End::Cancel);
        assert_over(&h);
        assert_eq!(x_of_first(&h), 0.0);
        assert_eq!(h.app.session.doc.point_clouds[1].name, "Renamed");
        assert_eq!(h.app.session.undo.len(), depth + 1, "one step, the history is kept");
        assert_eq!(h.app.ui.show_browser, browser);

        open_entry(&mut h.app, 0, 0);
        move_first(&mut h);
        crate::plugin_mode::end(&mut h.app, End::Finish);
        assert_over(&h);
        assert_eq!(x_of_first(&h), 100.0);
    }
}

#[test]
fn escape_cancels_and_leaving_the_workspace_or_the_tab_ends_the_mode_keeping_the_work() {
    let mut h = harness();
    open_entry(&mut h.app, 0, 0);
    h.settle();
    move_first(&mut h);
    h.step(&json!({"key":"Escape"})).unwrap();
    h.settle();
    assert_over(&h);
    assert_eq!(x_of_first(&h), 0.0);

    open_entry(&mut h.app, 0, 0);
    h.settle();
    move_first(&mut h);
    crate::workspace::enter(&mut h.app, "design").unwrap();
    h.settle();
    assert_over(&h);
    assert_eq!(x_of_first(&h), 100.0);

    crate::workspace::enter(&mut h.app, WORKSPACE).unwrap();
    h.settle();
    open_entry(&mut h.app, 0, 0);
    h.settle();
    assert!(h.app.docs.views.is_tiled());
    crate::documents::open_tab(&mut h.app, solidcraft_engine::Session::default()).unwrap();
    h.settle();
    assert_over(&h);
    crate::documents::switch(&mut h.app, 0);
    h.settle();
    assert_over(&h);
}

#[test]
fn picking_outside_a_mode_leaves_no_split_behind_on_a_tab_switch() {
    let mut h = harness();
    open_entry(&mut h.app, 0, 1);
    h.settle();
    assert!(h.app.docs.views.is_tiled());
    crate::documents::open_tab(&mut h.app, solidcraft_engine::Session::default()).unwrap();
    h.settle();
    crate::documents::switch(&mut h.app, 0);
    h.settle();
    assert_over(&h);
}

#[test]
fn a_host_command_button_opens_the_apps_dialog_and_the_workspace_is_a_command() {
    let mut h = harness();
    open_entry(&mut h.app, 0, 2);
    assert!(h.app.tree.cloud_export.is_some() && h.app.plugin_menu.dialogs.is_empty());
    h.app.tree.cloud_export = None;
    h.app.start("ui.workspace.design");
    h.settle();
    assert_ne!(crate::plugin_workspaces::active_id(&h.app), Some(WORKSPACE));
    h.app.start("ui.workspace.plugin:align:clouds");
    h.settle();
    assert_eq!(crate::plugin_workspaces::active_id(&h.app), Some(WORKSPACE));
}

fn selected(h: &Harness) -> usize {
    h.app.session.cloud_selection.count(&h.app.session.doc.point_clouds)
}

fn select_first_point(h: &mut Harness) {
    h.app.run("pointcloud.select", json!({"box": [[-1, -1, -1], [1, 1, 1]]})).unwrap();
    assert_eq!(selected(h), 1);
}

fn escape(h: &mut Harness) {
    h.step(&json!({"key":"Escape"})).unwrap();
    h.settle();
}

#[test]
fn escape_clears_selected_points_before_it_ends_a_tool_or_a_mode() {
    let mut h = harness();
    // No tool: the points alone.
    select_first_point(&mut h);
    escape(&mut h);
    assert_eq!(selected(&h), 0);

    // Pick Points and the registration mode: the points first, the mode by the next press.
    open_entry(&mut h.app, 0, 0);
    h.settle();
    move_first(&mut h);
    h.app.run("pointcloud.select", json!({"box": [[99, -1, -1], [101, 1, 1]]})).unwrap();
    assert_eq!(selected(&h), 1);
    escape(&mut h);
    assert_eq!(selected(&h), 0);
    assert!(h.app.plugin_menu.mode.is_some() && h.app.plugin_menu.cloud_pick.is_some());
    assert_eq!(x_of_first(&h), 100.0, "nothing was cancelled");
    escape(&mut h);
    assert_over(&h);
    assert_eq!(x_of_first(&h), 0.0);

    // A selection tool: the outline, then the points, then the tool.
    open_entry(&mut h.app, 0, 3);
    h.settle();
    select_first_point(&mut h);
    let at = h.app.viewport.rect.unwrap().center();
    let button = |pressed| egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
    h.frame_with(vec![egui::Event::PointerMoved(at)]);
    h.frame_with(vec![button(true)]);
    h.frame_with(vec![button(false)]);
    assert!(crate::plugin_cloud_pick::drawing(&h.app));
    escape(&mut h);
    assert!(!crate::plugin_cloud_pick::drawing(&h.app) && h.app.plugin_menu.cloud_pick.is_some());
    assert_eq!(selected(&h), 1, "the selected points stay");
    escape(&mut h);
    assert_eq!(selected(&h), 0);
    assert!(h.app.plugin_menu.cloud_pick.is_some(), "the tool stays on");
    escape(&mut h);
    assert!(h.app.plugin_menu.cloud_pick.is_none());
}

/// In the registration mode with a cloud moved, Esc closes what `open` opened and nothing else.
fn escape_stays_with(what: &str, open: impl Fn(&mut Harness), closed: impl Fn(&Harness) -> bool) {
    let mut h = harness();
    open_entry(&mut h.app, 0, 0);
    h.settle();
    crate::plugin_cloud_pick::end(&mut h.app);
    move_first(&mut h);
    open(&mut h);
    h.settle();
    h.frames(3);
    assert!(!closed(&h), "{what} did not open");
    escape(&mut h);
    h.frames(3);
    assert!(h.app.plugin_menu.mode.is_some(), "{what}: the mode was cancelled");
    assert_eq!(x_of_first(&h), 100.0, "{what}: the cloud jumped back");
    assert!(closed(&h), "{what}: it stayed open");
}

#[test]
fn escape_meant_for_the_workspace_selector_leaves_the_mode() {
    escape_stays_with("the selector", |h| h.app.start("ui.workspace_selector"), |h| !crate::ui_kit::Menu::any_open(&h.ctx));
}

#[test]
fn escape_meant_for_command_search_leaves_the_mode() {
    escape_stays_with("command search", |h| h.app.start("ui.palette"), |h| !h.app.ui.palette_open);
}

#[test]
fn escape_meant_for_a_rename_leaves_the_mode() {
    escape_stays_with(
        "the rename",
        |h| {
            h.app.tree.picked_clouds = vec![h.app.session.doc.point_clouds[0].id];
            assert!(crate::context_menu::rename_selection(&mut h.app, egui::Pos2::new(300.0, 300.0)));
        },
        |h| h.app.menu.rename.is_none(),
    );
}

#[test]
fn escape_meant_for_a_plugin_form_leaves_the_mode() {
    escape_stays_with("the form", |h| open_entry(&mut h.app, 0, 4), |h| h.app.plugin_menu.dialogs.is_empty());
}

#[test]
fn escape_meant_for_a_form_keeps_the_selected_points() {
    let mut h = harness();
    select_first_point(&mut h);
    open_entry(&mut h.app, 0, 4);
    h.settle();
    escape(&mut h);
    assert!(h.app.plugin_menu.dialogs.is_empty());
    assert_eq!(selected(&h), 1);
    escape(&mut h);
    assert_eq!(selected(&h), 0);
}

#[test]
fn clouds_picked_in_one_design_are_not_picked_in_another() {
    let mut h = harness();
    let first = h.app.session.doc.point_clouds[0].id;
    h.app.tree.picked_clouds = vec![first];
    h.app.tree.cloud_anchor = Some(first);
    let file = std::env::temp_dir().join(format!("plugin-mode-other-{}.xyz", std::process::id()));
    std::fs::write(&file, "0 0 0\n1 0 0\n").unwrap();
    crate::documents::open_tab(&mut h.app, solidcraft_engine::Session::default()).unwrap();
    h.app.run("pointcloud.insert", json!({"path": file, "units": "mm"})).unwrap();
    std::fs::remove_file(&file).unwrap();
    assert!(h.app.tree.picked_clouds.is_empty() && h.app.tree.cloud_anchor.is_none());
    crate::context_menu::toggle_visibility(&mut h.app);
    assert!(h.app.session.doc.point_clouds.iter().all(|c| c.visible));

    // Another document read into the same tab, whatever read it.
    h.settle();
    h.app.tree.picked_clouds = vec![h.app.session.doc.point_clouds[0].id];
    h.app.session.document_id = "another".into();
    h.frames(1);
    assert!(h.app.tree.picked_clouds.is_empty());
}

#[test]
fn a_cancel_that_cannot_put_every_cloud_back_says_so_and_stays() {
    let mut h = harness();
    open_entry(&mut h.app, 0, 0);
    h.settle();
    move_first(&mut h);
    let cloud = h.app.session.doc.point_clouds[0].id;
    h.app.run("pointcloud.delete", json!({"cloud": cloud})).unwrap();
    crate::plugin_mode::end(&mut h.app, End::Cancel);
    assert!(h.app.plugin_menu.mode.is_some());
    let said = h.app.status.as_ref().map(|s| s.0.clone()).unwrap_or_default();
    assert!(said.contains('A') && said.contains("Finish"), "{said}");
    crate::plugin_mode::end(&mut h.app, End::Finish);
    assert_over(&h);
}

#[test]
fn a_pick_entry_that_asks_for_the_sides_shows_which_cloud_is_left() {
    for asks in [false, true] {
        let mut h = harness();
        let mut pick = h.app.plugin_menu.listed[0].entries[1].clone();
        if asks {
            pick.input_schema["properties"]["sides"] = json!({"type":"array"});
        }
        h.app.plugin_menu.listed[0].entries[1] = pick;
        open_entry(&mut h.app, 0, 1);
        let clouds: Vec<_> = h.app.session.doc.point_clouds.iter().map(|c| c.id).collect();
        let sent = crate::plugin_cloud_pick::with_sides(&h.app, json!({"start": true}));
        assert_eq!(sent["sides"], if asks { json!(clouds) } else { serde_json::Value::Null });
    }
}

/// The registration mode with a cloud moved and `markers` picks shown, no run going.
fn picking(markers: usize) -> Harness {
    let mut h = harness();
    open_entry(&mut h.app, 0, 0);
    h.settle();
    h.frames(3);
    move_first(&mut h);
    show_markers(&mut h, markers);
    assert_eq!(crate::plugin_cloud_pick::pending(&h.app), (markers, 0));
    h
}

/// What the plugin's reply would leave on screen.
fn show_markers(h: &mut Harness, markers: usize) {
    let cloud = h.app.session.doc.point_clouds[0].id;
    let markers: Vec<_> = (0..markers).map(|k| json!({"cloud": cloud, "point": [0, 0, 0], "label": (k / 2 + 1).to_string()})).collect();
    crate::plugin_cloud_pick::absorb(&mut h.app, &json!({"ok": true, "result": {"result": {"markers": markers}}}));
}

fn escape_key(pressed: bool) -> egui::Event {
    egui::Event::Key { key: egui::Key::Escape, physical_key: None, pressed, repeat: false, modifiers: Default::default() }
}

#[test]
fn escape_takes_picks_back_one_at_a_time_before_it_cancels_the_mode() {
    // A pending point alone, a complete pair, and pairs with one pending.
    for markers in [1, 2, 5] {
        let mut h = picking(markers);
        h.frame_with(vec![escape_key(true)]);
        assert!(h.app.plugin_menu.mode.is_some(), "{markers}: the mode was cancelled");
        assert!(h.app.esc_handled);
        assert_eq!(x_of_first(&h), 100.0);
        h.frame_with(vec![escape_key(false)]);
    }
    let mut h = picking(0);
    escape(&mut h);
    assert_over(&h);
    assert_eq!(x_of_first(&h), 0.0);
}

#[test]
fn a_held_escape_acts_once() {
    let mut h = picking(2);
    h.frame_with(vec![escape_key(true)]);
    h.settle();
    // Held down: repeats arrive after the removal was answered and no pick is left.
    show_markers(&mut h, 0);
    for _ in 0..4 {
        h.frame_with(vec![escape_key(true)]);
    }
    assert!(h.app.plugin_menu.mode.is_some(), "the repeat cancelled the mode");
    h.frame_with(vec![escape_key(false)]);
    h.frame_with(vec![escape_key(true)]);
    h.settle();
    assert_over(&h);
}

#[test]
fn escape_waits_for_a_run_of_the_mode() {
    let mut h = picking(0);
    crate::plugin_cloud_pick::hold(&mut h.app);
    escape(&mut h);
    escape(&mut h);
    assert!(h.app.plugin_menu.mode.is_some());
    assert_eq!(crate::plugin_cloud_pick::pending(&h.app), (0, 1), "nothing else was queued");
}

#[test]
fn escape_meant_for_command_search_takes_no_pick_back() {
    let mut h = picking(2);
    h.app.start("ui.palette");
    h.settle();
    h.frames(3);
    assert!(h.app.ui.palette_open);
    h.frame_with(vec![escape_key(true)]);
    assert_eq!(crate::plugin_cloud_pick::pending(&h.app), (2, 0));
    h.frame_with(vec![escape_key(false)]);
    h.settle();
    assert!(!h.app.ui.palette_open && h.app.plugin_menu.mode.is_some());
}

#[test]
fn escape_takes_picks_back_with_pick_points_off_too() {
    let mut h = picking(2);
    // Pick Points pressed again: the picking ends, the picks stay.
    open_entry(&mut h.app, 0, 1);
    h.settle();
    assert!(h.app.plugin_menu.cloud_pick.is_none() && h.app.plugin_menu.mode.is_some());
    let cloud = h.app.session.doc.point_clouds[0].id;
    for left in [1, 0] {
        h.frame_with(vec![escape_key(true)]);
        assert!(h.app.plugin_menu.mode.is_some(), "{left}: the mode was cancelled");
        assert!(h.app.esc_handled);
        assert_eq!(x_of_first(&h), 100.0);
        let (_, waiting) = crate::plugin_mode::picks(&h.app);
        assert_eq!(waiting.len(), 1, "one removal is asked for");
        // What the plugin answers: the markers that are left.
        let markers: Vec<_> = (0..left).map(|_| json!({"cloud": cloud, "point": [0, 0, 0], "label": "1"})).collect();
        crate::plugin_cloud_pick::finished(&mut h.app, waiting[0], &json!({"ok": true, "result": {"result": {"markers": markers}}}));
        assert_eq!(crate::plugin_mode::picks(&h.app), (left, Vec::new()));
        h.frame_with(vec![escape_key(false)]);
        h.settle();
    }
    escape(&mut h);
    assert_over(&h);
    assert_eq!(x_of_first(&h), 0.0);
}

/// A run that ends the picking is not left awaited by the mode, nor one that nothing will answer:
/// Esc would wait for it for ever.
#[test]
fn an_answered_or_lost_run_of_the_mode_is_awaited_no_longer() {
    // The reply of the picking's own run says it is done.
    let mut h = picking(2);
    crate::plugin_cloud_pick::hold(&mut h.app);
    crate::plugin_cloud_pick::finished(&mut h.app, u64::MAX, &json!({"ok": true, "result": {"result": {"done": true}}}));
    assert!(h.app.plugin_menu.cloud_pick.is_none() && h.app.plugin_menu.mode.is_some());
    assert_eq!(crate::plugin_mode::picks(&h.app).1, Vec::<u64>::new());

    // The run asked for by Esc is dropped without a reply.
    let mut h = picking(2);
    open_entry(&mut h.app, 0, 1);
    h.settle();
    h.frame_with(vec![escape_key(true)]);
    assert_eq!(crate::plugin_mode::picks(&h.app).1.len(), 1);
    h.app.control_held.clear();
    h.frame_with(vec![escape_key(false)]);
    h.frames(3);
    assert_eq!(crate::plugin_mode::picks(&h.app).1, Vec::<u64>::new());
}

#[test]
fn a_mark_past_the_divider_is_cut_at_its_half_like_the_points() {
    let mut h = harness();
    open_entry(&mut h.app, 0, 0);
    h.settle();
    h.frames(3);
    assert!(h.app.docs.views.is_tiled());
    let cloud = h
        .app
        .session
        .doc
        .point_clouds
        .iter()
        .map(|c| c.id)
        .find(|id| !crate::plugin_cloud_pick::hidden_in_view(&h.app, *id))
        .unwrap();
    // The left half of a window twice as wide.
    let half = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(600.0, 600.0));
    let proj = crate::viewport::projection(&h.app, half);
    // One mark inside the half, one on the divider and one past it.
    let marks = [("1", half.center()), ("2", egui::pos2(half.right() - 2.0, 400.0)), ("3", egui::pos2(half.right() + 100.0, 200.0))];
    let markers: Vec<_> = marks
        .iter()
        .map(|(label, at)| {
            let (origin, direction) = proj.ray(*at);
            let p = origin + direction * 100.0;
            json!({"cloud": cloud, "point": [p.x, p.y, p.z], "label": label})
        })
        .collect();
    crate::plugin_cloud_pick::absorb(&mut h.app, &json!({"ok": true, "result": {"result": {"markers": markers}}}));

    let ctx = egui::Context::default();
    let screen = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(1200.0, 600.0));
    let input = egui::RawInput { screen_rect: Some(screen), ..Default::default() };
    let mut output = ctx.run_ui(input, |ui| {
        let painter = ui.ctx().layer_painter(egui::LayerId::background());
        crate::plugin_cloud_pick::paint(&h.app, &painter, &proj);
    });
    output.textures_delta.clear();

    let (mut rings, mut labels) = (Vec::new(), Vec::new());
    for clipped in &output.shapes {
        let visible = clipped.clip_rect.intersect(clipped.shape.visual_bounding_rect());
        if !visible.is_positive() {
            continue;
        }
        assert!(visible.right() <= half.right() + 0.5, "painted over the other half: {:?}", clipped.shape);
        match &clipped.shape {
            egui::Shape::Circle(circle) if circle.radius == 5.0 => rings.push(circle.center),
            egui::Shape::Text(text) => labels.push(text.galley.text().to_string()),
            _ => {}
        }
    }
    // Two rings of each mark in sight, the one on the divider cut.
    assert_eq!(rings.iter().filter(|c| c.distance(marks[0].1) < 1.0).count(), 2, "{rings:?}");
    assert_eq!(rings.iter().filter(|c| c.distance(marks[1].1) < 1.0).count(), 2, "{rings:?}");
    assert!(rings.iter().all(|c| c.distance(marks[2].1) > 1.0), "{rings:?}");
    assert!(labels.iter().any(|l| l == "1") && !labels.iter().any(|l| l == "3"), "{labels:?}");
}
