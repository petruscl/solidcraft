//! The brush, the pieces panel and Space over the selection tools.
#![allow(clippy::unwrap_used, clippy::indexing_slicing)]

use serde_json::{Value, json};

use crate::plugin_menu::open_entry;
use crate::plugin_menu::tests::{entry, listed};
use crate::scenario::Harness;

/// A design with a plate of points and a plugin with a brush, a polygon and a pieces entry.
fn harness() -> Harness {
    let mut h = Harness::new();
    let file = std::env::temp_dir().join(format!("cloud-tools-{}-{:?}.xyz", std::process::id(), std::thread::current().id()));
    let text: String = (0..1600).map(|i| format!("{} {} 0\n", i % 40, i / 40)).collect();
    std::fs::write(&file, text).unwrap();
    h.app.run("pointcloud.insert", json!({"path": file, "units": "mm", "name": "A"})).unwrap();
    std::fs::remove_file(&file).unwrap();
    let mut brush = entry("brush", "edit", json!([]));
    brush.input_schema = json!({"type":"object","x-solidcraft-cloud-area":"brush","properties":{"area":{"type":"object"}}});
    let mut polygon = entry("polygon", "edit", json!([]));
    polygon.input_schema = json!({"type":"object","x-solidcraft-cloud-area":"polygon","properties":{"area":{"type":"object"}}});
    let mut pieces = entry("pieces", "edit", json!([]));
    pieces.input_schema = json!({"type":"object","x-solidcraft-cloud-pieces":true,"properties":{"pieces":{"type":"object"}}});
    let mut rectangle = entry("rectangle", "edit", json!([]));
    rectangle.input_schema = json!({"type":"object","x-solidcraft-cloud-area":"rectangle","properties":{"area":{"type":"object"}}});
    let mut erase = entry("erase", "edit", json!([]));
    erase.input_schema = json!({"type":"object","x-solidcraft-dialog":false});
    h.app.plugin_menu.listed = vec![listed("tools", vec![brush, polygon, pieces, rectangle, erase])];
    h.app.plugin_menu.loaded = true;
    h.app.home.open = false;
    h.settle();
    h.app.start("view.fit");
    h.settle();
    h
}

/// The entry's parameters of the run queued last, taking it off the queue.
fn sent(h: &mut Harness) -> Option<Value> {
    h.app.control_held.pop_back().map(|r| r.params["params"]["params"].clone())
}

fn button(at: egui::Pos2, pressed: bool, modifiers: egui::Modifiers) -> egui::Event {
    egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed, modifiers }
}

fn space(pressed: bool) -> egui::Event {
    egui::Event::Key { key: egui::Key::Space, physical_key: None, pressed, repeat: false, modifiers: Default::default() }
}

fn view(h: &Harness) -> [f64; 16] {
    crate::plugin_cloud_pick::view_of(&crate::viewport::projection(&h.app, h.app.viewport.rect.unwrap()))
}

/// Presses at `from`, moves to `to` and releases; the release frame is the last.
fn drag(h: &mut Harness, from: egui::Pos2, to: egui::Pos2, modifiers: egui::Modifiers) {
    h.frame_with_modifiers(vec![egui::Event::PointerMoved(from)], modifiers);
    h.frame_with_modifiers(vec![button(from, true, modifiers)], modifiers);
    for step in 1..=4 {
        h.frame_with_modifiers(vec![egui::Event::PointerMoved(from + (to - from) * (step as f32 / 4.0))], modifiers);
    }
    h.frame_with_modifiers(vec![button(to, false, modifiers)], modifiers);
}

#[test]
fn a_brush_stroke_adds_what_it_covers_and_ctrl_takes_it_out() {
    let mut h = harness();
    open_entry(&mut h.app, 0, 0);
    h.settle();
    let middle = h.app.viewport.rect.unwrap().center();
    drag(&mut h, middle, middle + egui::vec2(60.0, 0.0), Default::default());
    let area = sent(&mut h).expect("a stroke runs the entry")["area"].clone();
    assert_eq!(area["op"], "add", "{area}");
    assert!(area["path"].as_array().unwrap().len() > 1, "{area}");
    assert_eq!(area["radius"], 18.0);
    // What is sent is what the command takes, and the points under the stroke are taken.
    let out = h.app.run("pointcloud.select", area).unwrap();
    assert!(out["selected"].as_u64().unwrap() > 0, "{out}");
    h.settle();
    drag(&mut h, middle, middle + egui::vec2(60.0, 0.0), egui::Modifiers { ctrl: true, command: true, ..Default::default() });
    assert_eq!(sent(&mut h).unwrap()["area"]["op"], "subtract");
}

#[test]
fn space_moves_the_view_under_a_selection_tool_and_keeps_the_selection() {
    let mut h = harness();
    open_entry(&mut h.app, 0, 0);
    h.settle();
    h.app.run("pointcloud.select", json!({"box": [[-1, -1, -1], [5, 5, 1]]})).unwrap();
    let selected = h.app.session.cloud_selection.count(&h.app.session.doc.point_clouds);
    let before = view(&h);
    let middle = h.app.viewport.rect.unwrap().center();
    h.frame_with(vec![space(true)]);
    drag(&mut h, middle, middle + egui::vec2(80.0, 40.0), Default::default());
    assert!(sent(&mut h).is_none(), "the drag moved the view, it painted nothing");
    h.frame_with(vec![space(false)]);
    h.settle();
    assert_ne!(view(&h), before, "the view moved");
    assert_eq!(h.app.session.cloud_selection.count(&h.app.session.doc.point_clouds), selected);
    assert!(h.app.plugin_menu.cloud_pick.is_some(), "the tool stays on");

    // Nor does a click place a polygon's corner while Space is held.
    open_entry(&mut h.app, 0, 1);
    h.settle();
    let click = |h: &mut Harness| {
        h.frame_with(vec![egui::Event::PointerMoved(middle)]);
        h.frame_with(vec![button(middle, true, Default::default())]);
        h.frame_with(vec![button(middle, false, Default::default())]);
    };
    h.frame_with(vec![space(true)]);
    click(&mut h);
    assert!(!crate::plugin_cloud_pick::drawing(&h.app));
    h.frame_with(vec![space(false)]);
    h.settle();
    click(&mut h);
    assert!(crate::plugin_cloud_pick::drawing(&h.app));
}

#[test]
fn the_pieces_panel_runs_the_entry_with_what_it_shows_one_run_at_a_time() {
    let mut h = harness();
    crate::plugin_menu::open_entry(&mut h.app, 0, 2);
    let first = sent(&mut h).expect("the pieces are listed when the tool starts")["pieces"].clone();
    assert_eq!(first["mode"], "clicked");
    assert!(first["gap"].is_null() && first["seeds"].as_array().unwrap().is_empty(), "{first}");
    // Nothing else is queued before the answer.
    crate::plugin_cloud_pick::hold(&mut h.app);
    let mut pieces = crate::plugin_cloud_tools::Pieces::default();
    pieces.absorb(&json!({"gap": 2.5, "suggested_gap": 3.0, "total": 4, "selected": 0}));
    assert_eq!((pieces.gap, pieces.found), (Some(2.5), Some((4, 0))));
    let cloud = h.app.session.doc.point_clouds[0].id;
    let session = &h.app.session;
    let click = |pieces: &mut crate::plugin_cloud_tools::Pieces, index, add| {
        pieces.click(&session.doc.point_clouds[0], &session.cloud_selection, index, add, false)
    };
    click(&mut pieces, 7, false);
    click(&mut pieces, 9, true);
    let params = pieces.params(&h.app)["pieces"].clone();
    assert_eq!(params["gap"], 2.5);
    assert_eq!(params["seeds"], json!([{"cloud": cloud, "point_index": 7, "op": "replace"}, {"cloud": cloud, "point_index": 9, "op": "add"}]));
    click(&mut pieces, 3, false);
    assert_eq!(pieces.params(&h.app)["pieces"]["seeds"].as_array().unwrap().len(), 1, "a plain click starts over");
    pieces.take = crate::plugin_cloud_tools::Take::Smaller;
    assert_eq!(pieces.params(&h.app)["pieces"]["smaller_than"], 100);
}

/// Answers the run queued last as the plugin would, and returns what it was sent.
fn answer(h: &mut Harness) -> Value {
    let request = h.app.control_held.pop_back().expect("a run is queued");
    let sent = request.params["params"]["params"]["pieces"].clone();
    let mut params = json!({"seeds": sent["seeds"]});
    if !sent["gap"].is_null() {
        params["gap"] = sent["gap"].clone();
    }
    let out = h.app.session.execute("pointcloud.components", &params).unwrap();
    let pieces = json!({"gap": out["gap"], "suggested_gap": out["suggested_gap"], "total": out["total"], "selected": out["selected"]});
    request.reply.send(json!({"ok": true, "result": {"result": {"pieces": pieces}}})).unwrap();
    h.frame_with(vec![]);
    sent
}

/// The pieces tool over the plate and, beside it, two rows of points 3 mm apart.
fn two_rows() -> (Harness, solidcraft_engine::doc::ids::ObjectId) {
    let mut h = harness();
    let file = std::env::temp_dir().join(format!("cloud-rows-{}-{:?}.xyz", std::process::id(), std::thread::current().id()));
    let text: String = (0..20).map(|i| format!("{} 0 0\n", if i < 10 { 60 + i } else { 62 + i })).collect();
    std::fs::write(&file, text).unwrap();
    h.app.run("pointcloud.insert", json!({"path": file, "units": "mm", "name": "rows"})).unwrap();
    std::fs::remove_file(&file).unwrap();
    open_entry(&mut h.app, 0, 2);
    answer(&mut h);
    let rows = h.app.session.doc.point_clouds[1].id;
    crate::plugin_cloud_pick::change_pieces(&mut h.app, |p| p.gap = Some(1.5));
    answer(&mut h);
    (h, rows)
}

fn count(h: &Harness) -> usize {
    h.app.session.cloud_selection.count(&h.app.session.doc.point_clouds)
}

fn gap(h: &mut Harness, gap: f32) {
    crate::plugin_cloud_pick::change_pieces(&mut h.app, |p| p.gap = Some(gap));
}

#[test]
fn a_shift_click_is_worked_out_again_from_the_selection_before_it() {
    let (mut h, rows) = two_rows();
    h.app.run("pointcloud.select", json!({"box": [[-1, -1, -1], [4, 0.5, 1]]})).unwrap();
    assert_eq!(count(&h), 5);
    h.frame_with(vec![]);
    crate::plugin_cloud_pick::piece_clicked(&mut h.app, rows, 0, true, false);
    answer(&mut h);
    assert_eq!(count(&h), 15);
    // A wider gap joins the rows; back again, only the row clicked is left beside what was there.
    gap(&mut h, 4.0);
    answer(&mut h);
    assert_eq!(count(&h), 25);
    gap(&mut h, 1.5);
    answer(&mut h);
    assert_eq!(count(&h), 15);
}

#[test]
fn clicks_past_twenty_are_all_worked_out_again() {
    let (mut h, rows) = two_rows();
    let plate = h.app.session.doc.point_clouds[0].id;
    crate::plugin_cloud_pick::piece_clicked(&mut h.app, rows, 0, false, false);
    answer(&mut h);
    for i in 0..25 {
        crate::plugin_cloud_pick::piece_clicked(&mut h.app, plate, i, true, false);
        answer(&mut h);
    }
    gap(&mut h, 1.4);
    assert_eq!(answer(&mut h)["seeds"].as_array().unwrap().len(), 26);
    assert_eq!(count(&h), 1610);
}

#[test]
fn erasing_or_undoing_forgets_the_clicked_pieces_and_nothing_is_sent_on_its_own() {
    for undo in [false, true] {
        let (mut h, rows) = two_rows();
        crate::plugin_cloud_pick::piece_clicked(&mut h.app, rows, 0, false, false);
        answer(&mut h);
        h.app.run("pointcloud.apply_selection", json!({"action": "erase"})).unwrap();
        h.frame_with(vec![]);
        if undo {
            // The points are those clicked again, and stay forgotten.
            h.app.run("edit.undo", json!({})).unwrap();
            h.frame_with(vec![]);
        }
        assert!(sent(&mut h).is_none(), "nothing is sent on its own");
        gap(&mut h, 4.0);
        let next = answer(&mut h);
        assert_eq!(next["seeds"], json!([]), "undo: {undo}");
        assert_eq!(count(&h), 0);
    }
}

#[test]
fn a_change_waiting_behind_a_run_is_not_sent_after_an_erase() {
    let (mut h, rows) = two_rows();
    crate::plugin_cloud_pick::piece_clicked(&mut h.app, rows, 0, false, false);
    gap(&mut h, 4.0);
    h.app.run("pointcloud.apply_selection", json!({"action": "erase"})).unwrap_err();
    let request = h.app.control_held.pop_back().unwrap();
    h.app.run("pointcloud.select", json!({"box": [[59, -1, -1], [70, 1, 1]]})).unwrap();
    h.app.run("pointcloud.apply_selection", json!({"action": "erase"})).unwrap();
    h.frame_with(vec![]);
    request.reply.send(json!({"ok": true, "result": {"result": {}}})).unwrap();
    h.frame_with(vec![]);
    assert!(sent(&mut h).is_none(), "the waiting change was for points that are gone");
}

#[test]
fn buttons_that_act_on_the_selection_wait_for_the_pieces() {
    let (mut h, rows) = two_rows();
    let erase = |h: &mut Harness| {
        h.app.status = None;
        let held = h.app.control_held.len();
        open_entry(&mut h.app, 0, 4);
        let ran = h.app.control_held.len() > held;
        if ran {
            h.app.control_held.pop_back();
        }
        ran
    };
    crate::plugin_cloud_pick::piece_clicked(&mut h.app, rows, 0, false, false);
    let run = h.app.control_held.pop_back().unwrap();
    assert!(!erase(&mut h), "a run is under way");
    assert!(h.app.status.as_ref().is_some_and(|s| s.2 && s.0.contains("still being worked out")), "{:?}", h.app.status);
    assert!(h.app.plugin_menu.cloud_pick.is_some(), "the tool stays on");
    h.frame_with(vec![]);
    assert!(h.widget("Finding pieces…").is_some(), "the card says it is working");
    // A change waits behind the run: still blocked after its answer.
    gap(&mut h, 4.0);
    assert!(sent(&mut h).is_none(), "one run at a time");
    run.reply.send(json!({"ok": true, "result": {"result": {}}})).unwrap();
    h.frame_with(vec![]);
    assert!(!erase(&mut h), "the waiting change was sent");
    answer(&mut h);
    assert!(erase(&mut h), "with the result shown the button acts");
}

/// A point of the view with nothing under it.
fn empty(h: &Harness) -> egui::Pos2 {
    let rect = h.app.viewport.rect.unwrap();
    rect.center() + egui::vec2(-rect.width() * 0.35, rect.height() * 0.25)
}

const CTRL: egui::Modifiers = egui::Modifiers { alt: false, ctrl: true, shift: false, mac_cmd: false, command: true };

#[test]
fn ctrl_dragged_from_empty_space_takes_points_out_with_an_area_tool() {
    let mut h = harness();
    let from = empty(&h);
    let to = h.app.viewport.rect.unwrap().center();
    // Without a tool it orbits, as before.
    let before = view(&h);
    drag(&mut h, from, to, CTRL);
    h.settle();
    assert_ne!(view(&h), before);
    h.app.start("view.fit");
    h.settle();
    for tool in [0, 3] {
        open_entry(&mut h.app, 0, tool);
        h.settle();
        let before = view(&h);
        drag(&mut h, from, to, CTRL);
        let area = sent(&mut h).unwrap_or_else(|| panic!("tool {tool} selected nothing"));
        assert_eq!(area["area"]["op"], "subtract", "{area}");
        h.settle();
        assert_eq!(view(&h), before, "tool {tool} moved the view");
    }
    // A polygon has no drag of its own: Ctrl still orbits.
    open_entry(&mut h.app, 0, 1);
    h.settle();
    let before = view(&h);
    drag(&mut h, from, to, CTRL);
    h.settle();
    assert_ne!(view(&h), before);
}

#[test]
fn space_pressed_during_a_stroke_ends_it_where_it_was() {
    let mut h = harness();
    open_entry(&mut h.app, 0, 0);
    h.settle();
    let middle = h.app.viewport.rect.unwrap().center();
    let to = |x: f32| middle + egui::vec2(x, 0.0);
    h.frame_with(vec![egui::Event::PointerMoved(middle)]);
    h.frame_with(vec![button(middle, true, Default::default())]);
    h.frame_with(vec![egui::Event::PointerMoved(to(30.0))]);
    h.frame_with(vec![egui::Event::PointerMoved(to(60.0))]);
    h.frame_with(vec![space(true)]);
    let area = sent(&mut h).expect("what was painted is selected")["area"].clone();
    let path = area["path"].to_string();
    h.frame_with(vec![egui::Event::PointerMoved(to(200.0))]);
    h.frame_with(vec![space(false)]);
    h.frame_with(vec![egui::Event::PointerMoved(to(260.0))]);
    h.frame_with(vec![button(to(260.0), false, Default::default())]);
    assert!(sent(&mut h).is_none(), "the rest of the drag paints nothing, after {path}");

    // A rectangle half drawn is dropped.
    open_entry(&mut h.app, 0, 3);
    h.settle();
    h.frame_with(vec![egui::Event::PointerMoved(middle)]);
    h.frame_with(vec![button(middle, true, Default::default())]);
    h.frame_with(vec![egui::Event::PointerMoved(to(60.0))]);
    h.frame_with(vec![space(true)]);
    h.frame_with(vec![button(to(60.0), false, Default::default())]);
    h.frame_with(vec![space(false)]);
    assert!(sent(&mut h).is_none());
}

#[test]
fn a_brush_stroke_in_perspective_takes_the_points_under_it() {
    let mut h = harness();
    h.app.run("view.perspective", json!({"enabled": true})).unwrap();
    h.app.run("view.isometric", json!({})).unwrap();
    h.app.start("view.fit");
    h.settle();
    open_entry(&mut h.app, 0, 0);
    h.settle();
    let middle = h.app.viewport.rect.unwrap().center();
    drag(&mut h, middle, middle + egui::vec2(60.0, 0.0), Default::default());
    let area = sent(&mut h).unwrap()["area"].clone();
    assert!(h.app.run("pointcloud.select", area).unwrap()["selected"].as_u64().unwrap() > 0);
    // Every point taken projects within the brush of the stroke, and the one under its middle is in.
    let proj = crate::viewport::projection(&h.app, h.app.viewport.rect.unwrap());
    let cloud = &h.app.session.doc.point_clouds[0];
    let marked = &h.app.session.cloud_selection.of(cloud).unwrap().marked;
    for (k, m) in marked.iter().enumerate() {
        let at = proj.to_screen(cloud.world_point(k).unwrap()).unwrap();
        let from = egui::pos2(at.x.clamp(middle.x, middle.x + 60.0), middle.y);
        let off = at.distance(from);
        assert!(!*m || off <= 19.0, "point {k} is {off} px from the stroke");
        assert!(*m || off >= 17.0, "point {k} was missed, {off} px from the stroke");
    }
}

#[test]
fn plus_and_minus_size_the_brush_while_it_is_on_and_zoom_otherwise() {
    let mut h = harness();
    h.settle();
    let ctx = egui::Context::default();
    let press = |h: &mut Harness, key: egui::Key, repeat: bool| {
        assert!(crate::navigation::view_key(&mut h.app, &ctx, key, egui::Modifiers::NONE, repeat), "{key:?}");
    };
    let start = crate::plugin_cloud_tools::radius(&h.app);
    // Without the brush the keys are the view's zoom.
    let distance = h.app.cam.distance;
    press(&mut h, egui::Key::Plus, false);
    h.settle();
    assert_eq!(crate::plugin_cloud_tools::radius(&h.app), start);
    assert!(h.app.cam.distance < distance, "{} {distance}", h.app.cam.distance);

    open_entry(&mut h.app, 0, 0);
    h.settle();
    let distance = h.app.cam.distance;
    press(&mut h, egui::Key::Plus, false);
    let larger = crate::plugin_cloud_tools::radius(&h.app);
    assert!(larger > start);
    press(&mut h, egui::Key::Equals, true);
    assert!(crate::plugin_cloud_tools::radius(&h.app) > larger, "held, it repeats");
    press(&mut h, egui::Key::Minus, false);
    assert_eq!(crate::plugin_cloud_tools::radius(&h.app), larger);
    for _ in 0..100 {
        press(&mut h, egui::Key::Minus, true);
    }
    assert_eq!(crate::plugin_cloud_tools::radius(&h.app), *crate::plugin_cloud_tools::RADIUS.start());
    for _ in 0..100 {
        press(&mut h, egui::Key::Equals, true);
    }
    assert_eq!(crate::plugin_cloud_tools::radius(&h.app), *crate::plugin_cloud_tools::RADIUS.end());
    h.settle();
    assert_eq!(h.app.cam.distance, distance, "the view did not zoom");
    press(&mut h, egui::Key::PageUp, false);
    h.settle();
    assert!(h.app.cam.distance < distance, "PageUp still zooms");
}

#[test]
fn the_cards_stand_above_the_navigation_bar_and_clear_of_one_another() {
    let mut h = harness();
    let cloud = h.app.session.doc.point_clouds[0].id;
    for (width, height) in [(1600, 1000), (900, 620)] {
        h.call("ui.resize", json!({"width": width, "height": height}));
        for entry in [0, 2] {
            open_entry(&mut h.app, 0, entry);
            h.step(&json!({"frames": 6})).unwrap();
            let view = h.app.viewport.rect.unwrap();
            let bar = crate::canvas::nav_bar_in(&h.ctx, view).expect("the bar is drawn");
            let card = crate::point_cloud_room::drawn(&h.ctx, crate::point_cloud_room::TOOL_CARD).expect("the card is drawn");
            assert!(!card.intersects(bar), "{width}x{height}: card {card:?} over the bar {bar:?}");
            assert!(view.expand(1.0).contains_rect(card), "{width}x{height}: card {card:?} outside {view:?}");
        }
        // The filter notice and the fit panel keep clear too.
        h.app.run("pointcloud.edit", json!({"cloud": cloud, "filters": [{"property": "x", "range": [1, 99999]}]})).unwrap();
        h.app.run("pointcloud.select", json!({"box": [[-1e6, -1e6, -1e6], [1e6, 1e6, 1e6]]})).unwrap();
        crate::point_cloud_fit_ui::open(&mut h.app, "circle");
        h.step(&json!({"frames": 8})).unwrap();
        let view = h.app.viewport.rect.unwrap();
        let bar = crate::canvas::nav_bar_in(&h.ctx, view).unwrap();
        let notice = crate::point_cloud_room::drawn(&h.ctx, crate::point_cloud_room::NOTICE).expect("the notice is drawn");
        let tool = crate::point_cloud_room::drawn(&h.ctx, crate::point_cloud_room::TOOL_CARD).unwrap();
        let id = egui::Id::unique(("point_cloud_fit", h.ctx.viewport_id()));
        let fit = h.ctx.memory(|m| m.area_rect(id)).expect("the fit panel is drawn");
        for (name, card) in [("notice", notice), ("fit panel", fit)] {
            assert!(!card.intersects(bar), "{width}x{height}: {name} {card:?} over the bar {bar:?}");
        }
        assert!(!notice.intersects(tool), "{notice:?} {tool:?}");
        assert!(!fit.intersects(tool), "{width}x{height}: {fit:?} over {tool:?}");
        h.app.tree.cloud_fit = None;
        h.app.run("edit.undo", json!({})).unwrap();
    }
}
