#![allow(clippy::unwrap_used, clippy::indexing_slicing)]

use std::time::Duration;

use serde_json::json;
use solidcraft_engine::doc::ids::ObjectId;

use crate::scenario::Harness;

/// Three clouds of three points, named A, B and C.
fn design() -> (Harness, Vec<ObjectId>) {
    let mut h = Harness::new();
    h.app.home.open = false;
    h.app.ui.show_browser = true;
    let file = std::env::temp_dir().join(format!("cloud-job-{}-{:?}.xyz", std::process::id(), std::thread::current().id()));
    std::fs::write(&file, "0 0 0\n10 0 0\n0 10 0\n").unwrap();
    for name in ["A", "B", "C"] {
        h.app.run("pointcloud.insert", json!({ "path": file, "name": name })).unwrap();
    }
    std::fs::remove_file(&file).unwrap();
    let ids = h.app.session.doc.point_clouds.iter().map(|c| c.id).collect();
    h.settle();
    (h, ids)
}

fn names(h: &Harness) -> String {
    h.app.session.doc.point_clouds.iter().map(|c| c.name.as_str()).collect()
}

fn wait(h: &mut Harness) {
    for _ in 0..2000 {
        h.frame_with(vec![]);
        if h.app.tree.cloud_job.is_none() {
            return;
        }
        std::thread::sleep(Duration::from_millis(5));
    }
    panic!("the job never ended");
}

fn row(name: &str) -> egui::Rect {
    crate::browser::drawn_rows().into_iter().find(|r| r.0 == name).unwrap().1
}

fn drag(h: &mut Harness, from: egui::Pos2, to: egui::Pos2) {
    let modifiers = egui::Modifiers::NONE;
    let button = |pos, pressed| egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed, modifiers };
    h.frame_with(vec![egui::Event::PointerMoved(from)]);
    h.frame_with(vec![button(from, true)]);
    for step in 1..=4 {
        h.frame_with(vec![egui::Event::PointerMoved(from + (to - from) * (step as f32 / 4.0))]);
    }
    h.frame_with(vec![button(to, false)]);
    h.frame_with(vec![]);
}

#[test]
fn clouds_are_dragged_to_another_place_in_the_browser() {
    let (mut h, ids) = design();
    let steps = h.app.session.undo.len();
    let (a, c) = (row("A"), row("C"));
    // Above A's middle: before it.
    drag(&mut h, c.center(), egui::pos2(a.center().x, a.top() + 2.0));
    assert_eq!((names(&h).as_str(), h.app.session.undo.len()), ("CAB", steps + 1));
    h.app.run("edit.undo", json!({})).unwrap();
    assert_eq!(names(&h), "ABC");
    h.settle();

    // Two picked go together past the last row, in their own order.
    h.app.tree.picked_clouds = vec![ids[1], ids[0]];
    let (a, c) = (row("A"), row("C"));
    drag(&mut h, a.center(), egui::pos2(c.center().x, c.bottom() - 2.0));
    assert_eq!(names(&h), "CAB");
    h.app.run("edit.undo", json!({})).unwrap();
    h.settle();

    // A release away from the folder moves nothing.
    let a = row("A");
    drag(&mut h, a.center(), egui::pos2(a.center().x + 600.0, a.center().y));
    assert_eq!(names(&h), "ABC");
}

#[test]
fn the_menu_offers_merge_on_two_or_more_picked_clouds_in_browser_order() {
    let (mut h, ids) = design();
    let merge = |h: &Harness, id| crate::browser::point_cloud_items(&h.app, id).into_iter().find(|i| i.id == "ui.mergePointClouds");
    h.app.tree.picked_clouds = vec![ids[2]];
    assert!(merge(&h, ids[2]).is_none());
    h.app.tree.picked_clouds = vec![ids[2], ids[0]];
    assert!(merge(&h, ids[1]).is_none(), "the row clicked is not among the picked");
    let item = merge(&h, ids[0]).unwrap();
    crate::context_menu::run_item(&mut h.app, &item, egui::Pos2::ZERO);
    let dialog = h.app.tree.cloud_merge.as_ref().unwrap();
    assert_eq!(dialog.chosen, [ids[0], ids[2]]);
}

#[test]
fn a_merge_runs_off_the_window_thread_as_one_undo_step_and_cancel_changes_nothing() {
    let (mut h, ids) = design();
    h.app.apply_off_thread = Some(Duration::ZERO);
    let steps = h.app.session.undo.len();
    h.app.tree.picked_clouds = ids[..2].to_vec();

    h.app.start("pointcloud.merge");
    crate::point_cloud_merge_ui::run(&mut h.app);
    assert_eq!(names(&h), "ABC", "not merged on the window thread");
    h.app.tree.cloud_job.as_ref().unwrap().cancel();
    wait(&mut h);
    assert_eq!((names(&h).as_str(), h.app.session.undo.len()), ("ABC", steps));

    h.app.tree.picked_clouds = ids[..2].to_vec();
    h.app.start("pointcloud.merge");
    crate::point_cloud_merge_ui::run(&mut h.app);
    wait(&mut h);
    assert_eq!(names(&h), "ABCMerged", "{:?}", h.app.status);
    assert_eq!(h.app.session.undo.len(), steps + 1);
    h.app.run("edit.undo", json!({})).unwrap();
    assert_eq!(names(&h), "ABC");
    assert!(h.app.session.doc.point_clouds.iter().all(|c| c.visible));
}

#[test]
fn an_export_runs_off_the_window_thread() {
    let (mut h, _) = design();
    h.app.apply_off_thread = Some(Duration::ZERO);
    let path = std::env::temp_dir().join(format!("cloud-job-out-{}.xyz", std::process::id()));
    let _ = std::fs::remove_file(&path);
    let steps = h.app.session.undo.len();
    let got = std::rc::Rc::new(std::cell::RefCell::new(None));
    let into = got.clone();
    super::start(&mut h.app, "pointcloud.export", json!({ "path": path }), "Export".into(), Box::new(move |_, r| *into.borrow_mut() = Some(r)));
    wait(&mut h);
    let reply = got.borrow_mut().take().unwrap().unwrap();
    assert_eq!(reply["files"][0]["points"], 9);
    assert!(path.is_file());
    assert_eq!(h.app.session.undo.len(), steps);
    std::fs::remove_file(&path).unwrap();
}

#[test]
fn an_insert_names_what_the_file_lacks() {
    let h = Harness::new();
    let said = super::insert_notice(&h.app, &json!({"cloud": 7, "name": "scan", "missing": ["normals"], "warnings": []})).unwrap();
    assert!(said.contains("scan") && said.contains("normals"), "{said}");
    assert!(super::insert_notice(&h.app, &json!({"cloud": 7, "name": "scan"})).is_none());
}

#[test]
fn an_agents_long_cloud_commands_compute_ahead_and_those_of_the_selection_do_not() {
    use crate::control_job::computes_ahead;
    for id in ["pointcloud.merge", "pointcloud.normals"] {
        assert!(computes_ahead(id, &json!({"clouds": ["a", "b"]})), "{id}");
    }
    for id in ["pointcloud.select", "pointcloud.apply_selection", "pointcloud.export"] {
        assert!(!computes_ahead(id, &json!({})), "{id}");
    }
}

#[test]
fn a_job_survives_another_design_being_shown() {
    let (mut h, ids) = design();
    h.app.apply_off_thread = Some(Duration::ZERO);
    let path = std::env::temp_dir().join(format!("cloud-job-switch-{}.xyz", std::process::id()));
    let _ = std::fs::remove_file(&path);
    let got = std::rc::Rc::new(std::cell::RefCell::new(None));
    let into = got.clone();
    super::start(&mut h.app, "pointcloud.export", json!({ "path": path }), "Export".into(), Box::new(move |_, r| *into.borrow_mut() = Some(r)));
    crate::documents::open_tab(&mut h.app, solidcraft_engine::Session::default()).unwrap();
    wait(&mut h);
    assert_eq!(got.borrow_mut().take().unwrap().unwrap()["files"][0]["points"], 9);
    assert!(path.is_file());
    std::fs::remove_file(&path).unwrap();

    // A merge ends on its own design, never on the one shown meanwhile.
    crate::documents::switch(&mut h.app, 0);
    h.settle();
    h.app.tree.picked_clouds = ids[..2].to_vec();
    h.app.start("pointcloud.merge");
    crate::point_cloud_merge_ui::run(&mut h.app);
    crate::documents::switch(&mut h.app, 1);
    for _ in 0..50 {
        h.frame_with(vec![]);
        std::thread::sleep(Duration::from_millis(5));
    }
    assert!(h.app.tree.cloud_job.is_some() && h.app.session.doc.point_clouds.is_empty(), "{:?}", h.app.status);
    crate::documents::switch(&mut h.app, 0);
    wait(&mut h);
    assert_eq!(names(&h), "ABCMerged", "{:?}", h.app.status);
}
