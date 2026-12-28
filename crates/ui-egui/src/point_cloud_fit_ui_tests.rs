#![allow(clippy::unwrap_used)]

use cad_geom::det::DetMath;
use std::time::Duration;

use serde_json::json;

use crate::scenario::Harness;

/// A harness with a flat plate inserted as a cloud.
fn with_plate(test: &str) -> Harness {
    let mut h = Harness::new();
    let dir = std::env::temp_dir().join(format!("solidcraft-fit-ui-{test}-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("plate.xyz");
    let points: String = (0..400).map(|i| format!("{} {} 2\n", i % 20, i / 20)).collect();
    std::fs::write(&file, points).unwrap();
    h.app.run("pointcloud.insert", json!({ "path": file, "units": "mm", "center": false })).unwrap();
    std::fs::remove_dir_all(&dir).ok();
    h
}

fn select_all(h: &mut Harness) {
    h.app.run("pointcloud.select", json!({"box": [[-99, -99, -99], [99, 99, 99]]})).unwrap();
}

fn frames(h: &mut Harness, n: u32) {
    h.step(&json!({ "frames": n })).unwrap();
}

#[test]
fn with_nothing_selected_it_says_how_to_select_and_opens_nothing() {
    let mut h = with_plate("none");
    super::open(&mut h.app, "plane");
    assert!(h.app.tree.cloud_fit.is_none());
}

#[test]
fn the_fit_is_shown_before_anything_is_made_and_create_makes_it() {
    let mut h = with_plate("create");
    select_all(&mut h);
    let features = h.app.session.doc.features.len();
    super::open(&mut h.app, "plane");
    frames(&mut h, 4);
    let panel = h.app.tree.cloud_fit.as_ref().unwrap();
    let result = panel.result.as_ref().unwrap_or_else(|| panic!("{:?}", panel.error));
    assert_eq!(result["points_used"], 400);
    assert_eq!(h.app.session.doc.features.len(), features, "nothing is made by looking");
    h.step(&json!({"widget": "Create Plane"})).unwrap();
    frames(&mut h, 4);
    assert_eq!(h.app.session.doc.features.len(), features + 1);
    let made = h.app.tree.cloud_fit.as_ref().unwrap().made.clone().unwrap();
    assert!(made.starts_with("Fit Plane 1 (RMS"), "{made}");
    h.app.run("edit.undo", json!({})).unwrap();
    assert_eq!(h.app.session.doc.features.len(), features, "one undo takes it back");
}

#[test]
fn a_new_selection_is_fitted_again_and_the_residual_is_colored() {
    let mut h = with_plate("again");
    select_all(&mut h);
    super::open(&mut h.app, "plane");
    frames(&mut h, 4);
    h.app.run("pointcloud.select", json!({"box": [[-99, -99, -99], [9.5, 99, 99]]})).unwrap();
    frames(&mut h, 4);
    assert_eq!(h.app.tree.cloud_fit.as_ref().unwrap().result.as_ref().unwrap()["points_used"], 200);
    assert!(!super::shows_distances(&h.app));
    h.step(&json!({"widget": "Show Residual"})).unwrap();
    frames(&mut h, 4);
    assert!(super::shows_distances(&h.app));
    assert!(h.app.session.doc.point_clouds[0].deviation_colors().is_some());
    h.step(&json!({"widget": "Close"})).unwrap();
    assert!(h.app.tree.cloud_fit.is_none());
}

#[test]
fn a_refusal_is_shown_and_off_the_window_thread_the_answer_arrives() {
    let mut h = with_plate("off");
    h.app.apply_off_thread = Some(Duration::ZERO);
    select_all(&mut h);
    super::open(&mut h.app, "cylinder");
    for _ in 0..200 {
        frames(&mut h, 2);
        if h.app.tree.cloud_job.is_none() && h.app.tree.cloud_fit.as_ref().is_some_and(|p| p.error.is_some()) {
            break;
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    let panel = h.app.tree.cloud_fit.as_ref().unwrap();
    assert!(panel.result.is_none());
    assert!(panel.error.as_deref().is_some_and(|e| e.contains("plane")), "{:?}", panel.error);
    // And an element made off the window thread is one undo step.
    super::open(&mut h.app, "plane");
    for _ in 0..200 {
        frames(&mut h, 2);
        if h.app.tree.cloud_fit.as_ref().is_some_and(|p| p.result.is_some()) && h.app.tree.cloud_job.is_none() {
            break;
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    let features = h.app.session.doc.features.len();
    h.step(&json!({"widget": "Create Plane"})).unwrap();
    for _ in 0..200 {
        frames(&mut h, 2);
        if h.app.session.doc.features.len() > features && h.app.tree.cloud_job.is_none() {
            break;
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    assert_eq!(h.app.session.doc.features.len(), features + 1);
    h.app.run("edit.undo", json!({})).unwrap();
    assert_eq!(h.app.session.doc.features.len(), features);
}

fn panel(h: &Harness) -> &super::Panel {
    h.app.tree.cloud_fit.as_ref().unwrap()
}

fn until_answered(h: &mut Harness) {
    for _ in 0..300 {
        frames(h, 2);
        if h.app.tree.cloud_job.is_none() && panel(h).asked.as_ref() == Some(&super::key(&h.app, panel(h))) {
            return;
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    panic!("the fit was not answered");
}

fn select_left(h: &mut Harness) {
    h.app.run("pointcloud.select", json!({"box": [[-99, -99, -99], [9.5, 99, 99]]})).unwrap();
}

#[test]
fn a_canceled_fit_of_a_new_selection_leaves_no_earlier_result_to_create_from() {
    let mut h = with_plate("cancel");
    select_all(&mut h);
    super::open(&mut h.app, "plane");
    frames(&mut h, 4);
    assert!(panel(&h).result.is_some());
    h.app.apply_off_thread = Some(Duration::ZERO);
    select_left(&mut h);
    super::ask(&mut h.app, &[]);
    h.app.tree.cloud_job.as_ref().unwrap().cancel();
    until_answered(&mut h);
    assert!(panel(&h).result.is_none());
    h.app.apply_off_thread = None;
    h.step(&json!({"widget": "Fit Again"})).unwrap();
    frames(&mut h, 4);
    assert_eq!(panel(&h).result.as_ref().unwrap()["points_used"], 200);
}

#[test]
fn a_selection_changed_while_a_fit_runs_is_fitted_after_it() {
    let mut h = with_plate("meanwhile");
    select_all(&mut h);
    super::open(&mut h.app, "plane");
    frames(&mut h, 4);
    h.app.apply_off_thread = Some(Duration::ZERO);
    super::ask(&mut h.app, &[]);
    select_left(&mut h);
    until_answered(&mut h);
    assert_eq!(panel(&h).result.as_ref().unwrap()["points_used"], 200);
}

#[test]
fn the_colors_of_an_earlier_fit_stop_hiding_the_highlight_once_something_else_is_fitted() {
    let mut h = with_plate("colors");
    select_all(&mut h);
    super::open(&mut h.app, "plane");
    frames(&mut h, 4);
    h.step(&json!({"widget": "Show Residual"})).unwrap();
    frames(&mut h, 4);
    assert!(super::shows_distances(&h.app));
    // What is made of the fit keeps its colors current.
    h.step(&json!({"widget": "Create Plane"})).unwrap();
    frames(&mut h, 4);
    assert!(super::shows_distances(&h.app));
    select_left(&mut h);
    assert!(!super::shows_distances(&h.app), "a new selection is highlighted at once");
    frames(&mut h, 4);
    assert_eq!(panel(&h).result.as_ref().unwrap()["points_used"], 200);
    assert!(!super::shows_distances(&h.app), "and the new fit marks nothing over the old colors");
}

#[test]
fn a_refused_fit_can_be_asked_again() {
    let mut h = with_plate("refused");
    select_all(&mut h);
    super::open(&mut h.app, "cylinder");
    frames(&mut h, 4);
    assert!(panel(&h).error.is_some());
    h.step(&json!({"widget": "Fit Again"})).unwrap();
    frames(&mut h, 4);
    assert!(panel(&h).error.is_some(), "asked again, and refused again");
}

#[test]
fn a_projection_plane_chosen_in_the_panel_keeps_the_height_of_the_points() {
    let mut h = Harness::new();
    let dir = std::env::temp_dir().join(format!("solidcraft-fit-ui-height-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("hole.xyz");
    let points: String = (0..200)
        .map(|i| {
            let t = f64::from(i) * std::f64::consts::TAU / 200.0;
            format!("{} {} 50\n", 5.0 * t.det_cos(), 5.0 * t.det_sin())
        })
        .collect();
    std::fs::write(&file, points).unwrap();
    h.app.run("pointcloud.insert", json!({ "path": file, "units": "mm", "center": false })).unwrap();
    std::fs::remove_dir_all(&dir).ok();
    select_all(&mut h);
    super::open(&mut h.app, "circle");
    frames(&mut h, 4);
    h.app.tree.cloud_fit.as_mut().unwrap().plane = 1;
    frames(&mut h, 4);
    let result = panel(&h).result.as_ref().unwrap();
    assert_eq!(result["circle"]["plane_source"], "given", "{result}");
    assert!((result["circle"]["center"][2].as_f64().unwrap() - 50.0).abs() < 1e-6, "{result}");
}

#[test]
fn the_extract_buttons_can_be_pressed_only_with_points_selected() {
    let mut h = with_plate("enabled");
    let mut fit = crate::plugin_menu::tests::entry("plane", "read", json!([]));
    fit.input_schema = json!({"type": "object", "x-solidcraft-cloud-fit": "plane"});
    let other = crate::plugin_menu::tests::entry("other", "read", json!([]));
    assert!(!crate::plugin_workspaces::usable(&h.app, Some(&fit)));
    assert!(crate::plugin_workspaces::usable(&h.app, Some(&other)));
    select_all(&mut h);
    assert!(crate::plugin_workspaces::usable(&h.app, Some(&fit)));
}

#[test]
fn a_selection_changed_while_the_fit_is_colored_or_made_is_fitted_after_it() {
    for extra in [("color", json!(true)), ("create", json!("plane"))] {
        let mut h = with_plate(&format!("during-{}", extra.0));
        select_all(&mut h);
        super::open(&mut h.app, "plane");
        frames(&mut h, 4);
        let features = h.app.session.doc.features.len();
        h.app.apply_off_thread = Some(Duration::ZERO);
        super::ask(&mut h.app, std::slice::from_ref(&extra));
        assert!(h.app.tree.cloud_job.is_some(), "still under way");
        select_left(&mut h);
        until_answered(&mut h);
        assert_eq!(panel(&h).result.as_ref().unwrap()["points_used"], 200, "{}", extra.0);
        assert_eq!(h.app.session.doc.features.len(), features + usize::from(extra.0 == "create"));
        assert!(!super::shows_distances(&h.app), "the new selection is highlighted");
    }
}
