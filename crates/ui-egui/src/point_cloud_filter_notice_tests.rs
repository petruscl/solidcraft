#![allow(clippy::unwrap_used, clippy::indexing_slicing)]

use serde_json::{Value, json};
use solidcraft_engine::doc::ids::ObjectId;

use crate::scenario::Harness;

fn folder(test: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("solidcraft-filtered-{test}-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

/// Two clouds of a hundred points, x from 0 to 99.
fn two_clouds(test: &str) -> (Harness, Vec<ObjectId>) {
    let mut h = Harness::new();
    let file = folder(test).join("line.xyz");
    let points: String = (0..100).map(|i| format!("{i} 0 0\n")).collect();
    std::fs::write(&file, points).unwrap();
    for name in ["first", "second"] {
        h.app.run("pointcloud.insert", json!({"path": file, "units": "mm", "center": false, "name": name})).unwrap();
    }
    let ids = h.app.session.doc.point_clouds.iter().map(|c| c.id).collect();
    (h, ids)
}

fn filter(h: &mut Harness, id: ObjectId, low: f64) {
    h.app.run("pointcloud.edit", json!({"cloud": id, "filters": [{"property": "x", "range": [low, 99]}]})).unwrap();
    h.step(&json!({"frames": 3})).unwrap();
}

fn hidden(h: &mut Harness) -> usize {
    let ctx = egui::Context::default();
    let ids: Vec<ObjectId> = solidcraft_engine::view::shown_point_clouds(&h.app.session).map(|c| c.id).collect();
    ids.into_iter().filter_map(|id| super::counts(&mut h.app, &ctx, id)).map(|(shown, total)| total - shown).sum()
}

fn press(h: &mut Harness, step: Value) {
    h.step(&step).unwrap();
    h.step(&json!({"frames": 3})).unwrap();
}

#[test]
fn a_filtered_cloud_is_counted_and_the_notice_removes_every_shown_filter_in_one_undo_step() {
    let (mut h, ids) = two_clouds("remove");
    assert!(h.step(&json!({"widget": "Remove Filters"})).is_err(), "no filter, no notice");
    filter(&mut h, ids[0], 10.0);
    assert_eq!(hidden(&mut h), 10);
    filter(&mut h, ids[1], 25.0);
    assert_eq!(hidden(&mut h), 35);
    // A change of the filter is counted again.
    filter(&mut h, ids[1], 30.0);
    assert_eq!(hidden(&mut h), 40);
    // A hidden cloud keeps its filter and is not counted.
    h.app.run("pointcloud.edit", json!({"cloud": ids[1], "visible": false})).unwrap();
    assert_eq!(hidden(&mut h), 10);
    h.app.run("pointcloud.edit", json!({"cloud": ids[1], "visible": true})).unwrap();
    h.step(&json!({"frames": 3})).unwrap();
    let steps = h.app.session.undo.len();
    press(&mut h, json!({"widget": "Remove Filters"}));
    assert!(h.app.session.doc.point_clouds.iter().all(|c| c.filters.is_empty()));
    assert_eq!(h.app.session.undo.len(), steps + 1, "one undo step");
    assert!(h.step(&json!({"widget": "Remove Filters"})).is_err(), "the notice is gone");
    h.app.run("edit.undo", json!({})).unwrap();
    assert!(h.app.session.doc.point_clouds.iter().all(|c| !c.filters.is_empty()), "one undo brings both back");
}

#[test]
fn the_funnel_of_a_filtered_cloud_opens_its_card_also_in_a_design_opened_again() {
    let (mut h, ids) = two_clouds("funnel");
    filter(&mut h, ids[0], 10.0);
    let file = folder("funnel").join("saved.solidcraft");
    h.app.run("file.save", json!({"path": file})).unwrap();
    let mut again = Harness::new();
    again.app.run("doc.open", json!({"path": file})).unwrap();
    again.step(&json!({"frames": 3})).unwrap();
    assert_eq!(hidden(&mut again), 10, "counted in the design opened again");
    // The Browser's folder is open for the row to be there.
    let handle = format!("point_cloud:{}:filter", ids[0]);
    if again.step(&json!({"click": {"handle": handle}})).is_err() {
        press(&mut again, json!({"widget": "Point Clouds"}));
        press(&mut again, json!({"click": {"handle": handle}}));
    }
    again.step(&json!({"frames": 3})).unwrap();
    assert_eq!(again.app.tree.cloud_panel.as_ref().map(|p| p.cloud), Some(ids[0]));
    assert!(again.step(&json!({"click": {"handle": format!("point_cloud:{}:filter", ids[1])}})).is_err(), "no funnel without a filter");
}

#[test]
fn points_taken_from_a_filtered_cloud_are_counted_again() {
    let (mut h, ids) = two_clouds("recount");
    filter(&mut h, ids[0], 10.0);
    assert_eq!(hidden(&mut h), 10);
    h.app.run("pointcloud.select", json!({"box": [[-1, -1, -1], [20.5, 1, 1]], "clouds": [ids[0]]})).unwrap();
    h.app.run("pointcloud.apply_selection", json!({"action": "erase"})).unwrap();
    let ctx = egui::Context::default();
    let cloud = &h.app.session.doc.point_clouds[0];
    let total = cloud.len();
    assert!(total < 100, "{total}");
    let counted = super::counts(&mut h.app, &ctx, ids[0]).unwrap();
    assert_eq!(counted, (79, total));
}

#[test]
fn the_count_holds_the_arrays_it_was_made_from_so_no_other_array_takes_their_place() {
    let (mut h, ids) = two_clouds("held");
    h.app.run("pointcloud.edit", json!({"cloud": ids[0], "filters": [{"property": "x", "range": [10, 99]}]})).unwrap();
    let points = h.app.session.doc.point_clouds[0].points.values().clone();
    let before = std::sync::Arc::strong_count(&points);
    let ctx = egui::Context::default();
    assert_eq!(super::counts(&mut h.app, &ctx, ids[0]), Some((90, 100)));
    assert_eq!(std::sync::Arc::strong_count(&points), before + 1);
}
