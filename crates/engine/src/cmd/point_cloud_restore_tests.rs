#![allow(clippy::unwrap_used, clippy::indexing_slicing)]

use serde_json::json;

use crate::Session;

#[test]
fn moved_clouds_go_back_and_later_edits_stay_as_one_undo_step() {
    let dir = std::env::temp_dir().join(format!("solidcraft-restore-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("a.xyz");
    std::fs::write(&file, "0 0 0\n1 0 0\n0 1 0\n").unwrap();
    let mut s = Session::default();
    let a = s.execute("pointcloud.insert", &json!({"path": file, "name": "A"})).unwrap()["cloud"].clone();
    let b = s.execute("pointcloud.insert", &json!({"path": file, "name": "B"})).unwrap()["cloud"].clone();
    let checkpoint = s.internal_checkpoint();
    s.execute("pointcloud.edit", &json!({"cloud": a, "matrix": [1, 0, 0, 100, 0, 1, 0, 0, 0, 0, 1, 0]})).unwrap();
    s.execute("pointcloud.edit", &json!({"cloud": b, "name": "Renamed"})).unwrap();
    let depth = s.undo.len();
    let result = s.execute("pointcloud.restore", &json!({"checkpoint": checkpoint})).unwrap();
    assert_eq!(result["restored"], json!(["A"]));
    assert_eq!(s.undo.len(), depth + 1);
    assert_eq!(s.doc.point_clouds[0].transform[3][0], 0.0);
    assert_eq!(s.doc.point_clouds[1].name, "Renamed");
    s.execute("edit.undo", &json!({})).unwrap();
    assert_eq!(s.doc.point_clouds[0].transform[3][0], 100.0);
    assert!(s.execute("pointcloud.restore", &json!({"checkpoint": 9999})).is_err());
    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn a_moved_cloud_goes_back_after_losing_points_and_a_removed_one_is_named() {
    let dir = std::env::temp_dir().join(format!("solidcraft-restore-gone-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("a.xyz");
    std::fs::write(&file, "0 0 0\n1 0 0\n0 1 0\n").unwrap();
    let mut s = Session::default();
    let a = s.execute("pointcloud.insert", &json!({"path": file, "name": "A", "center": false, "units": "mm"})).unwrap()["cloud"].clone();
    let b = s.execute("pointcloud.insert", &json!({"path": file, "name": "B"})).unwrap()["cloud"].clone();
    let checkpoint = s.internal_checkpoint();
    for cloud in [&a, &b] {
        s.execute("pointcloud.edit", &json!({"cloud": cloud, "matrix": [1, 0, 0, 100, 0, 1, 0, 0, 0, 0, 1, 0]})).unwrap();
    }
    let view = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
    let around = json!([[99.5, -0.5], [100.5, -0.5], [100.5, 0.5], [99.5, 0.5]]);
    s.execute("pointcloud.trim", &json!({"cloud": a, "view": view, "polygon": around})).unwrap();
    assert_eq!(s.doc.point_clouds[0].len(), 2);
    s.execute("pointcloud.delete", &json!({"cloud": b})).unwrap();
    let result = s.execute("pointcloud.restore", &json!({"checkpoint": checkpoint})).unwrap();
    assert_eq!(result["restored"], json!(["A"]));
    assert_eq!(result["unrestored"], json!(["B"]));
    assert_eq!(s.doc.point_clouds[0].transform[3][0], 0.0);
    std::fs::remove_dir_all(&dir).ok();
}
