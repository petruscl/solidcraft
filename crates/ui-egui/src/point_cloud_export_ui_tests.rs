#![allow(clippy::unwrap_used)]

use serde_json::json;

use crate::scenario::Harness;

#[test]
fn the_command_with_no_parameters_asks_for_them_and_escape_writes_nothing() {
    let mut h = Harness::new();
    let dir = std::env::temp_dir().join(format!("solidcraft-export-ui-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("cloud.xyz");
    std::fs::write(&file, "0 0 0\n1 0 0\n0 1 0\n").unwrap();

    h.app.start("pointcloud.export");
    assert!(h.app.tree.cloud_export.is_none(), "nothing to export");

    h.app.run("pointcloud.insert", json!({ "path": file })).unwrap();
    h.app.start("pointcloud.export");
    assert!(h.app.tree.cloud_export.is_some());
    h.step(&json!({"frames":2})).unwrap();
    assert!(h.app.tree.cloud_export.is_some());
    h.step(&json!({"key":"Escape"})).unwrap();
    assert!(h.app.tree.cloud_export.is_none());
    std::fs::remove_dir_all(&dir).ok();
}
