#![allow(clippy::unwrap_used, clippy::indexing_slicing)]

use serde_json::json;

use crate::scenario::Harness;

#[test]
fn merge_takes_only_the_picked_clouds_after_the_user_confirms() {
    let mut h = Harness::new();
    let file = std::env::temp_dir().join(format!("merge-ui-{}.xyz", std::process::id()));
    std::fs::write(&file, "0 0 0\n1 0 0\n0 1 0\n").unwrap();
    for name in ["A", "B", "C"] {
        h.app.run("pointcloud.insert", json!({ "path": file, "name": name })).unwrap();
    }
    std::fs::remove_file(&file).unwrap();
    let ids: Vec<_> = h.app.session.doc.point_clouds.iter().map(|c| c.id).collect();

    // Nothing picked, or one: nothing happens, though three clouds are shown.
    for picked in [vec![], vec![ids[0]]] {
        h.app.tree.picked_clouds = picked;
        h.app.start("pointcloud.merge");
        assert!(h.app.tree.cloud_merge.is_none());
        assert_eq!(h.app.session.doc.point_clouds.len(), 3);
    }

    // A hidden pick is listed and merged; Escape first changes nothing.
    h.app.run("pointcloud.edit", json!({ "cloud": ids[2], "visible": false })).unwrap();
    h.app.tree.picked_clouds = vec![ids[0], ids[2]];
    h.app.start("pointcloud.merge");
    h.step(&json!({"frames":2})).unwrap();
    h.step(&json!({"key":"Escape"})).unwrap();
    assert!(h.app.tree.cloud_merge.is_none());
    assert_eq!(h.app.session.doc.point_clouds.len(), 3);

    h.app.start("pointcloud.merge");
    super::run(&mut h.app);
    let clouds = &h.app.session.doc.point_clouds;
    assert_eq!((clouds.len(), clouds[3].len()), (4, 6));
    assert_eq!(clouds.iter().map(|c| c.visible).collect::<Vec<_>>(), [false, true, false, true]);
    let shown = |h: &Harness| h.app.session.doc.point_clouds.iter().map(|c| c.visible).collect::<Vec<_>>();
    h.app.run("edit.undo", json!({})).unwrap();
    assert_eq!(shown(&h), [true, true, false]);
    h.app.run("edit.redo", json!({})).unwrap();
    assert_eq!(shown(&h), [false, true, false, true]);
    h.app.run("edit.undo", json!({})).unwrap();

    // Without the originals: they are removed, and one undo brings them back as they were.
    h.app.tree.picked_clouds = vec![ids[0], ids[2]];
    h.app.start("pointcloud.merge");
    h.app.tree.cloud_merge.as_mut().unwrap().keep_originals = false;
    super::run(&mut h.app);
    let names = |h: &Harness| h.app.session.doc.point_clouds.iter().map(|c| c.name.clone()).collect::<Vec<_>>();
    assert_eq!(names(&h), ["B", "Merged"]);
    h.app.run("edit.undo", json!({})).unwrap();
    assert_eq!((names(&h), shown(&h)), (vec!["A".into(), "B".into(), "C".into()], vec![true, true, false]));
    h.app.run("edit.redo", json!({})).unwrap();
    assert_eq!(names(&h), ["B", "Merged"]);
}

#[test]
fn a_cloud_field_starts_with_the_picks_and_never_means_every_cloud() {
    use crate::plugin_menu::{Input, Problem, form, params};
    let mut h = Harness::new();
    let file = std::env::temp_dir().join(format!("field-ui-{}.xyz", std::process::id()));
    std::fs::write(&file, "0 0 0\n1 0 0\n0 1 0\n").unwrap();
    h.app.run("pointcloud.insert", json!({ "path": file, "name": "A" })).unwrap();
    let only = h.app.session.doc.point_clouds[0].id;
    assert_eq!(crate::point_cloud_field::start(&h.app, true), [only]);
    for name in ["B", "C"] {
        h.app.run("pointcloud.insert", json!({ "path": file, "name": name })).unwrap();
    }
    std::fs::remove_file(&file).unwrap();
    let ids: Vec<_> = h.app.session.doc.point_clouds.iter().map(|c| c.id).collect();
    assert!(crate::point_cloud_field::start(&h.app, false).is_empty());
    h.app.tree.picked_clouds = ids[..2].to_vec();
    assert_eq!(crate::point_cloud_field::start(&h.app, false), ids[..2]);
    assert!(crate::point_cloud_field::start(&h.app, true).is_empty());

    let schema = json!({"type":"object","properties":{"clouds":{"type":"array","title":"Clouds","x-solidcraft-point-clouds":true}}});
    let mut fields = form(&schema).unwrap();
    assert!(matches!(params(&fields), Err(Problem::Missing(_))));
    fields[0].1 = Input::Clouds(vec![ids[2]]);
    assert_eq!(params(&fields).unwrap(), json!({ "clouds": [ids[2]] }));
}
