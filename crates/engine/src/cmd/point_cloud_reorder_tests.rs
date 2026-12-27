#![allow(clippy::unwrap_used, clippy::indexing_slicing)]

use serde_json::{Value, json};

use crate::Session;

fn design() -> (Session, Vec<u64>) {
    let file = std::env::temp_dir().join(format!("reorder-{}-{:?}.xyz", std::process::id(), std::thread::current().id()));
    std::fs::write(&file, "0 0 0\n1 0 0\n0 1 0\n").unwrap();
    let mut s = Session::default();
    let ids = ["A", "B", "C", "D"]
        .iter()
        .map(|name| s.execute("pointcloud.insert", &json!({"path": file, "name": name})).unwrap()["cloud"].as_u64().unwrap())
        .collect();
    std::fs::remove_file(&file).unwrap();
    (s, ids)
}

fn names(s: &Session) -> String {
    s.doc.point_clouds.iter().map(|c| c.name.as_str()).collect()
}

#[test]
fn clouds_move_together_in_their_own_order_as_one_undo_step() {
    let (mut s, ids) = design();
    s.execute("pointcloud.edit", &json!({"cloud": ids[2], "visible": false, "color": [0, 0, 1]})).unwrap();
    let before: Vec<_> = s.doc.point_clouds.clone();
    // Named C then A: they keep the Browser's order, A then C.
    let out = s.execute("pointcloud.reorder", &json!({"clouds": ["C", ids[0]]})).unwrap();
    assert_eq!((names(&s).as_str(), out["changed"].as_bool()), ("BDAC", Some(true)));
    assert_eq!(out["order"], json!([ids[1], ids[3], ids[0], ids[2]]));
    for old in &before {
        assert!(s.doc.point_clouds.iter().any(|c| c == old), "{} changed", old.name);
    }
    let listed = s.execute("pointcloud.list", &json!({})).unwrap();
    let order: Vec<&str> = listed["clouds"].as_array().unwrap().iter().filter_map(|c| c["name"].as_str()).collect();
    assert_eq!(order, ["B", "D", "A", "C"]);
    s.execute("edit.undo", &json!({})).unwrap();
    assert_eq!(names(&s), "ABCD");
    s.execute("edit.redo", &json!({})).unwrap();
    assert_eq!(names(&s), "BDAC");
    s.execute("pointcloud.reorder", &json!({"clouds": ["C"], "before": "B"})).unwrap();
    assert_eq!(names(&s), "CBDA");
}

#[test]
fn an_order_that_stays_takes_no_undo_step_and_bad_requests_change_nothing() {
    let (mut s, _) = design();
    let steps = s.undo.len();
    let out = s.execute("pointcloud.reorder", &json!({"clouds": ["B"], "before": "C"})).unwrap();
    assert_eq!((out["changed"].as_bool(), s.undo.len()), (Some(false), steps));
    for bad in [
        json!({}),
        json!({"clouds": []}),
        json!({"clouds": ["nope"]}),
        json!({"clouds": ["A"], "before": "A"}),
        json!({"clouds": ["A"], "before": "nope"}),
        json!({"clouds": "A"}),
        Value::Null,
    ] {
        assert!(s.execute("pointcloud.reorder", &bad).is_err(), "{bad}");
    }
    assert_eq!((names(&s).as_str(), s.undo.len()), ("ABCD", steps));
}

#[test]
fn the_new_order_is_saved_with_the_design() {
    let (mut s, _) = design();
    s.execute("pointcloud.reorder", &json!({"clouds": ["D"], "before": "A"})).unwrap();
    let path = std::env::temp_dir().join(format!("reorder-{}.solidcraft", std::process::id()));
    s.execute("file.save_as", &json!({"path": path})).unwrap();
    let mut opened = Session::default();
    opened.execute("doc.open", &json!({"path": path})).unwrap();
    std::fs::remove_file(&path).ok();
    assert_eq!(names(&opened), "DABC");
    assert!(opened.doc.point_clouds == s.doc.point_clouds);
}
