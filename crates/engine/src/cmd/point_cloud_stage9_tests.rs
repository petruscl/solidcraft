#![allow(clippy::unwrap_used, clippy::indexing_slicing)]

use std::path::PathBuf;
use std::sync::Arc;

use serde_json::json;
use solidcraft_doc::progress::{Progress, watch};
use solidcraft_geom::prelude::*;

use crate::Session;

fn dir(test: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("solidcraft-stage9-{test}-{}", std::process::id()));
    std::fs::create_dir_all(&d).unwrap();
    d
}

/// Ten points along X with normals, colors and two properties that name each point.
fn scan(dir: &std::path::Path, name: &str) -> String {
    let mut text = "ply\nformat ascii 1.0\nelement vertex 10\n".to_string();
    for p in ["x", "y", "z", "nx", "ny", "nz", "intensity", "label"] {
        text += &format!("property float {p}\n");
    }
    for p in ["red", "green", "blue"] {
        text += &format!("property uchar {p}\n");
    }
    text += "end_header\n";
    for i in 0..10 {
        text += &format!("{i} 0 0 0 0 1 {} {} {i} 0 0\n", i * 10, i % 3);
    }
    let path = dir.join(name);
    std::fs::write(&path, text).unwrap();
    path.to_string_lossy().into_owned()
}

/// Every per-point value of a cloud, one row for each point.
fn rows(c: &solidcraft_doc::point_cloud::PointCloud) -> Vec<String> {
    (0..c.len())
        .map(|i| {
            let columns: Vec<String> = c.complex.columns.iter().map(|k| format!("{}={}", k.name, k.values.0[i])).collect();
            format!("{:?} {:?} {}", c.points.get(i).unwrap(), c.colors.get(i), columns.join(" "))
        })
        .collect()
}

fn select_first_three(s: &mut Session) {
    let out = s.execute("pointcloud.select", &json!({"box": [[-0.5, -1, -1], [2.5, 1, 1]]})).unwrap();
    assert_eq!(out["selected"], 3);
}

#[test]
fn erase_keep_and_split_leave_every_property_of_the_points_that_stay() {
    let d = dir("properties");
    let mut s = Session::default();
    s.execute("pointcloud.insert", &json!({"path": scan(&d, "scan.ply")})).unwrap();
    let all = rows(&s.doc.point_clouds[0]);
    for (action, expected) in
        [("erase", vec![all[3..].to_vec()]), ("keep", vec![all[..3].to_vec()]), ("split", vec![all[3..].to_vec(), all[..3].to_vec()])]
    {
        select_first_three(&mut s);
        s.execute("pointcloud.apply_selection", &json!({"action": action})).unwrap();
        assert_eq!(s.doc.point_clouds.iter().map(rows).collect::<Vec<_>>(), expected, "{action}");
        s.execute("edit.undo", &json!({})).unwrap();
    }
}

#[test]
fn keeping_a_selection_does_not_drop_what_a_filter_hides() {
    let d = dir("hidden");
    let mut s = Session::default();
    s.execute("pointcloud.insert", &json!({"path": scan(&d, "scan.ply")})).unwrap();
    s.execute("pointcloud.edit", &json!({"cloud": "scan", "filters": [{"property": "intensity", "range": [0, 50]}]})).unwrap();
    select_first_three(&mut s);
    let out = s.execute("pointcloud.apply_selection", &json!({"action": "keep"})).unwrap();
    // 0..=5 are shown; 6..=9 are hidden and stay, 3..=5 were shown and not picked.
    assert_eq!((out["hidden_kept"].as_u64(), s.doc.point_clouds[0].len()), (Some(4), 7), "{out}");
}

#[test]
fn an_insert_says_what_the_file_lacks_and_a_bad_file_changes_nothing() {
    let d = dir("missing");
    let mut s = Session::default();
    let out = s.execute("pointcloud.insert", &json!({"path": scan(&d, "full.ply")})).unwrap();
    assert!(out.get("missing").is_none(), "{out}");
    let plain = d.join("plain.xyz");
    std::fs::write(&plain, "0 0 0\n1 0 0\n").unwrap();
    let out = s.execute("pointcloud.insert", &json!({"path": plain})).unwrap();
    assert_eq!(out["missing"], json!(["normals", "colors"]), "{out}");
    let before = (s.doc.clone(), s.undo.len());
    let cut = d.join("cut.ply");
    std::fs::write(&cut, "ply\nformat ascii 1.0\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\nend_header\n0 0 0\n")
        .unwrap();
    let text = d.join("text.xyz");
    std::fs::write(&text, "not a number at all\n").unwrap();
    for bad in [cut, text, d.join("absent.ply")] {
        assert!(s.execute("pointcloud.insert", &json!({"path": bad})).is_err(), "{bad:?}");
    }
    assert!(Arc::ptr_eq(&s.doc, &before.0) || s.doc.point_clouds == before.0.point_clouds);
    assert_eq!(s.undo.len(), before.1);
}

#[test]
fn a_normal_that_is_not_a_number_is_zeroed_and_reported() {
    let d = dir("nan");
    let path = d.join("nan.ply");
    let head = "ply\nformat ascii 1.0\nelement vertex 2\nproperty float x\nproperty float y\nproperty float z\nproperty float nx\nproperty float ny\nproperty float nz\nend_header\n";
    std::fs::write(&path, format!("{head}0 0 0 nan 0 1\n1 0 0 0 0 5\n")).unwrap();
    let mut s = Session::default();
    let out = s.execute("pointcloud.insert", &json!({"path": path})).unwrap();
    assert!(out["warnings"].to_string().contains("1 points have a normal that is not a number"), "{out}");
    let c = &s.doc.point_clouds[0];
    assert_eq!(c.world_normal(0).unwrap(), cad_values::Vec3::ZERO);
    // And one the file did not make unit length reads as unit length.
    assert!((c.world_normal(1).unwrap().length() - 1.0).abs() < 1e-9);
}

#[test]
fn a_canceled_merge_changes_nothing() {
    let d = dir("cancel-merge");
    let mut s = Session::default();
    for name in ["a.ply", "b.ply"] {
        s.execute("pointcloud.insert", &json!({"path": scan(&d, name)})).unwrap();
    }
    let (doc, steps) = (s.doc.clone(), s.undo.len());
    let progress = Arc::new(Progress::default());
    progress.cancel();
    let error = watch(progress, || s.execute("pointcloud.merge", &json!({"clouds": ["a", "b"], "keep_originals": false}))).unwrap_err();
    assert!(error.to_string().contains("cancelled; nothing was applied"), "{error}");
    assert!(s.doc.point_clouds == doc.point_clouds);
    assert_eq!(s.undo.len(), steps);
}

#[test]
fn a_canceled_export_leaves_no_file_and_a_failed_one_names_what_it_wrote() {
    let d = dir("cancel-export");
    let mut s = Session::default();
    for name in ["a.ply", "b.ply"] {
        s.execute("pointcloud.insert", &json!({"path": scan(&d, name)})).unwrap();
    }
    let out = d.join("out.xyz");
    let progress = Arc::new(Progress::default());
    progress.cancel();
    let error = watch(progress, || s.execute("pointcloud.export", &json!({"path": out, "separate": true}))).unwrap_err();
    assert!(error.to_string().contains("canceled") && error.to_string().contains("no file was written"), "{error}");
    assert!(!d.join("out-a.xyz").exists() && !d.join("out-b.xyz").exists());

    // The second destination cannot be written: the first stays, and is named.
    std::fs::create_dir_all(d.join("out-b.xyz")).unwrap();
    let error = s.execute("pointcloud.export", &json!({"path": out, "separate": true, "overwrite": true})).unwrap_err().to_string();
    assert!(d.join("out-a.xyz").is_file());
    assert!(error.contains("already written: ") && error.contains("out-a.xyz"), "{error}");
}

#[test]
fn erasing_a_selection_leaves_what_a_filter_hides() {
    let d = dir("hidden-erase");
    let mut s = Session::default();
    s.execute("pointcloud.insert", &json!({"path": scan(&d, "scan.ply")})).unwrap();
    select_first_three(&mut s);
    s.execute("pointcloud.edit", &json!({"cloud": "scan", "filters": [{"property": "intensity", "range": [20, 90]}]})).unwrap();
    let out = s.execute("pointcloud.apply_selection", &json!({"action": "erase"})).unwrap();
    // Three were selected, of which the first two are hidden by now.
    assert_eq!((out["points"].as_u64(), out["hidden_kept"].as_u64(), s.doc.point_clouds[0].len()), (Some(3), Some(2), 9), "{out}");
}

#[test]
fn a_number_is_an_id_first_and_a_string_a_name_first() {
    let d = dir("find");
    let mut s = Session::default();
    s.execute("pointcloud.insert", &json!({"path": scan(&d, "one.ply")})).unwrap();
    s.execute("pointcloud.insert", &json!({"path": scan(&d, "two.ply")})).unwrap();
    let ids: Vec<_> = s.doc.point_clouds.iter().map(|c| c.id).collect();
    // The first cloud takes the second's id as its name.
    let shadow = ids[1].to_string();
    s.execute("pointcloud.edit", &json!({"cloud": "one", "name": shadow})).unwrap();
    let find = |s: &Session, cloud: serde_json::Value| super::find(s, &json!({"cloud": cloud}), "test").ok();
    assert_eq!(find(&s, json!(ids[1])), Some(1), "the number is the id");
    assert_eq!(find(&s, json!(shadow)), Some(0), "the string is the name");
    assert_eq!(find(&s, json!("two")), Some(1));
    assert_eq!(find(&s, json!(ids[0].to_string())), Some(0), "an id as text, when no cloud has that name");
    assert_eq!(find(&s, json!(999_999)), None);
    // An id that is no number goes as its 26 characters and is never read as a name.
    let guid = solidcraft_doc::ids::ObjectId::from_random_bits(7);
    s.doc_mut().point_clouds[1].id = guid;
    s.doc_mut().point_clouds[0].name = guid.to_string();
    assert_eq!(find(&s, json!(guid)), Some(1));
}
