#![allow(clippy::unwrap_used, clippy::indexing_slicing)]

use cad_geom::det::DetMath;
use serde_json::{Value, json};
use solidcraft_doc::point_cloud::{PointCloud, Up};
use solidcraft_geom::prelude::*;

use crate::Session;

/// A sphere of radius 20 as evenly spread points, far from the origin.
fn sphere(n: usize) -> Vec<[f64; 3]> {
    let golden = std::f64::consts::PI * (3.0 - 5f64.sqrt());
    (0..n)
        .map(|i| {
            let z = 1.0 - 2.0 * (i as f64 + 0.5) / n as f64;
            let r = (1.0 - z * z).sqrt();
            let a = golden * i as f64;
            [20.0 * r * a.det_cos(), 20.0 * r * a.det_sin(), 20.0 * z]
        })
        .collect()
}

fn insert(s: &mut Session, name: &str, rows: &[String], properties: &[&str], up: &str) -> u64 {
    let file = std::env::temp_dir().join(format!("normals-{name}-{}-{:?}.ply", std::process::id(), std::thread::current().id()));
    let mut text = format!("ply\nformat ascii 1.0\nelement vertex {}\n", rows.len());
    for p in ["x", "y", "z"].iter().chain(properties) {
        text += &format!("property float {p}\n");
    }
    text += "end_header\n";
    text += &rows.join("\n");
    std::fs::write(&file, text).unwrap();
    let id = s.execute("pointcloud.insert", &json!({"path": file, "name": name, "up": up})).unwrap()["cloud"].as_u64().unwrap();
    std::fs::remove_file(&file).unwrap();
    id
}

/// A sphere with its outward normals as a file has them.
fn ball(s: &mut Session, name: &str, up: &str) -> u64 {
    let rows: Vec<String> =
        sphere(3000).iter().map(|p| format!("{} {} {} {} {} {}", p[0], p[1], p[2], p[0] / 20.0, p[1] / 20.0, p[2] / 20.0)).collect();
    insert(s, name, &rows, &["nx", "ny", "nz"], up)
}

fn outward(c: &PointCloud) -> f64 {
    let middle = (0..c.len()).filter_map(|i| c.world_point(i)).fold(cad_values::Vec3::ZERO, |a, p| a + p * (1.0 / c.len() as f64));
    let good = (0..c.len()).filter(|&i| {
        let (Some(p), Some(n)) = (c.world_point(i), c.world_normal(i)) else { return false };
        let r = (p - middle).normalized().unwrap();
        (n.length() - 1.0).abs() < 1e-4 && n.dot(r) > 0.95
    });
    good.count() as f64 / c.len() as f64
}

/// The cloud as the version before stage 8 left one inserted with Y up: the points stood, the
/// normals as the file had them.
fn leave_behind(s: &mut Session, id: u64) {
    let doc = std::sync::Arc::make_mut(&mut s.doc);
    let c = doc.point_clouds.iter_mut().find(|c| serde_json::to_value(c.id).unwrap() == json!(id)).unwrap();
    c.turn_normals(&|n| Up::Y.lay(n));
}

fn cloud(s: &Session, id: u64) -> &PointCloud {
    s.doc.point_clouds.iter().find(|c| serde_json::to_value(c.id).unwrap() == json!(id)).unwrap()
}

#[test]
fn normals_of_a_sphere_are_computed_unit_length_and_all_point_outward() {
    let mut s = Session::default();
    let rows: Vec<String> = sphere(3000).iter().map(|p| format!("{} {} {}", p[0] + 100.0, p[1], p[2] - 40.0)).collect();
    let id = insert(&mut s, "ball", &rows, &[], "z");
    let out = s.execute("pointcloud.normals", &json!({"clouds": [id]})).unwrap();
    let of = &out["clouds"][0];
    assert_eq!((of["action"].as_str(), of["groups"].as_u64(), of["without_normal"].as_u64()), (Some("computed"), Some(1), Some(0)), "{out}");
    assert_eq!(of["oriented"].as_f64(), Some(1.0));
    assert!(of["radius"].as_f64().unwrap() > 0.5, "{out}");
    assert!(outward(cloud(&s, id)) > 0.999, "{}", outward(cloud(&s, id)));
    // Asked again, a cloud that has normals keeps them as they are.
    let before = cloud(&s, id).clone();
    let steps = s.undo.len();
    let out = s.execute("pointcloud.normals", &json!({"clouds": ["ball"]})).unwrap();
    assert_eq!((out["clouds"][0]["action"].as_str(), s.undo.len()), (Some("kept"), steps), "{out}");
    assert!(*cloud(&s, id) == before);
    let out = s.execute("pointcloud.normals", &json!({"clouds": ["ball"], "flip": true})).unwrap();
    assert_eq!(out["clouds"][0]["action"].as_str(), Some("flipped"));
    assert!(outward(cloud(&s, id)) < 0.001);
    s.execute("edit.undo", &json!({})).unwrap();
    assert!(*cloud(&s, id) == before);
    // A radius too small for any neighbor is refused, and nothing changes.
    assert!(s.execute("pointcloud.normals", &json!({"clouds": [id], "recompute": true, "radius": 1e-6})).is_err());
    assert!(*cloud(&s, id) == before);
    s.execute("edit.undo", &json!({})).unwrap();
    assert!(cloud(&s, id).complex.normal_columns().is_none(), "one step took the computed normals back");
}

#[test]
fn groups_apart_are_counted_and_a_flat_one_faces_up() {
    let mut s = Session::default();
    let mut rows: Vec<String> = (0..400).map(|i| format!("{} {} 0", i % 20, i / 20)).collect();
    rows.extend((0..400).map(|i| format!("{} {} 0", 500 + i % 20, i / 20)));
    let id = insert(&mut s, "sheets", &rows, &[], "z");
    let out = s.execute("pointcloud.normals", &json!({"clouds": [id]})).unwrap();
    assert_eq!(out["clouds"][0]["groups"].as_u64(), Some(2), "{out}");
    let c = cloud(&s, id);
    assert!((0..c.len()).all(|i| c.world_normal(i).unwrap().z > 0.999));
    for bad in [json!({}), json!({"clouds": []}), json!({"clouds": ["nope"]}), json!({"clouds": [id], "radius": -1}), Value::Null] {
        assert!(s.execute("pointcloud.normals", &bad).is_err(), "{bad}");
    }
}

#[test]
fn normals_left_behind_by_an_earlier_version_are_corrected_wherever_they_are_written() {
    let mut s = Session::default();
    let old = ball(&mut s, "old", "y");
    let new = ball(&mut s, "new", "y");
    assert!(outward(cloud(&s, old)) > 0.999, "this version turns the normals with the points");
    leave_behind(&mut s, old);
    assert!(outward(cloud(&s, old)) < 0.5);
    let stale = cloud(&s, old).clone();

    // A merge writes them corrected, says so, and leaves the source as it was.
    let out = s.execute("pointcloud.merge", &json!({"clouds": [old, new], "name": "both"})).unwrap();
    let warnings = out["warnings"].as_array().unwrap();
    assert!(warnings.len() == 1 && warnings[0].as_str().unwrap().starts_with("old: "), "{out}");
    let merged = out["cloud"].as_u64().unwrap();
    assert!(outward(cloud(&s, merged)) > 0.99, "{}", outward(cloud(&s, merged)));
    assert!(cloud(&s, old).complex == stale.complex);
    s.execute("edit.undo", &json!({})).unwrap();

    // So does an export.
    let path = std::env::temp_dir().join(format!("stale-{}.xyz", std::process::id()));
    let out = s.execute("pointcloud.export", &json!({"path": path, "clouds": [old]})).unwrap();
    assert_eq!(out["warnings"].as_array().map(Vec::len), Some(1), "{out}");
    let first: Vec<f64> = std::fs::read_to_string(&path)
        .unwrap()
        .lines()
        .find(|l| !l.starts_with('/') && !l.starts_with('#'))
        .unwrap()
        .split_whitespace()
        .filter_map(|v| v.parse().ok())
        .collect();
    std::fs::remove_file(&path).unwrap();
    let c = cloud(&s, new);
    let n = c.world_normal(0).unwrap();
    assert!((first[3] - n.x).abs() < 1e-4 && (first[4] - n.y).abs() < 1e-4 && (first[5] - n.z).abs() < 1e-4, "{first:?} {n:?}");

    // And Compute Normals corrects the cloud itself, without computing them anew.
    let out = s.execute("pointcloud.normals", &json!({"clouds": [old, new]})).unwrap();
    assert_eq!((out["clouds"][0]["action"].as_str(), out["clouds"][1]["action"].as_str()), (Some("corrected"), Some("kept")), "{out}");
    assert!(outward(cloud(&s, old)) > 0.999);
}

#[test]
fn a_stale_cloud_turned_back_to_z_is_still_found() {
    let mut s = Session::default();
    let old = ball(&mut s, "old", "y");
    leave_behind(&mut s, old);
    s.execute("pointcloud.edit", &json!({"cloud": old, "up": "z"})).unwrap();
    let out = s.execute("pointcloud.normals", &json!({"clouds": [old]})).unwrap();
    assert_eq!(out["clouds"][0]["action"].as_str(), Some("corrected"), "{out}");
    assert!(outward(cloud(&s, old)) > 0.999);
}

#[test]
fn normals_the_points_cannot_speak_for_are_warned_about_only_after_y_up() {
    let mut s = Session::default();
    // Three points are too few to judge.
    let rows: Vec<String> = ["0 0 0 0 0 1", "1 0 0 0 0 1", "0 1 0 0 0 1"].map(String::from).to_vec();
    let z = insert(&mut s, "z", &rows, &["nx", "ny", "nz"], "z");
    let y = insert(&mut s, "y", &rows, &["nx", "ny", "nz"], "y");
    let out = s.execute("pointcloud.merge", &json!({"clouds": [z, y]})).unwrap();
    let warnings = out["warnings"].as_array().unwrap();
    assert!(warnings.len() == 1 && warnings[0].as_str().unwrap().contains("Insert its file again"), "{out}");
    assert!(warnings[0].as_str().unwrap().starts_with("y: "));
}

fn sheet(s: &mut Session, name: &str, upright: bool) -> u64 {
    let rows: Vec<String> = (0..1600)
        .map(|i| {
            let (a, b) = (i % 40, i / 40);
            if upright { format!("{a} 0 {b}") } else { format!("{a} {b} 0") }
        })
        .collect();
    insert(s, name, &rows, &[], "z")
}

#[test]
fn the_radius_reported_is_the_one_the_neighbour_limit_left() {
    let mut s = Session::default();
    sheet(&mut s, "flat", false);
    let radius = |s: &mut Session, r: f64| {
        let out = s.execute("pointcloud.normals", &json!({"clouds": ["flat"], "radius": r, "recompute": true})).unwrap();
        out["clouds"][0]["radius"].as_f64().unwrap()
    };
    // Eight neighbours at most: the radius is used whole.
    assert_eq!(radius(&mut s, 1.5), 1.5);
    // Forty-eight neighbours reach a few millimetres of the thirty asked for.
    let used = radius(&mut s, 30.0);
    assert!((3.0..8.0).contains(&used), "{used}");
}

#[test]
fn the_share_oriented_is_told_apart_from_the_share_with_a_normal() {
    let mut s = Session::default();
    sheet(&mut s, "flat", false);
    sheet(&mut s, "wall", true);
    let out = s.execute("pointcloud.normals", &json!({"clouds": ["flat", "wall"]})).unwrap();
    let share = |i: usize, key: &str| out["clouds"][i][key].as_f64().unwrap();
    assert_eq!((share(0, "computed"), share(0, "oriented")), (1.0, 1.0), "{out}");
    // A flat wall has neither an outside nor a side that is up.
    assert_eq!((share(1, "computed"), share(1, "oriented")), (1.0, 0.0), "{out}");
}
