//! The brush, the inverted, property and filter selections, the loose pieces and the noise removal
//! by the local plane.
#![allow(clippy::unwrap_used, clippy::indexing_slicing)]

use cad_geom::det::DetMath;
use std::path::PathBuf;

use serde_json::{Value, json};

use crate::Session;

fn dir(test: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("solidcraft-cloud-tools-{test}-{}", std::process::id()));
    std::fs::create_dir_all(&d).unwrap();
    d
}

/// Inserts points with the property `quality` as a cloud named `name`.
fn insert(s: &mut Session, d: &std::path::Path, name: &str, points: &[([f64; 3], f64)]) {
    let mut text = format!("ply\nformat ascii 1.0\nelement vertex {}\n", points.len());
    for p in ["x", "y", "z", "quality"] {
        text += &format!("property float {p}\n");
    }
    text += "end_header\n";
    for ([x, y, z], q) in points {
        text += &format!("{x} {y} {z} {q}\n");
    }
    let path = d.join(format!("{name}.ply"));
    std::fs::write(&path, text).unwrap();
    s.execute("pointcloud.insert", &json!({"path": path, "units": "mm", "center": false, "name": name})).unwrap();
}

/// A 20 by 20 plate 1 mm apart at height `z`, `quality` 0 where x < 10 and 1 elsewhere.
fn plate(z: f64) -> Vec<([f64; 3], f64)> {
    (0..400).map(|i| ([f64::from(i % 20), f64::from(i / 20), z], f64::from(u8::from(i % 20 >= 10)))).collect()
}

/// x and y in mm are x/100 and y/100 of the screen, seen from +Z.
const VIEW: [f64; 16] = [0.01, 0.0, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.0, -0.001, 0.5, 0.0, 0.0, 0.0, 1.0];

/// A brush dot of `radius` pixels at the design's (x, y), in a view of one pixel to the mm.
fn dot(x: f64, y: f64, radius: f64, op: &str) -> Value {
    json!({"view": VIEW, "path": [[x / 100.0, y / 100.0]], "radius": radius, "size": [200, 200], "op": op})
}

fn selected(s: &mut Session, p: Value) -> u64 {
    s.execute("pointcloud.select", &p).unwrap()["selected"].as_u64().unwrap()
}

#[test]
fn the_brush_takes_what_it_covers_and_respects_filters_hidden_clouds_and_visible_only() {
    let d = dir("brush");
    let mut s = Session::default();
    insert(&mut s, &d, "front", &plate(20.0));
    insert(&mut s, &d, "back", &plate(0.0));
    // Offsets (dx, dy) with dx² + dy² <= 6.25.
    assert_eq!(selected(&mut s, dot(5.0, 5.0, 2.5, "replace")), 42, "both plates");
    let mut front = dot(5.0, 5.0, 2.5, "replace");
    front["visible_only"] = json!(true);
    assert_eq!(selected(&mut s, front), 21);
    assert_eq!(selected(&mut s, dot(15.0, 15.0, 1.0, "add")), 21 + 10);
    assert_eq!(selected(&mut s, dot(5.0, 5.0, 1.0, "subtract")), 21 + 10 - 5);
    // A stroke takes what lies along it.
    let stroke = json!({"view": VIEW, "path": [[0.0, 0.10], [0.19, 0.10]], "radius": 0.5, "size": [200, 200], "op": "replace", "clouds": ["front"]});
    assert_eq!(selected(&mut s, stroke), 20);
    s.execute("pointcloud.edit", &json!({"cloud": "back", "visible": false})).unwrap();
    assert_eq!(selected(&mut s, dot(5.0, 5.0, 2.5, "replace")), 21, "a hidden cloud is not painted");
    s.execute("pointcloud.edit", &json!({"cloud": "front", "filters": [{"property": "quality", "range": [0.5, 1.0]}]})).unwrap();
    assert_eq!(selected(&mut s, dot(5.0, 5.0, 2.5, "replace")), 0, "a filtered point is not painted");
    for bad in [json!({"radius": 0}), json!({"size": [0, 10]}), json!({"path": []})] {
        let mut p = dot(5.0, 5.0, 2.5, "replace");
        p[bad.as_object().unwrap().keys().next().unwrap()] = bad.as_object().unwrap().values().next().unwrap().clone();
        assert!(s.execute("pointcloud.select", &p).is_err(), "{bad}");
    }
    std::fs::remove_dir_all(d).unwrap();
}

#[test]
fn invert_counts_the_visible_total_less_the_previous_selection() {
    let d = dir("invert");
    let mut s = Session::default();
    insert(&mut s, &d, "shown", &plate(0.0));
    insert(&mut s, &d, "hidden", &plate(5.0));
    s.execute("pointcloud.edit", &json!({"cloud": "hidden", "visible": false})).unwrap();
    assert_eq!(selected(&mut s, dot(5.0, 5.0, 2.5, "replace")), 21);
    assert_eq!(selected(&mut s, json!({"op": "invert"})), 400 - 21);
    assert_eq!(selected(&mut s, json!({"op": "invert"})), 21);
    s.execute("pointcloud.edit", &json!({"cloud": "shown", "filters": [{"property": "quality", "range": [-0.5, 0.5]}]})).unwrap();
    assert_eq!(selected(&mut s, json!({"op": "invert"})), 200 - 21);
    // Selecting takes no undo step and deletes nothing.
    assert_eq!(s.doc.point_clouds[0].len(), 400);
    std::fs::remove_dir_all(d).unwrap();
}

#[test]
fn a_property_or_the_filters_become_a_selection_and_the_actions_count_hidden_points() {
    let d = dir("property");
    let mut s = Session::default();
    insert(&mut s, &d, "scan", &plate(0.0));
    let refusal = s.execute("pointcloud.select", &json!({"shown": true})).expect_err("no filter").to_string();
    assert!(refusal.contains("Edit Point Cloud") && refusal.contains("Filter by"), "{refusal}");
    assert!(s.execute("pointcloud.select", &json!({"property": "none", "range": [0, 1]})).is_err());
    assert!(s.execute("pointcloud.select", &json!({"property": "quality"})).is_err());
    assert!(s.execute("pointcloud.select", &json!({"property": "quality", "range": [1, 0]})).is_err());
    assert_eq!(selected(&mut s, json!({"property": "quality", "range": [0.5, 1.5]})), 200);
    assert_eq!(selected(&mut s, json!({"property": "quality", "values": [0]})), 200);
    assert_eq!(selected(&mut s, json!({"property": "quality", "values": [1], "op": "add"})), 400);

    s.execute("pointcloud.edit", &json!({"cloud": "scan", "filters": [{"property": "quality", "range": [-0.5, 0.5]}]})).unwrap();
    assert_eq!(selected(&mut s, json!({"shown": true})), 200);
    // Keep with only hidden points outside the selection erases nothing and says how many stayed.
    let out = s.execute("pointcloud.apply_selection", &json!({"action": "keep"})).unwrap();
    assert_eq!((out["erased"].as_u64(), out["hidden_kept"].as_u64()), (Some(0), Some(200)), "{out}");
    assert_eq!(s.doc.point_clouds[0].len(), 400);

    // A split takes along what was selected and a filter hides since, and says how many.
    assert_eq!(selected(&mut s, json!({"shown": true})), 200);
    s.execute("pointcloud.edit", &json!({"cloud": "scan", "filters": [{"property": "quality", "range": [0.5, 1.5]}]})).unwrap();
    let out = s.execute("pointcloud.apply_selection", &json!({"action": "split"})).unwrap();
    assert_eq!((out["points"].as_u64(), out["hidden_moved"].as_u64()), (Some(200), Some(200)), "{out}");
    assert_eq!(s.doc.point_clouds.iter().map(|c| c.len()).collect::<Vec<_>>(), [200, 200]);
    s.execute("edit.undo", &json!({})).unwrap();
    assert_eq!(s.doc.point_clouds.iter().map(|c| c.len()).collect::<Vec<_>>(), [400]);
    std::fs::remove_dir_all(d).unwrap();
}

#[test]
fn with_more_filters_than_the_view_applies_what_it_shows_is_what_is_taken() {
    let d = dir("five-filters");
    let mut s = Session::default();
    let line: Vec<([f64; 3], f64)> = (0..10).map(|i| ([f64::from(i), 0.0, 0.0], 0.0)).collect();
    insert(&mut s, &d, "scan", &line);
    // The first four show x 0 to 7; the view does not apply the fifth, which keeps 0 to 3.
    let filters = json!([
        {"property": "x", "range": [0, 7]},
        {"property": "y", "range": [-1, 1]},
        {"property": "z", "range": [-1, 1]},
        {"property": "x", "range": [0, 9]},
        {"property": "x", "range": [0, 3]},
    ]);
    s.execute("pointcloud.edit", &json!({"cloud": "scan", "filters": filters})).unwrap();
    assert_eq!(selected(&mut s, json!({"box": [[-99, -99, -99], [99, 99, 99]]})), 8);
    let out = s.execute("pointcloud.apply_selection", &json!({"action": "erase"})).unwrap();
    assert_eq!(out["erased"].as_u64(), Some(8), "{out}");
    let cloud = &s.doc.point_clouds[0];
    let left: Vec<f64> = (0..cloud.len()).filter_map(|i| cloud.world_point(i)).map(|p| p.x).collect();
    assert_eq!(left, [8.0, 9.0], "what the view hid is left");
    std::fs::remove_dir_all(d).unwrap();
}

#[test]
fn loose_pieces_are_listed_and_selected_and_never_deleted() {
    let d = dir("pieces");
    let mut s = Session::default();
    let mut points = plate(0.0);
    // Ten points 5 mm from the plate's edge, and three farther off.
    points.extend((0..10).map(|i| ([24.0 + f64::from(i % 5), f64::from(i / 5), 0.0], 0.0)));
    points.extend((0..3).map(|i| ([60.0 + f64::from(i), 0.0, 0.0], 0.0)));
    insert(&mut s, &d, "scan", &points);
    let out = s.execute("pointcloud.components", &json!({})).unwrap();
    assert_eq!((out["total"].as_u64(), out["selected"].as_u64()), (Some(3), Some(0)), "{out}");
    let counts: Vec<u64> = out["pieces"].as_array().unwrap().iter().map(|p| p["points"].as_u64().unwrap()).collect();
    assert_eq!(counts, [400, 10, 3]);
    assert_eq!(out["pieces"][1]["bounds"], json!([[24.0, 0.0, 0.0], [28.0, 1.0, 0.0]]));
    // A wider gap joins the near piece.
    assert_eq!(s.execute("pointcloud.components", &json!({"gap": 6.0})).unwrap()["total"], 2);

    let take = |s: &mut Session, p: Value| s.execute("pointcloud.components", &p).unwrap()["selected"].as_u64().unwrap();
    assert_eq!(take(&mut s, json!({"except_largest": true})), 13);
    assert_eq!(take(&mut s, json!({"smaller_than": 10})), 3);
    assert_eq!(take(&mut s, json!({"smaller_than": 11})), 13);
    assert_eq!(take(&mut s, json!({"seed": {"cloud": "scan", "point_index": 400}})), 10);
    assert_eq!(take(&mut s, json!({"seed": [60.0, 0.0, 0.0], "op": "add"})), 13);
    assert_eq!(take(&mut s, json!({"seed": {"cloud": "scan", "point_index": 400}, "op": "subtract"})), 3);
    assert!(s.execute("pointcloud.components", &json!({"except_largest": true, "smaller_than": 2})).is_err());
    assert!(s.execute("pointcloud.components", &json!({"gap": -1})).is_err());
    assert_eq!(s.doc.point_clouds[0].len(), 413);

    // What a filter hides joins no piece, and a hidden cloud has none.
    s.execute("pointcloud.edit", &json!({"cloud": "scan", "filters": [{"property": "quality", "range": [0.5, 1.5]}]})).unwrap();
    assert_eq!(s.execute("pointcloud.components", &json!({})).unwrap()["total"], 1);
    s.execute("pointcloud.edit", &json!({"cloud": "scan", "visible": false})).unwrap();
    assert_eq!(s.execute("pointcloud.components", &json!({})).unwrap()["total"], 0);
    std::fs::remove_dir_all(d).unwrap();
}

/// A number in [-1, 1) that depends only on `i`.
fn jitter(i: usize) -> f64 {
    let mut x = (i as u64).wrapping_add(1).wrapping_mul(0x9E37_79B9_7F4A_7C15);
    x ^= x >> 31;
    x = x.wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x ^= x >> 29;
    (x % 2_000_000) as f64 / 1_000_000.0 - 1.0
}

/// The six faces of a cube of 40 mm sampled 1 mm apart, scattered by up to `noise` mm along each
/// face's normal, then `strays` points 1.5 mm over the top face.
fn cube(noise: f64, strays: usize) -> Vec<([f64; 3], f64)> {
    let mut points = Vec::new();
    for axis in 0..3 {
        for side in [0.0, 40.0] {
            for i in 0..41 {
                for j in 0..41 {
                    let mut p = [0.0; 3];
                    p[axis] = side + jitter(points.len()) * noise;
                    p[(axis + 1) % 3] = f64::from(i);
                    p[(axis + 2) % 3] = f64::from(j);
                    points.push((p, 0.0));
                }
            }
        }
    }
    points.extend((0..strays).map(|k| ([5.5 + (k % 6) as f64 * 5.0, 5.5 + (k / 6) as f64 * 5.0, 41.5], 0.0)));
    points
}

#[test]
fn noise_on_a_cube_is_found_by_the_local_plane_and_the_edges_are_spared() {
    let d = dir("cube");
    let mut s = Session::default();
    let clean = 6 * 41 * 41;
    insert(&mut s, &d, "cube", &cube(0.05, 30));
    let params = json!({"cloud": "cube", "method": "plane", "preview": true});
    let out = s.execute("pointcloud.denoise", &params).unwrap();
    // The scatter is uniform in ±0.05 mm: a standard deviation of 0.029 mm.
    let noise = out["noise"].as_f64().unwrap();
    assert!((0.015..0.05).contains(&noise), "{out}");
    let found = out["selected"].as_u64().unwrap();
    assert!((30..60).contains(&found), "the strays and little else: {out}");
    assert!(out["spared"].as_u64().unwrap() > 0, "{out}");
    assert_eq!((out["removed"].as_u64(), s.doc.point_clouds[0].len()), (Some(0), clean + 30), "a preview erases nothing");
    assert_eq!(selected(&mut s, json!({})), found);

    let out = s.execute("pointcloud.denoise", &json!({"cloud": "cube", "method": "plane"})).unwrap();
    assert_eq!(out["removed"].as_u64(), Some(found), "{out}");
    // Every stray is gone, and the twelve edges keep their points.
    let c = &s.doc.point_clouds[0];
    let left: Vec<_> = (0..c.len()).filter_map(|i| c.world_point(i)).collect();
    assert!(left.iter().all(|p| p.z < 41.0), "a stray stayed");
    let on_edge = left
        .iter()
        .filter(|p| [p.x, p.y, p.z].iter().filter(|v| v.abs() < 0.2 || (**v - 40.0).abs() < 0.2).count() >= 2)
        .count();
    // 12 edges of 39 inner points and 8 corners, each sampled by two or three faces.
    let expected = 12 * 39 * 2 + 8 * 3;
    assert!(on_edge >= expected * 99 / 100, "{on_edge} of {expected}");
    s.execute("edit.undo", &json!({})).unwrap();
    assert_eq!(s.doc.point_clouds[0].len(), clean + 30);

    // Without a method the noise removal is the one it was.
    let old = s.execute("pointcloud.denoise", &json!({"cloud": "cube"})).unwrap();
    s.execute("edit.undo", &json!({})).unwrap();
    let named = s.execute("pointcloud.denoise", &json!({"cloud": "cube", "method": "neighbors"})).unwrap();
    assert_eq!(old, named);
    assert!(old.get("noise").is_none_or(Value::is_null));
    for bad in [json!({"method": "other"}), json!({"method": "plane", "radius": -1}), json!({"method": "plane", "max_error": "x"})] {
        let mut p = bad.clone();
        p["cloud"] = json!("cube");
        assert!(s.execute("pointcloud.denoise", &p).is_err(), "{bad}");
    }
    std::fs::remove_dir_all(d).unwrap();
}

/// A number is an id first and a name after it, for the deviation commands as for the others:
/// one that is no cloud's id finds the cloud of that name, and one that is neither finds none.
#[test]
fn a_number_of_no_cloud_is_taken_for_a_name_and_one_of_neither_for_nothing() {
    let d = dir("number");
    let mut s = Session::default();
    insert(&mut s, &d, "4321", &plate(0.0));
    let mut refused = |cloud: u64| s.execute("pointcloud.deviation", &json!({"cloud": cloud, "body": "none"})).unwrap_err().to_string();
    // The cloud is found by its name, so what is refused is the body that is not there.
    let found = refused(4321);
    assert!(found.contains("no body `none`"), "{found}");
    let neither = refused(8765);
    assert!(neither.contains("no point cloud `8765`"), "{neither}");
    std::fs::remove_dir_all(d).unwrap();
}

#[test]
fn several_seeds_group_once_and_change_the_selection_in_their_order() {
    let d = dir("seeds");
    let mut s = Session::default();
    let mut points = plate(0.0);
    points.extend((0..10).map(|i| ([24.0 + f64::from(i % 5), f64::from(i / 5), 0.0], 0.0)));
    points.extend((0..3).map(|i| ([60.0 + f64::from(i), 0.0, 0.0], 0.0)));
    insert(&mut s, &d, "scan", &points);
    let mut take = |p: Value| s.execute("pointcloud.components", &p).unwrap()["selected"].as_u64().unwrap();
    let plate = json!({"cloud": "scan", "point_index": 0, "op": "replace"});
    let near = json!({"cloud": "scan", "point_index": 400});
    let far = json!({"at": [61.0, 0.0, 0.0], "op": "add"});
    assert_eq!(take(json!({"seeds": [plate.clone(), near.clone(), far.clone()]})), 413);
    let drop_plate = json!({"cloud": "scan", "point_index": 5, "op": "subtract"});
    assert_eq!(take(json!({"seeds": [plate, near.clone(), far.clone(), drop_plate]})), 13);
    // A later replacement drops what came before it; a seed that is not there is passed over.
    let only = json!({"cloud": "scan", "point_index": 401, "op": "replace"});
    let gone = json!({"cloud": "scan", "point_index": 9999});
    assert_eq!(take(json!({"seeds": [far, only, gone]})), 10);
    // Without a replacement the selection that was there stays.
    assert_eq!(take(json!({"seeds": [{"at": [60.0, 0.0, 0.0]}]})), 13);
    std::fs::remove_dir_all(d).unwrap();
}

#[test]
fn pieces_and_noise_report_progress_and_stop_on_cancel() {
    use solidcraft_doc::progress::{Progress, watch};
    let d = dir("cancel");
    let mut s = Session::default();
    insert(&mut s, &d, "scan", &plate(0.0));
    for (command, params) in [("pointcloud.components", json!({"except_largest": true})), ("pointcloud.denoise", json!({"cloud": "scan", "method": "plane"}))] {
        let progress = std::sync::Arc::new(Progress::default());
        progress.cancel();
        let error = watch(progress, || s.execute(command, &params)).unwrap_err().to_string();
        assert!(error.contains("cancel"), "{error}");
    }
    assert_eq!(s.doc.point_clouds[0].len(), 400);
    std::fs::remove_dir_all(d).unwrap();
}

#[test]
fn erase_after_invert_on_two_clouds_names_the_cloud_it_would_empty_and_changes_nothing() {
    let d = dir("empty");
    let mut s = Session::default();
    insert(&mut s, &d, "first", &plate(0.0));
    insert(&mut s, &d, "second", &plate(5.0));
    assert_eq!(selected(&mut s, json!({"box": [[-1, -1, -1], [1.5, 30, 1]]})), 40);
    assert_eq!(selected(&mut s, json!({"op": "invert"})), 360 + 400);
    let steps = s.undo.len();
    for action in ["erase", "split"] {
        let error = s.execute("pointcloud.apply_selection", &json!({"action": action})).unwrap_err().to_string();
        assert!(error.contains("`second`") && error.contains("nothing was changed") && error.contains("hide it (V)"), "{error}");
        assert_eq!(s.doc.point_clouds.iter().map(|c| c.len()).collect::<Vec<_>>(), [400, 400], "{action}");
        assert_eq!(s.undo.len(), steps);
    }
    // As the message says: hidden, it is left as it is.
    s.execute("pointcloud.edit", &json!({"cloud": "second", "visible": false})).unwrap();
    let out = s.execute("pointcloud.apply_selection", &json!({"action": "erase"})).unwrap();
    assert_eq!((out["erased"].as_u64(), &out["hidden_clouds"]), (Some(360), &json!(["second"])), "{out}");
    std::fs::remove_dir_all(d).unwrap();
}

#[test]
fn erase_keep_and_split_leave_hidden_clouds_as_they_are() {
    let d = dir("hidden");
    let mut s = Session::default();
    insert(&mut s, &d, "shown", &plate(0.0));
    insert(&mut s, &d, "hidden", &plate(5.0));
    assert_eq!(selected(&mut s, json!({"box": [[-1, -1, -1], [1.5, 30, 6]]})), 80);
    s.execute("pointcloud.edit", &json!({"cloud": "hidden", "visible": false})).unwrap();
    for (action, left) in [("erase", vec![360, 400]), ("keep", vec![40, 400]), ("split", vec![360, 400, 40])] {
        let out = s.execute("pointcloud.apply_selection", &json!({"action": action})).unwrap();
        assert_eq!((out["points"].as_u64(), &out["hidden_clouds"]), (Some(40), &json!(["hidden"])), "{action}: {out}");
        assert_eq!(s.doc.point_clouds.iter().map(|c| c.len()).collect::<Vec<_>>(), left, "{action}");
        // Its selection stays for when it is shown again.
        assert_eq!(selected(&mut s, json!({})), 40, "{action}");
        // With only the hidden cloud selected, nothing happens.
        let out = s.execute("pointcloud.apply_selection", &json!({"action": action})).unwrap();
        assert_eq!((out["points"].as_u64(), out["erased"].as_u64()), (Some(0), Some(0)), "{out}");
        s.execute("edit.undo", &json!({})).unwrap();
        s.execute("pointcloud.edit", &json!({"cloud": "hidden", "visible": true})).unwrap();
        assert_eq!(selected(&mut s, json!({"box": [[-1, -1, -1], [1.5, 30, 6]]})), 80);
        s.execute("pointcloud.edit", &json!({"cloud": "hidden", "visible": false})).unwrap();
    }
    std::fs::remove_dir_all(d).unwrap();
}

#[test]
fn noise_removal_keeps_what_a_filter_hides_and_judges_with_it() {
    let d = dir("filtered");
    let mut s = Session::default();
    // A plate with a hidden stray and a shown one.
    let mut points = plate(0.0);
    points.push(([5.0, 5.0, 8.0], 1.0));
    points.push(([15.0, 5.0, 8.0], 0.0));
    insert(&mut s, &d, "scan", &points);
    s.execute("pointcloud.edit", &json!({"cloud": "scan", "filters": [{"property": "quality", "range": [-0.5, 0.5]}]})).unwrap();
    for method in ["neighbors", "plane"] {
        let out = s.execute("pointcloud.denoise", &json!({"cloud": "scan", "method": method, "radius": 12})).unwrap();
        // 200 of the plate and one stray have quality 1.
        assert_eq!((out["removed"].as_u64(), out["hidden_kept"].as_u64()), (Some(1), Some(201)), "{method}: {out}");
        assert_eq!(s.doc.point_clouds[0].len(), 401);
        // The filter's edge is no noise: the hidden half of the plate is still beside it.
        s.execute("edit.undo", &json!({})).unwrap();
    }
    std::fs::remove_dir_all(d).unwrap();
}

/// A number with a normal scatter of one, from `i`.
fn normal(i: usize) -> f64 {
    let (a, b) = ((jitter(i * 2) + 1.0) * 0.5, (jitter(i * 2 + 1) + 1.0) * 0.5);
    (-2.0 * (1.0 - a).max(1e-12).det_ln()).sqrt() * (std::f64::consts::TAU * b).det_cos()
}

/// What a point of a curved part is.
#[derive(Clone, Copy, PartialEq)]
enum On {
    Flat,
    Curve,
    Stray,
}

/// A fillet of radius `r` between two faces, or a face with a hole of radius `r` and its wall,
/// sampled at `density` points per mm² with a normal scatter of `noise` mm; and one point in fifty
/// moved 0.2 to 1 mm off the surface.
fn curved(hole: bool, r: f64, density: f64, noise: f64) -> Vec<([f64; 3], On)> {
    let mut drawn = 1_000 + (r * 100.0 + density * 7.0 + noise * 1000.0) as usize + usize::from(hole) * 13;
    let mut unit = move || {
        drawn += 1;
        (jitter(drawn * 3 + 1) + 1.0) * 0.5
    };
    let mut points: Vec<([f64; 3], [f64; 3], On)> = Vec::new();
    let count = |area: f64| (area * density) as usize;
    if hole {
        let mut left = count(24.0 * 24.0 - std::f64::consts::PI * r * r);
        while left > 0 {
            let (x, y) = (unit() * 24.0 - 12.0, unit() * 24.0 - 12.0);
            if x * x + y * y > r * r {
                points.push(([x, y, 0.0], [0.0, 0.0, 1.0], On::Flat));
                left -= 1;
            }
        }
        for _ in 0..count(std::f64::consts::TAU * r * 10.0) {
            let (sin, cos) = (unit() * std::f64::consts::TAU).det_sin_cos();
            points.push(([r * cos, r * sin, -unit() * 10.0], [cos, sin, 0.0], On::Curve));
        }
    } else {
        for _ in 0..count((30.0 - r) * 20.0) {
            points.push(([r + unit() * (30.0 - r), unit() * 20.0, 0.0], [0.0, 0.0, 1.0], On::Flat));
        }
        for _ in 0..count((20.0 - r) * 20.0) {
            points.push(([0.0, unit() * 20.0, r + unit() * (20.0 - r)], [1.0, 0.0, 0.0], On::Flat));
        }
        for _ in 0..count(std::f64::consts::FRAC_PI_2 * r * 20.0) {
            let (sin, cos) = (std::f64::consts::PI * (1.0 + unit() * 0.5)).det_sin_cos();
            points.push(([r + r * cos, unit() * 20.0, r + r * sin], [cos, 0.0, sin], On::Curve));
        }
    }
    let strays = (points.len() / 50).max(40);
    let mut moved = 0;
    while moved < strays {
        let at = (unit() * points.len() as f64) as usize % points.len();
        if points[at].2 != On::Stray {
            let off = (0.2 + unit() * 0.8) * if unit() < 0.5 { -1.0 } else { 1.0 };
            let (p, n, on) = &mut points[at];
            for k in 0..3 {
                p[k] += n[k] * off;
            }
            *on = On::Stray;
            moved += 1;
        }
    }
    points
        .into_iter()
        .enumerate()
        .map(|(i, (p, n, on))| (std::array::from_fn(|k| p[k] + n[k] * normal(i) * noise), on))
        .collect()
}

/// Fillets and holes of small radii keep their points, and the noise by them is still found.
#[test]
fn the_local_plane_follows_the_curve_of_fillets_and_holes() {
    let d = dir("curves");
    let mut table = String::from("shape radius density noise | good curve marked | strays found\n");
    let (mut worst, mut found_in_all, mut cases) = (0.0f64, 0.0, 0);
    let mut failures = Vec::new();
    for hole in [false, true] {
        for r in [1.0, 2.0, 3.0, 5.0] {
            for density in [1.0, 4.0] {
                for noise in [0.005, 0.02] {
                    let part = curved(hole, r, density, noise);
                    let mut s = Session::default();
                    let points: Vec<([f64; 3], f64)> = part.iter().map(|(p, _)| (*p, 0.0)).collect();
                    insert(&mut s, &d, "part", &points);
                    s.execute("pointcloud.denoise", &json!({"cloud": "part", "method": "plane", "preview": true})).unwrap();
                    let c = &s.doc.point_clouds[0];
                    let marked = s.cloud_selection.of(c).map_or_else(|| vec![false; part.len()], |m| m.marked.clone());
                    let share = |on: On| {
                        let all = part.iter().filter(|p| p.1 == on).count();
                        let taken = part.iter().zip(&marked).filter(|(p, m)| p.1 == on && **m).count();
                        100.0 * taken as f64 / all.max(1) as f64
                    };
                    let (good, stray) = (share(On::Curve), share(On::Stray));
                    let shape = if hole { "hole" } else { "fillet" };
                    table += &format!("{shape} {r} {density} {noise} | {good:.1}% | {stray:.1}%\n");
                    worst = worst.max(good);
                    found_in_all += stray;
                    cases += 1;
                    if good > 2.5 {
                        failures.push(format!("{shape} {r} {density} {noise}: {good:.1}% of the curve marked"));
                    }
                }
            }
        }
    }
    let found = found_in_all / f64::from(cases);
    println!("{table}worst {worst:.1}%, strays found {found:.1}% on average");
    assert!(failures.is_empty(), "{failures:#?}\n{table}");
    assert!(found > 80.0, "strays found {found:.1}%\n{table}");
    std::fs::remove_dir_all(d).unwrap();
}
