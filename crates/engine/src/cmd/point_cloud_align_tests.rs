use cad_geom::det::DetMath;
use serde_json::{Value, json};

use crate::Session;

/// A grid over the faces of the box 0..40 × 0..30 × 0..10 mm, the top face's half past x = 20
/// raised by `defect`, all moved by `shift` after a turn of `deg` degrees about Z.
fn scanned(defect: f64, deg: f64, shift: [f64; 3]) -> Vec<[f64; 3]> {
    let mut points = Vec::new();
    let grid = |a: f64, b: f64| (1..20).flat_map(move |i| (1..20).map(move |j| (a * f64::from(i) / 20.0, b * f64::from(j) / 20.0)));
    for (x, y) in grid(40.0, 30.0) {
        points.push([x, y, 0.0]);
        points.push([x, y, 10.0 + if x > 20.0 { defect } else { 0.0 }]);
    }
    for (x, z) in grid(40.0, 10.0) {
        points.push([x, 0.0, z]);
        points.push([x, 30.0, z]);
    }
    for (y, z) in grid(30.0, 10.0) {
        points.push([0.0, y, z]);
        points.push([40.0, y, z]);
    }
    let (s, c) = deg.to_radians().det_sin_cos();
    points.iter().map(|p| [c * p[0] - s * p[1] + shift[0], s * p[0] + c * p[1] + shift[1], p[2] + shift[2]]).collect()
}

fn session(test: &str, points: &[[f64; 3]]) -> Session {
    let dir = std::env::temp_dir().join(format!("solidcraft-pointcloud-align-{test}-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("scan.xyz");
    let text: String = points.iter().map(|p| format!("{} {} {}\n", p[0], p[1], p[2])).collect();
    std::fs::write(&path, text).unwrap();
    let mut s = Session::default();
    s.execute("solid.box", &json!({"length": 40, "width": 30, "height": 10, "corner": [0, 0, 0], "body_name": "Box"})).unwrap();
    s.execute("pointcloud.insert", &json!({"path": path.to_string_lossy(), "name": "scan"})).unwrap();
    s
}

fn worst(s: &mut Session, faces: Option<&[u64]>) -> f64 {
    let mut p = json!({"cloud": "scan", "body": "Box"});
    if let Some(faces) = faces {
        p["faces"] = json!(faces);
    }
    s.execute("pointcloud.deviation", &p).unwrap()["max_abs_mm"].as_f64().unwrap()
}

/// The indices of the faces whose outward normals are `normals`.
fn faces(s: &mut Session, normals: &[[f64; 3]]) -> Vec<u64> {
    let all = s.execute("model.faces", &json!({"body": "Box"})).unwrap();
    normals
        .iter()
        .map(|want| {
            all["faces"]
                .as_array()
                .unwrap()
                .iter()
                .find(|f| f["plane_normal"].as_array().is_some_and(|n| (0..3).all(|i| (n[i].as_f64().unwrap() - want[i]).abs() < 1e-6)))
                .and_then(|f| f["index"].as_u64())
                .unwrap()
        })
        .collect()
}

fn f(v: &Value, k: &str) -> f64 {
    v[k].as_f64().unwrap_or(f64::NAN)
}

#[test]
fn a_best_fit_brings_a_moved_scan_back_as_one_undo_step() {
    let mut s = session("best", &scanned(0.0, 3.0, [0.8, -0.6, 0.5]));
    let body = s.doc.features.len();
    let start = s.doc.point_clouds[0].transform;
    let undo = s.undo.len();
    let r = s.execute("pointcloud.align_to_body", &json!({"cloud": "scan", "body": "Box"})).unwrap();
    assert_eq!((r["mode"].as_str(), r["moved"].as_bool(), r["constrained_dof"].as_u64()), (Some("best_fit"), Some(true), Some(6)), "{r}");
    assert!(f(&r, "rms_after_mm") < 0.01 && f(&r, "rms_before_mm") > 0.3, "{r}");
    assert!(worst(&mut s, None) < 0.05, "{r}");
    assert_eq!((s.undo.len(), s.doc.features.len()), (undo + 1, body), "only the cloud moved");
    s.execute("edit.undo", &json!({})).unwrap();
    assert_eq!(s.doc.point_clouds[0].transform, start);
}

#[test]
fn datum_faces_measure_a_defect_without_spreading_it() {
    let mut s = session("datum", &scanned(0.5, 2.0, [0.4, 0.3, -0.3]));
    let datum = faces(&mut s, &[[0.0, 0.0, -1.0], [0.0, -1.0, 0.0], [-1.0, 0.0, 0.0]]);
    let r = s.execute("pointcloud.align_to_body", &json!({"cloud": "scan", "body": "Box", "faces": datum})).unwrap();
    assert_eq!((r["mode"].as_str(), r["moved"].as_bool()), (Some("datum"), Some(true)), "{r}");
    assert!(f(&r, "rms_after_mm") < 0.01, "{r}");
    // The defect is measured whole; a best fit would share it out.
    assert!((worst(&mut s, None) - 0.5).abs() < 0.02, "{r}");
}

#[test]
fn one_datum_plane_moves_only_what_it_holds() {
    let mut s = session("plane", &scanned(0.0, 0.0, [0.3, 0.2, 0.4]));
    let datum = faces(&mut s, &[[0.0, 0.0, -1.0]]);
    let r = s.execute("pointcloud.align_to_body", &json!({"cloud": "scan", "body": "Box", "faces": datum})).unwrap();
    assert_eq!(r["constrained_dof"].as_u64(), Some(3), "{r}");
    let t = s.doc.point_clouds[0].transform;
    assert!((t[3][2] + 0.4).abs() < 1e-3 && t[3][0].abs() < 1e-3 && t[3][1].abs() < 1e-3, "{t:?}");
}

#[test]
fn a_cloud_that_already_fits_is_not_moved_and_a_far_one_is_refused() {
    let mut s = session("still", &scanned(0.0, 0.0, [0.0; 3]));
    let undo = s.undo.len();
    let r = s.execute("pointcloud.align_to_body", &json!({"cloud": "scan", "body": "Box"})).unwrap();
    assert_eq!((r["moved"].as_bool(), s.undo.len()), (Some(false), undo), "{r}");
    let mut far = session("far", &scanned(0.0, 0.0, [500.0, 0.0, 0.0]));
    assert!(far.execute("pointcloud.align_to_body", &json!({"cloud": "scan", "body": "Box"})).is_err());
    assert!(far.execute("pointcloud.align_to_body", &json!({"cloud": "scan", "body": "Nope"})).is_err());
}

#[test]
fn coloring_by_deviation_reuses_its_distances_until_something_measured_changes() {
    let mut s = session("color", &scanned(0.5, 0.0, [0.0; 3]));
    let mut run = |p: Value| s.execute("pointcloud.color_deviation", &p).unwrap();
    let first = run(json!({"cloud": "scan", "body": "Box"}));
    assert_eq!((first["mode"].as_str(), first["reused_distances"].as_bool()), (Some("tri_state"), Some(false)), "{first}");
    assert!(first["excess"].as_u64().unwrap() > 0 && first["lacking"].as_u64() == Some(0), "{first}");
    let wider = run(json!({"cloud": "scan", "body": "Box", "excess": 1.0, "mode": "rainbow", "bands": 5}));
    assert_eq!((wider["reused_distances"].as_bool(), wider["excess"].as_u64()), (Some(true), Some(0)), "{wider}");
    let cloud = &s.doc.point_clouds[0];
    assert_eq!(cloud.complex.deviation.as_ref().map(|d| (d.rainbow, d.bands)), Some((true, 5)));
    s.execute("pointcloud.edit", &json!({"cloud": "scan", "matrix": [1, 0, 0, 0.3, 0, 1, 0, 0, 0, 0, 1, 0]})).unwrap();
    let after = s.execute("pointcloud.color_deviation", &json!({"cloud": "scan", "body": "Box"})).unwrap();
    assert_eq!(after["reused_distances"], false, "the cloud moved: {after}");
    assert!(s.execute("pointcloud.color_deviation", &json!({"cloud": "scan", "body": "Box", "bands": 4})).is_err());
    assert!(s.execute("pointcloud.color_deviation", &json!({"cloud": "scan", "body": "Box", "excess_color": "red"})).is_err());
}

#[test]
fn a_cancelled_coloring_leaves_the_design_as_it_was() {
    let mut s = session("cancel", &scanned(0.5, 0.0, [0.0; 3]));
    let before = s.doc.clone();
    let progress = std::sync::Arc::new(solidcraft_doc::progress::Progress::default());
    progress.cancel();
    let stopped = solidcraft_doc::progress::watch(progress, || s.execute("pointcloud.color_deviation", &json!({"cloud": "scan", "body": "Box"})));
    assert!(matches!(stopped, Err(crate::EngineError::Cancelled(_))), "{stopped:?}");
    assert!(std::sync::Arc::ptr_eq(&before, &s.doc));
}
