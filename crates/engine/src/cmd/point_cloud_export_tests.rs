use serde_json::{Value, json};
use solidcraft_doc::point_cloud::PointCloud;

use crate::Session;

fn dir(test: &str) -> std::path::PathBuf {
    let d = std::env::temp_dir().join(format!("solidcraft-pointcloud-export-{test}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    d
}

fn file(d: &std::path::Path, name: &str) -> String {
    d.join(name).to_string_lossy().into_owned()
}

/// Three coloured points with normals, placed a quarter turn about Z and moved.
fn placed(d: &std::path::Path) -> Session {
    let path = file(d, "in.ply");
    let header = "ply\nformat ascii 1.0\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\nproperty float nx\n\
                  property float ny\nproperty float nz\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
    std::fs::write(&path, format!("{header}0 0 0 1 0 0 9 8 7\n2 0 0 0 1 0 6 5 4\n0 3 1 0 0 1 3 2 1\n")).unwrap();
    let mut s = Session::default();
    s.execute("pointcloud.insert", &json!({"path": path, "units": "mm", "center": false, "name": "a"})).unwrap();
    s.execute("pointcloud.edit", &json!({"cloud": "a", "matrix": [0, -1, 0, 10, 1, 0, 0, 20, 0, 0, 1, 30]})).unwrap();
    s
}

fn points(c: &PointCloud) -> Vec<[i64; 3]> {
    (0..c.len()).map(|i| c.world_point(i).map(|p| [p.x, p.y, p.z].map(|v| (v * 100.0).round() as i64)).unwrap()).collect()
}

fn normals(c: &PointCloud) -> Vec<[i64; 3]> {
    (0..c.len()).filter_map(|i| c.world_normal(i)).map(|n| [n.x, n.y, n.z].map(|v| v.round() as i64)).collect()
}

fn read_back(path: &str, units: &str) -> PointCloud {
    let mut s = Session::default();
    s.execute("pointcloud.insert", &json!({"path": path, "units": units, "center": false})).unwrap();
    s.doc.point_clouds[0].clone()
}

#[test]
fn each_format_reads_back_where_the_cloud_sits() {
    let d = dir("formats");
    let mut s = placed(&d);
    let source = s.doc.point_clouds[0].clone();
    for (ext, units) in [("ply", "mm"), ("e57", "m"), ("pcd", "mm"), ("xyz", "mm"), ("asc", "mm"), ("pts", "mm")] {
        let path = file(&d, &format!("out.{ext}"));
        let out = s.execute("pointcloud.export", &json!({"path": path})).unwrap();
        assert_eq!((out["units"].as_str(), out["files"][0]["points"].as_u64()), (Some(units), Some(3)), "{ext}");
        assert_eq!(out["not_stored"], if ext == "pts" { json!(["normals"]) } else { json!([]) }, "{ext}");
        let back = read_back(&path, units);
        assert_eq!(points(&back), points(&source), "{ext}");
        assert_eq!(normals(&back), if ext == "pts" { Vec::new() } else { normals(&source) }, "{ext}");
        assert_eq!(back.colors, source.colors, "{ext}");
    }
    // Another unit: the same place in the design.
    let path = file(&d, "inch.ply");
    s.execute("pointcloud.export", &json!({"path": path, "units": "in"})).unwrap();
    assert_eq!(points(&read_back(&path, "in")), points(&source));
    assert!(s.execute("pointcloud.export", &json!({"path": file(&d, "mm.e57"), "units": "mm"})).is_err());
    assert!(s.execute("pointcloud.export", &json!({"path": file(&d, "out.stl")})).is_err());
    std::fs::remove_dir_all(&d).unwrap();
}

#[test]
fn several_clouds_go_in_one_file_or_one_each_and_nothing_is_replaced_unasked() {
    let d = dir("many");
    let mut s = placed(&d);
    let plain = file(&d, "plain.xyz");
    std::fs::write(&plain, "5 5 5\n6 6 6\n").unwrap();
    s.execute("pointcloud.insert", &json!({"path": plain, "units": "mm", "center": false, "name": "a/b"})).unwrap();

    let path = file(&d, "all.ply");
    let out = s.execute("pointcloud.export", &json!({"path": path})).unwrap();
    assert_eq!(out["files"][0]["points"].as_u64(), Some(5));
    assert_eq!(out["not_stored"], json!(["normals", "colors"]));

    let before = std::fs::read(&path).unwrap();
    let e = s.execute("pointcloud.export", &json!({"path": path, "clouds": ["a"]})).unwrap_err();
    assert!(e.to_string().contains("overwrite"), "{e}");
    assert_eq!(std::fs::read(&path).unwrap(), before);
    s.execute("pointcloud.export", &json!({"path": path, "clouds": ["a"], "overwrite": true})).unwrap();
    assert_ne!(std::fs::read(&path).unwrap(), before);

    let each = file(&d, "each.ply");
    let out = s.execute("pointcloud.export", &json!({"path": each, "separate": true})).unwrap();
    let written: Vec<&str> = out["files"].as_array().unwrap().iter().filter_map(|f| f["path"].as_str()).collect();
    assert_eq!(written, [file(&d, "each-a.ply"), file(&d, "each-a_b.ply")]);
    // One of them is there: none is written.
    std::fs::remove_file(written[0]).unwrap();
    assert!(s.execute("pointcloud.export", &json!({"path": each, "separate": true})).is_err());
    assert!(!std::path::Path::new(&file(&d, "each-a.ply")).exists());

    // Hidden clouds are left out unless named.
    s.execute("pointcloud.edit", &json!({"cloud": "a", "visible": false})).unwrap();
    let out = s.execute("pointcloud.export", &json!({"path": file(&d, "shown.pcd")})).unwrap();
    assert_eq!(out["files"][0]["clouds"], json!(["a/b"]));
    s.execute("pointcloud.edit", &json!({"cloud": "a/b", "visible": false})).unwrap();
    assert!(s.execute("pointcloud.export", &json!({"path": file(&d, "none.pcd")})).is_err());
    let listed: Value = s.execute("pointcloud.export", &json!({"path": file(&d, "named.pcd"), "clouds": ["a"]})).unwrap();
    assert_eq!(listed["files"][0]["points"].as_u64(), Some(3));
    std::fs::remove_dir_all(&d).unwrap();
}

#[test]
fn a_ply_can_be_text_and_no_other_format_can() {
    let d = dir("text");
    let mut s = placed(&d);
    let path = file(&d, "text.ply");
    s.execute("pointcloud.export", &json!({"path": path, "text": true})).unwrap();
    assert!(std::fs::read(&path).unwrap().starts_with(b"ply\nformat ascii 1.0\n"));
    assert_eq!(read_back(&path, "mm").len(), 3 * s.doc.point_clouds.len());
    assert!(s.execute("pointcloud.export", &json!({"path": file(&d, "text.xyz"), "text": true})).is_err());
    std::fs::remove_dir_all(&d).ok();
}
