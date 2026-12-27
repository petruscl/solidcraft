use serde_json::{Value, json};
use solidcraft_doc::point_cloud::PointCloud;

use crate::Session;

std::thread_local! {
    /// Cancels the watched export once it has gone this far, and what it reported.
    static CANCEL_AT: std::cell::Cell<Option<usize>> = const { std::cell::Cell::new(None) };
    static REPORTED: std::cell::RefCell<Vec<(usize, usize)>> = const { std::cell::RefCell::new(Vec::new()) };
}

pub(super) fn reached(done: usize, total: usize) {
    REPORTED.with(|r| r.borrow_mut().push((done, total)));
    if CANCEL_AT.with(|at| at.get()).is_some_and(|at| done >= at)
        && let Some(progress) = solidcraft_doc::progress::current()
    {
        progress.cancel();
    }
}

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

/// Two clouds of 50 000 points each, several steps long.
fn large(d: &std::path::Path) -> Session {
    let mut s = Session::default();
    for name in ["a", "b"] {
        let path = file(d, &format!("{name}.xyz"));
        let text: String = (0..50_000).map(|i| format!("{} {} 0\n", i % 250, i / 250)).collect();
        std::fs::write(&path, text).unwrap();
        s.execute("pointcloud.insert", &json!({"path": path, "units": "mm", "name": name})).unwrap();
    }
    s
}

fn listed(d: &std::path::Path) -> Vec<String> {
    let mut names: Vec<String> = std::fs::read_dir(d).unwrap().map(|e| e.unwrap().file_name().to_string_lossy().into_owned()).collect();
    names.sort();
    names
}

#[test]
fn one_file_reports_the_points_gone_through_and_a_cancel_part_way_leaves_nothing() {
    use solidcraft_doc::progress::{Progress, watch};
    let d = dir("steps");
    let mut s = large(&d);
    let before = listed(&d);
    for (ext, text) in [("ply", false), ("ply", true), ("e57", false), ("pcd", false), ("xyz", false), ("pts", false)] {
        // While the points are gathered, then while the file is written.
        for at in [60_000, 150_000] {
            REPORTED.with(|r| r.borrow_mut().clear());
            CANCEL_AT.with(|c| c.set(Some(at)));
            let path = file(&d, &format!("out.{ext}"));
            let progress = std::sync::Arc::new(Progress::default());
            let error = watch(progress, || s.execute("pointcloud.export", &json!({"path": path, "text": text}))).unwrap_err().to_string();
            assert!(error.contains("export canceled") && error.contains("no file was written"), "{ext} {at}: {error}");
            assert_eq!(listed(&d), before, "{ext} {at}");
            let reported = REPORTED.with(|r| r.borrow().clone());
            let last = reported.last().copied().unwrap();
            assert!(last.0 >= at && last.0 < at + 20_000 && last.1 == 200_000, "{ext} {at}: {last:?}");
            assert!(reported.windows(2).all(|w| w[0].0 <= w[1].0), "{ext} {at}");
        }
    }
    CANCEL_AT.with(|c| c.set(None));
    REPORTED.with(|r| r.borrow_mut().clear());
    let path = file(&d, "out.ply");
    watch(std::sync::Arc::new(Progress::default()), || s.execute("pointcloud.export", &json!({"path": path}))).unwrap();
    let reported = REPORTED.with(|r| r.borrow().clone());
    assert!(reported.iter().any(|(done, total)| *done > 0 && done < total), "{reported:?}");
    assert_eq!(reported.last(), Some(&(200_000, 200_000)));
    std::fs::remove_dir_all(&d).unwrap();
}

/// A cancel seen only while the temporary file reaches the disk takes that file away.
#[test]
fn a_cancel_as_the_file_reaches_the_disk_leaves_no_temporary_file() {
    use solidcraft_doc::progress::{Progress, watch};
    let d = dir("disk");
    let path = d.join("out.bin");
    std::fs::write(&path, b"old").unwrap();
    let progress = std::sync::Arc::new(Progress::default());
    progress.cancel();
    let replaced = watch(progress.clone(), || solidcraft_io::write_atomic(&path, &[1; 4_000_000], false));
    let created = watch(progress, || solidcraft_io::safe_write::create_atomic(&d.join("new.bin"), &[1; 4_000_000]));
    assert!(replaced.is_err() && created.is_err());
    assert_eq!(listed(&d), ["out.bin"]);
    assert_eq!(std::fs::read(&path).unwrap(), b"old");
    std::fs::remove_dir_all(&d).unwrap();
}
