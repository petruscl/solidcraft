use solidcraft_doc::point_cloud::{Column, Floats, On};

use super::*;

/// `n` points with normals, colours and an intensity, enough to fill several E57 data packets
/// and pages.
fn cloud(n: usize) -> CloudData {
    let normal = |i: usize| [[1.0, 0.0, 0.0], [0.0, 0.6, 0.8], [0.0, 0.0, -1.0]][i % 3];
    CloudData {
        name: "a <cloud> & \"one\"".into(),
        positions: (0..n).map(|i| [i as f64 * 0.25, -1.5, 100.125]).collect(),
        normals: Some((0..n).map(normal).collect()),
        colors: Some((0..n).map(|i| [(i % 256) as u8, 1, 2]).collect()),
        columns: vec![Column { name: "intensity".into(), on: On::Point, integer: false, values: Floats((0..n).map(|i| i as f32).collect()) }],
        ..CloudData::default()
    }
}

#[test]
fn every_format_is_read_back_with_the_same_points_and_the_normals_it_holds() {
    let written = cloud(1500);
    for format in CloudFormat::ALL {
        let (bytes, lost) = write_point_cloud(std::slice::from_ref(&written), format).unwrap();
        let name = format!("scan.{}", format.extension());
        let read = crate::read_point_cloud(&bytes, &name, 1.0, 5000).unwrap();
        assert!(read.warnings.is_empty(), "{name}: {:?}", read.warnings);
        assert_eq!(read.points.len() / 3, 1500, "{name}");
        for (i, (p, q)) in read.points.as_chunks::<3>().0.iter().zip(&written.positions).enumerate() {
            let at = [read.origin.x, read.origin.y, read.origin.z];
            for k in 0..3 {
                assert!((at[k] + f64::from(p[k]) - q[k]).abs() < 1e-3, "{name} point {i}");
            }
        }
        assert_eq!(read.colors.len(), 4500, "{name}");
        assert_eq!(&read.colors[3..6], &[1, 1, 2], "{name}");
        let normals = read.complex.normal_columns();
        assert_eq!(normals.is_some(), format != CloudFormat::Pts, "{name}");
        assert_eq!(lost.contains(&"normals".to_string()), format == CloudFormat::Pts, "{name}");
        if let Some(at) = normals {
            for i in 0..1500 {
                let n = at.map(|c| read.complex.columns[c].values.0[i]);
                assert_eq!(n, written.normals.as_ref().unwrap()[i], "{name} normal {i}");
            }
        }
        // PTS keeps the intensity for other programs; reading a text file without names does not.
        if format != CloudFormat::Pts {
            assert_eq!(read.complex.column("intensity", On::Point).unwrap().values.0[7], 7.0, "{name}");
        }
    }
}

#[test]
fn e57_keeps_each_cloud_as_a_scan() {
    let mut second = cloud(3);
    second.normals = None;
    second.colors = None;
    let (bytes, lost) = write_point_cloud(&[cloud(2), second], CloudFormat::E57).unwrap();
    assert!(lost.is_empty(), "{lost:?}");
    let read = crate::read_point_cloud(&bytes, "two.e57", 1.0, 100).unwrap();
    assert_eq!(read.points.len() / 3, 5);
    assert_eq!(&read.colors[6..9], &[255, 255, 255]);
}

#[test]
fn ply_keeps_segments_triangles_and_their_numbers() {
    let mut c = cloud(3);
    c.segments = vec![0, 1];
    c.triangles = vec![0, 1, 2];
    c.columns.push(Column { name: "layer".into(), on: On::Triangle, integer: true, values: Floats(vec![4.0].into()) });
    let (bytes, lost) = write_point_cloud(&[c.clone()], CloudFormat::Ply).unwrap();
    assert!(lost.is_empty());
    let read = crate::read_point_cloud(&bytes, "mesh.ply", 1.0, 100).unwrap();
    assert_eq!((read.complex.segment_count(), read.complex.triangle_count()), (1, 1));
    assert_eq!(read.complex.column("layer", On::Triangle).unwrap().values.0[0], 4.0);
    let (_, lost) = write_point_cloud(&[c], CloudFormat::Xyz).unwrap();
    assert!(lost.contains(&"triangles".to_string()) && lost.contains(&"segments".to_string()), "{lost:?}");
}

#[test]
fn lists_that_do_not_match_the_points_are_refused() {
    let mut short = cloud(3);
    short.colors = Some(vec![[0; 3]]);
    assert!(write_point_cloud(&[short], CloudFormat::Ply).is_err());
    let mut outside = cloud(3);
    outside.segments = vec![0, 3];
    assert!(write_point_cloud(&[outside], CloudFormat::Ply).is_err());
    assert!(write_point_cloud(&[cloud(1), cloud(1)], CloudFormat::Ply).is_err());
}

#[test]
fn a_text_ply_is_read_back_as_the_binary_one() {
    let written = cloud(3);
    let text = crate::write_ply_text(&written).unwrap();
    assert!(text.starts_with(b"ply\nformat ascii 1.0\n"));
    let (binary, _) = write_point_cloud(std::slice::from_ref(&written), CloudFormat::Ply).unwrap();
    let read = |bytes: &[u8]| crate::point_cloud::read_point_cloud(bytes, "a.ply", 1.0, 100).unwrap();
    assert_eq!(format!("{:?}", read(&text)), format!("{:?}", read(&binary)));
}

#[test]
fn a_step_that_fails_stops_every_format_part_way() {
    let written = cloud(3 * STEP_POINTS);
    let mut formats: Vec<Option<CloudFormat>> = CloudFormat::ALL.into_iter().map(Some).collect();
    formats.push(None); // A text PLY.
    for format in formats {
        let mut last = 0;
        let mut step = |done: usize| {
            last = done;
            if done >= STEP_POINTS { Err(crate::IoError::Invalid("stop".into())) } else { Ok(()) }
        };
        let stopped = match format {
            Some(format) => write_point_cloud_in_steps(std::slice::from_ref(&written), format, &mut step).map(drop),
            None => write_ply_text_in_steps(&written, &mut step).map(drop),
        };
        assert!(stopped.is_err_and(|e| e.to_string().contains("stop")), "{format:?}");
        assert!(last < 2 * STEP_POINTS, "{format:?}: {last}");
    }
}
