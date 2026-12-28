//! `pointcloud.export`: the shown points of clouds, where they sit in the design, as files for
//! other programs.

use std::path::Path;

use serde_json::Value;
use solidcraft_doc::point_cloud::{MAX_POINTS, On, PointCloud, unit_scale};
use solidcraft_io::{CloudData, CloudFormat, IoError, STEP_POINTS};

use super::{cloud_normals, merge_points};
use crate::params::{bad, bool_, str_};
use crate::schema::point_cloud::{PointCloudExportResult, PointCloudExportedFile};
use crate::{EngineError, Result, Session};

const CMD: &str = "pointcloud.export";

/// One cloud's shown points, placed, in a unit of `scale` millimetres. With the second value,
/// what of the cloud cannot go in any file. `step` is told how many points have been gone through,
/// every [`STEP_POINTS`] and at the end, and stops the work with its error.
fn data(c: &PointCloud, scale: f64, step: &mut dyn FnMut(usize) -> Result<()>) -> Result<(CloudData, Vec<String>)> {
    let filter = c.view_filter();
    let mut shown: Vec<bool> = Vec::with_capacity(c.len());
    let mut positions = Vec::new();
    let mut kept: Vec<usize> = Vec::new();
    for i in 0..c.len() {
        if i.is_multiple_of(STEP_POINTS) {
            step(i)?;
        }
        let point = c.world_point(i).filter(|w| filter.keeps(i, *w));
        shown.push(point.is_some());
        if let Some(w) = point {
            positions.push([w.x / scale, w.y / scale, w.z / scale]);
            kept.push(i);
        }
    }
    let kept = || kept.iter().copied();
    let merge_points::Shared { columns, names, normals, discarded } = merge_points::shared(&[c]);
    // The segments and triangles among the shown points, renumbered, with their numbers.
    let (complex, _) = c.complex.induced(&shown);
    let columns = complex.columns.iter().filter(|k| k.on != On::Point || columns.iter().any(|p| p.name == k.name)).cloned().collect();
    let data = CloudData {
        name: c.name.clone(),
        positions,
        normals: normals.then(|| kept().filter_map(|i| c.world_normal(i)).map(|n| [n.x as f32, n.y as f32, n.z as f32]).collect()),
        colors: (!c.colors.is_empty()).then(|| kept().map(|i| c.colors.get(i).unwrap_or([255; 3])).collect()),
        columns,
        names,
        segments: complex.segments.0.to_vec(),
        triangles: complex.triangles.0.to_vec(),
    };
    step(c.len())?;
    Ok((data, discarded))
}

/// The clouds as one, keeping the point properties all of them have; what is lost goes to `lost`.
fn joined(clouds: &[&PointCloud], scale: f64, lost: &mut Vec<String>, step: &mut dyn FnMut(usize) -> Result<()>) -> Result<CloudData> {
    let merge_points::Shared { columns, names, normals, discarded } = merge_points::shared(clouds);
    lost.extend(discarded);
    let colored = clouds.iter().all(|c| !c.colors.is_empty());
    if !colored && clouds.iter().any(|c| !c.colors.is_empty()) {
        lost.push("colors".into());
    }
    let mut all = CloudData {
        name: "Point clouds".into(),
        normals: normals.then(Vec::new),
        colors: colored.then(Vec::new),
        columns,
        names,
        ..CloudData::default()
    };
    let mut values: Vec<Vec<f32>> = vec![Vec::new(); all.columns.len()];
    let mut before = 0;
    for c in clouds {
        let (one, _) = data(c, scale, &mut |i| step(before + i))?;
        before += c.len();
        let base = all.positions.len();
        if base + one.positions.len() > MAX_POINTS {
            return Err(bad(CMD, format!("more than {MAX_POINTS} points in one file: export one file per cloud")));
        }
        let base = u32::try_from(base).map_err(|_| bad(CMD, "too many points"))?;
        for (column, values) in all.columns.iter().zip(&mut values) {
            match one.columns.iter().find(|k| k.on == On::Point && k.name == column.name) {
                Some(k) => values.extend_from_slice(&k.values.0),
                None => values.resize(values.len() + one.positions.len(), 0.0),
            }
        }
        if one.columns.iter().any(|k| k.on != On::Point) {
            let what = "segment and triangle properties".to_string();
            if !lost.contains(&what) {
                lost.push(what);
            }
        }
        all.segments.extend(one.segments.iter().map(|i| i + base));
        all.triangles.extend(one.triangles.iter().map(|i| i + base));
        all.positions.extend(one.positions);
        if let (Some(all), Some(one)) = (all.normals.as_mut(), one.normals) {
            all.extend(one);
        }
        if let (Some(all), Some(one)) = (all.colors.as_mut(), one.colors) {
            all.extend(one);
        }
    }
    for (column, values) in all.columns.iter_mut().zip(values) {
        column.values.0 = values.into();
    }
    Ok(all)
}

fn canceled() -> Result<()> {
    if solidcraft_doc::progress::cancelled() {
        return Err(EngineError::Other("export canceled".into()));
    }
    Ok(())
}

/// A cloud's name as part of a file name.
fn file_part(name: &str) -> String {
    let part: String = name.chars().take(80).map(|c| if c.is_alphanumeric() || " -_.()".contains(c) { c } else { '_' }).collect();
    let part = part.trim_matches([' ', '.']);
    if part.is_empty() { "cloud".into() } else { part.into() }
}

/// `path` with each cloud's name before its extension, no two the same (ignoring case, as some
/// file systems do).
fn paths_for(path: &str, clouds: &[&PointCloud]) -> Result<Vec<String>> {
    let p = Path::new(path);
    let (Some(stem), Some(extension)) = (p.file_stem().and_then(|s| s.to_str()), p.extension().and_then(|e| e.to_str())) else {
        return Err(bad(CMD, "`path` has no file name"));
    };
    let mut taken = std::collections::BTreeSet::new();
    Ok(clouds
        .iter()
        .map(|c| {
            let base = format!("{stem}-{}", file_part(&c.name));
            let name = (1..)
                .map(|n| if n == 1 { base.clone() } else { format!("{base}-{n}") })
                .find(|n| taken.insert(n.to_lowercase()))
                .unwrap_or(base.clone());
            p.with_file_name(format!("{name}.{extension}")).to_string_lossy().into_owned()
        })
        .collect())
}

pub(super) fn export(s: &mut Session, p: &Value) -> Result<Value> {
    let path = str_(p, "path").filter(|p| !p.trim().is_empty()).ok_or_else(|| bad(CMD, "`path` is required"))?;
    let format = CloudFormat::of_path(path).ok_or_else(|| bad(CMD, "`path` must end in .ply, .e57, .pcd, .xyz, .pts or .asc"))?;
    let units = match str_(p, "units") {
        // The E57 standard stores lengths in metres.
        None if format == CloudFormat::E57 => "m",
        None => "mm",
        Some(u) if format == CloudFormat::E57 && !u.eq_ignore_ascii_case("m") => return Err(bad(CMD, "an E57 file is always in metres")),
        Some(u) => u,
    };
    let scale = unit_scale(units).ok_or_else(|| bad(CMD, "`units` must be mm, cm, m, in or ft"))?;
    let text = bool_(p, "text").unwrap_or(false);
    if text && format != CloudFormat::Ply {
        return Err(bad(CMD, "`text` is for a .ply file"));
    }
    let clouds: Vec<&PointCloud> = match p.get("clouds").filter(|v| !v.is_null()) {
        None => s.doc.point_clouds.iter().filter(|c| c.visible).collect(),
        Some(wanted) => {
            let mut from: Vec<usize> = Vec::new();
            for cloud in wanted.as_array().filter(|a| !a.is_empty()).ok_or_else(|| bad(CMD, "`clouds` must name at least one"))? {
                let i = super::find(s, &serde_json::json!({ "cloud": cloud }), CMD)?;
                if !from.contains(&i) {
                    from.push(i);
                }
            }
            from.iter().filter_map(|&i| s.doc.point_clouds.get(i)).collect()
        }
    };
    if clouds.is_empty() {
        return Err(bad(CMD, "there is no visible point cloud to export"));
    }
    // Normals an earlier version left behind are written as they should be, never as stored.
    let mut warnings = Vec::new();
    let checked = clouds.iter().map(|c| cloud_normals::checked(c, "in the file", &mut warnings)).collect::<Result<Vec<_>>>();
    // A cancel seen while the normals were checked is an export's cancel: nothing is written yet.
    let checked = match checked {
        Err(_) if solidcraft_doc::progress::cancelled() => {
            return Err(EngineError::Other("export canceled (no file was written)".into()));
        }
        checked => checked?,
    };
    let clouds: Vec<&PointCloud> = checked.iter().map(|c| c.as_ref()).collect();
    let separate = bool_(p, "separate").unwrap_or(false);
    let overwrite = bool_(p, "overwrite").unwrap_or(false);
    let paths = if separate { paths_for(path, &clouds)? } else { vec![path.to_string()] };
    // Every destination is judged before anything is written.
    let mut there = Vec::new();
    for path in &paths {
        solidcraft_io::vfs::check(path).map_err(|e| EngineError::Other(format!("{path}: {e}")))?;
        if !overwrite && (solidcraft_io::vfs::exists(path) || std::fs::symlink_metadata(path).is_ok()) {
            there.push(path.clone());
        }
    }
    if !there.is_empty() {
        return Err(bad(CMD, format!("already there (nothing was written; overwrite: true replaces them): {}", there.join(", "))));
    }
    let mut files: Vec<PointCloudExportedFile> = Vec::new();
    let mut lost: Vec<String> = Vec::new();
    // Progress is in points: each is gathered, then written.
    let count = |these: &[&PointCloud]| these.iter().map(|c| c.len()).sum::<usize>();
    let total = 2 * count(&clouds);
    let mut before = 0;
    let mut write = || -> Result<()> {
        for path in &paths {
            let these: Vec<&PointCloud> = match clouds.get(files.len()).filter(|_| separate) {
                Some(cloud) => vec![cloud],
                None => clouds.clone(),
            };
            let points_here = count(&these);
            let mut at = |done: usize| -> Result<()> {
                #[cfg(test)]
                tests::reached(before + done, total);
                canceled()?;
                solidcraft_doc::progress::item(Some((path, before + done, total)));
                Ok(())
            };
            at(0)?;
            let mut one_data = |c: &PointCloud, from: usize, at: &mut dyn FnMut(usize) -> Result<()>| -> Result<CloudData> {
                let (one, discarded) = data(c, scale, &mut |i| at(from + i))?;
                lost.extend(discarded);
                Ok(one)
            };
            let parts = if format == CloudFormat::E57 {
                let mut from = 0;
                let mut parts = Vec::new();
                for c in &these {
                    parts.push(one_data(c, from, &mut at)?);
                    from += c.len();
                }
                parts
            } else if let [one] = these.as_slice() {
                vec![one_data(one, 0, &mut at)?]
            } else {
                vec![joined(&these, scale, &mut lost, &mut at)?]
            };
            let points = parts.iter().map(|c| c.positions.len()).sum();
            if points == 0 {
                return Err(bad(CMD, "no point is shown"));
            }
            let mut step = |done: usize| at(points_here + done).map_err(|e| IoError::Invalid(e.to_string()));
            let written = match parts.as_slice() {
                [one] if text => solidcraft_io::write_ply_text_in_steps(one, &mut step).map(|bytes| (bytes, Vec::new())),
                _ => solidcraft_io::write_point_cloud_in_steps(&parts, format, &mut step),
            };
            // A writer a cancel stopped says only that it was canceled.
            canceled()?;
            let (bytes, not_stored) = written.map_err(|e| EngineError::Other(format!("{path}: {e}")))?;
            lost.extend(not_stored);
            at(2 * points_here)?;
            // The last chance: a file is either written whole or not at all.
            canceled()?;
            let written = if overwrite {
                solidcraft_io::write_atomic(Path::new(path), &bytes, false)
            } else {
                // Refuses a file that appeared since the check above.
                solidcraft_io::safe_write::create_atomic(Path::new(path), &bytes)
            };
            if let Err(e) = written {
                // Canceled while it reached the disk: the writer took its temporary file away.
                canceled()?;
                return Err(EngineError::Other(format!("{path}: {e}")));
            }
            before += 2 * points_here;
            files.push(PointCloudExportedFile { path: path.clone(), clouds: these.iter().map(|c| c.name.clone()).collect(), points });
        }
        Ok(())
    };
    if let Err(error) = write() {
        // A file is written whole or not at all; the ones finished before this one stay.
        let done: Vec<&str> = files.iter().map(|f| f.path.as_str()).collect();
        let written = if done.is_empty() { "no file was written".to_string() } else { format!("already written: {}", done.join(", ")) };
        return Err(EngineError::Other(format!("{error} ({written})")));
    }
    solidcraft_doc::progress::item(None);
    let mut not_stored: Vec<String> = Vec::new();
    for what in lost {
        if !not_stored.contains(&what) {
            not_stored.push(what);
        }
    }
    let result = PointCloudExportResult { files, units: units.to_ascii_lowercase(), not_stored, warnings, param_warnings: Vec::new() };
    serde_json::to_value(result).map_err(|e| EngineError::Other(e.to_string()))
}

#[cfg(test)]
#[path = "point_cloud_export_tests.rs"]
mod tests;
