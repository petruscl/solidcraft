//! Normals of point clouds (`pointcloud.normals`): computed from each point's neighbours and
//! oriented over the surface when a cloud has none. Also the check that stored normals still
//! agree with their points: a cloud inserted with Y up by an earlier version had its points
//! stood up and its normals left as the file had them.

use cad_geom::det::DetMath;
use std::borrow::Cow;
use std::collections::{BinaryHeap, HashMap};

use serde_json::Value;
use solidcraft_doc::point_cloud::{Column, Floats, NORMAL_NAMES, On, PointCloud, Up};

use crate::params::{bad, bool_};
use crate::schema::point_cloud::{PointCloudNormals, PointCloudNormalsResult};
use crate::{EngineError, Result, Session};

const CMD: &str = "pointcloud.normals";
/// Neighbours a normal is fitted to when no radius is given, and the most with one.
const NEIGHBORS: usize = 16;
const MOST_IN_RADIUS: usize = 48;
/// Neighbours each point hands its side of the surface to.
const LINKS: usize = 10;
/// Cells searched each way before a point is taken for isolated.
const RINGS: i64 = 6;
/// Points between two reports of progress and checks for cancellation.
const BATCH: usize = 16_384;
/// Points the stored normals are checked on.
const SAMPLES: usize = 1_000;

/// Report how far the work is, and stop it when it was canceled.
pub(super) fn step(cmd: &str, stage: &str, done: usize, total: usize) -> Result<()> {
    if !done.is_multiple_of(BATCH) {
        return Ok(());
    }
    if solidcraft_doc::progress::cancelled() {
        return Err(EngineError::Other(format!("{cmd}: canceled, nothing was changed")));
    }
    solidcraft_doc::progress::item(Some((stage, done, total)));
    Ok(())
}

type P = [f64; 3];

fn dot(a: P, b: P) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn unit(a: P) -> Option<P> {
    let length = dot(a, a).sqrt();
    (length.is_finite() && length > 1e-12).then(|| a.map(|v| v / length))
}

/// The points in cells of a grid, to find each one's neighbours.
pub(super) struct Grid<'a> {
    points: &'a [P],
    size: f64,
    low: P,
    cells: HashMap<[i64; 3], (usize, usize)>,
    order: Vec<u32>,
}

impl<'a> Grid<'a> {
    pub(super) fn new(points: &'a [P]) -> Grid<'a> {
        let mut low = [f64::INFINITY; 3];
        let mut high = [f64::NEG_INFINITY; 3];
        for q in points {
            for k in 0..3 {
                low[k] = low[k].min(q[k]);
                high[k] = high[k].max(q[k]);
            }
        }
        // Cells sized for a scan's points, which lie on surfaces: about `NEIGHBORS` to a cell.
        let [x, y, z]: P = std::array::from_fn(|k| (high[k] - low[k]).max(1e-9));
        let area = 2.0 * (x * y + y * z + z * x);
        let size = (area * NEIGHBORS as f64 / points.len().max(1) as f64).sqrt().max(1e-9);
        let mut grid = Grid { points, size, low, cells: HashMap::new(), order: Vec::new() };
        let mut keyed: Vec<([i64; 3], u32)> = points.iter().enumerate().map(|(i, q)| (grid.cell(*q), i as u32)).collect();
        keyed.sort_unstable();
        for (at, (cell, i)) in keyed.into_iter().enumerate() {
            grid.cells.entry(cell).or_insert((at, at)).1 = at + 1;
            grid.order.push(i);
        }
        grid
    }

    fn cell(&self, q: P) -> [i64; 3] {
        std::array::from_fn(|k| ((q[k] - self.low[k]) / self.size) as i64)
    }

    /// The `most` points nearest to point `i` (not itself) and within `reach` mm, nearest first,
    /// each with its squared distance. `near` is the buffer filled.
    pub(super) fn nearest(&self, i: usize, most: usize, reach: f64, near: &mut Vec<(f64, u32)>) {
        near.clear();
        let Some(&q) = self.points.get(i) else { return };
        let at = self.cell(q);
        for ring in 0..=RINGS {
            for x in -ring..=ring {
                for y in -ring..=ring {
                    // Only the shell: inside it, the rings before have looked.
                    let edge = x.abs() == ring || y.abs() == ring;
                    let each = if edge || ring == 0 { 1 } else { 2 * ring };
                    let mut z = -ring;
                    while z <= ring {
                        if let Some(&(from, to)) = self.cells.get(&[at[0] + x, at[1] + y, at[2] + z]) {
                            for &j in self.order.get(from..to).unwrap_or_default() {
                                let Some(&o) = self.points.get(j as usize) else { continue };
                                let d = sub(o, q);
                                let d = dot(d, d);
                                if j as usize != i && d <= reach * reach {
                                    near.push((d, j));
                                }
                            }
                        }
                        z += each;
                    }
                }
            }
            near.sort_by(|a, b| a.0.total_cmp(&b.0));
            near.truncate(most);
            // Every point nearer than `ring * size` has been seen.
            let seen = ring as f64 * self.size;
            if seen >= reach || (near.len() == most && near.last().is_some_and(|(d, _)| d.sqrt() <= seen)) {
                break;
            }
        }
    }
}

/// The direction the points `q` and `near` spread least in, with how flat they lie (the share of
/// their spread along it). `None` for fewer than three points or points on one line.
fn fit(points: &[P], q: usize, near: &[(f64, u32)]) -> Option<(P, f64)> {
    if near.len() < 2 {
        return None;
    }
    let all = || std::iter::once(q).chain(near.iter().map(|(_, j)| *j as usize)).filter_map(|i| points.get(i).copied());
    let count = (near.len() + 1) as f64;
    let mean = all().fold([0.0; 3], |m, p| [m[0] + p[0] / count, m[1] + p[1] / count, m[2] + p[2] / count]);
    let mut m = [[0.0f64; 3]; 3];
    for p in all() {
        let d = sub(p, mean);
        for r in 0..3 {
            for c in 0..3 {
                m[r][c] += d[r] * d[c] / count;
            }
        }
    }
    let (values, vectors) = eigen(m);
    let mut order = [0usize, 1, 2];
    order.sort_by(|a, b| values[*a].total_cmp(&values[*b]));
    let total: f64 = values.iter().sum();
    let [least, middle, most] = order.map(|k| values[k]);
    // Points on a line leave the direction across it free.
    if !(total > 1e-18 && middle > 1e-6 * most) {
        return None;
    }
    let k = order[0];
    let normal = unit([vectors[0][k], vectors[1][k], vectors[2][k]])?;
    Some((normal, (least / total).max(0.0)))
}

/// Eigenvalues of a symmetric 3x3 matrix and its eigenvectors in the columns, by Jacobi's turns.
#[allow(clippy::indexing_slicing)]
pub(super) fn eigen(mut a: [[f64; 3]; 3]) -> ([f64; 3], [[f64; 3]; 3]) {
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..24 {
        let (p, q) = [(0, 1), (0, 2), (1, 2)].into_iter().max_by(|x, y| a[x.0][x.1].abs().total_cmp(&a[y.0][y.1].abs())).unwrap_or((0, 1));
        if a[p][q].abs() <= 1e-15 * (a[0][0].abs() + a[1][1].abs() + a[2][2].abs()) {
            break;
        }
        let angle = 0.5 * (2.0 * a[p][q]).det_atan2(a[q][q] - a[p][p]);
        let (sin, cos) = angle.det_sin_cos();
        for row in &mut a {
            let (x, y) = (row[p], row[q]);
            row[p] = cos * x - sin * y;
            row[q] = sin * x + cos * y;
        }
        let (first, second) = (a[p], a[q]);
        a[p] = std::array::from_fn(|k| cos * first[k] - sin * second[k]);
        a[q] = std::array::from_fn(|k| sin * first[k] + cos * second[k]);
        for row in &mut v {
            let (x, y) = (row[p], row[q]);
            row[p] = cos * x - sin * y;
            row[q] = sin * x + cos * y;
        }
    }
    ([a[0][0], a[1][1], a[2][2]], v)
}

fn own_points(c: &PointCloud) -> Vec<P> {
    c.points.iter().map(|p| p.map(f64::from)).collect()
}

/// The stored normals, in the frame of the points; `None` without them.
fn stored(c: &PointCloud) -> Option<[std::sync::Arc<[f32]>; 3]> {
    let at = c.complex.normal_columns()?;
    let [x, y, z] = at.map(|i| c.complex.columns.get(i).map(|k| k.values.0.clone()));
    Some([x?, y?, z?])
}

/// What the points say of the stored normals.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Agreement {
    /// They stand on the points as they are.
    Fine,
    /// They were left behind when the points were turned from Y up: they stand once turned.
    Unturned,
    /// Neither can be told. `mixed`: some agree one way and some the other.
    Unsure { mixed: bool },
}

/// Compares the stored normals of up to [`SAMPLES`] points with the surface around each, as they
/// are and turned from Y up. Every history that leaves them behind needs that same turn.
pub(super) fn agreement(c: &PointCloud) -> Result<Option<Agreement>> {
    let Some(normals) = stored(c) else { return Ok(None) };
    let points = own_points(c);
    let grid = Grid::new(&points);
    let every = (points.len() / SAMPLES).max(1);
    let (mut fitted, mut fit_stored) = (0usize, 0.0);
    let (mut told, mut as_stored, mut turned, mut fit_turned) = (0usize, 0usize, 0usize, 0.0);
    let mut near = Vec::new();
    for i in (0..points.len()).step_by(every) {
        if solidcraft_doc::progress::cancelled() {
            return Err(EngineError::Other("canceled, nothing was changed".into()));
        }
        let value = |k: usize| normals.get(k).and_then(|v| v.get(i)).map_or(0.0, |v| f64::from(*v));
        let Some(n) = unit([value(0), value(1), value(2)]) else { continue };
        grid.nearest(i, NEIGHBORS, f64::INFINITY, &mut near);
        let Some((surface, _)) = fit(&points, i, &near).filter(|(_, spread)| *spread < 0.1) else { continue };
        let a = dot(n, surface).abs();
        let b = dot(Up::Y.stand(n), surface).abs();
        fitted += 1;
        fit_stored += a;
        if (a - b).abs() > 0.3 {
            told += 1;
            if a > b {
                as_stored += 1;
            } else {
                turned += 1;
                fit_turned += b;
            }
        }
    }
    let unsure = |mixed| Some(Agreement::Unsure { mixed });
    Ok(if told >= 10 {
        if as_stored * 10 >= told * 9 {
            Some(Agreement::Fine)
        } else if turned * 10 >= told * 9 && fit_turned >= 0.7 * turned as f64 {
            Some(Agreement::Unturned)
        } else {
            unsure(true)
        }
    } else if fitted >= 10 && fit_stored >= 0.8 * fitted as f64 {
        // Normals along X read the same either way.
        Some(Agreement::Fine)
    } else {
        unsure(false)
    })
}

/// Whether a cloud the points cannot speak for is one to warn about: an earlier version left
/// normals behind only on a cloud stood up from Y, or when it was turned after.
fn suspect(c: &PointCloud, mixed: bool) -> bool {
    mixed || c.up == Up::Y
}

/// `c` with its normals standing on its points, for a command that writes them elsewhere (`into`:
/// where, for the warning). Normals that cannot be confirmed are kept and said so.
pub(super) fn checked<'a>(c: &'a PointCloud, into: &str, warnings: &mut Vec<String>) -> Result<Cow<'a, PointCloud>> {
    Ok(match agreement(c)? {
        Some(Agreement::Unturned) => {
            let mut fixed = c.clone();
            fixed.turn_normals(&|n| Up::Y.stand(n));
            warnings.push(format!(
                "{}: its normals had not been turned with its up axis (inserted by an earlier version). They are corrected {into}. Run Compute Normals on it to correct the cloud itself.",
                c.name
            ));
            Cow::Owned(fixed)
        }
        Some(Agreement::Unsure { mixed }) if suspect(c, mixed) => {
            warnings.push(format!(
                "{}: its normals could not be confirmed against its points and may be wrong {into} (an earlier version did not turn them with the up axis). Insert its file again to be sure.",
                c.name
            ));
            Cow::Borrowed(c)
        }
        _ => Cow::Borrowed(c),
    })
}

struct Computed {
    normals: Vec<P>,
    radius: f64,
    groups: usize,
    without: usize,
    /// Points whose side was told, outward or up.
    oriented: usize,
}

/// Normals of the points of `c`, in their own frame. With `orient`, neighbours are turned to the
/// same side, and each group of linked points is turned outward from its middle, or up (design Z)
/// where it is too flat to have an outside.
fn compute(c: &PointCloud, radius: Option<f64>, orient: bool) -> Result<Computed> {
    let points = own_points(c);
    let n = points.len();
    let grid = Grid::new(&points);
    let (most, reach) = radius.map_or((NEIGHBORS, f64::INFINITY), |r| (MOST_IN_RADIUS, r));
    let mut normals: Vec<P> = vec![[0.0; 3]; n];
    let mut links: Vec<u32> = vec![u32::MAX; n.saturating_mul(LINKS)];
    let mut spans: Vec<f64> = Vec::new();
    let mut near = Vec::new();
    for i in 0..n {
        step(CMD, "Computing normals", i, n)?;
        // One neighbour more than is used, to know whether the limit cut a given radius short.
        grid.nearest(i, most + 1, reach, &mut near);
        let cut = near.len() > most;
        near.truncate(most);
        let Some((normal, _)) = fit(&points, i, &near) else { continue };
        if let Some(slot) = normals.get_mut(i) {
            *slot = normal;
        }
        if i % (n / SAMPLES).max(1) == 0
            && let Some((d, _)) = near.last()
        {
            // A given radius is used whole unless the limit cut it.
            spans.push(match radius {
                Some(r) if !cut => r,
                _ => d.sqrt(),
            });
        }
        if let Some(row) = links.get_mut(i * LINKS..(i + 1) * LINKS) {
            for (slot, (_, j)) in row.iter_mut().zip(&near) {
                *slot = *j;
            }
        }
    }
    let fitted: Vec<bool> = normals.iter().map(|v| *v != [0.0; 3]).collect();
    let has = |i: usize| fitted.get(i).copied().unwrap_or(false);
    let without = (0..n).filter(|i| !has(*i)).count();
    spans.sort_by(f64::total_cmp);
    let radius = spans.get(spans.len() / 2).copied().or(radius).unwrap_or(0.0);
    let mut groups = 0;
    let mut oriented = 0;
    if orient {
        // Links both ways: a point may be another's neighbour without having it for one.
        let mut starts = vec![0usize; n + 1];
        let pairs =
            || links.chunks(LINKS).enumerate().flat_map(move |(i, row)| row.iter().filter(|j| **j != u32::MAX).map(move |j| (i, *j as usize)));
        for (i, j) in pairs().filter(|(i, j)| has(*i) && has(*j)) {
            for k in [i, j] {
                if let Some(s) = starts.get_mut(k + 1) {
                    *s += 1;
                }
            }
        }
        for k in 1..starts.len() {
            let before = starts.get(k - 1).copied().unwrap_or(0);
            if let Some(s) = starts.get_mut(k) {
                *s += before;
            }
        }
        let mut fill = starts.clone();
        let mut graph = vec![0u32; starts.last().copied().unwrap_or(0)];
        for (i, j) in pairs().filter(|(i, j)| has(*i) && has(*j)) {
            for (from, to) in [(i, j), (j, i)] {
                if let Some(at) = fill.get_mut(from) {
                    if let Some(slot) = graph.get_mut(*at) {
                        *slot = to as u32;
                    }
                    *at += 1;
                }
            }
        }
        let mut visited = vec![false; n];
        let mut group: Vec<usize> = Vec::new();
        // The surest link first: (how parallel, point, from which).
        let mut front: BinaryHeap<(u64, u32, u32)> = BinaryHeap::new();
        let mut done = 0;
        for start in 0..n {
            if !has(start) || visited.get(start).copied().unwrap_or(true) {
                continue;
            }
            groups += 1;
            group.clear();
            front.push((0, start as u32, start as u32));
            while let Some((_, i, from)) = front.pop() {
                let (i, from) = (i as usize, from as usize);
                if std::mem::replace(visited.get_mut(i).ok_or_else(|| bad(CMD, "point"))?, true) {
                    continue;
                }
                step(CMD, "Orienting normals", done, n)?;
                done += 1;
                let side = normals.get(from).copied().unwrap_or_default();
                if let Some(v) = normals.get_mut(i)
                    && dot(*v, side) < 0.0
                {
                    *v = v.map(|x| -x);
                }
                group.push(i);
                let mine = normals.get(i).copied().unwrap_or_default();
                let range = starts.get(i).copied().unwrap_or(0)..starts.get(i + 1).copied().unwrap_or(0);
                for &j in graph.get(range).unwrap_or_default() {
                    if !visited.get(j as usize).copied().unwrap_or(true) {
                        let parallel = dot(mine, normals.get(j as usize).copied().unwrap_or_default()).abs();
                        front.push(((parallel.clamp(0.0, 1.0) * 1e9) as u64, j, i as u32));
                    }
                }
            }
            let count = group.len().max(1) as f64;
            let middle =
                group.iter().filter_map(|&i| points.get(i)).fold([0.0; 3], |m, p| [m[0] + p[0] / count, m[1] + p[1] / count, m[2] + p[2] / count]);
            let (mut outward, mut scale, mut up) = (0.0, 0.0, 0.0);
            for &i in &group {
                let (Some(p), Some(v)) = (points.get(i), normals.get(i)) else { continue };
                let from_middle = sub(*p, middle);
                outward += dot(*v, from_middle);
                scale += dot(from_middle, from_middle).sqrt();
                up += solidcraft_doc::apply_vector(&c.transform, cad_values::Vec3::new(v[0], v[1], v[2])).z;
            }
            let outside = outward.abs() > 0.05 * scale;
            // A flat group standing on edge has no outside and no side that is up.
            if outside || up.abs() > 0.05 * count {
                oriented += group.len();
            }
            let flip = if outside { outward < 0.0 } else { up < 0.0 };
            if flip {
                for &i in &group {
                    if let Some(v) = normals.get_mut(i) {
                        *v = v.map(|x| -x);
                    }
                }
            }
        }
    }
    solidcraft_doc::progress::item(None);
    Ok(Computed { normals, radius, groups, without, oriented })
}

/// Puts `normals` on the cloud in place of any it has.
fn put(c: &mut PointCloud, normals: &[P]) {
    if let Some(at) = c.complex.normal_columns() {
        let mut k = 0;
        c.complex.columns.retain(|_| {
            let keep = !at.contains(&k);
            k += 1;
            keep
        });
    }
    for (k, name) in NORMAL_NAMES[0].iter().enumerate() {
        let values: Vec<f32> = normals.iter().map(|v| v[k] as f32).collect();
        c.complex.columns.push(Column { name: (*name).to_string(), on: On::Point, integer: false, values: Floats(values.into()) });
    }
}

pub(super) fn normals(s: &mut Session, p: &Value) -> Result<Value> {
    let wanted = p.get("clouds").and_then(Value::as_array).filter(|a| !a.is_empty()).ok_or_else(|| bad(CMD, "`clouds` must name at least one"))?;
    let radius = match p.get("radius") {
        None | Some(Value::Null) => None,
        Some(v) => {
            Some(v.as_f64().filter(|r| r.is_finite() && *r > 0.0 && *r <= 1e6).ok_or_else(|| bad(CMD, "`radius` must be a positive length in mm"))?)
        }
    };
    let recompute = bool_(p, "recompute").unwrap_or(false);
    let orient = bool_(p, "orient").unwrap_or(true);
    let flip = bool_(p, "flip").unwrap_or(false);
    let mut from: Vec<usize> = Vec::new();
    for cloud in wanted {
        let i = super::find(s, &serde_json::json!({ "cloud": cloud }), CMD)?;
        if !from.contains(&i) {
            from.push(i);
        }
    }
    let mut report = Vec::new();
    let mut warnings = Vec::new();
    // Every cloud is worked out before any is written: a refusal or a cancel changes nothing.
    let mut changed: Vec<(usize, PointCloud)> = Vec::new();
    for i in from {
        let c = s.doc.point_clouds.get(i).ok_or_else(|| bad(CMD, "point cloud"))?;
        let mut of = PointCloudNormals {
            cloud: c.id,
            name: c.name.clone(),
            action: "kept".into(),
            points: c.len(),
            radius: None,
            computed: None,
            oriented: None,
            groups: None,
            without_normal: None,
        };
        let mut next = None;
        if c.complex.normal_columns().is_some() && !recompute {
            match agreement(c)? {
                Some(Agreement::Unturned) => {
                    let mut fixed = c.clone();
                    fixed.turn_normals(&|n| Up::Y.stand(n));
                    of.action = "corrected".into();
                    next = Some(fixed);
                }
                Some(Agreement::Unsure { mixed }) if suspect(c, mixed) => {
                    of.action = "unconfirmed".into();
                    warnings.push(format!(
                        "{}: its normals could not be confirmed against its points. Insert its file again, or compute them anew with recompute.",
                        c.name
                    ));
                }
                _ => (),
            }
            if flip {
                let mut flipped = next.take().unwrap_or_else(|| c.clone());
                flipped.turn_normals(&|n| n.map(|v| -v));
                of.action = "flipped".into();
                next = Some(flipped);
            }
        } else {
            let mut made = compute(c, radius, orient)?;
            if flip {
                made.normals.iter_mut().for_each(|v| *v = v.map(|x| -x));
            }
            if made.without == c.len() {
                return Err(bad(CMD, format!("`{}` has no point with neighbors enough for a normal: try a larger radius", c.name)));
            }
            let mut fitted = c.clone();
            put(&mut fitted, &made.normals);
            of.action = "computed".into();
            of.radius = Some(made.radius);
            let share = |n: usize| n as f64 / c.len().max(1) as f64;
            of.computed = Some(share(c.len() - made.without));
            of.oriented = Some(share(made.oriented));
            of.groups = Some(made.groups);
            of.without_normal = Some(made.without);
            next = Some(fitted);
        }
        if let Some(cloud) = next {
            cloud.check()?;
            changed.push((i, cloud));
        }
        report.push(of);
    }
    if !changed.is_empty() {
        let doc = s.doc_mut();
        for (i, cloud) in changed {
            if let Some(slot) = doc.point_clouds.get_mut(i) {
                *slot = cloud;
            }
        }
    }
    serde_json::to_value(PointCloudNormalsResult { clouds: report, warnings, param_warnings: Vec::new() })
        .map_err(|e| EngineError::Other(e.to_string()))
}

#[cfg(test)]
#[path = "point_cloud_normals_tests.rs"]
mod tests;
