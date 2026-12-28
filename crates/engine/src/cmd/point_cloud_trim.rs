//! Taking points out of a scan: by an area drawn in the view, and by their distance to the others.
//! The points leave the design (undo brings them back); the file they came from is not touched, so
//! `pointcloud.reload` reads them again.

use cad_geom::det::DetMath;
use std::collections::HashMap;
use std::sync::Arc;

use solidcraft_doc::point_cloud::{Colors, On, PointCloud, Points};

/// Keeps the points `keep` marks, with their colours and point properties. Clouds with segments or
/// triangles are refused by the callers, so no index over the points needs rewriting.
pub(super) fn retain(c: &mut PointCloud, keep: &[bool]) {
    let kept = |i: usize| keep.get(i).copied().unwrap_or(false);
    let pick = |i: &usize| kept(*i);
    let n = c.len();
    let points: Vec<f32> = (0..n).filter(pick).filter_map(|i| c.points.get(i)).flatten().collect();
    if !c.colors.is_empty() {
        let colors: Vec<u8> = (0..n).filter(pick).filter_map(|i| c.colors.get(i)).flatten().collect();
        c.colors = Colors(colors.into());
    }
    for column in c.complex.columns.iter_mut().filter(|column| column.on == On::Point) {
        let values: Vec<f32> = column.values.0.iter().enumerate().filter(|(i, _)| kept(*i)).map(|(_, v)| *v).collect();
        column.values.0 = Arc::from(values);
    }
    c.points = Points::new(points.into());
}

/// Whether `(x, y)` lies inside the closed outline, by the even-odd rule.
pub(super) fn inside(outline: &[[f64; 2]], [x, y]: [f64; 2]) -> bool {
    let mut within = false;
    let Some(mut last) = outline.last().copied() else { return false };
    for &[ax, ay] in outline {
        let [bx, by] = last;
        if (ay > y) != (by > y) && x < (bx - ax) * (y - ay) / (by - ay) + ax {
            within = !within;
        }
        last = [ax, ay];
    }
    within
}

/// Where a world point shows under a row-major 4x4 view-projection, in normalized device
/// coordinates. `None` behind the eye.
pub(super) fn project(view: &[f64; 16], p: [f64; 3]) -> Option<[f64; 2]> {
    let row = |r: usize| {
        let m = view.get(r * 4..r * 4 + 4).unwrap_or(&[0.0; 4]);
        m.iter().zip([p[0], p[1], p[2], 1.0]).map(|(a, b)| a * b).sum::<f64>()
    };
    let w = row(3);
    (w > 1e-9).then(|| [row(0) / w, row(1) / w])
}

/// Which points stand with the rest: those whose mean distance to their `neighbors` nearest is at
/// most `sigma` standard deviations over the cloud's mean of it. `None` for a cloud of too few
/// points to judge.
pub(super) fn steady(points: &[[f32; 3]], neighbors: usize, sigma: f64) -> Option<Vec<bool>> {
    if points.len() <= neighbors {
        return None;
    }
    let p: Vec<[f64; 3]> = points.iter().map(|p| p.map(f64::from)).collect();
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for q in &p {
        for k in 0..3 {
            lo[k] = lo[k].min(q[k]);
            hi[k] = hi[k].max(q[k]);
        }
    }
    // Cells sized for a scan's points, which lie on surfaces: about `neighbors` to a cell.
    let extent: [f64; 3] = std::array::from_fn(|k| (hi[k] - lo[k]).max(1e-9));
    let area = 2.0 * (extent[0] * extent[1] + extent[1] * extent[2] + extent[0] * extent[2]);
    let size = (area * neighbors as f64 / p.len() as f64).sqrt().max(1e-9);
    let cell = |q: &[f64; 3]| -> [i64; 3] { std::array::from_fn(|k| ((q[k] - lo[k]) / size) as i64) };
    let mut grid: HashMap<[i64; 3], Vec<usize>> = HashMap::new();
    for (i, q) in p.iter().enumerate() {
        grid.entry(cell(q)).or_default().push(i);
    }
    /// Cells searched each way before a point is taken for isolated.
    const RINGS: i64 = 4;
    let mean: Vec<f64> = p
        .iter()
        .enumerate()
        .map(|(i, q)| {
            let at = cell(q);
            let mut near: Vec<f64> = Vec::new();
            for ring in 0..=RINGS {
                for x in -ring..=ring {
                    for y in -ring..=ring {
                        for z in -ring..=ring {
                            if x.abs().max(y.abs()).max(z.abs()) != ring {
                                continue;
                            }
                            let Some(cell) = grid.get(&[at[0] + x, at[1] + y, at[2] + z]) else { continue };
                            near.extend(
                                cell.iter()
                                    .filter(|j| **j != i)
                                    .filter_map(|&j| p.get(j))
                                    .map(|o| (0..3).map(|k| (o[k] - q[k]).det_powi(2)).sum::<f64>()),
                            );
                        }
                    }
                }
                // Every cell nearer than `ring * size` has been seen.
                near.sort_by(f64::total_cmp);
                near.truncate(neighbors);
                if near.len() == neighbors && near.last().is_some_and(|d| d.sqrt() <= ring as f64 * size) {
                    break;
                }
            }
            if near.len() < neighbors {
                return f64::INFINITY;
            }
            near.iter().map(|d| d.sqrt()).sum::<f64>() / neighbors as f64
        })
        .collect();
    let finite: Vec<f64> = mean.iter().copied().filter(|d| d.is_finite()).collect();
    if finite.is_empty() {
        return None;
    }
    let average = finite.iter().sum::<f64>() / finite.len() as f64;
    let deviation = (finite.iter().map(|d| (d - average).det_powi(2)).sum::<f64>() / finite.len() as f64).sqrt();
    let limit = average + sigma * deviation;
    Some(mean.iter().map(|d| *d <= limit).collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_outline_holds_what_is_inside_it() {
        let l_shape = [[0.0, 0.0], [2.0, 0.0], [2.0, 1.0], [1.0, 1.0], [1.0, 2.0], [0.0, 2.0]];
        assert!(inside(&l_shape, [0.5, 1.5]) && inside(&l_shape, [1.5, 0.5]));
        assert!(!inside(&l_shape, [1.5, 1.5]) && !inside(&l_shape, [-1.0, 0.5]));
    }

    #[test]
    fn stray_points_stand_out_from_a_surface() {
        let mut points: Vec<[f32; 3]> = (0..400).map(|i| [(i % 20) as f32, (i / 20) as f32, 0.0]).collect();
        points.extend([[5.0, 5.0, 30.0], [-40.0, 0.0, 0.0]]);
        let keep = steady(&points, 8, 2.0).unwrap();
        assert!(keep[..400].iter().all(|k| *k));
        assert_eq!(&keep[400..], &[false, false]);
        assert!(steady(&points[..5], 8, 2.0).is_none());
    }
}
