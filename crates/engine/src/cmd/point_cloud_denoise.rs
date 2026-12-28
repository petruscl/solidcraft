//! Noise lying close to a surface: the points farther than a length from the surface their
//! neighbours make (`pointcloud.denoise` with `method: plane`).
//!
//! A point is noise only when a surface explains its neighbours and not the point. Spared are a
//! point on the plane of them all, one on a curved surface fitted to the nearest of them (a fillet,
//! a hole), and one on the plane of one of the faces around it (an edge, a corner). Where nothing
//! explains the neighbours, or two faces meet closer than the points resolve, the point is left
//! alone and counted as not judged.

use cad_geom::det::DetMath;
use solidcraft_doc::point_cloud::PointCloud;

use super::cloud_normals::{Grid, eigen, step};
use crate::Result;

const CMD: &str = "pointcloud.denoise";
/// Neighbours a point is judged by, at most, and at least: with fewer it is left alone.
const MOST: usize = 48;
const LEAST: usize = 6;
/// Faces looked for around a point before it is taken for noise, and triples of neighbours tried
/// for each.
const FACES: usize = 3;
const TRIES: usize = 40;
/// Points the noise is measured on.
const SAMPLES: usize = 800;
/// Neighbours the noise is measured with, on a plane and on a curved surface.
const NOISE_NEIGHBORS: usize = 24;
const NOISE_CURVED: usize = 16;
/// The nearest neighbours a curved surface is fitted to, smallest first: a tight curve shows only
/// in few of them, a gentle one is steadier with more.
const SCALES: [usize; 4] = [8, 12, 20, 32];
/// A curved surface explains neighbours when this share of them lies on it.
const SHARE: f64 = 0.9;
/// Past this the fit is too loose at the point to say anything about it.
const LEVERAGE: f64 = 1.0;
/// The room a curved surface is given over `max_error`: its own uncertainty.
const SLACK: f64 = 1.3;
/// Faces explain neighbours when this share of them lies on one of them.
const COVER: f64 = 0.85;
/// Two faces meet at a corner when their normals are this far apart (cosine), and a point within
/// this many spacings of both may lie on a round between them.
const CORNER_COS: f64 = 0.87;
const CORNER_SPACINGS: f64 = 2.0;

type P = [f64; 3];

/// A plane: a point on it and its unit normal.
#[derive(Clone, Copy)]
struct Plane {
    at: P,
    normal: P,
}

impl Plane {
    fn off(&self, p: P) -> f64 {
        (0..3).map(|k| (p[k] - self.at[k]) * self.normal[k]).sum::<f64>().abs()
    }
}

/// The plane that best fits `of` among `points`.
fn fit(points: &[P], of: &[u32]) -> Option<Plane> {
    frame(points, of).map(|(plane, _)| plane)
}

/// That plane, and two directions along it.
fn frame(points: &[P], of: &[u32]) -> Option<(Plane, [P; 2])> {
    if of.len() < 3 {
        return None;
    }
    let count = of.len() as f64;
    let mut mean = [0.0; 3];
    for p in of.iter().filter_map(|&i| points.get(i as usize)) {
        for k in 0..3 {
            mean[k] += p[k] / count;
        }
    }
    let mut m = [[0.0f64; 3]; 3];
    for p in of.iter().filter_map(|&i| points.get(i as usize)) {
        let d: P = std::array::from_fn(|k| p[k] - mean[k]);
        for r in 0..3 {
            for c in 0..3 {
                m[r][c] += d[r] * d[c] / count;
            }
        }
    }
    let (values, vectors) = eigen(m);
    let mut order = [0usize, 1, 2];
    order.sort_by(|a, b| values[*a].total_cmp(&values[*b]));
    let [normal, b, a] = order.map(|k| [vectors[0][k], vectors[1][k], vectors[2][k]]);
    Some((Plane { at: mean, normal }, [a, b]))
}

/// How a curved surface fitted to some neighbours stands to a point.
struct Curve {
    /// The point's distance from it.
    off: f64,
    /// How little the neighbours hold the surface at the point: its variance there, in units of the
    /// scatter's.
    leverage: f64,
    /// The share of the neighbours within the fit's band.
    share: f64,
}

/// Solves `a x = b` for a small symmetric system, by elimination with pivoting.
fn solve(a: &[[f64; 6]; 6], b: [f64; 6]) -> Option<[f64; 6]> {
    let mut m: [[f64; 7]; 6] = std::array::from_fn(|r| std::array::from_fn(|c| if c < 6 { a[r][c] } else { b[r] }));
    for c in 0..6 {
        let pivot = (c..6).max_by(|x, y| m[*x][c].abs().total_cmp(&m[*y][c].abs()))?;
        if !(m[pivot][c].abs() > 1e-12) {
            return None;
        }
        m.swap(c, pivot);
        let from = m[c];
        for (r, row) in m.iter_mut().enumerate() {
            if r != c {
                let f = row[c] / from[c];
                for (x, y) in row.iter_mut().zip(from) {
                    *x -= f * y;
                }
            }
        }
    }
    Some(std::array::from_fn(|i| m[i][6] / m[i][i]))
}

fn median(values: &mut [f64]) -> f64 {
    values.sort_by(f64::total_cmp);
    values.get(values.len() / 2).copied().unwrap_or(0.0)
}

/// The quadric `w = c0 + c1 u + c2 v + c3 u² + c4 uv + c5 v²` through the neighbours `of`, about
/// `at`, and how `at` stands to it. Neighbours far off it are dropped and it is fitted again, up to
/// `rounds` times; `band` is the distance that counts as lying on it.
fn curve(points: &[P], of: &[u32], at: P, band: f64, rounds: usize) -> Option<Curve> {
    let (plane, [t1, t2]) = frame(points, of)?;
    let n = plane.normal;
    let from = |q: &P| -> P { std::array::from_fn(|k| q[k] - at[k]) };
    let dot = |a: P, b: P| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let near: Vec<P> = of.iter().filter_map(|&i| points.get(i as usize)).map(from).collect();
    let scale = near.iter().map(|d| dot(*d, *d)).fold(0.0, f64::max).sqrt();
    let scale = if scale > 0.0 { scale } else { 1.0 };
    let rows: Vec<([f64; 6], f64)> = near
        .iter()
        .map(|d| {
            let (u, v) = (dot(*d, t1) / scale, dot(*d, t2) / scale);
            ([1.0, u, v, u * u, u * v, v * v], dot(*d, n))
        })
        .collect();
    let mut taken = vec![true; rows.len()];
    let mut best: Option<([f64; 6], [[f64; 6]; 6])> = None;
    let off = |c: &[f64; 6], (row, w): &([f64; 6], f64)| (c.iter().zip(row).map(|(a, b)| a * b).sum::<f64>() - w).abs();
    for _ in 0..rounds {
        let mut a = [[0.0f64; 6]; 6];
        let mut b = [0.0f64; 6];
        for ((row, w), _) in rows.iter().zip(&taken).filter(|(_, t)| **t) {
            for r in 0..6 {
                for c in 0..6 {
                    a[r][c] += row[r] * row[c];
                }
                b[r] += row[r] * w;
            }
        }
        for (r, row) in a.iter_mut().enumerate() {
            row[r] += 1e-9;
        }
        let c = solve(&a, b)?;
        best = Some((c, a));
        let mut apart: Vec<f64> = rows.iter().map(|r| off(&c, r)).collect();
        let cut = band.max(2.5 * median(&mut apart));
        let next: Vec<bool> = rows.iter().map(|r| off(&c, r) <= cut).collect();
        if next.iter().filter(|t| **t).count() < 7 || next == taken {
            break;
        }
        taken = next;
    }
    let (c, a) = best?;
    let share = rows.iter().filter(|r| off(&c, r) <= band).count() as f64 / rows.len().max(1) as f64;
    let leverage = solve(&a, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0]).map_or(f64::INFINITY, |h| h[0].max(0.0));
    let slope = (1.0 + (c[1] / scale).det_powi(2) + (c[2] / scale).det_powi(2)).sqrt();
    Some(Curve { off: c[0].abs() / slope, leverage, share })
}

/// The scatter of a scan about its surface and the distance between its points, both in mm.
#[derive(Clone, Copy, Debug)]
pub(super) struct Measured {
    pub noise: f64,
    pub spacing: f64,
}

impl Measured {
    /// The neighbourhood suggested, mm.
    pub fn radius(&self) -> f64 {
        (self.spacing * 6.0).max(self.noise * 8.0).max(1e-4)
    }

    /// The farthest a point of the surface may lie from it, suggested, mm: three times the noise,
    /// with a floor for a surface that has next to none.
    pub fn max_error(&self) -> f64 {
        (self.noise * 3.0).max(self.spacing * 0.1).max(1e-4)
    }
}

/// Measures a scan on a sample of its points. `None` for too few points.
pub(super) fn measure(points: &[P]) -> Option<Measured> {
    if points.len() <= NOISE_NEIGHBORS {
        return None;
    }
    let grid = Grid::new(points);
    let every = (points.len() / SAMPLES).max(1);
    let mut near = Vec::new();
    let (mut flat, mut curved, mut apart) = (Vec::new(), Vec::new(), Vec::new());
    for i in (0..points.len()).step_by(every) {
        grid.nearest(i, NOISE_NEIGHBORS, f64::INFINITY, &mut near);
        if let Some(d) = near.iter().map(|(d, _)| d.sqrt()).find(|d| *d > 0.0) {
            apart.push(d);
        }
        let ids: Vec<u32> = near.iter().map(|(_, j)| *j).collect();
        let Some(p) = points.get(i) else { continue };
        if let Some(plane) = fit(points, &ids) {
            flat.push(plane.off(*p));
        }
        // A curve reads as scatter against a plane, and not against a quadric.
        if let Some(c) = ids.get(..NOISE_CURVED).and_then(|ids| curve(points, ids, *p, 0.0, 3)) {
            curved.push(c.off / (1.0 + c.leverage).sqrt());
        }
    }
    // 1.4826 times the median distance is the standard deviation of a normal scatter, and the
    // points at edges or strays do not move the median.
    let flat = median(&mut flat);
    let noise = if curved.is_empty() { flat } else { flat.min(median(&mut curved)) };
    Some(Measured { noise: noise * 1.4826, spacing: median(&mut apart) })
}

/// What `judge` found, one flag per point.
pub(super) struct Judged {
    pub noise: Vec<bool>,
    /// Off the plane of their neighbours, yet on one of the faces around them.
    pub spared: usize,
    /// With too few neighbours within the radius.
    pub unjudged: usize,
}

/// A number from two: the same every run.
fn mix(a: u64, b: u64) -> u64 {
    let mut x = a.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ b.wrapping_add(0xD1B5_4A32_D192_ED03);
    x ^= x >> 31;
    x = x.wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x ^ (x >> 29)
}

/// The plane most of `of` lie within `reach` of, tried from triples of them, and those points.
fn face(points: &[P], of: &[u32], reach: f64, seed: u64) -> Option<(Plane, Vec<u32>)> {
    let n = of.len() as u64;
    if n < 3 {
        return None;
    }
    let get = |k: u64| of.get(k as usize).and_then(|&i| points.get(i as usize)).copied();
    let mut best: Option<(usize, Plane)> = None;
    for t in 0..TRIES as u64 {
        let pick = |k: u64| mix(seed, t * 3 + k) % n;
        let (a, b, c) = (pick(0), pick(1), pick(2));
        if a == b || b == c || a == c {
            continue;
        }
        let (Some(a), Some(b), Some(c)) = (get(a), get(b), get(c)) else { continue };
        let u: P = std::array::from_fn(|k| b[k] - a[k]);
        let v: P = std::array::from_fn(|k| c[k] - a[k]);
        let normal = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
        let length = normal.iter().map(|x| x * x).sum::<f64>().sqrt();
        if !(length > 1e-12) {
            continue;
        }
        let plane = Plane { at: a, normal: normal.map(|x| x / length) };
        let count = of.iter().filter(|&&i| points.get(i as usize).is_some_and(|p| plane.off(*p) <= reach)).count();
        if best.as_ref().is_none_or(|b| count > b.0) {
            best = Some((count, plane));
        }
    }
    let (_, rough) = best?;
    let within =
        |plane: &Plane| -> Vec<u32> { of.iter().copied().filter(|&i| points.get(i as usize).is_some_and(|p| plane.off(*p) <= reach)).collect() };
    let first = within(&rough);
    // Fitted again to all it holds: a plane of three noisy points leans.
    let plane = fit(points, &first).unwrap_or(rough);
    let inliers = within(&plane);
    Some(if inliers.len() >= first.len() { (plane, inliers) } else { (rough, first) })
}

/// What the surfaces around a point make of it.
#[derive(Debug, PartialEq)]
enum Verdict {
    Surface,
    Spared,
    Noise,
    Unjudged,
}

fn verdict(points: &[P], p: P, mut rest: Vec<u32>, max_error: f64, spacing: f64, seed: u64) -> Verdict {
    if rest.len() < LEAST {
        return Verdict::Unjudged;
    }
    let Some(plane) = fit(points, &rest) else { return Verdict::Unjudged };
    if plane.off(p) <= max_error {
        return Verdict::Surface;
    }
    let mut explained = false;
    // `rest` runs from the nearest, so its start is the smaller neighbourhood.
    if rest.len() >= SCALES[0] {
        for scale in SCALES {
            let ids = rest.get(..scale.min(rest.len())).unwrap_or(&rest);
            if let Some(c) = curve(points, ids, p, max_error, 4)
                && c.share >= SHARE
                && c.leverage < LEVERAGE
            {
                if c.off <= max_error * (1.0 + c.leverage).sqrt() * SLACK {
                    return Verdict::Spared;
                }
                explained = true;
            }
            if scale >= rest.len() {
                break;
            }
        }
    }
    // Off the plane of them all: at an edge it is on the plane of one of the faces.
    let all = rest.len();
    let support = LEAST.max(all / 6);
    let mut covered = 0;
    let mut close: Vec<P> = Vec::new();
    let mut corner = false;
    for round in 0..FACES {
        let Some((plane, inliers)) = face(points, &rest, max_error, mix(seed, round as u64)) else { break };
        if inliers.len() < support {
            break;
        }
        let off = plane.off(p);
        if off <= max_error {
            return Verdict::Spared;
        }
        if off <= CORNER_SPACINGS * spacing {
            let n = plane.normal;
            corner |= close.iter().any(|m| (m[0] * n[0] + m[1] * n[1] + m[2] * n[2]).abs() < CORNER_COS);
            close.push(n);
        }
        covered += inliers.len();
        rest.retain(|j| !inliers.contains(j));
    }
    explained |= covered as f64 >= COVER * all as f64;
    // Near two faces that meet, the point may be on a round too small for the points to show.
    if explained && !corner { Verdict::Noise } else { Verdict::Unjudged }
}

/// Which of the points `asked` marks lie farther than `max_error` from the surface their
/// neighbours within `radius` make. The others serve as neighbours only.
pub(super) fn judge(points: &[P], asked: &[bool], radius: f64, max_error: f64, spacing: f64) -> Result<Judged> {
    let grid = Grid::new(points);
    let mut noise = vec![false; points.len()];
    let (mut spared, mut unjudged) = (0, 0);
    let mut near = Vec::new();
    for (i, (p, flag)) in points.iter().zip(&mut noise).enumerate() {
        step(CMD, "Judging points", i, points.len())?;
        if !asked.get(i).copied().unwrap_or(false) {
            continue;
        }
        grid.nearest(i, MOST, radius, &mut near);
        let ids = near.iter().map(|(_, j)| *j).collect();
        match verdict(points, *p, ids, max_error, spacing, i as u64) {
            Verdict::Surface => {}
            Verdict::Spared => spared += 1,
            Verdict::Noise => *flag = true,
            Verdict::Unjudged => unjudged += 1,
        }
    }
    solidcraft_doc::progress::item(None);
    Ok(Judged { noise, spared, unjudged })
}

/// Every point of `c` where it sits in the design, with its number and whether the filters keep it.
pub(super) fn placed(c: &PointCloud) -> (Vec<usize>, Vec<P>, Vec<bool>) {
    let filter = c.view_filter();
    let mut out = (Vec::new(), Vec::new(), Vec::new());
    for (k, w) in (0..c.len()).filter_map(|k| c.world_point(k).map(|w| (k, w))) {
        out.0.push(k);
        out.1.push([w.x, w.y, w.z]);
        out.2.push(filter.keeps(k, w));
    }
    out
}
