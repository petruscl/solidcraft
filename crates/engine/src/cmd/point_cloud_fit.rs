//! The fit of points to a body's surfaces behind `pointcloud.align_to_body`: point to plane ICP
//! on the exact closest points, faces and normals. It uses the kernel alone.

use cad_geom::det::DetMath;
use cad_values::Vec3;
use solidcraft_kernel::points::ClassifiedPoint;
use solidcraft_kernel::{Body, BodyDistance, points_classify, points_closest};

/// Fewest points a step solves with.
pub(super) const FEWEST: usize = 6;
/// A move (mm, rotation counted at the cloud's radius) below which the fit has settled.
const SETTLED: f64 = 1e-5;
/// The largest turn of one step (radians).
const STEP_TURN: f64 = 0.17;

/// A rigid move: `p` goes to `r p + t`.
#[derive(Clone, Copy)]
pub(super) struct Move {
    pub(super) r: [[f64; 3]; 3],
    pub(super) t: [f64; 3],
}

impl Move {
    const NONE: Move = Move { r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], t: [0.0; 3] };

    pub(super) fn apply(&self, p: Vec3) -> Vec3 {
        let v = [p.x, p.y, p.z];
        let [x, y, z] = std::array::from_fn(|i| dot(self.r[i], v) + self.t[i]);
        Vec3::new(x, y, z)
    }

    /// `next` after this move.
    fn then(&self, next: &Move) -> Move {
        let r = std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| next.r[i][k] * self.r[k][j]).sum()));
        let t = std::array::from_fn(|i| dot(next.r[i], self.t) + next.t[i]);
        Move { r, t }
    }

    /// The turn by the rotation vector `w` about `about`, then the shift `t`.
    fn step(w: [f64; 3], about: [f64; 3], t: [f64; 3]) -> Move {
        let angle = dot(w, w).sqrt();
        let mut r = Move::NONE.r;
        if angle > 1e-15 {
            let a = w.map(|c| c / angle);
            let (s, c) = angle.det_sin_cos();
            let cross = [[0.0, -a[2], a[1]], [a[2], 0.0, -a[0]], [-a[1], a[0], 0.0]];
            r = std::array::from_fn(|i| std::array::from_fn(|j| if i == j { c } else { 0.0 } + (1.0 - c) * a[i] * a[j] + s * cross[i][j]));
        }
        let t = std::array::from_fn(|i| about[i] - dot(r[i], about) + t[i]);
        Move { r, t }
    }
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// The eigenvalues and eigenvectors (columns) of a symmetric 6 by 6 matrix, by Jacobi rotations.
fn eigen(mut a: [[f64; 6]; 6]) -> ([f64; 6], [[f64; 6]; 6]) {
    let mut v: [[f64; 6]; 6] = std::array::from_fn(|i| std::array::from_fn(|j| if i == j { 1.0 } else { 0.0 }));
    for _ in 0..60 {
        for p in 0..5 {
            for q in p + 1..6 {
                if a[p][q].abs() < 1e-300 {
                    continue;
                }
                let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
                let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for row in a.iter_mut() {
                    let (x, y) = (row[p], row[q]);
                    (row[p], row[q]) = (c * x - s * y, s * x + c * y);
                }
                let (rp, rq) = (a[p], a[q]);
                for k in 0..6 {
                    (a[p][k], a[q][k]) = (c * rp[k] - s * rq[k], s * rp[k] + c * rq[k]);
                }
                for row in v.iter_mut() {
                    let (x, y) = (row[p], row[q]);
                    (row[p], row[q]) = (c * x - s * y, s * x + c * y);
                }
            }
        }
    }
    (std::array::from_fn(|i| a[i][i]), v)
}

/// One point's pull: where it is, the surface normal at its closest point and its signed
/// distance to the tangent plane there.
struct Pull {
    at: [f64; 3],
    normal: [f64; 3],
    off: f64,
}

/// The step that brings the pulls' points onto their planes, turning about `center` (with
/// `radius` as the turn's unit of length), and how many of the six motions they hold.
fn solve(pulls: &[Pull], center: [f64; 3], radius: f64) -> (Move, usize, f64) {
    let mut a = [[0.0_f64; 6]; 6];
    let mut g = [0.0_f64; 6];
    for p in pulls {
        let q: [f64; 3] = std::array::from_fn(|i| (p.at[i] - center[i]) / radius);
        let n = p.normal;
        let turn = [q[1] * n[2] - q[2] * n[1], q[2] * n[0] - q[0] * n[2], q[0] * n[1] - q[1] * n[0]];
        let row = [turn[0], turn[1], turn[2], n[0], n[1], n[2]];
        for i in 0..6 {
            g[i] += row[i] * p.off;
            for j in 0..6 {
                a[i][j] += row[i] * row[j];
            }
        }
    }
    let (values, vectors) = eigen(a);
    let largest = values.iter().copied().fold(0.0, f64::max);
    let mut x = [0.0_f64; 6];
    let mut held = 0;
    for k in 0..6 {
        if values[k] <= largest * 1e-5 || values[k] <= 0.0 {
            continue;
        }
        held += 1;
        let along: f64 = (0..6).map(|i| vectors[i][k] * g[i]).sum();
        for i in 0..6 {
            x[i] -= vectors[i][k] * along / values[k];
        }
    }
    let mut w = [x[0] / radius, x[1] / radius, x[2] / radius];
    let angle = dot(w, w).sqrt();
    if angle > STEP_TURN {
        w = w.map(|c| c * STEP_TURN / angle);
    }
    let t = [x[3], x[4], x[5]];
    let size = dot(t, t).sqrt() + angle * radius;
    (Move::step(w, center, t), held, size)
}

/// The body and the datum faces a fit is made to.
struct Target<'a> {
    body: &'a solidcraft_kernel::Body,
    all: Vec<usize>,
    datum: Option<&'a [usize]>,
    max_distance: f64,
}

impl Target<'_> {
    /// Each point's closest point on the faces `faces`, `None` where the kernel has none.
    fn closest(&self, points: &[Vec3], faces: &[usize]) -> Result<Vec<Option<BodyDistance>>, String> {
        let found = points_closest(points, self.body, faces).map_err(|e| format!("the closest points: {e}"))?;
        if found.len() != points.len() {
            return Err("the measure did not answer every point".to_string());
        }
        Ok(found.into_iter().map(|d| d.filter(|d| d.distance.is_finite() && d.to.is_finite())).collect())
    }

    /// Each point's distance to the faces `faces`.
    fn distances(&self, points: &[Vec3], faces: &[usize]) -> Result<Vec<Option<f64>>, String> {
        Ok(self.closest(points, faces)?.into_iter().map(|d| d.map(|d| d.distance)).collect())
    }

    /// The pulls of `points` (by index) on the faces that guide the fit.
    fn pulls(&self, points: &[Vec3]) -> Result<Vec<(usize, Pull)>, String> {
        let found = self.closest(points, &self.all)?;
        let near: Vec<(usize, Vec3, Vec3, f64)> = points
            .iter()
            .zip(found)
            .enumerate()
            .filter_map(|(i, (&p, d))| d.filter(|d| d.distance <= self.max_distance).map(|d| (i, p, d.to, d.distance)))
            .collect();
        if near.is_empty() {
            return Ok(Vec::new());
        }
        let on: Vec<Vec3> = near.iter().map(|n| n.2).collect();
        let classes = points_classify(&on, self.body).map_err(|e| format!("the surface normals: {e}"))?;
        if classes.len() != on.len() {
            return Err("the normals did not answer every point".to_string());
        }
        Ok(near
            .into_iter()
            .zip(classes)
            .filter_map(|((i, p, q, distance), class)| {
                let ClassifiedPoint::On { face, normal } = class else { return None };
                if self.datum.is_some_and(|d| !d.contains(&face)) {
                    return None;
                }
                let normal = normal.value;
                let off = dot([p.x - q.x, p.y - q.y, p.z - q.z], normal);
                // Past a face's edge the way to the surface is not along its normal.
                if distance - off.abs() > 1e-4 + 0.01 * distance {
                    return None;
                }
                Some((i, Pull { at: [p.x, p.y, p.z], normal, off }))
            })
            .collect())
    }
}

/// The pulls within three times their spread (never under the tolerance): a few points far off
/// the surface (a stray, a feature the body lacks) do not steer the fit.
fn trimmed(pulls: Vec<(usize, Pull)>, floor: f64) -> Vec<Pull> {
    let mut sizes: Vec<f64> = pulls.iter().map(|p| p.1.off.abs()).collect();
    sizes.sort_by(f64::total_cmp);
    let cut = sizes.get(sizes.len() / 2).map_or(floor, |m| (3.0 * 1.4826 * m).max(floor));
    pulls.into_iter().map(|p| p.1).filter(|p| p.off.abs() <= cut).collect()
}

/// RMS of the distances, each at most `cap` (an unmeasured one counts as `cap`), and the share
/// within `tolerance`.
fn score(distances: &[Option<f64>], cap: f64, tolerance: f64) -> (f64, f64) {
    let n = distances.len().max(1) as f64;
    let sum: f64 = distances.iter().map(|d| d.map_or(cap, |d| d.min(cap))).map(|d| d * d).sum();
    let within = distances.iter().filter(|d| d.is_some_and(|d| d <= tolerance)).count();
    ((sum / n).sqrt(), within as f64 / n)
}

/// What a fit found.
pub(super) struct Fit {
    /// The move of the cloud in the design, to apply only when `moved`.
    pub(super) total: Move,
    pub(super) moved: bool,
    pub(super) settled: bool,
    /// The middle of the points used, before the move.
    pub(super) middle: Vec3,
    pub(super) iterations: usize,
    pub(super) used: usize,
    pub(super) held: usize,
    /// RMS and share within tolerance on the compared points, then the share of all points.
    pub(super) before: (f64, f64),
    pub(super) after: (f64, f64),
    pub(super) part_within: (f64, f64),
    /// For datums, the points on a datum face where the fit started and where it ended.
    pub datum_points: Option<(usize, usize)>,
}

/// Fits `points` (in the design, at least [`FEWEST`]) to `body`, guided by the faces `datum`
/// when given.
pub(super) fn fit(
    points: &[Vec3],
    body: &Body,
    datum: Option<&[usize]>,
    max_distance: f64,
    tolerance: f64,
    iterations: usize,
) -> Result<Fit, String> {
    let target = Target { body, all: (0..body.face_count()).collect(), datum, max_distance };
    let n = points.len() as f64;
    let middle = points.iter().fold([0.0; 3], |m, p| [m[0] + p.x / n, m[1] + p.y / n, m[2] + p.z / n]);
    let radius = (points.iter().map(|p| (p.x - middle[0]).det_powi(2) + (p.y - middle[1]).det_powi(2) + (p.z - middle[2]).det_powi(2)).sum::<f64>()
        / n)
        .sqrt()
        .max(1.0);

    let mut total = Move::NONE;
    let mut moved_points = points.to_vec();
    let (mut taken, mut used, mut held) = (0usize, 0usize, 0usize);
    let mut first_datum = 0usize;
    let mut last_datum: Vec<usize> = Vec::new();
    let mut settled = false;
    for k in 0..iterations {
        if solidcraft_doc::progress::cancelled() {
            return Err("cancelled".to_string());
        }
        solidcraft_doc::progress::item(Some(("Fitting to the body", k, iterations)));
        let pulls = target.pulls(&moved_points)?;
        last_datum = pulls.iter().map(|p| p.0).collect();
        if k == 0 {
            first_datum = last_datum.len();
        }
        let pulls = trimmed(pulls, tolerance);
        if pulls.len() < FEWEST {
            if k == 0 {
                // How far off it is, from some of the points.
                let some: Vec<Vec3> = points.iter().step_by(points.len().div_ceil(500).max(1)).copied().collect();
                let nearest = target.distances(&some, target.datum.unwrap_or(&target.all))?.into_iter().flatten().reduce(f64::min);
                let nearest = nearest
                    .filter(|d| *d > max_distance)
                    .map_or_else(String::new, |d| format!(" (the nearest cloud point is about {d:.0} mm from it)"));
                return Err(format!(
                    "fewer than {FEWEST} cloud points lie within {max_distance} mm of the {}{nearest}: move the cloud closer to the body first, or raise max_distance",
                    if target.datum.is_some() { "datum faces" } else { "body" }
                ));
            }
            break;
        }
        let at = total.apply(Vec3::new(middle[0], middle[1], middle[2]));
        let (next, dof, size) = solve(&pulls, [at.x, at.y, at.z], radius);
        (taken, used, held) = (k + 1, pulls.len(), dof);
        total = total.then(&next);
        moved_points = points.iter().map(|&p| total.apply(p)).collect();
        if size < SETTLED {
            settled = true;
            break;
        }
    }

    solidcraft_doc::progress::item(None);
    // Before and after on the same points.
    // For datums, the points that are on a datum face where the fit ends: at the start some on a
    // neighbouring face are nearest a datum one, and would count against it. A fit that loses most
    // of the datum points it started with is not taken.
    let lost = target.datum.is_some() && last_datum.len() * 2 < first_datum;
    let compared: Vec<usize> = match &target.datum {
        None => (0..points.len()).collect(),
        Some(_) => last_datum,
    };
    let pick = |from: &[Vec3]| -> Vec<Vec3> { compared.iter().filter_map(|&i| from.get(i).copied()).collect() };
    let faces = target.datum.unwrap_or(&target.all);
    let before = score(&target.distances(&pick(points), faces)?, max_distance, tolerance);
    let after = score(&target.distances(&pick(&moved_points), faces)?, max_distance, tolerance);
    let part_before = score(&target.distances(points, &target.all)?, max_distance, tolerance);
    let moved = !lost && after.0 < before.0 - 1e-6;
    let part_after = if moved { score(&target.distances(&moved_points, &target.all)?, max_distance, tolerance) } else { part_before };

    Ok(Fit {
        total,
        moved,
        settled,
        middle: Vec3::new(middle[0], middle[1], middle[2]),
        iterations: taken,
        used,
        held,
        before,
        after: if moved { after } else { before },
        part_within: (part_before.1, part_after.1),
        datum_points: target.datum.map(|_| (first_datum, compared.len())),
    })
}
