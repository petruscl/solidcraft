//! Orthogonal-distance fits of a plane, a circle and a cylinder to points.
//!
//! The points are expected near the origin (the caller takes their middle off), so that a scan far
//! from the design's origin loses nothing. Each fit starts from a least median of squares search
//! over small random samples (the same ones on every run), which a few gross points do not
//! mislead, and is refined by Levenberg-Marquardt on the distances to the surface. A cylinder whose
//! axis is known is solved by [`crate::cylinder::fit_along`].

// Every index is below the fixed length of its array (3 coordinates, MAX_PARAMS unknowns). Counts
// of points are far below the floats' exact range.
#![allow(
    clippy::indexing_slicing,
    clippy::needless_range_loop,
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::many_single_char_names,
    clippy::similar_names
)]

use std::f64::consts::{PI, TAU};

use cad_values::Vec2;

use crate::cylinder::{fit_along, sampled_span};
use crate::det;
use crate::eigen::symmetric3;
use crate::vector::{add, cross, dot, length, length_and_unit, scaled, sub, unit_ortho_vectors};

/// A point or direction.
pub type P = [f64; 3];

/// `a` made unit; `None` for one shorter than 1e-12 or not finite.
#[must_use]
pub fn unit(a: P) -> Option<P> {
    length_and_unit(a)
        .filter(|(n, _)| *n > 1e-12)
        .map(|(_, u)| u)
}

/// `a` turned so that its largest component is positive: the same axis is always given one way.
#[must_use]
pub fn oriented(a: P) -> P {
    let big = if a[2].abs() >= a[0].abs() && a[2].abs() >= a[1].abs() {
        a[2]
    } else if a[1].abs() >= a[0].abs() {
        a[1]
    } else {
        a[0]
    };
    if big < 0.0 { scaled(a, -1.0) } else { a }
}

/// Two unit vectors square to the unit `a` and to each other, with `u × v = a`.
#[must_use]
pub fn basis(a: P) -> (P, P) {
    unit_ortho_vectors(a, None).map_or(([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]), |[_, u, v]| (u, v))
}

/// The middle of `points`.
#[must_use]
pub fn centroid(points: &[P]) -> P {
    let n = points.len().max(1) as f64;
    points
        .iter()
        .fold([0.0; 3], |m, p| add(m, scaled(*p, 1.0 / n)))
}

/// The principal directions of `points` about `about`: mean square spreads, ascending, and axes.
#[must_use]
pub fn principal(points: &[P], about: P) -> ([f64; 3], [P; 3]) {
    let n = points.len().max(1) as f64;
    let mut m = [[0.0; 3]; 3];
    for p in points {
        let d = sub(*p, about);
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] += d[i] * d[j] / n;
            }
        }
    }
    match symmetric3(m) {
        Ok(e) => (
            e.values.map(|v| v.max(0.0)),
            std::array::from_fn(|k| [e.vectors[0][k], e.vectors[1][k], e.vectors[2][k]]),
        ),
        // No spread is told, which the callers refuse as a line or a spot.
        Err(_) => (
            [0.0; 3],
            [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        ),
    }
}

/// A surface or curve being fitted.
#[derive(Clone, Copy, Debug)]
pub enum Shape {
    /// Through `c` with unit normal `n`.
    Plane {
        /// A point of the plane.
        c: P,
        /// Its unit normal.
        n: P,
    },
    /// In the plane of the first two coordinates.
    Circle {
        /// The centre.
        c: [f64; 2],
        /// The radius.
        r: f64,
    },
    /// Around the line through `c` along the unit `a`.
    Cylinder {
        /// A point of the axis.
        c: P,
        /// The unit axis.
        a: P,
        /// The radius.
        r: f64,
    },
}

/// What of a shape a fit may change.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Free {
    /// Every parameter.
    All,
    /// The direction (a plane's normal, a cylinder's axis) stays as given.
    FixedDirection,
}

const MAX_PARAMS: usize = 5;
type Row = [f64; MAX_PARAMS];

impl Shape {
    /// The signed distance of `p`: along a plane's normal, outward from a circle or cylinder.
    #[must_use]
    pub fn residual(&self, p: P) -> f64 {
        match *self {
            Shape::Plane { c, n } => dot(sub(p, c), n),
            Shape::Circle { c, r } => det::hypot(p[0] - c[0], p[1] - c[1]) - r,
            Shape::Cylinder { c, a, r } => {
                let d = sub(p, c);
                length(sub(d, scaled(a, dot(d, a)))) - r
            }
        }
    }

    fn params(&self, free: Free) -> usize {
        match (self, free) {
            (Shape::Plane { .. }, Free::FixedDirection) => 1,
            (Shape::Cylinder { .. }, Free::All) => 5,
            _ => 3,
        }
    }

    /// The residual of `p` and how it changes with each parameter.
    fn row(&self, p: P, free: Free) -> (f64, Row) {
        match *self {
            Shape::Plane { c, n } => {
                let d = sub(p, c);
                let r = dot(d, n);
                match free {
                    Free::FixedDirection => (r, [-1.0, 0.0, 0.0, 0.0, 0.0]),
                    Free::All => {
                        let (u, v) = basis(n);
                        (r, [-1.0, dot(d, u), dot(d, v), 0.0, 0.0])
                    }
                }
            }
            Shape::Circle { c, r } => {
                let (x, y) = (p[0] - c[0], p[1] - c[1]);
                let rho = det::hypot(x, y);
                let (nx, ny) = if rho > 1e-12 {
                    (x / rho, y / rho)
                } else {
                    (0.0, 0.0)
                };
                (rho - r, [-nx, -ny, -1.0, 0.0, 0.0])
            }
            Shape::Cylinder { c, a, r } => {
                let d = sub(p, c);
                let t = dot(d, a);
                let q = sub(d, scaled(a, t));
                let rho = length(q);
                let n = if rho > 1e-12 {
                    scaled(q, 1.0 / rho)
                } else {
                    [0.0; 3]
                };
                let (u, v) = basis(a);
                let (nu, nv) = (dot(n, u), dot(n, v));
                match free {
                    Free::All => (rho - r, [-nu, -nv, -1.0, -t * nu, -t * nv]),
                    Free::FixedDirection => (rho - r, [-nu, -nv, -1.0, 0.0, 0.0]),
                }
            }
        }
    }

    fn step(&self, d: &Row, free: Free) -> Shape {
        match *self {
            Shape::Plane { c, n } => {
                let c = add(c, scaled(n, d[0]));
                let n = match free {
                    Free::FixedDirection => n,
                    Free::All => {
                        let (u, v) = basis(n);
                        unit(add(n, add(scaled(u, d[1]), scaled(v, d[2])))).unwrap_or(n)
                    }
                };
                Shape::Plane { c, n }
            }
            Shape::Circle { c, r } => Shape::Circle {
                c: [c[0] + d[0], c[1] + d[1]],
                r: r + d[2],
            },
            Shape::Cylinder { c, a, r } => {
                let (u, v) = basis(a);
                let c = add(c, add(scaled(u, d[0]), scaled(v, d[1])));
                let a = match free {
                    Free::FixedDirection => a,
                    Free::All => unit(add(a, add(scaled(u, d[3]), scaled(v, d[4])))).unwrap_or(a),
                };
                // The axis point stays the one nearest the origin, the middle of the points.
                let c = sub(c, scaled(a, dot(c, a)));
                Shape::Cylinder { c, a, r: r + d[2] }
            }
        }
    }
}

fn cost(shape: &Shape, points: &[P]) -> f64 {
    points
        .iter()
        .map(|p| det::powi(shape.residual(*p), 2))
        .sum()
}

/// `J^T J` and `J^T r` over `points`.
fn normal_equations(
    shape: &Shape,
    points: &[P],
    free: Free,
) -> ([[f64; MAX_PARAMS]; MAX_PARAMS], Row) {
    let mut a = [[0.0; MAX_PARAMS]; MAX_PARAMS];
    let mut g = [0.0; MAX_PARAMS];
    for p in points {
        let (r, row) = shape.row(*p, free);
        for i in 0..MAX_PARAMS {
            g[i] += row[i] * r;
            for j in 0..MAX_PARAMS {
                a[i][j] += row[i] * row[j];
            }
        }
    }
    (a, g)
}

/// Solves the first `n` of `a x = b` by elimination with pivoting; `None` when singular.
fn solve(mut a: [[f64; MAX_PARAMS]; MAX_PARAMS], mut b: Row, n: usize) -> Option<Row> {
    for k in 0..n {
        let pivot = (k..n).max_by(|&i, &j| a[i][k].abs().total_cmp(&a[j][k].abs()))?;
        if a[pivot][k].abs() <= 1e-300 || a[pivot][k].is_nan() {
            return None;
        }
        a.swap(k, pivot);
        b.swap(k, pivot);
        for i in k + 1..n {
            let f = a[i][k] / a[k][k];
            for j in k..n {
                a[i][j] -= f * a[k][j];
            }
            b[i] -= f * b[k];
        }
    }
    let mut x = [0.0; MAX_PARAMS];
    for k in (0..n).rev() {
        let done: f64 = (k + 1..n).map(|j| a[k][j] * x[j]).sum();
        x[k] = (b[k] - done) / a[k][k];
    }
    x.iter().all(|v| v.is_finite()).then_some(x)
}

/// The shape of least squared distances to `points`, from `start`. `stop` is asked between steps.
#[must_use]
pub fn refine(start: Shape, points: &[P], free: Free, stop: &dyn Fn() -> bool) -> Shape {
    // With the axis known the cylinder is `cylinder::fit_along`'s. Where it gives none (a saddle,
    // no convergence) the general descent below goes on from `start`.
    if let (Shape::Cylinder { a, .. }, Free::FixedDirection) = (start, free)
        && let Some(found) = fit_along(points, a)
    {
        let c = sub(found.origin, scaled(a, dot(found.origin, a)));
        return Shape::Cylinder {
            c,
            a,
            r: found.radius,
        };
    }
    let n = start.params(free);
    let (mut shape, mut best) = (start, cost(&start, points));
    let mut damping = 1e-3;
    for _ in 0..200 {
        if stop() || best <= 0.0 {
            break;
        }
        let (a, g) = normal_equations(&shape, points, free);
        let mut moved = false;
        while damping < 1e12 {
            let mut damped = a;
            for i in 0..n {
                damped[i][i] += damping * a[i][i].max(1e-12);
            }
            if let Some(mut d) = solve(damped, g, n) {
                d = d.map(|v| -v);
                let next = shape.step(&d, free);
                let c = cost(&next, points);
                if c < best {
                    // Settled once a step no longer changes the sum of squares.
                    moved = best - c > best * 1e-12;
                    (shape, best) = (next, c);
                    damping = (damping * 0.3).max(1e-9);
                    break;
                }
            }
            damping *= 10.0;
        }
        if !moved {
            break;
        }
    }
    shape
}

/// How well `points` pin the shape down: the standard error of the radius and of the centre (mm),
/// from their scatter about it, and the factor by which radial noise moves the radius (1 for a
/// whole circle). Zeros for a plane.
#[must_use]
pub fn radius_errors(shape: &Shape, points: &[P], free: Free) -> Option<(f64, f64, f64)> {
    let n = shape.params(free);
    let at = match shape {
        Shape::Plane { .. } => return Some((0.0, 0.0, 0.0)),
        Shape::Circle { .. } | Shape::Cylinder { .. } => 2,
    };
    let (a, _) = normal_equations(shape, points, free);
    let inverse = |k: usize| {
        let mut e = [0.0; MAX_PARAMS];
        e[k] = 1.0;
        solve(a, e, n).map(|x| x[k].max(0.0))
    };
    let (radius, x, y) = (inverse(at)?, inverse(0)?, inverse(1)?);
    let free_points = points.len().saturating_sub(n).max(1) as f64;
    let variance = cost(shape, points) / free_points;
    Some((
        (variance * radius).sqrt(),
        (variance * (x + y)).sqrt(),
        (points.len() as f64 * radius).sqrt(),
    ))
}

/// The standard error of the direction (a plane's normal, a cylinder's axis), in degrees, from the
/// scatter of `points` about the shape: both tilts together. `None` when the direction was not
/// fitted or the points do not pin it at all.
#[must_use]
pub fn direction_error(shape: &Shape, points: &[P], free: Free) -> Option<f64> {
    let (first, second) = match shape {
        _ if free == Free::FixedDirection => return None,
        Shape::Plane { .. } => (1, 2),
        Shape::Cylinder { .. } => (3, 4),
        Shape::Circle { .. } => return None,
    };
    let n = shape.params(free);
    let (a, _) = normal_equations(shape, points, free);
    let inverse = |k: usize| {
        let mut e = [0.0; MAX_PARAMS];
        e[k] = 1.0;
        solve(a, e, n).map(|x| x[k]).filter(|v| *v > 0.0)
    };
    let variance = cost(shape, points) / points.len().saturating_sub(n).max(1) as f64;
    Some(
        (variance * (inverse(first)? + inverse(second)?))
            .sqrt()
            .to_degrees(),
    )
}

/// The smallest arc, in degrees, about `centre` that holds the directions of the section points
/// `flat`, as [`crate::cylinder::CylinderFit::span`] measures it.
#[must_use]
pub fn circle_arc(flat: &[P], centre: [f64; 2]) -> f64 {
    let section: Vec<Vec2> = flat.iter().map(|p| Vec2::new(p[0], p[1])).collect();
    sampled_span(&section, Vec2::new(centre[0], centre[1])).map_or(0.0, f64::to_degrees)
}

/// [`circle_arc`] of the points about the line through `c` along the unit `a`.
#[must_use]
pub fn cylinder_arc(points: &[P], c: P, a: P) -> f64 {
    let (u, v) = basis(a);
    let flat: Vec<P> = points
        .iter()
        .map(|p| [dot(sub(*p, c), u), dot(sub(*p, c), v), 0.0])
        .collect();
    circle_arc(&flat, [0.0, 0.0])
}

/// A small repeatable generator: the same points give the same fit.
struct Rng(u64);

impl Rng {
    fn below(&mut self, n: usize) -> usize {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 % n.max(1) as u64) as usize
    }
}

/// At most `most` of `points`, spread over them.
#[must_use]
pub fn some_of(points: &[P], most: usize) -> Vec<P> {
    let step = points.len().div_ceil(most.max(1)).max(1);
    points.iter().step_by(step).copied().collect()
}

fn median_square(shape: &Shape, points: &[P], scratch: &mut Vec<f64>) -> f64 {
    square_within(shape, points, 0.5, scratch)
}

fn square_within(shape: &Shape, points: &[P], share: f64, scratch: &mut Vec<f64>) -> f64 {
    scratch.clear();
    scratch.extend(points.iter().map(|p| det::powi(shape.residual(*p), 2)));
    let mid = ((scratch.len() as f64 * share) as usize).min(scratch.len().saturating_sub(1));
    if scratch.is_empty() {
        return f64::INFINITY;
    }
    *scratch.select_nth_unstable_by(mid, f64::total_cmp).1
}

fn plane_through(a: P, b: P, c: P) -> Option<Shape> {
    let n = unit(cross(sub(b, a), sub(c, a)))?;
    Some(Shape::Plane { c: a, n })
}

fn circle_through(a: P, b: P, c: P) -> Option<Shape> {
    let (bx, by, cx, cy) = (b[0] - a[0], b[1] - a[1], c[0] - a[0], c[1] - a[1]);
    let d = 2.0 * (bx * cy - by * cx);
    let size = (bx * bx + by * by).max(cx * cx + cy * cy);
    if d.abs() <= 1e-9 * size || d.is_nan() {
        return None;
    }
    let x = (cy * (bx * bx + by * by) - by * (cx * cx + cy * cy)) / d;
    let y = (bx * (cx * cx + cy * cy) - cx * (bx * bx + by * by)) / d;
    Some(Shape::Circle {
        c: [a[0] + x, a[1] + y],
        r: det::hypot(x, y),
    })
}

/// The best of `tries` shapes, each through three of `points`, by its median squared distance to
/// them.
fn search(
    points: &[P],
    tries: usize,
    make: impl Fn(P, P, P) -> Option<Shape>,
) -> Option<(Shape, f64)> {
    search_by(points, tries, 0.5, make)
}

/// [`search`] scoring each shape by the squared distance that this `share` of the points are within.
fn search_by(
    points: &[P],
    tries: usize,
    share: f64,
    make: impl Fn(P, P, P) -> Option<Shape>,
) -> Option<(Shape, f64)> {
    let mut rng = Rng(0x9e37_79b9_7f4a_7c15);
    let mut scratch = Vec::with_capacity(points.len());
    let mut best: Option<(Shape, f64)> = None;
    for _ in 0..tries {
        let mut pick = || points.get(rng.below(points.len())).copied();
        let (Some(a), Some(b), Some(c)) = (pick(), pick(), pick()) else {
            break;
        };
        let Some(shape) = make(a, b, c) else { continue };
        let score = square_within(&shape, points, share, &mut scratch);
        if best.is_none_or(|(_, s)| score < s) {
            best = Some((shape, score));
        }
    }
    best
}

/// A plane whose normal is within 30 degrees of `guess`, on a face holding a quarter of the points
/// or more, and how far from it (mm) its face's points reach. `None` when no such face is there:
/// a plane across the points, near the guess in direction only, is not one. `floor` is the distance
/// rounding alone explains.
#[must_use]
pub fn search_plane_near(points: &[P], guess: P, floor: f64) -> Option<(Shape, f64)> {
    let near = 30.0_f64.to_radians();
    let near = det::cos(near);
    let some = some_of(points, 1500);
    let (shape, score) = search_by(&some, 600, 0.25, |a, b, c| {
        plane_through(a, b, c)
            .filter(|s| matches!(s, Shape::Plane { n, .. } if dot(*n, guess).abs() >= near))
    })?;
    // A face of the points holds its quarter about as closely as the best plane of all does.
    let (_, best) = search_by(&some, 600, 0.25, plane_through)?;
    if score > 25.0 * best + floor * floor {
        return None;
    }
    // For normal noise a quarter of the distances are within 0.32 standard deviations: about five.
    Some((shape, 16.0 * score.sqrt()))
}

/// The plane through three of `points` that the points make best.
#[must_use]
pub fn search_plane(points: &[P]) -> Option<Shape> {
    search(&some_of(points, 1500), 200, plane_through).map(|b| b.0)
}

/// A circle in the first two coordinates of `points`.
#[must_use]
pub fn search_circle(points: &[P]) -> Option<Shape> {
    search(&some_of(points, 1500), 300, circle_through).map(|b| b.0)
}

/// The offset of a plane of normal `n` that the most of `points` lie on.
#[must_use]
pub fn search_offset(points: &[P], n: P) -> Shape {
    let mut along: Vec<f64> = points.iter().map(|p| dot(*p, n)).collect();
    along.sort_by(f64::total_cmp);
    let mid = along.get(along.len() / 2).copied().unwrap_or(0.0);
    Shape::Plane {
        c: scaled(n, mid),
        n,
    }
}

/// Directions over a half sphere, about ten degrees apart.
fn sphere_directions() -> Vec<P> {
    const COUNT: usize = 200;
    let turn = PI * (3.0 - 5.0_f64.sqrt());
    (0..COUNT)
        .map(|k| {
            let z = (k as f64 + 0.5) / COUNT as f64;
            let r = (1.0 - z * z).sqrt();
            let at = turn * k as f64;
            [r * det::cos(at), r * det::sin(at), z]
        })
        .collect()
}

/// The circle that `points` make when seen along `a`, as a cylinder.
fn cylinder_along(points: &[P], a: P, tries: usize) -> Option<(Shape, f64)> {
    let (u, v) = basis(a);
    let flat: Vec<P> = points
        .iter()
        .map(|p| [dot(*p, u), dot(*p, v), 0.0])
        .collect();
    let (circle, score) = search(&flat, tries, circle_through)?;
    let Shape::Circle { c, r } = circle else {
        return None;
    };
    Some((
        Shape::Cylinder {
            c: add(scaled(u, c[0]), scaled(v, c[1])),
            a,
            r,
        },
        score,
    ))
}

/// Where to start a cylinder fit. With `direction` only axes along it are tried; `normals`, when
/// the points have them, propose one too.
#[must_use]
pub fn search_cylinder(
    points: &[P],
    direction: Option<P>,
    normals: &[P],
    free: Free,
    stop: &dyn Fn() -> bool,
) -> Option<Shape> {
    let some = some_of(points, 600);
    let few = some_of(&some, 200);
    let directions: Vec<P> = if let Some(d) = direction {
        vec![d]
    } else {
        let mut all = principal(&some, centroid(&some)).1.to_vec();
        if normals.len() >= 3 {
            all.push(principal(normals, [0.0; 3]).1[0]);
        }
        all.extend(sphere_directions());
        all
    };
    let mut found: Vec<(Shape, f64)> = Vec::new();
    for a in directions {
        if stop() {
            return None;
        }
        if let Some(best) = cylinder_along(&few, a, 40) {
            found.push(best);
        }
    }
    found.sort_by(|a, b| a.1.total_cmp(&b.1));
    let mut scratch = Vec::new();
    let mut best: Option<(Shape, f64)> = None;
    for (shape, _) in found.into_iter().take(8) {
        // Refined on the points within reach of the start, so gross ones do not steer it.
        let mut shape = shape;
        for _ in 0..3 {
            let cut = 6.0 * 1.4826 * 1.4826 * median_square(&shape, &some, &mut scratch).max(1e-20);
            let near: Vec<P> = some
                .iter()
                .filter(|p| det::powi(shape.residual(**p), 2) <= cut)
                .copied()
                .collect();
            if near.len() < 6 {
                break;
            }
            shape = refine(shape, &near, free, stop);
        }
        let score = median_square(&shape, &some, &mut scratch);
        if best.is_none_or(|(_, s)| score < s) {
            best = Some((shape, score));
        }
    }
    best.map(|b| b.0)
}

/// Which points do not count as part of the shape.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Outliers {
    /// Every point counts.
    None,
    /// Farther than this many robust standard deviations (1.4826 times the median distance).
    Sigma(f64),
    /// This share of the points, the farthest.
    Ratio(f64),
    /// Farther than this (mm).
    Distance(f64),
}

/// The points `outliers` keeps of those at the distances `residuals`; `floor` is the distance that
/// rounding alone explains.
#[must_use]
pub fn keep(residuals: &[f64], outliers: Outliers, floor: f64) -> Vec<bool> {
    let magnitudes = || residuals.iter().map(|r| r.abs()).collect::<Vec<f64>>();
    let cut = match outliers {
        Outliers::None => f64::INFINITY,
        Outliers::Distance(d) => d,
        Outliers::Sigma(k) => {
            let mut all = magnitudes();
            let mid = all.len() / 2;
            let median = if all.is_empty() {
                0.0
            } else {
                *all.select_nth_unstable_by(mid, f64::total_cmp).1
            };
            (k * 1.4826 * median).max(floor)
        }
        Outliers::Ratio(share) => {
            let mut all = magnitudes();
            let kept = all.len() - ((all.len() as f64 * share).floor() as usize).min(all.len());
            if kept == 0 {
                -1.0
            } else {
                all.select_nth_unstable_by(kept - 1, f64::total_cmp)
                    .1
                    .max(floor)
            }
        }
    };
    residuals.iter().map(|r| r.abs() <= cut).collect()
}

/// Refines `start` on the points `outliers` keeps, choosing them again from each new fit until
/// they no longer change. `None` when fewer than `fewest` are kept.
#[must_use]
pub fn trimmed(
    start: Shape,
    points: &[P],
    outliers: Outliers,
    free: Free,
    floor: f64,
    fewest: usize,
    stop: &dyn Fn() -> bool,
) -> Option<(Shape, Vec<bool>)> {
    if outliers == Outliers::None {
        return (points.len() >= fewest)
            .then(|| (refine(start, points, free, stop), vec![true; points.len()]));
    }
    let mut shape = start;
    let mut used: Vec<bool> = Vec::new();
    for round in 0..30 {
        let residuals: Vec<f64> = points.iter().map(|p| shape.residual(*p)).collect();
        let next = keep(&residuals, outliers, floor);
        if round > 0 && next == used || stop() {
            break;
        }
        let chosen: Vec<P> = points
            .iter()
            .zip(&next)
            .filter(|(_, k)| **k)
            .map(|(p, _)| *p)
            .collect();
        if chosen.len() < fewest {
            return None;
        }
        shape = refine(shape, &chosen, free, stop);
        used = next;
    }
    Some((shape, used))
}

/// The spread of points across a line: the roots of their second and first mean squares, and the
/// principal directions.
#[must_use]
pub fn flatness(points: &[P]) -> (f64, f64, [P; 3]) {
    let (values, axes) = principal(points, centroid(points));
    (values[1].sqrt(), values[2].sqrt(), axes)
}

/// The RMS distance to `shape` of the points marked in `used`.
#[must_use]
pub fn rms_of(shape: &Shape, points: &[P], used: &[bool]) -> f64 {
    let (sum, n) = points
        .iter()
        .zip(used)
        .filter(|(_, u)| **u)
        .fold((0.0, 0usize), |(sum, n), (p, _)| {
            (sum + det::powi(shape.residual(*p), 2), n + 1)
        });
    (sum / n.max(1) as f64).sqrt()
}

/// The points `points` seen along the unit `n`, in the [`basis`] of `n`.
#[must_use]
pub fn flatten(points: &[P], n: P) -> Vec<P> {
    let (u, v) = basis(n);
    points
        .iter()
        .map(|p| [dot(*p, u), dot(*p, v), 0.0])
        .collect()
}

/// The distance between two section points.
#[must_use]
pub fn apart_2d(a: [f64; 2], b: [f64; 2]) -> f64 {
    det::hypot(a[0] - b[0], a[1] - b[1])
}

/// The distance from `middle` of the farthest of the section points `flat`.
#[must_use]
pub fn reach_2d(flat: &[P], middle: [f64; 2]) -> f64 {
    flat.iter()
        .map(|p| apart_2d([p[0], p[1]], middle))
        .fold(0.0, f64::max)
}

/// The boundary of the points of a face around a hole (`inner`) or of the end of a pin: in each of
/// `sectors` about `middle`, the index of the nearest or farthest point.
#[must_use]
pub fn boundary(flat: &[P], middle: [f64; 2], sectors: usize, inner: bool) -> Vec<usize> {
    let mut best: Vec<Option<(f64, usize)>> = vec![None; sectors];
    for (i, p) in flat.iter().enumerate() {
        let turn = (det::atan2(p[1] - middle[1], p[0] - middle[0]) + PI) / TAU;
        let at = ((turn * sectors as f64) as usize).min(sectors.saturating_sub(1));
        let r = apart_2d([p[0], p[1]], middle);
        if let Some(slot) = best.get_mut(at)
            && slot.is_none_or(|(d, _)| if inner { r < d } else { r > d })
        {
            *slot = Some((r, i));
        }
    }
    best.into_iter().flatten().map(|b| b.1).collect()
}

/// The mean gap between the edge of a face and the point nearest it in one of `sectors` about
/// `middle`: in each sector one over (points per unit area times the sector's arc), averaged over
/// the sectors that have points, so an edge seen in part is judged by the part seen and a thinly
/// scanned side counts for what it is. The points are counted within `band` of the circle of
/// `radius` on the face's side (outside it when `inner`), or as far as the face goes if nearer.
#[must_use]
pub fn edge_gap(
    flat: &[P],
    middle: [f64; 2],
    radius: f64,
    sectors: usize,
    band: f64,
    inner: bool,
) -> Option<f64> {
    let (mut low, mut high) = if inner {
        (radius, radius + band)
    } else {
        ((radius - band).max(0.0), radius)
    };
    let mut counts = vec![0_usize; sectors];
    let mut far = radius;
    for p in flat {
        let r = apart_2d([p[0], p[1]], middle);
        if r < low || r > high {
            continue;
        }
        let turn = (det::atan2(p[1] - middle[1], p[0] - middle[0]) + PI) / TAU;
        let at = ((turn * sectors as f64) as usize).min(sectors.saturating_sub(1));
        if let Some(count) = counts.get_mut(at) {
            *count += 1;
            far = if inner { far.max(r) } else { far.min(r) };
        }
    }
    if inner {
        high = far;
    } else {
        low = far;
    }
    let area = PI / sectors as f64 * (high * high - low * low);
    let arc = TAU * radius / sectors as f64;
    let (mut sum, mut occupied) = (0.0, 0_usize);
    for &count in counts.iter().filter(|c| **c > 0) {
        sum += area / (count as f64 * arc);
        occupied += 1;
    }
    let gap = sum / occupied as f64;
    (occupied > 0 && gap.is_finite() && gap > 0.0).then_some(gap)
}

/// Whether points lie at the middle of `flat`, within twice `spacing`: a face with a hole there
/// has none.
#[must_use]
pub fn filled(flat: &[P], spacing: f64) -> bool {
    let middle = centroid(flat);
    flat.iter()
        .any(|p| length(sub(*p, middle)) <= 2.0 * spacing)
}
