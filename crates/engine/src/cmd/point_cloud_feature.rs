//! `pointcloud.fit_feature`: a plane, a circle or a cylinder through the selected points (or those
//! of a box), measured orthogonally, with the points that do not belong left out. It reports how
//! well the points determine the shape, colors them by their distance to it and makes it with the
//! design's own construction and sketch commands.

use cad_geom::shape_fit::{self as math, Free, Outliers, P, Shape, basis, unit};
use cad_geom::vector::{add, cross, dot, length as norm, scaled as scale, sub};
use cad_values::Vec3;
use serde_json::{Value, json};
use solidcraft_doc::PlaneRef;
use solidcraft_doc::point_cloud::{
    ColorBy, Column, DEVIATION, DEVIATION_COLORS, DEVIATION_STATE, Deviation, Floats, On, PointCloud, deviation_names,
};

use crate::schema::point_cloud::{
    CloudFitAxis, CloudFitCircleResult, CloudFitCreate, CloudFitCreated, CloudFitCylinderResult, CloudFitElement, CloudFitKind, CloudFitOutliers,
    CloudFitPlane, CloudFitPlaneResult, CloudFitSampling, CloudFitSide, PointCloudFitFeatureParams, PointCloudFitFeatureResult,
};
use crate::{EngineError, Result, Session};

const CMD: &str = "pointcloud.fit_feature";
/// The fewest points each shape is fitted to.
const FEWEST_PLANE: usize = 6;
const FEWEST_CIRCLE: usize = 8;
const FEWEST_CYLINDER: usize = 12;
/// Second spread of points over the first below which they lie on a line.
const LINE: f64 = 1e-3;
/// A direction whose standard error is above this (degrees) is warned about.
const DIRECTION_WARNED: f64 = 0.1;
/// The share of points left out as outliers above which the result warns.
const DISCARD_WARNED: f64 = 0.2;

fn refuse<T>(message: impl Into<String>) -> Result<T> {
    Err(crate::params::bad(CMD, message.into()))
}

fn stopped() -> bool {
    solidcraft_doc::progress::cancelled()
}

fn progress(done: usize) -> Result<()> {
    if stopped() {
        return Err(EngineError::Cancelled(CMD.to_string()));
    }
    solidcraft_doc::progress::item(Some(("Fitting the feature", done, 5)));
    Ok(())
}

/// The points to fit: where each comes from and where it is in the design.
#[derive(Default)]
struct Given {
    from: Vec<(usize, u32)>,
    at: Vec<P>,
    /// The unit normals of those that have one, and zero.
    normals: Vec<P>,
}

impl Given {
    fn retain(&mut self, keep: impl Fn(P) -> bool) {
        let kept: Vec<bool> = self.at.iter().map(|p| keep(*p)).collect();
        let mut it = kept.iter();
        self.from.retain(|_| *it.next().unwrap_or(&false));
        let mut it = kept.iter();
        self.normals.retain(|_| *it.next().unwrap_or(&false));
        let mut it = kept.iter();
        self.at.retain(|_| *it.next().unwrap_or(&false));
    }
}

fn finite(p: &[f64; 3]) -> bool {
    p.iter().all(|v| v.is_finite() && v.abs() <= 1e9)
}

/// The selected points of the shown clouds, or the shown points of `area`. What a filter hides and
/// the hidden clouds never count.
fn gather(s: &Session, params: &PointCloudFitFeatureParams, raw: &Value) -> Result<Given> {
    let wanted: Option<Vec<usize>> = match raw.get("clouds").and_then(Value::as_array) {
        Some(list) => Some(list.iter().map(|c| super::find(s, &json!({ "cloud": c }), CMD)).collect::<Result<_>>()?),
        None => None,
    };
    if let Some([a, b]) = params.area_box
        && (!finite(&a) || !finite(&b))
    {
        return refuse("`box` must be two corners [x, y, z]");
    }
    let shown: Vec<_> = crate::view::shown_point_clouds(s).map(|c| c.id).collect();
    let mut out = Given::default();
    for (i, c) in s.doc.point_clouds.iter().enumerate() {
        if !shown.contains(&c.id) || wanted.as_ref().is_some_and(|w| !w.contains(&i)) {
            continue;
        }
        let marked = match params.area_box {
            Some(_) => None,
            None => match s.cloud_selection.of(c) {
                Some(selected) => Some(&selected.marked),
                None => continue,
            },
        };
        let filter = c.view_filter();
        for k in 0..c.len() {
            if marked.is_some_and(|m| !m.get(k).copied().unwrap_or(false)) {
                continue;
            }
            let Some(w) = c.world_point(k).filter(|w| filter.keeps(k, *w)) else { continue };
            let p = [w.x, w.y, w.z];
            if !finite(&p) || params.area_box.is_some_and(|[a, b]| (0..3).any(|j| p[j] < a[j].min(b[j]) || p[j] > a[j].max(b[j]))) {
                continue;
            }
            out.from.push((i, k as u32));
            out.at.push(p);
            out.normals.push(c.world_normal(k).map_or([0.0; 3], |n| [n.x, n.y, n.z]));
        }
    }
    if out.at.is_empty() {
        return refuse(match params.area_box {
            Some(_) => "no shown point lies in `box`",
            None => "no points are selected: select points of a shown cloud first (Rectangle, Polygon, Freehand or Brush), or give `box`",
        });
    }
    Ok(out)
}

fn outliers(given: Option<&CloudFitOutliers>) -> Result<Outliers> {
    let Some(o) = given else { return Ok(Outliers::Sigma(3.0)) };
    let set = usize::from(o.sigma.is_some()) + usize::from(o.ratio.is_some()) + usize::from(o.distance.is_some()) + usize::from(o.none == Some(true));
    if set != 1 {
        return refuse("`outliers` takes one of sigma, ratio, distance and none");
    }
    Ok(match (o.sigma, o.ratio, o.distance) {
        (Some(k), _, _) if (1.0..=10.0).contains(&k) => Outliers::Sigma(k),
        (Some(_), _, _) => return refuse("`outliers.sigma` must be 1 to 10"),
        (_, Some(r), _) if (0.0..=0.5).contains(&r) => Outliers::Ratio(r),
        (_, Some(_), _) => return refuse("`outliers.ratio` must be 0 to 0.5"),
        (_, _, Some(d)) if d > 0.0 && d <= 1e6 => Outliers::Distance(d),
        (_, _, Some(_)) => return refuse("`outliers.distance` must be a number of mm above 0"),
        _ => Outliers::None,
    })
}

fn direction(axis: Option<&CloudFitAxis>) -> Result<Option<(P, bool)>> {
    let Some(a) = axis else { return Ok(None) };
    let Some(d) = unit(a.direction).filter(|_| finite(&a.direction)) else {
        return refuse("`axis.direction` must be three numbers, not all zero");
    };
    Ok(Some((d, a.fixed.unwrap_or(false))))
}

/// The normal and a point of the plane `given`, and the point when it names one.
fn given_plane(s: &mut Session, given: &CloudFitPlane, raw: &Value) -> Result<(P, Option<P>)> {
    match given {
        CloudFitPlane::Given(v) => {
            let Some(n) = unit(v.normal).filter(|_| finite(&v.normal)) else {
                return refuse("`plane.normal` must be three numbers, not all zero");
            };
            if v.origin.is_some_and(|o| !finite(&o)) {
                return refuse("`plane.origin` must be three numbers");
            }
            Ok((n, v.origin))
        }
        CloudFitPlane::Named(_) => {
            let plane: PlaneRef = super::super::features::plane_param(s, raw.get("plane"), CMD)?;
            let state = s.world_state()?;
            let values = s.doc.evaluation_values();
            let found = s.doc.resolve_plane_in(&values, &plane, 0, s.active_component, Some(&state))?;
            let frame = s.active_component_frame();
            let n = solidcraft_doc::apply_vector(&frame, cross_v(found.x, found.y));
            let o = solidcraft_doc::apply_point(&frame, found.origin);
            let Some(n) = unit([n.x, n.y, n.z]) else { return refuse("`plane` is degenerate") };
            Ok((n, Some([o.x, o.y, o.z])))
        }
    }
}

fn cross_v(a: Vec3, b: Vec3) -> Vec3 {
    let n = cross([a.x, a.y, a.z], [b.x, b.y, b.z]);
    Vec3::new(n[0], n[1], n[2])
}

fn chosen(points: &[P], used: &[bool]) -> Vec<P> {
    points.iter().zip(used).filter(|(_, u)| **u).map(|(p, _)| *p).collect()
}

fn too_few<T>(kind: &str, fewest: usize, have: usize) -> Result<T> {
    refuse(format!("a {kind} needs at least {fewest} points and {have} are left: select more of the surface, or loosen `outliers`"))
}

/// Said when a direction that is not fixed has no face near it.
const NO_FACE_NEAR: &str = "no face lies within 30 degrees of the asked direction: the face the points make best was fitted";

/// A plane through `points`: the shape, the points used and whether a direction was asked that no
/// face lies near.
fn fit_plane(points: &[P], drop: Outliers, axis: Option<(P, bool)>, floor: f64) -> Result<(Shape, Vec<bool>, bool)> {
    if points.len() < FEWEST_PLANE {
        return too_few("plane", FEWEST_PLANE, points.len());
    }
    let (mid, long, _) = math::flatness(points);
    if !(long > 0.0) || mid <= LINE * long {
        return refuse("the points lie on a line or at one spot, which no single plane goes through: select a wider area");
    }
    // A guess picks the face whose normal is near it, and only the points about that face are
    // fitted: the other faces would otherwise steer the trimming.
    let mut face = None;
    let mut no_face = false;
    let (start, free) = match axis {
        Some((n, true)) => (math::search_offset(points, n), Free::FixedDirection),
        Some((n, false)) => match math::search_plane_near(points, n, floor) {
            Some((shape, reach)) => {
                if drop != Outliers::None {
                    let reach = reach.max(floor);
                    let near: Vec<bool> = points.iter().map(|p| shape.residual(*p).abs() <= reach).collect();
                    if near.iter().filter(|k| **k).count() >= FEWEST_PLANE {
                        face = Some(near);
                    }
                }
                (shape, Free::All)
            }
            None => {
                no_face = true;
                match math::search_plane(points) {
                    Some(shape) => (shape, Free::All),
                    None => return refuse("the points lie on a line or at one spot: select a wider area"),
                }
            }
        },
        None => match math::search_plane(points) {
            Some(shape) => (shape, Free::All),
            None => return refuse("the points lie on a line or at one spot: select a wider area"),
        },
    };
    let among = face.as_ref().map(|face| chosen(points, face));
    let Some((shape, used)) = math::trimmed(start, among.as_deref().unwrap_or(points), drop, free, floor, FEWEST_PLANE, &stopped) else {
        return too_few("plane", FEWEST_PLANE, 0);
    };
    let used = match face {
        Some(face) => {
            let mut inner = used.into_iter();
            face.into_iter().map(|near| near && inner.next().unwrap_or(false)).collect()
        }
        None => used,
    };
    // Moved to the middle of the used points, along the plane.
    let Shape::Plane { c, n } = shape else { return refuse("the fit failed") };
    let inside = chosen(points, &used);
    let middle = math::centroid(&inside);
    let c = sub(middle, scale(n, dot(sub(middle, c), n)));
    let (values, _) = math::principal(&inside, middle);
    if values[1].sqrt() <= LINE * values[2].sqrt() {
        return refuse("the points kept lie on a line: select a wider area");
    }
    let shape = Shape::Plane { c, n };
    if free == Free::All && values[0].sqrt() > 0.5 * values[1].sqrt() {
        return refuse("the points do not lie on a plane (they are about as deep as they are wide): select one flat face");
    }
    // The best plane of the points kept is as far from them as they are thin: a fit far above
    // that did not settle on it.
    let (rms, thin) = (math::rms_of(&shape, points, &used), values[0].sqrt());
    if free == Free::All && rms > 2.0 * thin + floor {
        return refuse(format!(
            "the plane found does not follow the points (RMS {rms:.3} mm against a spread of {thin:.3} mm across them): select one flat face or drop the direction"
        ));
    }
    Ok((shape, used, no_face))
}

/// A circle in the first two coordinates.
fn fit_circle_2d(flat: &[P], drop: Outliers, floor: f64) -> Result<(Shape, Vec<bool>)> {
    if flat.len() < FEWEST_CIRCLE {
        return too_few("circle", FEWEST_CIRCLE, flat.len());
    }
    let (mid, long, _) = math::flatness(flat);
    if !(long > 0.0) || mid <= LINE * long {
        return refuse("the points lie on a line or at one spot: no circle goes through them. Select an arc of the hole or pin");
    }
    let Some(start) = math::search_circle(flat) else {
        return refuse("no circle goes through these points: select an arc of the hole or pin");
    };
    match math::trimmed(start, flat, drop, Free::All, floor, FEWEST_CIRCLE, &stopped) {
        Some(found) => Ok(found),
        None => too_few("circle", FEWEST_CIRCLE, 0),
    }
}

/// Refuses a circle or cylinder (seen along its axis) that the points do not determine.
fn determined((what, hint): (&str, &str), flat: &[P], radius: f64, rms: f64, arc: f64, floor: f64, edge_scatter: f64) -> Result<()> {
    let middle = math::centroid(flat);
    let reach = flat.iter().map(|p| norm(sub(*p, middle))).fold(0.0, f64::max);
    let line = math::principal(flat, middle).0[1].sqrt();
    if line <= 1.5 * rms + floor || !(radius > 0.0) || radius > 100.0 * reach {
        return refuse(format!("the points are too straight to give the radius of a {what}: select a longer arc{hint}"));
    }
    if rms > 0.1 * radius + edge_scatter {
        return refuse(format!(
            "the points do not form a {what} (RMS {rms:.3} mm on a radius of {radius:.3} mm): select only that surface, check the plane or axis, or filter outliers"
        ));
    }
    let depth = radius * (1.0 - cad_geom::det::cos(arc.min(360.0).to_radians() * 0.5));
    if arc < 180.0 && depth < 3.0 * rms {
        return refuse(format!(
            "the arc is about as deep as its noise ({depth:.3} mm against an RMS of {rms:.3} mm), so its radius cannot be told: select a longer arc"
        ));
    }
    Ok(())
}

/// How far from its edge a face's density is taken, in point spacings: scan lines may lie ten
/// times as far apart as the points along them.
const EDGE_BAND: f64 = 20.0;

/// The circle that bounds a face.
struct Edge {
    /// The indices of the boundary points.
    points: Vec<usize>,
    shape: Shape,
    used: Vec<bool>,
    /// How far the face's points stop from its edge on average, by how dense they are there.
    gap: Option<f64>,
}

/// The circle that bounds the face `flat`.
fn fit_edge(flat: &[P], spacing: f64, drop: Outliers, inner: bool, floor: f64) -> Result<Edge> {
    if flat.len() < 4 * FEWEST_CIRCLE {
        return too_few("circle from a boundary", 4 * FEWEST_CIRCLE, flat.len());
    }
    let start = math::centroid(flat);
    let mut middle = [start[0], start[1]];
    let mut radius = math::reach_2d(flat, middle) * if inner { 0.5 } else { 1.0 };
    let mut found = None;
    // Sectors about three points wide at the boundary: narrower ones miss it.
    let sectors_at = |radius: f64| ((std::f64::consts::TAU * radius / (3.0 * spacing)) as usize).clamp(16, 360);
    for _ in 0..30 {
        if stopped() {
            break;
        }
        let sectors = sectors_at(radius);
        let edge = math::boundary(flat, middle, sectors, inner);
        let points: Vec<P> = edge.iter().filter_map(|&i| flat.get(i).copied()).collect();
        let (shape, used) = fit_circle_2d(&points, drop, floor)?;
        let Shape::Circle { c, r } = shape else { break };
        let settled = math::apart_2d(c, middle) < 1e-4 * spacing && (r - radius).abs() < 1e-4 * spacing;
        (middle, radius) = (c, r);
        found = Some((edge, shape, used, sectors));
        if settled {
            break;
        }
    }
    match found {
        Some((points, shape, used, sectors)) => {
            let gap = math::edge_gap(flat, middle, radius, sectors, EDGE_BAND * spacing, inner);
            Ok(Edge { points, shape, used, gap })
        }
        None => refuse("no boundary was found: select the face all around the hole, or the end of the pin"),
    }
}

/// A direction a circle may be seen along.
struct Seen {
    n: P,
    /// The RMS of the circle the points make along it.
    rms: f64,
    /// The standard error of the direction (degrees).
    error: Option<f64>,
}

/// The normal a circle is seen along when none is given, of two candidates: that of the points' own
/// plane and the axis of the wall they make. One whose circle is clearly the worse is not right;
/// else the one the points pin down better is taken.
fn circle_normal(q: &[P], normals: &[P], guess: Option<P>, drop: Outliers, floor: f64) -> Result<(P, &'static str, Option<f64>)> {
    let score = |n: P| -> Option<f64> {
        let flat = math::flatten(q, n);
        let some = math::some_of(&flat, 3000);
        let (shape, used) = fit_circle_2d(&some, drop, floor).ok()?;
        let Shape::Circle { r, .. } = shape else { return None };
        // A circle of the whole spread of a rectangle is no circle.
        let rms = math::rms_of(&shape, &some, &used);
        (rms <= 0.1 * r).then_some(rms)
    };
    let some = math::some_of(q, 3000);
    let plane = fit_plane(&some, drop, None, floor).ok().and_then(|(s, used, _)| match s {
        Shape::Plane { n, .. } => {
            let error = math::direction_error(&s, &chosen(&some, &used), Free::All);
            score(n).map(|rms| Seen { n, rms, error })
        }
        _ => None,
    });
    progress(1)?;
    let wall = math::search_cylinder(&some, guess, normals, Free::All, &stopped)
        .and_then(|s| math::trimmed(s, &some, drop, Free::All, floor, FEWEST_CIRCLE, &stopped))
        .and_then(|(s, used)| match s {
            Shape::Cylinder { a, .. } => {
                let error = math::direction_error(&s, &chosen(&some, &used), Free::All);
                score(a).map(|rms| Seen { n: a, rms, error })
            }
            _ => None,
        });
    let taken = match (plane, wall) {
        (Some(p), Some(w)) => {
            let better = |a: &Seen, b: &Seen| a.rms * 1.5 + floor < b.rms;
            let surer = w.error.unwrap_or(f64::INFINITY) < p.error.unwrap_or(f64::INFINITY);
            if better(&w, &p) || (surer && !better(&p, &w)) { (w, "cylinder") } else { (p, "fitted") }
        }
        (Some(p), None) => (p, "fitted"),
        (None, Some(w)) => (w, "cylinder"),
        (None, None) => {
            return refuse("the plane of the circle cannot be told from these points: give `plane` or `axis`, or select more of the arc");
        }
    };
    Ok((taken.0.n, taken.1, taken.0.error))
}

/// What a fit found, around the middle of the points.
struct Found {
    shape: Shape,
    /// The points fitted to (indices of the given ones) and which of them are used.
    fitted: Vec<usize>,
    used: Vec<bool>,
    /// Those points as the shape measures them (seen along the normal for a circle).
    measured: Vec<P>,
    free: Free,
}

fn percentile(sorted: &[f64], share: f64) -> f64 {
    let at = ((sorted.len().saturating_sub(1)) as f64 * share).round() as usize;
    sorted.get(at).copied().unwrap_or(0.0)
}

/// Fills the errors of `found` and, for round shapes, how well they are determined.
fn report(out: &mut PointCloudFitFeatureResult, found: &Found, given: &Given) -> Result<()> {
    let mut residuals = Vec::new();
    let (mut low, mut high) = ((f64::INFINITY, 0usize), (f64::NEG_INFINITY, 0usize));
    let mut sum = 0.0;
    for ((p, used), &i) in found.measured.iter().zip(&found.used).zip(&found.fitted) {
        if !used {
            continue;
        }
        let r = found.shape.residual(*p);
        sum += r * r;
        residuals.push(r);
        if r < low.0 {
            low = (r, i);
        }
        if r > high.0 {
            high = (r, i);
        }
    }
    if residuals.is_empty() {
        return refuse("no points are left: loosen `outliers`");
    }
    residuals.sort_by(f64::total_cmp);
    out.points_used = residuals.len();
    out.points_discarded = found.measured.len() - residuals.len();
    out.rms_mm = (sum / residuals.len() as f64).sqrt();
    out.max_error_mm = low.0.abs().max(high.0.abs());
    out.residual_p1_mm = percentile(&residuals, 0.01);
    out.residual_p99_mm = percentile(&residuals, 0.99);
    out.residual_min_mm = low.0;
    out.residual_max_mm = high.0;
    out.min_point = given.at.get(low.1).copied().unwrap_or_default();
    out.max_point = given.at.get(high.1).copied().unwrap_or_default();
    Ok(())
}

/// Warnings about a radius that the arc does not pin down.
fn stability(out: &mut PointCloudFitFeatureResult, found: &Found, radius: f64, arc: f64) {
    let inside = chosen(&found.measured, &found.used);
    let errors = math::radius_errors(&found.shape, &inside, found.free);
    out.covered_angle_deg = Some(arc);
    match errors {
        Some((radius_error, center_error, factor)) => {
            out.radius_std_error_mm = Some(radius_error);
            out.center_std_error_mm = Some(center_error);
            out.radius_noise_factor = Some(factor);
            if factor > 10.0 {
                out.warnings.push(format!("radial noise moves the radius {factor:.0} times as much as on a whole circle"));
                out.unstable = true;
            }
            if radius_error > 0.01 * radius {
                out.warnings.push(format!("the radius is only pinned to about {radius_error:.3} mm (standard error of the fit)"));
                out.unstable = true;
            }
        }
        None => {
            out.warnings.push("how well the radius is pinned could not be worked out".into());
            out.unstable = true;
        }
    }
    if arc < 90.0 {
        out.warnings.push(format!("the points cover only {arc:.0} degrees of arc: the radius and the center are poorly determined"));
        out.unstable = true;
    } else if arc < 180.0 && radius * (1.0 - cad_geom::det::cos(arc.to_radians() * 0.5)) < 10.0 * out.rms_mm {
        out.warnings.push("the arc is shallow against its noise: check the radius".into());
        out.unstable = true;
    }
}

/// `fitted`: the direction came from the fit, so how well it is pinned has to be told.
fn direction_warning(out: &mut PointCloudFitFeatureResult, what: &str, fitted: bool, error: Option<f64>) {
    match error {
        Some(error) if error > DIRECTION_WARNED => {
            out.warnings.push(format!("the {what} is only pinned to about {error:.2} degrees (standard error of the fit)"));
        }
        None if fitted => out.warnings.push(format!("how well the {what} is pinned could not be worked out")),
        _ => {}
    }
}

/// The points of a face stop short of its edge, always to the same side, by one gap on average
/// ([`math::edge_gap`]) and by up to about twice that when they lie at random: twice is told.
const EDGE_GAPS: f64 = 2.0;

/// A circle taken from the edge of a face errs to one side by how dense the face's points are
/// there: said, and added to the standard errors.
fn edge_warning(out: &mut PointCloudFitFeatureResult, pin: bool, gap: Option<f64>) {
    let bias = EDGE_GAPS * gap.unwrap_or(out.point_spacing_mm);
    out.radius_std_error_mm = out.radius_std_error_mm.map(|e| e + bias);
    out.center_std_error_mm = out.center_std_error_mm.map(|e| e + bias);
    let sense = if pin { "a pin reads smaller" } else { "a hole reads larger" };
    out.warnings.push(format!(
        "the circle is taken from the edge of the face, so by how dense the points are there it is only known to about {bias:.3} mm, and {sense} than it is"
    ));
}

/// Points of a wall lie on its circle, on a curved surface, with normals across its axis. An RMS
/// above the noise of a scanner with the points nearer than that to a plane of their own, or normals
/// along the axis, say they are a face.
const WALL_NOISE_MM: f64 = 0.05;
/// Points that are no flat face and lie off the circle by more than this share of its radius, and
/// than the noise, are only asked about: a little of the face or a chamfer may be selected too.
const WALL_RMS_SHARE: f64 = 0.02;
const ALONG_AXIS: f64 = 0.8;
/// A face stays this close to the plane fitted to itself, as a share of the RMS off the circle,
/// however it is tilted against the axis; a wall is thicker than that along its height.
const FACE_THICKNESS: f64 = 0.6;

/// Warns when the points fitted as a wall look like a flat face seen along the axis, whose
/// "circle" or "cylinder" runs through the middle of the face and is not its hole or pin.
fn wall_warning(out: &mut PointCloudFitFeatureResult, found: &Found, given: &Given, axis: P, radius: f64, (shape, instead): (&str, &str)) {
    let (mut along, mut n) = (0.0, 0usize);
    let mut points = Vec::new();
    for (used, &i) in found.used.iter().zip(&found.fitted) {
        if !*used {
            continue;
        }
        if let Some(at) = given.at.get(i) {
            points.push(*at);
        }
        if let Some(normal) = given.normals.get(i)
            && norm(*normal) >= 0.5
        {
            along += dot(*normal, axis).abs();
            n += 1;
        }
    }
    let thickness = math::principal(&points, math::centroid(&points)).0[0].sqrt();
    let flat = n > 0 && along / n as f64 > ALONG_AXIS;
    let thick = out.rms_mm > WALL_NOISE_MM && thickness < FACE_THICKNESS * out.rms_mm;
    let why = if flat {
        "their normals run along the axis".to_string()
    } else if thick {
        format!("they lie {:.3} mm (RMS) off a circle of radius {radius:.3} mm", out.rms_mm)
    } else {
        if out.rms_mm > WALL_NOISE_MM && out.rms_mm > WALL_RMS_SHARE * radius {
            out.warnings.push(format!("the points lie {:.3} mm (RMS) off the {shape}: check that only the wall is selected", out.rms_mm));
        }
        return;
    };
    out.warnings.push(format!("the points may be a flat face, not the wall of a hole or pin ({why}): {instead} to fit the edge of the face"));
    out.unstable = true;
}

/// hole or pin, as asked or as the normals of the used points tell.
fn side(out: &mut PointCloudFitFeatureResult, asked: Option<CloudFitSide>, found: &Found, given: &Given, outward: impl Fn(P) -> Option<P>) {
    let (mut sum, mut n) = (0.0, 0usize);
    for (used, &i) in found.used.iter().zip(&found.fitted) {
        let (Some(at), Some(normal)) = (given.at.get(i), given.normals.get(i)) else { continue };
        if !used || norm(*normal) < 0.5 {
            continue;
        }
        if let Some(out) = outward(*at) {
            sum += dot(*normal, out);
            n += 1;
        }
    }
    let mean = if n > 0 { sum / n as f64 } else { 0.0 };
    let told = if mean > 0.5 {
        Some("pin")
    } else if mean < -0.5 {
        Some("hole")
    } else {
        None
    };
    let asked = match asked {
        Some(CloudFitSide::Hole) => Some("hole"),
        Some(CloudFitSide::Pin) => Some("pin"),
        _ => None,
    };
    if let (Some(a), Some(t)) = (asked, told)
        && a != t
    {
        out.warnings.push(format!("`side` says {a} but the normals of the points say {t}"));
    }
    out.side = Some(asked.or(told).unwrap_or("unknown").to_string());
}

pub(super) fn fit_feature(s: &mut Session, raw: &Value) -> Result<Value> {
    let params: PointCloudFitFeatureParams =
        serde_json::from_value(if raw.is_null() { json!({}) } else { raw.clone() }).map_err(|e| crate::params::bad(CMD, e.to_string()))?;
    let drop = outliers(params.outliers.as_ref())?;
    let axis = direction(params.axis.as_ref())?;
    let kind = params.kind;
    if kind != CloudFitKind::Circle && (params.plane.is_some() || params.sampling.is_some() || params.offset.is_some() || params.thickness.is_some())
    {
        return refuse("`plane`, `sampling`, `offset` and `thickness` are for a circle");
    }
    if kind == CloudFitKind::Plane && params.side.is_some() {
        return refuse("`side` is for a circle or a cylinder");
    }
    let element = element(kind, params.create.as_ref())?;
    if element.is_some() && (s.active_sketch.is_some() || s.open_drawing.is_some()) {
        return refuse("finish the sketch or close the drawing before creating the element");
    }
    progress(0)?;
    let mut given = gather(s, &params, raw)?;
    let plane = match &params.plane {
        Some(p) => Some(given_plane(s, p, raw)?),
        None => None,
    };
    let mut spacing = super::cloud_components::spacing(&given.at).unwrap_or(0.0);

    // A slab about the circle's plane.
    let mut slab_plane = None;
    if params.offset.is_some() || params.thickness.is_some() {
        let offset = params.offset.unwrap_or(0.0);
        let thickness = params.thickness.unwrap_or(2.0 * spacing);
        if !(offset.abs() <= 1e9 && thickness > 0.0 && thickness <= 1e9) {
            return refuse("`offset` must be a number and `thickness` a number above 0 (mm)");
        }
        let (n, origin) = match (plane, axis) {
            (Some((n, o)), _) => (n, o.unwrap_or_else(|| math::centroid(&given.at))),
            (None, Some((n, _))) => (n, math::centroid(&given.at)),
            (None, None) => return refuse("`offset` and `thickness` need `plane` or `axis`"),
        };
        let origin = add(origin, scale(n, offset));
        given.retain(|p| dot(sub(p, origin), n).abs() <= thickness * 0.5);
        slab_plane = Some((n, origin));
        if given.at.is_empty() {
            return refuse("no point lies in the slab: check `offset` and `thickness`");
        }
        spacing = super::cloud_components::spacing(&given.at).unwrap_or(spacing);
    }

    // Fitted about the points' middle, so distance from the design's origin costs nothing.
    let middle = math::centroid(&given.at);
    let q: Vec<P> = given.at.iter().map(|p| sub(*p, middle)).collect();
    let extent = q.iter().map(|p| norm(*p)).fold(0.0, f64::max);
    let floor = 1e-6 * extent + 1e-9;

    let mut out = PointCloudFitFeatureResult {
        kind: match kind {
            CloudFitKind::Plane => "plane",
            CloudFitKind::Circle => "circle",
            CloudFitKind::Cylinder => "cylinder",
        }
        .into(),
        points: q.len(),
        point_spacing_mm: spacing,
        ..Default::default()
    };
    (out.outliers, out.outlier_value) = match drop {
        Outliers::None => ("none".into(), 0.0),
        Outliers::Sigma(v) => ("sigma".into(), v),
        Outliers::Ratio(v) => ("ratio".into(), v),
        Outliers::Distance(v) => ("distance".into(), v),
    };
    progress(1)?;

    let mut edge_gap = None;
    let all: Vec<usize> = (0..q.len()).collect();
    let found = match kind {
        CloudFitKind::Plane => {
            let (shape, used, no_face) = fit_plane(&q, drop, axis, floor)?;
            if no_face {
                out.warnings.push(NO_FACE_NEAR.into());
            }
            let free = if axis.is_some_and(|a| a.1) { Free::FixedDirection } else { Free::All };
            Found { shape, fitted: all, used, measured: q.clone(), free }
        }
        CloudFitKind::Cylinder => {
            if q.len() < FEWEST_CYLINDER {
                return too_few("cylinder", FEWEST_CYLINDER, q.len());
            }
            let free = if axis.is_some_and(|a| a.1) { Free::FixedDirection } else { Free::All };
            if free == Free::All {
                let (mid, long, _) = math::flatness(&q);
                if !(long > 0.0) || mid <= LINE * long {
                    return refuse("the points lie on a line or at one spot: no cylinder can be told from them");
                }
            }
            let some_normals: Vec<P> = math::some_of(&given.normals, 600).into_iter().filter(|n| norm(*n) > 0.5).collect();
            let Some(start) = math::search_cylinder(&q, axis.map(|a| a.0), &some_normals, free, &stopped) else {
                progress(2)?;
                return refuse("no cylinder was found: the points may be flat or on a line. Fit a plane, or give `axis`");
            };
            progress(2)?;
            let Some((shape, used)) = math::trimmed(start, &q, drop, free, floor, FEWEST_CYLINDER, &stopped) else {
                return too_few("cylinder", FEWEST_CYLINDER, 0);
            };
            Found { shape, fitted: all, used, measured: q.clone(), free }
        }
        CloudFitKind::Circle => {
            if q.len() < FEWEST_CIRCLE {
                return too_few("circle", FEWEST_CIRCLE, q.len());
            }
            let (mid, long, _) = math::flatness(&q);
            if !(long > 0.0) || mid <= LINE * long {
                return refuse("the points lie on a line or at one spot: no circle goes through them. Select an arc of the hole or pin");
            }
            let edge = params.sampling == Some(CloudFitSampling::Edge);
            // The points of the face the boundary is taken from, when a guess chose it.
            let mut face: Option<Vec<usize>> = None;
            let (n, origin, source, error) = match (slab_plane.map(|(n, o)| (n, Some(o))).or(plane), axis) {
                (Some((n, o)), _) => (n, o, "given", None),
                (None, Some((a, true))) => (a, None, "axis", None),
                (None, guess) if edge => {
                    let some = math::some_of(&q, 20_000);
                    let (shape, used, no_face) = fit_plane(&some, drop, guess, floor)?;
                    if no_face {
                        out.warnings.push(NO_FACE_NEAR.into());
                    }
                    let Shape::Plane { c, n } = shape else { return refuse("the plane of the face could not be fitted") };
                    let inside = chosen(&some, &used);
                    if guess.is_some() {
                        let reach = inside.iter().map(|p| shape.residual(*p).abs()).fold(floor, f64::max);
                        face = Some(q.iter().enumerate().filter(|(_, p)| dot(sub(**p, c), n).abs() <= reach).map(|(i, _)| i).collect());
                    }
                    (n, None, "fitted", math::direction_error(&shape, &inside, Free::All))
                }
                (None, guess) => {
                    let normals: Vec<P> = math::some_of(&given.normals, 600).into_iter().filter(|n| norm(*n) > 0.5).collect();
                    let (n, source, error) = circle_normal(&q, &normals, guess.map(|g| g.0), drop, floor)?;
                    (n, None, source, error)
                }
            };
            let n = math::oriented(n);
            progress(2)?;
            let flat = math::flatten(&q, n);
            let (fitted, shape, used) = if edge {
                let asked = params.side.filter(|side| *side != CloudFitSide::Auto);
                let inner = asked != Some(CloudFitSide::Pin);
                let face = face.unwrap_or(all);
                let on_face: Vec<P> = face.iter().filter_map(|&i| flat.get(i).copied()).collect();
                let spacing = spacing.max(floor);
                let fit = fit_edge(&on_face, spacing, drop, inner, floor);
                if asked.is_none()
                    && math::filled(&on_face, spacing)
                    && !matches!(&fit, Ok(Edge { shape: Shape::Circle { r, .. }, .. }) if *r >= 3.0 * spacing)
                {
                    return refuse(
                        "the points fill their middle, as the end of a pin does, so no hole's edge is found: set `side` (Side) to Hole or Pin, or select the face evenly all around the hole",
                    );
                }
                let edge = fit?;
                edge_gap = edge.gap;
                out.boundary_points = Some(edge.points.len());
                (edge.points.iter().filter_map(|&i| face.get(i).copied()).collect(), edge.shape, edge.used)
            } else {
                let (shape, used) = fit_circle_2d(&flat, drop, floor)?;
                (all, shape, used)
            };
            let measured: Vec<P> = fitted.iter().filter_map(|&i| flat.get(i).copied()).collect();
            let found = Found { shape, fitted, used, measured, free: Free::All };
            let Shape::Circle { c, r } = found.shape else { return refuse("the fit failed") };
            // The plane's height: as given, else the middle of the points used.
            let height = match origin {
                Some(o) => dot(sub(o, middle), n),
                None => {
                    let heights: Vec<f64> =
                        found.fitted.iter().zip(&found.used).filter(|(_, u)| **u).filter_map(|(&i, _)| q.get(i).map(|p| dot(*p, n))).collect();
                    heights.iter().sum::<f64>() / heights.len().max(1) as f64
                }
            };
            let (u, v) = basis(n);
            let center = add(middle, add(add(scale(u, c[0]), scale(v, c[1])), scale(n, height)));
            out.circle = Some(CloudFitCircleResult {
                center,
                normal: n,
                radius: r,
                diameter: 2.0 * r,
                plane_source: source.into(),
                normal_std_error_deg: error,
            });
            found
        }
    };
    progress(3)?;
    report(&mut out, &found, &given)?;
    let share = out.points_discarded as f64 / found.measured.len().max(1) as f64;
    if share > DISCARD_WARNED && !matches!(drop, Outliers::Ratio(_)) {
        out.warnings.push(format!("{:.0} percent of the points were left out as outliers: check that only the feature is selected", share * 100.0));
    }

    match found.shape {
        Shape::Plane { c, n } => {
            // The side the scanner saw, when the normals tell; else the largest component up.
            let mean = found
                .fitted
                .iter()
                .zip(&found.used)
                .filter(|(_, u)| **u)
                .fold([0.0; 3], |m, (&i, _)| add(m, given.normals.get(i).copied().unwrap_or_default()));
            let n = if norm(mean) > 0.5 * out.points_used as f64 { if dot(mean, n) < 0.0 { scale(n, -1.0) } else { n } } else { math::oriented(n) };
            let inside = chosen(&found.measured, &found.used);
            let (_, axes) = math::principal(&inside, c);
            let x = unit(sub(axes[2], scale(n, dot(axes[2], n)))).unwrap_or_else(|| basis(n).0);
            let x = math::oriented(x);
            let y = cross(n, x);
            let span = |d: P| {
                let (low, high) =
                    inside.iter().map(|p| dot(sub(*p, c), d)).fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), v| (l.min(v), h.max(v)));
                (high - low).max(0.0)
            };
            out.plane = Some(CloudFitPlaneResult { origin: add(c, middle), normal: n, x_dir: x, size: [span(x), span(y)] });
            // The distances keep their sign along the normal reported.
            if let Shape::Plane { n: fitted, .. } = found.shape
                && dot(fitted, n) < 0.0
            {
                (out.residual_p1_mm, out.residual_p99_mm) = (-out.residual_p99_mm, -out.residual_p1_mm);
                (out.residual_min_mm, out.residual_max_mm) = (-out.residual_max_mm, -out.residual_min_mm);
                std::mem::swap(&mut out.min_point, &mut out.max_point);
            }
            if out.rms_mm > 0.05 * out.plane.as_ref().map_or(0.0, |p| p.size[1]) {
                out.warnings.push("the points are thick for their width: they may not be one flat face".into());
                out.unstable = true;
            }
        }
        Shape::Circle { c, r } => {
            let inside = chosen(&found.measured, &found.used);
            let arc = math::circle_arc(&inside, c);
            // Points taken from the edge of a face stand up to a spacing apart across it: that much
            // scatter is the sampling's, not a shape that is no circle.
            let edge_scatter = out.boundary_points.map_or(0.0, |_| out.point_spacing_mm / 12f64.sqrt());
            // With neither plane nor axis, a flat face may have been seen edge-on.
            let hint = if out.boundary_points.is_none() && params.plane.is_none() && params.axis.is_none() {
                ". They may also be a flat face: set `sampling` (Sampling) to Edge to fit the edge of the face"
            } else {
                ""
            };
            determined(("circle", hint), &inside, r, out.rms_mm, arc, floor, edge_scatter)?;
            stability(&mut out, &found, r, arc);
            let normal = out.circle.as_ref().map_or([0.0, 0.0, 1.0], |c| c.normal);
            let center = out.circle.as_ref().map_or(middle, |c| c.center);
            side(&mut out, params.side, &found, &given, |p| {
                let d = sub(p, center);
                unit(sub(d, scale(normal, dot(d, normal))))
            });
            let tilt = out.circle.as_ref().and_then(|c| c.normal_std_error_deg);
            let fitted = out.circle.as_ref().is_some_and(|c| c.plane_source == "fitted" || c.plane_source == "cylinder");
            direction_warning(&mut out, "normal", fitted, tilt);
            if out.boundary_points.is_some() {
                edge_warning(&mut out, params.side == Some(CloudFitSide::Pin), edge_gap);
            } else {
                wall_warning(&mut out, &found, &given, normal, r, ("circle", "set `sampling` (Sampling) to Edge"));
            }
            if params.plane.is_some() && params.axis.is_some() {
                out.warnings.push("`axis` was not used: the circle lies in the `plane` given".into());
            }
        }
        Shape::Cylinder { c, a, r } => {
            let a = math::oriented(a);
            let inside = chosen(&found.measured, &found.used);
            let arc = math::cylinder_arc(&inside, c, a);
            if found.free == Free::All {
                let flat_rms = math::principal(&inside, math::centroid(&inside)).0[0].sqrt();
                if flat_rms <= 1.5 * out.rms_mm + floor {
                    return refuse("the points are flat: fit a plane (or a circle for a rim), or select more of the curved wall");
                }
            }
            determined(("cylinder", ""), &math::flatten(&inside, a), r, out.rms_mm, arc, floor, 0.0)?;
            if arc < 10.0 {
                return refuse("the points cover almost no arc of the cylinder: select more of the wall");
            }
            stability(&mut out, &found, r, arc);
            wall_warning(&mut out, &found, &given, a, r, ("cylinder", "fit a circle with `sampling` (Sampling) set to Edge"));
            let along = inside.iter().map(|p| dot(sub(*p, c), a)).fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), t| (l.min(t), h.max(t)));
            let at = |t: f64| add(middle, add(c, scale(a, t)));
            let error = math::direction_error(&found.shape, &inside, found.free);
            direction_warning(&mut out, "axis", found.free == Free::All, error);
            out.cylinder = Some(CloudFitCylinderResult {
                direction_std_error_deg: error,
                point: at((along.0 + along.1) * 0.5),
                direction: a,
                radius: r,
                diameter: 2.0 * r,
                length: along.1 - along.0,
                start: at(along.0),
                end: at(along.1),
            });
            side(&mut out, params.side, &found, &given, |p| {
                let d = sub(sub(p, middle), c);
                unit(sub(d, scale(a, dot(d, a))))
            });
        }
    }
    progress(4)?;

    if params.color == Some(true) {
        color(s, &mut out, &found, &given, &q)?;
    }
    if let Some(element) = element {
        out.created = Some(create(s, &out, element)?);
    }
    solidcraft_doc::progress::item(None);
    serde_json::to_value(out).map_err(|e| EngineError::Other(e.to_string()))
}

fn element(kind: CloudFitKind, create: Option<&CloudFitCreate>) -> Result<Option<CloudFitElement>> {
    let own = match kind {
        CloudFitKind::Plane => CloudFitElement::Plane,
        CloudFitKind::Circle => CloudFitElement::Sketch,
        CloudFitKind::Cylinder => CloudFitElement::Axis,
    };
    let wanted = match create {
        None | Some(CloudFitCreate::Flag(false)) => return Ok(None),
        Some(CloudFitCreate::Flag(true)) => own,
        Some(CloudFitCreate::Element(e)) => *e,
    };
    if wanted != own && !(kind == CloudFitKind::Circle && wanted == CloudFitElement::Point) {
        return refuse("`create` makes a plane for a plane, a sketch or a point for a circle and an axis for a cylinder");
    }
    Ok(Some(wanted))
}

/// Colors the points by their signed distance to the shape, between its 1st and 99th
/// percentiles, as Color by Deviation does; the other points of those clouds are not measured.
fn color(s: &mut Session, out: &mut PointCloudFitFeatureResult, found: &Found, given: &Given, q: &[P]) -> Result<()> {
    let flip = out.plane.as_ref().is_some_and(|p| matches!(found.shape, Shape::Plane { n, .. } if dot(n, p.normal) < 0.0));
    let mut distances: std::collections::BTreeMap<usize, Vec<(u32, f32)>> = Default::default();
    for (p, &i) in found.measured.iter().zip(&found.fitted) {
        let Some(&(cloud, point)) = given.from.get(i) else { continue };
        let r = found.shape.residual(*p);
        distances.entry(cloud).or_default().push((point, if flip { -r } else { r } as f32));
    }
    debug_assert_eq!(q.len(), given.at.len());
    let minus = (-out.residual_p1_mm).max(1e-4);
    let plus = out.residual_p99_mm.max(1e-4);
    let title = match found.shape {
        Shape::Plane { .. } => "Fit Plane",
        Shape::Circle { .. } => "Fit Circle",
        Shape::Cylinder { .. } => "Fit Cylinder",
    };
    let mut changed: Vec<(usize, PointCloud)> = Vec::new();
    let mut removed = 0;
    for (i, list) in distances {
        let Some(cloud) = s.doc.point_clouds.get(i) else { continue };
        let mut cloud = cloud.clone();
        let filters = cloud.filters.len();
        super::super::point_cloud_deviation::clear_deviation_colors(&mut cloud);
        removed += filters.saturating_sub(cloud.filters.len());
        cloud.complex.columns.retain(|c| c.name != DEVIATION && c.name != DEVIATION_STATE);
        cloud.complex.names.retain(|n| n.property != DEVIATION_STATE);
        let (mut values, mut states) = (vec![0.0_f32; cloud.len()], vec![2.0_f32; cloud.len()]);
        for (k, d) in list {
            if let (Some(v), Some(state)) = (values.get_mut(k as usize), states.get_mut(k as usize)) {
                (*v, *state) = (d, 0.0);
            }
        }
        cloud.complex.columns.push(Column { name: DEVIATION.into(), on: On::Point, integer: false, values: Floats(values.into()) });
        cloud.complex.columns.push(Column { name: DEVIATION_STATE.into(), on: On::Point, integer: true, values: Floats(states.into()) });
        cloud.complex.names.push(deviation_names(minus, plus));
        let [within_color, excess_color, lacking_color, not_measured_color] = DEVIATION_COLORS;
        cloud.complex.deviation = Some(Box::new(Deviation {
            lack: minus,
            excess: plus,
            rainbow: true,
            within_color,
            excess_color,
            lacking_color,
            not_measured_color,
            minus,
            plus,
            bands: 0,
            key: "fit".into(),
            body: title.into(),
            body_key: String::new(),
        }));
        cloud.color_by = ColorBy::Property;
        cloud.color_property = Some(DEVIATION.into());
        cloud.height_range = Some([-minus, plus]);
        cloud.check()?;
        changed.push((i, cloud));
    }
    let doc = s.doc_mut();
    for (i, cloud) in changed {
        if let Some(slot) = doc.point_clouds.get_mut(i) {
            *slot = cloud;
        }
    }
    out.colored = true;
    if removed > 0 {
        out.filters_removed = Some(removed);
        out.warnings.push("the filters on the distances shown before were removed with them".into());
    }
    Ok(())
}

/// A name no feature has yet: `prefix n (what)`.
fn name(s: &Session, prefix: &str, what: &str) -> String {
    let taken = |n: usize| {
        let start = format!("{prefix} {n} ");
        s.doc.features.iter().any(|f| f.name.starts_with(&start))
    };
    let n = (1..).find(|n| !taken(*n)).unwrap_or(1);
    format!("{prefix} {n} ({what})")
}

/// Makes the element with the commands the ribbon has, so it is native geometry. One undo step:
/// commands run by a command save none of their own.
fn create(s: &mut Session, out: &PointCloudFitFeatureResult, element: CloudFitElement) -> Result<CloudFitCreated> {
    let rms = out.rms_mm;
    let (title, made) = match element {
        CloudFitElement::Plane => {
            let Some(p) = &out.plane else { return refuse("there is no plane to create") };
            let title = name(s, "Fit Plane", &format!("RMS {rms:.3} mm"));
            let reach = |k: usize| p.size.get(k).copied().unwrap_or(0.0).max(1.0) * 0.25;
            let b = add(p.origin, scale(p.x_dir, reach(0)));
            let c = add(p.origin, scale(cross(p.normal, p.x_dir), reach(1)));
            s.execute("construct.plane.three_points", &json!({"a": {"point": p.origin}, "b": {"point": b}, "c": {"point": c}, "name": title}))?;
            (title, "plane")
        }
        CloudFitElement::Axis => {
            let Some(c) = &out.cylinder else { return refuse("there is no axis to create") };
            let title = name(s, "Fit Axis", &format!("D {:.3} mm, RMS {rms:.3} mm", c.diameter));
            // A short wall still gives an axis as long as its radius.
            let half = scale(c.direction, (c.length * 0.5).max(c.radius * 0.5));
            s.execute("construct.axis.two_points", &json!({"a": {"point": sub(c.point, half)}, "b": {"point": add(c.point, half)}, "name": title}))?;
            (title, "axis")
        }
        CloudFitElement::Point => {
            let Some(c) = &out.circle else { return refuse("there is no circle") };
            let title = name(s, "Fit Center", &format!("D {:.3} mm, RMS {rms:.3} mm", c.diameter));
            s.execute("construct.point.vertex", &json!({"point": {"point": c.center}, "name": title}))?;
            (title, "point")
        }
        CloudFitElement::Sketch => {
            let Some(c) = &out.circle else { return refuse("there is no circle to create") };
            let title = name(s, "Fit Circle", &format!("D {:.3} mm, RMS {rms:.3} mm", c.diameter));
            let (u, v) = basis(c.normal);
            s.execute("sketch.create", &json!({"plane": {"origin": c.center, "x_dir": u, "y_dir": v}, "name": title}))?;
            s.execute("sketch.circle.center", &json!({"center": [0.0, 0.0], "radius": c.radius}))?;
            s.execute("sketch.finish", &json!({}))?;
            (title, "sketch")
        }
    };
    Ok(CloudFitCreated { element: made.into(), name: title })
}

#[cfg(test)]
#[path = "point_cloud_feature_tests.rs"]
mod tests;
