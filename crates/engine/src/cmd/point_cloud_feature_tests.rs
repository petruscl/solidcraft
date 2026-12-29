//! `pointcloud.fit_feature` on made-up shapes whose true values are known. Every tolerance below
//! was fixed before the fit was run against it.
#![allow(clippy::unwrap_used, clippy::indexing_slicing)]

use cad_geom::det::DetMath;
use std::path::PathBuf;

use serde_json::{Value, json};

use crate::Session;

type P = [f64; 3];

fn dir(test: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("solidcraft-cloud-fit-{test}-{}", std::process::id()));
    std::fs::create_dir_all(&d).unwrap();
    d
}

/// Repeatable noise.
struct Rng(u64);

impl Rng {
    fn uniform(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1_u64 << 53) as f64
    }
    fn gauss(&mut self, sigma: f64) -> f64 {
        let (a, b) = (self.uniform().max(1e-12), self.uniform());
        sigma * (-2.0 * a.det_ln()).sqrt() * (std::f64::consts::TAU * b).det_cos()
    }
}

fn add(a: P, b: P) -> P {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn mul(a: P, k: f64) -> P {
    [a[0] * k, a[1] * k, a[2] * k]
}
fn dot(a: P, b: P) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn len(a: P) -> f64 {
    dot(a, a).sqrt()
}
fn unit(a: P) -> P {
    mul(a, 1.0 / len(a))
}
fn cross(a: P, b: P) -> P {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn frame(axis: P) -> (P, P, P) {
    let a = unit(axis);
    let u = unit(cross(a, if a[0].abs() < 0.6 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] }));
    (u, cross(a, u), a)
}
/// Degrees between two lines.
fn between(a: P, b: P) -> f64 {
    len(cross(unit(a), unit(b))).clamp(0.0, 1.0).det_asin().to_degrees()
}
/// The distance of `p` from the line through `c` along `a`.
fn off_axis(p: P, c: P, a: P) -> f64 {
    let d = sub(p, c);
    len(sub(d, mul(unit(a), dot(d, unit(a)))))
}

fn vec(v: &Value) -> P {
    std::array::from_fn(|k| v[k].as_f64().unwrap())
}

/// Points on a cylinder about `axis` through `center`, over `arc` degrees and `height` along it.
fn cylinder(center: P, axis: P, radius: f64, arc: f64, height: f64, n: usize, sigma: f64, rng: &mut Rng) -> Vec<P> {
    let (u, v, a) = frame(axis);
    (0..n)
        .map(|_| {
            let t = (rng.uniform() * arc).to_radians();
            let h = (rng.uniform() - 0.5) * height;
            let r = radius + rng.gauss(sigma);
            add(center, add(add(mul(u, r * t.det_cos()), mul(v, r * t.det_sin())), mul(a, h)))
        })
        .collect()
}

fn plane(center: P, normal: P, size: [f64; 2], n: usize, sigma: f64, rng: &mut Rng) -> Vec<P> {
    let (u, v, a) = frame(normal);
    (0..n)
        .map(|_| {
            let (x, y) = ((rng.uniform() - 0.5) * size[0], (rng.uniform() - 0.5) * size[1]);
            add(center, add(add(mul(u, x), mul(v, y)), mul(a, rng.gauss(sigma))))
        })
        .collect()
}

/// Adds gross points, one in twenty of what there is, up to 3 mm around the points' own box.
fn strays(points: &mut Vec<P>, rng: &mut Rng) {
    let n = points.len() / 20;
    let base = points.clone();
    for _ in 0..n {
        let near = base[(rng.uniform() * base.len() as f64) as usize % base.len()];
        points.push(add(near, std::array::from_fn(|_| (rng.uniform() - 0.5) * 6.0)));
    }
}

fn insert(s: &mut Session, test: &str, name: &str, points: &[P]) {
    let mut text = format!("ply\nformat ascii 1.0\nelement vertex {}\n", points.len());
    for p in ["x", "y", "z"] {
        text += &format!("property double {p}\n");
    }
    text += "end_header\n";
    for [x, y, z] in points {
        text += &format!("{x:.9} {y:.9} {z:.9}\n");
    }
    let path = dir(test).join(format!("{name}.ply"));
    std::fs::write(&path, text).unwrap();
    s.execute("pointcloud.insert", &json!({"path": path, "units": "mm", "center": false, "name": name})).unwrap();
}

const ALL: [[f64; 3]; 2] = [[-1e7, -1e7, -1e7], [1e7, 1e7, 1e7]];

fn session(test: &str, points: &[P]) -> Session {
    let mut s = Session::default();
    insert(&mut s, test, "scan", points);
    s
}

fn fit(s: &mut Session, mut p: Value) -> Value {
    if p.get("box").is_none() {
        p["box"] = json!(ALL);
    }
    s.execute("pointcloud.fit_feature", &p).unwrap()
}

fn refused(s: &mut Session, mut p: Value) -> String {
    p["box"] = json!(ALL);
    let error = s.execute("pointcloud.fit_feature", &p).expect_err("the fit must be refused").to_string();
    println!("REFUSED {p}: {error}");
    error
}

fn row(case: &str, errors: &[(&str, f64, f64)], r: &Value) {
    let mut line = format!("TABLE | {case} |");
    for (what, error, limit) in errors {
        line += &format!(" {what} {error:.5} (limit {limit}) |");
    }
    line += &format!(
        " rms {:.5} | used {} of {} | arc {} | factor {} | unstable {}",
        r["rms_mm"].as_f64().unwrap(),
        r["points_used"],
        r["points"],
        r["covered_angle_deg"],
        r["radius_noise_factor"],
        r["unstable"]
    );
    println!("{line}");
    for (what, error, limit) in errors {
        assert!(error <= limit, "{case}: {what} {error} is over {limit}: {r}");
    }
}

const SIGMA: f64 = 0.01;
const NORMAL: P = [0.3, -0.5, 0.81];
const CENTER: P = [12.0, -7.0, 5.0];
const FAR: P = [10_000.0, -10_000.0, 10_000.0];

fn plane_case(test: &str, center: P, outliers: bool) {
    let mut rng = Rng(11);
    let mut points = plane(center, NORMAL, [50.0, 30.0], 2000, SIGMA, &mut rng);
    if outliers {
        strays(&mut points, &mut rng);
    }
    let r = fit(&mut session(test, &points), json!({"kind": "plane"}));
    let n = vec(&r["plane"]["normal"]);
    let offset = dot(sub(vec(&r["plane"]["origin"]), center), unit(NORMAL)).abs();
    row(test, &[("angle deg", between(n, NORMAL), 0.02), ("offset mm", offset, 0.002)], &r);
    let rms = r["rms_mm"].as_f64().unwrap();
    assert!((0.008..0.012).contains(&rms), "{r}");
    if outliers {
        assert!(r["points_discarded"].as_u64().unwrap() >= 80, "{r}");
    }
}

#[test]
fn a_noisy_plane() {
    plane_case("plane", CENTER, false);
}

#[test]
fn a_noisy_plane_with_strays_and_far_from_the_origin() {
    plane_case("plane-strays", CENTER, true);
    plane_case("plane-far", FAR, false);
}

/// A circle of radius 10 in the plane z = 5 over `arc` degrees, with the errors of its radius and
/// center within `limit`.
fn circle_case(test: &str, center: P, arc: f64, limit: f64, outliers: bool, params: Value) -> Value {
    let mut rng = Rng(23);
    let mut points = cylinder(center, [0.0, 0.0, 1.0], 10.0, arc, 0.0, 500, SIGMA, &mut rng);
    if outliers {
        strays(&mut points, &mut rng);
    }
    let mut p = json!({"kind": "circle"});
    for (k, v) in params.as_object().unwrap() {
        p[k] = v.clone();
    }
    let r = fit(&mut session(test, &points), p);
    let found = vec(&r["circle"]["center"]);
    let radius = (r["circle"]["radius"].as_f64().unwrap() - 10.0).abs();
    let apart = sub(found, center);
    row(test, &[("radius mm", radius, limit), ("center mm", apart[0].det_hypot(apart[1]), limit)], &r);
    r
}

#[test]
fn a_whole_circle() {
    let r = circle_case("circle-360", CENTER, 360.0, 0.003, false, json!({}));
    assert!(r["covered_angle_deg"].as_f64().unwrap() > 350.0, "{r}");
    assert_eq!(r["unstable"], false, "{r}");
}

#[test]
fn a_quarter_of_a_circle() {
    let r = circle_case("circle-90", CENTER, 90.0, 0.012, false, json!({"plane": "XY"}));
    let arc = r["covered_angle_deg"].as_f64().unwrap();
    assert!((85.0..=91.0).contains(&arc), "{r}");
}

#[test]
fn a_short_arc_of_30_degrees_is_marked_unstable() {
    let r = circle_case("circle-30", CENTER, 30.0, 0.1, false, json!({"plane": "XY"}));
    assert_eq!(r["unstable"], true, "{r}");
    assert!(r["radius_noise_factor"].as_f64().unwrap() > 10.0, "{r}");
    // Without a plane, the points' own tells it.
    circle_case("circle-30-estimated", CENTER, 30.0, 0.1, false, json!({}));
}

#[test]
fn a_circle_with_strays_and_far_from_the_origin() {
    circle_case("circle-strays", CENTER, 360.0, 0.004, true, json!({"plane": "XY"}));
    circle_case("circle-far", FAR, 360.0, 0.004, false, json!({}));
    circle_case("circle-90-far", FAR, 90.0, 0.015, false, json!({"plane": {"normal": [0, 0, 1]}}));
}

const AXIS: P = [0.42, 0.31, 0.85];

/// A cylinder of radius 8 and 20 long about a tilted axis.
#[allow(clippy::too_many_arguments)]
fn cylinder_case(test: &str, center: P, arc: f64, angle: f64, limit: f64, outliers: bool, params: Value) -> Value {
    let mut rng = Rng(37);
    let mut points = cylinder(center, AXIS, 8.0, arc, 20.0, 3000, SIGMA, &mut rng);
    if outliers {
        strays(&mut points, &mut rng);
    }
    let mut p = json!({"kind": "cylinder"});
    for (k, v) in params.as_object().unwrap() {
        p[k] = v.clone();
    }
    let r = fit(&mut session(test, &points), p);
    let c = &r["cylinder"];
    let radius = (c["radius"].as_f64().unwrap() - 8.0).abs();
    let off = off_axis(vec(&c["point"]), center, AXIS);
    row(test, &[("angle deg", between(vec(&c["direction"]), AXIS), angle), ("radius mm", radius, limit), ("axis mm", off, limit)], &r);
    r
}

#[test]
fn a_whole_cylinder_on_a_tilted_axis() {
    let r = cylinder_case("cylinder-360", CENTER, 360.0, 0.02, 0.003, false, json!({}));
    let length = r["cylinder"]["length"].as_f64().unwrap();
    assert!((19.8..=20.1).contains(&length), "{r}");
}

#[test]
fn part_of_a_cylinder() {
    cylinder_case("cylinder-90", CENTER, 90.0, 0.05, 0.01, false, json!({}));
    let r = cylinder_case("cylinder-30", CENTER, 30.0, 0.5, 0.15, false, json!({}));
    assert_eq!(r["unstable"], true, "{r}");
}

#[test]
fn a_cylinder_with_strays_far_from_the_origin_and_with_its_axis_given() {
    cylinder_case("cylinder-strays", CENTER, 360.0, 0.03, 0.004, true, json!({}));
    cylinder_case("cylinder-90-strays", CENTER, 90.0, 0.08, 0.015, true, json!({}));
    cylinder_case("cylinder-far", FAR, 360.0, 0.03, 0.004, false, json!({}));
    let guess = json!({"axis": {"direction": [0.5, 0.35, 0.8]}});
    cylinder_case("cylinder-90-guess", CENTER, 90.0, 0.05, 0.01, false, guess);
    let fixed = json!({"axis": {"direction": AXIS, "fixed": true}});
    let r = cylinder_case("cylinder-30-fixed", CENTER, 30.0, 0.001, 0.08, false, fixed);
    assert_eq!(r["unstable"], true, "{r}");
}

#[test]
fn a_hole_in_a_thin_plate_by_its_wall() {
    let mut rng = Rng(41);
    let center = [3.0, 4.0, 1.0];
    let points = cylinder(center, [0.0, 0.0, 1.0], 5.0, 360.0, 0.8, 800, SIGMA, &mut rng);
    let r = fit(&mut session("hole-wall", &points), json!({"kind": "circle"}));
    let found = vec(&r["circle"]["center"]);
    let radius = (r["circle"]["radius"].as_f64().unwrap() - 5.0).abs();
    let apart = sub(found, center);
    let tilt = between(vec(&r["circle"]["normal"]), [0.0, 0.0, 1.0]);
    row("hole-wall", &[("radius mm", radius, 0.005), ("center mm", apart[0].det_hypot(apart[1]), 0.005), ("normal deg", tilt, 1.0)], &r);
}

/// The face of a plate around a hole of radius 5, scanned on a 0.2 mm grid.
fn face_around_hole(center: P) -> Vec<P> {
    face_around(center, 5.0)
}

fn face_around(center: P, hole: f64) -> Vec<P> {
    let mut rng = Rng(43);
    let mut points = Vec::new();
    for i in -40..=40 {
        for j in -40..=40 {
            let (x, y) = (f64::from(i) * 0.2 + (rng.uniform() - 0.5) * 0.05, f64::from(j) * 0.2 + (rng.uniform() - 0.5) * 0.05);
            if x.det_hypot(y) >= hole {
                points.push(add(center, [x, y, rng.gauss(0.005)]));
            }
        }
    }
    points
}

#[test]
fn a_hole_in_a_thin_plate_by_the_edge_of_its_face() {
    for (test, center) in [("hole-edge", [3.0, 4.0, 1.0]), ("hole-edge-far", FAR)] {
        let r = fit(&mut session(test, &face_around_hole(center)), json!({"kind": "circle", "sampling": "edge", "side": "hole"}));
        let radius = (r["circle"]["radius"].as_f64().unwrap() - 5.0).abs();
        let apart = sub(vec(&r["circle"]["center"]), center);
        // The edge of a scanned face is known to about its point spacing.
        row(test, &[("radius mm", radius, 0.2), ("center mm", apart[0].det_hypot(apart[1]), 0.1)], &r);
        assert!(r["boundary_points"].as_u64().unwrap() > 20, "{r}");
        assert!((r["point_spacing_mm"].as_f64().unwrap() - 0.2).abs() < 0.05, "{r}");
        assert_eq!(r["side"], "hole");
    }
}

#[test]
fn a_slab_takes_only_the_points_about_the_plane() {
    let mut rng = Rng(47);
    let mut points = cylinder([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 5.0, 360.0, 0.4, 400, SIGMA, &mut rng);
    points.extend(cylinder([0.0, 0.0, 6.0], [0.0, 0.0, 1.0], 7.0, 360.0, 0.4, 400, SIGMA, &mut rng));
    let mut s = session("slab", &points);
    let r = fit(&mut s, json!({"kind": "circle", "plane": "XY", "offset": 6.0, "thickness": 1.0}));
    assert_eq!(r["points"], 400, "{r}");
    assert!((r["circle"]["radius"].as_f64().unwrap() - 7.0).abs() < 0.005, "{r}");
    assert!((r["circle"]["center"][2].as_f64().unwrap() - 6.0).abs() < 1e-6, "{r}");
}

#[test]
fn degenerate_points_are_refused_with_what_to_do() {
    let line: Vec<P> = (0..100).map(|i| [f64::from(i) * 0.3, f64::from(i) * 0.1, 2.0]).collect();
    let mut s = session("line", &line);
    for kind in ["plane", "circle", "cylinder"] {
        let e = refused(&mut s, json!({"kind": kind}));
        assert!(e.contains("line"), "{kind}: {e}");
    }
    let mut s = session("few", &line[..4]);
    for kind in ["plane", "circle", "cylinder"] {
        let e = refused(&mut s, json!({"kind": kind}));
        assert!(e.contains("at least"), "{kind}: {e}");
    }
    let mut rng = Rng(53);
    for (test, sigma) in [("flat-exact", 0.0), ("flat-noisy", SIGMA)] {
        let mut s = session(test, &plane(CENTER, NORMAL, [40.0, 30.0], 1500, sigma, &mut rng));
        refused(&mut s, json!({"kind": "cylinder"}));
        assert_eq!(s.doc.features.len(), 0);
    }
    // A cube of points is no plane.
    let blob: Vec<P> = (0..1000).map(|_| std::array::from_fn(|_| rng.uniform() * 10.0)).collect();
    refused(&mut session("blob", &blob), json!({"kind": "plane"}));
    // An arc shallower than its noise.
    let flat = cylinder(CENTER, [0.0, 0.0, 1.0], 500.0, 0.3, 0.0, 200, 0.05, &mut rng);
    refused(&mut session("shallow", &flat), json!({"kind": "circle", "plane": "XY"}));
    let mut s = Session::default();
    let e = s.execute("pointcloud.fit_feature", &json!({"kind": "plane"})).unwrap_err().to_string();
    assert!(e.contains("no points are selected"), "{e}");
}

#[test]
fn outlier_choices_change_the_result_and_say_how_many_left() {
    let mut rng = Rng(59);
    let mut points = plane([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [40.0, 30.0], 1000, SIGMA, &mut rng);
    for i in 0..50 {
        points.push([f64::from(i % 10), f64::from(i / 10), 1.0]);
    }
    let mut s = session("choices", &points);
    let all = fit(&mut s, json!({"kind": "plane", "outliers": {"none": true}}));
    assert_eq!(all["points_discarded"], 0);
    assert!(all["rms_mm"].as_f64().unwrap() > 0.1, "{all}");
    let distance = fit(&mut s, json!({"kind": "plane", "outliers": {"distance": 0.1}}));
    assert_eq!(distance["points_discarded"], 50, "{distance}");
    let ratio = fit(&mut s, json!({"kind": "plane", "outliers": {"ratio": 0.1}}));
    assert_eq!(ratio["points_discarded"], 105, "{ratio}");
    let sigma = fit(&mut s, json!({"kind": "plane"}));
    assert!((50..=65).contains(&sigma["points_discarded"].as_u64().unwrap()), "{sigma}");
    for bad in [json!({"sigma": 3, "ratio": 0.1}), json!({"ratio": 0.9}), json!({"distance": 0})] {
        refused(&mut s, json!({"kind": "plane", "outliers": bad}));
    }
}

#[test]
fn filters_hidden_clouds_the_selection_and_the_placement_count() {
    let mut rng = Rng(61);
    let low = plane([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [20.0, 20.0], 500, 0.0, &mut rng);
    let high = plane([0.0, 0.0, 9.0], [0.0, 0.0, 1.0], [20.0, 20.0], 500, 0.0, &mut rng);
    let mut s = Session::default();
    insert(&mut s, "shown", "low", &low);
    insert(&mut s, "shown", "high", &high);
    s.execute("pointcloud.select", &json!({"box": [[-99, -99, -99], [99, 99, 99]]})).unwrap();
    let run = |s: &mut Session| s.execute("pointcloud.fit_feature", &json!({"kind": "plane"}));
    s.execute("pointcloud.edit", &json!({"cloud": "high", "visible": false})).unwrap();
    let r = run(&mut s).unwrap();
    assert_eq!((r["points"].as_u64(), r["plane"]["origin"][2].as_f64().unwrap().abs() < 1e-6), (Some(500), true), "{r}");
    s.execute("pointcloud.edit", &json!({"cloud": "low", "filters": [{"property": "x", "range": [0, 99]}]})).unwrap();
    let r = run(&mut s).unwrap();
    assert!(r["points"].as_u64().unwrap() < 300, "{r}");
    s.execute("pointcloud.edit", &json!({"cloud": "low", "filters": [], "matrix": [1, 0, 0, 5, 0, 0, -1, 6, 0, 1, 0, 7]})).unwrap();
    let r = run(&mut s).unwrap();
    // Turned a quarter turn about X and moved: the plane z = 0 is now y = 6.
    assert!(between(vec(&r["plane"]["normal"]), [0.0, 1.0, 0.0]) < 1e-3, "{r}");
    assert!((r["plane"]["origin"][1].as_f64().unwrap() - 6.0).abs() < 1e-6, "{r}");
}

fn steps(s: &Session) -> usize {
    s.undo.len()
}

#[test]
fn creating_makes_native_geometry_in_one_undo_step() {
    let mut rng = Rng(67);
    let cases = [
        ("plane", plane(CENTER, NORMAL, [50.0, 30.0], 500, SIGMA, &mut rng), json!(true), "Fit Plane 1 (", 1),
        ("cylinder", cylinder(CENTER, AXIS, 8.0, 360.0, 20.0, 800, SIGMA, &mut rng), json!(true), "Fit Axis 1 (", 1),
        ("circle", cylinder(CENTER, AXIS, 8.0, 360.0, 0.0, 500, SIGMA, &mut rng), json!(true), "Fit Circle 1 (", 1),
        ("circle", cylinder(CENTER, AXIS, 8.0, 360.0, 0.0, 500, SIGMA, &mut rng), json!("point"), "Fit Center 1 (", 1),
    ];
    for (k, (kind, points, create, name, features)) in cases.into_iter().enumerate() {
        let mut s = session(&format!("create-{k}"), &points);
        let (before, features_before) = (steps(&s), s.doc.features.len());
        let read = fit(&mut s, json!({"kind": kind}));
        assert_eq!((steps(&s), s.doc.features.len()), (before, features_before), "reading changes nothing");
        assert!(read.get("created").is_none(), "{read}");
        let r = fit(&mut s, json!({"kind": kind, "create": create}));
        let made = r["created"]["name"].as_str().unwrap().to_string();
        assert!(made.starts_with(name) && made.contains("RMS"), "{made}");
        assert_eq!(steps(&s), before + 1, "{kind}: one undo step");
        assert_eq!(s.doc.features.len(), features_before + features, "{kind}");
        assert!(s.doc.features.iter().any(|f| f.name == made), "{made}");
        assert!(s.active_sketch.is_none());
        s.execute("edit.undo", &json!({})).unwrap();
        assert_eq!(s.doc.features.len(), features_before, "{kind}: one undo takes it all back");
        s.execute("edit.redo", &json!({})).unwrap();
        assert!(s.doc.features.iter().any(|f| f.name == made), "{made}");
    }
}

#[test]
fn the_created_geometry_lies_where_the_fit_is() {
    let mut rng = Rng(71);
    let mut s = session("where", &plane(CENTER, NORMAL, [50.0, 30.0], 500, 0.0, &mut rng));
    fit(&mut s, json!({"kind": "plane", "create": true}));
    let state = s.world_state().unwrap();
    let found = state.construct.iter().find_map(|c| match &c.geom {
        solidcraft_doc::construct::ConstructGeom::Plane(p) => Some(*p),
        _ => None,
    });
    let p = found.unwrap();
    assert!(dot(sub([p.origin.x, p.origin.y, p.origin.z], CENTER), unit(NORMAL)).abs() < 1e-6);
    assert!(between([p.x.x, p.x.y, p.x.z], NORMAL) > 89.9 && between([p.y.x, p.y.y, p.y.z], NORMAL) > 89.9);
}

#[test]
fn coloring_shows_the_distances_in_one_undo_step() {
    let mut rng = Rng(73);
    let points = plane([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [40.0, 30.0], 1000, SIGMA, &mut rng);
    let mut s = session("color", &points);
    s.execute("pointcloud.select", &json!({"box": [[-99, -99, -99], [0, 99, 99]]})).unwrap();
    let before = steps(&s);
    let r = s.execute("pointcloud.fit_feature", &json!({"kind": "plane", "color": true})).unwrap();
    assert_eq!((r["colored"].clone(), steps(&s)), (json!(true), before + 1), "{r}");
    let cloud = &s.doc.point_clouds[0];
    assert!(cloud.deviation_colors().is_some(), "colored by distance");
    let style = cloud.complex.deviation.as_deref().unwrap();
    assert!((style.plus - r["residual_p99_mm"].as_f64().unwrap()).abs() < 1e-9, "{r}");
    assert!((style.minus + r["residual_p1_mm"].as_f64().unwrap()).abs() < 1e-9, "{r}");
    assert!(s.cloud_selection.of(cloud).is_some(), "the selection stays");
    assert!(r["residual_min_mm"].as_f64().unwrap() < r["residual_p1_mm"].as_f64().unwrap());
    s.execute("edit.undo", &json!({})).unwrap();
    assert!(s.doc.point_clouds[0].deviation_colors().is_none());
}

/// The wall of a hole of radius 5, `height` deep, 800 points.
fn thin_wall(seed: u64, height: f64) -> Vec<P> {
    cylinder([3.0, 4.0, 1.0], [0.0, 0.0, 1.0], 5.0, 360.0, height, 800, SIGMA, &mut Rng(seed))
}

/// The standard error (degrees) to expect of the better of the two directions such a wall gives:
/// the axis of its cylinder, sigma sqrt(48 / n) / h, or the normal of the plane of its points,
/// h / (r sqrt(3 n)).
fn expected_tilt(height: f64) -> f64 {
    let axis = SIGMA * (48.0 / 800.0_f64).sqrt() / height;
    let plane = height / (5.0 * (3.0 * 800.0_f64).sqrt());
    axis.min(plane).to_degrees()
}

#[test]
fn the_normal_of_a_thin_wall_is_the_surer_of_the_two_and_its_standard_error_is_told() {
    const SEEDS: [u64; 8] = [41, 101, 211, 307, 401, 503, 601, 701];
    for (k, height) in [0.8, 2.0, 3.0, 5.0].into_iter().enumerate() {
        let expected = expected_tilt(height);
        let mut squares = 0.0;
        for seed in SEEDS {
            let r = fit(&mut session(&format!("wall-{k}-{seed}"), &thin_wall(seed, height)), json!({"kind": "circle"}));
            let tilt = between(vec(&r["circle"]["normal"]), [0.0, 0.0, 1.0]);
            let told = r["circle"]["normal_std_error_deg"].as_f64().unwrap();
            println!(
                "WALL | h {height} seed {seed} | tilt {tilt:.4} deg (limit {:.4}) | told {told:.4} expected {expected:.4} | {}",
                3.0 * expected,
                r["circle"]["plane_source"]
            );
            // Three standard errors for one fit, and one and a half for the eight together.
            assert!(tilt <= 3.0 * expected, "h {height} seed {seed}: {tilt} against {expected}: {r}");
            assert!((0.7 * expected..=1.4 * expected).contains(&told), "h {height} seed {seed}: told {told} against {expected}");
            assert_eq!(warned(&r, "the normal is only pinned"), told > 0.1, "{r}");
            if height >= 2.0 {
                assert_eq!(r["circle"]["plane_source"], "cylinder", "h {height} seed {seed}: {r}");
            }
            squares += tilt * tilt;
        }
        let rms = (squares / SEEDS.len() as f64).sqrt();
        assert!(rms <= 1.5 * expected, "h {height}: RMS tilt {rms} against {expected}");
    }
    let r = fit(&mut session("wall-axis", &thin_wall(41, 0.8)), json!({"kind": "cylinder"}));
    assert!(r["cylinder"]["direction_std_error_deg"].as_f64().unwrap() > 0.1, "{r}");
    assert!(warned(&r, "the axis is only pinned"), "{r}");
    let fixed = json!({"kind": "cylinder", "axis": {"direction": [0, 0, 1], "fixed": true}});
    let r = fit(&mut session("wall-fixed", &thin_wall(41, 0.8)), fixed);
    assert!(r["cylinder"].get("direction_std_error_deg").is_none(), "{r}");
}

fn warned(r: &Value, what: &str) -> bool {
    r["warnings"].as_array().into_iter().flatten().any(|w| w.as_str().is_some_and(|w| w.contains(what)))
}

/// The end of a pin of radius 5, on the grid of [`face_around_hole`].
fn pin_end() -> Vec<P> {
    let mut rng = Rng(79);
    let mut points = Vec::new();
    for i in -30..=30 {
        for j in -30..=30 {
            let (x, y) = (f64::from(i) * 0.2 + (rng.uniform() - 0.5) * 0.05, f64::from(j) * 0.2 + (rng.uniform() - 0.5) * 0.05);
            if x.det_hypot(y) <= 5.0 {
                points.push([x + 3.0, y + 4.0, 1.0 + rng.gauss(0.005)]);
            }
        }
    }
    points
}

#[test]
fn a_circle_by_the_edge_says_which_way_it_errs_and_its_standard_error_holds_the_truth() {
    for (side, points, sense) in [("hole", face_around_hole([3.0, 4.0, 1.0]), "a hole reads larger"), ("pin", pin_end(), "a pin reads smaller")] {
        let r = fit(&mut session(&format!("edge-{side}"), &points), json!({"kind": "circle", "sampling": "edge", "side": side}));
        assert!(warned(&r, sense) && warned(&r, "how dense the points are"), "{r}");
        let off = r["circle"]["radius"].as_f64().unwrap() - 5.0;
        let told = r["radius_std_error_mm"].as_f64().unwrap();
        println!("EDGE | {side} | radius off {off:.5} | told {told:.5}");
        assert!(off.abs() <= told, "{side}: {off} is beyond the {told} told: {r}");
        assert!(if side == "hole" { off > 0.0 } else { off < 0.0 }, "{r}");
    }
    let wall = fit(&mut session("edge-wall", &thin_wall(41, 0.8)), json!({"kind": "circle"}));
    assert!(!warned(&wall, "how dense the points are"), "{wall}");
}

#[test]
fn the_end_of_a_pin_needs_hole_or_pin_to_be_said() {
    let mut s = session("pin-auto", &pin_end());
    for p in [json!({"kind": "circle", "sampling": "edge"}), json!({"kind": "circle", "sampling": "edge", "side": "auto"})] {
        let e = refused(&mut s, p);
        assert!(e.contains("Hole or Pin") && e.contains("evenly all around the hole"), "{e}");
    }
    let r = fit(&mut s, json!({"kind": "circle", "sampling": "edge", "side": "pin"}));
    assert!((r["circle"]["radius"].as_f64().unwrap() - 5.0).abs() < 0.2, "{r}");
    let hole = fit(&mut session("pin-auto-hole", &face_around_hole([3.0, 4.0, 1.0])), json!({"kind": "circle", "sampling": "edge"}));
    assert!((hole["circle"]["radius"].as_f64().unwrap() - 5.0).abs() < 0.2, "{hole}");
}

#[test]
fn a_direction_that_is_not_fixed_picks_the_face_it_points_at() {
    let mut rng = Rng(83);
    let mut points = plane([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [30.0, 30.0], 600, SIGMA, &mut rng);
    points.extend(plane([-25.0, 0.0, 20.0], [1.0, 0.0, 0.0], [30.0, 30.0], 900, SIGMA, &mut rng));
    let mut s = session("guess", &points);
    let free = fit(&mut s, json!({"kind": "plane"}));
    assert!(between(vec(&free["plane"]["normal"]), [1.0, 0.0, 0.0]) < 1.0, "the larger face without a guess: {free}");
    let r = fit(&mut s, json!({"kind": "plane", "axis": {"direction": [0.1, 0.0, 1.0]}}));
    assert!(between(vec(&r["plane"]["normal"]), [0.0, 0.0, 1.0]) < 0.05, "{r}");
    assert!((590..=600).contains(&r["points_used"].as_u64().unwrap()), "{r}");
    assert!(warned(&r, "percent of the points were left out"), "{r}");
}

#[test]
fn a_direction_guess_chooses_the_face_whose_hole_is_taken_by_its_edge() {
    let mut rng = Rng(89);
    let mut points = face_around_hole([0.0, 0.0, 0.0]);
    let face = points.len();
    points.extend(plane([30.0, 0.0, 20.0], [1.0, 0.0, 0.0], [30.0, 30.0], face + 2000, 0.005, &mut rng));
    let p = json!({"kind": "circle", "sampling": "edge", "side": "hole", "axis": {"direction": [0, 0.1, 1]}});
    let r = fit(&mut session("guess-edge", &points), p);
    assert!(between(vec(&r["circle"]["normal"]), [0.0, 0.0, 1.0]) < 0.05, "{r}");
    assert!((r["circle"]["radius"].as_f64().unwrap() - 5.0).abs() < 0.2, "{r}");
}

#[test]
fn many_points_left_out_are_warned_about_unless_a_ratio_asked_for_them() {
    let mut rng = Rng(97);
    let mut points = plane([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [40.0, 30.0], 700, SIGMA, &mut rng);
    points.extend(plane([0.0, 0.0, 2.0], [0.0, 0.0, 1.0], [40.0, 30.0], 300, SIGMA, &mut rng));
    let mut s = session("left-out", &points);
    let r = fit(&mut s, json!({"kind": "plane"}));
    assert!(warned(&r, "percent of the points were left out"), "{r}");
    let r = fit(&mut s, json!({"kind": "plane", "outliers": {"ratio": 0.3}}));
    assert!(!warned(&r, "percent of the points were left out"), "{r}");
}

#[test]
fn an_explicit_plane_places_the_center_on_it_and_a_direction_keeps_the_height() {
    let mut rng = Rng(103);
    let points = cylinder([3.0, 4.0, 50.0], [0.0, 0.0, 1.0], 5.0, 360.0, 0.8, 800, SIGMA, &mut rng);
    let mut s = session("height", &points);
    let named = fit(&mut s, json!({"kind": "circle", "plane": "XY"}));
    assert!(named["circle"]["center"][2].as_f64().unwrap().abs() < 1e-9, "{named}");
    let along = fit(&mut s, json!({"kind": "circle", "plane": {"normal": [0, 0, 1]}}));
    assert!(!warned(&named, "was not used"), "{named}");
    let both = fit(&mut s, json!({"kind": "circle", "plane": "XY", "axis": {"direction": [1, 0, 0]}}));
    assert!(warned(&both, "`axis` was not used"), "{both}");
    assert!((along["circle"]["center"][2].as_f64().unwrap() - 50.0).abs() < 0.1, "{along}");
}

#[test]
fn coloring_again_says_that_the_filters_on_the_distances_are_gone() {
    let mut rng = Rng(107);
    let mut s = session("refilter", &plane([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [40.0, 30.0], 500, SIGMA, &mut rng));
    let first = fit(&mut s, json!({"kind": "plane", "color": true}));
    assert!(first.get("filters_removed").is_none(), "{first}");
    let property = s.doc.point_clouds[0].color_property.clone().unwrap();
    s.execute("pointcloud.edit", &json!({"cloud": "scan", "filters": [{"property": property, "range": [-1, 0]}]})).unwrap();
    assert_eq!(s.doc.point_clouds[0].filters.len(), 1);
    // The box takes the shown points, so those the filter keeps.
    let r = fit(&mut s, json!({"kind": "plane", "color": true}));
    assert_eq!(r["filters_removed"], 1, "{r}");
    assert!(warned(&r, "filters on the distances"), "{r}");
    assert!(s.doc.point_clouds[0].filters.is_empty());
}

/// Makes a component, places it 100 mm along X turned 30 degrees about Z, and works in it.
fn in_a_moved_component(s: &mut Session) {
    s.execute("component.create", &json!({"name": "Part", "grounded": false})).unwrap();
    s.execute("component.activate", &json!({"component": "root"})).unwrap();
    let turn = json!({"occurrence": "Part:1", "space": "world", "translate": [100, 0, 0], "axis": [0, 0, 1], "angle": "30 deg"});
    s.execute("occurrence.move", &turn).unwrap();
    s.execute("component.activate", &json!({"component": "Part"})).unwrap();
    assert!(!solidcraft_doc::is_identity(&s.active_component_frame()));
}

#[test]
fn the_axis_circle_and_center_made_lie_where_the_fit_is_also_in_a_moved_component() {
    use solidcraft_doc::construct::ConstructGeom;
    let center = [12.0, -7.0, 5.0];
    for moved in [false, true] {
        for (kind, create) in [("cylinder", "axis"), ("circle", "point"), ("circle", "sketch"), ("plane", "plane")] {
            let mut rng = Rng(109);
            let height = if kind == "cylinder" { 20.0 } else { 0.0 };
            let points = if kind == "plane" {
                plane(center, AXIS, [40.0, 30.0], 800, 0.0, &mut rng)
            } else {
                cylinder(center, AXIS, 8.0, 360.0, height, 800, 0.0, &mut rng)
            };
            let mut s = session(&format!("made-{moved}-{create}"), &points);
            if moved {
                in_a_moved_component(&mut s);
            }
            let r = fit(&mut s, json!({"kind": kind, "create": create}));
            let name = r["created"]["name"].as_str().unwrap().to_string();
            let id = s.doc.features.iter().find(|f| f.name == name).unwrap().id;
            let state = s.world_state().unwrap();
            let made = state.construct.iter().find(|c| c.feature == id).map(|c| &c.geom);
            let what = format!("{create}, moved {moved}: {r}");
            match (create, made) {
                ("axis", Some(ConstructGeom::Axis { origin, dir })) => {
                    assert!(off_axis([origin.x, origin.y, origin.z], center, AXIS) < 1e-5, "{what}");
                    assert!(between([dir.x, dir.y, dir.z], AXIS) < 1e-4, "{what}");
                }
                ("plane", Some(ConstructGeom::Plane(p))) => {
                    let (x, y) = ([p.x.x, p.x.y, p.x.z], [p.y.x, p.y.y, p.y.z]);
                    assert!(dot(sub([p.origin.x, p.origin.y, p.origin.z], center), unit(AXIS)).abs() < 1e-5, "{what}");
                    assert!(between(cross(x, y), AXIS).min(between(cross(y, x), AXIS)) < 1e-4, "{what}");
                }
                ("point", Some(ConstructGeom::Point(p))) => assert!(len(sub([p.x, p.y, p.z], center)) < 1e-5, "{what}: {p:?}"),
                ("sketch", None) => {
                    let sketch = state.sketch(id).unwrap();
                    let o = sketch.plane.origin;
                    let normal =
                        cross([sketch.plane.x.x, sketch.plane.x.y, sketch.plane.x.z], [sketch.plane.y.x, sketch.plane.y.y, sketch.plane.y.z]);
                    assert!(len(sub([o.x, o.y, o.z], center)) < 1e-5, "{what}: {o:?}");
                    assert!(between(normal, AXIS) < 1e-4, "{what}");
                    let circle = sketch.sketch.curves.iter().find_map(|c| match c.kind {
                        solidcraft_sketch::CurveKind::Circle { c, .. } => Some(c),
                        _ => None,
                    });
                    let at = &sketch.sketch.points[circle.unwrap()].pos;
                    assert!(at.x.abs() < 1e-6 && at.y.abs() < 1e-6, "{what}");
                }
                _ => panic!("{what}: nothing made"),
            }
        }
    }
}

#[test]
fn a_direction_no_face_lies_near_fits_the_face_there_is_and_says_so() {
    for (test, sigma) in [("no-face-exact", 0.0), ("no-face-noisy", SIGMA)] {
        let points = plane([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [40.0, 30.0], 1200, sigma, &mut Rng(113));
        let r = fit(&mut session(test, &points), json!({"kind": "plane", "axis": {"direction": [1, 0, 0]}}));
        assert!(between(vec(&r["plane"]["normal"]), [0.0, 0.0, 1.0]) < 0.05, "{r}");
        assert!(warned(&r, "within 30 degrees"), "{r}");
        assert!(r["points_used"].as_u64().unwrap() > 1100, "{r}");
    }
    // A face near the direction is still taken, without the warning.
    let points = plane([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [40.0, 30.0], 1200, SIGMA, &mut Rng(127));
    let r = fit(&mut session("face-near", &points), json!({"kind": "plane", "axis": {"direction": [0.3, 0, 1]}}));
    assert!(!warned(&r, "within 30 degrees"), "{r}");
}

#[test]
fn a_hole_small_against_the_spacing_is_still_within_what_is_told() {
    for radius in [0.5, 1.0] {
        let points = face_around([3.0, 4.0, 1.0], radius);
        let r = fit(&mut session(&format!("small-{radius}"), &points), json!({"kind": "circle", "sampling": "edge", "side": "hole"}));
        let off = r["circle"]["radius"].as_f64().unwrap() - radius;
        let told = r["radius_std_error_mm"].as_f64().unwrap();
        println!("SMALL | radius {radius} | off {off:.5} | told {told:.5}");
        assert!(warned(&r, "how dense the points are") && warned(&r, "a hole reads larger"), "{r}");
        // 25 points per mm2 on 16 sectors: a gap of 1 / (25 x 2 pi r / 16), r the radius found,
        // is 0.16 mm at 0.6 mm and 0.1 mm at 1 mm, told twice over.
        assert!(off.abs() <= told && told < 0.5, "{off} against the {told} told: {r}");
    }
}

/// A face 16 mm square about a hole (`pin` false), or the end of a pin, of `radius`, about 25
/// points per mm2 in one of four layouts: a 0.2 mm grid, points at random, scan lines 0.4 mm apart
/// with points 0.1 mm along them, two such passes crossed (twice as dense), or lines ten times as
/// far apart as their points (0.5 and 0.05 mm, 40 points per mm2).
fn layout(kind: &str, radius: f64, pin: bool, seed: u64) -> Vec<P> {
    let mut rng = Rng(seed);
    let half = if pin { radius } else { 8.0 };
    let phase = (rng.uniform(), rng.uniform());
    let mut flat = Vec::new();
    match kind {
        "grid" | "random" => {
            let n = (2.0 * half / 0.2) as usize + 1;
            for i in 0..n {
                for j in 0..n {
                    flat.push(if kind == "grid" {
                        [-half + (i as f64 + phase.0) * 0.2, -half + (j as f64 + phase.1) * 0.2]
                    } else {
                        [(rng.uniform() - 0.5) * 2.0 * half, (rng.uniform() - 0.5) * 2.0 * half]
                    });
                }
            }
        }
        _ => {
            let (along, apart) = if kind == "wide" { (0.05, 0.5) } else { (0.1, 0.4) };
            for pass in 0..if kind == "crossed" { 2 } else { 1 } {
                for i in 0..(2.0 * half / along) as usize + 1 {
                    for j in 0..(2.0 * half / apart) as usize + 1 {
                        let p = [-half + (i as f64 + phase.0) * along, -half + (j as f64 + phase.1) * apart + rng.gauss(0.002)];
                        flat.push(if pass == 0 { p } else { [p[1], p[0]] });
                    }
                }
            }
        }
    }
    flat.into_iter()
        .filter(|p| {
            let r = p[0].det_hypot(p[1]);
            if pin { r <= radius } else { r >= radius }
        })
        .map(|p| add([3.0, 4.0, 1.0], [p[0], p[1], rng.gauss(0.003)]))
        .collect()
}

#[test]
fn the_error_told_of_a_circle_by_the_edge_holds_the_truth_however_the_face_was_scanned() {
    for kind in ["grid", "random", "lines", "crossed", "wide"] {
        for (radius, pin) in [(2.0, false), (5.0, false), (5.0, true)] {
            for seed in [131, 137, 139] {
                let side = if pin { "pin" } else { "hole" };
                let points = layout(kind, radius, pin, seed);
                let mut s = session(&format!("layout-{kind}-{radius}-{side}-{seed}"), &points);
                let r = fit(&mut s, json!({"kind": "circle", "sampling": "edge", "side": side}));
                let off = r["circle"]["radius"].as_f64().unwrap() - radius;
                let told = r["radius_std_error_mm"].as_f64().unwrap();
                println!("LAYOUT | {kind} | {side} {radius} seed {seed} | off {off:.5} | told {told:.5}");
                // Within what is told, which stays under 0.7 mm at these densities.
                assert!(off.abs() <= told && told < 0.7, "{kind} {side} {radius} {seed}: {off} against {told}: {r}");
                let center = sub(vec(&r["circle"]["center"]), [3.0, 4.0, 1.0]);
                let told = r["center_std_error_mm"].as_f64().unwrap();
                assert!(center[0].det_hypot(center[1]) <= told, "{kind} {side} {radius} {seed}: center {center:?} against {told}: {r}");
            }
        }
    }
}

#[test]
fn the_error_of_an_edge_circle_holds_on_a_narrow_face_and_on_one_scanned_unevenly() {
    for (kind, seed) in [("grid", 151), ("random", 157), ("lines", 163)] {
        // A face 1 mm wide: the density is taken over the face there is, not beyond it.
        let narrow: Vec<P> = layout(kind, 5.0, false, seed).into_iter().filter(|p| (p[0] - 3.0).det_hypot(p[1] - 4.0) <= 6.0).collect();
        let mut s = session(&format!("narrow-{kind}"), &narrow);
        let r = fit(&mut s, json!({"kind": "circle", "sampling": "edge", "side": "hole"}));
        let off = r["circle"]["radius"].as_f64().unwrap() - 5.0;
        let told = r["radius_std_error_mm"].as_f64().unwrap();
        println!("NARROW | {kind} | off {off:.5} | told {told:.5}");
        assert!(off.abs() <= told && told < 0.6, "{kind}: {off} against {told}: {r}");
    }
    // One half of the face with a quarter of the points of the other.
    let mut rng = Rng(167);
    let uneven: Vec<P> = layout("random", 5.0, false, 173).into_iter().filter(|p| p[0] < 3.0 || rng.uniform() < 0.25).collect();
    let r = fit(&mut session("uneven", &uneven), json!({"kind": "circle", "sampling": "edge", "side": "hole"}));
    let off = r["circle"]["radius"].as_f64().unwrap() - 5.0;
    let told = r["radius_std_error_mm"].as_f64().unwrap();
    println!("UNEVEN | off {off:.5} | told {told:.5}");
    assert!(off.abs() <= told && told < 1.5, "{off} against {told}: {r}");
}

/// A flat ring from `inner` to `outer`, 25 points per mm2.
fn ring(inner: f64, outer: f64) -> Vec<P> {
    face_around([3.0, 4.0, 1.0], inner).into_iter().filter(|p| (p[0] - 3.0).det_hypot(p[1] - 4.0) <= outer).collect()
}

#[test]
fn a_flat_ring_fitted_as_a_wall_is_warned_about_and_marked_unstable() {
    let mut refusals = 0;
    for (outer, radius) in [(7.0, 6.0), (6.0, 5.5)] {
        let mut s = session(&format!("ring-{outer}"), &ring(5.0, outer));
        let marked = |r: &Value| {
            assert!((r["circle"]["radius"].as_f64().unwrap() - radius).abs() < 0.2, "{r}");
            assert!(warned(r, "may be a flat face") && warned(r, "Edge"), "{r}");
            assert_eq!(r["unstable"], true, "{r}");
        };
        for p in [json!({"kind": "circle", "plane": "XY"}), json!({"kind": "circle", "axis": {"direction": [0, 0, 1], "fixed": true}})] {
            marked(&fit(&mut s, p));
        }
        // With no plane or axis the face may be seen edge-on: refused, never a radius unwarned.
        match s.execute("pointcloud.fit_feature", &json!({"kind": "circle", "box": ALL})) {
            Ok(r) => marked(&r),
            Err(e) => {
                let e = e.to_string();
                assert!(e.contains("too straight") && e.contains("flat face") && e.contains("Edge"), "{e}");
                refusals += 1;
            }
        }
    }
    assert!(refusals > 0, "no face was seen edge-on: the message is not proved");
}

/// `n` points at random on a flat ring from `inner` to `outer`, with 0.005 mm of noise.
fn annulus(inner: f64, outer: f64, n: usize, seed: u64) -> Vec<P> {
    let mut rng = Rng(seed);
    (0..n)
        .map(|_| {
            let r = (inner * inner + rng.uniform() * (outer * outer - inner * inner)).sqrt();
            let a = rng.uniform() * std::f64::consts::TAU;
            add([3.0, 4.0, 1.0], [r * a.det_cos(), r * a.det_sin(), rng.gauss(0.005)])
        })
        .collect()
}

#[test]
fn a_narrow_face_ring_about_a_large_hole_is_not_taken_for_its_wall() {
    // RMS 0.37 mm, under 2% of its radius of 20.66 mm, with no spread along the axis.
    let mut s = session("narrow-ring", &annulus(20.0, 21.3, 4000, 179));
    for p in [json!({"kind": "circle", "plane": "XY"}), json!({"kind": "circle", "axis": {"direction": [0, 0, 1], "fixed": true}})] {
        let r = fit(&mut s, p);
        assert!(warned(&r, "may be a flat face") && warned(&r, "Edge"), "{r}");
        assert_eq!(r["unstable"], true, "{r}");
    }
}

#[test]
fn a_cylinder_of_a_fixed_axis_on_a_flat_ring_is_warned_about() {
    let mut s = session("ring-cylinder", &ring(5.0, 7.0));
    let r = fit(&mut s, json!({"kind": "cylinder", "axis": {"direction": [0, 0, 1], "fixed": true}}));
    assert!(warned(&r, "may be a flat face") && warned(&r, "Edge"), "{r}");
    assert_eq!(r["unstable"], true, "{r}");
    // A short, noisy wall of a hole is no face.
    let points = cylinder([3.0, 4.0, 1.0], [0.0, 0.0, 1.0], 5.0, 360.0, 0.8, 800, 0.05, &mut Rng(181));
    let r = fit(&mut session("wall-cylinder", &points), json!({"kind": "cylinder", "axis": {"direction": [0, 0, 1], "fixed": true}}));
    assert!(!warned(&r, "may be a flat face"), "{r}");
}

#[test]
fn a_tilted_face_ring_is_not_taken_for_a_wall() {
    // Tilted 1 degree about Y through its centre: it spreads 0.25 mm along the axis given.
    let (sin, cos) = (1f64.to_radians().det_sin(), 1f64.to_radians().det_cos());
    let tilted: Vec<P> = annulus(20.0, 21.0, 4000, 191)
        .into_iter()
        .map(|[x, y, z]| [3.0 + (x - 3.0) * cos + (z - 1.0) * sin, y, 1.0 - (x - 3.0) * sin + (z - 1.0) * cos])
        .collect();
    let mut s = session("tilted-ring", &tilted);
    for p in [json!({"kind": "circle", "plane": "XY"}), json!({"kind": "circle", "axis": {"direction": [0, 0, 1], "fixed": true}})] {
        let r = fit(&mut s, p);
        assert!(warned(&r, "may be a flat face") && warned(&r, "Edge"), "{r}");
        assert_eq!(r["unstable"], true, "{r}");
    }
}

#[test]
fn a_small_noisy_hole_in_a_thin_plate_is_not_taken_for_a_face() {
    // Holes of radius 1 and 2 through a 1 mm plate, with noise under a tenth of the small radius,
    // above which no circle is given at all.
    for (radius, sigma) in [(1.0, 0.08), (2.0, 0.1)] {
        let points = cylinder([3.0, 4.0, 1.0], [0.0, 0.0, 1.0], radius, 360.0, 1.0, 800, sigma, &mut Rng(197));
        let mut s = session(&format!("thin-{radius}"), &points);
        for kind in ["circle", "cylinder"] {
            let r = fit(&mut s, json!({"kind": kind, "axis": {"direction": [0, 0, 1], "fixed": true}}));
            assert!(!warned(&r, "may be a flat face") && r["unstable"] != true, "{r}");
        }
    }
}

#[test]
fn a_wall_selected_with_more_than_the_wall_is_asked_about() {
    let center = [3.0, 4.0, 1.0];
    // A wall 5 mm deep, sparsely scanned, with 1 mm of the face about its top.
    let mut with_face = cylinder([3.0, 4.0, -1.5], [0.0, 0.0, 1.0], 5.0, 360.0, 5.0, 880, 0.1, &mut Rng(199));
    with_face.extend(annulus(5.0, 6.0, 720, 211));
    // Only the 1 mm chamfer at 45 degrees.
    let chamfer: Vec<P> =
        annulus(5.0, 6.0, 800, 223).into_iter().map(|[x, y, z]| [x, y, z + (x - center[0]).det_hypot(y - center[1]) - 6.0]).collect();
    let clean = thin_wall(41, 0.8);
    for (test, points, asked) in [("with-face", with_face, true), ("chamfer", chamfer, true), ("clean", clean, false)] {
        let mut s = session(test, &points);
        for kind in ["circle", "cylinder"] {
            let r = fit(&mut s, json!({"kind": kind, "axis": {"direction": [0, 0, 1], "fixed": true}}));
            assert_eq!(warned(&r, "check that only the wall is selected"), asked, "{test} {kind}: {r}");
            assert!(!warned(&r, "may be a flat face") && r["unstable"] != true, "{test} {kind}: {r}");
        }
    }
}

#[test]
fn a_noisy_wall_and_a_small_one_are_not_taken_for_a_face() {
    for (radius, sigma, height) in [(5.0, 0.05, 0.8), (1.0, 0.03, 0.8), (0.5, 0.02, 0.8), (20.0, 0.1, 1.0), (50.0, 0.2, 2.0)] {
        let points = cylinder([3.0, 4.0, 1.0], [0.0, 0.0, 1.0], radius, 360.0, height, 800, sigma, &mut Rng(149));
        let r = fit(&mut session(&format!("wall-{radius}"), &points), json!({"kind": "circle", "axis": {"direction": [0, 0, 1]}}));
        assert!(!warned(&r, "may be a flat face"), "{r}");
    }
}

#[test]
fn normals_along_the_axis_say_a_narrow_ring_is_a_face() {
    // 0.15 mm wide: an RMS of 0.043 mm, under what the spread alone tells.
    let points = ring(5.0, 5.15);
    let mut text = format!("ply\nformat ascii 1.0\nelement vertex {}\n", points.len());
    for p in ["x", "y", "z", "nx", "ny", "nz"] {
        text += &format!("property double {p}\n");
    }
    text += "end_header\n";
    for [x, y, z] in &points {
        text += &format!("{x:.9} {y:.9} {z:.9} 0 0 1\n");
    }
    let path = dir("ring-normals").join("scan.ply");
    std::fs::write(&path, text).unwrap();
    let mut s = Session::default();
    s.execute("pointcloud.insert", &json!({"path": path, "units": "mm", "center": false, "name": "scan"})).unwrap();
    let r = fit(&mut s, json!({"kind": "circle", "plane": "XY"}));
    assert!(warned(&r, "normals run along the axis"), "{r}");
    assert_eq!(r["unstable"], true, "{r}");
}

#[test]
fn a_fitted_direction_without_an_error_to_tell_is_warned_about() {
    let mut out = crate::schema::point_cloud::PointCloudFitFeatureResult::default();
    super::direction_warning(&mut out, "axis", false, None);
    assert!(out.warnings.is_empty(), "a direction given has no error to tell");
    super::direction_warning(&mut out, "axis", true, None);
    assert_eq!(out.warnings, ["how well the axis is pinned could not be worked out"]);
}

/// The standard error (degrees) of the axis of a wall of radius 5 that covers `arc` degrees,
/// `height` deep, with `n` points: each tilt is sigma sqrt(12 / n) / h over the root of the mean of
/// cos^2 or sin^2 across the arc.
fn expected_arc_tilt(height: f64, arc: f64, n: f64) -> f64 {
    let a = arc.to_radians();
    let (cos2, sin2) = (0.5 + a.det_sin() / (2.0 * a), 0.5 - a.det_sin() / (2.0 * a));
    (SIGMA * (12.0 / n * (1.0 / cos2 + 1.0 / sin2)).sqrt() / height).to_degrees()
}

#[test]
fn the_normal_of_part_of_a_wall_among_strays_comes_from_its_cylinder() {
    const SEEDS: [u64; 8] = [41, 101, 211, 307, 401, 503, 601, 701];
    for arc in [60.0, 90.0] {
        for height in [3.0, 5.0] {
            let expected = expected_arc_tilt(height, arc, 800.0);
            let mut squares = 0.0;
            for seed in SEEDS {
                let mut rng = Rng(seed);
                let mut points = cylinder([3.0, 4.0, 1.0], [0.0, 0.0, 1.0], 5.0, arc, height, 800, SIGMA, &mut rng);
                strays(&mut points, &mut rng);
                let r = fit(&mut session(&format!("arc-{arc}-{height}-{seed}"), &points), json!({"kind": "circle"}));
                let tilt = between(vec(&r["circle"]["normal"]), [0.0, 0.0, 1.0]);
                let told = r["circle"]["normal_std_error_deg"].as_f64().unwrap();
                println!(
                    "ARC | arc {arc} h {height} seed {seed} | tilt {tilt:.4} deg (limit {:.4}) | told {told:.4} expected {expected:.4} | {}",
                    3.0 * expected,
                    r["circle"]["plane_source"]
                );
                assert_eq!(r["circle"]["plane_source"], "cylinder", "arc {arc} h {height} seed {seed}: {r}");
                assert!(tilt <= 3.0 * expected, "arc {arc} h {height} seed {seed}: {tilt} against {expected}: {r}");
                assert!((0.7 * expected..=1.4 * expected).contains(&told), "arc {arc} h {height} seed {seed}: told {told} against {expected}");
                squares += tilt * tilt;
            }
            let rms = (squares / SEEDS.len() as f64).sqrt();
            assert!(rms <= 1.5 * expected, "arc {arc} h {height}: RMS tilt {rms} against {expected}");
        }
    }
}
