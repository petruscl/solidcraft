//! The loose pieces of scans: points linked to one another by steps of at most a gap in mm
//! (`pointcloud.components`). Nothing is deleted; a piece, all but the largest or the small ones
//! become the point selection.

use cad_geom::det::DetMath;
use std::collections::HashMap;

use serde_json::Value;
use solidcraft_doc::point_cloud::PointCloud;

use super::cloud_normals::{Grid, step};
use super::select_points::{self, Op};
use crate::params::{bad, bool_};
use crate::schema::point_cloud::{PointCloudComponentsResult, PointCloudPiece};
use crate::{EngineError, Result, Session};

const CMD: &str = "pointcloud.components";
/// The most pieces the reply lists, the largest first: it has to fit a plugin's JSON limit.
const MOST_LISTED: usize = 200;
/// Points per cloud the spacing is measured on.
const SAMPLES: usize = 500;
/// The gap suggested, in point spacings.
const SPACINGS: f64 = 3.0;

type P = [f64; 3];

/// The median distance from a point to its nearest neighbour, over a sample of `points`.
pub(super) fn spacing(points: &[P]) -> Option<f64> {
    if points.len() < 2 {
        return None;
    }
    let grid = Grid::new(points);
    let every = (points.len() / SAMPLES).max(1);
    let mut near = Vec::new();
    let mut found: Vec<f64> = (0..points.len())
        .step_by(every)
        .filter_map(|i| {
            grid.nearest(i, 1, f64::INFINITY, &mut near);
            near.first().map(|(d, _)| d.sqrt()).filter(|d| *d > 0.0)
        })
        .collect();
    found.sort_by(f64::total_cmp);
    found.get(found.len() / 2).copied()
}

fn root(parent: &mut [u32], mut i: u32) -> u32 {
    while let Some(&up) = parent.get(i as usize) {
        if up == i {
            break;
        }
        let over = parent.get(up as usize).copied().unwrap_or(up);
        if let Some(p) = parent.get_mut(i as usize) {
            *p = over;
        }
        i = over;
    }
    i
}

fn join(parent: &mut [u32], a: u32, b: u32) {
    let (a, b) = (root(parent, a), root(parent, b));
    if let Some(p) = parent.get_mut(a.max(b) as usize) {
        *p = a.min(b);
    }
}

/// Points of a cell near one another, and groups of those chunks: boxes to pass over.
const CHUNK: usize = 32;
/// Comparisons between two looks at Cancel.
const WORK: usize = 1 << 20;

#[derive(Clone, Copy)]
struct Bounds {
    low: P,
    high: P,
}

impl Bounds {
    const EMPTY: Bounds = Bounds { low: [f64::INFINITY; 3], high: [f64::NEG_INFINITY; 3] };

    fn add(&mut self, p: P) {
        self.low = std::array::from_fn(|k| self.low[k].min(p[k]));
        self.high = std::array::from_fn(|k| self.high[k].max(p[k]));
    }

    /// The squared distance between two boxes.
    fn apart(&self, o: &Bounds) -> f64 {
        (0..3).map(|k| (self.low[k] - o.high[k]).max(o.low[k] - self.high[k]).max(0.0).det_powi(2)).sum()
    }
}

struct Cell {
    from: usize,
    to: usize,
    all: Bounds,
    /// The first of its chunks and of its groups.
    chunk: usize,
    group: usize,
}

/// The points in the order of their cells, and within a cell along a curve that keeps neighbours
/// together, with the box of each chunk and of each group of chunks.
struct Sorted<'a> {
    points: &'a [P],
    order: Vec<u32>,
    chunks: Vec<Bounds>,
    groups: Vec<Bounds>,
}

impl Sorted<'_> {
    fn point(&self, at: usize) -> P {
        self.order.get(at).and_then(|&i| self.points.get(i as usize)).copied().unwrap_or_default()
    }

    /// Whether a point of the cell `a` lies within `limit` (squared) of one of the cell `b` of
    /// `other`. `work` counts the comparisons, and Cancel is looked at as they add up.
    fn near(&self, a: &Cell, other: &Sorted, b: &Cell, limit: f64, work: &mut usize) -> Result<bool> {
        let of = |c: &Cell| (c.to - c.from).div_ceil(CHUNK);
        let box_of = |list: &[Bounds], i: usize| list.get(i).copied().unwrap_or(Bounds::EMPTY);
        let mut looked = *work / WORK;
        let mut spend = |work: &mut usize, n: usize| -> Result<()> {
            *work += n;
            if *work / WORK != looked {
                looked = *work / WORK;
                if solidcraft_doc::progress::cancelled() {
                    return Err(EngineError::Other(format!("{CMD}: canceled, nothing was changed")));
                }
            }
            Ok(())
        };
        for ga in 0..of(a).div_ceil(CHUNK) {
            let group_a = box_of(&self.groups, a.group + ga);
            for gb in 0..of(b).div_ceil(CHUNK) {
                spend(work, 1)?;
                if group_a.apart(&box_of(&other.groups, b.group + gb)) > limit {
                    continue;
                }
                for ca in ga * CHUNK..((ga + 1) * CHUNK).min(of(a)) {
                    let chunk_a = box_of(&self.chunks, a.chunk + ca);
                    for cb in gb * CHUNK..((gb + 1) * CHUNK).min(of(b)) {
                        spend(work, 1)?;
                        let chunk_b = box_of(&other.chunks, b.chunk + cb);
                        if chunk_a.apart(&chunk_b) > limit {
                            continue;
                        }
                        let theirs = b.from + cb * CHUNK..(b.from + (cb + 1) * CHUNK).min(b.to);
                        for i in a.from + ca * CHUNK..(a.from + (ca + 1) * CHUNK).min(a.to) {
                            let p = self.point(i);
                            // Far from the other chunk's box, a point is far from all its points.
                            if chunk_b.apart(&Bounds { low: p, high: p }) > limit {
                                continue;
                            }
                            spend(work, theirs.len())?;
                            if theirs.clone().any(|j| {
                                let q = other.point(j);
                                (0..3).map(|k| (p[k] - q[k]).det_powi(2)).sum::<f64>() <= limit
                            }) {
                                return Ok(true);
                            }
                        }
                    }
                }
            }
        }
        Ok(false)
    }
}

/// The place of `p`, within a cell from `low` of side `size`, along a curve through it.
fn along(p: P, low: P, size: f64) -> u32 {
    let q: [u32; 3] = std::array::from_fn(|k| (((p[k] - low[k]) / size * 1023.0).max(0.0) as u32).min(1023));
    (0..10).fold(0, |m, bit| (0..3).fold(m, |m, k| m | ((q[k] >> bit) & 1) << (bit * 3 + k as u32)))
}

/// The points sorted into cells of side `size`, and the cells.
fn sorted(points: &[P], size: f64) -> (Sorted<'_>, HashMap<[i64; 3], Cell>) {
    let key = |p: &P| -> [i64; 3] { std::array::from_fn(|k| (p[k] / size).floor() as i64) };
    let mut keyed: Vec<([i64; 3], u32, u32)> = points
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let k = key(p);
            (k, along(*p, k.map(|v| v as f64 * size), size), i as u32)
        })
        .collect();
    keyed.sort_unstable();
    let mut sorted = Sorted { points, order: keyed.iter().map(|k| k.2).collect(), chunks: Vec::new(), groups: Vec::new() };
    let mut cells = HashMap::new();
    let mut from = 0;
    for run in keyed.chunk_by(|a, b| a.0 == b.0) {
        let Some(&(k, ..)) = run.first() else { continue };
        let mut cell = Cell { from, to: from + run.len(), all: Bounds::EMPTY, chunk: sorted.chunks.len(), group: sorted.groups.len() };
        from = cell.to;
        for part in run.chunks(CHUNK) {
            let mut bounds = Bounds::EMPTY;
            for (.., i) in part {
                if let Some(p) = points.get(*i as usize) {
                    bounds.add(*p);
                    cell.all.add(*p);
                }
            }
            sorted.chunks.push(bounds);
        }
        for part in sorted.chunks.get(cell.chunk..).unwrap_or_default().chunks(CHUNK) {
            let mut bounds = Bounds::EMPTY;
            for b in part {
                bounds.add(b.low);
                bounds.add(b.high);
            }
            sorted.groups.push(bounds);
        }
        cells.insert(k, cell);
    }
    (sorted, cells)
}

/// The piece of each point: the same number for points linked by steps of at most `gap`, numbered
/// from 0 with the largest first; and each piece's size.
pub(super) fn pieces(points: &[P], gap: f64) -> Result<(Vec<u32>, Vec<usize>)> {
    // Any two points of a cell this size are within the gap of each other, so a cell is one piece.
    let (sorted, cells) = sorted(points, gap / 3f64.sqrt() * 0.999_999);
    let mut parent: Vec<u32> = (0..points.len() as u32).collect();
    let first = |c: &Cell| sorted.order.get(c.from).copied().unwrap_or(0);
    for cell in cells.values() {
        for &i in sorted.order.get(cell.from..cell.to).unwrap_or_default() {
            join(&mut parent, first(cell), i);
        }
    }
    // The cells within two of a cell that come after it: each pair is looked at once.
    let around: Vec<[i64; 3]> = (-2..=2)
        .flat_map(|x| (-2..=2).flat_map(move |y| (-2..=2).map(move |z| [x, y, z])))
        .filter(|o| *o > [0, 0, 0])
        .collect();
    let limit = gap * gap;
    let mut keys: Vec<&[i64; 3]> = cells.keys().collect();
    keys.sort_unstable();
    let mut work = 0;
    for (done, k) in keys.iter().enumerate() {
        step(CMD, "Finding pieces", done, keys.len())?;
        let Some(cell) = cells.get(*k) else { continue };
        let mine = first(cell);
        for o in &around {
            let Some(other) = cells.get(&[k[0] + o[0], k[1] + o[1], k[2] + o[2]]) else { continue };
            let theirs = first(other);
            if root(&mut parent, mine) == root(&mut parent, theirs) || cell.all.apart(&other.all) > limit {
                continue;
            }
            if sorted.near(cell, &sorted, other, limit, &mut work)? {
                join(&mut parent, mine, theirs);
            }
        }
    }
    let roots: Vec<u32> = (0..points.len() as u32).map(|i| root(&mut parent, i)).collect();
    let mut sizes: HashMap<u32, usize> = HashMap::new();
    for r in &roots {
        *sizes.entry(*r).or_default() += 1;
    }
    let mut ranked: Vec<(u32, usize)> = sizes.into_iter().collect();
    ranked.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
    let number: HashMap<u32, u32> = ranked.iter().enumerate().map(|(n, (r, _))| (*r, n as u32)).collect();
    let piece = roots.iter().map(|r| number.get(r).copied().unwrap_or(0)).collect();
    Ok((piece, ranked.into_iter().map(|(_, n)| n).collect()))
}

enum Take {
    Nothing,
    /// One piece after another, each with what it does to the selection.
    Seeds(Vec<(Seed, Op)>),
    ExceptLargest,
    SmallerThan(usize),
}

enum Seed {
    Point(Value, usize),
    Near(P),
}

/// The most seeds of one call.
const MOST_SEEDS: usize = 1_000;

/// One cloud's points in pieces: the points its filters keep, by their numbers in the cloud.
struct Split<'a> {
    cloud: &'a PointCloud,
    index: Vec<usize>,
    piece: Vec<u32>,
    sizes: Vec<usize>,
}

fn op_of(v: &Value, default: Op) -> Result<Op> {
    match v.as_str() {
        None if v.is_null() => Ok(default),
        Some("replace") => Ok(Op::Replace),
        Some("add") => Ok(Op::Add),
        Some("subtract") => Ok(Op::Subtract),
        _ => Err(bad(CMD, "`op` must be replace, add or subtract")),
    }
}

fn seed_of(v: &Value) -> Result<Seed> {
    let near = if v.is_array() { v } else { &v["at"] };
    if let Ok(at) = serde_json::from_value::<P>(near.clone()) {
        return Ok(Seed::Near(at));
    }
    let cloud = v.get("cloud").filter(|c| c.is_string() || c.is_u64()).cloned();
    match (cloud, v["point_index"].as_u64().and_then(|n| usize::try_from(n).ok())) {
        (Some(c), Some(k)) => Ok(Seed::Point(c, k)),
        _ => Err(bad(CMD, "a seed must be {cloud, point_index} or [x, y, z]")),
    }
}

/// What to take, and whether a seed that is not there is an error.
fn take_of(p: &Value) -> Result<(Take, bool)> {
    let given = |k: &str| p.get(k).filter(|v| !v.is_null());
    let except = bool_(p, "except_largest").unwrap_or(false);
    let smaller = match given("smaller_than") {
        None => None,
        Some(v) => Some(v.as_u64().and_then(|n| usize::try_from(n).ok()).ok_or_else(|| bad(CMD, "`smaller_than` must be a whole number of points"))?),
    };
    let op = op_of(&p["op"], Op::Replace)?;
    let seed = given("seed").map(seed_of).transpose()?;
    let seeds = given("seeds")
        .map(|v| {
            let list = v.as_array().filter(|l| l.len() <= MOST_SEEDS).ok_or_else(|| bad(CMD, format!("`seeds` must be a list of up to {MOST_SEEDS}")))?;
            list.iter().map(|v| Ok((seed_of(v)?, op_of(&v["op"], Op::Add)?))).collect::<Result<Vec<_>>>()
        })
        .transpose()?;
    match (seed, seeds, except, smaller) {
        (None, None, false, None) => Ok((Take::Nothing, false)),
        (Some(s), None, false, None) => Ok((Take::Seeds(vec![(s, op)]), true)),
        (None, Some(s), false, None) => Ok((Take::Seeds(s), false)),
        (None, None, true, None) => Ok((Take::ExceptLargest, false)),
        (None, None, false, Some(n)) => Ok((Take::SmallerThan(n), false)),
        _ => Err(bad(CMD, "give one of `seed`, `seeds`, `except_largest` and `smaller_than`")),
    }
}

pub(super) fn components(s: &mut Session, p: &Value) -> Result<Value> {
    let (take, required) = take_of(p)?;
    let op = op_of(&p["op"], Op::Replace)?;
    let targets = super::targets(s, p, CMD)?;
    // The seeds' clouds, by id or name as every command takes them. A cloud of a list that is gone
    // is passed over.
    let mut seeded = Vec::new();
    if let Take::Seeds(seeds) = &take {
        for (seed, _) in seeds {
            seeded.push(match seed {
                Seed::Point(cloud, _) => match super::find(s, &serde_json::json!({ "cloud": cloud }), CMD) {
                    Ok(at) => s.doc.point_clouds.get(at).map(|c| c.id),
                    Err(error) if required => return Err(error),
                    Err(_) => None,
                },
                Seed::Near(_) => None,
            });
        }
    }
    let front = super::front_view(s, p, CMD)?;
    let doc = s.doc.clone();
    let clouds: Vec<&PointCloud> = targets.iter().filter_map(|&i| doc.point_clouds.get(i)).collect();
    let shown: Vec<&PointCloud> = doc.point_clouds.iter().filter(|c| c.visible).collect();
    let front = front.map(|view| select_points::front_masks(&view, &shown));
    let mut worlds: Vec<(Vec<usize>, Vec<P>)> = Vec::new();
    for c in &clouds {
        let filter = c.point_filter();
        let mut index = Vec::new();
        let mut points = Vec::new();
        for k in 0..c.len() {
            if let Some(w) = c.world_point(k).filter(|w| filter.keeps(k, *w)) {
                index.push(k);
                points.push([w.x, w.y, w.z]);
            }
        }
        worlds.push((index, points));
    }
    let mut spacings: Vec<f64> = worlds.iter().filter_map(|(_, p)| spacing(p)).collect();
    spacings.sort_by(f64::total_cmp);
    let suggested = spacings.last().map_or(1.0, |v| v * SPACINGS);
    let gap = match p.get("gap") {
        None | Some(Value::Null) => suggested,
        Some(v) => v.as_f64().filter(|g| g.is_finite() && (1e-4..=1e6).contains(g)).ok_or_else(|| bad(CMD, "`gap` must be from 0.0001 to 1000000 mm"))?,
    };
    let mut splits = Vec::new();
    let mut listed = Vec::new();
    for (&cloud, (index, points)) in clouds.iter().zip(worlds) {
        let (piece, sizes) = pieces(&points, gap)?;
        let mut low = vec![[f64::INFINITY; 3]; sizes.len()];
        let mut high = vec![[f64::NEG_INFINITY; 3]; sizes.len()];
        for (at, n) in points.iter().zip(&piece) {
            let n = *n as usize;
            if let (Some(low), Some(high)) = (low.get_mut(n), high.get_mut(n)) {
                for k in 0..3 {
                    low[k] = low[k].min(at[k]);
                    high[k] = high[k].max(at[k]);
                }
            }
        }
        listed.extend(sizes.iter().zip(low.iter().zip(&high)).map(|(n, (l, h))| PointCloudPiece { cloud: cloud.id, points: *n, bounds: [*l, *h] }));
        splits.push((Split { cloud, index, piece, sizes }, points));
    }
    let total = listed.len();
    listed.sort_by_key(|a| std::cmp::Reverse(a.points));
    listed.truncate(MOST_LISTED);
    // The changes to the selection, in order: what each takes, by cloud and piece.
    let mut changes: Vec<(Op, Vec<(&PointCloud, Vec<bool>)>)> = Vec::new();
    // The points of each cloud whose piece `taken` takes, and that show.
    let marks = |taken: &dyn Fn(usize, u32) -> bool| -> Vec<(&PointCloud, Vec<bool>)> {
        splits
            .iter()
            .enumerate()
            .map(|(at, (split, _))| {
                let shows = front.as_ref().and_then(|f| f.get(&split.cloud.id));
                let mut marked = vec![false; split.cloud.len()];
                for (&k, &n) in split.index.iter().zip(&split.piece) {
                    if taken(at, n)
                        && shows.is_none_or(|f| f.get(k).copied().unwrap_or(false))
                        && let Some(m) = marked.get_mut(k)
                    {
                        *m = true;
                    }
                }
                (split.cloud, marked)
            })
            .collect()
    };
    match &take {
        Take::Nothing => {}
        // Piece 0 is the largest.
        Take::ExceptLargest => changes.push((op, marks(&|_, n| n != 0))),
        Take::SmallerThan(most) => {
            changes.push((op, marks(&|at, n| splits.get(at).and_then(|(split, _)| split.sizes.get(n as usize)).is_some_and(|size| size < most))));
        }
        Take::Seeds(seeds) => {
            // Runs of one operation are one change: the pieces of all its seeds.
            let mut run: Option<(Op, Vec<(usize, u32)>)> = None;
            for (i, (seed, op)) in seeds.iter().enumerate() {
                if solidcraft_doc::progress::cancelled() {
                    return Err(EngineError::Other(format!("{CMD}: canceled, nothing was changed")));
                }
                // The piece the seed is in: its cloud's place in `splits` and its number.
                let found = match seed {
                    Seed::Point(_, k) => splits.iter().enumerate().find_map(|(at, (split, _))| {
                        (Some(&Some(split.cloud.id)) == seeded.get(i).and_then(Some))
                            .then(|| split.index.binary_search(k).ok().and_then(|i| split.piece.get(i).map(|n| (at, *n))))?
                    }),
                    Seed::Near(to) => {
                        let mut best: Option<(f64, usize, u32)> = None;
                        for (at, (split, points)) in splits.iter().enumerate() {
                            for (q, n) in points.iter().zip(&split.piece) {
                                let d = (0..3).map(|k| (q[k] - to[k]).det_powi(2)).sum::<f64>();
                                if best.is_none_or(|b| d < b.0) {
                                    best = Some((d, at, *n));
                                }
                            }
                        }
                        best.map(|(_, at, n)| (at, n))
                    }
                };
                let Some(found) = found else {
                    if required {
                        return Err(bad(CMD, "the seed is not a shown point of these clouds"));
                    }
                    continue;
                };
                match &mut run {
                    // A replacement starts over, so it never joins what came before it.
                    Some((same, pieces)) if same == op && *op != Op::Replace => pieces.push(found),
                    _ => {
                        if let Some((op, pieces)) = run.replace((*op, vec![found])) {
                            let pieces: std::collections::HashSet<_> = pieces.into_iter().collect();
                            changes.push((op, marks(&|at, n| pieces.contains(&(at, n)))));
                        }
                    }
                }
            }
            if let Some((op, pieces)) = run {
                let pieces: std::collections::HashSet<_> = pieces.into_iter().collect();
                changes.push((op, marks(&|at, n| pieces.contains(&(at, n)))));
            }
        }
    }
    if solidcraft_doc::progress::cancelled() {
        return Err(EngineError::Other(format!("{CMD}: canceled, nothing was changed")));
    }
    solidcraft_doc::progress::item(None);
    for (op, within) in changes {
        select_points::combine(&mut s.cloud_selection, within, op);
    }
    let result = PointCloudComponentsResult {
        gap,
        suggested_gap: suggested,
        total,
        pieces: listed,
        selected: s.cloud_selection.count(&doc.point_clouds),
        param_warnings: Vec::new(),
    };
    serde_json::to_value(result).map_err(|e| EngineError::Other(e.to_string()))
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, clippy::indexing_slicing)]
    use super::*;

    /// A number in [0, 1) from `i`.
    fn random(i: usize) -> f64 {
        let mut x = (i as u64 + 1).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        x ^= x >> 29;
        x = x.wrapping_mul(0xBF58_476D_1CE4_E5B9);
        x ^= x >> 32;
        (x % 1_000_000) as f64 / 1_000_000.0
    }

    #[test]
    fn pieces_are_those_of_comparing_every_pair_however_full_the_cells() {
        // Clumps dense enough for several chunks to a cell.
        let points: Vec<P> = (0..3000)
            .map(|i| std::array::from_fn(|k| (i % 7) as f64 * 3.1 * f64::from(u8::from(k == i % 3)) + random(i * 3 + k) * 2.0))
            .collect();
        for gap in [0.05, 0.2, 0.9, 4.0] {
            let mut parent: Vec<u32> = (0..points.len() as u32).collect();
            for i in 0..points.len() {
                for j in 0..i {
                    if (0..3).map(|k| (points[i][k] - points[j][k]).det_powi(2)).sum::<f64>() <= gap * gap {
                        join(&mut parent, i as u32, j as u32);
                    }
                }
            }
            let (piece, _) = pieces(&points, gap).unwrap();
            for i in 1..points.len() {
                for j in [0, i / 2, i - 1] {
                    assert_eq!(root(&mut parent, i as u32) == root(&mut parent, j as u32), piece[i] == piece[j], "gap {gap}, {i} and {j}");
                }
            }
        }
    }

    #[test]
    fn a_cancel_is_seen_inside_the_comparison_of_two_full_cells() {
        // Two dense tilted sheets a little over the gap apart, each one cell: their boxes overlap
        // all over, and no pair of points is within the gap.
        let sheet = |lift: f64| -> Vec<P> {
            (0..20_000)
                .map(|i| {
                    let (u, v) = (random(i * 2) * 10.0, random(i * 2 + 1) * 10.0);
                    [u, v, u + lift]
                })
                .collect()
        };
        let (a, b) = (sheet(0.0), sheet(0.2));
        let ((a, one), (b, two)) = (sorted(&a, 100.0), sorted(&b, 100.0));
        let (one, two) = (one.values().next().unwrap(), two.values().next().unwrap());
        // The sheets are 0.141 mm apart.
        let limit = 0.13 * 0.13;
        let mut work = 0;
        assert!(!a.near(one, &b, two, limit, &mut work).unwrap());
        assert!(work > 2 * WORK, "{work}");
        let progress = std::sync::Arc::new(solidcraft_doc::progress::Progress::default());
        progress.cancel();
        let mut work = 0;
        let found = solidcraft_doc::progress::watch(progress, || a.near(one, &b, two, limit, &mut work));
        assert!(found.is_err_and(|e| e.to_string().contains("canceled")));
        assert!(work < 2 * WORK, "stopped at the first look: {work}");
    }
}
