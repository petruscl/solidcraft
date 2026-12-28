//! Points picked out of scans, to be looked at before anything is done with them. The selection is
//! the session's, not the design's: it is not saved and takes no undo step. It names the points of
//! a cloud as they were, so it drops by itself once those points change (an erase, a reload, an
//! undo).

use cad_geom::det::DetMath;
use std::collections::HashMap;
use std::sync::Arc;

use serde::Serialize;
use serde_json::Value;
use solidcraft_doc::ids::ObjectId;
use solidcraft_doc::point_cloud::{Keep, On, PointCloud};

/// The points picked of one cloud.
#[derive(Clone, Debug)]
pub struct CloudSelected {
    pub cloud: ObjectId,
    /// The cloud's points when they were picked.
    values: Arc<[f32]>,
    /// One per point.
    pub marked: Vec<bool>,
    pub count: usize,
}

#[derive(Clone, Debug, Default)]
pub struct CloudSelection {
    clouds: Vec<CloudSelected>,
    /// Counts the changes, for a view that draws the selection.
    pub revision: u64,
}

impl CloudSelected {
    fn holds(&self, c: &PointCloud) -> bool {
        c.id == self.cloud && Arc::ptr_eq(&self.values, c.points.values())
    }
}

impl CloudSelection {
    /// The picked points of `c`, while they are still its points.
    pub fn of(&self, c: &PointCloud) -> Option<&CloudSelected> {
        self.clouds.iter().find(|s| s.holds(c))
    }

    /// How many points are picked in these clouds.
    pub fn count<'a>(&self, clouds: impl IntoIterator<Item = &'a PointCloud>) -> usize {
        clouds.into_iter().filter_map(|c| self.of(c)).map(|s| s.count).sum()
    }

    pub fn clear(&mut self) {
        self.clouds.clear();
        self.revision = self.revision.wrapping_add(1);
    }

    /// Puts back what `from` had picked, as a change of its own: for a window that works a
    /// selection out again from what it started with.
    pub fn restore(&mut self, from: &CloudSelection) {
        self.clouds = from.clouds.clone();
        self.revision = self.revision.wrapping_add(1);
    }

    /// Drops what is picked of one cloud.
    pub(super) fn remove(&mut self, cloud: ObjectId) {
        self.clouds.retain(|s| s.cloud != cloud);
        self.revision = self.revision.wrapping_add(1);
    }

    pub(super) fn set(&mut self, c: &PointCloud, marked: Vec<bool>) {
        self.clouds.retain(|s| s.cloud != c.id);
        let count = marked.iter().filter(|m| **m).count();
        if count > 0 {
            self.clouds.push(CloudSelected { cloud: c.id, values: c.points.values().clone(), marked, count });
        }
        self.revision = self.revision.wrapping_add(1);
    }
}

/// What the picked area is.
pub(super) enum Area {
    /// A closed outline in normalized device coordinates, under a row-major view-projection.
    Outline { view: [f64; 16], outline: Vec<[f64; 2]> },
    /// A box in design mm.
    Box { low: [f64; 3], high: [f64; 3] },
    /// A brush of `radius` pixels drawn along `path`, pixels from the top left of a view of `size`.
    Stroke { view: [f64; 16], path: Vec<[f32; 2]>, radius: f32, size: [f32; 2] },
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Op {
    Replace,
    Add,
    Subtract,
}

/// How far a point lies from the eye along the view, in mm, and its place in the view. `None`
/// behind the eye. The fourth row of a perspective view-projection is the depth itself; an
/// orthographic one leaves it flat and its third row grows with the depth instead.
pub(super) fn seen(view: &[f64; 16], p: [f64; 3]) -> Option<([f64; 2], f64)> {
    let row = |r: usize| {
        let m = view.get(r * 4..r * 4 + 4).unwrap_or(&[0.0; 4]);
        m.iter().zip([p[0], p[1], p[2], 1.0]).map(|(a, b)| a * b).sum::<f64>()
    };
    let w = row(3);
    if w <= 1e-9 {
        return None;
    }
    let slope = |r: usize| (0..3).map(|k| view.get(r * 4 + k).map_or(0.0, |v| v * v)).sum::<f64>().sqrt();
    let depth = if slope(3) > 1e-9 { w / slope(3) } else { row(2) / slope(2).max(1e-12) };
    Some(([row(0) / w, row(1) / w], depth))
}

/// The spacing of the points of scans, which lie on surfaces: about the side of the square each
/// point has to itself on the box around them.
fn spacing(points: &[[f64; 3]]) -> f64 {
    let mut low = [f64::INFINITY; 3];
    let mut high = [f64::NEG_INFINITY; 3];
    for p in points {
        for k in 0..3 {
            low[k] = low[k].min(p[k]);
            high[k] = high[k].max(p[k]);
        }
    }
    let [x, y, z]: [f64; 3] = std::array::from_fn(|k| (high[k] - low[k]).max(0.0));
    // Half the box's surface: a scan taken from one side covers no more of it.
    ((x * y + y * z + z * x) / points.len().max(1) as f64).sqrt().max(1e-6)
}

/// How many point spacings behind the nearest a point may lie and still be on the front surface,
/// which may slope away from the eye.
const DEPTH_REACH: f64 = 4.0;

/// Which of `points` show from the eye: none of the others stands in front of it, each covering
/// the cell of the view it falls in and those around it.
pub(super) fn visible(view: &[f64; 16], points: &[[f64; 3]]) -> Vec<bool> {
    let step = spacing(points);
    let seen: Vec<Option<([f64; 2], f64)>> = points.iter().map(|p| seen(view, *p)).collect();
    // A step of `step` mm across the view, in normalized device units, at the middle depth.
    let middle: [f64; 3] = std::array::from_fn(|k| points.iter().map(|p| p[k]).sum::<f64>() / points.len().max(1) as f64);
    let w = view.get(12..16).map_or(1.0, |m| m.iter().zip([middle[0], middle[1], middle[2], 1.0]).map(|(a, b)| a * b).sum::<f64>()).abs();
    let size: [f64; 2] = std::array::from_fn(|r| {
        let slope = (0..3).map(|k| view.get(r * 4 + k).map_or(0.0, |v| v * v)).sum::<f64>().sqrt();
        (slope * step / w.max(1e-9)).max(1e-6)
    });
    let cell = |at: [f64; 2]| [(at[0] / size[0]).floor() as i64, (at[1] / size[1]).floor() as i64];
    // The nearest depth of each cell, then of each cell and those around it.
    let mut nearest: HashMap<[i64; 2], f64> = HashMap::new();
    for (at, depth) in seen.iter().flatten() {
        let near = nearest.entry(cell(*at)).or_insert(f64::INFINITY);
        *near = near.min(*depth);
    }
    let front: HashMap<[i64; 2], f64> = nearest
        .keys()
        .map(|&[x, y]| {
            let mut low = f64::INFINITY;
            for dx in -1..=1 {
                for dy in -1..=1 {
                    if let Some(depth) = nearest.get(&[x.saturating_add(dx), y.saturating_add(dy)]) {
                        low = low.min(*depth);
                    }
                }
            }
            ([x, y], low)
        })
        .collect();
    seen.iter().map(|s| s.is_some_and(|(at, depth)| front.get(&cell(at)).is_none_or(|near| depth <= near + DEPTH_REACH * step))).collect()
}

/// The points of `c` in the design that its filters keep, `None` for the others.
fn kept(c: &PointCloud) -> Vec<Option<[f64; 3]>> {
    let filter = c.point_filter();
    (0..c.len()).map(|k| c.world_point(k).filter(|w| filter.keeps(k, *w)).map(|w| [w.x, w.y, w.z])).collect()
}

/// For each of `occluders`, which of its kept points show in front of them all.
pub(super) fn front_masks(view: &[f64; 16], occluders: &[&PointCloud]) -> HashMap<ObjectId, Vec<bool>> {
    let each: Vec<(ObjectId, Vec<Option<[f64; 3]>>)> = occluders.iter().map(|c| (c.id, kept(c))).collect();
    let all: Vec<[f64; 3]> = each.iter().flat_map(|(_, p)| p.iter().flatten().copied()).collect();
    let mut front = visible(view, &all).into_iter();
    each.into_iter().map(|(id, points)| (id, points.iter().map(|p| p.is_some() && front.next().unwrap_or(false)).collect())).collect()
}

/// Which points of `c` a selection may take: those its filters keep and, with `front`, that show
/// in front of the other clouds.
pub(super) fn takeable(c: &PointCloud, front: Option<&HashMap<ObjectId, Vec<bool>>>) -> Vec<bool> {
    let shows = front.and_then(|f| f.get(&c.id));
    kept(c)
        .into_iter()
        .enumerate()
        .map(|(k, p)| p.is_some() && shows.is_none_or(|f| f.get(k).copied().unwrap_or(false)))
        .collect()
}

/// Combines `within`, one per point of each target, with what was picked. A replacement drops
/// the selection of every cloud.
pub(super) fn combine(selection: &mut CloudSelection, targets: Vec<(&PointCloud, Vec<bool>)>, op: Op) {
    if op == Op::Replace {
        selection.clear();
    }
    for (c, within) in targets {
        let mut marked = selection.of(c).map_or_else(|| vec![false; c.len()], |s| s.marked.clone());
        for (m, within) in marked.iter_mut().zip(within) {
            *m = match op {
                Op::Subtract => *m && !within,
                Op::Replace | Op::Add => *m || within,
            };
        }
        selection.set(c, marked);
    }
}

/// Selects what was not, among the takeable points of `targets`. With `whole`, the targets are
/// every shown cloud and nothing else stays selected.
pub(super) fn invert(selection: &mut CloudSelection, targets: &[&PointCloud], front: Option<&HashMap<ObjectId, Vec<bool>>>, whole: bool) {
    let next: Vec<(&PointCloud, Vec<bool>)> = targets
        .iter()
        .map(|c| {
            let mut marked = takeable(c, front);
            if let Some(picked) = selection.of(c) {
                for (m, was) in marked.iter_mut().zip(&picked.marked) {
                    *m = *m && !was;
                }
            }
            (*c, marked)
        })
        .collect();
    if whole {
        selection.clear();
    }
    for (c, marked) in next {
        selection.set(c, marked);
    }
}

/// Which points of `c` have a value of `property` that `keep` keeps, among the takeable ones.
/// `None` when the cloud has no such property.
pub(super) fn matching(c: &PointCloud, property: &str, keep: &Keep, front: Option<&HashMap<ObjectId, Vec<bool>>>) -> Option<Vec<bool>> {
    c.source(property, On::Point)?;
    let mut only = c.clone();
    only.filters = vec![solidcraft_doc::point_cloud::Filter { property: property.to_string(), keep: keep.clone() }];
    let mut within = takeable(c, front);
    let filter = only.point_filter();
    for (k, w) in within.iter_mut().enumerate() {
        *w = *w && c.world_point(k).is_some_and(|p| filter.keeps(k, p));
    }
    Some(within)
}

/// The points of clouds placed on the screen once for a view, in square cells, so that a brush
/// stroke tests only the cells it touches. Positions are pixels from the view's top left.
pub struct ScreenGrid {
    cell: f32,
    clouds: Vec<GridCloud>,
}

struct GridCloud {
    id: ObjectId,
    values: Arc<[f32]>,
    len: usize,
    cells: HashMap<(i32, i32), Vec<(u32, f32, f32)>>,
}

/// The side of a cell of a [`ScreenGrid`], in pixels.
const GRID_CELL: f32 = 24.0;
/// How far outside the view a point is still placed: a brush at the edge reaches past it.
const GRID_MARGIN: f32 = 512.0;

impl ScreenGrid {
    /// Places the takeable points of `targets` under the row-major view-projection `view` in a view
    /// of `size` pixels. With `occluders`, only what shows in front of them all is placed.
    pub fn new(view: &[f64; 16], size: [f32; 2], targets: &[&PointCloud], occluders: Option<&[&PointCloud]>) -> ScreenGrid {
        let front = occluders.map(|o| front_masks(view, o));
        let clouds = targets
            .iter()
            .map(|c| {
                let mut cells: HashMap<(i32, i32), Vec<(u32, f32, f32)>> = HashMap::new();
                let filter = c.point_filter();
                let shows = front.as_ref().and_then(|f| f.get(&c.id));
                for k in 0..c.len() {
                    if shows.is_some_and(|f| !f.get(k).copied().unwrap_or(false)) {
                        continue;
                    }
                    let Some(w) = c.world_point(k).filter(|w| filter.keeps(k, *w)) else { continue };
                    let Some(at) = super::trim_points::project(view, [w.x, w.y, w.z]) else { continue };
                    let x = (at[0] as f32 + 1.0) * 0.5 * size[0];
                    let y = (1.0 - at[1] as f32) * 0.5 * size[1];
                    if !(x > -GRID_MARGIN && y > -GRID_MARGIN && x < size[0] + GRID_MARGIN && y < size[1] + GRID_MARGIN) {
                        continue;
                    }
                    cells.entry(((x / GRID_CELL).floor() as i32, (y / GRID_CELL).floor() as i32)).or_default().push((k as u32, x, y));
                }
                GridCloud { id: c.id, values: c.points.values().clone(), len: c.len(), cells }
            })
            .collect();
        ScreenGrid { cell: GRID_CELL, clouds }
    }

    /// The points within `radius` pixels of the segment from `a` to `b`: each with its cloud's
    /// index in the grid and its own in the cloud. A point is reported once a call.
    pub fn stroke(&self, a: [f32; 2], b: [f32; 2], radius: f32, mut hit: impl FnMut(usize, usize)) {
        if !(radius > 0.0 && a.iter().chain(&b).all(|v| v.is_finite())) {
            return;
        }
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let length = dx * dx + dy * dy;
        let away = |x: f32, y: f32| {
            let t = if length > 0.0 { (((x - a[0]) * dx + (y - a[1]) * dy) / length).clamp(0.0, 1.0) } else { 0.0 };
            (x - a[0] - t * dx).det_hypot(y - a[1] - t * dy)
        };
        let clamp = |v: f32| v.clamp(-GRID_MARGIN * 8.0, GRID_MARGIN * 32.0);
        let low = |u: f32, v: f32| (clamp(u.min(v) - radius) / self.cell).floor() as i32;
        let high = |u: f32, v: f32| (clamp(u.max(v) + radius) / self.cell).floor() as i32;
        // Half a cell's diagonal: a cell whose middle is farther than this past the radius holds nothing in reach.
        let reach = radius + self.cell * 0.75;
        for x in low(a[0], b[0])..=high(a[0], b[0]) {
            for y in low(a[1], b[1])..=high(a[1], b[1]) {
                if away((x as f32 + 0.5) * self.cell, (y as f32 + 0.5) * self.cell) > reach {
                    continue;
                }
                for (i, cloud) in self.clouds.iter().enumerate() {
                    for &(k, px, py) in cloud.cells.get(&(x, y)).map(Vec::as_slice).unwrap_or_default() {
                        if away(px, py) <= radius {
                            hit(i, k as usize);
                        }
                    }
                }
            }
        }
    }

    /// The points along `path`, one flag per point of each of the grid's clouds, in their order.
    pub fn along(&self, path: &[[f32; 2]], radius: f32) -> Vec<Vec<bool>> {
        let mut marked: Vec<Vec<bool>> = self.clouds.iter().map(|c| vec![false; c.len]).collect();
        let ends = |k: usize| (path.get(k).copied(), path.get(k + 1).or_else(|| path.get(k)).copied());
        for k in 0..path.len().saturating_sub(1).max(path.len().min(1)) {
            if let (Some(a), Some(b)) = ends(k) {
                self.stroke(a, b, radius, |cloud, point| {
                    if let Some(m) = marked.get_mut(cloud).and_then(|m| m.get_mut(point)) {
                        *m = true;
                    }
                });
            }
        }
        marked
    }

    /// Whether the grid's `index`th cloud still is `c`, with these points.
    pub fn holds(&self, index: usize, c: &PointCloud) -> bool {
        self.clouds.get(index).is_some_and(|g| g.id == c.id && Arc::ptr_eq(&g.values, c.points.values()))
    }

    /// How many clouds the grid holds.
    pub fn len(&self) -> usize {
        self.clouds.len()
    }

    pub fn is_empty(&self) -> bool {
        self.clouds.is_empty()
    }
}

/// Marks the points of `targets` that lie in `area`, and combines them with what was picked.
/// With `occluders`, only what shows in front of them all is taken.
pub(super) fn pick(selection: &mut CloudSelection, targets: &[&PointCloud], area: &Area, op: Op, occluders: Option<&[&PointCloud]>) {
    let within: Vec<(&PointCloud, Vec<bool>)> = match area {
        Area::Stroke { view, path, radius, size } => {
            let grid = ScreenGrid::new(view, *size, targets, occluders);
            targets.iter().copied().zip(grid.along(path, *radius)).collect()
        }
        Area::Outline { view, outline } => {
            let front = occluders.map(|o| front_masks(view, o));
            targets
                .iter()
                .map(|c| {
                    let mut within = takeable(c, front.as_ref());
                    for (k, w) in within.iter_mut().enumerate() {
                        *w = *w
                            && c.world_point(k)
                                .and_then(|p| super::trim_points::project(view, [p.x, p.y, p.z]))
                                .is_some_and(|at| super::trim_points::inside(outline, at));
                    }
                    (*c, within)
                })
                .collect()
        }
        Area::Box { low, high } => targets
            .iter()
            .map(|c| {
                let within = kept(c).into_iter().map(|p| p.is_some_and(|p| (0..3).all(|k| p[k] >= low[k] && p[k] <= high[k]))).collect();
                (*c, within)
            })
            .collect(),
    };
    combine(selection, within, op);
}

#[derive(Serialize)]
pub(super) struct Picked {
    pub cloud: ObjectId,
    pub selected: usize,
}

pub(super) fn report(selection: &CloudSelection, clouds: &[PointCloud]) -> Value {
    let each: Vec<Picked> = clouds.iter().filter_map(|c| selection.of(c)).map(|s| Picked { cloud: s.cloud, selected: s.count }).collect();
    serde_json::json!({"selected": selection.count(clouds), "clouds": each})
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Looking down -Z with no perspective: x and y over 100, depth growing away from the eye.
    const DOWN: [f64; 16] = [0.01, 0.0, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.0, -0.001, 0.5, 0.0, 0.0, 0.0, 1.0];

    fn sheet(z: f64) -> impl Iterator<Item = [f64; 3]> {
        (0..40).flat_map(move |i| (0..40).map(move |j| [i as f64, j as f64, z]))
    }

    #[test]
    fn a_sheet_in_front_hides_the_one_behind() {
        let points: Vec<[f64; 3]> = sheet(20.0).chain(sheet(0.0)).collect();
        let shows = visible(&DOWN, &points);
        assert!(shows[..1600].iter().all(|s| *s), "the near sheet shows whole");
        assert!(shows[1600..].iter().all(|s| !*s), "nothing of the far one does");
    }

    #[test]
    fn a_sloping_surface_stays_visible() {
        // 60 degrees from facing the eye.
        let points: Vec<[f64; 3]> = (0..40).flat_map(|i| (0..40).map(move |j| [i as f64 * 0.5, j as f64, i as f64 * 0.87])).collect();
        let hidden = visible(&DOWN, &points).iter().filter(|s| !**s).count();
        assert_eq!(hidden, 0);
    }
}
