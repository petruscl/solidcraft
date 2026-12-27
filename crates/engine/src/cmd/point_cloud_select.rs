//! Points picked out of scans, to be looked at before anything is done with them. The selection is
//! the session's, not the design's: it is not saved and takes no undo step. It names the points of
//! a cloud as they were, so it drops by itself once those points change (an erase, a reload, an
//! undo).

use std::collections::HashMap;
use std::sync::Arc;

use serde::Serialize;
use serde_json::Value;
use solidcraft_doc::ids::ObjectId;
use solidcraft_doc::point_cloud::PointCloud;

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

    fn set(&mut self, c: &PointCloud, marked: Vec<bool>) {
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
    let mut front: HashMap<[i64; 2], f64> = HashMap::new();
    for (at, depth) in seen.iter().flatten() {
        let [x, y] = cell(*at);
        for dx in -1..=1 {
            for dy in -1..=1 {
                let near = front.entry([x.saturating_add(dx), y.saturating_add(dy)]).or_insert(f64::INFINITY);
                *near = near.min(*depth);
            }
        }
    }
    seen.iter().map(|s| s.is_some_and(|(at, depth)| front.get(&cell(at)).is_none_or(|near| depth <= near + DEPTH_REACH * step))).collect()
}

/// Marks the points of `targets` that lie in `area`, and combines them with what was picked.
/// With `occluders`, only what shows in front of them all is taken.
pub(super) fn pick(selection: &mut CloudSelection, targets: &[&PointCloud], area: &Area, op: Op, occluders: Option<&[&PointCloud]>) {
    let world = |c: &PointCloud| -> Vec<Option<[f64; 3]>> {
        let filter = c.point_filter();
        (0..c.len()).map(|k| c.world_point(k).filter(|w| filter.keeps(k, *w)).map(|w| [w.x, w.y, w.z])).collect()
    };
    // The points that show, over every occluding cloud at once, and where each cloud's start.
    let mut shows: HashMap<ObjectId, Vec<bool>> = HashMap::new();
    if let (Some(occluders), Area::Outline { view, .. }) = (occluders, area) {
        let each: Vec<(ObjectId, Vec<Option<[f64; 3]>>)> = occluders.iter().map(|c| (c.id, world(c))).collect();
        let all: Vec<[f64; 3]> = each.iter().flat_map(|(_, p)| p.iter().flatten().copied()).collect();
        let mut front = visible(view, &all).into_iter();
        for (id, points) in each {
            shows.insert(id, points.iter().map(|p| p.is_some() && front.next().unwrap_or(false)).collect());
        }
    }
    // A new pick replaces the whole selection, in clouds it does not reach too.
    if op == Op::Replace {
        selection.clear();
    }
    for c in targets {
        let front = shows.get(&c.id);
        let inside: Vec<bool> = world(c)
            .into_iter()
            .enumerate()
            .map(|(k, p)| {
                let Some(p) = p else { return false };
                if front.is_some_and(|f| !f.get(k).copied().unwrap_or(false)) {
                    return false;
                }
                match area {
                    Area::Outline { view, outline } => super::trim_points::project(view, p).is_some_and(|at| super::trim_points::inside(outline, at)),
                    Area::Box { low, high } => (0..3).all(|k| p[k] >= low[k] && p[k] <= high[k]),
                }
            })
            .collect();
        let mut marked = selection.of(c).map_or_else(|| vec![false; c.len()], |s| s.marked.clone());
        for (m, within) in marked.iter_mut().zip(inside) {
            *m = match op {
                Op::Subtract => *m && !within,
                Op::Replace | Op::Add => *m || within,
            };
        }
        selection.set(c, marked);
    }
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
