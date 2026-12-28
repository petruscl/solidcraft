//! The two point-cloud tools of a picking mode that answer while they are used: the brush, which
//! shows what a stroke takes as it is drawn, and the panel of loose pieces, whose bar runs the
//! entry again as it moves.
//!
//! The brush places the shown points on the screen once for a view ([`ScreenGrid`]) and tests only
//! the cells a stroke touches. A large design is placed off the window thread. The stroke is then
//! sent to the entry as `{"area": {"clouds", "view", "path", "radius", "size", "op"}}`, as
//! `pointcloud.select` takes it.
//!
//! The pieces panel runs its entry with `{"pieces": {"clouds", "gap"?, "mode", "seeds"?,
//! "smaller_than"?}}`; the entry answers with `"pieces": {"gap", "suggested_gap", "total",
//! "selected"}`.
//!
//! A clicked piece is remembered by its point, so the clicks are worked out again as the gap moves,
//! each time from the selection there was before the first of them. A change of the points or of the
//! selection by anything else forgets them.

use std::sync::mpsc::{Receiver, TryRecvError};

use serde_json::{Value, json};
use solidcraft_engine::cmd::{CloudSelection, ScreenGrid};
use solidcraft_engine::doc::ids::ObjectId;
use solidcraft_engine::doc::point_cloud::{Filter, PointCloud};
use solidcraft_engine::doc::Mat;

use crate::viewport::Proj;
use crate::{SolveApp, ui_kit};

/// The brush's radius in points: its default and its slider's range.
pub(crate) const DEFAULT_RADIUS: f32 = 18.0;
pub(crate) const RADIUS: std::ops::RangeInclusive<f32> = 2.0..=120.0;
/// The most places of one stroke, as `pointcloud.select` takes them, and the pixels between two.
const MOST_PLACES: usize = 4000;
const STEP: f32 = 3.0;
/// From this many points the screen grid is built off the window thread.
const LARGE: usize = 200_000;
/// The most dots the stroke's preview draws.
const PREVIEW: usize = 60_000;
/// The most pieces clicked one after another that a run repeats.
const MOST_SEEDS: usize = 500;

/// What a screen grid was built for.
#[derive(Clone, Debug, PartialEq)]
struct Key {
    view: [f64; 16],
    size: [f32; 2],
    front: bool,
    clouds: Vec<(ObjectId, usize, Mat, Vec<Filter>)>,
}

#[derive(Debug, Default)]
pub(crate) struct Brush {
    grid: Option<(Key, Grid)>,
    stroke: Option<Stroke>,
}

enum Grid {
    Ready(ScreenGrid),
    Building(Receiver<ScreenGrid>),
}

impl std::fmt::Debug for Grid {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(if matches!(self, Grid::Ready(_)) { "Ready" } else { "Building" })
    }
}

/// A stroke being painted: its places, and what it covers so far in each cloud of the grid.
#[derive(Debug)]
struct Stroke {
    places: Vec<egui::Pos2>,
    /// How many places the preview has taken.
    taken: usize,
    marked: Vec<Vec<bool>>,
    rect: egui::Rect,
    view: [f64; 16],
    remove: bool,
    /// The radius `marked` was worked out with: the whole stroke takes the brush's size as it ends.
    radius: f32,
}

impl Brush {
    /// Whether a stroke is being painted.
    pub(crate) fn painting(&self) -> bool {
        self.stroke.is_some()
    }

    /// Drops the stroke being painted.
    pub(crate) fn cancel(&mut self) {
        self.stroke = None;
    }
}

pub(crate) fn radius(app: &SolveApp) -> f32 {
    app.plugin_menu.brush_radius.filter(|r| RADIUS.contains(r)).unwrap_or(DEFAULT_RADIUS)
}

/// One press of `+` or `-` with the brush on: its size by a seventh, at least a pixel.
pub(crate) fn step_radius(app: &mut SolveApp, larger: bool) {
    let size = radius(app);
    let next = if larger { (size * 1.15).max(size + 1.0) } else { (size / 1.15).min(size - 1.0) };
    app.plugin_menu.brush_radius = Some(next.round().clamp(*RADIUS.start(), *RADIUS.end()));
}

fn shown(app: &SolveApp) -> Vec<ObjectId> {
    solidcraft_engine::view::shown_point_clouds(&app.session).map(|c| c.id).filter(|id| !crate::plugin_cloud_pick::hidden_in_view(app, *id)).collect()
}

/// Starts a stroke at `at`, building the screen grid anew when the view or the clouds changed.
/// `front` takes only the front surface.
pub(crate) fn begin(app: &SolveApp, brush: &mut Brush, proj: &Proj, at: egui::Pos2, front: bool, remove: bool) {
    let view = crate::plugin_cloud_pick::view_of(proj);
    let size = [proj.rect.width(), proj.rect.height()];
    let targets = shown(app);
    let clouds = targets
        .iter()
        .filter_map(|id| app.session.doc.point_clouds.iter().find(|c| c.id == *id))
        .map(|c| (c.id, std::sync::Arc::as_ptr(c.points.values()).cast::<f32>() as usize, c.transform, c.filters.clone()))
        .collect();
    let key = Key { view, size, front, clouds };
    if brush.grid.as_ref().is_none_or(|(built, _)| *built != key) {
        let doc = app.session.doc.clone();
        let total: usize = doc.point_clouds.iter().filter(|c| c.visible).map(|c| c.len()).sum();
        let build = move || {
            let pick: Vec<_> = targets.iter().filter_map(|id| doc.point_clouds.iter().find(|c| c.id == *id)).collect();
            let all: Vec<_> = doc.point_clouds.iter().filter(|c| c.visible).collect();
            ScreenGrid::new(&view, size, &pick, front.then_some(&all[..]))
        };
        let grid = if total >= LARGE && app.apply_off_thread.is_some() {
            off_thread(build)
        } else {
            Grid::Ready(build())
        };
        brush.grid = Some((key, grid));
    }
    brush.stroke = Some(Stroke { places: vec![at], taken: 0, marked: Vec::new(), rect: proj.rect, view, remove, radius: radius(app) });
    cover(brush, radius(app));
}

#[cfg(not(target_arch = "wasm32"))]
fn off_thread(build: impl FnOnce() -> ScreenGrid + Send + 'static) -> Grid {
    let (tx, rx) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        // A stroke given up meanwhile has no receiver.
        let _ = tx.send(build());
    });
    Grid::Building(rx)
}

#[cfg(target_arch = "wasm32")]
fn off_thread(build: impl FnOnce() -> ScreenGrid) -> Grid {
    Grid::Ready(build())
}

/// Takes the places not yet taken into what the stroke covers.
fn cover(brush: &mut Brush, radius: f32) {
    let Some((_, grid)) = &mut brush.grid else { return };
    if let Grid::Building(rx) = grid {
        match rx.try_recv() {
            Ok(built) => *grid = Grid::Ready(built),
            Err(TryRecvError::Empty) => return,
            Err(TryRecvError::Disconnected) => {
                brush.grid = None;
                return;
            }
        }
    }
    let (Grid::Ready(grid), Some(stroke)) = (grid, &mut brush.stroke) else { return };
    if stroke.radius != radius {
        stroke.radius = radius;
        stroke.taken = 0;
        stroke.marked.clear();
    }
    let local = |p: egui::Pos2| [p.x - stroke.rect.left(), p.y - stroke.rect.top()];
    while stroke.taken < stroke.places.len() {
        let Some(&at) = stroke.places.get(stroke.taken) else { break };
        let from = stroke.taken.checked_sub(1).and_then(|k| stroke.places.get(k)).copied().unwrap_or(at);
        let marked = &mut stroke.marked;
        grid.stroke(local(from), local(at), radius, |cloud, point| {
            if marked.len() <= cloud {
                marked.resize_with(cloud + 1, Vec::new);
            }
            if let Some(m) = marked.get_mut(cloud) {
                if m.len() <= point {
                    m.resize(point + 1, false);
                }
                if let Some(m) = m.get_mut(point) {
                    *m = true;
                }
            }
        });
        stroke.taken += 1;
    }
}

/// Follows the pointer of the stroke being painted to `at`.
pub(crate) fn extend(app: &SolveApp, brush: &mut Brush, at: egui::Pos2) {
    let radius = radius(app);
    if let Some(stroke) = &mut brush.stroke
        && stroke.places.len() < MOST_PLACES
        && stroke.places.last().is_none_or(|last| last.distance(at) >= STEP.max(radius / 4.0))
    {
        stroke.places.push(at);
    }
    cover(brush, radius);
}

/// Ends the stroke: the entry's parameters for it.
pub(crate) fn finish(app: &SolveApp, brush: &mut Brush) -> Option<Value> {
    let stroke = brush.stroke.take()?;
    let rect = stroke.rect;
    let path: Vec<[f64; 2]> = stroke
        .places
        .iter()
        .map(|p| [f64::from((p.x - rect.left()) / rect.width()) * 2.0 - 1.0, 1.0 - f64::from((p.y - rect.top()) / rect.height()) * 2.0])
        .collect();
    Some(json!({"area": {
        "clouds": shown(app),
        "view": stroke.view,
        "path": path,
        "radius": radius(app),
        "size": [rect.width(), rect.height()],
        "op": if stroke.remove { "subtract" } else { "add" },
    }}))
}

/// The points the stroke covers so far, and the circle of the brush under the pointer.
pub(crate) fn paint(app: &SolveApp, brush: &Brush, painter: &egui::Painter, proj: &Proj) {
    if let Some(at) = painter.ctx().pointer_hover_pos().filter(|p| proj.rect.contains(*p)) {
        let t = solidcraft_theme::Tokens::get();
        painter.circle_stroke(at, radius(app), egui::Stroke::new(2.5, t.icons.marker_halo));
        painter.circle_stroke(at, radius(app), egui::Stroke::new(1.0, t.figure_white));
    }
    let (Some(stroke), Some((key, Grid::Ready(grid)))) = (&brush.stroke, &brush.grid) else { return };
    if stroke.rect != proj.rect || stroke.view != crate::plugin_cloud_pick::view_of(proj) {
        return;
    }
    let color = if stroke.remove { solidcraft_theme::Tokens::get().interference } else { crate::plugin_cloud_pick::SELECTED };
    let count: usize = stroke.marked.iter().flatten().filter(|m| **m).count();
    let step = count / PREVIEW + 1;
    let mut mesh = egui::Mesh::default();
    for (index, marked) in stroke.marked.iter().enumerate().take(grid.len()) {
        let Some(c) = key.clouds.get(index).and_then(|(id, ..)| app.session.doc.point_clouds.iter().find(|c| c.id == *id)) else { continue };
        if !grid.holds(index, c) {
            continue;
        }
        let size = c.point_size.clamp(2.0, 6.0) as f32 + 1.0;
        for (k, _) in marked.iter().enumerate().filter(|(_, m)| **m).step_by(step) {
            if let Some(at) = c.world_point(k).and_then(|p| proj.to_screen(p))
                && proj.rect.contains(at)
            {
                mesh.add_colored_rect(egui::Rect::from_center_size(at, egui::vec2(size, size)), color);
            }
        }
    }
    if !mesh.is_empty() {
        painter.add(egui::Shape::mesh(mesh));
    }
}

/// Which pieces the panel selects.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Take {
    Clicked,
    ExceptLargest,
    Smaller,
}

const TAKES: [Take; 3] = [Take::Clicked, Take::ExceptLargest, Take::Smaller];

#[derive(Debug)]
pub(crate) struct Pieces {
    /// The bar's gap in mm, once the first answer suggested one.
    pub(crate) gap: Option<f32>,
    suggested: f32,
    pub(crate) take: Take,
    pub(crate) smaller_than: u32,
    /// The pieces clicked, each with what it does to the selection.
    seeds: Vec<Seed>,
    /// The selection there was before the first of them.
    base: Option<CloudSelection>,
    /// The selection's revision as the panel last left it.
    seen: Option<u64>,
    /// Pieces found and points selected, as last answered.
    pub(crate) found: Option<(u64, u64)>,
    /// A change waits for the run under way to be answered.
    pub(crate) dirty: bool,
}

/// A clicked point, with the points its cloud had then: its number means nothing among others.
#[derive(Debug)]
struct Seed {
    cloud: ObjectId,
    index: usize,
    op: &'static str,
    points: std::sync::Arc<[f32]>,
}

impl Default for Pieces {
    fn default() -> Pieces {
        Pieces { gap: None, suggested: 1.0, take: Take::Clicked, smaller_than: 100, seeds: Vec::new(), base: None, seen: None, found: None, dirty: false }
    }
}

impl Pieces {
    /// A click on the point `index` of `cloud`: `add` and `remove` say what its piece does to the
    /// selection.
    /// `selection` is what there is before this click. Whether the click was taken: there is a
    /// most of them.
    pub(crate) fn click(&mut self, cloud: &PointCloud, selection: &CloudSelection, index: usize, add: bool, remove: bool) -> bool {
        if self.take != Take::Clicked || (!add && !remove) {
            self.take = Take::Clicked;
            self.seeds.clear();
        }
        if self.seeds.len() >= MOST_SEEDS {
            return false;
        }
        if self.seeds.is_empty() {
            self.base = Some(selection.clone());
        }
        let op = if remove {
            "subtract"
        } else if add {
            "add"
        } else {
            "replace"
        };
        self.seeds.push(Seed { cloud: cloud.id, index, op, points: cloud.points.values().clone() });
        true
    }

    /// Forgets the clicks when the points of their clouds changed, or the selection did by anything
    /// but the panel; `idle` while no run is under way. A change that waited is not sent on its own
    /// after that.
    pub(crate) fn check(&mut self, clouds: &[PointCloud], selection: u64, idle: bool) {
        let stale = self
            .seeds
            .iter()
            .any(|s| !clouds.iter().any(|c| c.id == s.cloud && std::sync::Arc::ptr_eq(&s.points, c.points.values())));
        if stale || (idle && self.seen.is_some_and(|seen| seen != selection)) {
            self.forget();
        }
    }

    fn forget(&mut self) {
        self.seeds.clear();
        self.base = None;
        self.seen = None;
        self.found = None;
        self.dirty = false;
    }

    /// Notes the selection's revision as the panel leaves it.
    pub(crate) fn saw(&mut self, selection: u64) {
        self.seen = Some(selection);
    }

    /// The selection the clicks are applied to, when there are any to apply.
    pub(crate) fn base(&self) -> Option<&CloudSelection> {
        self.base.as_ref().filter(|_| self.take == Take::Clicked && !self.seeds.is_empty())
    }

    /// The entry's parameters for what the panel shows.
    pub(crate) fn params(&self, app: &SolveApp) -> Value {
        let mut pieces = json!({"clouds": shown(app), "mode": match self.take {
            Take::Clicked => "clicked",
            Take::ExceptLargest => "except-largest",
            Take::Smaller => "smaller",
        }});
        if let Some(gap) = self.gap {
            pieces["gap"] = json!(gap);
        }
        match self.take {
            Take::Clicked => {
                pieces["seeds"] = json!(self.seeds.iter().map(|s| json!({"cloud": s.cloud, "point_index": s.index, "op": s.op})).collect::<Vec<_>>());
            }
            Take::Smaller => pieces["smaller_than"] = json!(self.smaller_than),
            Take::ExceptLargest => {}
        }
        json!({"pieces": pieces})
    }

    /// Takes the entry's `pieces` answer.
    pub(crate) fn absorb(&mut self, reply: &Value) {
        let Some(gap) = reply["gap"].as_f64().filter(|g| g.is_finite() && *g > 0.0) else { return };
        self.gap.get_or_insert(gap as f32);
        if let Some(suggested) = reply["suggested_gap"].as_f64().filter(|g| g.is_finite() && *g > 0.0) {
            self.suggested = suggested as f32;
        }
        self.found = Some((reply["total"].as_u64().unwrap_or(0), reply["selected"].as_u64().unwrap_or(0)));
    }
}

/// Where a tool's card sits: at the bottom of the view.
/// A card at the bottom of `room`, the part of the view `rect` its controls leave free.
fn card<R>(ctx: &egui::Context, rect: egui::Rect, room: egui::Rect, name: &str, add: impl FnOnce(&mut egui::Ui) -> R) {
    let id = egui::Id::unique((name, ctx.viewport_id()));
    let anchor = egui::pos2(rect.center().x, room.bottom().min(rect.bottom() - 36.0));
    let shown = ui_kit::Container::selection_card(ctx, id, anchor, room, add);
    crate::point_cloud_room::note(ctx, crate::point_cloud_room::TOOL_CARD, shown.response.rect);
}

fn room_for_card(app: &SolveApp, ctx: &egui::Context, rect: egui::Rect) -> egui::Rect {
    let room = crate::point_cloud_room::room(app, ctx, rect);
    crate::point_cloud_room::clear_of_cube(app, rect, room, egui::Rangef::new(rect.center().x - 200.0, rect.center().x + 200.0))
}

/// The brush's card: its size.
pub(crate) fn brush_card(app: &mut SolveApp, ctx: &egui::Context, rect: egui::Rect) {
    let mut size = radius(app);
    let label = tr!(app, "ui.plugin_cloud_brush_size").to_string();
    let room = room_for_card(app, ctx, rect);
    card(ctx, rect, room, "cloud_brush_size", |ui| {
        ui.set_width(260.0);
        ui.horizontal(|ui| {
            ui.label(label.as_str());
            ui_kit::slider(
                ui,
                &mut size,
                RADIUS,
                ui_kit::Slider { format: |v| format!("{v:.0} px"), ..Default::default() },
            );
        });
    });
    if size != radius(app) {
        app.plugin_menu.brush_radius = Some(size);
    }
}

/// The pieces card: the gap, what to select and what was found. Whether anything changed.
pub(crate) fn pieces_card(app: &SolveApp, ctx: &egui::Context, rect: egui::Rect, pieces: &mut Pieces, busy: bool) -> bool {
    let labels = [
        tr!(app, "ui.plugin_cloud_pieces_clicked").to_string(),
        tr!(app, "ui.plugin_cloud_pieces_except").to_string(),
        tr!(app, "ui.plugin_cloud_pieces_smaller").to_string(),
    ];
    let gap_label = tr!(app, "ui.plugin_cloud_pieces_gap").to_string();
    let fewer = tr!(app, "ui.plugin_cloud_pieces_fewer").to_string();
    let status = if busy {
        Some(tr!(app, "ui.plugin_cloud_pieces_busy").to_string())
    } else {
        pieces.found.map(|(total, count)| {
            tr!(app, "ui.plugin_cloud_pieces_status", total = total.to_string().as_str(), count = count.to_string().as_str()).to_string()
        })
    };
    let mut changed = false;
    let room = room_for_card(app, ctx, rect);
    card(ctx, rect, room, "cloud_pieces", |ui| {
        ui.set_width(360.0);
        if let Some(gap) = &mut pieces.gap {
            let range = (pieces.suggested / 10.0).min(*gap)..=(pieces.suggested * 30.0).max(*gap);
            ui.horizontal(|ui| {
                ui.label(gap_label.as_str());
                let options = ui_kit::Slider { format: |v| format!("{v:.3} mm"), logarithmic: true, ..Default::default() };
                changed |= ui_kit::slider(ui, gap, range, options).changed();
            });
        }
        let mut at = TAKES.iter().position(|t| *t == pieces.take).unwrap_or(0);
        let names: Vec<&str> = labels.iter().map(String::as_str).collect();
        if ui_kit::segmented(ui, &mut at, &names, ui_kit::Segments { compact: true, ..Default::default() }) {
            pieces.take = TAKES.get(at).copied().unwrap_or(Take::Clicked);
            changed = true;
        }
        if pieces.take == Take::Smaller {
            ui.horizontal(|ui| {
                ui.label(fewer.as_str());
                let options = ui_kit::Slider { format: |v| format!("{v:.0}"), logarithmic: true, integer: true, ..Default::default() };
                changed |= ui_kit::slider(ui, &mut pieces.smaller_than, 2..=100_000, options).changed();
            });
        }
        if let Some(status) = &status {
            ui.horizontal(|ui| {
                if busy {
                    ui.spinner();
                }
                ui.label(status.as_str());
            });
        }
    });
    changed
}

#[cfg(test)]
#[path = "plugin_cloud_tools_tests.rs"]
mod tests;
