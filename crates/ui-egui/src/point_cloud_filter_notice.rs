//! Says that a cloud is filtered, so that the points a filter hides are not taken for erased ones:
//! the counts the Browser's funnel shows, and a notice over the view with a button that removes
//! the filters of the shown clouds. The points are counted again only when a cloud's points,
//! placement, properties or filters change.

use std::sync::Arc;

use serde_json::json;
use solidcraft_engine::doc::ids::ObjectId;
use solidcraft_engine::doc::point_cloud::{Filter, PointCloud};

use crate::undo_merge::GestureStart;
use crate::{SolveApp, ui_kit};

/// How many points of one cloud its filters keep, and what that was counted from.
#[derive(Clone, Debug)]
pub(crate) struct Counted {
    cloud: ObjectId,
    /// The arrays counted, held so that no other can be given their addresses meanwhile.
    data: Vec<Arc<[f32]>>,
    placement: [u64; 16],
    filters: Vec<Filter>,
    pub shown: usize,
    pub total: usize,
}

/// The points of `id` its filters keep and all it has; `None` for a cloud without filters.
pub(crate) fn counts(app: &mut SolveApp, ctx: &egui::Context, id: ObjectId) -> Option<(usize, usize)> {
    let c = app.session.doc.point_clouds.iter().find(|c| c.id == id).filter(|c| !c.filters.is_empty())?;
    let known = app.tree.cloud_filtered.iter().position(|k| k.cloud == id);
    // While a range is being dragged the last count stands.
    if ctx.input(|i| i.pointer.any_down())
        && let Some(k) = known.and_then(|at| app.tree.cloud_filtered.get(at))
    {
        return Some((k.shown, k.total));
    }
    let (data, placement) = read(c);
    if let Some(k) = known.and_then(|at| app.tree.cloud_filtered.get(at))
        && same(&k.data, &data)
        && k.placement == placement
        && k.filters == c.filters
    {
        return Some((k.shown, k.total));
    }
    let filter = c.point_filter();
    let shown = (0..c.len()).filter(|&i| c.world_point(i).is_some_and(|w| filter.keeps(i, w))).count();
    let counted = Counted { cloud: id, data, placement, filters: c.filters.clone(), shown, total: c.len() };
    let result = (counted.shown, counted.total);
    match known.and_then(|at| app.tree.cloud_filtered.get_mut(at)) {
        Some(slot) => *slot = counted,
        None => app.tree.cloud_filtered.push(counted),
    }
    Some(result)
}

/// The cloud's points and properties, and its placement.
fn read(c: &PointCloud) -> (Vec<Arc<[f32]>>, [u64; 16]) {
    let mut data = vec![c.points.values().clone()];
    data.extend(c.complex.columns.iter().map(|col| col.values.0.clone()));
    (data, std::array::from_fn(|i| c.transform[i / 4][i % 4].to_bits()))
}

fn same(a: &[Arc<[f32]>], b: &[Arc<[f32]>]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(a, b)| Arc::ptr_eq(a, b))
}

/// Removes the filters of the shown clouds, as one undo step.
fn remove(app: &mut SolveApp, ids: &[ObjectId]) {
    let start = GestureStart::of(&app.session.undo);
    for id in ids {
        if let Err(error) = app.run("pointcloud.edit", json!({ "cloud": id, "filters": null })) {
            app.set_status(error, true);
            break;
        }
    }
    crate::browser::merge_cloud_undo(app, &start);
}

/// The notice over the view while a shown cloud is filtered.
pub(crate) fn show(app: &mut SolveApp, ctx: &egui::Context) {
    if app.session.doc.point_clouds.iter().all(|c| c.filters.is_empty()) {
        app.tree.cloud_filtered.clear();
        return;
    }
    if app.session.open_drawing.is_some() {
        return;
    }
    let Some(view) = app.viewport.rect else { return };
    let ids: Vec<ObjectId> =
        solidcraft_engine::view::shown_point_clouds(&app.session).filter(|c| !c.filters.is_empty()).map(|c| c.id).collect();
    if ids.is_empty() {
        return;
    }
    let mut hidden = 0;
    for id in &ids {
        if let Some((shown, total)) = counts(app, ctx, *id) {
            hidden += total.saturating_sub(shown);
        }
    }
    // The top left of what the docked panels leave of the view: the tools' cards stand at the
    // bottom, the color legends at the right and the mode's line in the middle.
    let room = crate::point_cloud_room::room(app, ctx, view);
    let room = crate::point_cloud_room::clear_of_cube(app, view, room, egui::Rangef::new(room.left(), room.left() + 320.0));
    let anchor = egui::pos2(room.left() + 8.0, room.top().max(view.top() + 40.0));
    let id = egui::Id::unique(("point_cloud_filtered", ctx.viewport_id()));
    let said = tr!(app, "ui.point_cloud_filtered.notice", count = hidden.to_string().as_str()).to_string();
    let button = tr!(app, "ui.point_cloud_filtered.remove").to_string();
    let shown = ui_kit::Container::navigation_card(ctx, id, anchor, egui::Align2::LEFT_TOP, |ui| {
        ui.vertical(|ui| {
            ui.label(said.as_str());
            ui_kit::button(ui, button.as_str(), ui_kit::Button::Small).clicked()
        })
        .inner
    });
    crate::point_cloud_room::note(ctx, crate::point_cloud_room::NOTICE, shown.response.rect);
    if shown.inner {
        remove(app, &ids);
    }
}

#[cfg(test)]
#[path = "point_cloud_filter_notice_tests.rs"]
mod tests;
