//! What the selection fields of an open plugin form hold, marked in the view: lit as a native
//! command's picks are, and outlined over the model and whatever is drawn on it, until the field
//! drops the item or the form closes. The design's selection and appearance are not touched.

use cad_values::Vec3;
use egui::{Painter, Stroke};
use solidcraft_engine::Sel;

use crate::SolveApp;
use crate::viewport::Proj;

fn hover_id() -> egui::Id {
    egui::Id::unique("plugin_pick_hover")
}

/// Every pick the open forms of this design hold, with the one the viewport is picking now.
fn picks(app: &SolveApp) -> Vec<Sel> {
    let mut all = crate::plugin_menu::form_picks(app);
    if let Some(picker) = app.dialog.as_ref().filter(|d| matches!(d.kind, crate::dialogs::Kind::PluginPick { .. })) {
        for item in picker.inputs.iter().flat_map(|i| i.items.iter()) {
            if !all.iter().any(|x| crate::selection::same_item(x, item)) {
                all.push(item.clone());
            }
        }
    }
    all
}

/// What is lit as selected. A body whose faces are picked too is left to its outline: lit whole,
/// it would hide which faces they are.
pub(crate) fn lit(app: &SolveApp) -> Vec<Sel> {
    let mut all = picks(app);
    let faced: Vec<String> = all.iter().filter_map(|s| if let Sel::Face { body, .. } = s { Some(body.clone()) } else { None }).collect();
    all.retain(|s| !matches!(s, Sel::Body { name } if faced.contains(name)));
    all
}

/// A list row under the pointer, in the form that has the viewport or in one that does not.
pub(crate) fn hover(ctx: &egui::Context, item: &Sel) {
    let frame = ctx.cumulative_frame_nr();
    ctx.data_mut(|data| data.insert_temp(hover_id(), (frame, item.clone())));
    ctx.request_repaint();
}

fn hovered(app: &SolveApp, ctx: &egui::Context) -> Option<Sel> {
    if let Some((_, item)) =
        app.dialog.as_ref().filter(|d| matches!(d.kind, crate::dialogs::Kind::PluginPick { .. })).and_then(|d| d.list_hover.as_ref())
    {
        return Some(item.clone());
    }
    let (frame, item) = ctx.data(|data| data.get_temp::<(u64, Sel)>(hover_id()))?;
    (ctx.cumulative_frame_nr().saturating_sub(frame) <= 1).then_some(item)
}

/// The lines that outline `item`: a face's boundary, a body's edges, an edge itself.
fn outline(app: &SolveApp, bodies: &[solidcraft_engine::doc::ModelBody], item: &Sel) -> Vec<Vec<Vec3>> {
    let (Sel::Face { body, .. } | Sel::Edge { body, .. } | Sel::Body { name: body }) = item else { return Vec::new() };
    let Some(found) = bodies.iter().find(|b| b.name == *body).filter(|_| crate::viewport::body_shown(app, body)) else {
        return Vec::new();
    };
    let mesh = crate::viewport::drawn_mesh(app, found);
    let wanted = |i: usize| match item {
        Sel::Face { index, .. } => mesh.edge_faces.get(i).is_some_and(|f| f.iter().any(|x| *x as usize == *index)),
        Sel::Edge { index, .. } => i == *index,
        _ => true,
    };
    mesh.edges.iter().enumerate().filter(|(i, _)| mesh.edge_pickable(*i) && wanted(*i)).map(|(_, e)| e.to_vec()).collect()
}

/// Draws the outlines over the scene, the hovered one last and stronger.
pub(crate) fn paint(app: &SolveApp, painter: &Painter, proj: &Proj) {
    let mut items = picks(app);
    if items.is_empty() {
        return;
    }
    // Cut at this view's rectangle: a half of a split window draws nothing over the other.
    let painter = &painter.with_clip_rect(proj.rect);
    let hovered = hovered(app, painter.ctx());
    let is_hovered = |item: &Sel| hovered.as_ref().is_some_and(|h| crate::selection::same_item(h, item));
    items.sort_by_key(|item| is_hovered(item));
    let t = solidcraft_theme::Tokens::get();
    let world = crate::open_meshing::shown_world(app);
    // A body's own outline is thin, so that the faces picked on it stand out.
    for item in &items {
        let (core, width) = match item {
            _ if is_hovered(item) => (t.hover_edge, 4.0),
            Sel::Body { .. } => (t.sel_edge, 1.5),
            _ => (t.sel_edge, 2.5),
        };
        for line in outline(app, &world.bodies, item) {
            let points: Vec<egui::Pos2> = line.iter().filter_map(|p| proj.to_screen(*p)).collect();
            if points.len() < 2 {
                continue;
            }
            painter.add(egui::Shape::line(points.clone(), Stroke::new(width + 2.0, t.hover_edge_halo)));
            painter.add(egui::Shape::line(points, Stroke::new(width, core)));
        }
    }
}

#[cfg(test)]
#[path = "plugin_pick_highlight_tests.rs"]
mod tests;
