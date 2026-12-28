//! Viewport clicks and drags on point clouds, forwarded to a plugin entry.
//!
//! An entry whose input schema says `"x-solidcraft-cloud-pick": true` takes them. Pressing its
//! button starts the mode; pressing it again, Esc, another design tab, a tool or a dialog ends it.
//! While it lasts, each primary click on a shown cloud point runs the entry with
//! `{"pick": {"cloud", "point_index", "point", "screen", "view"}}`: the cloud's id, the point's
//! index in it, its world position in mm, and the click and view size in logical pixels from the
//! view's top left. A plugin gets no click outside the mode the user started. A `status` string in
//! the entry's result is shown in the status bar.
//!
//! An entry that says `"x-solidcraft-cloud-area": true` takes an area; `"rectangle"`, `"polygon"`
//! or `"freehand"` names how it is drawn. In a polygon clicks place its corners (Enter, a click on
//! the first corner or a double click closes it, Backspace takes the last one back); a rectangle and
//! a freehand outline are dragged and close when released. The entry then runs with
//! `{"area": {"clouds", "view", "polygon", "op"}}`: the shown clouds' ids, the row-major
//! view-projection from design mm to normalized device coordinates, the outline in those
//! coordinates, as `pointcloud.select` takes them, and `"add"` with Shift held, `"subtract"` with
//! Ctrl, else `"replace"`. Orbiting or zooming drops an open outline.
//!
//! `"brush"` paints instead: a drag (or a click) adds what it covers to the selection, or takes it
//! out with Ctrl, a bar sets its size, and the entry runs with `{"area": {"clouds", "view", "path",
//! "radius", "size", "op"}}` ([`crate::plugin_cloud_tools`]).
//!
//! An entry that says `"x-solidcraft-cloud-pieces": true` finds loose pieces: a card under the view
//! sets the gap and what to select, a click takes a point's piece, and each change runs the entry
//! with `{"pieces": {...}}`.
//!
//! While Space is held the left button moves the view, and no tool here takes it.
//!
//! The points `pointcloud.select` picked are highlighted over the view, in the mode or out of it.
//!
//! A pick entry's result may also carry `pairs`, a list of `{"label", "text", "worst"?}` listed along
//! the divider of the split, the one with `"worst": true` highlighted, each click on one running the
//! entry with `{"remove_pair": index}`, and
//! `preview`, `{"cloud", "matrix"}` or null: that cloud is drawn in another color at that placement
//! over the other half, without moving it in the design.
//!
//! An entry that declares a `sides` parameter also gets, with its start and each pick, the ids
//! of the two shown clouds, the one of the left half first.
//!
//! In a temporary mode, Esc runs the entry named by `"x-solidcraft-cloud-escape"` while the pick
//! mode shows markers, and leaves the temporary mode only once there are none. With the pick mode
//! off, the temporary mode still knows how many markers were last listed and does the same. The
//! entry must succeed with no pick to remove too, and answer with an empty `markers`.
//!
//! Starting a pick entry also runs it once with `{"start": true}`. With exactly two clouds shown in
//! a single view, the mode splits it into two side by side, one cloud each, with their own cameras;
//! ending the mode puts the single view back. An entry's result may carry `markers`, a list of
//! `{"cloud", "point", "label"}` drawn over the view until the mode ends, and `"done": true`, which
//! ends the mode.
//!
//! An entry that says `"x-solidcraft-cloud-drag": true` moves clouds instead. In its mode a left
//! drag that starts on a cloud point moves that cloud in the view's plane, and with Shift turns it
//! about the view direction through the middle of its box. The view shows the move as it is made;
//! the release runs the entry with `{"drag": {"cloud", "matrix", "with"}}`, the cloud's new placement as
//! `pointcloud.edit` takes it. The host changes nothing itself.

use cad_geom::det::DetMath;
use cad_values::Vec3;
use serde_json::{Value, json};
use solidcraft_engine::Sel;
use solidcraft_engine::doc::ids::ObjectId;
use solidcraft_engine::doc::{Mat, mat_mul};
use solidcraft_engine::geom::Aabb3;
use solidcraft_engine::geom::prelude::*;
use solidcraft_engine::plugin::Entry;

use solidcraft_views::{CameraLinkMode, Preset, ViewKind};

use crate::SolveApp;
use crate::plugin_menu::Listed;
use crate::viewport::{Hit, Proj};

/// The most characters of an entry's `status` the status bar takes.
const STATUS_CHARS: usize = 240;
/// The most markers one result draws, the most characters of a label, and the most pairs listed with
/// the most characters of each.
const MARKERS: usize = 40;
const LABEL_CHARS: usize = 3;
const PAIRS: usize = 20;
const PAIR_CHARS: usize = 12;
/// The most corners of an outline, the pixels between two of a freehand one, and how near the
/// first corner or the last one a click closes the polygon.
const OUTLINE_CORNERS: usize = 2000;
const STROKE_STEP: f32 = 3.0;
const CLOSE_AT: f32 = 8.0;

#[derive(Debug)]
pub(crate) struct CloudPick {
    plugin: String,
    approval: String,
    entry: String,
    title: String,
    session: u64,
    /// The queued runs whose replies are still to come.
    waiting: Vec<u64>,
    /// Whether the entry moves clouds, rather than picking points.
    drags: bool,
    drag: Option<Drag>,
    markers: Vec<Marker>,
    /// The pairs listed along the divider, and the placement to show a cloud at, both the entry's.
    pairs: Vec<(String, String, bool)>,
    preview: Option<(ObjectId, Mat)>,
    split: Option<Split>,
    /// The two clouds a picking mode draws each in its own color, the left half's first.
    tinted: Option<[ObjectId; 2]>,
    /// Whether the entry declares a `sides` parameter: the two clouds shown, the one left of the
    /// divider first, sent with its start and its picks.
    takes_sides: bool,
    /// The entry Esc runs in a temporary mode while there are markers, taking the last pick back.
    escape: Option<String>,
    /// How the entry's areas are drawn, for one that takes them, and the outline being drawn.
    areas: Option<&'static str>,
    outline: Option<Outline>,
    /// A picking mode takes the Browser and the orbit gizmo off the screen. Kept here only, so
    /// neither the preferences nor the remembered layout ever learn of it.
    hide_browser: bool,
    hide_gizmo: bool,
    /// The plugin workspace the mode started in: leaving it ends the mode.
    workspace: Option<String>,
    /// The keys held, as of the last frame: they say what an area does to the selection.
    modifiers: egui::Modifiers,
    /// Space was held, which moves the view: no click or drag is the mode's.
    space: bool,
    /// The brush of a brush entry, and the panel of a pieces entry.
    pub(crate) brush: crate::plugin_cloud_tools::Brush,
    pub(crate) pieces: Option<crate::plugin_cloud_tools::Pieces>,
}

#[derive(Debug)]
struct Outline {
    corners: Vec<egui::Pos2>,
    /// The view it was started in: moving the view leaves it behind.
    view: [f64; 16],
    rect: egui::Rect,
    /// Drawn freehand by a drag now under way.
    stroke: bool,
}

#[derive(Debug)]
struct Marker {
    cloud: ObjectId,
    point: Vec3,
    label: String,
}

/// The two views the mode made of one: which cloud each shows.
#[derive(Debug)]
struct Split {
    panes: [(u64, ObjectId); 2],
    link: CameraLinkMode,
    /// The panes are still to be framed on their clouds.
    unframed: bool,
}

#[derive(Debug)]
struct Drag {
    cloud: ObjectId,
    start: Mat,
    now: Mat,
    /// The motion so far, and the other clouds it carries, where they started.
    step: Mat,
    others: Vec<(ObjectId, Mat)>,
    /// The grabbed point, and the view direction through it.
    grab: Vec3,
    normal: Vec3,
    /// The middle of the cloud's box, which a turn goes through.
    center: Vec3,
    press: egui::Pos2,
    /// The release queued the entry: the preview stays until its reply.
    sent: bool,
}

pub(crate) fn toggle(app: &mut SolveApp, plugin: &Listed, entry: &Entry) {
    if app.plugin_menu.cloud_pick.as_ref().is_some_and(|p| p.plugin == plugin.id && p.entry == entry.name) {
        end(app);
        return;
    }
    if app.tool.is_some() || app.dialog.is_some() {
        app.set_status(tr!(app, "ui.plugin_dialog_finish_tool").to_owned(), true);
        return;
    }
    let title = crate::plugin_menu::command_title(plugin, entry);
    let drags = entry.drags_clouds();
    let areas = entry.cloud_area_shape();
    let pieces = entry.takes_cloud_pieces();
    // A mode that only picks points takes the screen for itself.
    let points = !drags && areas.is_none() && !pieces;
    let start = if pieces {
        tr!(app, "ui.plugin_cloud_pieces_start", name = title.as_str())
    } else if areas.is_some() {
        match areas {
            Some("rectangle") => tr!(app, "ui.plugin_cloud_rectangle_start", name = title.as_str()),
            Some("polygon") => tr!(app, "ui.plugin_cloud_polygon_start", name = title.as_str()),
            Some("freehand") => tr!(app, "ui.plugin_cloud_freehand_start", name = title.as_str()),
            Some("brush") => tr!(app, "ui.plugin_cloud_brush_start", name = title.as_str()),
            _ => tr!(app, "ui.plugin_cloud_area_start", name = title.as_str()),
        }
    } else if drags {
        tr!(app, "ui.plugin_cloud_move_start", name = title.as_str())
    } else {
        tr!(app, "ui.plugin_cloud_pick_start", name = title.as_str())
    };
    end(app);
    app.set_status(start, false);
    app.plugin_menu.cloud_pick = Some(CloudPick {
        plugin: plugin.id.clone(),
        approval: plugin.approval.clone(),
        entry: entry.name.clone(),
        title,
        session: app.session.uid,
        waiting: Vec::new(),
        drags,
        drag: None,
        markers: Vec::new(),
        pairs: Vec::new(),
        preview: None,
        split: None,
        tinted: None,
        takes_sides: entry.input_schema["properties"]["sides"].is_object(),
        escape: entry.input_schema["x-solidcraft-cloud-escape"]
            .as_str()
            .filter(|name| plugin.entries.iter().any(|e| e.name == *name))
            .map(str::to_owned),
        areas,
        outline: None,
        hide_browser: points,
        hide_gizmo: points,
        workspace: crate::plugin_workspaces::active_id(app).map(str::to_owned),
        modifiers: egui::Modifiers::NONE,
        space: false,
        brush: Default::default(),
        pieces: pieces.then(Default::default),
    });
    if pieces {
        send_pieces(app);
    }
    if points {
        let shown: Vec<ObjectId> = solidcraft_engine::view::shown_point_clouds(&app.session).map(|c| c.id).collect();
        let split = split(app);
        if let Some(pick) = &mut app.plugin_menu.cloud_pick {
            pick.tinted = <[ObjectId; 2]>::try_from(shown).ok();
            pick.split = split;
        }
        let params = with_sides(app, json!({"start": true}));
        queue(app, params);
    }
}

/// Shows the two shown clouds side by side, when there are two and the design has one view.
fn split(app: &mut SolveApp) -> Option<Split> {
    let clouds: Vec<ObjectId> = solidcraft_engine::view::shown_point_clouds(&app.session).map(|c| c.id).collect();
    let [first_cloud, second_cloud] = clouds[..] else { return None };
    if app.docs.views.len() != 1 || app.docs.views.active().kind != ViewKind::Model {
        return None;
    }
    let first = app.docs.views.active().id;
    let second = crate::documents::view_duplicate(app, first)?;
    let link = app.docs.views.camera_link();
    crate::documents::change_views(app, |views| {
        views.activate(first);
        views.set_camera_link(CameraLinkMode::Off);
        views.set_layout(Preset::SideBySide)
    });
    Some(Split { panes: [(first, first_cloud), (second, second_cloud)], link, unframed: true })
}

/// Whether the mode of the entry `entry` of the plugin `plugin` is on in the design shown: its
/// button shows pressed.
pub(crate) fn active(app: &SolveApp, plugin: &str, entry: &str) -> bool {
    app.plugin_menu.cloud_pick.as_ref().is_some_and(|p| p.session == app.session.uid && p.plugin == plugin && p.entry == entry)
}

/// Whether the window is split between the two clouds of a pick mode.
pub(crate) fn splits(app: &SolveApp) -> bool {
    app.plugin_menu.cloud_pick.as_ref().is_some_and(|p| p.split.is_some() && p.session == app.session.uid)
}

/// Whether the view being drawn or picked in leaves `cloud` to the other one.
pub(crate) fn hidden_in_view(app: &SolveApp, cloud: ObjectId) -> bool {
    let Some(pick) = app.plugin_menu.cloud_pick.as_ref().filter(|p| p.session == app.session.uid) else { return false };
    let Some(split) = &pick.split else { return false };
    let view = app.viewport.compass_view.unwrap_or_else(|| app.docs.views.active().id);
    split.panes.iter().any(|(pane, shown)| *pane == view && *shown != cloud)
}

/// The picking mode on the design shown.
fn current(app: &SolveApp) -> Option<&CloudPick> {
    app.plugin_menu.cloud_pick.as_ref().filter(|p| p.session == app.session.uid)
}

/// Whether a picking mode keeps the Browser off the screen.
pub(crate) fn hides_browser(app: &SolveApp) -> bool {
    crate::plugin_mode::current(app).map_or_else(|| current(app).is_some_and(|p| p.hide_browser), |m| m.hide_browser)
}

/// Whether a picking mode keeps the orbit gizmo off the views.
pub(crate) fn hides_gizmo(app: &SolveApp) -> bool {
    crate::plugin_mode::current(app).map_or_else(|| current(app).is_some_and(|p| p.hide_gizmo), |m| m.hide_gizmo)
}

/// Whether an outline is being drawn, which Esc drops first.
pub(crate) fn drawing(app: &SolveApp) -> bool {
    current(app).is_some_and(|p| p.outline.is_some() || p.brush.painting())
}

/// Whether the brush is on, with its card: `+` and `-` then size it instead of zooming.
pub(crate) fn brush_active(app: &SolveApp) -> bool {
    app.tool.is_none() && app.dialog.is_none() && current(app).is_some_and(|p| p.areas == Some("brush"))
}

/// Bring the Browser (`at[0]`) or the orbit gizmo (`at[1]`) back, or take it off again, for the
/// mode that hides it.
pub(crate) fn toggle_hidden(app: &mut SolveApp, at: [bool; 2]) {
    if let Some(mode) = app.plugin_menu.mode.as_mut().filter(|m| m.session == app.session.uid) {
        mode.hide_browser ^= at[0];
        mode.hide_gizmo ^= at[1];
    } else if let Some(pick) = &mut app.plugin_menu.cloud_pick {
        pick.hide_browser ^= at[0];
        pick.hide_gizmo ^= at[1];
    }
}

/// The buttons of a picking mode that bring the Browser and the orbit gizmo back, under the name
/// of the left half: clear of the Browser and of the gizmo's corners.
fn view_buttons(rect: egui::Rect) -> [egui::Rect; 2] {
    let size = egui::vec2(118.0, 20.0);
    let top = rect.top() + 30.0;
    [rect.center().x - size.x - 3.0, rect.center().x + 3.0].map(|x| egui::Rect::from_min_size(egui::pos2(x, top), size))
}

/// The colors the two clouds of a picking mode are drawn in, the left half's first.
pub(crate) const TINTS: [[f32; 3]; 2] = [[0.12, 0.55, 0.95], [1.0, 0.55, 0.08]];

/// The color a picking mode draws `cloud` in, when it is one of its two.
pub(crate) fn tint(app: &SolveApp, cloud: ObjectId) -> Option<[f32; 3]> {
    let pick = app.plugin_menu.cloud_pick.as_ref().filter(|p| p.session == app.session.uid)?;
    let k = pick.tinted?.iter().position(|id| *id == cloud)?;
    TINTS.get(k).copied()
}

/// Frames each pane on its cloud.
fn frame(app: &mut SolveApp, panes: [(u64, ObjectId); 2]) {
    for (view, cloud) in panes {
        let mut bounds = Aabb3::EMPTY;
        if let Some(found) = app.session.doc.point_clouds.iter().find(|c| c.id == cloud) {
            for corner in found.world_corners().into_iter().flatten() {
                bounds.add(corner);
            }
        }
        if !bounds.is_empty() {
            // Aimed at the cloud's middle outright: `frame_bounds` fits into the last drawn layout,
            // which may be the other pane's.
            crate::documents::with_view_look(app, view, |app| {
                (app.pending_fit, app.cam_anim) = (None, None);
                let fov = app.cam.fov;
                app.cam.fov = app.view_fov();
                app.cam.fit(&solidcraft_engine::render::view_bounds(&bounds));
                app.cam.fov = fov;
            });
        }
    }
}

/// Draws the mode's markers over the view, numbered and colored by pair.
pub(crate) fn paint(app: &SolveApp, painter: &egui::Painter, proj: &Proj) {
    // Cut at this view's rectangle, as the points are: a mark past the divider of a split window
    // must not show over the other half.
    let painter = &painter.with_clip_rect(proj.rect);
    paint_selection(app, painter, proj);
    crate::point_cloud_fit_ui::paint(app, painter, proj);
    let Some(pick) = app.plugin_menu.cloud_pick.as_ref().filter(|p| p.session == app.session.uid) else { return };
    const COLORS: [egui::Color32; 3] =
        [egui::Color32::from_rgb(220, 40, 40), egui::Color32::from_rgb(20, 150, 60), egui::Color32::from_rgb(130, 60, 200)];
    if let Some(outline) = pick.outline.as_ref().filter(|o| o.rect == proj.rect && o.view == view_of(proj)) {
        let line = egui::Stroke::new(1.5, egui::Color32::from_rgb(220, 40, 40));
        painter.add(egui::Shape::line(outline.corners.clone(), line));
        // The side still to be closed, fainter.
        if let (Some(first), Some(last)) = (outline.corners.first(), outline.corners.last()) {
            painter.extend(egui::Shape::dashed_line(&[*last, *first], line, 4.0, 4.0));
        }
        if !outline.stroke && pick.areas != Some("rectangle") {
            for at in &outline.corners {
                painter.circle_filled(*at, 2.5, line.color);
            }
        }
    }
    if let Some(shape) = pick.areas {
        let count = app.session.cloud_selection.count(&app.session.doc.point_clouds).to_string();
        let count = count.as_str();
        let text = match shape {
            "rectangle" => tr!(app, "ui.plugin_cloud_rectangle_mode", count = count),
            "polygon" => tr!(app, "ui.plugin_cloud_polygon_mode", count = count),
            "freehand" => tr!(app, "ui.plugin_cloud_freehand_mode", count = count),
            "brush" => tr!(app, "ui.plugin_cloud_brush_mode", count = count),
            _ => tr!(app, "ui.plugin_cloud_area_mode", count = count),
        };
        let at = egui::pos2(proj.rect.center().x, proj.rect.top() + 14.0);
        let font = egui::FontId::proportional(solidcraft_theme::Tokens::get().font_body);
        let galley = painter.layout_no_wrap(text.to_string(), font, egui::Color32::WHITE);
        let frame = egui::Rect::from_center_size(at, galley.size() + egui::vec2(16.0, 8.0));
        painter.rect_filled(frame, 4.0, egui::Color32::from_black_alpha(190));
        painter.galley(frame.min + egui::vec2(8.0, 4.0), galley, egui::Color32::WHITE);
    }
    if pick.areas == Some("brush") {
        crate::plugin_cloud_tools::paint(app, &pick.brush, painter, proj);
    }
    paint_split(app, painter, proj, pick);
    for marker in pick.markers.iter().filter(|m| !hidden_in_view(app, m.cloud)) {
        let Some(at) = proj.to_screen(marker.point) else { continue };
        let color = marker.label.parse::<usize>().ok().and_then(|n| COLORS.get(n.wrapping_sub(1) % COLORS.len())).unwrap_or(&COLORS[0]);
        // A ring on the point, its number beside it, so the point itself stays in sight.
        let tag = at + egui::vec2(13.0, -13.0);
        painter.circle_stroke(at, 5.0, egui::Stroke::new(3.5, egui::Color32::WHITE));
        painter.circle_stroke(at, 5.0, egui::Stroke::new(2.0, *color));
        painter.line_segment([at + egui::vec2(4.0, -4.0), tag], egui::Stroke::new(1.5, *color));
        painter.circle(tag, 9.0, *color, egui::Stroke::new(1.5, egui::Color32::WHITE));
        painter.text(
            tag,
            egui::Align2::CENTER_CENTER,
            &marker.label,
            egui::FontId::proportional(solidcraft_theme::Tokens::get().font_small),
            egui::Color32::WHITE,
        );
    }
}

/// The color selected points are drawn in.
pub(crate) const SELECTED: egui::Color32 = egui::Color32::from_rgb(255, 196, 0);
/// The most dots the selection highlight draws.
const HIGHLIGHT: usize = 100_000;

/// Draws the selected points of the shown clouds over the view.
fn paint_selection(app: &SolveApp, painter: &egui::Painter, proj: &Proj) {
    // The distances a fit shows must not be painted over.
    if crate::point_cloud_fit_ui::shows_distances(app) {
        return;
    }
    let step = app.session.cloud_selection.count(&app.session.doc.point_clouds) / HIGHLIGHT + 1;
    let mut mesh = egui::Mesh::default();
    for c in solidcraft_engine::view::shown_point_clouds(&app.session).filter(|c| !hidden_in_view(app, c.id)) {
        let Some(selected) = app.session.cloud_selection.of(c) else { continue };
        let size = c.point_size.clamp(2.0, 6.0) as f32 + 1.0;
        for (k, _) in selected.marked.iter().enumerate().filter(|(_, m)| **m).step_by(step) {
            if let Some(at) = c.world_point(k).and_then(|p| proj.to_screen(p))
                && proj.rect.contains(at)
            {
                mesh.add_colored_rect(egui::Rect::from_center_size(at, egui::vec2(size, size)), SELECTED);
            }
        }
    }
    if !mesh.is_empty() {
        painter.add(egui::Shape::mesh(mesh));
    }
}

/// Takes the markers and the end of the mode from the reply of the mode's entry or of another of
/// its plugin's entries.
pub(crate) fn absorb(app: &mut SolveApp, reply: &Value) {
    if reply["ok"] != json!(true) {
        return;
    }
    let result = &reply["result"]["result"];
    if let Some(markers) = result["markers"].as_array() {
        crate::plugin_mode::note_picks(app, markers.len());
    }
    let Some(pick) = &mut app.plugin_menu.cloud_pick else { return };
    if pick.session != app.session.uid {
        return;
    }
    if let Some(markers) = result["markers"].as_array() {
        pick.markers = markers.iter().take(MARKERS).filter_map(marker).collect();
    }
    if let Some(pairs) = result["pairs"].as_array() {
        pick.pairs = pairs.iter().take(PAIRS).filter_map(pair).collect();
    }
    if let Some(preview) = result.get("preview") {
        pick.preview = placement(preview);
    }
    if let Some(pieces) = &mut pick.pieces {
        pieces.absorb(&result["pieces"]);
    }
    if result["done"] == json!(true) {
        end(app);
    }
}

fn pair(value: &Value) -> Option<(String, String, bool)> {
    let text = |key: &str, most: usize| value[key].as_str().map(|s| s.chars().filter(|c| !c.is_control()).take(most).collect::<String>());
    Some((text("label", LABEL_CHARS)?, text("text", PAIR_CHARS)?, value["worst"] == json!(true)))
}

/// A cloud and where to show it: `{"cloud", "matrix": [12 numbers, row-major 3x4]}`.
fn placement(value: &Value) -> Option<(ObjectId, Mat)> {
    let cloud = serde_json::from_value(value["cloud"].clone()).ok()?;
    let rows = serde_json::from_value::<[f64; 12]>(value["matrix"].clone()).ok().filter(|m| m.iter().all(|v| v.is_finite()))?;
    // The design's matrices are stored by columns.
    let mut m = solidcraft_engine::doc::IDENTITY;
    for (column, values) in m.iter_mut().enumerate() {
        for (row, value) in values.iter_mut().enumerate().take(3) {
            *value = rows[row * 4 + column];
        }
    }
    Some((cloud, m))
}

/// The cloud the view being drawn shows at the previewed placement: in a split, in the half that
/// shows the other cloud.
pub(crate) fn ghost(app: &SolveApp) -> Option<(ObjectId, Mat)> {
    let pick = app.plugin_menu.cloud_pick.as_ref().filter(|p| p.session == app.session.uid)?;
    let (cloud, matrix) = pick.preview?;
    (pick.split.is_none() || hidden_in_view(app, cloud)).then_some((cloud, matrix))
}

/// Where the `index`th of `count` pair tags sits, against the divider at the right of `rect`.
fn pair_tag(rect: egui::Rect, index: usize, count: usize) -> egui::Rect {
    let size = egui::vec2(104.0, 20.0);
    let top = rect.center().y - count as f32 * (size.y + 4.0) * 0.5;
    egui::Rect::from_min_size(egui::pos2(rect.right() - size.x - 2.0, top + index as f32 * (size.y + 4.0)), size)
}

/// Whether the view being drawn is the half left of the divider.
fn left_half(app: &SolveApp, pick: &CloudPick) -> bool {
    let view = app.viewport.compass_view.unwrap_or_else(|| app.docs.views.active().id);
    pick.split.as_ref().is_none_or(|s| s.panes[0].0 == view)
}

/// Each half's cloud name, and the pairs along the divider.
fn paint_split(app: &SolveApp, painter: &egui::Painter, proj: &Proj, pick: &CloudPick) {
    let tag = |frame: egui::Rect, fill: egui::Color32, text: &str| {
        painter.rect_filled(frame, 4.0, fill);
        painter.text(
            frame.center(),
            egui::Align2::CENTER_CENTER,
            text,
            egui::FontId::proportional(solidcraft_theme::Tokens::get().font_small),
            egui::Color32::WHITE,
        );
    };
    if let Some(split) = &pick.split {
        let view = app.viewport.compass_view.unwrap_or_else(|| app.docs.views.active().id);
        let shown = split.panes.iter().find(|(pane, _)| *pane == view).map(|(_, cloud)| *cloud);
        if let Some(cloud) = app.session.doc.point_clouds.iter().find(|c| Some(c.id) == shown) {
            let name: String = cloud.name.chars().take(60).collect();
            let width = 24.0 + name.chars().count() as f32 * 7.5;
            let frame = egui::Rect::from_center_size(egui::pos2(proj.rect.center().x, proj.rect.top() + 14.0), egui::vec2(width, 20.0));
            let fill = tint(app, cloud.id).map_or(egui::Color32::from_black_alpha(190), |c| {
                // Darker than the cloud, so that the white name reads on it.
                let [r, g, b] = c.map(|v| (v * 0.6 * 255.0) as u8);
                crate::theme::model_color([r, g, b])
            });
            tag(frame, fill, &name);
        }
    }
    // In a temporary mode these are on its ribbon, not over the view.
    if left_half(app, pick) && !pick.drags && pick.areas.is_none() && pick.pieces.is_none() && app.plugin_menu.mode.is_none() {
        let [browser, gizmo] = view_buttons(proj.rect);
        let browser_text = if hides_browser(app) { tr!(app, "ui.plugin_cloud_show_browser") } else { tr!(app, "ui.plugin_cloud_hide_browser") };
        let gizmo_text = if hides_gizmo(app) { tr!(app, "ui.plugin_cloud_show_gizmo") } else { tr!(app, "ui.plugin_cloud_hide_gizmo") };
        tag(browser, egui::Color32::from_black_alpha(190), browser_text);
        tag(gizmo, egui::Color32::from_black_alpha(190), gizmo_text);
    }
    if left_half(app, pick) {
        for (i, (label, text, worst)) in pick.pairs.iter().enumerate() {
            let fill = if *worst { crate::theme::model_color([200, 70, 20]) } else { egui::Color32::from_black_alpha(190) };
            tag(pair_tag(proj.rect, i, pick.pairs.len()), fill, &format!("{label}:  {text}  \u{d7}"));
        }
    }
}

fn marker(value: &Value) -> Option<Marker> {
    let cloud = serde_json::from_value(value["cloud"].clone()).ok()?;
    let [x, y, z] = serde_json::from_value::<[f64; 3]>(value["point"].clone()).ok()?;
    let label = value["label"].as_str()?.chars().filter(|c| !c.is_control()).take(LABEL_CHARS).collect();
    [x, y, z].iter().all(|v| v.is_finite()).then(|| Marker { cloud, point: Vec3::new(x, y, z), label })
}

pub(crate) fn end(app: &mut SolveApp) {
    if let Some(pick) = app.plugin_menu.cloud_pick.take() {
        if pick.session == app.session.uid {
            crate::plugin_mode::keep_picks(app, &pick.plugin, pick.escape.clone(), pick.markers.len(), &pick.waiting);
        }
        // The views of another design are not at hand; it keeps both, each showing every cloud.
        if let Some(split) = pick.split.filter(|_| pick.session == app.session.uid) {
            let [(first, _), (second, _)] = split.panes;
            crate::documents::change_views(app, |views| {
                views.activate(first);
                views.untile();
                views.set_camera_link(split.link);
            });
            crate::documents::view_close(app, second);
        }
        app.set_status(tr!(app, "ui.plugin_cloud_pick_end", name = pick.title.as_str()), false);
    }
}

/// The steps an Esc takes before it ends a mode, one a press: first the outline being drawn,
/// then the selected cloud points, whether or not a selection tool is on. Returns whether it
/// took one. A tool, a dialog, a menu or a text field has the key before this.
pub(crate) fn step_back_on_escape(app: &mut SolveApp, ctx: &egui::Context) -> bool {
    if app.tool.is_some() || app.dialog.is_some() || app.home.open || !ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
        return false;
    }
    if drawing(app) {
        if let Some(pick) = &mut app.plugin_menu.cloud_pick {
            pick.outline = None;
            pick.brush.cancel();
        }
    } else if app.session.cloud_selection.count(&app.session.doc.point_clouds) > 0 {
        // As Clear Selection does.
        if let Err(error) = app.run("pointcloud.select", json!({ "clear": true })) {
            app.set_status(error, true);
        }
    } else {
        return false;
    }
    app.esc_handled = true;
    app.last_escape = None;
    true
}

/// In a temporary mode, a held Esc acts once: a repeat of the key is swallowed. Returns whether
/// this frame's Esc was only that.
pub(crate) fn held_escape(app: &mut SolveApp, ctx: &egui::Context) -> bool {
    let repeated = |i: &egui::InputState| {
        let fresh = i.events.iter().any(|e| matches!(e, egui::Event::Key { key: egui::Key::Escape, pressed: true, repeat: false, .. }));
        i.key_pressed(egui::Key::Escape) && !fresh
    };
    if crate::plugin_mode::current(app).is_none() || !ctx.input(repeated) {
        return false;
    }
    app.esc_handled = true;
    app.last_escape = None;
    true
}

/// In a temporary mode, Esc takes back the last pick while there is one, as the entry the picking
/// entry names does. While a run of the mode is still going it does nothing, so that one pick is
/// never taken back twice and the mode is not left under an unanswered click. Returns whether
/// Esc was taken.
pub(crate) fn take_back_on_escape(app: &mut SolveApp, ctx: &egui::Context) -> bool {
    if app.tool.is_some() || app.dialog.is_some() || app.home.open || !ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
        return false;
    }
    if crate::plugin_mode::current(app).is_none() {
        return false;
    }
    let pick = app.plugin_menu.cloud_pick.as_ref().filter(|p| p.session == app.session.uid);
    if let Some((pick, entry)) = pick.and_then(|p| Some((p, p.escape.clone()?))) {
        if pick.waiting.is_empty() {
            if pick.markers.is_empty() {
                return false;
            }
            queue_entry(app, &entry, json!({}));
        }
    } else if !crate::plugin_mode::take_back(app) {
        // Pick Points is off, or another tool is on, and no pick is left.
        return false;
    }
    app.esc_handled = true;
    app.last_escape = None;
    true
}

/// How many markers the mode shows and how many runs it awaits.
#[cfg(test)]
pub(crate) fn pending(app: &SolveApp) -> (usize, usize) {
    app.plugin_menu.cloud_pick.as_ref().map_or((0, 0), |p| (p.markers.len(), p.waiting.len()))
}

/// Makes the mode await a run that never answers.
#[cfg(test)]
pub(crate) fn hold(app: &mut SolveApp) {
    if let Some(pick) = &mut app.plugin_menu.cloud_pick {
        pick.waiting.push(u64::MAX);
    }
}

/// Ends the mode on Esc. Returns whether it did.
pub(crate) fn cancel_on_escape(app: &mut SolveApp, ctx: &egui::Context) -> bool {
    if app.plugin_menu.cloud_pick.is_none() || app.tool.is_some() || app.dialog.is_some() || !ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
        return false;
    }
    end(app);
    app.esc_handled = true;
    app.last_escape = None;
    true
}

/// Ends the mode when something else takes the viewport.
pub(crate) fn tick(app: &mut SolveApp, ctx: &egui::Context) {
    // What the window shows says what is in front, for a selection of visible points only.
    if let Some(rect) = app.viewport.rect {
        app.session.cloud_view = Some(view_of(&crate::viewport::projection(app, rect)));
    }
    if let Some(pick) = &mut app.plugin_menu.cloud_pick {
        pick.modifiers = ctx.input(|i| i.modifiers);
        pick.space = ctx.input(|i| i.key_down(egui::Key::Space));
        let idle = pick.waiting.is_empty();
        if let Some(pieces) = pick.pieces.as_mut().filter(|_| pick.session == app.session.uid) {
            pieces.check(&app.session.doc.point_clouds, app.session.cloud_selection.revision, idle);
        }
    }
    let Some(pick) = &app.plugin_menu.cloud_pick else { return };
    let enabled = crate::plugins::enabled(app, &pick.plugin);
    if pick.outline.is_some() && app.tool.is_none() && app.dialog.is_none() {
        let (enter, back) =
            ctx.input_mut(|i| (i.consume_key(egui::Modifiers::NONE, egui::Key::Enter), i.consume_key(egui::Modifiers::NONE, egui::Key::Backspace)));
        // Esc is `toolbar::shortcuts`'s: it knows what else owns the key.
        if back && let Some(outline) = app.plugin_menu.cloud_pick.as_mut().and_then(|p| p.outline.as_mut()) {
            outline.corners.pop();
        } else if enter {
            finish_area(app);
        }
    }
    let Some(pick) = &app.plugin_menu.cloud_pick else { return };
    // Closing a pane or changing the layout ends a split mode.
    let unsplit = pick.session == app.session.uid
        && pick.split.as_ref().is_some_and(|s| !app.docs.views.is_tiled() || s.panes.iter().any(|(v, _)| app.docs.views.get(*v).is_none()));
    let left = pick.workspace.as_deref() != crate::plugin_workspaces::active_id(app);
    if unsplit || left || !enabled || pick.session != app.session.uid || app.tool.is_some() || app.dialog.is_some() {
        end(app);
        return;
    }
    // Framed once both panes are drawn: before that the view still has the whole width.
    let drawn = !app.viewport.cards.is_empty();
    if let Some(panes) = app
        .plugin_menu
        .cloud_pick
        .as_mut()
        .and_then(|p| p.split.as_mut())
        .filter(|_| drawn)
        .and_then(|s| std::mem::take(&mut s.unframed).then_some(s.panes))
    {
        frame(app, panes);
    }
    if let (Some(rect), Some(at)) = (app.viewport.rect, ctx.pointer_hover_pos())
        && rect.contains(at)
        && !app.plugin_menu.cloud_pick.as_ref().is_some_and(|p| p.space)
    {
        ctx.set_cursor_icon(egui::CursorIcon::Crosshair);
    }
    cards(app, ctx);
}

/// Takes a primary click in the view while the mode is on. Returns whether it did: a click that
/// misses every cloud is taken too, so picking never changes the selection by accident.
pub(crate) fn click(app: &mut SolveApp, proj: &Proj, pos: egui::Pos2, hits: &[Hit]) -> bool {
    let Some(pick) = &app.plugin_menu.cloud_pick else { return false };
    if pick.session != app.session.uid || app.tool.is_some() || app.dialog.is_some() {
        return false;
    }
    // A click while Space holds the view is navigation's.
    if pick.drags || pick.space {
        return true;
    }
    if pick.areas == Some("brush") {
        dab(app, proj, pos);
        return true;
    }
    if pick.areas.is_some() {
        corner(app, proj, pos);
        return true;
    }
    if left_half(app, pick) && app.plugin_menu.mode.is_none() {
        let at = view_buttons(proj.rect).map(|button| button.contains(pos));
        if at != [false; 2] {
            toggle_hidden(app, at);
            return true;
        }
    }
    let Some(pick) = &app.plugin_menu.cloud_pick else { return false };
    // A tag on the divider takes its pair out.
    if left_half(app, pick)
        && let Some(index) = (0..pick.pairs.len()).find(|i| pair_tag(proj.rect, *i, pick.pairs.len()).contains(pos))
    {
        queue(app, json!({"remove_pair": index}));
        return true;
    }
    let found = hits.iter().find_map(|hit| match hit {
        Hit::PointCloudPoint { cloud, index, point, .. } => Some((*cloud, *index, *point)),
        _ => None,
    });
    let Some((cloud, index, point)) = found else {
        app.set_status(tr!(app, "ui.plugin_cloud_pick_miss").to_owned(), true);
        return true;
    };
    if let Some(pick) = &app.plugin_menu.cloud_pick
        && pick.pieces.is_some()
    {
        let held = pick.modifiers;
        piece_clicked(app, cloud, index, held.shift, held.command || held.ctrl);
        return true;
    }
    let at = pos - proj.rect.min;
    let params = json!({"pick": {
        "cloud": cloud,
        "point_index": index,
        "point": [point.x, point.y, point.z],
        "screen": [at.x, at.y],
        "view": [proj.rect.width(), proj.rect.height()],
    }});
    let params = with_sides(app, params);
    if queue(app, params) {
        // The picked point lights up until the next pick.
        app.session.selection = vec![Sel::PointCloudPoint { cloud, index, point }];
    }
    true
}

/// Whether the brush takes only the front surface, as the entry's plugin stores it.
fn front_only(app: &SolveApp) -> bool {
    let Some(pick) = current(app) else { return false };
    let key = app
        .plugin_menu
        .listed
        .iter()
        .find(|p| p.id == pick.plugin)
        .and_then(|p| p.entries.iter().find(|e| e.name == pick.entry))
        .and_then(|e| e.cloud_front_key());
    key.is_some_and(|key| solidcraft_engine::plugin::stored_flag(&app.session, &pick.plugin, key))
}

/// Starts the brush's stroke at `at`: with Ctrl it takes points out, else it adds them.
fn brush_begin(app: &mut SolveApp, proj: &Proj, at: egui::Pos2) {
    let front = front_only(app);
    let Some(mut pick) = app.plugin_menu.cloud_pick.take() else { return };
    let remove = (pick.modifiers.command || pick.modifiers.ctrl) && !pick.modifiers.shift;
    crate::plugin_cloud_tools::begin(app, &mut pick.brush, proj, at, front, remove);
    app.plugin_menu.cloud_pick = Some(pick);
}

fn brush_end(app: &mut SolveApp) {
    let Some(mut pick) = app.plugin_menu.cloud_pick.take() else { return };
    let params = crate::plugin_cloud_tools::finish(app, &mut pick.brush);
    app.plugin_menu.cloud_pick = Some(pick);
    if let Some(params) = params {
        queue(app, params);
    }
}

/// A click of the brush: one dot of it.
fn dab(app: &mut SolveApp, proj: &Proj, at: egui::Pos2) {
    brush_begin(app, proj, at);
    brush_end(app);
}

/// Runs the pieces entry with what the panel shows, or marks it to run once the run under way is
/// answered.
fn send_pieces(app: &mut SolveApp) {
    let Some(pick) = &mut app.plugin_menu.cloud_pick else { return };
    let idle = pick.waiting.is_empty();
    let Some(pieces) = &mut pick.pieces else { return };
    if !idle {
        pieces.dirty = true;
        return;
    }
    pieces.check(&app.session.doc.point_clouds, app.session.cloud_selection.revision, true);
    // The clicks are worked out from the selection there was before them.
    if let Some(base) = pieces.base() {
        app.session.cloud_selection.restore(base);
    }
    pieces.saw(app.session.cloud_selection.revision);
    let Some(params) = app.plugin_menu.cloud_pick.as_ref().and_then(|p| p.pieces.as_ref()).map(|p| p.params(app)) else { return };
    if queue(app, params)
        && let Some(serial) = crate::plugin_menu::last_panel_run(app)
    {
        app.plugin_menu.pieces_runs.push(serial);
    }
}

/// Whether the pieces are still being worked out for the plugin `plugin`: a run is under way or a
/// change waits for it, so the selection is not yet the one the panel shows.
pub(crate) fn pieces_busy(app: &mut SolveApp, plugin: &str) -> bool {
    let menu = &mut app.plugin_menu;
    menu.forget_answered_pieces();
    !menu.pieces_runs.is_empty()
        || menu.cloud_pick.as_ref().is_some_and(|p| p.plugin == plugin && p.session == app.session.uid && p.pieces.as_ref().is_some_and(|x| x.dirty))
}

/// Whether a drag with Ctrl belongs to a selection tool, which takes points out with it, rather
/// than to orbiting.
pub(crate) fn takes_ctrl_drag(app: &SolveApp) -> bool {
    app.tool.is_none() && app.dialog.is_none() && current(app).is_some_and(|p| matches!(p.areas, Some("brush" | "rectangle" | "freehand" | "any")))
}

/// The card of the brush or of the pieces, under the view.
fn cards(app: &mut SolveApp, ctx: &egui::Context) {
    let Some(rect) = app.viewport.rect else { return };
    let Some(pick) = current(app) else { return };
    if pick.areas == Some("brush") {
        crate::plugin_cloud_tools::brush_card(app, ctx, rect);
    } else if pick.pieces.is_some() {
        let busy = !pick.waiting.is_empty();
        let Some(mut pieces) = app.plugin_menu.cloud_pick.as_mut().and_then(|p| p.pieces.take()) else { return };
        let busy = busy || pieces.dirty;
        let changed = crate::plugin_cloud_tools::pieces_card(app, ctx, rect, &mut pieces, busy);
        if let Some(pick) = &mut app.plugin_menu.cloud_pick {
            pick.pieces = Some(pieces);
        }
        if changed {
            send_pieces(app);
        }
    }
}

/// The view-projection, row-major.
pub(crate) fn view_of(proj: &Proj) -> [f64; 16] {
    let columns = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0)].map(|axis| proj.vp.apply(axis));
    let origin = proj.vp.apply(Vec3::ZERO);
    std::array::from_fn(|i| {
        let (row, column) = (i / 4, i % 4);
        match columns.get(column) {
            Some(c) => c[row] - origin[row],
            None => origin[row],
        }
    })
}

/// The outline being drawn in this view, started anew when the view has moved.
fn outline<'a>(app: &'a mut SolveApp, proj: &Proj) -> Option<&'a mut Outline> {
    let view = view_of(proj);
    let pick = app.plugin_menu.cloud_pick.as_mut()?;
    if pick.outline.as_ref().is_some_and(|o| o.view != view || o.rect != proj.rect) {
        pick.outline = None;
    }
    Some(pick.outline.get_or_insert_with(|| Outline { corners: Vec::new(), view, rect: proj.rect, stroke: false }))
}

/// A click in an area mode: a corner, or the close of the polygon.
fn corner(app: &mut SolveApp, proj: &Proj, pos: egui::Pos2) {
    // A rectangle and a freehand outline are dragged, not clicked.
    if !app.plugin_menu.cloud_pick.as_ref().is_some_and(|p| matches!(p.areas, Some("polygon" | "any"))) {
        return;
    }
    let Some(outline) = outline(app, proj) else { return };
    let near = |at: Option<&egui::Pos2>| at.is_some_and(|at| at.distance(pos) <= CLOSE_AT);
    if outline.corners.len() >= 3 && (near(outline.corners.first()) || near(outline.corners.last())) {
        finish_area(app);
    } else if !near(outline.corners.last()) && outline.corners.len() < OUTLINE_CORNERS {
        outline.corners.push(pos);
    }
}

/// Runs the mode's entry on the outline, when it has an inside.
fn finish_area(app: &mut SolveApp) {
    let Some(outline) = app.plugin_menu.cloud_pick.as_mut().and_then(|p| p.outline.take()) else { return };
    if outline.corners.len() < 3 {
        return;
    }
    let rect = outline.rect;
    let polygon: Vec<[f64; 2]> = outline
        .corners
        .iter()
        .map(|p| [f64::from((p.x - rect.left()) / rect.width()) * 2.0 - 1.0, 1.0 - f64::from((p.y - rect.top()) / rect.height()) * 2.0])
        .collect();
    let clouds: Vec<ObjectId> =
        solidcraft_engine::view::shown_point_clouds(&app.session).map(|c| c.id).filter(|id| !hidden_in_view(app, *id)).collect();
    let held = app.plugin_menu.cloud_pick.as_ref().map_or(egui::Modifiers::NONE, |p| p.modifiers);
    let op = if held.shift {
        "add"
    } else if held.command || held.ctrl {
        "subtract"
    } else {
        "replace"
    };
    queue(app, json!({"area": {"clouds": clouds, "view": outline.view, "polygon": polygon, "op": op}}));
}

/// A drag of the brush: a stroke. When navigation takes the pointer (Space held), what was painted
/// is sent and the view moves.
fn brush_drag(app: &mut SolveApp, ui: &egui::Ui, proj: &Proj, resp: &egui::Response, free: bool) {
    let (at, down, press) = ui.input(|i| (i.pointer.latest_pos(), i.pointer.primary_down(), i.pointer.press_origin()));
    let painting = app.plugin_menu.cloud_pick.as_ref().is_some_and(|p| p.brush.painting());
    if !painting {
        if free
            && resp.drag_started_by(egui::PointerButton::Primary)
            && let Some(press) = press.filter(|p| proj.rect.contains(*p))
        {
            brush_begin(app, proj, press);
        } else {
            return;
        }
    }
    let Some(mut pick) = app.plugin_menu.cloud_pick.take() else { return };
    if free && let Some(at) = at.filter(|p| p.is_finite()) {
        crate::plugin_cloud_tools::extend(app, &mut pick.brush, at);
        // The preview of a large design appears once its grid is built.
        ui.ctx().request_repaint();
    }
    app.plugin_menu.cloud_pick = Some(pick);
    if !down || !free {
        brush_end(app);
    }
}

/// A drag in an area mode: a freehand outline.
fn stroke(app: &mut SolveApp, ui: &egui::Ui, proj: &Proj, resp: &egui::Response, free: bool) {
    let (at, down, press) = ui.input(|i| (i.pointer.latest_pos(), i.pointer.primary_down(), i.pointer.press_origin()));
    let shape = app.plugin_menu.cloud_pick.as_ref().and_then(|p| p.areas).unwrap_or("any");
    if free
        && shape != "polygon"
        && resp.drag_started_by(egui::PointerButton::Primary)
        && let Some(press) = press.filter(|p| proj.rect.contains(*p))
        && let Some(outline) = outline(app, proj)
    {
        (outline.corners, outline.stroke) = (vec![press], true);
    }
    // Navigation took the drag (Space held): the outline was drawn for a view that is moving.
    if !free {
        if let Some(pick) = &mut app.plugin_menu.cloud_pick
            && pick.outline.as_ref().is_some_and(|o| o.stroke)
        {
            pick.outline = None;
        }
        return;
    }
    let Some(outline) = app.plugin_menu.cloud_pick.as_mut().and_then(|p| p.outline.as_mut()).filter(|o| o.stroke) else { return };
    if shape == "rectangle" {
        // The first corner is where the drag began, and the one across from it follows the pointer.
        if let (Some(at), Some(from)) = (at.filter(|p| p.is_finite()), outline.corners.first().copied()) {
            outline.corners = vec![from, egui::pos2(at.x, from.y), at, egui::pos2(from.x, at.y)];
        }
    } else if let Some(at) = at.filter(|p| p.is_finite())
        && outline.corners.last().is_none_or(|last| last.distance(at) >= STROKE_STEP)
        && outline.corners.len() < OUTLINE_CORNERS
    {
        outline.corners.push(at);
    }
    if !down {
        finish_area(app);
    }
}

/// The placement a drag under way shows `cloud` at.
pub(crate) fn preview_transform(app: &SolveApp, cloud: ObjectId) -> Option<Mat> {
    let pick = app.plugin_menu.cloud_pick.as_ref()?;
    let drag = pick.drag.as_ref().filter(|_| pick.session == app.session.uid)?;
    if drag.cloud == cloud {
        return Some(drag.now);
    }
    drag.others.iter().find(|(id, _)| *id == cloud).map(|(_, start)| mat_mul(&drag.step, start))
}

/// Follows a left drag while a move entry's mode is on; `free` is false while the view is being
/// navigated. Returns whether the mode is on, so the view starts no box selection.
pub(crate) fn drag(app: &mut SolveApp, ui: &egui::Ui, proj: &Proj, resp: &egui::Response, free: bool) -> bool {
    if app.plugin_menu.cloud_pick.as_ref().is_some_and(|p| p.pieces.is_some() && p.session == app.session.uid)
        && app.tool.is_none()
        && app.dialog.is_none()
    {
        return true;
    }
    if app.plugin_menu.cloud_pick.as_ref().is_some_and(|p| p.areas == Some("brush") && p.session == app.session.uid)
        && app.tool.is_none()
        && app.dialog.is_none()
    {
        brush_drag(app, ui, proj, resp, free);
        return true;
    }
    if app.plugin_menu.cloud_pick.as_ref().is_some_and(|p| p.areas.is_some() && p.session == app.session.uid)
        && app.tool.is_none()
        && app.dialog.is_none()
    {
        stroke(app, ui, proj, resp, free);
        return true;
    }
    let idle = match &app.plugin_menu.cloud_pick {
        Some(p) if p.drags && p.session == app.session.uid && app.tool.is_none() && app.dialog.is_none() => p.drag.is_none(),
        _ => return false,
    };
    let (at, down, press, turning) = ui.input(|i| (i.pointer.latest_pos(), i.pointer.primary_down(), i.pointer.press_origin(), i.modifiers.shift));
    if idle {
        if free
            && resp.drag_started_by(egui::PointerButton::Primary)
            && let Some(press) = press.filter(|p| proj.rect.contains(*p))
        {
            begin(app, proj, press);
        }
        return true;
    }
    let Some(drag) = app.plugin_menu.cloud_pick.as_mut().and_then(|p| p.drag.as_mut()) else { return true };
    if drag.sent {
        return true;
    }
    if let Some(at) = at.filter(|p| p.is_finite())
        && let Some(step) = step(drag, proj, at, turning)
    {
        drag.now = mat_mul(&step, &drag.start);
        drag.step = step;
    }
    if !down {
        release(app);
    }
    true
}

fn begin(app: &mut SolveApp, proj: &Proj, press: egui::Pos2) {
    let Some((cloud, point)) = crate::viewport::pick_cached(app, proj, press).iter().find_map(|hit| match hit {
        Hit::PointCloudPoint { cloud, point, .. } => Some((*cloud, *point)),
        _ => None,
    }) else {
        app.set_status(tr!(app, "ui.plugin_cloud_pick_miss").to_owned(), true);
        return;
    };
    let Some(found) = app.session.doc.point_clouds.iter().find(|c| c.id == cloud) else { return };
    let Some(corners) = found.world_corners() else { return };
    let start = found.transform;
    let mut sum = Vec3::ZERO;
    let mut count = 0.0;
    for corner in corners {
        sum += corner;
        count += 1.0;
    }
    if count == 0.0 {
        return;
    }
    let (_, normal) = proj.ray(press);
    if let Some(pick) = &mut app.plugin_menu.cloud_pick {
        // Grabbing a cloud picked in the Browser takes the other picked ones shown along.
        let picked = &app.tree.picked_clouds;
        let others = if picked.contains(&cloud) {
            solidcraft_engine::view::shown_point_clouds(&app.session)
                .filter(|c| c.id != cloud && picked.contains(&c.id))
                .map(|c| (c.id, c.transform))
                .collect()
        } else {
            Vec::new()
        };
        pick.drag = Some(Drag {
            cloud,
            start,
            now: start,
            step: solidcraft_engine::doc::IDENTITY,
            others,
            grab: point,
            normal,
            center: sum * (1.0 / count),
            press,
            sent: false,
        });
    }
}

/// The rigid motion, in the design, that takes the grabbed cloud from the press to `at`.
fn step(drag: &Drag, proj: &Proj, at: egui::Pos2, turning: bool) -> Option<Mat> {
    let n = drag.normal.normalized()?;
    let mut m: Mat = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]];
    if turning {
        let middle = proj.to_screen(drag.center)?;
        let (a, b) = (drag.press - middle, at - middle);
        // Screen y points down, so a clockwise sweep is a positive turn about the view direction.
        let (sin, cos) = f64::from(b.y.det_atan2(b.x) - a.y.det_atan2(a.x)).det_sin_cos();
        for (column, axis) in [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0)].into_iter().enumerate() {
            let turned = axis * cos + n.cross(axis) * sin + n * (n.dot(axis) * (1.0 - cos));
            m[column] = [turned.x, turned.y, turned.z, 0.0];
        }
        let c = drag.center;
        let moved = c
            - (Vec3::new(m[0][0], m[0][1], m[0][2]) * c.x + Vec3::new(m[1][0], m[1][1], m[1][2]) * c.y + Vec3::new(m[2][0], m[2][1], m[2][2]) * c.z);
        m[3] = [moved.x, moved.y, moved.z, 1.0];
    } else {
        // Where the pointer's ray meets the plane through the grabbed point that faces the view.
        let (o, d) = proj.ray(at);
        let facing = d.dot(n);
        if facing.abs() < 1e-9 {
            return None;
        }
        let moved = o + d * ((drag.grab - o).dot(n) / facing) - drag.grab;
        m[3] = [moved.x, moved.y, moved.z, 1.0];
    }
    m.iter().flatten().all(|v| v.is_finite()).then_some(m)
}

fn release(app: &mut SolveApp) {
    let Some(pick) = &app.plugin_menu.cloud_pick else { return };
    let Some(drag) = &pick.drag else { return };
    let m = drag.now;
    if m == drag.start {
        if let Some(pick) = &mut app.plugin_menu.cloud_pick {
            pick.drag = None;
        }
        return;
    }
    let rows = |m: Mat| -> Vec<f64> { (0..3).flat_map(|row| (0..4).map(move |column| m[column][row])).collect() };
    let with: Vec<Value> = drag.others.iter().map(|(cloud, start)| json!({"cloud": cloud, "matrix": rows(mat_mul(&drag.step, start))})).collect();
    let params = json!({"drag": {"cloud": drag.cloud, "matrix": rows(m), "with": with}});
    queue(app, params);
    if let Some(pick) = &mut app.plugin_menu.cloud_pick {
        match &mut pick.drag {
            Some(drag) if !pick.waiting.is_empty() => drag.sent = true,
            _ => pick.drag = None,
        }
    }
}

/// Queues the mode's entry. Returns whether it was queued.
/// `params` with the two clouds of the mode, for an entry that asks which is on which side.
pub(crate) fn with_sides(app: &SolveApp, mut params: Value) -> Value {
    if let Some(sides) = app.plugin_menu.cloud_pick.as_ref().filter(|p| p.takes_sides).and_then(|p| p.tinted) {
        params["sides"] = json!(sides);
    }
    params
}

/// The pieces panel's click on a point: `add` and `remove` as Shift and Ctrl are held.
pub(crate) fn piece_clicked(app: &mut SolveApp, cloud: ObjectId, index: usize, add: bool, remove: bool) {
    let session = &app.session;
    let Some(pick) = &mut app.plugin_menu.cloud_pick else { return };
    let idle = pick.waiting.is_empty();
    let Some(pieces) = &mut pick.pieces else { return };
    pieces.check(&session.doc.point_clouds, session.cloud_selection.revision, idle);
    let Some(found) = session.doc.point_clouds.iter().find(|c| c.id == cloud) else { return };
    if pieces.click(found, &session.cloud_selection, index, add, remove) {
        send_pieces(app);
    } else {
        app.set_status(tr!(app, "ui.plugin_cloud_pieces_most").to_owned(), true);
    }
}

/// A change in the pieces card, as its controls make it.
#[cfg(test)]
pub(crate) fn change_pieces(app: &mut SolveApp, change: impl FnOnce(&mut crate::plugin_cloud_tools::Pieces)) {
    if let Some(pieces) = app.plugin_menu.cloud_pick.as_mut().and_then(|p| p.pieces.as_mut()) {
        change(pieces);
        send_pieces(app);
    }
}

fn queue(app: &mut SolveApp, params: Value) -> bool {
    let Some(entry) = app.plugin_menu.cloud_pick.as_ref().map(|p| p.entry.clone()) else { return false };
    queue_entry(app, &entry, params)
}

/// Queues a run of the entry `entry` of the mode's plugin, its reply taken as the mode's own.
fn queue_entry(app: &mut SolveApp, entry: &str, params: Value) -> bool {
    let Some(pick) = &app.plugin_menu.cloud_pick else { return false };
    let (command, approval) = (format!("{}.{entry}", pick.plugin), pick.approval.clone());
    if let Err(reason) = crate::plugin_menu::run_panel(app, command, json!({"approval": approval, "params": params})) {
        app.set_status(reason, true);
        return false;
    }
    if let Some(serial) = crate::plugin_menu::last_panel_run(app)
        && let Some(pick) = &mut app.plugin_menu.cloud_pick
    {
        pick.waiting.push(serial);
    }
    true
}

/// Shows the `status` of a queued run. Failures are reported as any panel action's.
pub(crate) fn finished(app: &mut SolveApp, serial: u64, reply: &Value) {
    crate::plugin_mode::finished(app, serial, reply);
    let Some(pick) = &mut app.plugin_menu.cloud_pick else { return };
    let Some(at) = pick.waiting.iter().position(|s| *s == serial) else { return };
    // Answered before the reply is read: a reply that ends the picking hands the mode what is
    // still awaited, and this one no longer is.
    pick.waiting.remove(at);
    absorb(app, reply);
    let Some(pick) = &mut app.plugin_menu.cloud_pick else { return };
    // What the run selected is the panel's own change.
    if pick.session == app.session.uid
        && let Some(pieces) = &mut pick.pieces
    {
        pieces.saw(app.session.cloud_selection.revision);
    }
    // The design now says where the dragged cloud is, moved or refused.
    if pick.waiting.is_empty() {
        pick.drag = pick.drag.take().filter(|d| !d.sent);
    }
    let again = pick.waiting.is_empty() && pick.pieces.as_mut().is_some_and(|p| std::mem::take(&mut p.dirty));
    if let Some(status) = entry_status(reply) {
        app.set_localized_status(status, false);
    }
    if again {
        send_pieces(app);
    }
}

/// The `status` string of a successful run's entry result, fit for the status bar.
pub(crate) fn entry_status(reply: &Value) -> Option<String> {
    let status = reply["result"]["result"]["status"].as_str()?;
    Some(status.chars().filter(|c| !c.is_control()).take(STATUS_CHARS).collect())
}

#[cfg(test)]
mod tests {
    /// A preview comes as rows; the design's matrices are stored by columns.
    #[test]
    fn a_cloud_preview_placement_reads_by_rows() {
        let value = serde_json::json!({"cloud": 3, "matrix": [0, -1, 0, 5, 1, 0, 0, 6, 0, 0, 1, 7]});
        let (_, m) = super::placement(&value).unwrap();
        assert_eq!(m, [[0.0, 1.0, 0.0, 0.0], [-1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [5.0, 6.0, 7.0, 1.0]]);
        assert!(super::placement(&serde_json::json!({"cloud": 3, "matrix": [1]})).is_none());
    }

    /// The matrix an area sends must put a point where the screen shows it.
    #[test]
    fn a_cloud_area_view_matches_the_screen() {
        let mut h = crate::scenario::Harness::new();
        h.app.home.open = false;
        h.settle();
        let rect = h.app.viewport.rect.unwrap();
        let proj = crate::viewport::projection(&h.app, rect);
        let at = cad_values::Vec3::new(7.0, -3.0, 11.0);
        let m = super::view_of(&proj);
        let row = |r: usize| m[r * 4] * at.x + m[r * 4 + 1] * at.y + m[r * 4 + 2] * at.z + m[r * 4 + 3];
        let shown = proj.to_screen(at).unwrap();
        let x = f64::from(rect.left()) + (row(0) / row(3) + 1.0) * 0.5 * f64::from(rect.width());
        let y = f64::from(rect.top()) + (1.0 - row(1) / row(3)) * 0.5 * f64::from(rect.height());
        assert!((x - f64::from(shown.x)).abs() < 0.01 && (y - f64::from(shown.y)).abs() < 0.01, "{x} {y} {shown:?}");
    }
}
