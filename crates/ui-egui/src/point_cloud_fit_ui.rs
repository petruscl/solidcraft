//! The panel that fits a plane, a circle or a cylinder to the selected points. It runs
//! `pointcloud.fit_feature`, shows what it found before anything is made, and asks again when the
//! selection or a choice changes. Creating and showing the distances are the command's own.

use serde_json::{Value, json};
use solidcraft_engine::doc::ids::ObjectId;

use crate::viewport::Proj;
use crate::{SolveApp, ui_kit};

const COMMAND: &str = "pointcloud.fit_feature";
const AXES: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
/// The normals of XY, XZ and YZ: the panel gives a direction only, so the circle stays at the
/// height of its points.
const PLANES: [[f64; 3]; 3] = [[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]];

/// What a run's answer depends on.
#[derive(Clone, Debug, PartialEq)]
struct Asked {
    params: String,
    design: u64,
    selection: u64,
    shown: Vec<ObjectId>,
}

/// What the panel holds while it is open.
#[derive(Clone, Debug)]
pub(crate) struct Panel {
    /// The design it was opened over.
    session: u64,
    kind: &'static str,
    /// 3 sigma, 2 sigma, ratio, distance, off.
    outliers: usize,
    ratio_percent: f64,
    distance_mm: f64,
    /// Auto, X, Y, Z.
    axis: usize,
    fixed: bool,
    /// Auto, XY, XZ, YZ.
    plane: usize,
    /// Auto, hole, pin.
    side: usize,
    /// Wall, edge.
    sampling: usize,
    /// What the last run was asked about.
    asked: Option<Asked>,
    result: Option<Value>,
    error: Option<String>,
    /// The name of the element last made.
    made: Option<String>,
    /// What the fit that colored the points was asked about, while its colors are its own.
    colored: Option<Asked>,
    /// The colors were current as the run under way started.
    lit: bool,
}

impl Panel {
    fn new(session: u64, kind: &'static str) -> Self {
        Self {
            session,
            kind,
            outliers: 0,
            ratio_percent: 5.0,
            distance_mm: 0.1,
            axis: 0,
            fixed: false,
            plane: 0,
            side: 0,
            sampling: 0,
            asked: None,
            result: None,
            error: None,
            made: None,
            colored: None,
            lit: false,
        }
    }

    fn params(&self) -> Value {
        let mut p = json!({ "kind": self.kind });
        p["outliers"] = match self.outliers {
            0 => json!({"sigma": 3}),
            1 => json!({"sigma": 2}),
            2 => json!({"ratio": self.ratio_percent / 100.0}),
            3 => json!({"distance": self.distance_mm}),
            _ => json!({"none": true}),
        };
        if let Some(axis) = self.axis.checked_sub(1).and_then(|i| AXES.get(i)) {
            p["axis"] = json!({"direction": axis, "fixed": self.fixed});
        }
        if self.kind == "circle" {
            if let Some(plane) = self.plane.checked_sub(1).and_then(|i| PLANES.get(i)) {
                p["plane"] = json!({ "normal": plane });
            }
            if self.sampling == 1 {
                p["sampling"] = json!("edge");
            }
        }
        if self.kind != "plane" && self.side > 0 {
            p["side"] = json!(if self.side == 1 { "hole" } else { "pin" });
        }
        p
    }
}

/// Whether any cloud has a selected point.
pub(crate) fn selected(app: &SolveApp) -> bool {
    app.session.cloud_selection.count(solidcraft_engine::view::shown_point_clouds(&app.session)) > 0
}

/// Opens the panel for `kind`; with nothing selected it only says how to select.
pub(crate) fn open(app: &mut SolveApp, kind: &str) {
    let kind = match kind {
        "plane" => "plane",
        "circle" => "circle",
        "cylinder" => "cylinder",
        _ => return,
    };
    if !selected(app) {
        app.set_status(tr!(app, "ui.point_cloud_fit.select_first").to_string(), false);
        return;
    }
    app.tree.cloud_fit = Some(Panel::new(app.session.uid, kind));
}

/// Whether the view shows the distances of a fit, which the selection highlight would cover.
pub(crate) fn shows_distances(app: &SolveApp) -> bool {
    app.tree
        .cloud_fit
        .as_ref()
        .is_some_and(|p| p.session == app.session.uid && p.colored.as_ref().is_some_and(|colored| *colored == key(app, p)))
        && solidcraft_engine::view::shown_point_clouds(&app.session)
            .any(|c| c.deviation_colors().is_some() && c.complex.deviation.as_deref().is_some_and(|d| d.key == "fit"))
}

/// Marks where the distances are lowest and highest.
pub(crate) fn paint(app: &SolveApp, painter: &egui::Painter, proj: &Proj) {
    if !shows_distances(app) {
        return;
    }
    let Some(result) = app.tree.cloud_fit.as_ref().and_then(|p| p.result.as_ref()) else { return };
    let t = solidcraft_theme::Tokens::get();
    let font = egui::FontId::proportional(t.font_small);
    for (key, label) in [("min_point", tr!(app, "ui.point_cloud_fit.min")), ("max_point", tr!(app, "ui.point_cloud_fit.max"))] {
        let p: [f64; 3] = std::array::from_fn(|k| result[key][k].as_f64().unwrap_or(f64::NAN));
        let Some(at) = proj.on_screen_at(p).filter(|at| proj.rect.contains(*at)) else { continue };
        painter.circle_stroke(at, 6.0, egui::Stroke::new(3.5, t.icons.marker_halo));
        painter.circle_stroke(at, 6.0, egui::Stroke::new(1.5, t.figure_white));
        let galley = painter.layout_no_wrap(label.to_string(), font.clone(), t.figure_white);
        let frame = egui::Rect::from_min_size(at + egui::vec2(9.0, -9.0), galley.size() + egui::vec2(8.0, 4.0));
        painter.rect_filled(frame, 3.0, t.icons.marker_halo);
        painter.galley(frame.min + egui::vec2(4.0, 2.0), galley, t.figure_white);
    }
}

/// The panel's width with its frame.
const WIDTH: f32 = 372.0;

/// Where the panel may stand: the room of the view, without the view cube, the filter notice and
/// the card of a selection tool where it would reach them.
fn fit_room(app: &SolveApp, ctx: &egui::Context, view: egui::Rect) -> egui::Rect {
    use crate::point_cloud_room as place;
    let room = place::room(app, ctx, view);
    let column = egui::Rangef::new(room.right() - WIDTH, room.right());
    let mut room = place::clear_of_cube(app, view, room, column);
    for name in [place::TOOL_CARD, place::NOTICE] {
        if let Some(card) = place::drawn(ctx, name).filter(|c| c.right() > column.min && c.left() < column.max) {
            room = place::without(room, card, solidcraft_theme::Tokens::get().space_8);
        }
    }
    room
}

/// What `panel` asks about as things stand.
fn key(app: &SolveApp, panel: &Panel) -> Asked {
    Asked {
        params: panel.params().to_string(),
        design: app.session.doc_revision(),
        selection: app.session.cloud_selection.revision,
        shown: solidcraft_engine::view::shown_point_clouds(&app.session).map(|c| c.id).collect(),
    }
}

/// Runs the command with `extra` parameters; with none it only reads, and what is shown is not of
/// what is now asked about.
fn ask(app: &mut SolveApp, extra: &[(&str, Value)]) {
    let lit = app.tree.cloud_fit.as_ref().is_some_and(|p| p.colored.as_ref().is_some_and(|colored| *colored == key(app, p)));
    let Some(panel) = app.tree.cloud_fit.as_mut() else { return };
    let mut p = panel.params();
    for (name, value) in extra {
        p[*name] = value.clone();
    }
    panel.error = None;
    panel.lit = lit;
    let changes = !extra.is_empty();
    if changes {
        panel.made = None;
    } else {
        panel.result = None;
    }
    let now = app.tree.cloud_fit.as_ref().map(|panel| key(app, panel));
    if let Some(panel) = app.tree.cloud_fit.as_mut() {
        panel.asked = now;
    }
    let (session, kind) = (app.session.uid, p["kind"].clone());
    let title = tr!(app, "ui.point_cloud_fit.fitting").to_string();
    crate::point_cloud_job::start(app, COMMAND, p, title, Box::new(move |app, result| finished(app, session, &kind, changes, result)));
}

fn finished(app: &mut SolveApp, session: u64, kind: &Value, changes: bool, result: Result<Value, String>) {
    if app.session.uid != session || app.tree.cloud_fit.as_ref().is_none_or(|p| kind.as_str() != Some(p.kind)) {
        if let Err(error) = result {
            app.set_status(error, true);
        }
        return;
    }
    // What the run itself changed (colors, an element) is no reason to run again: only the design's
    // revision is taken as it now stands. All else stays as it was when the run started, so a
    // selection or a choice changed meanwhile is fitted again.
    let design = app.session.doc_revision();
    let mut said = None;
    let mut unfiltered = false;
    if let Some(panel) = app.tree.cloud_fit.as_mut() {
        if changes && let Some(asked) = panel.asked.as_mut() {
            asked.design = design;
        }
        match result {
            Ok(result) => {
                if let Some(name) = result["created"]["name"].as_str() {
                    panel.made = Some(name.to_string());
                    said = Some(name.to_string());
                }
                if result["colored"] == true || (changes && panel.lit) {
                    panel.colored = panel.asked.clone();
                }
                unfiltered = result["filters_removed"].as_u64().is_some_and(|n| n > 0);
                panel.result = Some(result);
            }
            Err(error) => {
                panel.result = None;
                panel.error = Some(error);
            }
        }
    }
    if let Some(name) = said {
        app.set_status(tr!(app, "ui.point_cloud_fit.created", name = name.as_str()).to_string(), false);
    }
    if unfiltered {
        app.set_status(tr!(app, "ui.point_cloud_fit.filters_removed").to_string(), false);
    }
}

fn number(value: &Value) -> String {
    value.as_f64().map_or_else(String::new, |v| format!("{v:.3}"))
}

fn vector(value: &Value) -> String {
    format!("{}, {}, {}", number(&value[0]), number(&value[1]), number(&value[2]))
}

/// What the fit found, one line each.
fn lines(app: &SolveApp, r: &Value) -> Vec<String> {
    let mut out = Vec::new();
    if let Some(plane) = r.get("plane") {
        out.push(tr!(app, "ui.point_cloud_fit.normal", value = vector(&plane["normal"]).as_str()).to_string());
        out.push(tr!(app, "ui.point_cloud_fit.through", value = vector(&plane["origin"]).as_str()).to_string());
        let (w, h) = (number(&plane["size"][0]), number(&plane["size"][1]));
        out.push(tr!(app, "ui.point_cloud_fit.size", length = w.as_str(), width = h.as_str()).to_string());
    }
    for (key, center) in [("circle", "center"), ("cylinder", "point")] {
        let Some(shape) = r.get(key) else { continue };
        let (d, radius) = (number(&shape["diameter"]), number(&shape["radius"]));
        out.push(tr!(app, "ui.point_cloud_fit.diameter", diameter = d.as_str(), radius = radius.as_str()).to_string());
        out.push(tr!(app, "ui.point_cloud_fit.center", value = vector(&shape[center]).as_str()).to_string());
        let along = if key == "circle" { &shape["normal"] } else { &shape["direction"] };
        out.push(tr!(app, "ui.point_cloud_fit.direction", value = vector(along).as_str()).to_string());
        match shape["plane_source"].as_str() {
            Some("given") => out.push(tr!(app, "ui.point_cloud_fit.source_given").to_string()),
            Some("axis") => out.push(tr!(app, "ui.point_cloud_fit.source_axis").to_string()),
            Some("fitted") => out.push(tr!(app, "ui.point_cloud_fit.source_fitted").to_string()),
            Some("cylinder") => out.push(tr!(app, "ui.point_cloud_fit.source_cylinder").to_string()),
            _ => {}
        }
        let tilt = if key == "circle" { &shape["normal_std_error_deg"] } else { &shape["direction_std_error_deg"] };
        if let Some(tilt) = tilt.as_f64() {
            out.push(tr!(app, "ui.point_cloud_fit.direction_error", value = format!("{tilt:.3}").as_str()).to_string());
        }
        if key == "cylinder" {
            out.push(tr!(app, "ui.point_cloud_fit.length", value = number(&shape["length"]).as_str()).to_string());
        }
    }
    let (rms, max) = (number(&r["rms_mm"]), number(&r["max_error_mm"]));
    out.push(tr!(app, "ui.point_cloud_fit.error", rms = rms.as_str(), max = max.as_str()).to_string());
    let (low, high) = (number(&r["residual_p1_mm"]), number(&r["residual_p99_mm"]));
    let (min, max) = (number(&r["residual_min_mm"]), number(&r["residual_max_mm"]));
    out.push(tr!(app, "ui.point_cloud_fit.range", low = low.as_str(), high = high.as_str(), min = min.as_str(), max = max.as_str()).to_string());
    if let (Some(radius), Some(center)) = (r["radius_std_error_mm"].as_f64(), r["center_std_error_mm"].as_f64()) {
        let (radius, center) = (format!("{radius:.3}"), format!("{center:.3}"));
        out.push(tr!(app, "ui.point_cloud_fit.std_error", radius = radius.as_str(), center = center.as_str()).to_string());
    }
    let (used, out_of) = (r["points_used"].to_string(), r["points_discarded"].to_string());
    out.push(tr!(app, "ui.point_cloud_fit.points", used = used.as_str(), discarded = out_of.as_str()).to_string());
    if let Some(boundary) = r.get("boundary_points") {
        let (boundary, points) = (boundary.to_string(), r["points"].to_string());
        out.push(tr!(app, "ui.point_cloud_fit.boundary", boundary = boundary.as_str(), points = points.as_str()).to_string());
    }
    if let Some(arc) = r["covered_angle_deg"].as_f64() {
        out.push(tr!(app, "ui.point_cloud_fit.arc", value = format!("{arc:.0}").as_str()).to_string());
    }
    out.push(tr!(app, "ui.point_cloud_fit.spacing", value = number(&r["point_spacing_mm"]).as_str()).to_string());
    match r["side"].as_str() {
        Some("hole") => out.push(tr!(app, "ui.point_cloud_fit.is_hole").to_string()),
        Some("pin") => out.push(tr!(app, "ui.point_cloud_fit.is_pin").to_string()),
        _ => {}
    }
    out
}

fn choice(ui: &mut egui::Ui, label: &str, selected: &mut usize, options: &[&str]) {
    ui.label(label);
    ui_kit::segmented(ui, selected, options, Default::default());
}

pub(crate) fn show(app: &mut SolveApp, ctx: &egui::Context) {
    let Some(mut panel) = app.tree.cloud_fit.clone() else { return };
    if panel.session != app.session.uid {
        app.tree.cloud_fit = None;
        return;
    }
    let running = app.tree.cloud_job.is_some();
    let current = panel.asked.as_ref() == Some(&key(app, &panel));
    let (mut close, mut create, mut color, mut again) = (false, None, false, false);
    let title = match panel.kind {
        "plane" => tr!(app, "ui.point_cloud_fit.title_plane"),
        "circle" => tr!(app, "ui.point_cloud_fit.title_circle"),
        _ => tr!(app, "ui.point_cloud_fit.title_cylinder"),
    };
    let id = egui::Id::unique(("point_cloud_fit", ctx.viewport_id()));
    let view = app.viewport.rect.unwrap_or_else(|| ctx.content_rect());
    let room = fit_room(app, ctx, view);
    ui_kit::Container::new(ctx, ui_kit::Surface::Window)
        .window(title)
        .id(id)
        .title_bar(false)
        .resizable(false)
        .default_pos(egui::pos2(room.right() - WIDTH, room.top()))
        .constrain_to(room)
        .vscroll(true)
        .max_height(room.height())
        .show(ctx, |ui| {
            ui.set_width(340.0);
            ui.heading(title);
            let outliers = [
                tr!(app, "ui.point_cloud_fit.sigma3"),
                tr!(app, "ui.point_cloud_fit.sigma2"),
                tr!(app, "ui.point_cloud_fit.ratio"),
                tr!(app, "ui.point_cloud_fit.distance"),
                tr!(app, "ui.point_cloud_fit.off"),
            ];
            choice(ui, tr!(app, "ui.point_cloud_fit.outliers"), &mut panel.outliers, &outliers.each_ref().map(|s| s.as_ref()));
            if panel.outliers == 2 {
                ui_kit::number_field(ui, &mut panel.ratio_percent, 0.0..=50.0, 0.5, " %");
            }
            if panel.outliers == 3 {
                ui_kit::number_field(ui, &mut panel.distance_mm, 0.001..=1000.0, 0.01, " mm");
            }
            let auto = tr!(app, "ui.point_cloud_fit.auto");
            let axis = match panel.kind {
                "plane" => tr!(app, "ui.point_cloud_fit.normal_axis"),
                _ => tr!(app, "ui.point_cloud_fit.axis"),
            };
            choice(ui, axis, &mut panel.axis, &[auto.as_ref(), "X", "Y", "Z"]);
            if panel.axis > 0 {
                ui_kit::checkbox(ui, tr!(app, "ui.point_cloud_fit.fixed"), &mut panel.fixed);
            }
            if panel.kind == "circle" {
                choice(ui, tr!(app, "ui.point_cloud_fit.plane"), &mut panel.plane, &[auto.as_ref(), "XY", "XZ", "YZ"]);
                let sampling = [tr!(app, "ui.point_cloud_fit.wall"), tr!(app, "ui.point_cloud_fit.edge")];
                choice(ui, tr!(app, "ui.point_cloud_fit.sampling"), &mut panel.sampling, &sampling.each_ref().map(|s| s.as_ref()));
            }
            if panel.kind != "plane" {
                let (hole, pin) = (tr!(app, "ui.point_cloud_fit.hole"), tr!(app, "ui.point_cloud_fit.pin"));
                choice(ui, tr!(app, "ui.point_cloud_fit.side"), &mut panel.side, &[auto.as_ref(), hole.as_ref(), pin.as_ref()]);
            }
            ui.separator();
            if let Some(result) = &panel.result {
                for line in lines(app, result) {
                    ui.label(line);
                }
                if result["unstable"] == true {
                    ui.label(tr!(app, "ui.point_cloud_fit.unstable"));
                }
                for warning in result["warnings"].as_array().into_iter().flatten().filter_map(Value::as_str) {
                    ui.label(warning);
                }
                ui.label(tr!(app, "ui.point_cloud_fit.not_uncertainty"));
            } else if let Some(error) = &panel.error {
                ui.label(error);
                // What stood in the way (a file being written or read) may be over.
                if !running && current {
                    again = ui_kit::button(ui, tr!(app, "ui.point_cloud_fit.again"), ui_kit::Button::Small).clicked();
                }
            } else if !running && current {
                ui.label(tr!(app, "ui.point_cloud_fit.canceled"));
                again = ui_kit::button(ui, tr!(app, "ui.point_cloud_fit.again"), ui_kit::Button::Small).clicked();
            }
            if let Some(name) = &panel.made {
                ui.label(tr!(app, "ui.point_cloud_fit.created", name = name.as_str()));
            }
            ui.separator();
            let ready = panel.result.is_some() && current && !running;
            ui.horizontal_wrapped(|ui| {
                close = ui_kit::button(ui, tr!(app, "ui.point_cloud_fit.close"), ui_kit::Button::Small).clicked();
                ui.add_enabled_ui(ready, |ui| {
                    color = ui_kit::button(ui, tr!(app, "ui.point_cloud_fit.show_residual"), ui_kit::Button::Small).clicked();
                    let mut button = |ui: &mut egui::Ui, label: &str, element: &str| {
                        if ui_kit::button(ui, label, ui_kit::Button::Primary).clicked() {
                            create = Some(element.to_string());
                        }
                    };
                    match panel.kind {
                        "plane" => button(ui, tr!(app, "ui.point_cloud_fit.create_plane"), "plane"),
                        "circle" => {
                            button(ui, tr!(app, "ui.point_cloud_fit.create_sketch"), "sketch");
                            button(ui, tr!(app, "ui.point_cloud_fit.create_point"), "point");
                        }
                        _ => button(ui, tr!(app, "ui.point_cloud_fit.create_axis"), "axis"),
                    }
                });
            });
        });
    if close {
        app.tree.cloud_fit = None;
        return;
    }
    // A changed choice makes what is shown stale.
    let stale = panel.asked.as_ref() != Some(&key(app, &panel));
    if stale {
        panel.made = None;
    }
    app.tree.cloud_fit = Some(panel);
    // A number being dragged is asked about once it is let go.
    if running || ctx.input(|i| i.pointer.any_down()) {
        return;
    }
    if let Some(element) = create {
        ask(app, &[("create", json!(element))]);
    } else if color {
        ask(app, &[("color", json!(true))]);
    } else if stale || again {
        ask(app, &[]);
        ctx.request_repaint();
    }
}

#[cfg(test)]
#[path = "point_cloud_fit_ui_tests.rs"]
mod tests;
