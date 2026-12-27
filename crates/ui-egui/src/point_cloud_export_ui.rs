//! The window's way into `pointcloud.export`: which clouds, one file or one each, the format and
//! the unit, then the save dialog. The command does the work and judges every path; this only
//! fills in its parameters, and asks before it replaces a file.

use serde_json::{Value, json};
use solidcraft_engine::doc::ids::ObjectId;

use crate::{SolveApp, ui_kit};

const FORMATS: [&str; 6] = ["ply", "e57", "pcd", "xyz", "pts", "asc"];
const UNITS: [&str; 5] = ["mm", "cm", "m", "in", "ft"];
/// The words of the command's refusal of an existing file.
const THERE: &str = "already there";

/// What the dialog holds while it is open, and between the save dialog and the answer to
/// "replace?".
#[derive(Clone, Debug)]
pub(crate) struct Dialog {
    /// The design it was opened over.
    session: u64,
    /// The clouds picked when it opened.
    chosen: Vec<ObjectId>,
    /// Export `chosen` rather than every visible cloud.
    only_chosen: bool,
    separate: bool,
    format: &'static str,
    units: &'static str,
    /// A PLY file written as text.
    text: bool,
    /// Asking whether to replace: the parameters to run again, and the refusal that names the files.
    replace: Option<(Value, String)>,
    error: Option<String>,
    /// The save dialog is open.
    picking: bool,
}

/// Open over `cloud`, or over the clouds picked in the Browser.
pub(crate) fn open(app: &mut SolveApp, cloud: Option<ObjectId>) {
    if app.session.doc.point_clouds.is_empty() {
        app.set_status(tr!(app, "ui.point_cloud_export.none").to_owned(), true);
        return;
    }
    let picked = crate::browser::picked_point_clouds(app);
    let chosen = match cloud {
        Some(cloud) if !picked.contains(&cloud) => vec![cloud],
        _ => crate::point_cloud_field::start(app, false),
    };
    app.tree.cloud_export = Some(Dialog {
        session: app.session.uid,
        only_chosen: cloud.is_some() || !picked.is_empty(),
        chosen,
        separate: false,
        format: "ply",
        units: "mm",
        text: false,
        replace: None,
        error: None,
        picking: false,
    });
}

fn params(state: &Dialog) -> Value {
    let mut p = json!({ "separate": state.separate });
    if state.format != "e57" {
        p["units"] = json!(state.units);
    }
    if state.text && state.format == "ply" {
        p["text"] = json!(true);
    }
    if state.only_chosen {
        p["clouds"] = json!(state.chosen);
    }
    p
}

fn run(app: &mut SolveApp, p: Value) {
    let Some(state) = app.tree.cloud_export.take() else { return };
    let title = tr!(app, "ui.point_cloud_job.exporting").to_string();
    crate::point_cloud_job::start(app, "pointcloud.export", p.clone(), title, Box::new(move |app, result| finished(app, state, p, result)));
}

fn finished(app: &mut SolveApp, mut state: Dialog, p: Value, result: Result<Value, String>) {
    match result {
        Ok(result) => {
            let files = result["files"].as_array().map_or(0, Vec::len);
            let lost: Vec<&str> = result["not_stored"].as_array().into_iter().flatten().filter_map(Value::as_str).collect();
            let mut message = tr!(app, "ui.point_cloud_export.done", files = files.to_string().as_str()).to_owned();
            if !lost.is_empty() {
                message.push(' ');
                message.push_str(&tr!(app, "ui.point_cloud_export.not_stored", what = lost.join(", ").as_str()));
            }
            for warning in result["warnings"].as_array().into_iter().flatten().filter_map(Value::as_str) {
                message.push(' ');
                message.push_str(warning);
            }
            app.set_status(message, false);
        }
        Err(error) => {
            if state.session != app.session.uid {
                // Its dialog belongs to a design not shown: the error still says what was written.
                app.set_status(error, true);
                return;
            }
            if error.contains(THERE) {
                state.replace = Some((p, error));
            } else {
                state.error = Some(error);
            }
            app.tree.cloud_export = Some(state);
        }
    }
}

fn pick(app: &mut SolveApp) {
    if app.file_picker_busy() {
        return;
    }
    let Some(state) = app.tree.cloud_export.as_mut() else { return };
    state.picking = true;
    state.error = None;
    let (session, mut p, format) = (state.session, params(state), state.format);
    app.pick_save(&format!("point-cloud.{format}"), &[format], move |app, path| {
        if app.session.uid != session {
            app.tree.cloud_export = None;
            return;
        }
        if let Some(state) = app.tree.cloud_export.as_mut() {
            state.picking = false;
        }
        if let Some(path) = path {
            p["path"] = json!(path);
            run(app, p);
        }
    });
}

fn choice(ui: &mut egui::Ui, label: &str, on: bool, enabled: bool) -> bool {
    let kind = if on { ui_kit::Button::SmallSelected } else { ui_kit::Button::Small };
    ui.add_enabled_ui(enabled, |ui| ui_kit::button(ui, label, kind).clicked()).inner
}

pub(crate) fn show(app: &mut SolveApp, ctx: &egui::Context) {
    let Some(mut state) = app.tree.cloud_export.clone() else { return };
    if state.session != app.session.uid {
        app.tree.cloud_export = None;
        return;
    }
    if state.picking {
        return;
    }
    let mut go = false;
    let mut replace = None;
    let mut dismiss = false;
    let id = egui::Id::unique(("point_cloud_export", ctx.viewport_id()));
    let modal = ui_kit::Container::new(ctx, ui_kit::Surface::Window).modal(id).show(ctx, |ui| {
        ui.set_width(380.0);
        ui.heading(tr!(app, "cmd.pointcloud.export"));
        if let Some((p, refusal)) = &state.replace {
            ui.label(refusal);
            ui.horizontal(|ui| {
                dismiss = ui_kit::button(ui, tr!(app, "ui.cancel"), ui_kit::Button::Small).clicked();
                if ui_kit::button(ui, tr!(app, "ui.point_cloud_export.replace"), ui_kit::Button::Primary).clicked() {
                    let mut p = p.clone();
                    p["overwrite"] = json!(true);
                    replace = Some(p);
                }
            });
            return;
        }
        ui.label(tr!(app, "ui.point_cloud_export.clouds"));
        ui.horizontal(|ui| {
            if choice(ui, tr!(app, "ui.point_cloud_export.visible"), !state.only_chosen, true) {
                state.only_chosen = false;
            }
            let selected = tr!(app, "ui.point_cloud_export.selected", count = state.chosen.len().to_string().as_str()).to_owned();
            if choice(ui, &selected, state.only_chosen, true) {
                state.only_chosen = true;
            }
        });
        if state.only_chosen {
            crate::point_cloud_field::show(app, ui, &mut state.chosen, false);
        }
        ui.label(tr!(app, "ui.point_cloud_export.files"));
        ui.horizontal(|ui| {
            if choice(ui, tr!(app, "ui.point_cloud_export.one_file"), !state.separate, true) {
                state.separate = false;
            }
            if choice(ui, tr!(app, "ui.point_cloud_export.each_cloud"), state.separate, true) {
                state.separate = true;
            }
        });
        ui.label(tr!(app, "ui.point_cloud_export.format"));
        ui.horizontal(|ui| {
            for format in FORMATS {
                if choice(ui, &format.to_uppercase(), state.format == format, true) {
                    state.format = format;
                }
            }
        });
        if state.format == "ply" {
            ui_kit::checkbox(ui, tr!(app, "ui.point_cloud_export.text"), &mut state.text);
        }
        ui.label(tr!(app, "ui.point_cloud_export.units"));
        ui.horizontal(|ui| {
            // E57 stores metres.
            let e57 = state.format == "e57";
            for units in UNITS {
                let on = if e57 { units == "m" } else { state.units == units };
                if choice(ui, units, on, !e57) {
                    state.units = units;
                }
            }
        });
        if let Some(error) = &state.error {
            ui.label(error);
        }
        ui.horizontal(|ui| {
            dismiss = ui_kit::button(ui, tr!(app, "ui.cancel"), ui_kit::Button::Small).clicked();
            // No cloud chosen never means all of them.
            let ready = !state.only_chosen || !state.chosen.is_empty();
            go = ui
                .add_enabled_ui(ready, |ui| ui_kit::button(ui, tr!(app, "ui.point_cloud_export.export"), ui_kit::Button::Primary).clicked())
                .inner;
        });
    });
    if dismiss || modal.should_close() {
        app.tree.cloud_export = None;
        return;
    }
    app.tree.cloud_export = Some(state);
    if go {
        pick(app);
    } else if let Some(p) = replace {
        if let Some(state) = app.tree.cloud_export.as_mut() {
            state.replace = None;
        }
        run(app, p);
    }
}

#[cfg(test)]
#[path = "point_cloud_export_ui_tests.rs"]
mod tests;
