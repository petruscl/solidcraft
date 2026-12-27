//! The window's way into `pointcloud.merge`: the clouds picked in the Browser, listed for the
//! user to confirm or correct. The command merges exactly the clouds named to it.

use serde_json::{Value, json};
use solidcraft_engine::doc::ids::ObjectId;

use crate::{SolveApp, ui_kit};

/// What the dialog holds while it is open.
#[derive(Clone, Debug)]
pub(crate) struct Dialog {
    /// The design it was opened over.
    session: u64,
    pub(crate) chosen: Vec<ObjectId>,
    pub(crate) keep_originals: bool,
    error: Option<String>,
}

impl Dialog {
    #[cfg(test)]
    pub(crate) fn error(&self) -> Option<&str> {
        self.error.as_deref()
    }
}

/// Open over the clouds picked in the Browser. Fewer than two are not merged, and no other cloud
/// is taken in their place.
pub(crate) fn open(app: &mut SolveApp) {
    let chosen = crate::browser::picked_point_clouds(app);
    if chosen.len() < 2 {
        app.set_status(tr!(app, "ui.point_cloud_merge.pick_two").to_owned(), true);
        return;
    }
    app.tree.cloud_merge = Some(Dialog { session: app.session.uid, chosen, keep_originals: true, error: None });
}

fn names(app: &SolveApp, ids: &[ObjectId]) -> String {
    let name = |id: &ObjectId| app.session.doc.point_clouds.iter().find(|c| c.id == *id).map(|c| c.name.clone());
    ids.iter().filter_map(name).collect::<Vec<_>>().join(", ")
}

/// Merge the chosen clouds, as one undo step.
pub(crate) fn run(app: &mut SolveApp) {
    let Some(state) = app.tree.cloud_merge.take() else { return };
    // Read before the run: the originals may be removed by it.
    let merged = names(app, &state.chosen);
    let params = json!({ "clouds": state.chosen, "keep_originals": state.keep_originals });
    let title = tr!(app, "ui.point_cloud_job.merging").to_string();
    crate::point_cloud_job::start(app, "pointcloud.merge", params, title, Box::new(move |app, result| finished(app, state, &merged, result)));
}

fn finished(app: &mut SolveApp, mut state: Dialog, merged: &str, result: Result<Value, String>) {
    match result {
        Ok(result) => {
            let into = ObjectId::from_json(&result["cloud"]).map(|id| names(app, &[id])).unwrap_or_default();
            let points = result["points"].as_u64().unwrap_or(0).to_string();
            let mut message =
                tr!(app, "ui.point_cloud_merge.done", clouds = merged, name = into.as_str(), points = points.as_str()).to_owned();
            message.push(' ');
            let originals = if state.keep_originals { tr!(app, "ui.point_cloud_merge.kept") } else { tr!(app, "ui.point_cloud_merge.removed") };
            message.push_str(originals);
            let lost: Vec<&str> = result["discarded"].as_array().into_iter().flatten().filter_map(Value::as_str).collect();
            if !lost.is_empty() {
                message.push(' ');
                message.push_str(&tr!(app, "ui.point_cloud_merge.not_kept", what = lost.join(", ").as_str()));
            }
            for warning in result["warnings"].as_array().into_iter().flatten().filter_map(Value::as_str) {
                message.push(' ');
                message.push_str(warning);
            }
            app.tree.picked_clouds.clear();
            app.set_status(message, false);
        }
        Err(error) => {
            state.error = Some(error);
            app.tree.cloud_merge = Some(state);
        }
    }
}

pub(crate) fn show(app: &mut SolveApp, ctx: &egui::Context) {
    let Some(mut state) = app.tree.cloud_merge.clone() else { return };
    if state.session != app.session.uid {
        app.tree.cloud_merge = None;
        return;
    }
    let mut go = false;
    let mut dismiss = false;
    let id = egui::Id::unique(("point_cloud_merge", ctx.viewport_id()));
    let modal = ui_kit::Container::new(ctx, ui_kit::Surface::Window).modal(id).show(ctx, |ui| {
        ui.set_width(340.0);
        ui.heading(tr!(app, "cmd.pointcloud.merge"));
        ui.label(tr!(app, "ui.point_cloud_merge.clouds"));
        crate::point_cloud_field::show(app, ui, &mut state.chosen, false);
        ui_kit::checkbox(ui, tr!(app, "ui.point_cloud_merge.keep"), &mut state.keep_originals);
        if let Some(error) = &state.error {
            ui.label(error);
        }
        ui.horizontal(|ui| {
            dismiss = ui_kit::button(ui, tr!(app, "ui.cancel"), ui_kit::Button::Small).clicked();
            let ready = state.chosen.len() >= 2;
            go = ui.add_enabled_ui(ready, |ui| ui_kit::button(ui, tr!(app, "ui.point_cloud_merge.merge"), ui_kit::Button::Primary).clicked()).inner;
        });
    });
    if dismiss || modal.should_close() {
        app.tree.cloud_merge = None;
        return;
    }
    app.tree.cloud_merge = Some(state);
    if go {
        run(app);
    }
}

#[cfg(test)]
#[path = "point_cloud_merge_ui_tests.rs"]
mod tests;
