//! The field that says which point clouds a command works on, by their Browser names. The app's
//! own dialogs (Merge, Export) and plugin forms (`x-solidcraft-point-clouds`) draw this one.

use solidcraft_engine::doc::ids::ObjectId;

use crate::{SolveApp, ui_kit};

/// What a field starts with: the clouds picked in the Browser, else the design's only cloud.
/// Several clouds with none picked, or several picked for a field that takes `one`, start empty:
/// the user chooses.
pub(crate) fn start(app: &SolveApp, one: bool) -> Vec<ObjectId> {
    let picked = crate::browser::picked_point_clouds(app);
    match (picked.as_slice(), app.session.doc.point_clouds.as_slice()) {
        ([], [only]) => vec![only.id],
        ([], _) => Vec::new(),
        (several, _) if one && several.len() > 1 => Vec::new(),
        _ => picked,
    }
}

/// The design's clouds to tick, hidden ones marked. With `one`, a tick replaces the last.
/// Clouds the design no longer has leave `chosen`.
pub(crate) fn show(app: &SolveApp, ui: &mut egui::Ui, chosen: &mut Vec<ObjectId>, one: bool) {
    let clouds = &app.session.doc.point_clouds;
    chosen.retain(|id| clouds.iter().any(|c| c.id == *id));
    egui::ScrollArea::vertical().id_salt("point_cloud_field").max_height(220.0).show(ui, |ui| {
        for cloud in clouds.iter() {
            let on = chosen.contains(&cloud.id);
            let label =
                if cloud.visible { cloud.name.clone() } else { tr!(app, "ui.point_cloud_field.hidden", name = cloud.name.as_str()).to_owned() };
            ui.push_id(cloud.id, |ui| {
                let kind = if on { ui_kit::Button::SmallSelected } else { ui_kit::Button::Small };
                if ui_kit::button(ui, label, kind).clicked() {
                    if on {
                        chosen.retain(|c| *c != cloud.id);
                    } else {
                        if one {
                            chosen.clear();
                        }
                        chosen.push(cloud.id);
                    }
                }
            });
        }
    });
}
