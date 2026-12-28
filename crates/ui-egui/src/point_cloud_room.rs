//! Where the point cloud cards and notices may stand in the view: above the navigation bar where
//! it is drawn, clear of the view cube, the color legends, the docked panels and the status bar,
//! and clear of one another.

use egui::Rect;

use crate::SolveApp;

/// The cards, each naming where it was drawn last.
pub(crate) const TOOL_CARD: &str = "tool";
pub(crate) const NOTICE: &str = "notice";
pub(crate) const LEGENDS: &str = "legends";

fn key(ctx: &egui::Context, name: &str) -> egui::Id {
    egui::Id::unique(("point_cloud_room", name, ctx.viewport_id()))
}

/// Remembers where `name` was drawn this frame.
pub(crate) fn note(ctx: &egui::Context, name: &str, rect: Rect) {
    let (id, frame) = (key(ctx, name), ctx.cumulative_frame_nr());
    ctx.data_mut(|d| d.insert_temp(id, (frame, rect)));
}

/// Where `name` was drawn this frame or the last.
pub(crate) fn drawn(ctx: &egui::Context, name: &str) -> Option<Rect> {
    let frame = ctx.cumulative_frame_nr();
    ctx.data(|d| d.get_temp::<(u64, Rect)>(key(ctx, name)))
        .filter(|(f, r)| f.saturating_add(1) >= frame && r.is_positive())
        .map(|(_, r)| r)
}

/// `room` with what `taken` covers cut off it: from the bottom or the top when `taken` is wide,
/// else from the side it stands at.
pub(crate) fn without(mut room: Rect, taken: Rect, gap: f32) -> Rect {
    if !taken.is_positive() || !room.intersects(taken) {
        return room;
    }
    if taken.width() >= taken.height() {
        if taken.center().y > room.center().y {
            room.max.y = (taken.top() - gap).max(room.top());
        } else {
            room.min.y = (taken.bottom() + gap).min(room.bottom());
        }
    } else if taken.center().x > room.center().x {
        room.max.x = (taken.left() - gap).max(room.left());
    } else {
        room.min.x = (taken.right() + gap).min(room.right());
    }
    room
}

/// The part of the view `view` cards may take: what the panels, the status bar and the navigation
/// bar leave of it.
pub(crate) fn room(app: &SolveApp, ctx: &egui::Context, view: Rect) -> Rect {
    let gap = solidcraft_theme::Tokens::get().space_8;
    let mut room = crate::viewport_details::free_area(app, view);
    room = room.intersect(crate::shell::bottom_readout_rect(app, view));
    if let Some(frame) = app.universal_panel_frame() {
        for section in &frame.layout.sections {
            let bounds = crate::panel_runtime::egui_rect(section.outer);
            if section.zone == solidcraft_engine::panels::Zone::Right && bounds.intersects(room) {
                room.max.x = (bounds.left() - gap).clamp(room.left(), room.right());
            }
        }
    }
    if let Some(bar) = crate::canvas::nav_bar_in(ctx, view) {
        room = without(room, bar, gap);
    }
    if let Some(legends) = drawn(ctx, LEGENDS) {
        room.max.x = room.max.x.min(legends.left() - gap).max(room.left());
    }
    room
}

/// `room` without the view cube, for a card over the columns `column`.
pub(crate) fn clear_of_cube(app: &SolveApp, view: Rect, room: Rect, column: egui::Rangef) -> Rect {
    let cube = crate::viewport::axis_rect(app, view);
    if !cube.is_positive() || cube.right() <= column.min || cube.left() >= column.max {
        return room;
    }
    let gap = solidcraft_theme::Tokens::get().space_8;
    let mut out = room;
    if cube.center().y < view.center().y {
        out.min.y = out.min.y.max(cube.bottom() + gap).min(out.bottom());
    } else {
        out.max.y = out.max.y.min(cube.top() - gap).max(out.top());
    }
    out
}
