//! Point clouds (#5151): with the GPU viewport their points, segments and triangles are drawn in
//! the 3D pass (depth-tested with the model), coloured and filtered by the shaders; the CPU
//! viewport draws some of their points over its image.

use std::cell::RefCell;
use std::collections::HashMap;
use std::sync::{Arc, Weak};

use egui::{Painter, Shape};
use solidcraft_engine::doc::ModelState;
use solidcraft_engine::doc::ids::ObjectId;
use solidcraft_engine::doc::point_cloud::{ColorBy, Deviation, Keep, On, PLAIN, PointCloud, Source, VIEW_FILTERS, ViewKeep, byte};
use solidcraft_engine::doc::point_cloud_distribution::color_range_by;
use solidcraft_viewport_gpu::view::{Cell, CloudFilter, CloudStyle, ColorMode, FILTERS, GpuCloud, cloud_cell};

use crate::SolveApp;
use crate::browser::point_cloud_tracks::{Ask, Paint, Tracks};
use crate::viewport::Proj;

// The shaders apply as many filters as the rule for the points shown reads.
const _: () = assert!(FILTERS == VIEW_FILTERS);

/// Most points the CPU viewport draws of all clouds together.
const MAX_CPU_POINTS: usize = 100_000;

/// What a cloud's records are made from: they are made again only when one of these changes.
/// Its colour range, filter ranges and dot size are its style, read by the shaders.
#[derive(Clone, PartialEq)]
struct Key {
    data: Vec<usize>,
    len: usize,
    origin: [u64; 3],
    transform: [u64; 16],
    color_by: ColorBy,
    color: Option<[u32; 3]>,
    value: Option<String>,
    filtered: [Option<String>; FILTERS],
    /// Colors by deviation are baked into the records.
    deviation: Option<Box<Deviation>>,
}

impl Key {
    fn of(c: &PointCloud) -> Key {
        let mut data = vec![
            Arc::as_ptr(c.points.values()).cast::<f32>() as usize,
            Arc::as_ptr(&c.colors.0).cast::<u8>() as usize,
            Arc::as_ptr(&c.complex.segments.0).cast::<u32>() as usize,
            Arc::as_ptr(&c.complex.triangles.0).cast::<u32>() as usize,
        ];
        data.extend(c.complex.columns.iter().map(|k| Arc::as_ptr(&k.values.0).cast::<f32>() as usize));
        Key {
            data,
            len: c.len(),
            origin: [c.origin.x, c.origin.y, c.origin.z].map(f64::to_bits),
            transform: std::array::from_fn(|i| c.transform[i / 4][i % 4].to_bits()),
            color_by: c.color_by,
            color: c.color.map(|k| k.map(f32::to_bits)),
            value: c.colored_property().map(str::to_string),
            filtered: std::array::from_fn(|k| c.filters.get(k).map(|f| f.property.clone())),
            deviation: c.complex.deviation.clone(),
        }
    }
}

/// Records of a cloud's dots, segments and triangles.
type Records = [Arc<Vec<u8>>; 3];

thread_local! {
    /// Records by cloud id: what they were made from, their version and bytes.
    static RECORDS: RefCell<HashMap<ObjectId, (Key, u64, Records)>> = RefCell::new(HashMap::new());
    static VERSION: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
    /// By cloud id, the values its coloured property takes over what is kept, worked out off the
    /// frame (one worker a cloud, so that each keeps its own geometry).
    static EXTENTS: RefCell<HashMap<ObjectId, Tracks>> = RefCell::new(HashMap::new());
}

/// The ramp's range of `c` as drawn ([`as_drawn`]): the one set, else, by a property, exactly
/// the values it takes over what the drawn filters keep. Worked out off the frame: until then,
/// the last answer, or the cloud's own bound.
pub(crate) fn color_range(ctx: &egui::Context, c: &PointCloud) -> Option<[f64; 2]> {
    color_range_by(c, |property, axis| {
        let ask = Ask {
            property: property.to_string(),
            span: axis,
            loupe: axis,
            bins: 1,
            paint: Paint::One,
            filters: c.filters.iter().take(FILTERS).cloned().collect(),
            changes_of: None,
        };
        EXTENTS.with(|e| e.borrow_mut().entry(c.id).or_default().answer(ctx, c, "extent", ask)).and_then(|a| a.extent)
    })
}

fn records(c: &PointCloud) -> Records {
    let world: Vec<[f32; 3]> = (0..c.len())
        .map(|i| {
            // Placed in double precision: the cloud's origin may be far from the design's.
            let w = c.world_point(i).unwrap_or_default();
            [w.x as f32, w.y as f32, w.z as f32]
        })
        .collect();
    let plain = PLAIN.map(byte);
    let single = c.color.unwrap_or(PLAIN).map(byte);
    let deviated = c.deviation_colors();
    let own = |i: u32| match c.color_by {
        ColorBy::Property if deviated.is_some() => deviated.as_ref().map_or(plain, |color| color(i as usize)),
        ColorBy::Single => single,
        ColorBy::File => c.colors.get(i as usize).unwrap_or(plain),
        ColorBy::Height | ColorBy::Property => plain,
    };
    // The coloured property, then the filtered ones.
    let names: [Option<&str>; 1 + FILTERS] =
        std::array::from_fn(|k| if k == 0 { c.colored_property() } else { c.filters.get(k - 1).map(|f| f.property.as_str()) });
    let complex = &c.complex;
    let width = complex.column("width", On::Segment).map(|k| &k.values.0[..]);
    let height = complex.column("height", On::Segment).map(|k| &k.values.0[..]);
    let mut out: [Vec<u8>; 3] = Default::default();
    let mut used = vec![false; c.len()];
    // Each point's one segment in and one segment out, when it has exactly one of each: a bead
    // runs through it, and its two segments meet there mitred.
    let (mut into, mut out_of) = (vec![None; c.len()], vec![None; c.len()]);
    for ends in complex.segments.0.as_chunks::<2>().0 {
        let [a, b] = ends.map(|i| i as usize);
        if let Some(slot) = out_of.get_mut(a) {
            *slot = if slot.is_none() { Some(Some(b)) } else { Some(None) };
        }
        if let Some(slot) = into.get_mut(b) {
            *slot = if slot.is_none() { Some(Some(a)) } else { Some(None) };
        }
    }
    let through = |links: &[Option<Option<usize>>], at: u32| links.get(at as usize).copied().flatten().flatten().and_then(|k| world.get(k).copied());
    for (kind, on, n) in [(1usize, On::Segment, 2usize), (2, On::Triangle, 3)] {
        let indices = if n == 2 { &complex.segments.0 } else { &complex.triangles.0 };
        let sources = names.map(|name| name.and_then(|n| c.source(n, on)));
        for (e, ids) in indices.chunks_exact(n).enumerate() {
            let at = |k: usize| ids.get(k.min(n - 1)).copied().unwrap_or(0);
            let corners = [at(0), at(1), at(2)];
            for i in corners {
                if let Some(u) = used.get_mut(i as usize) {
                    *u = true;
                }
            }
            let mut cell =
                Cell { corners: corners.map(|i| world.get(i as usize).copied().unwrap_or_default()), rgb: own(corners[0]), ..Default::default() };
            let values = sources.map(|s| {
                s.map(|s| match s {
                    Source::Coordinate(k) => cell.corners.map(|p| p[k]),
                    Source::Corners(v) => corners.map(|i| v.get(i as usize).copied().unwrap_or(0.0)),
                    Source::Element(v) => [v.get(e).copied().unwrap_or(0.0); 3],
                })
            });
            if on == On::Segment {
                let [a, b] = [corners[0], corners[1]];
                // The point before `a` only when `a` is passed through, not where beads branch.
                let joined = |at: u32| matches!((into.get(at as usize), out_of.get(at as usize)), (Some(Some(Some(_))), Some(Some(Some(_)))));
                let before = through(&into, a).filter(|_| joined(a));
                let after = through(&out_of, b).filter(|_| joined(b));
                cell.neighbours = [before.unwrap_or(cell.corners[0]), after.unwrap_or(cell.corners[1])];
                cell.size = [width.and_then(|w| w.get(e)).copied().unwrap_or(0.0), height.and_then(|h| h.get(e)).copied().unwrap_or(0.0)];
            }
            fill(&mut cell, values);
            cloud_cell(&mut out[kind], &cell);
        }
    }
    // The points drawn as dots: those no segment or triangle ends on.
    let sources = names.map(|name| name.and_then(|n| c.source(n, On::Point)));
    for (i, p) in world.iter().enumerate() {
        if used.get(i).copied().unwrap_or(false) {
            continue;
        }
        let mut cell = Cell { corners: [*p; 3], rgb: own(i as u32), ..Default::default() };
        let values = sources.map(|s| {
            s.map(|s| match s {
                Source::Coordinate(k) => [p[k]; 3],
                Source::Corners(v) | Source::Element(v) => [v.get(i).copied().unwrap_or(0.0); 3],
            })
        });
        fill(&mut cell, values);
        cloud_cell(&mut out[0], &cell);
    }
    out.map(Arc::new)
}

/// The coloured value and the filtered values of a cell, where it has them.
fn fill(cell: &mut Cell, values: [Option<[f32; 3]>; 1 + FILTERS]) {
    let [value, filtered @ ..] = values;
    if let Some(v) = value {
        cell.value = v;
        cell.has |= 1 << FILTERS;
    }
    for (k, f) in filtered.into_iter().enumerate() {
        if let Some(f) = f {
            cell.filtered[k] = f;
            cell.has |= 1 << k;
        }
    }
}

/// The cloud as it is drawn now: a filter `playing` in the Edit Point Cloud card at its range
/// now, so that what follows from the filters (the ramp's automatic range) follows it too.
pub(crate) fn as_drawn(c: &PointCloud, playing: impl Fn(usize) -> Option<[f64; 2]>) -> std::borrow::Cow<'_, PointCloud> {
    let mut c = std::borrow::Cow::Borrowed(c);
    for k in 0..c.filters.len() {
        if let Some(range) = playing(k)
            && let Some(f) = c.to_mut().filters.get_mut(k)
        {
            f.keep = Keep::Range { range };
        }
    }
    c
}

/// How a cloud is coloured and which of its elements are shown, as the shaders read it; a filter
/// playing in the Edit Point Cloud card shows its range now.
fn style(ctx: &egui::Context, c: &PointCloud, playing: impl Fn(usize) -> Option<[f64; 2]>) -> CloudStyle {
    let c = as_drawn(c, playing);
    let property = c.colored_property();
    let mode = match (c.color_by, property) {
        (ColorBy::File | ColorBy::Single, _) | (_, None) => ColorMode::Own,
        // Each point carries its own color: the scale is not the height ramp.
        _ if c.deviation_colors().is_some() => ColorMode::Own,
        (_, Some(name)) if c.complex.integer(name) => ColorMode::Palette,
        _ => ColorMode::Ramp,
    };
    let mut filters = [CloudFilter::Off; FILTERS];
    for (f, slot) in c.filters.iter().zip(filters.iter_mut()) {
        *slot = match c.view_keep(f) {
            ViewKeep::Range(range) => CloudFilter::Range(range),
            ViewKeep::Values { offset, mask } => CloudFilter::Values { offset, mask },
        };
    }
    let range = color_range(ctx, &c).unwrap_or([0.0, 1.0]).map(|v| v as f32);
    CloudStyle { mode, range, filters, point_size: c.point_size as f32 }
}

thread_local! {
    /// The records of the previewed cloud, drawn besides the design's clouds.
    static GHOST: std::cell::RefCell<Option<(Key, u64, Records)>> = const { std::cell::RefCell::new(None) };
}

/// Set in the id a previewed cloud is drawn under, so the GPU keeps it apart from the cloud itself.
const GHOST_ID: u128 = 1 << 127;

/// The previewed cloud of a pick mode: a copy in one color, where the preview puts it.
fn ghost(app: &SolveApp) -> Option<PointCloud> {
    let (id, transform) = crate::plugin_cloud_pick::ghost(app)?;
    let mut cloud = app.session.doc.point_clouds.iter().find(|c| c.id == id)?.clone();
    cloud.transform = transform;
    cloud.color_by = ColorBy::Single;
    cloud.color = Some(crate::plugin_cloud_pick::tint(app, id).unwrap_or(crate::plugin_cloud_pick::TINTS[1]));
    Some(cloud)
}

/// Let go of every cloud's records and extents: the design they are of is not shown any more.
pub(crate) fn forget() {
    GHOST.with_borrow_mut(|g| *g = None);
    EXTENTS.with_borrow_mut(HashMap::clear);
    RECORDS.with_borrow_mut(HashMap::clear);
}

/// The cloud's placement in the viewport, including the temporary Align Scan preview.
pub(crate) fn previewed<'a>(app: &SolveApp, cloud: &'a PointCloud) -> std::borrow::Cow<'a, PointCloud> {
    let Some(transform) =
        crate::dialogs_scan_align::preview_cloud_transform(app, cloud.id).or_else(|| crate::plugin_cloud_pick::preview_transform(app, cloud.id))
    else {
        return std::borrow::Cow::Borrowed(cloud);
    };
    let mut cloud = cloud.clone();
    cloud.transform = transform;
    std::borrow::Cow::Owned(cloud)
}

/// The cloud as a picking mode colors it, the design's own color left as it is.
fn tinted<'a>(app: &SolveApp, cloud: std::borrow::Cow<'a, PointCloud>) -> std::borrow::Cow<'a, PointCloud> {
    let Some(color) = crate::plugin_cloud_pick::tint(app, cloud.id) else { return cloud };
    let mut cloud = cloud.into_owned();
    cloud.color_by = ColorBy::Single;
    cloud.color = Some(color);
    std::borrow::Cow::Owned(cloud)
}

/// The clouds to draw: the design's shown ones, or while a plugin form previews its run, the
/// shown ones of that result.
fn drawn(app: &SolveApp) -> Box<dyn Iterator<Item = &PointCloud> + '_> {
    match app.preview.clouds.as_ref().filter(|_| app.preview.active) {
        Some(clouds) => Box::new(clouds.iter().filter(|c| c.visible)),
        None => Box::new(solidcraft_engine::view::shown_point_clouds(&app.session)),
    }
}

/// The shown point clouds as the GPU draws them.
pub fn gpu_clouds(app: &SolveApp, ctx: &egui::Context) -> Vec<GpuCloud> {
    let doc = &app.session.doc;
    EXTENTS.with(|e| e.borrow_mut().retain(|id, _| doc.point_clouds.iter().any(|c| c.id == *id)));
    RECORDS.with(|m| {
        let mut m = m.borrow_mut();
        m.retain(|id, _| doc.point_clouds.iter().any(|c| c.id == *id));
        drawn(app)
            .filter(|c| !crate::plugin_cloud_pick::hidden_in_view(app, c.id))
            .map(|raw_c| {
                let c = tinted(app, previewed(app, raw_c));
                let key = Key::of(&c);
                let (version, [dots, segments, triangles]) = match m.get(&c.id) {
                    Some((k, version, records)) if *k == key => (*version, records.clone()),
                    _ => {
                        let version = VERSION.with(|v| {
                            v.set(v.get() + 1);
                            v.get()
                        });
                        let records = records(&c);
                        m.insert(c.id, (key, version, records.clone()));
                        (version, records)
                    }
                };
                let playing = |k: usize| app.tree.cloud_panel.as_ref().and_then(|p| p.playing(c.id, k));
                GpuCloud { id: c.id.bits(), version, dots, segments, triangles, style: style(ctx, &c, playing) }
            })
            .chain(ghost(app).map(|c| {
                let key = Key::of(&c);
                let (version, [dots, segments, triangles]) = GHOST.with_borrow_mut(|cache| match cache {
                    Some((k, version, records)) if *k == key => (*version, records.clone()),
                    _ => {
                        let version = VERSION.with(|v| {
                            v.set(v.get() + 1);
                            v.get()
                        });
                        let records = records(&c);
                        *cache = Some((key, version, records.clone()));
                        (version, records)
                    }
                });
                GpuCloud { id: c.id.bits() | GHOST_ID, version, dots, segments, triangles, style: style(ctx, &c, |_| None) }
            }))
            .collect()
    })
}

/// CPU viewport only: some of each shown cloud's points over the rendered model.
pub fn show(app: &SolveApp, painter: &Painter, proj: &Proj) {
    if app.viewport.gpu.is_some() {
        return;
    }
    let clouds: Vec<&PointCloud> = drawn(app).filter(|c| !crate::plugin_cloud_pick::hidden_in_view(app, c.id)).collect();
    let ghost = ghost(app);
    let clouds: Vec<&PointCloud> = clouds.into_iter().chain(ghost.as_ref()).collect();
    // (the ghost is told apart from the cloud it copies by its address)
    let total: usize = clouds.iter().map(|c| c.len()).sum();
    if total == 0 {
        return;
    }
    let stride = total.div_ceil(MAX_CPU_POINTS).max(1);
    let mut shapes = Vec::new();
    for raw_c in clouds {
        // The ghost is already colored.
        let c = previewed(app, raw_c);
        let c = if ghost.as_ref().is_some_and(|g| std::ptr::eq(g, raw_c)) { c } else { tinted(app, c) };
        let r = (c.point_size as f32 / painter.ctx().pixels_per_point() * 0.5).max(0.5);
        let shade = c.shade(color_range(painter.ctx(), &c));
        for i in (0..c.len()).step_by(stride) {
            let Some(p) = c.world_point(i) else { continue };
            let Some(q) = proj.to_screen(p) else { continue };
            shapes.push(Shape::rect_filled(egui::Rect::from_center_size(q, egui::vec2(r * 2.0, r * 2.0)), 0.0, crate::theme::model_color(shade(i))));
        }
    }
    painter.extend(shapes);
}

/// The coloring by deviation of each distinct one among the clouds this view draws.
fn legends(app: &SolveApp) -> Vec<Deviation> {
    let mut found: Vec<Deviation> = Vec::new();
    for c in drawn(app).filter(|c| !crate::plugin_cloud_pick::hidden_in_view(app, c.id)) {
        if crate::plugin_cloud_pick::tint(app, c.id).is_some() || c.deviation_colors().is_none() {
            continue;
        }
        let Some(style) = c.complex.deviation.as_deref() else { continue };
        // What was measured does not change how the colors read.
        let entry = Deviation { key: String::new(), ..style.clone() };
        if !found.contains(&entry) {
            found.push(entry);
        }
    }
    found
}

/// Whether the body a coloring measured is no longer as it was. Its shape is encoded again only
/// when the model was built again.
fn outdated(app: &SolveApp, ctx: &egui::Context, style: &Deviation) -> bool {
    if style.body_key.is_empty() {
        return false;
    }
    let Ok(state) = app.session.world_state() else { return false };
    let id = egui::Id::unique(("point_cloud_body_key", &style.body));
    let cached: Option<(Weak<ModelState>, Option<String>)> = ctx.data(|d| d.get_temp(id));
    let now = match cached {
        Some((built, key)) if std::ptr::eq(built.as_ptr(), Arc::as_ptr(&state)) => key,
        _ => {
            let key = solidcraft_engine::point_cloud_body_key(&state, &style.body);
            ctx.data_mut(|d| d.insert_temp(id, (Arc::downgrade(&state), key.clone())));
            key
        }
    };
    now.as_ref() != Some(&style.body_key)
}

/// A legend's width: the bar, its values beside it and the short lines above and below.
const LEGEND_WIDTH: f32 = 96.0;
const LEGEND_BAR: f32 = 12.0;
/// The bar takes what height there is up to this, and a legend with less than the least is not drawn.
const BAR_MOST: f32 = 420.0;
const BAR_LEAST: f32 = 40.0;
/// The least distance between the middles of two values beside the bar.
const VALUE_GAP: f32 = 14.0;

/// The strip at the right of `free` the legends stand in: left of the panels `panels` docked
/// there, and clear of `controls`, the other things drawn over the view (the navigator, the
/// navigation bar). `low` is kept free at the bottom for the readouts there.
fn column(free: egui::Rect, panels: &[egui::Rect], controls: &[egui::Rect]) -> egui::Rect {
    let mut out = free.shrink(8.0);
    out.max.y = (free.bottom() - 48.0).max(out.top());
    for panel in panels.iter().filter(|p| p.intersects(free) && p.center().x > free.center().x) {
        out.max.x = out.max.x.min(panel.left() - 8.0);
    }
    for control in controls.iter().filter(|c| c.is_positive()) {
        if control.right() <= out.right() - LEGEND_WIDTH || control.left() >= out.right() || !control.intersects(free) {
            continue;
        }
        // A bar standing along the edge is passed at its side; anything else above or below.
        if control.height() > 2.0 * control.width() && control.height() > free.height() * 0.3 {
            out.max.x = out.max.x.min(control.left() - 8.0);
        } else if control.center().y < free.center().y {
            out.min.y = out.min.y.max(control.bottom() + 8.0);
        } else {
            out.max.y = out.max.y.min(control.top() - 8.0);
        }
    }
    out
}

/// The values beside the bar that fit without overlapping, the first ones first.
fn fitting(values: Vec<(f32, String)>) -> Vec<(f32, String)> {
    let mut kept: Vec<(f32, String)> = Vec::new();
    for (y, text) in values {
        if kept.iter().all(|(other, _)| (other - y).abs() >= VALUE_GAP) {
            kept.push((y, text));
        }
    }
    kept
}

/// The colors of the deviation coloring as tall bars at the right of the view `viewport`, below
/// the navigator: more material at the top, less at the bottom. Painted only, so the view keeps
/// its clicks. Returns where the legends were drawn.
pub fn legend(app: &SolveApp, painter: &Painter, viewport: egui::Rect) -> Vec<egui::Rect> {
    const BODY_CHARS: usize = 12;
    let t = solidcraft_theme::Tokens::get();
    let font = egui::FontId::proportional(t.font_caption);
    let paint = |color: [u8; 3]| crate::theme::model_color(color);
    let mut drawn_at = Vec::new();
    let styles = legends(app);
    if styles.is_empty() {
        return drawn_at;
    }
    let free = crate::viewport_details::free_area(app, viewport);
    let panels: Vec<egui::Rect> = app.universal_panel_frame().map_or_else(Vec::new, |frame| {
        frame
            .layout
            .sections
            .iter()
            .filter(|s| s.zone == solidcraft_engine::panels::Zone::Right)
            .map(|s| crate::panel_runtime::egui_rect(s.outer))
            .collect()
    });
    let mut controls = vec![crate::viewport::axis_rect(app, viewport)];
    if app.ui.show_navigation_bar {
        controls.push(crate::navigation_bar_view::measured(app, painter.ctx(), viewport).rect);
    }
    controls.extend(crate::shell::navigator_clears(app));
    controls.extend(app.shell.top_bar_overlays.into_iter().flatten());
    let area = column(free, &panels, &controls);
    let mut right = area.right();
    for style in styles {
        let stale = outdated(app, painter.ctx(), &style)
            .then(|| painter.layout(tr!(app, "ui.plugin_cloud_deviation_outdated").to_owned(), font.clone(), t.warning, LEGEND_WIDTH - 12.0));
        let note = stale.as_ref().map_or(0.0, |g| g.size().y + 4.0);
        // The body's name above the bar, "Not measured" and the note below it.
        let around = 34.0 + 26.0 + note;
        let tall = (area.height() - around).min(BAR_MOST);
        if tall < BAR_LEAST || right - LEGEND_WIDTH < area.left() {
            break;
        }
        let panel = egui::Rect::from_min_size(egui::pos2(right - LEGEND_WIDTH, area.top()), egui::vec2(LEGEND_WIDTH, tall + around));
        right = panel.left() - 8.0;
        drawn_at.push(panel);
        let all = drawn_at.iter().fold(panel, |all, one| all.union(*one));
        crate::point_cloud_room::note(painter.ctx(), crate::point_cloud_room::LEGENDS, all);
        painter.rect_filled(panel, 4.0, t.overlay);
        let text = |at: egui::Pos2, align: egui::Align2, what: &str, color: egui::Color32| {
            painter.text(at, align, what, font.clone(), color);
        };
        // A long body name must not run out of the panel.
        let mut body: String = style.body.chars().take(BODY_CHARS).collect();
        if body.len() < style.body.len() {
            body.push_str("...");
        }
        text(egui::pos2(panel.center().x, panel.top() + 12.0), egui::Align2::CENTER_CENTER, &body, t.text);
        let bar = egui::Rect::from_min_size(egui::pos2(panel.right() - 10.0 - LEGEND_BAR, panel.top() + 30.0), egui::vec2(LEGEND_BAR, tall));
        let beside = |y: f32| egui::pos2(bar.left() - 7.0, y);
        let mm = |value: f64| format!("{value:+.3} mm");
        // Where zero and the tolerance limits stand, and the values in the order they are kept.
        let (limits, values) = if style.rainbow {
            // Even from the lower end to zero and from zero to the upper one, whatever their sizes.
            let at = |position: f64| bar.center().y - position as f32 * tall * 0.5;
            let y = |value: f64| at(value / if value < 0.0 { style.minus } else { style.plus }.max(f64::MIN_POSITIVE));
            let mut mesh = egui::Mesh::default();
            const STEPS: u32 = 120;
            for i in 0..STEPS {
                let edge = |k: u32| f64::from(k) / f64::from(STEPS) * 2.0 - 1.0;
                let middle = (edge(i) + edge(i + 1)) * 0.5;
                // One color a strip, so that bands keep their edges.
                let value = middle * if middle < 0.0 { style.minus } else { style.plus };
                let color = paint(Deviation::rainbow_color(style.position(value)));
                let base = mesh.vertices.len() as u32;
                for (x, p) in [(bar.left(), edge(i)), (bar.right(), edge(i)), (bar.left(), edge(i + 1)), (bar.right(), edge(i + 1))] {
                    mesh.colored_vertex(egui::pos2(x, at(p)), color);
                }
                mesh.add_triangle(base, base + 1, base + 2);
                mesh.add_triangle(base + 1, base + 3, base + 2);
            }
            painter.add(Shape::mesh(mesh));
            let limits = [y(style.excess.min(style.plus)), y((-style.lack).max(-style.minus))];
            let values = vec![
                (bar.top(), mm(style.plus)),
                (bar.bottom(), mm(-style.minus)),
                (limits[0], mm(style.excess)),
                (limits[1], mm(-style.lack)),
                (at(0.0), "0 mm".to_owned()),
            ];
            (limits, values)
        } else {
            let third = tall / 3.0;
            for (k, color) in [style.excess_color, style.within_color, style.lacking_color].into_iter().enumerate() {
                let part = egui::Rect::from_min_size(egui::pos2(bar.left(), bar.top() + third * k as f32), egui::vec2(LEGEND_BAR, third));
                painter.rect_filled(part, 0.0, paint(color));
            }
            let limits = [bar.top() + third, bar.bottom() - third];
            let values = vec![(limits[0], mm(style.excess)), (limits[1], mm(-style.lack)), (bar.center().y, "0 mm".to_owned())];
            (limits, values)
        };
        for line in limits {
            painter.line_segment([egui::pos2(bar.left() - 4.0, line), egui::pos2(bar.right() + 4.0, line)], egui::Stroke::new(1.5, t.text));
        }
        for (y, value) in fitting(values) {
            text(beside(y), egui::Align2::RIGHT_CENTER, &value, t.text);
        }
        let swatch = egui::Rect::from_center_size(egui::pos2(panel.left() + 11.0, bar.bottom() + 15.0), egui::vec2(10.0, 10.0));
        painter.rect_filled(swatch, 2.0, paint(style.not_measured_color));
        text(swatch.right_center() + egui::vec2(5.0, 0.0), egui::Align2::LEFT_CENTER, tr!(app, "ui.plugin_cloud_deviation_none"), t.text_dim);
        if let Some(note) = stale {
            painter.galley(egui::pos2(panel.left() + 6.0, bar.bottom() + 24.0), note, t.warning);
        }
    }
    drawn_at
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_previewed_run_draws_its_own_clouds() {
        let mut h = crate::scenario::Harness::new();
        let path = std::env::temp_dir().join(format!("solidcraft-ui-cloud-preview-{}.xyz", std::process::id()));
        std::fs::write(&path, "0 0 0\n10 0 0\n").unwrap();
        h.app.run("pointcloud.insert", serde_json::json!({"path": path.to_string_lossy()})).unwrap();
        std::fs::remove_file(&path).unwrap();
        let mut previewed = h.app.session.doc.point_clouds.clone();
        previewed[0].point_size = 7.0;
        h.app.preview.clouds = Some(previewed);
        h.app.preview.active = true;
        assert_eq!(gpu_clouds(&h.app, &h.ctx)[0].style.point_size, 7.0);
        h.app.preview.active = false;
        assert_ne!(gpu_clouds(&h.app, &h.ctx)[0].style.point_size, 7.0);
    }

    #[test]
    fn records_are_made_again_only_when_the_cloud_changes_and_its_style_follows_it() {
        let mut h = crate::scenario::Harness::new();
        let dir = std::env::temp_dir().join(format!("solidcraft-ui-cloud-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("two.xyz");
        std::fs::write(&path, "0 0 0 255 0 0\n10 0 0 0 255 0\n").unwrap();
        let r = h.app.run("pointcloud.insert", serde_json::json!({"path": path.to_string_lossy(), "point_size": 3})).unwrap();
        let id = r["cloud"].as_u64().unwrap();
        h.app.run("browser.collapse_all", serde_json::json!({})).unwrap();
        assert!(!crate::browser::is_open(&h.app, "point_clouds", true));
        h.app.run("browser.expand_all", serde_json::json!({})).unwrap();
        assert!(crate::browser::is_open(&h.app, "point_clouds", true));
        let first = gpu_clouds(&h.app, &h.ctx);
        assert_eq!(first.len(), 1);
        let size = solidcraft_viewport_gpu::view::CELL_SIZE;
        assert_eq!((first[0].dots.len(), first[0].segments.len()), (2 * size, 0));
        // The second point: at x = 10, green.
        assert_eq!(&first[0].dots[size..size + 4], &10f32.to_le_bytes());
        assert_eq!(&first[0].dots[2 * size - 4..2 * size - 1], &[0, 255, 0]);
        assert_eq!(first[0].style.point_size, 3.0);
        assert_eq!(gpu_clouds(&h.app, &h.ctx)[0].version, first[0].version, "unchanged: the same records");
        h.app.run("pointcloud.edit", serde_json::json!({"cloud": id, "color": [0, 0, 1]})).unwrap();
        let blue = gpu_clouds(&h.app, &h.ctx);
        assert_ne!(blue[0].version, first[0].version);
        assert_eq!(&blue[0].dots[size - 4..size - 1], &[0, 0, 255]);
        // By height: a ramp over the range, the range a style alone.
        h.app.run("pointcloud.edit", serde_json::json!({"cloud": id, "color_by": "height", "height_range": [0, 1]})).unwrap();
        let ramp = gpu_clouds(&h.app, &h.ctx);
        assert_eq!((ramp[0].style.mode, ramp[0].style.range), (ColorMode::Ramp, [0.0, 1.0]));
        h.app.run("pointcloud.edit", serde_json::json!({"cloud": id, "height_range": [0, 2]})).unwrap();
        let wider = gpu_clouds(&h.app, &h.ctx);
        assert_eq!((wider[0].version, wider[0].style.range), (ramp[0].version, [0.0, 2.0]), "a new range uploads nothing");
        // Hidden, alone or with its folder: nothing drawn; the view frames it while shown.
        assert!(!solidcraft_engine::view::bounds(&h.app.session).unwrap().is_empty());
        let first_bounds = crate::viewport::model_bounds(&h.app);
        assert!(!first_bounds.is_empty());
        assert_eq!(crate::viewport::model_bounds(&h.app), first_bounds, "cached sketch bounds keep the point cloud extent");
        h.app.run("pointcloud.edit", serde_json::json!({"cloud": id, "visible": false})).unwrap();
        assert!(gpu_clouds(&h.app, &h.ctx).is_empty());
        assert!(solidcraft_engine::view::bounds(&h.app.session).unwrap().is_empty());
        assert!(crate::viewport::model_bounds(&h.app).is_empty());
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn the_view_draws_what_the_rule_for_shown_points_keeps() {
        let mut h = crate::scenario::Harness::new();
        let dir = std::env::temp_dir().join(format!("solidcraft-ui-cloud-shown-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("t.ply");
        let ply = "ply\nformat ascii 1.0\ncomment role: -1 none, 0 wall, 30 roof, 31 door\nelement vertex 2\nproperty float x\nproperty float y\n\
                   property float z\nproperty int role\nend_header\n0 0 0 30\n0.1 0 0 31\n";
        std::fs::write(&path, ply).unwrap();
        let id = h.app.run("pointcloud.insert", serde_json::json!({"path": path.to_string_lossy()})).unwrap()["cloud"].as_u64().unwrap();
        let filters = serde_json::json!([{"property": "x", "range": [0, 0.1]}, {"property": "role", "values": [0, 30, 31]}]);
        h.app.run("pointcloud.edit", serde_json::json!({"cloud": id, "filters": filters})).unwrap();
        let drawn = gpu_clouds(&h.app, &h.ctx)[0].style.filters;
        let labels = CloudFilter::Values { offset: -1, mask: 1 << 1 | 1 << 31 };
        assert_eq!(drawn, [CloudFilter::Range([0.0, 0.1]), labels, CloudFilter::Off, CloudFilter::Off]);
        // Both points lie within the limits as drawn; 31 is one past the values the view can show.
        let c = &h.app.session.doc.point_clouds[0];
        let shown = c.view_filter();
        assert_eq!([0, 1].map(|i| shown.keeps(i, c.world_point(i).unwrap())), [true, false]);
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn an_automatic_range_is_what_is_kept_and_follows_a_playing_filter() {
        let mut h = crate::scenario::Harness::new();
        let dir = std::env::temp_dir().join(format!("solidcraft-ui-cloud-play-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("t.ply");
        // One segment, x and t both running 0 to 10 along it.
        let ply = "ply\nformat ascii 1.0\nelement vertex 2\nproperty float x\nproperty float y\nproperty float z\nproperty float t\n\
                   element edge 1\nproperty int vertex1\nproperty int vertex2\nend_header\n0 0 0 0\n10 0 0 10\n0 1\n";
        std::fs::write(&path, ply).unwrap();
        let id = h.app.run("pointcloud.insert", serde_json::json!({"path": path.to_string_lossy()})).unwrap()["cloud"].as_u64().unwrap();
        // Filtered by x, not by t: the range is what is kept of t, 2 to 4, once worked out.
        h.app.run("pointcloud.edit", serde_json::json!({"cloud": id, "color_by": "t", "filters": [{"property": "x", "range": [2, 4]}]})).unwrap();
        let range = |h: &crate::scenario::Harness, playing: Option<[f64; 2]>| style(&h.ctx, &h.app.session.doc.point_clouds[0], |_| playing).range;
        let settle = |h: &crate::scenario::Harness, playing: Option<[f64; 2]>, want: [f32; 2]| {
            (0..500).any(|_| {
                let ok = range(h, playing) == want;
                if !ok {
                    std::thread::sleep(std::time::Duration::from_millis(5));
                }
                ok
            })
        };
        assert!(settle(&h, None, [2.0, 4.0]), "{:?}", range(&h, None));
        // Played on to 8, the filter is drawn there, and the range follows it.
        assert!(settle(&h, Some([2.0, 8.0]), [2.0, 8.0]), "{:?}", range(&h, Some([2.0, 8.0])));
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn the_deviation_legend_stays_clear_of_the_browser_and_says_when_it_is_outdated() {
        let mut h = crate::scenario::Harness::new();
        h.app.home.open = false;
        let path = std::env::temp_dir().join(format!("solidcraft-ui-cloud-legend-{}.xyz", std::process::id()));
        std::fs::write(&path, "5 5 10.05\n10 10 10.3\n").unwrap();
        h.app.run("solid.box", serde_json::json!({"length": 20, "width": 20, "height": 10, "corner": [0, 0, 0], "body_name": "Box"})).unwrap();
        h.app.run("pointcloud.insert", serde_json::json!({"path": path.to_string_lossy()})).unwrap();
        std::fs::remove_file(&path).unwrap();
        let id = h.app.session.doc.point_clouds[0].id;
        h.app.run("pointcloud.color_deviation", serde_json::json!({"cloud": id, "body": "Box", "mode": "rainbow"})).unwrap();
        h.settle();
        let view = h.app.viewport.rect.unwrap();
        let browser: Vec<egui::Rect> = h
            .app
            .universal_panel_frame()
            .expect("the panels are laid out")
            .layout
            .sections
            .iter()
            .filter(|s| s.zone == solidcraft_engine::panels::Zone::Left)
            .map(|s| crate::panel_runtime::egui_rect(s.outer))
            .collect();
        assert!(!browser.is_empty(), "the Browser is open at the left");
        let painter = h.ctx.layer_painter(egui::LayerId::background());
        // The whole view, as the viewport passes it: the panels cover its left.
        let whole = browser.iter().fold(view, |all, b| all.union(*b));
        let drawn = legend(&h.app, &painter, whole);
        assert_eq!(drawn.len(), 1);
        for b in &browser {
            assert!(!drawn[0].intersects(*b), "{:?} is under {b:?}", drawn[0]);
        }
        let style = legends(&h.app).remove(0);
        assert!(!outdated(&h.app, &h.ctx, &style));
        // Another cloud edit builds nothing new, a change to the body does.
        h.app.run("pointcloud.edit", serde_json::json!({"cloud": id, "name": "renamed"})).unwrap();
        assert!(!outdated(&h.app, &h.ctx, &style));
        h.app.run("solid.box", serde_json::json!({"length": 5, "width": 5, "height": 5, "corner": [2, 2, 8], "operation": "join"})).unwrap();
        assert!(outdated(&h.app, &h.ctx, &style));
        assert_eq!(legend(&h.app, &painter, whole).len(), 1, "still drawn, with its note");
        // At the right, below the navigator while it is shown, and higher without it.
        let axis = crate::viewport::axis_rect(&h.app, whole);
        assert!(drawn[0].right() > whole.center().x && (axis == egui::Rect::NOTHING || !drawn[0].intersects(axis)), "{drawn:?} {axis:?}");
    }

    #[test]
    fn the_legend_column_keeps_clear_of_the_navigator_right_panels_and_short_windows() {
        let free = egui::Rect::from_min_max(egui::pos2(0.0, 100.0), egui::pos2(1000.0, 900.0));
        // Nothing in the way: the whole height, at the right edge.
        let plain = column(free, &[], &[]);
        assert_eq!((plain.right(), plain.top()), (992.0, 108.0));
        // The navigator at the top right, and hidden (NOTHING).
        let cube = egui::Rect::from_min_max(egui::pos2(880.0, 100.0), egui::pos2(1000.0, 220.0));
        assert_eq!(column(free, &[], &[cube]).top(), 228.0);
        assert_eq!(column(free, &[], &[egui::Rect::NOTHING]), plain);
        // A panel docked at the right, with the navigator left of it.
        let panel = egui::Rect::from_min_max(egui::pos2(700.0, 100.0), egui::pos2(1000.0, 900.0));
        assert_eq!(column(free, &[panel], &[]).right(), 692.0);
        // A navigator at the bottom right ends the column above it.
        let low = cube.translate(egui::vec2(0.0, 680.0));
        assert_eq!(column(free, &[], &[low]).bottom(), 772.0);
        // Values that would overlap are left out, the ends first kept.
        let values = fitting(vec![(0.0, "a".into()), (40.0, "b".into()), (8.0, "c".into()), (20.0, "d".into())]);
        assert_eq!(values.iter().map(|v| v.1.as_str()).collect::<Vec<_>>(), ["a", "b", "d"]);
    }
}
