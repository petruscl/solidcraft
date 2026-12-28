//! Point clouds (#5151): scanned points (PLY, PCD, E57, XYZ, PTS or ASC files) kept in the design
//! as a reference to model from. They are drawn as points and never become bodies.

use serde_json::Value;
use solidcraft_doc::Mat;
use solidcraft_doc::ids::ObjectId;
use solidcraft_doc::point_cloud::{
    ColorBy, Colors, Column, Complex, Filter, Floats, Keep, MAX_COORD, MAX_FILTERS, MAX_NAMES, MAX_POINTS, NORMAL_NAMES, On, POINT_SIZE, PointCloud,
    Points, UNITS, Up, unit_scale,
};

use super::CommandSpec;

#[path = "point_cloud_components.rs"]
mod cloud_components;
#[path = "point_cloud_denoise.rs"]
mod cloud_denoise;
#[path = "point_cloud_feature.rs"]
mod cloud_feature;
#[path = "point_cloud_normals.rs"]
mod cloud_normals;
#[path = "point_cloud_export.rs"]
mod export_points;
#[path = "point_cloud_merge.rs"]
mod merge_points;
#[path = "point_cloud_reorder.rs"]
mod reorder_clouds;
#[path = "point_cloud_restore.rs"]
mod restore_points;
#[path = "point_cloud_select.rs"]
mod select_points;
#[path = "point_cloud_trim.rs"]
mod trim_points;
use crate::params::{bad, bool_, str_};
use crate::schema::point_cloud::{
    PointCloudApplySelectionParams, PointCloudApplySelectionResult, PointCloudComponentsParams, PointCloudComponentsResult, PointCloudDeleteParams,
    PointCloudDeleteResult, PointCloudDenoiseParams, PointCloudDenoiseResult, PointCloudEditParams, PointCloudEditResult, PointCloudExportParams,
    PointCloudExportResult, PointCloudFilter, PointCloudFilterKeeps, PointCloudFitFeatureParams, PointCloudFitFeatureResult, PointCloudInfo,
    PointCloudInsertParams, PointCloudInsertResult, PointCloudListParams, PointCloudListResult, PointCloudMergeParams, PointCloudMergeResult,
    PointCloudNormalsParams, PointCloudNormalsResult, PointCloudProperty, PointCloudReloadParams, PointCloudReloadResult, PointCloudReorderParams,
    PointCloudReorderResult, PointCloudRestoreParams, PointCloudRestoreResult, PointCloudSampleParams, PointCloudSampleResult,
    PointCloudSelectParams, PointCloudSelectResult, PointCloudTrimParams, PointCloudTrimResult,
};
use crate::schema::{TypedContract, output_schema_for};
use crate::{EngineError, Result, Session};
pub use select_points::{CloudSelected, CloudSelection, ScreenGrid};

const INSERT_CONTRACT: TypedContract<PointCloudInsertParams> = TypedContract::new();
const EDIT_CONTRACT: TypedContract<PointCloudEditParams> = TypedContract::new();
const RELOAD_CONTRACT: TypedContract<PointCloudReloadParams> = TypedContract::new();
const DELETE_CONTRACT: TypedContract<PointCloudDeleteParams> = TypedContract::new();
const LIST_CONTRACT: TypedContract<PointCloudListParams> = TypedContract::new();
const SAMPLE_CONTRACT: TypedContract<PointCloudSampleParams> = TypedContract::new();

const TRIM_CONTRACT: TypedContract<PointCloudTrimParams> = TypedContract::new();
const DENOISE_CONTRACT: TypedContract<PointCloudDenoiseParams> = TypedContract::new();
const FIT_CONTRACT: TypedContract<PointCloudFitFeatureParams> = TypedContract::new();
const COMPONENTS_CONTRACT: TypedContract<PointCloudComponentsParams> = TypedContract::new();

const MERGE_CONTRACT: TypedContract<PointCloudMergeParams> = TypedContract::new();
const REORDER_CONTRACT: TypedContract<PointCloudReorderParams> = TypedContract::new();
const NORMALS_CONTRACT: TypedContract<PointCloudNormalsParams> = TypedContract::new();
const EXPORT_CONTRACT: TypedContract<PointCloudExportParams> = TypedContract::new();
const RESTORE_CONTRACT: TypedContract<PointCloudRestoreParams> = TypedContract::new();
const SELECT_CONTRACT: TypedContract<PointCloudSelectParams> = TypedContract::new();
const APPLY_CONTRACT: TypedContract<PointCloudApplySelectionParams> = TypedContract::new();

/// The most corners of a `pointcloud.trim` outline.
const MAX_OUTLINE: usize = 2000;

/// The most points one `pointcloud.sample` returns: its reply fits a plugin's 1 MiB JSON limit.
const MAX_SAMPLE: usize = 10_000;
/// The most places of a brush path, and values of a property selection.
const MAX_PATH: usize = 4_000;

pub static COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("pointcloud.insert", "Insert Point Cloud", crate::checked!("pointcloud.insert", insert)).begins_edit()
        .at("SOLID", "INSERT")
        .icon("import")
        .contract(&INSERT_CONTRACT)
        .output(output_schema_for::<PointCloudInsertResult>)
        .params("path: .ply, .pcd, .e57, .xyz, .pts or .asc file (its points join the design as a point cloud: drawn as points, never a body; a PLY's red, green and blue, a PCD's packed rgb or an E57's colours are its colours, the other properties of a PLY or PCD and an E57's intensity can colour and filter it; every scan of an E57 file is read, each moved by its pose; a PLY's edge and face elements become segments and triangles, a segment with width and height properties drawn as a bead) → cloud, name, points, segments, triangles, source_points, bounds, warnings; name?; units?: mm|cm|m|in|ft (the file's length unit, default mm, m for an E57 file); up?: z|y (the file's up axis, default z; y turns the points a quarter turn about X so a scan written with Y up stands on the design's Z); max_points?: most points kept (default 5000000, at most 20000000; a larger file is thinned evenly); center?: bool (move the cloud so the middle of its base sits at the origin); point_size?: pixels (0.5…16, default 2); color_by?: file|single|height or a property's name (the file's colours, the default; one colour; a ramp by height, blue low to red high; or by any property of the file, a ramp over its values or a palette for whole numbers); color?: [r, g, b] 0…1 (the single colour; given alone it sets color_by single, null sets color_by file); color_range?: [low, high] the ramp runs between (design Z in mm by height), or null for the automatic range (by height all but the lowest and highest 2 % of the points; by a property the values it takes over what the filters keep); height_range?: the same as color_range; filters?: [{property, range: [low, high]} or {property, values: [whole numbers]} for a property with named values], or null (only what every filter keeps is shown)"),
    CommandSpec::new("pointcloud.edit", "Edit Point Cloud", crate::checked!("pointcloud.edit", edit))
        .icon("edit")
        .contract(&EDIT_CONTRACT)
        .output(output_schema_for::<PointCloudEditResult>)
        .params("cloud: id or name; name?; visible?; point_size?: pixels (0.5…16); color_by?: file|single|height or a property's name (the file's colours, the default; one colour; a ramp by height, blue low to red high; or by any property of the file, a ramp over its values or a palette for whole numbers); color?: [r, g, b] 0…1 (the single colour; given alone it sets color_by single, null sets color_by file); color_range?: [low, high] the ramp runs between (design Z in mm by height), or null for the automatic range (by height all but the lowest and highest 2 % of the points; by a property the values it takes over what the filters keep); height_range?: the same as color_range; units?: mm|cm|m|in|ft (the file's length unit: the points are scaled from the unit they came in as); up?: z|y (the file's up axis: the points are turned from the one they came in with, in the cloud's own frame, so its placement is kept); matrix?: [12 or 16 numbers] (where the cloud sits: a rigid row-major 3x4 or 4x4 matrix, as occurrence.move takes it); tolerance?; filters?: [{property, range: [low, high]} or {property, values: [whole numbers]} for a property with named values], or null (only what every filter keeps is shown) → cloud"),
    CommandSpec::new("pointcloud.restore", "Restore Cloud Placements", crate::checked!("pointcloud.restore", restore_points::restore))
        .icon("undo")
        .contract(&RESTORE_CONTRACT)
        .output(output_schema_for::<PointCloudRestoreResult>)
        .params("checkpoint: id from the session's checkpoints (every point cloud that moved since then goes back where it was, with the colours by deviation the move removed; everything else stays; one undo step) → restored: cloud names"),
    CommandSpec::new("pointcloud.reload", "Reload Point Cloud", crate::checked!("pointcloud.reload", reload))
        .icon("import")
        .contract(&RELOAD_CONTRACT)
        .output(output_schema_for::<PointCloudReloadResult>)
        .params("cloud: id or name (its file is read again from where it was inserted; name, placement, units, up axis, colouring and the filters on properties it still has are kept; read under the limit it was inserted with, so a file that grew is thinned only past that limit) → cloud, points, segments, triangles, warnings"),
    CommandSpec::new("pointcloud.delete", "Delete Point Cloud", crate::checked!("pointcloud.delete", delete))
        .icon("delete")
        .contract(&DELETE_CONTRACT)
        .output(output_schema_for::<PointCloudDeleteResult>)
        .params("cloud: id or name → deleted"),
    CommandSpec::new("pointcloud.trim", "Erase Cloud Points", crate::checked!("pointcloud.trim", trim))
        .icon("delete")
        .contract(&TRIM_CONTRACT)
        .output(output_schema_for::<PointCloudTrimResult>)
        .params("cloud: id or name; view: [16 numbers] (row-major 4x4 view-projection, design mm to normalized device coordinates); polygon: [[x,y], …] 3…2000 corners in those coordinates; keep?: bool (keep what is inside instead of erasing it); into?: name (the points inside move to a new cloud of that name; not with keep) → cloud, removed, points, new_cloud?"),
    CommandSpec::new("pointcloud.export", "Export Point Clouds", crate::checked!("pointcloud.export", export_points::export))
        .icon("export")
        .noundo()
        .contract(&EXPORT_CONTRACT)
        .output(output_schema_for::<PointCloudExportResult>)
        .params("path: the file to write, its extension picking the format: .ply, .e57, .pcd, .xyz, .pts or .asc; clouds?: [id or name, …] (default: every visible cloud); separate?: bool (one file per cloud, named path-cloud.ext; default false); units?: mm|cm|m|in|ft (default mm; an E57 file is always in m); overwrite?: bool (replace files that are already there; default false) → files: [{path, clouds, points}], units, not_stored: the shown points, where they sit in the design, with normals, colors and intensity where the format holds them; not_stored says what it does not hold, warnings what was wrong with a cloud's normals; text?: bool (a .ply file written as text, format ascii; default false: binary)"),
    CommandSpec::new("pointcloud.merge", "Merge Point Clouds", crate::checked!("pointcloud.merge", merge))
        .icon("copy")
        .contract(&MERGE_CONTRACT)
        .output(output_schema_for::<PointCloudMergeResult>)
        .params("clouds: [id or name, …] two or more; name?, keep_originals? (default true) → cloud, points, discarded, originals_kept: a new cloud of their shown points where they sit in the design, with the colors and point properties all of them have (normals turned by each placement and unit length, deviation colorings left out); `discarded` lists what was lost, `warnings` what was wrong with a source's normals; the originals are hidden, or removed with keep_originals false"),
    CommandSpec::new("pointcloud.reorder", "Reorder Point Clouds", crate::checked!("pointcloud.reorder", reorder_clouds::reorder))
        .icon("list")
        .contract(&REORDER_CONTRACT)
        .output(output_schema_for::<PointCloudReorderResult>)
        .params("clouds: [id or name, …] one or more, keeping the order they have among themselves; before?: id or name of the cloud they go before (default: the end) → order: every cloud's id as now listed, changed; only the order changes; one undo step"),
    CommandSpec::new("pointcloud.normals", "Compute Normals", crate::checked!("pointcloud.normals", cloud_normals::normals))
        .icon("edit")
        .contract(&NORMALS_CONTRACT)
        .output(output_schema_for::<PointCloudNormalsResult>)
        .params("clouds: [id or name, …]; radius?: mm (the neighborhood fitted, default each point's 16 nearest); recompute?: bool (compute anew where there are normals; default false: they are kept, and corrected if they had not been turned with the up axis); orient?: bool (turn neighbors to the same side, each unconnected group outward or up; default true); flip?: bool (point them the other way) → clouds: [{cloud, name, action: computed|kept|corrected|flipped|unconfirmed, points, radius (mm, typical: the median over the points; less than the given one where the 48-neighbor limit shortens it), computed (share of points with a normal), oriented (share whose side was told, outward or up; the side of the others is arbitrary, flip turns all), groups, without_normal}], warnings; one undo step"),
    CommandSpec::new("pointcloud.select", "Select Cloud Points", crate::checked!("pointcloud.select", select))
        .icon("select")
        .noundo()
        .doc_only()
        .contract(&SELECT_CONTRACT)
        .output(output_schema_for::<PointCloudSelectResult>)
        .params("what to pick, one of: view: [16 numbers] with polygon: [[x,y], …] 3…2000 corners (as pointcloud.trim takes them); view with path: [[x,y], …] 1…4000 places of a brush stroke in the same coordinates, radius: pixels and size: [width, height] of the view in pixels; box: [[x,y,z], [x,y,z]] in the design (mm); property with range: [low, high] or values: [whole numbers] (the points whose property has them); shown: true (the points the filters of the clouds that have some keep, so a filter becomes a selection); op: invert (the takeable points not selected, instead of an area); clear: true; with none, the selection is only reported. clouds?: [id or name] (default: every shown cloud); op?: replace|add|subtract|invert (default replace); visible_only?: bool (only the points of the front surface, nothing behind it, seen with `view`, else as the window shows them) → selected, clouds: [{cloud, selected}]. Only points the filters keep are ever selected. The selection is highlighted in the view, is not saved and takes no undo step"),
    CommandSpec::new("pointcloud.apply_selection", "Apply Point Selection", crate::checked!("pointcloud.apply_selection", apply_selection))
        .icon("delete")
        .contract(&APPLY_CONTRACT)
        .output(output_schema_for::<PointCloudApplySelectionResult>)
        .params("action: erase|keep|split (erase the selected points, erase all the others of the clouds that have some selected, or move them to a new cloud of each; points a filter hides are never erased, and a hidden cloud is not touched; refused with nothing changed when a cloud would be left empty) → points (how many were acted on), erased, new_clouds: [ids], hidden_kept (filtered points that stayed: with erase the selected ones, with keep the unselected ones), hidden_moved (selected points a filter hides that split moved along), hidden_clouds: [names] (hidden clouds with a selection, left as they are); one undo step"),
    CommandSpec::new("pointcloud.denoise", "Remove Cloud Noise", crate::checked!("pointcloud.denoise", denoise))
        .icon("delete")
        .contract(&DENOISE_CONTRACT)
        .output(output_schema_for::<PointCloudDenoiseResult>)
        .params("cloud: id or name; method?: neighbors|plane (default neighbors). neighbors: neighbors?: 4…64 (default 16); sigma?: 0.5…10 (default 2): the points whose mean distance to their nearest neighbors is over the cloud's mean by more than sigma standard deviations. plane: radius?: mm, max_error?: mm (default: from the measured noise): the points farther than max_error from the surface (plane or curve) their neighbors within radius make, sparing edges and corners; where no surface explains the neighbors the point is left alone. With both methods the points a filter hides stay, and still serve as neighbors. preview?: bool (erase nothing: select what would be erased, in place of this cloud's selection; only points the filters keep); visible_only?: bool and view?: [16 numbers] (with preview: only the front surface) → cloud, removed, points, selected (with preview), spared, unjudged, hidden_kept (points a filter hides), noise, radius, max_error (mm, plane only); one undo step"),
    CommandSpec::new("pointcloud.fit_feature", "Fit Feature to Points", crate::checked!("pointcloud.fit_feature", cloud_feature::fit_feature))
        .icon("plane_three_points")
        .contract(&FIT_CONTRACT)
        .output(output_schema_for::<PointCloudFitFeatureResult>)
        .params("kind: plane|circle|cylinder; the points are the selected ones of the shown clouds, or with box: [[x,y,z], [x,y,z]] (mm) the shown points in it; clouds?: [id or name]; outliers?: {sigma: 1…10} | {ratio: 0…0.5} | {distance: mm} | {none: true} (default sigma 3); axis?: {direction: [x,y,z], fixed?: bool} (cylinder axis, plane or circle normal; a guess unless fixed); circle only: plane?: XY|XZ|YZ|construction plane|{normal, origin?} (default estimated), sampling?: wall|edge (edge: the points are the face around a hole or the end of a pin), offset?: mm and thickness?: mm (a slab about the plane); side?: auto|hole|pin; color?: bool (color the points by their distance to the shape); create?: true|plane|sketch|point|axis (a construction plane; a sketch circle or a center point; a construction axis) → kind, points, points_used, points_discarded, rms_mm, max_error_mm, residual_p1_mm, residual_p99_mm, residual_min_mm, residual_max_mm, min_point, max_point, plane|circle|cylinder (parameters), covered_angle_deg, radius_std_error_mm, center_std_error_mm, radius_noise_factor, side, point_spacing_mm, unstable, warnings, colored, created. Without create and color nothing changes; with them, one undo step. A shape the points do not determine is refused. The errors are of the fit, not a measurement uncertainty"),
    CommandSpec::new("pointcloud.components", "Find Cloud Pieces", crate::checked!("pointcloud.components", cloud_components::components))
        .icon("select")
        .noundo()
        .doc_only()
        .contract(&COMPONENTS_CONTRACT)
        .output(output_schema_for::<PointCloudComponentsResult>)
        .params("clouds?: [id or name] (default: every shown cloud); gap?: mm (points within it of one another are one piece; default three point spacings); at most one of seed: {cloud, point_index} or [x,y,z] (select the piece of that point), except_largest: bool (select all but the largest piece of each cloud), smaller_than: number (select the pieces of fewer points), seeds: [{cloud, point_index, op?} or {at: [x,y,z], op?}] (several pieces one after another from one grouping; op default add; a seed that is not a shown point is passed over); op?: replace|add|subtract (default replace, for seed); visible_only?: bool and view?: [16 numbers] (select only the front surface) → gap, suggested_gap, total (pieces), pieces: [{cloud, points, bounds}] (the 200 largest), selected. Only points the filters keep are in pieces. Nothing is deleted; the selection takes no undo step"),
    CommandSpec::new("pointcloud.sample", "Sample Point Cloud", crate::checked!("pointcloud.sample", sample))
        .icon("list")
        .noundo()
        .doc_only()
        .contract(&SAMPLE_CONTRACT)
        .output(output_schema_for::<PointCloudSampleResult>)
        .params("cloud: id or name; max?: most points returned (1…10000, default 5000) → cloud, kept (points the filters keep), points: [[x,y,z]] in the design (mm), spread evenly over the kept points"),
    CommandSpec::new("pointcloud.list", "Point Clouds", crate::checked!("pointcloud.list", list))
        .icon("list")
        .noundo()
        .doc_only()
        .contract(&LIST_CONTRACT)
        .output(output_schema_for::<PointCloudListResult>)
        .params("→ clouds: [{cloud, name, file, source (the file's path, read again by pointcloud.reload), points, segments, triangles, source_points, units, up, visible, point_size, color_by (file, single, height or a property's name), color, colored, properties: [{name, integer, span, names}], filters, color_range (the ramp's now, exact over what the filters keep), height_range (the ramp's own range or the automatic one by height), height_auto, bounds: [[x,y,z], [x,y,z]] in the design, matrix}]"),
];

fn units_of(p: &Value, cmd: &str) -> Result<Option<(&'static str, f64)>> {
    match p.get("units") {
        None | Some(Value::Null) => Ok(None),
        Some(Value::String(u)) => UNITS
            .iter()
            .find(|(name, _)| name.eq_ignore_ascii_case(u))
            .map(|(name, k)| Some((*name, *k)))
            .ok_or_else(|| bad(cmd, format!("`units` must be one of mm, cm, m, in, ft (not `{u}`)"))),
        Some(_) => Err(bad(cmd, "`units` must be one of mm, cm, m, in, ft")),
    }
}

/// `up`: absent (`None`), or the file's up axis, `z` or `y`.
fn up_of(p: &Value, cmd: &str) -> Result<Option<Up>> {
    match p.get("up") {
        None | Some(Value::Null) => Ok(None),
        Some(v) => v.as_str().and_then(Up::parse).map(Some).ok_or_else(|| bad(cmd, "`up` must be z or y")),
    }
}

fn point_size(p: &Value, cmd: &str) -> Result<Option<f64>> {
    match p.get("point_size") {
        None | Some(Value::Null) => Ok(None),
        Some(v) => v
            .as_f64()
            .filter(|s| s.is_finite() && POINT_SIZE.contains(s))
            .map(Some)
            .ok_or_else(|| bad(cmd, format!("`point_size` must be a number of pixels from {} to {}", POINT_SIZE.start(), POINT_SIZE.end()))),
    }
}

/// `color`: absent (`None`), null for the file's colours (`Some(None)`), or [r, g, b] 0…1.
fn color(p: &Value, cmd: &str) -> Result<Option<Option<[f32; 3]>>> {
    match p.get("color") {
        None => Ok(None),
        Some(Value::Null) => Ok(Some(None)),
        Some(Value::Array(a)) if a.len() == 3 => {
            let c: Option<Vec<f32>> = a.iter().map(|v| v.as_f64().filter(|x| (0.0..=1.0).contains(x)).map(|x| x as f32)).collect();
            match c.as_deref() {
                Some(&[r, g, b]) => Ok(Some(Some([r, g, b]))),
                _ => Err(bad(cmd, "`color` must be [r, g, b] with each from 0 to 1")),
            }
        }
        Some(_) => Err(bad(cmd, "`color` must be [r, g, b] with each from 0 to 1, or null")),
    }
}

/// `color_by`: absent (`None`), file, single or height, or the name of a property.
fn color_by(p: &Value, cmd: &str) -> Result<Option<(ColorBy, Option<String>)>> {
    match p.get("color_by") {
        None | Some(Value::Null) => Ok(None),
        Some(Value::String(v)) => Ok(Some(match ColorBy::parse(v) {
            Some(b) if b != ColorBy::Property => (b, None),
            _ => (ColorBy::Property, Some(v.clone())),
        })),
        Some(_) => Err(bad(cmd, "`color_by` must be file, single, height or a property's name")),
    }
}

/// `filters`: absent (`None`), null for none, or [{property, range: [low, high]} or
/// {property, values: [whole numbers]}].
pub(crate) fn filters(p: &Value, cmd: &str) -> Result<Option<Vec<Filter>>> {
    let refuse = || {
        bad(
            cmd,
            format!(
                "`filters` must be at most {MAX_FILTERS} {{property, range: [low, high]}} (lowest first, each end within 1e9) or {{property, values: [whole numbers]}}, or null"
            ),
        )
    };
    match p.get("filters") {
        None => Ok(None),
        Some(Value::Null) => Ok(Some(Vec::new())),
        Some(Value::Array(a)) if a.len() <= MAX_FILTERS => a
            .iter()
            .map(|f| {
                let property = f.get("property").and_then(Value::as_str).ok_or_else(refuse)?.to_string();
                if let Some(values) = f.get("values") {
                    let values = values.as_array().ok_or_else(refuse)?;
                    let whole = |v: &Value| v.as_i64().and_then(|n| i32::try_from(n).ok());
                    let values = values.iter().map(whole).collect::<Option<Vec<i32>>>().filter(|v| v.len() <= MAX_NAMES).ok_or_else(refuse)?;
                    return Ok(Filter { property, keep: Keep::Values { values } });
                }
                match f.get("range").and_then(Value::as_array).map(|r| r.iter().map(Value::as_f64).collect::<Option<Vec<f64>>>()) {
                    Some(Some(r)) if matches!(r.as_slice(), &[lo, hi] if lo.is_finite() && hi.is_finite() && lo <= hi && lo.abs() <= MAX_COORD && hi.abs() <= MAX_COORD) => {
                        Ok(Filter { property, keep: Keep::Range { range: [r[0], r[1]] } })
                    }
                    _ => Err(refuse()),
                }
            })
            .collect::<Result<Vec<Filter>>>()
            .map(Some),
        Some(_) => Err(refuse()),
    }
}

/// A cloud colours and filters only by properties it has.
fn check_properties(c: &PointCloud, cmd: &str) -> Result<()> {
    let names: Vec<&str> = c.property_names().collect();
    for n in c.color_property.iter().filter(|_| c.color_by == ColorBy::Property).chain(c.filters.iter().map(|f| &f.property)) {
        if !names.contains(&n.as_str()) {
            return Err(bad(cmd, format!("the point cloud has no property `{n}` (it has {})", names.join(", "))));
        }
    }
    if let Some(f) = c.filters.iter().find(|f| picks_from_no_names(&c.complex, f)) {
        return Err(bad(cmd, format!("`{}` has no named values: filter it with a range", f.property)));
    }
    Ok(())
}

/// A set of values filters a label: a property with named whole numbers. Is this one a set of
/// values on a property with no names?
fn picks_from_no_names(complex: &Complex, f: &Filter) -> bool {
    matches!(f.keep, Keep::Values { .. }) && complex.names(&f.property).is_none()
}

/// `height_range`: absent (`None`), null for the automatic one (`Some(None)`), or [low, high].
fn height_range(p: &Value, cmd: &str) -> Result<Option<Option<[f64; 2]>>> {
    let refuse = || bad(cmd, "`height_range` (or `color_range`) must be [low, high], lowest first, or null");
    match p.get("color_range").or_else(|| p.get("height_range")) {
        None => Ok(None),
        Some(Value::Null) => Ok(Some(None)),
        Some(Value::Array(a)) => match a.iter().map(Value::as_f64).collect::<Option<Vec<f64>>>().as_deref() {
            Some(&[lo, hi]) if lo.is_finite() && hi.is_finite() && lo < hi && lo.abs() <= MAX_COORD && hi.abs() <= MAX_COORD => {
                Ok(Some(Some([lo, hi])))
            }
            _ => Err(refuse()),
        },
        Some(_) => Err(refuse()),
    }
}

/// Apply `color_by`, `color` and `height_range`: a colour given alone means one colour, and
/// `color: null` the file's.
fn set_colors(c: &mut PointCloud, by: Option<(ColorBy, Option<String>)>, color: Option<Option<[f32; 3]>>, range: Option<Option<[f64; 2]>>) {
    if let Some(k) = color {
        c.color = k.or(c.color);
        c.color_by = if k.is_some() { ColorBy::Single } else { ColorBy::File };
    }
    if let Some((b, property)) = by {
        if property != c.color_property && range.is_none() {
            // Another property's values have another range.
            c.height_range = None;
        }
        c.color_by = b;
        c.color_property = property.or(c.color_property.take().filter(|_| b == ColorBy::Property));
    }
    if let Some(r) = range {
        c.height_range = r;
    }
}

/// The cloud's placement as `matrix` takes it: 12 numbers, row by row.
fn matrix_rows(m: &Mat) -> Vec<f64> {
    (0..3).flat_map(|row| (0..4).map(move |col| m[col][row])).collect()
}

fn bounds(c: &PointCloud) -> Option<[[f64; 3]; 2]> {
    let corners = c.world_corners()?;
    // The box around the corners in the design.
    let mut a = [f64::INFINITY; 3];
    let mut b = [f64::NEG_INFINITY; 3];
    for w in corners {
        for (k, v) in [w.x, w.y, w.z].into_iter().enumerate() {
            a[k] = a[k].min(v);
            b[k] = b[k].max(v);
        }
    }
    Some([a, b])
}

/// The cloud at `i`, when its points can be taken out one by one.
fn loose(s: &Session, i: usize, cmd: &str) -> Result<PointCloud> {
    let c = s.doc.point_clouds.get(i).ok_or_else(|| bad(cmd, "point cloud"))?;
    if !c.complex.segments.is_empty() || !c.complex.triangles.is_empty() {
        return Err(bad(cmd, "a cloud with segments or triangles keeps all its points"));
    }
    Ok(c.clone())
}

/// Writes the cloud at `i` back with only the points `keep` marks.
fn keep_points(s: &mut Session, i: usize, mut c: PointCloud, keep: &[bool], cmd: &str) -> Result<Value> {
    let removed = keep.iter().filter(|k| !**k).count();
    if removed == c.len() {
        return Err(bad(cmd, "that would erase every point; delete the cloud instead"));
    }
    let id = c.id;
    if removed > 0 {
        trim_points::retain(&mut c, keep);
        c.check()?;
        let slot = s.doc_mut().point_clouds.get_mut(i).ok_or_else(|| bad(cmd, "point cloud"))?;
        *slot = c.clone();
    }
    let result = PointCloudTrimResult { cloud: id, removed, points: c.len(), new_cloud: None, param_warnings: Vec::new() };
    serde_json::to_value(result).map_err(|e| EngineError::Other(e.to_string()))
}

fn trim(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "pointcloud.trim";
    let i = find(s, p, cmd)?;
    let view: [f64; 16] = p
        .get("view")
        .and_then(|v| serde_json::from_value::<Vec<f64>>(v.clone()).ok())
        .and_then(|v| v.try_into().ok())
        .filter(|v: &[f64; 16]| v.iter().all(|x| x.is_finite()))
        .ok_or_else(|| bad(cmd, "`view` must be 16 finite numbers"))?;
    let outline: Vec<[f64; 2]> = p
        .get("polygon")
        .and_then(|v| serde_json::from_value::<Vec<[f64; 2]>>(v.clone()).ok())
        .filter(|o| (3..=MAX_OUTLINE).contains(&o.len()) && o.iter().flatten().all(|x| x.is_finite()))
        .ok_or_else(|| bad(cmd, format!("`polygon` must be 3 to {MAX_OUTLINE} corners [x, y]")))?;
    let keep_inside = bool_(p, "keep").unwrap_or(false);
    let c = loose(s, i, cmd)?;
    let filter = c.view_filter();
    // Only the points shown can be taken: a filtered-out one was not there to be drawn around.
    let keep: Vec<bool> = (0..c.len())
        .map(|k| {
            c.world_point(k).filter(|w| filter.keeps(k, *w)).is_none_or(|w| {
                let within = trim_points::project(&view, [w.x, w.y, w.z]).is_some_and(|at| trim_points::inside(&outline, at));
                within == keep_inside
            })
        })
        .collect();
    drop(filter);
    let Some(name) = str_(p, "into").map(str::trim).filter(|n| !n.is_empty()) else { return keep_points(s, i, c, &keep, cmd) };
    if keep_inside {
        return Err(bad(cmd, "`into` moves what is inside to a new cloud; leave `keep` out"));
    }
    split(s, i, c, &keep, name, cmd)
}

/// A name no cloud of the design has: `wanted`, else `wanted (2)` and on.
fn free_name(s: &Session, wanted: &str) -> String {
    let taken = |n: &str| s.doc.point_clouds.iter().any(|c| c.name == n);
    if !taken(wanted) {
        return wanted.into();
    }
    (2..=s.doc.point_clouds.len() + 2).map(|k| format!("{wanted} ({k})")).find(|n| !taken(n)).unwrap_or_else(|| wanted.into())
}

/// Moves the points `keep` leaves out into a new cloud named `name`.
fn split(s: &mut Session, i: usize, mut c: PointCloud, keep: &[bool], name: &str, cmd: &str) -> Result<Value> {
    let out: Vec<bool> = keep.iter().map(|k| !k).collect();
    let moved = out.iter().filter(|k| **k).count();
    // An outline that misses this cloud moves nothing; one around all of it would leave it empty.
    if moved == 0 {
        return keep_points(s, i, c, keep, cmd);
    }
    if moved == c.len() {
        return Err(bad(cmd, "draw around part of the cloud, not all of it"));
    }
    let mut part = c.clone();
    trim_points::retain(&mut part, &out);
    part.name = free_name(s, name);
    // Its points are part of the file: reading it again would bring the whole cloud.
    part.source = String::new();
    part.check()?;
    trim_points::retain(&mut c, keep);
    c.check()?;
    let doc = s.doc_mut();
    part.id = doc.new_object_id()?;
    let (id, new_cloud, points) = (c.id, part.id, c.len());
    *doc.point_clouds.get_mut(i).ok_or_else(|| bad(cmd, "point cloud"))? = c;
    doc.point_clouds.push(part);
    let result = PointCloudTrimResult { cloud: id, removed: moved, points, new_cloud: Some(new_cloud), param_warnings: Vec::new() };
    serde_json::to_value(result).map_err(|e| EngineError::Other(e.to_string()))
}

fn merge(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "pointcloud.merge";
    let wanted = p.get("clouds").and_then(Value::as_array).filter(|a| a.len() >= 2).ok_or_else(|| bad(cmd, "`clouds` must name two or more"))?;
    let mut from: Vec<usize> = Vec::new();
    for cloud in wanted {
        let i = find(s, &serde_json::json!({ "cloud": cloud }), cmd)?;
        if from.contains(&i) {
            return Err(bad(cmd, "a cloud is named twice"));
        }
        from.push(i);
    }
    let sources: Vec<&PointCloud> = from.iter().filter_map(|&i| s.doc.point_clouds.get(i)).collect();
    let mut warnings = Vec::new();
    let checked: Vec<std::borrow::Cow<PointCloud>> = if sources.iter().all(|c| c.complex.normal_columns().is_some()) {
        sources.iter().map(|c| cloud_normals::checked(c, "in the new cloud", &mut warnings)).collect::<Result<_>>()?
    } else {
        sources.iter().map(|c| std::borrow::Cow::Borrowed(*c)).collect()
    };
    let parts: Vec<&PointCloud> = checked.iter().map(|c| c.as_ref()).collect();
    if parts.iter().any(|c| !c.complex.segments.is_empty() || !c.complex.triangles.is_empty()) {
        return Err(bad(cmd, "a cloud with segments or triangles cannot be merged"));
    }
    let merge_points::Shared { columns, names, normals, mut discarded } = merge_points::shared(&parts);
    let colored = parts.iter().all(|c| !c.colors.is_empty());
    if !colored && parts.iter().any(|c| !c.colors.is_empty()) {
        discarded.insert(0, "colors".to_string());
    }
    let (mut points, mut colors): (Vec<f32>, Vec<u8>) = (Vec::new(), Vec::new());
    let mut values: Vec<Vec<f32>> = vec![Vec::new(); columns.len()];
    let mut turned: [Vec<f32>; 3] = Default::default();
    let mut origin = None;
    let (all_points, mut done): (usize, usize) = (parts.iter().map(|c| c.len()).sum(), 0);
    for c in &parts {
        // Every point, filtered or not: a filter only hides, and the sources may be removed.
        let own: Vec<Option<&[f32]>> = columns.iter().map(|k| c.complex.column(&k.name, On::Point).map(|c| &*c.values.0)).collect();
        for k in 0..c.len() {
            cloud_normals::step(cmd, "Merging points", done, all_points)?;
            done += 1;
            let Some(w) = c.world_point(k) else { continue };
            if points.len() / 3 >= MAX_POINTS {
                return Err(bad(cmd, format!("more than {MAX_POINTS} points")));
            }
            let at = w - *origin.get_or_insert(w);
            points.extend([at.x as f32, at.y as f32, at.z as f32]);
            if colored {
                colors.extend(c.colors.get(k).unwrap_or_default());
            }
            for (all, own) in values.iter_mut().zip(&own) {
                all.push(own.and_then(|v| v.get(k)).copied().unwrap_or(0.0));
            }
            if normals {
                // The new cloud sits at the identity, so a normal is stored as it lies in the design.
                let n = c.world_normal(k).unwrap_or(cad_values::Vec3::ZERO);
                for (all, v) in turned.iter_mut().zip([n.x, n.y, n.z]) {
                    all.push(v as f32);
                }
            }
        }
    }
    let (Some(origin), Some(first)) = (origin, parts.first()) else { return Err(bad(cmd, "the clouds have no points")) };
    if parts.iter().any(|c| !c.complex.segments.0.is_empty() || !c.complex.triangles.0.is_empty()) {
        discarded.push("segments and triangles".to_string());
    }
    let mut all: Vec<Column> = Vec::new();
    if normals {
        for (name, v) in NORMAL_NAMES[0].iter().zip(turned) {
            all.push(Column { name: (*name).to_string(), on: On::Point, integer: false, values: Floats(v.into()) });
        }
    }
    all.extend(columns.into_iter().zip(values).map(|(k, v)| Column { values: Floats(v.into()), ..k }));
    let name = free_name(s, str_(p, "name").map(str::trim).filter(|n| !n.is_empty()).unwrap_or("Merged"));
    let total = points.len() / 3;
    let mut cloud = PointCloud {
        id: ObjectId::NIL,
        name,
        file: String::new(),
        origin,
        points: Points::new(points.into()),
        colors: Colors(colors.into()),
        source_points: total as u64,
        units: first.units.clone(),
        up: Up::Z,
        transform: solidcraft_doc::IDENTITY,
        point_size: first.point_size,
        color_by: ColorBy::File,
        color: None,
        height_range: None,
        visible: true,
        complex: Complex { columns: all, names, ..Complex::default() },
        color_property: None,
        filters: Vec::new(),
        source: String::new(),
        max_points: None,
    };
    cloud.check()?;
    if solidcraft_doc::progress::cancelled() {
        return Err(EngineError::Other(format!("{cmd}: canceled, nothing was changed")));
    }
    drop(checked);
    let doc = s.doc_mut();
    cloud.id = doc.new_object_id()?;
    let originals_kept = bool_(p, "keep_originals").unwrap_or(true);
    let ids: Vec<ObjectId> = from.iter().filter_map(|&i| doc.point_clouds.get(i)).map(|c| c.id).collect();
    if originals_kept {
        for c in doc.point_clouds.iter_mut().filter(|c| ids.contains(&c.id)) {
            c.visible = false;
        }
    } else {
        doc.point_clouds.retain(|c| !ids.contains(&c.id));
    }
    solidcraft_doc::progress::item(None);
    let result = PointCloudMergeResult { cloud: cloud.id, points: total, discarded, originals_kept, warnings, param_warnings: Vec::new() };
    doc.point_clouds.push(cloud);
    serde_json::to_value(result).map_err(|e| EngineError::Other(e.to_string()))
}

/// The clouds `clouds` names, else every shown one, by their places in the design.
fn targets(s: &Session, p: &Value, cmd: &str) -> Result<Vec<usize>> {
    match p.get("clouds").filter(|v| !v.is_null()) {
        None => Ok((0..s.doc.point_clouds.len()).filter(|&i| s.doc.point_clouds.get(i).is_some_and(|c| c.visible)).collect()),
        Some(v) => {
            let wanted = v.as_array().ok_or_else(|| bad(cmd, "`clouds` must be a list"))?;
            wanted.iter().map(|cloud| find(s, &serde_json::json!({ "cloud": cloud }), cmd)).collect()
        }
    }
}

fn view_of(v: &Value, cmd: &str) -> Result<[f64; 16]> {
    serde_json::from_value::<Vec<f64>>(v.clone())
        .ok()
        .and_then(|v| v.try_into().ok())
        .filter(|v: &[f64; 16]| v.iter().all(|x| x.is_finite()))
        .ok_or_else(|| bad(cmd, "`view` must be 16 finite numbers"))
}

/// With `visible_only`, the view that says what is in front: `view`, else what the window shows.
fn front_view(s: &Session, p: &Value, cmd: &str) -> Result<Option<[f64; 16]>> {
    if !bool_(p, "visible_only").unwrap_or(false) {
        return Ok(None);
    }
    match p.get("view").filter(|v| !v.is_null()) {
        Some(v) => view_of(v, cmd).map(Some),
        None => s.cloud_view.map(Some).ok_or_else(|| bad(cmd, "`visible_only` needs `view`: no window shows the design")),
    }
}

fn select(s: &mut Session, p: &Value) -> Result<Value> {
    use select_points::{Area, Op};
    let cmd = "pointcloud.select";
    if bool_(p, "clear").unwrap_or(false) {
        s.cloud_selection.clear();
        return Ok(select_points::report(&s.cloud_selection, &s.doc.point_clouds));
    }
    let given = |key: &str| p.get(key).filter(|v| !v.is_null());
    let op = match str_(p, "op").unwrap_or("replace") {
        "replace" => Some(Op::Replace),
        "add" => Some(Op::Add),
        "subtract" => Some(Op::Subtract),
        "invert" => None,
        _ => return Err(bad(cmd, "`op` must be replace, add, subtract or invert")),
    };
    let property = given("property").map(|v| v.as_str().ok_or_else(|| bad(cmd, "`property` must be a property's name"))).transpose()?;
    let shown_only = bool_(p, "shown").unwrap_or(false);
    let areas = [given("polygon"), given("path"), given("box")].iter().filter(|v| v.is_some()).count();
    let ways = areas + usize::from(property.is_some()) + usize::from(shown_only) + usize::from(op.is_none());
    if ways == 0 {
        if given("view").is_some() {
            return Err(bad(cmd, "give `view` with `polygon` or `path`"));
        }
        return Ok(select_points::report(&s.cloud_selection, &s.doc.point_clouds));
    }
    if ways > 1 {
        return Err(bad(cmd, "give one of `polygon`, `path`, `box`, `property`, `shown` and `op: invert`"));
    }
    if property.is_none() && (given("range").is_some() || given("values").is_some()) {
        return Err(bad(cmd, "`range` and `values` need `property`"));
    }
    let targets = targets(s, p, cmd)?;
    let doc = s.doc.clone();
    let pick = |ids: &[usize]| ids.iter().filter_map(|&i| doc.point_clouds.get(i)).collect::<Vec<_>>();
    let occluders: Vec<&PointCloud> = doc.point_clouds.iter().filter(|c| c.visible).collect();
    let clouds = pick(&targets);

    if areas == 1 {
        let op = op.unwrap_or(Op::Replace);
        let area = match (given("polygon"), given("path"), given("box")) {
            (_, _, Some(corners)) => {
                if given("view").is_some() {
                    return Err(bad(cmd, "give `view` with `polygon` or `path`, or `box`"));
                }
                let [a, b] = serde_json::from_value::<[[f64; 3]; 2]>(corners.clone())
                    .ok()
                    .filter(|c| c.iter().flatten().all(|x| x.is_finite()))
                    .ok_or_else(|| bad(cmd, "`box` must be two corners [x, y, z]"))?;
                Area::Box { low: std::array::from_fn(|k| a[k].min(b[k])), high: std::array::from_fn(|k| a[k].max(b[k])) }
            }
            (polygon, path, None) => {
                let view = view_of(given("view").ok_or_else(|| bad(cmd, "give `view` with `polygon` or `path`"))?, cmd)?;
                match (polygon, path) {
                    (Some(polygon), _) => {
                        let outline = serde_json::from_value::<Vec<[f64; 2]>>(polygon.clone())
                            .ok()
                            .filter(|o| (3..=MAX_OUTLINE).contains(&o.len()) && o.iter().flatten().all(|x| x.is_finite()))
                            .ok_or_else(|| bad(cmd, format!("`polygon` must be 3 to {MAX_OUTLINE} corners [x, y]")))?;
                        Area::Outline { view, outline }
                    }
                    _ => {
                        let size = given("size")
                            .and_then(|v| serde_json::from_value::<[f32; 2]>(v.clone()).ok())
                            .filter(|s| s.iter().all(|x| (1.0..=100_000.0).contains(x)))
                            .ok_or_else(|| bad(cmd, "`path` needs `size`: the view's [width, height] in pixels"))?;
                        let radius = given("radius")
                            .and_then(Value::as_f64)
                            .filter(|r| (0.5..=500.0).contains(r))
                            .ok_or_else(|| bad(cmd, "`radius` must be from 0.5 to 500 pixels"))? as f32;
                        let path: Vec<[f32; 2]> = path
                            .and_then(|v| serde_json::from_value::<Vec<[f64; 2]>>(v.clone()).ok())
                            .filter(|o| (1..=MAX_PATH).contains(&o.len()) && o.iter().flatten().all(|x| x.is_finite() && x.abs() <= 100.0))
                            .ok_or_else(|| bad(cmd, format!("`path` must be 1 to {MAX_PATH} places [x, y]")))?
                            .into_iter()
                            .map(|[x, y]| [(x as f32 + 1.0) * 0.5 * size[0], (1.0 - y as f32) * 0.5 * size[1]])
                            .collect();
                        Area::Stroke { view, path, radius, size }
                    }
                }
            }
        };
        let front = bool_(p, "visible_only").unwrap_or(false);
        select_points::pick(&mut s.cloud_selection, &clouds, &area, op, front.then_some(&occluders[..]));
        return Ok(select_points::report(&s.cloud_selection, &doc.point_clouds));
    }

    let front = front_view(s, p, cmd)?.map(|view| select_points::front_masks(&view, &occluders));
    let Some(op) = op else {
        let whole = given("clouds").is_none();
        select_points::invert(&mut s.cloud_selection, &clouds, front.as_ref(), whole);
        return Ok(select_points::report(&s.cloud_selection, &doc.point_clouds));
    };
    let within: Vec<(&PointCloud, Vec<bool>)> = if let Some(property) = property {
        let keep = match (given("range"), given("values")) {
            (Some(range), None) => solidcraft_doc::point_cloud::Keep::Range {
                range: serde_json::from_value::<[f64; 2]>(range.clone())
                    .ok()
                    .filter(|r| r.iter().all(|x| x.is_finite()) && r[0] <= r[1])
                    .ok_or_else(|| bad(cmd, "`range` must be [low, high], lowest first"))?,
            },
            (None, Some(values)) => solidcraft_doc::point_cloud::Keep::Values {
                values: serde_json::from_value::<Vec<i32>>(values.clone())
                    .ok()
                    .filter(|v| !v.is_empty() && v.len() <= MAX_PATH)
                    .ok_or_else(|| bad(cmd, "`values` must be a list of whole numbers"))?,
            },
            _ => return Err(bad(cmd, "`property` needs one of `range` and `values`")),
        };
        let within: Vec<_> = clouds.iter().filter_map(|c| select_points::matching(c, property, &keep, front.as_ref()).map(|m| (*c, m))).collect();
        if within.is_empty() {
            return Err(bad(cmd, format!("no cloud has the property `{property}`")));
        }
        within
    } else {
        let within: Vec<_> = clouds.iter().filter(|c| !c.filters.is_empty()).map(|c| (*c, select_points::takeable(c, front.as_ref()))).collect();
        if within.is_empty() {
            return Err(bad(cmd, "no cloud has a filter: add one first in the cloud's Edit Point Cloud card, under Filter by"));
        }
        within
    };
    select_points::combine(&mut s.cloud_selection, within, op);
    Ok(select_points::report(&s.cloud_selection, &doc.point_clouds))
}

/// Which points of `c` stay when `action` acts on the `marked` ones, and how many a filter hides
/// among those it left alone (erase, keep) or took along (split).
fn staying(c: &PointCloud, marked: &[bool], action: &str) -> (Vec<bool>, usize) {
    let filter = c.view_filter();
    let mut hidden = 0;
    let keep = (0..c.len())
        .map(|k| {
            let selected = marked.get(k).copied().unwrap_or(false);
            let filtered = c.world_point(k).is_some_and(|w| !filter.keeps(k, w));
            match action {
                // What a filter hides is never erased, selected or not.
                "erase" => {
                    hidden += usize::from(selected && filtered);
                    !selected || filtered
                }
                // What a filter hides could not be picked, and hiding is not deleting.
                "keep" => {
                    hidden += usize::from(!selected && filtered);
                    selected || filtered
                }
                // What was selected goes along even where a filter hides it since.
                _ => {
                    hidden += usize::from(selected && filtered);
                    !selected
                }
            }
        })
        .collect();
    (keep, hidden)
}

fn apply_selection(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "pointcloud.apply_selection";
    let action =
        str_(p, "action").filter(|a| matches!(*a, "erase" | "keep" | "split")).ok_or_else(|| bad(cmd, "`action` must be erase, keep or split"))?;
    let picked: Vec<(ObjectId, Vec<bool>, usize, bool, String)> = s
        .doc
        .point_clouds
        .iter()
        .filter_map(|c| s.cloud_selection.of(c).map(|p| (c.id, p.marked.clone(), p.count, c.visible, c.name.clone())))
        .collect();
    if picked.is_empty() {
        return Err(bad(cmd, "select points first"));
    }
    // A hidden cloud is left as it is, its selection with it.
    let hidden_clouds: Vec<String> = picked.iter().filter(|p| !p.3).map(|p| p.4.clone()).collect();
    let picked: Vec<_> = picked.into_iter().filter(|p| p.3).collect();
    // Every cloud is looked at before any is changed, so that a refusal changes nothing.
    let mut plan = Vec::new();
    for (id, marked, count, _, name) in &picked {
        let i = find(s, &serde_json::json!({ "cloud": id }), cmd)?;
        let c = loose(s, i, cmd)?;
        let (keep, hidden) = staying(&c, marked, action);
        if keep.iter().all(|k| !k) {
            let name: String = name.chars().take(60).collect();
            return Err(bad(
                cmd,
                format!(
                    "every point of the cloud `{name}` is selected, which would leave it empty, so nothing was changed. Delete that cloud, or hide it (V) to leave it as it is"
                ),
            ));
        }
        plan.push((i, c, keep, hidden, *count));
    }
    let points: usize = plan.iter().map(|p| p.4).sum();
    let mut new_clouds = Vec::new();
    let mut hidden_kept = 0;
    let mut hidden_moved = 0;
    let before: usize = s.doc.point_clouds.iter().map(PointCloud::len).sum();
    for (i, c, keep, hidden, _) in plan {
        if action == "split" {
            hidden_moved += hidden;
            let name = format!("{} part", c.name.chars().take(60).collect::<String>());
            let made = split(s, i, c, &keep, &name, cmd)?;
            new_clouds.extend(made.get("new_cloud").cloned());
        } else {
            hidden_kept += hidden;
            keep_points(s, i, c, &keep, cmd)?;
        }
    }
    for (id, ..) in &picked {
        s.cloud_selection.remove(*id);
    }
    let erased = before.saturating_sub(s.doc.point_clouds.iter().map(PointCloud::len).sum());
    Ok(serde_json::json!({
        "points": points, "erased": erased, "new_clouds": new_clouds,
        "hidden_kept": hidden_kept, "hidden_moved": hidden_moved, "hidden_clouds": hidden_clouds,
    }))
}

fn denoise(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "pointcloud.denoise";
    let i = find(s, p, cmd)?;
    let neighbors = match p.get("neighbors") {
        None | Some(Value::Null) => 16,
        Some(v) => v.as_u64().filter(|n| (4..=64).contains(n)).ok_or_else(|| bad(cmd, "`neighbors` must be a whole number from 4 to 64"))?,
    };
    let sigma = match p.get("sigma") {
        None | Some(Value::Null) => 2.0,
        Some(v) => v.as_f64().filter(|n| (0.5..=10.0).contains(n)).ok_or_else(|| bad(cmd, "`sigma` must be from 0.5 to 10"))?,
    };
    let length = |key: &str| match p.get(key) {
        None | Some(Value::Null) => Ok(None),
        // Zero asks for the suggested value, as a form's field left alone.
        Some(v) => v
            .as_f64()
            .filter(|n| (0.0..=1e6).contains(n))
            .map(|n| (n > 0.0).then_some(n))
            .ok_or_else(|| bad(cmd, format!("`{key}` must be a length in mm"))),
    };
    let (radius, max_error) = (length("radius")?, length("max_error")?);
    let preview = bool_(p, "preview").unwrap_or(false);
    let plane = match str_(p, "method").unwrap_or("neighbors") {
        "neighbors" => false,
        "plane" => true,
        _ => return Err(bad(cmd, "`method` must be neighbors or plane")),
    };
    let front = front_view(s, p, cmd)?;
    // A preview takes nothing out, so any cloud may have one.
    let c = if preview { s.doc.point_clouds.get(i).cloned().ok_or_else(|| bad(cmd, "point cloud"))? } else { loose(s, i, cmd)? };
    let mut result = PointCloudDenoiseResult {
        cloud: c.id,
        removed: 0,
        points: c.len(),
        selected: 0,
        spared: 0,
        unjudged: 0,
        hidden_kept: 0,
        noise: None,
        radius: None,
        max_error: None,
        param_warnings: Vec::new(),
    };
    // What a filter hides serves as a neighbour, and is never taken for noise.
    let hidden: Vec<bool> = {
        let filter = c.view_filter();
        (0..c.len()).map(|k| c.world_point(k).is_some_and(|w| !filter.keeps(k, w))).collect()
    };
    result.hidden_kept = hidden.iter().filter(|h| **h).count();
    let noise: Vec<bool> = if plane {
        let (index, points, shown) = cloud_denoise::placed(&c);
        let measured = cloud_denoise::measure(&points).ok_or_else(|| bad(cmd, "too few points to tell noise from the scan"))?;
        let radius = radius.unwrap_or_else(|| measured.radius());
        let max_error = max_error.unwrap_or_else(|| measured.max_error());
        let judged = cloud_denoise::judge(&points, &shown, radius, max_error, measured.spacing)?;
        (result.noise, result.radius, result.max_error) = (Some(measured.noise), Some(radius), Some(max_error));
        (result.spared, result.unjudged) = (judged.spared, judged.unjudged);
        let mut noise = vec![false; c.len()];
        for (&k, out) in index.iter().zip(judged.noise) {
            if let Some(n) = noise.get_mut(k) {
                *n = out;
            }
        }
        noise
    } else {
        let points: Vec<[f32; 3]> = c.points.iter().collect();
        let keep = usize::try_from(neighbors)
            .ok()
            .and_then(|n| trim_points::steady(&points, n, sigma))
            .ok_or_else(|| bad(cmd, "too few points to tell noise from the scan"))?;
        keep.into_iter().zip(&hidden).map(|(k, hidden)| !k && !hidden).collect()
    };
    if solidcraft_doc::progress::cancelled() {
        return Err(EngineError::Other(format!("{cmd}: canceled, nothing was changed")));
    }
    if preview {
        let shown: Vec<&PointCloud> = s.doc.point_clouds.iter().filter(|c| c.visible).collect();
        let front = front.map(|view| select_points::front_masks(&view, &shown));
        let mut marked = select_points::takeable(&c, front.as_ref());
        for (m, out) in marked.iter_mut().zip(noise) {
            *m = *m && out;
        }
        result.selected = marked.iter().filter(|m| **m).count();
        s.cloud_selection.set(&c, marked);
    } else {
        let keep: Vec<bool> = noise.iter().map(|n| !n).collect();
        let kept = keep_points(s, i, c, &keep, cmd)?;
        result.removed = kept["removed"].as_u64().and_then(|n| usize::try_from(n).ok()).unwrap_or(0);
        result.points = kept["points"].as_u64().and_then(|n| usize::try_from(n).ok()).unwrap_or(0);
    }
    serde_json::to_value(result).map_err(|e| EngineError::Other(e.to_string()))
}

fn sample(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "pointcloud.sample";
    let i = find(s, p, cmd)?;
    let max = match p.get("max") {
        None | Some(Value::Null) => MAX_SAMPLE / 2,
        Some(v) => v
            .as_u64()
            .and_then(|n| usize::try_from(n).ok())
            .filter(|n| (1..=MAX_SAMPLE).contains(n))
            .ok_or_else(|| bad(cmd, format!("`max` must be a whole number from 1 to {MAX_SAMPLE}")))?,
    };
    let c = s.doc.point_clouds.get(i).ok_or_else(|| bad(cmd, "point cloud"))?;
    let filter = c.view_filter();
    let kept: Vec<usize> = (0..c.len()).filter(|&k| c.world_point(k).is_some_and(|w| filter.keeps(k, w))).collect();
    let n = kept.len().min(max);
    let points = (0..n).filter_map(|k| kept.get(k * kept.len() / n)).filter_map(|&k| c.world_point(k)).map(|w| [w.x, w.y, w.z]).collect();
    let result = PointCloudSampleResult { cloud: c.id, kept: kept.len(), points, param_warnings: Vec::new() };
    serde_json::to_value(result).map_err(|e| EngineError::Other(e.to_string()))
}

fn insert(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "pointcloud.insert";
    let path = str_(p, "path").filter(|x| !x.trim().is_empty() && x.len() < 4096).ok_or_else(|| bad(cmd, "`path` is required"))?;
    if !solidcraft_io::is_point_cloud_path(path) {
        return Err(bad(cmd, "only PLY, PCD, E57, XYZ, PTS and ASC files (.ply, .pcd, .e57, .xyz, .pts, .asc) can be inserted as point clouds"));
    }
    // An E57 file is always in metres; the others say nothing, so millimetres unless told.
    let (units, scale) = units_of(p, cmd)?.unwrap_or(solidcraft_io::formats::default_unit(path));
    let max_points = match p.get("max_points") {
        None | Some(Value::Null) => solidcraft_io::DEFAULT_MAX_POINTS,
        Some(v) => v
            .as_u64()
            .filter(|n| (1..=MAX_POINTS as u64).contains(n))
            .map(|n| n as usize)
            .ok_or_else(|| bad(cmd, format!("`max_points` must be a whole number from 1 to {MAX_POINTS}")))?,
    };
    let size = point_size(p, cmd)?.unwrap_or(2.0);
    let colors = (color_by(p, cmd)?, color(p, cmd)?, height_range(p, cmd)?);
    let center = bool_(p, "center").unwrap_or(false);
    let up = up_of(p, cmd)?.unwrap_or_default();
    let bytes = solidcraft_io::limits::read(path, solidcraft_io::limits::Kind::PointCloud).map_err(|e| EngineError::Other(format!("{path}: {e}")))?;
    let read = solidcraft_io::read_point_cloud(&bytes, path, scale, max_points).map_err(|e| EngineError::Other(format!("{path}: {e}")))?;
    let warnings = read.warnings;
    drop(bytes);
    let file = std::path::Path::new(path).file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_else(|| path.to_string());
    let stem = std::path::Path::new(path).file_stem().map(|n| n.to_string_lossy().trim().to_string()).filter(|n| !n.is_empty());
    let taken = |n: &str| s.doc.point_clouds.iter().any(|c| c.name == n);
    let name = str_(p, "name").filter(|n| !n.trim().is_empty()).map(str::to_string).unwrap_or_else(|| {
        let base = stem.unwrap_or_else(|| "Point Cloud".into());
        if !taken(&base) { base } else { (2..=s.doc.point_clouds.len() + 2).map(|k| format!("{base} ({k})")).find(|n| !taken(n)).unwrap_or(base) }
    });
    let mut cloud = PointCloud {
        id: ObjectId::NIL,
        name: name.clone(),
        file,
        origin: read.origin,
        points: Points::new(read.points.into()),
        colors: Colors(read.colors.into()),
        source_points: read.source_points,
        units: units.into(),
        up: Up::Z,
        transform: solidcraft_doc::IDENTITY,
        point_size: size,
        color_by: ColorBy::File,
        color: None,
        height_range: None,
        visible: true,
        complex: read.complex,
        color_property: None,
        filters: filters(p, cmd)?.unwrap_or_default(),
        source: std::path::absolute(path).map(|a| a.to_string_lossy().to_string()).unwrap_or_else(|_| path.to_string()),
        max_points: Some(max_points as u64),
    };
    let mut warnings = warnings;
    let unusable = clear_unusable_normals(&mut cloud.complex);
    if unusable > 0 {
        warnings.push(format!("{unusable} points have a normal that is not a number; it was set to zero"));
    }
    let mut missing = Vec::new();
    if cloud.complex.normal_columns().is_none() {
        missing.push("normals".to_string());
    }
    if cloud.colors.is_empty() {
        missing.push("colors".to_string());
    }
    // The points are read as the file has them, then stood up, before `center` looks at them.
    cloud.set_up(up);
    set_colors(&mut cloud, colors.0, colors.1, colors.2);
    check_properties(&cloud, cmd)?;
    if center && let Some((lo, hi)) = cloud.local_bounds() {
        cloud.transform[3] = [-(lo.x + hi.x) / 2.0, -(lo.y + hi.y) / 2.0, -lo.z, 1.0];
    }
    cloud.check()?;
    let doc = s.doc_mut();
    let id = doc.new_object_id()?;
    cloud.id = id;
    let out = PointCloudInsertResult {
        cloud: id,
        name,
        points: cloud.len(),
        segments: cloud.complex.segment_count(),
        triangles: cloud.complex.triangle_count(),
        source_points: cloud.source_points,
        bounds: bounds(&cloud),
        warnings,
        missing,
        param_warnings: Vec::new(),
    };
    let out = serde_json::to_value(out).map_err(|e| EngineError::Other(e.to_string()))?;
    doc.point_clouds.push(cloud);
    Ok(out)
}

/// Zeroes the normals that hold a value that is not finite; how many there were.
fn clear_unusable_normals(complex: &mut Complex) -> usize {
    let Some(at) = complex.normal_columns() else { return 0 };
    let columns = at.map(|i| complex.columns.get(i).map(|c| c.values.0.clone()));
    let [Some(x), Some(y), Some(z)] = columns else { return 0 };
    let unusable: std::collections::BTreeSet<usize> =
        [&x, &y, &z].iter().flat_map(|v| v.iter().enumerate().filter(|(_, v)| !v.is_finite()).map(|(i, _)| i)).collect();
    if unusable.is_empty() {
        return 0;
    }
    for i in at {
        if let Some(column) = complex.columns.get_mut(i) {
            let values: Vec<f32> = column.values.0.iter().enumerate().map(|(k, v)| if unusable.contains(&k) { 0.0 } else { *v }).collect();
            column.values.0 = values.into();
        }
    }
    unusable.len()
}

/// The index of the cloud `key` (an id or a name) stands for, `None` when there is none.
pub(super) fn index_of(s: &Session, key: &Value, cmd: &str) -> Result<Option<usize>> {
    // An id that is no number is sent by the window and by plugins as its 26 characters: it is
    // that cloud before any name.
    if let Value::String(x) = key
        && let Some(id) = ObjectId::decode(x).filter(|id| id.number().is_none())
        && let Some(i) = s.doc.point_clouds.iter().position(|c| c.id == id)
    {
        return Ok(Some(i));
    }
    crate::params::item_index(cmd, "point cloud", key, s.doc.point_clouds.iter().map(|c| (c.id, c.name.as_str())))
}

/// The index of the cloud a command's `cloud` stands for.
pub(super) fn find(s: &Session, p: &Value, cmd: &str) -> Result<usize> {
    let (key, text) = match p.get("cloud") {
        Some(v @ Value::Number(n)) => (v, n.to_string()),
        Some(v @ Value::String(x)) => (v, x.clone()),
        _ => return Err(bad(cmd, "`cloud` must be an id or name")),
    };
    index_of(s, key, cmd)?.ok_or_else(|| bad(cmd, format!("no point cloud `{text}`")))
}

/// Placements closer than this are the same one, written again.
const SAME_PLACEMENT: f64 = 1e-9;

fn edit(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "pointcloud.edit";
    let i = find(s, p, cmd)?;
    let size = point_size(p, cmd)?;
    let colors = (color_by(p, cmd)?, color(p, cmd)?, height_range(p, cmd)?);
    let filters = filters(p, cmd)?;
    let units = units_of(p, cmd)?;
    let up = up_of(p, cmd)?;
    let placement = match p.get("matrix") {
        None | Some(Value::Null) => None,
        Some(m) => Some(super::component::matrix::rigid(m, super::component::matrix::tolerance(p, cmd)?, cmd)?),
    };
    let name = str_(p, "name").map(str::trim).filter(|n| !n.is_empty()).map(str::to_string);
    if let Some(n) = &name
        && s.doc.point_clouds.iter().enumerate().any(|(k, c)| k != i && &c.name == n)
    {
        return Err(bad(cmd, format!("another point cloud is named `{n}`")));
    }
    let mut c = s.doc.point_clouds.get(i).cloned().ok_or_else(|| bad(cmd, "point cloud"))?;
    let placed = (c.transform, c.units.clone(), c.up);
    if let Some((unit, k)) = units {
        // The points came in as `c.units`: scale them to what they are in `unit`.
        let from = unit_scale(&c.units).unwrap_or(1.0);
        let f = k / from;
        if f != 1.0 {
            c.origin = c.origin * f;
            c.points = Points::new(c.points.values().iter().map(|v| (f64::from(*v) * f) as f32).collect());
        }
        c.units = unit.into();
    }
    if let Some(u) = up {
        c.set_up(u);
    }
    if let Some(m) = placement {
        c.transform = m;
    }
    // Distances to a body are of where the points were: a cloud that moved loses them.
    let moved = c.units != placed.1
        || c.up != placed.2
        || c.transform.iter().flatten().zip(placed.0.iter().flatten()).any(|(a, b)| (a - b).abs() > SAME_PLACEMENT);
    let deviation_removed = moved && super::point_cloud_deviation::clear_deviation_colors(&mut c);
    if let Some(v) = size {
        c.point_size = v;
    }
    set_colors(&mut c, colors.0, colors.1, colors.2);
    if let Some(f) = filters {
        c.filters = f;
    }
    check_properties(&c, cmd)?;
    if let Some(v) = bool_(p, "visible") {
        c.visible = v;
    }
    if let Some(n) = name {
        c.name = n;
    }
    // A scale that puts a point out of range is refused, leaving the cloud as it was.
    c.check()?;
    let id = c.id;
    let slot = s.doc_mut().point_clouds.get_mut(i).ok_or_else(|| bad(cmd, "point cloud"))?;
    *slot = c;
    serde_json::to_value(PointCloudEditResult { cloud: id, deviation_removed, param_warnings: Vec::new() })
        .map_err(|e| EngineError::Other(e.to_string()))
}

/// The most points a reload keeps: the limit the cloud was read under. A read is a function of
/// the file and that limit, so an unchanged file reads as the very same points, and a file that
/// grew is thinned only past the limit. The counts cannot say this: a cloud has fewer points than
/// its file when some could not be read, too, thinned or not.
fn reload_limit(c: &PointCloud) -> usize {
    c.max_points.map_or(solidcraft_io::DEFAULT_MAX_POINTS, |n| usize::try_from(n).unwrap_or(MAX_POINTS))
}

/// Read the cloud's file again where it was read from, keeping its name, placement, units, up
/// axis and how it is shown.
/// The path comes from the design, which may be someone else's, so it is a design path: one on
/// another computer is refused from its text until the user allows that server.
fn reload(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "pointcloud.reload";
    let i = find(s, p, cmd)?;
    let mut c = s.doc.point_clouds.get(i).cloned().ok_or_else(|| bad(cmd, "point cloud"))?;
    if c.source.is_empty() {
        return Err(bad(cmd, format!("point cloud `{}` does not remember its file", c.name)));
    }
    let path = c.source.clone();
    let scale = unit_scale(&c.units).unwrap_or(1.0);
    let max_points = reload_limit(&c);
    // The file is read up to the limit for point cloud files, which the preference raises
    // (#14548). The path comes from the design, so it is checked before anything is read.
    let max = usize::try_from(solidcraft_io::limits::Kind::PointCloud.limit()).unwrap_or(usize::MAX);
    let bytes = solidcraft_io::vfs::read_design_path(&path, s.path.as_deref(), max).map_err(|e| {
        let e = solidcraft_io::limits::explain(solidcraft_io::limits::Kind::PointCloud, e);
        EngineError::Other(format!("{path}: {e}"))
    })?;
    let read = solidcraft_io::read_point_cloud(&bytes, &path, scale, max_points).map_err(|e| EngineError::Other(format!("{path}: {e}")))?;
    // The file is read as it has its points, then stood up as the cloud was.
    let up = c.up;
    c.up = Up::Z;
    c.origin = read.origin;
    c.points = Points::new(read.points.into());
    c.colors = Colors(read.colors.into());
    c.source_points = read.source_points;
    c.complex = read.complex;
    c.set_up(up);
    // What the file no longer has is no longer coloured or filtered by.
    let names: Vec<String> = c.property_names().map(str::to_string).collect();
    c.filters.retain(|f| names.contains(&f.property) && !picks_from_no_names(&c.complex, f));
    if c.color_by == ColorBy::Property && !c.color_property.as_ref().is_some_and(|n| names.contains(n)) {
        (c.color_by, c.color_property) = (ColorBy::File, None);
    }
    c.check()?;
    let out = PointCloudReloadResult {
        cloud: c.id,
        points: c.len(),
        segments: c.complex.segment_count(),
        triangles: c.complex.triangle_count(),
        warnings: read.warnings,
    };
    let out = serde_json::to_value(out).map_err(|e| EngineError::Other(e.to_string()))?;
    let slot = s.doc_mut().point_clouds.get_mut(i).ok_or_else(|| bad(cmd, "point cloud"))?;
    *slot = c;
    Ok(out)
}

fn delete(s: &mut Session, p: &Value) -> Result<Value> {
    let i = find(s, p, "pointcloud.delete")?;
    let c = s.doc_mut().point_clouds.remove(i);
    serde_json::to_value(PointCloudDeleteResult { deleted: c.id, param_warnings: Vec::new() }).map_err(|e| EngineError::Other(e.to_string()))
}

fn list(s: &mut Session, _: &Value) -> Result<Value> {
    let clouds: Vec<PointCloudInfo> = s
        .doc
        .point_clouds
        .iter()
        .map(|c| PointCloudInfo {
            cloud: c.id,
            name: c.name.clone(),
            file: c.file.clone(),
            source: c.source.clone(),
            points: c.len(),
            segments: c.complex.segment_count(),
            triangles: c.complex.triangle_count(),
            source_points: c.source_points,
            units: c.units.clone(),
            up: c.up.name().to_string(),
            visible: c.visible,
            point_size: c.point_size,
            color_by: c.colored_property().filter(|_| c.color_by == ColorBy::Property).unwrap_or(c.color_by.name()).to_string(),
            color: c.color,
            colored: !c.colors.is_empty(),
            properties: c
                .property_names()
                .map(|n| PointCloudProperty {
                    name: n.to_string(),
                    integer: c.complex.integer(n),
                    span: c.span(n),
                    names: c.complex.names(n).map(|m| m.values.clone()),
                })
                .collect(),
            filters: c
                .filters
                .iter()
                .map(|f| PointCloudFilter {
                    property: f.property.clone(),
                    keep: match &f.keep {
                        Keep::Range { range } => PointCloudFilterKeeps::Range { range: *range },
                        Keep::Values { values } => PointCloudFilterKeeps::Values { values: values.clone() },
                    },
                })
                .collect(),
            color_range: solidcraft_doc::point_cloud_distribution::color_range(
                c,
                &solidcraft_doc::point_cloud_distribution::Geometry::of(c),
                &c.filters,
            ),
            height_range: c.height_range_now(),
            height_auto: c.height_range.is_none(),
            bounds: bounds(c),
            matrix: matrix_rows(&c.transform),
        })
        .collect();
    serde_json::to_value(PointCloudListResult { clouds, param_warnings: Vec::new() }).map_err(|e| EngineError::Other(e.to_string()))
}

#[cfg(test)]
#[path = "point_cloud_stage9_tests.rs"]
mod stage9_tests;

#[cfg(test)]
#[path = "point_cloud_tools_tests.rs"]
mod tools_tests;

#[cfg(test)]
mod tests {
    use serde_json::json;
    use solidcraft_doc::point_cloud::ColorBy;

    use crate::Session;

    fn ply(dir: &std::path::Path, name: &str, points: &[[f32; 3]], colors: bool) -> String {
        let mut b = format!(
            "ply\nformat binary_little_endian 1.0\ncomment a test scan\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\n",
            points.len()
        );
        if colors {
            b.push_str("property uchar red\nproperty uchar green\nproperty uchar blue\n");
        }
        b.push_str("end_header\n");
        let mut b = b.into_bytes();
        for (i, p) in points.iter().enumerate() {
            for v in p {
                b.extend(v.to_le_bytes());
            }
            if colors {
                b.extend([i as u8, 100, 200]);
            }
        }
        let path = dir.join(name);
        std::fs::write(&path, b).unwrap();
        path.to_string_lossy().to_string()
    }

    fn dir(test: &str) -> std::path::PathBuf {
        let d = std::env::temp_dir().join(format!("solidcraft-pointcloud-{test}-{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    #[test]
    fn erase_split_and_merge_points_and_undo_them() {
        let d = dir("trim");
        let points: Vec<[f32; 3]> = (0..10).map(|i| [i as f32 * 0.1, 0.0, 0.0]).collect();
        let mut s = Session::default();
        s.execute("pointcloud.insert", &json!({"path": ply(&d, "scan.ply", &points, true), "units": "mm", "center": false})).unwrap();
        let id = s.doc.point_clouds[0].id;
        // The identity view: design x and y are the screen's.
        let view = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
        let around = json!([[-0.05, -1.0], [0.25, -1.0], [0.25, 1.0], [-0.05, 1.0]]);
        let out = s.execute("pointcloud.trim", &json!({"cloud": id, "view": view, "polygon": around})).unwrap();
        assert_eq!((out["removed"].as_u64(), out["points"].as_u64()), (Some(3), Some(7)));
        assert_eq!(s.doc.point_clouds[0].colors.get(0), Some([3, 100, 200]));
        s.execute("edit.undo", &json!({})).unwrap();
        assert_eq!(s.doc.point_clouds[0].len(), 10);

        s.execute("pointcloud.trim", &json!({"cloud": id, "view": view, "polygon": around, "into": "part"})).unwrap();
        assert_eq!(s.doc.point_clouds.iter().map(|c| c.len()).collect::<Vec<_>>(), [7, 3]);
        let other = s.doc.point_clouds[1].id;
        let out = s.execute("pointcloud.merge", &json!({"clouds": [id, other]})).unwrap();
        assert_eq!(out["points"].as_u64(), Some(10));
        assert_eq!(s.doc.point_clouds.iter().map(|c| c.visible).collect::<Vec<_>>(), [false, false, true]);
        let all = json!([[-2.0, -1.0], [2.0, -1.0], [2.0, 1.0], [-2.0, 1.0]]);
        assert!(s.execute("pointcloud.trim", &json!({"cloud": id, "view": view, "polygon": all})).is_err());
        std::fs::remove_dir_all(&d).unwrap();
    }

    /// An ascii PLY of points with normals and the other properties named in `extra` (their
    /// values follow each normal).
    fn ply_normals(dir: &std::path::Path, name: &str, extra: &[&str], rows: &[&str]) -> String {
        let mut b = format!("ply\nformat ascii 1.0\nelement vertex {}\n", rows.len());
        for p in ["x", "y", "z", "nx", "ny", "nz"].iter().chain(extra) {
            b.push_str(&format!("property float {p}\n"));
        }
        b.push_str(&format!("end_header\n{}\n", rows.join("\n")));
        let path = dir.join(name);
        std::fs::write(&path, b).unwrap();
        path.to_string_lossy().to_string()
    }

    fn normals(c: &solidcraft_doc::point_cloud::PointCloud) -> Vec<[i32; 3]> {
        (0..c.len()).map(|i| c.world_normal(i).map(|n| [n.x, n.y, n.z].map(|v| v.round() as i32)).unwrap()).collect()
    }

    #[test]
    fn merge_keeps_shared_properties_and_turns_normals_with_each_placement() {
        let d = dir("merge-normals");
        let a = ply_normals(&d, "a.ply", &["intensity", "only_a"], &["0 0 0 1 0 0 5 1", "1 0 0 1 0 0 6 1"]);
        let b = ply_normals(&d, "b.ply", &["intensity"], &["0 0 0 1 0 0 7"]);
        let mut s = Session::default();
        for path in [&a, &b] {
            s.execute("pointcloud.insert", &json!({"path": path, "units": "mm", "center": false})).unwrap();
        }
        let ids: Vec<_> = s.doc.point_clouds.iter().map(|c| c.id).collect();
        // A quarter turn about Z, and a move that must not touch the normals.
        s.execute("pointcloud.edit", &json!({"cloud": ids[1], "matrix": [0, -1, 0, 10, 1, 0, 0, 20, 0, 0, 1, 30]})).unwrap();
        let out = s.execute("pointcloud.merge", &json!({"clouds": ids})).unwrap();
        assert_eq!(out["discarded"], json!(["only_a"]));
        let merged = s.doc.point_clouds.last().unwrap().clone();
        assert_eq!(normals(&merged), [[1, 0, 0], [1, 0, 0], [0, 1, 0]]);
        assert_eq!(&*merged.complex.column("intensity", solidcraft_doc::point_cloud::On::Point).unwrap().values.0, &[5.0, 6.0, 7.0]);
        assert!(merged.complex.column("only_a", solidcraft_doc::point_cloud::On::Point).is_none());
        s.execute("edit.undo", &json!({})).unwrap();
        assert_eq!(s.doc.point_clouds.iter().map(|c| c.visible).collect::<Vec<_>>(), [true, true]);

        // A source without normals: the merged cloud has none, and says so.
        let plain = ply(&d, "plain.ply", &[[5.0, 0.0, 0.0]], false);
        s.execute("pointcloud.insert", &json!({"path": plain, "units": "mm", "center": false})).unwrap();
        let other = s.doc.point_clouds.last().unwrap().id;
        let out = s.execute("pointcloud.merge", &json!({"clouds": [ids[0], other]})).unwrap();
        assert_eq!(out["discarded"], json!(["normals", "intensity", "only_a"]));
        assert!(s.doc.point_clouds.last().unwrap().world_normal(0).is_none());
        std::fs::remove_dir_all(&d).unwrap();
    }

    #[test]
    fn standing_erasing_and_splitting_keep_each_points_normal() {
        let d = dir("keep-normals");
        let path = ply_normals(&d, "a.ply", &[], &["0 0 0 0 1 0", "1 0 0 1 0 0", "2 0 0 0 0 1"]);
        let mut s = Session::default();
        s.execute("pointcloud.insert", &json!({"path": path, "units": "mm", "center": false, "up": "y"})).unwrap();
        let id = s.doc.point_clouds[0].id;
        // The file's Y is the design's Z.
        assert_eq!(normals(&s.doc.point_clouds[0]), [[0, 0, 1], [1, 0, 0], [0, -1, 0]]);
        s.execute("pointcloud.edit", &json!({"cloud": id, "up": "z"})).unwrap();
        assert_eq!(normals(&s.doc.point_clouds[0]), [[0, 1, 0], [1, 0, 0], [0, 0, 1]]);
        let view = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
        let around = json!([[0.5, -1.0], [1.5, -1.0], [1.5, 1.0], [0.5, 1.0]]);
        s.execute("pointcloud.trim", &json!({"cloud": id, "view": view, "polygon": around, "into": "part"})).unwrap();
        assert_eq!(normals(&s.doc.point_clouds[0]), [[0, 1, 0], [0, 0, 1]]);
        assert_eq!(normals(&s.doc.point_clouds[1]), [[1, 0, 0]]);
        std::fs::remove_dir_all(&d).unwrap();
    }

    #[test]
    fn insert_a_scan_in_metres_edit_it_and_save_it_with_the_design() {
        let d = dir("insert");
        let path = ply(&d, "room.ply", &[[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [2.0, 3.0, 1.5], [10.0, 20.0, 2.5]], true);
        let mut s = Session::default();
        let r = s.execute("pointcloud.insert", &json!({"path": path, "units": "m"})).unwrap();
        assert_eq!((r["name"].as_str(), r["points"].as_u64(), r["source_points"].as_u64()), (Some("room"), Some(4), Some(4)));
        assert_eq!(r["bounds"], json!([[0.0, 0.0, 0.0], [10000.0, 20000.0, 2500.0]]));
        let id = r["cloud"].as_u64().unwrap();
        let c = &s.doc.point_clouds[0];
        assert_eq!(c.colors.get(2), Some([2, 100, 200]));
        assert_eq!(c.world_point(2).map(|p| [p.x, p.y, p.z]), Some([2000.0, 3000.0, 1500.0]));
        // The file was in millimetres after all; then moved 100 mm along X.
        s.execute("pointcloud.edit", &json!({"cloud": "room", "units": "mm", "point_size": 4, "color": [1, 0.5, 0]})).unwrap();
        s.execute("pointcloud.edit", &json!({"cloud": id, "matrix": [1, 0, 0, 100, 0, 1, 0, 0, 0, 0, 1, 0]})).unwrap();
        let c = &s.doc.point_clouds[0];
        assert_eq!(c.world_point(3).map(|p| [p.x, p.y, p.z]), Some([110.0, 20.0, 2.5]));
        assert_eq!((c.point_size, c.color, c.color_by), (4.0, Some([1.0, 0.5, 0.0]), ColorBy::Single));
        // By height, its own range, then the automatic one again; back to the file's colours.
        s.execute("pointcloud.edit", &json!({"cloud": id, "color_by": "height", "height_range": [0, 10]})).unwrap();
        let listed = s.execute("pointcloud.list", &json!({})).unwrap();
        assert_eq!((listed["clouds"][0]["color_by"].as_str(), listed["clouds"][0]["height_range"].clone()), (Some("height"), json!([0.0, 10.0])));
        s.execute("pointcloud.edit", &json!({"cloud": id, "height_range": null})).unwrap();
        let listed = s.execute("pointcloud.list", &json!({})).unwrap();
        assert_eq!(listed["clouds"][0]["height_auto"], true);
        assert_eq!(s.doc.point_clouds[0].color_by, ColorBy::Height);
        s.execute("pointcloud.edit", &json!({"cloud": id, "color": null})).unwrap();
        assert_eq!(s.doc.point_clouds[0].color_by, ColorBy::File);
        // The single colour was kept meanwhile.
        s.execute("pointcloud.edit", &json!({"cloud": id, "color_by": "single"})).unwrap();
        assert_eq!(s.doc.point_clouds[0].color, Some([1.0, 0.5, 0.0]));
        let listed = s.execute("pointcloud.list", &json!({})).unwrap();
        assert_eq!(listed["clouds"][0]["units"], "mm");
        assert_eq!(listed["clouds"][0]["matrix"][3], 100.0);
        // Undo-able; saved and read back with the design file, points and all.
        s.execute("pointcloud.edit", &json!({"cloud": id, "visible": false})).unwrap();
        s.execute("edit.undo", &json!({})).unwrap();
        assert!(s.doc.point_clouds[0].visible);
        // A plain JSON design can't hold the points: saving one is refused, naming them.
        assert!(solidcraft_io::write_design(&s.doc).unwrap_err().to_string().contains("point clouds"));
        let file = solidcraft_io::write_design_container(&s.doc).unwrap();
        let opened = solidcraft_io::read_design(&file).unwrap();
        assert_eq!(opened.point_clouds, s.doc.point_clouds);
        s.execute("pointcloud.delete", &json!({"cloud": id})).unwrap();
        assert!(s.doc.point_clouds.is_empty());
        let _ = std::fs::remove_dir_all(d);
    }

    #[test]
    fn points_are_selected_first_and_acted_on_after() {
        let d = dir("select");
        let points: Vec<[f32; 3]> = (0..10).map(|i| [i as f32, 0.0, 0.0]).collect();
        let path = ply(&d, "row.ply", &points, false);
        let mut s = Session::default();
        let id = s.execute("pointcloud.insert", &json!({"path": path})).unwrap()["cloud"].clone();
        let pick = |s: &mut Session, low: f64, high: f64, op: &str| {
            s.execute("pointcloud.select", &json!({"box": [[low, -1, -1], [high, 1, 1]], "op": op})).unwrap()["selected"].clone()
        };
        let steps = s.undo.len();
        assert_eq!(pick(&mut s, -0.5, 4.5, "replace"), 5);
        assert_eq!(pick(&mut s, 7.5, 9.5, "add"), 7);
        assert_eq!(pick(&mut s, 3.5, 4.5, "subtract"), 6);
        assert_eq!(s.undo.len(), steps, "selecting takes no undo step");
        // An outline of the same view picks as it erases.
        let view = [0.1, 0.0, 0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.0, 1.0];
        let all = [[-2.0, -2.0], [2.0, -2.0], [2.0, 2.0], [-2.0, 2.0]];
        let seen = s.execute("pointcloud.select", &json!({"view": view, "polygon": all, "visible_only": true})).unwrap();
        assert_eq!(seen["selected"], 10);
        assert_eq!(pick(&mut s, -0.5, 2.5, "replace"), 3);
        s.execute("pointcloud.apply_selection", &json!({"action": "split"})).unwrap();
        assert_eq!(s.doc.point_clouds.iter().map(|c| c.len()).collect::<Vec<_>>(), [7, 3]);
        assert_eq!(s.undo.len(), steps + 1, "one step for the split");
        assert_eq!(s.execute("pointcloud.select", &json!({})).unwrap()["selected"], 0);
        assert!(s.execute("pointcloud.apply_selection", &json!({"action": "erase"})).is_err());
        s.execute("edit.undo", &json!({})).unwrap();
        assert_eq!(s.doc.point_clouds.len(), 1);
        // The selection names the points as they were: changing them drops it.
        pick(&mut s, -0.5, 2.5, "replace");
        s.execute("pointcloud.apply_selection", &json!({"action": "keep"})).unwrap();
        assert_eq!(s.doc.point_clouds[0].len(), 3);
        assert_eq!(pick(&mut s, -0.5, 0.5, "replace"), 1);
        s.execute("edit.undo", &json!({})).unwrap();
        assert_eq!(s.execute("pointcloud.select", &json!({"clouds": [id]})).unwrap()["selected"], 0);
        assert!(s.execute("pointcloud.select", &json!({"polygon": all})).is_err());
        let _ = std::fs::remove_dir_all(d);
    }

    #[test]
    fn a_saved_scan_with_properties_edges_and_faces_opens_again() {
        // The file's normals and other numbers, an edge and a face (#14572): a design file keeps
        // the points apart from them, so they were checked against no points and it didn't open.
        let d = dir("properties");
        let path = d.join("normals.ply");
        let text = "ply\nformat ascii 1.0\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\n\
            property float nx\nproperty float ny\nproperty float nz\nproperty int layer\nelement edge 1\nproperty int vertex1\n\
            property int vertex2\nelement face 1\nproperty list uchar int vertex_indices\nend_header\n\
            0 0 0 0 0 1 0\n1 0 0 0 0 1 1\n0 1 0 0 0 1 1\n0 1\n3 0 1 2\n";
        std::fs::write(&path, text).unwrap();
        let mut s = Session::default();
        s.execute("pointcloud.insert", &json!({"path": path})).unwrap();
        assert_eq!(s.doc.point_clouds[0].complex.columns.len(), 4, "nx, ny, nz and layer");
        let compact = solidcraft_io::write_design_container_with_compression(&s.doc, solidcraft_io::DesignCompression::Compact).unwrap();
        for file in [solidcraft_io::write_design_container(&s.doc).unwrap(), compact] {
            let opened = solidcraft_io::read_design(&file).unwrap();
            assert_eq!(opened.point_clouds, s.doc.point_clouds);
        }
        let _ = std::fs::remove_dir_all(d);
    }

    /// A name two clouds share is refused with their ids by every command that takes a cloud, and
    /// nothing changes; their ids and a name of one cloud alone still work (#9738).
    #[test]
    fn a_name_two_clouds_share_is_refused_and_an_id_is_never_read_as_a_name() {
        let d = dir("shared-name");
        let path = ply(&d, "scan.ply", &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]], false);
        let mut s = Session::default();
        let mut insert = |name: &str| s.execute("pointcloud.insert", &json!({"path": path, "name": name})).unwrap()["cloud"].as_u64().unwrap();
        let (first, second, alone) = (insert("Scan"), insert("Scan"), insert("Alone"));
        let before = s.doc.clone();
        let ids = format!("matching IDs: {first}, {second};");
        for (command, params) in [
            ("pointcloud.edit", json!({"cloud": "Scan", "point_size": 5})),
            ("pointcloud.reload", json!({"cloud": "Scan"})),
            ("pointcloud.delete", json!({"cloud": "Scan"})),
            ("selection.delete", json!({"point_clouds": ["Scan"]})),
            // Once the first is gone the name fits one cloud, but it did not when it was given.
            ("selection.delete", json!({"point_clouds": [first, "Scan"]})),
            ("selection.delete", json!({"point_clouds": ["Alone", "Scan"]})),
        ] {
            let e = s.execute(command, &params).unwrap_err().to_string();
            assert!(e.contains("ambiguous point cloud `Scan`") && e.contains(&ids), "{command} {params}: {e}");
            assert_eq!(s.doc, before, "{command} {params}");
        }
        // The first cloud, named like the second one's id, is not taken for it.
        s.execute("pointcloud.edit", &json!({"cloud": first, "name": second.to_string()})).unwrap();
        let left = |s: &Session| s.doc.point_clouds.iter().filter_map(|c| c.id.number()).collect::<Vec<_>>();
        for (command, params) in [("pointcloud.delete", json!({"cloud": second})), ("selection.delete", json!({"point_clouds": [second]}))] {
            s.execute(command, &params).unwrap();
            assert_eq!(left(&s), [first, alone], "{command}");
            s.execute("edit.undo", &json!({})).unwrap();
        }
        // The same id as a text is a name first, as `pointcloud.deviation` reads it.
        s.execute("pointcloud.delete", &json!({"cloud": second.to_string()})).unwrap();
        assert_eq!(left(&s), [second, alone]);
        s.execute("selection.delete", &json!({"point_clouds": ["Alone", second.to_string()]})).unwrap();
        assert!(s.doc.point_clouds.is_empty());
        let _ = std::fs::remove_dir_all(d);
    }

    /// A cloud given twice in one `selection.delete`, by its id or by its id and its name, goes
    /// once, with the answer and the one undo step of giving it once: a cloud named like its id
    /// stays (#9738).
    #[test]
    fn a_cloud_given_twice_to_delete_takes_no_cloud_named_like_its_id() {
        let d = dir("given-twice");
        let path = ply(&d, "scan.ply", &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]], false);
        let mut s = Session::default();
        let mut insert = |name: &str| s.execute("pointcloud.insert", &json!({"path": path, "name": name})).unwrap()["cloud"].as_u64().unwrap();
        let first = insert("Scan");
        let (namesake, alone) = (insert(&first.to_string()), insert("Alone"));
        let left = |s: &Session| s.doc.point_clouds.iter().filter_map(|c| c.id.number()).collect::<Vec<_>>();
        let once = s.execute("selection.delete", &json!({"point_clouds": [first]})).unwrap();
        s.execute("edit.undo", &json!({})).unwrap();
        for (clouds, stay) in [
            (json!([first, first]), vec![namesake, alone]),
            (json!(["Scan", first]), vec![namesake, alone]),
            (json!([first, "Scan", first]), vec![namesake, alone]),
            (json!([alone, first, alone]), vec![namesake]),
            // As a text the id is a name first: this gives two clouds, and both go.
            (json!([first, first.to_string()]), vec![alone]),
        ] {
            let (before, depth) = (s.doc.clone(), s.undo.len());
            let would = s.execute("selection.delete", &json!({"point_clouds": clouds, "dry_run": true})).unwrap();
            assert_eq!((&s.doc, s.undo.len()), (&before, depth), "{clouds}: a dry run");
            let r = s.execute("selection.delete", &json!({"point_clouds": clouds})).unwrap();
            assert_eq!(left(&s), stay, "{clouds}");
            assert_eq!((&r, &would), (&once, &once), "{clouds}: the answer");
            assert_eq!(s.undo.len(), depth + 1, "{clouds}: one undo step");
            s.execute("edit.undo", &json!({})).unwrap();
            assert_eq!(left(&s), [first, namesake, alone], "{clouds}: undone");
        }
        // With no cloud named like the id, giving it twice is not refused either.
        s.execute("selection.delete", &json!({"point_clouds": [alone, "Alone"]})).unwrap();
        assert_eq!(left(&s), [first, namesake]);
        let _ = std::fs::remove_dir_all(d);
    }

    #[test]
    fn a_large_scan_is_thinned_and_centred() {
        let d = dir("thin");
        let points: Vec<[f32; 3]> = (0..100).map(|i| [i as f32, 1000.0, 50.0 + (i % 2) as f32]).collect();
        let path = ply(&d, "line.ply", &points, false);
        let mut s = Session::default();
        let r = s.execute("pointcloud.insert", &json!({"path": path, "max_points": 10, "center": true, "name": "Line"})).unwrap();
        assert_eq!((r["points"].as_u64(), r["source_points"].as_u64()), (Some(10), Some(100)));
        assert_eq!(r["warnings"].as_array().map(Vec::len), Some(1), "{r}");
        // The middle of its base at the origin.
        assert_eq!(r["bounds"], json!([[-45.0, 0.0, 0.0], [45.0, 0.0, 0.0]]));
        assert!(s.doc.point_clouds[0].colors.is_empty());
        // A second insert of the same file gets a name of its own.
        let r = s.execute("pointcloud.insert", &json!({"path": path})).unwrap();
        assert_eq!(r["name"], "line");
        let r = s.execute("pointcloud.insert", &json!({"path": path})).unwrap();
        assert_eq!(r["name"], "line (2)");
        let _ = std::fs::remove_dir_all(d);
    }

    /// A PLY in text with a `layer` property (or none) on each point.
    fn layered(path: &std::path::Path, points: usize, layer: bool) {
        let mut b = format!("ply\nformat ascii 1.0\nelement vertex {points}\nproperty float x\nproperty float y\nproperty float z\n");
        if layer {
            b.push_str("property int layer\n");
        }
        b.push_str("end_header\n");
        for i in 0..points {
            b.push_str(&if layer { format!("{i} 0 0 {i}\n") } else { format!("{i} 0 0\n") });
        }
        std::fs::write(path, b).unwrap();
    }

    #[test]
    fn a_reload_reads_the_file_again_and_keeps_how_the_cloud_is_shown() {
        let d = dir("reload");
        let path = d.join("scan.ply");
        layered(&path, 3, true);
        let mut s = Session::default();
        let id = s.execute("pointcloud.insert", &json!({"path": path, "units": "m"})).unwrap()["cloud"].as_u64().unwrap();
        s.execute(
            "pointcloud.edit",
            &json!({"cloud": id, "name": "Scan", "point_size": 4, "matrix": [1, 0, 0, 100, 0, 1, 0, 0, 0, 0, 1, 0], "color_by": "layer", "filters": [{"property": "layer", "range": [0, 2]}]}),
        )
        .unwrap();
        let listed = s.execute("pointcloud.list", &json!({})).unwrap();
        assert_eq!(listed["clouds"][0]["source"], json!(std::path::absolute(&path).unwrap()));

        layered(&path, 5, true);
        let r = s.execute("pointcloud.reload", &json!({"cloud": "Scan"})).unwrap();
        assert_eq!((r["cloud"].as_u64(), r["points"].as_u64()), (Some(id), Some(5)));
        let c = &s.doc.point_clouds[0];
        assert_eq!((c.name.as_str(), c.units.as_str(), c.point_size, c.color_by), ("Scan", "m", 4.0, ColorBy::Property));
        assert_eq!(c.color_property.as_deref(), Some("layer"));
        assert_eq!(c.filters.len(), 1);
        // In metres and moved, as before: the last point is at 4 m, plus 100 mm.
        assert_eq!(c.world_point(4).map(|p| p.x), Some(4100.0));
        // One undo step takes it back.
        s.execute("edit.undo", &json!({})).unwrap();
        assert_eq!(s.doc.point_clouds[0].len(), 3);
        s.execute("edit.redo", &json!({})).unwrap();
        assert_eq!(s.doc.point_clouds[0].len(), 5);

        // What the file no longer has is no longer coloured or filtered by.
        layered(&path, 2, false);
        s.execute("pointcloud.reload", &json!({"cloud": id})).unwrap();
        let c = &s.doc.point_clouds[0];
        assert_eq!((c.len(), c.color_by, c.color_property.as_deref(), c.filters.len()), (2, ColorBy::File, None, 0));

        // A file that is gone is refused, and the cloud is as it was, with no undo step.
        std::fs::remove_file(&path).unwrap();
        let (before, undo) = (s.doc.point_clouds.clone(), s.undo.len());
        assert!(s.execute("pointcloud.reload", &json!({"cloud": id})).is_err());
        assert_eq!((&s.doc.point_clouds, s.undo.len()), (&before, undo));
        let _ = std::fs::remove_dir_all(d);
    }

    /// A filter's range reads as a colour range does: each end within what a design file holds
    /// (1e9 either way). A larger one was taken, and the design then did not open again:
    /// "damaged design: the number 10000000000 is out of range".
    #[test]
    fn a_filter_range_beyond_what_a_design_file_holds_is_refused() {
        let d = dir("filter-range");
        let path = d.join("scan.ply");
        layered(&path, 3, true);
        let mut s = Session::default();
        let id = s.execute("pointcloud.insert", &json!({"path": path})).unwrap()["cloud"].as_u64().unwrap();
        let before = s.doc.point_clouds.clone();
        for range in [json!([0, 1e10]), json!([-1e10, 2]), json!([0, 1e300]), json!([-1e300, 1e300])] {
            let e = s.execute("pointcloud.edit", &json!({"cloud": id, "filters": [{"property": "layer", "range": range}]})).unwrap_err().to_string();
            assert!(e.contains("`filters`") && e.contains("within 1e9"), "{range}: {e}");
            assert_eq!(s.doc.point_clouds, before, "{range}: the refused edit changed the cloud");
        }
        // The limit itself is a number a file holds.
        s.execute("pointcloud.edit", &json!({"cloud": id, "filters": [{"property": "layer", "range": [-1e9, 1e9]}]})).unwrap();
        let file = solidcraft_io::write_design_container(&s.doc).unwrap();
        assert!(solidcraft_io::read_design(&file).is_ok(), "a filter at the limit opens again");
        let _ = std::fs::remove_dir_all(d);
    }

    /// A set of values filters a label, so it lasts as long as the file names that property's
    /// values: left behind, it would make every later `pointcloud.edit` of the cloud refused.
    #[test]
    fn a_reload_drops_a_value_filter_when_the_file_stops_naming_the_values() {
        let d = dir("reload-names");
        let path = d.join("scan.ply");
        let write = |comment: &str| {
            let head = "ply\nformat ascii 1.0\n";
            let body = "element vertex 2\nproperty float x\nproperty float y\nproperty float z\nproperty int layer\nend_header\n0 0 0 0\n1 0 0 1\n";
            std::fs::write(&path, format!("{head}{comment}{body}")).unwrap();
        };
        write("comment layer: 0 first, 1 second\n");
        let mut s = Session::default();
        let id = s.execute("pointcloud.insert", &json!({"path": path})).unwrap()["cloud"].as_u64().unwrap();
        s.execute("pointcloud.edit", &json!({"cloud": id, "filters": [{"property": "layer", "values": [1]}]})).unwrap();

        // Still named: the filter stays.
        s.execute("pointcloud.reload", &json!({"cloud": id})).unwrap();
        assert_eq!(s.doc.point_clouds[0].filters.len(), 1);

        // The same property with no names: the filter goes, and the cloud can still be edited.
        write("");
        s.execute("pointcloud.reload", &json!({"cloud": id})).unwrap();
        assert!(s.doc.point_clouds[0].filters.is_empty());
        s.execute("pointcloud.edit", &json!({"cloud": id, "point_size": 4})).unwrap();
        let _ = std::fs::remove_dir_all(d);
    }

    /// A design may come from anyone, and on Windows only asking about `\\\\host\\share\\x` connects
    /// to that computer with the user's sign-in: the path is refused from its text, with no file
    /// call, until the server is allowed.
    #[test]
    fn a_reload_reaches_no_network_location_until_its_server_is_allowed() {
        use solidcraft_io::vfs::{allowing_hosts, file_calls};
        let d = dir("reload-network");
        let path = d.join("scan.ply");
        layered(&path, 3, false);
        let mut s = Session::default();
        let id = s.execute("pointcloud.insert", &json!({"path": path})).unwrap()["cloud"].as_u64().unwrap();
        for (crafted, says) in [(r"\\evil.example\share\scan.ply", "evil.example"), (r"\\.\pipe\scan.ply", "device")] {
            s.doc_mut().point_clouds[0].source = crafted.into();
            let (before, undo, calls) = (s.doc.point_clouds.clone(), s.undo.len(), file_calls());
            let e = s.execute("pointcloud.reload", &json!({"cloud": id})).unwrap_err().to_string();
            assert!(e.contains(says), "{e}");
            assert_eq!(file_calls(), calls, "{crafted}: nothing was asked of the disk or the network");
            assert_eq!((&s.doc.point_clouds, s.undo.len()), (&before, undo));
        }
        // Allowed, the read goes ahead (and fails here only because no such server answers).
        s.doc_mut().point_clouds[0].source = r"\\evil.example\share\scan.ply".into();
        let calls = file_calls();
        let allowed = allowing_hosts(&["evil.example".to_string()], || s.execute("pointcloud.reload", &json!({"cloud": id})));
        assert!(allowed.is_err());
        assert!(file_calls() > calls, "an allowed server is read");
        let _ = std::fs::remove_dir_all(d);
    }

    #[test]
    fn a_reload_reads_a_grown_file_whole_and_keeps_a_thinned_cloud_thinned() {
        let d = dir("reload-limit");
        let (whole, thin) = (d.join("whole.ply"), d.join("thin.ply"));
        layered(&whole, 4, false);
        layered(&thin, 100, false);
        let mut s = Session::default();
        s.execute("pointcloud.insert", &json!({"path": whole, "name": "Whole"})).unwrap();
        // One point in ten is the fewest strides that fit in 11: ten points, under the limit.
        s.execute("pointcloud.insert", &json!({"path": thin, "name": "Thin", "max_points": 11})).unwrap();
        let thinned = s.doc.point_clouds[1].clone();
        assert_eq!((thinned.len(), thinned.source_points), (10, 100));

        layered(&whole, 100, false);
        let r = s.execute("pointcloud.reload", &json!({"cloud": "Whole"})).unwrap();
        assert_eq!(r["points"].as_u64(), Some(100), "a file that grew is not cut to the count it had");

        // The same file reads as the very same points.
        s.execute("pointcloud.reload", &json!({"cloud": "Thin"})).unwrap();
        assert_eq!(s.doc.point_clouds[1].points, thinned.points);
        // A grown one, thinned under the same limit.
        layered(&thin, 500, false);
        let r = s.execute("pointcloud.reload", &json!({"cloud": "Thin"})).unwrap();
        assert_eq!(r["points"].as_u64(), Some(11));
        assert_eq!(s.doc.point_clouds[1].source_points, 500);
        let _ = std::fs::remove_dir_all(d);
    }

    #[test]
    fn a_reload_takes_no_unreadable_point_for_thinning() {
        let d = dir("reload-unreadable");
        // `count` points in a line, with the one at `far` out of range, so it cannot be read.
        let line = |count: usize, far: usize| -> Vec<[f32; 3]> { (0..count).map(|i| [if i == far { 1e30 } else { i as f32 }, 0.0, 0.0]).collect() };
        let whole = ply(&d, "whole.ply", &line(4, 1), false);
        let thin = ply(&d, "thin.ply", &line(100, 10), false);
        let mut s = Session::default();
        s.execute("pointcloud.insert", &json!({"path": whole, "name": "Whole"})).unwrap();
        s.execute("pointcloud.insert", &json!({"path": thin, "name": "Thin", "max_points": 10})).unwrap();
        let (kept_whole, kept_thin) = (s.doc.point_clouds[0].clone(), s.doc.point_clouds[1].clone());
        assert_eq!((kept_whole.len(), kept_whole.source_points), (3, 4));
        assert_eq!((kept_thin.len(), kept_thin.source_points), (9, 100));

        // The same files read as the very same points.
        s.execute("pointcloud.reload", &json!({"cloud": "Whole"})).unwrap();
        s.execute("pointcloud.reload", &json!({"cloud": "Thin"})).unwrap();
        assert_eq!(s.doc.point_clouds[0].points, kept_whole.points);
        assert_eq!(s.doc.point_clouds[1].points, kept_thin.points);

        // A file that grew comes in whole, not cut to the count it had.
        ply(&d, "whole.ply", &line(100, 1), false);
        let r = s.execute("pointcloud.reload", &json!({"cloud": "Whole"})).unwrap();
        assert_eq!(r["points"].as_u64(), Some(99));
        let _ = std::fs::remove_dir_all(d);
    }

    #[test]
    fn pcd_and_asc_scans_insert_reload_and_open_as_point_clouds() {
        let d = dir("pcd-asc");
        let pcd = d.join("lidar.pcd");
        let header = "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z rgb intensity\nSIZE 4 4 4 4 4\nTYPE F F F U F\n\
            COUNT 1 1 1 1 1\nWIDTH 3\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 3\nDATA ascii\n";
        std::fs::write(&pcd, format!("{header}0 0 0 16711680 5\n2 0 0 65280 6\n2 3 1.5 255 7\n")).unwrap();
        let asc = d.join("part.asc");
        std::fs::write(&asc, "0 0 0 255 0 0\n10 0 0 0 255 0\n").unwrap();
        let mut s = Session::default();
        let r = s.execute("pointcloud.insert", &json!({"path": pcd, "units": "m"})).unwrap();
        assert_eq!((r["name"].as_str(), r["points"].as_u64(), r["source_points"].as_u64()), (Some("lidar"), Some(3), Some(3)));
        assert_eq!(r["bounds"], json!([[0.0, 0.0, 0.0], [2000.0, 3000.0, 1500.0]]));
        assert_eq!(s.doc.point_clouds[0].colors.get(1), Some([0, 255, 0]));
        // A PCD field colours and filters the cloud, as a PLY file's property does.
        s.execute("pointcloud.edit", &json!({"cloud": "lidar", "color_by": "intensity", "filters": [{"property": "intensity", "range": [6, 7]}]}))
            .unwrap();
        let c = &s.doc.point_clouds[0];
        assert_eq!((c.color_by, c.color_property.as_deref(), c.filters.len()), (ColorBy::Property, Some("intensity"), 1));
        let r = s.execute("pointcloud.insert", &json!({"path": asc})).unwrap();
        assert_eq!((r["name"].as_str(), r["points"].as_u64()), (Some("part"), Some(2)));
        assert_eq!(s.doc.point_clouds[1].colors.get(1), Some([0, 255, 0]));
        assert_eq!(s.doc.point_clouds[1].world_point(1).map(|p| [p.x, p.y, p.z]), Some([10.0, 0.0, 0.0]));

        // A PCD file that changed is read again, and the cloud keeps its colouring and its filter.
        std::fs::write(&pcd, format!("{header}0 0 0 16711680 5\n2 0 0 65280 6\n4 0 0 255 7\n")).unwrap();
        let r = s.execute("pointcloud.reload", &json!({"cloud": "lidar"})).unwrap();
        assert_eq!(r["points"].as_u64(), Some(3));
        let c = &s.doc.point_clouds[0];
        assert_eq!(c.world_point(2).map(|p| [p.x, p.y, p.z]), Some([4000.0, 0.0, 0.0]));
        assert_eq!((c.color_by, c.color_property.as_deref(), c.filters.len()), (ColorBy::Property, Some("intensity"), 1));

        // Each file also opens as a design of its own.
        for path in [&pcd, &asc] {
            let mut opened = Session::default();
            opened.execute("doc.open", &json!({"path": path})).unwrap();
            assert_eq!(opened.doc.point_clouds.len(), 1, "{}", path.display());
        }
        // A LAS file is refused by its name, and the message names the files that are read.
        let refused = s.execute("pointcloud.insert", &json!({"path": d.join("scan.las")})).unwrap_err().to_string();
        assert!(refused.contains(".pcd") && refused.contains(".e57") && refused.contains(".asc"), "{refused}");
        let _ = std::fs::remove_dir_all(d);
    }

    /// An E57 file holding one scan of `points` (metres, as doubles), on one page of 1024 bytes.
    fn e57(points: &[[f64; 3]]) -> Vec<u8> {
        let crc = |data: &[u8]| {
            !data.iter().fold(!0u32, |mut c, &b| {
                c ^= u32::from(b);
                for _ in 0..8 {
                    c = if c & 1 == 1 { (c >> 1) ^ 0x82F6_3B78 } else { c >> 1 };
                }
                c
            })
        };
        // One packet: three runs, the x, the y and the z of every point.
        let mut packet = vec![1u8, 0, 0, 0, 3, 0];
        for _ in 0..3 {
            packet.extend(((points.len() * 8) as u16).to_le_bytes());
        }
        for k in 0..3 {
            points.iter().for_each(|p| packet.extend(p[k].to_le_bytes()));
        }
        while packet.len() % 4 != 0 {
            packet.push(0);
        }
        let n = (packet.len() - 1) as u16;
        packet[2..4].copy_from_slice(&n.to_le_bytes());
        // The header, then the section of points (at 48, its packet at 80), then the XML.
        let mut l = vec![0u8; 48];
        l.extend([1, 0, 0, 0, 0, 0, 0, 0]);
        l.extend((32 + packet.len() as u64).to_le_bytes());
        l.extend(80u64.to_le_bytes());
        l.extend(0u64.to_le_bytes());
        l.extend(packet);
        let xml = format!(
            "<e57Root type=\"Structure\"><data3D type=\"Vector\"><vectorChild type=\"Structure\"><points type=\"CompressedVector\" \
             fileOffset=\"48\" recordCount=\"{}\"><prototype type=\"Structure\"><cartesianX type=\"Float\"/><cartesianY type=\"Float\"/>\
             <cartesianZ type=\"Float\"/></prototype></points></vectorChild></data3D></e57Root>",
            points.len()
        );
        let at = l.len() as u64;
        l.extend(xml.as_bytes());
        assert!(l.len() <= 1020, "the test file fits on one page");
        l.resize(1020, 0);
        let mut h = b"ASTM-E57".to_vec();
        h.extend(1u32.to_le_bytes());
        h.extend(0u32.to_le_bytes());
        h.extend(1024u64.to_le_bytes());
        h.extend(at.to_le_bytes());
        h.extend((xml.len() as u64).to_le_bytes());
        h.extend(1024u64.to_le_bytes());
        l[..48].copy_from_slice(&h);
        let sum = crc(&l);
        l.extend(sum.to_be_bytes());
        l
    }

    #[test]
    fn a_y_up_scan_is_stood_up_on_insert_and_turned_back_in_edit() {
        let d = dir("up");
        let path = ply(&d, "phone.ply", &[[1.0, 2.0, 3.0], [4.0, 10.0, -6.0]], true);
        let at = |s: &Session, i: usize| s.doc.point_clouds[0].world_point(i).map(|p| [p.x, p.y, p.z]);
        let mut s = Session::default();
        // Y up: a quarter turn about X takes the file's Y to the design's Z.
        let r = s.execute("pointcloud.insert", &json!({"path": path, "up": "y"})).unwrap();
        let id = r["cloud"].as_u64().unwrap();
        assert_eq!(r["bounds"], json!([[1.0, -3.0, 2.0], [4.0, 6.0, 10.0]]));
        assert_eq!((at(&s, 0), at(&s, 1)), (Some([1.0, -3.0, 2.0]), Some([4.0, 6.0, 10.0])));
        assert_eq!(s.doc.point_clouds[0].colors.get(1), Some([1, 100, 200]), "the colours stay with their points");
        assert_eq!(s.execute("pointcloud.list", &json!({})).unwrap()["clouds"][0]["up"], "y");
        // Clicking a point finds it where it stands.
        let pick = |s: &mut Session, x: f64, y: f64| {
            s.execute("view.pick", &json!({"rays": [{"origin": [x, y, 50], "dir": [0, 0, -1]}], "cloud_radius": 0.5})).unwrap()["hits"][0].clone()
        };
        let hit = pick(&mut s, 4.0, 6.0);
        assert_eq!((hit["point_index"].as_u64(), &hit["point"]), (Some(1), &json!([4.0, 6.0, 10.0])));
        // The turn is in the cloud's own frame: a placement is kept through it, and Z up puts the
        // points back as the file has them.
        s.execute("pointcloud.edit", &json!({"cloud": id, "matrix": [1, 0, 0, 100, 0, 1, 0, 0, 0, 0, 1, 0]})).unwrap();
        assert_eq!(at(&s, 0), Some([101.0, -3.0, 2.0]));
        s.execute("pointcloud.edit", &json!({"cloud": id, "up": "z"})).unwrap();
        assert_eq!((at(&s, 0), at(&s, 1)), (Some([101.0, 2.0, 3.0]), Some([104.0, 10.0, -6.0])));
        // Turned back, clicking finds the point where it now is, and nothing where it stood.
        assert_eq!(pick(&mut s, 104.0, 10.0)["point"], json!([104.0, 10.0, -6.0]));
        assert_eq!(pick(&mut s, 104.0, 6.0), serde_json::Value::Null);
        let listed = s.execute("pointcloud.list", &json!({})).unwrap();
        assert_eq!((listed["clouds"][0]["up"].as_str(), listed["clouds"][0]["matrix"][3].as_f64()), (Some("z"), Some(100.0)));
        // With the units in one edit, then undone in one step.
        s.execute("pointcloud.edit", &json!({"cloud": id, "up": "y", "units": "cm"})).unwrap();
        assert_eq!(at(&s, 1), Some([140.0, 60.0, 100.0]));
        s.execute("edit.undo", &json!({})).unwrap();
        assert_eq!(at(&s, 1), Some([104.0, 10.0, -6.0]));
        // A reload reads the file as it has its points and stands them up again.
        s.execute("pointcloud.edit", &json!({"cloud": id, "up": "y"})).unwrap();
        let before = s.doc.point_clouds.clone();
        s.execute("pointcloud.reload", &json!({"cloud": id})).unwrap();
        assert_eq!(s.doc.point_clouds, before);
        // Saved with the design; a design that does not say reads as Z up.
        let opened = solidcraft_io::read_design(&solidcraft_io::write_design_container(&s.doc).unwrap()).unwrap();
        assert_eq!(opened.point_clouds, s.doc.point_clouds);
        s.execute("pointcloud.edit", &json!({"cloud": id, "up": "z"})).unwrap();
        let file = solidcraft_io::write_design_container(&s.doc).unwrap();
        assert_eq!(solidcraft_io::read_design(&file).unwrap().point_clouds[0].up, solidcraft_doc::point_cloud::Up::Z);
        // Centred after the turn: the middle of its base, as it stands, at the origin.
        let r = s.execute("pointcloud.insert", &json!({"path": path, "up": "y", "center": true})).unwrap();
        assert_eq!(r["bounds"], json!([[-1.5, -4.5, 0.0], [1.5, 4.5, 8.0]]));
        let _ = std::fs::remove_dir_all(d);
    }

    #[test]
    fn an_e57_scan_is_read_in_metres_unless_another_unit_is_given() {
        let d = dir("e57");
        let path = d.join("site.e57");
        std::fs::write(&path, e57(&[[0.0, 0.0, 0.0], [1.5, 2.0, -0.25]])).unwrap();
        let mut s = Session::default();
        let r = s.execute("pointcloud.insert", &json!({"path": path})).unwrap();
        assert_eq!((r["name"].as_str(), r["points"].as_u64()), (Some("site"), Some(2)));
        assert_eq!(r["bounds"], json!([[0.0, 0.0, -250.0], [1500.0, 2000.0, 0.0]]));
        assert_eq!(s.doc.point_clouds[0].units, "m");
        // Another unit given is the file's unit.
        let r = s.execute("pointcloud.insert", &json!({"path": path, "units": "mm"})).unwrap();
        assert_eq!(r["bounds"], json!([[0.0, 0.0, -0.25], [1.5, 2.0, 0.0]]));
        // Read again, the cloud stays in metres.
        std::fs::write(&path, e57(&[[0.0, 0.0, 0.0], [3.0, 0.0, 0.0], [0.0, 1.0, 0.0]])).unwrap();
        let r = s.execute("pointcloud.reload", &json!({"cloud": "site"})).unwrap();
        assert_eq!(r["points"].as_u64(), Some(3));
        assert_eq!(s.doc.point_clouds[0].world_point(1).map(|p| [p.x, p.y, p.z]), Some([3000.0, 0.0, 0.0]));
        // The file also opens as a design of its own, in metres.
        let mut opened = Session::default();
        opened.execute("doc.open", &json!({"path": path})).unwrap();
        assert_eq!(opened.doc.point_clouds[0].units, "m");
        let _ = std::fs::remove_dir_all(d);
    }

    #[test]
    fn hostile_point_cloud_params_never_panic() {
        let d = dir("hostile");
        let path = ply(&d, "p.ply", &[[0.0, 0.0, 0.0], [1.0, 1.0, 1.0]], false);
        let bad = d.join("bad.ply");
        std::fs::write(
            &bad,
            b"ply\nformat binary_little_endian 1.0\nelement vertex 99999999999\nproperty float x\nproperty float y\nproperty float z\nend_header\n",
        )
        .unwrap();
        let mut s = Session::default();
        for p in [
            json!({}),
            json!({"path": ""}),
            json!({"path": d.join("missing.ply").to_string_lossy()}),
            json!({"path": bad.to_string_lossy()}),
            json!({"path": d.join("a.stl").to_string_lossy()}),
            json!({"path": path, "units": "parsec"}),
            json!({"path": path, "up": "x"}),
            json!({"path": path, "up": "Y-up"}),
            json!({"path": path, "up": 1}),
            json!({"path": path, "units": 3}),
            json!({"path": path, "max_points": 0}),
            json!({"path": path, "max_points": -5}),
            json!({"path": path, "max_points": 1e30}),
            json!({"path": path, "point_size": 1e9}),
            json!({"path": path, "point_size": "big"}),
            json!({"path": path, "color": [2, 0, 0]}),
            json!({"path": path, "color": "red"}),
            json!({"path": path, "color_by": "rainbow"}),
            json!({"path": path, "height_range": [5, 1]}),
            json!({"path": path, "height_range": [0, "x"]}),
            json!({"path": path, "height_range": [0, 1e12]}),
        ] {
            assert!(s.execute("pointcloud.insert", &p).is_err(), "{p}");
        }
        assert!(s.doc.point_clouds.is_empty());
        let id = s.execute("pointcloud.insert", &json!({"path": path})).unwrap()["cloud"].as_u64().unwrap();
        for p in [
            json!({}),
            json!({"cloud": 999}),
            json!({"cloud": [1]}),
            json!({"cloud": id, "matrix": [2, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0]}),
            json!({"cloud": id, "matrix": "x"}),
            json!({"cloud": id, "units": "km"}),
            json!({"cloud": id, "up": "-z"}),
            json!({"cloud": id, "up": true}),
            json!({"cloud": id, "point_size": -1}),
        ] {
            assert!(s.execute("pointcloud.edit", &p).is_err(), "{p}");
        }
        assert!(s.execute("pointcloud.delete", &json!({"cloud": "nope"})).is_err());
        for p in [json!({}), json!({"cloud": 999}), json!({"cloud": [1]})] {
            assert!(s.execute("pointcloud.reload", &p).is_err(), "{p}");
        }
        // A cloud from a design saved before it remembered its file, or naming a file not a scan.
        let source = s.doc.point_clouds[0].source.clone();
        for hostile in ["", bad.to_str().unwrap(), d.to_str().unwrap()] {
            s.doc_mut().point_clouds[0].source = hostile.into();
            let before = s.doc.point_clouds.clone();
            assert!(s.execute("pointcloud.reload", &json!({"cloud": id})).is_err(), "{hostile}");
            assert_eq!(s.doc.point_clouds, before);
        }
        s.doc_mut().point_clouds[0].source = source;
        // Scaled out of range: refused, and the cloud is as it was.
        let far = ply(&d, "far.ply", &[[2e6, 0.0, 0.0], [2e6, 1.0, 0.0]], false);
        let far = s.execute("pointcloud.insert", &json!({"path": far})).unwrap()["cloud"].as_u64().unwrap();
        let before = s.doc.point_clouds.clone();
        assert!(s.execute("pointcloud.edit", &json!({"cloud": far, "units": "m"})).is_err());
        assert_eq!(s.doc.point_clouds, before);
        let _ = std::fs::remove_dir_all(d);
    }

    #[test]
    fn a_merge_takes_the_points_a_filter_hides() {
        let d = std::env::temp_dir().join(format!("solidcraft-merge-hidden-{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        let path = d.join("a.xyz");
        std::fs::write(&path, "0 0 0\n10 0 0\n20 0 0\n").unwrap();
        let mut s = Session::default();
        let a = s.execute("pointcloud.insert", &json!({"path": path, "units": "mm", "center": false})).unwrap()["cloud"].clone();
        let b = s.execute("pointcloud.insert", &json!({"path": path, "units": "mm", "center": false})).unwrap()["cloud"].clone();
        s.execute("pointcloud.edit", &json!({"cloud": a, "filters": [{"property": "x", "range": [0, 5]}]})).unwrap();
        let out = s.execute("pointcloud.merge", &json!({"clouds": [a, b], "keep_originals": false})).unwrap();
        assert_eq!(out["points"], 6, "{out}");
        assert_eq!(s.doc.point_clouds.len(), 1);
        std::fs::remove_dir_all(&d).ok();
    }
}
