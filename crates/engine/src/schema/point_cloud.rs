//! Contracts and result types for the commands in `cmd/point_cloud.rs` that have them.

use std::borrow::Cow;

use schemars::{JsonSchema, Schema, SchemaGenerator, json_schema};
use serde::de::Error as _;
use serde::{Deserialize, Deserializer, Serialize};
use serde_json::{Map, Value};
use solidcraft_doc::ids::ObjectId;
use solidcraft_doc::point_cloud::{Filter, MAX_COORD, MAX_FILTERS, MAX_NAMES, POINT_SIZE};

use super::check::whole;
use super::component::{MatrixParam, MatrixTolerance, refusal};
use super::file::{CloudUnits, MaxPoints, OpenPath};
use super::types::IdOrName;

/// The up axis of a point cloud file.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "lowercase")]
pub enum CloudUp {
    /// Z up, as the design is.
    Z,
    /// Y up, as many scanners and phone scanning apps write.
    Y,
}

/// Insert a point cloud: the points of a `.ply`, `.pcd`, `.e57`, `.xyz`, `.pts` or `.asc` file
/// join the design as a reference to model from. They are drawn as points and never become a body;
/// a PLY's red, green and blue, a PCD's packed `rgb` or an E57 file's colours become the cloud's
/// colours, the other properties of a PLY or PCD and an E57 file's intensity can colour and filter
/// the points, every scan of an E57 file is read and moved by its pose, and a PLY's edge and face
/// elements become segments and triangles.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PointCloudInsertParams {
    /// The file to read: a `.ply`, `.pcd`, `.e57`, `.xyz`, `.pts` or `.asc` file. Any other file
    /// is refused.
    pub path: OpenPath,
    /// The cloud's name in the design. Default: the file's name without its extension, with
    /// ` (2)` and so on added when another cloud already has that name.
    #[serde(default)]
    pub name: Option<String>,
    /// The file's length unit: the points are scaled from the unit they came in as to mm.
    /// Default: mm, and m for an E57 file (the format is always in metres).
    #[serde(default)]
    pub units: Option<CloudUnits>,
    /// The file's up axis: `y` turns the points a quarter turn about X so the file's Y is the
    /// design's Z, for a scan written with Y up. Default: z (the points as the file has them).
    #[serde(default)]
    pub up: Option<CloudUp>,
    /// The most points kept; a file with more is thinned evenly. Default: 5000000.
    #[serde(default)]
    pub max_points: Option<MaxPoints>,
    /// `true` moves the cloud so the middle of its base sits at the origin. Default: false.
    #[serde(default)]
    pub center: Option<bool>,
    /// The size of a point on screen, in pixels. Default: 2.
    #[serde(default)]
    pub point_size: Option<CloudPointSize>,
    /// How the points are coloured. Default: the file's colours.
    #[serde(default)]
    pub color_by: Option<CloudColorBy>,
    /// The one colour of every point. Given on its own it colours the points with it; `null`
    /// means the file's colours.
    #[serde(default, deserialize_with = "color_or_file")]
    #[schemars(schema_with = "color_schema")]
    pub color: Option<Option<CloudColor>>,
    /// The range the colour ramp runs between. `null` works the range out.
    #[serde(default, deserialize_with = "range_or_auto")]
    #[schemars(schema_with = "range_schema")]
    pub color_range: Option<Option<CloudRange>>,
    /// The same as `color_range`, which is read first when both are given.
    #[serde(default, deserialize_with = "range_or_auto")]
    #[schemars(schema_with = "range_schema")]
    pub height_range: Option<Option<CloudRange>>,
    /// Which elements are shown: only what every filter keeps. `null` means no filters.
    #[serde(default, deserialize_with = "filters_or_default")]
    #[schemars(with = "CloudFilters")]
    pub filters: Option<Option<CloudFilters>>,
}

/// What `pointcloud.insert` returns.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PointCloudInsertResult {
    /// The cloud's id.
    #[schemars(with = "u64")]
    pub cloud: ObjectId,
    /// Its name in the design.
    pub name: String,
    /// How many points it has.
    pub points: usize,
    /// How many segments it has.
    pub segments: usize,
    /// How many triangles it has.
    pub triangles: usize,
    /// How many points the file had (more than `points` when the cloud was thinned coming in).
    pub source_points: u64,
    /// The box round the cloud in the design, `[[x, y, z], [x, y, z]]` in mm; null for no points.
    pub bounds: Option<[[f64; 3]; 2]>,
    /// What could not be read from the file, or was thinned out of it.
    pub warnings: Vec<String>,
    /// What the file does not carry: `normals` and `colors`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub missing: Vec<String>,
    /// In the warn parameter-check mode: what the call's parameters got wrong.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_warnings: Vec<String>,
}

/// Edit a point cloud: its name, whether it is drawn, the size of its points, how they are
/// coloured and which of them are shown. A key left out keeps what the cloud has; the points
/// themselves change only with `units`, which scales them, `up`, which turns them, and `matrix`,
/// which moves them.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PointCloudEditParams {
    /// The point cloud, by id or name.
    pub cloud: IdOrName,
    /// Its new name. Another cloud may not already have it.
    #[serde(default)]
    pub name: Option<String>,
    /// Whether it is drawn.
    #[serde(default)]
    pub visible: Option<bool>,
    /// The size of a point on screen, in pixels.
    #[serde(default)]
    pub point_size: Option<CloudPointSize>,
    /// How the points are coloured.
    #[serde(default)]
    pub color_by: Option<CloudColorBy>,
    /// The one colour of every point. Given on its own it colours the points with it; `null`
    /// means the file's colours.
    #[serde(default, deserialize_with = "color_or_file")]
    #[schemars(schema_with = "color_schema")]
    pub color: Option<Option<CloudColor>>,
    /// The range the colour ramp runs between. `null` works the range out.
    #[serde(default, deserialize_with = "range_or_auto")]
    #[schemars(schema_with = "range_schema")]
    pub color_range: Option<Option<CloudRange>>,
    /// The same as `color_range`, which is read first when both are given.
    #[serde(default, deserialize_with = "range_or_auto")]
    #[schemars(schema_with = "range_schema")]
    pub height_range: Option<Option<CloudRange>>,
    /// The file's length unit: the points are scaled from the unit they were read as to this one.
    #[serde(default)]
    pub units: Option<CloudUnits>,
    /// The file's up axis: the points are turned from the axis they were read with to this one,
    /// in the cloud's own frame, so its placement is kept.
    #[serde(default)]
    pub up: Option<CloudUp>,
    /// Where the cloud sits: a rigid row-major 3×4 or 4×4 matrix, as `occurrence.move` takes it.
    /// `null` leaves the placement as it is.
    #[serde(default)]
    pub matrix: Option<MatrixParam>,
    /// With `matrix`: the largest accepted |RᵀR − I| per entry. Default: 1e-9. Read only with it.
    #[serde(default)]
    pub tolerance: Option<MatrixTolerance>,
    /// Which elements are shown: only what every filter keeps. `null` removes the cloud's filters.
    #[serde(default, deserialize_with = "filters_or_default")]
    #[schemars(with = "CloudFilters")]
    pub filters: Option<Option<CloudFilters>>,
}

/// What `pointcloud.restore` takes.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PointCloudRestoreParams {
    /// The checkpoint that has the placements to go back to.
    pub checkpoint: u64,
}

/// What `pointcloud.restore` returns.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PointCloudRestoreResult {
    /// The clouds that were put back, by name.
    pub restored: Vec<String>,
    /// The clouds that moved and are gone since, so cannot be put back.
    pub unrestored: Vec<String>,
    /// In the warn parameter-check mode: what the call's parameters got wrong.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_warnings: Vec<String>,
}

/// What `pointcloud.edit` returns.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PointCloudEditResult {
    /// The cloud that was edited, by id.
    #[schemars(with = "u64")]
    pub cloud: ObjectId,
    /// The cloud moved, so its colors by deviation were removed.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub deviation_removed: bool,
    /// In the warn parameter-check mode: what the call's parameters got wrong.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_warnings: Vec<String>,
}

/// The size of a point on screen, in pixels: a number within the range the design draws at.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CloudPointSize(pub f64);

impl<'de> Deserialize<'de> for CloudPointSize {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        match Value::deserialize(d)?.as_f64() {
            Some(size) if size.is_finite() && POINT_SIZE.contains(&size) => Ok(CloudPointSize(size)),
            _ => Err(D::Error::custom(format!("must be a number of pixels from {} to {}", POINT_SIZE.start(), POINT_SIZE.end()))),
        }
    }
}

impl JsonSchema for CloudPointSize {
    fn schema_name() -> Cow<'static, str> {
        "CloudPointSize".into()
    }
    fn json_schema(_: &mut SchemaGenerator) -> Schema {
        json_schema!({
            "description": "A point's size on screen, in pixels.",
            "type": "number",
            "minimum": POINT_SIZE.start(),
            "maximum": POINT_SIZE.end()
        })
    }
}

/// How a cloud's points are coloured: the file's colours, one colour, a ramp by height, or a ramp
/// or palette by any property of the file. Any text that is not one of the three words is taken
/// as a property's name, so the schema can only name the three.
#[derive(Clone, Debug, PartialEq)]
pub struct CloudColorBy(pub String);

impl<'de> Deserialize<'de> for CloudColorBy {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        match Value::deserialize(d)? {
            Value::String(name) => Ok(CloudColorBy(name)),
            _ => Err(D::Error::custom("must be file, single, height or a property's name")),
        }
    }
}

impl JsonSchema for CloudColorBy {
    fn schema_name() -> Cow<'static, str> {
        "CloudColorBy".into()
    }
    fn json_schema(_: &mut SchemaGenerator) -> Schema {
        json_schema!({
            "description": "`file` (the file's colours), `single` (one colour), `height` (a ramp by height, blue low to red high) or a property's name (a ramp over its values, or a palette for whole numbers). Any other text is a property's name; the cloud must have it.",
            "type": "string"
        })
    }
}

/// One colour for every point: `[r, g, b]`, each from 0 to 1.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CloudColor(pub [f32; 3]);

impl<'de> Deserialize<'de> for CloudColor {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        match Value::deserialize(d)? {
            Value::Array(a) if a.len() == 3 => {
                let color: Option<Vec<f32>> = a.iter().map(|v| v.as_f64().filter(|x| (0.0..=1.0).contains(x)).map(|x| x as f32)).collect();
                match color.as_deref() {
                    Some(&[r, g, b]) => Ok(CloudColor([r, g, b])),
                    _ => Err(D::Error::custom("must be [r, g, b] with each from 0 to 1")),
                }
            }
            _ => Err(D::Error::custom("must be [r, g, b] with each from 0 to 1, or null")),
        }
    }
}

impl JsonSchema for CloudColor {
    fn schema_name() -> Cow<'static, str> {
        "CloudColor".into()
    }
    fn json_schema(_: &mut SchemaGenerator) -> Schema {
        json_schema!({
            "description": "A colour as [r, g, b], each from 0 to 1.",
            "type": "array",
            "items": {"type": "number", "minimum": 0, "maximum": 1},
            "minItems": 3,
            "maxItems": 3
        })
    }
}

/// `color` as the handler reads it: absent, `null` for the file's colours, or a colour.
fn color_or_file<'de, D: Deserializer<'de>>(d: D) -> Result<Option<Option<CloudColor>>, D::Error> {
    Option::<CloudColor>::deserialize(d).map(Some)
}

fn color_schema(generator: &mut SchemaGenerator) -> Schema {
    let color = generator.subschema_for::<CloudColor>();
    json_schema!({
        "description": "One colour for every point, `[r, g, b]` with each from 0 to 1. `null` means the file's colours.",
        "anyOf": [color, {"type": "null"}]
    })
}

/// The range a colour ramp runs between: `[low, high]`, lowest first, both within the design's
/// coordinates. The handler's message names both keys, so it is given whole.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CloudRange(pub [f64; 2]);

impl<'de> Deserialize<'de> for CloudRange {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        let refuse = || D::Error::custom(whole("`height_range` (or `color_range`) must be [low, high], lowest first, or null"));
        match Value::deserialize(d)? {
            Value::Array(a) => match a.iter().map(Value::as_f64).collect::<Option<Vec<f64>>>().as_deref() {
                Some(&[low, high]) if low.is_finite() && high.is_finite() && low < high && low.abs() <= MAX_COORD && high.abs() <= MAX_COORD => {
                    Ok(CloudRange([low, high]))
                }
                _ => Err(refuse()),
            },
            _ => Err(refuse()),
        }
    }
}

impl JsonSchema for CloudRange {
    fn schema_name() -> Cow<'static, str> {
        "CloudRange".into()
    }
    fn json_schema(_: &mut SchemaGenerator) -> Schema {
        json_schema!({
            "description": "A range as [low, high], lowest first, each end a finite coordinate within 1e9.",
            "type": "array",
            "items": {"type": "number"},
            "minItems": 2,
            "maxItems": 2
        })
    }
}

/// `color_range` and `height_range` as the handler reads them: absent, `null` for the automatic
/// range, or a range.
fn range_or_auto<'de, D: Deserializer<'de>>(d: D) -> Result<Option<Option<CloudRange>>, D::Error> {
    Option::<CloudRange>::deserialize(d).map(Some)
}

fn range_schema(generator: &mut SchemaGenerator) -> Schema {
    let range = generator.subschema_for::<CloudRange>();
    json_schema!({
        "description": "The range the colour ramp runs between, `[low, high]` lowest first: design Z in mm by height, the property's values by a property. `null` works it out: all but the lowest and highest 2 % of the points by height, or the values the property takes over what the filters keep.",
        "anyOf": [range, {"type": "null"}]
    })
}

/// Which elements of a cloud are shown: only what every filter keeps. Read by the handler's own
/// reader, so a filter means exactly what it means there.
#[derive(Clone, Debug, PartialEq)]
pub struct CloudFilters(pub Vec<Filter>);

impl<'de> Deserialize<'de> for CloudFilters {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        let mut given = Map::new();
        given.insert("filters".to_string(), Value::deserialize(d)?);
        // The key is always there, so the reader never answers `None`; a cloud with no filters is
        // an empty list, which is what `null` means.
        match crate::cmd::point_cloud_filters(&Value::Object(given), "") {
            Ok(Some(keep)) => Ok(CloudFilters(keep)),
            Ok(None) => Ok(CloudFilters(Vec::new())),
            Err(e) => Err(D::Error::custom(whole(refusal(e)))),
        }
    }
}

/// `filters` as the handlers read it: absent (`None`), `null` for none (`Some(None)`), or a list
/// of filters (`Some(Some(_))`).
fn filters_or_default<'de, D: Deserializer<'de>>(d: D) -> Result<Option<Option<CloudFilters>>, D::Error> {
    Option::<CloudFilters>::deserialize(d).map(Some)
}

impl JsonSchema for CloudFilters {
    fn schema_name() -> Cow<'static, str> {
        "CloudFilters".into()
    }
    fn json_schema(generator: &mut SchemaGenerator) -> Schema {
        let filter = generator.subschema_for::<PointCloudFilter>();
        json_schema!({
            "description": format!(
                "At most {MAX_FILTERS} filters, each {{property, range: [low, high]}} (both ends included) or {{property, values: [whole numbers]}} for a property with named values, at most {MAX_NAMES} of them. The cloud must have the property. `null` means no filters."
            ),
            "anyOf": [
                {"type": "array", "items": filter, "maxItems": MAX_FILTERS},
                {"type": "null"}
            ]
        })
    }
}

/// Read a point cloud's file again from where it was inserted. The points, colours, segments,
/// triangles and properties are replaced; the name, placement, units, point size and colouring
/// are kept, and so are the filters on properties the file still has. The file is read under the
/// limit the cloud was inserted with, so a file that grew is thinned only past that limit.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PointCloudReloadParams {
    /// The point cloud, by id or name.
    pub cloud: IdOrName,
}

/// What `pointcloud.reload` returns.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PointCloudReloadResult {
    /// The cloud's id.
    #[schemars(with = "u64")]
    pub cloud: ObjectId,
    /// How many points it has now.
    pub points: usize,
    /// How many segments it has now.
    pub segments: usize,
    /// How many triangles it has now.
    pub triangles: usize,
    /// What could not be read from the file, or was thinned out of it.
    pub warnings: Vec<String>,
}

/// Delete a point cloud. Its file is left where it is; only the design forgets the cloud.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PointCloudDeleteParams {
    /// The point cloud, by id or name.
    pub cloud: IdOrName,
}

/// What `pointcloud.delete` returns.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PointCloudDeleteResult {
    /// The cloud that was deleted, by id.
    #[schemars(with = "u64")]
    pub deleted: ObjectId,
    /// In the warn parameter-check mode: what the call's parameters got wrong.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_warnings: Vec<String>,
}

/// `pointcloud.list` takes no parameters.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PointCloudListParams {}

/// The shape `pointcloud.fit_feature` fits.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "lowercase")]
pub enum CloudFitKind {
    Plane,
    Circle,
    Cylinder,
}

/// Which points the fit leaves out: one of the four.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct CloudFitOutliers {
    /// Farther from the shape than this many robust standard deviations (1.4826 times the median
    /// distance), 1 to 10.
    pub sigma: Option<f64>,
    /// This share of the points, the farthest, 0 to 0.5.
    pub ratio: Option<f64>,
    /// Farther from the shape than this (mm).
    pub distance: Option<f64>,
    /// `true`: every point is fitted.
    pub none: Option<bool>,
}

/// A direction the fit is guided by.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct CloudFitAxis {
    /// The axis of a cylinder, the normal of a plane or of a circle's plane.
    pub direction: [f64; 3],
    /// `true`: the fit keeps the direction as given; default false: it starts from it.
    pub fixed: Option<bool>,
}

/// A plane given by numbers, in the design.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct CloudFitPlaneValues {
    pub normal: [f64; 3],
    /// A point of the plane (mm). Default: the middle of the points.
    pub origin: Option<[f64; 3]>,
}

/// The plane a circle is seen in.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(untagged)]
pub enum CloudFitPlane {
    /// `XY`, `XZ`, `YZ`, or a construction plane by name or id.
    Named(IdOrName),
    Given(CloudFitPlaneValues),
}

/// Where the points of a circle lie on the feature.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "lowercase")]
pub enum CloudFitSampling {
    /// On the circle itself: the wall of a hole or of a pin.
    Wall,
    /// On the face around a hole or on the end of a pin: the circle is its boundary.
    Edge,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "lowercase")]
pub enum CloudFitSide {
    Auto,
    Hole,
    Pin,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "lowercase")]
pub enum CloudFitElement {
    Plane,
    Sketch,
    Point,
    Axis,
}

/// `true` for the kind's own element, or the element by name.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(untagged)]
pub enum CloudFitCreate {
    Flag(bool),
    Element(CloudFitElement),
}

/// Parameters of `pointcloud.fit_feature`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PointCloudFitFeatureParams {
    pub kind: CloudFitKind,
    /// The clouds to take points from, by id or name. Default: every shown cloud.
    pub clouds: Option<Vec<IdOrName>>,
    /// Two opposite corners of a box in the design (mm): the shown points in it are fitted,
    /// instead of the selected ones.
    #[serde(rename = "box")]
    pub area_box: Option<[[f64; 3]; 2]>,
    /// Default: `{"sigma": 3}`.
    pub outliers: Option<CloudFitOutliers>,
    pub axis: Option<CloudFitAxis>,
    /// Circle only: the plane it lies in. Default: estimated from the points.
    pub plane: Option<CloudFitPlane>,
    /// Circle only. Default: wall.
    pub sampling: Option<CloudFitSampling>,
    /// Circle only: with `thickness`, only the points of a slab about the plane moved this far
    /// (mm) along its normal.
    pub offset: Option<f64>,
    /// Circle only: the thickness (mm) of that slab.
    pub thickness: Option<f64>,
    /// Circle and cylinder: whether it is a hole or a pin. Default: auto, told by the normals
    /// when the points have them.
    pub side: Option<CloudFitSide>,
    /// Also color the points by their distance to the fitted shape.
    pub color: Option<bool>,
    /// Also make the element in the design.
    pub create: Option<CloudFitCreate>,
}

#[derive(Debug, Serialize, JsonSchema)]
pub struct CloudFitPlaneResult {
    pub origin: [f64; 3],
    pub normal: [f64; 3],
    pub x_dir: [f64; 3],
    /// The fitted points' length along `x_dir` and width across it (mm).
    pub size: [f64; 2],
}

#[derive(Debug, Serialize, JsonSchema)]
pub struct CloudFitCircleResult {
    pub center: [f64; 3],
    pub normal: [f64; 3],
    pub radius: f64,
    pub diameter: f64,
    /// given, axis, fitted (the plane of the points) or cylinder (the axis of their wall).
    pub plane_source: String,
    /// The standard error of the normal, when it was taken from the points (degrees).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub normal_std_error_deg: Option<f64>,
}

#[derive(Debug, Serialize, JsonSchema)]
pub struct CloudFitCylinderResult {
    /// The point of the axis at the middle of the points used.
    pub point: [f64; 3],
    pub direction: [f64; 3],
    pub radius: f64,
    pub diameter: f64,
    /// The points used reach from `start` to `end` along the axis.
    pub length: f64,
    pub start: [f64; 3],
    pub end: [f64; 3],
    /// The standard error of the direction, when it was fitted (degrees).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub direction_std_error_deg: Option<f64>,
}

/// The element made in the design.
#[derive(Debug, Serialize, JsonSchema)]
pub struct CloudFitCreated {
    pub element: String,
    pub name: String,
}

/// What `pointcloud.fit_feature` returns. Errors are of the fit (the distances of the points from
/// the shape), not a measurement uncertainty.
#[derive(Debug, Default, Serialize, JsonSchema)]
pub struct PointCloudFitFeatureResult {
    pub kind: String,
    /// The points given to the fit: selected, or in the box (and in the slab).
    pub points: usize,
    /// Edge sampling: the boundary points found, which are what is fitted.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub boundary_points: Option<usize>,
    pub points_used: usize,
    pub points_discarded: usize,
    /// none, sigma, ratio or distance, and its value.
    pub outliers: String,
    pub outlier_value: f64,
    pub rms_mm: f64,
    /// The largest distance of a used point.
    pub max_error_mm: f64,
    /// Signed distances of the used points: along a plane's normal, outward from a circle or
    /// cylinder.
    pub residual_p1_mm: f64,
    pub residual_p99_mm: f64,
    pub residual_min_mm: f64,
    pub residual_max_mm: f64,
    /// Where the lowest and the highest are.
    pub min_point: [f64; 3],
    pub max_point: [f64; 3],
    #[serde(skip_serializing_if = "Option::is_none")]
    pub plane: Option<CloudFitPlaneResult>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub circle: Option<CloudFitCircleResult>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cylinder: Option<CloudFitCylinderResult>,
    /// The smallest arc about the axis that holds the used points (degrees).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub covered_angle_deg: Option<f64>,
    /// The standard errors the points' scatter gives the radius and the center (mm).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub radius_std_error_mm: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub center_std_error_mm: Option<f64>,
    /// How much radial noise moves the radius, 1 for a whole circle.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub radius_noise_factor: Option<f64>,
    /// hole, pin or unknown.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub side: Option<String>,
    /// The median distance from a point to its nearest neighbor (mm).
    pub point_spacing_mm: f64,
    /// The radius and place of the shape are poorly pinned down: see `warnings`.
    pub unstable: bool,
    pub warnings: Vec<String>,
    /// Whether the points were colored by their distance to the shape.
    pub colored: bool,
    /// Filters on the distances shown before, removed with them by `color`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub filters_removed: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub created: Option<CloudFitCreated>,
}

/// Parameters of `pointcloud.trim`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PointCloudTrimParams {
    /// The cloud: its id or name.
    pub cloud: IdOrName,
    /// Row-major 4x4 view-projection, design mm to normalized device coordinates.
    pub view: [f64; 16],
    /// The outline's corners in normalized device coordinates, 3 to 2000.
    pub polygon: Vec<[f64; 2]>,
    /// Keep what is inside the outline instead of erasing it.
    pub keep: Option<bool>,
    /// The points inside move to a new cloud of this name instead of being erased.
    pub into: Option<String>,
}

/// Parameters of `pointcloud.select`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PointCloudSelectParams {
    /// Empty the selection.
    pub clear: Option<bool>,
    /// Row-major 4x4 view-projection, design mm to normalized device coordinates.
    pub view: Option<[f64; 16]>,
    /// The outline's corners in normalized device coordinates, 3 to 2000.
    pub polygon: Option<Vec<[f64; 2]>>,
    /// Two opposite corners of a box in the design (mm), instead of an outline.
    #[serde(rename = "box")]
    pub area_box: Option<[[f64; 3]; 2]>,
    /// The clouds to pick from, by id or name. Default: every shown one.
    pub clouds: Option<Vec<IdOrName>>,
    /// replace, add, subtract or invert. Default: replace.
    pub op: Option<String>,
    /// Only the points of the front surface in `view`, else as the window shows them.
    pub visible_only: Option<bool>,
    /// A brush stroke in normalized device coordinates, 1 to 4000 places, with `view`, `radius`
    /// and `size`.
    pub path: Option<Vec<[f64; 2]>>,
    /// The brush's radius in pixels, 0.5 to 500.
    pub radius: Option<f64>,
    /// The width and height in pixels of the view `path` was drawn in.
    pub size: Option<[f64; 2]>,
    /// The points whose property has a value in `range` or one of `values`.
    pub property: Option<String>,
    /// [low, high], with `property`.
    pub range: Option<[f64; 2]>,
    /// Whole numbers, with `property`.
    pub values: Option<Vec<i32>>,
    /// The points the clouds' filters keep, in the clouds that have filters.
    pub shown: Option<bool>,
}

/// The points selected in one cloud.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PointCloudSelected {
    /// The cloud's id.
    #[schemars(with = "u64")]
    pub cloud: ObjectId,
    pub selected: usize,
}

/// What `pointcloud.select` returns.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PointCloudSelectResult {
    /// Points selected in all.
    pub selected: usize,
    pub clouds: Vec<PointCloudSelected>,
    /// In the warn parameter-check mode: what the call's parameters got wrong.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_warnings: Vec<String>,
}

/// Parameters of `pointcloud.apply_selection`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PointCloudApplySelectionParams {
    /// erase, keep or split.
    pub action: String,
}

/// What `pointcloud.apply_selection` returns.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PointCloudApplySelectionResult {
    /// Points that were selected.
    pub points: usize,
    /// Points that left the design's clouds.
    #[serde(default)]
    pub erased: usize,
    /// The clouds a split made.
    #[schemars(with = "Vec<u64>")]
    pub new_clouds: Vec<ObjectId>,
    /// Points a filter hides that stayed in their cloud, since a filter only hides: with `keep`
    /// the ones not selected, with `erase` the selected ones.
    #[serde(default)]
    pub hidden_kept: usize,
    /// Selected points a filter hides that `split` moved with the others.
    #[serde(default)]
    pub hidden_moved: usize,
    /// Hidden clouds with selected points: they were left as they are.
    #[serde(default)]
    pub hidden_clouds: Vec<String>,
    /// In the warn parameter-check mode: what the call's parameters got wrong.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_warnings: Vec<String>,
}

/// Parameters of `pointcloud.denoise`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PointCloudDenoiseParams {
    /// The cloud: its id or name.
    pub cloud: IdOrName,
    /// How many nearest points each is judged by, 4 to 64. Default: 16.
    pub neighbors: Option<u64>,
    /// Standard deviations over the mean distance that make a point noise, 0.5 to 10. Default: 2.
    pub sigma: Option<f64>,
    /// neighbors or plane. Default: neighbors.
    pub method: Option<String>,
    /// With `plane`: the neighborhood a point is judged in, mm. 0 or absent: from the measured
    /// noise.
    pub radius: Option<f64>,
    /// With `plane`: the farthest a point may lie from the surface, mm. 0 or absent: three times
    /// the measured noise.
    pub max_error: Option<f64>,
    /// Erase nothing, select what would be erased.
    pub preview: Option<bool>,
    /// With `preview`: only the points of the front surface.
    pub visible_only: Option<bool>,
    /// Row-major 4x4 view-projection, for `visible_only`.
    pub view: Option<[f64; 16]>,
}

/// What `pointcloud.denoise` returns.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PointCloudDenoiseResult {
    /// The cloud's id.
    #[schemars(with = "u64")]
    pub cloud: ObjectId,
    /// Points erased.
    pub removed: usize,
    /// Points left.
    pub points: usize,
    /// Points selected by a preview.
    pub selected: usize,
    /// Points off the plane of their neighbors that stayed, being on a face of an edge or corner.
    pub spared: usize,
    /// Points left alone for want of a surface to judge them by: too few neighbors, neighbors no
    /// surface explains, or two faces closer than the points resolve.
    pub unjudged: usize,
    /// Points a filter hides, all of which stayed.
    #[serde(default)]
    pub hidden_kept: usize,
    /// The measured noise, mm (standard deviation), with `plane`.
    pub noise: Option<f64>,
    /// The radius used, mm, with `plane`.
    pub radius: Option<f64>,
    /// The farthest a point could lie from the surface, mm, with `plane`.
    pub max_error: Option<f64>,
    /// In the warn parameter-check mode: what the call's parameters got wrong.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_warnings: Vec<String>,
}

/// Parameters of `pointcloud.components`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PointCloudComponentsParams {
    /// The clouds, by id or name. Default: every shown one.
    pub clouds: Option<Vec<IdOrName>>,
    /// Points within this of one another are one piece, mm. Default: three point spacings.
    pub gap: Option<f64>,
    /// Select the piece of this point: {cloud, point_index} or [x, y, z].
    pub seed: Option<Value>,
    /// Several pieces, one after another, from one grouping: [{cloud, point_index, op?} or
    /// {at: [x, y, z], op?}], op replace, add (the default) or subtract.
    pub seeds: Option<Vec<Value>>,
    /// Select all but the largest piece of each cloud.
    pub except_largest: Option<bool>,
    /// Select the pieces of fewer points than this.
    pub smaller_than: Option<u64>,
    /// replace, add or subtract. Default: replace.
    pub op: Option<String>,
    /// Select only the points of the front surface.
    pub visible_only: Option<bool>,
    /// Row-major 4x4 view-projection, for `visible_only`.
    pub view: Option<[f64; 16]>,
}

/// One piece of a cloud.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PointCloudPiece {
    /// The cloud's id.
    #[schemars(with = "u64")]
    pub cloud: ObjectId,
    pub points: usize,
    /// The box round it in the design, [[x, y, z], [x, y, z]] in mm.
    pub bounds: [[f64; 3]; 2],
}

/// What `pointcloud.components` returns.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PointCloudComponentsResult {
    /// The gap used, mm.
    pub gap: f64,
    /// The gap suggested from the point spacing, mm.
    pub suggested_gap: f64,
    /// How many pieces there are.
    pub total: usize,
    /// The largest pieces, at most 200.
    pub pieces: Vec<PointCloudPiece>,
    /// Points selected in all.
    pub selected: usize,
    /// In the warn parameter-check mode: what the call's parameters got wrong.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_warnings: Vec<String>,
}

/// What `pointcloud.trim` and `pointcloud.denoise` return.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PointCloudTrimResult {
    /// The cloud's id.
    #[schemars(with = "u64")]
    pub cloud: ObjectId,
    /// Points erased.
    pub removed: usize,
    /// Points left.
    pub points: usize,
    /// The cloud `into` made.
    #[serde(skip_serializing_if = "Option::is_none")]
    #[schemars(with = "Option<u64>")]
    pub new_cloud: Option<ObjectId>,
    /// In the warn parameter-check mode: what the call's parameters got wrong.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_warnings: Vec<String>,
}

/// Parameters of `pointcloud.merge`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PointCloudMergeParams {
    /// Two or more clouds, by id or name.
    pub clouds: Vec<IdOrName>,
    /// The new cloud's name. Default: Merged.
    pub name: Option<String>,
    /// Keep the merged clouds in the design, hidden. Default: true. False removes them.
    pub keep_originals: Option<bool>,
}

/// What `pointcloud.merge` returns.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PointCloudMergeResult {
    /// The new cloud's id.
    #[schemars(with = "u64")]
    pub cloud: ObjectId,
    /// Its points.
    pub points: usize,
    /// Per-point properties of the sources that the new cloud does not have (colors, normals,
    /// property names, value names, deviation coloring), empty when nothing was lost. The sources
    /// keep theirs.
    pub discarded: Vec<String>,
    /// In the warn parameter-check mode: what the call's parameters got wrong.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_warnings: Vec<String>,
    /// Whether the merged clouds are still in the design, hidden.
    pub originals_kept: bool,
    /// What was wrong with a source and what was done about it: normals that had not been turned
    /// with the up axis, corrected in the new cloud, or that could not be confirmed.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub warnings: Vec<String>,
}

/// Parameters of `pointcloud.reorder`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PointCloudReorderParams {
    /// The clouds to move, by id or name. They keep the order they have among themselves.
    pub clouds: Vec<IdOrName>,
    /// The cloud they go before. Default, or null: the end of the list.
    pub before: Option<IdOrName>,
}

/// What `pointcloud.reorder` returns.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PointCloudReorderResult {
    /// Every cloud's id in the order they are now listed.
    #[schemars(with = "Vec<u64>")]
    pub order: Vec<ObjectId>,
    /// Whether the order changed. Nothing else about a cloud ever does.
    pub changed: bool,
    /// In the warn parameter-check mode: what the call's parameters got wrong.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_warnings: Vec<String>,
}

/// Parameters of `pointcloud.normals`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PointCloudNormalsParams {
    /// The clouds, by id or name.
    pub clouds: Vec<IdOrName>,
    /// The neighbourhood a normal is fitted to, in mm. Default: each point's 16 nearest.
    pub radius: Option<f64>,
    /// Compute anew for clouds that already have normals. Default: false.
    pub recompute: Option<bool>,
    /// Turn neighbouring normals to the same side, outward or up. Default: true.
    pub orient: Option<bool>,
    /// Point the normals the other way. Default: false.
    pub flip: Option<bool>,
}

/// What `pointcloud.normals` did to one cloud.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PointCloudNormals {
    /// The cloud's id.
    #[schemars(with = "u64")]
    pub cloud: ObjectId,
    pub name: String,
    /// `computed`, `kept` (it had normals), `corrected` (they had not been turned with the up
    /// axis), `flipped`, or `unconfirmed` (kept, but they could not be checked against the points).
    pub action: String,
    pub points: usize,
    /// The neighbourhood used in mm: the median distance to the farthest of each point's
    /// neighbours. With a given radius, that radius, or less where the limit of 48 neighbours
    /// shortens it for half the points or more. Only when computed.
    pub radius: Option<f64>,
    /// The share of the points that got a normal, 0 to 1. Only when computed.
    pub computed: Option<f64>,
    /// The share of the points whose side was told, outward or up, 0 to 1: not those without a
    /// normal, nor groups too flat to have an outside that stand on edge. 0 without `orient`.
    /// Only when computed.
    pub oriented: Option<f64>,
    /// Groups of points with no link between them, each oriented on its own. Only when computed
    /// with `orient`.
    pub groups: Option<usize>,
    /// Points with too few neighbors for a normal; theirs is zero. Only when computed.
    pub without_normal: Option<usize>,
}

/// What `pointcloud.normals` returns.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PointCloudNormalsResult {
    pub clouds: Vec<PointCloudNormals>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub warnings: Vec<String>,
    /// In the warn parameter-check mode: what the call's parameters got wrong.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_warnings: Vec<String>,
}

/// Parameters of `pointcloud.sample`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PointCloudSampleParams {
    /// The cloud: its id or name.
    pub cloud: IdOrName,
    /// The most points returned, 1 to 10000. Default: 5000.
    pub max: Option<u64>,
}

/// What `pointcloud.sample` returns.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PointCloudSampleResult {
    /// The cloud's id.
    #[schemars(with = "u64")]
    pub cloud: ObjectId,
    /// How many points the cloud's filters keep.
    pub kept: usize,
    /// World points in mm, spread evenly over the kept ones.
    pub points: Vec<[f64; 3]>,
    /// In the warn parameter-check mode: what the call's parameters got wrong.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_warnings: Vec<String>,
}

/// What `pointcloud.list` returns.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PointCloudListResult {
    /// Every point cloud in the design.
    pub clouds: Vec<PointCloudInfo>,
    /// In the warn parameter-check mode: what the call's parameters got wrong.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_warnings: Vec<String>,
}

/// One point cloud, as the design keeps it.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PointCloudInfo {
    /// The cloud's id.
    #[schemars(with = "u64")]
    pub cloud: ObjectId,
    /// Its name in the design.
    pub name: String,
    /// The file it was read from (its name only).
    pub file: String,
    /// The path `pointcloud.reload` reads it again from; empty when the file was not kept.
    pub source: String,
    /// How many points it has now.
    pub points: usize,
    /// How many segments it has.
    pub segments: usize,
    /// How many triangles it has.
    pub triangles: usize,
    /// How many points the file had (more than `points` when the cloud was thinned coming in).
    pub source_points: u64,
    /// The file's length unit: `mm`, `cm`, `m`, `in` or `ft`.
    pub units: String,
    /// The file's up axis the points were turned from: `z` or `y`.
    pub up: String,
    /// Whether it is drawn.
    pub visible: bool,
    /// Size of a point on screen (pixels).
    pub point_size: f64,
    /// How the points are coloured: `file`, `single`, `height` or a property's name.
    pub color_by: String,
    /// The one colour of every point, with `color_by: single`; null means the plain one.
    pub color: Option<[f32; 3]>,
    /// Whether the file carries a colour of each point.
    pub colored: bool,
    /// The properties the file carries, the point coordinates first.
    pub properties: Vec<PointCloudProperty>,
    /// The filters on its properties: only what every filter keeps is shown.
    pub filters: Vec<PointCloudFilter>,
    /// The colour ramp's range now, exact over what the filters keep; null when it is not a ramp.
    pub color_range: Option<[f64; 2]>,
    /// The ramp's own range, or the automatic one by height; null when it is worked out.
    pub height_range: Option<[f64; 2]>,
    /// Whether the ramp's range is worked out from the points.
    pub height_auto: bool,
    /// The box round the cloud in the design, `[[x, y, z], [x, y, z]]` in mm; null for no points.
    pub bounds: Option<[[f64; 3]; 2]>,
    /// Where the cloud sits: a rigid row-major 3×4 matrix, 12 numbers, row by row.
    pub matrix: Vec<f64>,
}

/// One property a point cloud's file carries.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PointCloudProperty {
    /// Its name; `x`, `y` and `z` are the coordinates of each point in the design.
    pub name: String,
    /// Whether its values are whole numbers, which a colour ramp takes as a palette.
    pub integer: bool,
    /// Its smallest and largest value, the coordinates in the design; null when it has no values.
    pub span: Option<[f64; 2]>,
    /// The names of whole-number values, `[number, name]`, as the file gives them; null when it
    /// gives none.
    pub names: Option<Vec<(i32, String)>>,
}

/// A filter on one of a point cloud's properties.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PointCloudFilter {
    /// The property it filters.
    pub property: String,
    #[serde(flatten)]
    pub keep: PointCloudFilterKeeps,
}

/// The values a filter keeps.
#[derive(Debug, Serialize, JsonSchema)]
#[serde(untagged)]
pub enum PointCloudFilterKeeps {
    /// Whose value lies in the range, both ends included.
    Range { range: [f64; 2] },
    /// Which are one of these whole numbers, for a property with named values.
    Values { values: Vec<i32> },
}

/// Parameters of `pointcloud.export`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PointCloudExportParams {
    /// The file to write; its extension picks the format: .ply, .e57, .pcd, .xyz, .pts or .asc.
    pub path: String,
    /// The clouds to write, by id or name. Default: every visible cloud.
    pub clouds: Option<Vec<IdOrName>>,
    /// One file per cloud, named after `path` and the cloud. Default: false, all in one file.
    pub separate: Option<bool>,
    /// The file's length unit. Default: mm, and m for E57, which is always in metres.
    pub units: Option<CloudUnits>,
    /// Replace files that are already there. Default: false.
    pub overwrite: Option<bool>,
    /// Write a PLY file as text (`format ascii`) instead of binary. PLY only. Default: false.
    pub text: Option<bool>,
}

/// One file `pointcloud.export` wrote.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PointCloudExportedFile {
    pub path: String,
    /// The clouds in it, by name.
    pub clouds: Vec<String>,
    pub points: usize,
}

/// What `pointcloud.export` returns.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PointCloudExportResult {
    pub files: Vec<PointCloudExportedFile>,
    /// The length unit of the files.
    pub units: String,
    /// What the clouds have and the files do not, empty when nothing was lost.
    pub not_stored: Vec<String>,
    /// Normals that had not been turned with the up axis (written corrected) or that could not be
    /// confirmed against the points.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub warnings: Vec<String>,
    /// In the warn parameter-check mode: what the call's parameters got wrong.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_warnings: Vec<String>,
}
