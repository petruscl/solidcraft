//! Contract and result types for `pointcloud.align_to_body` in `cmd/point_cloud_align.rs`.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

use super::types::IdOrName;

/// Move a point cloud so that it fits a body's surfaces, starting from where it is now. Only the
/// cloud moves. With `faces` (datum alignment) only the points that belong to those faces guide
/// the fit, so what differs elsewhere does not pull the cloud; without them (best fit) every
/// point near the body does.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PointCloudAlignToBodyParams {
    /// The point cloud to move, by id or name.
    pub cloud: IdOrName,
    /// The body to fit to, by name: a body with exact faces.
    pub body: String,
    /// The datum faces, by index as `model.faces` lists them. Default: none, a best fit.
    #[serde(default)]
    pub faces: Option<Vec<u64>>,
    /// The distance that counts as within tolerance in the report, in mm (default 0.1).
    #[serde(default)]
    pub tolerance: Option<f64>,
    /// Points farther from the body than this do not guide the fit, in mm (default 5).
    #[serde(default)]
    pub max_distance: Option<f64>,
    /// The most fitting steps (default 40).
    #[serde(default)]
    pub iterations: Option<u64>,
    /// The most cloud points used, spread evenly over the cloud (default 6000).
    #[serde(default)]
    pub samples: Option<u64>,
}

/// What `pointcloud.align_to_body` returns.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PointCloudAlignToBodyResult {
    /// `best_fit` or `datum`.
    pub mode: String,
    /// Whether the cloud was moved: it is not when no placement fits better than the one it had.
    pub moved: bool,
    /// Fitting steps taken.
    pub iterations: usize,
    /// Points that guided the last step.
    pub points_used: usize,
    /// Of the six ways a rigid body can move, how many the points used held.
    pub constrained_dof: usize,
    /// RMS distance in mm before and after, over the points compared: all sampled points for a
    /// best fit, the datum points for a datum alignment. A distance counts at most as
    /// `max_distance`.
    pub rms_before_mm: f64,
    pub rms_after_mm: f64,
    /// The share of those points within `tolerance`, before and after.
    pub within_before: f64,
    pub within_after: f64,
    /// The share of all sampled points within `tolerance` of any face, before and after.
    pub part_within_before: f64,
    pub part_within_after: f64,
    /// In a datum alignment, the sampled points on a datum face where the fit started and where
    /// it ended. The datum distances above compare the latter.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub datum_points_before: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub datum_points_after: Option<usize>,
    /// How far the cloud's middle moved (mm) and by what angle it turned (degrees).
    pub moved_mm: f64,
    pub turned_deg: f64,
    pub warnings: Vec<String>,
    /// In the warn parameter-check mode: what the call's parameters got wrong.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_warnings: Vec<String>,
}
