//! `pointcloud.align_to_body`: a point cloud fitted to a body's surfaces, moving only the cloud.
//!
//! Each step takes the exact closest point of every sampled cloud point on the body and that
//! point's exact face and normal, and solves the rigid move that brings the points onto the
//! tangent planes there (point to plane ICP). A point beyond a face's edge is left out, since the
//! normal there says nothing about where the cloud should go. A direction the points do not hold
//! (one flat datum leaves three) is not moved in. The new placement is kept only when it fits
//! better than the one the cloud had.

use cad_geom::det::DetMath;
use cad_values::Vec3;
use serde_json::Value;
use solidcraft_doc::mat_mul;

use super::CommandSpec;
use super::point_cloud_deviation::{clear_deviation_colors, face_list, number};
use super::point_cloud_fit::{FEWEST, fit};
use crate::params::bad;
use crate::schema::point_cloud_align::{PointCloudAlignToBodyParams, PointCloudAlignToBodyResult};
use crate::schema::{TypedContract, output_schema_for};
use crate::{EngineError, Result, Session};

const CONTRACT: TypedContract<PointCloudAlignToBodyParams> = TypedContract::new();

pub static COMMANDS: &[CommandSpec] =
    &[CommandSpec::new("pointcloud.align_to_body", "Align Cloud to Body", crate::checked!("pointcloud.align_to_body", align))
        .icon("compare")
        .contract(&CONTRACT)
        .output(output_schema_for::<PointCloudAlignToBodyResult>)
        .params(
            "cloud: id or name; body: body name (not a mesh body); faces?: [face index] (datum faces; default every face, a best fit); \
             tolerance?: mm (default 0.1); max_distance?: mm (default 5); iterations? (default 40); samples? (default 6000) → mode, moved, \
             rms_before_mm, rms_after_mm, within_before, within_after, part_within_before, part_within_after, constrained_dof; \
             starts from the cloud's placement, moves only the cloud, one undo step",
        )];

/// The default number of points used.
const SAMPLES: f64 = 6000.0;
/// The default number of fitting steps.
const ITERATIONS: f64 = 40.0;

fn align(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "pointcloud.align_to_body";
    let tolerance = number(cmd, p, "tolerance", 0.1, 0.0001..=1000.0)?;
    let max_distance = number(cmd, p, "max_distance", 5.0, 0.001..=1000.0)?;
    let iterations = number(cmd, p, "iterations", ITERATIONS, 1.0..=200.0)? as usize;
    let samples = number(cmd, p, "samples", SAMPLES, 6.0..=200_000.0)? as usize;
    let ci = super::point_cloud::find(s, p, cmd)?;
    let body_name = match p.get("body") {
        Some(Value::String(n)) => n.clone(),
        _ => return Err(bad(cmd, "`body` must be a body name")),
    };
    let st = s.world_state()?;
    let model = st.body(&body_name).ok_or_else(|| bad(cmd, format!("no body `{body_name}`")))?;
    let body = &model.body;
    if body.is_mesh() || body.face_count() == 0 {
        return Err(bad(cmd, format!("`{body_name}` has no exact faces to fit to")));
    }
    let datum = face_list(cmd, p, body.face_count())?;

    let cloud = s.doc.point_clouds.get(ci).ok_or_else(|| bad(cmd, "point cloud"))?;
    let step = cloud.len().div_ceil(samples).max(1);
    let points: Vec<Vec3> = (0..cloud.len())
        .step_by(step)
        .filter_map(|i| cloud.world_point(i))
        .filter(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
        .collect();
    if points.len() < FEWEST {
        return Err(bad(cmd, format!("the cloud must have at least {FEWEST} points")));
    }
    let found = fit(&points, body, datum.as_deref(), max_distance, tolerance, iterations).map_err(|e| bad(cmd, e))?;
    let (total, moved, middle) = (found.total, found.moved, found.middle);

    let mut warnings = Vec::new();
    if found.held < 6 {
        warnings.push(format!("the points used hold {} of the 6 motions: the cloud was not moved in the others", found.held));
    }
    if !moved {
        warnings.push("no placement found fits better than the current one, so the cloud was not moved".to_string());
    } else if !found.settled {
        warnings.push(format!("the fit was still changing after {} steps: run it again", found.iterations));
    }
    let mode = if datum.is_some() { "datum" } else { "best_fit" };

    let (mut moved_mm, mut turned_deg) = (0.0, 0.0);
    if moved {
        let to = total.apply(middle);
        moved_mm = ((to.x - middle.x).det_powi(2) + (to.y - middle.y).det_powi(2) + (to.z - middle.z).det_powi(2)).sqrt();
        let trace = total.r[0][0] + total.r[1][1] + total.r[2][2];
        turned_deg = ((trace - 1.0) * 0.5).clamp(-1.0, 1.0).det_acos().to_degrees();
        let mut cloud = s.doc.point_clouds.get(ci).ok_or_else(|| bad(cmd, "point cloud"))?.clone();
        // A placement is stored by columns.
        let mut step = [[0.0; 4]; 4];
        for (col, values) in step.iter_mut().enumerate() {
            for (row, value) in values.iter_mut().enumerate() {
                *value = match (row, col) {
                    (0..3, 0..3) => total.r[row][col],
                    (0..3, 3) => total.t[row],
                    (3, 3) => 1.0,
                    _ => 0.0,
                };
            }
        }
        cloud.transform = mat_mul(&step, &cloud.transform);
        if clear_deviation_colors(&mut cloud) {
            warnings.push("the cloud moved, so its colors by deviation were removed: color it again".to_string());
        }
        cloud.check()?;
        let slot = s.doc_mut().point_clouds.get_mut(ci).ok_or_else(|| bad(cmd, "point cloud"))?;
        *slot = cloud;
    }
    let out = PointCloudAlignToBodyResult {
        mode: mode.to_string(),
        moved,
        iterations: found.iterations,
        points_used: found.used,
        constrained_dof: found.held,
        rms_before_mm: found.before.0,
        rms_after_mm: found.after.0,
        within_before: found.before.1,
        within_after: found.after.1,
        part_within_before: found.part_within.0,
        part_within_after: found.part_within.1,
        datum_points_before: found.datum_points.map(|n| n.0),
        datum_points_after: found.datum_points.map(|n| n.1),
        moved_mm,
        turned_deg,
        warnings,
        param_warnings: Vec::new(),
    };
    serde_json::to_value(out).map_err(|e| EngineError::Other(e.to_string()))
}

#[cfg(test)]
#[path = "point_cloud_align_tests.rs"]
mod tests;
