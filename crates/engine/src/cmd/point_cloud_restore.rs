//! `pointcloud.restore`: put the clouds that moved since a checkpoint back where it had them, as
//! one edit that leaves everything else as it is now. What a move discards (the colours by
//! deviation) comes back with the placement.

use serde_json::Value;

use crate::params::bad;
use crate::schema::point_cloud::PointCloudRestoreResult;
use crate::{EngineError, Result, Session};

const CMD: &str = "pointcloud.restore";

pub(super) fn restore(s: &mut Session, p: &Value) -> Result<Value> {
    let id = p.get("checkpoint").and_then(Value::as_u64).ok_or_else(|| bad(CMD, "`checkpoint` is required"))?;
    let then = s
        .checkpoints
        .iter()
        .find(|c| c.id == id && c.document_id == s.document_id)
        .map(|c| c.doc.clone())
        .ok_or_else(|| bad(CMD, format!("this design has no checkpoint {id}")))?;
    // The placement goes back whatever was done to the points since.
    let moved: Vec<_> =
        then.point_clouds.iter().filter(|old| s.doc.point_clouds.iter().any(|c| c.id == old.id && c.transform != old.transform)).collect();
    // A cloud that was moved and is gone since cannot be put back.
    let unrestored: Vec<String> = then
        .point_clouds
        .iter()
        .filter(|old| !s.doc.point_clouds.iter().any(|c| c.id == old.id))
        .filter(|old| {
            let last = s.undo.iter().rev().find_map(|step| step.doc.point_clouds.iter().find(|c| c.id == old.id));
            last.is_some_and(|c| c.transform != old.transform)
        })
        .map(|old| old.name.clone())
        .collect();
    let mut restored = Vec::new();
    if !moved.is_empty() {
        for cloud in &mut s.doc_mut().point_clouds {
            let Some(old) = moved.iter().find(|old| old.id == cloud.id) else { continue };
            cloud.transform = old.transform;
            // The move dropped the colours by deviation: they are of the place restored, and of
            // the points it had there.
            let same_points = cloud.len() == old.len() && cloud.units == old.units && cloud.up == old.up;
            if same_points && old.complex.deviation.is_some() && cloud.complex.deviation.is_none() {
                cloud.complex = old.complex.clone();
                cloud.color_by = old.color_by;
                cloud.color_property.clone_from(&old.color_property);
                cloud.height_range = old.height_range;
                cloud.filters.clone_from(&old.filters);
            }
            restored.push(cloud.name.clone());
        }
    }
    serde_json::to_value(PointCloudRestoreResult { restored, unrestored, param_warnings: Vec::new() }).map_err(|e| EngineError::Other(e.to_string()))
}

#[cfg(test)]
#[path = "point_cloud_restore_tests.rs"]
mod tests;
