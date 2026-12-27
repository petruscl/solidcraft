//! `pointcloud.reorder`: the order of the clouds in the design, which is the order the Browser,
//! the lists and the forms show them in. Nothing else about a cloud changes.

use serde_json::Value;
use solidcraft_doc::ids::ObjectId;

use crate::params::bad;
use crate::schema::point_cloud::PointCloudReorderResult;
use crate::{EngineError, Result, Session};

const CMD: &str = "pointcloud.reorder";

pub(super) fn reorder(s: &mut Session, p: &Value) -> Result<Value> {
    let wanted = p.get("clouds").and_then(Value::as_array).filter(|a| !a.is_empty()).ok_or_else(|| bad(CMD, "`clouds` must name at least one"))?;
    let id_of = |cloud: &Value| -> Result<ObjectId> {
        let i = super::find(s, &serde_json::json!({ "cloud": cloud }), CMD)?;
        s.doc.point_clouds.get(i).map(|c| c.id).ok_or_else(|| bad(CMD, "point cloud"))
    };
    let mut moved: Vec<ObjectId> = Vec::new();
    for cloud in wanted {
        let id = id_of(cloud)?;
        if !moved.contains(&id) {
            moved.push(id);
        }
    }
    let before = match p.get("before").filter(|v| !v.is_null()) {
        None => None,
        Some(cloud) => Some(id_of(cloud)?),
    };
    if before.is_some_and(|b| moved.contains(&b)) {
        return Err(bad(CMD, "`before` names one of the clouds being moved"));
    }
    let was: Vec<ObjectId> = s.doc.point_clouds.iter().map(|c| c.id).collect();
    // The moved clouds keep the order they have among themselves, whatever order they were named in.
    let mut order: Vec<ObjectId> = was.iter().copied().filter(|id| !moved.contains(id)).collect();
    let at = before.and_then(|b| order.iter().position(|id| *id == b)).unwrap_or(order.len());
    for (k, id) in was.iter().copied().filter(|id| moved.contains(id)).enumerate() {
        order.insert(at + k, id);
    }
    let changed = order != was;
    if changed {
        let clouds = &mut s.doc_mut().point_clouds;
        clouds.sort_by_key(|c| order.iter().position(|id| *id == c.id));
    }
    serde_json::to_value(PointCloudReorderResult { order, changed, param_warnings: Vec::new() }).map_err(|e| EngineError::Other(e.to_string()))
}

#[cfg(test)]
#[path = "point_cloud_reorder_tests.rs"]
mod tests;
