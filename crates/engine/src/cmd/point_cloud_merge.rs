//! What `pointcloud.merge` can carry over from its sources: the point properties all of them have.

use solidcraft_doc::point_cloud::{Column, DEVIATION, DEVIATION_STATE, Floats, Names, On, PointCloud};

pub(super) struct Shared {
    /// The properties the merged cloud keeps, without their values. Normals are not among them.
    pub columns: Vec<Column>,
    pub names: Vec<Names>,
    /// Every source has normals, whatever their files called them.
    pub normals: bool,
    /// What at least one source has and the merged cloud will not.
    pub discarded: Vec<String>,
}

pub(super) fn shared(parts: &[&PointCloud]) -> Shared {
    let normals = parts.iter().all(|c| c.complex.normal_columns().is_some());
    let mut columns: Vec<Column> = Vec::new();
    let mut discarded = Vec::new();
    let mut seen: Vec<&str> = Vec::new();
    for c in parts {
        let normal = c.complex.normal_columns();
        for (i, column) in c.complex.columns.iter().enumerate() {
            let name = column.name.as_str();
            if column.on != On::Point || normal.is_some_and(|at| at.contains(&i)) || seen.contains(&name) {
                continue;
            }
            seen.push(name);
            // Distances to a body are of the source cloud's own coloring; they are computed anew.
            if name == DEVIATION || name == DEVIATION_STATE {
                continue;
            }
            let each: Vec<_> = parts.iter().filter_map(|c| c.complex.column(name, On::Point)).collect();
            if each.len() == parts.len() {
                let integer = each.iter().all(|c| c.integer);
                columns.push(Column { name: name.to_string(), on: On::Point, integer, values: Floats::default() });
            } else {
                discarded.push(name.to_string());
            }
        }
    }
    let mut names = Vec::new();
    for column in &columns {
        let of = |c: &&PointCloud| c.complex.names.iter().find(|n| n.property == column.name).cloned();
        let each: Vec<Option<Names>> = parts.iter().map(of).collect();
        if each.iter().all(Option::is_none) {
            continue;
        }
        match each.first().cloned().flatten() {
            Some(first) if column.integer && each.iter().all(|n| n.as_ref() == Some(&first)) => names.push(first),
            _ => discarded.push(format!("value names of {}", column.name)),
        }
    }
    if !normals && parts.iter().any(|c| c.complex.normal_columns().is_some()) {
        discarded.insert(0, "normals".to_string());
    }
    if parts.iter().any(|c| c.complex.deviation.is_some() || c.complex.column(DEVIATION, On::Point).is_some()) {
        discarded.push("deviation coloring".to_string());
    }
    Shared { columns, names, normals, discarded }
}
