//! Point clouds written for other programs: binary PLY and PCD, E57, and text (XYZ, ASC and
//! PTS). Positions are what the caller gives, in the unit it chose; nothing here scales or
//! places them. Each format says what it could not store.

use std::fmt::Write as _;

use solidcraft_doc::point_cloud::{Column, Names, On};

use crate::{IoError, Result};

/// One cloud to write. Every per-point slice has one value per point.
#[derive(Clone, Debug, Default)]
pub struct CloudData {
    pub name: String,
    pub positions: Vec<[f64; 3]>,
    pub normals: Option<Vec<[f32; 3]>>,
    pub colors: Option<Vec<[u8; 3]>>,
    /// Further named numbers, on points, segments or triangles. Normals are not among them.
    pub columns: Vec<Column>,
    pub names: Vec<Names>,
    /// Point indices, two per segment.
    pub segments: Vec<u32>,
    /// Point indices, three per triangle.
    pub triangles: Vec<u32>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CloudFormat {
    Ply,
    E57,
    Pcd,
    Xyz,
    Asc,
    Pts,
}

impl CloudFormat {
    pub const ALL: [CloudFormat; 6] = [Self::Ply, Self::E57, Self::Pcd, Self::Xyz, Self::Pts, Self::Asc];

    pub fn extension(self) -> &'static str {
        match self {
            Self::Ply => "ply",
            Self::E57 => "e57",
            Self::Pcd => "pcd",
            Self::Xyz => "xyz",
            Self::Asc => "asc",
            Self::Pts => "pts",
        }
    }

    /// The format a file name's extension names.
    pub fn of_path(path: &str) -> Option<CloudFormat> {
        let extension = std::path::Path::new(path).extension()?.to_str()?;
        Self::ALL.into_iter().find(|f| f.extension().eq_ignore_ascii_case(extension))
    }
}

/// The largest coordinate (in the file's unit) a PCD keeps as a 4-byte float, which readers of
/// PCD expect: past it a 4-byte float is coarser than a thousandth of the unit.
const PCD_SINGLE_LIMIT: f64 = 8192.0;

/// Points between two calls of a [`Step`].
pub const STEP_POINTS: usize = 16_384;

/// Called while a file is built, with the points written so far: an error stops the writing.
pub type Step<'a> = &'a mut dyn FnMut(usize) -> Result<()>;

/// The file of `clouds`, and what of them the format does not hold. E57 keeps each cloud as a
/// scan; the other formats take one cloud.
pub fn write_point_cloud(clouds: &[CloudData], format: CloudFormat) -> Result<(Vec<u8>, Vec<String>)> {
    write_point_cloud_in_steps(clouds, format, &mut |_| Ok(()))
}

/// [`write_point_cloud`], calling `step` as it goes.
pub fn write_point_cloud_in_steps(clouds: &[CloudData], format: CloudFormat, step: Step) -> Result<(Vec<u8>, Vec<String>)> {
    let mut lost = Vec::new();
    for cloud in clouds {
        check(cloud)?;
        not_stored(cloud, format, &mut lost);
    }
    let bytes = match (format, clouds) {
        (CloudFormat::E57, _) => crate::e57::write_e57(clouds, step)?,
        (CloudFormat::Ply, [cloud]) => ply(cloud, false, step)?,
        (CloudFormat::Pcd, [cloud]) => write_pcd(cloud, step)?,
        (CloudFormat::Xyz | CloudFormat::Asc, [cloud]) => write_text(cloud, step)?,
        (CloudFormat::Pts, [cloud]) => write_pts(cloud, step)?,
        _ => return Err(IoError::Invalid(format!("a .{} file holds one cloud", format.extension()))),
    };
    Ok((bytes, lost))
}

/// A PLY file of `cloud` in text (`format ascii`), for programs and people that read no binary
/// one. It holds what the binary PLY holds.
pub fn write_ply_text(cloud: &CloudData) -> Result<Vec<u8>> {
    write_ply_text_in_steps(cloud, &mut |_| Ok(()))
}

/// [`write_ply_text`], calling `step` as it goes.
pub fn write_ply_text_in_steps(cloud: &CloudData, step: Step) -> Result<Vec<u8>> {
    check(cloud)?;
    ply(cloud, true, step)
}

/// Calls `step` before the element `i` of a list, every [`STEP_POINTS`], with `points` written.
fn stepped(step: &mut Step, i: usize, points: usize) -> Result<()> {
    if i.is_multiple_of(STEP_POINTS) {
        step(points)?;
    }
    Ok(())
}

fn check(c: &CloudData) -> Result<()> {
    let n = c.positions.len();
    let points = u32::try_from(n).map_err(|_| IoError::Invalid("too many points".into()))?;
    let whole = c.normals.as_ref().is_none_or(|v| v.len() == n)
        && c.colors.as_ref().is_none_or(|v| v.len() == n)
        && c.columns.iter().all(|k| {
            k.values.0.len()
                == match k.on {
                    On::Point => n,
                    On::Segment => c.segments.len() / 2,
                    On::Triangle => c.triangles.len() / 3,
                }
        });
    if !whole || !c.segments.len().is_multiple_of(2) || !c.triangles.len().is_multiple_of(3) {
        return Err(IoError::Invalid("the cloud's properties do not match its points".into()));
    }
    if c.segments.iter().chain(&c.triangles).any(|i| *i >= points) {
        return Err(IoError::Invalid("an index names a missing point".into()));
    }
    Ok(())
}

fn not_stored(c: &CloudData, format: CloudFormat, lost: &mut Vec<String>) {
    let mut add = |what: String| {
        if !lost.contains(&what) {
            lost.push(what);
        }
    };
    if format == CloudFormat::Ply {
        return;
    }
    if !c.segments.is_empty() {
        add("segments".into());
    }
    if !c.triangles.is_empty() {
        add("triangles".into());
    }
    if format == CloudFormat::Pts && c.normals.is_some() {
        add("normals".into());
    }
    for k in c.columns.iter().filter(|k| k.on == On::Point) {
        let kept = match format {
            CloudFormat::Pcd => true,
            _ => k.name == "intensity",
        };
        if !kept {
            add(format!("property {}", k.name));
        }
    }
    if !c.names.is_empty() {
        add("value names".into());
    }
}

fn reserve(n: usize) -> Result<Vec<u8>> {
    let mut out = Vec::new();
    out.try_reserve(n).map_err(|_| IoError::Invalid("the file is too large to hold in memory".into()))?;
    Ok(out)
}

/// A property name as one word, as PLY and PCD headers need.
fn word(name: &str) -> String {
    let w: String = name.chars().take(128).map(|c| if c.is_whitespace() || c.is_control() { '_' } else { c }).collect();
    if w.is_empty() { "property".into() } else { w }
}

/// Whether a column can be written as 4-byte whole numbers.
fn whole(column: &Column) -> bool {
    column.integer && column.values.0.iter().all(|v| v.is_finite() && v.fract() == 0.0 && v.abs() < 2_147_483_000.0)
}

fn put_number(out: &mut Vec<u8>, integer: bool, v: f32) {
    if integer {
        out.extend((v as i32).to_le_bytes());
    } else {
        out.extend(v.to_le_bytes());
    }
}

fn ply(c: &CloudData, text: bool, mut step: Step) -> Result<Vec<u8>> {
    let of = |on: On| c.columns.iter().filter(move |k| k.on == on).map(|k| (k, whole(k)));
    let mut head = format!("ply\nformat {} 1.0\ncomment exported by SolidCraft\n", if text { "ascii" } else { "binary_little_endian" });
    for n in &c.names {
        let values: Vec<String> = n.values.iter().map(|(v, name)| format!("{v} {}", name.replace([',', '\n', '\r'], " "))).collect();
        let _ = writeln!(head, "comment {}: {}", word(&n.property), values.join(", "));
    }
    let _ = writeln!(head, "element vertex {}\nproperty double x\nproperty double y\nproperty double z", c.positions.len());
    if c.normals.is_some() {
        head.push_str("property float nx\nproperty float ny\nproperty float nz\n");
    }
    if c.colors.is_some() {
        head.push_str("property uchar red\nproperty uchar green\nproperty uchar blue\n");
    }
    let kind = |integer| if integer { "int" } else { "float" };
    for (k, integer) in of(On::Point) {
        let _ = writeln!(head, "property {} {}", kind(integer), word(&k.name));
    }
    if !c.segments.is_empty() {
        let _ = writeln!(head, "element edge {}\nproperty int vertex1\nproperty int vertex2", c.segments.len() / 2);
        for (k, integer) in of(On::Segment) {
            let _ = writeln!(head, "property {} {}", kind(integer), word(&k.name));
        }
    }
    if !c.triangles.is_empty() {
        let _ = writeln!(head, "element face {}\nproperty list uchar int vertex_indices", c.triangles.len() / 3);
        for (k, integer) in of(On::Triangle) {
            let _ = writeln!(head, "property {} {}", kind(integer), word(&k.name));
        }
    }
    head.push_str("end_header\n");
    if text {
        return ply_text(c, head, step);
    }
    let mut out = reserve(head.len() + c.positions.len() * (24 + 12 + 3 + 4 * c.columns.len()) + c.segments.len() * 4 + c.triangles.len() * 5)?;
    out.extend(head.as_bytes());
    let columns: Vec<_> = of(On::Point).collect();
    for (i, p) in c.positions.iter().enumerate() {
        stepped(&mut step, i, i)?;
        p.iter().for_each(|v| out.extend(v.to_le_bytes()));
        if let Some(n) = c.normals.as_ref().and_then(|n| n.get(i)) {
            n.iter().for_each(|v| out.extend(v.to_le_bytes()));
        }
        if let Some(rgb) = c.colors.as_ref().and_then(|n| n.get(i)) {
            out.extend(rgb);
        }
        for (k, integer) in &columns {
            put_number(&mut out, *integer, k.values.0.get(i).copied().unwrap_or(0.0));
        }
    }
    let columns: Vec<_> = of(On::Segment).collect();
    for (i, corners) in c.segments.as_chunks::<2>().0.iter().enumerate() {
        stepped(&mut step, i, c.positions.len())?;
        corners.iter().for_each(|v| out.extend(v.to_le_bytes()));
        for (k, integer) in &columns {
            put_number(&mut out, *integer, k.values.0.get(i).copied().unwrap_or(0.0));
        }
    }
    let columns: Vec<_> = of(On::Triangle).collect();
    for (i, corners) in c.triangles.as_chunks::<3>().0.iter().enumerate() {
        stepped(&mut step, i, c.positions.len())?;
        out.push(3);
        corners.iter().for_each(|v| out.extend(v.to_le_bytes()));
        for (k, integer) in &columns {
            put_number(&mut out, *integer, k.values.0.get(i).copied().unwrap_or(0.0));
        }
    }
    Ok(out)
}

/// The elements of a PLY file after its header `head`, a line each.
fn ply_text(c: &CloudData, mut head: String, mut step: Step) -> Result<Vec<u8>> {
    let of = |on: On| c.columns.iter().filter(move |k| k.on == on).map(|k| (k, whole(k))).collect::<Vec<_>>();
    let numbers = |line: &mut String, columns: &[(&Column, bool)], i: usize| {
        for (k, integer) in columns {
            let v = k.values.0.get(i).copied().unwrap_or(0.0);
            let _ = if *integer { write!(line, " {}", v as i32) } else { write!(line, " {v}") };
        }
        line.push('\n');
    };
    // Room for a line per element, asked for before it is written.
    let lines = c.positions.len() + c.segments.len() / 2 + c.triangles.len() / 3;
    head.try_reserve(lines.saturating_mul(64)).map_err(|_| IoError::Invalid("the file is too large to hold in memory".into()))?;
    let columns = of(On::Point);
    for (i, [x, y, z]) in c.positions.iter().enumerate() {
        stepped(&mut step, i, i)?;
        let _ = write!(head, "{x} {y} {z}");
        if let Some([x, y, z]) = c.normals.as_ref().and_then(|n| n.get(i)) {
            let _ = write!(head, " {x} {y} {z}");
        }
        if let Some([r, g, b]) = c.colors.as_ref().and_then(|n| n.get(i)) {
            let _ = write!(head, " {r} {g} {b}");
        }
        numbers(&mut head, &columns, i);
    }
    let columns = of(On::Segment);
    for (i, corners) in c.segments.as_chunks::<2>().0.iter().enumerate() {
        stepped(&mut step, i, c.positions.len())?;
        let [a, b] = corners;
        let _ = write!(head, "{a} {b}");
        numbers(&mut head, &columns, i);
    }
    let columns = of(On::Triangle);
    for (i, corners) in c.triangles.as_chunks::<3>().0.iter().enumerate() {
        stepped(&mut step, i, c.positions.len())?;
        let [a, b, d] = corners;
        let _ = write!(head, "3 {a} {b} {d}");
        numbers(&mut head, &columns, i);
    }
    Ok(head.into_bytes())
}

fn write_pcd(c: &CloudData, mut step: Step) -> Result<Vec<u8>> {
    let single = c.positions.iter().flatten().all(|v| v.abs() <= PCD_SINGLE_LIMIT);
    let columns: Vec<_> = c.columns.iter().filter(|k| k.on == On::Point).map(|k| (k, whole(k))).collect();
    let mut fields: Vec<(String, usize, char)> = ["x", "y", "z"].iter().map(|n| (n.to_string(), if single { 4 } else { 8 }, 'F')).collect();
    if c.normals.is_some() {
        fields.extend(["normal_x", "normal_y", "normal_z"].iter().map(|n| (n.to_string(), 4, 'F')));
    }
    if c.colors.is_some() {
        // PCL packs a colour into the bits of a 4-byte float.
        fields.push(("rgb".into(), 4, 'F'));
    }
    fields.extend(columns.iter().map(|(k, integer)| (word(&k.name), 4, if *integer { 'I' } else { 'F' })));
    let list = |f: &dyn Fn(&(String, usize, char)) -> String| fields.iter().map(f).collect::<Vec<_>>().join(" ");
    let n = c.positions.len();
    let head = format!(
        "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS {}\nSIZE {}\nTYPE {}\nCOUNT {}\nWIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n",
        list(&|f| f.0.clone()),
        list(&|f| f.1.to_string()),
        list(&|f| f.2.to_string()),
        list(&|_| "1".into()),
    );
    let mut out = reserve(head.len() + n * fields.iter().map(|f| f.1).sum::<usize>())?;
    out.extend(head.as_bytes());
    for (i, p) in c.positions.iter().enumerate() {
        stepped(&mut step, i, i)?;
        for v in p {
            if single {
                out.extend((*v as f32).to_le_bytes());
            } else {
                out.extend(v.to_le_bytes());
            }
        }
        if let Some(n) = c.normals.as_ref().and_then(|n| n.get(i)) {
            n.iter().for_each(|v| out.extend(v.to_le_bytes()));
        }
        if let Some([r, g, b]) = c.colors.as_ref().and_then(|n| n.get(i)) {
            out.extend([*b, *g, *r, 0]);
        }
        for (k, integer) in &columns {
            put_number(&mut out, *integer, k.values.0.get(i).copied().unwrap_or(0.0));
        }
    }
    Ok(out)
}

fn intensity(c: &CloudData) -> Option<&Column> {
    c.columns.iter().find(|k| k.on == On::Point && k.name == "intensity")
}

/// Roughly the bytes of a text file's line.
const LINE: usize = 96;

/// XYZ and ASC: a first line `//X Y Z …` naming what each number is, which this library and
/// CloudCompare both read, then a point per line.
fn write_text(c: &CloudData, mut step: Step) -> Result<Vec<u8>> {
    let level = intensity(c);
    let mut head = String::from("//X Y Z");
    if c.colors.is_some() {
        head.push_str(" R G B");
    }
    if level.is_some() {
        head.push_str(" Intensity");
    }
    if c.normals.is_some() {
        head.push_str(" Nx Ny Nz");
    }
    head.push('\n');
    let mut out = reserve(c.positions.len().saturating_mul(LINE))?;
    out.extend(head.as_bytes());
    let mut line = String::new();
    for (i, [x, y, z]) in c.positions.iter().enumerate() {
        stepped(&mut step, i, i)?;
        line.clear();
        let _ = write!(line, "{x:.9} {y:.9} {z:.9}");
        if let Some([r, g, b]) = c.colors.as_ref().and_then(|v| v.get(i)) {
            let _ = write!(line, " {r} {g} {b}");
        }
        if let Some(v) = level.and_then(|k| k.values.0.get(i)) {
            let _ = write!(line, " {v}");
        }
        if let Some([x, y, z]) = c.normals.as_ref().and_then(|v| v.get(i)) {
            let _ = write!(line, " {x} {y} {z}");
        }
        line.push('\n');
        out.extend(line.as_bytes());
    }
    Ok(out)
}

/// PTS: the number of points, then `x y z [intensity] [r g b]` per point.
fn write_pts(c: &CloudData, mut step: Step) -> Result<Vec<u8>> {
    let level = intensity(c);
    let mut out = reserve(c.positions.len().saturating_mul(LINE))?;
    out.extend(format!("{}\n", c.positions.len()).as_bytes());
    let mut line = String::new();
    for (i, [x, y, z]) in c.positions.iter().enumerate() {
        stepped(&mut step, i, i)?;
        line.clear();
        let _ = write!(line, "{x:.9} {y:.9} {z:.9}");
        if let Some(v) = level.and_then(|k| k.values.0.get(i)) {
            let _ = write!(line, " {v}");
        }
        if let Some([r, g, b]) = c.colors.as_ref().and_then(|v| v.get(i)) {
            let _ = write!(line, " {r} {g} {b}");
        }
        line.push('\n');
        out.extend(line.as_bytes());
    }
    Ok(out)
}

#[cfg(test)]
#[path = "point_cloud_write_tests.rs"]
mod tests;
