//! Writing ASTM E57: each cloud is a scan of its own, with no pose (the positions are the
//! design's), Cartesian coordinates in metres as doubles, 8-bit colours, intensity and the
//! surface normals extension (`nor:normalX`, …), which CloudCompare reads.

use std::fmt::Write as _;

use solidcraft_doc::point_cloud::On;

use super::{CHECKSUM, HEADER, SIGNATURE, crc32c};
use crate::point_cloud_write::{CloudData, Step};
use crate::{IoError, Result};

/// The page size every E57 library writes.
const PAGE: usize = 1024;
const BODY: usize = PAGE - CHECKSUM;
/// The most points in one data packet, whose length must fit in 16 bits.
const PACKET_POINTS: usize = 512;
const NORMALS_NAMESPACE: &str = "http://www.libe57.org/E57_NOR_surface_normals.txt";

/// Where the byte at `logical` (the file without its checksums) is in the file.
fn physical(logical: usize) -> u64 {
    (logical / BODY * PAGE + logical % BODY) as u64
}

fn escape(text: &str) -> String {
    text.chars()
        .filter(|c| !c.is_control())
        .map(|c| match c {
            '&' => "&amp;".into(),
            '<' => "&lt;".into(),
            '>' => "&gt;".into(),
            '"' => "&quot;".into(),
            c => c.to_string(),
        })
        .collect()
}

/// A GUID made from the content, so the same clouds give the same file.
fn guid(seed: u64, n: u64) -> String {
    let mix = |mut x: u64| {
        x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        x ^ (x >> 31)
    };
    let a = mix(seed.wrapping_add(n).wrapping_add(0x9E37_79B9_7F4A_7C15));
    let b = mix(a.wrapping_add(n));
    format!("{{{:08x}-{:04x}-4{:03x}-8{:03x}-{:012x}}}", a >> 32, (a >> 16) & 0xffff, a & 0xfff, (b >> 48) & 0xfff, b & 0xffff_ffff_ffff)
}

/// One field of a scan's points: its prototype element and each point's bytes.
struct Field<'a> {
    xml: String,
    size: usize,
    value: Box<dyn Fn(usize, &mut Vec<u8>) + 'a>,
}

fn double<'a>(name: &str, value: impl Fn(usize) -> f64 + 'a) -> Field<'a> {
    Field {
        xml: format!("<{name} type=\"Float\" precision=\"double\"/>"),
        size: 8,
        value: Box::new(move |i, out| out.extend(value(i).to_le_bytes())),
    }
}

fn single<'a>(name: &str, value: impl Fn(usize) -> f32 + 'a) -> Field<'a> {
    Field {
        xml: format!("<{name} type=\"Float\" precision=\"single\"/>"),
        size: 4,
        value: Box::new(move |i, out| out.extend(value(i).to_le_bytes())),
    }
}

fn fields(c: &CloudData) -> Vec<Field<'_>> {
    let at = |k: usize| move |i: usize| c.positions.get(i).and_then(|p| p.get(k)).copied().unwrap_or(0.0);
    let mut out = vec![double("cartesianX", at(0)), double("cartesianY", at(1)), double("cartesianZ", at(2))];
    if let Some(colors) = &c.colors {
        for (k, name) in ["colorRed", "colorGreen", "colorBlue"].into_iter().enumerate() {
            out.push(Field {
                xml: format!("<{name} type=\"Integer\" minimum=\"0\" maximum=\"255\"/>"),
                size: 1,
                value: Box::new(move |i, out| out.push(colors.get(i).and_then(|p| p.get(k)).copied().unwrap_or(255))),
            });
        }
    }
    if let Some(level) = c.columns.iter().find(|k| k.on == On::Point && k.name == "intensity") {
        out.push(single("intensity", move |i| level.values.0.get(i).copied().unwrap_or(0.0)));
    }
    if let Some(normals) = &c.normals {
        for (k, name) in ["nor:normalX", "nor:normalY", "nor:normalZ"].into_iter().enumerate() {
            out.push(single(name, move |i| normals.get(i).and_then(|p| p.get(k)).copied().unwrap_or(0.0)));
        }
    }
    out
}

fn too_large() -> IoError {
    IoError::Invalid("the file is too large to hold in memory".into())
}

pub(crate) fn write_e57(clouds: &[CloudData], step: Step) -> Result<Vec<u8>> {
    let seed = clouds
        .iter()
        .flat_map(|c| c.positions.iter().take(1000).flatten())
        .fold(clouds.len() as u64, |h, v| h.wrapping_mul(0x100_0000_01B3) ^ v.to_bits());
    let mut l = vec![0u8; HEADER];
    let mut xml = format!(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<e57Root type=\"Structure\" xmlns=\"http://www.astm.org/COMMIT/E57/2010-e57-v1.0\" \
         xmlns:nor=\"{NORMALS_NAMESPACE}\">\n<formatName type=\"String\"><![CDATA[ASTM E57 3D Imaging Data File]]></formatName>\n\
         <guid type=\"String\"><![CDATA[{}]]></guid>\n<versionMajor type=\"Integer\">1</versionMajor>\n\
         <versionMinor type=\"Integer\">0</versionMinor>\n<e57LibraryVersion type=\"String\"><![CDATA[SolidCraft]]></e57LibraryVersion>\n\
         <coordinateMetadata type=\"String\"/>\n<data3D type=\"Vector\" allowHeterogeneousChildren=\"1\">\n",
        guid(seed, 0)
    );
    let mut before = 0;
    for (n, c) in clouds.iter().enumerate() {
        let fields = fields(c);
        let record: usize = fields.iter().map(|f| f.size).sum();
        let points = c.positions.len();
        l.try_reserve(points.saturating_mul(record).saturating_add(points / PACKET_POINTS * 64 + 128)).map_err(|_| too_large())?;
        // A section starts on a multiple of 4.
        l.resize(l.len().next_multiple_of(4), 0);
        let start = l.len();
        l.resize(start + 32, 0);
        let mut first = 0;
        while first < points {
            step(before + first)?;
            let count = PACKET_POINTS.min(points - first);
            let head = 6 + 2 * fields.len();
            let length = (head + count * record).next_multiple_of(4);
            let short = |v: usize| u16::try_from(v).map_err(|_| IoError::Invalid("a data packet is too long".into()));
            let at = l.len();
            l.extend([1, 0]);
            l.extend(short(length - 1)?.to_le_bytes());
            l.extend(short(fields.len())?.to_le_bytes());
            for f in &fields {
                l.extend(short(count * f.size)?.to_le_bytes());
            }
            for f in &fields {
                (first..first + count).for_each(|i| (f.value)(i, &mut l));
            }
            l.resize(at + length, 0);
            first += count;
        }
        // The section header: a compressed vector (1), its length, where its first packet is and
        // no index.
        let length = (l.len() - start) as u64;
        let mut header = vec![1u8, 0, 0, 0, 0, 0, 0, 0];
        header.extend(length.to_le_bytes());
        header.extend(physical(start + 32).to_le_bytes());
        header.extend(0u64.to_le_bytes());
        if let Some(slot) = l.get_mut(start..start + 32) {
            slot.copy_from_slice(&header);
        }
        before += points;
        let _ = write!(
            xml,
            "<vectorChild type=\"Structure\">\n<guid type=\"String\"><![CDATA[{}]]></guid>\n<name type=\"String\">{}</name>\n",
            guid(seed, n as u64 + 1),
            escape(&c.name)
        );
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for p in &c.positions {
            for ((lo, hi), v) in lo.iter_mut().zip(&mut hi).zip(p) {
                (*lo, *hi) = (lo.min(*v), hi.max(*v));
            }
        }
        if points > 0 {
            let [x0, y0, z0] = lo;
            let [x1, y1, z1] = hi;
            xml.push_str("<cartesianBounds type=\"Structure\">\n");
            for (name, v) in [("xMinimum", x0), ("xMaximum", x1), ("yMinimum", y0), ("yMaximum", y1), ("zMinimum", z0), ("zMaximum", z1)] {
                let _ = writeln!(xml, "<{name} type=\"Float\">{v:e}</{name}>");
            }
            xml.push_str("</cartesianBounds>\n");
        }
        if c.colors.is_some() {
            xml.push_str("<colorLimits type=\"Structure\">\n");
            for channel in ["Red", "Green", "Blue"] {
                let _ = writeln!(xml, "<color{channel}Minimum type=\"Integer\">0</color{channel}Minimum>");
                let _ = writeln!(xml, "<color{channel}Maximum type=\"Integer\">255</color{channel}Maximum>");
            }
            xml.push_str("</colorLimits>\n");
        }
        if let Some(level) = c.columns.iter().find(|k| k.on == On::Point && k.name == "intensity")
            && let Some([lo, hi]) = level.span()
        {
            let _ = write!(
                xml,
                "<intensityLimits type=\"Structure\">\n<intensityMinimum type=\"Float\">{lo:e}</intensityMinimum>\n\
                 <intensityMaximum type=\"Float\">{hi:e}</intensityMaximum>\n</intensityLimits>\n"
            );
        }
        let prototype: String = fields.iter().map(|f| f.xml.as_str()).collect();
        let _ = write!(
            xml,
            "<points type=\"CompressedVector\" fileOffset=\"{}\" recordCount=\"{points}\">\n<prototype type=\"Structure\">{prototype}</prototype>\n\
             <codecs type=\"Vector\" allowHeterogeneousChildren=\"1\"/>\n</points>\n</vectorChild>\n",
            physical(start)
        );
    }
    xml.push_str("</data3D>\n<images2D type=\"Vector\" allowHeterogeneousChildren=\"1\"/>\n</e57Root>\n");
    let xml_start = l.len();
    l.extend(xml.as_bytes());
    let pages = l.len().div_ceil(BODY);
    l.resize(pages * BODY, 0);
    let mut header = Vec::from(SIGNATURE);
    header.extend(1u32.to_le_bytes());
    header.extend(0u32.to_le_bytes());
    header.extend(((pages * PAGE) as u64).to_le_bytes());
    header.extend(physical(xml_start).to_le_bytes());
    header.extend((xml.len() as u64).to_le_bytes());
    header.extend((PAGE as u64).to_le_bytes());
    if let Some(slot) = l.get_mut(..HEADER) {
        slot.copy_from_slice(&header);
    }
    let mut out = Vec::new();
    out.try_reserve_exact(pages * PAGE).map_err(|_| too_large())?;
    for (k, page) in l.chunks(BODY).enumerate() {
        if k.is_multiple_of(1024) {
            step(before)?;
        }
        out.extend_from_slice(page);
        out.extend(crc32c(page).to_be_bytes());
    }
    Ok(out)
}
