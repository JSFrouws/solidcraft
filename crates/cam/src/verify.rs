//! The finished part against the body it should be (`cam.verify`): is there material left where
//! the body ends, or is the body cut into, anywhere on its surface?
//!
//! Material is where the first setup's stock was and no operation has been. Each direction the
//! tool worked from (a setup's, a turned-over setup's, an indexed operation's) gives one map of
//! how deep its tools came down in each column, so setups at any angle are checked together,
//! with no stock carried from one frame to the next. Points spread over the body's surface are
//! then looked at from every direction: a point facing the tool compares two exact heights in
//! its column, and a wall is followed outwards (and inwards) column by column, which sees a wall
//! to within a column's width. [`move_gouges`] adds the exact check of walls cut into.
//!
//! A toolpath that turns the tool as it cuts, or a laser, is not in the maps. What it may have
//! cut is reported as not checked, never as right.

use std::collections::{BTreeMap, HashMap};

use serde::{Deserialize, Serialize};
use solidcore_record::{Vec2, Vec3};
use solidcraft_geom::prelude::*;
use solidcraft_geom::{Aabb2, Aabb3, Mesh};

use crate::dropcutter::DropMesh;
use crate::frame::Frame;
use crate::heightmap::HeightMap;
use crate::setup::StockShape;
use crate::simulate::{CutAllowance, MoveGouge, StockMap, model_map, move_gouges};
use crate::tool::Tool;
use crate::toolpath::{MoveKind, Toolpath};
use crate::{CamError, Result};

/// Most cells of all the direction maps together, and most points looked at.
const MAX_MAP_CELLS: f64 = 8_000_000.0;
const MAX_SAMPLES: f64 = 2_000_000.0;
/// Most directions checked (each is a map of its own).
const MAX_VIEWS: usize = 64;
/// Regions listed; the rest are only counted.
pub const MAX_REGIONS: usize = 50;

/// An operation as made: its toolpath in the coordinates of its setup.
pub struct VerifyOp<'a> {
    pub id: u64,
    pub name: &'a str,
    pub tool: &'a Tool,
    pub toolpath: &'a Toolpath,
    /// The setup's work coordinate system, in design coordinates.
    pub wcs: Frame,
    /// The most stock the operation leaves on purpose (mm).
    pub leave: f64,
    /// The height of the tabs it leaves, when it leaves any.
    pub tab_height: Option<f64>,
    /// It cuts into the body on purpose (a thread, an engraving).
    pub into_model: bool,
    /// The part turns under the tool as it cuts (a lathe or rotary operation): not followed.
    pub turns: bool,
}

/// What a region of the surface is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Finding {
    /// Material left where no tool has been.
    Untouched,
    /// Material left under or beside a cut that stopped short.
    CutShort,
    /// Material left in a corner too tight for the smallest tool used.
    Corner,
    /// The body is cut into.
    Overcut,
    /// The body is outside the stock: there was no material to make it from.
    OutsideStock,
    /// A tab that holds the part.
    Tab,
    /// The stock an operation was told to leave.
    StockToLeave,
    /// A thread or an engraving, cut into the body on purpose.
    IntoModel,
    /// Material that an operation the check cannot follow may have cut.
    NotChecked,
}

impl Finding {
    /// Whether the part is wrong there.
    pub fn is_wrong(self) -> bool {
        matches!(self, Finding::Untouched | Finding::CutShort | Finding::Corner | Finding::Overcut | Finding::OutsideStock)
    }
    pub fn is_missing_material(self) -> bool {
        matches!(self, Finding::Overcut | Finding::OutsideStock | Finding::IntoModel)
    }
}

/// One connected stretch of the surface that is off by more than the tolerance.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Region {
    pub finding: Finding,
    /// How far off at the worst (mm along the surface's normal): positive for material left,
    /// negative for the body cut into.
    pub deviation_mm: f64,
    pub area_mm2: f64,
    /// The worst point, design coordinates.
    pub at: Vec3,
    pub min: Vec3,
    pub max: Vec3,
    pub body: String,
    /// The faces it lies on, by index.
    pub faces: Vec<u32>,
    /// The operation that cut there last (`None`: no tool has been there).
    pub operation: Option<u64>,
}

/// A point of the surface off by more than the tolerance, to draw.
#[derive(Clone, Copy, Debug)]
pub struct OffPoint {
    pub at: Vec3,
    pub normal: Vec3,
    /// Half the width of the patch it stands for.
    pub half: f64,
    pub deviation_mm: f64,
    pub finding: Finding,
}

/// What the check found.
#[derive(Clone, Debug, Default)]
pub struct VerifyReport {
    pub regions: Vec<Region>,
    /// Regions found in all, the listed ones included.
    pub region_count: usize,
    /// Surface off by more than the tolerance in patches too small to list.
    pub small_area_mm2: f64,
    pub area_mm2: f64,
    /// The surface within the tolerance.
    pub good_area_mm2: f64,
    pub max_left_mm: f64,
    pub max_overcut_mm: f64,
    /// Feed moves that take an end mill into the body, and the deepest.
    pub gouge_moves: usize,
    pub gouge_move_worst: Option<MoveGouge>,
    /// Operations the maps do not hold (the tool turns as it cuts, or a laser).
    pub not_followed: Vec<u64>,
    pub cell_mm: f64,
    pub directions: usize,
    pub points: Vec<OffPoint>,
}

impl VerifyReport {
    pub fn is_wrong(&self) -> bool {
        self.gouge_moves > 0 || self.regions.iter().any(|r| r.finding.is_wrong())
    }
}

/// How far `q` (the stock's own frame) is inside the stock: negative outside.
fn depth_in(shape: &StockShape, q: Vec3) -> f64 {
    match shape {
        StockShape::Box { min, max } => {
            [q.x - min.x, max.x - q.x, q.y - min.y, max.y - q.y, q.z - min.z, max.z - q.z].into_iter().fold(f64::INFINITY, f64::min)
        }
        StockShape::Cylinder { axis, radius, start, end } => {
            let d = axis.dir();
            let along = q.dot(d);
            (radius - (q - d * along).len()).min(along - start).min(end - along)
        }
    }
}

/// How far from `q` along the unit direction `n` the stock ends (0 when `q` is on or outside it).
fn exit(shape: &StockShape, q: Vec3, n: Vec3) -> f64 {
    if depth_in(shape, q) <= 0.0 {
        return 0.0;
    }
    let slab = |q: f64, n: f64, lo: f64, hi: f64| {
        if n > 1e-12 {
            (hi - q) / n
        } else if n < -1e-12 {
            (lo - q) / n
        } else {
            f64::INFINITY
        }
    };
    let t = match shape {
        StockShape::Box { min, max } => slab(q.x, n.x, min.x, max.x).min(slab(q.y, n.y, min.y, max.y)).min(slab(q.z, n.z, min.z, max.z)),
        StockShape::Cylinder { axis, radius, start, end } => {
            let d = axis.dir();
            let ends = slab(q.dot(d), n.dot(d), *start, *end);
            let (w, u) = (q - d * q.dot(d), n - d * n.dot(d));
            let a = u.dot(u);
            if a < 1e-18 {
                ends
            } else {
                let b = w.dot(u);
                let disc = (b * b - a * (w.dot(w) - radius * radius)).max(0.0);
                ends.min((disc.sqrt() - b) / a)
            }
        }
    };
    t.max(0.0)
}

/// One direction the tool worked from: how deep the tools came down in each column, which
/// operation went deepest there, and the body's own height.
struct View {
    frame: Frame,
    cut: HeightMap,
    /// 0: no tool came down in the column; else the operation's index + 1.
    by: Vec<u16>,
    body: HeightMap,
    mesh: DropMesh,
}

impl View {
    fn column(&self, q: Vec3) -> Option<(usize, usize)> {
        let i = ((q.x - self.cut.origin.x) / self.cut.cell).round();
        let j = ((q.y - self.cut.origin.y) / self.cut.cell).round();
        (i >= 0.0 && j >= 0.0 && (i as usize) < self.cut.nx && (j as usize) < self.cut.ny).then_some((i as usize, j as usize))
    }
    fn by(&self, i: usize, j: usize) -> u16 {
        self.by.get(j * self.cut.nx + i).copied().unwrap_or(0)
    }
    /// How low the tools came in a column; infinite when none did.
    fn low(&self, i: usize, j: usize) -> f64 {
        if self.by(i, j) == 0 { f64::INFINITY } else { self.cut.get(i, j).unwrap_or(f64::INFINITY) }
    }
    /// The columns around (`i`, `j`), itself included.
    fn around(&self, i: usize, j: usize) -> impl Iterator<Item = (usize, usize)> + '_ {
        (j.saturating_sub(1)..=(j + 1).min(self.cut.ny.saturating_sub(1)))
            .flat_map(move |b| (i.saturating_sub(1)..=(i + 1).min(self.cut.nx.saturating_sub(1))).map(move |a| (a, b)))
    }
}

/// The one direction a toolpath's tool keeps, in its setup's coordinates.
fn steady_axis(tp: &Toolpath) -> Option<Vec3> {
    let a = tp.moves.first()?.axis.normalized()?;
    (!tp.laser && tp.moves.iter().all(|m| (m.axis - a).len() < 1e-6)).then_some(a)
}

struct Sample {
    p: Vec3,
    n: Vec3,
    area: f64,
    half: f64,
    face: u32,
    body: u32,
}

/// Points spread evenly over the triangles of `mesh`, about `step` apart, each with the area it
/// stands for (the areas add up to the mesh's).
fn spread(mesh: &Mesh, body: u32, step: f64, out: &mut Vec<Sample>) {
    for (t, tri) in mesh.triangles.iter().enumerate() {
        let at = |k: u32| mesh.positions.get(k as usize).copied();
        let (Some(a), Some(b), Some(c)) = (at(tri[0]), at(tri[1]), at(tri[2])) else { continue };
        let Some(n) = (b - a).cross(c - a).normalized() else { continue };
        let face = mesh.tri_face.get(t).copied().unwrap_or(0);
        // Rows along the longest side.
        let sides = [((b - a).len(), a, b, c), ((c - b).len(), b, c, a), ((a - c).len(), c, a, b)];
        let Some(&(len, p0, p1, top)) = sides.iter().max_by(|x, y| x.0.total_cmp(&y.0)) else { continue };
        let height = (p1 - p0).cross(top - p0).len() / len;
        let rows = (height / step).ceil().clamp(1.0, 1e5) as usize;
        for r in 0..rows {
            let v = (r as f64 + 0.5) / rows as f64;
            let width = len * (1.0 - v);
            let cols = (width / step).ceil().clamp(1.0, 1e5) as usize;
            let (s, e) = (p0.lerp(top, v), p1.lerp(top, v));
            let area = width * height / rows as f64 / cols as f64;
            for k in 0..cols {
                let p = s.lerp(e, (k as f64 + 0.5) / cols as f64);
                out.push(Sample { p, n, area, half: (width / cols as f64).max(height / rows as f64) * 0.5, face, body });
            }
        }
    }
}

struct Check<'a> {
    views: &'a [View],
    ops: &'a [VerifyOp<'a>],
    /// The lowest cut of each operation, in its direction's frame.
    lowest: &'a [f64],
    stock: &'a StockShape,
    stock_frame: Frame,
    tol: f64,
    cell: f64,
    /// The smallest of the milling tools used.
    small_tool: Option<&'a Tool>,
    blind: bool,
}

impl Check<'_> {
    /// How far the made part is off at a point of the body: (deviation, what it is, operation).
    fn look(&self, s: &Sample) -> Option<(f64, Finding, u16)> {
        let (tol, cell) = (self.tol, self.cell);
        let q = self.stock_frame.to_local(s.p);
        let inside = depth_in(self.stock, q);
        if inside < -tol {
            return Some((inside, Finding::OutsideStock, 0));
        }
        let mut left = exit(self.stock, q, self.stock_frame.dir_to_local(s.n));
        let mut over = 0.0f64;
        let mut over_by = 0u16;
        // The operation that came down beside the point, and whether what it left is a tab.
        let mut by = 0u16;
        let mut tab = false;
        let mut wall = false;
        for v in self.views {
            let (p, n) = (v.frame.to_local(s.p), v.frame.dir_to_local(s.n));
            // The stock's top over the point, where no tool has been.
            let top = p.z + exit(self.stock, q, self.stock_frame.dir_to_local(v.frame.z));
            let low = |i: usize, j: usize| v.low(i, j).min(top);
            if n.z > 0.5 {
                // It faces the tool: the cut height against the body's height in the same column.
                // Beside an edge a column may be on either side of it by a hair, so there the
                // columns around it on the same surface decide.
                let Some((i, j)) = v.column(p) else { continue };
                let same = |(a, b): (usize, usize)| v.body.get(a, b).is_some_and(|m| (m - p.z).abs() <= 2.0 * cell);
                let gap = |(a, b): (usize, usize)| low(a, b) - v.body.get(a, b).unwrap_or(f64::INFINITY);
                let edge = v.around(i, j).any(|c| !same(c));
                let col = if same((i, j)) && !edge {
                    Some((i, j))
                } else {
                    v.around(i, j).filter(|c| same(*c)).min_by(|a, b| gap(*a).abs().total_cmp(&gap(*b).abs()))
                };
                let Some(col) = col else { continue };
                let d = gap(col) * n.z;
                let who = v.by(col.0, col.1);
                if who != 0 && d.max(0.0) <= left {
                    (left, by, wall) = (d.max(0.0), who, false);
                    tab = self.is_tab(who, v.low(col.0, col.1));
                }
                if -d > over {
                    (over, over_by) = (-d, who);
                }
                continue;
            }
            // A wall (or a face turned away) seen from here: out from it column by column to
            // where a tool has been.
            let beside = v.column(p + n * cell);
            if n.z > -0.5
                && let Some((i, j)) = beside
                && v.by(i, j) != 0
                && by == 0
            {
                by = v.by(i, j);
                tab = self.is_tab(by, v.low(i, j));
            }
            // The nearest free place out from the wall: beside it, or over it where nothing of the
            // body is in the way.
            let free = |t: f64| {
                let q = p + n * t;
                let (i, j) = v.column(q)?;
                let up = low(i, j) - q.z;
                if up <= tol {
                    // The first column beside the wall is as near as the maps can tell.
                    return Some(if t <= cell { 0.0 } else { t });
                }
                (n.z > -0.5 && v.body.get(i, j).is_some_and(|m| m <= q.z + tol)).then(|| t.hypot(up))
            };
            let mut t = cell;
            while t < left && t < 1e4 * cell {
                if let Some(d) = free(t)
                    && d < left
                {
                    (left, wall) = (d, true);
                }
                t += 0.5 * cell;
            }
            // Into the body, from as deep as every column around is the body's for certain. What is
            // gone from the top of a wall is no deeper than it is high.
            let cut_in = |t: f64| {
                let q = p - n * t;
                let (i, j) = v.column(q)?;
                let gone = q.z - v.low(i, j);
                (gone >= 2.0 * tol && v.around(i, j).all(|(a, b)| v.body.get(a, b).is_some_and(|m| m >= q.z))).then(|| (t.min(gone), v.by(i, j)))
            };
            let mut t = 2.25 * cell;
            while t < 1e3 * cell
                && let Some((d, who)) = cut_in(t)
            {
                if d > over {
                    (over, over_by) = (d, who);
                }
                t += 0.5 * cell;
            }
        }
        let op = |k: u16| self.ops.get((k as usize).checked_sub(1)?);
        if over > tol {
            let finding = if op(over_by).is_some_and(|o| o.into_model) { Finding::IntoModel } else { Finding::Overcut };
            return Some((-over, finding, over_by));
        }
        if left <= tol {
            return None;
        }
        let slack = if wall { cell } else { 0.0 };
        let finding = if tab {
            Finding::Tab
        } else if op(by).is_some_and(|o| o.leave > 0.0 && left <= o.leave + tol + slack) {
            Finding::StockToLeave
        } else if self.blind {
            Finding::NotChecked
        } else if by != 0 && self.too_tight(s) {
            Finding::Corner
        } else if by == 0 {
            Finding::Untouched
        } else {
            Finding::CutShort
        };
        Some((left, finding, by))
    }

    /// Whether the column's height is that of a tab operation `by` left standing.
    fn is_tab(&self, by: u16, height: f64) -> bool {
        let Some(k) = (by as usize).checked_sub(1) else { return false };
        let (Some(h), Some(low)) = (self.ops.get(k).and_then(|o| o.tab_height), self.lowest.get(k)) else { return false };
        height > low + self.tol && height <= low + h + self.tol
    }

    /// Whether no milling tool used fits against the point from any direction worked from: the
    /// smallest one meets the body wherever it would cover it.
    fn too_tight(&self, s: &Sample) -> bool {
        let Some(tool) = self.small_tool else { return false };
        let r = tool.radius();
        let mut seen = false;
        for v in self.views {
            let (p, n) = (v.frame.to_local(s.p), v.frame.dir_to_local(s.n));
            if n.z < -0.5 {
                continue;
            }
            // Open to the tool at all from here.
            let open = p + n * self.cell;
            if v.column(open).and_then(|(i, j)| v.body.get(i, j)).is_none_or(|m| m > open.z + 2.0 * self.cell) {
                continue;
            }
            seen = true;
            // The tool's axis at `c`, lowered onto the body: does its tip come down to the point?
            let fits = |c: Vec2| v.mesh.drop_z(tool, c, p.z - 1.0).is_none_or(|k| k.z <= p.z + self.tol);
            let base = Vec2::new(p.x, p.y);
            // Against a wall it stands off by its radius.
            let away = Vec3::new(n.x, n.y, 0.0).normalized().map(|a| base + Vec2::new(a.x, a.y) * (r + 0.01));
            if fits(base) || away.is_some_and(fits) {
                return false;
            }
            for ring in [0.5, 0.98] {
                for k in 0..24 {
                    let a = std::f64::consts::TAU * f64::from(k) / 24.0;
                    if fits(base + Vec2::new(a.cos(), a.sin()) * (r * ring)) {
                        return false;
                    }
                }
            }
        }
        seen
    }
}

/// Checks the part the operations make from `stock` (in `stock_frame`) against `bodies` (design
/// coordinates). `cell` is the columns' width (default 0.25 mm, wider on a big part).
pub fn verify(
    ops: &[VerifyOp],
    stock: &StockShape,
    stock_frame: &Frame,
    bodies: &[(String, std::sync::Arc<Mesh>)],
    tol: f64,
    cell: Option<f64>,
    min_area: f64,
) -> Result<VerifyReport> {
    crate::positive("tolerance", tol)?;
    let mut rep = VerifyReport::default();
    let sb = stock.bounds();
    let mut corners = Vec::with_capacity(8);
    for x in [sb.min.x, sb.max.x] {
        for y in [sb.min.y, sb.max.y] {
            for z in [sb.min.z, sb.max.z] {
                corners.push(stock_frame.to_world(Vec3::new(x, y, z)));
            }
        }
    }
    // The directions worked from, and the operations of each.
    let centre = stock_frame.to_world((sb.min + sb.max) * 0.5);
    let mut dirs: Vec<(Frame, Vec<usize>)> = Vec::new();
    for (k, op) in ops.iter().enumerate() {
        if op.toolpath.moves.is_empty() {
            continue;
        }
        let Some(axis) = steady_axis(op.toolpath).filter(|_| !op.turns).map(|a| op.wcs.dir_to_world(a)) else {
            rep.not_followed.push(op.id);
            continue;
        };
        if let Some(d) = dirs.iter_mut().find(|d| (d.0.z - axis).len() < 1e-6) {
            d.1.push(k);
        } else {
            dirs.push((Frame::new(centre, axis, op.wcs.x).or_else(|_| Frame::from_axis(centre, axis))?, vec![k]));
        }
    }
    if dirs.len() > MAX_VIEWS || ops.len() >= usize::from(u16::MAX) {
        return Err(CamError::TooLarge(format!("{} directions to check; {MAX_VIEWS} at most", dirs.len())));
    }
    let boxes: Vec<Aabb3> = dirs
        .iter()
        .map(|(f, _)| {
            let mut b = Aabb3::default();
            corners.iter().for_each(|c| b.add(f.to_local(*c)));
            b
        })
        .collect();
    let mut cell = cell.unwrap_or(0.25).max(0.02);
    let cells = |cell: f64| boxes.iter().map(|b| (b.size().x / cell + 4.0) * (b.size().y / cell + 4.0)).sum::<f64>();
    if !cells(cell).is_finite() {
        return Err(CamError::Geometry("the stock has no size".into()));
    }
    while cells(cell) > MAX_MAP_CELLS {
        cell *= 1.25;
    }
    rep.cell_mm = cell;
    rep.directions = dirs.len();
    let mut lowest = vec![f64::INFINITY; ops.len()];
    let mut views = Vec::with_capacity(dirs.len());
    for ((frame, list), b) in dirs.iter().zip(&boxes) {
        let local: Vec<Mesh> = bodies
            .iter()
            .map(|(_, m)| Mesh {
                positions: m.positions.iter().map(|p| frame.to_local(*p)).collect(),
                triangles: m.triangles.clone(),
                ..Default::default()
            })
            .collect();
        let mesh = DropMesh::from_meshes(local.iter());
        let mut b2 = Aabb2::default();
        b2.add(Vec2::new(b.min.x, b.min.y));
        b2.add(Vec2::new(b.max.x, b.max.y));
        let grid = HeightMap::new(b2.inflated(cell), cell, b.max.z)?;
        let body = model_map(&mesh, &grid, b.min.z - 1.0 - 4.0 * cell);
        let mut map = StockMap { map: grid, bottom: b.min.z, floor: None, allowed: None };
        let mut by = vec![0u16; map.map.z.len()];
        for &k in list {
            let Some(op) = ops.get(k) else { continue };
            let up = Vec3::new(0.0, 0.0, 1.0);
            let path = Toolpath {
                moves: op
                    .toolpath
                    .moves
                    .iter()
                    .map(|m| crate::toolpath::Move { to: frame.to_local(op.wcs.to_world(m.to)), axis: up, ..*m })
                    .collect(),
                ..Default::default()
            };
            let cuts: Vec<(Vec3, Vec3)> = path
                .moves
                .windows(2)
                .filter(|w| w[1].kind != MoveKind::Rapid && (w[0].to - w[1].to).len() > 0.0)
                .map(|w| (w[0].to, w[1].to))
                .collect();
            if let Some(l) = lowest.get_mut(k) {
                *l = cuts.iter().map(|c| c.0.z.min(c.1.z)).fold(f64::INFINITY, f64::min);
            }
            let before = map.map.z.clone();
            map.cut_many(op.tool, &cuts);
            for ((now, was), w) in map.map.z.iter().zip(&before).zip(by.iter_mut()) {
                if now < was {
                    *w = k as u16 + 1;
                }
            }
            if !op.into_model {
                // It counts a move past twice the tolerance it is given.
                let (n, worst) = move_gouges(&mesh, op.tool, &path, None, tol * 0.5, &CutAllowance::default());
                rep.gouge_moves += n;
                if let Some(mut w) = worst
                    && rep.gouge_move_worst.is_none_or(|x| w.depth_mm > x.depth_mm)
                {
                    w.operation = Some(op.id);
                    w.at = frame.to_world(w.at);
                    rep.gouge_move_worst = Some(w);
                }
            }
        }
        views.push(View { frame: *frame, cut: map.map, by, body, mesh });
    }
    // The points to look at.
    let area = |m: &Mesh| {
        m.triangles
            .iter()
            .filter_map(|t| Some((*m.positions.get(t[0] as usize)?, *m.positions.get(t[1] as usize)?, *m.positions.get(t[2] as usize)?)))
            .map(|(a, b, c)| (b - a).cross(c - a).len() * 0.5)
            .sum::<f64>()
    };
    let total: f64 = bodies.iter().map(|(_, m)| area(m)).sum();
    if !(total.is_finite() && total > 0.0) {
        return Err(CamError::Geometry("there is no body to check against".into()));
    }
    let step = cell.max((total / MAX_SAMPLES).sqrt());
    let mut samples = Vec::new();
    for (k, (_, m)) in bodies.iter().enumerate() {
        spread(m, k as u32, step, &mut samples);
    }
    let check = Check {
        views: &views,
        ops,
        lowest: &lowest,
        stock,
        stock_frame: *stock_frame,
        tol,
        cell,
        small_tool: ops.iter().map(|o| o.tool).filter(|t| t.is_end_mill()).min_by(|a, b| a.radius().total_cmp(&b.radius())),
        blind: !rep.not_followed.is_empty(),
    };
    let found = crate::par::map(&samples, |s| check.look(s));
    // Neighbouring points with the same finding make a region.
    let bucket = 2.0 * step;
    type Key = (Finding, u16, u32, [i64; 3]);
    let mut buckets: BTreeMap<Key, Vec<usize>> = BTreeMap::new();
    for (k, (s, f)) in samples.iter().zip(&found).enumerate() {
        rep.area_mm2 += s.area;
        match f {
            None => rep.good_area_mm2 += s.area,
            Some((_, finding, by)) => {
                let c = [s.p.x, s.p.y, s.p.z].map(|v| (v / bucket).floor() as i64);
                buckets.entry((*finding, *by, s.body, c)).or_default().push(k);
            }
        }
    }
    let keys: Vec<Key> = buckets.keys().copied().collect();
    let index: HashMap<Key, usize> = keys.iter().enumerate().map(|(i, k)| (*k, i)).collect();
    let mut seen = vec![false; keys.len()];
    for start in 0..keys.len() {
        if seen.get(start).copied().unwrap_or(true) {
            continue;
        }
        let mut members = Vec::new();
        let mut queue = vec![start];
        if let Some(x) = seen.get_mut(start) {
            *x = true;
        }
        while let Some(k) = queue.pop() {
            let Some(&key) = keys.get(k) else { continue };
            members.extend(buckets.get(&key).into_iter().flatten().copied());
            let [x, y, z] = key.3;
            for (dx, dy, dz) in (-1..=1).flat_map(|a| (-1..=1).flat_map(move |b| (-1..=1).map(move |c| (a, b, c)))) {
                let next = (key.0, key.1, key.2, [x.saturating_add(dx), y.saturating_add(dy), z.saturating_add(dz)]);
                if let Some(&i) = index.get(&next)
                    && let Some(x) = seen.get_mut(i)
                    && !*x
                {
                    *x = true;
                    queue.push(i);
                }
            }
        }
        let Some(&(finding, by, body, _)) = keys.get(start) else { continue };
        let mut b = Aabb3::default();
        let mut region = Region {
            finding,
            deviation_mm: 0.0,
            area_mm2: 0.0,
            at: Vec3::ZERO,
            min: Vec3::ZERO,
            max: Vec3::ZERO,
            body: bodies.get(body as usize).map(|x| x.0.clone()).unwrap_or_default(),
            faces: Vec::new(),
            operation: (by as usize).checked_sub(1).and_then(|k| ops.get(k)).map(|o| o.id),
        };
        let mut faces = std::collections::BTreeSet::new();
        for &k in &members {
            let (Some(s), Some(Some((d, _, _)))) = (samples.get(k), found.get(k)) else { continue };
            region.area_mm2 += s.area;
            b.add(s.p);
            faces.insert(s.face);
            if d.abs() > region.deviation_mm.abs() {
                (region.deviation_mm, region.at) = (*d, s.p);
            }
        }
        if region.area_mm2 < min_area {
            rep.small_area_mm2 += region.area_mm2;
            continue;
        }
        for &k in &members {
            if let (Some(s), Some(Some((d, f, _)))) = (samples.get(k), found.get(k)) {
                rep.points.push(OffPoint { at: s.p, normal: s.n, half: s.half, deviation_mm: *d, finding: *f });
            }
        }
        if finding.is_missing_material() {
            rep.max_overcut_mm = rep.max_overcut_mm.max(-region.deviation_mm);
        } else {
            rep.max_left_mm = rep.max_left_mm.max(region.deviation_mm);
        }
        (region.min, region.max) = (b.min, b.max);
        region.faces = faces.into_iter().collect();
        rep.regions.push(region);
    }
    rep.region_count = rep.regions.len();
    // What is wrong first, then the largest.
    rep.regions.sort_by(|a, b| b.finding.is_wrong().cmp(&a.finding.is_wrong()).then(b.area_mm2.total_cmp(&a.area_mm2)));
    rep.regions.truncate(MAX_REGIONS);
    Ok(rep)
}
