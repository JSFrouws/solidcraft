//! 3-axis surface operations on the model's cutter-location (CL) height map: Z-level roughing,
//! parallel, waterline, scallop, pencil, spiral, radial, morphed spiral, project, horizontal
//! and steep-and-shallow finishing. With an operation orientation they run as 3+2 work.

use solidcore_record::{Vec2, Vec3};
use solidcraft_geom::Aabb2;
use solidcraft_geom::prelude::*;

use super::scallop_rings::Rule as ScallopRule;
use super::tip_passes::{self, TipWork};
use super::two_d::{adaptive_level, pocket_level, raster_passes, round_corners};
use super::{Context, Direction, OpKind, default_stepover, levels, sample_segment, simplify3};
use crate::heightmap::HeightMap;
use crate::linking::{Linker, Pass};
use crate::notice::{Issue, Notice, r3};
use crate::offset;
use crate::polyline::{self, Poly};
use crate::setup::Operation;
use crate::toolpath::Toolpath;
use crate::{CamError, Result};

pub fn generate(op: &Operation, ctx: &Context) -> Result<(Toolpath, Notice)> {
    if ctx.model.is_none_or(|m| m.is_empty()) {
        return Err(CamError::Geometry("3D operations need the model's bodies in the setup".into()));
    }
    match &op.kind {
        OpKind::Pocket3d { stepover, stepdown, direction, flat_area_detection, order_by_depth } => {
            pocket3d(op, ctx, LevelMotion::Rings { stepover: *stepover }, *stepdown, *direction, *flat_area_detection, *order_by_depth)
        }
        OpKind::Adaptive3d { optimal_load, stepdown, minimum_radius, direction, flat_area_detection } => pocket3d(
            op,
            ctx,
            LevelMotion::Adaptive { load: *optimal_load, min_r: *minimum_radius },
            *stepdown,
            *direction,
            *flat_area_detection,
            true,
        ),
        OpKind::Morph { stepover, direction } => morph(op, ctx, *stepover, *direction),
        OpKind::Parallel { stepover, angle_deg, direction, slope_min_deg, slope_max_deg } => {
            parallel(op, ctx, *stepover, *angle_deg, *direction, (*slope_min_deg, *slope_max_deg), None)
        }
        OpKind::Contour3d { stepdown, direction, slope_min_deg, slope_max_deg, flat_area_detection } => {
            waterline(op, ctx, *stepdown, *direction, (*slope_min_deg, *slope_max_deg), *flat_area_detection, None)
        }
        OpKind::Scallop { stepover, direction } => scallop(op, ctx, *stepover, *direction),
        OpKind::Pencil { min_angle_deg, passes, stepover } => pencil(op, ctx, *min_angle_deg, *passes, *stepover),
        OpKind::Spiral { stepover, center, max_radius } => spiral(op, ctx, *stepover, *center, *max_radius),
        OpKind::Radial { angle_step_deg, center, inner_radius } => radial(op, ctx, *angle_step_deg, *center, *inner_radius),
        OpKind::MorphedSpiral { stepover } => morphed_spiral(op, ctx, *stepover),
        OpKind::Project {} => project(op, ctx),
        OpKind::Horizontal { stepover, direction } => horizontal(op, ctx, *stepover, *direction),
        OpKind::SteepShallow { threshold_deg, steep_stepdown, shallow_stepover, angle_deg, steep_first, steep_direction } => {
            steep_shallow(op, ctx, *threshold_deg, *steep_stepdown, *shallow_stepover, *angle_deg, *steep_first, *steep_direction)
        }
        _ => Err(CamError::Param("not a 3D operation".into())),
    }
}

fn linker<'a>(op: &Operation, ctx: &'a Context) -> Linker<'a> {
    Linker { tool: ctx.tool, heights: ctx.heights, linking: op.linking, tolerance: ctx.tolerance }
}

/// The CL map over the machining boundary, with a blocked border and blocked cells outside the
/// boundary (`f64::INFINITY`), so regions extracted from it close along the boundary.
struct Surface {
    boundary: Vec<Poly>,
    /// Where the waterlines may run, and what the map covers: the boundary, or a little more
    /// around the part ([`Surface::build_for_walls`]).
    reach: Vec<Poly>,
    map: HeightMap,
    floor: f64,
    /// The slope of the CL surface per grid cell, smoothed over `slope_sigma` (built on first
    /// use): one field that every slope-limited pass reads, so passes that split where the
    /// slope crosses a limit all split on the same line.
    slope: std::sync::OnceLock<HeightMap>,
    slope_sigma: f64,
}

const BLOCKED: f64 = f64::INFINITY;

/// A step in the CL map steeper than this rise per run between neighbouring cells (about 72
/// degrees) is a cliff, a wall the tool runs down, and is kept out of the slope smoothing.
const CLIFF_RISE: f64 = 3.0;

/// How far past an outer wall the waterlines' region reaches, in map cells: a settled point
/// moves up to two, its grid cell's corners are one more away, and the part's outline is known
/// to about one.
const WALL_REACH_CELLS: f64 = 4.0;

impl Surface {
    fn build(ctx: &Context, tool: &crate::tool::Tool) -> Result<Surface> {
        let boundary = ctx.boundary()?;
        Self::build_within(ctx, tool, boundary.clone(), boundary)
    }

    /// The surface for operations that run waterlines. A boundary that is the part's outline
    /// grown by the tool's radius runs exactly where the tool stands against an outer wall (and
    /// with stock to leave, short of it). There a level's contour goes in and out of the
    /// boundary, or of the map's blocked cells, from point to point, and falls apart into
    /// hundreds of pieces. The waterlines and the map reach past the wall by the stock to leave
    /// and a few cells, so the contour stays whole; the other passes keep to the boundary.
    fn build_for_walls(ctx: &Context, tool: &crate::tool::Tool) -> Result<Surface> {
        use crate::boundary::{Containment, Source};
        let boundary = ctx.boundary()?;
        let plan = &ctx.boundary;
        let around_part = plan.source == Source::Part && plan.containment == Containment::Outside && plan.offset >= 0.0;
        let reach = if around_part {
            let cell = ctx.cell_for(&polyline::bounds_of(&boundary));
            offset::offset_set(&boundary, ctx.stock_to_leave_radial.max(0.0) + cell * WALL_REACH_CELLS, ctx.tolerance)?
        } else {
            boundary.clone()
        };
        Self::build_within(ctx, tool, boundary, reach)
    }

    fn build_within(ctx: &Context, tool: &crate::tool::Tool, boundary: Vec<Poly>, reach: Vec<Poly>) -> Result<Surface> {
        let b = polyline::bounds_of(&reach);
        let floor = ctx.heights.bottom.min(ctx.model_z().0) - 1.0;
        let cell = ctx.cell_for(&b);
        let bounds = b.inflated(cell * 2.0);
        let mut map = ctx.cl_map(tool, &bounds, floor)?;
        let (nx, ny) = (map.nx, map.ny);
        map.fill(|i, j, p, z| {
            let border = i == 0 || j == 0 || i + 1 == nx || j + 1 == ny;
            if border || !polyline::set_contains(&reach, p) { BLOCKED } else { z }
        });
        // The slope is smoothed over a fifth of the tool radius: grid noise of a few tenths of a
        // degree otherwise moves a slope limit's line by millimetres where the slope changes
        // slowly, and passes on either side of the limit stop on different lines.
        let slope_sigma = (ctx.tool.radius() * 0.2).max(map.cell * 2.0);
        Ok(Surface { boundary, reach, map, floor, slope: std::sync::OnceLock::new(), slope_sigma })
    }

    /// Slope of the CL surface at `p`, degrees from horizontal: the smoothed slope field,
    /// interpolated between cells.
    fn slope_deg(&self, p: Vec2) -> f64 {
        self.slope.get_or_init(|| self.slope_field()).sample(p)
    }

    /// The raw slope per cell (central differences; a blocked neighbour reads as the floor),
    /// smoothed with a Gaussian of `slope_sigma` over the cells inside the boundary. Blocked
    /// cells take the smoothed value of the cells around them, so interpolation near the
    /// boundary stays finite.
    ///
    /// Cliffs are not smoothed: a cell that differs from one of its eight neighbours by more
    /// than [`CLIFF_RISE`] times their distance (where the tool runs down a wall, the CL map
    /// drops within a cell or two) keeps the slope of its steepest such step, and is left out
    /// of the blur. Blurred with the flats on either side, a wall one or two cells wide would
    /// read as a gentle slope, and a slope limit would drop the waterlines down it.
    fn slope_field(&self) -> HeightMap {
        let m = &self.map;
        let (nx, ny, h) = (m.nx, m.ny, m.cell);
        let at = |i: usize, j: usize| m.get(i, j).filter(|z| z.is_finite()).unwrap_or(self.floor);
        let mut raw = vec![f64::NAN; m.z.len()];
        for j in 0..ny {
            for i in 0..nx {
                if !m.get(i, j).is_some_and(f64::is_finite) {
                    continue;
                }
                let (il, ir) = (i.saturating_sub(1), (i + 1).min(nx - 1));
                let (jd, ju) = (j.saturating_sub(1), (j + 1).min(ny - 1));
                let zx = if ir > il { (at(ir, j) - at(il, j)) / ((ir - il) as f64 * h) } else { 0.0 };
                let zy = if ju > jd { (at(i, ju) - at(i, jd)) / ((ju - jd) as f64 * h) } else { 0.0 };
                raw[j * nx + i] = (zx * zx + zy * zy).sqrt().atan().to_degrees();
            }
        }
        let mut cliff = vec![f64::NAN; m.z.len()];
        for j in 0..ny {
            for i in 0..nx {
                let Some(z0) = m.get(i, j).filter(|z| z.is_finite()) else { continue };
                let mut steepest = 0.0f64;
                for (di, dj) in [(-1i64, -1i64), (0, -1), (1, -1), (-1, 0), (1, 0), (-1, 1), (0, 1), (1, 1)] {
                    let (ii, jj) = (i as i64 + di, j as i64 + dj);
                    if ii < 0 || jj < 0 {
                        continue;
                    }
                    let Some(z1) = m.get(ii as usize, jj as usize).filter(|z| z.is_finite()) else { continue };
                    let run = h * ((di * di + dj * dj) as f64).sqrt();
                    let rise = (z1 - z0).abs() / run;
                    if rise > CLIFF_RISE {
                        steepest = steepest.max(rise);
                    }
                }
                if steepest > 0.0 {
                    cliff[j * nx + i] = steepest.atan().to_degrees();
                    raw[j * nx + i] = f64::NAN;
                }
            }
        }
        // The steepest cliff cell among a cell's eight neighbours (0 with none).
        let beside_cliff = |i: usize, j: usize| {
            (j.saturating_sub(1)..=(j + 1).min(ny - 1))
                .flat_map(|b| (i.saturating_sub(1)..=(i + 1).min(nx - 1)).map(move |a| (a, b)))
                .map(|(a, b)| cliff[b * nx + a])
                .filter(|c| c.is_finite())
                .fold(0.0f64, f64::max)
        };
        let sigma = (self.slope_sigma / h).max(0.5);
        let reach = ((sigma * 3.0).ceil() as usize).clamp(1, 40);
        let weights: Vec<f64> = (0..=reach).map(|k| (-((k * k) as f64) / (2.0 * sigma * sigma)).exp()).collect();
        // Separable normalised convolution: value and weight blurred alike (along X here, then
        // along Y below), then divided.
        let blur_x = |src: &[f64]| -> Vec<(f64, f64)> {
            let mut out = vec![(0.0, 0.0); src.len()];
            for j in 0..ny {
                for i in 0..nx {
                    let (mut s, mut w) = (0.0, 0.0);
                    for (k, wk) in weights.iter().enumerate() {
                        for sign in [-1i64, 1] {
                            if k == 0 && sign == 1 {
                                continue;
                            }
                            let ii = i as i64 + sign * k as i64;
                            if ii < 0 || ii >= nx as i64 {
                                continue;
                            }
                            let v = src[j * nx + ii as usize];
                            if v.is_finite() {
                                s += v * wk;
                                w += wk;
                            }
                        }
                    }
                    out[j * nx + i] = (s, w);
                }
            }
            out
        };
        let first = blur_x(&raw);
        // Second pass over the first pass's (sum, weight) pairs.
        let mut z = vec![90.0; raw.len()];
        for j in 0..ny {
            for i in 0..nx {
                let (mut s, mut w) = (0.0, 0.0);
                for (k, wk) in weights.iter().enumerate() {
                    for sign in [-1i64, 1] {
                        if k == 0 && sign == 1 {
                            continue;
                        }
                        let jj = j as i64 + sign * k as i64;
                        if jj < 0 || jj >= ny as i64 {
                            continue;
                        }
                        let (fs, fw) = first[jj as usize * nx + i];
                        s += fs * wk;
                        w += fw * wk;
                    }
                }
                let c = cliff[j * nx + i];
                if c.is_finite() {
                    z[j * nx + i] = c;
                } else if w > 1e-12 {
                    z[j * nx + i] = s / w;
                    // A cell beside a cliff takes the cliff's slope: where a flat meets a wall
                    // the level line at the flat's height runs between the two, and with one
                    // corner of each grid cell steep and one gentle it would fall apart into
                    // crumbs.
                    let b = beside_cliff(i, j);
                    if b > z[j * nx + i] {
                        z[j * nx + i] = b;
                    }
                }
            }
        }
        HeightMap { origin: m.origin, cell: h, nx, ny, z }
    }

    /// `p` lies in a grid cell with a blocked corner: the waterlines read blocked cells as the
    /// floor, so a level contour there follows the boundary's edge, not the surface, and on a
    /// boundary that crosses the part (inside containment) it runs below the surface.
    fn near_blocked(&self, p: Vec2) -> bool {
        let m = &self.map;
        let (fi, fj) = (((p.x - m.origin.x) / m.cell).floor(), ((p.y - m.origin.y) / m.cell).floor());
        if !(fi.is_finite() && fj.is_finite()) || fi < 0.0 || fj < 0.0 {
            return true;
        }
        let (i, j) = (fi as usize, fj as usize);
        [(i, j), (i + 1, j), (i, j + 1), (i + 1, j + 1)].iter().any(|&(a, b)| m.get(a, b).is_none_or(|z| !z.is_finite()))
    }

    /// The region where the tool may sit at height `z` without touching the surface: loops of
    /// `{CL < z}` inside the boundary.
    fn free_region(&self, z: f64) -> Vec<Poly> {
        free_region_of(&self.map, z)
    }

    /// The part of the free region at `z` where the tool still cuts the rest stock: tool
    /// positions with material standing above `z + margin` closer than `r - margin` to the tool
    /// axis, and reaching below `roof - margin` (the level above: what this level clears; the
    /// stock's bottom per cell in `floor`, where the stock was turned over and holds air under
    /// a web). The margin leaves a skin thinner than it (an earlier operation's stock to leave)
    /// to finishing instead of retracing every wall.
    fn rest_region(&self, rest: &HeightMap, floor: Option<&HeightMap>, r: f64, z: f64, roof: f64, margin: f64) -> Vec<Poly> {
        // Material hangs into this level's slab where its underside is below the roof. (Not
        // `roof - margin`: a margin over the step-down would skip the last slab of a web cut
        // from below and leave a skin as thin as the margin.)
        let near = material_distance(rest, floor, z + margin, roof - 1e-3);
        let reach = r - margin;
        let mut map = HeightMap { origin: self.map.origin, cell: self.map.cell, nx: self.map.nx, ny: self.map.ny, z: self.map.z.clone() };
        for j in 0..map.ny {
            for i in 0..map.nx {
                if !map.get(i, j).is_some_and(f64::is_finite) {
                    continue;
                }
                let p = map.point(i, j);
                let (ri, rj) = (((p.x - rest.origin.x) / rest.cell).round(), ((p.y - rest.origin.y) / rest.cell).round());
                let d = if ri < 0.0 || rj < 0.0 || ri >= rest.nx as f64 || rj >= rest.ny as f64 {
                    f64::INFINITY
                } else {
                    near.get(rj as usize * rest.nx + ri as usize).copied().unwrap_or(f64::INFINITY)
                };
                if d > reach {
                    map.set(i, j, BLOCKED);
                }
            }
        }
        free_region_of(&map, z)
    }

    /// The CL map with blocked cells read as the floor, for [`Surface::waterlines_on`]; built
    /// once for all the levels of an operation.
    fn clipped(&self) -> HeightMap {
        HeightMap {
            origin: self.map.origin,
            cell: self.map.cell,
            nx: self.map.nx,
            ny: self.map.ny,
            z: self.map.z.iter().map(|v| if v.is_finite() { *v } else { self.floor }).collect(),
        }
    }

    /// Level contours of the CL surface at `z` (where the tool touches the surface at this
    /// height), as polylines clipped to the unblocked area; `clipped` from [`Surface::clipped`].
    /// The grid's contour is interpolated across cells, which is off by up to a cell where the
    /// surface is steep, so each point is settled on the level with exact drops (`drop_z`)
    /// before the loop is simplified, within `tol`. Points by the boundary's edge are left as
    /// they are: the waterlines drop them.
    fn waterlines_on(&self, clipped: &HeightMap, z: f64, drop_z: &dyn Fn(Vec2) -> f64, tol: f64) -> Vec<Poly> {
        clipped
            .contours(z)
            .iter()
            .map(|l| {
                let settled: Poly = l
                    .iter()
                    .map(|p| {
                        if self.near_blocked(*p) {
                            return *p;
                        }
                        let q = settle_on_level(drop_z, clipped, *p, z, tol);
                        if self.near_blocked(q) { *p } else { q }
                    })
                    .collect();
                polyline::simplify_closed(&settled, (tol * 0.5).min(self.map.cell * 0.3))
            })
            .filter(|l| l.len() >= 3)
            .collect()
    }

    /// Heights of flat areas: CL values shared by many cells.
    fn flat_levels(&self, tol: f64) -> Vec<f64> {
        self.flat_runs(tol).into_iter().map(|(_, middle, _)| middle).collect()
    }

    /// The runs of CL values within `tol` of each other that many cells share, rising: the
    /// lowest value, the middle one (half the cells are below it) and the highest.
    fn flat_runs(&self, tol: f64) -> Vec<(f64, f64, f64)> {
        let mut vals: Vec<f64> = self.map.z.iter().copied().filter(|v| v.is_finite() && *v > self.floor + 1e-6).collect();
        vals.sort_by(f64::total_cmp);
        let n = vals.len();
        let min_run = (n / 200).max(50);
        let mut out = Vec::new();
        let mut i = 0;
        while i < n {
            let mut j = i;
            while j < n && vals[j] - vals[i] <= tol {
                j += 1;
            }
            if j - i >= min_run {
                out.push((vals[i], vals[(i + j) / 2], vals[j - 1]));
                i = j;
            } else {
                i += 1;
            }
        }
        out
    }

    /// The cells the tool rests level on: the map runs on from them, along x and along y, to at
    /// least one side at under half a degree. The cells along the foot of a wall or the edge of
    /// a face are level to one side; on a slope neither side is.
    fn level_cells(&self) -> Vec<bool> {
        let m = &self.map;
        let rise = m.cell * 0.5_f64.to_radians().tan();
        (0..m.z.len())
            .map(|k| {
                let (i, j) = (k % m.nx.max(1), k / m.nx.max(1));
                let Some(v) = m.get(i, j).filter(|v| v.is_finite()) else { return false };
                let near = |a: usize, b: usize| m.get(a, b).is_some_and(|w| (w - v).abs() <= rise);
                (near(i.wrapping_sub(1), j) || near(i + 1, j)) && (near(i, j.wrapping_sub(1)) || near(i, j + 1))
            })
            .collect()
    }
}

/// The cells of `band` that lie in a part of it at least five cells wide: an opening of the
/// mask by a disc two cells in radius.
fn wide_cells(band: &[bool], nx: usize, ny: usize) -> Vec<bool> {
    let disc: Vec<(i64, i64)> = (-2..=2).flat_map(|a: i64| (-2..=2).map(move |b: i64| (a, b))).filter(|(a, b)| a * a + b * b <= 4).collect();
    let at = |mask: &[bool], i: i64, j: i64| {
        i >= 0 && j >= 0 && i < nx as i64 && j < ny as i64 && mask.get(j as usize * nx + i as usize).copied().unwrap_or(false)
    };
    let pass = |mask: &[bool], all: bool| -> Vec<bool> {
        (0..mask.len())
            .map(|k| {
                let (i, j) = ((k % nx.max(1)) as i64, (k / nx.max(1)) as i64);
                let mut cells = disc.iter().map(|(a, b)| at(mask, i + a, j + b));
                if all { cells.all(|c| c) } else { cells.any(|c| c) }
            })
            .collect()
    };
    pass(&pass(band, true), false)
}

/// Splits a polyline into pieces where `keep` holds and `margin` is not negative. Where only the
/// margin changes sign between two points, the piece ends (or starts) exactly where it crosses
/// zero on the straight move between them, so two pass sets split by opposite margins (a slope
/// limit seen from either side) end on the same line. Also returns whether every point was
/// kept: the one piece is then the whole polyline (a closed loop stays closed). A piece's
/// length does not tell: a loop that leaves the range only at its first point loses that point
/// and its copy at the end, gains the two crossings, and keeps its length.
pub(crate) fn split_where(points: &[Vec3], keep: impl Fn(&Vec3) -> bool, margin: impl Fn(Vec2) -> f64) -> (Vec<Vec<Vec3>>, bool) {
    let xy = |p: &Vec3| Vec2::new(p.x, p.y);
    let lerp = |a: &Vec3, b: &Vec3, t: f64| Vec3::new(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t);
    let crossing = |a: &Vec3, b: &Vec3| {
        // a's margin and b's have opposite signs: bisect the move to where it is zero.
        let (mut lo, mut hi) = (0.0, 1.0);
        let inside_a = margin(xy(a)) >= 0.0;
        for _ in 0..30 {
            let mid = (lo + hi) * 0.5;
            if (margin(xy(&lerp(a, b, mid))) >= 0.0) == inside_a {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lerp(a, b, if inside_a { lo } else { hi })
    };
    let mut out = Vec::new();
    let mut cur: Vec<Vec3> = Vec::new();
    let mut prev: Option<(&Vec3, bool, bool)> = None;
    let mut all_kept = true;
    for p in points {
        let (k, m) = (keep(p), margin(xy(p)) >= 0.0);
        all_kept &= k && m;
        if let Some((a, ka, ma)) = prev
            && ka
            && k
            && ma != m
        {
            if m {
                cur.clear();
            }
            cur.push(crossing(a, p));
        }
        if k && m {
            cur.push(*p);
        } else if cur.len() >= 2 {
            out.push(std::mem::take(&mut cur));
        } else {
            cur.clear();
        }
        prev = Some((p, k, m));
    }
    if cur.len() >= 2 {
        out.push(cur);
    }
    let whole = all_kept && out.len() == 1;
    (out, whole)
}

/// The margin of a slope limit at `p`: not negative where the slope is within `[lo, hi]`.
fn slope_margin(surf: &Surface, slope: Option<(f64, f64)>, p: Vec2) -> f64 {
    slope.map_or(1.0, |(lo, hi)| {
        let s = surf.slope_deg(p);
        (s - lo).min(hi - s)
    })
}

/// How a Z level is cleared: contour-parallel rings at the stepover, or adaptively at the
/// optimal load with corners rounded to the minimum radius.
#[derive(Clone, Copy)]
enum LevelMotion {
    Rings { stepover: f64 },
    Adaptive { load: f64, min_r: f64 },
}

#[allow(clippy::too_many_arguments)]
fn pocket3d(
    op: &Operation,
    ctx: &Context,
    motion: LevelMotion,
    stepdown: f64,
    direction: Direction,
    flat_area_detection: bool,
    order_by_depth: bool,
) -> Result<(Toolpath, Notice)> {
    let tool = ctx.tool;
    let vtool = ctx.virtual_tool();
    let stepover = match motion {
        LevelMotion::Rings { stepover } if stepover > 0.0 => stepover,
        LevelMotion::Adaptive { load, .. } if load > 0.0 => load,
        LevelMotion::Rings { .. } => default_stepover(tool, false),
        LevelMotion::Adaptive { .. } => tool.diameter * 0.2,
    };
    let stepdown = super::step_or_default("stepdown", stepdown, tool.diameter * 0.5, ctx.tolerance)?;
    let min_r = match motion {
        LevelMotion::Adaptive { min_r, .. } if min_r > 0.0 => min_r,
        _ => tool.radius() * 0.5,
    };
    let adaptive = matches!(motion, LevelMotion::Adaptive { .. });
    let mut trochoids = 0usize;
    let mut rounded_smaller = 0usize;
    let surf = Surface::build(ctx, &vtool)?;
    let (_, stock_top) = ctx.stock_z();
    let top = ctx.heights.top.min(stock_top);
    let mut gentle = TipWork::new(op, ctx, top)?;
    let mut level = |tp: &mut Toolpath, lk: &Linker, region: &[Poly], z: f64, from_z: f64| -> Result<usize> {
        let region = &polyline::normalize_set(region)[..];
        let smoothed;
        let edge = if adaptive {
            let (s, reduced) = round_corners(region, min_r, stepover, ctx.tolerance)?;
            rounded_smaller += reduced;
            smoothed = polyline::normalize_set(&s);
            &smoothed[..]
        } else {
            region
        };
        // The part itself stands beyond a tip, not the stock outside the boundary.
        let treated = match &mut gentle {
            Some(g) => g.plan(edge, vtool.radius(), z, &|p| surf.map.sample_max(p).is_finite() && surf.map.sample(p) > z)?,
            None => Vec::new(),
        };
        let skip: Vec<Poly> = treated.iter().map(|t| t.ring.clone()).collect();
        let before = tp.moves.len();
        let rings = if adaptive {
            let (r, t) = adaptive_level(tp, lk, region, edge, z, stepover, direction, from_z, ctx.tolerance, &skip)?;
            trochoids += t;
            r
        } else {
            pocket_level(tp, lk, region, z, stepover, direction, true, from_z, ctx.tolerance, &skip)?
        };
        if let Some(g) = &mut gentle {
            g.cut(tp, before, lk, edge, &treated, z, from_z, stepover, direction)?;
        }
        Ok(rings)
    };
    let bottom = ctx.heights.bottom.max(ctx.model_z().0) + ctx.stock_to_leave_axial;
    let mut zs = levels(top, bottom, stepdown)?;
    if flat_area_detection {
        for f in surf.flat_levels(ctx.tolerance) {
            if f > bottom - 1e-6 && f < top - 1e-6 && !zs.iter().any(|z| (z - f).abs() < ctx.tolerance * 2.0) {
                zs.push(f);
            }
        }
    }
    // A level just over the top of each fixture kept clear of (a sprue): the stock standing on
    // it is cut down to the sprue, not left up to a step-down high.
    // (A level just under it, where the tool would touch the sprue, gives way to it.)
    for f in fixture_tops(ctx) {
        if f > bottom - 1e-6 && f < top - 1e-6 && !zs.iter().any(|z| (z - f).abs() < 1e-9) {
            zs.retain(|z| !(*z < f && f - *z < ctx.tolerance * 2.0));
            zs.push(f);
        }
    }
    zs.sort_by(|a, b| b.total_cmp(a));
    let lk = linker(op, ctx);
    let mut tp = Toolpath::new();
    let mut notice = Notice::default();
    let mut from_z = ctx.heights.feed;
    let mut rings = 0usize;
    let eps = ctx.tolerance * 0.5;
    let rest_margin = ctx.rest.map_or(0.0, |r| (r.cell * 1.5).max(ctx.tolerance * 5.0));
    // Regions per level, each a set of loops; with order_by_depth, regions are grouped by
    // the area they lie in and each area is cut to the bottom before the next.
    // Rest machining cuts only where the earlier operations left material for this tool.
    // Levels are independent (a level's roof is the level above it): computed in parallel,
    // kept top down.
    let idx: Vec<usize> = (0..zs.len()).collect();
    let per_level: Vec<(f64, Vec<Poly>)> = crate::par::map(&idx, |&k| {
        let z = zs.get(k).copied().unwrap_or(bottom);
        let roof = if k == 0 { top } else { zs.get(k - 1).copied().unwrap_or(top) };
        let region = match ctx.rest {
            Some(rest) => surf.rest_region(rest, ctx.rest_floor, tool.radius(), z, roof.max(z + rest_margin * 2.0), rest_margin),
            None => surf.free_region(z + eps),
        };
        (z, region)
    })
    .into_iter()
    .filter(|(_, region)| !region.is_empty())
    .collect();
    if order_by_depth {
        // Group by the outer loop at the top level each region's probe falls in.
        let tops: Vec<Poly> = per_level.first().map(|(_, r)| r.iter().filter(|p| polyline::is_ccw(p)).cloned().collect()).unwrap_or_default();
        let mut groups: Vec<Vec<(f64, Vec<Poly>)>> = vec![Vec::new(); tops.len().max(1)];
        for (z, region) in &per_level {
            let mut by_group: Vec<Vec<Poly>> = vec![Vec::new(); tops.len().max(1)];
            for loop_ in region {
                let probe = polyline::interior_probe(loop_);
                let g = tops.iter().position(|t| polyline::contains(t, probe)).unwrap_or(0);
                if let Some(v) = by_group.get_mut(g) {
                    v.push(loop_.clone());
                }
            }
            for (g, loops) in by_group.into_iter().enumerate() {
                if !loops.is_empty()
                    && let Some(gr) = groups.get_mut(g)
                {
                    gr.push((*z, polyline::normalize_set(&loops)));
                }
            }
        }
        for group in groups {
            let mut fz = from_z;
            for (z, region) in group {
                rings += level(&mut tp, &lk, &region, z, fz)?;
                fz = z;
            }
            lk.retract(&mut tp)?;
        }
    } else {
        for (z, region) in &per_level {
            rings += level(&mut tp, &lk, region, *z, from_z)?;
            from_z = *z;
        }
    }
    if adaptive {
        // The rings keep to the load, but a stay-down link or an entry can still meet stock
        // that an earlier level or area left standing: check them against the stock as the
        // moves before them leave it.
        let mut stock = match ctx.rest {
            Some(rest) => crate::simulate::StockMap { map: rest.clone(), bottom: ctx.stock_z().0, floor: ctx.rest_floor.cloned() },
            // A quarter of the radius: the check sees material 1.5 cells or more inside the
            // tool's edge, and a bite narrower than that is no deeper cut worth a detour.
            None => stock_in_frame(ctx, (tool.radius() / 4.0).max(ctx.tolerance))?,
        };
        // The check sees material from a cell and a half inside the tool's edge: with cells
        // coarser than half the radius it would see too little to go by.
        if stock.map.cell > tool.radius() * 0.5 {
            notice.issue(Issue::warning(
                "links_unchecked",
                format!(
                    "links and entries were not checked against standing stock: the stock map's {:.2} mm cells are too coarse for this tool",
                    stock.map.cell
                ),
            ));
        } else {
            let g = crate::linking::guard_links_and_entries(&mut tp, &lk, &mut stock, stepdown)?;
            if g.links_lifted > 0 {
                notice.value("links_lifted", g.links_lifted);
            }
            if g.entries_ramped > 0 {
                notice.value("entries_ramped", g.entries_ramped);
            }
            if g.entries_plunged > 0 {
                notice.issue(Issue::warning(
                    "deep_plunge",
                    format!("{} entries plunge through more than the stepdown of uncut material with no pass to ramp along", g.entries_plunged),
                ));
            }
        }
        if rounded_smaller > 0 {
            // Rounding at the full radius would have dropped a thin part of these areas.
            notice.value("areas_rounded_smaller", rounded_smaller);
        }
    }
    lk.retract_clearance(&mut tp)?;
    notice.value("levels", zs.len());
    notice.value("rings", rings);
    if adaptive {
        notice.value("trochoids", trochoids);
        notice.value("optimal_load_mm", r3(stepover));
    }
    notice.value("cl_cells", surf.map.z.len());
    if let Some(g) = &gentle {
        g.report(op, &mut notice);
    }
    Ok((tp, notice))
}

/// The stock as a map in the operation's frame, at about `cell`. Seen from a tilted frame (3+2
/// work), it is its outline filled up to its highest point: more material than there is, so a
/// check against it errs on the safe side.
fn stock_in_frame(ctx: &Context, cell: f64) -> Result<crate::simulate::StockMap> {
    let outline = ctx.stock_outline();
    let b = polyline::bounds_of(&outline);
    let cell = cell.max(((b.max.x - b.min.x) * (b.max.y - b.min.y) / 4.0e6).sqrt());
    if ctx.frame == crate::frame::Frame::IDENTITY {
        return crate::simulate::StockMap::new(&ctx.stock, cell);
    }
    let (lo, hi) = ctx.stock_z();
    let shape = crate::setup::StockShape::Box { min: Vec3::new(b.min.x, b.min.y, lo), max: Vec3::new(b.max.x, b.max.y, hi) };
    let mut stock = crate::simulate::StockMap::new(&shape, cell)?;
    for j in 0..stock.map.ny {
        for i in 0..stock.map.nx {
            if !polyline::set_contains(&outline, stock.map.point(i, j)) {
                stock.map.set(i, j, f64::NEG_INFINITY);
            }
        }
    }
    Ok(stock)
}

/// Morph: passes morphed between the two rails (in XY), dropped onto the surface.
fn morph(op: &Operation, ctx: &Context, stepover: f64, direction: Direction) -> Result<(Toolpath, Notice)> {
    let a = &ctx.geometry.chain_a;
    let b = &ctx.geometry.chain_b;
    if a.len() < 2 || b.len() < 2 {
        return Err(CamError::Geometry("morph needs two rails of at least two points each (geometry: rails)".into()));
    }
    let tool = ctx.tool;
    let vtool = ctx.virtual_tool();
    let stepover = if stepover > 0.0 { stepover } else { default_stepover(tool, true) };
    let surf = Surface::build(ctx, &vtool)?;
    let step = sample_step(ctx);
    let len: f64 = a.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>().max(b.windows(2).map(|w| w[0].dist(w[1])).sum());
    let n = ((len / step).ceil() as usize).clamp(2, 200_000);
    let ra = super::multi_axis::resample_open(a, n);
    let rb = super::multi_axis::resample_open(b, n);
    let width = ra.iter().zip(&rb).map(|(p, q)| Vec2::new(p.x, p.y).dist(Vec2::new(q.x, q.y))).fold(0.0, f64::max);
    let m = ((width / stepover).ceil() as usize).clamp(1, 100_000);
    let mut passes: Vec<Pass> = Vec::new();
    for k in 0..=m {
        let t = k as f64 / m as f64;
        let mut row: Vec<Vec2> = (0..n).map(|i| ra[i].lerp(rb[i], t)).map(|p| Vec2::new(p.x, p.y)).collect();
        if direction == Direction::Both && k % 2 == 1 {
            row.reverse();
        }
        for piece in drop_polyline(ctx, &surf, &vtool, &row, step, None) {
            passes.push(Pass { points: piece, closed: false });
        }
    }
    let lk = linker(op, ctx);
    let mut tp = Toolpath::new();
    run_surface_passes(&lk, &mut tp, &passes, ctx, &surf, &vtool, if direction == Direction::Both { stepover * 2.5 } else { 0.0 })?;
    lk.retract_clearance(&mut tp)?;
    let mut notice = Notice::default();
    notice.value("passes", passes.len());
    notice.value("width_mm", r3(width));
    notice.value("stepover_mm", r3(stepover));
    Ok((tp, notice))
}

/// Samples a 2D polyline onto the surface: exact drops at `step` spacing, clamped to the
/// bottom height and simplified to the tolerance.
fn drop_polyline(ctx: &Context, surf: &Surface, tool: &crate::tool::Tool, pts: &[Vec2], step: f64, slope: Option<(f64, f64)>) -> Vec<Vec<Vec3>> {
    drop_polyline_within(ctx, surf, &surf.boundary, tool, pts, step, slope)
}

/// [`drop_polyline`], kept inside the region `within` instead of the boundary.
fn drop_polyline_within(
    ctx: &Context,
    surf: &Surface,
    within: &[Poly],
    tool: &crate::tool::Tool,
    pts: &[Vec2],
    step: f64,
    slope: Option<(f64, f64)>,
) -> Vec<Vec<Vec3>> {
    let bottom = ctx.heights.bottom;
    let top = ctx.heights.top;
    let mut dense: Vec<Vec2> = Vec::new();
    for w in pts.windows(2) {
        let s = sample_segment(w[0], w[1], step);
        if dense.is_empty() {
            dense.extend(s);
        } else {
            dense.extend(s.into_iter().skip(1));
        }
    }
    if pts.len() == 1 {
        dense.push(pts[0]);
    }
    let drop_at = |p: Vec2| {
        let z = ctx.drop(tool, p, surf.floor).map_or(surf.floor, |c| c.z);
        Vec3::new(p.x, p.y, z.clamp(bottom, top.max(bottom)))
    };
    // The spacing holds the chord error where the tool's path bends no tighter than the
    // surface's own curve; where the tool climbs a step its path turns round the step's edge,
    // and a straight move between two samples cuts across the turn into the part. Each span is
    // split where the tool's height half way along is off the straight move by more than the
    // tolerance.
    let mut dropped: Vec<Vec3> = Vec::with_capacity(dense.len());
    if let Some(&first) = dense.first() {
        dropped.push(drop_at(first));
    }
    for w in dense.windows(2) {
        let (Some(&a), b) = (dropped.last(), drop_at(w[1])) else { continue };
        refine_span(&drop_at, a, b, ctx.tolerance, 16, &mut dropped);
    }
    let in_bounds = |p: &Vec3| polyline::set_contains(within, Vec2::new(p.x, p.y));
    split_where(&dropped, in_bounds, |p| slope_margin(surf, slope, p))
        .0
        .into_iter()
        .map(|mut piece| {
            // A piece that stops where the slope crosses a limit ends part way along the straight
            // move between two samples, which may sag below the surface by up to its chord
            // error: that end is lifted onto the surface.
            let lift = |end: &mut Vec3| end.z = end.z.max(drop_at(Vec2::new(end.x, end.y)).z);
            if let Some(end) = piece.first_mut() {
                lift(end);
            }
            if let Some(end) = piece.last_mut() {
                lift(end);
            }
            simplify3(&piece, ctx.tolerance)
        })
        .collect()
}

/// Appends the tool's path from `a` to `b` (both on it) to `out`, `b` included: the straight
/// move, or where the tool's height half way along is off it by more than `tol`, the two halves
/// refined the same way, at most `depth` times and no shorter than `tol`.
fn refine_span(drop_at: &dyn Fn(Vec2) -> Vec3, a: Vec3, b: Vec3, tol: f64, depth: u32, out: &mut Vec<Vec3>) {
    let (a2, b2) = (Vec2::new(a.x, a.y), Vec2::new(b.x, b.y));
    if depth == 0 || a2.dist(b2) <= tol {
        out.push(b);
        return;
    }
    let m = drop_at(a2.lerp(b2, 0.5));
    if (m.z - (a.z + b.z) * 0.5).abs() <= tol {
        out.push(b);
        return;
    }
    refine_span(drop_at, a, m, tol, depth - 1, out);
    refine_span(drop_at, m, b, tol, depth - 1, out);
}

/// The sample spacing along a pass for a chord error of the tolerance on a surface the tool
/// radius can follow.
fn sample_step(ctx: &Context) -> f64 {
    (8.0 * ctx.tolerance * ctx.tool.radius()).sqrt().clamp(ctx.tolerance * 2.0, ctx.tool.diameter)
}

#[allow(clippy::too_many_arguments)]
fn parallel(
    op: &Operation,
    ctx: &Context,
    stepover: f64,
    angle_deg: f64,
    direction: Direction,
    slope: (f64, f64),
    surface: Option<&Surface>,
) -> Result<(Toolpath, Notice)> {
    let tool = ctx.tool;
    let vtool = ctx.virtual_tool();
    let stepover = if stepover > 0.0 { stepover } else { default_stepover(tool, true) };
    let built;
    let surf = match surface {
        Some(s) => s,
        None => {
            built = Surface::build(ctx, &vtool)?;
            &built
        }
    };
    let rows = raster_passes(&surf.boundary, stepover, angle_deg.to_radians(), direction == Direction::Both, ctx.tolerance)?;
    let step = sample_step(ctx);
    let slope_opt = if slope.0 <= 0.0 && slope.1 >= 90.0 { None } else { Some(slope) };
    // Rows are independent: dropped in parallel, kept in raster order.
    let passes: Vec<Pass> = crate::par::map(&rows, |row| drop_polyline(ctx, surf, &vtool, row, step, slope_opt))
        .into_iter()
        .flatten()
        .map(|piece| Pass { points: piece, closed: false })
        .collect();
    let lk = linker(op, ctx);
    let mut tp = Toolpath::new();
    run_surface_passes(&lk, &mut tp, &passes, ctx, surf, &vtool, stepover * 2.5)?;
    lk.retract_clearance(&mut tp)?;
    let mut notice = Notice::default();
    notice.value("passes", passes.len());
    notice.value("stepover_mm", r3(stepover));
    if tool.corner_radius() <= 0.0 {
        notice.issue(Issue::info("flat_tool_finishing", "a flat end mill leaves steps on sloped surfaces; a ball or bull-nose tool follows them"));
    }
    Ok((tp, notice))
}

/// Links surface passes: consecutive passes whose ends are within `stay_down` are joined by a
/// move along the surface (dropped samples), others by a retract.
fn run_surface_passes(
    lk: &Linker,
    tp: &mut Toolpath,
    passes: &[Pass],
    ctx: &Context,
    surf: &Surface,
    tool: &crate::tool::Tool,
    stay_down: f64,
) -> Result<()> {
    let f = ctx.tool.feeds;
    for pass in passes {
        let Some(&start) = pass.points.first() else { continue };
        let linked = match tp.last_position() {
            Some(cur) if cur.z < ctx.heights.retract && Vec2::new(cur.x, cur.y).dist(Vec2::new(start.x, start.y)) <= stay_down => {
                // Link along the surface, never below the lower of its two ends: beside a wall
                // the surface under the tool is the floor, and the link would run down the wall
                // to it and back up.
                let lowest = cur.z.min(start.z);
                let a = Vec2::new(cur.x, cur.y);
                let b = Vec2::new(start.x, start.y);
                if steps_down_clear(ctx, surf, cur, start) {
                    tp.push(crate::toolpath::Move::new(crate::toolpath::MoveKind::Link, start, f.cutting))?;
                    true
                } else if let [link] = drop_polyline_within(ctx, surf, &surf.reach, tool, &[a, b], sample_step(ctx), None).as_slice() {
                    for p in link.iter().skip(1) {
                        tp.push(crate::toolpath::Move::new(
                            crate::toolpath::MoveKind::Link,
                            Vec3::new(p.x, p.y, (p.z + ctx.stock_to_leave_axial.max(0.0)).max(lowest)),
                            f.cutting,
                        ))?;
                    }
                    tp.push(crate::toolpath::Move::new(crate::toolpath::MoveKind::Link, start, f.cutting))?;
                    true
                } else {
                    false
                }
            }
            _ => false,
        };
        if !linked {
            lk.retract(tp)?;
            let h = tp.last_position().map_or(ctx.heights.clearance, |p| p.z.max(ctx.heights.retract));
            tp.rapid(Vec3::new(start.x, start.y, h))?;
            tp.rapid(Vec3::new(start.x, start.y, ctx.heights.feed.max(start.z)))?;
            tp.push(crate::toolpath::Move::new(crate::toolpath::MoveKind::Plunge, start, f.plunge))?;
        }
        for p in pass.points.iter().skip(1) {
            tp.cut(*p, f.cutting)?;
        }
        if pass.closed
            && let Some(first) = pass.points.first()
        {
            tp.cut(*first, f.cutting)?;
        }
    }
    Ok(())
}

/// Whether the straight move from `a` to `b` steps down a wall (steeper than 45 degrees) and
/// stays out of the part, to within the tolerance the passes themselves keep. Two levels of a
/// wall meet the tool on the same line, and the short move between them grazes the wall by a
/// few hundredths of a millimetre: dropped exactly, it would climb over the wall and back down.
fn steps_down_clear(ctx: &Context, surf: &Surface, a: Vec3, b: Vec3) -> bool {
    let (a2, b2) = (Vec2::new(a.x, a.y), Vec2::new(b.x, b.y));
    let d = a2.dist(b2);
    if a.z - b.z <= d {
        return false;
    }
    let slim = super::grow_tool(ctx.tool, ctx.stock_to_leave_radial - ctx.tolerance);
    let n = (d / sample_step(ctx)).ceil().clamp(4.0, 1000.0) as usize;
    (0..=n).all(|k| {
        let t = k as f64 / n as f64;
        let p = a2.lerp(b2, t);
        polyline::set_contains(&surf.reach, p) && ctx.drop(&slim, p, surf.floor).is_none_or(|c| c.z <= a.z + (b.z - a.z) * t + ctx.tolerance)
    })
}

/// Orders waterline passes so each starts at the end nearest to where the last one finished:
/// an open pass may be reversed, a closed one starts at its nearest point. A pass waits only
/// for the passes of the level above that lie within `reach` of it, so one wall is finished
/// down to its bottom before the tool moves to another, and the tool steps down along the
/// surface instead of retracting at every level.
///
/// A slope limit cuts a level's contours into pieces, often short ones with small gaps. The
/// pieces of a level that follow each other within `join` (as climb would link them along the
/// surface) are kept together as a run, in their order, so the tool finishes a run before it
/// moves on: chaining the pieces one by one would wander between the runs of a wall, stepping
/// across its corners.
fn chain_nearest(levels: Vec<Vec<Pass>>, reach: f64, join: f64) -> Vec<Pass> {
    let xy = |p: &Vec3| Vec2::new(p.x, p.y);
    // Runs: (level, passes in order).
    let mut items: Vec<(usize, Vec<Pass>)> = Vec::new();
    for (k, level) in levels.into_iter().enumerate() {
        let mut run: Vec<Pass> = Vec::new();
        for p in level {
            let follows = run.last().is_some_and(|l: &Pass| {
                !l.closed && !p.closed && l.points.last().zip(p.points.first()).is_some_and(|(a, b)| xy(a).dist(xy(b)) <= join)
            });
            if !follows && !run.is_empty() {
                items.push((k, std::mem::take(&mut run)));
            }
            run.push(p);
        }
        if !run.is_empty() {
            items.push((k, run));
        }
    }
    let first = |r: &[Pass]| r.first().and_then(|p| p.points.first()).copied();
    let last = |r: &[Pass]| r.last().and_then(|p| p.points.last()).copied();
    // A run that is one closed contour: it may start at any of its points.
    fn closed(r: &[Pass]) -> Option<&Pass> {
        match r {
            [p] if p.closed => Some(p),
            _ => None,
        }
    }
    let bounds: Vec<Aabb2> = items
        .iter()
        .map(|(_, r)| polyline::bounds_of(std::slice::from_ref(&r.iter().flat_map(|p| p.points.iter().map(xy)).collect::<Poly>())))
        .collect();
    // Whether two runs come within `reach` of each other (vertex to segment, both ways).
    let near = |a: &[Pass], b: &[Pass]| {
        let one_way = |a: &[Pass], b: &[Pass]| {
            a.iter().flat_map(|p| p.points.iter()).any(|p| {
                b.iter().any(|q| {
                    q.points.windows(2).any(|w| polyline::point_segment(xy(p), xy(&w[0]), xy(&w[1])).0 <= reach)
                        || q.points.len() == 1 && q.points.first().is_some_and(|q| xy(q).dist(xy(p)) <= reach)
                })
            })
        };
        one_way(a, b) || one_way(b, a)
    };
    let gap = |a: &Aabb2, b: &Aabb2| {
        let dx = (a.min.x - b.max.x).max(b.min.x - a.max.x).max(0.0);
        let dy = (a.min.y - b.max.y).max(b.min.y - a.max.y).max(0.0);
        (dx * dx + dy * dy).sqrt()
    };
    // The runs each one waits for: those of the level above within reach.
    let waits: Vec<Vec<usize>> = (0..items.len())
        .map(|i| {
            let (k, p) = &items[i];
            items
                .iter()
                .enumerate()
                .filter(|(j, (kj, q))| *kj + 1 == *k && gap(&bounds[i], &bounds[*j]) <= reach && near(p, q))
                .map(|(j, _)| j)
                .collect()
        })
        .collect();
    let mut done = vec![false; items.len()];
    let mut order: Vec<(usize, bool, usize)> = Vec::with_capacity(items.len());
    let mut at: Option<Vec2> = None;
    for _ in 0..items.len() {
        // (run, reversed, start index, distance)
        let mut best: Option<(usize, bool, usize, f64)> = None;
        for (i, (_, r)) in items.iter().enumerate() {
            if done[i] || waits[i].iter().any(|j| !done[*j]) {
                continue;
            }
            let Some(a) = at else {
                best = Some((i, false, 0, 0.0));
                break;
            };
            let mut consider = |rev: bool, start: usize, q: &Vec3| {
                let d = xy(q).dist(a);
                if best.is_none_or(|b| d < b.3) {
                    best = Some((i, rev, start, d));
                }
            };
            if let Some(p) = closed(r) {
                for (s, q) in p.points.iter().enumerate() {
                    consider(false, s, q);
                }
            } else {
                if let Some(q) = first(r) {
                    consider(false, 0, &q);
                }
                if let Some(q) = last(r) {
                    consider(true, 0, &q);
                }
            }
        }
        // Every run waits only for runs of a higher level, so one is always free.
        let Some((i, rev, start, _)) = best else { break };
        done[i] = true;
        let r = &items[i].1;
        at = if let Some(p) = closed(r) {
            p.points.get(start).copied()
        } else if rev {
            first(r)
        } else {
            last(r)
        }
        .map(|p| xy(&p));
        order.push((i, rev, start));
    }
    let mut slots: Vec<Option<Vec<Pass>>> = items.into_iter().map(|(_, r)| Some(r)).collect();
    let mut out = Vec::new();
    for (i, rev, start) in order {
        let Some(mut run) = slots.get_mut(i).and_then(Option::take) else { continue };
        if rev {
            run.reverse();
            for p in &mut run {
                p.points.reverse();
            }
        }
        for mut p in run {
            if p.closed && start > 0 && p.points.len() > 2 {
                let looped = p.points.first() == p.points.last();
                if looped {
                    p.points.pop();
                }
                let s = start.min(p.points.len() - 1);
                p.points.rotate_left(s);
                if looped && let Some(f) = p.points.first().copied() {
                    p.points.push(f);
                }
            }
            out.push(p);
        }
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn waterline(
    op: &Operation,
    ctx: &Context,
    stepdown: f64,
    direction: Direction,
    slope: (f64, f64),
    flat_area_detection: bool,
    surface: Option<&Surface>,
) -> Result<(Toolpath, Notice)> {
    let tool = ctx.tool;
    let vtool = ctx.virtual_tool();
    let stepdown = super::step_or_default("stepdown", stepdown, default_stepover(tool, true), ctx.tolerance)?;
    let built;
    let surf = match surface {
        Some(s) => s,
        None => {
            built = Surface::build_for_walls(ctx, &vtool)?;
            &built
        }
    };
    let top = ctx.heights.top.min(ctx.model_z().1);
    let bottom = ctx.heights.bottom.max(ctx.model_z().0);
    let mut zs = levels(top, bottom, stepdown)?;
    if flat_area_detection {
        for f in surf.flat_levels(ctx.tolerance) {
            if f > bottom - 1e-6 && f < top - 1e-6 && !zs.iter().any(|z| (z - f).abs() < ctx.tolerance * 2.0) {
                zs.push(f + ctx.tolerance * 0.5);
            }
        }
        zs.sort_by(|a, b| b.total_cmp(a));
    }
    let slope_opt = if slope.0 <= 0.0 && slope.1 >= 90.0 { None } else { Some(slope) };
    // Each level is independent: levels run in parallel and are joined in order, top down.
    let clipped = surf.clipped();
    let drop_z = |p: Vec2| ctx.drop(&vtool, p, surf.floor).map_or(surf.floor, |c| c.z);
    // Sharp tips are cut on passes of their own (not within steep and shallow, whose two halves
    // finish one surface together).
    let mut gentle = if surface.is_none() { TipWork::new(op, ctx, top)?.map(|g| g.on_grid(surf.map.cell)) } else { None };
    let mut treated: Vec<(f64, Vec<Poly>, Vec<tip_passes::Treated>)> = Vec::new();
    if let Some(g) = &mut gentle {
        for z in &zs {
            // Where the tool's centre may be: outside the level's contours.
            let edge = polyline::normalize_set(&surf.waterlines_on(&clipped, *z, &drop_z, ctx.tolerance));
            let b = polyline::bounds_of(&edge).inflated(tool.diameter * 4.0);
            let mut region = vec![polyline::rect(b.min, b.max)];
            region.extend(edge);
            let region = polyline::normalize_set(&region);
            let whole = |ring: &Poly| {
                ring.iter().all(|p| polyline::set_contains(&surf.boundary, *p) && !surf.near_blocked(*p) && slope_margin(surf, slope_opt, *p) >= 0.0)
            };
            let mut found = g.plan(&region, vtool.radius(), *z, &|p| surf.map.sample_max(p).is_finite() && surf.map.sample(p) > *z)?;
            found.retain(|t| whole(&t.ring));
            treated.push((*z, region, found));
        }
    }
    let same = |a: &Poly, b: &Poly| {
        let (a, b) = (polyline::bounds(a), polyline::bounds(b));
        a.min.dist(b.min) < 1e-9 && a.max.dist(b.max) < 1e-9
    };
    let per_level = crate::par::map(&zs, |z| {
        let mut passes: Vec<Pass> = Vec::new();
        for loop_ in surf.waterlines_on(&clipped, *z, &drop_z, ctx.tolerance) {
            if treated.iter().any(|(at, _, found)| at == z && found.iter().any(|t| same(&t.ring, &loop_))) {
                continue;
            }
            let oriented = super::orient_for(&loop_, direction, !polyline::is_ccw(&loop_));
            let mut pts: Vec<Vec3> = oriented.iter().map(|p| Vec3::new(p.x, p.y, *z)).collect();
            if let Some(first) = pts.first().copied() {
                pts.push(first);
            }
            let keep = |p: &Vec3| polyline::set_contains(&surf.reach, Vec2::new(p.x, p.y)) && !surf.near_blocked(Vec2::new(p.x, p.y));
            let (pieces, whole) = split_where(&pts, keep, |p| slope_margin(surf, slope_opt, p));
            for piece in pieces {
                let simplified = simplify3(&piece, ctx.tolerance);
                passes.push(Pass { points: simplified, closed: whole });
            }
        }
        passes
    });
    // Zigzag (`both`): passes chained wall by wall, joined along the surface up to a tool
    // diameter apart.
    let zigzag = direction == Direction::Both;
    let passes: Vec<Pass> =
        if zigzag { chain_nearest(per_level, tool.radius() * 2.0, stepdown * 2.0) } else { per_level.into_iter().flatten().collect() };
    let stay_down = if zigzag { (stepdown * 2.0).max(tool.radius() * 2.0) } else { stepdown * 2.0 };
    let lk = linker(op, ctx);
    let mut tp = Toolpath::new();
    run_surface_passes(&lk, &mut tp, &passes, ctx, surf, &vtool, stay_down)?;
    if let Some(g) = &mut gentle {
        let mut from_z = ctx.heights.feed;
        for (z, region, found) in &treated {
            // Nothing is known of the stock beside the wall, so no ring round the tip first.
            let before = tp.moves.len();
            g.cut(&mut tp, before, &lk, region, found, *z, from_z, 0.0, direction)?;
            from_z = *z;
        }
    }
    lk.retract_clearance(&mut tp)?;
    let mut notice = Notice::default();
    notice.value("levels", zs.len());
    notice.value("passes", passes.len() + gentle.as_ref().map_or(0, |g| g.passes));
    if let Some(g) = &gentle {
        g.report(op, &mut notice);
    }
    Ok((tp, notice))
}

/// A point of a level contour moved onto the level: where the exact drop at `p` is above `z`
/// (the tool at this height would stand in the part) it is moved downhill, and where it is
/// below (the tool would hang short of the surface) uphill, to where the drop crosses `z`,
/// found by bisection within two cells of the `map`. It ends on the clear side, within a tenth
/// of `tol`. A point with no crossing in reach is kept.
fn settle_on_level(drop_z: &dyn Fn(Vec2) -> f64, map: &HeightMap, p: Vec2, z: f64, tol: f64) -> Vec2 {
    let clear = |q: Vec2| drop_z(q) <= z + tol * 0.25;
    let d0 = drop_z(p) - z;
    if d0.abs() <= tol * 0.25 {
        return p;
    }
    let h = map.cell;
    let grad = Vec2::new(
        map.sample(p + Vec2::new(h, 0.0)) - map.sample(p - Vec2::new(h, 0.0)),
        map.sample(p + Vec2::new(0.0, h)) - map.sample(p - Vec2::new(0.0, h)),
    );
    let len = grad.len();
    if !len.is_finite() || len < 1e-12 {
        return p;
    }
    let p_clear = d0 < 0.0;
    // Downhill out of the part, uphill towards the surface.
    let dir = if p_clear { grad * (1.0 / len) } else { grad * (-1.0 / len) };
    let steps = 8;
    let mut last = p;
    for k in 1..=steps {
        let q = p + dir * (h * 2.0 * k as f64 / steps as f64);
        if clear(q) != p_clear {
            let (mut ok, mut bad) = if p_clear { (last, q) } else { (q, last) };
            for _ in 0..16 {
                if (ok - bad).len() < tol * 0.1 {
                    break;
                }
                let mid = (ok + bad) * 0.5;
                if clear(mid) {
                    ok = mid;
                } else {
                    bad = mid;
                }
            }
            return ok;
        }
        last = q;
    }
    p
}

fn scallop(op: &Operation, ctx: &Context, stepover: f64, direction: Direction) -> Result<(Toolpath, Notice)> {
    // The ridge height evens out the finish where the surface curves; the plain distance
    // between passes ([`ScallopRule::Distance`]) is kept for comparison.
    scallop_with(op, ctx, stepover, direction, ScallopRule::Cusp)
}

/// Scallop finishing: rings grown from the boundary inward on the surface itself (see
/// [`super::scallop_rings`]), each dropped on the part and linked to the next.
pub(crate) fn scallop_with(op: &Operation, ctx: &Context, stepover: f64, direction: Direction, rule: ScallopRule) -> Result<(Toolpath, Notice)> {
    let tool = ctx.tool;
    let vtool = ctx.virtual_tool();
    let stepover = super::step_or_default("stepover", stepover, default_stepover(tool, true), ctx.tolerance)?;
    let boundary = ctx.boundary()?;
    let floor = ctx.heights.bottom.min(ctx.model_z().0) - 1.0;
    let (bottom, top) = (ctx.heights.bottom, ctx.heights.top.max(ctx.heights.bottom));
    let up = Vec3::new(0.0, 0.0, 1.0);
    let eval = |p: Vec2| match ctx.drop(&vtool, p, floor) {
        Some(c) if c.z >= bottom && c.z <= top => (Vec3::new(p.x, p.y, c.z), c.normal),
        Some(c) => (Vec3::new(p.x, p.y, c.z.clamp(bottom, top)), up),
        None => (Vec3::new(p.x, p.y, floor.clamp(bottom, top)), up),
    };
    let step = sample_step(ctx);
    let ball = matches!(vtool.kind, crate::tool::ToolKind::BallEnd);
    // Where the boundary is the part's own outline with the tool's centre on it (`center`, the
    // default), a ball is taken to the faces' edges. `outside` keeps to the outline grown by
    // the radius, as the other surface finishes do.
    use crate::boundary::{Containment, Source};
    let plan = &ctx.boundary;
    let own = plan.source == Source::Part && matches!(plan.containment, Containment::Center | Containment::Auto) && plan.offset == 0.0;
    let edge = match ctx.model {
        Some(m) if ball && own => Some(crate::boundary::silhouette(m, ctx.tolerance)?),
        _ => None,
    };
    let reach = if edge.is_some() { vtool.radius() } else { 0.0 };
    // The part's own surface under a point: where a needle comes to rest.
    let needle = crate::tool::Tool { diameter: ctx.tolerance.max(1e-3), ..vtool.clone() };
    let normal = |p: Vec2| ctx.model.and_then(|m| m.drop(&needle, &crate::frame::Frame::IDENTITY, p, floor)).map_or(up, |c| c.normal);
    let grow = super::scallop_rings::Grow {
        stepover,
        spacing: (stepover * 0.5).clamp(step.min(0.25), 2.0),
        radius: if ball { vtool.radius() } else { 0.0 },
        rule,
        tolerance: ctx.tolerance,
        eval: &eval,
        edge: edge.as_deref().map(|e| (e, &normal as super::scallop_rings::Normal)),
        reach,
    };
    let mut notice = Notice::default();
    let mut rings = super::scallop_rings::rings(&boundary, &grow)?;
    // An area whose rings stop short of its middle leaves a point farther than a stepover and a
    // half from every ring. Under the cusp rule the rings are grown again by distance; if a gap
    // is still left, the notice says where.
    let limit = stepover * 1.5;
    let mut gap = rings.widest_gap(grow.spacing);
    if grow.rule == ScallopRule::Cusp && gap.is_some_and(|(d, _)| d > limit) {
        let by_distance = super::scallop_rings::rings(&boundary, &super::scallop_rings::Grow { rule: ScallopRule::Distance, ..grow })?;
        let other = by_distance.widest_gap(grow.spacing);
        if other.map_or(0.0, |g| g.0) < gap.map_or(0.0, |g| g.0) {
            notice.issue(Issue::info(
                "scallop_distance",
                "the passes are an even distance apart, not an even ridge height: grown by ridge height they stopped short of the middle of an area",
            ));
            (rings, gap) = (by_distance, other);
        }
    }
    if let Some((d, at)) = gap.filter(|(d, _)| *d > limit) {
        notice.issue(
            Issue::warning(
                "scallop_uncut",
                format!(
                    "an area is left uncut: a point at ({:.2}, {:.2}) is {:.2} mm from the nearest pass (a smaller stepover, or Parallel for this area)",
                    at.x,
                    at.y,
                    d
                ),
            )
            .parameter("stepover", r3(stepover)),
        );
    }
    if rings.fell_back > 0 {
        let share = rings.fell_back as f64 / rings.stepped.max(1) as f64 * 100.0;
        notice.issue(Issue::info(
            "scallop_rule",
            format!(
                "{} of {} pass points ({share:.1} %) step an even distance in, not an even ridge height, where the surface is rough or a corner is tight",
                rings.fell_back, rings.stepped
            ),
        ));
    }
    // The rings need no height map: every point is an exact drop. The first ring may run up to
    // the tool radius outside the boundary (to reach the part's edge), so passes and links are
    // held to the boundary grown by that and a stepover, and to the stock as the boundary is.
    let b = polyline::bounds_of(&boundary);
    let held = if reach > 0.0 {
        let grown = offset::offset_set(&boundary, reach + stepover, ctx.tolerance.max(1e-3))?;
        let stock = if plan.clip_to_stock { offset::offset_set(&ctx.stock_outline(), tool.radius(), ctx.tolerance.max(1e-3))? } else { Vec::new() };
        match stock.iter().find(|p| polyline::is_ccw(p)) {
            Some(clip) => {
                let clipped = polyline::normalize_set(
                    &grown.iter().map(|p| crate::boundary::clip_convex(p, clip)).filter(|p| p.len() >= 3).collect::<Vec<_>>(),
                );
                if clipped.is_empty() { grown } else { clipped }
            }
            None => grown,
        }
    } else {
        boundary.clone()
    };
    // A stand-in map of one blocked cell: the rings are dropped exactly, and neither
    // `drop_polyline` (without a slope range) nor `run_surface_passes` reads `surf.map`. If either
    // comes to read it, Scallop needs a real map here.
    let map = HeightMap { origin: b.min, cell: 1.0, nx: 1, ny: 1, z: vec![BLOCKED] };
    let slope_sigma = (tool.radius() * 0.2).max(map.cell * 2.0);
    let surf = Surface { reach: held.clone(), boundary: held, map, floor, slope: std::sync::OnceLock::new(), slope_sigma };
    let mut passes: Vec<Pass> = Vec::new();
    let mut last: Option<Vec2> = None;
    for (level, i) in rings.order() {
        let Some(loop_) = rings.levels.get(level).and_then(|l| l.get(i)) else { continue };
        let oriented = super::orient_for(loop_, direction, true);
        let oriented = match last {
            Some(l) => super::start_near(&oriented, l),
            None => oriented,
        };
        last = oriented.first().copied();
        let mut pts2 = oriented.clone();
        if let Some(f) = pts2.first().copied() {
            pts2.push(f);
        }
        for piece in drop_polyline(ctx, &surf, &vtool, &pts2, step, None) {
            passes.push(Pass { points: piece, closed: false });
        }
    }
    // Where the area is narrower than a stepover no ring runs: the tool follows its edges.
    let thin = rings.thin_edges(&boundary, stepover, grow.spacing, ctx.tolerance)?;
    for piece in &thin {
        for points in drop_polyline(ctx, &surf, &vtool, piece, step, None) {
            passes.push(Pass { points, closed: false });
        }
    }
    if !thin.is_empty() {
        notice.value("thin_edges", thin.len());
    }
    // What the passes leave standing, read from exact drops: ridges higher than the stepover
    // leaves on a flat (on ground too rough or steep for the rings, or where a flat bottom
    // steps down a slope), or a place no pass reaches. Over the stock only, as far as the
    // boundary lets the tool's centre go.
    let flat_ridge = vtool.profile(stepover * 0.5);
    let limit = (flat_ridge * 3.0).max(0.1);
    let stock = ctx.stock_outline().into_iter().find(|p| polyline::is_ccw(p));
    let area = match stock.filter(|_| plan.clip_to_stock) {
        Some(clip) => {
            polyline::normalize_set(&boundary.iter().map(|p| crate::boundary::clip_convex(p, &clip)).filter(|p| p.len() >= 3).collect::<Vec<_>>())
        }
        None => boundary.clone(),
    };
    let centres = if reach > 0.0 { offset::offset_set(&boundary, reach, ctx.tolerance.max(1e-3))? } else { boundary.clone() };
    let surface = |p: Vec2| ctx.model.and_then(|m| m.drop(&needle, &crate::frame::Frame::IDENTITY, p, floor)).map(|c| c.z);
    let standing = left_standing(&passes, &vtool, &area, &centres, (stepover * 0.5).max(0.1), limit, &eval, &surface);
    if standing.is_none() {
        notice.issue(Issue::info(
            "ridges_not_checked",
            "what the passes leave standing was not checked (the tool is too small for so large an area), so there is no ridge_max; a smaller boundary is checked",
        ));
    }
    if let Some(Standing { highest: h, at, over, unreached, unreached_at }) = standing {
        notice.value("ridge_max", r3(h));
        notice.value("ridge_area", r3(over));
        let warned = notice.issues.iter().any(|i| i.code == "scallop_uncut");
        if let Some(p) = unreached_at.filter(|_| unreached >= stepover * stepover && !warned) {
            notice.issue(
                Issue::warning(
                    "scallop_uncut",
                    format!("an area is left uncut: {unreached:.1} mm² of the part is out of every pass's reach, as at ({:.2}, {:.2}) (a smaller stepover, or Parallel for this area)", p.x, p.y),
                )
                .parameter("stepover", r3(stepover)),
            );
        } else if over >= 4.0 * stepover * stepover {
            let hint = if ball { "a smaller stepover" } else { "a smaller stepover, or a ball end mill on slopes" };
            notice.issue(
                Issue::warning(
                    "scallop_ridges",
                    format!(
                        "ridges up to {h:.2} mm are left over {over:.1} mm² (the highest at ({:.2}, {:.2})), where this stepover leaves {flat_ridge:.3} mm on a flat: {hint}",
                        at.x, at.y
                    ),
                )
                .parameter("stepover", r3(stepover)),
            );
        }
    }
    let lk = linker(op, ctx);
    let mut tp = Toolpath::new();
    // From ring to ring, and from one area to the next where it is close by, the tool stays on
    // the surface.
    run_surface_passes(&lk, &mut tp, &passes, ctx, &surf, &vtool, (stepover * 3.0).max(tool.diameter))?;
    lk.retract_clearance(&mut tp)?;
    notice.value("passes", passes.len());
    notice.value("rings", rings.levels.len());
    Ok((tp, notice))
}

/// Most points the check of what the passes leave standing samples.
const MAX_STANDING_SAMPLES: usize = 250_000;
/// Most pass points that check reads.
const MAX_STANDING_PASS_POINTS: usize = 4_000_000;

/// What the passes leave standing over `area`, sampled on a grid `spacing` apart (widened on a
/// large area).
pub(crate) struct Standing {
    /// The highest ridge (mm, square to the surface) and where it is.
    pub highest: f64,
    pub at: Vec2,
    /// The area (mm²) under ridges over the limit, and the area no pass reaches.
    pub over: f64,
    pub unreached: f64,
    /// A point no pass reaches.
    pub unreached_at: Option<Vec2>,
}

/// What the passes leave standing ([`Standing`]). At each point the tool's bottom, swept along
/// every pass within its reach, stays some height above the lowest the tool's bottom gets there
/// from any position the boundary allows its centre (`centres`); that height, square to the
/// surface, is what the passes leave. Only the part's surface counts (`surface`, the height
/// under a point), where a tool can get near it: not the air beside a wall, nor a corner
/// tighter than the tool. A point no pass reaches counts the tool's radius.
pub(crate) fn left_standing(
    passes: &[Pass],
    tool: &crate::tool::Tool,
    area: &[Poly],
    centres: &[Poly],
    spacing: f64,
    limit: f64,
    eval: &(dyn Fn(Vec2) -> (Vec3, Vec3) + Sync),
    surface: &(dyn Fn(Vec2) -> Option<f64> + Sync),
) -> Option<Standing> {
    let r = tool.radius();
    let b = polyline::bounds_of(area);
    let size = b.max - b.min;
    if !(r > 0.0 && spacing > 0.0 && size.x.is_finite() && size.y.is_finite()) {
        return None;
    }
    let spacing = spacing.max((size.x * size.y / MAX_STANDING_SAMPLES as f64).sqrt());
    // The passes' points, at most half the spacing apart (farther on long passes), in buckets a
    // tool radius wide.
    let total: f64 = passes.iter().flat_map(|p| p.points.windows(2)).map(|w| w[0].dist(w[1])).sum();
    let along = (spacing * 0.5).max(r * 1e-3).max(total / MAX_STANDING_PASS_POINTS as f64);
    let mut points: Vec<Vec3> = Vec::new();
    for pass in passes {
        for w in pass.points.windows(2) {
            let n = ((w[0].dist(w[1]) / along).ceil() as usize).clamp(1, MAX_STANDING_PASS_POINTS);
            points.extend((0..n).map(|k| w[0].lerp(w[1], k as f64 / n as f64)));
        }
        points.extend(pass.points.last().copied());
    }
    let (cx, cy) = (((size.x + 2.0 * r) / r).ceil() as usize + 1, ((size.y + 2.0 * r) / r).ceil() as usize + 1);
    if cx.saturating_mul(cy) > 4 * MAX_STANDING_SAMPLES {
        return None;
    }
    let origin = b.min - Vec2::new(r, r);
    let mut buckets: Vec<Vec<Vec3>> = vec![Vec::new(); cx * cy];
    let cell = |x: f64, y: f64| (((x - origin.x) / r).floor() as i64, ((y - origin.y) / r).floor() as i64);
    for q in points {
        let (i, j) = cell(q.x, q.y);
        if i >= 0 && j >= 0 && (i as usize) < cx && (j as usize) < cy {
            buckets[j as usize * cx + i as usize].push(q);
        }
    }
    let (nx, ny) = ((size.x / spacing) as usize + 1, (size.y / spacing) as usize + 1);
    let at = |i: usize, j: usize| b.min + Vec2::new((i as f64 + 0.5) * spacing, (j as f64 + 0.5) * spacing);
    let rows: Vec<usize> = (0..ny).collect();
    // Where the tool comes to rest at every point of the grid.
    let rest: Vec<Vec<(Vec3, Vec3)>> = crate::par::map(&rows, |j| (0..nx).map(|i| eval(at(i, *j))).collect());
    let allowed: Vec<Vec<bool>> = crate::par::map(&rows, |j| (0..nx).map(|i| polyline::set_contains(centres, at(i, *j))).collect());
    // The lowest the tool's bottom gets over a point from any point of the grid within reach:
    // what the passes could leave at best, where a hollow is reached by the side of the tool.
    let k = ((r / spacing).ceil() as usize).min(24);
    let stride = ((r / spacing / k as f64).ceil() as usize).max(1);
    let best_at = |i: usize, j: usize| {
        let p = at(i, j);
        let mut lo = if allowed[j][i] { rest[j][i].0.z } else { f64::INFINITY };
        let span = (k * stride) as i64;
        let mut dj = -span;
        while dj <= span {
            let mut di = -span;
            while di <= span {
                let (a, c) = (i as i64 + di, j as i64 + dj);
                if a >= 0 && c >= 0 && (a as usize) < nx && (c as usize) < ny && allowed[c as usize][a as usize] {
                    let q = rest[c as usize][a as usize].0;
                    let d = Vec2::new(q.x - p.x, q.y - p.y).len();
                    if d <= r {
                        lo = lo.min(q.z + tool.profile(d));
                    }
                }
                di += stride as i64;
            }
            dj += stride as i64;
        }
        lo
    };
    let per_row = crate::par::map(&rows, |j| {
        let mut best: Option<(f64, Vec2)> = None;
        let (mut over, mut unreached, mut unreached_at) = (0usize, 0usize, None);
        for (i, (_, normal)) in rest[*j].iter().enumerate() {
            let p = at(i, *j);
            if !polyline::set_contains(area, p) {
                continue;
            }
            let (ci, cj) = cell(p.x, p.y);
            let mut lowest = f64::INFINITY;
            for dj in -1..=1 {
                for di in -1..=1 {
                    let (a, c) = (ci + di, cj + dj);
                    if a < 0 || c < 0 || a as usize >= cx || c as usize >= cy {
                        continue;
                    }
                    for q in &buckets[c as usize * cx + a as usize] {
                        let d = Vec2::new(q.x - p.x, q.y - p.y).len();
                        if d <= r {
                            lowest = lowest.min(q.z + tool.profile(d));
                        }
                    }
                }
            }
            // (Below the surface only where the point lies on a wall, seen from the side.)
            let ideal = best_at(i, *j);
            if !surface(p).is_some_and(|z| ideal.is_finite() && ideal - z < r * 0.5 && ideal > z - limit) {
                continue;
            }
            let h = if lowest.is_finite() {
                ((lowest - ideal) * normal.z.abs()).max(0.0)
            } else {
                unreached += 1;
                unreached_at = Some(p);
                r
            };
            if h > limit {
                over += 1;
            }
            if best.is_none_or(|(w, _)| h > w) {
                best = Some((h, p));
            }
        }
        (best, over, unreached, unreached_at)
    });
    let cell = spacing * spacing;
    let over = per_row.iter().map(|r| r.1).sum::<usize>() as f64 * cell;
    let unreached = per_row.iter().map(|r| r.2).sum::<usize>() as f64 * cell;
    let unreached_at = per_row.iter().find_map(|r| r.3);
    let (highest, at) = per_row.into_iter().filter_map(|r| r.0).max_by(|a, b| a.0.total_cmp(&b.0))?;
    Some(Standing { highest, at, over, unreached, unreached_at })
}

fn pencil(op: &Operation, ctx: &Context, min_angle_deg: f64, passes_n: u32, stepover: f64) -> Result<(Toolpath, Notice)> {
    let tool = ctx.tool;
    let vtool = ctx.virtual_tool();
    let min_angle = if min_angle_deg > 0.0 { min_angle_deg } else { 30.0 };
    let surf = Surface::build(ctx, &vtool)?;
    let m = &surf.map;
    // Contact normals per cell.
    let mut normals: Vec<Option<Vec3>> = vec![None; m.z.len()];
    for j in 0..m.ny {
        for i in 0..m.nx {
            if !m.z[j * m.nx + i].is_finite() {
                continue;
            }
            normals[j * m.nx + i] = ctx.drop(&vtool, m.point(i, j), surf.floor).map(|c| c.normal);
        }
    }
    // A pencil cell: the contact normal turns by more than the angle to a neighbour and the CL
    // surface is concave there (valley).
    let mut cells: Vec<(usize, usize)> = Vec::new();
    for j in 1..m.ny.saturating_sub(1) {
        for i in 1..m.nx.saturating_sub(1) {
            let k = j * m.nx + i;
            let (Some(n0), true) = (normals[k], m.z[k].is_finite()) else { continue };
            let lap = [(i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)]
                .iter()
                .filter_map(|(a, b)| m.get(*a, *b))
                .filter(|v| v.is_finite())
                .map(|v| v - m.z[k])
                .sum::<f64>();
            if lap <= m.cell * 0.05 {
                continue;
            }
            let turns = [(i + 1, j), (i, j + 1), (i - 1, j), (i, j - 1)]
                .iter()
                .filter_map(|(a, b)| normals[b * m.nx + a])
                .any(|n1| crate::frame::angle_between(n0, n1).to_degrees() >= min_angle);
            if turns {
                cells.push((i, j));
            }
        }
    }
    // Chain cells greedily into polylines.
    let mut used = vec![false; cells.len()];
    let mut chains: Vec<Vec<Vec2>> = Vec::new();
    for s in 0..cells.len() {
        if used[s] {
            continue;
        }
        used[s] = true;
        let mut chain = vec![m.point(cells[s].0, cells[s].1)];
        let mut cur = cells[s];
        loop {
            let mut best: Option<(usize, i64)> = None;
            for (k, c) in cells.iter().enumerate() {
                if used[k] {
                    continue;
                }
                let d = (c.0 as i64 - cur.0 as i64).pow(2) + (c.1 as i64 - cur.1 as i64).pow(2);
                if d <= 8 && best.is_none_or(|(_, bd)| d < bd) {
                    best = Some((k, d));
                }
            }
            match best {
                Some((k, _)) => {
                    used[k] = true;
                    cur = cells[k];
                    chain.push(m.point(cur.0, cur.1));
                }
                None => break,
            }
        }
        if chain.len() >= 3 {
            chains.push(polyline::simplify_open(&chain, m.cell));
        }
    }
    let step = sample_step(ctx);
    let mut passes: Vec<Pass> = Vec::new();
    let n_passes = passes_n.max(1);
    let so = if stepover > 0.0 { stepover } else { tool.diameter * 0.1 };
    for chain in &chains {
        for k in 0..n_passes {
            // Extra passes offset sideways alternately.
            let off = if k == 0 { 0.0 } else { so * k.div_ceil(2) as f64 * if k % 2 == 1 { 1.0 } else { -1.0 } };
            let shifted: Vec<Vec2> = if off == 0.0 {
                chain.clone()
            } else {
                chain
                    .iter()
                    .enumerate()
                    .map(|(i, p)| {
                        let a = chain[i.saturating_sub(1)];
                        let b = chain[(i + 1).min(chain.len() - 1)];
                        let t = (b - a).normalized().unwrap_or(Vec2::new(1.0, 0.0));
                        *p + Vec2::new(-t.y, t.x) * off
                    })
                    .collect()
            };
            for piece in drop_polyline(ctx, &surf, &vtool, &shifted, step, None) {
                passes.push(Pass { points: piece, closed: false });
            }
        }
    }
    let lk = linker(op, ctx);
    let mut tp = Toolpath::new();
    run_surface_passes(&lk, &mut tp, &passes, ctx, &surf, &vtool, tool.diameter)?;
    lk.retract_clearance(&mut tp)?;
    let mut notice = Notice::default();
    notice.value("corners", chains.len());
    notice.value("passes", passes.len());
    if chains.is_empty() {
        notice.issue(Issue::info("no_corners", format!("no inside corners sharper than {min_angle:.0}° were found for this tool")));
    }
    Ok((tp, notice))
}

fn spiral(op: &Operation, ctx: &Context, stepover: f64, center: Option<Vec2>, max_radius: f64) -> Result<(Toolpath, Notice)> {
    let tool = ctx.tool;
    let vtool = ctx.virtual_tool();
    let stepover = if stepover > 0.0 { stepover } else { default_stepover(tool, true) };
    let surf = Surface::build(ctx, &vtool)?;
    let b = polyline::bounds_of(&surf.boundary);
    let c = center.unwrap_or_else(|| b.center());
    let rmax = if max_radius > 0.0 { max_radius } else { b.diagonal() * 0.5 };
    let step = sample_step(ctx);
    let mut pts: Vec<Vec2> = vec![c];
    let mut theta = 0.0f64;
    let mut guard = 0usize;
    loop {
        guard += 1;
        if guard > 5_000_000 {
            return Err(CamError::TooLarge("spiral has too many points".into()));
        }
        let r = stepover * theta / std::f64::consts::TAU;
        if r > rmax {
            break;
        }
        pts.push(c + Vec2::from_angle(theta) * r);
        theta += step / r.max(step);
    }
    let passes: Vec<Pass> = drop_polyline(ctx, &surf, &vtool, &pts, step, None).into_iter().map(|p| Pass { points: p, closed: false }).collect();
    let lk = linker(op, ctx);
    let mut tp = Toolpath::new();
    run_surface_passes(&lk, &mut tp, &passes, ctx, &surf, &vtool, stepover * 3.0)?;
    lk.retract_clearance(&mut tp)?;
    let mut notice = Notice::default();
    notice.value("passes", passes.len());
    notice.value("max_radius_mm", r3(rmax));
    Ok((tp, notice))
}

fn radial(op: &Operation, ctx: &Context, angle_step_deg: f64, center: Option<Vec2>, inner_radius: f64) -> Result<(Toolpath, Notice)> {
    let vtool = ctx.virtual_tool();
    let surf = Surface::build(ctx, &vtool)?;
    let b = polyline::bounds_of(&surf.boundary);
    let c = center.unwrap_or_else(|| b.center());
    let rmax = b.diagonal() * 0.5 + c.dist(b.center());
    let step_deg = if angle_step_deg > 0.0 { angle_step_deg } else { (default_stepover(ctx.tool, true) / rmax).to_degrees().max(0.1) };
    let n = ((360.0 / step_deg).ceil() as usize).clamp(1, 100_000);
    let step = sample_step(ctx);
    let mut passes: Vec<Pass> = Vec::new();
    for k in 0..n {
        let a = (k as f64 * step_deg).to_radians();
        let dir = Vec2::from_angle(a);
        // Only the piece of the ray over the boundary's bounds is sampled: a centre far from
        // the part would otherwise sample kilometres of empty ray.
        let Some((t0, t1)) = ray_through(c, dir, &b.inflated(surf.map.cell * 2.0)) else { continue };
        let (t0, t1) = (t0.max(inner_radius.max(0.0)), t1.min(rmax));
        if t1 <= t0 {
            continue;
        }
        let mut line = vec![c + dir * t0, c + dir * t1];
        if k % 2 == 1 {
            line.reverse();
        }
        for piece in drop_polyline(ctx, &surf, &vtool, &line, step, None) {
            passes.push(Pass { points: piece, closed: false });
        }
    }
    let lk = linker(op, ctx);
    let mut tp = Toolpath::new();
    run_surface_passes(&lk, &mut tp, &passes, ctx, &surf, &vtool, step_deg.to_radians() * rmax * 2.0)?;
    lk.retract_clearance(&mut tp)?;
    let mut notice = Notice::default();
    notice.value("rays", n);
    Ok((tp, notice))
}

/// Where the ray from `c` along the unit `dir` crosses the box `b`: the distances along it
/// (from, to), or `None` when it misses.
fn ray_through(c: Vec2, dir: Vec2, b: &Aabb2) -> Option<(f64, f64)> {
    let (mut t0, mut t1) = (f64::NEG_INFINITY, f64::INFINITY);
    for (o, d, lo, hi) in [(c.x, dir.x, b.min.x, b.max.x), (c.y, dir.y, b.min.y, b.max.y)] {
        if d.abs() < 1e-15 {
            if o < lo || o > hi {
                return None;
            }
        } else {
            let (a, z) = ((lo - o) / d, (hi - o) / d);
            t0 = t0.max(a.min(z));
            t1 = t1.min(a.max(z));
        }
    }
    (t0.is_finite() && t1.is_finite() && t1 >= t0.max(0.0)).then_some((t0.max(0.0), t1))
}

fn morphed_spiral(op: &Operation, ctx: &Context, stepover: f64) -> Result<(Toolpath, Notice)> {
    let tool = ctx.tool;
    let vtool = ctx.virtual_tool();
    let stepover = super::step_or_default("stepover", stepover, default_stepover(tool, true), ctx.tolerance)?;
    let surf = Surface::build(ctx, &vtool)?;
    // Each area's spiral has about (half its narrower side / stepover) turns of (its edge /
    // step) points: refused before the rings are made when they add up past the move limit.
    let step = sample_step(ctx);
    let (mut turns, mut points, mut spirals) = (0.0_f64, 0.0_f64, 0usize);
    for area in surf.boundary.iter().filter(|l| polyline::is_ccw(l)) {
        let size = polyline::bounds_of(std::slice::from_ref(area)).size();
        let own = (size.x.min(size.y) * 0.5 / stepover).ceil();
        turns = turns.max(own);
        points += own * (polyline::perimeter(area) / step).ceil().max(16.0);
        spirals += 1;
    }
    if !(points <= crate::MAX_MOVES as f64) {
        return Err(CamError::TooLarge(format!(
            "a stepover of {stepover} mm makes about {points:.0} points (areas: {spirals}, up to {turns:.0} turns in one), past the {} move limit; use a larger stepover",
            crate::MAX_MOVES
        )));
    }
    // Rings of the boundary stepping inward; one spiral per outer area, from the inside out.
    let family = offset::inward_family(&surf.boundary, stepover, ctx.tolerance, (turns as usize + 2).min(100_000))?;
    let outers: Vec<Poly> = family[0].iter().filter(|p| polyline::is_ccw(p)).cloned().collect();
    let mut passes: Vec<Pass> = Vec::new();
    for outer in &outers {
        // The rings of this area: the ring of each depth that lies inside `outer` (first found).
        let rings: Vec<Poly> = family
            .iter()
            .filter_map(|rs| rs.iter().find(|r| polyline::is_ccw(r) && polyline::contains(outer, polyline::interior_probe(r))).cloned())
            .collect();
        if rings.is_empty() {
            continue;
        }
        let n = (polyline::perimeter(outer) / step).ceil().clamp(16.0, 100_000.0) as usize;
        let resampled: Vec<Vec<Vec2>> = rings.iter().map(|r| resample_closed(r, n)).collect();
        // Align ring starts to the outer ring's start.
        let start = resampled[0][0];
        let aligned: Vec<Vec<Vec2>> = resampled.iter().map(|r| super::start_near(r, start)).collect();
        let mut pts: Vec<Vec2> = Vec::new();
        // Inside out: from the innermost ring, blending to the next outer one over one turn.
        for k in (0..aligned.len()).rev() {
            let inner = &aligned[k];
            let outer_r = if k > 0 { &aligned[k - 1] } else { &aligned[k] };
            for i in 0..n {
                let t = if k > 0 { i as f64 / n as f64 } else { 0.0 };
                pts.push(inner[i].lerp(outer_r[i], t));
            }
        }
        if let Some(f) = aligned[0].first() {
            pts.push(*f);
        }
        for piece in drop_polyline(ctx, &surf, &vtool, &pts, step, None) {
            passes.push(Pass { points: piece, closed: false });
        }
    }
    let lk = linker(op, ctx);
    let mut tp = Toolpath::new();
    run_surface_passes(&lk, &mut tp, &passes, ctx, &surf, &vtool, stepover * 3.0)?;
    lk.retract_clearance(&mut tp)?;
    let mut notice = Notice::default();
    notice.value("areas", outers.len());
    notice.value("passes", passes.len());
    Ok((tp, notice))
}

/// `n` points evenly spaced by arc length around a closed loop.
pub fn resample_closed(p: &[Vec2], n: usize) -> Vec<Vec2> {
    let per = polyline::perimeter(p);
    if p.is_empty() || per <= 0.0 {
        return p.to_vec();
    }
    let m = p.len();
    let mut out = Vec::with_capacity(n);
    let mut seg = 0usize;
    let mut seg_start = 0.0;
    let mut seg_len = p[0].dist(p[1 % m]);
    for k in 0..n {
        let s = per * k as f64 / n as f64;
        let mut guard = 0;
        while s > seg_start + seg_len && guard < m * 2 {
            seg += 1;
            seg_start += seg_len;
            seg_len = p[seg % m].dist(p[(seg + 1) % m]);
            guard += 1;
        }
        let t = if seg_len > 0.0 { ((s - seg_start) / seg_len).clamp(0.0, 1.0) } else { 0.0 };
        out.push(p[seg % m].lerp(p[(seg + 1) % m], t));
    }
    out
}

fn project(op: &Operation, ctx: &Context) -> Result<(Toolpath, Notice)> {
    let vtool = ctx.virtual_tool();
    if ctx.geometry.loops.is_empty() && ctx.geometry.open.is_empty() {
        return Err(CamError::Geometry("project needs loops or chains to project".into()));
    }
    // The boundary is the stock here: the loops are the paths, not a limit.
    let outline = ctx.stock_outline();
    let b = polyline::bounds_of(&outline).inflated(ctx.tool.radius());
    let floor = ctx.heights.bottom.min(ctx.model_z().0) - 1.0;
    let map = HeightMap::new(b, ctx.cell_for(&b), floor)?;
    let slope_sigma = (ctx.tool.radius() * 0.2).max(map.cell * 2.0);
    let area = vec![polyline::rect(b.min, b.max)];
    let surf = Surface { reach: area.clone(), boundary: area, map, floor, slope: std::sync::OnceLock::new(), slope_sigma };
    let step = sample_step(ctx);
    let mut passes: Vec<Pass> = Vec::new();
    for l in &ctx.geometry.loops {
        let mut pts = l.clone();
        if let Some(f) = pts.first().copied() {
            pts.push(f);
        }
        for piece in drop_polyline(ctx, &surf, &vtool, &pts, step, None) {
            passes.push(Pass { points: piece, closed: false });
        }
    }
    for c in &ctx.geometry.open {
        for piece in drop_polyline(ctx, &surf, &vtool, c, step, None) {
            passes.push(Pass { points: piece, closed: false });
        }
    }
    let lk = linker(op, ctx);
    let mut tp = Toolpath::new();
    run_surface_passes(&lk, &mut tp, &passes, ctx, &surf, &vtool, 0.0)?;
    lk.retract_clearance(&mut tp)?;
    let mut notice = Notice::default();
    notice.value("passes", passes.len());
    Ok((tp, notice))
}

fn horizontal(op: &Operation, ctx: &Context, stepover: f64, direction: Direction) -> Result<(Toolpath, Notice)> {
    let tool = ctx.tool;
    let vtool = ctx.virtual_tool();
    let stepover = if stepover > 0.0 { stepover } else { default_stepover(tool, false) };
    let surf = Surface::build(ctx, &vtool)?;
    // A floor may rise a little within the tolerance: its level is the highest the tool rests
    // level at in the run, so the whole floor is cut and the tool never goes into its high end.
    let level_cells = surf.level_cells();
    let mut rests: Vec<f64> = surf.map.z.iter().zip(&level_cells).filter(|(_, l)| **l).map(|(v, _)| *v).collect();
    rests.sort_by(f64::total_cmp);
    let flats: Vec<f64> = surf
        .flat_runs(ctx.tolerance)
        .into_iter()
        .map(|(low, middle, high)| {
            let below = rests.partition_point(|v| *v <= high);
            below.checked_sub(1).and_then(|k| rests.get(k)).copied().filter(|v| *v >= low).unwrap_or(middle)
        })
        .collect();
    let lk = linker(op, ctx);
    let mut tp = Toolpath::new();
    let mut areas = 0usize;
    let tol = ctx.tolerance * 2.0;
    for z in flats.iter().rev() {
        if *z < ctx.heights.bottom - 1e-6 || *z > ctx.heights.top + 1e-6 {
            continue;
        }
        // The flat region: cells within tol below the level. A cell whose tool position is
        // above it is not: the tool at this level would cut into the part there (the top of a
        // block, 0.05 mm under its face, at a level of the band where the ball rolls over its edge).
        let m = &surf.map;
        let above = ctx.tolerance * 0.25;
        // Where the level only crosses a slope, the cells within tol of it are a thin strip.
        // Those are dropped; a strip as thin that is level (a narrow ledge) stays.
        let band: Vec<bool> = m.z.iter().map(|v| v.is_finite() && *v <= z + above && *v > z - tol).collect();
        let wide = wide_cells(&band, m.nx, m.ny);
        let flat = HeightMap {
            origin: m.origin,
            cell: m.cell,
            nx: m.nx,
            ny: m.ny,
            z: (0..m.z.len())
                .map(|k| match m.z.get(k) {
                    Some(v) if band[k] && (wide[k] || level_cells[k]) => -(z - v).max(0.0),
                    // Below the band: the edge runs between the cells, where the map crosses it.
                    Some(v) if v.is_finite() && *v <= z - tol => v - z,
                    _ => f64::NEG_INFINITY,
                })
                .collect(),
        };
        let region = flat.contours(-tol);
        if region.is_empty() {
            continue;
        }
        areas += region.iter().filter(|p| polyline::is_ccw(p)).count();
        pocket_level(&mut tp, &lk, &region, *z, stepover, direction, true, ctx.heights.feed, ctx.tolerance, &[])?;
        lk.retract(&mut tp)?;
    }
    lk.retract_clearance(&mut tp)?;
    let mut notice = Notice::default();
    notice.value("flat_levels", flats.len());
    notice.value("areas", areas);
    if areas == 0 {
        notice.issue(Issue::info("no_flat_areas", "no flat areas were found within the boundary"));
    }
    Ok((tp, notice))
}

#[allow(clippy::too_many_arguments)]
fn steep_shallow(
    op: &Operation,
    ctx: &Context,
    threshold_deg: f64,
    steep_stepdown: f64,
    shallow_stepover: f64,
    angle_deg: f64,
    steep_first: bool,
    steep_direction: Direction,
) -> Result<(Toolpath, Notice)> {
    let vtool = ctx.virtual_tool();
    let threshold = if threshold_deg > 0.0 { threshold_deg } else { 45.0 };
    let surf = Surface::build_for_walls(ctx, &vtool)?;
    let steep = || waterline(op, ctx, steep_stepdown, steep_direction, (threshold, 90.0), true, Some(&surf));
    let shallow = || parallel(op, ctx, shallow_stepover, angle_deg, Direction::Both, (0.0, threshold), Some(&surf));
    let (first, second) = if steep_first { (steep()?, shallow()?) } else { (shallow()?, steep()?) };
    let mut tp = first.0;
    tp.extend(&second.0)?;
    let mut notice = Notice::default();
    notice.value("threshold_deg", threshold);
    notice.value(
        "steep_passes",
        if steep_first { first.1.values.get("passes").cloned() } else { second.1.values.get("passes").cloned() }.unwrap_or_default(),
    );
    notice.value(
        "shallow_passes",
        if steep_first { second.1.values.get("passes").cloned() } else { first.1.values.get("passes").cloned() }.unwrap_or_default(),
    );
    Ok((tp, notice))
}

/// The boundary bounds helper for tests.
pub fn boundary_bounds(ctx: &Context) -> Result<Aabb2> {
    Ok(polyline::bounds_of(&ctx.boundary()?))
}

/// The heights a tool's tip clears the tops of the fixtures by (their upward faces plus the
/// clearance), when the operation keeps clear of fixtures at their own heights.
fn fixture_tops(ctx: &Context) -> Vec<f64> {
    let plan = &ctx.boundary;
    let Some(fx) = ctx.fixtures.filter(|f| plan.avoid_fixtures && plan.fixtures_as_solids && !f.is_empty()) else { return Vec::new() };
    let mut tops: Vec<f64> = fx
        .tris
        .iter()
        .zip(&fx.normals)
        .filter(|(t, n)| n.z > 0.999 && (t[0].z - t[1].z).abs() < 1e-6 && (t[0].z - t[2].z).abs() < 1e-6)
        .map(|(t, _)| t[0].z + plan.fixture_clearance + ctx.tolerance * 0.5)
        .filter(|z| z.is_finite())
        .collect();
    tops.sort_by(f64::total_cmp);
    tops.dedup_by(|a, b| (*a - *b).abs() < ctx.tolerance);
    tops
}

/// The region where a tool may sit at height `z` on a CL map: loops of `{CL < z}`.
fn free_region_of(map: &HeightMap, z: f64) -> Vec<Poly> {
    // Where the CL surface jumps (a vertical wall, or the edge of an open sheet), the contour
    // is interpolated between a free and a blocked cell, up to a cell into the blocked side, and
    // simplifying it may move it up to a cell further. So at a jump the low cell is taken as
    // high as its neighbour (one cell more of wall), and the shrink below takes the other cell.
    // A smooth slope has no jump: there the interpolation is close and one cell is enough.
    let jump = map.cell * 4.0;
    let raised: Vec<f64> = (0..map.z.len())
        .map(|k| {
            let (i, j) = (k % map.nx.max(1), k / map.nx.max(1));
            let v = map.get(i, j).unwrap_or(f64::NAN);
            if !v.is_finite() {
                return v;
            }
            [(i.wrapping_sub(1), j), (i + 1, j), (i, j.wrapping_sub(1)), (i, j + 1)]
                .iter()
                .filter_map(|&(a, b)| map.get(a, b))
                .filter(|n| n.is_finite() && *n - v > jump)
                .fold(v, f64::max)
        })
        .collect();
    // contours() returns loops where the map is above the level: negate.
    let neg = HeightMap {
        origin: map.origin,
        cell: map.cell,
        nx: map.nx,
        ny: map.ny,
        z: raised.iter().map(|v| if v.is_finite() { -v } else { f64::NEG_INFINITY }).collect(),
    };
    let loops: Vec<Poly> = neg.contours(-z).iter().map(|l| polyline::simplify_closed(l, map.cell)).filter(|l| l.len() >= 3).collect();
    // Where the contour was interpolated across a jump, one cell of shrink keeps the tool
    // centre on the free side.
    offset::offset_set(&loops, -map.cell, map.cell * 0.1).unwrap_or(loops)
}

/// For each cell of `rest`, the distance (mm) to the nearest cell whose stock stands above
/// `z`: a two-pass chamfer distance transform, within a few percent of the Euclidean distance.
fn material_distance(rest: &HeightMap, floor: Option<&HeightMap>, z: f64, roof: f64) -> Vec<f64> {
    let (nx, ny) = (rest.nx, rest.ny);
    let below_roof = |k: usize| floor.and_then(|f| f.z.get(k)).is_none_or(|b| !b.is_finite() || *b < roof);
    let mut d: Vec<f64> =
        rest.z.iter().enumerate().map(|(k, v)| if v.is_finite() && *v > z && below_roof(k) { 0.0 } else { f64::INFINITY }).collect();
    let (a, b) = (rest.cell, rest.cell * std::f64::consts::SQRT_2);
    let at = |d: &[f64], i: i64, j: i64| -> f64 {
        if i < 0 || j < 0 || i >= nx as i64 || j >= ny as i64 { f64::INFINITY } else { d[j as usize * nx + i as usize] }
    };
    for j in 0..ny as i64 {
        for i in 0..nx as i64 {
            let k = j as usize * nx + i as usize;
            let v = d[k].min(at(&d, i - 1, j) + a).min(at(&d, i, j - 1) + a).min(at(&d, i - 1, j - 1) + b).min(at(&d, i + 1, j - 1) + b);
            d[k] = v;
        }
    }
    for j in (0..ny as i64).rev() {
        for i in (0..nx as i64).rev() {
            let k = j as usize * nx + i as usize;
            let v = d[k].min(at(&d, i + 1, j) + a).min(at(&d, i, j + 1) + a).min(at(&d, i + 1, j + 1) + b).min(at(&d, i - 1, j + 1) + b);
            d[k] = v;
        }
    }
    d
}
