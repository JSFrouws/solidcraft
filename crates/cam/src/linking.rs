//! Heights, leads, ramps and the joining of passes into one toolpath: where the tool retracts
//! to, how it enters the material (plunge, ramp, helix) and leaves it (lead-out), and when it
//! may stay down between passes instead of retracting.

use serde::{Deserialize, Serialize};
use solidcore_record::{Vec2, Vec3};
use solidcraft_geom::prelude::*;

use crate::polyline::{self, Poly};
use crate::tool::Tool;
use crate::toolpath::{Move, MoveKind, Toolpath};
use crate::{CamError, Result};

/// What a height is measured from.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum HeightRef {
    #[default]
    StockTop,
    StockBottom,
    ModelTop,
    ModelBottom,
    /// The WCS origin plane (z = 0).
    Origin,
    /// An absolute z in the WCS.
    Absolute,
    /// The top of the selected geometry (the top height) — only for the bottom height.
    TopHeight,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Height {
    pub from: HeightRef,
    pub offset: f64,
}

impl Height {
    pub const fn new(from: HeightRef, offset: f64) -> Height {
        Height { from, offset }
    }
}

/// The five heights of an operation, in the operation's frame (tool axis z).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Heights {
    /// Rapids between operations and over clamps travel here.
    pub clearance: Height,
    /// Retracts between passes travel here.
    pub retract: Height,
    /// Rapids descend to here, then feed.
    pub feed: Height,
    /// Where cutting starts.
    pub top: Height,
    /// Where cutting ends.
    pub bottom: Height,
}

impl Default for Heights {
    fn default() -> Self {
        Heights {
            clearance: Height::new(HeightRef::StockTop, 10.0),
            retract: Height::new(HeightRef::StockTop, 5.0),
            feed: Height::new(HeightRef::StockTop, 2.0),
            top: Height::new(HeightRef::StockTop, 0.0),
            bottom: Height::new(HeightRef::ModelBottom, 0.0),
        }
    }
}

/// Heights resolved to numbers.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ResolvedHeights {
    pub clearance: f64,
    pub retract: f64,
    pub feed: f64,
    pub top: f64,
    pub bottom: f64,
}

impl Heights {
    /// Resolves against the stock and model extents along the tool axis.
    pub fn resolve(&self, stock_z: (f64, f64), model_z: (f64, f64)) -> Result<ResolvedHeights> {
        let one = |h: &Height, top: Option<f64>| -> Result<f64> {
            let base = match h.from {
                HeightRef::StockTop => stock_z.1,
                HeightRef::StockBottom => stock_z.0,
                HeightRef::ModelTop => model_z.1,
                HeightRef::ModelBottom => model_z.0,
                HeightRef::Origin => 0.0,
                HeightRef::Absolute => 0.0,
                HeightRef::TopHeight => top.ok_or_else(|| CamError::Param("only the bottom height may refer to the top height".into()))?,
            };
            crate::finite("height offset", h.offset)?;
            Ok(base + h.offset)
        };
        let top = one(&self.top, None)?;
        let r = ResolvedHeights {
            clearance: one(&self.clearance, None)?,
            retract: one(&self.retract, None)?,
            feed: one(&self.feed, None)?,
            top,
            bottom: one(&self.bottom, Some(top))?,
        };
        if r.bottom > r.top {
            return Err(CamError::Param(format!("bottom height {:.3} is above top height {:.3}", r.bottom, r.top)));
        }
        if r.retract < r.top {
            return Err(CamError::Param(format!("retract height {:.3} is below top height {:.3}", r.retract, r.top)));
        }
        if r.clearance < r.retract {
            return Err(CamError::Param(format!("clearance height {:.3} is below retract height {:.3}", r.clearance, r.retract)));
        }
        if r.feed < r.top {
            return Err(CamError::Param(format!("feed height {:.3} is below top height {:.3}", r.feed, r.top)));
        }
        Ok(r)
    }
}

/// How the tool enters the material.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Ramp {
    /// Straight down at the plunge feed.
    Plunge,
    /// Helix of `diameter` (tool-centre circle) descending at `angle_deg`.
    Helix { diameter: f64, angle_deg: f64 },
    /// Along the first pass, back and forth, descending at `angle_deg`.
    Zigzag { angle_deg: f64 },
    /// Along the pass's own contour, descending at `angle_deg`.
    Profile { angle_deg: f64 },
}

impl Default for Ramp {
    fn default() -> Self {
        Ramp::Helix { diameter: 0.0, angle_deg: 2.0 }
    }
}

/// Lead-in and lead-out: a tangent arc of `radius` sweeping `sweep_deg`, then (for the lead-in,
/// before) a straight `distance`. A vertical lead adds a quarter arc down to the cut.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Lead {
    pub radius: f64,
    pub sweep_deg: f64,
    pub distance: f64,
    pub vertical_radius: f64,
}

impl Default for Lead {
    fn default() -> Self {
        Lead { radius: 0.0, sweep_deg: 90.0, distance: 0.0, vertical_radius: 0.0 }
    }
}

/// Linking settings shared by operations.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Linking {
    pub ramp: Ramp,
    pub lead_in: Lead,
    pub lead_out: Lead,
    /// Farthest two passes may be for the tool to move between them at the cutting level
    /// (0: always retract).
    pub stay_down_distance: f64,
    /// Height above the current level for a stay-down link that leaves the material.
    pub lift_height: f64,
    /// Retract only to the retract height between passes (false: to the clearance height).
    pub minimum_retract: bool,
}

impl Default for Linking {
    fn default() -> Self {
        Linking {
            ramp: Ramp::default(),
            lead_in: Lead::default(),
            lead_out: Lead::default(),
            stay_down_distance: 0.0,
            lift_height: 0.0,
            minimum_retract: true,
        }
    }
}

/// A pass: a polyline at one level, closed or open, with the region the tool may travel in
/// while staying down (the cutter-location region of this level), when known.
#[derive(Clone, Debug, PartialEq)]
pub struct Pass {
    pub points: Vec<Vec3>,
    pub closed: bool,
}

/// Builds the toolpath of a list of passes at the same level, linking consecutive passes with
/// stay-down moves when they are close and inside `region` (XY cutter-location region), else
/// with a retract, a rapid and an entry.
pub struct Linker<'a> {
    pub tool: &'a Tool,
    pub heights: ResolvedHeights,
    pub linking: Linking,
    pub tolerance: f64,
}

impl Linker<'_> {
    /// Appends a retract from the current position to the retract (or clearance) height.
    pub fn retract(&self, tp: &mut Toolpath) -> Result<()> {
        let Some(cur) = tp.last_position() else { return Ok(()) };
        let h = if self.linking.minimum_retract { self.heights.retract } else { self.heights.clearance };
        if cur.z < h {
            let feed = self.tool.feeds.retract;
            let kind = if feed > 0.0 { MoveKind::Retract } else { MoveKind::Rapid };
            tp.push(Move::new(kind, Vec3::new(cur.x, cur.y, h), feed))?;
        }
        Ok(())
    }

    /// Appends a retract to the clearance height.
    pub fn retract_clearance(&self, tp: &mut Toolpath) -> Result<()> {
        let Some(cur) = tp.last_position() else { return Ok(()) };
        if cur.z < self.heights.clearance {
            tp.push(Move::new(MoveKind::Rapid, Vec3::new(cur.x, cur.y, self.heights.clearance), 0.0))?;
        }
        Ok(())
    }

    /// Rapid over to `xy` at the current (retract) height, then down to the feed height.
    fn approach(&self, tp: &mut Toolpath, xy: Vec2, target_z: f64) -> Result<()> {
        let h = tp.last_position().map_or(self.heights.clearance, |p| p.z.max(self.heights.retract));
        tp.rapid(Vec3::new(xy.x, xy.y, h))?;
        let feed_z = self.heights.feed.max(target_z);
        if feed_z < h {
            tp.rapid(Vec3::new(xy.x, xy.y, feed_z))?;
        }
        Ok(())
    }

    /// Enters the material at the start of `pass` (whose points are at the cutting level `z`),
    /// from `from_z` (the previous level's floor or the feed height), by the configured ramp.
    /// `region` is where the tool centre may be at this level.
    fn enter(&self, tp: &mut Toolpath, pass: &Pass, from_z: f64, region: Option<&[Poly]>) -> Result<()> {
        let Some(&start) = pass.points.first() else { return Ok(()) };
        let z = start.z;
        let depth = (from_z - z).max(0.0);
        let f = &self.tool.feeds;
        let start_xy = Vec2::new(start.x, start.y);
        // Lead-in before the pass: an arc tangent to the first segment, offset to the left.
        let lead = self.linking.lead_in;
        let lead_pts = lead_arc(pass, lead, true, self.tolerance);
        let entry_xy = lead_pts.first().map_or(start_xy, |p| Vec2::new(p.x, p.y));
        let entry_ok = region.is_none_or(|r| polyline::set_contains(r, entry_xy));
        let entry_xy = if entry_ok { entry_xy } else { start_xy };
        if depth <= 1e-9 {
            // Already at the level: move straight in.
            tp.push(Move::new(MoveKind::Link, Vec3::new(entry_xy.x, entry_xy.y, z), f.cutting))?;
        } else {
            match self.linking.ramp {
                Ramp::Plunge => {
                    self.approach(tp, entry_xy, from_z)?;
                    tp.push(Move::new(MoveKind::Plunge, Vec3::new(entry_xy.x, entry_xy.y, z), f.plunge))?;
                }
                Ramp::Helix { angle_deg, .. } if region.is_none() => {
                    // No region to keep a helix inside: ramp along the pass itself.
                    let angle = angle_deg.clamp(0.1, 45.0).to_radians();
                    self.ramp_along(tp, pass, false, angle, from_z, entry_xy)?;
                }
                Ramp::Helix { diameter, angle_deg } => {
                    // Helix about a centre inside the region, of the given diameter (default: a
                    // size that fits the tool's flat tip, so the centre is cut too).
                    let r_tool = self.tool.radius();
                    let d = if diameter > 0.0 { diameter } else { (self.tool.flat_radius() * 1.5).max(r_tool * 0.5) };
                    // A narrower helix leaves what is under the tool's middle standing (or, with
                    // teeth there, is no better than a plunge and takes thousands of moves).
                    let least = self.tool.least_ramp_width().max(self.tolerance * 4.0);
                    // The helix turns about a centre beside the start point (the start lies on
                    // its circle), and that circle must stay inside the region: towards -x where
                    // it fits, shrunk if need be, else on whichever side it does.
                    let fits = |d: f64, side: Vec2| region.is_none_or(|r| circle_inside(r, start_xy + side * (d * 0.5), d * 0.5, self.tolerance));
                    let sizes = || (0..8).map(|k| d * 0.5f64.powi(k)).take_while(|d| *d >= least).chain((d > least).then_some(least));
                    const SIDES: usize = 16;
                    let helix = sizes().map(|d| (d, Vec2::new(-1.0, 0.0))).find(|(d, side)| fits(*d, *side)).or_else(|| {
                        sizes()
                            .flat_map(|d| {
                                (1..SIDES).map(move |k| (d, Vec2::from_angle(std::f64::consts::PI + k as f64 / SIDES as f64 * std::f64::consts::TAU)))
                            })
                            .find(|(d, side)| fits(*d, *side))
                    });
                    let angle = angle_deg.clamp(0.1, 45.0).to_radians();
                    if let Some((d, side)) = helix {
                        let radius = d * 0.5;
                        let centre = start_xy + side * radius;
                        // The angle the start point lies at, seen from the centre.
                        let a_start = if side.y == 0.0 && side.x < 0.0 { 0.0 } else { (side * -1.0).angle() };
                        let drop_per_turn = std::f64::consts::TAU * radius * angle.tan();
                        let turns = (depth / drop_per_turn).max(1e-6);
                        let seg_per_turn = polyline::arc_segments(radius, std::f64::consts::TAU, self.tolerance).max(12);
                        let n = ((turns * seg_per_turn as f64).ceil() as usize).clamp(1, 200_000);
                        let first = centre + Vec2::from_angle(a_start) * radius;
                        self.approach(tp, first, from_z)?;
                        tp.push(Move::new(MoveKind::Ramp, Vec3::new(first.x, first.y, from_z), f.ramp))?;
                        for k in 1..=n {
                            let t = k as f64 / n as f64;
                            let a = a_start + t * turns * std::f64::consts::TAU;
                            let p = centre + Vec2::from_angle(a) * radius;
                            tp.push(Move::new(MoveKind::Ramp, Vec3::new(p.x, p.y, from_z - depth * t), f.ramp))?;
                        }
                        // Finish the circle flat so the floor of the helix is cut.
                        let flat = seg_per_turn;
                        let a0 = a_start + turns * std::f64::consts::TAU;
                        for k in 1..=flat {
                            let a = a0 + k as f64 / flat as f64 * std::f64::consts::TAU;
                            let p = centre + Vec2::from_angle(a) * radius;
                            tp.push(Move::new(MoveKind::Ramp, Vec3::new(p.x, p.y, z), f.ramp))?;
                        }
                        tp.push(Move::new(MoveKind::Link, Vec3::new(entry_xy.x, entry_xy.y, z), f.cutting))?;
                    } else if reach(pass, depth / angle.tan()) >= least {
                        // No room for a helix: down along the pass, which is where the tool goes.
                        self.ramp_along(tp, pass, false, angle, from_z, entry_xy)?;
                    } else {
                        self.approach(tp, entry_xy, from_z)?;
                        tp.push(Move::new(MoveKind::Plunge, Vec3::new(entry_xy.x, entry_xy.y, z), f.plunge))?;
                    }
                }
                Ramp::Zigzag { angle_deg } | Ramp::Profile { angle_deg } => {
                    let angle = angle_deg.clamp(0.1, 45.0).to_radians();
                    self.ramp_along(tp, pass, matches!(self.linking.ramp, Ramp::Zigzag { .. }), angle, from_z, entry_xy)?;
                }
            }
        }
        if entry_ok {
            for p in &lead_pts {
                tp.push(Move::new(MoveKind::Lead, Vec3::new(p.x, p.y, z), f.lead_in))?;
            }
        }
        Ok(())
    }

    /// Down from `from_z` to the pass's level along the pass (back and forth over its start when
    /// `zigzag`), ending where it begins, then to `entry`.
    fn ramp_along(&self, tp: &mut Toolpath, pass: &Pass, zigzag: bool, angle: f64, from_z: f64, entry: Vec2) -> Result<()> {
        let Some(z) = pass.points.first().map(|p| p.z) else { return Ok(()) };
        let depth = (from_z - z).max(0.0);
        let f = &self.tool.feeds;
        let along: Vec<Vec2> = ramp_track(pass, zigzag, depth / angle.tan(), self.tolerance).iter().map(|p| Vec2::new(p.x, p.y)).collect();
        let Some(&first) = along.first() else { return Ok(()) };
        self.approach(tp, first, from_z)?;
        tp.push(Move::new(MoveKind::Ramp, Vec3::new(first.x, first.y, from_z), f.ramp))?;
        let total: f64 = along.windows(2).map(|w| w[0].dist(w[1])).sum();
        let mut run = 0.0;
        for w in along.windows(2) {
            run += w[0].dist(w[1]);
            let zz = from_z - depth * (run / total.max(1e-9)).min(1.0);
            tp.push(Move::new(MoveKind::Ramp, Vec3::new(w[1].x, w[1].y, zz), f.ramp))?;
        }
        tp.push(Move::new(MoveKind::Link, Vec3::new(entry.x, entry.y, z), f.cutting))
    }

    /// Cuts along the pass (the tool is at its first point).
    fn cut_pass(&self, tp: &mut Toolpath, pass: &Pass) -> Result<()> {
        let f = self.tool.feeds.cutting;
        for p in pass.points.iter().skip(1) {
            tp.cut(*p, f)?;
        }
        if pass.closed
            && let Some(first) = pass.points.first()
        {
            tp.cut(*first, f)?;
        }
        Ok(())
    }

    fn leave(&self, tp: &mut Toolpath, pass: &Pass, region: Option<&[Poly]>) -> Result<()> {
        let pts = lead_arc(pass, self.linking.lead_out, false, self.tolerance);
        if let Some(last) = pts.last()
            && region.is_none_or(|r| polyline::set_contains(r, Vec2::new(last.x, last.y)))
        {
            let z = pass.points.first().map_or(0.0, |p| p.z);
            for p in &pts {
                tp.push(Move::new(MoveKind::Lead, Vec3::new(p.x, p.y, z), self.tool.feeds.lead_out))?;
            }
        }
        Ok(())
    }

    /// Links and cuts `passes` in order. Passes at one level that lie within the stay-down
    /// distance and whose connecting segment stays inside `region` are joined without a
    /// retract. `from_z` is where entries begin (the previous level, or the feed height).
    pub fn run(&self, tp: &mut Toolpath, passes: &[Pass], region: Option<&[Poly]>, from_z: f64) -> Result<()> {
        for pass in passes {
            if pass.points.len() < 2 && !(pass.points.len() == 1 && !pass.closed) {
                continue;
            }
            let Some(&start) = pass.points.first() else { continue };
            let stay = match tp.last_position() {
                Some(cur) if (cur.z - start.z).abs() < 1e-9 && self.linking.stay_down_distance > 0.0 => {
                    let a = Vec2::new(cur.x, cur.y);
                    let b = Vec2::new(start.x, start.y);
                    a.dist(b) <= self.linking.stay_down_distance && region.is_some_and(|r| polyline::segment_inside(r, a, b, self.tolerance))
                }
                _ => false,
            };
            if stay {
                tp.push(Move::new(MoveKind::Link, start, self.tool.feeds.cutting))?;
            } else {
                self.retract(tp)?;
                self.enter(tp, pass, from_z, region)?;
            }
            self.cut_pass(tp, pass)?;
            self.leave(tp, pass, region)?;
        }
        Ok(())
    }
}

/// How far from its start the first `length` mm of a pass get.
fn reach(pass: &Pass, length: f64) -> f64 {
    let Some(&start) = pass.points.first() else { return 0.0 };
    let (mut far, mut left, mut at) = (0.0f64, length, start);
    for p in pass.points.iter().skip(1) {
        let d = at.dist(*p);
        let q = if d > left { at + (*p - at) * (left / d) } else { *p };
        far = far.max(q.dist(start));
        left -= d;
        if left <= 0.0 {
            break;
        }
        at = *p;
    }
    far
}

/// Whether a circle lies inside the region.
fn circle_inside(region: &[Poly], c: Vec2, r: f64, tol: f64) -> bool {
    if !polyline::set_contains(region, c) {
        return false;
    }
    polyline::distance_to_set(region, c) >= r - tol
}

/// The points of a lead arc: tangent to the pass's first (lead-in) or last (lead-out) segment,
/// curving to the left of the direction of travel (into the already-cut side for climb milling
/// on an outer contour running counter-clockwise around the material… the operation orients
/// the pass so the lead lands on the open side), ending at the pass start (lead-in) or starting
/// at its end (lead-out). Empty when the lead has no radius and no distance.
pub fn lead_arc(pass: &Pass, lead: Lead, lead_in: bool, tol: f64) -> Vec<Vec3> {
    if lead.radius <= 0.0 && lead.distance <= 0.0 {
        return Vec::new();
    }
    let n = pass.points.len();
    if n < 2 {
        return Vec::new();
    }
    let (p, q) = if lead_in { (pass.points[0], pass.points[1]) } else { (pass.points[n - 1], pass.points[n - 2]) };
    let z = p.z;
    let p2 = Vec2::new(p.x, p.y);
    let q2 = Vec2::new(q.x, q.y);
    // Direction of travel at the point: into the pass (lead-in) or out of it (lead-out).
    let Some(dir) = (if lead_in { q2 - p2 } else { p2 - q2 }).normalized() else { return Vec::new() };
    let left = Vec2::new(-dir.y, dir.x);
    let mut pts: Vec<Vec2> = Vec::new();
    let sweep = lead.sweep_deg.clamp(0.0, 180.0).to_radians();
    if lead.radius > 0.0 && sweep > 0.0 {
        let c = p2 + left * lead.radius;
        let k = polyline::arc_segments(lead.radius, sweep, tol).max(2);
        // Angle of p about c is -left; the arc goes back (lead-in) along -dir.
        let a0 = (p2 - c).angle();
        for i in 0..=k {
            let t = i as f64 / k as f64;
            // Lead-in: from the arc's far end to p. Lead-out: from p outward.
            let a = if lead_in { a0 - sweep * (1.0 - t) } else { a0 - sweep * t };
            pts.push(c + Vec2::from_angle(a) * lead.radius);
        }
    } else {
        pts.push(p2);
    }
    if lead.distance > 0.0 {
        // Straight part tangent at the arc's outer end.
        if lead_in {
            let first = pts[0];
            let tangent = if lead.radius > 0.0 && sweep > 0.0 {
                let a = (first - (p2 + left * lead.radius)).angle();
                Vec2::from_angle(a + std::f64::consts::FRAC_PI_2)
            } else {
                dir
            };
            pts.insert(0, first - tangent * lead.distance);
        } else {
            let last = *pts.last().unwrap_or(&p2);
            let tangent = if lead.radius > 0.0 && sweep > 0.0 {
                let a = (last - (p2 + left * lead.radius)).angle();
                Vec2::from_angle(a + std::f64::consts::FRAC_PI_2)
            } else {
                dir
            };
            pts.push(last + tangent * lead.distance);
        }
    }
    if lead_in {
        pts.pop();
    } else {
        pts.remove(0);
    }
    pts.into_iter().map(|v| Vec3::new(v.x, v.y, z)).collect()
}

/// The XY track of a ramp of length `length` along the pass: back and forth over its start
/// (zigzag) or around it (profile).
fn ramp_track(pass: &Pass, zigzag: bool, length: f64, tol: f64) -> Vec<Vec3> {
    let pts: Vec<Vec2> = pass.points.iter().map(|p| Vec2::new(p.x, p.y)).collect();
    let n = pts.len();
    if n < 2 {
        return pass.points.clone();
    }
    let mut out = vec![pts[0]];
    let mut remaining = length.max(tol);
    let mut i = 0usize;
    let mut forward = true;
    let mut guard = 0usize;
    while remaining > 0.0 && guard < 1_000_000 {
        guard += 1;
        let j = if pass.closed && !zigzag {
            (i + 1) % n
        } else if forward {
            if i + 1 >= n {
                forward = false;
                continue;
            }
            i + 1
        } else {
            if i == 0 {
                forward = true;
                continue;
            }
            i - 1
        };
        let seg = pts[j] - pts[i];
        let len = seg.len();
        if len <= 1e-12 {
            i = j;
            continue;
        }
        if len >= remaining {
            out.push(pts[i] + seg * (remaining / len));
            remaining = 0.0;
        } else {
            out.push(pts[j]);
            remaining -= len;
            i = j;
        }
    }
    // Return to the pass start so the cut begins there.
    let z = pass.points[0].z;
    let mut res: Vec<Vec3> = out.iter().map(|p| Vec3::new(p.x, p.y, z)).collect();
    // Reverse: the ramp descends while travelling, ending at the start of the pass.
    res.reverse();
    res
}

/// Most laps a ramp of [`guard_links_and_entries`] takes before the entry stays a plunge.
const MAX_RAMP_LAPS: f64 = 1000.0;

/// What [`guard_links_and_entries`] changed: links lifted over standing material, and straight
/// entries turned into ramps (or, with nowhere to ramp, left as plunges).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Guarded {
    pub links_lifted: usize,
    pub entries_ramped: usize,
    pub entries_plunged: usize,
}

/// Checks a roughing toolpath's links and entries against the stock as the moves before them
/// leave it (`stock`, lowered move by move), so that neither takes more than the `stepdown`:
/// - a stay-down link at a level's height that would cut through material standing more than
///   the stepdown above it lifts over that material (plus the lift height, at least 1 mm), or,
///   where that is no lower than a retract and the retract height clears the stock under the
///   whole tool, retracts and goes over at the rapid rate;
/// - a straight entry that would go down through more than the stepdown of uncut material
///   ramps instead, back and forth along the start of the pass it enters (at the ramp's angle,
///   each lap short enough that it takes no more than the stepdown), from just above that
///   material. With `Ramp::Plunge` chosen, or no pass at least the tool's radius long to ramp
///   along, it stays a plunge (and is counted).
pub fn guard_links_and_entries(tp: &mut Toolpath, lk: &Linker, stock: &mut crate::simulate::StockMap, stepdown: f64) -> Result<Guarded> {
    let mut g = Guarded::default();
    if !(stepdown.is_finite() && stepdown > 0.0) {
        return Ok(g);
    }
    let tool = lk.tool;
    let f = &tool.feeds;
    let tol = lk.tolerance.max(1e-6);
    let lift = lk.linking.lift_height.max(1.0);
    let ramp_tan = match lk.linking.ramp {
        Ramp::Plunge => None,
        Ramp::Helix { angle_deg, .. } | Ramp::Zigzag { angle_deg } | Ramp::Profile { angle_deg } => {
            Some(angle_deg.clamp(0.1, 45.0).to_radians().tan())
        }
    };
    let moves = std::mem::take(&mut tp.moves);
    let mut cuts = Unswept::new(tool.radius());
    let mut out = Toolpath { moves: Vec::with_capacity(moves.len()), ..tp.clone() };
    let level = |a: Vec3, b: Vec3| (a.z - b.z).abs() < 1e-9;
    let same_xy = |a: Vec3, b: Vec3| Vec2::new(a.x - b.x, a.y - b.y).len() < 1e-9;
    for (i, m) in moves.iter().enumerate() {
        let Some(a) = out.last_position() else {
            out.push(*m)?;
            continue;
        };
        let link = m.kind == MoveKind::Link && level(a, m.to) && !same_xy(a, m.to);
        // A helix or a ramp starts with a straight move down to the level above: an entry too.
        let entry = matches!(m.kind, MoveKind::Plunge | MoveKind::Link | MoveKind::Ramp) && same_xy(a, m.to) && m.to.z < a.z - 1e-9;
        if !(link || entry) {
            if m.kind != MoveKind::Rapid {
                cuts.add(a, m.to);
            }
            out.push(*m)?;
            continue;
        }
        let k0 = out.moves.len();
        let mut from = a;
        if link {
            let depth = cuts.depth(stock, tool, a, m.to, stepdown);
            if depth <= stepdown + tol {
                cuts.add(a, m.to);
                out.push(*m)?;
                continue;
            }
            // Over the material and back down where the link ends.
            let top = a.z + depth;
            let up = top + lift;
            let retract = if lk.linking.minimum_retract { lk.heights.retract } else { lk.heights.clearance };
            // The depth leaves out the stock under the tool's outer cells; a rapid across at the
            // retract height must clear that too.
            if up >= retract && highest_under(stock, tool, a, m.to) + tol < retract {
                // A retract is no higher, and clears the material too.
                lk.retract(&mut out)?;
                from = Vec3::new(m.to.x, m.to.y, retract);
                out.rapid(from)?;
            } else {
                for p in [Vec3::new(a.x, a.y, up), Vec3::new(m.to.x, m.to.y, up)] {
                    out.push(Move::new(MoveKind::Link, p, f.cutting))?;
                }
                from = Vec3::new(m.to.x, m.to.y, up);
            }
            g.links_lifted += 1;
        }
        // Going straight down from `from` to `m.to`.
        let depth = cuts.depth(stock, tool, from, m.to, stepdown);
        // A tool that cannot cut at its middle ramps into any material under that.
        let deep = depth > stepdown * 1.1 + tol
            || (!tool.cuts_at_centre() && depth > least_solid(tool) && {
                cuts.sweep_near(stock, tool, from, m.to);
                let middle = Tool { diameter: tool.diameter * CORE + 3.0 * stock.map.cell, ..tool.clone() };
                stock.engagement(&middle, from, m.to, stepdown).0 > least_solid(tool)
            });
        let track = match ramp_tan {
            Some(t) if deep => entry_track(moves.get(i + 1..).unwrap_or_default(), m.to, stepdown / (2.0 * t) * 0.9),
            _ => Vec::new(),
        };
        let track_len: f64 = track.windows(2).map(|w| w[0].dist(w[1])).sum();
        // The ramp starts above the material along all of its track, not only where it began
        // to go down: the stock can stand higher a little way along.
        let mut high = depth;
        if track_len >= tool.radius() {
            for w in track.windows(2) {
                let (p, q) = (Vec3::new(w[0].x, w[0].y, m.to.z), Vec3::new(w[1].x, w[1].y, m.to.z));
                high = high.max(cuts.depth(stock, tool, p, q, stepdown));
            }
        }
        // Laps needed (an even number, so the ramp ends where the pass starts).
        let laps = ramp_tan.map_or(f64::INFINITY, |t| ((high + tol) / (track_len * t) / 2.0).ceil().max(1.0) * 2.0);
        match ramp_tan {
            Some(_) if deep && track_len >= tool.radius() && laps <= MAX_RAMP_LAPS => {
                // Down through the air to just above the material (or up to it, after a lift
                // lower than the stock along the track), then a ramp along the track and back,
                // an even number of laps so it ends where the pass starts.
                let top = m.to.z + high + tol;
                if top < from.z - 1e-9 {
                    out.push(Move::new(MoveKind::Plunge, Vec3::new(from.x, from.y, top), f.plunge))?;
                } else if top > from.z + 1e-9 {
                    out.push(Move::new(MoveKind::Link, Vec3::new(from.x, from.y, top), f.cutting))?;
                }
                let drop = top - m.to.z;
                let total = laps * track_len;
                let mut run = 0.0;
                let mut at = Vec2::new(m.to.x, m.to.y);
                for lap in 0..laps as usize {
                    let legs: Vec<Vec2> =
                        if lap % 2 == 0 { track.iter().skip(1).copied().collect() } else { track.iter().rev().skip(1).copied().collect() };
                    for p in legs {
                        run += at.dist(p);
                        at = p;
                        let z = top - drop * (run / total).min(1.0);
                        out.push(Move::new(MoveKind::Ramp, Vec3::new(p.x, p.y, z), f.ramp))?;
                    }
                }
                out.push(Move::new(MoveKind::Link, m.to, f.cutting))?;
                g.entries_ramped += 1;
            }
            _ => {
                if deep {
                    g.entries_plunged += 1;
                }
                out.push(if link { Move::new(MoveKind::Plunge, m.to, f.plunge) } else { *m })?;
            }
        }
        // The moves that replaced it cut the stock.
        let mut p = a;
        for q in out.moves.get(k0..).unwrap_or_default() {
            cuts.add(p, q.to);
            p = q.to;
        }
    }
    cuts.sweep_all(stock, tool);
    *tp = out;
    Ok(g)
}

/// The highest stock anywhere under the tool, and a cell beyond its edge, as it moves from `a`
/// to `b` (`NEG_INFINITY` where there is none).
fn highest_under(stock: &crate::simulate::StockMap, tool: &Tool, a: Vec3, b: Vec3) -> f64 {
    let m = &stock.map;
    let (cell, reach) = (m.cell, tool.radius() + m.cell);
    let n = ((Vec2::new(b.x - a.x, b.y - a.y).len() / (cell * 0.7)).ceil() as usize).clamp(1, 1_000_000);
    let ri = (reach / cell).ceil() as i64 + 1;
    let mut top = f64::NEG_INFINITY;
    for k in 0..=n {
        let q = a + (b - a) * (k as f64 / n as f64);
        let ci = ((q.x - m.origin.x) / cell).round() as i64;
        let cj = ((q.y - m.origin.y) / cell).round() as i64;
        for j in (cj - ri).max(0)..=(cj + ri).min(m.ny as i64 - 1) {
            for i in (ci - ri).max(0)..=(ci + ri).min(m.nx as i64 - 1) {
                let p = m.point(i as usize, j as usize);
                if Vec2::new(p.x - q.x, p.y - q.y).len() <= reach
                    && let Some(z) = m.get(i as usize, j as usize).filter(|z| z.is_finite())
                {
                    top = top.max(z);
                }
            }
        }
    }
    top
}

/// The part of a tool's diameter, about its axis, that only a tool with teeth at its centre cuts
/// going straight down.
const CORE: f64 = 0.5;

/// The least material under a tool's middle that counts as solid: thinner than that (what a
/// finish pass takes off a floor) the hollow in the tool's end takes in.
fn least_solid(tool: &Tool) -> f64 {
    (tool.diameter * 0.05).max(0.1)
}

/// An entry that drills: straight down (or round a circle too narrow to clear it) with solid
/// material under the tool's middle ([`solid_entries`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SolidEntry {
    /// The index of the move (the last one, of a ramp) in its toolpath.
    pub move_index: usize,
    /// Where it ends, and how much material it goes down through (mm).
    pub at: Vec3,
    pub depth: f64,
}

/// The feed moves of a 3-axis toolpath that go straight down into solid material: `stock` as the
/// operations before it leave it, less what the toolpath's own moves have cut by then (worked out
/// from the moves themselves, so a tool finer than the stock map's cells is judged right).
/// A ramp that travels less than [`Tool::least_ramp_width`] across clears nothing under a tool
/// that cannot cut there, and counts as straight down.
pub fn solid_entries(tp: &Toolpath, tool: &Tool, stock: &crate::simulate::StockMap) -> Vec<SolidEntry> {
    let up = Vec3::new(0.0, 0.0, 1.0);
    let moves = &tp.moves;
    let mut before = Unswept::new(tool.radius());
    let mut out: Vec<SolidEntry> = Vec::new();
    // How far the ramp going on spreads where it goes down. Over a wavy surface it may rise
    // between: that is still one ramp.
    let mut ramp: Option<Spread> = None;
    let mut ramp_moves: Vec<(Vec3, Vec3)> = Vec::new();
    let descends = |a: Vec3, b: Vec3| b.z < a.z - 1e-9;
    for (i, m) in moves.iter().enumerate().skip(1) {
        let Some(a) = moves.get(i - 1).map(|p| p.to) else { continue };
        if m.kind == MoveKind::Rapid || (m.axis - up).len() > 1e-6 {
            continue;
        }
        let (a2, b2) = (Vec2::new(a.x, a.y), Vec2::new(m.to.x, m.to.y));
        if descends(a, m.to) && a2.dist(b2) < 1e-6 {
            let depth = before.solid_under(stock, tool, b2, a.z, m.to.z);
            if depth > least_solid(tool) {
                out.push(SolidEntry { move_index: i, at: m.to, depth });
            }
        } else if !tool.cuts_at_centre() && m.kind == MoveKind::Ramp && (descends(a, m.to) || ramp.is_some()) {
            if descends(a, m.to) {
                let spread = ramp.get_or_insert_with(|| Spread::new(a2));
                spread.add(a2);
                spread.add(b2);
            }
            ramp_moves.push((a, m.to));
            let goes_on = moves
                .get(i + 1)
                .is_some_and(|n| n.kind == MoveKind::Ramp && (n.axis - up).len() <= 1e-6 && Vec2::new(n.to.x, n.to.y).dist(b2) >= 1e-6);
            if goes_on {
                continue;
            }
            if let Some(spread) = ramp.take()
                && spread.width() < tool.least_ramp_width() * 0.98
            {
                let (top, low) = ramp_moves.iter().fold((a.z, m.to.z), |(top, low), r| (top.max(r.0.z), low.min(r.1.z)));
                let depth = before.solid_under(stock, tool, spread.middle(), top, low);
                if depth > least_solid(tool) {
                    out.push(SolidEntry { move_index: i, at: m.to, depth });
                }
            }
            for (p, q) in ramp_moves.drain(..) {
                before.add(p, q);
            }
            continue;
        }
        before.add(a, m.to);
    }
    out
}

/// How far a set of points spreads, in each of [`Spread::WAYS`] directions half a turn apart.
#[derive(Clone, Copy)]
struct Spread([(f64, f64); Spread::WAYS]);

impl Spread {
    /// Enough to find the largest distance between two of the points to within half a percent.
    const WAYS: usize = 16;

    fn new(p: Vec2) -> Spread {
        let mut s = Spread([(f64::INFINITY, f64::NEG_INFINITY); Self::WAYS]);
        s.add(p);
        s
    }

    fn add(&mut self, p: Vec2) {
        for (k, (lo, hi)) in self.0.iter_mut().enumerate() {
            let x = p.dot(Vec2::from_angle(k as f64 / Self::WAYS as f64 * std::f64::consts::PI));
            (*lo, *hi) = (lo.min(x), hi.max(x));
        }
    }

    /// The largest distance between two of the points.
    fn width(&self) -> f64 {
        self.0.iter().map(|(lo, hi)| hi - lo).fold(0.0, f64::max)
    }

    /// The middle of the box around the points.
    fn middle(&self) -> Vec2 {
        let mid = |k: usize| self.0.get(k).map_or(0.0, |(lo, hi)| (lo + hi) * 0.5);
        Vec2::new(mid(0), mid(Self::WAYS / 2))
    }
}

/// Turns the straight entries of a finishing toolpath into solid material ([`solid_entries`]) into
/// ramps of at most `angle_deg`: along the start of the pass they enter and back, raised off it by
/// ever less, so the tool never goes below the pass. `stock` is as for [`solid_entries`]. An entry
/// with too little pass after it to clear what is under the tool's middle stays. Returns how many
/// were changed.
pub fn ramp_into_passes(tp: &mut Toolpath, tool: &Tool, stock: &crate::simulate::StockMap, angle_deg: f64) -> Result<usize> {
    let mut entries = solid_entries(tp, tool, stock).into_iter().map(|e| e.move_index).peekable();
    if entries.peek().is_none() {
        return Ok(0);
    }
    let slope = angle_deg.clamp(0.1, 45.0).to_radians().tan();
    let xy = |p: Vec3| Vec2::new(p.x, p.y);
    let moves = std::mem::take(&mut tp.moves);
    let mut out = Toolpath { moves: Vec::with_capacity(moves.len()), ..tp.clone() };
    let mut before = Unswept::new(tool.radius());
    let mut changed = 0;
    for (i, m) in moves.iter().enumerate() {
        let k0 = out.moves.len();
        let from = out.last_position();
        let here = entries.next_if_eq(&i).is_some();
        if let Some(a) = from.filter(|_| here && matches!(m.kind, MoveKind::Plunge | MoveKind::Link)) {
            let after = moves.get(i + 1..).unwrap_or_default();
            let room = a.z - m.to.z;
            // The most material under the tool's middle anywhere along a track.
            let most = |track: &[Vec3]| {
                let over = |p: Vec3| before.solid_under(stock, tool, xy(p), p.z + room, p.z);
                track
                    .windows(2)
                    .flat_map(|w| {
                        let n = (w[0].dist(w[1]) / (tool.radius() * 0.5)).ceil().clamp(1.0, 1000.0) as usize;
                        (0..=n).map(move |k| w[0] + (w[1] - w[0]) * (k as f64 / n as f64))
                    })
                    .map(over)
                    .fold(0.0, f64::max)
            };
            // Out and back once where the pass is long enough for the angle, else more often.
            let width = tool.least_ramp_width();
            let depth = before.solid_under(stock, tool, xy(m.to), a.z, m.to.z);
            let track = pass_track(after, m.to, depth / slope * 0.5, width);
            let high = (most(&track) + least_solid(tool)).min(room);
            let length: f64 = track.windows(2).map(|w| xy(w[0]).dist(xy(w[1]))).sum();
            let laps = (high / (length * slope) * 0.5).ceil().max(1.0) * 2.0;
            let wide = track.iter().skip(1).fold(Spread::new(xy(m.to)), |mut s, p| {
                s.add(xy(*p));
                s
            });
            if wide.width() >= width * 0.99 && laps <= MAX_RAMP_LAPS {
                let up = Vec3::new(0.0, 0.0, 1.0);
                if high < room - 1e-9 {
                    out.push(Move { to: m.to + up * high, ..*m })?;
                }
                let (mut run, mut at) = (0.0, xy(m.to));
                for lap in 0..laps as usize {
                    let n = track.len();
                    for k in 1..n {
                        let Some(p) = track.get(if lap % 2 == 0 { k } else { n - 1 - k }) else { continue };
                        run += at.dist(xy(*p));
                        at = xy(*p);
                        let left = (high * (1.0 - run / (laps * length))).max(0.0);
                        out.push(Move::new(MoveKind::Ramp, *p + up * left, tool.feeds.ramp))?;
                    }
                }
                changed += 1;
            }
        }
        if out.moves.len() == k0 {
            out.push(*m)?;
        }
        let mut p = from;
        for q in out.moves.get(k0..).unwrap_or_default() {
            if let Some(p) = p.filter(|_| q.kind != MoveKind::Rapid) {
                before.add(p, q.to);
            }
            p = Some(q.to);
        }
    }
    *tp = out;
    Ok(changed)
}

/// The start of the pass that `after` cuts from `start` on: `length` mm of it (in XY), or as much
/// more as it takes to spread over `width`, or all there is.
fn pass_track(after: &[Move], start: Vec3, length: f64, width: f64) -> Vec<Vec3> {
    let xy = |p: Vec3| Vec2::new(p.x, p.y);
    let mut track = vec![start];
    let mut spread = Spread::new(xy(start));
    let (mut last, mut left) = (start, length.max(width));
    for m in after.iter().take_while(|m| m.kind == MoveKind::Cut) {
        let d = xy(last).dist(xy(m.to));
        if d > left {
            let p = last + (m.to - last) * (left / d);
            let mut with = spread;
            with.add(xy(p));
            if with.width() >= width * 0.99 {
                track.push(p);
                break;
            }
        }
        left = (left - d).max(0.0);
        track.push(m.to);
        spread.add(xy(m.to));
        last = m.to;
        if left <= 0.0 && spread.width() >= width * 0.99 {
            break;
        }
    }
    track
}

/// Cuts not yet swept into the stock, bucketed by where they are: a check sweeps only those
/// that can reach the stock under the move it checks (lowering the stock is a minimum, so the
/// order they are swept in does not matter).
struct Unswept {
    segs: Vec<(Vec3, Vec3)>,
    swept: Vec<bool>,
    buckets: std::collections::HashMap<(i64, i64), Vec<u32>>,
    size: f64,
    reach: f64,
}

impl Unswept {
    fn new(r: f64) -> Unswept {
        Unswept { segs: Vec::new(), swept: Vec::new(), buckets: Default::default(), size: (r * 4.0).max(1.0), reach: r }
    }

    /// The buckets within `grow` of the segment `a`–`b` in XY (and at most a few beside them):
    /// in each row of buckets, those beside the part of the segment that comes near the row. A
    /// long diagonal then takes buckets along its length, not all those of its bounding box.
    fn keys(&self, a: Vec3, b: Vec3, grow: f64) -> impl Iterator<Item = (i64, i64)> + use<> {
        let size = self.size;
        let k = move |v: f64| (v / size).floor().clamp(-1.0e9, 1.0e9) as i64;
        let (lo, hi) = if a.y <= b.y { (a, b) } else { (b, a) };
        let (j0, j1) = (k(lo.y - grow), k(hi.y + grow));
        // A segment spanning more than a few thousand buckets is not split finer than that.
        (j0..=j1.min(j0 + 4096)).flat_map(move |j| {
            let dy = hi.y - lo.y;
            // Where the segment enters and leaves the row grown by `grow`, as fractions of it.
            let (t0, t1) = if dy > 1e-9 {
                let at = |y: f64| ((y - lo.y) / dy).clamp(0.0, 1.0);
                (at(j as f64 * size - grow), at((j + 1) as f64 * size + grow))
            } else {
                (0.0, 1.0)
            };
            let x = |t: f64| lo.x + (hi.x - lo.x) * t;
            // A hair wider, so rounding never leaves out a bucket the segment only touches.
            let (i0, i1) = (k(x(t0).min(x(t1)) - grow - 1e-9 * size), k(x(t0).max(x(t1)) + grow + 1e-9 * size));
            (i0..=i1.min(i0 + 4096)).map(move |i| (i, j))
        })
    }

    fn add(&mut self, a: Vec3, b: Vec3) {
        let n = self.segs.len() as u32;
        self.segs.push((a, b));
        self.swept.push(false);
        for key in self.keys(a, b, 0.0) {
            self.buckets.entry(key).or_default().push(n);
        }
    }

    /// The deepest material above the tool tip moving from `a` to `b` ([`StockMap::engagement`]).
    /// Measured first on the stock as it is: with cuts not swept yet it holds more material than
    /// is left, so a depth within `limit` there is within it after them. Only past it are the
    /// cuts near the move swept and the depth measured again.
    ///
    /// [`StockMap::engagement`]: crate::simulate::StockMap::engagement
    fn depth(&mut self, stock: &mut crate::simulate::StockMap, tool: &Tool, a: Vec3, b: Vec3, limit: f64) -> f64 {
        let (d, _) = stock.engagement(tool, a, b, limit);
        if d <= limit {
            return d;
        }
        self.sweep_near(stock, tool, a, b);
        stock.engagement(tool, a, b, limit).0
    }

    /// Sweeps every cut that can lower the stock under the tool moving from `a` to `b`.
    fn sweep_near(&mut self, stock: &mut crate::simulate::StockMap, tool: &Tool, a: Vec3, b: Vec3) {
        let mut near = Vec::new();
        for key in self.keys(a, b, 2.0 * self.reach) {
            let Some(list) = self.buckets.remove(&key) else { continue };
            for k in list {
                if let (Some(s), Some(&c)) = (self.swept.get_mut(k as usize), self.segs.get(k as usize))
                    && !*s
                {
                    *s = true;
                    near.push(c);
                }
            }
        }
        stock.cut_many(tool, &near);
    }

    /// The most material between `top` and `z` under the middle of the tool at `c`: the stock's
    /// own height there, lowered by the cuts added so far.
    fn solid_under(&self, stock: &crate::simulate::StockMap, tool: &Tool, c: Vec2, top: f64, z: f64) -> f64 {
        const RINGS: usize = 3;
        let m = &stock.map;
        let core = tool.radius() * CORE;
        let mut left: Vec<(Vec2, f64, f64)> = Vec::new();
        for ring in 0..=RINGS {
            for k in 0..(ring * 6).max(1) {
                let p = c + Vec2::from_angle(k as f64 / (ring * 6).max(1) as f64 * std::f64::consts::TAU) * (core * ring as f64 / RINGS as f64);
                let (i, j) = (((p.x - m.origin.x) / m.cell).round(), ((p.y - m.origin.y) / m.cell).round());
                if i < 0.0 || j < 0.0 {
                    continue;
                }
                let (i, j) = (i as usize, j as usize);
                let Some(h) = m.get(i, j).filter(|h| h.is_finite()) else { continue };
                // Below the stock's own bottom is air.
                let low = (z + tool.profile(p.dist(c))).max(stock.floor_at(i, j));
                if h.min(top) > low + 1e-6 {
                    left.push((p, h, low));
                }
            }
        }
        let at = Vec3::new(c.x, c.y, z);
        let mut seen = std::collections::HashSet::new();
        for key in self.keys(at, at, 2.0 * self.reach) {
            if left.is_empty() {
                break;
            }
            for n in self.buckets.get(&key).into_iter().flatten() {
                let Some(&(a, b)) = self.segs.get(*n as usize).filter(|_| seen.insert(*n)) else { continue };
                for (p, h, _) in &mut left {
                    if let Some(cut) = crate::simulate::bottom_over(tool, *p, a, b) {
                        *h = h.min(cut);
                    }
                }
            }
        }
        left.iter().map(|(_, h, low)| h.min(top) - low).fold(0.0, f64::max)
    }

    fn sweep_all(&mut self, stock: &mut crate::simulate::StockMap, tool: &Tool) {
        let left: Vec<(Vec3, Vec3)> = self.segs.iter().zip(&self.swept).filter(|(_, s)| !**s).map(|(c, _)| *c).collect();
        stock.cut_many(tool, &left);
        self.swept.iter_mut().for_each(|s| *s = true);
        self.buckets.clear();
    }
}

/// The XY track a ramp into `start` may run along: where the moves after it go (the pass that
/// follows, or a helix or ramp that goes on down), up to the first rapid or the first that
/// rises above `start`, at most `length` long, beginning at `start`. Those moves keep the tool
/// centre where it may be at their height, so above it, where the ramp runs, it may be too.
fn entry_track(after: &[Move], start: Vec3, length: f64) -> Vec<Vec2> {
    let mut track = vec![Vec2::new(start.x, start.y)];
    let mut left = length;
    for m in after {
        if m.kind == MoveKind::Rapid || m.to.z > start.z + 1e-9 || left <= 0.0 {
            break;
        }
        let (Some(&last), p) = (track.last(), Vec2::new(m.to.x, m.to.y)) else { break };
        let d = last.dist(p);
        if d <= 1e-12 {
            continue;
        }
        if d >= left {
            track.push(last + (p - last) * (left / d));
            break;
        }
        left -= d;
        track.push(p);
    }
    track
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_cut_is_bucketed_along_its_length_not_over_its_box() {
        // A 500 mm diagonal with a 1 mm tool, whose buckets are 2 mm: its box holds 250 × 250 / 2
        // of them (each way), its length touches a few hundred.
        let cuts = Unswept::new(0.5);
        let (a, b) = (Vec3::new(0.0, 0.0, 0.0), Vec3::new(353.0, 353.0, 0.0));
        let n = cuts.keys(a, b, 0.0).count();
        assert!((177..=600).contains(&n), "{n}");
        // Every bucket within reach of the segment is there, whichever way it runs.
        let mut s = 7u64;
        let mut rnd = |span: f64| {
            s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((s >> 11) as f64 / (1u64 << 53) as f64 - 0.5) * span
        };
        for round in 0..400 {
            let a = Vec3::new(rnd(60.0), rnd(60.0), 0.0);
            let b = match round % 4 {
                0 => Vec3::new(a.x, rnd(60.0), 0.0),
                1 => Vec3::new(rnd(60.0), a.y, 0.0),
                2 => a,
                _ => Vec3::new(rnd(60.0), rnd(60.0), 0.0),
            };
            for grow in [0.0, 1.0, 3.7] {
                let keys: std::collections::HashSet<(i64, i64)> = cuts.keys(a, b, grow).collect();
                for _ in 0..50 {
                    let p = a + (b - a) * (rnd(1.0) + 0.5);
                    let (turn, out) = (rnd(std::f64::consts::TAU), (rnd(1.0) + 0.5) * grow);
                    let q = Vec2::new(p.x + out * turn.cos(), p.y + out * turn.sin());
                    let key = ((q.x / cuts.size).floor() as i64, (q.y / cuts.size).floor() as i64);
                    assert!(keys.contains(&key), "{a:?} to {b:?}, {grow} around: no {key:?}");
                }
            }
        }
    }
}
