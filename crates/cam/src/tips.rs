//! Gentle tips: finishing the thin, sharp tips of a contour without breaking them.
//!
//! A contour that runs round a thin tip pushes on it from both sides in turn, and in a weak
//! material (wood across its fibre) the tip breaks off. With this setting the finishing pass of a
//! contour leaves each sharp tip to passes of its own: one along each flank, starting in the air
//! just past the tip and cutting towards the thicker part, right and left in turn at each depth,
//! in small depth steps at a low feed, never round the tip. Where the part is thick enough the
//! tip pass curves off the surface on a large radius, and the normal finish curves onto it a
//! little before, so neither ends in a mark.

use serde::{Deserialize, Serialize};
use solidcore_record::Vec2;
use solidcraft_geom::prelude::*;

use crate::polyline::{self, Poly, SegmentGrid};
use crate::tool::Tool;
use crate::{CamError, Result};

/// How a contour finishes its sharp tips. Lengths are mm, feeds mm/min.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct GentleTips {
    pub enabled: bool,
    /// The bluntest tip that is treated, one across the fibre (0: by the cutter's diameter). Nearer
    /// to the fibre only sharper ones are ([`Rule::limit`]).
    pub max_angle_deg: f64,
    /// A tip is treated from its point to where it is this thick: a tip that points along the
    /// fibre, and one that points across it (0: by the cutter's diameter). A direction in between
    /// gets a value in between.
    pub thickness_along: f64,
    pub thickness_across: f64,
    /// Depth of each step at the tips.
    pub stepdown: f64,
    /// Cutting feed at the tips (0: half the tool's cutting feed).
    pub feed: f64,
    /// The tool goes down this far off the tip.
    pub start_clearance: f64,
    /// The tip pass leaves the surface on an arc that is `exit_offset` off it after
    /// `exit_distance`; the normal finish arrives on the same arc (0: straight).
    pub exit_distance: f64,
    pub exit_offset: f64,
    /// Length both passes cut on the surface itself.
    pub overlap: f64,
    /// What each depth step adds to the distance from the wall. Above zero the first step cuts to
    /// size and each deeper one stays this much further off, clear of the wall above it. Below
    /// zero the first step stays off and each deeper one comes closer; the last cuts to size.
    pub wall_step: f64,
    /// Cut the left side before the right one at each depth.
    pub left_first: bool,
    /// The tip feed holds until the tip is this thick, then the tool's cutting feed takes over
    /// (0: the tip feed for the whole pass).
    pub slow_thickness: f64,
    /// Share of the cutting feed at which the roughing next to a tip runs (1: all of it).
    pub roughing_speed: f64,
}

impl Default for GentleTips {
    fn default() -> Self {
        GentleTips {
            enabled: false,
            max_angle_deg: 0.0,
            thickness_along: 0.0,
            thickness_across: 0.0,
            stepdown: 1.5,
            feed: 0.0,
            start_clearance: 2.0,
            exit_distance: 10.0,
            exit_offset: 0.3,
            overlap: 2.0,
            wall_step: 0.0,
            left_first: false,
            slow_thickness: 0.0,
            roughing_speed: 0.7,
        }
    }
}

impl GentleTips {
    pub fn is_off(&self) -> bool {
        !self.enabled
    }

    /// The settings checked: every number finite and in range.
    pub fn check(&self) -> Result<()> {
        let ok = |what: &str, x: f64, lo: f64, hi: f64| {
            if x.is_finite() && (lo..=hi).contains(&x) {
                Ok(())
            } else {
                Err(CamError::Param(format!("gentle_tips.{what} must be between {lo} and {hi}, got {x}")))
            }
        };
        ok("max_angle_deg", self.max_angle_deg, 0.0, 90.0)?;
        ok("thickness_along", self.thickness_along, 0.0, 1000.0)?;
        ok("thickness_across", self.thickness_across, 0.0, 1000.0)?;
        ok("stepdown", self.stepdown, 0.01, 1000.0)?;
        ok("feed", self.feed, 0.0, 1e6)?;
        ok("start_clearance", self.start_clearance, 0.0, 100.0)?;
        ok("exit_distance", self.exit_distance, 0.0, 1000.0)?;
        ok("exit_offset", self.exit_offset, 0.0, 10.0)?;
        ok("overlap", self.overlap, 0.0, 100.0)?;
        ok("wall_step", self.wall_step, -0.2, 0.2)?;
        ok("slow_thickness", self.slow_thickness, 0.0, 1000.0)?;
        ok("roughing_speed", self.roughing_speed, 0.05, 1.0)?;
        if self.exit_offset > self.exit_distance {
            return Err(CamError::Param("gentle_tips.exit_offset must not be more than exit_distance".into()));
        }
        Ok(())
    }

    /// The feed of the tip passes with `tool`.
    pub fn tip_feed(&self, tool: &Tool) -> f64 {
        if self.feed > 0.0 { self.feed } else { tool.feeds.cutting * 0.5 }
    }

    /// How far off the wall depth step `i` of `n` stays.
    pub fn wall_offset(&self, i: usize, n: usize) -> f64 {
        let steps = if self.wall_step < 0.0 { n.saturating_sub(i + 1) } else { i };
        self.wall_step.abs() * steps as f64
    }

    /// How far off the surface the arc is `x` after leaving it, for an arc `length` long.
    fn arc(&self, x: f64, length: f64) -> f64 {
        let h = self.exit_offset.min(length);
        if h <= 0.0 || length <= 0.0 {
            return 0.0;
        }
        let r = (length * length + h * h) / (2.0 * h);
        let x = x.clamp(0.0, length);
        r - (r * r - x * x).max(0.0).sqrt()
    }
}

/// The bluntest tips that are treated, by the cutter's diameter (mm): the angle with one side just
/// off the fibre, and the one with that side [`STEEP`] off it or more. Between the diameters, and
/// between the two sides, in proportion. Judged from a series of tests in softwood with an 8 mm
/// cutter, not measured; the values for the other two diameters are estimates.
const ANGLES: [(f64, f64, f64); 3] = [(4.0, 12.0, 40.0), (8.0, 15.0, 50.0), (18.0, 25.0, 60.0)];
/// The side nearest to the fibre is this far off it where the full angle holds (degrees).
const STEEP: f64 = 30.0;
/// Where the treatment ends, in cutter diameters: for a tip along the fibre, and across it. 2.5
/// and 5 mm with the 8 mm cutter of the tests.
const THICK: (f64, f64) = (0.3125, 0.625);

/// Which tips are treated and how far, for one cutter and one direction of the fibre.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rule {
    /// The direction of the fibre. Not known: every tip counts as across it.
    pub fibre: Option<Vec2>,
    /// The bluntest tip that is treated, with a side just off the fibre and far off it (degrees).
    pub angle_along: f64,
    pub angle_across: f64,
    /// Thickness at which the treatment ends, for a tip along the fibre and across it (mm).
    pub thickness_along: f64,
    pub thickness_across: f64,
}

impl Rule {
    /// The rule of `set` for a cutter `diameter` wide at its widest.
    pub fn new(set: &GentleTips, diameter: f64, fibre: Option<Vec2>) -> Rule {
        let or = |own: f64, by_cutter: f64| if own > 0.0 { own } else { by_cutter };
        let [first, _, last] = ANGLES;
        let d = diameter.clamp(first.0, last.0);
        let (a, b) = if d <= ANGLES[1].0 { (first, ANGLES[1]) } else { (ANGLES[1], last) };
        let t = (d - a.0) / (b.0 - a.0);
        let angle_across = or(set.max_angle_deg, a.2 + (b.2 - a.2) * t);
        Rule {
            fibre: fibre.and_then(|f| f.normalized()),
            angle_along: (a.1 + (b.1 - a.1) * t).min(angle_across),
            angle_across,
            thickness_along: or(set.thickness_along, THICK.0 * diameter),
            thickness_across: or(set.thickness_across, THICK.1 * diameter),
        }
    }

    /// The bluntest tip pointing along `axis` that is treated, for one of `angle` (degrees). None
    /// is when the fibre runs between its sides, or along one: it holds such a tip together.
    pub fn limit(&self, axis: Vec2, angle: f64) -> f64 {
        let (Some(f), Some(a)) = (self.fibre, axis.normalized()) else { return self.angle_across };
        let off = (a.x * f.y - a.y * f.x).abs().atan2(a.dot(f).abs()).to_degrees();
        let side = off - angle * 0.5;
        if side <= 1e-6 {
            return 0.0;
        }
        self.angle_along + (self.angle_across - self.angle_along) * (side / STEEP).min(1.0)
    }

    /// How thick a tip pointing along `axis` must be before the normal finish takes over.
    pub fn thickness(&self, axis: Vec2) -> f64 {
        let across = match (axis.normalized(), self.fibre) {
            (Some(a), Some(f)) => (a.x * f.y - a.y * f.x).abs().min(1.0),
            _ => 1.0,
        };
        self.thickness_along + (self.thickness_across - self.thickness_along) * across
    }
}

/// A tip may be rounded or cut off over this length and still count as one (mm).
const BLUNT: f64 = 3.0;
/// With more than this standing past its sides' passes, the end of a tip is cut too (mm).
const FRONT: f64 = 0.6;
/// The angle of a tip is measured between its sides from this far back (mm along the outline),
/// clear of a blunt or ragged point, to the first of these that fits.
const BACK: f64 = 2.0;
const BACK_TO: [f64; 2] = [6.0, 4.0];
/// Sides that close less than this are the end of a bar, not a tip (radians).
const PARALLEL: f64 = 0.5 * std::f64::consts::PI / 180.0;
/// A corner is one only if the outline also turns between a point this far before and after it:
/// an outline read off a grid has steps that are not corners (mm).
const STEP: f64 = 1.0;
/// A flank's direction at the tip is taken over this length (mm).
const HEADING: f64 = 3.0;
/// The tool centre's ring may be this far from where the tip's own outline puts it (mm).
const NEAR: f64 = 0.5;
/// A corner that turns more than this ends a flank (radians).
const CORNER: f64 = 15.0 * std::f64::consts::PI / 180.0;
/// A gentler outside corner ends a flank too where the tip is at its widest (radians).
const WIDEST: f64 = 3.0 * std::f64::consts::PI / 180.0;
/// The next saw tooth of a flank is looked for this far along it (mm).
const TOOTH: f64 = 20.0;
/// Its peak may be this much nearer to the tip's axis than the last one (of that distance), and
/// lie this far outside the tip's angle, or this one if that is wider (radians).
const TOOTH_IN: f64 = 0.1;
const TOOTH_ANGLE: f64 = 30.0 * std::f64::consts::PI / 180.0;
const TOOTH_OUT: f64 = 5.0 * std::f64::consts::PI / 180.0;
/// A pass that ends at an outside corner runs on this far (mm).
const RUN_OFF: f64 = 3.0;
/// Number of straight moves in an exit arc.
const ARC_MOVES: usize = 12;

/// The passes of one tip (tool centre, XY), each from the tip to the thicker part. Right and
/// left are as seen from the thicker part towards the tip.
#[derive(Clone, Debug, PartialEq)]
pub struct Tip {
    pub right: Vec<Vec2>,
    pub left: Vec<Vec2>,
    /// A place in the part, 1 mm in from its point.
    pub inside: Vec2,
    /// The tip's angle, and how thick the part is where the treatment ends (mm).
    pub angle_deg: f64,
    pub thickness: f64,
    /// Length of each pass, from its start, that keeps the tip feed (infinite: all of it).
    pub slow: f64,
}

/// A contour's finishing pass with its tips taken out.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Plan {
    pub tips: Vec<Tip>,
    /// Sharp tips the normal finish goes round, by the [`Rule`]. Their passes are only the stretch
    /// of it on either side, where the roughing before it must be gentle.
    pub usual: Vec<Tip>,
    /// What is left of the pass: open pieces, with the material on their left.
    pub pieces: Vec<Vec<Vec2>>,
    /// Tips left to the normal finish because their own passes would cut into the part, and
    /// tip passes that end without an arc for the same reason.
    pub no_room: usize,
    pub no_arc: usize,
}

/// Whether `ok` holds all along a polyline, checked every quarter of a millimetre.
pub(crate) fn all_along(pts: &[Vec2], ok: impl Fn(Vec2) -> bool) -> bool {
    pts.windows(2).all(|w| {
        let n = ((w[0].dist(w[1]) / 0.25).ceil() as usize).clamp(1, 10_000);
        (0..=n).all(|k| ok(w[0] + (w[1] - w[0]) * (k as f64 / n as f64)))
    })
}

/// The stretch of `rings` (loops with the material on their left) that goes round `tip` from the
/// end of its right pass to the end of its left one, on the ring nearest to it.
pub(crate) fn around(rings: &[Poly], tip: &Tip) -> Option<Vec<Vec2>> {
    let (r, l) = (*tip.right.last()?, *tip.left.last()?);
    let point = *tip.right.first()?;
    let track = rings.iter().filter_map(|p| Track::new(p)).map(|t| (t.project(r).1 + t.project(l).1, t)).min_by(|a, b| a.0.total_cmp(&b.0))?.1;
    let (from, to) = (track.project(r).0, track.project(l).0);
    let len = (to - from).rem_euclid(track.total());
    // Past the tip on the way, not the long way round the part.
    let tip_at = (track.project(point).0 - from).rem_euclid(track.total());
    (len > 1e-6 && tip_at < len).then(|| track.walk(from, len, 1.0))
}

/// A closed polyline measured by its length.
struct Track {
    pts: Vec<Vec2>,
    /// Length from the first point to each point; one more entry than points, the last the total.
    at: Vec<f64>,
}

impl Track {
    fn new(pts: &[Vec2]) -> Option<Track> {
        let pts = polyline::clean(pts, 1e-9);
        if pts.len() < 3 {
            return None;
        }
        let mut at = Vec::with_capacity(pts.len() + 1);
        let mut s = 0.0;
        at.push(0.0);
        for i in 0..pts.len() {
            s += pts[i].dist(pts[(i + 1) % pts.len()]);
            at.push(s);
        }
        Some(Track { pts, at })
    }

    fn total(&self) -> f64 {
        self.at.last().copied().unwrap_or(0.0)
    }

    /// The edge that length `s` (wrapped) falls on, and how far along it.
    fn edge(&self, s: f64) -> (usize, f64) {
        let s = s.rem_euclid(self.total().max(1e-12));
        let i = self.at.partition_point(|a| *a <= s).saturating_sub(1).min(self.pts.len() - 1);
        (i, s - self.at[i])
    }

    fn dir(&self, i: usize) -> Vec2 {
        let n = self.pts.len();
        (self.pts[(i + 1) % n] - self.pts[i % n]).normalized().unwrap_or(Vec2::new(1.0, 0.0))
    }

    fn point(&self, s: f64) -> Vec2 {
        let (i, d) = self.edge(s);
        self.pts[i] + self.dir(i) * d
    }

    /// The point at `s` moved `off` to the right of the travel, away from the material.
    fn off(&self, s: f64, off: f64) -> Vec2 {
        let (i, d) = self.edge(s);
        let t = self.dir(i);
        self.pts[i] + t * d + Vec2::new(t.y, -t.x) * off
    }

    /// The length at the point nearest to `q`, and its distance.
    fn project(&self, q: Vec2) -> (f64, f64) {
        let n = self.pts.len();
        let mut best = (0.0, f64::INFINITY);
        for i in 0..n {
            let (d, t) = polyline::point_segment(q, self.pts[i], self.pts[(i + 1) % n]);
            if d < best.1 {
                best = (self.at[i] + t.clamp(0.0, 1.0) * (self.at[i + 1] - self.at[i]), d);
            }
        }
        best
    }

    /// The points from `s` over `len` (backwards when `sign` is negative), corners included.
    fn walk(&self, s: f64, len: f64, sign: f64) -> Vec<Vec2> {
        let total = self.total();
        let mut out = vec![self.point(s)];
        let mut inner: Vec<(f64, Vec2)> = (0..self.pts.len())
            .map(|i| (((self.at[i] - s) * sign).rem_euclid(total), self.pts[i]))
            .filter(|(x, _)| *x > 1e-7 && *x < len - 1e-7)
            .collect();
        inner.sort_by(|a, b| a.0.total_cmp(&b.0));
        out.extend(inner.into_iter().map(|(_, p)| p));
        out.push(self.point(s + sign * len));
        out
    }

    /// How the path turns at point `i` (positive to the left).
    fn turn(&self, i: usize) -> f64 {
        let n = self.pts.len();
        let (a, b) = (self.dir((i + n - 1) % n), self.dir(i));
        (a.x * b.y - a.y * b.x).atan2(a.x * b.x + a.y * b.y)
    }

    /// How the path turns at point `i` between `reach` before and after it.
    fn turn_over(&self, i: usize, reach: f64) -> f64 {
        let (p, s) = (self.pts[i], self.at[i]);
        let (a, b) = (p - self.point(s - reach), self.point(s + reach) - p);
        (a.x * b.y - a.y * b.x).atan2(a.x * b.x + a.y * b.y)
    }

    /// The turn at point `i` if it is a corner, not a bend or a step of a ragged outline.
    fn corner(&self, i: usize) -> Option<f64> {
        let turn = self.turn(i);
        (turn.abs() > CORNER && self.turn_over(i, STEP.min(self.total() * 0.1)) * turn.signum() > CORNER).then_some(turn)
    }

    /// Length from `s` in direction `sign` to the first inside corner, at most `len`.
    fn to_inside_corner(&self, s: f64, len: f64, sign: f64) -> Option<f64> {
        let total = self.total();
        (0..self.pts.len())
            .filter(|i| self.corner(*i).is_some_and(|t| t < 0.0))
            .map(|i| ((self.at[i] - s) * sign).rem_euclid(total))
            .filter(|x| *x > 1e-6 && *x <= len + 1e-6)
            .min_by(f64::total_cmp)
    }
}

/// What a flank runs into.
#[derive(Clone, Copy, Debug, PartialEq)]
enum End {
    /// An outside or an inside corner, at this point of the loop.
    Outside(usize),
    Inside(usize),
    /// Another tip.
    Tip,
}

/// Where a tip points: its point, the direction from there into the part, and the widest a side
/// may lean from that direction (radians).
#[derive(Clone, Copy)]
struct Axis {
    point: Vec2,
    into: Vec2,
    lean: f64,
}

impl Axis {
    /// The axis of the tip between the points `i` and `j`, and those two brought back to the end
    /// of the tip where they are on a tooth beside it.
    fn new(lp: &Track, i: usize, j: usize, angle: f64) -> (Axis, usize, usize) {
        let total = lp.total();
        let after = |k: usize| (lp.at[k] - lp.at[i]).rem_euclid(total);
        // The point halfway between two, and one that far back between the sides.
        let between = |a: usize, b: usize| {
            let point = (lp.pts[a] + lp.pts[b]) * 0.5;
            let back = (lp.point(lp.at[a] - BACK_TO[0]) + lp.point(lp.at[b] + BACK_TO[0])) * 0.5;
            (point, (back - point).normalized().unwrap_or(Vec2::new(1.0, 0.0)))
        };
        let (_, into) = between(i, j);
        let on: Vec<usize> = (0..lp.pts.len()).filter(|k| after(*k) <= after(j) + 1e-9).collect();
        let most = on.iter().map(|k| -lp.pts[*k].dot(into)).fold(f64::NEG_INFINITY, f64::max);
        let end = || on.iter().copied().filter(|k| -lp.pts[*k].dot(into) >= most - FRONT * 0.5);
        let first = end().min_by(|a, b| after(*a).total_cmp(&after(*b))).unwrap_or(i);
        let last = end().max_by(|a, b| after(*a).total_cmp(&after(*b))).unwrap_or(j);
        let (point, into) = between(first, last);
        let axis = Axis { point, into, lean: angle.max(TOOTH_ANGLE) * 0.5 + TOOTH_OUT };
        // On a side, not on the tip's end: no farther beside the end than a side leans.
        let beside = |k: usize, end: usize| {
            let v = lp.pts[k] - lp.pts[end];
            k != end && (v.x * into.y - v.y * into.x).abs().atan2(v.dot(into)) <= axis.lean
        };
        (axis, if beside(i, first) { first } else { i }, if beside(j, last) { last } else { j })
    }

    /// How far `p` is into the part along the axis, and beside it on the flank of `sign`.
    fn place(&self, p: Vec2, sign: f64) -> (f64, f64) {
        let v = p - self.point;
        (v.dot(self.into), (self.into.y * v.x - self.into.x * v.y) * sign)
    }
}

/// One flank of a tip, on the loop: from the tip outwards.
#[derive(Clone)]
struct Flank {
    /// Points from the tip, with the length to each.
    pts: Vec<(f64, Vec2)>,
    /// -1 when the loop runs towards the tip on this flank (the right one), +1 when away.
    sign: f64,
    end: End,
    /// Length to the last saw tooth the flank runs over (0: it has none).
    teeth: f64,
}

impl Flank {
    fn new(lp: &Track, from: usize, sign: f64, in_tip: &[bool], axis: &Axis) -> Flank {
        let n = lp.pts.len();
        let step = |i: usize| if sign > 0.0 { (i + 1) % n } else { (i + n - 1) % n };
        let mut pts = vec![(0.0, lp.pts[from])];
        let mut i = from;
        let mut s = 0.0;
        let mut teeth = 0.0;
        // The last peak passed, as [`Axis::place`] has it.
        let mut peak = (0.0, 0.0);
        for _ in 0..n {
            let j = step(i);
            s += lp.pts[i].dist(lp.pts[j]);
            pts.push((s, lp.pts[j]));
            i = j;
            if in_tip[i] {
                return Flank { pts, sign, end: End::Tip, teeth };
            }
            if s < teeth - 1e-9 {
                continue;
            }
            if let Some(turn) = lp.corner(i) {
                if turn > 0.0 {
                    peak = axis.place(lp.pts[i], sign);
                }
                match Flank::next_tooth(lp, i, sign, in_tip, axis, peak) {
                    Some(len) => teeth = s + len,
                    None => return Flank { pts, sign, end: if turn > 0.0 { End::Outside(i) } else { End::Inside(i) }, teeth },
                }
            }
        }
        Flank { pts, sign, end: End::Tip, teeth }
    }

    /// Length from the corner `from` to the peak of the next saw tooth, when the side goes on in
    /// teeth there: an outside corner past an inside one, no nearer to the tip and the axis than
    /// the last `peak`, and not out where only a wider part can be. The base of a tip, a barb
    /// and the end of a bar have none.
    fn next_tooth(lp: &Track, from: usize, sign: f64, in_tip: &[bool], axis: &Axis, peak: (f64, f64)) -> Option<f64> {
        let n = lp.pts.len();
        let mut i = from;
        let mut s = 0.0;
        let mut inside = lp.corner(from).is_some_and(|t| t < 0.0);
        for _ in 0..n {
            let j = if sign > 0.0 { (i + 1) % n } else { (i + n - 1) % n };
            s += lp.pts[i].dist(lp.pts[j]);
            i = j;
            if s > TOOTH || in_tip[i] {
                return None;
            }
            match lp.corner(i) {
                Some(t) if t < 0.0 => inside = true,
                Some(_) => {
                    let (x, y) = axis.place(lp.pts[i], sign);
                    return (inside && x > peak.0 && y >= peak.1 * (1.0 - TOOTH_IN) && y > 0.0 && y.atan2(x) <= axis.lean).then_some(s);
                }
                None => {}
            }
        }
        None
    }

    /// How far beside the axis the flank is at least, from `x` along the axis on to its last tooth
    /// or, past that, at `x`.
    fn beside_axis(&self, axis: &Axis, x: f64) -> f64 {
        let past = |s: f64| axis.place(self.at(s).0, self.sign);
        let last = self.pts.iter().filter(|p| p.0 <= self.teeth + 1e-9).map(|p| past(p.0)).filter(|p| p.0 >= x).map(|p| p.1);
        last.chain([past(self.length_to(axis, x)).1]).fold(f64::INFINITY, f64::min)
    }

    /// The length at which the flank last passes `x` along the axis (its end: never).
    fn length_to(&self, axis: &Axis, x: f64) -> f64 {
        let at = |p: Vec2| axis.place(p, self.sign).0;
        self.pts
            .windows(2)
            .rev()
            .find_map(|w| {
                let (a, b) = (at(w[0].1), at(w[1].1));
                (a <= x && x < b).then(|| w[0].0 + (w[1].0 - w[0].0) * (x - a) / (b - a))
            })
            .unwrap_or(if x <= 0.0 { 0.0 } else { self.len() })
    }

    fn len(&self) -> f64 {
        self.pts.last().map_or(0.0, |p| p.0)
    }

    /// Ends the flank at its first outside corner past which `thick` (by the length from the tip)
    /// goes down: the part's widest place, with another tip or narrower part beyond.
    fn end_at_widest(&mut self, lp: &Track, thick: &dyn Fn(f64) -> f64) {
        for k in 1..self.pts.len().saturating_sub(1) {
            let (s, p) = self.pts[k];
            if s <= self.teeth + 1e-9 {
                continue;
            }
            let Some(i) = lp.pts.iter().position(|q| *q == p) else { continue };
            let narrower = |x: f64| thick(x.max(0.0)) < thick(s) - 1e-6;
            if lp.turn(i) > WIDEST && lp.turn_over(i, HEADING) > WIDEST && narrower(s + 0.5) && narrower(s + HEADING) && narrower(s - HEADING) {
                self.pts.truncate(k + 1);
                self.end = End::Outside(i);
                return;
            }
        }
    }

    /// The point `s` from the tip (at most the flank's end) and the direction away from the tip.
    fn at(&self, s: f64) -> (Vec2, Vec2) {
        let k = self.pts.partition_point(|p| p.0 < s).clamp(1, self.pts.len() - 1);
        let ((s0, a), (_, b)) = (self.pts[k - 1], self.pts[k]);
        let d = (b - a).normalized().unwrap_or(Vec2::new(1.0, 0.0));
        (a + d * (s.min(self.len()) - s0).max(0.0), d)
    }

    /// The direction away from the tip over the flank's first few mm.
    fn heading(&self) -> Vec2 {
        let (p, d) = self.at(0.0);
        (self.at(HEADING).0 - p).normalized().unwrap_or(d)
    }

    /// The tool centre beside the flank at `s`, `d` off it.
    fn beside(&self, s: f64, d: f64) -> Vec2 {
        let (p, away) = self.at(s);
        let away = if s <= 0.0 { self.heading() } else { away };
        let t = away * self.sign;
        p + Vec2::new(t.y, -t.x) * d
    }
}

/// The tip-side end of a flank's work on the tool-centre ring.
struct Work {
    /// Where on the ring the flank starts at the tip, and which way it runs.
    s0: f64,
    sign: f64,
    /// Length to where the tip pass leaves the surface, and to the flank's end.
    cut: f64,
    len: f64,
    /// Length of the exit arc (0: none), and of the straight run past the end.
    arc: f64,
    run_off: f64,
    end: End,
}

/// The angle between the sides of a tip at length `s`, measured between `BACK` and `to` along the
/// outline on either side of it, when it is one: sides that close towards a point, or towards an
/// end at most `BLUNT` wide. With it, the direction the tip points in.
fn angle_at(lp: &Track, s: f64, to: f64, max_angle: f64) -> Option<(f64, Vec2)> {
    let (r1, r0) = (lp.point(s - to), lp.point(s - BACK));
    let (l0, l1) = (lp.point(s + BACK), lp.point(s + to));
    // Along the right side to the tip, and along the left side to it.
    let (u, w) = (r0 - r1, l0 - l1);
    let cross = |a: Vec2, b: Vec2| a.x * b.y - a.y * b.x;
    let angle = -cross(u, w).atan2(u.dot(w));
    // The left side lies to the left of the right one (not so at the end of a slot), and the
    // part gets thicker away from the tip.
    let across = l0 - r0;
    let mid = (BACK + to) * 0.5;
    (angle > PARALLEL
        && angle <= max_angle + 1e-6
        && cross(u, across) > 0.0
        && across.len() <= BLUNT * 1.1
        && l1.dist(r1) > lp.point(s + mid).dist(lp.point(s - mid)) + 0.01)
        .then(|| (angle, u.normalized().unwrap_or(u) + w.normalized().unwrap_or(w)))
}

/// The sharp tips of a loop with the material on its left: the first and last point of each, its
/// angle (radians) and the direction it points in.
fn find(lp: &Track, max_angle: f64) -> Vec<(usize, usize, f64, Vec2)> {
    let n = lp.pts.len();
    let total = lp.total();
    let count = ((total / 0.25).ceil() as usize).clamp(8, 40_000);
    let step = total / count as f64;
    let angle = |s: f64| BACK_TO.iter().filter(|to| total > **to * 2.0 + 1.0).find_map(|to| angle_at(lp, s, *to, max_angle));
    let is: Vec<bool> = (0..count).map(|k| angle(k as f64 * step).is_some()).collect();
    // Runs of samples on a tip; its point is the middle of the run.
    let Some(start) = is.iter().position(|x| !x) else { return Vec::new() };
    let mut out: Vec<(usize, usize, f64, Vec2)> = Vec::new();
    let mut k = 0;
    while k < count {
        let mut len = 0;
        while k + len < count && is[(start + k + len) % count] {
            len += 1;
        }
        if len == 0 {
            k += 1;
            continue;
        }
        let s = (start + k) as f64 * step + (len - 1) as f64 * step * 0.5;
        k += len;
        // The middle of a run may miss by a sample where the run is patchy.
        let Some((angle, points)) = angle(s).or_else(|| angle(s + step * 0.5)) else { continue };
        // Where the outline leaves the direction of the sides.
        let (u, w) = (lp.point(s - BACK) - lp.point(s - BACK_TO[1]), lp.point(s + BACK_TO[1]) - lp.point(s + BACK));
        let bends = |a: Vec2, b: Vec2| (a.x * b.y - a.y * b.x).atan2(a.dot(b)).abs() > CORNER;
        // Points within reach of the tip, in order along the loop.
        let mut near: Vec<(f64, usize)> = (0..n).map(|i| ((lp.at[i] - (s - BACK)).rem_euclid(total), i)).filter(|(x, _)| *x <= BACK * 2.0).collect();
        near.sort_by(|a, b| a.0.total_cmp(&b.0));
        let first = near.iter().position(|(_, i)| bends(u, lp.dir(*i)));
        let last = near.iter().rposition(|(_, i)| bends(w, lp.dir((i + n - 1) % n)));
        let ends = match (first, last) {
            (Some(a), Some(b)) if a <= b => Some((near[a].1, near[b].1)),
            _ => near.iter().min_by(|a, b| (a.0 - BACK).abs().total_cmp(&(b.0 - BACK).abs())).map(|x| (x.1, x.1)),
        };
        let Some((i, j)) = ends else { continue };
        // A run that a tooth beside the point breaks in two is still one tip.
        let gap = |a: usize, b: usize| (lp.at[b] - lp.at[a]).rem_euclid(total);
        match out.iter_mut().find(|o| gap(o.1, i).min(gap(j, o.0)).min(gap(o.0, i)).min(gap(i, o.0)) <= BLUNT) {
            Some(o) => {
                if gap(i, o.0) <= BLUNT {
                    o.0 = i;
                }
                if gap(o.1, j) <= BLUNT {
                    o.1 = j;
                }
                if angle > o.2 {
                    (o.2, o.3) = (angle, points);
                }
            }
            None => out.push((i, j, angle, points)),
        }
    }
    out
}

/// Takes the sharp tips out of a finishing pass. `loops` are the part's outlines and `ring` one
/// loop of the tool centre `d` off them, all with the material on their left; `rule` says which
/// tips are treated, and how far. `room`, when known, is where the tool centre may be: the
/// passes stay inside it, and start closer to the tip where they must. `None` when the ring has
/// no sharp tip.
pub fn plan(loops: &[Poly], ring: &[Vec2], d: f64, set: &GentleTips, rule: &Rule, tol: f64, room: Option<&[Poly]>) -> Result<Option<Plan>> {
    set.check()?;
    let Some(track) = Track::new(ring) else { return Ok(None) };
    let grid = SegmentGrid::new(loops);
    let edge = room.map(SegmentGrid::new);
    let clear = |pts: &[Vec2]| -> bool {
        all_along(pts, |p| match (room, &edge) {
            (Some(r), Some(e)) => polyline::set_contains(r, p) || e.distance(p) <= 0.02f64.max(tol * 2.0),
            _ => grid.distance(p) >= d - 0.01f64.max(tol * 2.0),
        })
    };
    let scales: &[f64] = if room.is_some() { &[1.0, 0.6, 0.3] } else { &[1.0] };
    let mut out = Plan::default();
    // Each treated tip with its right and left flank's work, along the ring.
    let mut works: Vec<(Work, Work, Tip)> = Vec::new();
    for lp in loops {
        let Some(lp) = Track::new(lp) else { continue };
        let found: Vec<_> = find(&lp, rule.angle_across.to_radians())
            .into_iter()
            .map(|(i, j, angle, points)| (Axis::new(&lp, i, j, angle), angle.to_degrees(), points))
            .collect();
        let n = lp.pts.len();
        let mut in_tip = vec![false; n];
        for ((_, i, j), ..) in &found {
            let mut k = *i;
            loop {
                in_tip[k] = true;
                if k == *j {
                    break;
                }
                k = (k + 1) % n;
            }
        }
        for ((middle, i, j), angle, points) in found {
            let whole = [Flank::new(&lp, i, -1.0, &in_tip, &middle), Flank::new(&lp, j, 1.0, &in_tip, &middle)];
            let mut flanks = whole.clone();
            for f in &mut flanks {
                f.end_at_widest(&lp, &|s| whole[0].at(s).0.dist(whole[1].at(s).0));
            }
            // On this ring at all?
            let starts = [track.project(flanks[0].beside(0.0, d)), track.project(flanks[1].beside(0.0, d))];
            if starts[0].1 > NEAR && starts[1].1 > NEAR {
                continue;
            }
            let usual = angle > rule.limit(points, angle) + 1e-6;
            if starts[0].1 > NEAR || starts[1].1 > NEAR {
                out.no_room += usize::from(!usual);
                continue;
            }
            // From the tip to where the part is thick enough.
            let axis = (flanks[0].heading() + flanks[1].heading()) * -1.0;
            let want = rule.thickness(axis);
            // By the length along the flanks; with saw teeth, whose sides need not match, by the
            // length along the axis, as thick as it is at least from there on.
            let toothed = flanks.iter().any(|f| f.teeth > 0.0);
            let thick = |s: f64| match toothed {
                false => flanks[0].at(s).0.dist(flanks[1].at(s).0),
                true => flanks.iter().map(|f| f.beside_axis(&middle, s)).sum(),
            };
            let longest = flanks[0].len().max(flanks[1].len());
            let step = 0.1f64.max(longest / 100_000.0);
            let mut reach = 0.0;
            while reach < longest && thick(reach) < want {
                reach += step;
            }
            let inside = middle.point + middle.into;
            if usual {
                // From the middle of the way round its point.
                let half = (starts[1].0 - starts[0].0).rem_euclid(track.total()) * 0.5;
                let [right, left] = [0, 1].map(|k| {
                    let (f, s0) = (&flanks[k], starts[k].0);
                    track.walk(s0 - f.sign * half, half + reach.min(f.len()).max(step), f.sign)
                });
                out.usual.push(Tip { right, left, inside, angle_deg: angle, thickness: thick(reach.min(longest)), slow: f64::INFINITY });
                continue;
            }
            let work = |k: usize| -> Work {
                let (f, s0) = (&flanks[k], starts[k].0);
                let along = |s: f64| {
                    // Between teeth the tool does not reach the surface: the ring's nearest point.
                    let (x, off) = if s > 0.0 && s <= f.teeth + 1e-9 { (track.project(f.at(s).0).0, 0.0) } else { track.project(f.beside(s, d)) };
                    let x = ((x - s0) * f.sign).rem_euclid(track.total());
                    if off <= NEAR && x < track.total() * 0.5 + f.len() { x } else { s }
                };
                let mut len = along(f.len());
                let mut end = f.end;
                // (Between the teeth there are some too.)
                let past = if f.teeth > 0.0 { along(f.teeth) } else { 0.0 };
                if let Some(x) = track.to_inside_corner(s0 + f.sign * past, len - past, f.sign) {
                    len = past + x;
                    if let End::Outside(i) = end {
                        end = End::Inside(i);
                    }
                }
                let reach = if toothed { f.length_to(&middle, reach) } else { reach };
                let mut cut = if reach < f.len() { along(reach).min(len) } else { len };
                let mut arc = set.exit_distance;
                let mut run_off = 0.0;
                if end == End::Tip {
                    // The flank ends in another tip, which has its own pass from its own side:
                    // each keeps to its half.
                    cut = cut.min(len * 0.5 + set.overlap * 0.5);
                    arc = arc.min((len - cut) * 0.5);
                } else if len - cut < arc + set.overlap {
                    // No room to leave the surface: the tip pass takes the whole flank.
                    cut = len;
                    arc = 0.0;
                    run_off = if matches!(end, End::Outside(_)) { RUN_OFF } else { 0.0 };
                }
                if set.exit_offset <= 0.0 {
                    arc = 0.0;
                }
                Work { s0, sign: f.sign, cut, len, arc, run_off, end }
            };
            let mut pair = [work(0), work(1)];
            let past_at = |scale: f64| ((d + set.start_clearance * scale).powi(2) - d * d).max(0.0).sqrt();
            // Passes along the sides alone leave the end of a rounded or cut-off tip standing. Each
            // of its passes starts at the middle of that end then.
            let ends = {
                let sides = [0, 1].map(|k| {
                    let p = track.point(starts[k].0);
                    (p - flanks[k].heading() * past_at(1.0), p)
                });
                lp.walk(lp.at[i], (lp.at[j] - lp.at[i]).rem_euclid(lp.total()), 1.0)
                    .into_iter()
                    .map(|q| sides.iter().map(|(a, b)| polyline::point_segment(q, *a, *b).0).fold(f64::INFINITY, f64::min))
                    .fold(0.0, f64::max)
            };
            let front = if ends > d + FRONT { (starts[1].0 - starts[0].0).rem_euclid(track.total()) * 0.5 } else { 0.0 };
            let past = if front > 0.0 { front + set.start_clearance } else { past_at(1.0) };
            let mut paths: Vec<Vec<Vec2>> = Vec::new();
            for (k, w) in pair.iter_mut().enumerate() {
                let first = w.s0 - w.sign * front;
                let from = track.point(first);
                let start_at = |scale: f64| match front > 0.0 {
                    true => from - middle.into * (set.start_clearance * scale),
                    false => from - flanks[k].heading() * past_at(scale),
                };
                let mut base = vec![from];
                base.extend(track.walk(first, front + w.cut, w.sign));
                let Some(start) = scales.iter().map(|x| start_at(*x)).find(|p| clear(&[*p, from])) else { break };
                base[0] = start;
                if !clear(&base) {
                    break;
                }
                let mut tail = vec![track.point(w.s0 + w.sign * w.cut)];
                if w.arc > 0.0 {
                    tail.extend((1..=ARC_MOVES).map(|i| {
                        let x = w.arc * i as f64 / ARC_MOVES as f64;
                        track.off(w.s0 + w.sign * (w.cut + x), set.arc(x, w.arc))
                    }));
                    if !clear(&tail) {
                        out.no_arc += 1;
                        w.arc = 0.0;
                        tail.truncate(1);
                    }
                } else if w.run_off > 0.0 {
                    let dir = flanks[k].at(flanks[k].len()).1;
                    tail.push(tail[0] + dir * w.run_off);
                    if !clear(&tail) {
                        w.run_off = 0.0;
                        tail.truncate(1);
                    }
                }
                base.extend(tail.into_iter().skip(1));
                paths.push(base);
            }
            let (Some(left), Some(right)) = (paths.pop(), paths.pop()) else {
                out.no_room += 1;
                continue;
            };
            let [r, l] = pair;
            let slow = if set.slow_thickness > 0.0 {
                let mut s = 0.0;
                while s < longest && thick(s) < set.slow_thickness {
                    s += step;
                }
                past + s
            } else {
                f64::INFINITY
            };
            let tip = Tip { right, left, inside, angle_deg: angle, thickness: thick(reach.min(longest)), slow };
            works.push((r, l, tip));
        }
    }
    if works.is_empty() {
        return Ok(if out.no_room > 0 || !out.usual.is_empty() { Some(Plan { pieces: Vec::new(), ..out }) } else { None });
    }
    works.sort_by(|a, b| a.1.s0.total_cmp(&b.1.s0));
    // Between a tip's left flank and the next tip's right one, the normal finish.
    let total = track.total();
    for k in 0..works.len() {
        let (from, to) = (&works[k].1, &works[(k + 1) % works.len()].0);
        // The ring from flank to flank, tip point to tip point.
        let span = (to.s0 - from.s0).rem_euclid(total);
        let span = if span < 1e-9 { total } else { span };
        // Where a piece is on the surface, from its tip, and the arc before that.
        let entry = |w: &Work| -> (f64, f64) {
            let on = (w.cut - set.overlap).max(0.0);
            let arc = if set.exit_offset > 0.0 { set.exit_distance.min(on - 1.0) } else { 0.0 };
            (on, if arc >= 1.0 { arc } else { 0.0 })
        };
        let ((a, arc_a), (b, arc_b)) = (entry(from), entry(to));
        let len = span - a - b;
        // Nothing between the two flanks but the corner they share, which their own passes cut.
        let whole = |w: &Work| w.cut >= w.len - 1e-9;
        let shared = whole(from)
            && whole(to)
            && match (from.end, to.end) {
                (End::Inside(i), End::Inside(j)) => i == j,
                (End::Outside(i), End::Outside(j)) => i == j && from.run_off > 0.0 && to.run_off > 0.0 && span - from.len - to.len < d,
                _ => false,
            };
        // A side from tip to tip whose two passes meet needs nothing between them.
        let met = from.end == End::Tip && to.end == End::Tip && from.cut + to.cut >= span - 1e-6;
        if shared || met || len < 0.5 {
            continue;
        }
        let mut piece: Vec<Vec2> = Vec::new();
        if arc_a > 0.0 {
            piece.extend((0..ARC_MOVES).map(|i| {
                let x = arc_a * (1.0 - i as f64 / ARC_MOVES as f64);
                track.off(from.s0 + a - x, set.arc(x, arc_a))
            }));
        }
        piece.extend(track.walk(from.s0 + a, len, 1.0));
        if arc_b > 0.0 {
            piece.extend((1..=ARC_MOVES).map(|i| {
                let x = arc_b * i as f64 / ARC_MOVES as f64;
                track.off(from.s0 + a + len + x, set.arc(x, arc_b))
            }));
        }
        out.pieces.push(piece);
    }
    out.tips = works.into_iter().map(|w| w.2).collect();
    Ok(Some(out))
}
