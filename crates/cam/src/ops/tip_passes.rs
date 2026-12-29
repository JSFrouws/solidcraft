//! The gentle tips ([`crate::tips`]) of the operations that clear an area level by level: 2D
//! pocket and adaptive, 3D roughing and adaptive, and the waterlines. Each level is cut as usual
//! but for its last ring along a part with a sharp tip, which is cut here: once round the tip a
//! little way off, then the tip's sides on their own in small steps, then the rest of the ring.

use solidcore_record::{Vec2, Vec3};
use solidcraft_geom::prelude::*;

use super::{Direction, levels};
use crate::linking::{Linker, Pass, Ramp};
use crate::notice::{Issue, Notice, r3};
use crate::polyline::{self, Poly, SegmentGrid};
use crate::tips::{self, GentleTips, Rule};
use crate::toolpath::{Move, MoveKind, Toolpath};
use crate::{Result, offset};

/// Material left round a tip for its own passes (mm): enough to hold it, little enough to cut.
const LEAVE: f64 = 1.5;
/// The tool goes back to the tip this far off the side it has just cut (mm).
const BACK_OFF: f64 = 1.0;

/// A ring is beside a tip within this many of its distances from the wall.
pub(super) const BESIDE: f64 = 1.1;

/// The kinds of operation that treat tips.
pub fn supported(kind: &super::OpKind) -> bool {
    use super::OpKind as K;
    matches!(kind, K::Contour2d { .. } | K::Pocket2d { .. } | K::Adaptive2d { .. } | K::Pocket3d { .. } | K::Adaptive3d { .. } | K::Contour3d { .. })
}

/// The tips an operation treated, per level.
#[derive(Default)]
pub(super) struct TipCount {
    /// Height, tips, tips without room, passes without an arc, tips finished as usual by the rule.
    levels: Vec<(f64, [usize; 4])>,
    /// The sharpest tip, and the height of the lowest level that had one.
    sharpest: Option<(f64, f64)>,
}

impl TipCount {
    pub fn add(&mut self, plan: &tips::Plan, z: f64) {
        let new = [plan.tips.len(), plan.no_room, plan.no_arc, plan.usual.len()];
        match self.levels.iter_mut().find(|l| (l.0 - z).abs() < 1e-9) {
            Some(l) => l.1.iter_mut().zip(new).for_each(|(a, b)| *a += b),
            None => self.levels.push((z, new)),
        }
        for t in &plan.tips {
            // A part that thins out towards its top is sharper there: its tip is read at the
            // lowest level.
            if self.sharpest.is_none_or(|(a, at)| z < at - 1e-9 || (z < at + 1e-9 && t.angle_deg < a)) {
                self.sharpest = Some((t.angle_deg, z));
            }
        }
    }

    /// The most seen at one level.
    fn most(&self, k: usize) -> usize {
        self.levels.iter().map(|l| l.1[k]).max().unwrap_or(0)
    }

    pub fn report(&self, rule: &Rule, feed: f64, notice: &mut Notice) {
        let (found, no_room, no_arc, usual) = (self.most(0), self.most(1), self.most(2), self.most(3));
        notice.value("gentle_tips", found);
        if let Some((a, _)) = self.sharpest {
            notice.value("gentle_tips_sharpest_deg", r3(a));
            notice.value("gentle_tips_feed", r3(feed));
        }
        if found == 0 && no_room == 0 && usual == 0 {
            notice.issue(Issue::info("gentle_tips", format!("no tip of {} degrees or sharper on this contour", r3(rule.angle_across))));
        }
        if usual > 0 {
            notice.value("gentle_tips_usual", usual);
            notice.issue(Issue::info(
                "gentle_tips_usual",
                format!("{usual} sharp tips are finished as usual: the fibre runs along them, or they are blunt enough for their direction to it"),
            ));
        }
        if found > 0 && rule.fibre.is_none() {
            notice.issue(Issue::info(
                "gentle_tips_fibre",
                format!(
                    "the setup has no fibre direction (fibre_deg), so every tip is treated as across the fibre, to {} mm thick",
                    r3(rule.thickness_across)
                ),
            ));
        }
        if no_room > 0 {
            notice.issue(Issue::warning(
                "gentle_tips_no_room",
                format!("{no_room} tips are finished as usual: there is no room beside them for passes of their own"),
            ));
        }
        if no_arc > 0 {
            notice
                .issue(Issue::warning("gentle_tips_no_arc", format!("{no_arc} tip passes end straight: there is no room to curve off the surface")));
        }
    }
}

/// Down to `z` at `p`: over it at the retract height, then straight down. `above` is a level the
/// way is free to.
fn go_down(tp: &mut Toolpath, lk: &Linker, p: Vec2, z: f64, above: Option<f64>) -> Result<()> {
    let f = &lk.tool.feeds;
    lk.retract(tp)?;
    let h = tp.last_position().map_or(lk.heights.clearance, |p| p.z.max(lk.heights.retract));
    let at = |z: f64| Vec3::new(p.x, p.y, z);
    tp.rapid(at(h))?;
    tp.rapid(at(lk.heights.feed.max(z).min(h)))?;
    if let Some(above) = above.filter(|a| *a > z && *a < lk.heights.feed) {
        tp.push(Move::new(MoveKind::Link, at(above), f.cutting))?;
    }
    tp.push(Move::new(MoveKind::Plunge, at(z), f.plunge))
}

/// Along a tip's side at `z`, from where the tool is. After `slow` mm the pass goes on at the
/// tool's cutting feed.
fn along(tp: &mut Toolpath, lk: &Linker, path: &[Vec2], z: f64, feed: f64, slow: f64) -> Result<()> {
    let mut done = 0.0;
    for w in path.windows(2) {
        let (a, b) = (w[0], w[1]);
        let len = a.dist(b);
        if done < slow - 1e-6 && done + len > slow + 1e-6 {
            let m = a + (b - a) * ((slow - done) / len);
            tp.cut(Vec3::new(m.x, m.y, z), feed)?;
        }
        done += len;
        tp.cut(Vec3::new(b.x, b.y, z), if done <= slow + 1e-6 { feed } else { feed.max(lk.tool.feeds.cutting) })?;
    }
    Ok(())
}

/// One pass along a tip's side at `z`: down in the air past the tip, along the side.
pub(super) fn tip_pass(tp: &mut Toolpath, lk: &Linker, path: &[Vec2], z: f64, above: Option<f64>, feed: f64, slow: f64) -> Result<()> {
    let Some(first) = path.first() else { return Ok(()) };
    go_down(tp, lk, *first, z, above)?;
    along(tp, lk, path, z, feed, slow)
}

/// Slows the cuts from move `from` of `tp` on to `feed` where the tool is within `reach` of the
/// passes of `tips`: the roughing beside a tip pushes on it too. The path stays the same.
pub(super) fn slow_beside<'a>(tp: &mut Toolpath, from: usize, tips: impl Iterator<Item = &'a tips::Tip>, reach: f64, feed: f64) -> Result<()> {
    // Down one side to the point, and back along the other.
    let sides: Vec<_> = tips
        .map(|t| t.right.iter().rev().chain(&t.left).copied().collect::<Vec<Vec2>>())
        .map(|p| (polyline::bounds(&p).inflated(reach), p))
        .collect();
    if sides.is_empty() || reach <= 0.0 || from >= tp.moves.len() {
        return Ok(());
    }
    let near = |p: Vec2| {
        sides.iter().any(|(b, path)| {
            p.x >= b.min.x
                && p.x <= b.max.x
                && p.y >= b.min.y
                && p.y <= b.max.y
                && path.windows(2).any(|w| polyline::point_segment(p, w[0], w[1]).0 <= reach)
        })
    };
    let moves = tp.moves.split_off(from);
    for m in moves {
        let Some(a) = tp.last_position().filter(|_| m.kind == MoveKind::Cut && m.feed > feed) else {
            tp.push(m)?;
            continue;
        };
        // Split where the tool comes near or leaves, to half a millimetre.
        let n = ((a.dist(m.to) / 0.5).ceil() as usize).clamp(1, 100_000);
        let at = |k: usize| if k == n { m.to } else { a + (m.to - a) * (k as f64 / n as f64) };
        let slow = |k: usize| {
            let p = (at(k) + at(k + 1)) * 0.5;
            near(Vec2::new(p.x, p.y))
        };
        let mut now = slow(0);
        for k in 1..=n {
            let next = k < n && slow(k);
            if k == n || next != now {
                tp.push(Move { to: at(k), feed: if now { feed } else { m.feed }, ..m })?;
                now = next;
            }
        }
    }
    Ok(())
}

/// The rest of a ring whose tips are cut: its pieces, in the direction asked for.
pub(super) fn pieces(plan: &tips::Plan, z: f64, direction: Direction) -> Vec<Pass> {
    let reverse = direction != Direction::Conventional;
    let mut out: Vec<Pass> = plan
        .pieces
        .iter()
        .map(|p| {
            let mut points: Vec<Vec3> = p.iter().map(|q| Vec3::new(q.x, q.y, z)).collect();
            if reverse {
                points.reverse();
            }
            Pass { points, closed: false }
        })
        .collect();
    if reverse {
        out.reverse();
    }
    out
}

/// Cuts the [`pieces`] left of a ring: straight down where the material is gone, else by the
/// operation's own ramp.
pub(super) fn cut_rest(tp: &mut Toolpath, lk: &Linker, rest: &[Pass], region: Option<&[Poly]>, from_z: f64) -> Result<()> {
    for pass in rest {
        entering(tp, lk, pass).run(tp, std::slice::from_ref(pass), region, from_z)?;
    }
    Ok(())
}

/// The linking of `pass`: straight down where its start is cleared, else as `lk` ramps.
fn entering<'a>(tp: &Toolpath, lk: &Linker<'a>, pass: &Pass) -> Linker<'a> {
    let down = straight_down(lk);
    let linking = crate::linking::Linking { ramp: lk.linking.ramp, ..down.linking };
    match pass.points.first() {
        Some(p) if !cleared(tp, *p, lk.tool.radius()) => Linker { linking, ..down },
        _ => down,
    }
}

/// Whether one of the toolpath's own cuts, at this height or below, has taken all that is under
/// the middle half of a tool of radius `r` at `p`.
fn cleared(tp: &Toolpath, p: Vec3, r: f64) -> bool {
    let q = Vec2::new(p.x, p.y);
    tp.moves.windows(2).any(|w| {
        let (a, b) = (w[0].to, w[1].to);
        if w[1].kind == MoveKind::Rapid || a.z.max(b.z) > p.z + 1e-6 {
            return false;
        }
        let (a, d) = (Vec2::new(a.x, a.y), Vec2::new(b.x - a.x, b.y - a.y));
        let t = ((q - a).dot(d) / d.dot(d).max(1e-18)).clamp(0.0, 1.0);
        (a + d * t).dist(q) <= r * 0.5
    })
}

/// The linking of a pass that starts where the material is gone.
fn straight_down<'a>(lk: &Linker<'a>) -> Linker<'a> {
    let mut linking = lk.linking;
    linking.ramp = Ramp::Plunge;
    linking.lead_in = Default::default();
    linking.lead_out = Default::default();
    Linker { linking, ..*lk }
}

/// `path` moved `by` to its left (negative: right), backwards.
fn way_back(path: &[Vec2], by: f64) -> Vec<Vec2> {
    let n = path.len();
    let dir = |i: usize| (path[(i + 1).min(n - 1)] - path[i.min(n.saturating_sub(2))]).normalized().unwrap_or(Vec2::new(1.0, 0.0));
    (0..n)
        .rev()
        .map(|i| {
            let t = (dir(i) + dir(i.saturating_sub(1))).normalized().unwrap_or(dir(i));
            path[i] + Vec2::new(-t.y, t.x) * by
        })
        .collect()
}

/// The loops [`LEAVE`] off a ring of a level's edge, the part on their left. Off this ring alone:
/// shrinking the whole area loses them where it is narrower than twice that beside the part.
fn off_the_wall(ring: &Poly, tol: f64) -> Result<Vec<Poly>> {
    let back: Poly = ring.iter().rev().copied().collect();
    if polyline::signed_area(ring) < 0.0 {
        return offset::offset_set(&[back], LEAVE, tol);
    }
    Ok(offset::offset_set(std::slice::from_ref(ring), -LEAVE, tol)?.iter().map(|p| p.iter().rev().copied().collect()).collect())
}

/// The stretch of `path` past the point of `tip` on which the tool may be.
fn kept_round(path: &[Vec2], tip: &tips::Tip, inside: impl Fn(Vec2) -> bool) -> Option<Vec<Vec2>> {
    let point = *tip.right.first()?;
    let at = (0..path.len()).min_by(|a, b| path[*a].dist(point).total_cmp(&path[*b].dist(point)))?;
    let free = |i: usize, j: usize| tips::all_along(&[path[i], path[j]], &inside);
    let (mut from, mut to) = (at, at);
    while from > 0 && free(from - 1, from) {
        from -= 1;
    }
    while to + 1 < path.len() && free(to, to + 1) {
        to += 1;
    }
    (to > from).then(|| path[from..=to].to_vec())
}

/// A ring to leave out of a level's clearing, and what to cut instead.
pub(super) struct Treated {
    pub ring: Poly,
    pub plan: tips::Plan,
}

/// The gentle tips of an operation that clears levels.
pub(super) struct TipWork {
    set: GentleTips,
    rule: Rule,
    tolerance: f64,
    feed: f64,
    /// The top of the first level.
    top: f64,
    seen: TipCount,
    pub passes: usize,
}

impl TipWork {
    /// The work of `op`, when it asks for gentle tips.
    pub fn new(op: &crate::setup::Operation, ctx: &super::Context, top: f64) -> Result<Option<TipWork>> {
        if op.gentle_tips.is_off() {
            return Ok(None);
        }
        op.gentle_tips.check()?;
        Ok(Some(TipWork {
            // Every level of an area is cut to its own outline.
            set: GentleTips { wall_step: 0.0, ..op.gentle_tips },
            rule: Rule::new(&op.gentle_tips, ctx.tool.diameter, ctx.fibre),
            tolerance: ctx.tolerance,
            feed: op.gentle_tips.tip_feed(ctx.tool),
            top,
            seen: TipCount::default(),
            passes: 0,
        }))
    }

    /// For edges read off a grid of `cell`, whose steps are not smoothed away.
    pub fn on_grid(mut self, cell: f64) -> TipWork {
        self.tolerance = self.tolerance.max(cell * 0.6);
        self
    }

    /// The rings of a level's edge that go round a sharp tip to treat (an empty ring: only round tips
    /// that are finished as usual). `region` is where the centre of a
    /// tool with radius `r` may be, normalized; `is_part` says whether a point beyond its edge
    /// is part (not stock outside the boundary).
    pub fn plan(&mut self, region: &[Poly], r: f64, z: f64, is_part: &dyn Fn(Vec2) -> bool) -> Result<Vec<Treated>> {
        // The outline the tool's edge leaves: the region grown by the radius. Turned round, the
        // part is on the left of every loop.
        let turned = |set: &[Poly]| -> Vec<Poly> { set.iter().map(|p| p.iter().rev().copied().collect()).collect() };
        // An outline that cannot be offset has no tip this can find.
        let Ok(grown) = offset::offset_set(region, r, self.tolerance) else { return Ok(Vec::new()) };
        // Growing the tool's arc round a tip back to a point leaves a knot of tiny edges there.
        let knot = 0.1f64.max(self.tolerance * 2.0);
        let grown: Vec<Poly> = grown.iter().map(|p| polyline::simplify_closed(p, knot)).filter(|p| p.len() >= 3).collect();
        let part = turned(&grown);
        let mut out = Vec::new();
        for (ring, back) in region.iter().zip(turned(region)) {
            let Some(mut plan) = tips::plan(&part, &back, r, &self.set, &self.rule, self.tolerance, Some(region))? else { continue };
            // Both sides of a tip have the part between them.
            if !plan.tips.iter().all(|t| is_part(t.inside)) {
                continue;
            }
            plan.usual.retain(|t| is_part(t.inside));
            self.seen.add(&plan, z);
            if plan.tips.is_empty() && plan.usual.is_empty() {
                continue;
            }
            plan.pieces.retain(|p| p.len() > 1);
            let ring = if plan.tips.is_empty() { Poly::new() } else { ring.clone() };
            out.push(Treated { ring, plan });
        }
        Ok(out)
    }

    /// Cuts the treated rings of the level at `z`, whose other rings are cut. `from_z` is the
    /// level above (or the feed height) and `stepover` how far the ring next to them is. The
    /// level's other rings are the moves from `rings` on; `None` for a finish, which keeps its feed.
    #[allow(clippy::too_many_arguments)]
    pub fn cut(
        &mut self,
        tp: &mut Toolpath,
        rings: Option<usize>,
        lk: &Linker,
        region: &[Poly],
        treated: &[Treated],
        z: f64,
        from_z: f64,
        stepover: f64,
        direction: Direction,
    ) -> Result<()> {
        if treated.is_empty() {
            return Ok(());
        }
        let (reach, eased) = (stepover * BESIDE, lk.tool.feeds.cutting * self.set.roughing_speed);
        if let Some(from) = rings {
            slow_beside(tp, from, treated.iter().flat_map(|t| t.plan.tips.iter().chain(&t.plan.usual)), reach, eased)?;
        }
        let edge = SegmentGrid::new(region);
        let slack = 0.02f64.max(self.tolerance * 2.0);
        let inside = |p: Vec2| polyline::set_contains(region, p) || edge.distance(p) <= slack;
        let above = (from_z < self.top - 1e-9).then_some(from_z);
        let steps = levels(from_z.min(self.top), z, self.set.stepdown)?;
        for t in treated {
            // Round the tips a little way off, where the ring next to them leaves more than that.
            let off = if stepover > LEAVE * 1.2 { off_the_wall(&t.ring, self.tolerance)? } else { Vec::new() };
            for tip in &t.plan.tips {
                if let Some(mut round) = tips::around(&off, tip).and_then(|p| kept_round(&p, tip, inside)) {
                    if direction != Direction::Conventional {
                        round.reverse();
                    }
                    // In from the ring next to it, where the material is gone.
                    let side = if direction == Direction::Conventional { -1.0 } else { 1.0 };
                    let n = round.len();
                    let start = way_back(&round, side * (stepover - LEAVE)).get(n - 1).copied().filter(|p| inside(*p));
                    if let Some(p) = start {
                        round.insert(0, p);
                    }
                    let pass = Pass { points: round.iter().map(|p| Vec3::new(p.x, p.y, z)).collect(), closed: false };
                    let mut linking = if start.is_some() { entering(tp, lk, &pass).linking } else { lk.linking };
                    linking.stay_down_distance = linking.stay_down_distance.max(stepover * 3.0);
                    let from = tp.moves.len();
                    Linker { linking, ..*lk }.run(tp, &[pass], Some(region), from_z)?;
                    slow_beside(tp, from, std::iter::once(tip), reach, eased)?;
                }
                // The tip's sides, with the part on the right of the right pass and on the left
                // of the left one. The tool stays down: back beside the side it has just cut,
                // and past the point to the other.
                let sides = if self.set.left_first { [(&tip.left, -1.0), (&tip.right, 1.0)] } else { [(&tip.right, 1.0), (&tip.left, -1.0)] };
                let mut from: Option<(&Vec<Vec2>, f64)> = None;
                let mut over = above;
                for step in &steps {
                    for (path, out) in sides {
                        let Some(first) = path.first().copied() else { continue };
                        let back = from.map(|(p, out)| {
                            let mut b = way_back(p, out * BACK_OFF);
                            b.push(first);
                            b
                        });
                        let here = tp.last_position().map_or(z, |p| p.z);
                        match back {
                            Some(b) if tips::all_along(&b, inside) => {
                                for q in b {
                                    tp.push(Move::new(MoveKind::Link, Vec3::new(q.x, q.y, here), lk.tool.feeds.cutting))?;
                                }
                                if here > *step + 1e-9 {
                                    tp.push(Move::new(MoveKind::Plunge, Vec3::new(first.x, first.y, *step), lk.tool.feeds.plunge))?;
                                }
                            }
                            _ => go_down(tp, lk, first, *step, over)?,
                        }
                        along(tp, lk, path, *step, self.feed, tip.slow)?;
                        from = Some((path, out));
                        self.passes += 1;
                    }
                    over = Some(*step);
                }
            }
            let rest = pieces(&t.plan, z, direction);
            self.passes += rest.len();
            let from = tp.moves.len();
            cut_rest(tp, lk, &rest, Some(region), from_z)?;
            if rings.is_some() {
                slow_beside(tp, from, t.plan.usual.iter(), reach, eased)?;
            }
        }
        Ok(())
    }

    /// What was treated, for the operation's notice.
    pub fn report(&self, op: &crate::setup::Operation, notice: &mut Notice) {
        self.seen.report(&self.rule, self.feed, notice);
        if op.gentle_tips.wall_step != 0.0 {
            notice.issue(Issue::info("gentle_tips_wall_step", "wall_step works on 2D contours only: every depth step at the tips cuts to size"));
        }
    }
}

#[cfg(test)]
pub(crate) fn round_for_test(region: &[Poly], ring: &Poly, tip: &tips::Tip) -> Option<Vec<Vec2>> {
    let edge = SegmentGrid::new(region);
    let inside = |p: Vec2| polyline::set_contains(region, p) || edge.distance(p) <= 0.05;
    tips::around(&off_the_wall(ring, 0.02).ok()?, tip).and_then(|p| kept_round(&p, tip, inside))
}
