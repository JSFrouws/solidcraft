//! The rings of a scallop (constant-stepover) finishing pass, grown one from the other on the
//! true surface. Ring 0 follows the machining boundary half a stepover inside it. Every point
//! of a ring then steps sideways (inward, square to the ring in plan) by the length, found by
//! bisection on exact tool drops, at which the tool's position is one stepover away over the
//! surface ([`Rule::Distance`]) or the ridge left between the two passes has the height a
//! stepover leaves on a flat ([`Rule::Cusp`]). The stepped points form a raw ring that folds
//! over itself where fronts from opposite sides meet; the folds are cut away by keeping only
//! the pieces that still run forward along the edge of the area the raw ring winds round
//! exactly once, as an inward offset in the plane drops its loops. A ring that pinches splits into several, and one that folds over entirely
//! is gone. Each ring is resampled to an even spacing before the next grows from it.

use std::collections::{BTreeMap, BTreeSet};

use solidcore_record::{Vec2, Vec3};
use solidcraft_geom::prelude::*;

use crate::offset;
use crate::polyline::{self, Poly};
use crate::{CamError, Result};

/// What stays constant from one ring to the next.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Rule {
    /// The straight distance between the tool's positions on neighbouring rings.
    Distance,
    /// The height of the ridge a ball leaves between neighbouring rings.
    Cusp,
}

/// Where the tool comes to rest at a point in plan: its position, and the surface normal where
/// it touches (straight up where it touches nothing).
pub(crate) type Eval<'a> = &'a (dyn Fn(Vec2) -> (Vec3, Vec3) + Sync);

/// The part's surface normal under a point in plan (straight up where there is none).
pub(crate) type Normal<'a> = &'a (dyn Fn(Vec2) -> Vec3 + Sync);

pub(crate) struct Grow<'a> {
    pub stepover: f64,
    /// Point spacing along a ring.
    pub spacing: f64,
    /// The ball radius ([`Rule::Cusp`] needs one; without, the distance rule is used).
    pub radius: f64,
    pub rule: Rule,
    pub tolerance: f64,
    pub eval: Eval<'a>,
    /// The part's outline and its surface normal at a point in plan, when the boundary is the
    /// part's own: the first ring then runs where the ball touches the part's faces at their
    /// edge, up to `reach` (the ball radius) to either side of the outline. Without it, half a
    /// stepover inside the boundary.
    pub edge: Option<(&'a [Poly], Normal<'a>)>,
    pub reach: f64,
}

/// The rings by level from the boundary inward, and for each loop the loop one level out it
/// grew from (level, index).
pub(crate) struct Rings {
    pub levels: Vec<Vec<Poly>>,
    pub parents: Vec<Vec<Option<(usize, usize)>>>,
    /// Ring points stepped in all, and how many of them the cusp rule left to the distance
    /// rule (where the ridge height did not grow with the step).
    pub stepped: usize,
    pub fell_back: usize,
}

/// Most rings one operation grows.
const MAX_RINGS: usize = 4000;
/// Most points on one ring (the spacing is widened to hold it).
const MAX_RING_POINTS: usize = 40_000;
/// Most ring points in all.
const MAX_POINTS: usize = 6_000_000;
/// Most crossings one raw ring is cut at.
const MAX_CROSSINGS: usize = 200_000;
/// Ridge heights read along each step under the cusp rule, to bracket it and to see that the
/// height grows with the step.
const CUSP_SAMPLES: usize = 4;
/// The least step under the cusp rule, as a share of the distance step.
const CUSP_FLOOR: f64 = 0.75;
/// Under the cusp rule a loop steps by distance when more than one point in this many steps
/// by half a stepover more or less than the points around it.
const ROUGH_SHARE: usize = 20;
/// Rings in a row that may fail to shrink the area before growing stops.
const MAX_STALLED: usize = 64;

impl Grow<'_> {
    fn rule(&self) -> Rule {
        if self.rule == Rule::Cusp && self.radius > 1e-6 && self.stepover < self.radius * 1.9 { Rule::Cusp } else { Rule::Distance }
    }

    /// The ridge height between the ball at `a` and at `b`, `m` being its position half way.
    /// The ridge's crest is where the two balls meet, on the surface's side; it stands above
    /// the surface by the ball radius less its distance to the tool's path between the two.
    fn cusp(&self, a: (Vec3, Vec3), b: (Vec3, Vec3), m: Vec3) -> f64 {
        let r = self.radius;
        let chord = b.0 - a.0;
        let d = chord.len();
        if d >= 2.0 * r {
            return r;
        }
        let Some(t) = chord.normalized() else { return 0.0 };
        let n = a.1 + b.1;
        let u = (n - t * n.dot(t)).normalized().unwrap_or(Vec3::new(0.0, 0.0, 1.0));
        let crest = a.0.lerp(b.0, 0.5) - u * (r * r - d * d * 0.25).max(0.0).sqrt();
        // (Positions are of the tool's tip; the ball's centre is the same distance above each.)
        (r - crest.dist(m)).clamp(0.0, r)
    }

    /// How far the point `p` of a ring steps along `n` for `scale` stepovers, and whether the
    /// cusp rule had to fall back to the distance rule there.
    fn step(&self, p: Vec2, n: Vec2, scale: f64) -> (f64, bool) {
        let so = self.stepover * scale;
        if self.rule() == Rule::Distance {
            return (self.distance_step(p, n, scale), false);
        }
        let base = (self.eval)(p);
        // The cusp rule. The ridge height is read at four steps up to the most the rule allows
        // (two stepovers), from the tool's positions at every eighth of that.
        let target = self.radius - (self.radius * self.radius - so * so * 0.25).max(0.0).sqrt();
        let smax = so * 2.0;
        let at: Vec<(Vec3, Vec3)> = (1..=CUSP_SAMPLES * 2).map(|k| (self.eval)(p + n * (smax * k as f64 / (CUSP_SAMPLES * 2) as f64))).collect();
        let pos = |k: usize| if k == 0 { base } else { at[k - 1] };
        let h: Vec<f64> = (0..=CUSP_SAMPLES).map(|k| if k == 0 { 0.0 } else { self.cusp(base, pos(2 * k), pos(k).0) }).collect();
        // Where the ridge height does not grow with the step (a rough surface, where the tool
        // rides over bumps between the two passes), bisection may land on any one of several
        // steps, and neighbouring points jump between them: the ring folds over, and loops of
        // it are lost. Those points step by the plain distance instead.
        let slack = (target * 0.25).max(self.tolerance);
        let mut highest = 0.0f64;
        for v in &h[1..] {
            if *v < highest - slack {
                return (self.distance_step(p, n, scale), true);
            }
            highest = highest.max(*v);
        }
        // The first sample at the target height brackets the step.
        let width = smax / CUSP_SAMPLES as f64;
        let f = |s: f64| self.cusp(base, (self.eval)(p + n * s), (self.eval)(p + n * (s * 0.5)).0);
        let c = match (1..=CUSP_SAMPLES).find(|k| h[*k] > target) {
            Some(k) => self.bisect(&f, target, so, width * (k - 1) as f64, width * k as f64, Some((h[k - 1], h[k]))),
            None => smax,
        };
        // In a concave corner tighter than about 2.3 ball radii the ball leaves a fillet that no
        // step removes, and the cusp rule would crowd the passes into it, unevenly from point to
        // point. The step is kept to at least three quarters of the distance step.
        if c < so * CUSP_FLOOR {
            let d = self.distance_step(p, n, scale) * CUSP_FLOOR;
            if c < d {
                return (d, true);
            }
        }
        (c, false)
    }

    /// The step under the distance rule: the tool's positions `scale` stepovers apart.
    fn distance_step(&self, p: Vec2, n: Vec2, scale: f64) -> f64 {
        let so = self.stepover * scale;
        let base = (self.eval)(p).0;
        let f = |s: f64| base.dist((self.eval)(p + n * s).0);
        self.bisect(&f, so, so, 0.0, so, None)
    }

    /// The step in `lo..hi` at which `f` reaches `target`, by bisection (`f` at the ends when
    /// known; `f(lo)` is below the target and `f(hi)`, when it is above, brackets it).
    fn bisect(&self, f: &dyn Fn(f64) -> f64, target: f64, so: f64, lo: f64, hi: f64, ends: Option<(f64, f64)>) -> f64 {
        let (f_lo0, f_max) = ends.unwrap_or_else(|| (0.0, f(hi)));
        if !(f_max > target) {
            return hi;
        }
        let (mut lo, mut hi, mut f_lo, mut f_hi) = (lo, hi, f_lo0, f_max);
        for _ in 0..24 {
            if hi - lo <= so * 1e-3 {
                break;
            }
            let mid = (lo + hi) * 0.5;
            let v = f(mid);
            if v < target {
                (lo, f_lo) = (mid, v);
            } else {
                (hi, f_hi) = (mid, v);
            }
        }
        // A cliff (the tool falls off an edge within the last interval): a ring on the brink
        // would have the tool jump up and down along it. Stop short of it, or from there step
        // clear over it.
        if f_hi - f_lo > target * 0.5 {
            let margin = (so * 0.02).max(self.tolerance * 2.0);
            return if lo > margin * 2.0 { lo - margin } else { hi + margin };
        }
        let w = if f_hi > f_lo { ((target - f_lo) / (f_hi - f_lo)).clamp(0.0, 1.0) } else { 0.5 };
        lo + (hi - lo) * w
    }

    /// The raw next ring of every loop: each point stepped inward (to its left), and per edge
    /// whether it came out reversed (the ring folded over there); and how many points fell back
    /// to the distance rule. The points are independent, and are stepped on all the cores.
    fn stepped(&self, set: &[Poly], scale: f64) -> (Vec<(Poly, Vec<bool>)>, usize) {
        let mut fell_back = 0;
        let raw = set
            .iter()
            .map(|p| {
                let n = p.len();
                let items: Vec<(Vec2, Vec2)> = (0..n)
                    .map(|i| {
                        let left = (p[(i + 1) % n] - p[(i + n - 1) % n]).normalized().map_or(Vec2::new(0.0, 0.0), |t| t.perp());
                        (p[i], left)
                    })
                    .collect();
                let mut steps = crate::par::map(&items, |(q, left)| if left.len2() > 0.0 { self.step(*q, *left, scale) } else { (0.0, false) });
                // Where the ridge height changes faster along the ring than a ring can follow
                // (rough ground: little ridge over each bump, a deep one in each hollow between),
                // neighbouring points step by very different lengths and the ring folds over
                // itself. A loop with more than one point in twenty like that steps wholly by
                // the distance rule.
                if self.rule() == Rule::Cusp && n >= 5 {
                    let so = self.stepover * scale;
                    let v: Vec<f64> = steps.iter().map(|s| s.0).collect();
                    let rough = (0..n)
                        .filter(|i| {
                            let mut near = [0usize, 1, 2, 3, 4].map(|k| v[(i + n + k - 2) % n]);
                            near.sort_by(f64::total_cmp);
                            (v[*i] - near[2]).abs() > so * 0.5
                        })
                        .count();
                    if rough * ROUGH_SHARE > n {
                        steps =
                            crate::par::map(&items, |(q, left)| (if left.len2() > 0.0 { self.distance_step(*q, *left, scale) } else { 0.0 }, true));
                    }
                }
                fell_back += steps.iter().filter(|s| s.1).count();
                let raw: Poly = items.iter().zip(&steps).map(|((q, left), (s, _))| *q + *left * *s).collect();
                let reversed = (0..n).map(|i| (raw[(i + 1) % n] - raw[i]).dot(p[(i + 1) % n] - p[i]) < 0.0).collect();
                (raw, reversed)
            })
            .collect();
        (raw, fell_back)
    }

    fn resampled(&self, loops: Vec<Poly>) -> Vec<Poly> {
        loops.into_iter().filter(|p| p.len() >= 3 && polyline::perimeter(p) > self.spacing * 3.0).map(|p| resample(&p, self.spacing)).collect()
    }
}

impl Grow<'_> {
    /// The first ring. A ball touches a slope to one side of its centre, by its radius times
    /// the slope's lean; the part's outline is shifted by that, so the ball touches each face
    /// right at its edge. Over a face that falls away towards the edge the centre so goes out
    /// past the edge, and under one that rises to it stays short of it; a corner of the outline
    /// keeps its shape. (Held over the edge itself the ball leaves a strip of the falling face
    /// uncut, and has already rolled over the edge of the rising one.)
    fn first(&self, boundary: &[Poly]) -> Result<Vec<Poly>> {
        let inset = || offset::offset_set(boundary, -self.stepover * 0.5, self.tolerance.max(1e-4));
        let Some((edge, normal)) = self.edge.filter(|_| self.reach > 0.0) else { return inset() };
        let raw: Vec<(Poly, Vec<bool>)> = polyline::normalize_set(edge)
            .iter()
            .filter(|p| p.len() >= 3)
            .map(|p| {
                let p = resample(p, self.spacing);
                let n = p.len();
                // The face's lean, read just inside the edge.
                let just = (self.spacing * 0.25).max(self.tolerance * 4.0);
                let items: Vec<Vec2> = (0..n)
                    .map(|i| p[i] + (p[(i + 1) % n] - p[(i + n - 1) % n]).normalized().map_or(Vec2::new(0.0, 0.0), |t| t.perp() * just))
                    .collect();
                let shifts: Vec<Vec2> = items
                    .iter()
                    .map(|at| {
                        let n = normal(*at);
                        Vec2::new(n.x, n.y) * self.reach
                    })
                    .collect();
                // Steadied along the ring (the middle of five in a row, then their mean): one
                // point that caught a facet's corner does not put a notch in it.
                let steady = |v: Vec<f64>| -> Vec<f64> {
                    let pick = |v: &[f64], i: usize| [0usize, 1, 2, 3, 4].map(|k| v[(i + n + k - 2) % n]);
                    let middle: Vec<f64> = (0..n)
                        .map(|i| {
                            let mut near = pick(&v, i);
                            near.sort_by(f64::total_cmp);
                            near[2]
                        })
                        .collect();
                    (0..n).map(|i| pick(&middle, i).iter().sum::<f64>() / 5.0).collect()
                };
                let (dx, dy) = (steady(shifts.iter().map(|v| v.x).collect()), steady(shifts.iter().map(|v| v.y).collect()));
                let moved: Poly = (0..n).map(|i| p[i] + Vec2::new(dx[i], dy[i])).collect();
                let reversed = (0..n).map(|i| (moved[(i + 1) % n] - moved[i]).dot(p[(i + 1) % n] - p[i]) < 0.0).collect();
                (moved, reversed)
            })
            .collect();
        match unfold(&raw, self.spacing * 4.0) {
            Some(loops) if !loops.is_empty() => Ok(loops),
            _ => inset(),
        }
    }
}

/// The rings from the boundary inward, each a set of closed loops (the area on their left).
/// Where an area closes up with a strip left between the last ring's sides, a ring half a
/// stepover in follows it.
pub(crate) fn rings(boundary: &[Poly], g: &Grow) -> Result<Rings> {
    if !(g.stepover.is_finite() && g.stepover > 0.0 && g.spacing.is_finite() && g.spacing > 0.0) {
        return Err(CamError::Param("stepover must be positive".into()));
    }
    let longest = boundary.iter().map(|p| polyline::perimeter(p)).fold(0.0, f64::max);
    let g = &Grow { spacing: g.spacing.max(longest * 1.5 / MAX_RING_POINTS as f64), ..*g };
    let mut current = g.resampled(g.first(boundary)?);
    let mut out = Rings { levels: Vec::new(), parents: Vec::new(), stepped: 0, fell_back: 0 };
    let mut from: Vec<Option<(usize, usize)>> = vec![None; current.len()];
    let mut points = 0usize;
    let mut area = polyline::set_area(&current).abs();
    let mut stalled = 0usize;
    while !current.is_empty() && out.levels.len() < MAX_RINGS {
        points += current.iter().map(Vec::len).sum::<usize>();
        if points > MAX_POINTS {
            return Err(CamError::TooLarge("scallop has too many points: use a larger stepover".into()));
        }
        let (raw, fell_back) = g.stepped(&current, 1.0);
        out.stepped += current.iter().map(Vec::len).sum::<usize>();
        out.fell_back += fell_back;
        let next = unfold(&raw, g.spacing * 4.0).map(|l| g.resampled(l)).unwrap_or_default();
        // An area with no ring left inside it: its middle may be wider than one ball covers.
        let has_next = |l: &Poly| next.iter().any(|q| q.first().is_some_and(|p| polyline::contains(l, *p)));
        let dying: Vec<usize> = (0..current.len()).filter(|i| polyline::signed_area(&current[*i]) > 0.0 && !has_next(&current[*i])).collect();
        let level = out.levels.len();
        let mut closing: Vec<Poly> = Vec::new();
        let mut closing_from: Vec<Option<(usize, usize)>> = Vec::new();
        if !dying.is_empty() {
            for q in unfold(&g.stepped(&current, 0.5).0, g.spacing * 4.0).map(|l| g.resampled(l)).unwrap_or_default() {
                if let Some(i) = q.first().and_then(|p| dying.iter().copied().find(|i| polyline::contains(&current[*i], *p))) {
                    closing.push(q);
                    closing_from.push(Some((level, i)));
                }
            }
        }
        // Each loop of the next ring grew from the loop of this one nearest to it.
        let next_from: Vec<Option<(usize, usize)>> = next
            .iter()
            .map(|q| {
                let p = q.first()?;
                let near = |l: &Poly| polyline::distance_to_set(std::slice::from_ref(l), *p);
                (0..current.len()).min_by(|a, b| near(&current[*a]).total_cmp(&near(&current[*b]))).map(|i| (level, i))
            })
            .collect();
        out.levels.push(std::mem::take(&mut current));
        out.parents.push(std::mem::replace(&mut from, next_from));
        if !closing.is_empty() {
            out.levels.push(closing);
            out.parents.push(closing_from);
        }
        let a = polyline::set_area(&next).abs();
        stalled = if a < area - g.spacing * g.spacing * 1e-3 { 0 } else { stalled + 1 };
        if stalled > MAX_STALLED {
            break;
        }
        area = area.min(a);
        current = next;
    }
    Ok(out)
}

/// Most points the coverage check samples.
const MAX_GAP_SAMPLES: usize = 250_000;

impl Rings {
    /// The point inside the first ring farthest in plan from every ring, sampled on a grid
    /// `spacing` apart (widened on a large area), and that distance. Rings at most two
    /// stepovers apart leave no point farther than a stepover from one; an area whose rings
    /// stop short of its middle leaves one farther.
    pub(crate) fn widest_gap(&self, spacing: f64) -> Option<(f64, Vec2)> {
        let outer = self.levels.first()?;
        let all: Vec<Poly> = self.levels.iter().flatten().cloned().collect();
        let b = polyline::bounds_of(outer);
        let size = b.max - b.min;
        if !(spacing > 0.0 && size.x.is_finite() && size.y.is_finite()) {
            return None;
        }
        let spacing = spacing.max((size.x * size.y / MAX_GAP_SAMPLES as f64).sqrt());
        let (nx, ny) = ((size.x / spacing) as usize + 1, (size.y / spacing) as usize + 1);
        let grid = polyline::SegmentGrid::new(&all);
        let rows: Vec<usize> = (0..ny).collect();
        crate::par::map(&rows, |j| {
            let mut best: Option<(f64, Vec2)> = None;
            for i in 0..nx {
                let p = b.min + Vec2::new((i as f64 + 0.5) * spacing, (*j as f64 + 0.5) * spacing);
                if !polyline::set_contains(outer, p) {
                    continue;
                }
                let d = grid.distance(p);
                if best.is_none_or(|(w, _)| d > w) {
                    best = Some((d, p));
                }
            }
            best
        })
        .into_iter()
        .flatten()
        .max_by(|a, b| a.0.total_cmp(&b.0))
    }

    /// Where the area is narrower than about a stepover (a thin tip, a sliver) no ring runs:
    /// the first ring, half a stepover in, has lost it. These are the pieces of the area's edge,
    /// a tenth of a stepover in, that keep farther than three quarters of a stepover from every
    /// ring; the two edges of so narrow a part are less than a stepover apart, so passes along
    /// them cover it. Open pieces, or a closed loop (its first point repeated) where a whole
    /// loop of the edge has no ring near.
    pub(crate) fn thin_edges(&self, boundary: &[Poly], stepover: f64, spacing: f64, tolerance: f64) -> Result<Vec<Vec<Vec2>>> {
        let edge = offset::offset_set(boundary, -(stepover * 0.1).max(tolerance), tolerance.max(1e-4))?;
        let all: Vec<Poly> = self.levels.iter().flatten().cloned().collect();
        let grid = polyline::SegmentGrid::new(&all);
        let mut out = Vec::new();
        for p in polyline::normalize_set(&edge).iter().filter(|p| p.len() >= 3) {
            let p = resample(p, spacing);
            let n = p.len();
            let far: Vec<bool> = crate::par::map(&p, |q| grid.distance(*q) > stepover * 0.75);
            let Some(start) = (0..n).find(|i| !far[*i]) else {
                out.push(p.iter().copied().chain(p.first().copied()).collect());
                continue;
            };
            // The runs of far points, each with the near point at either end.
            let mut run: Vec<Vec2> = Vec::new();
            for k in 1..=n {
                let i = (start + k) % n;
                if far[i] {
                    if run.is_empty() {
                        run.push(p[(i + n - 1) % n]);
                    }
                    run.push(p[i]);
                } else if !run.is_empty() {
                    run.push(p[i]);
                    out.push(std::mem::take(&mut run));
                }
            }
        }
        Ok(out)
    }

    /// The loops in cutting order, (level, index): from the boundary inward, each area cut to
    /// its middle before the next is begun (where a ring split in two, one half is finished
    /// first), so the tool is not carried back and forth between them at every ring.
    pub(crate) fn order(&self) -> Vec<(usize, usize)> {
        let mut children: BTreeMap<(usize, usize), Vec<(usize, usize)>> = BTreeMap::new();
        let mut stack: Vec<(usize, usize)> = Vec::new();
        for (level, parents) in self.parents.iter().enumerate() {
            for (i, parent) in parents.iter().enumerate() {
                match parent {
                    Some(parent) => children.entry(*parent).or_default().push((level, i)),
                    None => stack.push((level, i)),
                }
            }
        }
        stack.reverse();
        let total: usize = self.levels.iter().map(Vec::len).sum();
        let mut order = Vec::with_capacity(total);
        while let Some(at) = stack.pop() {
            if order.len() >= total {
                break;
            }
            order.push(at);
            if let Some(c) = children.get(&at) {
                // (Pushed in reverse: a closing ring, the level right after, comes off first.)
                stack.extend(c.iter().rev());
            }
        }
        order
    }
}

/// A closed loop resampled to points `spacing` apart along it (at least eight).
pub(crate) fn resample(p: &[Vec2], spacing: f64) -> Poly {
    let n = p.len();
    let total = polyline::perimeter(p);
    if n < 3 || !(total > 0.0 && spacing > 0.0) {
        return p.to_vec();
    }
    let count = ((total / spacing).ceil() as usize).clamp(8, MAX_RING_POINTS);
    let step = total / count as f64;
    let mut out = Vec::with_capacity(count);
    let (mut walked, mut want) = (0.0, 0.0);
    for i in 0..n {
        let (a, b) = (p[i], p[(i + 1) % n]);
        let len = a.dist(b);
        while out.len() < count && want <= walked + len {
            out.push(if len > 0.0 { a.lerp(b, ((want - walked) / len).clamp(0.0, 1.0)) } else { a });
            want += step;
        }
        walked += len;
    }
    out
}

/// How many times the loops wind round `q`.
fn winding(segs: &[(Vec2, Vec2)], q: Vec2) -> i32 {
    let mut w = 0;
    for (a, b) in segs {
        let side = (*b - *a).cross(q - *a);
        if a.y <= q.y {
            if b.y > q.y && side > 0.0 {
                w += 1;
            }
        } else if b.y <= q.y && side < 0.0 {
            w -= 1;
        }
    }
    w
}

/// Every crossing of two edges: per edge, where along it and which crossing.
fn crossings(segs: &[(Vec2, Vec2)], loop_of: &[(usize, usize, usize)]) -> Option<(Vec<Vec<(f64, usize)>>, Vec<Vec2>)> {
    let mut on_edge: Vec<Vec<(f64, usize)>> = vec![Vec::new(); segs.len()];
    let mut points: Vec<Vec2> = Vec::new();
    if segs.is_empty() {
        return Some((on_edge, points));
    }
    let (mut lo, mut hi, mut total) = (segs[0].0, segs[0].0, 0.0);
    for (a, b) in segs {
        lo = Vec2::new(lo.x.min(a.x).min(b.x), lo.y.min(a.y).min(b.y));
        hi = Vec2::new(hi.x.max(a.x).max(b.x), hi.y.max(a.y).max(b.y));
        total += a.dist(*b);
    }
    let size = hi - lo;
    if !(size.x.is_finite() && size.y.is_finite() && total.is_finite()) {
        return None;
    }
    let cell = (total / segs.len() as f64 * 2.0).max(size.x.max(size.y) / 1024.0).max(1e-9);
    let nx = ((size.x / cell) as usize + 1).min(1025);
    let ny = ((size.y / cell) as usize + 1).min(1025);
    let at = |v: f64, o: f64, n: usize| (((v - o) / cell).max(0.0) as usize).min(n - 1);
    let mut cells: BTreeMap<usize, Vec<u32>> = BTreeMap::new();
    for (k, (a, b)) in segs.iter().enumerate() {
        for j in at(a.y.min(b.y), lo.y, ny)..=at(a.y.max(b.y), lo.y, ny) {
            for i in at(a.x.min(b.x), lo.x, nx)..=at(a.x.max(b.x), lo.x, nx) {
                cells.entry(j * nx + i).or_default().push(k as u32);
            }
        }
    }
    let mut seen: BTreeSet<(u32, u32)> = BTreeSet::new();
    for list in cells.values() {
        for (x, &i) in list.iter().enumerate() {
            for &j in &list[x + 1..] {
                let (li, ii, ni) = loop_of[i as usize];
                let (lj, ij, nj) = loop_of[j as usize];
                // Neighbours on a loop share a point, they do not cross.
                if li == lj && (ii + 1 == ij || ij + 1 == ii || (ii == 0 && ij + 1 == nj) || (ij == 0 && ii + 1 == ni)) {
                    continue;
                }
                if !seen.insert((i, j)) {
                    continue;
                }
                let (a, b) = segs[i as usize];
                let (c, d) = segs[j as usize];
                if let Some((t, u)) = polyline::segments_intersect(a, b, c, d, 0.0) {
                    let id = points.len();
                    if id >= MAX_CROSSINGS {
                        return None;
                    }
                    points.push(a.lerp(b, t));
                    on_edge[i as usize].push((t, id));
                    on_edge[j as usize].push((u, id));
                }
            }
        }
    }
    for list in &mut on_edge {
        list.sort_by(|a, b| a.0.total_cmp(&b.0));
    }
    Some((on_edge, points))
}

/// The loops left of raw rings once their folds are cut away. A raw ring is cut at its
/// crossings and where it turns back on itself; a piece is kept when it runs forward and the
/// area on its left is wound round exactly once (so the area on its right not at all), and the
/// kept pieces are joined end to start. `None` when there are too many crossings to cut at.
pub(crate) fn unfold(raw: &[(Poly, Vec<bool>)], gap: f64) -> Option<Vec<Poly>> {
    let loops: Vec<&(Poly, Vec<bool>)> = raw.iter().filter(|(p, r)| p.len() >= 3 && r.len() == p.len()).collect();
    if loops.iter().any(|(p, _)| p.iter().any(|v| !v.is_finite())) {
        return None;
    }
    let mut segs: Vec<(Vec2, Vec2)> = Vec::new();
    let mut loop_of: Vec<(usize, usize, usize)> = Vec::new();
    for (l, (p, _)) in loops.iter().enumerate() {
        for i in 0..p.len() {
            segs.push((p[i], p[(i + 1) % p.len()]));
            loop_of.push((l, i, p.len()));
        }
    }
    let (on_edge, cross_pts) = crossings(&segs, &loop_of)?;
    let wound_once = |pts: &[Vec2]| -> bool {
        let mut best: Option<(f64, Vec2, Vec2)> = None;
        for w in pts.windows(2) {
            let len = w[0].dist(w[1]);
            if best.is_none_or(|(l, _, _)| len > l) {
                best = Some((len, w[0], w[1]));
            }
        }
        let Some((len, a, b)) = best else { return false };
        let Some(t) = (b - a).normalized() else { return false };
        let probe = a.lerp(b, 0.5) + t.perp() * (len * 1e-3).max(1e-9);
        winding(&segs, probe) == 1
    };
    let mut out: Vec<Poly> = Vec::new();
    // Open pieces: (node it starts at, node it ends at, points).
    let mut pieces: Vec<(usize, usize, Vec<Vec2>)> = Vec::new();
    let mut base = 0usize;
    for (p, reversed) in loops.iter().map(|l| (&l.0, &l.1)) {
        let n = p.len();
        // The loop's points and crossings in order: (the node to cut at, the point, whether the
        // edge leaving it is reversed). A turning point is a node of its own.
        let mut nodes: Vec<(Option<usize>, Vec2, bool)> = Vec::with_capacity(n);
        for (i, v) in p.iter().enumerate() {
            let turn = reversed[i] != reversed[(i + n - 1) % n];
            nodes.push((turn.then_some(cross_pts.len() + base + i), *v, reversed[i]));
            for (_, id) in on_edge.get(base + i).map_or(&[][..], |l| l.as_slice()) {
                if let Some(x) = cross_pts.get(*id) {
                    nodes.push((Some(*id), *x, reversed[i]));
                }
            }
        }
        base += n;
        let Some(first) = nodes.iter().position(|(id, _, _)| id.is_some()) else {
            let mut closed = p.clone();
            closed.push(p[0]);
            if !reversed[0] && wound_once(&closed) {
                out.push(p.clone());
            }
            continue;
        };
        nodes.rotate_left(first);
        let Some(&head) = nodes.first() else { continue };
        nodes.push(head);
        let mut start: Option<(usize, bool)> = None;
        let mut pts: Vec<Vec2> = Vec::new();
        for (id, v, rev) in nodes {
            pts.push(v);
            if let Some(id) = id {
                if let Some((s, back)) = start
                    && !back
                    && pts.len() >= 2
                    && wound_once(&pts)
                {
                    pieces.push((s, id, std::mem::take(&mut pts)));
                }
                start = Some((id, rev));
                pts = vec![v];
            }
        }
    }
    // Stitch the kept pieces end to start. Where nothing starts at a piece's end (a kink of a
    // point or two was cut out there), the nearest start within `gap` is joined on.
    let mut from: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (k, (s, _, _)) in pieces.iter().enumerate() {
        from.entry(*s).or_default().push(k);
    }
    let mut used = vec![false; pieces.len()];
    for k in 0..pieces.len() {
        if used[k] {
            continue;
        }
        used[k] = true;
        let home = pieces[k].0;
        let Some(&home_at) = pieces[k].2.first() else { continue };
        let mut end = pieces[k].1;
        let mut poly: Poly = pieces[k].2.clone();
        let mut closed = end == home;
        let mut bridged = false;
        for _ in 0..pieces.len() {
            if closed {
                break;
            }
            if let Some(next) = from.get(&end).and_then(|c| c.iter().copied().find(|c| !used[*c])) {
                used[next] = true;
                poly.extend(pieces[next].2.iter().skip(1));
                end = pieces[next].1;
                closed = end == home;
                continue;
            }
            let Some(&at) = poly.last() else { break };
            let near = (0..pieces.len())
                .filter(|c| !used[*c])
                .filter_map(|c| pieces[c].2.first().map(|q| (q.dist(at), c)))
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .filter(|(d, _)| *d <= gap && *d < home_at.dist(at));
            match near {
                Some((_, next)) => {
                    used[next] = true;
                    poly.extend(pieces[next].2.iter());
                    end = pieces[next].1;
                    closed = end == home;
                }
                None => {
                    bridged = home_at.dist(at) <= gap;
                    break;
                }
            }
        }
        if closed {
            poly.pop();
        }
        if (closed || bridged) && poly.len() >= 3 {
            out.push(poly);
        }
    }
    Some(out)
}
