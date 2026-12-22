//! Machining boundaries: the area, seen along the tool axis, an operation may machine. Every
//! area operation (3D roughing and finishing, multi-axis contour) cuts only inside it; the
//! cutter-location surface still keeps the tool off the part, so a boundary decides where to
//! machine, never whether the part is safe.
//!
//! A boundary is built from:
//! - a **source**: the stock's outline, the part's silhouette (its outline seen along the tool
//!   axis), the part's bounding box, the operation's selection (faces, a sketch, chains or
//!   loops), or the material earlier operations left (rest machining);
//! - a **tool containment**: the whole tool inside the boundary, its centre on it, or its edge
//!   reaching past it by the tool's radius;
//! - an **offset** that grows it (or, negative, shrinks it);
//! - **clipping** to the stock (the tool's edge may reach the stock's edge, no further) and
//!   **keep-out areas** around the setup's fixtures (clamps, vise jaws).
//!
//! `auto` (the default) chooses from what the operation is and what it has to work with:
//! roughing around a part clears a ring a tool wide outside the part's outline; wall finishing
//! (waterline, steep and shallow) runs the tool outside the outline so it can reach the walls;
//! surface finishing keeps the tool's centre on the part; a selection bounds the operation to
//! what was picked, the tool inside it when roughing. Every generated toolpath's notice says which
//! boundary was used and why.

use std::sync::OnceLock;

use serde::{Deserialize, Serialize};
use solidcore_record::{Vec2, Vec3};
use solidcraft_geom::Aabb2;
use solidcraft_geom::prelude::*;

use crate::dropcutter::DropMesh;
use crate::heightmap::HeightMap;
use crate::ops::{Context, OpKind};
use crate::polyline::{self, Poly};
use crate::tool::{Tool, ToolKind};
use crate::{CamError, Result, offset};

/// Where a boundary comes from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Source {
    /// Chosen from the operation's kind, its selection and the setup.
    #[default]
    Auto,
    /// The stock's outline.
    Stock,
    /// The part's silhouette: the outline of the setup's bodies seen along the tool axis.
    Part,
    /// The rectangle around the part.
    BoundingBox,
    /// The operation's geometry: picked faces, a sketch, chains or loops.
    Selection,
    /// Where earlier operations left material above the part (rest machining).
    Rest,
}

/// Where the tool may be relative to the boundary.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Containment {
    #[default]
    Auto,
    /// The whole tool stays inside: nothing outside the boundary is touched.
    Inside,
    /// The tool's centre stays inside: the boundary's whole area is machined.
    Center,
    /// The tool's edge reaches past the boundary by the tool's radius: its edges are machined
    /// cleanly from outside.
    Outside,
}

/// An operation's machining boundary, as stored.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Boundary {
    pub source: Source,
    pub containment: Containment,
    /// Grows the area (mm; negative shrinks it), after the containment.
    pub offset: f64,
    /// Keeps the tool within the stock's outline (its edge may reach the stock's edge).
    pub clip_to_stock: bool,
    /// Keeps the tool clear of the setup's fixtures by `fixture_clearance`.
    pub avoid_fixtures: bool,
    pub fixture_clearance: f64,
}

impl Default for Boundary {
    fn default() -> Self {
        Boundary {
            source: Source::Auto,
            containment: Containment::Auto,
            offset: 0.0,
            clip_to_stock: true,
            avoid_fixtures: true,
            fixture_clearance: 1.0,
        }
    }
}

/// What an operation does with its boundary.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    /// Clears material level by level (3D pocket, adaptive).
    Rough,
    /// Finishes walls (waterline, steep and shallow): the tool must reach them from outside.
    Walls,
    /// Finishes surfaces from above (parallel, scallop, spiral…).
    Surface,
}

impl Role {
    pub fn of(kind: &OpKind) -> Role {
        match kind {
            OpKind::Pocket3d { .. } | OpKind::Adaptive3d { .. } => Role::Rough,
            OpKind::Contour3d { .. } | OpKind::SteepShallow { .. } => Role::Walls,
            _ => Role::Surface,
        }
    }
}

/// A boundary with `auto` worked out: what will be used, and why, in a sentence.
#[derive(Clone, Debug, PartialEq)]
pub struct Plan {
    pub source: Source,
    pub containment: Containment,
    /// Extra growth on top of the containment (mm).
    pub offset: f64,
    /// Further growth in tool radii (what `auto` adds for roughing around the part).
    pub extra_radii: f64,
    pub clip_to_stock: bool,
    pub avoid_fixtures: bool,
    pub fixture_clearance: f64,
    /// The operation keeps clear of the fixtures as solids, by dropping the tool on them as on
    /// the part ([`crate::ops::Context::drop`]): only at the fixtures' own heights, so a short
    /// sprue at the part's edge leaves the stock above and below it to be cut. Otherwise the
    /// fixtures' outline is taken out of the boundary at every height.
    pub fixtures_as_solids: bool,
    pub why: String,
}

impl Plan {
    /// The plan for an operation of `kind` with boundary `b`; `has_selection`: the operation's
    /// geometry gave loops; `has_model`: the setup has bodies; `has_rest`: rest stock is known.
    pub fn new(b: &Boundary, kind: &OpKind, has_selection: bool, has_model: bool, has_rest: bool) -> Plan {
        let role = Role::of(kind);
        let mut notes: Vec<&str> = Vec::new();
        let source = match b.source {
            Source::Auto if has_selection => Source::Selection,
            Source::Auto if has_model => Source::Part,
            Source::Auto => Source::Stock,
            Source::Part | Source::BoundingBox if !has_model => {
                notes.push("the setup has no bodies, so the stock's outline stands in");
                Source::Stock
            }
            Source::Rest if !has_rest => {
                notes.push("rest material is only known with rest machining on, so the part's outline stands in");
                if has_model { Source::Part } else { Source::Stock }
            }
            s => s,
        };
        let auto = b.containment == Containment::Auto;
        let containment = match (b.containment, source, role) {
            (Containment::Auto, Source::Selection, Role::Rough) => Containment::Inside,
            (Containment::Auto, Source::Selection, _) => Containment::Center,
            (Containment::Auto, Source::Part, Role::Surface) => Containment::Center,
            (Containment::Auto, _, _) => Containment::Outside,
            (c, _, _) => c,
        };
        let why = match (source, containment) {
            (Source::Part, Containment::Outside) if role == Role::Rough && auto => {
                "roughing around the part: its outline grown so a ring a tool wide is cleared outside it, within the stock"
            }
            (Source::Part, Containment::Outside) if role == Role::Walls => {
                "finishing walls: the tool runs outside the part's outline so it reaches every wall"
            }
            (Source::Part, Containment::Center) => {
                "finishing the part: the tool's centre stays on the part's outline, so no passes run over the stock around it"
            }
            (Source::Part, _) => "the part's outline",
            (Source::Selection, Containment::Inside) => "inside the selection: the whole tool stays within what was picked",
            (Source::Selection, Containment::Center) => "the selection: the tool's centre stays within what was picked, so all of it is machined",
            (Source::Selection, _) => "the selection, the tool's edge reaching past it",
            (Source::Stock, _) => "the whole stock",
            (Source::BoundingBox, _) => "the rectangle around the part",
            (Source::Rest, _) => "where earlier operations left material",
            (Source::Auto, _) => "the stock",
        };
        let mut why = why.to_string();
        for n in notes {
            why.push_str("; ");
            why.push_str(n);
        }
        // Roughing around the part clears an extra tool radius, so the finishing tool has room.
        let extra = if auto && b.source == Source::Auto && source == Source::Part && role == Role::Rough { 1.0 } else { 0.0 };
        Plan {
            source,
            containment,
            // Input is hostile: no boundary needs to grow further than a machine's travel.
            offset: if b.offset.is_finite() { b.offset.clamp(-10_000.0, 10_000.0) } else { 0.0 },
            extra_radii: extra,
            clip_to_stock: b.clip_to_stock,
            avoid_fixtures: b.avoid_fixtures,
            fixture_clearance: if b.fixture_clearance.is_finite() { b.fixture_clearance.clamp(0.0, 1_000.0) } else { 1.0 },
            // The multi-axis contour tilts the tool and drops on the model itself.
            fixtures_as_solids: !matches!(kind, OpKind::MultiAxisContour { .. }),
            why,
        }
    }

    /// A plan with no `auto` in it: `source` with `containment`, clipped to the stock.
    pub fn fixed(source: Source, containment: Containment) -> Plan {
        Plan {
            source,
            containment,
            offset: 0.0,
            extra_radii: 0.0,
            clip_to_stock: true,
            avoid_fixtures: true,
            fixture_clearance: 1.0,
            fixtures_as_solids: true,
            why: String::new(),
        }
    }

    /// The growth beyond the containment for a tool of radius `r` (mm).
    fn growth(&self, r: f64) -> f64 {
        self.offset + self.extra_radii * r
    }
}

/// What the boundary turned out to be, for the operation's notice.
#[derive(Clone, Debug, PartialEq)]
pub struct Report {
    pub source: Source,
    pub containment: Containment,
    /// The total growth applied to the source (mm): containment and offset.
    pub grow_mm: f64,
    pub area_mm2: f64,
    pub loops: usize,
    pub clipped_to_stock: bool,
    pub fixtures_avoided: bool,
    pub why: String,
    /// Outlines the boundary is built from that had to be read on a grid ([`Outline::issue`]).
    pub on_grid: Vec<crate::notice::Issue>,
}

/// A context's boundary, worked out once.
pub type Cache = OnceLock<std::result::Result<(Vec<Poly>, Report), String>>;

fn name(s: Source) -> &'static str {
    match s {
        Source::Auto => "auto",
        Source::Stock => "stock",
        Source::Part => "part",
        Source::BoundingBox => "bounding_box",
        Source::Selection => "selection",
        Source::Rest => "rest",
    }
}

fn cname(c: Containment) -> &'static str {
    match c {
        Containment::Auto => "auto",
        Containment::Inside => "inside",
        Containment::Center => "center",
        Containment::Outside => "outside",
    }
}

impl Report {
    /// Into a notice: values, and the sentence saying which boundary and why.
    pub fn add_to(&self, notice: &mut crate::notice::Notice) {
        notice.value("boundary_source", name(self.source));
        notice.value("boundary_containment", cname(self.containment));
        notice.value("boundary_grow_mm", crate::notice::r3(self.grow_mm));
        notice.value("boundary_area_mm2", crate::notice::r3(self.area_mm2));
        let mut text = format!("boundary: {}", self.why);
        if self.fixtures_avoided {
            text.push_str("; kept clear of the fixtures");
        }
        notice.issue(crate::notice::Issue::info("boundary", text));
        for issue in &self.on_grid {
            notice.issue(issue.clone());
        }
    }
}

/// The region the tool's centre may occupy, for `ctx`.
pub fn region(ctx: &Context) -> Result<(Vec<Poly>, Report)> {
    let plan = &ctx.boundary;
    let r = ctx.tool.radius();
    let tol = ctx.tolerance;
    let mut on_grid: Vec<crate::notice::Issue> = Vec::new();
    let mut loops_of = |outline: Outline, of: &str| {
        on_grid.extend(outline.issue(of));
        outline.loops
    };
    let base: Vec<Poly> = match plan.source {
        Source::Stock | Source::Auto => ctx.stock_outline(),
        Source::Selection => ctx.geometry.loops.clone(),
        Source::Part => match ctx.model {
            Some(m) => loops_of(outline(m, None, tol)?, "the part"),
            None => ctx.stock_outline(),
        },
        Source::BoundingBox => {
            let b = ctx.model_bounds;
            if b.is_empty() { ctx.stock_outline() } else { vec![polyline::rect(Vec2::new(b.min.x, b.min.y), Vec2::new(b.max.x, b.max.y))] }
        }
        Source::Rest => match (ctx.rest, ctx.model) {
            (Some(rest), Some(m)) => rest_outline(rest, m, tol)?,
            _ => ctx.stock_outline(),
        },
    };
    if base.is_empty() && plan.source == Source::Selection {
        // Machining somewhere else instead would surprise: nothing is cut until something is picked.
        return Err(CamError::Geometry(
            "the boundary is the selection, but the operation's geometry picks nothing: pick faces or a sketch for its geometry (Use Selected in the editor)".into(),
        ));
    }
    if base.is_empty() {
        return Err(CamError::Geometry(format!("the {} boundary is empty", name(plan.source))));
    }
    let contain = match plan.containment {
        Containment::Inside => -r,
        Containment::Center | Containment::Auto => 0.0,
        Containment::Outside => r,
    };
    let grow = contain + plan.growth(r);
    let mut out = if grow.abs() > 1e-9 { offset::offset_set(&base, grow, tol)? } else { polyline::normalize_set(&base) };
    if out.is_empty() {
        return Err(CamError::Geometry(format!(
            "the boundary vanishes: {} mm of growth leaves nothing of the {} (a smaller tool, or containment center)",
            crate::notice::r3(grow),
            name(plan.source)
        )));
    }
    let mut clipped = false;
    if plan.clip_to_stock && plan.source != Source::Stock {
        let stock = offset::offset_set(&ctx.stock_outline(), r, tol)?;
        if let Some(clip) = stock.iter().find(|p| polyline::is_ccw(p)) {
            let before = polyline::set_area(&out);
            out = polyline::normalize_set(&out.iter().map(|p| clip_convex(p, clip)).filter(|p| p.len() >= 3).collect::<Vec<_>>());
            clipped = (polyline::set_area(&out) - before).abs() > tol * tol;
        }
    }
    let avoided = plan.avoid_fixtures && ctx.fixtures.is_some_and(|f| !f.is_empty());
    if avoided
        && !plan.fixtures_as_solids
        && let Some(fx) = ctx.fixtures
    {
        let keep_out = offset::offset_set(&loops_of(outline(fx, None, tol)?, "the fixtures"), r + plan.fixture_clearance, tol)?;
        if !keep_out.is_empty() {
            out = loops_of(subtract(&out, &keep_out, tol)?, "the boundary less the fixtures");
        }
    }
    if out.is_empty() {
        return Err(CamError::Geometry("the boundary is empty once clipped to the stock and kept clear of the fixtures".into()));
    }
    let report = Report {
        source: plan.source,
        containment: plan.containment,
        grow_mm: grow,
        area_mm2: polyline::set_area(&out),
        loops: out.len(),
        clipped_to_stock: clipped,
        fixtures_avoided: avoided,
        why: plan.why.clone(),
        on_grid,
    };
    Ok((out, report))
}

/// An outline, and how it was found.
#[derive(Clone, Debug, PartialEq)]
pub struct Outline {
    pub loops: Vec<Poly>,
    /// The cells (mm) of the grid it was read on, where the edges it should come from could not
    /// be followed: a feature narrower than a cell may be missing. `None` when it was traced.
    pub grid: Option<f64>,
}

impl Outline {
    /// The warning that the outline of `of` was read on a grid, if it was.
    pub fn issue(&self, of: &str) -> Option<crate::notice::Issue> {
        let cell = self.grid.filter(|_| !self.loops.is_empty())?;
        let text = format!(
            "the outline of {of} was read on a grid of {cell:.2} mm, as its own edges could not be followed: a feature narrower than that may be missing from it (pick faces or a sketch as the geometry where one matters)"
        );
        Some(crate::notice::Issue::warning("outline_grid", text))
    }
}

/// The outline of `mesh` seen along z, the whole of it ([`silhouette`]) or what lies in a
/// `band` of heights ([`section`]), with how it was found. It is traced from the mesh's own
/// edges ([`traced_outline`]), so it is as fine as the mesh at any size of part; only where that
/// disagrees with the part read on a grid ([`settled`]) is the grid's outline used.
pub fn outline(mesh: &DropMesh, band: Option<(f64, f64)>, tol: f64) -> Result<Outline> {
    let b = mesh.bounds;
    if b.is_empty() || band.is_some_and(|(z0, z1)| !(z1 > z0)) {
        return Ok(Outline { loops: Vec::new(), grid: None });
    }
    let probe = Tool::new(0, "probe", ToolKind::FlatEnd, 1e-3);
    let floor = b.min.z - 1.0;
    let join = join_of(tol);
    let Some((z0, z1)) = band else {
        let on_part = |p: Vec2| mesh.drop_z(&probe, p, floor).is_some_and(|c| c.z > floor + 0.5);
        return settled(traced_outline(faces_in_plan(mesh, true, None), join), mesh, tol, &on_part);
    };
    let roof = b.max.z + 1.0;
    let margin = tol.max(0.01);
    let in_band = |p: Vec2| {
        let Some(high) = mesh.drop_z(&probe, p, floor).map(|c| c.z) else { return false };
        let Some(low) = mesh.rise_z(&probe, p, roof) else { return false };
        high.min(z1) - low.max(z0) - margin > 0.0
    };
    let traced = traced_outline(faces_in_plan(mesh, true, Some(z0 + margin)), join)
        .zip(traced_outline(faces_in_plan(mesh, false, Some(z1 - margin)), join))
        .and_then(|(over, under)| common(&over, &under, join));
    settled(traced, mesh, tol, &in_band)
}

/// The loops of `mesh`'s [`outline`] seen along z: the outer loops of where it stands, holes
/// through it left out (a through hole is no part of the outline).
pub fn silhouette(mesh: &DropMesh, tol: f64) -> Result<Vec<Poly>> {
    Ok(outline(mesh, None, tol)?.loops)
}

/// The loops of the [`outline`] of the part's material between heights `z0` and `z1`, seen
/// along z: where the part (between its surface seen from above and from below) fills at least
/// `tol` of the band. A part narrower at that height than at its widest gets the narrower
/// outline. Traced from the mesh's own edges: where its top stands above the band's foot, and
/// where its underside lies below the band's head, and of those two what they have in common.
pub fn section(mesh: &DropMesh, z0: f64, z1: f64, tol: f64) -> Result<Vec<Poly>> {
    Ok(outline(mesh, Some((z0, z1)), tol)?.loops)
}

/// Most edges the traced outline handles, and most pairs of them it compares.
const MAX_OUTLINE_EDGES: usize = 400_000;
const MAX_OUTLINE_PAIRS: usize = 40_000_000;
/// A face whose normal rises less than this is a wall: seen from above it is a line. (Walls
/// come out of a mesher leaning a hair in or out, and would lay slivers along the outline;
/// left out, the outline is off by a wall's height times this at most.)
const WALL_LEAN: f64 = 1e-6;
/// The traced outline stands when it passes this close by the points of the grid's outline
/// (all but one in fifty, those where the grid could not find the edge), and within a cell and
/// a half of every one.
const OUTLINE_AGREES: f64 = 0.05;
/// The two are compared this finely (mm) or at the operation's tolerance, whichever is finer:
/// compared at a coarse tolerance, neither would lie as close to the edge as they must agree.
const OUTLINE_CHECK: f64 = 0.01;

/// How close two points of the mesh, or a point and an edge, count as joined in the outline. A
/// mesher lays two faces along one edge each with its own points, microns apart: left apart,
/// the outline would run into the gap between them and back out.
fn join_of(tol: f64) -> f64 {
    (tol * 2.0).clamp(2e-3, 0.02)
}

/// The outline to use: `traced` when it and the region read on a grid agree, the grid's when
/// they do not or there is none traced. `inside` says where the region is. The two agree when
/// every point of the grid's outline (each brought onto the region's edge) has the traced one
/// close by, and the region lies to the left of the traced outline and not to its right, all
/// along it ([`round_the_region`]). But for one place in fifty either way: the grid misses an
/// edge where the region is narrower than its cells, and a probe beside a short edge in a tight
/// corner reads the far side. A grid finds no feature narrower than its cells; where it has to
/// stand in, such a feature may be missed, and the outline says so.
fn settled(traced: Option<Vec<Poly>>, mesh: &DropMesh, tol: f64, inside: &(dyn Fn(Vec2) -> bool + Sync)) -> Result<Outline> {
    let b = mesh.bounds;
    let mut b2 = Aabb2::default();
    b2.add(Vec2::new(b.min.x - 1.0, b.min.y - 1.0));
    b2.add(Vec2::new(b.max.x + 1.0, b.max.y + 1.0));
    let cell = (tol * 2.0).max(0.02).max(b2.diagonal() / 1200.0);
    let fine = tol.max(1e-3);
    let check = fine.min(OUTLINE_CHECK);
    let map = HeightMap::from_fn(b2, cell, |p| if inside(p) { 1.0 } else { -1.0 })?;
    let outer = |loops: &[Poly]| -> Vec<Poly> {
        let loops = polyline::normalize_set(loops);
        let outer: Vec<Poly> = loops.iter().enumerate().filter(|(i, _)| polyline::nesting_depth(&loops, *i) == 0).map(|(_, l)| l.clone()).collect();
        polyline::normalize_set(&outer)
    };
    let slim = |loops: &[Poly], by: f64| -> Vec<Poly> { loops.iter().map(|l| polyline::simplify_closed(l, by)).filter(|l| l.len() >= 3).collect() };
    // The contour of the grid lies between the last cell inside and the first outside, and runs
    // in steps of a cell along an edge that is not square to the grid. A pass that follows the
    // outline would saw from side to side with it, so every point is brought onto the edge.
    let gridded: Vec<Poly> = outer(&map.contours(0.0)).iter().map(|l| onto_edge(l, cell, check, inside)).collect();
    let traced = traced.map(|t| outer(&slim(&t, check))).and_then(|t| round_the_region(t, (join_of(tol) * 3.0).max(0.01), inside));
    if let Some(traced) = traced {
        let near = polyline::SegmentGrid::new(&traced);
        let points = gridded.iter().map(Vec::len).sum::<usize>();
        let off = gridded.iter().flatten().filter(|p| !near.within(**p, OUTLINE_AGREES)).count();
        let far = gridded.iter().flatten().any(|p| !near.within(*p, cell * 1.5));
        if !far && off * 50 <= points {
            let loops = if fine > check { outer(&slim(&traced, fine)) } else { traced };
            return Ok(Outline { loops, grid: None });
        }
    }
    Ok(Outline { loops: outer(&slim(&gridded, fine)), grid: Some(cell) })
}

/// Those of `loops` that run round the region `inside` tells of, found by probing the region
/// itself `beside` the middle of every edge (closer in a loop narrower than that, so a thin
/// feature is judged as well as a wide one). A loop with no region to the left of most of its
/// length runs round nothing (a gap between two regions that pass within the join distance of
/// each other) and is left out, however few edges it has; the grid cannot tell it from a real
/// feature as small, which has the region on its left. `None` when the loops cannot be trusted:
/// one has no region to its left along a fiftieth of its length, more than one edge in fifty of
/// them all has none there or some to its right, or no loop is left.
fn round_the_region(loops: Vec<Poly>, beside: f64, inside: &(dyn Fn(Vec2) -> bool + Sync)) -> Option<Vec<Poly>> {
    // Each edge's loop, length, middle and the step to its left.
    let mut edges: Vec<(usize, f64, Vec2, Vec2)> = Vec::new();
    for (k, l) in loops.iter().enumerate() {
        // Half the width of a long thin loop, a quarter of a square's.
        let step = beside.min(polyline::signed_area(l).abs() / polyline::perimeter(l).max(1e-9));
        for (i, a) in l.iter().enumerate() {
            let b = l[(i + 1) % l.len()];
            if let Some(d) = (b - *a).normalized() {
                edges.push((k, a.dist(b), a.lerp(b, 0.5), Vec2::new(-d.y, d.x) * step));
            }
        }
    }
    // A probe may fall into the crack between two faces a mesher did not join: nothing lies to
    // the left only where one at half the step finds nothing either.
    let probed = crate::par::map(&edges, |(_, _, m, left)| (inside(*m + *left) || inside(*m + *left * 0.5), inside(*m - *left)));
    let mut length = vec![(0.0, 0.0); loops.len()];
    for ((k, len, _, _), (left, _)) in edges.iter().zip(&probed) {
        length[*k].0 += len;
        if !left {
            length[*k].1 += len;
        }
    }
    let round_nothing = |k: usize| length[k].1 * 2.0 > length[k].0;
    let mut wrong = 0;
    let mut kept = 0;
    for ((k, _, _, _), (left, right)) in edges.iter().zip(&probed) {
        if !round_nothing(*k) {
            kept += 1;
            wrong += usize::from(!left || *right);
        }
    }
    if wrong * 50 > kept || length.iter().any(|(all, empty)| empty * 2.0 <= *all && empty * 50.0 > *all) {
        return None;
    }
    let real: Vec<Poly> = loops.into_iter().enumerate().filter(|(k, _)| !round_nothing(*k)).map(|(_, l)| l).collect();
    (!real.is_empty()).then_some(real)
}

/// The faces of `mesh` that look up (or, `up` false, down), each as a polygon in plan that
/// runs counter-clockwise: of a face that looks up the part at or above `level`, of one that
/// looks down the part at or below it, the whole face when there is no level.
fn faces_in_plan(mesh: &DropMesh, up: bool, level: Option<f64>) -> impl Iterator<Item = ([Vec2; 4], usize)> + '_ {
    let side = if up { 1.0 } else { -1.0 };
    mesh.tris.iter().zip(&mesh.normals).filter(move |(_, n)| n.z * side > WALL_LEAN).map(move |(tri, _)| {
        let mut out = [Vec2::new(0.0, 0.0); 4];
        let mut n = 0;
        let kept = |p: Vec3| level.is_none_or(|h| (p.z - h) * side >= 0.0);
        for k in 0..3 {
            let (p, q) = (tri[k], tri[(k + 1) % 3]);
            if kept(p) && n < 4 {
                out[n] = Vec2::new(p.x, p.y);
                n += 1;
            }
            if kept(p) != kept(q)
                && n < 4
                && let Some(h) = level
            {
                // From the lower end either way round, so two faces cut their shared edge at one point.
                let (a, b) = if p.z <= q.z { (p, q) } else { (q, p) };
                let at = a.lerp(b, (h - a.z) / (b.z - a.z));
                out[n] = Vec2::new(at.x, at.y);
                n += 1;
            }
        }
        if !up {
            out[..n].reverse();
        }
        (out, n)
    })
}

/// The points of an outline's net of edges, each standing for every point given within `join`
/// of it.
struct Joined {
    join: f64,
    at: Vec<Vec2>,
    cells: std::collections::HashMap<(i64, i64), Vec<u32>>,
}

impl Joined {
    fn new(join: f64) -> Joined {
        Joined { join, at: Vec::new(), cells: std::collections::HashMap::new() }
    }

    fn id(&mut self, p: Vec2) -> u32 {
        let (i, j) = ((p.x / self.join).floor() as i64, (p.y / self.join).floor() as i64);
        for di in -1..=1 {
            for dj in -1..=1 {
                let cell = self.cells.get(&(i.saturating_add(di), j.saturating_add(dj)));
                if let Some(v) = cell.and_then(|c| c.iter().find(|v| self.at[**v as usize].dist(p) <= self.join)) {
                    return *v;
                }
            }
        }
        self.at.push(p);
        let v = (self.at.len() - 1) as u32;
        self.cells.entry((i, j)).or_default().push(v);
        v
    }

    /// `edges` cut where they cross or meet part way along, as pieces between two points that
    /// cross no other piece, each once whichever way it ran.
    fn pieces(&mut self, edges: &[(u32, u32)]) -> Option<Vec<(u32, u32)>> {
        let pieces: std::collections::BTreeSet<(u32, u32)> =
            self.pieces_of_each(edges)?.into_iter().flatten().map(|(a, b)| (a.min(b), a.max(b))).collect();
        Some(pieces.into_iter().collect())
    }

    /// The same pieces edge by edge: for every one of `edges`, its pieces in order, each
    /// running the way the edge ran.
    fn pieces_of_each(&mut self, edges: &[(u32, u32)]) -> Option<Vec<Vec<(u32, u32)>>> {
        let cuts = self.cuts(edges)?;
        let mut all = Vec::with_capacity(edges.len());
        for ((a, b), mut at) in edges.iter().copied().zip(cuts) {
            at.sort_by(|x, y| x.0.total_cmp(&y.0));
            let mut pieces = Vec::with_capacity(at.len() + 1);
            let mut from = a;
            for to in at.into_iter().map(|c| c.1).chain([b]) {
                if to != from {
                    pieces.push((from, to));
                    from = to;
                }
            }
            all.push(pieces);
        }
        Some(all)
    }

    /// For every edge, where the others cut it: at their ends that lie on it, and where two
    /// cross (a new point), as (share of the way along, point). `None` when there are more
    /// pairs to compare than [`MAX_OUTLINE_PAIRS`].
    fn cuts(&mut self, edges: &[(u32, u32)]) -> Option<Vec<Vec<(f64, u32)>>> {
        let eps = self.join;
        let ends = |pts: &[Vec2], e: usize| (pts[edges[e].0 as usize], pts[edges[e].1 as usize]);
        let min_x = |pts: &[Vec2], e: usize| {
            let (a, b) = ends(pts, e);
            a.x.min(b.x)
        };
        let mut order: Vec<usize> = (0..edges.len()).collect();
        order.sort_by(|a, b| min_x(&self.at, *a).total_cmp(&min_x(&self.at, *b)));
        let mut cuts: Vec<Vec<(f64, u32)>> = vec![Vec::new(); edges.len()];
        let mut active: Vec<usize> = Vec::new();
        let mut pairs = 0usize;
        // Where the point `v` lies along a to b, if it lies on it between its ends.
        let along = |a: Vec2, b: Vec2, v: Vec2| -> Option<f64> {
            let d = b - a;
            let len2 = d.len2();
            if len2 <= 0.0 {
                return None;
            }
            let t = (v - a).dot(d) / len2;
            (t > 0.0 && t < 1.0 && (a + d * t).dist(v) <= eps).then_some(t)
        };
        for i in order {
            let (a, b) = ends(&self.at, i);
            let (lo, hi) = (a.x.min(b.x), a.y.min(b.y)..=a.y.max(b.y));
            active.retain(|j| {
                let (c, d) = ends(&self.at, *j);
                c.x.max(d.x) >= lo - eps
            });
            pairs += active.len();
            if pairs > MAX_OUTLINE_PAIRS {
                return None;
            }
            for &j in &active {
                let (c, d) = ends(&self.at, j);
                if c.y.max(d.y) < *hi.start() - eps || c.y.min(d.y) > *hi.end() + eps {
                    continue;
                }
                let (ei, ej) = (edges[i], edges[j]);
                let mut touched = false;
                for (v, at) in [(ej.0, c), (ej.1, d)] {
                    if v != ei.0
                        && v != ei.1
                        && let Some(t) = along(a, b, at)
                    {
                        cuts[i].push((t, v));
                        touched = true;
                    }
                }
                for (v, at) in [(ei.0, a), (ei.1, b)] {
                    if v != ej.0
                        && v != ej.1
                        && let Some(t) = along(c, d, at)
                    {
                        cuts[j].push((t, v));
                        touched = true;
                    }
                }
                let shared = ei.0 == ej.0 || ei.0 == ej.1 || ei.1 == ej.0 || ei.1 == ej.1;
                if touched || shared {
                    continue;
                }
                let (d1, d2) = (b - a, d - c);
                let den = d1.cross(d2);
                if den.abs() <= 1e-18 {
                    continue;
                }
                let (t, u) = ((c - a).cross(d2) / den, (c - a).cross(d1) / den);
                let within = |t: f64, len: f64| t * len > eps && (1.0 - t) * len > eps;
                if within(t, d1.len()) && within(u, d2.len()) {
                    let v = self.id(a + d1 * t);
                    if v != ei.0 && v != ei.1 {
                        cuts[i].push((t, v));
                    }
                    if v != ej.0 && v != ej.1 {
                        cuts[j].push((u, v));
                    }
                }
            }
            active.push(i);
        }
        Some(cuts)
    }
}

/// The outline of the region `faces` cover between them (each a polygon in plan that runs
/// counter-clockwise, up to four points of the array), from their own edges: less those two
/// faces share (those lie inside the outline), the rest cut where they cross or meet part way
/// along (one face over another: an overhang, an undercut, two faces a mesher did not join
/// point to point), and then the way round the outside of the net they form. Points and edges
/// within `join` of each other are one. `None` when there is nothing to walk round, or too
/// much.
fn traced_outline(faces: impl Iterator<Item = ([Vec2; 4], usize)>, join: f64) -> Option<Vec<Poly>> {
    let mut points = Joined::new(join);
    // An edge and its reverse cancel.
    let mut count: std::collections::HashMap<(u32, u32), u32> = std::collections::HashMap::new();
    for (face, n) in faces {
        let mut v: Vec<u32> = Vec::with_capacity(4);
        for p in face.iter().take(n) {
            let id = points.id(*p);
            if v.last() != Some(&id) {
                v.push(id);
            }
        }
        if v.len() > 1 && v.first() == v.last() {
            v.pop();
        }
        if v.len() < 3 {
            continue;
        }
        for k in 0..v.len() {
            let (a, b) = (v[k], v[(k + 1) % v.len()]);
            match count.get_mut(&(b, a)) {
                Some(c) if *c > 1 => *c -= 1,
                Some(_) => {
                    count.remove(&(b, a));
                }
                None => *count.entry((a, b)).or_insert(0) += 1,
            }
        }
        if count.len() > MAX_OUTLINE_EDGES {
            return None;
        }
    }
    if count.is_empty() {
        return None;
    }
    let mut edges: Vec<(u32, u32)> = count.into_keys().collect();
    edges.sort_unstable();
    let pieces = points.pieces(&edges)?;
    outline_walk(&points.at, &pieces)
}

/// The outline of what the regions `a` and `b` have in common, each given by its outer loops:
/// their edges cut where they cross, those pieces kept that lie in or on both, and the way
/// round the outside of what is kept.
fn common(a: &[Poly], b: &[Poly], join: f64) -> Option<Vec<Poly>> {
    let mut points = Joined::new(join);
    let mut edges: std::collections::BTreeSet<(u32, u32)> = std::collections::BTreeSet::new();
    for l in a.iter().chain(b) {
        let ids: Vec<u32> = l.iter().map(|p| points.id(*p)).collect();
        for (k, v) in ids.iter().enumerate() {
            let w = ids[(k + 1) % ids.len()];
            if *v != w {
                edges.insert((*v.min(&w), *v.max(&w)));
            }
        }
    }
    if edges.len() > MAX_OUTLINE_EDGES {
        return None;
    }
    let mut pieces = points.pieces(&edges.into_iter().collect::<Vec<_>>())?;
    // Every piece is looked up in every loop.
    if pieces.len().saturating_mul(a.iter().chain(b).map(Vec::len).sum()) > MAX_OUTLINE_PAIRS.saturating_mul(10) {
        return None;
    }
    let (edge_a, edge_b) = (polyline::SegmentGrid::new(a), polyline::SegmentGrid::new(b));
    pieces.retain(|(v, w)| {
        let m = points.at[*v as usize].lerp(points.at[*w as usize], 0.5);
        (edge_a.within(m, join * 2.0) || polyline::set_contains(a, m)) && (edge_b.within(m, join * 2.0) || polyline::set_contains(b, m))
    });
    outline_walk(&points.at, &pieces)
}

/// The way round the outside of the net of `edges` (each between two of `pts`, crossing no
/// other): from its leftmost point, at every point the edge turning most to the right, back
/// along the same edge only at a dead end. One loop for each piece of the net (edges joined end
/// to end) that lies outside the loops before it, counter-clockwise.
fn outline_walk(pts: &[Vec2], edges: &[(u32, u32)]) -> Option<Vec<Poly>> {
    let mut at: Vec<Vec<u32>> = vec![Vec::new(); pts.len()];
    for (a, b) in edges {
        at[*a as usize].push(*b);
        at[*b as usize].push(*a);
    }
    let mut todo: Vec<u32> = (0..pts.len() as u32).filter(|v| !at[*v as usize].is_empty()).collect();
    todo.sort_by(|a, b| {
        let (p, q) = (pts[*a as usize], pts[*b as usize]);
        p.x.total_cmp(&q.x).then(p.y.total_cmp(&q.y))
    });
    let mut done = vec![false; pts.len()];
    let mut loops: Vec<Poly> = Vec::new();
    for start in todo {
        if done[start as usize] {
            continue;
        }
        // `start` is the leftmost point of a piece of the net not met before: all of the piece
        // is marked, so it is walked round once, from a point that lies on its outside.
        done[start as usize] = true;
        let mut reach = vec![start];
        while let Some(v) = reach.pop() {
            for w in &at[v as usize] {
                if !std::mem::replace(&mut done[*w as usize], true) {
                    reach.push(*w);
                }
            }
        }
        if loops.iter().any(|l| polyline::contains(l, pts[start as usize])) {
            continue;
        }
        // Onward from `v`, having come along `dir` from `back`.
        let next = |v: u32, back: Option<u32>, dir: Vec2| -> Option<u32> {
            let turn = |w: &u32| {
                let d = pts[*w as usize] - pts[v as usize];
                dir.cross(d).atan2(dir.dot(d))
            };
            let on = at[v as usize].iter().copied().filter(|w| Some(*w) != back).min_by(|x, y| turn(x).total_cmp(&turn(y)));
            on.or(back)
        };
        let Some(first) = next(start, None, Vec2::new(0.0, -1.0)) else { continue };
        let mut ring: Vec<u32> = vec![start];
        let (mut from, mut v) = (start, first);
        let mut closed = false;
        for _ in 0..edges.len() * 2 + 2 {
            let Some(w) = next(v, Some(from), pts[v as usize] - pts[from as usize]) else { break };
            if v == start && w == first {
                closed = true;
                break;
            }
            ring.push(v);
            (from, v) = (v, w);
        }
        if !closed {
            continue;
        }
        // A dead end walked out and back leaves a spur of no width: taken off.
        let mut flat: Vec<u32> = Vec::with_capacity(ring.len());
        for v in ring {
            if flat.len() >= 2 && flat[flat.len() - 2] == v {
                flat.pop();
            } else if flat.last() != Some(&v) {
                flat.push(v);
            }
        }
        while flat.len() >= 3 && flat[flat.len() - 2] == flat[0] {
            flat.pop();
            flat.remove(0);
        }
        if flat.len() >= 3 {
            let ring: Poly = flat.iter().map(|v| pts[*v as usize]).collect();
            if polyline::signed_area(&ring) > 0.0 {
                loops.push(ring);
            }
        }
    }
    (!loops.is_empty()).then_some(loops)
}

/// The closed contour `l`, traced on a grid of `cell`, with every point moved square to the
/// contour onto the edge of where `on_part` holds, to within `tol`. A point with the same answer
/// on both sides of it (a feature narrower than the grid resolves) stays where it is.
fn onto_edge(l: &[Vec2], cell: f64, tol: f64, on_part: &(dyn Fn(Vec2) -> bool + Sync)) -> Poly {
    let n = l.len();
    if n < 3 {
        return l.to_vec();
    }
    // The contour's direction is read over a few cells, past its own steps.
    let k = 3.min((n - 1) / 2).max(1);
    let items: Vec<(Vec2, Vec2)> =
        (0..n).map(|i| (l[i], (l[(i + k) % n] - l[(i + n - k) % n]).normalized().map_or(Vec2::new(0.0, 0.0), |t| t.perp()))).collect();
    crate::par::map(&items, |(p, across)| {
        if across.len2() == 0.0 {
            return *p;
        }
        for reach in [cell * 1.5, cell * 0.75] {
            let (mut a, mut b) = (*p - *across * reach, *p + *across * reach);
            let side = on_part(a);
            if side == on_part(b) {
                continue;
            }
            while a.dist(b) > tol {
                let m = a.lerp(b, 0.5);
                if on_part(m) == side {
                    a = m;
                } else {
                    b = m;
                }
            }
            return a.lerp(b, 0.5);
        }
        *p
    })
}

/// Where the rest stock stands above the part by more than the tolerance. The rest stock is
/// known at the points of its own grid and no finer, so this outline is read on that grid; but
/// the part is known exactly, so where the outline crosses from one point of the grid to the
/// next it is put where the stock (taken as running straight between the two) meets the part
/// itself: along a wall of the part the outline follows the wall, not the grid's steps, and is
/// as fine as the tolerance. Where the rest stock itself ends, on no wall, it is thinned out to
/// half a cell: how it runs between the points of the grid is not known, only its steps are.
pub(crate) fn rest_outline(rest: &HeightMap, model: &DropMesh, tol: f64) -> Result<Vec<Poly>> {
    let probe = Tool::new(0, "probe", ToolKind::FlatEnd, 1e-3);
    let margin = tol.max(0.05);
    let mut field = HeightMap { origin: rest.origin, cell: rest.cell, nx: rest.nx, ny: rest.ny, z: vec![-1.0; rest.z.len()] };
    let floor = model.bounds.min.z - 1.0;
    let part = |p: Vec2| model.drop_z(&probe, p, floor).map_or(floor, |c| c.z);
    field.fill(|i, j, p, old| {
        let Some(top) = rest.get(i, j).filter(|z| z.is_finite()) else { return old };
        top - part(p) - margin
    });
    let fine = tol.max(1e-3);
    // A point of the contour lies on the line between two neighbouring points of the grid. With
    // it, whether it is the part that ends the rest stock there (it rises more than the stock
    // falls).
    let on_part_edge = |p: &Vec2| -> (Vec2, bool) {
        let (fx, fy) = ((p.x - rest.origin.x) / rest.cell, (p.y - rest.origin.y) / rest.cell);
        let (on_x, on_y) = ((fx - fx.round()).abs() < 1e-6, (fy - fy.round()).abs() < 1e-6);
        if on_x == on_y || fx < 0.0 || fy < 0.0 {
            return (*p, false);
        }
        let (i0, j0, i1, j1) = if on_x {
            (fx.round() as usize, fy.floor() as usize, fx.round() as usize, fy.floor() as usize + 1)
        } else {
            (fx.floor() as usize, fy.round() as usize, fx.floor() as usize + 1, fy.round() as usize)
        };
        let (Some(za), Some(zb)) = (rest.get(i0, j0).filter(|z| z.is_finite()), rest.get(i1, j1).filter(|z| z.is_finite())) else {
            return (*p, false);
        };
        let (pa, pb) = (rest.point(i0, j0), rest.point(i1, j1));
        let above = |t: f64| za + (zb - za) * t - part(pa.lerp(pb, t)) - margin > 0.0;
        let (mut a, mut b) = (0.0, 1.0);
        let side = above(a);
        if side == above(b) {
            return (*p, false);
        }
        while (b - a) * rest.cell > fine {
            let m = (a + b) * 0.5;
            if above(m) == side {
                a = m;
            } else {
                b = m;
            }
        }
        (pa.lerp(pb, (a + b) * 0.5), (part(pa) - part(pb)).abs() > (za - zb).abs())
    };
    let loops: Vec<Poly> =
        field.contours(0.0).iter().map(|l| thinned(&crate::par::map(l, on_part_edge), fine, rest.cell * 0.5)).filter(|l| l.len() >= 3).collect();
    Ok(polyline::normalize_set(&loops))
}

/// The closed contour `l` simplified to within `fine` where its points are marked and `coarse`
/// where they are not, stretch by stretch.
fn thinned(l: &[(Vec2, bool)], fine: f64, coarse: f64) -> Poly {
    let n = l.len();
    let by = |marked: bool| if marked { fine } else { coarse };
    let Some(first) = (0..n).find(|i| l[*i].1 != l[(i + n - 1) % n].1) else {
        let all: Poly = l.iter().map(|p| p.0).collect();
        return polyline::simplify_closed(&all, by(l.first().is_some_and(|p| p.1)));
    };
    let mut out: Poly = Vec::new();
    let mut from = 0;
    while from < n {
        let marked = l[(first + from) % n].1;
        let mut to = from + 1;
        while to < n && l[(first + to) % n].1 == marked {
            to += 1;
        }
        // Up to the first point of the next stretch, which that one adds.
        let stretch: Vec<Vec2> = (from..=to).map(|i| l[(first + i) % n].0).collect();
        let kept = polyline::simplify_open(&stretch, by(marked));
        out.extend_from_slice(&kept[..kept.len().saturating_sub(1)]);
        from = to;
    }
    out
}

/// `subject` clipped to the convex, counter-clockwise polygon `clip` (Sutherland–Hodgman).
pub fn clip_convex(subject: &[Vec2], clip: &[Vec2]) -> Poly {
    let mut out: Vec<Vec2> = subject.to_vec();
    let n = clip.len();
    for k in 0..n {
        if out.is_empty() {
            break;
        }
        let (a, b) = (clip[k], clip[(k + 1) % n]);
        let inside = |p: Vec2| (b - a).cross(p - a) >= 0.0;
        let input = std::mem::take(&mut out);
        let m = input.len();
        for i in 0..m {
            let cur = input[i];
            let prev = input[(i + m - 1) % m];
            let (ci, pi) = (inside(cur), inside(prev));
            if ci != pi {
                let d = cur - prev;
                let denom = (b - a).cross(d);
                if denom.abs() > 1e-15 {
                    let t = (b - a).cross(a - prev) / denom;
                    out.push(prev + d * t);
                }
            }
            if ci {
                out.push(cur);
            }
        }
    }
    out
}

/// `a` with `b` taken away, both regions given by their loops. Worked out on the loops' own
/// edges ([`subtract_traced`]), so what is left of `a` keeps its edges as they were and gets
/// those of `b` where `b` took a bite; only for loops that cannot be followed is it sampled on
/// a grid ([`subtract_on_grid`]).
pub fn subtract(a: &[Poly], b: &[Poly], tol: f64) -> Result<Outline> {
    match subtract_traced(a, b, join_of(tol)) {
        Some(loops) => Ok(Outline { loops, grid: None }),
        None => subtract_on_grid(a, b, tol),
    }
}

/// `a` with `b` taken away, from their edges: all of them cut where they cross or meet, then
/// kept are the pieces of `a`'s edge that lie outside `b` and the pieces of `b`'s edge that lie
/// inside `a` (those turned round, so what is left lies to the left of every piece), and the
/// kept pieces followed end to end into loops. Where the two run along the same line, the piece
/// stays when they lie on opposite sides of it. `None` when the pieces do not close into loops,
/// or there are too many.
fn subtract_traced(a: &[Poly], b: &[Poly], join: f64) -> Option<Vec<Poly>> {
    let (a, b) = (polyline::normalize_set(a), polyline::normalize_set(b));
    if a.is_empty() || b.is_empty() {
        return Some(a);
    }
    let mut points = Joined::new(join);
    let mut edges: Vec<(u32, u32)> = Vec::new();
    let mut of_a = 0;
    for (k, set) in [&a, &b].into_iter().enumerate() {
        for l in set {
            let ids: Vec<u32> = l.iter().map(|p| points.id(*p)).collect();
            for (i, v) in ids.iter().enumerate() {
                let w = ids[(i + 1) % ids.len()];
                if *v != w {
                    edges.push((*v, w));
                }
            }
        }
        if k == 0 {
            of_a = edges.len();
        }
    }
    let count = a.iter().chain(&b).map(Vec::len).sum::<usize>();
    if edges.len() > MAX_OUTLINE_EDGES {
        return None;
    }
    let each = points.pieces_of_each(&edges)?;
    if each.iter().map(Vec::len).sum::<usize>().saturating_mul(count) > MAX_OUTLINE_PAIRS.saturating_mul(10) {
        return None;
    }
    let set_of = |from: &[Vec<(u32, u32)>]| -> std::collections::BTreeSet<(u32, u32)> { from.iter().flatten().copied().collect() };
    let (pa, pb) = (set_of(&each[..of_a]), set_of(&each[of_a..]));
    let middle = |v: u32, w: u32| points.at[v as usize].lerp(points.at[w as usize], 0.5);
    // What is left lies to the left of every piece kept.
    let mut kept: Vec<(u32, u32)> = Vec::new();
    for &(v, w) in &pa {
        let stays = if pb.contains(&(v, w)) { false } else { pb.contains(&(w, v)) || !polyline::set_contains(&b, middle(v, w)) };
        if stays {
            kept.push((v, w));
        }
    }
    for &(v, w) in &pb {
        if !pa.contains(&(v, w)) && !pa.contains(&(w, v)) && polyline::set_contains(&a, middle(v, w)) {
            kept.push((w, v));
        }
    }
    let mut out: Vec<Vec<usize>> = vec![Vec::new(); points.at.len()];
    for (k, (v, _)) in kept.iter().enumerate() {
        out[*v as usize].push(k);
    }
    let mut used = vec![false; kept.len()];
    let mut loops: Vec<Poly> = Vec::new();
    for first in 0..kept.len() {
        if used[first] {
            continue;
        }
        let start = kept[first].0;
        let mut ring: Vec<u32> = Vec::new();
        let mut k = first;
        loop {
            used[k] = true;
            let (v, w) = kept[k];
            ring.push(v);
            if w == start {
                break;
            }
            // Onward by the sharpest turn to the left, which keeps two loops that touch at a
            // point two loops.
            let dir = points.at[w as usize] - points.at[v as usize];
            let turn = |n: &usize| {
                let d = points.at[kept[*n].1 as usize] - points.at[w as usize];
                dir.cross(d).atan2(dir.dot(d))
            };
            k = out[w as usize].iter().copied().filter(|n| !used[*n]).max_by(|x, y| turn(x).total_cmp(&turn(y)))?;
        }
        if ring.len() >= 3 {
            loops.push(ring.iter().map(|v| points.at[*v as usize]).collect());
        }
    }
    let left = polyline::normalize_set(&loops);
    // Taking away leaves no more than there was.
    (polyline::set_area(&left) <= polyline::set_area(&a) + join * count as f64).then_some(left)
}

/// `a` with `b` taken away, sampled on a grid finer than the tolerance allows (at most about
/// four million cells): each row's spans are exact, the outline between rows is interpolated.
fn subtract_on_grid(a: &[Poly], b: &[Poly], tol: f64) -> Result<Outline> {
    let ba = polyline::bounds_of(a);
    if ba.is_empty() {
        return Ok(Outline { loops: Vec::new(), grid: None });
    }
    let size = ba.size();
    let mut cell = (tol * 2.0).max(0.02);
    while (size.x / cell + 4.0) * (size.y / cell + 4.0) > 4_000_000.0 {
        cell *= 1.5;
    }
    let bounds = ba.inflated(cell * 2.0);
    let mut field = HeightMap::new(bounds, cell, -1.0)?;
    for j in 0..field.ny {
        let y = field.point(0, j).y;
        let sa = polyline::scanline(a, y);
        let sb = polyline::scanline(b, y);
        for i in 0..field.nx {
            let x = field.point(i, j).x;
            let da = span_distance(&sa, x);
            let db = span_distance(&sb, x);
            field.set(i, j, da.min(-db));
        }
    }
    let loops: Vec<Poly> = field.contours(0.0).iter().map(|l| polyline::simplify_closed(l, cell * 0.5)).filter(|l| l.len() >= 3).collect();
    Ok(Outline { loops: polyline::normalize_set(&loops), grid: Some(cell) })
}

/// Signed distance along x from `x` to the edge of `spans`: positive inside a span.
fn span_distance(spans: &[(f64, f64)], x: f64) -> f64 {
    let mut best = f64::INFINITY;
    let mut inside = false;
    for (lo, hi) in spans {
        if x >= *lo && x <= *hi {
            inside = true;
        }
        best = best.min((x - lo).abs()).min((x - hi).abs());
    }
    let d = if best.is_finite() { best } else { 1.0e6 };
    if inside { d } else { -d }
}
