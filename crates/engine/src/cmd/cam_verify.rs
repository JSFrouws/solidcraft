//! `cam.verify`: the part the generated toolpaths make, after the last setup, against the body
//! it should be ([`cam::verify`]); the same check guards `cam.post`.

use std::collections::BTreeMap;
use std::sync::Arc;

use serde_json::{Value, json};
use solidcore_record::Vec3;
use solidcraft_cam as cam;
use solidcraft_cam::notice::{Issue, Notice, r3};
use solidcraft_cam::ops::OpKind;
use solidcraft_cam::setup::Setup;
use solidcraft_cam::verify::{Finding, VerifyOp, VerifyReport};
use solidcraft_geom::Mesh;
use solidcraft_geom::prelude::*;

use super::CommandSpec;
use super::cam::{Generated, engine_err, is_stale, previous_setup, setup_meshes, stock_shape};
use crate::params::{bad, bool_};
use crate::schema::cam_verify::{CamVerify, CamVerifyParams, VerifyRegion, VerifyResult};
use crate::schema::{TypedContract, output_schema_for};
use crate::{EngineError, Result, Session};

const CONTRACT: TypedContract<CamVerifyParams> = TypedContract::new();

pub static COMMANDS: &[CommandSpec] = &[CommandSpec::new("cam.verify", "Verify Part", crate::checked!("cam.verify", verify))
    .at("MANUFACTURE", "TOOLPATHS")
    .icon("interference")
    .noundo()
    .contract(&CONTRACT)
    .output(output_schema_for::<CamVerify>)
    .params(
        "setup?: id (default the last setup, with the setups its stock comes from); tolerance? (mm, 0.1); min_area? (mm², 1); cell? (mm, 0.25); show?: bool (default true: colours the part by how far it is off; cam.simulate.hide clears it): compares the part the toolpaths make with the body. Returns result: pass | fail | not_checked (an operation could not be followed) | out_of_date (toolpaths missing or stale), and regions: [{finding: untouched | cut_short | corner | overcut | outside_stock | tab | stock_to_leave | into_model | not_checked, wrong, deviation_mm (+ left, - cut away), area_mm2, at, min, max, body, faces, operation}]. cam.post runs the same check and refuses a part that fails or is out of date unless allow_unverified: true",
    )];

/// The tolerance `cam.post` checks to, and the default of `cam.verify` (mm).
const TOLERANCE: f64 = 0.1;
/// Most patches drawn; a bigger check draws fewer, larger ones.
const MAX_PATCHES: usize = 200_000;

/// How a patch of the checked part is coloured.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Shade {
    /// Material left: a little, more than 0.5 mm, more than 2 mm.
    LeftLittle,
    Left,
    LeftMuch,
    /// Cut into the body: a little, more than 0.5 mm.
    OverLittle,
    Over,
    /// Tabs, stock to leave, threads and engravings.
    OnPurpose,
    NotChecked,
}

impl Shade {
    fn of(deviation: f64, finding: Finding) -> Shade {
        match finding {
            Finding::Tab | Finding::StockToLeave | Finding::IntoModel => Shade::OnPurpose,
            Finding::NotChecked => Shade::NotChecked,
            _ if deviation < -0.5 => Shade::Over,
            _ if deviation < 0.0 => Shade::OverLittle,
            _ if deviation > 2.0 => Shade::LeftMuch,
            _ if deviation > 0.5 => Shade::Left,
            _ => Shade::LeftLittle,
        }
    }
}

/// The checked part, for the view: drawn in place of its bodies.
pub struct CheckShown {
    /// The bodies, and their meshes in design coordinates.
    pub bodies: Vec<(String, Arc<Mesh>)>,
    /// The patches that are off, by shade.
    pub patches: Vec<(Shade, Mesh)>,
    pub reply: CamVerify,
    stamp: Stamp,
}

/// What a check depends on, cheap enough to compare every frame: the geometry and each
/// generated operation. A change to a tool, a setup or an operation drops its toolpath.
type Stamp = (u64, Vec<(u64, u64, bool)>);

fn stamp(s: &Session) -> Stamp {
    let ops = s
        .doc
        .manufacture
        .setups
        .iter()
        .flat_map(|st| &st.operations)
        .map(|o| (o.id, s.cam.operations.get(&o.id).map_or(0, |g| g.generation), o.enabled))
        .collect();
    (s.geometry_revision, ops)
}

/// The check to draw: the last one shown, while nothing it was made from has changed.
pub fn shown(s: &Session) -> Option<&Arc<CheckShown>> {
    s.cam.check.as_ref().filter(|c| c.stamp == stamp(s))
}

/// The bodies the view leaves out, because a simulation or a check is drawn in their place.
pub fn stood_in_for(s: &Session) -> Vec<String> {
    let mut out: Vec<String> = s.cam.preview.as_ref().filter(|p| p.hide_model).map(|p| p.bodies.clone()).unwrap_or_default();
    if let Some(c) = shown(s) {
        out.extend(c.bodies.iter().map(|b| b.0.clone()));
    }
    out
}

/// The setups that end in `last`, first to last, following the stock back.
fn chain_to(s: &Session, last: &Setup) -> Result<Vec<Setup>> {
    let mut out = vec![last.clone()];
    while let Some(first) = out.last() {
        let Some(prev) = previous_setup(s, first)? else { break };
        if out.len() > 64 {
            return Err(EngineError::Other("setups take their stock from each other in a loop".into()));
        }
        out.push(prev.clone());
    }
    out.reverse();
    Ok(out)
}

struct Checked {
    reply: CamVerify,
    report: VerifyReport,
    bodies: Vec<(String, Arc<Mesh>)>,
}

fn check(s: &Session, cmd: &str, chain: &[Setup], tol: f64, cell: Option<f64>, min_area: f64) -> Result<Checked> {
    let (Some(first), Some(last)) = (chain.first(), chain.last()) else { return Err(bad(cmd, "no setup to check")) };
    let mut bodies: BTreeMap<String, Arc<Mesh>> = BTreeMap::new();
    for st in chain {
        bodies.extend(setup_meshes(s, st, tol * 0.25, false)?);
    }
    let bodies: Vec<(String, Arc<Mesh>)> = bodies.into_iter().collect();
    if bodies.is_empty() {
        return Err(bad(cmd, "the setups have no bodies to check against"));
    }
    let stock = stock_shape(s, first).map_err(|e| bad(cmd, e.to_string()))?;
    let (mut missing, mut stale) = (Vec::new(), Vec::new());
    let mut held: Vec<(&Setup, &cam::Operation, Arc<Generated>, &cam::Tool)> = Vec::new();
    for st in chain {
        for op in st.operations.iter().filter(|o| o.enabled) {
            let Some(g) = s.cam.operations.get(&op.id) else {
                missing.push(op.id);
                continue;
            };
            if is_stale(s, st, op.id, g) {
                stale.push(op.id);
            }
            let tool = s.doc.manufacture.tools.get(op.tool).ok_or_else(|| bad(cmd, format!("operation {} uses a missing tool", op.id)))?;
            held.push((st, op, g.clone(), tool));
        }
    }
    let ops: Vec<VerifyOp> = held
        .iter()
        .map(|(st, op, g, tool)| VerifyOp {
            id: op.id,
            name: &op.name,
            tool,
            toolpath: &g.toolpath,
            wcs: st.wcs,
            leave: op.stock_to_leave_radial.max(op.stock_to_leave_axial).max(0.0),
            tab_height: match op.kind {
                OpKind::Contour2d { tabs, tab_height, .. } if tabs > 0 => Some(tab_height),
                _ => None,
            },
            // A chamfer milled on an edge the model leaves sharp is on purpose too.
            into_model: op.kind.cuts_into_model() || matches!(op.kind, OpKind::Chamfer2d { .. }),
            // A rotary axis turns the part under these, whatever their moves say.
            turns: op.kind.axes() == 4,
        })
        .collect();
    let report = cam::verify::verify(&ops, &stock, &first.wcs, &bodies, tol, cell, min_area).map_err(|e| engine_err(cmd, e))?;
    // What generating found about how the tools go in: the part may come out right, the tool not.
    let entries: Vec<(&str, &Issue)> =
        held.iter().flat_map(|(_, op, g, _)| g.notice.issues.iter().filter(|i| bad_entry(i)).map(|i| (op.name.as_str(), i))).collect();
    let result = if !missing.is_empty() || !stale.is_empty() {
        VerifyResult::OutOfDate
    } else if report.is_wrong() || !entries.is_empty() {
        VerifyResult::Fail
    } else if !report.not_followed.is_empty() {
        VerifyResult::NotChecked
    } else {
        VerifyResult::Pass
    };
    let notice = notice(s, &report, result, chain, last, &missing, &stale, &held, &entries, tol);
    let v3 = |p: Vec3| [r3(p.x), r3(p.y), r3(p.z)];
    let reply = CamVerify {
        result,
        setups: chain.iter().map(|x| x.id).collect(),
        tolerance_mm: tol,
        cell_mm: r3(report.cell_mm),
        directions: report.directions,
        area_mm2: r3(report.area_mm2),
        good_area_mm2: r3(report.good_area_mm2),
        max_left_mm: r3(report.max_left_mm),
        max_overcut_mm: r3(report.max_overcut_mm),
        regions: report
            .regions
            .iter()
            .map(|r| VerifyRegion {
                finding: code(r.finding).into(),
                wrong: r.finding.is_wrong(),
                deviation_mm: r3(r.deviation_mm),
                area_mm2: r3(r.area_mm2),
                at: v3(r.at),
                min: v3(r.min),
                max: v3(r.max),
                body: r.body.clone(),
                faces: r.faces.clone(),
                operation: r.operation,
            })
            .collect(),
        region_count: report.region_count,
        small_area_mm2: r3(report.small_area_mm2),
        gouge_moves: report.gouge_moves,
        not_followed: report.not_followed.clone(),
        missing,
        stale,
        notice: notice.to_json(),
        param_warnings: Vec::new(),
    };
    Ok(Checked { reply, report, bodies })
}

fn code(f: Finding) -> &'static str {
    match f {
        Finding::Untouched => "untouched",
        Finding::CutShort => "cut_short",
        Finding::Corner => "corner",
        Finding::Overcut => "overcut",
        Finding::OutsideStock => "outside_stock",
        Finding::Tab => "tab",
        Finding::StockToLeave => "stock_to_leave",
        Finding::IntoModel => "into_model",
        Finding::NotChecked => "not_checked",
    }
}

fn says(f: Finding) -> &'static str {
    match f {
        Finding::Untouched => "material left where no tool has been",
        Finding::CutShort => "material left where a cut stopped short",
        Finding::Corner => "material left in corners too tight for the smallest tool",
        Finding::Overcut => "cut into the body",
        Finding::OutsideStock => "the body reaches outside the stock",
        Finding::Tab => "tabs still to cut off",
        Finding::StockToLeave => "stock left as the operation asks",
        Finding::IntoModel => "a thread, chamfer or engraving cut into the body on purpose",
        Finding::NotChecked => "not checked: an operation that could not be followed may have cut it",
    }
}

#[allow(clippy::too_many_arguments)]
fn notice(
    s: &Session,
    rep: &VerifyReport,
    result: VerifyResult,
    chain: &[Setup],
    last: &Setup,
    missing: &[u64],
    stale: &[u64],
    held: &[(&Setup, &cam::Operation, Arc<Generated>, &cam::Tool)],
    entries: &[(&str, &Issue)],
    tol: f64,
) -> Notice {
    let wrong = rep.regions.iter().filter(|r| r.finding.is_wrong()).count();
    let mut n = Notice::new(match result {
        VerifyResult::Pass => format!("pass: the part matches the body within {tol} mm"),
        VerifyResult::Fail => {
            let mut why = Vec::new();
            if wrong > 0 {
                why.push(format!("{wrong} place(s) off by more than {tol} mm"));
            }
            if rep.gouge_moves > 0 {
                why.push(format!("{} move(s) cut into the body", rep.gouge_moves));
            }
            if !entries.is_empty() {
                why.push(format!("{} operation(s) drill with a tool that does not cut at its centre", entries.len()));
            }
            format!("fail: {}", why.join(", "))
        }
        VerifyResult::NotChecked => {
            format!("not checked: {} operation(s) could not be followed, so the part may or may not be right", rep.not_followed.len())
        }
        VerifyResult::OutOfDate => {
            format!("out of date: {} operation(s) have no toolpath and {} changed since they were generated", missing.len(), stale.len())
        }
    });
    let regenerate = json!({"command": "cam.generate"});
    if !missing.is_empty() {
        n.issue(Issue::error("not_generated", format!("{} operation(s) have no toolpath yet", missing.len())).suggest(regenerate.clone()));
    }
    if !stale.is_empty() {
        n.issue(
            Issue::error("stale", format!("{} operation(s) changed since they were generated; the check shows their old cuts", stale.len()))
                .suggest(regenerate),
        );
    }
    for (name, i) in entries {
        n.issue(Issue { message: format!("{name}: {}", i.message), ..(*i).clone() });
    }
    // One issue for each finding, with its worst place.
    let mut by: BTreeMap<Finding, (usize, f64, &cam::verify::Region)> = BTreeMap::new();
    for r in &rep.regions {
        let e = by.entry(r.finding).or_insert((0, 0.0, r));
        e.0 += 1;
        e.1 += r.area_mm2;
        if r.deviation_mm.abs() > e.2.deviation_mm.abs() {
            e.2 = r;
        }
    }
    for (f, (count, area, worst)) in by {
        let p = worst.at;
        let text = format!(
            "{}: {count} place(s), {:.1} mm², up to {:.2} mm at ({:.1}, {:.1}, {:.1})",
            says(f),
            area,
            worst.deviation_mm.abs(),
            p.x,
            p.y,
            p.z
        );
        n.issue(match f {
            _ if f.is_wrong() => Issue::error(code(f), text),
            Finding::NotChecked => Issue::warning(code(f), text),
            _ => Issue::info(code(f), text),
        });
    }
    if let Some(w) = rep.gouge_move_worst {
        n.issue(Issue::error(
            "gouge_move",
            format!(
                "{} move(s) take a tool into the body, {:.2} mm at the worst (operation {}, move {})",
                rep.gouge_moves,
                w.depth_mm,
                w.operation.unwrap_or(0),
                w.move_index
            ),
        ));
    }
    if !rep.not_followed.is_empty() {
        n.issue(Issue::warning(
            "not_followed",
            format!(
                "{} operation(s) turn the tool or the part as they cut, or use a laser; the check can't follow them: {}",
                rep.not_followed.len(),
                rep.not_followed.iter().map(u64::to_string).collect::<Vec<_>>().join(", ")
            ),
        ));
    }
    // What was not checked, so a pass is not read as more than it is.
    let bare: std::collections::BTreeSet<&str> = held.iter().filter(|h| holder_unknown(h.3)).map(|h| h.3.name.as_str()).collect();
    if !bare.is_empty() {
        n.issue(holder_issue(&bare));
    }
    let others: Vec<&str> = s.doc.manufacture.setups.iter().filter(|x| !chain.iter().any(|c| c.id == x.id)).map(|x| x.name.as_str()).collect();
    if !others.is_empty() {
        n.issue(Issue::warning(
            "setups_left_out",
            format!("only `{}` and the setups its stock comes from were checked, not: {}. A setup that goes on with the same workpiece needs stock from_setup", last.name, others.join(", ")),
        ));
    }
    if rep.small_area_mm2 > 0.0 {
        n.issue(Issue::info("small_places", format!("{:.2} mm² more is off in places too small to list", rep.small_area_mm2)));
    }
    n.issue(Issue::info("wall_resolution", format!("material thinner than about {:.2} mm left on vertical walls is not seen", rep.cell_mm)));
    n
}

/// Whether an operation's issue is a tool going straight down into material it cannot cut that way.
fn bad_entry(i: &Issue) -> bool {
    i.severity == cam::Severity::Error && [cam::ops::NOT_CENTER_CUTTING, cam::ops::PLUNGE_INTO_SOLID].contains(&i.code.as_str())
}

/// Whether a collision of the tool's holder can't be checked: its size was never given.
pub(super) fn holder_unknown(t: &cam::Tool) -> bool {
    !t.is_laser() && (t.holder_diameter <= 0.0 || t.overall_length <= t.flute_length)
}

pub(super) fn holder_issue(names: &std::collections::BTreeSet<&str>) -> Issue {
    let names: Vec<&str> = names.iter().copied().collect();
    Issue::warning(
        "holder_not_checked",
        format!("collisions of the tool holder are not checked for {}: no holder_diameter, or no overall_length past the flutes", names.join(", ")),
    )
    .suggest(json!({"command": "cam.tool.set", "set": ["holder_diameter", "overall_length"]}))
}

/// The optional number `k`, which must lie within `lo..=hi`.
fn within(p: &Value, k: &str, lo: f64, hi: f64) -> Result<Option<f64>> {
    match p.get(k) {
        None | Some(Value::Null) => Ok(None),
        Some(v) => match v.as_f64().filter(|x| (lo..=hi).contains(x)) {
            Some(x) => Ok(Some(x)),
            None => Err(bad("cam.verify", format!("`{k}` must be a number from {lo} to {hi}"))),
        },
    }
}

fn verify(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.verify";
    let tol = within(p, "tolerance", 0.01, 5.0)?.unwrap_or(TOLERANCE);
    let min_area = within(p, "min_area", 0.0, 1e6)?.unwrap_or(1.0);
    let cell = within(p, "cell", 0.02, 5.0)?;
    let setups = &s.doc.manufacture.setups;
    let last = match p.get("setup") {
        None | Some(Value::Null) => setups.last().ok_or_else(|| bad(cmd, "no setup yet: cam.setup.create first"))?,
        Some(v) => {
            let id = v.as_u64().ok_or_else(|| bad(cmd, "`setup` must be an id"))?;
            s.doc.manufacture.setup(id).ok_or_else(|| bad(cmd, format!("no setup {id}")))?
        }
    };
    let chain = chain_to(s, last)?;
    if !chain.iter().any(|st| st.operations.iter().any(|o| o.enabled)) {
        return Err(bad(cmd, "nothing to check: the setups have no enabled operation"));
    }
    let c = check(s, cmd, &chain, tol, cell, min_area)?;
    let out = serde_json::to_value(&c.reply).map_err(|e| EngineError::Other(e.to_string()))?;
    let shown = Arc::new(CheckShown { patches: patches(&c.report, &c.bodies), bodies: c.bodies, reply: c.reply, stamp: stamp(s) });
    if bool_(p, "show").unwrap_or(true) {
        s.cam.preview = None;
        s.cam.simulator = None;
        s.cam.check = Some(shown);
    }
    Ok(out)
}

/// The points that are off as squares just over the surface, one mesh for each shade.
fn patches(rep: &VerifyReport, bodies: &[(String, Arc<Mesh>)]) -> Vec<(Shade, Mesh)> {
    let stride = rep.points.len().div_ceil(MAX_PATCHES).max(1);
    // Wide enough to meet their neighbours, and far enough off the surface to hide it.
    let grow = 1.2 * (stride as f64).sqrt();
    let mut b = solidcraft_geom::Aabb3::default();
    bodies.iter().flat_map(|(_, m)| &m.positions).for_each(|p| b.add(*p));
    let lift = if b.is_empty() { 0.0 } else { b.size().len() * 0.001 };
    let mut by: BTreeMap<Shade, Mesh> = BTreeMap::new();
    for q in rep.points.iter().step_by(stride) {
        let m = by.entry(Shade::of(q.deviation_mm, q.finding)).or_default();
        let u = q.normal.any_perp() * (q.half * grow);
        let v = q.normal.cross(u);
        let c = q.at + q.normal * lift;
        let k = m.positions.len() as u32;
        m.positions.extend([c - u - v, c + u - v, c + u + v, c - u + v]);
        m.normals.extend([q.normal; 4]);
        m.triangles.extend([[k, k + 1, k + 2], [k, k + 2, k + 3]]);
        m.tri_face.extend([0, 0]);
    }
    by.into_iter().collect()
}

/// The check `cam.post` makes: the whole part, through the last setup that goes on from
/// `setup`. A repeat with nothing changed takes the last answer.
pub(super) fn before_post(s: &mut Session, setup: u64) -> Result<CamVerify> {
    let mut chain = Vec::new();
    for st in s.doc.manufacture.setups.iter().rev() {
        let c = chain_to(s, st)?;
        if c.iter().any(|x| x.id == setup) {
            chain = c;
            break;
        }
    }
    let ids: Vec<u64> = chain.iter().map(|x| x.id).collect();
    let now = stamp(s);
    let current =
        |s: &Session| chain.iter().all(|st| st.operations.iter().all(|o| s.cam.operations.get(&o.id).is_none_or(|g| !is_stale(s, st, o.id, g))));
    if let Some((at, r)) = &s.cam.posted_check
        && *at == now
        && r.setups == ids
        && r.stale.is_empty()
        && current(s)
    {
        return Ok(r.clone());
    }
    let reply = check(s, "cam.post", &chain, TOLERANCE, None, 1.0)?.reply;
    s.cam.posted_check = Some((now, reply.clone()));
    Ok(reply)
}

/// What the last posting check looked at, and its answer.
pub type PostedCheck = (Stamp, CamVerify);
