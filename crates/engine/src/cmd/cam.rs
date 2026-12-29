//! Manufacturing (CAM): tools, setups, operations, toolpath generation, stock simulation and
//! G-code posting, as `cam.*` commands. The design stores the manufacturing model
//! (`Document::manufacture`); toolpaths live in the session (`Session::cam`) and are recomputed
//! by `cam.generate`.
//!
//! Written for an AI assistant first: every command takes plain JSON, answers with the numbers
//! it computed and a `notice` (`status`, `info`, `values`, `issues` with stable codes and
//! suggestions), and `cam.operation.kinds` and `cam.inspect` describe what exists so an agent
//! never has to guess parameter names.

use std::collections::BTreeMap;
use std::sync::Arc;

use serde_json::{Value, json};
use solidcore_record::{Vec2, Vec3};
use solidcraft_cam as cam;
use solidcraft_cam::frame::Frame;
use solidcraft_cam::notice::{Issue, Notice, r3};
use solidcraft_cam::ops::{Context, OpKind, ResolvedGeometry};
use solidcraft_cam::setup::{Geometry, Operation, Setup, Stock};
use solidcraft_cam::tool::{Tool, ToolKind};
use solidcraft_cam::toolpath::{MoveKind, Toolpath, ToolpathStats};
use solidcraft_geom::prelude::*;
use solidcraft_geom::{Aabb3, Mesh};

use super::CommandSpec;
use crate::schema::cam_verify::VerifyResult;
use crate::{
    EngineError, Result, Session,
    params::{bad, bool_, num, str_, vec3},
};

/// One generated operation: its toolpath in the setup's WCS, its notice and when it was made.
pub struct Generated {
    pub toolpath: Arc<Toolpath>,
    pub notice: Notice,
    pub stats: ToolpathStats,
    /// The operation frame relative to the WCS.
    pub frame: Frame,
    pub setup: u64,
    /// The operation's signature when it was generated: its own definition, its tool, its
    /// setup, the model's geometry revision and the signatures of every operation before it in
    /// the setup. A different signature now means the toolpath is stale (see `signatures`).
    pub signature: u64,
    /// A fresh id each time the toolpath is generated. The operation after it chains this id
    /// into its signature, so regenerating an operation makes every one below it stale.
    pub generation: u64,
}

/// Generation ids, unique for the process (toolpaths are not saved).
static GENERATIONS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);

fn next_generation() -> u64 {
    GENERATIONS.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

/// What `cam.generate` left in the session, and the simulation preview the viewport draws.
#[derive(Default)]
pub struct CamCache {
    pub operations: BTreeMap<u64, Arc<Generated>>,
    /// The stepping simulator of one setup (built on the first `cam.simulate.show`; rebuilt when
    /// the toolpaths change).
    pub simulator: Option<SimulatorState>,
    /// What the viewport shows: the stock so far, the tool, the path.
    pub preview: Option<Arc<CamPreview>>,
    /// The last `cam.verify` shown: the part coloured by how far it is off.
    pub check: Option<Arc<super::cam_verify::CheckShown>>,
    /// What `cam.post` last found when it checked the part.
    pub posted_check: Option<super::cam_verify::PostedCheck>,
    /// Operations whose toolpaths are hidden in the viewport (the browser's eye). View state:
    /// not saved with the design and not undone.
    pub hidden: std::collections::BTreeSet<u64>,
}

/// The toolpaths to draw on the workpiece: every enabled, generated operation whose eye is on,
/// with its setup's WCS (toolpaths are stored in the WCS).
pub fn shown_toolpaths(s: &Session) -> Vec<(u64, Arc<Generated>, Frame)> {
    let mut out = Vec::new();
    for st in &s.doc.manufacture.setups {
        for op in st.operations.iter().filter(|o| o.enabled && !s.cam.hidden.contains(&o.id)) {
            if let Some(g) = s.cam.operations.get(&op.id) {
                out.push((op.id, g.clone(), st.wcs));
            }
        }
    }
    out
}

fn toolpath_visibility(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.toolpath.visibility";
    let visible = bool_(p, "visible").ok_or_else(|| bad(cmd, "`visible` (true or false) is required"))?;
    let mut ids: Vec<u64> = p.get("operations").and_then(Value::as_array).map(|a| a.iter().filter_map(Value::as_u64).collect()).unwrap_or_default();
    if let Some(id) = p.get("operation").and_then(Value::as_u64) {
        ids.push(id);
    }
    if let Some(sid) = p.get("setup").and_then(Value::as_u64) {
        let st = s.doc.manufacture.setup(sid).ok_or_else(|| bad(cmd, format!("no setup {sid}")))?;
        ids.extend(st.operations.iter().map(|o| o.id));
    }
    if bool_(p, "all").unwrap_or(false) {
        ids.extend(s.doc.manufacture.setups.iter().flat_map(|st| st.operations.iter().map(|o| o.id)));
    }
    if ids.is_empty() {
        return Err(bad(cmd, "say which: operation, operations, setup or all: true"));
    }
    for id in &ids {
        if s.doc.manufacture.operation(*id).is_none() {
            return Err(bad(cmd, format!("no operation {id}")));
        }
        if visible {
            s.cam.hidden.remove(id);
        } else {
            s.cam.hidden.insert(*id);
        }
    }
    Ok(json!({"visible": visible, "operations": ids, "hidden": s.cam.hidden.iter().collect::<Vec<_>>()}))
}

pub struct SimulatorState {
    pub setup: u64,
    /// Operation ids and their toolpath pointers, to notice regenerated toolpaths.
    pub stamp: Vec<(u64, usize)>,
    pub sim: Box<cam::simulate::Simulator>,
    /// The model's Z-map on the simulator's grid, for showing gouges (`None`: no bodies).
    pub model_map: Option<cam::heightmap::HeightMap>,
    /// The depth check, as `cam.simulate` reports it ([`program_over_depth`]): the over-deep
    /// moves and the deepest of them.
    pub over_depth: Vec<cam::simulate::OverDepth>,
    pub over_depth_worst: Option<cam::simulate::OverDepthWorst>,
}

/// The simulation at one moment, in design coordinates.
pub struct CamPreview {
    pub setup: u64,
    pub bodies: Vec<String>,
    pub stock: Arc<Mesh>,
    /// Where the stock is cut below the model (gouges), drawn red over the stock.
    pub gouges: Arc<Mesh>,
    pub gouge_cells: usize,
    pub tool: Arc<Mesh>,
    /// Cutting moves already made and still to come, as polylines, each with its operation (the
    /// browser's eye hides an operation's lines here too).
    pub path_done: Vec<(u64, Vec<Vec3>)>,
    pub path_todo: Vec<(u64, Vec<Vec3>)>,
    /// Cutting moves deeper than their operation's stepdown allows (the depth check, the same
    /// moves `cam.simulate` counts), each with its operation: drawn red over the path.
    pub over_depth: Vec<(u64, [Vec3; 2])>,
    /// The deepest of them (mm), for the simulation panel, and how tall the red post drawn over
    /// each is (mm): a fraction of the stock's size, so a move a few mm long is found from afar.
    pub over_depth_max_mm: f64,
    pub over_depth_post_mm: f64,
    pub tip: Vec3,
    pub axis: Vec3,
    pub progress: f64,
    pub time_s: f64,
    pub total_time_s: f64,
    pub operation: Option<(u64, String)>,
    pub move_index: usize,
    pub total_moves: usize,
    /// Hide the machined bodies while the preview shows (the stock stands in for them).
    pub hide_model: bool,
}

/// A command for one operation kind: `cam.operation.<kind>` runs `cam.operation.add` with
/// `type` set, so the ribbon has a button per kind.
macro_rules! op_kind_cmd {
    ($f:ident, $kind:literal) => {
        fn $f(s: &mut Session, p: &Value) -> Result<Value> {
            let mut p = p.clone();
            if let Value::Object(o) = &mut p {
                o.insert("type".into(), json!($kind));
            }
            operation_add(s, &p)
        }
    };
    ($f:ident, $kind:literal, $($k:literal => $v:expr),+) => {
        fn $f(s: &mut Session, p: &Value) -> Result<Value> {
            let mut p = p.clone();
            if let Value::Object(o) = &mut p {
                o.insert("type".into(), json!($kind));
                $( o.entry($k).or_insert(json!($v)); )+
            }
            operation_add(s, &p)
        }
    };
}
op_kind_cmd!(op_face, "face");
op_kind_cmd!(op_pocket2d, "pocket2d");
op_kind_cmd!(op_adaptive2d, "adaptive2d");
op_kind_cmd!(op_contour2d, "contour2d");
op_kind_cmd!(op_slot, "slot");
op_kind_cmd!(op_trace, "trace");
op_kind_cmd!(op_engrave, "engrave");
op_kind_cmd!(op_chamfer2d, "chamfer2d");
op_kind_cmd!(op_bore, "bore");
op_kind_cmd!(op_circular, "circular");
op_kind_cmd!(op_thread, "thread");
op_kind_cmd!(op_drill, "drill");
op_kind_cmd!(op_tap, "drill", "cycle" => "tap");
op_kind_cmd!(op_pocket3d, "pocket3d");
op_kind_cmd!(op_adaptive3d, "adaptive3d");
op_kind_cmd!(op_parallel, "parallel");
op_kind_cmd!(op_contour3d, "contour3d");
op_kind_cmd!(op_steep_shallow, "steep_shallow");
op_kind_cmd!(op_scallop, "scallop");
op_kind_cmd!(op_pencil, "pencil");
op_kind_cmd!(op_horizontal, "horizontal");
op_kind_cmd!(op_spiral, "spiral");
op_kind_cmd!(op_radial, "radial");
op_kind_cmd!(op_morphed_spiral, "morphed_spiral");
op_kind_cmd!(op_project, "project");
op_kind_cmd!(op_morph, "morph");
op_kind_cmd!(op_rotary, "rotary");
op_kind_cmd!(op_swarf, "swarf");
op_kind_cmd!(op_multi_axis_contour, "multi_axis_contour");
op_kind_cmd!(op_flow, "flow");
op_kind_cmd!(op_laser_cut, "laser_cut");
op_kind_cmd!(op_laser_engrave, "laser_engrave");
op_kind_cmd!(op_turn_face, "turn_face");
op_kind_cmd!(op_turn_profile, "turn_profile");
op_kind_cmd!(op_turn_groove, "turn_groove");
op_kind_cmd!(op_turn_thread, "turn_thread");

const OP_PARAMS: &str = "setup?: id (default the only setup); tool?: id (default the library's first tool); the kind's parameters and the common ones of cam.operation.add (name, geometry, heights, linking, tolerance, stock_to_leave_*, orientation): adds an operation of this kind. cam.operation.kinds {type} lists its parameters and defaults";

fn not_built(s: &Session) -> std::result::Result<(), String> {
    let _ = s;
    Err("not built yet".into())
}
fn not_built_run(_s: &mut Session, _p: &Value) -> Result<Value> {
    Err(EngineError::Other("not built yet".into()))
}

pub static COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("cam.operation.face", "Face", op_face).at("MANUFACTURE", "2D MILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.pocket2d", "2D Pocket", op_pocket2d).at("MANUFACTURE", "2D MILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.adaptive2d", "2D Adaptive", op_adaptive2d).at("MANUFACTURE", "2D MILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.contour2d", "2D Contour", op_contour2d).at("MANUFACTURE", "2D MILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.slot", "Slot", op_slot).at("MANUFACTURE", "2D MILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.trace", "Trace", op_trace).at("MANUFACTURE", "2D MILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.engrave", "Engrave", op_engrave).at("MANUFACTURE", "2D MILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.chamfer2d", "2D Chamfer", op_chamfer2d).at("MANUFACTURE", "2D MILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.bore", "Bore", op_bore).at("MANUFACTURE", "DRILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.circular", "Circular", op_circular).at("MANUFACTURE", "DRILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.thread", "Thread Mill", op_thread).at("MANUFACTURE", "DRILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.drill", "Drill", op_drill).at("MANUFACTURE", "DRILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.tap", "Tap", op_tap).at("MANUFACTURE", "DRILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.pocket3d", "3D Pocket", op_pocket3d).at("MANUFACTURE", "3D MILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.adaptive3d", "3D Adaptive", op_adaptive3d).at("MANUFACTURE", "3D MILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.parallel", "Parallel", op_parallel).at("MANUFACTURE", "3D MILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.contour3d", "3D Contour", op_contour3d).at("MANUFACTURE", "3D MILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.steep_shallow", "Steep and Shallow", op_steep_shallow).at("MANUFACTURE", "3D MILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.scallop", "Scallop", op_scallop).at("MANUFACTURE", "3D MILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.pencil", "Pencil", op_pencil).at("MANUFACTURE", "3D MILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.horizontal", "Horizontal", op_horizontal).at("MANUFACTURE", "3D MILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.spiral", "Spiral", op_spiral).at("MANUFACTURE", "3D MILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.radial", "Radial", op_radial).at("MANUFACTURE", "3D MILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.morphed_spiral", "Morphed Spiral", op_morphed_spiral).at("MANUFACTURE", "3D MILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.project", "Project", op_project).at("MANUFACTURE", "3D MILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.morph", "Morph", op_morph).at("MANUFACTURE", "3D MILLING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.ramp", "Ramp", not_built_run).at("MANUFACTURE", "3D MILLING").icon("cam").enabled(not_built).params("not built yet: waterline finishing that ramps between levels"),
    CommandSpec::new("cam.operation.geodesic", "Geodesic", not_built_run).at("MANUFACTURE", "3D MILLING").icon("cam").enabled(not_built).params("not built yet: passes at constant geodesic distance over free-form surfaces and undercuts"),
    CommandSpec::new("cam.operation.rotary", "Rotary", op_rotary).at("MANUFACTURE", "MULTI-AXIS").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.swarf", "Swarf", op_swarf).at("MANUFACTURE", "MULTI-AXIS").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.multi_axis_contour", "Multi-Axis Contour", op_multi_axis_contour).at("MANUFACTURE", "MULTI-AXIS").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.flow", "Flow", op_flow).at("MANUFACTURE", "MULTI-AXIS").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.multi_axis_blend", "Multi-Axis Blend", not_built_run).at("MANUFACTURE", "MULTI-AXIS").icon("cam").enabled(not_built).params("not built yet: surface-normal passes blended between two boundaries"),
    CommandSpec::new("cam.operation.turn_face", "Turn Face", op_turn_face).at("MANUFACTURE", "TURNING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.turn_profile", "Turn Profile", op_turn_profile).at("MANUFACTURE", "TURNING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.turn_groove", "Turn Groove", op_turn_groove).at("MANUFACTURE", "TURNING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.turn_thread", "Turn Thread", op_turn_thread).at("MANUFACTURE", "TURNING").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.laser_cut", "Laser Cut", op_laser_cut).at("MANUFACTURE", "LASER").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.operation.laser_engrave", "Laser Engrave", op_laser_engrave).at("MANUFACTURE", "LASER").icon("cam").params(OP_PARAMS),
    CommandSpec::new("cam.tool.add", "Add Tool", tool_add).at("MANUFACTURE", "SETUP")
        .icon("cam")
        .params("name; kind: flat | ball | bull | chamfer | drill | spot | tapered_ball; diameter (mm); corner_radius? (bull); tip_angle_deg? (chamfer, drill, spot; default 90 / 118); tip_radius? and taper_angle_deg? (tapered_ball); number? (T word); flute_length?, overall_length?, shank_diameter?, holder_diameter?, flutes?; center_cutting?: bool (whether the tool may go straight down into solid material; default true for drills, pointed tools and ball ends, false for flat and bull); feeds?: {spindle_rpm, cutting, plunge, ramp, lead_in, lead_out, retract, clockwise, coolant: flood | mist | air | through_tool | off}: adds a tool to the design's library. Returns the tool with its id"),
    CommandSpec::new("cam.tool.kit", "Tool Kit", tool_kit)
        .at("MANUFACTURE", "SETUP")
        .icon("cam")
        .params("kit?: makera_essential (default); material?: aluminium | wood | plastic (default aluminium); machine?: preset (default the setup's machine, else carvera); setup?: id: adds a maker's tool set with feeds and speeds scaled to the machine (chip loads for the material, held within the spindle and feed limits). Returns the tools with their ids and a starting stepdown per diameter"),
    CommandSpec::new("cam.tool.set", "Edit Tool", tool_set).icon("cam").params("tool: id; any cam.tool.add field: changes a tool. Operations using it need cam.generate again"),
    CommandSpec::new("cam.tool.remove", "Remove Tool", tool_remove).icon("cam").params("tool: id: removes an unused tool"),
    CommandSpec::new("cam.tool.list", "Tools", tool_list).icon("cam").params("lists the tool library").noundo(),
    CommandSpec::new("cam.setup.create", "Create Setup", setup_create).at("MANUFACTURE", "SETUP")
        .icon("cam")
        .params("name?; bodies?: body names to machine (default all); fixtures?: body names to avoid; wcs?: {origin: [x,y,z], z: [x,y,z], x: [x,y,z]} in design coordinates (default the design's origin and axes); stock?: {mode: relative_box, x_neg, x_pos, y_neg, y_pos, z_neg, z_pos} | {mode: fixed_box, min, max} | {mode: relative_cylinder, axis: x|y|z, radial, start, end} | {mode: fixed_cylinder, axis, radius, start, end} | {mode: from_setup, setup?: id (default the setup before)}: what the earlier setup's operations left, for rest machining the other side (default a box 1 mm around the model, flush at the bottom, for the first setup; from_setup for every later one); flip?: x | y: the WCS of the setup before turned over about its x or y axis, the origin at the turned-over stock's front-left top corner (machining the bottom: every operation is measured from this origin); origin?: [x,y,z] | {point: construction point name}: the origin at this coordinate (design coordinates, axes kept; what picking a point on the model gives) or at a point the designer placed; origin_at?: {of: stock | model, x: left | center | right, y: front | center | back, z: top | middle | bottom} (default the stock's top front-left corner): the origin at that point of the stock's or the model's box, in the setup's axes; a fixed stock stays where it is; machine?: three_axis | four_axis_a | trunnion_ac | trunnion_bc | head_head_bc | carvera | carvera_4axis | carvera_air | carvera_air_4axis | z1 | z1_4axis or a machine object (cam.machine.list); fibre_deg?: direction of the stock's fibre (wood grain) in degrees from the WCS's X, for gentle_tips; program?: name for the post. Returns the setup with its id and the resolved stock"),
    CommandSpec::new("cam.setup.set", "Edit Setup", setup_set).icon("cam").params("setup: id; any cam.setup.create field (flip: x | y turns the setup's WCS over, the origin at the stock's new front-left top corner): changes a setup; its toolpaths, and those of setups that carry its stock over, show as stale"),
    CommandSpec::new("cam.setup.remove", "Remove Setup", setup_remove).icon("cam").params("setup: id: removes a setup and its operations"),
    CommandSpec::new("cam.setup.list", "Setups", setup_list).icon("cam").params("lists the setups with their operations").noundo(),
    CommandSpec::new("cam.machine.set", "Set Machine", machine_set).at("MANUFACTURE", "SETUP")
        .icon("cam")
        .params("setup: id; machine: a preset (cam.machine.list: three_axis … carvera, carvera_air, z1, each with a _4axis variant) or a full machine object; tcp?: bool (the control has tool-centre-point control); rapid_feed?; linearisation_tolerance?; max_rotary_step_deg?; limits?: {A: [min,max], C: [min,max]}: sets the setup's machine"),
    CommandSpec::new("cam.machine.list", "Machines", machine_list).icon("cam").params("lists every known machine: the ones SolidCraft ships and the design's own, each with its numbers, aliases, options, tool kit, sources and notes").noundo(),
    CommandSpec::new("cam.machine.define", "Define Machine", machine_define)
        .icon("cam")
        .params("machine_file: a machine file's content ({format: \"solidcraft-machine/1\", id, aliases?, summary?, machine: {…the cam.machine.list machine fields…}, options?: [{id, aliases?, summary?, machine: {the fields that change}}], kit?, sources?: [{fields, from, checked?}], notes?}; docs/cam-machines.md): checks it and adds the machine and its options to the design, so a setup can name them; one with a shipped machine's id stands in for it in this design"),
    CommandSpec::new("cam.job.set", "Job", job_set)
        .icon("cam")
        .params("material?: aluminium | wood | plastic (the stock's material; aluminium is a 6061-T6 class alloy): what the job is cut from; each roughing operation's generate notice then estimates its spindle load (force, torque, power against the spindle's power at the tool's speed). Returns the job"),
    CommandSpec::new("cam.operation.add", "Add Operation", operation_add)
        .icon("cam")
        .params("setup: id; type: see cam.operation.kinds; tool: id; name?; geometry?: {source: stock} | {source: silhouette, within_heights?: the part's outline between the operation's top and bottom heights} | {source: loops, loops: [[[x,y],…],…]} | {source: sketch, feature} | {source: faces, points: [[x,y,z],…]} | {source: holes, points, diameter?} | {source: chains, bottom: [[x,y,z],…], top: […]} | {source: rails, first, second}; boundary?: where an area operation (3D roughing and finishing) may machine: a source name or {source: auto | stock | part | bounding_box | selection | rest, containment: auto | inside | center | outside, offset, clip_to_stock, avoid_fixtures, fixture_clearance} (auto: roughing clears a ring a tool wide around the part's outline, wall finishing runs outside it, surface finishing keeps the tool's centre on the part, a selection bounds it; each notice says which and why); heights?: {clearance|retract|feed|top|bottom: {from: stock_top|stock_bottom|model_top|model_bottom|origin|absolute, offset} or a number (absolute)}; linking?: {ramp: {type: plunge|helix|zigzag|profile, angle_deg, diameter}, lead_in/lead_out: {radius, sweep_deg, distance}, stay_down_distance, minimum_retract}; tolerance? (0.01); stock_to_leave_radial?, stock_to_leave_axial?; rest_machining?; gentle_tips?: true | false or {max_angle_deg (0: 40 to 60 by the cutter's diameter, 50 for 8 mm), thickness_along (0: 5/16 of the cutter's diameter), thickness_across (0: 5/8 of it), stepdown (1.5), feed (half the tool's cutting feed), start_clearance (2), exit_distance (10), exit_offset (0.3), overlap (2), wall_step (0: added to the distance from the wall at each depth step; below 0 the first step stays off and the last cuts to size), left_first (false), slow_thickness (0: the tip feed for the whole pass, else until the tip is this thick), roughing_speed (0.7: share of the cutting feed at which the roughing beside a tip runs)}: contour2d, pocket2d, adaptive2d, pocket3d, adaptive3d and contour3d cut each sharp tip on passes of its own at every level (up to max_angle_deg from 30 degrees off the setup's fibre_deg on, only sharper ones nearer to it, none with the fibre between its sides), one along each side from just past the tip towards the thicker part, until the part is thickness_across (a tip across the setup's fibre_deg) or thickness_along (along it) thick; there they curve off the surface, exit_offset over exit_distance, and the normal finish curves on; orientation?: {origin, z, x} relative to the WCS for 3+2 work; plus the kind's own parameters at the top level (stepover, stepdown, direction: climb|conventional|both, …). Returns the operation, with issues for unknown parameters"),
    CommandSpec::new("cam.operation.set", "Edit Operation", operation_set).icon("cam").params("operation: id; any cam.operation.add field (type included): changes an operation; cam.generate again afterwards"),
    CommandSpec::new("cam.operation.remove", "Remove Operation", operation_remove).icon("cam").params("operation: id"),
    CommandSpec::new("cam.toolpath.visibility", "Show/Hide Toolpath", toolpath_visibility)
        .icon("eye")
        .params("visible: bool; operation?: id | operations?: [ids] | setup?: id (its operations) | all?: true: shows or hides toolpaths on the workpiece in the Manufacture workspace (the browser's eye). View state, not saved or undone")
        .noundo(),
    CommandSpec::new("cam.operation.move", "Move Operation", operation_move)
        .icon("cam")
        .params("operation: id; setup?: id (moves it to another setup, at its end unless to/before/after say where); to?: index | before?: operation id | after?: operation id | up?: true | down?: true: reorders the operations or moves one between setups. Operations are parametric steps: each depends on the ones before it (rest machining sees their stock), so the moved one and those after it go stale"),
    CommandSpec::new("cam.operation.duplicate", "Duplicate Operation", operation_duplicate).icon("cam").params("operation: id: a copy right after it, named \"<name> (copy)\""),
    CommandSpec::new("cam.operation.list", "Operations", operation_list).icon("cam").params("setup?: id: the operations with their status").noundo(),
    CommandSpec::new("cam.operation.kinds", "Operation Kinds", operation_kinds).at("MANUFACTURE", "INSPECT").icon("cam").params("type?: one kind: every operation kind with its parameters and defaults, the axes it needs and whether it reads the model").noundo(),
    CommandSpec::new("cam.generate", "Generate Toolpaths", generate).at("MANUFACTURE", "TOOLPATHS")
        .icon("cam")
        .params("setup?: id (default every setup); operation?: id (just that one: the operations below it go stale); chain?: bool with operation (its whole chain: the stale operations above it, it, and every one below it); all?: bool (regenerate every operation, not only the stale ones): computes the toolpaths of the enabled operations in order, simulating the stock as it goes for rest machining. Returns each operation's notice (status, values such as time_s and cutting_length_mm, issues with codes such as no_toolpath, tool_too_large, tool_too_short, below_bottom, tilt_limit) and the setup totals")
        .noundo(),
    CommandSpec::new("cam.toolpath", "Toolpath", toolpath)
        .icon("cam")
        .params("operation: id; offset? (0); limit? (2000 moves); coordinates?: wcs | design (default wcs): the generated moves as [kind, x, y, z, feed] with [ax, ay, az] appended when the tool tilts, plus bounds and stats")
        .noundo(),
    CommandSpec::new("cam.simulate", "Simulate", simulate).at("MANUFACTURE", "TOOLPATHS")
        .icon("cam")
        .params("setup?: id (default the only setup); tolerance? (0.05): sweeps the generated toolpaths through a Z-map of the stock: material removed, rest material above the model, gouges, rapids through stock, shank, holder and fixture collisions, and cutting moves deeper than 110 % of their operation's stepdown (over_depth_moves, over_depth_worst with operation, move, depth and width; an over_depth issue), per operation and in total")
        .noundo(),
    CommandSpec::new("cam.post", "Post Process", post).at("MANUFACTURE", "TOOLPATHS")
        .icon("export")
        .params("setup?: id (default the only setup); post?: generic | grbl | fiveaxis | makera | mach3 (default the machine's own post, else by its axes); path?: write the G-code here (.nc); program?: name; line_numbers?: increment; canned_cycles?: bool; allow_unverified?: bool; allow_unknown_machine?: bool: first checks the finished part against the body (cam.verify) and refuses when it fails, or when a toolpath is missing or stale, unless allow_unverified: true; then writes the setup's program through the machine's kinematics. Returns the G-code (when under 2 MB), line count and notice")
        .noundo(),
    CommandSpec::new("cam.simulate.show", "Show Simulation", simulate_show).at("MANUFACTURE", "TOOLPATHS")
        .icon("play")
        .params("setup?: id (default the only setup); progress?: 0..1 of the program's time | time_s? | operation?: id with move?: index | step?: moves to advance from where the simulation stands; cell? (mm, default by the stock size); show_model?: bool (default false: the stock stands in for the bodies); show_path?: bool (default true; false shows the stock's surface alone): sweeps the stock to that moment and shows it in the viewport with the tool where it is and the path so far. Returns where it stands (progress, time_s, operation, move, tip, axis), the stock volume and the depth check (over_depth_moves, over_depth_worst; those moves are drawn red on the path). cam.simulate.hide ends it")
        .noundo(),
    CommandSpec::new("cam.simulate.hide", "Hide Simulation", simulate_hide).icon("play").params("ends the simulation preview and clears the colours of cam.verify").noundo(),
    CommandSpec::new("cam.post.list", "Post Processors", post_list).icon("export").params("lists the post processors").noundo(),
    CommandSpec::new("cam.notices", "CAM Notices", notices).at("MANUFACTURE", "INSPECT").icon("cam").params("setup?: id: every operation's notice from the last cam.generate, with stale: true when the design changed since").noundo(),
    CommandSpec::new("cam.analyze", "Analyse Part", analyze)
        .at("MANUFACTURE", "INSPECT")
        .icon("cam")
        .params("setup?: id (default the first; its WCS, bodies, stock and machine); bodies?: body names; machine?: a machine id (cam.machine.list) to judge against instead of the setup's; material?: aluminium | wood | plastic (default aluminium: the cutting speed small tools should reach); tolerance? (0.02); faces?: true to list every face with its role and the directions that reach it. Returns the part's features (pockets, steps, holes, bosses, islands, free-form regions, undercuts, each with its faces and numbers: depths, the largest roughing and finishing tools, inside radii), the share each of ±x, ±y, ±z reaches, the fewest directions that reach everything, the limits the features put on the tools, the fit against the machine, and a notice with issues (undercut, sharp_inside_corner, deep_narrow, needs_second_side, exceeds_work_area, gantry_room…). Facts only: nothing is changed")
        .noundo(),
    CommandSpec::new("cam.workholding", "Workholding", workholding)
        .at("MANUFACTURE", "INSPECT")
        .icon("cam")
        .params("setup?: id (default the first; its WCS gives the frame: +z is the main tool axis); bodies?: body names; machine?: a machine id to judge against instead of the setup's; material?: aluminium | wood | plastic (default the job's); tool_diameter? (mm, default the largest flat end mill among the tools, else 6): the ring cut round a part held in a frame; finishing_force? (N, default 10); deflection_limit? (mm, default 0.02); strategy?: tabs | sprues | pin | vise | stub | rotary (just that one): compares the ways to hold the part before planning operations — a frame with a web and tabs, a frame with sprues, a pin through a hole of the part with its boss clamped, a vise on the part's parallel faces, a stub of stock in a vise, a stub in a rotary chuck. Each is checked against the part and the machine and costed in points (hand_finish, setups, extra_cut, deflection: how far the far end of a part held at one end bends under a finishing cut, location, fixture), with its setups in order, what is finished by hand, the fixture bodies to add (in design coordinates: boxes and cylinders for solid.box and solid.cylinder, each naming the setups it belongs in) and issues (no_waist, flex, no_rotary…). Best first, with the one recommended. Facts and costs only: nothing is changed")
        .noundo(),
    CommandSpec::new("cam.inspect", "Inspect Manufacturing", inspect).at("MANUFACTURE", "INSPECT").icon("cam").params("the manufacturing model in brief: tools, setups, operations, what is generated and what needs attention").noundo(),
];

pub(super) fn engine_err(cmd: &str, e: cam::CamError) -> EngineError {
    match e {
        cam::CamError::Param(m) => bad(cmd, m),
        other => EngineError::Other(format!("{cmd}: {other}")),
    }
}

fn id_param(p: &Value, k: &str, cmd: &str) -> Result<u64> {
    p.get(k).and_then(Value::as_u64).ok_or_else(|| bad(cmd, format!("`{k}` must be an id")))
}

/// The `setup` parameter, or the design's only setup when it has just one (the toolbar's
/// buttons run without parameters).
fn setup_param(s: &Session, p: &Value, cmd: &str) -> Result<u64> {
    if let Some(id) = p.get("setup").and_then(Value::as_u64) {
        return Ok(id);
    }
    match s.doc.manufacture.setups.as_slice() {
        [] => Err(bad(cmd, "no setup yet: cam.setup.create first")),
        [only] => Ok(only.id),
        many => Err(bad(cmd, format!("`setup` must be an id (there are {} setups: see cam.setup.list)", many.len()))),
    }
}

fn merge_json(base: &mut Value, over: &Value, skip: &[&str]) {
    if let (Value::Object(b), Value::Object(o)) = (base, over) {
        for (k, v) in o {
            if !skip.contains(&k.as_str()) {
                b.insert(k.clone(), v.clone());
            }
        }
    }
}

fn tool_json(t: &Tool, uses: usize) -> Value {
    let mut v = serde_json::to_value(t).unwrap_or(Value::Null);
    v["uses"] = json!(uses);
    // Said or not, what the checks go by.
    v["center_cutting"] = json!(t.cuts_at_centre());
    v
}

/// Reads the tool kind from `kind` and the related fields.
fn tool_kind(p: &Value, cmd: &str, current: Option<ToolKind>) -> Result<ToolKind> {
    let kind = match str_(p, "kind") {
        Some(k) => k.to_ascii_lowercase(),
        None => return current.ok_or_else(|| bad(cmd, "`kind` is required: flat | ball | bull | chamfer | drill | spot | tapered_ball")),
    };
    let tip = |default: f64| num(p, "tip_angle_deg").unwrap_or(default);
    Ok(match kind.as_str() {
        "flat" | "flat_end" | "endmill" | "end_mill" | "square" => ToolKind::FlatEnd,
        "ball" | "ball_end" | "ballnose" | "ball_nose" => ToolKind::BallEnd,
        "bull" | "bull_nose" | "bullnose" | "radius" => {
            ToolKind::BullNose { corner_radius: num(p, "corner_radius").ok_or_else(|| bad(cmd, "a bull-nose tool needs `corner_radius`"))? }
        }
        "chamfer" => ToolKind::Chamfer { tip_angle_deg: tip(90.0) },
        "drill" => ToolKind::Drill { tip_angle_deg: tip(118.0) },
        "spot" | "spot_drill" | "center_drill" | "centre_drill" => ToolKind::SpotDrill { tip_angle_deg: tip(90.0) },
        "laser" | "laser_beam" | "diode" => ToolKind::Laser { wavelength_nm: num(p, "wavelength_nm").unwrap_or(445.0) },
        "tapered_ball" | "taper_ball" | "tapered" => ToolKind::TaperedBall {
            tip_radius: num(p, "tip_radius").ok_or_else(|| bad(cmd, "a tapered ball tool needs `tip_radius`"))?,
            taper_angle_deg: num(p, "taper_angle_deg").unwrap_or(5.0),
        },
        other => return Err(bad(cmd, format!("unknown tool kind `{other}`: flat | ball | bull | chamfer | drill | spot | tapered_ball | laser"))),
    })
}

fn tool_add(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.tool.add";
    let name = str_(p, "name").filter(|n| !n.trim().is_empty()).ok_or_else(|| bad(cmd, "`name` is required"))?.trim().to_string();
    let diameter = num(p, "diameter").ok_or_else(|| bad(cmd, "`diameter` (mm) is required"))?;
    let kind = tool_kind(p, cmd, None)?;
    if s.doc.manufacture.tools.tools.len() >= 1000 {
        return Err(bad(cmd, "a design holds at most 1000 tools"));
    }
    let id = s.doc_mut().manufacture.next_id();
    let mut tool = Tool::new(id, &name, kind, diameter);
    tool.number = p.get("number").and_then(Value::as_u64).map_or(s.doc.manufacture.tools.tools.len() as u32 + 1, |n| n.min(9999) as u32).max(1);
    let mut v = serde_json::to_value(&tool).map_err(|e| EngineError::Other(e.to_string()))?;
    merge_json(&mut v, p, &["id", "kind", "name", "diameter", "number", "corner_radius", "tip_angle_deg", "tip_radius", "taper_angle_deg"]);
    let tool: Tool = serde_json::from_value(v).map_err(|e| bad(cmd, format!("tool fields: {e}")))?;
    tool.validate().map_err(|e| engine_err(cmd, e))?;
    let out = tool_json(&tool, 0);
    s.doc_mut().manufacture.tools.tools.push(tool);
    Ok(out)
}

fn tool_kit(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.tool.kit";
    let kit_id = str_(p, "kit").unwrap_or("makera_essential");
    let material = match str_(p, "material") {
        Some(m) => cam::kits::Material::parse(m).ok_or_else(|| bad(cmd, format!("unknown material `{m}`: aluminium | wood | plastic")))?,
        None => cam::kits::Material::Aluminium,
    };
    let machine = match p.get("machine") {
        Some(v) if !v.is_null() => machine_param(s, v, cmd, None)?,
        _ => {
            let setup =
                p.get("setup").and_then(Value::as_u64).and_then(|id| s.doc.manufacture.setup(id)).or_else(|| s.doc.manufacture.setups.first());
            setup.map(|st| st.machine.clone()).unwrap_or_else(cam::machine::Machine::makera_carvera)
        }
    };
    let tools =
        cam::kits::kit(kit_id, &machine, material).ok_or_else(|| bad(cmd, format!("unknown kit `{kit_id}`: {}", cam::kits::KITS.join(" | "))))?;
    if s.doc.manufacture.tools.tools.len() + tools.len() > 1000 {
        return Err(bad(cmd, "a design holds at most 1000 tools"));
    }
    let mut number = s.doc.manufacture.tools.tools.iter().map(|t| t.number).max().unwrap_or(0);
    let mut out = Vec::new();
    for mut tool in tools {
        tool.validate().map_err(|e| engine_err(cmd, e))?;
        tool.id = s.doc_mut().manufacture.next_id();
        number += 1;
        tool.number = number;
        out.push(tool_json(&tool, 0));
        s.doc_mut().manufacture.tools.tools.push(tool);
    }
    let mut notice = Notice::new(format!("{} tools added for the {} ({:?})", out.len(), machine.name, material));
    notice.value("spindle_rpm_max", machine.spindle_rpm_max);
    notice.value("max_feed_mm_min", machine.max_feed);
    notice.value("stepdown_per_diameter", material.stepdown_per_diameter());
    notice.issue(Issue::info(
        "starting_point",
        format!("feeds are starting points for a {} W spindle: begin with a stepdown of {} × the tool diameter and a stepover of half of it, then listen to the cut", machine.spindle_power_w, material.stepdown_per_diameter()),
    ));
    Ok(json!({"tools": out, "machine": machine.name, "material": material, "notice": notice.to_json()}))
}

fn tool_set(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.tool.set";
    let id = id_param(p, "tool", cmd)?;
    let current = s.doc.manufacture.tools.get(id).cloned().ok_or_else(|| bad(cmd, format!("no tool {id}")))?;
    let kind = if p.get("kind").is_some() || p.get("corner_radius").is_some() || p.get("tip_angle_deg").is_some() {
        let mut merged = serde_json::to_value(&current).unwrap_or(Value::Null);
        merge_json(&mut merged, p, &["tool"]);
        tool_kind(&merged, cmd, Some(current.kind))?
    } else {
        current.kind
    };
    // Whether the old kind cut at its centre says nothing of the new one.
    let same = std::mem::discriminant(&kind) == std::mem::discriminant(&current.kind);
    let center_cutting = current.center_cutting.filter(|_| same);
    let mut v = serde_json::to_value(&Tool { kind, center_cutting, ..current.clone() }).map_err(|e| EngineError::Other(e.to_string()))?;
    merge_json(&mut v, p, &["id", "tool", "kind", "corner_radius", "tip_angle_deg", "tip_radius", "taper_angle_deg"]);
    let tool: Tool = serde_json::from_value(v).map_err(|e| bad(cmd, format!("tool fields: {e}")))?;
    tool.validate().map_err(|e| engine_err(cmd, e))?;
    let uses = s.doc.manufacture.tool_uses(id);
    let out = tool_json(&tool, uses);
    // The operations that use a changed tool lose their toolpaths (they show as not generated);
    // a new name keeps them.
    if (Tool { name: String::new(), ..tool.clone() }) != (Tool { name: String::new(), ..current.clone() }) {
        let users: Vec<u64> = s.doc.manufacture.setups.iter().flat_map(|st| &st.operations).filter(|o| o.tool == id).map(|o| o.id).collect();
        for o in users {
            s.cam.operations.remove(&o);
        }
    }
    if let Some(t) = s.doc_mut().manufacture.tools.get_mut(id) {
        *t = tool;
    }
    Ok(out)
}

fn tool_remove(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.tool.remove";
    let id = id_param(p, "tool", cmd)?;
    let uses = s.doc.manufacture.tool_uses(id);
    if uses > 0 {
        return Err(bad(cmd, format!("tool {id} is used by {uses} operation(s); change or remove them first")));
    }
    s.doc_mut().manufacture.tools.remove(id).ok_or_else(|| bad(cmd, format!("no tool {id}")))?;
    Ok(json!({"removed": id}))
}

fn tool_list(s: &mut Session, _p: &Value) -> Result<Value> {
    let m = &s.doc.manufacture;
    Ok(json!({"tools": m.tools.tools.iter().map(|t| tool_json(t, m.tool_uses(t.id))).collect::<Vec<_>>()}))
}

fn frame_param(p: &Value, k: &str, cmd: &str, default: Frame) -> Result<Frame> {
    let Some(f) = p.get(k) else { return Ok(default) };
    if f.is_null() {
        return Ok(default);
    }
    let origin = f.get("origin").and_then(vec3).unwrap_or(default.origin);
    let z = f.get("z").or_else(|| f.get("z_axis")).and_then(vec3).unwrap_or(default.z);
    let x =
        f.get("x").or_else(|| f.get("x_axis")).and_then(vec3).unwrap_or_else(|| if (z - default.z).len() < 1e-9 { default.x } else { z.any_perp() });
    Frame::new(origin, z, x).map_err(|e| engine_err(cmd, e))
}

/// Every machine this design knows: the machine files it brings (`cam.machine.define`), then
/// the ones SolidCraft ships that those don't stand in for.
pub fn known_machines(s: &Session) -> Vec<cam::catalog::Entry> {
    let mut out: Vec<cam::catalog::Entry> = s.doc.manufacture.machines.iter().filter_map(|f| f.entries().ok()).flatten().collect();
    let own: Vec<String> = out.iter().map(|e| e.id.clone()).collect();
    out.extend(cam::catalog::builtin().iter().filter(|e| !own.contains(&e.id)).cloned());
    out
}

fn machine_param(s: &Session, v: &Value, cmd: &str, current: Option<&cam::machine::Machine>) -> Result<cam::machine::Machine> {
    let mut m = match v {
        Value::String(name) => {
            let known = known_machines(s);
            cam::catalog::find(&known, name).map(|e| e.machine.clone()).ok_or_else(|| {
                let ids: Vec<&str> = known.iter().map(|e| e.id.as_str()).collect();
                bad(cmd, format!("unknown machine `{name}`: {} (cam.machine.list describes each; cam.machine.define adds one)", ids.join(" | ")))
            })?
        }
        Value::Object(_) => {
            let mut base = serde_json::to_value(current.cloned().unwrap_or_default()).unwrap_or(Value::Null);
            if let Some(Value::String(preset)) = v.get("preset").or_else(|| v.get("kind_preset")) {
                base = serde_json::to_value(machine_param(s, &Value::String(preset.clone()), cmd, None)?).unwrap_or(Value::Null);
            }
            merge_json(&mut base, v, &["preset", "kind_preset", "limits"]);
            serde_json::from_value(base).map_err(|e| bad(cmd, format!("machine: {e}")))?
        }
        Value::Null => current.cloned().unwrap_or_default(),
        _ => return Err(bad(cmd, "`machine` is a preset name or an object")),
    };
    if let Some(Value::Object(limits)) = v.get("limits") {
        for r in match &mut m.kinematics {
            cam::machine::Kinematics::ThreeAxis => vec![],
            cam::machine::Kinematics::FourAxis { rotary } => vec![rotary],
            cam::machine::Kinematics::FiveAxis { primary, secondary } => vec![primary, secondary],
        } {
            if let Some(Value::Array(lim)) = limits.get(&r.name.to_string())
                && lim.len() == 2
                && let (Some(lo), Some(hi)) = (lim[0].as_f64(), lim[1].as_f64())
            {
                r.min_deg = lo;
                r.max_deg = hi;
            }
        }
    }
    m.validate().map_err(|e| engine_err(cmd, e))?;
    Ok(m)
}

fn stock_param(v: Option<&Value>, cmd: &str, current: Stock) -> Result<Stock> {
    match v {
        None | Some(Value::Null) => Ok(current),
        Some(v) => {
            let mut base = serde_json::to_value(&current).unwrap_or(Value::Null);
            if v.get("mode").is_some() && v.get("mode") != base.get("mode") {
                base = json!({});
            }
            merge_json(&mut base, v, &[]);
            serde_json::from_value(base)
                .map_err(|e| bad(cmd, format!("stock: {e} (modes: relative_box, fixed_box, relative_cylinder, fixed_cylinder, from_setup)")))
        }
    }
}

fn setup_json(s: &Session, st: &Setup) -> Value {
    let bounds = setup_model_bounds(s, st);
    let stock = stock_shape(s, st).ok();
    let ops: Vec<Value> = st.operations.iter().map(|o| operation_brief(s, st, o)).collect();
    let from = match previous_setup(s, st) {
        Ok(Some(prev)) => json!({"setup": prev.id, "name": prev.name}),
        Ok(None) => Value::Null,
        Err(e) => json!({"error": e.to_string()}),
    };
    // A setup whose machine nobody named says so, with the fix.
    let notice = if st.machine.is_known() {
        Value::Null
    } else {
        Notice {
            info: None,
            values: Default::default(),
            issues: vec![
                st.machine.unknown_issue().suggest(json!({"command": "cam.machine.set", "setup": st.id, "machine": "<id from cam.machine.list>"})),
            ],
        }
        .to_json()
    };
    json!({
        "notice": notice,
        "stock_from": from,
        "id": st.id,
        "name": st.name,
        "bodies": st.bodies,
        "fixtures": st.fixtures,
        "wcs": st.wcs,
        "stock": st.stock,
        "stock_resolved": stock,
        "model_bounds_wcs": bounds.map(|b| json!({"min": b.min, "max": b.max})),
        "machine": {"name": st.machine.name, "axes": st.machine.axis_count(), "tcp": st.machine.tcp, "known": st.machine.is_known()},
        "fibre_deg": st.fibre_deg,
        "program": st.program,
        "operations": ops,
    })
}

/// The stock's fibre direction (`fibre_deg`, degrees from the WCS's X; null: not known).
fn fibre_param(p: &Value, cmd: &str, current: Option<f64>) -> Result<Option<f64>> {
    match p.get("fibre_deg") {
        None => Ok(current),
        Some(Value::Null) => Ok(None),
        Some(v) => match num(p, "fibre_deg").filter(|a| a.is_finite() && a.abs() <= 360.0) {
            Some(a) => Ok(Some(a)),
            None => Err(bad(cmd, format!("fibre_deg is the direction of the fibre in degrees from X (-360 to 360), or null, got {v}"))),
        },
    }
}

fn setup_create(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.setup.create";
    if s.doc.manufacture.setups.len() >= 100 {
        return Err(bad(cmd, "a design holds at most 100 setups"));
    }
    let id = s.doc_mut().manufacture.next_id();
    let name = str_(p, "name")
        .map(str::trim)
        .filter(|n| !n.is_empty())
        .map_or_else(|| format!("Setup {}", s.doc.manufacture.setups.len() + 1), str::to_string);
    let bodies = crate::params::string_list(cmd, p, "bodies")?;
    let fixtures = crate::params::string_list(cmd, p, "fixtures")?;
    for b in bodies.iter().chain(&fixtures) {
        if s.model.state().body(b).is_none() {
            return Err(bad(cmd, format!("no body `{b}`")));
        }
    }
    let flip = flip_param(p, cmd)?;
    let before = s.doc.manufacture.setups.last();
    // A later setup is measured from the one before (turned over with `flip`), and carries its
    // stock over: it starts from what the setups before it left.
    let wcs = frame_param(p, "wcs", cmd, before.filter(|_| flip.is_some()).map_or(Frame::IDENTITY, |b| b.wcs))?;
    let default_stock = if before.is_some() { Stock::FromSetup { setup: 0 } } else { Stock::default() };
    let stock = stock_param(p.get("stock"), cmd, default_stock)?;
    let machine = match p.get("machine") {
        Some(v) => machine_param(s, v, cmd, None)?,
        None => cam::machine::Machine::three_axis(),
    };
    let mut setup = Setup {
        id,
        name,
        bodies,
        fixtures,
        wcs,
        stock,
        machine,
        operations: Vec::new(),
        fibre_deg: fibre_param(p, cmd, None)?,
        program: str_(p, "program").unwrap_or_default().to_string(),
    };
    previous_setup(s, &setup).map_err(|e| bad(cmd, e.to_string()))?;
    if let Some(axis) = flip {
        setup.wcs = flipped_wcs(s, &setup, &axis, cmd)?;
    }
    place_origin(s, &mut setup, p, cmd)?;
    let out = setup_json(s, &setup);
    s.doc_mut().manufacture.setups.push(setup);
    Ok(out)
}

fn setup_set(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.setup.set";
    let id = id_param(p, "setup", cmd)?;
    let mut st = s.doc.manufacture.setup(id).cloned().ok_or_else(|| bad(cmd, format!("no setup {id}")))?;
    if let Some(n) = str_(p, "name") {
        st.name = n.trim().to_string();
    }
    if p.get("bodies").is_some() {
        st.bodies = crate::params::string_list(cmd, p, "bodies")?;
    }
    if p.get("fixtures").is_some() {
        st.fixtures = crate::params::string_list(cmd, p, "fixtures")?;
    }
    for b in st.bodies.iter().chain(&st.fixtures) {
        if s.model.state().body(b).is_none() {
            return Err(bad(cmd, format!("no body `{b}`")));
        }
    }
    st.wcs = frame_param(p, "wcs", cmd, st.wcs)?;
    st.stock = stock_param(p.get("stock"), cmd, st.stock.clone())?;
    if let Some(m) = p.get("machine") {
        st.machine = machine_param(s, m, cmd, Some(&st.machine))?;
    }
    st.fibre_deg = fibre_param(p, cmd, st.fibre_deg)?;
    if let Some(prog) = str_(p, "program") {
        st.program = prog.to_string();
    }
    previous_setup(s, &st).map_err(|e| bad(cmd, e.to_string()))?;
    if let Some(axis) = flip_param(p, cmd)? {
        st.wcs = flipped_wcs(s, &st, &axis, cmd)?;
    }
    place_origin(s, &mut st, p, cmd)?;
    let out = setup_json(s, &st);
    let before = setup_signatures(s);
    if let Some(slot) = s.doc_mut().manufacture.setup_mut(id) {
        *slot = st;
    }
    clear_changed_setups(s, &before);
    Ok(out)
}

/// The setup's origin moved, its axes kept: to a coordinate (`origin: [x, y, z]`, design
/// coordinates; what an interactive pick on the model gives) or to a point of the stock's or
/// the model's box (`origin_at: {of: stock | model, x: left | center | right, y: front |
/// center | back, z: top | middle | bottom}`, in the setup's own axes). Every operation is
/// measured from the origin. A stock given in WCS coordinates (a fixed box or cylinder) stays
/// where it is, unless the same call gives the stock.
fn place_origin(s: &Session, st: &mut Setup, p: &Value, cmd: &str) -> Result<()> {
    let world = match (p.get("origin").filter(|v| !v.is_null()), p.get("origin_at").filter(|v| !v.is_null())) {
        (Some(_), Some(_)) => return Err(bad(cmd, "give `origin` (a coordinate) or `origin_at` (a point of the stock or model), not both")),
        (Some(v), None) => {
            // A point the designer placed (a construction point), by name.
            let named = v.get("point").and_then(Value::as_str).map(|name| {
                let state = s.model.state();
                state
                    .construct
                    .iter()
                    .find(|c| c.name == name)
                    .and_then(|c| if let solidcraft_doc::construct::ConstructGeom::Point(q) = c.geom { Some(q) } else { None })
                    .ok_or_else(|| bad(cmd, format!("no construction point `{name}`")))
            });
            let q = match named {
                Some(q) => q?,
                None => vec3(v).ok_or_else(|| bad(cmd, "`origin` is a coordinate [x, y, z] in mm, or {point: name} of a construction point"))?,
            };
            if q.x.abs().max(q.y.abs()).max(q.z.abs()) > 1e6 {
                return Err(bad(cmd, "`origin` is more than a kilometre away"));
            }
            q
        }
        (None, Some(a)) => {
            let pick = |key: &str, names: [&str; 3], default: usize| -> Result<f64> {
                let v = a.get(key).and_then(Value::as_str).map(|x| x.trim().to_ascii_lowercase());
                let i = match v.as_deref() {
                    None => default,
                    Some(x) if x == names[0] || x == "min" => 0,
                    Some("center" | "centre" | "middle" | "mid") => 1,
                    Some(x) if x == names[2] || x == "max" => 2,
                    Some(x) => return Err(bad(cmd, format!("origin_at {key}: `{x}` is not {} | center | {}", names[0], names[2]))),
                };
                Ok(i as f64 * 0.5)
            };
            let (fx, fy, fz) = (pick("x", ["left", "", "right"], 0)?, pick("y", ["front", "", "back"], 0)?, pick("z", ["bottom", "", "top"], 2)?);
            let of = a.get("of").and_then(Value::as_str).unwrap_or("stock").trim().to_ascii_lowercase();
            let b = match of.as_str() {
                "stock" => stock_shape(s, st).map_err(|e| bad(cmd, e.to_string()))?.bounds(),
                "model" | "part" => setup_model_bounds(s, st).ok_or_else(|| bad(cmd, "the setup has no bodies to put the origin on"))?,
                other => return Err(bad(cmd, format!("origin_at of: `{other}` is not stock | model"))),
            };
            let at = |lo: f64, hi: f64, f: f64| lo + (hi - lo) * f;
            st.wcs.to_world(Vec3::new(at(b.min.x, b.max.x, fx), at(b.min.y, b.max.y, fy), at(b.min.z, b.max.z, fz)))
        }
        (None, None) => return Ok(()),
    };
    // How far the origin moves, in the setup's axes. A stock given in this same call is already
    // measured from the new origin.
    let d = st.wcs.to_local(world);
    let given = p.get("stock").is_some_and(|v| !v.is_null());
    match &mut st.stock {
        _ if given => {}
        Stock::FixedBox { min, max } => {
            *min -= d;
            *max -= d;
        }
        Stock::FixedCylinder { axis, start, end, .. } => {
            let (along, across) = match axis {
                cam::setup::Axis::X => (d.x, d.y.hypot(d.z)),
                cam::setup::Axis::Y => (d.y, d.x.hypot(d.z)),
                cam::setup::Axis::Z => (d.z, d.x.hypot(d.y)),
            };
            if across > 1e-6 {
                return Err(bad(cmd, "a fixed cylinder stock lies on the WCS axis: the origin can only move along it (or use a relative cylinder)"));
            }
            *start -= along;
            *end -= along;
        }
        _ => {}
    }
    st.wcs.origin = world;
    Ok(())
}

/// The `flip` parameter: the axis a setup is turned over about, or none. Anything but a name
/// (`true`, a number) is refused: it was taken as no flip at all.
fn flip_param(p: &Value, cmd: &str) -> Result<Option<String>> {
    match p.get("flip") {
        None | Some(Value::Null) => Ok(None),
        Some(Value::String(axis)) => Ok(Some(axis.clone())),
        Some(_) => Err(bad(cmd, "`flip` names the axis the setup is turned over about: `x` or `y`")),
    }
}

/// `wcs` turned over about its own `x` or `y` axis, with the origin at the turned-over stock's
/// front-left corner on its top (the corner a Makera probes): every operation of the setup is
/// measured from there.
fn flipped_wcs(s: &Session, st: &Setup, axis: &str, cmd: &str) -> Result<Frame> {
    let w = st.wcs;
    let (x, y) = match axis.trim().to_ascii_lowercase().as_str() {
        "x" => (w.x, w.y * -1.0),
        "y" => (w.x * -1.0, w.y),
        other => return Err(bad(cmd, format!("`flip` turns the setup over about `x` or `y`, not `{other}`"))),
    };
    let z = w.z * -1.0;
    // Stock of the setup's own is resolved in its WCS, so work out the corner in the turned-over
    // frame itself (twice: the second pass sees the stock as that frame resolves it).
    let mut frame = Frame { origin: w.origin, x, y, z };
    for _ in 0..2 {
        let probe = Setup { wcs: frame, ..st.clone() };
        let b = stock_shape(s, &probe).map_err(|e| bad(cmd, e.to_string()))?.bounds();
        let mut local = Aabb3::default();
        for cx in [b.min.x, b.max.x] {
            for cy in [b.min.y, b.max.y] {
                for cz in [b.min.z, b.max.z] {
                    local.add(Vec3::new(cx, cy, cz));
                }
            }
        }
        frame.origin = frame.to_world(Vec3::new(local.min.x, local.min.y, local.max.z));
    }
    Ok(frame)
}

fn setup_remove(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.setup.remove";
    let id = id_param(p, "setup", cmd)?;
    if let Some(user) = s.doc.manufacture.setups.iter().find(|x| x.stock == Stock::FromSetup { setup: id }) {
        return Err(bad(cmd, format!("`{}` takes its stock from setup {id}; give it its own stock first", user.name)));
    }
    let m = &mut s.doc_mut().manufacture;
    let i = m.setups.iter().position(|x| x.id == id).ok_or_else(|| bad(cmd, format!("no setup {id}")))?;
    let removed = m.setups.remove(i);
    // The first setup gone, the one after it that carried its stock over takes its stock.
    if i == 0
        && let Some(next) = m.setups.first_mut()
        && next.stock == (Stock::FromSetup { setup: 0 })
    {
        next.stock = removed.stock.clone();
    }
    s.cam.operations.retain(|_, g| g.setup != id);
    Ok(json!({"removed": id, "operations_removed": removed.operations.len()}))
}

fn setup_list(s: &mut Session, _p: &Value) -> Result<Value> {
    let setups: Vec<Value> = s.doc.manufacture.setups.iter().map(|st| setup_json(s, st)).collect();
    Ok(json!({"setups": setups}))
}

fn machine_set(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.machine.set";
    let id = id_param(p, "setup", cmd)?;
    let st = s.doc.manufacture.setup(id).cloned().ok_or_else(|| bad(cmd, format!("no setup {id}")))?;
    let mut m = match p.get("machine") {
        Some(v) => machine_param(s, v, cmd, Some(&st.machine))?,
        None => st.machine.clone(),
    };
    if let Some(t) = bool_(p, "tcp") {
        m.tcp = t;
    }
    if let Some(f) = num(p, "rapid_feed") {
        m.rapid_feed = f;
    }
    if let Some(t) = num(p, "linearisation_tolerance") {
        m.linearisation_tolerance = t;
    }
    if let Some(a) = num(p, "max_rotary_step_deg") {
        m.max_rotary_step_deg = a;
    }
    if p.get("limits").is_some() {
        let mut v = serde_json::to_value(&m).unwrap_or(Value::Null);
        v["limits"] = p["limits"].clone();
        m = machine_param(s, &v, cmd, Some(&m))?;
    }
    m.validate().map_err(|e| engine_err(cmd, e))?;
    let out = serde_json::to_value(&m).unwrap_or(Value::Null);
    let before = setup_signatures(s);
    if let Some(slot) = s.doc_mut().manufacture.setup_mut(id) {
        slot.machine = m;
    }
    clear_changed_setups(s, &before);
    Ok(out)
}

fn machine_list(s: &mut Session, _p: &Value) -> Result<Value> {
    let own: Vec<String> = s.doc.manufacture.machines.iter().filter_map(|f| f.entries().ok()).flatten().map(|e| e.id).collect();
    let known = known_machines(s);
    Ok(
        json!({"machines": known.iter().map(|e| (e, &e.machine)).map(|(e, m)| json!({"preset": e.id, "aliases": e.aliases, "summary": e.summary, "option_of": e.base, "kit": e.kit, "from": if own.contains(&e.id) { "design" } else { "shipped" }, "sources": e.sources, "notes": e.notes, "name": m.name, "vendor": m.vendor, "model": m.model, "axes": m.axis_count(), "tcp": m.tcp, "post": m.post, "laser": m.laser, "work_area_mm": m.work_area, "spindle_rpm_max": m.spindle_rpm_max, "spindle_power_w": m.spindle_power_w, "axis_force_n": m.axis_force_n, "axis_drive": m.axis_drive, "max_feed": m.max_feed, "tool_changer": m.tool_changer, "collets_mm": m.collets, "rotary_capacity_mm": m.rotary_capacity, "rotaries": m.rotaries().iter().map(|r| json!({"name": r.name.to_string(), "direction": r.direction, "on_table": r.on_table, "min_deg": r.min_deg, "max_deg": r.max_deg})).collect::<Vec<_>>(), "machine": m})).collect::<Vec<_>>(), "kits": cam::kits::KITS, "format": "docs/cam-machines.md"}),
    )
}

/// Adds a machine file to the design (`cam.machine.define`): checked, then kept with the
/// design; one with an id already defined in the design replaces it.
fn job_set(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.job.set";
    if let Some(m) = str_(p, "material") {
        let material = cam::kits::Material::parse(m).ok_or_else(|| bad(cmd, format!("unknown material `{m}`: aluminium, wood or plastic")))?;
        s.doc_mut().manufacture.material = Some(material);
    }
    let material = s.doc.manufacture.material;
    let notice = Notice {
        info: Some(match material {
            Some(m) => format!("the job is cut from {}: roughing operations report their spindle load when generated", m.name()),
            None => "no material set: spindle loads are not estimated".into(),
        }),
        values: Default::default(),
        issues: Vec::new(),
    };
    Ok(json!({"job": {"material": material}, "notice": notice.to_json()}))
}

fn machine_define(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.machine.define";
    let v = p.get("machine_file").or_else(|| p.get("file")).filter(|v| v.is_object()).ok_or_else(|| {
        bad(
            cmd,
            "`machine_file` is the machine file's content as an object ({format: \"solidcraft-machine/1\", id, machine, …}; docs/cam-machines.md)",
        )
    })?;
    let file = cam::catalog::MachineFile::from_value(v).map_err(|e| engine_err(cmd, e))?;
    let entries = file.entries().map_err(|e| engine_err(cmd, e))?;
    let shipped: Vec<&str> = entries.iter().filter(|e| cam::catalog::find(cam::catalog::builtin(), &e.id).is_some()).map(|e| e.id.as_str()).collect();
    let mut issues = Vec::new();
    if !shipped.is_empty() {
        issues.push(Issue::info(
            "replaces_shipped",
            format!("in this design, {} stand(s) in for the shipped machine(s) of the same id", shipped.join(", ")),
        ));
    }
    if file.sources.is_empty() {
        issues.push(Issue::warning("no_sources", "the file says nowhere where its numbers came from: add `sources` so they can be checked"));
    }
    let id = file.id.clone();
    let ids: Vec<String> = entries.iter().map(|e| e.id.clone()).collect();
    let m = &mut s.doc_mut().manufacture;
    if m.machines.len() >= 64 && !m.machines.iter().any(|f| f.id == id) {
        return Err(bad(cmd, "a design holds at most 64 machine files"));
    }
    m.machines.retain(|f| f.id != id);
    m.machines.push(file);
    let notice = Notice { info: Some(format!("machine `{id}` defined: {}", ids.join(", "))), values: Default::default(), issues };
    Ok(json!({"machine": id, "machines": ids, "notice": notice.to_json()}))
}

/// The common operation fields (not kind parameters).
const COMMON_KEYS: &[&str] = &[
    "setup",
    "operation",
    "type",
    "tool",
    "name",
    "enabled",
    "geometry",
    "heights",
    "linking",
    "tolerance",
    "stock_to_leave_radial",
    "stock_to_leave_axial",
    "rest_machining",
    "orientation",
    "boundary",
    "gentle_tips",
    "id",
];

/// Builds an operation from params over `base` (an existing operation's JSON, or the defaults).
/// Where a new Face operation ends: the model's top.
const FACE_BOTTOM: cam::linking::Height = cam::linking::Height::new(cam::linking::HeightRef::ModelTop, 0.0);

fn operation_from(p: &Value, cmd: &str, base: Value, setup: &Setup, tools: &cam::tool::ToolLibrary) -> Result<(Operation, Vec<Issue>)> {
    let mut v = base;
    // Kind: `type` plus every non-common key.
    let ty = str_(p, "type")
        .map(str::to_string)
        .or_else(|| v.get("type").and_then(Value::as_str).map(str::to_string))
        .ok_or_else(|| bad(cmd, "`type` is required (see cam.operation.kinds)"))?;
    let ty = ty.trim().to_ascii_lowercase().replace(['-', ' '], "_");
    let ty = match ty.as_str() {
        "pocket" | "2d_pocket" | "pocket_2d" => "pocket2d".to_string(),
        "contour" | "2d_contour" | "contour_2d" | "profile" => "contour2d".to_string(),
        "adaptive" | "2d_adaptive" | "adaptive_2d" | "dynamic_mill" => "adaptive2d".to_string(),
        "chamfer" | "2d_chamfer" | "deburr" => "chamfer2d".to_string(),
        "slot_mill" | "peel_mill" => "slot".to_string(),
        "vcarve" | "v_carve" | "engraving" => "engrave".to_string(),
        "helix" | "helical_bore" | "boring" => "bore".to_string(),
        "circle" | "circle_mill" | "circular_pocket" | "counterbore" => "circular".to_string(),
        "thread_mill" | "thread_milling" | "threading" => "thread".to_string(),
        "drilling" | "hole" | "holes" => "drill".to_string(),
        "3d_pocket" | "pocket_3d" | "pocket_clearing" | "offset_roughing" | "roughing" | "rough" => "pocket3d".to_string(),
        "adaptive_clearing" | "3d_adaptive" | "adaptive_3d" | "adaptive_roughing" | "optirough" => "adaptive3d".to_string(),
        "3d_contour" | "contour_3d" | "waterline" | "z_level" => "contour3d".to_string(),
        "flat" | "flat_areas" | "flats" => "horizontal".to_string(),
        "blend" | "morph_between" => "morph".to_string(),
        "projection" | "curve_projection" => "project".to_string(),
        "flowline" | "5axis_flow" => "flow".to_string(),
        "flank" | "flank_milling" => "swarf".to_string(),
        "laser" | "laser_cutting" | "cut_laser" => "laser_cut".to_string(),
        "laser_engraving" | "laser_mark" | "laser_raster" | "engrave_laser" => "laser_engrave".to_string(),
        "face_turning" | "turning_face" => "turn_face".to_string(),
        "turning" | "turn" | "od_turning" | "profile_turning" | "turning_profile" => "turn_profile".to_string(),
        "grooving" | "groove" | "turning_groove" | "part_off" => "turn_groove".to_string(),
        "thread_turning" | "turning_thread" | "threading_turn" | "lathe_thread" => "turn_thread".to_string(),
        "morph_spiral" | "morphedspiral" => "morphed_spiral".to_string(),
        "steep_and_shallow" | "steepshallow" => "steep_shallow".to_string(),
        "multiaxis_contour" | "multi_axis" | "5axis_contour" => "multi_axis_contour".to_string(),
        "rotary_parallel" | "wrap" | "4axis" => "rotary".to_string(),
        other => other.to_string(),
    };
    if !OpKind::NAMES.contains(&ty.as_str()) {
        let near = OpKind::NAMES.iter().min_by_key(|n| edit_distance(n, &ty)).copied().unwrap_or("pocket2d");
        return Err(bad(cmd, format!("unknown operation type `{ty}`; did you mean `{near}`? (cam.operation.kinds lists them)")));
    }
    // Start the kind from its defaults when the type changes, else from the existing fields.
    let was_face = v.get("type").and_then(Value::as_str) == Some("face");
    if v.get("type").and_then(Value::as_str) != Some(ty.as_str()) {
        let defaults: OpKind = serde_json::from_value(json!({"type": ty})).map_err(|e| bad(cmd, format!("{ty}: {e}")))?;
        let dv = serde_json::to_value(&defaults).unwrap_or(Value::Null);
        // Drop the old kind's parameters.
        if let (Value::Object(vo), Value::Object(d)) = (&mut v, &dv) {
            let old_kind_keys: Vec<String> = vo.keys().filter(|k| !COMMON_KEYS.contains(&k.as_str())).cloned().collect();
            for k in old_kind_keys {
                vo.remove(&k);
            }
            for (k, val) in d {
                vo.insert(k.clone(), val.clone());
            }
        }
        // Facing skims the top: a new Face ends at the model's top unless the call says
        // otherwise (the general default, the model's bottom, faced the whole part away).
        // Leaving Face puts the general default back.
        let face_bottom = serde_json::to_value(FACE_BOTTOM).unwrap_or(Value::Null);
        let general_bottom = serde_json::to_value(cam::linking::Heights::default().bottom).unwrap_or(Value::Null);
        let mut h = v.get("heights").cloned().unwrap_or_else(|| serde_json::to_value(cam::linking::Heights::default()).unwrap_or(Value::Null));
        if ty == "face" {
            h["bottom"] = face_bottom;
        } else if was_face && h.get("bottom") == Some(&face_bottom) {
            h["bottom"] = general_bottom;
        }
        v["heights"] = h;
    }
    let mut issues = Vec::new();
    // Known keys of this kind.
    let probe: OpKind = serde_json::from_value(json!({"type": ty})).map_err(|e| bad(cmd, format!("{ty}: {e}")))?;
    let known: Vec<String> = serde_json::to_value(&probe).ok().and_then(|k| k.as_object().map(|o| o.keys().cloned().collect())).unwrap_or_default();
    if let Value::Object(po) = p {
        for (k, val) in po {
            if COMMON_KEYS.contains(&k.as_str()) {
                continue;
            }
            if known.iter().any(|kk| kk == k) {
                v[k] = val.clone();
            } else {
                let near = known.iter().filter(|kk| *kk != "type").min_by_key(|kk| edit_distance(kk, k)).cloned();
                let mut issue = Issue::warning("unknown_parameter", format!("`{k}` is not a parameter of {ty}; it was ignored"));
                if let Some(n) = near {
                    issue = issue.suggest(json!({"parameter": n}));
                }
                issues.push(issue);
            }
        }
    }
    v["type"] = json!(ty);
    // Common fields.
    if let Some(t) = p.get("tool") {
        v["tool"] = t.clone();
    }
    if let Some(n) = str_(p, "name") {
        v["name"] = json!(n.trim());
    }
    if let Some(e) = bool_(p, "enabled") {
        v["enabled"] = json!(e);
    }
    if let Some(g) = p.get("geometry") {
        v["geometry"] = geometry_param(g, cmd)?;
    }
    if let Some(h) = p.get("heights") {
        v["heights"] = heights_param(h, v.get("heights").cloned().unwrap_or(Value::Null), cmd)?;
    }
    if let Some(l) = p.get("linking") {
        let mut base = v.get("linking").cloned().unwrap_or_else(|| serde_json::to_value(cam::linking::Linking::default()).unwrap_or(Value::Null));
        merge_json(&mut base, l, &[]);
        v["linking"] = base;
    }
    if let Some(b) = p.get("boundary") {
        // A source name alone, or the boundary's fields.
        let given = match b {
            Value::String(src) => json!({"source": src.trim().to_ascii_lowercase().replace([' ', '-'], "_")}),
            other => other.clone(),
        };
        let mut base = v.get("boundary").cloned().unwrap_or_else(|| serde_json::to_value(cam::boundary::Boundary::default()).unwrap_or(Value::Null));
        merge_json(&mut base, &given, &[]);
        serde_json::from_value::<cam::boundary::Boundary>(base.clone()).map_err(|e| {
            bad(cmd, format!("boundary: {e} (source: auto | stock | part | bounding_box | selection | rest; containment: auto | inside | center | outside; offset, clip_to_stock, avoid_fixtures, fixture_clearance)"))
        })?;
        v["boundary"] = base;
    }
    if let Some(g) = p.get("gentle_tips") {
        // On or off alone, or the fields (which turn it on unless they say otherwise).
        let given = match g {
            Value::Bool(on) => json!({"enabled": on}),
            Value::Object(o) if !o.is_empty() && !o.contains_key("enabled") => {
                let mut o = o.clone();
                o.insert("enabled".into(), json!(true));
                Value::Object(o)
            }
            other => other.clone(),
        };
        let hint = "true | false | {max_angle_deg, thickness_along, thickness_across, stepdown, start_clearance, exit_distance, exit_offset, overlap, wall_step, slow_thickness (mm), feed (mm/min), roughing_speed (0.05 to 1, of the cutting feed), left_first (true | false)}";
        if !given.is_object() {
            return Err(bad(cmd, format!("gentle_tips: {hint}")));
        }
        let mut base = v.get("gentle_tips").cloned().unwrap_or_else(|| serde_json::to_value(cam::tips::GentleTips::default()).unwrap_or(Value::Null));
        merge_json(&mut base, &given, &[]);
        let set = serde_json::from_value::<cam::tips::GentleTips>(base.clone()).map_err(|e| bad(cmd, format!("gentle_tips: {e} ({hint})")))?;
        set.check().map_err(|e| bad(cmd, format!("{e} ({hint})")))?;
        v["gentle_tips"] = base;
    }
    for k in ["tolerance", "stock_to_leave_radial", "stock_to_leave_axial", "rest_machining"] {
        if let Some(x) = p.get(k) {
            v[k] = x.clone();
        }
    }
    if let Some(o) = p.get("orientation") {
        v["orientation"] =
            if o.is_null() { Value::Null } else { serde_json::to_value(frame_param(p, "orientation", cmd, Frame::IDENTITY)?).unwrap_or(Value::Null) };
    }
    let op: Operation = serde_json::from_value(v).map_err(|e| bad(cmd, format!("operation fields: {e}")))?;
    let tool = tools.get(op.tool).ok_or_else(|| bad(cmd, format!("no tool {} (cam.tool.list)", op.tool)))?;
    let laser_op = matches!(op.kind, OpKind::LaserCut { .. } | OpKind::LaserEngrave { .. });
    if laser_op && !tool.is_laser() {
        return Err(bad(
            cmd,
            format!("a {} operation needs a laser tool (kind: laser); T{} {} is a cutter", op.kind.type_name(), tool.number, tool.name),
        ));
    }
    if !laser_op && tool.is_laser() {
        return Err(bad(cmd, format!("a {} operation needs a cutter; T{} {} is a laser", op.kind.type_name(), tool.number, tool.name)));
    }
    if !(op.tolerance.is_finite() && op.tolerance > 0.0 && op.tolerance <= 10.0) {
        return Err(bad(cmd, "`tolerance` must be between 0 and 10 mm"));
    }
    if op.kind.axes() > setup.machine.axis_count() {
        issues.push(
            Issue::warning(
                "machine_axes",
                format!(
                    "{} needs {} axes but the setup's machine `{}` has {}; set a machine with cam.machine.set before posting",
                    op.kind.type_name(),
                    op.kind.axes(),
                    setup.machine.name,
                    setup.machine.axis_count()
                ),
            )
            .suggest(json!({"command": "cam.machine.set", "machine": if op.kind.axes() == 4 { "four_axis_a" } else { "trunnion_ac" }})),
        );
    }
    match (&op.kind, &tool.kind) {
        (OpKind::Drill { .. }, ToolKind::Drill { .. } | ToolKind::SpotDrill { .. }) => {}
        (OpKind::Drill { .. }, _) => issues.push(Issue::info("tool_kind", "drilling with an end mill: fine for spotting or short holes")),
        (OpKind::Chamfer2d { .. }, ToolKind::Chamfer { .. }) => {}
        (OpKind::Chamfer2d { .. }, _) => issues.push(Issue::error("tool_kind", "2D chamfer needs a chamfer mill")),
        (
            OpKind::Parallel { .. } | OpKind::Scallop { .. } | OpKind::Pencil { .. } | OpKind::MultiAxisContour { .. } | OpKind::Flow { .. },
            ToolKind::FlatEnd,
        ) => issues.push(Issue::info("tool_kind", "a flat end mill on a sloped surface leaves steps; a ball or bull-nose tool follows it")),
        _ => {}
    }
    Ok((op, issues))
}

fn edit_distance(a: &str, b: &str) -> usize {
    let a: Vec<char> = a.chars().collect();
    let b: Vec<char> = b.chars().collect();
    let mut prev: Vec<usize> = (0..=b.len()).collect();
    for (i, ca) in a.iter().enumerate() {
        let mut cur = vec![i + 1];
        for (j, cb) in b.iter().enumerate() {
            let cost = if ca == cb { 0 } else { 1 };
            cur.push((prev[j] + cost).min(prev[j + 1] + 1).min(cur[j] + 1));
        }
        prev = cur;
    }
    prev[b.len()]
}

fn geometry_param(g: &Value, cmd: &str) -> Result<Value> {
    let mut g = g.clone();
    if let Some(Value::String(src)) = g.get("source").cloned() {
        let norm = match src.as_str() {
            "stock" | "all" => "stock",
            "silhouette" | "model" | "outline" => "silhouette",
            "loops" | "chains_2d" | "polygons" => "loops",
            "sketch" => "sketch",
            "faces" | "face" => "faces",
            "holes" | "hole" | "points" => "holes",
            "chains" | "swarf" => "chains",
            "rails" | "flow" => "rails",
            other => {
                return Err(bad(
                    cmd,
                    format!("unknown geometry source `{other}`: stock | silhouette | loops | sketch | faces | holes | chains | rails"),
                ));
            }
        };
        g["source"] = json!(norm);
    }
    let geometry: Geometry = serde_json::from_value(g).map_err(|e| bad(cmd, format!("geometry: {e}")))?;
    if let Geometry::Loops { loops } = &geometry {
        for l in loops {
            if l.len() < 3 || l.len() > 100_000 || l.iter().any(|p| !p.is_finite()) {
                return Err(bad(cmd, "each loop needs 3 to 100000 finite [x, y] points"));
            }
        }
    }
    Ok(serde_json::to_value(&geometry).unwrap_or(Value::Null))
}

fn heights_param(h: &Value, base: Value, cmd: &str) -> Result<Value> {
    let mut out = if base.is_null() { serde_json::to_value(cam::linking::Heights::default()).unwrap_or(Value::Null) } else { base };
    let Value::Object(ho) = h else { return Err(bad(cmd, "`heights` is an object of clearance, retract, feed, top, bottom")) };
    for (k, v) in ho {
        if !["clearance", "retract", "feed", "top", "bottom"].contains(&k.as_str()) {
            return Err(bad(cmd, format!("unknown height `{k}`: clearance | retract | feed | top | bottom")));
        }
        match v {
            Value::Number(n) => out[k] = json!({"from": "absolute", "offset": n}),
            Value::Object(o) => {
                let from = o.get("from").and_then(Value::as_str).unwrap_or("stock_top");
                let offset = o.get("offset").and_then(Value::as_f64).unwrap_or(0.0);
                let _: cam::linking::HeightRef = serde_json::from_value(json!(from)).map_err(|_| bad(cmd, format!("height `{k}`: unknown reference `{from}`: stock_top | stock_bottom | model_top | model_bottom | origin | absolute | top_height")))?;
                out[k] = json!({"from": from, "offset": offset});
            }
            _ => return Err(bad(cmd, format!("height `{k}` is a number (absolute) or {{from, offset}}"))),
        }
    }
    Ok(out)
}

fn operation_brief(s: &Session, st: &Setup, o: &Operation) -> Value {
    let made = s.cam.operations.get(&o.id);
    let tool = s.doc.manufacture.tools.get(o.tool);
    json!({
        "id": o.id,
        "name": o.name,
        "type": o.kind.type_name(),
        "enabled": o.enabled,
        "tool": o.tool,
        "tool_name": tool.map(|t| t.name.clone()),
        "axes": o.kind.axes(),
        "setup": st.id,
        "generated": made.is_some(),
        "stale": made.is_some_and(|g| is_stale(s, st, o.id, g)),
        "status": made.map_or("not generated", |g| g.notice.status()),
    })
}

fn operation_json(s: &Session, st: &Setup, o: &Operation, issues: &[Issue]) -> Value {
    let mut v = serde_json::to_value(o).unwrap_or(Value::Null);
    v["setup"] = json!(st.id);
    v["axes"] = json!(o.kind.axes());
    v["needs_model"] = json!(o.kind.needs_model());
    let mut n = Notice::default();
    for i in issues {
        n.issue(i.clone());
    }
    if let Some(g) = s.cam.operations.get(&o.id) {
        v["generated"] = json!({"stale": is_stale(s, st, o.id, g), "notice": g.notice.to_json()});
    }
    v["notice"] = n.to_json();
    v
}

fn operation_add(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.operation.add";
    let setup_id = setup_param(s, p, cmd)?;
    let st = s.doc.manufacture.setup(setup_id).cloned().ok_or_else(|| bad(cmd, format!("no setup {setup_id} (cam.setup.create)")))?;
    if st.operations.len() >= 500 {
        return Err(bad(cmd, "a setup holds at most 500 operations"));
    }
    let ty = str_(p, "type").unwrap_or("pocket2d");
    let base = json!({
        "id": 0, "name": format!("{} {}", ty, st.operations.len() + 1), "enabled": true, "tool": p.get("tool").cloned().or_else(|| s.doc.manufacture.tools.tools.first().map(|t| json!(t.id))).unwrap_or(Value::Null),
        "geometry": {"source": "stock"}, "heights": cam::linking::Heights::default(), "linking": cam::linking::Linking::default(),
        "tolerance": 0.01, "stock_to_leave_radial": 0.0, "stock_to_leave_axial": 0.0, "rest_machining": false, "type": "__new__",
    });
    let (mut op, issues) = operation_from(p, cmd, base, &st, &s.doc.manufacture.tools)?;
    op.id = s.doc_mut().manufacture.next_id();
    let out = operation_json(s, &st, &op, &issues);
    if let Some(slot) = s.doc_mut().manufacture.setup_mut(setup_id) {
        slot.operations.push(op);
    }
    Ok(out)
}

fn operation_set(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.operation.set";
    let id = id_param(p, "operation", cmd)?;
    let (st, current) =
        s.doc.manufacture.operation(id).map(|(st, o)| (st.clone(), o.clone())).ok_or_else(|| bad(cmd, format!("no operation {id}")))?;
    let base = serde_json::to_value(&current).map_err(|e| EngineError::Other(e.to_string()))?;
    let (mut op, issues) = operation_from(p, cmd, base, &st, &s.doc.manufacture.tools)?;
    op.id = id;
    // A changed operation's toolpath no longer says what it would cut: it goes (the operation
    // shows as not generated), and the ones after it show as stale. A new name keeps it.
    let renamed_only = Operation { name: current.name.clone(), ..op.clone() } == current;
    if !renamed_only {
        s.cam.operations.remove(&id);
    }
    let out = operation_json(s, &st, &op, &issues);
    if let Some(slot) = s.doc_mut().manufacture.operation_mut(id) {
        *slot = op;
    }
    Ok(out)
}

/// The chained signatures of a setup's operations, in order: each hashes the operation's
/// definition, its tool, the setup (bodies, fixtures, WCS, stock, machine), the model's
/// geometry revision and the signature of the operation before it. Changing an operation,
/// its tool, the setup or the model, or reordering, changes its signature and every one after.
pub fn signatures(s: &Session, st: &Setup) -> Vec<(u64, u64)> {
    signatures_from(s, st, setup_signature(s, st))
}

/// [`signatures`], from the setup's own signature (`start`) already worked out.
fn signatures_from(s: &Session, st: &Setup, start: u64) -> Vec<(u64, u64)> {
    let mut prev = start;
    let mut prev_generation = 0;
    let mut out = Vec::with_capacity(st.operations.len());
    for op in &st.operations {
        prev = chain_signature(s, prev, op, prev_generation);
        prev_generation = s.cam.operations.get(&op.id).map_or(0, |g| g.generation);
        out.push((op.id, prev));
    }
    out
}

/// Each setup's part of the chain, before a change to setups or machines.
fn setup_signatures(s: &Session) -> Vec<(u64, u64)> {
    let mut ends = BTreeMap::new();
    let mut out = Vec::with_capacity(s.doc.manufacture.setups.len());
    for st in &s.doc.manufacture.setups {
        let sig = setup_signature_with(s, st, &ends);
        ends.insert(st.id, chain_end_from(s, st, sig));
        out.push((st.id, sig));
    }
    out
}

/// A change to a setup (its bodies, WCS, stock, machine…) invalidates its operations: their
/// toolpaths go and they show as not generated. So do those of setups that carry its stock
/// over (in order, so a setup sees the ones before it already cleared). A rename keeps them.
fn clear_changed_setups(s: &mut Session, before: &[(u64, u64)]) {
    // Each setup's chain end is worked out once (setups carrying stock over each other in a long
    // line would otherwise repeat the work for every one before them).
    let ids: Vec<u64> = s.doc.manufacture.setups.iter().map(|st| st.id).collect();
    let mut ends = BTreeMap::new();
    for id in ids {
        let Some(st) = s.doc.manufacture.setup(id) else { continue };
        let now = setup_signature_with(s, st, &ends);
        if before.iter().find(|b| b.0 == id).is_none_or(|b| b.1 != now) {
            let ops: Vec<u64> = st.operations.iter().map(|o| o.id).collect();
            for o in ops {
                s.cam.operations.remove(&o);
            }
        }
        if let Some(st) = s.doc.manufacture.setup(id) {
            ends.insert(id, chain_end_from(s, st, now));
        }
    }
}

/// The setup's part of the chain: the model's geometry, the bodies, fixtures, WCS, stock and
/// machine.
fn setup_signature(s: &Session, st: &Setup) -> u64 {
    setup_signature_with(s, st, &BTreeMap::new())
}

/// [`setup_signature`], taking the chain end of earlier setups from `ends` where a generation
/// in progress has already worked it out.
fn setup_signature_with(s: &Session, st: &Setup, ends: &BTreeMap<u64, (u64, u64)>) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    s.geometry_revision.hash(&mut h);
    // Stock carried over from an earlier setup: that setup's whole chain is part of this one.
    if let Ok(Some(prev)) = previous_setup(s, st) {
        let end = ends.get(&prev.id).copied().unwrap_or_else(|| chain_end(s, prev));
        end.hash(&mut h);
    }
    for part in [
        serde_json::to_string(&st.bodies),
        serde_json::to_string(&st.fixtures),
        serde_json::to_string(&st.wcs),
        serde_json::to_string(&st.stock),
        serde_json::to_string(&st.machine),
        serde_json::to_string(&s.doc.manufacture.material),
        serde_json::to_string(&st.fibre_deg),
    ] {
        part.unwrap_or_default().hash(&mut h);
    }
    h.finish()
}

/// The end of a setup's chain: the last operation's signature and its toolpath's generation.
fn chain_end(s: &Session, st: &Setup) -> (u64, u64) {
    chain_end_from(s, st, setup_signature(s, st))
}

/// [`chain_end`], from the setup's own signature (`start`) already worked out.
fn chain_end_from(s: &Session, st: &Setup, start: u64) -> (u64, u64) {
    let sig = signatures_from(s, st, start).last().map_or(start, |x| x.1);
    let generation = st.operations.last().and_then(|o| s.cam.operations.get(&o.id)).map_or(0, |g| g.generation);
    (sig, generation)
}

/// The setup a setup's stock comes from (`Stock::FromSetup`): the one named, or the one before
/// it. It must come earlier in the sequence.
pub(super) fn previous_setup<'a>(s: &'a Session, st: &Setup) -> Result<Option<&'a Setup>> {
    let Stock::FromSetup { setup } = st.stock else { return Ok(None) };
    let list = &s.doc.manufacture.setups;
    let here = list.iter().position(|x| x.id == st.id).unwrap_or(list.len());
    let found = if setup == 0 { here.checked_sub(1).and_then(|i| list.get(i)) } else { list.iter().take(here).find(|x| x.id == setup) };
    match found {
        Some(p) => Ok(Some(p)),
        None if setup == 0 => Err(EngineError::Other(format!("setup `{}` takes its stock from the setup before it, but it is the first", st.name))),
        None => Err(EngineError::Other(format!("setup `{}` takes its stock from setup {setup}, which is not an earlier setup", st.name))),
    }
}

/// A setup's stock shape in its WCS: resolved around the model, or, for stock carried over,
/// the earlier setup's stock seen from this setup's WCS.
/// The stock of setup `id`, as generation sees it (for tests).
#[cfg(test)]
pub(crate) fn stock_shape_for_tests(s: &Session, id: u64) -> cam::setup::StockShape {
    setup_stock(s, id).map_or(cam::setup::StockShape::Box { min: Vec3::ZERO, max: Vec3::ZERO }, |x| x.0)
}

/// The stock of setup `id` in its WCS, and the WCS (to show it, or snap to it).
pub fn setup_stock(s: &Session, id: u64) -> Option<(cam::setup::StockShape, Frame)> {
    let st = s.doc.manufacture.setup(id)?;
    Some((stock_shape(s, st).ok()?, st.wcs))
}

pub(super) fn stock_shape(s: &Session, st: &Setup) -> Result<cam::setup::StockShape> {
    stock_shape_at(s, st, 0)
}

fn stock_shape_at(s: &Session, st: &Setup, depth: usize) -> Result<cam::setup::StockShape> {
    if depth > 32 {
        return Err(EngineError::Other("setups take their stock from each other in a loop".into()));
    }
    match previous_setup(s, st)? {
        None => {
            let bounds = setup_model_bounds(s, st).unwrap_or_default();
            st.stock.resolve(&bounds).map_err(|e| EngineError::Other(e.to_string()))
        }
        Some(prev) => {
            let b = stock_shape_at(s, prev, depth + 1)?.bounds();
            let mut out = Aabb3::default();
            for x in [b.min.x, b.max.x] {
                for y in [b.min.y, b.max.y] {
                    for z in [b.min.z, b.max.z] {
                        out.add(st.wcs.to_local(prev.wcs.to_world(Vec3::new(x, y, z))));
                    }
                }
            }
            Ok(cam::setup::StockShape::Box { min: out.min, max: out.max })
        }
    }
}

/// Sweeps a setup's enabled, generated three-axis toolpaths through `map` (its stock); the
/// issues say what was missing or stale.
fn sweep_setup(s: &Session, st: &Setup, map: &mut cam::simulate::StockMap, issues: &mut Vec<Issue>) {
    let sigs = signatures(s, st);
    let (mut missing, mut stale) = (0usize, 0usize);
    for op in st.operations.iter().filter(|o| o.enabled && o.orientation.is_none()) {
        let Some(g) = s.cam.operations.get(&op.id) else {
            missing += 1;
            continue;
        };
        if sigs.iter().find(|x| x.0 == op.id).is_none_or(|x| x.1 != g.signature) {
            stale += 1;
        }
        if let Some(tool) = s.doc.manufacture.tools.get(op.tool) {
            let _ = cam::simulate::simulate(map, tool, &g.toolpath, None, None, None, None, 0.05);
        }
    }
    if missing > 0 {
        issues.push(
            Issue::warning(
                "previous_setup_not_generated",
                format!("{missing} operation(s) of `{}` have no toolpath, so the stock carried over does not show their cuts", st.name),
            )
            .suggest(json!({"command": "cam.generate", "setup": st.id})),
        );
    }
    if stale > 0 {
        issues.push(
            Issue::warning(
                "previous_setup_stale",
                format!("{stale} operation(s) of `{}` are stale; the stock carried over shows their old cuts", st.name),
            )
            .suggest(json!({"command": "cam.generate", "setup": st.id})),
        );
    }
}

/// The stock a setup starts with, as a map at `cell` (or one from the tolerance): its own stock,
/// or what the earlier setup leaves after its operations, turned into this setup's WCS.
fn start_stock(s: &Session, st: &Setup, cell: Option<f64>, tol: f64) -> Result<(cam::setup::StockShape, cam::simulate::StockMap, Vec<Issue>)> {
    start_stock_at(s, st, cell, tol, 0)
}

fn start_stock_at(
    s: &Session,
    st: &Setup,
    cell: Option<f64>,
    tol: f64,
    depth: usize,
) -> Result<(cam::setup::StockShape, cam::simulate::StockMap, Vec<Issue>)> {
    if depth > 32 {
        return Err(EngineError::Other("setups take their stock from each other in a loop".into()));
    }
    let shape = stock_shape_at(s, st, depth)?;
    let err = |e: cam::CamError| EngineError::Other(e.to_string());
    match previous_setup(s, st)? {
        None => {
            let cell = match cell {
                Some(c) => c,
                None => cam::simulate::stock_cell(&shape, tol).map_err(err)?,
            };
            Ok((shape, cam::simulate::StockMap::new(&shape, cell).map_err(err)?, Vec::new()))
        }
        Some(prev) => {
            let (_, mut map, mut issues) = start_stock_at(s, prev, cell, tol, depth + 1)?;
            sweep_setup(s, prev, &mut map, &mut issues);
            let (map, exact) = map.transfer(&prev.wcs, &st.wcs).map_err(err)?;
            if !exact {
                issues.push(Issue::info(
                    "stock_approximate",
                    format!(
                        "`{}` is not turned over along the tool axis of `{}`, so its stock is the box around what `{}` left",
                        st.name, prev.name, prev.name
                    ),
                ));
            }
            Ok((shape, map, issues))
        }
    }
}

/// One link of the chain: the signature before it, the operation, its tool, and the generation
/// id of the toolpath before it.
fn chain_signature(s: &Session, prev: u64, op: &Operation, prev_generation: u64) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    prev.hash(&mut h);
    prev_generation.hash(&mut h);
    // Its name is not what it cuts: a rename keeps it (and the ones after it) current.
    let unnamed = Operation { name: String::new(), ..op.clone() };
    serde_json::to_string(&unnamed).unwrap_or_default().hash(&mut h);
    let tool = s.doc.manufacture.tools.get(op.tool).map(|t| Tool { name: String::new(), ..t.clone() });
    serde_json::to_string(&tool).unwrap_or_default().hash(&mut h);
    h.finish()
}

/// Whether an operation's toolpath is stale: its signature now differs from the one it was
/// generated with.
pub(super) fn is_stale(s: &Session, st: &Setup, op: u64, g: &Generated) -> bool {
    signatures(s, st).iter().find(|(id, _)| *id == op).is_none_or(|(_, sig)| *sig != g.signature)
}

fn operation_move(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.operation.move";
    let id = id_param(p, "operation", cmd)?;
    let m = &s.doc.manufacture;
    let (from_setup, from) = m
        .setups
        .iter()
        .find_map(|st| st.operations.iter().position(|o| o.id == id).map(|i| (st.id, i)))
        .ok_or_else(|| bad(cmd, format!("no operation {id}")))?;
    let setup_of = |other: u64| m.operation(other).map(|(st, _)| st.id).ok_or_else(|| bad(cmd, format!("no operation {other}")));
    // Where it goes: the setup named, or the one of the operation it goes before or after.
    let to_setup = match (p.get("setup"), p.get("before").and_then(Value::as_u64), p.get("after").and_then(Value::as_u64)) {
        (Some(v), ..) => {
            let sid = v.as_u64().ok_or_else(|| bad(cmd, "setup must be a setup id"))?;
            m.setup(sid).map(|st| st.id).ok_or_else(|| bad(cmd, format!("no setup {sid}")))?
        }
        (None, Some(b), _) => setup_of(b)?,
        (None, None, Some(a)) => setup_of(a)?,
        _ => from_setup,
    };
    // The destination's operations without the moved one: the index is into these.
    let others: Vec<u64> = m.setup(to_setup).map(|st| st.operations.iter().map(|o| o.id).filter(|o| *o != id).collect()).unwrap_or_default();
    let n = others.len();
    let pos_of =
        |other: u64| others.iter().position(|o| *o == other).ok_or_else(|| bad(cmd, format!("operation {other} cannot be a place to move {id} to")));
    let to = if let Some(i) = p.get("to").and_then(Value::as_u64) {
        (i as usize).min(n)
    } else if let Some(b) = p.get("before").and_then(Value::as_u64) {
        pos_of(b)?
    } else if let Some(a) = p.get("after").and_then(Value::as_u64) {
        pos_of(a)? + 1
    } else if bool_(p, "up").unwrap_or(false) && to_setup == from_setup {
        from.saturating_sub(1)
    } else if bool_(p, "down").unwrap_or(false) && to_setup == from_setup {
        (from + 1).min(n)
    } else if to_setup != from_setup || p.get("setup").is_some() {
        n
    } else {
        return Err(bad(cmd, "say where: to (index), before or after (an operation id), up or down, or setup (another setup's end)"));
    };
    if to_setup != from_setup || to != from {
        let op = s.doc_mut().manufacture.setup_mut(from_setup).map(|st| st.operations.remove(from));
        if let (Some(op), Some(st)) = (op, s.doc_mut().manufacture.setup_mut(to_setup)) {
            let at = to.min(st.operations.len());
            st.operations.insert(at, op);
        }
    }
    let order: Vec<u64> = s.doc.manufacture.setup(to_setup).map(|st| st.operations.iter().map(|o| o.id).collect()).unwrap_or_default();
    // Moved into another setup, it is measured from that setup's origin and stock: its toolpath
    // goes (it shows as not generated).
    if to_setup != from_setup {
        s.cam.operations.remove(&id);
    }
    let stale_from = if to_setup == from_setup { from.min(to) } else { to };
    Ok(json!({
        "operation": id, "setup": to_setup, "from_setup": from_setup, "index": to, "order": order, "stale_from_index": stale_from,
        "hint": "the moved operation and every one after its old and new places regenerate on the next cam.generate"
    }))
}

fn operation_duplicate(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.operation.duplicate";
    let id = id_param(p, "operation", cmd)?;
    let (setup_id, idx, mut op) = s
        .doc
        .manufacture
        .setups
        .iter()
        .find_map(|st| st.operations.iter().position(|o| o.id == id).map(|i| (st.id, i, st.operations[i].clone())))
        .ok_or_else(|| bad(cmd, format!("no operation {id}")))?;
    op.id = s.doc_mut().manufacture.next_id();
    op.name = format!("{} (copy)", op.name);
    let new_id = op.id;
    if let Some(st) = s.doc_mut().manufacture.setup_mut(setup_id) {
        if st.operations.len() >= 500 {
            return Err(bad(cmd, "a setup holds at most 500 operations"));
        }
        st.operations.insert(idx + 1, op);
    }
    Ok(json!({"operation": new_id, "setup": setup_id, "index": idx + 1}))
}

fn operation_remove(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.operation.remove";
    let id = id_param(p, "operation", cmd)?;
    let m = &mut s.doc_mut().manufacture;
    for st in &mut m.setups {
        if let Some(i) = st.operations.iter().position(|o| o.id == id) {
            st.operations.remove(i);
            s.cam.operations.remove(&id);
            s.cam.hidden.remove(&id);
            return Ok(json!({"removed": id}));
        }
    }
    Err(bad(cmd, format!("no operation {id}")))
}

fn operation_list(s: &mut Session, p: &Value) -> Result<Value> {
    let setup = p.get("setup").and_then(Value::as_u64);
    let ops: Vec<Value> = s
        .doc
        .manufacture
        .setups
        .iter()
        .filter(|st| setup.is_none_or(|id| st.id == id))
        .flat_map(|st| st.operations.iter().map(move |o| (st, o)))
        .map(|(st, o)| operation_brief(s, st, o))
        .collect();
    Ok(json!({"operations": ops}))
}

fn operation_kinds(_s: &mut Session, p: &Value) -> Result<Value> {
    let only = str_(p, "type");
    let mut kinds = Vec::new();
    for name in OpKind::NAMES {
        if only.is_some_and(|o| o != *name) {
            continue;
        }
        let Ok(k) = serde_json::from_value::<OpKind>(json!({"type": name})) else { continue };
        let mut params = serde_json::to_value(&k).unwrap_or(Value::Null);
        if let Value::Object(o) = &mut params {
            o.remove("type");
        }
        kinds.push(json!({
            "type": name,
            "axes": k.axes(),
            "needs_model": k.needs_model(),
            "parameters": params,
            "description": kind_description(name),
        }));
    }
    Ok(json!({
        "kinds": kinds,
        "common": {
            "tool": "tool id", "name": "string", "enabled": true,
            "geometry": "{source: stock | silhouette (within_heights?) | loops | sketch | faces | holes | chains | rails, …}",
            "heights": "{clearance, retract, feed, top, bottom: {from, offset} | absolute number}",
            "linking": cam::linking::Linking::default(),
            "tolerance": 0.01, "stock_to_leave_radial": 0.0, "stock_to_leave_axial": 0.0, "rest_machining": false,
            "orientation": "{origin, z, x} relative to the WCS (3+2 work)",
        },
        "notes": ["a parameter at 0 means its default (40 % of the diameter for a roughing stepover, 10 % for finishing, half the diameter for a stepdown)", "direction: climb | conventional | both (both = zigzag, no retract between passes)"],
    }))
}

fn kind_description(name: &str) -> &'static str {
    match name {
        "face" => {
            "clears the top of the stock with parallel passes down to the model's top unless heights.bottom says otherwise (geometry: stock or loops)"
        }
        "pocket2d" => "contour-parallel pocketing of closed loops; inner loops are islands (geometry: sketch, faces or loops)",
        "adaptive2d" => "engagement-controlled clearing: inside-out rings at the optimal load with trochoids where the cut would be full width",
        "contour2d" => "profiling along loops with the tool outside, inside or on them; roughing and finishing passes, tabs",
        "chamfer2d" => "a chamfer along loops with a chamfer mill",
        "drill" => "drilling cycles at holes (geometry: holes with points or cylindrical faces)",
        "bore" => "helical boring of round holes with an end mill",
        "slot" => "a slot along curves: the tool centre on the curve, offset passes across a wider slot (geometry: sketch, loops or faces)",
        "trace" => "the tool centre follows the curves to the bottom height in depth passes (geometry: sketch, loops or faces)",
        "engrave" => "a V tool's tip follows the curves; width sets the depth from the tool's angle",
        "circular" => "circular milling of round holes larger than the tool: helix in, concentric circles out to the wall",
        "thread" => {
            "thread milling: a helix of the pitch up the hole (or round a boss when external) in radial passes (geometry: holes with the major diameter)"
        }
        "adaptive3d" => "3D adaptive clearing: Z-level roughing with engagement-controlled rings and trochoids at each level",
        "morph" => "3-axis passes morphed between two rails, following the surface (geometry: rails)",
        "laser_cut" => "laser cutting along curves with the kerf offset to a side, in passes (a laser tool; geometry: sketch, loops or faces)",
        "laser_engrave" => "laser engraving: raster fill of the regions inside the loops, then their outline (a laser tool)",
        "turn_face" => "turning on the rotary axis: faces the part's end back to a position (4-axis machine)",
        "turn_profile" => "turning on the rotary axis: the model's profile along the axis, all the way round (4-axis machine)",
        "turn_groove" => "turning on the rotary axis: a groove at a position, of a width and depth (4-axis machine)",
        "turn_thread" => "turning on the rotary axis: a thread of a pitch over a length, in passes; the tool's form is the thread's (4-axis machine)",
        "pocket3d" => "Z-level roughing between the stock and the model surface, with flat-area levels and rest machining",
        "parallel" => "parallel finishing passes following the surface",
        "contour3d" => "waterline finishing: the surface's level contours at each stepdown",
        "scallop" => "constant stepover along the surface",
        "pencil" => "cleans inside corners where the tool touches two faces",
        "spiral" => "an outward spiral from a centre, on the surface",
        "radial" => "rays from a centre, on the surface",
        "morphed_spiral" => "a spiral morphed from the boundary's shape, on the surface",
        "project" => "projects loops or chains onto the surface",
        "horizontal" => "finds flat areas and clears each at its level",
        "steep_shallow" => "waterlines on steep areas, parallel passes on shallow ones",
        "rotary" => "continuous 4-axis: the tool points at the operation frame's x axis and sweeps the surface around it",
        "swarf" => "5-axis: the side of the tool along a wall between a bottom and a top chain (geometry: chains)",
        "multi_axis_contour" => "5-axis: parallel passes with the tool axis on the surface normal, leaned by lead and tilt",
        "flow" => "5-axis: passes morphed between two rails, surface-normal (geometry: rails)",
        _ => "",
    }
}

/// The meshes of the setup's bodies (names, or every solid body not a fixture), tessellated to
/// `tol`, in design coordinates.
pub(super) fn setup_meshes(s: &Session, st: &Setup, tol: f64, fixtures: bool) -> Result<Vec<(String, Arc<Mesh>)>> {
    let state = s.model.state();
    let mut out = Vec::new();
    for b in &state.bodies {
        let wanted = if fixtures {
            st.fixtures.iter().any(|n| n == &b.name)
        } else if st.bodies.is_empty() {
            !st.fixtures.iter().any(|n| n == &b.name)
        } else {
            st.bodies.iter().any(|n| n == &b.name)
        };
        if !wanted {
            continue;
        }
        let mesh = match b.body.mesh(&solidcraft_kernel::MeshTolerance::chord(tol.max(0.002))) {
            Ok(m) => Arc::new(m),
            Err(_) => b.mesh(),
        };
        out.push((b.name.clone(), mesh));
    }
    Ok(out)
}

fn transform_mesh(m: &Mesh, f: impl Fn(Vec3) -> Vec3) -> Mesh {
    Mesh { positions: m.positions.iter().map(|p| f(*p)).collect(), triangles: m.triangles.clone(), ..Default::default() }
}

/// The setup's model bounds in its WCS.
fn setup_model_bounds(s: &Session, st: &Setup) -> Option<Aabb3> {
    let meshes = setup_meshes(s, st, 0.05, false).ok()?;
    let mut b = Aabb3::default();
    for (_, m) in &meshes {
        for p in &m.positions {
            b.add(st.wcs.to_local(*p));
        }
    }
    (!b.is_empty()).then_some(b)
}

/// Joins edge polylines into closed loops by their ends.
fn chain_loops(polys: &[Vec<Vec2>], tol: f64) -> Vec<Vec<Vec2>> {
    let mut used = vec![false; polys.len()];
    let mut loops = Vec::new();
    for start in 0..polys.len() {
        if used[start] || polys[start].len() < 2 {
            continue;
        }
        used[start] = true;
        let mut chain = polys[start].clone();
        let mut guard = 0;
        loop {
            guard += 1;
            let Some(&end) = chain.last() else { break };
            let Some(&first) = chain.first() else { break };
            if chain.len() > 2 && end.dist(first) <= tol {
                chain.pop();
                break;
            }
            if guard > polys.len() + 2 {
                break;
            }
            let mut next: Option<(usize, bool)> = None;
            for (k, pl) in polys.iter().enumerate() {
                if used[k] || pl.len() < 2 {
                    continue;
                }
                if pl[0].dist(end) <= tol {
                    next = Some((k, false));
                    break;
                }
                if pl[pl.len() - 1].dist(end) <= tol {
                    next = Some((k, true));
                    break;
                }
            }
            match next {
                Some((k, rev)) => {
                    used[k] = true;
                    let mut pl = polys[k].clone();
                    if rev {
                        pl.reverse();
                    }
                    chain.extend(pl.into_iter().skip(1));
                }
                None => break,
            }
        }
        if chain.len() >= 3 {
            loops.push(chain);
        }
    }
    loops
}

/// Resolves the operation's geometry selection into the operation frame.
fn resolve_geometry(
    s: &Session,
    st: &Setup,
    op: &Operation,
    to_op: &dyn Fn(Vec3) -> Vec3,
    dir_to_op: &dyn Fn(Vec3) -> Vec3,
    model: Option<&cam::dropcutter::DropMesh>,
    band: (f64, f64),
    notice: &mut Notice,
) -> Result<ResolvedGeometry> {
    let cmd = "cam.generate";
    let tol = op.tolerance;
    let mut g = ResolvedGeometry::default();
    let to_xy = |p: Vec3| {
        let q = to_op(p);
        Vec2::new(q.x, q.y)
    };
    match &op.geometry {
        Geometry::Stock => {}
        Geometry::Silhouette { within_heights } => {
            let Some(m) = model else { return Err(bad(cmd, "silhouette geometry needs model bodies in the setup")) };
            let outline = cam::boundary::outline(m, within_heights.then_some(band), tol).map_err(|e| engine_err(cmd, e))?;
            if let Some(issue) = outline.issue("the part") {
                notice.issue(issue);
            }
            g.loops = outline.loops;
        }
        Geometry::Loops { loops } => {
            g.loops = cam::polyline::normalize_set(loops);
        }
        Geometry::Sketch { feature } => {
            let state = s.model.state();
            let sk = state.sketch(*feature).ok_or_else(|| bad(cmd, format!("no sketch feature {feature}")))?;
            if sk.profiles.is_empty() {
                return Err(bad(cmd, format!("sketch {} has no closed profiles", sk.name)));
            }
            let mut zs = Vec::new();
            let mut loops = Vec::new();
            for prof in &sk.profiles {
                let outer = prof.region.outer.polyline(tol).into_vec();
                let mut l: Vec<Vec2> = Vec::new();
                for q in outer {
                    let w = sk.plane.to_world(q);
                    let o = to_op(w);
                    zs.push(o.z);
                    l.push(Vec2::new(o.x, o.y));
                }
                loops.push(l);
                for h in &prof.region.holes {
                    let pts: Vec<Vec2> = h.polyline(tol).into_vec().into_iter().map(|q| to_xy(sk.plane.to_world(q))).collect();
                    loops.push(pts);
                }
            }
            g.loops = cam::polyline::normalize_set(&loops);
            if let (Some(lo), Some(hi)) = (zs.iter().copied().reduce(f64::min), zs.iter().copied().reduce(f64::max)) {
                if hi - lo > tol * 10.0 {
                    notice.issue(Issue::warning(
                        "sketch_not_level",
                        format!("sketch {} is not perpendicular to the tool axis (z spans {:.2} mm)", sk.name, hi - lo),
                    ));
                }
                g.face_z = Some((lo + hi) * 0.5);
            }
            let n = dir_to_op(sk.plane.normal());
            if n.z.abs() < 0.99 {
                notice.issue(Issue::warning(
                    "sketch_not_level",
                    format!("sketch {} is tilted {:.1}° from the tool axis", sk.name, n.z.abs().clamp(-1.0, 1.0).acos().to_degrees()),
                ));
            }
        }
        Geometry::Faces { points } => {
            let state = s.model.state();
            let mut loops: Vec<Vec<Vec2>> = Vec::new();
            let mut zs = Vec::new();
            for pt in points {
                let picked = super::face::face_at_state(&state, *pt, None)
                    .map_err(|names| bad(cmd, format!("the point {pt:?} is equally near faces of {}", names.join(", "))))?;
                let Some((mesh, face, _, body_name)) = picked else { return Err(bad(cmd, format!("no face near {pt:?}"))) };
                let body = state.body(&body_name).ok_or_else(|| bad(cmd, format!("no body {body_name}")))?;
                match solidcraft_kernel::face_surface(&body.body, face as usize) {
                    Some(solidcraft_kernel::FaceSurface::Cylinder { origin, axis, radius }) => {
                        // A hole: its top centre along the tool axis.
                        let pts: Vec<Vec3> = mesh
                            .triangles
                            .iter()
                            .zip(&mesh.tri_face)
                            .filter(|(_, f)| **f == face)
                            .flat_map(|(t, _)| t.iter().filter_map(|i| mesh.positions.get(*i as usize).copied()))
                            .collect();
                        let ax = axis.vec();
                        let tmax = pts.iter().map(|p| (*p - origin).dot(ax)).fold(f64::NEG_INFINITY, f64::max);
                        let tmin = pts.iter().map(|p| (*p - origin).dot(ax)).fold(f64::INFINITY, f64::min);
                        let a_op = dir_to_op(ax);
                        let top = if a_op.z >= 0.0 { origin + ax * tmax } else { origin + ax * tmin };
                        if a_op.z.abs() < 0.999 {
                            notice.issue(Issue::warning("hole_not_aligned", format!("the hole at {pt:?} is not along the tool axis")));
                        }
                        g.holes.push(to_op(top));
                        g.hole_diameters.resize(g.holes.len() - 1, g.hole_diameter);
                        g.hole_diameters.push(2.0 * radius);
                        if g.hole_diameter > 0.0 && (g.hole_diameter - 2.0 * radius).abs() > tol {
                            notice.issue(Issue::warning(
                                "hole_diameters_differ",
                                format!("holes of {:.3} and {:.3} mm are selected together", g.hole_diameter, 2.0 * radius),
                            ));
                        }
                        g.hole_diameter = 2.0 * radius;
                    }
                    Some(solidcraft_kernel::FaceSurface::Plane { normal, point }) => {
                        let n = dir_to_op(normal.vec());
                        if n.z.abs() < 0.99 {
                            notice.issue(Issue::warning(
                                "face_not_level",
                                format!(
                                    "the face at {pt:?} is tilted {:.1}° from the tool axis; its loops are projected",
                                    n.z.abs().clamp(-1.0, 1.0).acos().to_degrees()
                                ),
                            ));
                        }
                        zs.push(to_op(point).z);
                        let edges: Vec<Vec<Vec2>> = mesh
                            .face_edges(face)
                            .into_iter()
                            .filter_map(|e| mesh.edges.get(e))
                            .map(|pl| pl.iter().map(|p| to_xy(*p)).collect())
                            .collect();
                        let mut face_loops = chain_loops(&edges, tol.max(1e-4) * 10.0);
                        for l in &mut face_loops {
                            *l = cam::polyline::clean(l, tol * 0.1);
                        }
                        loops.extend(face_loops.into_iter().filter(|l| l.len() >= 3));
                    }
                    _ => {
                        // Any other face: its boundary loops as the outline.
                        let edges: Vec<Vec<Vec2>> = mesh
                            .face_edges(face)
                            .into_iter()
                            .filter_map(|e| mesh.edges.get(e))
                            .map(|pl| pl.iter().map(|p| to_xy(*p)).collect())
                            .collect();
                        loops.extend(chain_loops(&edges, tol * 10.0).into_iter().filter(|l| l.len() >= 3));
                        notice.issue(Issue::info("face_not_planar", format!("the face at {pt:?} is not planar; its outline is used")));
                    }
                }
            }
            if !loops.is_empty() {
                g.loops = cam::polyline::normalize_set(&loops);
            }
            if !zs.is_empty() {
                g.face_z = Some(zs.iter().sum::<f64>() / zs.len() as f64);
            }
        }
        Geometry::Holes { points, diameter } => {
            let state = s.model.state();
            for pt in points {
                let mut top = to_op(*pt);
                let mut d = *diameter;
                if let Ok(Some((mesh, face, dist, body_name))) = super::face::face_at_state(&state, *pt, None)
                    && dist < 1.0
                    && let Some(body) = state.body(&body_name)
                    && let Some(solidcraft_kernel::FaceSurface::Cylinder { origin, axis, radius }) =
                        solidcraft_kernel::face_surface(&body.body, face as usize)
                {
                    let pts: Vec<Vec3> = mesh
                        .triangles
                        .iter()
                        .zip(&mesh.tri_face)
                        .filter(|(_, f)| **f == face)
                        .flat_map(|(t, _)| t.iter().filter_map(|i| mesh.positions.get(*i as usize).copied()))
                        .collect();
                    let ax = axis.vec();
                    let tmax = pts.iter().map(|p| (*p - origin).dot(ax)).fold(f64::NEG_INFINITY, f64::max);
                    let tmin = pts.iter().map(|p| (*p - origin).dot(ax)).fold(f64::INFINITY, f64::min);
                    let a_op = dir_to_op(ax);
                    top = to_op(if a_op.z >= 0.0 { origin + ax * tmax } else { origin + ax * tmin });
                    if d <= 0.0 {
                        d = 2.0 * radius;
                    }
                }
                g.holes.push(top);
                // Each hole keeps its own size: holes of different sizes are each bored to theirs.
                g.hole_diameters.push(d);
                g.hole_diameter = d;
            }
        }
        Geometry::Chains { bottom, top } => {
            g.chain_a = bottom.iter().map(|p| to_op(*p)).collect();
            g.chain_b = top.iter().map(|p| to_op(*p)).collect();
        }
        Geometry::Rails { first, second } => {
            g.chain_a = first.iter().map(|p| to_op(*p)).collect();
            g.chain_b = second.iter().map(|p| to_op(*p)).collect();
        }
    }
    let _ = st;
    Ok(g)
}

/// Generates one operation. `rest` is the stock map (WCS) after the previous operations.
/// One operation's inputs, prepared on the caller's thread (geometry resolution reads the
/// session); [`compute`] turns them into a toolpath on any thread.
struct Prepared {
    op: Operation,
    material: Option<cam::kits::Material>,
    setup: u64,
    tool: Tool,
    machine: cam::machine::Machine,
    fibre: Option<Vec2>,
    orient: Frame,
    model_mesh: Option<cam::dropcutter::DropMesh>,
    fixture_mesh: Option<cam::dropcutter::DropMesh>,
    model_bounds_op: Aabb3,
    stock: cam::setup::StockShape,
    heights: cam::linking::ResolvedHeights,
    geometry: ResolvedGeometry,
    notice: Notice,
    signature: u64,
    generation: u64,
}

/// The frame an operation is generated in, relative to the setup's WCS: its own orientation,
/// else for a rotary or turning operation the machine's rotary axis through the setup's origin
/// (so a machine whose A axis lies along Y needs no orientation on every operation), else the
/// WCS.
fn op_frame(st: &Setup, op: &Operation) -> Frame {
    op.orientation.or_else(|| if op.kind.axes() == 4 { st.machine.rotary_frame() } else { None }).unwrap_or(Frame::IDENTITY)
}

#[allow(clippy::too_many_arguments)]
fn prepare_one(
    s: &Session,
    st: &Setup,
    op: &Operation,
    meshes: &[(String, Arc<Mesh>)],
    fixtures: &[(String, Arc<Mesh>)],
    model_bounds_wcs: Option<Aabb3>,
    signature: u64,
    generation: u64,
) -> Result<Prepared> {
    let cmd = "cam.generate";
    let tool = s
        .doc
        .manufacture
        .tools
        .get(op.tool)
        .cloned()
        .ok_or_else(|| bad(cmd, format!("operation {} uses tool {} which does not exist", op.id, op.tool)))?;
    let orient = op_frame(st, op);
    let to_op = |p: Vec3| orient.to_local(st.wcs.to_local(p));
    let dir_to_op = |d: Vec3| orient.dir_to_local(st.wcs.dir_to_local(d));
    let mut notice = Notice::default();
    let model_mesh = if meshes.is_empty() {
        None
    } else {
        Some(cam::dropcutter::DropMesh::from_meshes(meshes.iter().map(|(_, m)| transform_mesh(m, to_op)).collect::<Vec<_>>().iter()))
    };
    let fixture_mesh = if fixtures.is_empty() {
        None
    } else {
        Some(cam::dropcutter::DropMesh::from_meshes(fixtures.iter().map(|(_, m)| transform_mesh(m, to_op)).collect::<Vec<_>>().iter()))
    };
    let model_bounds_op = model_mesh.as_ref().map_or(Aabb3::default(), |m| m.bounds);
    let _ = model_bounds_wcs;
    let stock = stock_shape(s, st).map_err(|e| bad(cmd, e.to_string()))?;
    let stock_z = stock.z_range_in(&orient);
    let model_z = if model_bounds_op.is_empty() { stock_z } else { (model_bounds_op.min.z, model_bounds_op.max.z) };
    let mut heights = op.heights.resolve(stock_z, model_z).map_err(|e| engine_err(cmd, e))?;
    let band = (heights.bottom, heights.top);
    let geometry = resolve_geometry(s, st, op, &to_op, &dir_to_op, model_mesh.as_ref(), band, &mut notice)?;
    if let Some(fz) = geometry.face_z
        && matches!(op.kind, OpKind::Pocket2d { .. } | OpKind::Adaptive2d { .. } | OpKind::Contour2d { .. })
        && op.heights.bottom == cam::linking::Heights::default().bottom
    {
        // The floor of a picked face is where the cut ends; the selection's top is the stock top.
        heights.bottom = fz;
        notice.value("bottom_from_face_mm", r3(fz));
    }
    // Facing covers the whole stock at every level: below the model's top it cuts into the part
    // (designs saved before Face defaulted to the model's top end at the model's bottom).
    if matches!(op.kind, OpKind::Face { .. }) && !model_bounds_op.is_empty() && heights.bottom < model_z.1 - 1e-6 {
        notice.issue(
            Issue::warning(
                "face_below_model_top",
                format!(
                    "this Face ends {:.2} mm below the model's top, so it cuts into the part across the whole stock; facing usually ends at the model's top",
                    model_z.1 - heights.bottom
                ),
            )
            .suggest(json!({"command": "cam.operation.set", "operation": op.id, "heights": {"bottom": {"from": "model_top", "offset": 0}}})),
        );
    }
    Ok(Prepared {
        op: op.clone(),
        material: s.doc.manufacture.material,
        setup: st.id,
        tool,
        machine: st.machine.clone(),
        fibre: st.fibre_deg.map(|a| {
            let (y, x) = a.to_radians().sin_cos();
            let d = orient.dir_to_local(Vec3::new(x, y, 0.0));
            Vec2::new(d.x, d.y)
        }),
        orient,
        model_mesh,
        fixture_mesh,
        model_bounds_op,
        stock,
        heights,
        geometry,
        notice,
        signature,
        generation,
    })
}

/// The toolpath of a prepared operation, with the stock left by the operations before it for
/// rest machining.
fn compute(pr: Prepared, rest: Option<&cam::simulate::StockMap>) -> Generated {
    let Prepared {
        op,
        material,
        setup,
        tool,
        machine,
        fibre,
        orient,
        model_mesh,
        fixture_mesh,
        model_bounds_op,
        stock,
        heights,
        geometry,
        mut notice,
        signature,
        generation,
    } = pr;
    let rest_map = match rest {
        Some(r) if op.rest_machining => {
            if op.orientation.is_some() {
                notice.issue(Issue::info(
                    "rest_orientation",
                    "rest machining ignores the stock left by earlier operations when the operation is oriented away from the WCS",
                ));
                None
            } else {
                Some(r.tops())
            }
        }
        _ => None,
    };
    let rest_map = rest_map.as_ref();
    let has_selection = !geometry.loops.is_empty();
    let has_model = model_mesh.as_ref().is_some_and(|m| !m.is_empty());
    let ctx = Context {
        tool: &tool,
        model: model_mesh.as_ref(),
        fixtures: fixture_mesh.as_ref(),
        model_bounds: model_bounds_op,
        stock,
        frame: orient,
        heights,
        geometry,
        tolerance: op.tolerance,
        stock_to_leave_radial: op.stock_to_leave_radial,
        stock_to_leave_axial: op.stock_to_leave_axial,
        rest: rest_map,
        rest_floor: rest_map.and(rest.and_then(|r| r.floor.as_ref())),
        boundary: cam::boundary::Plan::new(&op.boundary, &op.kind, has_selection, has_model, rest_map.is_some()),
        boundary_cache: Default::default(),
        fibre,
        accelerated: Default::default(),
    };
    let (tp, n) = match cam::ops::generate(&op, &ctx) {
        Ok(x) => x,
        Err(e) => {
            let mut n = Notice::new(format!("{}: {e}", op.kind.type_name()));
            n.issue(Issue::error("generation_failed", e.to_string()));
            (Toolpath::new(), n)
        }
    };
    notice.merge(n);
    // Which boundary the operation machined within, and why.
    if let Some(rep) = ctx.boundary_report() {
        rep.add_to(&mut notice);
    }
    // To the WCS.
    let mut tp_wcs = tp.transformed(|p| orient.to_world(p), |a| orient.dir_to_world(a));
    // (The stock is in the setup's frame: a tilted operation's entries are not.)
    if let Some(stock) = rest.filter(|_| op.orientation.is_none())
        && let Err(e) = cam::ops::ramp_finishing_entries(&op, &tool, &mut tp_wcs, stock, &mut notice)
    {
        notice.issue(Issue::error("generation_failed", e.to_string()));
    }
    let stats = tp_wcs.stats(machine.rapid_feed, None);
    if op.kind.axes() > machine.axis_count() {
        notice.issue(
            Issue::warning(
                "machine_axes",
                format!("the toolpath tilts the tool but the setup's machine `{}` has {} axes", machine.name, machine.axis_count()),
            )
            .suggest(json!({"command": "cam.machine.set", "machine": if op.kind.axes() == 4 { "four_axis_a" } else { "trunnion_ac" }})),
        );
    }
    // What the machine objects to (speeds, feeds, collets, work area).
    for issue in machine.check(&tool, &tp_wcs) {
        notice.issue(issue);
    }
    // What a roughing cut asks of the spindle, for the job's material.
    if let Some(e) = cam::load::engagement(&op.kind, &tool)
        && !tp_wcs.is_empty()
    {
        match material {
            Some(m) => {
                if let Some(load) = cam::load::estimate(&tool, e, m, &machine) {
                    notice.value("spindle_load", json!(load));
                    for issue in cam::load::issues(&load, e, &tool, m, machine.axis_drive) {
                        notice.issue(issue);
                    }
                }
            }
            None => {
                notice.issue(
                    Issue::info("material_unknown", "the job's material is not set, so the spindle load is not estimated")
                        .suggest(json!({"command": "cam.job.set", "material": "aluminium"})),
                );
            }
        }
    }
    Generated { toolpath: Arc::new(tp_wcs), notice, stats, frame: orient, setup, signature, generation }
}

/// One step of a setup's generation, in order.
enum Step {
    /// Suppressed: reported as disabled.
    Disabled { id: u64, name: String, kind: &'static str },
    /// Not asked for (`operation` named another one), but generated: its toolpath still removes
    /// stock for the ones after it.
    Sweep { tool: Tool, toolpath: Arc<Toolpath> },
    /// Unchanged since it was generated: kept, and swept.
    Reuse { id: u64, name: String, kind: &'static str, tool: Tool, generated: Arc<Generated>, oriented: bool },
    /// To generate.
    Generate { id: u64, name: String, kind: &'static str, tool_id: u64, oriented: bool, prepared: Box<Prepared> },
    /// Its inputs could not be prepared (a missing tool, geometry that does not resolve).
    Failed { id: u64, name: String, kind: &'static str, tool_id: u64, setup: u64, frame: Frame, signature: u64, generation: u64, error: String },
}

struct SetupJob {
    id: u64,
    name: String,
    steps: Vec<Step>,
    stock_map: Option<cam::simulate::StockMap>,
    notice: Notice,
    /// The stock comes from an earlier setup: which, and the two WCSs. When that setup is in
    /// this job its finished stock is used, else `stock_map` already holds what it left.
    inherit: Option<(u64, Frame, Frame)>,
    /// A later setup in this job takes its stock from this one: sweep every operation.
    feeds_next: bool,
}

/// A generation prepared on the window thread: everything [`GenerateJob::run`] needs, which may
/// run on another thread. `operations` lists the ones it will generate, in order.
pub struct GenerateJob {
    setups: Vec<SetupJob>,
    pub operations: Vec<u64>,
    revision: u64,
}

/// What a running generation reports.
pub enum GenerateEvent {
    /// This operation's toolpath is being computed.
    Started(u64),
    /// This operation's toolpath is ready.
    Done(u64, Arc<Generated>),
    /// Every setup is done: the same result `cam.generate` returns.
    Finished(Value),
}

/// Prepares a generation (`cam.generate`'s parameters): resolves each operation's geometry and
/// meshes, and works out which operations are stale.
pub fn prepare_generate(s: &Session, p: &Value) -> Result<GenerateJob> {
    let cmd = "cam.generate";
    let only_setup = p.get("setup").and_then(Value::as_u64);
    let only_op = p.get("operation").and_then(Value::as_u64);
    if let Some(id) = only_setup
        && s.doc.manufacture.setup(id).is_none()
    {
        return Err(bad(cmd, format!("no setup {id}")));
    }
    if let Some(id) = only_op
        && s.doc.manufacture.operation(id).is_none()
    {
        return Err(bad(cmd, format!("no operation {id}")));
    }
    let setups: Vec<&Setup> = s
        .doc
        .manufacture
        .setups
        .iter()
        .filter(|st| only_setup.is_none_or(|id| st.id == id) && only_op.is_none_or(|id| st.operations.iter().any(|o| o.id == id)))
        .collect();
    if setups.is_empty() {
        return Err(bad(cmd, "no setup to generate (cam.setup.create first)"));
    }
    let all = bool_(p, "all").unwrap_or(false);
    // `chain` with `operation`: the operation's whole chain through it and below. The stale
    // operations above it (its dependencies) regenerate, it regenerates, and so does every one
    // below (they depend on it).
    let chain = bool_(p, "chain").unwrap_or(false) && only_op.is_some();
    let (only_op, force) = if chain { (None, only_op) } else { (only_op, None) };
    let mut jobs: Vec<SetupJob> = Vec::new();
    let mut operations = Vec::new();
    let mut ends: BTreeMap<u64, (u64, u64)> = BTreeMap::new();
    for st in setups {
        let tol = st.operations.iter().filter(|o| o.enabled).map(|o| o.tolerance).fold(0.05, f64::min).max(0.002);
        let meshes = setup_meshes(s, st, tol, false)?;
        let fixtures = setup_meshes(s, st, tol, true)?;
        let model_bounds = setup_model_bounds(s, st);
        let mut notice = Notice::default();
        if meshes.is_empty() {
            notice.issue(Issue::warning("no_bodies", "the setup has no bodies: only 2D operations on explicit loops and swarf on chains can run"));
        }
        // Progressive stock for rest machining (3-axis in the WCS): the setup's own, or what
        // the setup before it leaves.
        let prev = previous_setup(s, st).map_err(|e| bad(cmd, e.to_string()))?;
        let inherit = prev.map(|p| (p.id, p.wcs, st.wcs));
        let in_job = inherit.as_ref().is_some_and(|(from, _, _)| jobs.iter().any(|j| j.id == *from));
        let stock_map = if in_job {
            None
        } else if prev.is_some() {
            match start_stock(s, st, None, 0.1) {
                Ok((_, map, issues)) => {
                    for i in issues {
                        notice.issue(i);
                    }
                    Some(map)
                }
                Err(e) => {
                    notice.issue(Issue::warning("stock_from_setup", e.to_string()));
                    None
                }
            }
        } else {
            let shape = model_bounds.as_ref().and_then(|b| st.stock.resolve(b).ok());
            shape.as_ref().and_then(|sh| cam::simulate::stock_cell(sh, 0.1).ok().and_then(|c| cam::simulate::StockMap::new(sh, c).ok()))
        };
        if let Some((from, _, _)) = &inherit
            && let Some(j) = jobs.iter_mut().find(|j| j.id == *from)
        {
            j.feeds_next = true;
        }
        // The chain in order, with the generation ids this job gives the toolpaths it makes: once
        // an operation regenerates, every one below it has a new signature and regenerates too
        // (or, when only one operation was asked for, is left stale).
        let mut prev_sig = setup_signature_with(s, st, &ends);
        let mut prev_generation = 0u64;
        let mut steps = Vec::new();
        for op in &st.operations {
            let sig = chain_signature(s, prev_sig, op, prev_generation);
            prev_sig = sig;
            let cached = s.cam.operations.get(&op.id).cloned();
            prev_generation = cached.as_ref().map_or(0, |g| g.generation);
            let tool = s.doc.manufacture.tools.get(op.tool).cloned();
            let kind = op.kind.type_name();
            if only_op.is_some_and(|id| id != op.id) {
                if op.enabled
                    && op.orientation.is_none()
                    && let (Some(g), Some(tool)) = (cached, tool)
                {
                    steps.push(Step::Sweep { tool, toolpath: g.toolpath.clone() });
                }
                continue;
            }
            if !op.enabled {
                steps.push(Step::Disabled { id: op.id, name: op.name.clone(), kind });
                continue;
            }
            // Parametric: an operation whose signature (its definition, tool, setup, the model
            // and every operation before it) is unchanged keeps its toolpath.
            if !all
                && only_op.is_none()
                && force != Some(op.id)
                && let (Some(g), Some(tool)) = (cached.as_ref().filter(|g| g.signature == sig), tool.clone())
            {
                steps.push(Step::Reuse { id: op.id, name: op.name.clone(), kind, tool, generated: g.clone(), oriented: op.orientation.is_some() });
                continue;
            }
            operations.push(op.id);
            let generation = next_generation();
            prev_generation = generation;
            match prepare_one(s, st, op, &meshes, &fixtures, model_bounds, sig, generation) {
                Ok(prepared) => steps.push(Step::Generate {
                    id: op.id,
                    name: op.name.clone(),
                    kind,
                    tool_id: op.tool,
                    oriented: op.orientation.is_some(),
                    prepared: Box::new(prepared),
                }),
                Err(e) => steps.push(Step::Failed {
                    id: op.id,
                    name: op.name.clone(),
                    kind,
                    tool_id: op.tool,
                    setup: st.id,
                    frame: op_frame(st, op),
                    signature: sig,
                    generation,
                    error: e.to_string(),
                }),
            }
        }
        ends.insert(st.id, (prev_sig, prev_generation));
        jobs.push(SetupJob { id: st.id, name: st.name.clone(), steps, stock_map, notice, inherit: inherit.filter(|_| in_job), feeds_next: false });
    }
    Ok(GenerateJob { setups: jobs, operations, revision: s.geometry_revision })
}

impl GenerateJob {
    /// Computes the toolpaths in order, sweeping the stock through each so rest machining sees
    /// what came before, and reports each step to `report`.
    pub fn run(self, mut report: impl FnMut(GenerateEvent)) {
        let mut out_setups = Vec::new();
        let mut total_time = 0.0;
        let mut worst = "ok";
        let (mut regenerated, mut reused) = (0usize, 0usize);
        let sweep = |sm: &mut Option<cam::simulate::StockMap>, tool: &Tool, tp: &Toolpath| {
            if let Some(sm) = sm.as_mut() {
                let _ = cam::simulate::simulate(sm, tool, tp, None, None, None, None, 0.05);
            }
        };
        let worse = |status: &'static str, worst: &mut &'static str| {
            if status == "error" || (status == "warning" && *worst == "ok") {
                *worst = status;
            }
        };
        // The stock each setup finished with, for the setups that carry it over.
        let mut finals: BTreeMap<u64, cam::simulate::StockMap> = BTreeMap::new();
        for mut job in self.setups {
            let mut ops_out = Vec::new();
            if let Some((from, from_wcs, to_wcs)) = job.inherit
                && let Some(done) = finals.get(&from)
            {
                match done.transfer(&from_wcs, &to_wcs) {
                    Ok((map, exact)) => {
                        if !exact {
                            job.notice.issue(Issue::info("stock_approximate", "the setup is not turned over along the earlier setup's tool axis, so its stock is the box around what that setup left"));
                        }
                        job.stock_map = Some(map);
                    }
                    Err(e) => {
                        job.notice.issue(Issue::warning("stock_from_setup", e.to_string()));
                    }
                }
            }
            // Sweeping the stock only matters for an operation generated after it, or for a
            // setup that carries this one's stock over.
            let last_generate =
                if job.feeds_next { job.steps.len() } else { job.steps.iter().rposition(|st| matches!(st, Step::Generate { .. })).unwrap_or(0) };
            let steps = std::mem::take(&mut job.steps);
            for (k, step) in steps.into_iter().enumerate() {
                let needed = k < last_generate;
                match step {
                    Step::Disabled { id, name, kind } => ops_out.push(json!({"id": id, "name": name, "type": kind, "status": "disabled"})),
                    Step::Sweep { tool, toolpath } => {
                        if needed {
                            sweep(&mut job.stock_map, &tool, &toolpath);
                        }
                    }
                    Step::Reuse { id, name, kind, tool, generated: g, oriented } => {
                        if !oriented && needed {
                            sweep(&mut job.stock_map, &tool, &g.toolpath);
                        }
                        total_time += g.stats.time_s;
                        worse(g.notice.status(), &mut worst);
                        reused += 1;
                        ops_out.push(json!({
                            "id": id, "name": name, "type": kind, "tool": tool.id,
                            "status": g.notice.status(), "notice": g.notice.to_json(), "stats": g.stats, "reused": true,
                        }));
                    }
                    Step::Generate { id, name, kind, tool_id, oriented, prepared } => {
                        report(GenerateEvent::Started(id));
                        let tool = prepared.tool.clone();
                        let op = prepared.op.clone();
                        let mut g = compute(*prepared, job.stock_map.as_ref());
                        // The stock is in the setup's frame: a tilted operation's entries are not.
                        if let Some(issue) = cam::ops::check_entries(&op, &tool, &g.toolpath, job.stock_map.as_ref().filter(|_| !oriented)) {
                            g.notice.issue(issue);
                        }
                        let g = Arc::new(g);
                        if !oriented && needed {
                            sweep(&mut job.stock_map, &tool, &g.toolpath);
                        }
                        regenerated += 1;
                        total_time += g.stats.time_s;
                        worse(g.notice.status(), &mut worst);
                        ops_out.push(json!({
                            "id": id, "name": name, "type": kind, "tool": tool_id,
                            "status": g.notice.status(), "notice": g.notice.to_json(), "stats": g.stats,
                        }));
                        report(GenerateEvent::Done(id, g));
                    }
                    Step::Failed { id, name, kind, tool_id, setup, frame, signature, generation, error } => {
                        report(GenerateEvent::Started(id));
                        let mut n = Notice::new(error.clone());
                        n.issue(Issue::error("generation_failed", error));
                        let g = Arc::new(Generated {
                            toolpath: Arc::new(Toolpath::new()),
                            notice: n,
                            stats: ToolpathStats::default(),
                            frame,
                            setup,
                            signature,
                            generation,
                        });
                        regenerated += 1;
                        worse("error", &mut worst);
                        ops_out.push(json!({
                            "id": id, "name": name, "type": kind, "tool": tool_id,
                            "status": "error", "notice": g.notice.to_json(), "stats": g.stats,
                        }));
                        report(GenerateEvent::Done(id, g));
                    }
                }
            }
            job.notice.value("time_s", r3(ops_out.iter().filter_map(|o| o["stats"]["time_s"].as_f64()).sum::<f64>()));
            if let Some(sm) = &job.stock_map
                && regenerated > 0
            {
                job.notice.value("remaining_stock_mm3", r3(sm.volume()));
            }
            out_setups.push(json!({"id": job.id, "name": job.name, "operations": ops_out, "notice": job.notice.to_json()}));
            if job.feeds_next
                && let Some(map) = job.stock_map.take()
            {
                finals.insert(job.id, map);
            }
        }
        report(GenerateEvent::Finished(json!({
            "setups": out_setups, "status": worst, "time_s": r3(total_time), "revision": self.revision,
            "regenerated": regenerated, "reused": reused,
            "hint": "cam.notices lists every operation's report; cam.simulate checks the stock; cam.post writes the G-code",
        })));
    }
}

/// Keeps a finished operation's toolpath, unless the operation was deleted meanwhile.
pub fn accept_generated(s: &mut Session, op: u64, g: Arc<Generated>) {
    if s.doc.manufacture.operation(op).is_some() {
        s.cam.operations.insert(op, g);
    }
}

fn generate(s: &mut Session, p: &Value) -> Result<Value> {
    let job = prepare_generate(s, p)?;
    let mut done = Vec::new();
    let mut result = Value::Null;
    job.run(|e| match e {
        GenerateEvent::Done(id, g) => done.push((id, g)),
        GenerateEvent::Finished(v) => result = v,
        GenerateEvent::Started(_) => {}
    });
    for (id, g) in done {
        accept_generated(s, id, g);
    }
    Ok(result)
}

fn toolpath(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.toolpath";
    let id = id_param(p, "operation", cmd)?;
    let g = s.cam.operations.get(&id).cloned().ok_or_else(|| bad(cmd, format!("operation {id} has no toolpath; run cam.generate")))?;
    let offset = p.get("offset").and_then(Value::as_u64).unwrap_or(0) as usize;
    let limit = p.get("limit").and_then(Value::as_u64).unwrap_or(2000).clamp(1, 200_000) as usize;
    let design = str_(p, "coordinates") == Some("design");
    let wcs = s.doc.manufacture.setup(g.setup).map(|st| st.wcs).unwrap_or(Frame::IDENTITY);
    let z = Vec3::new(0.0, 0.0, 1.0);
    let tilts = g.toolpath.moves.iter().any(|m| (m.axis - z).len() > 1e-6);
    let moves: Vec<Value> = g
        .toolpath
        .moves
        .iter()
        .skip(offset)
        .take(limit)
        .map(|m| {
            let (to, axis) = if design { (wcs.to_world(m.to), wcs.dir_to_world(m.axis)) } else { (m.to, m.axis) };
            let kind = match m.kind {
                MoveKind::Rapid => "rapid",
                MoveKind::Cut => "cut",
                MoveKind::Plunge => "plunge",
                MoveKind::Ramp => "ramp",
                MoveKind::Lead => "lead",
                MoveKind::Link => "link",
                MoveKind::Retract => "retract",
            };
            let mut v = json!([kind, r3(to.x), r3(to.y), r3(to.z), r3(m.feed)]);
            if tilts && let Value::Array(a) = &mut v {
                a.push(json!([r3(axis.x), r3(axis.y), r3(axis.z)]));
            }
            v
        })
        .collect();
    let bounds = g.toolpath.bounds().map(|(lo, hi)| json!({"min": lo, "max": hi}));
    Ok(json!({
        "operation": id, "coordinates": if design { "design" } else { "wcs" }, "total": g.toolpath.len(), "offset": offset, "returned": moves.len(),
        "format": "[kind, x, y, z, feed_mm_min] plus [ax, ay, az] on every move when the toolpath tilts the tool",
        "moves": moves, "bounds": bounds, "stats": g.stats, "cycles": g.toolpath.cycles.len(), "stale": s.doc.manufacture.operation(id).is_none_or(|(st, _)| is_stale(s, st, id, &g)),
    }))
}

fn simulate(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.simulate";
    let id = setup_param(s, p, cmd)?;
    let st = s.doc.manufacture.setup(id).cloned().ok_or_else(|| bad(cmd, format!("no setup {id}")))?;
    let tol = num(p, "tolerance").unwrap_or(0.05).clamp(0.005, 5.0);
    let meshes = setup_meshes(s, &st, tol, false)?;
    let fixtures = setup_meshes(s, &st, tol, true)?;
    setup_model_bounds(s, &st).ok_or_else(|| bad(cmd, "the setup has no bodies to simulate against"))?;
    let (shape, mut stock, carried) = start_stock(s, &st, None, tol).map_err(|e| bad(cmd, e.to_string()))?;
    let cell = stock.map.cell;
    let to_wcs = |q: Vec3| st.wcs.to_local(q);
    let model = cam::dropcutter::DropMesh::from_meshes(meshes.iter().map(|(_, m)| transform_mesh(m, to_wcs)).collect::<Vec<_>>().iter());
    let fixture = if fixtures.is_empty() {
        None
    } else {
        Some(cam::dropcutter::DropMesh::from_meshes(fixtures.iter().map(|(_, m)| transform_mesh(m, to_wcs)).collect::<Vec<_>>().iter()))
    };
    let model_map = cam::simulate::model_map(&model, &stock.map, shape.bounds().min.z - 1.0);
    let initial = stock.volume();
    // The depth check replays the whole program on the starting stock first.
    let (program, _, _) = sim_program(s, &st)?;
    let (over_depth, steps) = program_over_depth(&st, &program, &stock);
    // What the setup starts from: a surface is uncut only where its operations came down.
    let start_z = stock.map.z.clone();
    let mut ops_out = Vec::new();
    let mut total = cam::simulate::SimulationReport::default();
    let mut missing = Vec::new();
    for op in st.operations.iter().filter(|o| o.enabled) {
        let Some(g) = s.cam.operations.get(&op.id).cloned() else {
            missing.push(op.id);
            continue;
        };
        let Some(tool) = s.doc.manufacture.tools.get(op.tool) else { continue };
        // What the operation was asked to take from the model (its tolerance, an over-cut) is no gouge.
        let allow = cam::simulate::CutAllowance::of(op);
        let mut rep =
            cam::simulate::simulate_operation(&mut stock, tool, &g.toolpath, None, Some(&model_map), Some(&model), fixture.as_ref(), tol, &allow)
                .map_err(|e| engine_err(cmd, e))?;
        if let Some(k) = program.iter().position(|o| o.id == op.id) {
            rep.set_over_depth(&over_depth, &program, &steps, Some(k));
        }
        // A thread, a trace or an engraving goes into the model on purpose.
        if op.kind.cuts_into_model() {
            (rep.gouge_moves, rep.gouge_move_worst) = (0, None);
        }
        if let Some(w) = &mut rep.gouge_move_worst {
            w.operation = Some(op.id);
            if total.gouge_move_worst.is_none_or(|t| w.depth_mm > t.depth_mm) {
                total.gouge_move_worst = Some(*w);
            }
        }
        total.gouge_moves += rep.gouge_moves;
        total.removed_volume_mm3 += rep.removed_volume_mm3;
        total.rapid_collisions += rep.rapid_collisions;
        total.shank_collisions += rep.shank_collisions;
        total.holder_collisions += rep.holder_collisions;
        total.fixture_collisions += rep.fixture_collisions;
        total.swept_moves += rep.swept_moves;
        total.checked_moves += rep.checked_moves;
        if rep.accelerator.is_some() {
            total.accelerator.clone_from(&rep.accelerator);
        }
        total.gouge_cells = total.gouge_cells.max(rep.gouge_cells);
        total.gouge_max_mm = total.gouge_max_mm.max(rep.gouge_max_mm);
        ops_out.push(json!({"id": op.id, "name": op.name, "type": op.kind.type_name(), "report": rep, "notice": rep.notice().to_json(), "stale": is_stale(s, &st, op.id, &g)}));
    }
    // Final rest and gouges from the finished stock.
    let final_rep = cam::simulate::simulate(
        &mut stock,
        &Tool::new(0, "none", ToolKind::FlatEnd, 1e-3),
        &Toolpath::new(),
        None,
        Some(&model_map),
        None,
        None,
        tol,
    )
    .map_err(|e| engine_err(cmd, e))?;
    total.remaining_volume_mm3 = stock.volume();
    total.rest_volume_mm3 = final_rep.rest_volume_mm3;
    total.rest_max_mm = final_rep.rest_max_mm;
    total.rest_on_part_mm3 = final_rep.rest_on_part_mm3;
    total.rest_on_part_max_mm = final_rep.rest_on_part_max_mm;
    (total.uncut_area_mm2, total.uncut_at) = cam::simulate::uncut(&stock, &start_z, &model_map, tol);
    // What lies under the part's own overhangs: the uncut check sees only the top view.
    let sb = shape.bounds();
    let footprint = solidcraft_geom::Aabb2 { min: Vec2::new(sb.min.x, sb.min.y), max: Vec2::new(sb.max.x, sb.max.y) };
    (total.hidden_area_mm2, total.hidden_at) = cam::simulate::hidden(&model, Some(&footprint), cell, tol);
    total.gouge_cells = final_rep.gouge_cells;
    total.gouge_max_mm = final_rep.gouge_max_mm;
    total.set_over_depth(&over_depth, &program, &steps, None);
    let mut notice = total.notice();
    notice.value("initial_stock_mm3", r3(initial));
    if let Ok(Some(prev)) = previous_setup(s, &st) {
        notice.value("stock_from_setup", prev.id);
    }
    for i in carried {
        notice.issue(i);
    }
    notice.value("cell_mm", r3(cell));
    if !missing.is_empty() {
        notice.issue(
            Issue::warning("not_generated", format!("{} operation(s) have no toolpath yet; run cam.generate", missing.len()))
                .suggest(json!({"command": "cam.generate", "setup": id})),
        );
    }
    let bare: std::collections::BTreeSet<&str> = st
        .operations
        .iter()
        .filter(|o| o.enabled)
        .filter_map(|o| s.doc.manufacture.tools.get(o.tool))
        .filter(|t| super::cam_verify::holder_unknown(t))
        .map(|t| t.name.as_str())
        .collect();
    if !bare.is_empty() {
        let mut i = super::cam_verify::holder_issue(&bare);
        i.severity = cam::Severity::Info;
        notice.issue(i);
    }
    let model_volume = meshes.iter().filter_map(|(_, m)| m.measure().volume.is_finite().then_some(m.measure().volume)).sum::<f64>();
    notice.value("model_volume_mm3", r3(model_volume));
    Ok(json!({"setup": id, "operations": ops_out, "total": total, "notice": notice.to_json(), "missing": missing}))
}

fn post(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.post";
    let id = setup_param(s, p, cmd)?;
    let st = s.doc.manufacture.setup(id).cloned().ok_or_else(|| bad(cmd, format!("no setup {id}")))?;
    // A program for a machine nobody named was checked against nothing: refused unless asked for.
    if !st.machine.is_known() && !bool_(p, "allow_unknown_machine").unwrap_or(false) {
        return Err(bad(
            cmd,
            format!(
                "machine_unknown: setup `{}` uses `{}`, which has no limits, so this program was checked against nothing; name the machine with cam.machine.set (cam.machine.list, or cam.machine.define a new one), or pass allow_unknown_machine: true",
                st.name, st.machine.name
            ),
        ));
    }
    let post_id = str_(p, "post").unwrap_or(cam::post::Post::default_for(&st.machine));
    let mut post =
        cam::post::Post::builtin(post_id).ok_or_else(|| bad(cmd, format!("unknown post `{post_id}`: {}", cam::post::Post::BUILTIN.join(" | "))))?;
    if let Some(n) = p.get("line_numbers").and_then(Value::as_u64) {
        post.line_numbers = n.min(1000) as u32;
    }
    if let Some(c) = bool_(p, "canned_cycles") {
        post.canned_cycles = c;
    }
    let program = str_(p, "program").map(str::to_string).unwrap_or_else(|| if st.program.is_empty() { st.name.clone() } else { st.program.clone() });
    let mut missing = Vec::new();
    let mut held: Vec<(String, Tool, Arc<Toolpath>)> = Vec::new();
    let mut stale = Vec::new();
    for op in st.operations.iter().filter(|o| o.enabled) {
        let Some(g) = s.cam.operations.get(&op.id).cloned() else {
            missing.push(op.id);
            continue;
        };
        if is_stale(s, &st, op.id, &g) {
            stale.push(op.name.clone());
        }
        let tool = s.doc.manufacture.tools.get(op.tool).cloned().ok_or_else(|| bad(cmd, format!("operation {} uses a missing tool", op.id)))?;
        held.push((op.name.clone(), tool, g.toolpath.clone()));
    }
    if held.is_empty() {
        return Err(bad(cmd, "nothing to post: run cam.generate first"));
    }
    // The finished part against the body, before anything is written.
    let unverified_ok = bool_(p, "allow_unverified").unwrap_or(false);
    let checked = super::cam_verify::before_post(s, id)?;
    let checked_info = checked.notice["info"].as_str().unwrap_or("").to_string();
    let refused = matches!(checked.result, VerifyResult::Fail | VerifyResult::OutOfDate);
    if refused && !unverified_ok {
        let why: Vec<&str> = checked.notice["issues"]
            .as_array()
            .into_iter()
            .flatten()
            .filter(|i| i["severity"] == "error")
            .filter_map(|i| i["message"].as_str())
            .collect();
        return Err(bad(
            cmd,
            format!("unverified: {checked_info}. {}. See cam.verify; fix it, or pass allow_unverified: true to post it as it is", why.join("; ")),
        ));
    }
    let ops: Vec<cam::post::PostOperation> = held.iter().map(|(n, t, tp)| cam::post::PostOperation { name: n, tool: t, toolpath: tp }).collect();
    let tol = st.operations.iter().map(|o| o.tolerance).fold(0.01, f64::min);
    let prog = cam::post::post_program(&post, &st.machine, &program, &ops, tol).map_err(|e| engine_err(cmd, e))?;
    let mut notice = prog.notice.clone();
    if refused {
        notice.issue(Issue::warning("unverified", format!("posted although the check of the finished part did not pass: {checked_info}")));
    } else if checked.result == VerifyResult::NotChecked {
        notice.issue(Issue::warning("not_checked", checked_info));
    }
    if !missing.is_empty() {
        notice.issue(
            Issue::warning("not_generated", format!("{} operation(s) were left out: no toolpath yet", missing.len()))
                .suggest(json!({"command": "cam.generate", "setup": id})),
        );
    }
    if !stale.is_empty() {
        notice.issue(
            Issue::warning(
                "stale",
                format!("{} operation(s) changed since they were generated and were posted as they were: {}", stale.len(), stale.join(", ")),
            )
            .suggest(json!({"command": "cam.generate", "setup": id})),
        );
    }
    let mut written = None;
    if let Some(path) = str_(p, "path") {
        let path = path.trim();
        if path.is_empty() {
            return Err(bad(cmd, "`path` must not be empty"));
        }
        solidcraft_io::vfs::write(path, prog.gcode.as_bytes()).map_err(|e| EngineError::Other(format!("{path}: {e}")))?;
        written = Some(path.to_string());
        s.echo(format!("wrote {path}"));
    }
    let gcode = if prog.gcode.len() <= 2_000_000 { Some(prog.gcode.clone()) } else { None };
    Ok(
        json!({"setup": id, "post": post.id, "machine": st.machine.name, "program": program, "lines": prog.lines, "bytes": prog.gcode.len(), "path": written, "gcode": gcode, "notice": notice.to_json(), "missing": missing, "verified": checked.result}),
    )
}

/// The depth check over a setup's program (`cam.simulate` and the simulation view): each
/// cutting move replayed on `stock`, as it stands before the move, against its operation's
/// stepdown ([`cam::simulate::over_depth`]). Returns the over-deep moves and the stepdown of
/// each operation of `program` (`None`: the kind has none and is not checked).
fn program_over_depth(
    st: &Setup,
    program: &[cam::simulate::SimOperation],
    stock: &cam::simulate::StockMap,
) -> (Vec<cam::simulate::OverDepth>, Vec<Option<f64>>) {
    let steps: Vec<Option<f64>> = program.iter().map(|o| st.operations.iter().find(|x| x.id == o.id).and_then(|x| x.kind.stepdown())).collect();
    let found = cam::simulate::over_depth(stock, program, &steps, cam::simulate::OVER_DEPTH_FACTOR, cam::simulate::OVER_DEPTH_MIN_WIDTH);
    (found, steps)
}

/// The setup's program for the simulator: enabled, generated operations in order.
fn sim_program(s: &Session, st: &Setup) -> Result<(Vec<cam::simulate::SimOperation>, Vec<(u64, usize)>, Vec<u64>)> {
    let mut ops = Vec::new();
    let mut stamp = Vec::new();
    let mut missing = Vec::new();
    for op in st.operations.iter().filter(|o| o.enabled) {
        let Some(g) = s.cam.operations.get(&op.id) else {
            missing.push(op.id);
            continue;
        };
        let Some(tool) = s.doc.manufacture.tools.get(op.tool).cloned() else { continue };
        stamp.push((op.id, Arc::as_ptr(&g.toolpath) as usize));
        ops.push(cam::simulate::SimOperation { id: op.id, name: op.name.clone(), tool, toolpath: g.toolpath.clone() });
    }
    // The stock carried over from earlier setups changes with their toolpaths.
    let mut at = previous_setup(s, st).ok().flatten();
    let mut depth = 0;
    while let Some(prev) = at.filter(|_| depth < 32) {
        for op in &prev.operations {
            if let Some(g) = s.cam.operations.get(&op.id) {
                stamp.push((op.id, Arc::as_ptr(&g.toolpath) as usize));
            }
        }
        at = previous_setup(s, prev).ok().flatten();
        depth += 1;
    }
    Ok((ops, stamp, missing))
}

fn simulate_show(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.simulate.show";
    let id = setup_param(s, p, cmd)?;
    let st = s.doc.manufacture.setup(id).cloned().ok_or_else(|| bad(cmd, format!("no setup {id}")))?;
    let (ops, stamp, missing) = sim_program(s, &st)?;
    if ops.is_empty() {
        return Err(bad(cmd, "nothing to simulate: run cam.generate first"));
    }
    let shape = stock_shape(s, &st).map_err(|e| bad(cmd, e.to_string()))?;
    // Rebuild the simulator when it is for another setup, or the toolpaths changed.
    let rebuild = match &s.cam.simulator {
        Some(ss) => ss.setup != id || ss.stamp != stamp,
        None => true,
    };
    if rebuild {
        let b = shape.bounds();
        let size = b.size();
        let cell = match num(p, "cell") {
            Some(c) if c > 0.0 => c.max(0.02),
            _ => {
                // About 160k cells: smooth enough to look at, quick enough to step.
                let mut c = ((size.x * size.y) / 160_000.0).sqrt().max(0.05);
                let _ = &mut c;
                c
            }
        };
        if (size.x / cell + 2.0) * (size.y / cell + 2.0) > 4_000_000.0 {
            return Err(bad(cmd, "the simulation grid would exceed 4 million cells; use a larger `cell`"));
        }
        let (shape, stock, _) = start_stock(s, &st, Some(cell), 0.05).map_err(|e| bad(cmd, e.to_string()))?;
        let floor = shape.bounds().min.z - 1.0;
        let to_wcs = |q: Vec3| st.wcs.to_local(q);
        let meshes = setup_meshes(s, &st, 0.05, false)?;
        let model_map = (!meshes.is_empty()).then(|| {
            let model = cam::dropcutter::DropMesh::from_meshes(meshes.iter().map(|(_, m)| transform_mesh(m, to_wcs)).collect::<Vec<_>>().iter());
            cam::simulate::model_map(&model, &stock.map, floor)
        });
        // The depth check on the stock `cam.simulate` uses (its grid, not the view's), so the
        // view marks exactly the moves the report counts at `cam.simulate`'s default tolerance,
        // 0.05; a report run at another tolerance builds its stock on another grid and may count
        // a few moves differently.
        let (_, report_stock, _) = start_stock(s, &st, None, 0.05).map_err(|e| bad(cmd, e.to_string()))?;
        let (over_depth, steps) = program_over_depth(&st, &ops, &report_stock);
        let over_depth_worst = cam::simulate::OverDepthWorst::of(&over_depth, &ops, &steps);
        let sim = cam::simulate::Simulator::with_stock(shape, stock, ops, st.machine.rapid_feed).map_err(|e| engine_err(cmd, e))?;
        s.cam.simulator = Some(SimulatorState { setup: id, stamp, sim: Box::new(sim), model_map, over_depth, over_depth_worst });
    }
    let Some(state) = s.cam.simulator.as_mut() else { return Err(EngineError::Other("simulator missing".into())) };
    let sim = &mut state.sim;
    // Where to go.
    let target = if let Some(step) = p.get("step").and_then(Value::as_i64) {
        let mut c = sim.cursor;
        if step >= 0 {
            let mut n = step as usize;
            while n > 0 {
                let len = sim.operations.get(c.operation).map_or(0, |o| o.toolpath.len());
                if c.move_index + 1 < len {
                    c.move_index += 1;
                } else if c.operation + 1 < sim.operations.len() {
                    c.operation += 1;
                    c.move_index = 0;
                } else {
                    break;
                }
                n -= 1;
            }
            c.fraction = 1.0;
        } else {
            let mut n = step.unsigned_abs() as usize;
            while n > 0 {
                if c.move_index > 0 {
                    c.move_index -= 1;
                } else if c.operation > 0 {
                    c.operation -= 1;
                    c.move_index = sim.operations.get(c.operation).map_or(0, |o| o.toolpath.len().saturating_sub(1));
                } else {
                    break;
                }
                n -= 1;
            }
            c.fraction = 1.0;
        }
        c
    } else if let Some(op_id) = p.get("operation").and_then(Value::as_u64) {
        let oi = sim
            .operations
            .iter()
            .position(|o| o.id == op_id)
            .ok_or_else(|| bad(cmd, format!("operation {op_id} is not in the simulation (disabled or not generated)")))?;
        let mv = p.get("move").and_then(Value::as_u64).map_or(usize::MAX, |m| m as usize);
        let len = sim.operations[oi].toolpath.len();
        cam::simulate::Cursor { operation: oi, move_index: mv.min(len.saturating_sub(1)), fraction: 1.0 }
    } else if let Some(t) = num(p, "time_s") {
        sim.cursor_at_fraction(if sim.total_time_s > 0.0 { t / sim.total_time_s } else { 1.0 })
    } else {
        let f = num(p, "progress").unwrap_or(1.0).clamp(0.0, 1.0);
        sim.cursor_at_fraction(f)
    };
    sim.seek(target).map_err(|e| engine_err(cmd, e))?;
    // Meshes and paths in design coordinates.
    let wcs = st.wcs;
    let to_design = |p: Vec3| wcs.to_world(p);
    let stock_mesh = transform_mesh_full(&sim.stock_mesh(1), &to_design, &|d| wcs.dir_to_world(d));
    // Gouges so far: the stock against the model's own Z-map on the same grid.
    let gouge_map = match &state.model_map {
        Some(mm) => cam::simulate::gouge_mesh(&sim.stock, mm, 0.05),
        None => Mesh::default(),
    };
    let gouge_cells = gouge_map.triangles.iter().zip(&gouge_map.tri_face).filter(|(_, f)| **f == 0).count() / 2;
    let gouge_mesh = transform_mesh_full(&gouge_map, &to_design, &|d| wcs.dir_to_world(d));
    let tool_mesh = transform_mesh_full(&sim.tool_mesh(), &to_design, &|d| wcs.dir_to_world(d));
    let cursor = sim.cursor;
    let mut done: Vec<(u64, Vec<Vec3>)> = Vec::new();
    let mut todo: Vec<(u64, Vec<Vec3>)> = Vec::new();
    let mut budget = 400_000usize;
    for (oi, op) in sim.operations.iter().enumerate() {
        let mut cur: Vec<Vec3> = Vec::new();
        let mut prev: Option<Vec3> = None;
        for (mi, m) in op.toolpath.moves.iter().enumerate() {
            let before = oi < cursor.operation || (oi == cursor.operation && mi <= cursor.move_index);
            let target_list: &mut Vec<(u64, Vec<Vec3>)> = if before { &mut done } else { &mut todo };
            if m.is_cutting() || m.kind == MoveKind::Link {
                if cur.is_empty()
                    && let Some(pp) = prev
                {
                    cur.push(to_design(pp));
                }
                cur.push(to_design(m.to));
                budget = budget.saturating_sub(1);
            } else if !cur.is_empty() {
                target_list.push((op.id, std::mem::take(&mut cur)));
            }
            if oi == cursor.operation && mi == cursor.move_index && !cur.is_empty() {
                done.push((op.id, std::mem::take(&mut cur)));
            }
            prev = Some(m.to);
            if budget == 0 {
                break;
            }
        }
        if !cur.is_empty() {
            let before = oi < cursor.operation;
            if before { done.push((op.id, cur)) } else { todo.push((op.id, cur)) }
        }
    }
    let show_path = bool_(p, "show_path").unwrap_or(true);
    let over_depth: Vec<(u64, [Vec3; 2])> =
        state.over_depth.iter().filter_map(|o| Some((sim.operations.get(o.operation)?.id, [to_design(o.from), to_design(o.to)]))).collect();
    let over_depth_worst = state.over_depth_worst.clone();
    let op_now = sim.operations.get(cursor.operation).map(|o| (o.id, o.name.clone()));
    let tip = to_design(sim.tip);
    let axis = wcs.dir_to_world(sim.axis);
    let preview = CamPreview {
        setup: id,
        bodies: if st.bodies.is_empty() {
            s.model.state().bodies.iter().filter(|b| !st.fixtures.contains(&b.name)).map(|b| b.name.clone()).collect()
        } else {
            st.bodies.clone()
        },
        stock: Arc::new(stock_mesh),
        gouges: Arc::new(gouge_mesh),
        gouge_cells,
        tool: Arc::new(tool_mesh),
        path_done: if show_path { done } else { Vec::new() },
        path_todo: if show_path { todo } else { Vec::new() },
        over_depth_max_mm: over_depth_worst.as_ref().map_or(0.0, |w| w.depth_mm),
        over_depth_post_mm: (sim.stock.map.nx.max(sim.stock.map.ny) as f64 * sim.stock.map.cell * 0.2).max(5.0),
        over_depth: over_depth.clone(),
        tip,
        axis,
        progress: sim.progress(),
        time_s: sim.time_s,
        total_time_s: sim.total_time_s,
        operation: op_now.clone(),
        move_index: cursor.move_index,
        total_moves: sim.total_moves,
        hide_model: !bool_(p, "show_model").unwrap_or(false),
    };
    let stock_volume = sim.stock.volume();
    let triangles = preview.stock.triangles.len();
    s.cam.check = None;
    s.cam.preview = Some(Arc::new(preview));
    let mut notice = Notice::new(format!(
        "simulation at {:.0} % ({:.0} s of {:.0} s), {}",
        sim.progress() * 100.0,
        sim.time_s,
        sim.total_time_s,
        op_now.as_ref().map_or(String::from("no operation"), |(_, n)| n.clone())
    ));
    notice.value("progress", (sim.progress() * 1e6).round() / 1e6);
    notice.value("time_s", r3(sim.time_s));
    notice.value("total_time_s", r3(sim.total_time_s));
    notice.value("stock_volume_mm3", r3(stock_volume));
    notice.value("cell_mm", r3(sim.stock.map.cell));
    notice.value("stock_triangles", triangles);
    notice.value("gouge_cells", gouge_cells);
    if gouge_cells > 0 {
        notice.issue(Issue::error("gouge", format!("{gouge_cells} cells are cut below the model so far: shown in red on the stock")));
    }
    notice.value("over_depth_moves", over_depth.len());
    if let Some(w) = &over_depth_worst {
        notice.issue(w.issue(over_depth.len()));
    }
    if !missing.is_empty() {
        notice.issue(
            Issue::warning("not_generated", format!("{} operation(s) are not in the simulation: no toolpath yet", missing.len()))
                .suggest(json!({"command": "cam.generate", "setup": id})),
        );
    }
    Ok(json!({
        "setup": id, "progress": (sim.progress() * 1e6).round() / 1e6, "time_s": r3(sim.time_s), "total_time_s": r3(sim.total_time_s),
        "operation": op_now.as_ref().map(|(i, _)| *i), "operation_name": op_now.as_ref().map(|(_, n)| n.clone()),
        "move": cursor.move_index, "moves_in_operation": sim.operations.get(cursor.operation).map_or(0, |o| o.toolpath.len()), "total_moves": sim.total_moves,
        "tip": tip, "axis": axis, "stock_volume_mm3": r3(stock_volume), "stock_triangles": triangles,
        "over_depth_moves": over_depth.len(), "over_depth_worst": over_depth_worst,
        "notice": notice.to_json(), "hint": "screenshot shows the stock and the tool; cam.simulate.show again with a new progress, or step: n, moves on",
    }))
}

fn transform_mesh_full(m: &Mesh, f: &dyn Fn(Vec3) -> Vec3, g: &dyn Fn(Vec3) -> Vec3) -> Mesh {
    Mesh {
        positions: m.positions.iter().map(|p| f(*p)).collect(),
        normals: m.normals.iter().map(|n| g(*n)).collect(),
        triangles: m.triangles.clone(),
        tri_face: m.tri_face.clone(),
        ..Default::default()
    }
}

fn simulate_hide(s: &mut Session, _p: &Value) -> Result<Value> {
    let was = s.cam.preview.take().is_some() | s.cam.check.take().is_some();
    s.cam.simulator = None;
    Ok(json!({"hidden": was}))
}

fn post_list(_s: &mut Session, _p: &Value) -> Result<Value> {
    Ok(
        json!({"posts": cam::post::Post::BUILTIN.iter().filter_map(|id| cam::post::Post::builtin(id)).map(|p| json!({"id": p.id, "name": p.name, "description": p.description, "max_axes": p.max_axes, "canned_cycles": p.canned_cycles, "tool_changes": p.tool_changes})).collect::<Vec<_>>()}),
    )
}

fn notices(s: &mut Session, p: &Value) -> Result<Value> {
    let setup = p.get("setup").and_then(Value::as_u64);
    let mut out = Vec::new();
    for st in s.doc.manufacture.setups.iter().filter(|st| setup.is_none_or(|id| st.id == id)) {
        for op in &st.operations {
            let v = match s.cam.operations.get(&op.id) {
                Some(g) => {
                    json!({"operation": op.id, "name": op.name, "type": op.kind.type_name(), "setup": st.id, "status": g.notice.status(), "stale": is_stale(s, st, op.id, g), "info": g.notice.info, "values": g.notice.values, "issues": g.notice.issues})
                }
                None => {
                    json!({"operation": op.id, "name": op.name, "type": op.kind.type_name(), "setup": st.id, "status": if op.enabled { "not generated" } else { "disabled" }, "stale": op.enabled})
                }
            };
            out.push(v);
        }
    }
    Ok(json!({"notices": out}))
}

/// What a part asks of the machining (`cam.analyze`): its features, which directions reach each
/// face, the limits the features put on the tools, and the fit, against the setup's machine
/// (or one named). Facts only; docs/cam-ai-planning.md step 2.
/// What `cam.analyze` and `cam.workholding` read: the setup (or the design's own axes), the
/// machine, the material, each body's mesh and exact surfaces in the setup's frame, and the stock.
struct PartInputs {
    setup: Option<Setup>,
    machine: cam::machine::Machine,
    material: cam::kits::Material,
    speed: f64,
    tol: f64,
    locals: Vec<(String, Mesh, Vec<cam::analyze::Surface>)>,
    stock: Option<(Vec3, Vec3)>,
}

fn part_inputs(s: &mut Session, p: &Value, cmd: &str) -> Result<PartInputs> {
    let tol = num(p, "tolerance").filter(|t| t.is_finite() && *t > 0.0).unwrap_or(0.02).clamp(0.002, 1.0);
    // The setup gives the frame, the bodies, the stock and the machine; without one, the
    // design's bodies in its own axes.
    let setup = match p.get("setup").and_then(Value::as_u64) {
        Some(id) => Some(s.doc.manufacture.setup(id).cloned().ok_or_else(|| bad(cmd, format!("no setup {id}")))?),
        None => s.doc.manufacture.setups.first().cloned(),
    };
    let mut st = setup.clone().unwrap_or_else(|| Setup {
        id: 0,
        name: String::new(),
        bodies: Vec::new(),
        fixtures: Vec::new(),
        wcs: Frame::IDENTITY,
        stock: Stock::default(),
        machine: cam::machine::Machine::three_axis(),
        operations: Vec::new(),
        fibre_deg: None,
        program: String::new(),
    });
    if p.get("bodies").is_some() {
        st.bodies = crate::params::string_list(cmd, p, "bodies")?;
    }
    let machine = match p.get("machine") {
        Some(v) if !v.is_null() => machine_param(s, v, cmd, Some(&st.machine))?,
        _ => st.machine.clone(),
    };
    let material = match str_(p, "material") {
        Some(m) => cam::kits::Material::parse(m).ok_or_else(|| bad(cmd, format!("unknown material `{m}`: aluminium | wood | plastic")))?,
        None => s.doc.manufacture.material.unwrap_or_default(),
    };
    // Cutting speeds (m/min) the smallest tools should reach.
    let speed = match material {
        cam::kits::Material::Aluminium => 150.0,
        cam::kits::Material::Wood => 300.0,
        cam::kits::Material::Plastic => 200.0,
    };
    let meshes = setup_meshes(s, &st, tol, false)?;
    let state = s.model.state();
    let wcs = st.wcs;
    let mut locals: Vec<(String, Mesh, Vec<cam::analyze::Surface>)> = Vec::new();
    for (name, m) in &meshes {
        let Some(body) = state.body(name) else { continue };
        let faces = m.tri_face.iter().copied().max().map_or(0, |f| f as usize + 1).min(50_000);
        let surfaces: Vec<cam::analyze::Surface> = (0..faces)
            .map(|f| match solidcraft_kernel::face_surface(&body.body, f) {
                Some(solidcraft_kernel::FaceSurface::Plane { normal, .. }) => cam::analyze::Surface::Plane { normal: wcs.dir_to_local(*normal) },
                Some(solidcraft_kernel::FaceSurface::Cylinder { origin, axis, radius }) => {
                    cam::analyze::Surface::Cylinder { origin: wcs.to_local(origin), axis: wcs.dir_to_local(*axis), radius }
                }
                Some(solidcraft_kernel::FaceSurface::Cone { apex, axis, half_angle }) => {
                    cam::analyze::Surface::Cone { apex: wcs.to_local(apex), axis: wcs.dir_to_local(*axis), half_angle }
                }
                Some(solidcraft_kernel::FaceSurface::Sphere { center, radius }) => {
                    cam::analyze::Surface::Sphere { center: wcs.to_local(center), radius }
                }
                Some(solidcraft_kernel::FaceSurface::Torus { center, axis, major, minor }) => {
                    cam::analyze::Surface::Torus { center: wcs.to_local(center), axis: wcs.dir_to_local(*axis), major, minor }
                }
                None => cam::analyze::Surface::Other,
            })
            .collect();
        let local = Mesh {
            positions: m.positions.iter().map(|q| wcs.to_local(*q)).collect(),
            normals: m.normals.iter().map(|n| wcs.dir_to_local(*n)).collect(),
            triangles: m.triangles.clone(),
            tri_face: m.tri_face.clone(),
            edges: m.edges.iter().map(|e| e.iter().map(|q| wcs.to_local(*q)).collect()).collect(),
            edge_faces: m.edge_faces.clone(),
            ..Default::default()
        };
        locals.push((name.clone(), local, surfaces));
    }
    if locals.is_empty() {
        return Err(bad(cmd, "there is no body to analyse: the setup's bodies are empty or hidden"));
    }
    let stock = setup.as_ref().and_then(|st| stock_shape(s, st).ok()).map(|sh| {
        let b = sh.bounds();
        (b.min, b.max)
    });
    Ok(PartInputs { setup, machine, material, speed, tol, locals, stock })
}

fn analyze(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.analyze";
    let PartInputs { setup, machine, speed, tol, locals, stock, .. } = part_inputs(s, p, cmd)?;
    let inputs: Vec<cam::analyze::BodyInput> = locals.iter().map(|(n, m, f)| cam::analyze::BodyInput { name: n, mesh: m, surfaces: f }).collect();
    let mut a = cam::analyze::analyze(&inputs, &machine, stock, speed, tol).map_err(|e| engine_err(cmd, e))?;
    if !machine.is_known() {
        a.notice.issue(machine.unknown_issue());
    }
    let mut out = serde_json::to_value(&a).map_err(|e| EngineError::Other(e.to_string()))?;
    out["notice"] = a.notice.to_json();
    out["machine"] = json!(machine.name);
    out["setup"] = json!(setup.as_ref().map(|st| st.id));
    out["frame"] = json!("the setup's WCS: +z is the tool axis");
    // Faces only on request: the features list theirs.
    if !p.get("faces").and_then(Value::as_bool).unwrap_or(false)
        && let Some(o) = out.as_object_mut()
    {
        o.remove("faces");
    }
    Ok(out)
}

fn workholding(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.workholding";
    let only = match str_(p, "strategy") {
        Some(id) if ["tabs", "sprues", "pin", "vise", "stub", "rotary"].contains(&id) => Some(id.to_string()),
        Some(id) => return Err(bad(cmd, format!("unknown strategy `{id}`: tabs | sprues | pin | vise | stub | rotary"))),
        None => None,
    };
    let PartInputs { setup, machine, material, speed, tol, locals, stock } = part_inputs(s, p, cmd)?;
    let inputs: Vec<cam::analyze::BodyInput> = locals.iter().map(|(n, m, f)| cam::analyze::BodyInput { name: n, mesh: m, surfaces: f }).collect();
    let analysis = cam::analyze::analyze(&inputs, &machine, stock, speed, tol).map_err(|e| engine_err(cmd, e))?;
    let positive = |key: &str| num(p, key).filter(|v| v.is_finite() && *v > 0.0);
    let tool_diameter = positive("tool_diameter").unwrap_or_else(|| {
        s.doc
            .manufacture
            .tools
            .tools
            .iter()
            .filter(|t| matches!(t.kind, ToolKind::FlatEnd))
            .map(|t| t.diameter)
            .filter(|d| d.is_finite() && *d > 0.0)
            .fold(0.0, f64::max)
    });
    let opts = cam::workholding::Options {
        tool_diameter: if tool_diameter > 0.0 { tool_diameter } else { 6.0 },
        modulus: material.modulus(),
        finishing_force: positive("finishing_force").unwrap_or(10.0),
        deflection_limit: positive("deflection_limit").unwrap_or(0.02),
        stock,
    };
    let mut plan = cam::workholding::plan(&inputs, &analysis, &machine, &opts).map_err(|e| engine_err(cmd, e))?;
    // Fixtures go into the design: from the setup's frame to design coordinates.
    let wcs = setup.as_ref().map_or(Frame::IDENTITY, |st| st.wcs);
    for st in &mut plan.strategies {
        for f in &mut st.fixtures {
            match f {
                cam::workholding::Fixture::Box { min, max, .. } => {
                    let (a, b) = (Vec3::new(min[0], min[1], min[2]), Vec3::new(max[0], max[1], max[2]));
                    let mut bb = Aabb3::default();
                    for x in [a.x, b.x] {
                        for y in [a.y, b.y] {
                            for z in [a.z, b.z] {
                                bb.add(wcs.to_world(Vec3::new(x, y, z)));
                            }
                        }
                    }
                    *min = [r3(bb.min.x), r3(bb.min.y), r3(bb.min.z)];
                    *max = [r3(bb.max.x), r3(bb.max.y), r3(bb.max.z)];
                }
                cam::workholding::Fixture::Cylinder { base, axis, .. } => {
                    let b = wcs.to_world(Vec3::new(base[0], base[1], base[2]));
                    let d = wcs.dir_to_world(Vec3::new(axis[0], axis[1], axis[2]));
                    *base = [r3(b.x), r3(b.y), r3(b.z)];
                    *axis = [r3(d.x), r3(d.y), r3(d.z)];
                }
            }
        }
    }
    if let Some(id) = &only {
        plan.strategies.retain(|st| st.id == id.as_str());
    }
    if !machine.is_known() {
        plan.notice.issue(machine.unknown_issue());
    }
    let mut out = serde_json::to_value(&plan).map_err(|e| EngineError::Other(e.to_string()))?;
    out["notice"] = plan.notice.to_json();
    out["machine"] = json!(machine.name);
    out["material"] = json!(material.name());
    out["setup"] = json!(setup.as_ref().map(|st| st.id));
    out["frame"] = json!("steps and directions in the setup's WCS (+z its tool axis); fixtures in design coordinates");
    Ok(out)
}

fn inspect(s: &mut Session, _p: &Value) -> Result<Value> {
    let m = &s.doc.manufacture;
    let mut attention = Vec::new();
    for st in &m.setups {
        if !st.machine.is_known() {
            attention.push(json!({"setup": st.id, "name": st.name, "why": "machine_unknown: nothing is checked against the machine, and cam.post refuses", "command": "cam.machine.set"}));
        }
        for op in &st.operations {
            match s.cam.operations.get(&op.id) {
                None if op.enabled => attention.push(json!({"operation": op.id, "name": op.name, "why": "not generated", "command": "cam.generate"})),
                Some(g) if is_stale(s, st, op.id, g) => attention.push(json!({"operation": op.id, "name": op.name, "why": "the design, the operation, its tool or an operation before it changed since it was generated", "command": "cam.generate"})),
                Some(g) if g.notice.status() != "ok" => attention.push(json!({"operation": op.id, "name": op.name, "why": g.notice.status(), "issues": g.notice.issues.iter().map(|i| i.code.clone()).collect::<Vec<_>>()})),
                _ => {}
            }
        }
    }
    let bodies: Vec<String> = s.model.state().bodies.iter().map(|b| b.name.clone()).collect();
    Ok(json!({
        "tools": m.tools.tools.iter().map(|t| json!({"id": t.id, "name": t.name, "number": t.number, "kind": t.kind, "diameter": t.diameter, "uses": m.tool_uses(t.id)})).collect::<Vec<_>>(),
        "setups": m.setups.iter().map(|st| setup_json(s, st)).collect::<Vec<_>>(),
        "bodies": bodies,
        "attention": attention,
        "workflow": ["cam.machine.list (name the machine first)", "cam.tool.add", "cam.setup.create {machine}", "cam.operation.add (cam.operation.kinds lists the kinds)", "cam.generate", "cam.simulate", "cam.verify (the finished part against the body)", "cam.post"],
    }))
}
