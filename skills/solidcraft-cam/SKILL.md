---
name: solidcraft-cam
description: Use when machining a SolidCraft part through its MCP server or CLI - tools, setups, 2.5D / 3-axis / 4-axis / 5-axis operations, toolpath generation, stock simulation, G-code posting (cam.* commands) - or when the user asks for toolpaths, CNC, milling, roughing, finishing, drilling, a post or a machining simulation.
---

# SolidCraft CAM

## Overview
Machining is a chain of `cam.*` commands run with `execute` or `batch`: tool → setup →
operations → `cam.generate` → `cam.simulate` → `cam.verify` → `cam.post`. Every result carries a `notice`
(`status`, `values`, `issues` with stable `code`s and a `suggestion`); read it instead of
guessing, and fix issues before posting. `docs/cam.md` is the reference.

## Before the first call
0. **Name the machine first.** Every limit comes from it: travel, spindle, feeds, collets, the
   gantry, the axes. A setup without one gets a generic machine with no limits: every result then
   carries `machine_unknown` and `cam.post` refuses. Ask which machine; `cam.machine.list`.
1. `inspect_design` (or `measure`): know the part's bodies and bounding box. The WCS defaults to
   the design's origin and axes; z is the tool axis, so pick the setup's `wcs` so +z points out
   of the stock's top.
2. `cam.operation.kinds {}` once per session: every operation type with its parameters and
   defaults. Do not invent parameter names; an unknown one is reported as `unknown_parameter`
   with the nearest valid name. `cam.operation.<kind>` (face, pocket2d, adaptive2d, contour2d,
   slot, trace, engrave, chamfer2d, drill, tap, bore, circular, thread, pocket3d, adaptive3d,
   parallel, contour3d, steep_shallow, scallop, pencil, horizontal, spiral, radial,
   morphed_spiral, project, morph, rotary, swarf, multi_axis_contour, flow) is
   `cam.operation.add` with the type set; `setup` and `tool` default to the only setup and
   the first tool. `docs/cam-operations.md` says which to use for what. Laser work
   (`laser_cut`, `laser_engrave`) needs a laser tool (`cam.tool.kit` adds one for a machine
   with a module) and turning (`turn_face`, `turn_profile`, `turn_groove`, `turn_thread`) a
   `_4axis` machine with a cylinder stock along x.
3. `cam.machine.list` and `cam.post.list` when the machine matters. Machines are documented as
   machine files (`docs/cam-machines.md`): each entry has its numbers, options, tool kit, `sources`
   and `notes`; read the notes. For a machine that isn't listed, write its file from the maker's
   specification and add it with `cam.machine.define {machine_file}`, then name its id on the setup (4/5-axis work needs a
   4/5-axis machine on the setup and the `fiveaxis` post). For a Makera Carvera, Carvera Air
   or Z1 put the preset on the setup (`machine: "carvera"`, `"carvera_air"`, `"z1"`, or the
   `_4axis` variant with the rotary module) and start the library with
   `cam.tool.kit {material}`: the generate and post notices then check speeds, feeds, collets,
   the work area and tool changes against the machine, and `cam.post` writes the `makera`
   dialect (`.cnc`) by itself.

4. Operations are parametric steps: changing one (or its tool, the setup or the model) makes
   it and every later one stale, and `cam.generate` regenerates only those. Reorder with
   `cam.operation.move`; read `regenerated` and `reused` in the result.
## Evaluate the part before planning
`cam.analyze {setup?, machine?, material?}` reports facts, changes nothing: features (`pocket`,
`step`, `hole`, `island`, `boss`, `freeform`, `undercut`, `top`) with their faces and numbers
(depth, `largest_roughing_tool_mm`, `largest_finishing_tool_mm`, inside radii, `tap_drill_for`,
`through`), the share of the part each of ±x/±y/±z reaches, `directions` (the fewest sides that
reach everything: one setup each on a 3-axis machine), tool `limits` and the `fit`. Plan from it:
map every feature to an operation, and answer each issue (`undercut`, `sharp_inside_corner`,
`deep_narrow`, `needs_second_side`, `exceeds_work_area`, `gantry_room`) before building.

## Choose how the part is held, before the operations
`cam.workholding {setup?, material?}` compares the ways to hold the part and changes nothing:
`tabs` (a frame and web; needs a waist where the edge is at one height), `sprues`, `pin` (a pin
through a hole of the part, its boss's flat sides clamped), `vise` (two parallel walls),
`stub` (a stub of stock in a vise) and `rotary` (a stub in a rotary chuck). Each is feasible or
not with a `why`, costed in points (`hand_finish`, `setups`, `extra_cut`, `deflection`,
`location`, `fixture`), with its setups in order and the fixture bodies to add (design
coordinates, for `solid.box` / `solid.cylinder`, each naming its setups). Best first, with
`recommended`. Read `deflection_mm`: a part held at one end bends under the cut, and a `flex`
issue means light finishing cuts from the far end back, or another hold. Tell the person the
top two and why; their fixtures and priorities decide a close call.

## Build
- **Tools** first: `cam.tool.add {name, kind, diameter, flute_length, overall_length, feeds}`.
  Kinds: `flat`, `ball`, `bull` (+ `corner_radius`), `chamfer`, `drill`, `spot`, `tapered_ball`.
  A flat or bull tool may not plunge or drill unless `center_cutting: true`: ask, never assume it.
- **Setup**: `cam.setup.create {name, stock, machine?, wcs?}`. Relative stock is the default
  (1 mm around, flush at the bottom); set `z_pos` for a facing allowance.
- **Both sides**: a second setup `cam.setup.create {name: Bottom, flip: x}` turns the part over
  (origin at the new front-left top corner) and starts from what the first left
  (`from_setup`, the default after the first setup); use `rest_machining: true` so it cuts only
  material that is left. Generate everything with `cam.generate {}` so the top regenerates first.
- **Operations** in cutting order, each with the right geometry source:
  - whole top: `face` (geometry `stock`), then `pocket3d` for roughing with `stock_to_leave_*`;
  - a pocket or boss: `pocket2d` / `adaptive2d` / `contour2d` on `faces` (a point on the
    floor or wall face), a `sketch` or explicit `loops`;
  - holes: `drill` or `bore` on `holes` (points on the cylindrical faces, or points + diameter);
  - surfaces: `parallel`, `contour3d`, `scallop`, `pencil`, `steep_shallow`;
  - 3+2: any operation with `orientation: {origin, z, x}` relative to the WCS;
  - 4-axis: `rotary` (it turns about the machine's rotary axis through the setup's origin, so put the origin on the axis centreline; `orientation` only to override);
  - 5-axis: `swarf` on `chains`, `multi_axis_contour`, `flow` on `rails`; use a ball tool.
- **Boundaries**: area operations machine within `boundary` (default `auto`: roughing around the
  part's outline, finishing on the part, a selection bounds it). Read the notice's `boundary`
  issue; set `boundary: "stock"` to clear the whole stock, `"selection"` with `geometry` for one
  region, `{containment: inside | center | outside, offset}` to adjust (docs/cam-boundaries.md).
  `"selection"` without picked geometry is refused. Pick faces by a point on each:
  `geometry: {source: "faces", points: [[x, y, z]]}` (a pocket floor keeps its islands).
- **The origin**: `cam.setup.set {setup, origin: [x, y, z]}` (a coordinate),
  `{origin: {point: "<construction point>"}}` or `{origin_at: {of: stock | model, x: left |
  center | right, y: front | center | back, z: top | middle | bottom}}`. Every operation is
  measured from it; put it where the machine will be zeroed (a Makera probes the stock's top
  front-left corner, the default of `origin_at`).
- **Editing clears the toolpath**: after `cam.operation.set` (other than a rename) the
  operation is not generated until `cam.generate`. A parent's change clears its children:
  `cam.setup.set` / `cam.machine.set` clear all the setup's operations, `cam.tool.set` those
  using the tool (renames keep them). `cam.operation.move {operation, setup}`
  moves it to another setup.
- **Check for gouges**: `cam.simulate` reports `gouge_cells` and `gouge_moves` per operation; the visual
  simulation draws the cells red on the stock. Any gouge is a wrong cut: fix it before posting.
- Leave a parameter at 0 for its default. `direction: both` zigzags without retracts.
- **Change** an operation or a tool by setting its JSON directly: `cam.operation.set
  {operation, …}` or `cam.tool.set {tool, …}` with only the keys to change (a new `type` starts
  that kind's parameters at their defaults). Never open or drive the editor; it is the person's
  view of the same JSON.
- One `batch` can hold the whole chain; a failed step rolls the batch back.

## Verify
- `cam.generate {setup}`: every operation `status` must be `ok`; `no_toolpath`, `tool_too_large`
  and `tool_too_short` say what to change. Check `values.time_s` and `cutting_length_mm`
  against expectations (a pocket's area ÷ stepover gives the order of its path length).
- `cam.simulate {setup}`: `gouge_cells`, `gouge_moves` and `rapid_collisions` must be 0; `rest_volume_mm3`
  is what finishing has left to do (a roughing-only program leaves `stock_to_leave` plus the
  corner fillets of the tool radius).
- Look: `cam.simulate.show {setup, progress: 1}` then `screenshot {"source":"model"}`; step
  with `progress` or `step` to watch the tool. The app switches to its Manufacture workspace
  (the MANUFACTURE tab and a panel listing tools, setups and operations) while the simulation
  shows. `cam.simulate.hide` afterwards.
- `cam.verify {}` after the last setup: `result` must be `pass`. `untouched` means no operation
  machines that place (its `faces` and `at` say where), `cut_short` that one stops early, `corner`
  that a smaller tool is needed. `not_checked` is not a pass: say which operations were not followed.
- `cam.notices {}` after any design change: `stale: true` means generate again.

## Finish
`cam.post {setup, path: "part.nc"}` (post by the machine's axes; `post: grbl` for routers).
It checks the finished part first and refuses one that fails or is out of date. Pass
`allow_unverified: true` only when the user has seen what is wrong and says to post it anyway.
Say which post and machine the program is for, and quote the notice's `lines` and `time_s`.

## Red flags

| Thought | Do instead |
|---|---|
| "Guess the parameter name" | `cam.operation.kinds {type}`; read `unknown_parameter` issues. |
| "The geometry is the whole stock" for a pocket | Pick the floor face (`faces` with a point on it) or the sketch. |
| "Post straight after generate" | `cam.simulate` first: gouges and rapid collisions are errors. |
| "Posting was refused, add `allow_unverified`" | Read why, fix it; the user decides, not you. |
| "Tilted toolpath, 3-axis machine" | `cam.machine.set {setup, machine: trunnion_ac}` (or `four_axis_a`), post `fiveaxis`. |
| "The design changed, toolpaths are fine" | `cam.notices`: stale toolpaths need `cam.generate`. |
