# CAM (manufacturing)

SolidCraft computes milling toolpaths for the parts it models: 2.5-axis (facing, pocketing,
adaptive clearing, contouring, chamfering, drilling, boring), 3-axis surface work (Z-level
roughing, parallel, waterline, scallop, pencil, spiral, radial, morphed spiral, project,
horizontal, steep and shallow), indexed 3+2 (any operation with a tool orientation), continuous
4-axis (rotary) and 5-axis (swarf, multi-axis contour, flow); the full list with each package's name for it is in `docs/cam-operations.md`. It simulates the stock, carries
the material each operation removes into the next one (rest machining), checks for gouges and
collisions, and writes G-code through machine kinematics (3-axis, 4-axis, table-table,
head-head, with or without tool-centre-point control).

Everything is a `cam.*` command, so the toolbar, scripts, the CLI, the control channel and the
MCP server reach the same thing. The commands are written for an AI assistant first: plain JSON
in, the computed numbers out, and a **notice** on every result (`status`, `info`, `values`,
`issues` with stable codes and suggestions), the shape the design feedback block uses.

## Model

- **Tools** (`cam.tool.*`): kind (flat, ball, bull, chamfer, drill, spot, tapered ball),
  diameter, corner radius or tip angle, flute and overall length, shank and holder diameters,
  feeds and speeds. The design's library.
- **Setups** (`cam.setup.*`): the bodies to machine, fixtures to avoid, the work coordinate
  system (origin, z and x in design coordinates), the stock (box or cylinder, relative to the
  model or fixed), the machine (`cam.machine.set`: `three_axis`, `four_axis_a`, `trunnion_ac`,
  `trunnion_bc`, `head_head_bc`, or a full description with axis limits and TCP).
- **Operations** (`cam.operation.*`): `type` (see `cam.operation.kinds` for every kind with its
  parameters and defaults), `tool`, `geometry`, `heights`, `linking`, `tolerance`, stock to
  leave, rest machining and an optional `orientation` for 3+2 work. A parameter at 0 takes the
  kind's default (40 % of the diameter for a roughing stepover, 10 % for finishing).
- **Geometry** sources: `stock` (the stock outline), `silhouette` (the model seen along the tool
  axis; with `within_heights: true`, the part's outline between the operation's top and bottom
  heights, for a web cut round a part narrower there than at its widest), `loops` (explicit polygons), `sketch` (a sketch's profiles), `faces` (points on faces:
  planar faces give loops and the floor height, cylindrical faces give holes), `holes` (points
  with a diameter, or on cylindrical faces), `chains` (bottom and top of a wall, for swarf),
  `rails` (two curves, for flow).
- **Heights**: clearance, retract, feed, top and bottom, each `{from, offset}` with `from` one
  of `stock_top`, `stock_bottom`, `model_top`, `model_bottom`, `origin`, `absolute`, or a number
  (absolute). A 2D pocket on picked faces ends at the face. Face ends at `model_top` unless the
  call gives a bottom; a Face that ends lower is warned about (`face_below_model_top`), since it
  cuts into the part across the whole stock.
- **Tool**: `center_cutting` says whether the tool may go straight down into solid material
  (see [How the tool goes in](#how-the-tool-goes-in)).
- **Linking**: ramp (`plunge`, `helix`, `zigzag`, `profile` with angle and helix diameter),
  lead-in and lead-out arcs, stay-down distance, minimum retract.

The model is saved in the design (`manufacture`); toolpaths are not: `cam.generate` recomputes
them and keeps them in the session.

## Workflow

```text
cam.tool.add        {name, kind: flat, diameter: 6}
cam.setup.create    {name: Top, stock: {mode: relative_box, z_pos: 1, x_neg: 1, …}}
cam.operation.add   {setup, type: face, tool, direction: both}
cam.operation.add   {setup, type: pocket3d, tool, stepdown: 2, stock_to_leave_radial: 0.2}
cam.operation.add   {setup, type: pocket2d, tool, geometry: {source: faces, points: [[28, 15, 6]]}}
cam.operation.add   {setup, type: drill, tool: drill, cycle: peck, geometry: {source: holes, points: [[13, 10, 5]]}}
cam.generate        {setup}          → each operation's notice and stats
cam.simulate        {setup}          → removed, rest, gouges, collisions
cam.simulate.show   {setup, progress: 0.5}   → the stock and the tool in the viewport
cam.verify          {}               → pass or fail: the finished part against the body
cam.post            {setup, path: part.nc}   → G-code
```

`cam.notices` lists every operation's report (with `stale: true` once the design changed);
`cam.inspect` says what exists and what needs attention; `cam.toolpath` returns the moves.

## The setup's origin

Every operation of a setup is measured from its origin (the WCS). It is a coordinate, set in
any of three ways, all through `cam.setup.set` (or `cam.setup.create`):

- `origin: [x, y, z]`: a coordinate in design coordinates, the axes kept;
- `origin: {point: "<name>"}`: a construction point the designer placed for it;
- `origin_at: {of: stock | model, x: left | center | right, y: front | center | back, z: top
  | middle | bottom}`: a point of the stock's or the model's box in the setup's axes (default
  the stock's top front-left corner, where a Makera probes).

A fixed stock (box or cylinder, given from the origin) stays where it is when the origin
moves, unless the same call gives the stock. In the setup editor, **Place the origin** offers the
stock and model points and the design's construction points, and **Pick on Model or Stock**
places it interactively. While a setup is edited its stock is drawn as an outline (**Show Stock**
turns it off). As the pointer moves it snaps to the model's vertices, edge midpoints, circle
centres and face centres, and to the stock's corners, edge midpoints, face centres and centre
(the nearer one on screen wins), labelled under the pointer; the click puts the origin there.

## Machining boundaries

Area operations (3D roughing and finishing, multi-axis contour) machine within a boundary:
a source (the stock, the part's silhouette, its bounding box, the selection, or the rest
material), a tool containment (inside, center, outside), an offset, clipping to the stock and
keep-out areas around fixtures. `auto` chooses for the operation: roughing clears a ring a tool
wide around the part rather than the whole stock, wall finishing reaches the walls from
outside, surface finishing keeps to the part, and a selection bounds the operation to what was
picked. Each notice says which boundary was used and why. A boundary set to the selection
with nothing picked is refused rather than machining somewhere else. In the operation editor,
**Use Selected** takes the faces (holes for drilling kinds) or sketch profiles selected in the
viewport as the operation's geometry and sets the boundary to them; an operation started from
the ribbon with something selected starts with it. See [cam-boundaries.md](cam-boundaries.md).

## Setups in sequence: the top and the bottom

Each setup defines the stock and the origin its operations are measured from (its WCS). A
part machined on both sides has two: the first cuts the top, the second turns the part over
and cuts the bottom.

```text
cam.setup.create    {name: Top, machine: carvera, stock: {mode: relative_box, z_pos: 1}}
…operations of the top…
cam.setup.create    {name: Bottom, machine: carvera, flip: x}
…operations of the bottom (rest machining sees what the top cut)…
```

- **Stock carried over.** Every setup after the first starts, by default, from what the setups
  before it left (`stock: {mode: from_setup, setup?}`; `setup` 0 or absent is the one
  before): the earlier setup's stock is swept by its toolpaths and turned into this setup's
  WCS. Turned over along the tool axis the material is exact, column by column, with a bottom
  of its own in each column, so a pocket cut from the top is a step under the bottom's
  material and a cut from the bottom breaks through into it. A setup at another angle starts
  from the box around what is left, and says so (`stock_approximate`).
- **Rest machining** in the later setup cuts only where material is left: the top's cuts are
  air to it. Simulation and Simulate to Here start from the carried-over stock too.
- **The origin.** `flip: x` (or `y`) turns the WCS of the setup before over about its x (y)
  axis and puts the origin at the turned-over stock's front-left top corner, the corner a
  Makera probes; every operation of the setup is measured from it. `cam.setup.set {setup,
  flip}` turns an existing setup over, and the setup editor's Turn Over buttons do the same.
- **Parametric across setups.** A later setup's chain starts from the end of the earlier
  setup's: changing, reordering or regenerating the top makes the bottom's toolpaths stale,
  and `cam.generate {}` brings both current in order. Generating only the bottom uses the top's
  toolpaths as they are, with a warning when they are stale or missing.
- **Removing** the first setup hands its stock to the one after it; a setup named as another's
  source cannot be removed.

A setup opens in the same editor as operations and tools (double-click it, or Edit): name and
program, the stock (its mode and sizes, and which setup it comes from), the origin and axes
with the Turn Over buttons, the machine (a preset, then every property: work area, spindle,
feeds, tool changer, collets, rotary capacity, laser module) and the bodies and fixtures.

## Simulation

`cam.simulate` sweeps every generated operation of a setup through a Z-map of the stock
(3-axis moves cut; tilted moves are only checked for collisions) and reports removed volume,
material left above the model, gouges, and rapids through stock.

**Gouges** are checked in two ways. `gouge_cells` counts the stock's columns cut below the model;
a column beside a steep wall is left out, as its height is ambiguous. So the feed moves of an end
mill are also checked exactly: the tool is dropped on the model along each 3-axis move, and
`gouge_moves` counts those that take it into the model, from above or into a wall from the side,
by more than the operation was asked for:

- The simulation's `tolerance` (0.05 mm by default) is allowed for the model's facets, and for the
  toolpath the larger of that and twice the operation's own `tolerance` (it is spent once in
  sampling the surface and once in simplifying the path). That is 0.1 mm for an operation at the
  default 0.01 mm, and 0.45 mm for one at 0.2 mm.
- A negative `stock_to_leave_radial` or `stock_to_leave_axial` is an over-cut asked for, and is
  allowed on top, each in its own direction.

`gouge_move` names the deepest such move, and `gouge_move_max_mm` how far it cuts into the model:
the depth below a floor, or the depth into a wall from the side however tall the wall is. (Where
the tool's axis itself is over the material, it is the depth below the surface.) Threads, traces
and engravings go into the model on purpose and are left out, as are drills and chamfer tools.

**Collisions.** Every move, 3-axis or tilted, is checked for the shank (above the flutes) and the
holder (above the overall length, when its diameter is set) meeting the model (`shank_collision`,
`holder_collision`). A 3-axis move, or one with the tool held at one tilt, is checked every
millimetre along it, and may touch a face by the tolerance; a move that turns the tool is checked
where it ends. Rapids are checked too, so one rapid into the part can count both as a
`rapid_collision` (it meets stock) and as a shank or holder collision (it meets the model): the
counts are separate checks, not to be added up. On a tilted move every such contact of the shank
counts, along its whole length, so expect more shank collisions when 5-axis work
finishes a wall taller than the flutes. On a 3-axis move, a shank no wider than
the flutes counts only where the top of the flutes is clear of the part, or where the shank is
more than 0.5 mm in, so the flutes' own contact on a wall is not counted against it. The Z-map
sees the part from above, so the setup's total also gives `hidden_area_mm2`: the part's surface
facing the setup (up or sideways) with the part's own material straight over it, as under a
tilted pillar. No tool along z reaches it. A face another body stands on does not count: it is
inside the part. Over 4 mm², the notice warns with `undercut` and
says where; when the setup has moves with a tilted tool, which may reach it and are not followed
here, that is an info issue. During
`cam.generate` the same stock is carried from operation to operation, so an operation with
`rest_machining: true` only cuts where material is left.

`cam.simulate.show` is the visual simulator: it steps the program to a moment (`progress` 0..1,
`time_s`, an `operation` and `move`, or `step: n` moves on) and the viewport shows the stock as
cut so far, the tool where it stands, the path made and the path to come. The **Machining
Simulation** panel plays it back with a timeline, speed (1× real time to 1024×) and single
steps. `cam.simulate.hide` ends it. The simulator keeps one clock (the time each move ends,
the hop from one operation to the next included), so a moment asked for and the moment shown
agree; Play keeps its own time and takes the simulator's position only after a single step. An
operation whose eye is off in the browser draws no path in the simulation either. Wherever the
stock has been cut below the model's surface (a gouge) the simulation draws it in red on the
stock, with a post up to where the surface should be, and its notice gives `gouge_cells`.

Generation and simulation use every CPU core and give the same G-code on every machine. The
GPU can compute the cutter-location maps and sweep the stock as well (`SOLIDCRAFT_CAM_GPU=1`,
off by default): it is faster on big parts, but it works in f32, so its G-code can differ by
micrometres from one GPU to another and from the CPU's. The heights f32 cannot settle are
computed again on the CPU: a cliff between neighbouring cells, and a contact exactly at the rim
of the tool, which f32 and the CPU may count differently. An operation or simulation that used
it says so with the info issue `accelerated` and names the device in its `accelerator` value.
Any GPU failure falls back to the CPU.

## The finished part against the body

`cam.verify` answers one question: is the part the toolpaths make, after the last setup, the body
in the design? It takes the last setup and the setups its stock comes from, removes what every
operation cuts from the first setup's stock (at any indexed angle), and looks at points spread
over the whole surface of the body. The `result` is

- `pass`: everything is within `tolerance` (0.1 mm), but for what is left on purpose;
- `fail`: something is not;
- `not_checked`: nothing wrong was found, but an operation that turns the tool or the part as it
  cuts (5-axis, rotary, turning) or a laser could not be followed. This is not a pass;
- `out_of_date`: a toolpath is missing or stale (`missing`, `stale`), as after a change to the design.

`regions` lists each place that is off, with its size, position, faces, worst deviation (positive:
material left; negative: cut away), the operation that cut there last, and a `finding`:

| Finding | Meaning | Wrong |
|---|---|---|
| `untouched` | material left where no tool has been: a forgotten feature, or one made larger since | yes |
| `cut_short` | material left where a cut stopped short | yes |
| `corner` | a corner too tight for the smallest tool used | yes |
| `overcut` | the body is cut into | yes |
| `outside_stock` | the body reaches outside the stock | yes |
| `tab`, `stock_to_leave`, `into_model` | tabs, stock to leave, threads, chamfers and engravings | no, on purpose |
| `not_checked` | an operation that could not be followed may have cut it | not known |

The part is coloured in the view: green where it is right, amber where material is left (stronger
is more), red where it is cut into, blue for what is on purpose, grey for what was not checked.
`show: false` leaves the view alone and `cam.simulate.hide` clears it; the colours also go as soon
as the design or a toolpath changes.

Its limits: cuts are held in columns `cell` wide (0.25 mm), so material thinner than that left on
a vertical wall is not seen (`wall_resolution`), though a tool going into a wall is found exactly,
move by move (`gouge_moves`). Tools with no `holder_diameter` get the warning
`holder_not_checked`: nothing checks their holder for collisions. Setups with stock of their own
are not taken for the same workpiece (`setups_left_out`).

`cam.post` makes the same check, to 0.1 mm, before it writes anything. It refuses a part that
fails or is out of date, saying why, unless it is given `allow_unverified: true` (in the app, the
box **Post even if the check fails** in the Post form); the result is in its `verified`.

## How the tool goes in

An end mill without teeth at its centre cannot go straight down into solid material: its middle
would stand on it. A tool's `center_cutting` says whether it can (the box **Cuts at its centre** in
the tool form). Not said, drills, pointed tools and ball ends can and flat and bull-nose end mills
cannot.

With a `helix` ramp the tool turns down beside the point where the pass starts, on whichever side
there is room, smaller if need be; where no helix fits it ramps down along the pass at the same
angle. Only where there is no room for that either does it go straight down.

Finishing that follows the surface (parallel, scallop, waterlines and the like) goes straight down
onto the start of each pass. With a tool that does not cut at its centre, and a ramp angle set, it
ramps in along the pass and back where the roughing left solid material there, never below the pass.
A pass shorter than half the tool's diameter has no room for that: leave less stock for the finish.

`cam.generate` then checks every operation's way in against the stock as the operations before it
leave it. Going straight down through air or into a slot already cut is fine. With solid material
under the middle half of the tool's diameter, deeper than 5 % of the diameter, it reports:

| | a ramp angle is set | ramp `plunge` |
|---|---|---|
| the tool cuts at its centre | warning `plunge_into_solid` | nothing |
| it does not | error `plunge_into_solid` | error `plunge_into_solid` |

A helix too narrow to clear what is under the tool's middle (a bore little wider than the tool)
counts as going straight down. A `drill` operation, other than tapping, with a tool that does not cut at its
centre makes no toolpath and gives the error `not_center_cutting`. `cam.verify` fails a part with
either error, so `cam.post` refuses it. The entries of an operation tilted away from the setup's axis
are not checked (`entries_unchecked`).
## Gentle tips

A finishing contour that runs round a thin, sharp tip breaks it off in a weak material, such as
softwood across its fibre. `gentle_tips` gives the tips that need it passes of their own. It is off unless asked for (in the app: **Thin tips** in the operation's form, and the
fibre direction under **Material** in the setup's):

- Each side of the tip is cut on its own, starting in the air `start_clearance` (2 mm) off the
  tip and cutting towards the thicker part, right and left in turn at each depth. No pass goes
  round the tip. The end of a rounded or cut-off tip is cut half with each side.
- The depth steps are `stepdown` (1.5 mm) and the cutting feed is `feed` (default half the
  tool's cutting feed).
- Which tips get them depends on the cutter, on the angle of the tip, and on the side of the tip
  that is nearest to the direction of the fibre:
  - The fibre runs between the two sides, or along one: never. The fibre holds such a tip together.
  - From there to 30 degrees off the fibre: tips up to an angle that rises evenly from the first
    value in the table to the second.
  - 30 degrees or more off the fibre, up to straight across it: tips up to the second value.

  | Widest diameter of the cutter | Just off the fibre | From 30 degrees off it |
  |---|---|---|
  | 4 mm or less | 12 degrees | 40 degrees |
  | 8 mm | 15 degrees | 50 degrees |
  | 18 mm or more | 25 degrees | 60 degrees |

  Diameters in between get angles in between. These are values judged from general tests in softwood
  with an 8 mm cutter. They are not narrowed down by tests, and those for other cutters are
  estimates. `max_angle_deg` (0: by this table) sets the second value yourself; the first is then
  at most that.
- `left_first` cuts the left side before the right one. With `slow_thickness` above 0 the tip feed
  holds only until the tip is that thick; the rest of the pass runs at the tool's cutting feed.
- `roughing_speed` (0.7) is the share of the cutting feed at which the roughing beside a tip runs:
  the ring or pass next to the wall, and the pass round the tip. This is done at every tip up to
  the second value in the table, so also at those that are then finished as usual. Farther from the tip, and from the
  wall, the roughing keeps its feed. 1 turns this off.
- `wall_step` (0, at most 0.2 mm either way) changes the distance from the wall at each depth
  step. Above 0 the first step cuts to size and each deeper one stays that much further off, so
  the tool clears the wall above it and the part gets thicker towards the bottom. Below 0 the
  first step stays off and each deeper one comes closer, and the last cuts the whole wall to size.
- The treatment ends where the part is `thickness_across` thick for a tip that points across the
  fibre, `thickness_along` for one along it, and in between for a direction in between (by the sine
  of the angle). Both are 0 by default, which takes 5/8 and 5/16 of the cutter's diameter: 5 and
  2.5 mm for an 8 mm cutter, so a larger cutter treats a longer part of the tip. The setup's `fibre_deg` is the fibre's direction in degrees
  from X; without it every tip counts as across the fibre.
- There the tip pass curves off the surface on an arc, `exit_offset` (0.3 mm) off it after
  `exit_distance` (10 mm). The normal finish curves on along the same arc, and both cut the last
  `overlap` (2 mm) on the surface. A side too short for that is cut whole by the tip pass.

It works on the operations that cut walls level by level: 2D contour (side outside or inside, no
tabs), 2D pocket and 2D adaptive (tips of islands and of the wall), 3D pocket and 3D adaptive
roughing, and waterlines (`contour3d`). Finishing that follows the surface (scallop, parallel,
steep and shallow, pencil and the like) ignores it, with a warning.

- A 2D contour changes only its last pass; its roughing passes go round the tip. Leave about
  1.5 mm in the roughing before it.
- The clearing operations change the last ring of each level along the part. Where the ring next
  to it is farther than 1.5 mm from the wall, one pass goes round the tip 1.5 mm off it first. Then
  the sides are cut, the tool staying down between them, and then the rest of the ring. `wall_step`
  has no effect here.
- Roughing that leaves stock leaves it on the tip too: a finish that then goes round the tip at
  that height pushes on it from both sides again. Leave 0 where no later operation needs it.

A side that is a row of saw teeth is one side: the passes run on over the teeth, up to 20 mm apart,
until the tip is thick enough between the teeth too.

The angle is measured between the tip's sides from 2 to 6 mm behind its point, so a tip that is
rounded or cut off over up to 3 mm, or ragged because the outline was read off a grid, still counts
as one. The notice has the number of tips (`gentle_tips`), the
sharpest angle and the feed, the number of sharp tips that are finished as usual by the rule above
(`gentle_tips_usual`), and warns about tips with no room beside them for the passes
(`gentle_tips_no_room`, finished as usual) and passes that end without the arc
(`gentle_tips_no_arc`).

```json
{"command": "cam.setup.set", "params": {"setup": 1, "fibre_deg": 0}}
{"command": "cam.operation.set", "params": {"operation": 3, "gentle_tips": {"feed": 300}}}
```

## The Manufacture workspace

CAM lives in the **Manufacture** workspace (the workspace switcher at the top left, or
`ui.workspace {"workspace": "manufacture"}` over the control channel), not in Design. Its
MANUFACTURE ribbon tab carries the commands in seven panels: SETUP (Create Setup, Add Tool,
Tool Kit, Set Machine), 2D MILLING, 3D MILLING, DRILLING and MULTI-AXIS (a button per
operation kind, see `docs/cam-operations.md`), TOOLPATHS (Generate Toolpaths, Show Simulation,
Simulate, Post Process) and INSPECT (Inspect Manufacturing, CAM Notices, Operation Kinds). A
button for a kind opens the command box with `cam.operation.<kind>` filled in (its parameters
at their defaults and the geometry it reads); `setup` and `tool` default to the only setup and
the library's first tool. A panel on
the right lists the tools, setups and operations with each one's status and issues, with
Generate, Simulate and Post buttons. The buttons for commands that take parameters open the
command box with a filled-in call to edit and run (there are no CAM dialogs yet); the others run
at once, and `cam.simulate`, `cam.simulate.show` and `cam.post` take the design's only setup when
`setup` is left out. Post Process asks where to save the `.nc` file. A simulation shown from a
script or the agent switches to the workspace by itself, and leaving the workspace ends it.

## Analysing a part (`cam.analyze`)

Before any plan, `cam.analyze {setup?, machine?, material?, faces?}` reports what the part asks
of the machining, measured in the setup's frame (+z is the tool axis). It changes nothing.
- **Features**, each with its faces and numbers:
  - pockets and steps: depth, floor area, the largest roughing tool (the widest circle on the
    floor), the largest finishing tool (twice the smallest inside radius), sharp inside corners;
  - holes: diameter, depth, through or blind, and the thread it is a tap drill for;
  - islands and bosses: their heights;
  - free-form regions: the smallest radius, and with it the largest ball tool;
  - undercuts: the faces no straight tool reaches.
- **Access:** the share of the part each of ±x, ±y, ±z reaches, and the fewest directions that
  reach everything (one setup each on a 3-axis machine).
- **Limits** the features put on the tools: the deepest feature and the reach it needs, and the
  smallest tool with the spindle speed it wants. These are judged against the machine's
  collets, tool slots and top speed.
- **Fit:** the part and the stock against the work area, and the room under the gantry.

Issues come with codes:
- `undercut`;
- `sharp_inside_corner`;
- `deep_narrow`;
- `needs_second_side`;
- `setups_needed`;
- `exceeds_work_area` or `turn_to_fit`;
- `gantry_room`;
- `spindle_too_slow_for_small_tool`;
- `machine_unknown`.

## Choosing how the part is held (`cam.workholding`)

How a part is held decides its setups, its stock, what is finished by hand and how far it bends
under the cut, so the plan starts with it. `cam.workholding {setup?, bodies?, machine?,
material?, tool_diameter?, finishing_force?, deflection_limit?, strategy?}` checks six ways to
hold the part against its geometry and the machine, and changes nothing:
- **`tabs`**: the part stays in a frame of stock, held by a web and tabs. It needs a waist: the
  part's edge within about a millimetre of one height round its outline (`no_waist` otherwise).
- **`sprues`**: the frame again, with small bars to the part where its edge is thickest. It holds
  any outline; each sprue is sawn off and filed.
- **`pin`**: a pin through a hole of the part, the flat sides of the boss round it clamped
  between washers on a post. The boss is finished first from the solid stock, then the part
  turns on the pin; it is found again exactly each time and nothing is left to file.
- **`vise`**: a vise on two parallel walls of the part, the tool from above and, turned over,
  from below.
- **`stub`**: a stub of stock left on the stiffer end of the part's long axis, gripped in a vise
  and cut off at the end.
- **`rotary`**: the stub in a rotary module's chuck, every side in one setup (`no_rotary` when
  the machine has none, `too_big_for_rotary` when the part does not fit it).

A part held at one end bends: for `pin`, `stub` and `rotary` the part's thickness is measured
across sections from the grip to its far end, and the deflection there under a finishing cut
(default 10 N; the material's modulus from `cam.job.set` or `material`) is integrated over the
sections as a cantilever. Above `deflection_limit` (default 0.02 mm) a `flex` issue names the
weakest section.

Each strategy is costed in points so they can be compared: `hand_finish` (spots filed by hand),
`setups`, `extra_cut` (stock cut only to hold the part, such as the ring round a frame),
`deflection`, `location` (a turned-over part found again from the stock's box, not a feature of
the part) and `fixture` (a pin fixture or soft jaws to make). Each cost has its reason; the
strategies come best first with the one `recommended`, their setups in order, what is finished
by hand and the fixture bodies to add in design coordinates (boxes and cylinders, each naming
the setups whose `fixtures` it belongs in). When the two best are within 3 points a
`close_call` says the person's fixtures and priorities decide.

## The machine

Every check needs to know the machine. A setup that names none gets a generic machine with no
limits. Every result then carries `machine_unknown`, `cam.inspect` lists the setup, and
`cam.post` refuses unless it is given `allow_unknown_machine: true`.

## Makera machines (Carvera, Carvera Air, Z1)

Every machine, these included, is a machine file (`docs/cam-machines.md`): its numbers, options,
tool kit, sources and notes, listed by `cam.machine.list`. A design can add its own with
`cam.machine.define`.

CAM stays generic, and the Makera desktop machines are first-class: presets `carvera`,
`carvera_air` and `z1`, each with a `_4axis` variant for the maker's rotary module, carry the
published work area, gantry clearance, spindle range and power, maximum travel speed, tool
changer (6-slot automatic on the Carvera, by hand on the Air and Z1), the collet sizes and the
rotary module's stock capacity (`cam.machine.list` shows every number). With one of them on a
setup:

- `cam.generate` and `cam.post` check every tool and toolpath against the machine: a spindle
  speed or feed past the machine's (`spindle_speed`, `feed_limit`: the post writes the maximum
  and says so), a shank no collet takes (`collet`), a toolpath wider than the work area
  (`work_area`, an error) or the rotary module's capacity (`rotary_capacity`), and tools beyond
  the changer's slots or every change on a manual machine (`manual_tool_change`).
- `cam.post` picks the `makera` post by itself. It writes the control's own dialect as Makera
  documents it: millimetres only (`G21 G90 G94 G17`), `M6 T<n>` tool changes with the control
  measuring the tool length itself (no `G43`), `M7`/`M9` for the air blast, `G28` to park, the
  `A` word for the 4th-axis module, no canned cycles (drilling is expanded), `;` comments and
  `M2`. Programs are `.cnc` files for Makera's controller software.
- `cam.tool.kit {kit: makera_essential, material: aluminium | wood | plastic}` adds Makera's
  1/8" bit set (single-flute flat end mills, ball end mills, a 90° chamfer bit, a 30° engraving
  bit and drills in 3.175, 2 and 1 mm) with feeds from chip loads for the material, scaled for
  the small cutters and held within the machine's spindle and feed limits, and a starting
  stepdown per diameter in the notice.

The Carvera's rotary module turns about X (`A`), continuous; Makera's firmware limits the rotary
feed itself, so the post writes ordinary feeds. The firmware's manual-change prompt handles tools
beyond the six slots, and all tools on the Air and Z1. Probing and work offsets are done on
the machine (the controller's probing cycles set `G54`), not in the program.

Laser: each preset carries its module (`laser`: the Carvera's built-in 2.5 W, the 5 W modules
of the Air and Z1; 445 nm). The kit adds a laser tool (`kind: laser`, the spot as its
diameter). `laser_cut` follows curves with the kerf offset to a side in passes; `laser_engrave`
fills the regions inside loops with raster lines, then their outline. Moves carry the beam's
power (0..1); the `makera` post enters laser mode with `M321`, puts the beam at its focus with
`G0 Z0`, writes no Z words, writes power as `S0.5`, air assist as `M7`, and leaves with `M9` and
`M322`. The `grbl` post uses `M4` with `S` 0..1000. A laser operation on a machine without a
module is a `no_laser` error; the stock simulation leaves laser work alone.

Rotary and turning operations turn about the machine's rotary axis through the setup's origin:
put the origin on the axis's centreline, and an operation with no `orientation` takes its frame
from there, its x along the machine's rotary axis (X for the Carvera's module, Y for a machine
whose A axis lies along Y). An `orientation` on the operation overrides it.

Turning on the rotary axis (a 4-axis machine; the part turns on A while a vertical cutter
cuts it like a lathe tool): `turn_face` faces the part's end back in steps, `turn_profile` is
the model's profile along the axis, `turn_groove` cuts a groove of a width and depth, and
`turn_thread` cuts a helix of the pitch over a length in passes (equal area per pass), the
tool's form giving the thread's (a 60° V bit for a V thread). Thread milling of holes and
bosses on a 3-axis machine is `thread`.

## Parametric operations in the Browser

A setup's operations are a chain of parametric steps. Each has a signature that hashes its own
definition, its tool, the setup (bodies, fixtures, WCS, stock, machine), the model's geometry,
the signature of the operation before it and the generation id of that operation's toolpath
(a fresh id each time a toolpath is generated). Editing an operation (anything but its name)
or suppressing it clears its toolpath: nothing of it is drawn and it shows as not generated
until it is generated again. Changing a parent clears its children the same way: changing a
setup or its machine (anything but its name) clears the toolpaths of all its operations, and
of the setups that carry its stock over; changing a tool (anything but its name) clears those
of the operations that use it; moving an operation into another setup clears its own. Moving
an operation within its setup, or changing the model, makes it and every operation after it stale; regenerating an operation on its own (`cam.generate {operation}`, the row's
Regenerate) makes every operation below it stale, since their rest machining read its old
toolpath; and the ones before it stay as they are. Regenerate Chain (`cam.generate {operation,
chain: true}`) brings the whole chain current through it: the stale operations above it (its
dependencies) regenerate first, then it, then every operation below it. `cam.generate` regenerates only the stale
operations, in order, sweeping the stock through the ones it keeps so rest machining sees
everything removed before it (`all: true` regenerates all; the result says how many were
regenerated and reused). `cam.operation.move` reorders (to an index, before or after another
operation, up or down) or moves an operation to another setup (`setup`, at its end unless
`to`, `before` or `after` say where), and `cam.operation.duplicate` copies an operation after
itself.

The Browser has a Manufacture folder (when the design has tools or setups), grouped by machine:
each machine holds its setups, each setup its operations numbered in order, and the machine's
Tools (the whole library when there is one machine; with several, the tools each one's
operations use, unused ones under the first). Each operation row is coloured by its state
(stale and warnings in amber, errors in red, suppressed dimmed). Dragging an operation onto
another one puts it before that one, in the same setup or another; dropping it on a setup puts
it at the setup's end. A new operation from the ribbon goes into the setup picked in the
Browser (or the picked operation's setup), and opens in the operation editor before it is
added: the same two tabs, with a Setup choice; OK adds it (`cam.operation.add`). In the Manufacture workspace the viewport
draws every generated, enabled operation's toolpath on the workpiece (feed moves in the accent
colour, rapids faint); an operation's eye shows or hides its toolpath and a setup's eye all of
its operations' (`cam.toolpath.visibility {operation | operations | setup | all, visible}`,
view state that is neither saved nor undone). Suppressing, which leaves the operation out of
generation, simulation and posting, is in the menu. Double-click (or Edit in the menu) opens the operation editor, with two tabs over one draft
of the operation. **Fields** is the friendly view: name, type, tool and enabled, then sections
for the kind's own parameters (fixed choices as dropdowns, lengths in mm, angles in degrees),
stock to leave, orientation, geometry (its source, and the picked points and loops as rows to
edit, add or remove), the five heights (what each is measured from and its offset) and
linking (ramp, leads, stay-down). The form is built from the operation's saved form and its
kind's defaults, so it covers every value of every kind. **JSON** is the advanced view: the
same draft as the text `cam.operation.set` takes, to read, copy or paste. Edits carry across
when switching tabs; JSON that does not parse keeps its tab and blocks Apply. Apply and OK run
`cam.operation.set` with the draft as one undo step; a refusal keeps the draft and says why.
When the operation changes elsewhere (an assistant, undo), an untouched draft follows it and an
edited one offers Reload. A tool in the Browser's Tools folder opens in the same editor: its Fields tab has the
name, tool number and length offset, the kind with the kind's own sizes (corner radius, tip
angle, wavelength…), the size (diameter, flute length, shank, stick-out, holder, flutes) and
the feeds and speeds, and says how many operations use the tool; Apply runs `cam.tool.set`.
Assistants never use the editor: they set the JSON directly with `cam.operation.set` and
`cam.tool.set`. The menu has Edit,
Regenerate, Regenerate Chain, Simulate to Here, Move Up and Down, Duplicate, Show/Hide Toolpath, Suppress and
Delete, and a setup's menu Generate, Regenerate All, Simulate and Post Process.

Generating from the ribbon, the panel or the Browser runs off the window thread: the window
prepares each operation (its geometry and meshes) and a worker computes the toolpaths in
order, sweeping the stock between them. The Browser animates the operation being computed
(a spinning arc on its row, its setup's and the Manufacture folder's, the name in the accent
colour), shows the ones still waiting as queued, and takes each toolpath in as it finishes; the
status line reports how many were generated and how many were unchanged. A second Generate
while one runs is refused. `cam.generate` from a script, the CLI or an agent still runs to the
end and returns its result.

## Post processors

`makera` (Makera Carvera, Carvera Air and Z1, see above), `generic` (RS-274 for most 3-axis controls: tool changes, length offsets, canned drilling
cycles), `grbl` (routers: no tool changer or canned cycles), `fiveaxis` (A/B/C words through
the machine's kinematics; `G43.4` TCP when the machine has it, else machine coordinates with the
moves linearised to the machine's tolerance) and `mach3` (Mach3: `G21 G90 G94 G17 G40 G49 G80`,
`T M6` manual tool changes with `M5`, `M9` and `G53 G0 Z0` before each change after the first,
`G43 H`, canned cycles, the A word for a 4th axis, `.tap` files; dwell `P` in seconds, Mach3's
default, so a Mach3 set to read it in milliseconds needs that setting changed back). `cam.post.list`
lists them.

## Notice codes

`outline_grid` (warning: an outline could not be followed along its own edges and was read on a
grid, whose cells the message gives; see [cam-boundaries.md](cam-boundaries.md)),
`plunge_into_solid`, `not_center_cutting`, `entries_unchecked` (see [How the tool goes in](#how-the-tool-goes-in)),
`no_toolpath`, `tool_too_large`, `tool_too_short`, `below_bottom`, `tilt_limit`,
`shank_collision`, `holder_collision`, `fixture_collision`, `rapid_collision`, `gouge`, `gouge_move`,
`untouched`, `cut_short`, `corner`, `overcut`, `outside_stock`, `not_followed`, `setups_left_out`,
`holder_not_checked` (see `cam.verify` above), `unverified` (posted although the check did not pass),
`unknown_parameter` (with the nearest valid name), `machine_axes` (the machine has fewer axes
than the operation needs), `not_generated`, `sketch_not_level`, `face_not_level`,
`hole_not_aligned`, `generation_failed`, `accelerated` (info: the GPU did part of the work),
`scallop_rule`, `scallop_distance` (info: Scallop stepped by distance, not by ridge height, in
part or in all), `scallop_uncut` (warning: Scallop's rings stopped short of the middle of an
area, or part of the area is out of every pass's reach) and `scallop_ridges` (warning: Scallop
leaves ridges higher than its stepover promises over an area; see
[cam-operations.md](cam-operations.md)).

## Where things live

- `crates/cam`: the algorithms (geometry only): offsetting, height maps, the drop cutter in any
  frame, linking, operations, kinematics, simulation, posts, the stored model.
- `crates/engine/src/cmd/cam.rs`: the commands, geometry resolution from bodies, faces and
  sketches, the session's toolpath cache and simulation preview.
- `crates/cam/src/verify.rs` and `crates/engine/src/cmd/cam_verify.rs`: the finished part against the
  body (`cam.verify`), and the check before posting.
- `crates/ui-egui/src/manufacture_workspace.rs`: the Manufacture workspace (ribbon tab, panel,
  button behaviour); `crates/ui-egui/src/cam_panel.rs` and the viewport: the simulation display
  and playback.
- `skills/solidcraft-cam`: how an agent machines a part.
- `skills/solidcraft-makera-guide`: how an agent guides someone new to CAM through a job on a
  Makera machine (the interview, strategy choices explained, Makera-tuned starting numbers,
  notices in plain words, the simulation review and the run steps).
