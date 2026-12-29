use serde_json::{Value, json};

use super::*;
use crate::scenario::Harness;
use solidcraft_engine::geom::prelude::*;

/// A block, a tool, a setup and a pocket operation; returns the operation's id.
fn pocket(h: &mut Harness) -> u64 {
    h.app.run("solid.box", json!({"length": 40, "width": 30, "height": 10, "body_name": "Block"})).unwrap();
    let tool = h.app.run("cam.tool.add", json!({"name": "6 mm flat", "kind": "flat", "diameter": 6})).unwrap()["id"].clone();
    h.app.run("cam.tool.add", json!({"name": "3 mm flat", "kind": "flat", "diameter": 3})).unwrap();
    h.app.run("cam.setup.create", json!({})).unwrap();
    h.app.run("cam.operation.pocket2d", json!({"name": "Pocket", "tool": tool, "stepover": 2, "geometry": {"source": "silhouette"}})).unwrap()["id"]
        .as_u64()
        .unwrap()
}

fn op(h: &Harness, id: u64) -> Value {
    serde_json::to_value(h.app.session.doc.manufacture.operation(id).unwrap().1).unwrap()
}

#[test]
fn fields_tab_shows_every_part_of_the_operation_and_apply_sets_it() {
    let mut h = Harness::new();
    let id = pocket(&mut h);
    crate::browser::cam::edit(&mut h.app, id);
    // The sections open with an animation: let the window settle before clicking.
    h.frames(20);
    for w in ["Fields", "JSON", "Name", "Type", "Tool", "Stepover (mm)", "Direction", "Parameters", "Heights", "Linking", "Geometry", "Apply", "OK"] {
        assert!(h.widget(w).is_some(), "{w} is drawn");
    }
    let undo = h.app.session.undo.len();
    let ed = h.app.cam_editor.as_mut().unwrap();
    assert_eq!(ed.tab, Tab::Fields);
    assert!(!ed.edited());
    ed.draft["stepover"] = json!(1.25);
    ed.draft["heights"]["bottom"] = json!({"from": "model_top", "offset": -3.0});
    h.frames(1);
    h.step(&json!({"widget": "Apply"})).unwrap();
    let now = op(&h, id);
    assert_eq!(now["stepover"], 1.25);
    assert_eq!(now["heights"]["bottom"]["offset"], -3.0);
    assert_eq!(h.app.session.undo.len(), undo + 1, "one undo step");
    let ed = h.app.cam_editor.as_ref().expect("Apply keeps the editor open");
    assert!(!ed.edited(), "the draft is the operation again");
}

#[test]
fn json_tab_carries_the_draft_both_ways_and_ok_applies_it() {
    let mut h = Harness::new();
    let id = pocket(&mut h);
    crate::browser::cam::edit(&mut h.app, id);
    // The sections open with an animation: let the window settle before clicking.
    h.frames(20);
    h.app.cam_editor.as_mut().unwrap().draft["stepover"] = json!(1.5);
    h.step(&json!({"widget": "JSON"})).unwrap();
    h.frames(20);
    let ed = h.app.cam_editor.as_mut().unwrap();
    assert_eq!(ed.tab, Tab::Json);
    let v: Value = serde_json::from_str(&ed.text).unwrap();
    assert_eq!(v["stepover"], 1.5, "the field edit is in the text");
    // A text that does not parse keeps the JSON tab and blocks Apply.
    ed.text = "{ not json".into();
    switch(ed, Tab::Fields);
    assert_eq!(ed.tab, Tab::Json);
    assert!(ed.blocked().is_some());
    // A valid text comes back to the fields.
    let mut v2 = v.clone();
    v2["stepdown"] = json!(0.75);
    ed.text = serde_json::to_string_pretty(&v2).unwrap();
    switch(ed, Tab::Fields);
    assert_eq!(ed.tab, Tab::Fields);
    assert_eq!(ed.draft["stepdown"], 0.75);
    // OK from the JSON tab applies its text and closes.
    switch(ed, Tab::Json);
    v2["stepdown"] = json!(0.5);
    ed.text = serde_json::to_string_pretty(&v2).unwrap();
    h.frames(1);
    h.step(&json!({"widget": "OK"})).unwrap();
    assert!(h.app.cam_editor.is_none(), "OK closes");
    let now = op(&h, id);
    assert_eq!(now["stepdown"], 0.5);
    assert_eq!(now["stepover"], 1.5);
}

#[test]
fn a_refused_apply_keeps_the_draft_and_says_why() {
    let mut h = Harness::new();
    let id = pocket(&mut h);
    crate::browser::cam::edit(&mut h.app, id);
    h.frames(1);
    let mut ed = h.app.cam_editor.take().unwrap();
    ed.draft["tool"] = json!(999);
    assert!(!apply(&mut h.app, &mut ed));
    assert!(ed.message.as_ref().is_some_and(|m| m.1), "{:?}", ed.message);
    assert_eq!(ed.draft["tool"], 999, "the draft stays for fixing");
}

#[test]
fn an_untouched_draft_follows_changes_made_elsewhere() {
    let mut h = Harness::new();
    let id = pocket(&mut h);
    crate::browser::cam::edit(&mut h.app, id);
    h.frames(1);
    // An assistant sets the JSON directly.
    h.app.run("cam.operation.set", json!({"operation": id, "stepover": 2.75})).unwrap();
    h.frames(1);
    assert_eq!(h.app.cam_editor.as_ref().unwrap().draft["stepover"], 2.75);
    // An edited draft is kept, with Reload offered.
    h.app.cam_editor.as_mut().unwrap().draft["stepover"] = json!(1.0);
    h.app.run("cam.operation.set", json!({"operation": id, "stepover": 3.0})).unwrap();
    h.frames(20);
    assert_eq!(h.app.cam_editor.as_ref().unwrap().draft["stepover"], 1.0);
    assert!(h.widget("Reload").is_some());
    h.step(&json!({"widget": "Reload"})).unwrap();
    h.frames(1);
    assert_eq!(h.app.cam_editor.as_ref().unwrap().draft["stepover"], 3.0);
    // Deleting the operation closes the editor.
    h.app.run("cam.operation.remove", json!({"operation": id})).unwrap();
    h.frames(1);
    assert!(h.app.cam_editor.is_none());
}

#[test]
fn changing_the_kind_keeps_the_common_parts() {
    let mut h = Harness::new();
    let id = pocket(&mut h);
    let mut v = op(&h, id);
    let Value::Object(m) = &mut v else { panic!("an object") };
    change_kind(m, "drill");
    assert_eq!(m["type"], "drill");
    assert!(m.contains_key("cycle") && !m.contains_key("stepover"), "{m:?}");
    assert_eq!(m["name"], "Pocket");
    assert!(m.contains_key("heights") && m.contains_key("linking"));
}

#[test]
fn values_read_and_type_as_people_write_them() {
    assert_eq!(label_of("stay_down_distance", &json!(0.0)), "Stay down distance (mm)");
    assert_eq!(label_of("angle_deg", &json!(2.0)), "Angle (°)");
    assert_eq!(label_of("passes", &json!(3)), "Passes");
    assert_eq!(kind_label("pocket2d"), "Pocket 2D");
    assert_eq!(kind_label("steep_shallow"), "Steep shallow");
    assert_eq!(number_text(&json!(0.30000000000000004)), "0.3");
    assert_eq!(parse_number("2,5", false), Some(json!(2.5)));
    assert_eq!(parse_number("4 mm", false), Some(json!(4.0)));
    assert_eq!(parse_number("2.5", true), None, "a count is whole");
    assert_eq!(parse_point("1, 2, 3"), Some(json!([1.0, 2.0, 3.0])));
    assert_eq!(parse_point(""), Some(Value::Null));
    assert_eq!(parse_point("1"), None);
    assert_eq!(new_item("geometry.points", None), json!([0.0, 0.0, 0.0]));
    assert_eq!(new_item("geometry.loops", None), json!([]));
    assert_eq!(new_item("geometry.loops.0", None), json!([0.0, 0.0]));
    assert_eq!(new_item("geometry.loops", Some(&json!([[1.0, 1.0], [2.0, 1.0]]))), json!([]));
    assert_eq!(new_item("geometry.points", Some(&json!([4.0, 5.0, 6.0]))), json!([4.0, 5.0, 6.0]));
}

#[test]
fn picked_points_are_rows_to_edit_add_and_remove() {
    let mut h = Harness::new();
    h.app.run("solid.box", json!({"length": 60, "width": 40, "height": 15})).unwrap();
    h.app.run("cam.tool.add", json!({"name": "2 mm drill", "kind": "drill", "diameter": 2})).unwrap();
    h.app.run("cam.setup.create", json!({})).unwrap();
    let id = h
        .app
        .run("cam.operation.drill", json!({"geometry": {"source": "holes", "points": [[10, 10, 15], [50, 10, 15]], "diameter": 2}}))
        .unwrap()["id"]
        .as_u64()
        .unwrap();
    crate::browser::cam::edit(&mut h.app, id);
    // Fold the parameters away so the geometry section is in view, then open it.
    h.frames(20);
    h.step(&json!({"widget": "Parameters"})).unwrap();
    h.frames(20);
    h.step(&json!({"widget": "Geometry"})).unwrap();
    h.frames(20);
    assert!(h.widget("Points").is_some(), "the points are a list");
    assert!(h.widget("10, 10, 15").is_some(), "each point is a field");
    h.step(&json!({"widget": "Add"})).unwrap();
    h.frames(2);
    assert_eq!(h.app.cam_editor.as_ref().unwrap().draft["geometry"]["points"].as_array().map(Vec::len), Some(3));
    h.step(&json!({"widget": "Apply"})).unwrap();
    assert_eq!(op(&h, id)["geometry"]["points"][2], json!([50.0, 10.0, 15.0]), "Add repeats the last point");
}

fn tool(h: &Harness, id: u64) -> Value {
    serde_json::to_value(h.app.session.doc.manufacture.tools.get(id).unwrap()).unwrap()
}

#[test]
fn tools_open_in_the_same_editor_and_apply_through_tool_set() {
    let mut h = Harness::new();
    let op = pocket(&mut h);
    let id = h.app.session.doc.manufacture.operation(op).unwrap().1.tool;
    crate::browser::cam::edit_tool(&mut h.app, id);
    h.frames(20);
    let ed = h.app.cam_editor.as_ref().unwrap();
    assert_eq!(ed.target, Target::Tool(id));
    // The short form: what the toolpaths need. The rest waits under More.
    for w in ["Fields", "JSON", "Name", "Kind", "Diameter (mm)", "Flute length (mm)", "Stick-out (mm)", "More"] {
        assert!(h.widget(w).is_some(), "{w} is drawn");
    }
    for w in ["Tool number (T)", "Holder diameter (mm)", "Spindle speed (rev/min)"] {
        assert!(h.widget(w).is_none(), "{w} waits folded away");
    }
    h.step(&json!({"widget": "More"})).unwrap();
    h.frames(20);
    for w in ["Tool number (T)", "Length offset (H)", "Holder diameter (mm)", "Flutes", "Feeds and speeds", "Spindle speed (rev/min)", "Coolant"] {
        assert!(h.widget(w).is_some(), "{w} is drawn under More");
    }
    assert!(h.widget("Used by 1 operation: a change makes their toolpaths stale.").is_some());
    let undo = h.app.session.undo.len();
    let ed = h.app.cam_editor.as_mut().unwrap();
    ed.draft["feeds"]["spindle_rpm"] = json!(12000.0);
    ed.draft["number"] = json!(4);
    h.frames(1);
    h.step(&json!({"widget": "Apply"})).unwrap();
    let now = tool(&h, id);
    assert_eq!(now["feeds"]["spindle_rpm"], 12000.0);
    assert_eq!(now["number"], 4);
    assert_eq!(h.app.session.undo.len(), undo + 1, "one undo step");
    // A new kind with its own size, from the JSON draft.
    let ed = h.app.cam_editor.as_mut().unwrap();
    switch(ed, Tab::Json);
    let mut v: Value = serde_json::from_str(&ed.text).unwrap();
    v["kind"] = json!("bull_nose");
    v["corner_radius"] = json!(0.5);
    ed.text = serde_json::to_string_pretty(&v).unwrap();
    h.frames(1);
    h.step(&json!({"widget": "OK"})).unwrap();
    assert!(h.app.cam_editor.is_none(), "OK closes");
    let now = tool(&h, id);
    assert_eq!((now["kind"].as_str(), now["corner_radius"].as_f64()), (Some("bull_nose"), Some(0.5)));
}

#[test]
fn a_tool_is_said_to_cut_at_its_centre_with_a_click() {
    let mut h = Harness::new();
    let op = pocket(&mut h);
    let id = h.app.session.doc.manufacture.operation(op).unwrap().1.tool;
    crate::browser::cam::edit_tool(&mut h.app, id);
    h.frames(20);
    assert!(tool(&h, id).get("center_cutting").is_none(), "looking at a tool says nothing of it");
    h.step(&json!({"widget": "Cuts at its centre (may drill)"})).unwrap();
    h.frames(1);
    h.step(&json!({"widget": "Apply"})).unwrap();
    assert_eq!(tool(&h, id)["center_cutting"], true);
}

#[test]
fn a_tool_kind_brings_its_own_sizes() {
    assert_eq!(tool_kind_default("drill", 3.0), json!({"tip_angle_deg": 118.0}));
    assert_eq!(tool_kind_default("bull_nose", 6.0)["corner_radius"], json!(0.6000000000000001));
    assert_eq!(tool_kind_default("flat_end", 6.0), json!({}));
    let kinds = cam::ops::variants::<cam::tool::ToolKind>(json!({"kind": "\u{1}"}));
    for k in ["flat_end", "ball_end", "bull_nose", "chamfer", "drill", "laser", "tapered_ball"] {
        assert!(kinds.iter().any(|x| x == k), "{k} in {kinds:?}");
    }
    assert_eq!(label_of("wavelength_nm", &json!(445.0)), "Wavelength (nm)");
}

#[test]
fn setups_open_with_stock_origin_and_machine_and_turn_over() {
    let mut h = Harness::new();
    pocket(&mut h);
    let top = h.app.session.doc.manufacture.setups[0].id;
    let bottom = h.app.run("cam.setup.create", json!({"name": "Bottom"})).unwrap()["id"].as_u64().unwrap();
    crate::browser::cam::edit_setup(&mut h.app, bottom);
    h.frames(20);
    assert_eq!(h.app.cam_editor.as_ref().unwrap().target, Target::Setup(bottom));
    for w in ["Fields", "JSON", "Name", "Stock", "Origin and axes", "Turn Over About X", "Machine", "Bodies"] {
        assert!(h.widget(w).is_some(), "{w} is drawn");
    }
    let top_name = h.app.session.doc.manufacture.setups[0].name.clone();
    assert!(h.widget(&format!("Starts from what `{top_name}` leaves after its operations (setup 0: the one before).")).is_some());
    assert!(!h.app.cam_editor.as_ref().unwrap().draft.as_object().unwrap().contains_key("operations"), "operations are edited on their own");
    // Turning over applies at once: the tool axis points down and the origin is the corner.
    h.step(&json!({"widget": "Turn Over About X"})).unwrap();
    h.frames(2);
    let st = h.app.session.doc.manufacture.setup(bottom).unwrap().clone();
    assert!((st.wcs.z.z + 1.0).abs() < 1e-9, "{:?}", st.wcs);
    assert_eq!(h.app.cam_editor.as_ref().unwrap().draft["wcs"]["z"], json!([0.0, 0.0, -1.0]));
    // A machine preset from the draft, applied through cam.setup.set.
    let ed = h.app.cam_editor.as_mut().unwrap();
    ed.draft["machine"] = serde_json::to_value(cam::machine::Machine::preset("carvera").unwrap()).unwrap();
    h.frames(1);
    h.step(&json!({"widget": "Apply"})).unwrap();
    assert_eq!(h.app.session.doc.manufacture.setup(bottom).unwrap().machine.post, "makera");
    assert_eq!(h.app.session.doc.manufacture.setups[0].id, top, "the first setup is untouched");
}

#[test]
fn area_operations_show_their_boundary() {
    let mut h = Harness::new();
    pocket(&mut h);
    let tool = h.app.session.doc.manufacture.tools.tools[0].id;
    let id = h.app.run("cam.operation.adaptive3d", json!({"tool": tool})).unwrap()["id"].as_u64().unwrap();
    crate::browser::cam::edit(&mut h.app, id);
    h.frames(20);
    for w in ["Boundary", "Machine within", "Tool", "Additional offset (mm)", "Stay within the stock", "Keep clear of fixtures"] {
        assert!(h.widget(w).is_some(), "{w} is drawn");
    }
    let ed = h.app.cam_editor.as_mut().unwrap();
    assert_eq!(ed.draft["boundary"]["source"], "auto");
    ed.draft["boundary"]["source"] = json!("bounding_box");
    ed.draft["boundary"]["containment"] = json!("center");
    h.frames(1);
    h.step(&json!({"widget": "Apply"})).unwrap();
    let b = h.app.session.doc.manufacture.operation(id).unwrap().1.boundary;
    assert_eq!((b.source, b.containment), (cam::boundary::Source::BoundingBox, cam::boundary::Containment::Center));
}

#[test]
fn a_selection_boundary_takes_what_is_selected_in_the_viewport() {
    let mut h = Harness::new();
    pocket(&mut h);
    let tool = h.app.session.doc.manufacture.tools.tools[0].id;
    let id = h.app.run("cam.operation.pocket3d", json!({"tool": tool, "boundary": "selection"})).unwrap()["id"].as_u64().unwrap();
    crate::browser::cam::edit(&mut h.app, id);
    h.frames(20);
    // Nothing picked yet: the editor says so.
    assert!(h.widget("Nothing is picked: select faces or a sketch in the viewport, then Use Selected").is_some());
    // The top face picked in the viewport: Use Selected makes it the geometry and the boundary.
    h.app.run("select.set", json!({"items": [{"type": "face", "body": "Block", "index": 0, "point": [20.0, 15.0, 10.0]}]})).unwrap();
    h.frames(2);
    h.step(&json!({"widget": "Use Selected (1 face)"})).unwrap();
    h.frames(2);
    let ed = h.app.cam_editor.as_mut().unwrap();
    assert_eq!(ed.draft["geometry"], json!({"source": "faces", "points": [[20.0, 15.0, 10.0]]}));
    assert_eq!(ed.draft["boundary"]["source"], "selection");
    h.step(&json!({"widget": "Apply"})).unwrap();
    let saved = op(&h, id);
    assert_eq!(saved["geometry"]["source"], "faces");
    assert!(h.widget("Selection: 1 face").is_some());
    // A new operation opens in the same editor, its geometry from the selection, for the setup
    // picked in the Browser; OK adds it there.
    let second = h.app.run("cam.setup.create", json!({"name": "Second"})).unwrap()["id"].as_u64().unwrap();
    h.app.tree.picked_cam = Some(crate::browser::cam::CamPick::Setup(second));
    h.app.start("cam.operation.scallop");
    h.frames(20);
    let ed = h.app.cam_editor.as_ref().expect("the editor opens on the new operation");
    assert_eq!(ed.target, Target::NewOperation(second));
    assert_eq!(ed.draft["type"], "scallop");
    assert_eq!(ed.draft["geometry"], json!({"source": "faces", "points": [[20.0, 15.0, 10.0]]}));
    for w in ["Fields", "JSON", "Setup", "Boundary", "Selection: 1 face"] {
        assert!(h.widget(w).is_some(), "{w} is drawn");
    }
    h.step(&json!({"widget": "OK"})).unwrap();
    assert!(h.app.cam_editor.is_none(), "OK adds it and closes");
    let st = h.app.session.doc.manufacture.setup(second).unwrap();
    assert_eq!(st.operations.len(), 1, "added to the picked setup");
    assert_eq!(st.operations[0].kind.type_name(), "scallop");
    // Drilling kinds take picked faces as holes.
    h.app.start("cam.operation.drill");
    assert_eq!(h.app.cam_editor.as_ref().unwrap().draft["geometry"]["source"], "holes");
}

#[test]
fn operations_drag_to_reorder_and_into_another_setup() {
    let mut h = Harness::new();
    let first = pocket(&mut h);
    let tool = h.app.session.doc.manufacture.tools.tools[0].id;
    let second = h.app.run("cam.operation.face", json!({"name": "Face", "tool": tool, "stepover": 4})).unwrap()["id"].as_u64().unwrap();
    let other = h.app.run("cam.setup.create", json!({"name": "Bottom"})).unwrap()["id"].as_u64().unwrap();
    h.app.ui.tab = crate::manufacture_workspace::TAB.into();
    h.settle();
    let ids = |h: &Harness, k: usize| -> Vec<u64> { h.app.session.doc.manufacture.setups[k].operations.iter().map(|o| o.id).collect() };
    assert_eq!(ids(&h, 0), vec![first, second]);
    // Onto the first: before it.
    h.step(&json!({"drag": [{"handle": "row:2. Face"}, {"handle": "row:1. Pocket"}]})).unwrap();
    h.settle();
    assert_eq!(ids(&h, 0), vec![second, first], "reordered by dragging");
    // Onto the other setup: at its end.
    h.step(&json!({"drag": [{"handle": "row:2. Pocket"}, {"handle": "row:Bottom"}]})).unwrap();
    h.settle();
    assert_eq!((ids(&h, 0), ids(&h, 1)), (vec![second], vec![first]), "moved into the other setup");
    assert_eq!(h.app.session.doc.manufacture.setups[1].id, other);
    // The tree: the machine holds its setups and the tools.
    for w in ["row:Bottom", "row:Tools"] {
        assert!(crate::scenario::handle_at(w).is_some() || h.widget(&w[4..]).is_some(), "{w}");
    }
}

#[test]
fn a_setups_origin_is_placed_on_the_stock_a_design_point_or_picked_on_the_model() {
    let mut h = Harness::new();
    pocket(&mut h);
    let id = h.app.session.doc.manufacture.setups[0].id;
    let origin = |h: &Harness| h.app.session.doc.manufacture.setup(id).unwrap().wcs.origin;
    h.app.run("construct.point.vertex", json!({"point": {"vertex": [40, 30, 10]}, "name": "Datum"})).unwrap();
    h.call("ui.resize", json!({"width": 1400, "height": 1300}));
    h.settle();
    crate::browser::cam::edit_setup(&mut h.app, id);
    h.frames(20);
    for w in ["Place the origin", "Place Origin", "Design point", "Use Point", "Show Stock", "Pick on Model or Stock"] {
        assert!(h.widget(w).is_some(), "{w} is drawn");
    }
    // The stock's top front-left corner (the form's first choices).
    h.step(&json!({"widget": "Place Origin"})).unwrap();
    h.frames(2);
    assert!((origin(&h) - solidcore_record::Vec3::new(-1.0, -1.0, 11.0)).len() < 1e-6, "{:?}", origin(&h));
    assert_eq!(h.app.cam_editor.as_ref().unwrap().draft["wcs"]["origin"], json!([-1.0, -1.0, 11.0]), "the form shows the coordinate");
    // The point the designer placed.
    h.step(&json!({"widget": "Use Point"})).unwrap();
    h.frames(2);
    assert!((origin(&h) - solidcore_record::Vec3::new(40.0, 30.0, 10.0)).len() < 1e-6, "{:?}", origin(&h));
    // Picked on the model: the click that picks the top face puts the origin at its centre.
    h.step(&json!({"widget": "Pick on Model or Stock"})).unwrap();
    h.frames(2);
    assert!(h.app.cam_editor.as_ref().unwrap().origin.picking);
    let top = {
        let st = h.app.session.model.state();
        let b = st.bodies.first().unwrap();
        b.body.faces(0.01).unwrap().into_iter().find(|f| f.plane_normal.is_some_and(|n| n.z > 0.99)).unwrap().index
    };
    h.app.run("select.set", json!({"items": [{"type": "face", "body": "Block", "index": top, "point": [5.0, 5.0, 10.0]}]})).unwrap();
    h.frames(3);
    assert!(!h.app.cam_editor.as_ref().unwrap().origin.picking, "a pick ends picking");
    assert!((origin(&h) - solidcore_record::Vec3::new(20.0, 15.0, 10.0)).len() < 1e-3, "the face's centre: {:?}", origin(&h));
    // The stock is drawn while the setup is edited, and its points snap: a click at its top
    // back-right corner (away from the model) puts the origin there.
    h.step(&json!({"widget": "Pick on Model or Stock"})).unwrap();
    h.frames(2);
    let (shape, wcs) = solidcraft_engine::cmd::cam::setup_stock(&h.app.session, id).unwrap();
    let b = shape.bounds();
    let corner = wcs.to_world(b.max);
    let rect = h.app.viewport.rect.unwrap();
    let at = crate::viewport::projection(&h.app, rect).to_screen(corner).unwrap();
    h.step(&json!({"move": [at.x, at.y]})).unwrap();
    h.frames(3);
    let current = h.app.cam_editor.as_ref().unwrap().origin.current;
    assert!(current.is_some_and(|c| (c - corner).len() < 1e-6), "the corner snaps: {current:?} {corner:?}");
    h.step(&json!({"click": [at.x, at.y]})).unwrap();
    h.frames(3);
    assert!((origin(&h) - corner).len() < 1e-6, "the stock's corner: {:?} {corner:?}", origin(&h));
    // Hidden, the stock does not snap.
    h.app.cam_editor.as_mut().unwrap().origin.hide_stock = true;
    h.step(&json!({"widget": "Pick on Model or Stock"})).unwrap();
    h.frames(2);
    let (shape, wcs) = solidcraft_engine::cmd::cam::setup_stock(&h.app.session, id).unwrap();
    let far = wcs.to_world(shape.bounds().max);
    let at = crate::viewport::projection(&h.app, rect).to_screen(far).unwrap();
    h.step(&json!({"move": [at.x, at.y]})).unwrap();
    h.frames(3);
    let current = h.app.cam_editor.as_ref().unwrap().origin.current;
    assert!(current.is_none_or(|c| (c - far).len() > 1e-3), "{current:?}");
}

#[test]
fn round_stock_starts_with_extra_past_both_ends_so_a_face_has_something_to_cut() {
    let v = super::tagged_default("mode", "relative_cylinder");
    assert!(v["start"].as_f64().is_some_and(|s| s > 0.0) && v["end"].as_f64().is_some_and(|e| e > 0.0), "{v}");
}

#[test]
fn posting_a_part_that_fails_the_check_needs_a_tick_and_verify_shows_why() {
    let mut h = Harness::new();
    // A block 2 mm lower than its stock, with only a drilled hole to machine: its top is never cut.
    h.app.run("solid.box", json!({"length": 40, "width": 30, "height": 10, "body_name": "Block"})).unwrap();
    h.app.run("solid.cylinder", json!({"diameter": 6, "height": 12, "base": [10, 10, -1], "operation": "cut", "targets": ["Block"]})).unwrap();
    let drill = h
        .app
        .run("cam.tool.add", json!({"name": "6 mm drill", "kind": "drill", "diameter": 6, "flute_length": 40, "overall_length": 70}))
        .unwrap()["id"]
        .clone();
    let stock = json!({"mode": "fixed_box", "min": [0, 0, 0], "max": [40, 30, 12]});
    let setup = h.app.run("cam.setup.create", json!({"machine": "carvera", "stock": stock})).unwrap()["id"].as_u64().unwrap();
    h.app.run("cam.operation.drill", json!({"setup": setup, "tool": drill, "geometry": {"source": "holes", "points": [[13, 10, 5]]}})).unwrap();
    h.app.run("cam.generate", json!({})).unwrap();
    crate::cam_editor::open_post(&mut h.app, Some(setup));
    h.frames(20);
    assert!(h.widget(tr("manufacture.field.allow_unverified")).is_some(), "the box is in the form");
    h.step(&json!({"widget": "OK"})).unwrap();
    h.frames(2);
    let ed = h.app.cam_editor.as_ref().expect("the form stays open, with what is wrong");
    let (text, error) = ed.message.clone().unwrap();
    assert!(error && text.contains("unverified") && text.contains("no tool has been"), "{text}");
    assert!(h.app.file_picker.is_none(), "no file is asked for");
    let mut ticked = ed.draft.clone();
    ticked["allow_unverified"] = json!(true);
    h.app.run("cam.post", ticked).unwrap();
    h.app.cam_editor = None;
    // Verify Part: the workspace, the result's window and the coloured part.
    h.app.start("cam.verify");
    h.frames(5);
    assert!(crate::manufacture_workspace::active(&h.app));
    assert!(h.widget(tr("cam.verify.legend_left")).is_some());
    let check = solidcraft_engine::cmd::cam_verify::shown(&h.app.session).cloned().unwrap();
    assert!(!check.patches.is_empty());
    // Leaving the workspace takes the colours away.
    crate::manufacture_workspace::enter(&mut h.app, false).unwrap();
    assert!(solidcraft_engine::cmd::cam_verify::shown(&h.app.session).is_none());
}

#[test]
fn thin_tips_are_an_option_of_the_operations_that_cut_walls() {
    let mut h = Harness::new();
    pocket(&mut h);
    let tool = h.app.session.doc.manufacture.tools.tools[0].id;
    let id = h.app.run("cam.operation.adaptive3d", json!({"tool": tool})).unwrap()["id"].as_u64().unwrap();
    crate::browser::cam::edit(&mut h.app, id);
    h.frames(20);
    assert!(h.widget("Thin tips").is_some());
    h.step(&json!({"widget": "Thin tips"})).unwrap();
    h.frames(20);
    h.step(&json!({"widget": "Cut sharp tips gently"})).unwrap();
    h.frames(2);
    assert_eq!(h.app.cam_editor.as_ref().unwrap().draft["gentle_tips"]["enabled"], json!(true));
    h.step(&json!({"widget": "Apply"})).unwrap();
    assert!(h.app.session.doc.manufacture.operation(id).unwrap().1.gentle_tips.enabled);
    h.app.cam_editor.as_mut().unwrap().draft["gentle_tips"]["enabled"] = json!(false);
    h.frames(1);
    h.step(&json!({"widget": "Apply"})).unwrap();
    assert!(!h.app.session.doc.manufacture.operation(id).unwrap().1.gentle_tips.enabled);
    // Finishing that follows the surface has no such option.
    let id = h.app.run("cam.operation.scallop", json!({"tool": tool})).unwrap()["id"].as_u64().unwrap();
    crate::browser::cam::edit(&mut h.app, id);
    h.frames(20);
    assert!(h.widget("Thin tips").is_none() && h.widget("Boundary").is_some());
    // The fibre direction belongs to the setup.
    let setup = h.app.session.doc.manufacture.setups[0].id;
    crate::browser::cam::edit_setup(&mut h.app, setup);
    h.frames(20);
    assert!(h.widget("Material").is_some());
    h.app.cam_editor.as_mut().unwrap().draft["fibre_deg"] = json!(90.0);
    h.frames(1);
    h.step(&json!({"widget": "Apply"})).unwrap();
    assert_eq!(h.app.session.doc.manufacture.setup(setup).unwrap().fibre_deg, Some(90.0));
}
