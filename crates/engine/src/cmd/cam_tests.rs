//! End-to-end tests of the `cam.*` commands on small parts.

use serde_json::{Value, json};

use crate::Session;

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    match s.execute(id, &p) {
        Ok(v) => v,
        Err(e) => panic!("{id} {p}: {e}"),
    }
}

fn fails(s: &mut Session, id: &str, p: Value) -> String {
    match s.execute(id, &p) {
        Ok(v) => panic!("{id} {p} succeeded: {v}"),
        Err(e) => e.to_string(),
    }
}

/// A 40 x 30 x 10 block with a 6 mm through hole at (10, 10) and a 16 x 10 x 4 pocket at the
/// right.
fn block() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 30, "height": 10, "body_name": "Block"}));
    run(&mut s, "solid.cylinder", json!({"diameter": 6, "height": 12, "base": [10, 10, -1], "operation": "cut", "targets": ["Block"]}));
    run(&mut s, "solid.box", json!({"length": 16, "width": 10, "height": 4, "corner": [20, 10, 6], "operation": "cut", "targets": ["Block"]}));
    s
}

/// A machine with its limits set wide (a known machine that objects to nothing these tests do).
static TEST_MILL: std::sync::LazyLock<Value> =
    std::sync::LazyLock::new(|| json!({"name": "Test mill", "work_area": [600, 400, 200], "spindle_rpm_max": 24000}));

fn add_flat(s: &mut Session, d: f64) -> u64 {
    let t = run(s, "cam.tool.add", json!({"name": format!("{d} mm flat"), "kind": "flat", "diameter": d, "flute_length": 20, "overall_length": 50}));
    t["id"].as_u64().unwrap()
}

fn status(v: &Value) -> &str {
    v["notice"]["status"].as_str().unwrap_or("?")
}

#[test]
fn tools_setups_and_operations_are_stored_in_the_design() {
    let mut s = block();
    let tool = add_flat(&mut s, 6.0);
    let t = run(&mut s, "cam.tool.list", json!({}));
    assert_eq!(t["tools"].as_array().unwrap().len(), 1);
    assert_eq!(t["tools"][0]["kind"], "flat_end");
    // A bull nose needs its corner radius; a bad diameter is refused.
    let e = fails(&mut s, "cam.tool.add", json!({"name": "bull", "kind": "bull", "diameter": 8}));
    assert!(e.contains("corner_radius"), "{e}");
    let e = fails(&mut s, "cam.tool.add", json!({"name": "x", "kind": "flat", "diameter": -2}));
    assert!(e.contains("diameter"), "{e}");
    let setup = run(
        &mut s,
        "cam.setup.create",
        json!({"name": "Top", "stock": {"mode": "relative_box", "x_neg": 2, "x_pos": 2, "y_neg": 2, "y_pos": 2, "z_pos": 1}}),
    );
    let setup_id = setup["id"].as_u64().unwrap();
    assert_eq!(setup["stock_resolved"]["shape"], "box");
    assert!((setup["stock_resolved"]["max"][2].as_f64().unwrap() - 11.0).abs() < 1e-9, "{setup}");
    assert!((setup["stock_resolved"]["min"][0].as_f64().unwrap() + 2.0).abs() < 1e-9, "{setup}");
    let op = run(&mut s, "cam.operation.add", json!({"setup": setup_id, "type": "face", "tool": tool, "stepover": 4, "stepdwon": 1}));
    // The typo is reported, not silently dropped.
    assert_eq!(op["notice"]["issues"][0]["code"], "unknown_parameter", "{op}");
    assert_eq!(op["notice"]["issues"][0]["suggestion"]["parameter"], "stepdown");
    assert_eq!(op["stepover"], 4.0);
    let op_id = op["id"].as_u64().unwrap();
    // Edit: the type can change and the kind's parameters follow.
    let op2 = run(&mut s, "cam.operation.set", json!({"operation": op_id, "type": "pocket3d", "stepdown": 3}));
    assert_eq!(op2["type"], "pocket3d");
    assert_eq!(op2["stepdown"], 3.0);
    assert!(op2.get("angle_deg").is_none(), "{op2}");
    // Unknown type: a suggestion.
    let e = fails(&mut s, "cam.operation.add", json!({"setup": setup_id, "type": "paralel", "tool": tool}));
    assert!(e.contains("parallel"), "{e}");
    // A used tool cannot be removed.
    let e = fails(&mut s, "cam.tool.remove", json!({"tool": tool}));
    assert!(e.contains("used"), "{e}");
    // Round trip through the design's JSON.
    let text = serde_json::to_string(&*s.doc).unwrap();
    let doc: solidcraft_doc::Document = serde_json::from_str(&text).unwrap();
    assert_eq!(doc.manufacture.tools.tools.len(), 1);
    assert_eq!(doc.manufacture.setups[0].operations[0].kind.type_name(), "pocket3d");
    // Undo removes the operation again.
    run(&mut s, "edit.undo", json!({}));
    run(&mut s, "edit.undo", json!({}));
    assert!(s.doc.manufacture.setups[0].operations.is_empty());
    let kinds = run(&mut s, "cam.operation.kinds", json!({}));
    assert_eq!(kinds["kinds"].as_array().unwrap().len(), solidcraft_cam::ops::OpKind::NAMES.len());
    assert!(kinds["kinds"].as_array().unwrap().iter().any(|k| k["type"] == "swarf" && k["axes"] == 5));
}

#[test]
fn gentle_tips_follow_the_setups_fibre_direction() {
    // A 20 degree tooth, 50 mm long, pointing along x: with the fibre 15 degrees off it the
    // contour's tip passes end where it is 6.3 mm thick, with the fibre across it (or not known)
    // at 10 mm. With the fibre along it there are none.
    let mut s = block();
    let flat = add_flat(&mut s, 8.0);
    let setup = run(
        &mut s,
        "cam.setup.create",
        json!({"machine": TEST_MILL.clone(), "fibre_deg": 15, "stock": {"mode": "fixed_box", "min": [-40, -40, 0], "max": [80, 40, 10]}}),
    );
    assert_eq!(setup["fibre_deg"], 15.0);
    let setup = setup["id"].as_u64().unwrap();
    let tooth = json!([[60, 0], [10, 8.8163], [10, 20], [-20, 20], [-20, -20], [10, -20], [10, -8.8163]]);
    let op = run(
        &mut s,
        "cam.operation.add",
        json!({"setup": setup, "type": "contour2d", "tool": flat, "side": "outside", "stepdown": 3, "geometry": {"source": "loops", "loops": [tooth]},
            "heights": {"top": 10, "bottom": 7}, "gentle_tips": {"feed": 123, "thickness_along": 5, "thickness_across": 10}}),
    )["id"]
        .as_u64()
        .unwrap();
    let reach = |s: &mut Session| -> f64 {
        run(s, "cam.generate", json!({"setup": setup}));
        let tp = run(s, "cam.toolpath", json!({"operation": op, "limit": 100000}));
        tp["moves"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|m| m[0] == "cut" && m.as_array().unwrap().iter().any(|x| x.as_f64() == Some(123.0)))
            .map(|m| 60.0 - m[1].as_f64().unwrap())
            .fold(0.0, f64::max)
    };
    let along = reach(&mut s);
    run(&mut s, "cam.setup.set", json!({"setup": setup, "fibre_deg": 0}));
    assert_eq!(reach(&mut s), 0.0);
    run(&mut s, "cam.setup.set", json!({"setup": setup, "fibre_deg": 90}));
    let across = reach(&mut s);
    run(&mut s, "cam.setup.set", json!({"setup": setup, "fibre_deg": null}));
    assert!((across - along - 10.5).abs() < 0.3, "{along} {across}");
    assert!((reach(&mut s) - across).abs() < 1e-9);
    // Off again: no pass at the tips' feed is left. Values out of range are refused.
    run(&mut s, "cam.operation.set", json!({"operation": op, "gentle_tips": false}));
    assert_eq!(reach(&mut s), 0.0);
    for bad in [
        json!({"stepdown": 0}),
        json!({"exit_offset": 11}),
        json!({"wall_step": 1}),
        json!({"left_first": 3}),
        json!("yes"),
        json!({"max_angle_deg": "x"}),
    ] {
        assert!(!fails(&mut s, "cam.operation.set", json!({"operation": op, "gentle_tips": bad})).is_empty());
    }
    assert!(!fails(&mut s, "cam.setup.set", json!({"setup": setup, "fibre_deg": "east"})).is_empty());
}

#[test]
fn block_is_faced_roughed_profiled_and_drilled() {
    let mut s = block();
    let flat = add_flat(&mut s, 6.0);
    let drill = run(
        &mut s,
        "cam.tool.add",
        json!({"name": "6 mm drill", "kind": "drill", "diameter": 6, "flute_length": 30, "overall_length": 60, "feeds": {"plunge": 150}}),
    )["id"]
        .as_u64()
        .unwrap();
    let setup = run(
        &mut s,
        "cam.setup.create",
        json!({"name": "Top", "machine": TEST_MILL.clone(), "stock": {"mode": "relative_box", "x_neg": 1, "x_pos": 1, "y_neg": 1, "y_pos": 1, "z_pos": 1}}),
    )["id"]
        .as_u64()
        .unwrap();
    let face = run(&mut s, "cam.operation.add", json!({"setup": setup, "type": "face", "tool": flat, "name": "Face", "stepover": 4, "stepdown": 1, "direction": "both", "heights": {"bottom": {"from": "model_top", "offset": 0}}}))["id"].as_u64().unwrap();
    let rough = run(&mut s, "cam.operation.add", json!({"setup": setup, "type": "pocket3d", "tool": flat, "name": "Rough", "stepover": 3, "stepdown": 2, "stock_to_leave_radial": 0.2, "stock_to_leave_axial": 0.1}))["id"].as_u64().unwrap();
    // The pocket floor, picked by a point on it: a 2D pocket down to that face.
    let pocket = run(&mut s, "cam.operation.add", json!({"setup": setup, "type": "pocket2d", "tool": flat, "name": "Pocket", "stepover": 2, "stepdown": 2, "geometry": {"source": "faces", "points": [[28, 15, 6]]}}))["id"].as_u64().unwrap();
    let contour = run(&mut s, "cam.operation.add", json!({"setup": setup, "type": "contour2d", "tool": flat, "name": "Outside", "side": "outside", "stepdown": 5, "geometry": {"source": "silhouette"}}))["id"].as_u64().unwrap();
    let hole = run(&mut s, "cam.operation.add", json!({"setup": setup, "type": "drill", "tool": drill, "name": "Drill", "cycle": "peck", "peck": 2, "break_through": 1, "geometry": {"source": "holes", "points": [[13, 10, 5]]}}))["id"].as_u64().unwrap();
    let g = run(&mut s, "cam.generate", json!({"setup": setup}));
    let ops = g["setups"][0]["operations"].as_array().unwrap().clone();
    assert_eq!(ops.len(), 5, "{g}");
    for o in &ops {
        assert_ne!(o["status"], "error", "{o}");
        assert!(o["stats"]["moves"].as_u64().unwrap() > 0, "{o}");
    }
    assert_eq!(g["status"], "ok", "{g}");
    // Face: cuts at z = 10 (the model top) over the whole stock.
    let tp = run(&mut s, "cam.toolpath", json!({"operation": face, "limit": 100000}));
    assert!((tp["bounds"]["min"][2].as_f64().unwrap() - 10.0).abs() < 1e-6, "{}", tp["bounds"]);
    assert!(tp["bounds"]["max"][0].as_f64().unwrap() >= 41.0);
    // Rough: stays 0.1 above the model's floors (pocket floor at 6 → 6.1) and never below 0.
    let tp = run(&mut s, "cam.toolpath", json!({"operation": rough, "limit": 200000}));
    let min_z = tp["bounds"]["min"][2].as_f64().unwrap();
    assert!(min_z >= 0.0 - 1e-6, "{min_z}");
    let cuts_in_pocket: Vec<f64> = tp["moves"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|m| {
            m[0] == "cut"
                && m[1].as_f64().unwrap() > 24.0
                && m[1].as_f64().unwrap() < 32.0
                && m[2].as_f64().unwrap() > 14.0
                && m[2].as_f64().unwrap() < 16.0
        })
        .map(|m| m[3].as_f64().unwrap())
        .collect();
    assert!(!cuts_in_pocket.is_empty());
    assert!(cuts_in_pocket.iter().all(|z| *z >= 6.1 - 1e-6), "{cuts_in_pocket:?}");
    // Pocket: the bottom is the picked face.
    let n = run(&mut s, "cam.notices", json!({"setup": setup}));
    let pocket_notice = n["notices"].as_array().unwrap().iter().find(|x| x["operation"] == pocket).unwrap().clone();
    assert!((pocket_notice["values"]["bottom_from_face_mm"].as_f64().unwrap() - 6.0).abs() < 1e-6, "{pocket_notice}");
    assert_eq!(pocket_notice["status"], "ok", "{pocket_notice}");
    let tp = run(&mut s, "cam.toolpath", json!({"operation": pocket, "limit": 100000}));
    assert!((tp["bounds"]["min"][2].as_f64().unwrap() - 6.0).abs() < 1e-6, "{}", tp["bounds"]);
    // The tool centre stays 3 mm inside the 16 x 10 pocket.
    assert!(tp["bounds"]["min"][0].as_f64().unwrap() >= 23.0 - 1e-6 && tp["bounds"]["max"][0].as_f64().unwrap() <= 33.0 + 1e-6, "{}", tp["bounds"]);
    // Contour: 3 mm outside the 40 x 30 outline.
    let tp = run(&mut s, "cam.toolpath", json!({"operation": contour, "limit": 100000}));
    let cuts: Vec<&Value> = tp["moves"].as_array().unwrap().iter().filter(|m| m[0] == "cut").collect();
    let min_x = cuts.iter().map(|m| m[1].as_f64().unwrap()).fold(f64::INFINITY, f64::min);
    let max_x = cuts.iter().map(|m| m[1].as_f64().unwrap()).fold(f64::NEG_INFINITY, f64::max);
    assert!((min_x + 3.0).abs() < 0.2 && (max_x - 43.0).abs() < 0.2, "{min_x} {max_x}");
    // Drill: the hole was found as a 6 mm cylinder at (10, 10); the cycle bottoms below the part.
    let tp = run(&mut s, "cam.toolpath", json!({"operation": hole}));
    assert_eq!(tp["cycles"], 1, "{tp}");
    let plunges: Vec<&Value> = tp["moves"].as_array().unwrap().iter().filter(|m| m[0] == "plunge").collect();
    assert!(plunges.iter().all(|m| (m[1].as_f64().unwrap() - 10.0).abs() < 1e-6 && (m[2].as_f64().unwrap() - 10.0).abs() < 1e-6), "{plunges:?}");
    assert!(tp["bounds"]["min"][2].as_f64().unwrap() < -1.0);
    // Simulation: no gouges, no rapids through stock, most of the stock around the part gone.
    let sim = run(&mut s, "cam.simulate", json!({"setup": setup}));
    assert_eq!(sim["total"]["gouge_cells"], 0, "{}", sim["notice"]);
    assert_eq!(sim["total"]["gouge_moves"], 0, "{}", sim["notice"]);
    assert_eq!(sim["total"]["rapid_collisions"], 0, "{}", sim["notice"]);
    assert!(sim["total"]["removed_volume_mm3"].as_f64().unwrap() > 1500.0, "{}", sim["notice"]);
    assert_eq!(sim["notice"]["status"], "ok", "{}", sim["notice"]);
    // Post: one program, two tools, canned peck cycle, ends with M30.
    let post = run(&mut s, "cam.post", json!({"setup": setup, "allow_unknown_machine": true, "allow_unverified": true}));
    let g = post["gcode"].as_str().unwrap();
    assert!(g.contains("T1 M6") && g.contains("T2 M6"), "{}", &g[..600]);
    assert!(g.contains("G83"), "{}", &g[g.len() - 800..]);
    assert!(g.trim_end().ends_with("M30\n%"), "{}", &g[g.len() - 100..]);
    // The pocket's sharp corners keep the end mill's radius: said, and nothing else is.
    let codes: Vec<&Value> = post["notice"]["issues"].as_array().unwrap().iter().map(|i| &i["code"]).collect();
    assert_eq!((codes, &post["verified"]), (vec![&json!("unverified")], &json!("fail")), "{}", post["notice"]);
    // Changing the design marks the toolpaths stale.
    run(&mut s, "solid.box", json!({"length": 5, "width": 5, "height": 5, "corner": [0, 0, 10], "operation": "join", "targets": ["Block"]}));
    let n = run(&mut s, "cam.notices", json!({}));
    assert!(n["notices"].as_array().unwrap().iter().all(|x| x["stale"] == true), "{n}");
    let i = run(&mut s, "cam.inspect", json!({}));
    assert_eq!(i["attention"].as_array().unwrap().len(), 5, "{}", i["attention"]);
}

#[test]
fn rotary_part_posts_with_a_words() {
    let mut s = Session::default();
    // A shaft along X with a flat milled on it.
    run(&mut s, "solid.cylinder", json!({"diameter": 20, "height": 60, "base": [-30, 0, 0], "axis": "X", "body_name": "Shaft"}));
    run(&mut s, "solid.box", json!({"length": 20, "width": 30, "height": 5, "corner": [-10, -15, 7], "operation": "cut", "targets": ["Shaft"]}));
    let ball = run(&mut s, "cam.tool.add", json!({"name": "4 mm ball", "kind": "ball", "diameter": 4}))["id"].as_u64().unwrap();
    let setup = run(
        &mut s,
        "cam.setup.create",
        json!({"name": "Rotary", "machine": "four_axis_a", "stock": {"mode": "relative_cylinder", "axis": "x", "radial": 1, "start": 0, "end": 0}}),
    )["id"]
        .as_u64()
        .unwrap();
    let op = run(
        &mut s,
        "cam.operation.add",
        json!({"setup": setup, "type": "rotary", "tool": ball, "along_axis": true, "stepover": 15, "tolerance": 0.05}),
    );
    assert_eq!(status(&op), "ok", "{op}");
    let g = run(&mut s, "cam.generate", json!({"setup": setup}));
    assert_ne!(g["setups"][0]["operations"][0]["status"], "error", "{g}");
    let tp = run(&mut s, "cam.toolpath", json!({"operation": op["id"], "limit": 50000}));
    // Every cut has a radial tool axis and sits near the 10 mm surface + 2 mm ball... at the tip
    // radius 10 (the ball touches the cylinder), 7 on the flat.
    let cuts: Vec<&Value> = tp["moves"].as_array().unwrap().iter().filter(|m| m[0] == "cut").collect();
    assert!(cuts.len() > 20, "{}", cuts.len());
    for m in &cuts {
        let r = (m[2].as_f64().unwrap().powi(2) + m[3].as_f64().unwrap().powi(2)).sqrt();
        assert!((6.9..=10.2).contains(&r), "{m}");
        assert!(m.get(5).is_some(), "tilted move without axis: {m}");
    }
    assert!(tp["stats"]["max_tilt_deg"].as_f64().unwrap() > 90.0);
    let post = run(&mut s, "cam.post", json!({"setup": setup, "allow_unknown_machine": true, "allow_unverified": true}));
    assert_eq!(post["post"], "fiveaxis");
    let g = post["gcode"].as_str().unwrap();
    assert!(g.lines().any(|l| l.contains(" A") || l.starts_with('A')), "{}", &g[..800]);
    // Every posted point lies on the machine's XZ plane (Y = 0 after the table turns).
    for l in g.lines().filter(|l| l.starts_with("G1") || l.starts_with("G0")) {
        if let Some(y) = l.split_whitespace().find(|w| w.starts_with('Y')) {
            let v: f64 = y[1..].parse().unwrap();
            assert!(v.abs() < 1e-3, "{l}");
        }
    }
    // The 3-axis post refuses it with a clear message.
    let e = fails(&mut s, "cam.post", json!({"setup": setup, "post": "generic", "allow_unknown_machine": true}));
    assert!(e.contains("multi-axis post"), "{e}");
}

#[test]
fn a_rotary_along_y_takes_its_axis_from_the_machine_through_the_setup_origin() {
    let mut s = Session::default();
    // A shaft along Y with a flat on it, for a machine whose A axis lies along Y.
    run(&mut s, "solid.cylinder", json!({"diameter": 20, "height": 60, "base": [0, -30, 0], "axis": "Y", "body_name": "Shaft"}));
    run(&mut s, "solid.box", json!({"length": 30, "width": 20, "height": 5, "corner": [-15, -10, 7], "operation": "cut", "targets": ["Shaft"]}));
    let ball = run(&mut s, "cam.tool.add", json!({"name": "4 mm ball", "kind": "ball", "diameter": 4}))["id"].as_u64().unwrap();
    let machine = json!({
        "name": "Router with A along Y", "work_area": [600, 600, 200], "spindle_rpm_max": 24000,
        "kinematics": {"kind": "four_axis", "rotary": {"name": "A", "direction": [0, 1, 0], "min_deg": -99999, "max_deg": 99999, "on_table": true}},
    });
    let setup = run(
        &mut s,
        "cam.setup.create",
        json!({"name": "Rotary", "machine": machine, "stock": {"mode": "relative_cylinder", "axis": "y", "radial": 1, "start": 0, "end": 0}}),
    )["id"]
        .as_u64()
        .unwrap();
    // No orientation: the operation turns about the machine's axis, not the WCS's x.
    let op = run(
        &mut s,
        "cam.operation.add",
        json!({"setup": setup, "type": "rotary", "tool": ball, "along_axis": true, "stepover": 15, "tolerance": 0.05}),
    );
    let g = run(&mut s, "cam.generate", json!({"setup": setup}));
    assert_eq!(g["setups"][0]["operations"][0]["status"], "ok", "{g}");
    let tp = run(&mut s, "cam.toolpath", json!({"operation": op["id"], "limit": 50000}));
    let cuts: Vec<&Value> = tp["moves"].as_array().unwrap().iter().filter(|m| m[0] == "cut").collect();
    assert!(cuts.len() > 20, "{}", cuts.len());
    for m in &cuts {
        // Radial about Y: distance from the Y axis is the surface plus the ball, 7 on the flat.
        let r = (m[1].as_f64().unwrap().powi(2) + m[3].as_f64().unwrap().powi(2)).sqrt();
        assert!((6.9..=10.2).contains(&r), "{m}");
        assert!(m[2].as_f64().unwrap().abs() <= 30.0 + 1e-6, "{m}");
    }
    let post = run(&mut s, "cam.post", json!({"setup": setup, "allow_unverified": true}));
    let code = post["gcode"].as_str().unwrap();
    assert!(code.lines().any(|l| l.split_whitespace().any(|w| w.starts_with('A'))), "{}", &code[..code.len().min(800)]);
    // After the table turns, every posted point lies on the machine's YZ plane.
    for l in code.lines().filter(|l| l.starts_with("G1") || l.starts_with("G0") || l.starts_with('X')) {
        if let Some(x) = l.split_whitespace().find(|w| w.starts_with('X')) {
            assert!(x[1..].parse::<f64>().unwrap().abs() < 1e-3, "{l}");
        }
    }
    // An orientation the operation names still wins.
    let id = op["id"].as_u64().unwrap();
    run(&mut s, "cam.operation.set", json!({"operation": id, "orientation": {"origin": [0, 0, 0], "z": [0, 0, 1], "x": [1, 0, 0]}}));
    run(&mut s, "cam.generate", json!({"setup": setup}));
    let e = fails(&mut s, "cam.post", json!({"setup": setup}));
    assert!(e.contains("A axis can reach"), "{e}");
}

#[test]
fn the_starmacnc_6060_rotary_turns_a_shaft_along_y() {
    let mut s = Session::default();
    // A shaft along Y with a flat on it, on the built-in 6060 with its rotary option.
    run(&mut s, "solid.cylinder", json!({"diameter": 20, "height": 60, "base": [0, -30, 0], "axis": "Y", "body_name": "Shaft"}));
    run(&mut s, "solid.box", json!({"length": 30, "width": 20, "height": 5, "corner": [-15, -10, 7], "operation": "cut", "targets": ["Shaft"]}));
    let ball = run(&mut s, "cam.tool.add", json!({"name": "4 mm ball", "kind": "ball", "diameter": 4}))["id"].as_u64().unwrap();
    let setup = run(
        &mut s,
        "cam.setup.create",
        json!({"name": "Rotary", "machine": "starmacnc6060_rotary", "stock": {"mode": "relative_cylinder", "axis": "y", "radial": 1, "start": 0, "end": 0}}),
    );
    assert_eq!(setup["machine"]["axes"], 4, "{setup}");
    let setup = setup["id"].as_u64().unwrap();
    // No orientation set: the operation turns about the machine's A axis, along Y.
    let op = run(
        &mut s,
        "cam.operation.add",
        json!({"setup": setup, "type": "rotary", "tool": ball, "along_axis": true, "stepover": 15, "tolerance": 0.05}),
    );
    let g = run(&mut s, "cam.generate", json!({"setup": setup}));
    assert_eq!(g["setups"][0]["operations"][0]["status"], "ok", "{g} {op}");
    // The machine names the mach3 post, which comes in its own pull request; the 4-axis
    // generic post checks the motion here.
    let post = run(&mut s, "cam.post", json!({"setup": setup, "post": "fiveaxis", "allow_unverified": true}));
    let code = post["gcode"].as_str().unwrap();
    assert!(code.lines().any(|l| l.split_whitespace().any(|w| w.starts_with('A'))), "{}", &code[..code.len().min(800)]);
    // X stays at 0 on every cut: the part turns under the tool instead.
    for l in code.lines().filter(|l| l.starts_with("G1") || l.starts_with("G0") || l.starts_with('X')) {
        if let Some(x) = l.split_whitespace().find(|w| w.starts_with('X')) {
            assert!(x[1..].parse::<f64>().unwrap().abs() < 1e-3, "{l}");
        }
    }
}

#[test]
fn swarf_and_indexed_orientation() {
    let mut s = block();
    let flat = add_flat(&mut s, 6.0);
    let setup = run(
        &mut s,
        "cam.setup.create",
        json!({"name": "5x", "machine": {"preset": "trunnion_ac", "work_area": [500, 400, 300], "spindle_rpm_max": 20000}}),
    )["id"]
        .as_u64()
        .unwrap();
    // Swarf along the block's front wall, which is vertical: the tool axis is z.
    let op = run(
        &mut s,
        "cam.operation.add",
        json!({"setup": setup, "type": "swarf", "tool": flat, "left": false, "geometry": {"source": "chains", "bottom": [[0, 0, 0], [40, 0, 0]], "top": [[0, 0, 10], [40, 0, 10]]}}),
    );
    assert_eq!(status(&op), "ok", "{op}");
    // An indexed contour from the side: tool along -y, looking at the front face.
    let side = run(
        &mut s,
        "cam.operation.add",
        json!({"setup": setup, "type": "contour2d", "tool": flat, "side": "outside", "orientation": {"origin": [0, 0, 0], "z": [0, -1, 0], "x": [1, 0, 0]}, "geometry": {"source": "silhouette"}, "heights": {"bottom": {"from": "model_top", "offset": -2}}}),
    );
    let g = run(&mut s, "cam.generate", json!({"setup": setup}));
    for o in g["setups"][0]["operations"].as_array().unwrap() {
        assert_ne!(o["status"], "error", "{o}");
    }
    let tp = run(&mut s, "cam.toolpath", json!({"operation": op["id"]}));
    let cuts: Vec<&Value> = tp["moves"].as_array().unwrap().iter().filter(|m| m[0] == "cut").collect();
    assert!(!cuts.is_empty());
    // Right of +x travel on a vertical wall: the tool centre sits at y = -3.
    for m in &cuts {
        assert!((m[2].as_f64().unwrap() + 3.0).abs() < 1e-6, "{m}");
    }
    let tp = run(&mut s, "cam.toolpath", json!({"operation": side["id"]}));
    // Indexed: every move's axis is -y in the WCS.
    for m in tp["moves"].as_array().unwrap() {
        let a = &m[5];
        assert!((a[1].as_f64().unwrap() + 1.0).abs() < 1e-9, "{m}");
    }
    let post = run(&mut s, "cam.post", json!({"setup": setup, "allow_unknown_machine": true, "allow_unverified": true}));
    // The part is unfinished; nothing else is wrong.
    assert!(post["notice"]["issues"].as_array().unwrap().iter().all(|i| i["code"] == "unverified"), "{}", post["notice"]);
    assert!(post["gcode"].as_str().unwrap().contains("A"));
}

#[test]
fn hostile_cam_params_never_panic() {
    let mut s = block();
    let flat = add_flat(&mut s, 6.0);
    let setup = run(&mut s, "cam.setup.create", json!({}))["id"].as_u64().unwrap();
    let junk = [
        json!(null),
        json!(-1),
        json!(1e300),
        json!(f64::MAX),
        json!("x"),
        json!([]),
        json!({}),
        json!([1, 2]),
        json!([[0, 0], [1, 1]]),
        json!({"from": "nowhere"}),
    ];
    let cmds = [
        "cam.tool.add",
        "cam.tool.set",
        "cam.setup.create",
        "cam.setup.set",
        "cam.machine.set",
        "cam.operation.add",
        "cam.operation.set",
        "cam.toolpath",
    ];
    let keys = [
        "tool",
        "setup",
        "operation",
        "type",
        "diameter",
        "kind",
        "stepover",
        "stepdown",
        "geometry",
        "heights",
        "linking",
        "machine",
        "stock",
        "wcs",
        "orientation",
        "tolerance",
        "post",
        "path",
        "limit",
        "offset",
        "corner_radius",
        "points",
        "loops",
        "feeds",
        "boundary",
    ];
    for cmd in cmds {
        for k in keys {
            for j in &junk {
                let mut p = json!({"setup": setup, "tool": flat, "type": "pocket2d", "name": "t", "kind": "flat", "diameter": 6});
                p[k] = j.clone();
                let r = s.execute(cmd, &p);
                if let Err(crate::EngineError::Internal(m, _)) = &r {
                    panic!("{cmd} {k}={j}: {m}");
                }
            }
        }
    }
    for cmd in ["cam.generate", "cam.simulate", "cam.post"] {
        for p in [
            json!({}),
            json!({"setup": -1}),
            json!({"setup": "x", "operation": 1e300}),
            json!({"setup": setup, "post": "nope", "path": "", "tolerance": -1}),
        ] {
            if let Err(crate::EngineError::Internal(m, _)) = s.execute(cmd, &p) {
                panic!("{cmd} {p}: {m}");
            }
        }
    }
    // Operations with absurd parameters generate without panicking.
    for params in [
        json!({"stepover": 1e-9, "stepdown": 1e-9}),
        json!({"stepover": 1e9}),
        json!({"tolerance": 10}),
        json!({"heights": {"bottom": -1000}}),
        json!({"type": "parallel", "angle_deg": 1e9}),
        json!({"type": "rotary", "stepover": 0.001}),
        json!({"boundary": {"offset": 1e300}}),
        json!({"boundary": {"offset": -1e9, "containment": "inside"}}),
        json!({"type": "parallel", "boundary": {"source": "rest", "fixture_clearance": 1e300}}),
        json!({"boundary": "selection"}),
        json!({"boundary": {"source": "bounding_box", "clip_to_stock": false, "offset": 5000}}),
    ] {
        let mut p = json!({"setup": setup, "tool": flat, "type": "pocket3d"});
        for (k, v) in params.as_object().unwrap() {
            p[k] = v.clone();
        }
        if let Ok(op) = s.execute("cam.operation.add", &p) {
            let r = s.execute("cam.generate", &json!({"operation": op["id"]}));
            if let Err(crate::EngineError::Internal(m, _)) = &r {
                panic!("{p}: {m}");
            }
            let _ = s.execute("cam.operation.remove", &json!({"operation": op["id"]}));
        }
    }
}

#[test]
fn carvera_program_uses_the_kit_the_checks_and_the_makera_post() {
    let mut s = block();
    let kit = run(&mut s, "cam.tool.kit", json!({"material": "aluminium", "machine": "carvera"}));
    let tools = kit["tools"].as_array().unwrap();
    // Eleven cutters and the Carvera's built-in laser.
    assert_eq!(tools.len(), 12, "{kit}");
    assert_eq!(kit["notice"]["status"], "ok");
    let flat = tools[0]["id"].as_u64().unwrap();
    let drill = tools[8]["id"].as_u64().unwrap();
    let setup = run(&mut s, "cam.setup.create", json!({"name": "Carvera", "machine": "carvera"}))["id"].as_u64().unwrap();
    let st = run(&mut s, "cam.setup.list", json!({}));
    assert_eq!(st["setups"][0]["machine"]["name"], "Makera Carvera", "{st}");
    run(
        &mut s,
        "cam.operation.add",
        json!({"setup": setup, "type": "face", "tool": flat, "name": "Face", "stepover": 2, "stepdown": 0.5, "heights": {"bottom": {"from": "model_top", "offset": 0}}}),
    );
    run(
        &mut s,
        "cam.operation.add",
        json!({"setup": setup, "type": "pocket2d", "tool": flat, "name": "Pocket", "stepover": 1.2, "stepdown": 0.8, "geometry": {"source": "faces", "points": [[28, 15, 6]]}}),
    );
    run(
        &mut s,
        "cam.operation.add",
        json!({"setup": setup, "type": "drill", "tool": drill, "name": "Drill", "cycle": "peck", "peck": 1, "geometry": {"source": "holes", "points": [[13, 10, 5]]}}),
    );
    let g = run(&mut s, "cam.generate", json!({"setup": setup}));
    // The block's hole is 6 mm and the kit's drill 3.175 mm: that warning is the only one (the
    // job has no material, so the roughing load is not estimated: information only).
    assert_eq!(g["status"], "warning", "{g}");
    for o in g["setups"][0]["operations"].as_array().unwrap() {
        for i in o["notice"]["issues"].as_array().map(|a| a.as_slice()).unwrap_or(&[]) {
            assert!(i["code"] == "tool_diameter_mismatch" || i["code"] == "material_unknown", "{o}");
        }
    }
    let post = run(&mut s, "cam.post", json!({"allow_unknown_machine": true, "allow_unverified": true}));
    assert_eq!(post["post"], "makera", "{post}");
    let code = post["gcode"].as_str().unwrap();
    assert!(code.contains("M6 T1") && code.contains("M6 T9") && !code.contains("G43") && !code.contains("G83"), "{}", &code[..400]);
    assert!(code.trim_end().ends_with("M2"));
    // T9 is beyond the six slots: the control asks for it by hand.
    assert!(post["notice"]["issues"].as_array().unwrap().iter().any(|i| i["code"] == "manual_tool_change"), "{}", post["notice"]);
    // The machine list carries the Makera presets with their numbers.
    let ml = run(&mut s, "cam.machine.list", json!({}));
    let z1 = ml["machines"].as_array().unwrap().iter().find(|m| m["preset"] == "z1").unwrap();
    assert_eq!(z1["spindle_rpm_max"], 13000.0);
    assert_eq!(z1["work_area_mm"][0], 200.0);
    // A tool asked to spin faster than the Z1 can is flagged by generate on a Z1 setup.
    run(&mut s, "cam.tool.set", json!({"tool": flat, "feeds": {"spindle_rpm": 15000}}));
    run(&mut s, "cam.machine.set", json!({"setup": setup, "machine": "z1"}));
    let g = run(&mut s, "cam.generate", json!({"setup": setup}));
    let face = &g["setups"][0]["operations"][0];
    assert!(face["notice"]["issues"].as_array().unwrap().iter().any(|i| i["code"] == "spindle_speed" && i["limit"] == 13000.0), "{face}");
}

#[test]
fn every_operation_kind_has_a_command_and_the_new_kinds_cut() {
    let mut s = block();
    let flat = add_flat(&mut s, 3.0);
    let v = run(&mut s, "cam.tool.add", json!({"name": "60° V", "kind": "chamfer", "tip_angle_deg": 60, "diameter": 6}))["id"].as_u64().unwrap();
    let setup = run(&mut s, "cam.setup.create", json!({"name": "Top"}))["id"].as_u64().unwrap();
    // A command per kind, with setup and tool defaulting to the only setup and the first tool.
    for kind in solidcraft_cam::ops::OpKind::NAMES {
        let spec = crate::find_command(&format!("cam.operation.{kind}")).unwrap_or_else(|| panic!("cam.operation.{kind}"));
        assert_eq!(spec.tab, "MANUFACTURE", "{kind}");
    }
    let kinds = run(&mut s, "cam.operation.kinds", json!({}));
    let names: Vec<&str> = kinds["kinds"].as_array().unwrap().iter().map(|k| k["type"].as_str().unwrap()).collect();
    for k in ["slot", "trace", "engrave", "circular", "thread", "adaptive3d", "morph"] {
        assert!(names.contains(&k), "{names:?}");
    }
    // A slot around a rectangle, 4 mm wide with a 3 mm tool, 2 mm deep.
    let rect = json!([[[5, 5], [35, 5], [35, 25], [5, 25]]]);
    let slot = run(
        &mut s,
        "cam.operation.slot",
        json!({"name": "Slot", "width": 4, "stepdown": 1, "geometry": {"source": "loops", "loops": rect}, "heights": {"bottom": {"from": "model_top", "offset": -2}}}),
    );
    assert_eq!(slot["tool"], flat, "{slot}");
    assert_eq!(slot["setup"], setup);
    let trace = run(
        &mut s,
        "cam.operation.trace",
        json!({"name": "Trace", "geometry": {"source": "loops", "loops": rect}, "heights": {"bottom": {"from": "model_top", "offset": -0.5}}}),
    );
    let engrave =
        run(&mut s, "cam.operation.engrave", json!({"name": "Engrave", "tool": v, "width": 1.0, "geometry": {"source": "loops", "loops": rect}}));
    let circular =
        run(&mut s, "cam.operation.circular", json!({"name": "Circular", "stepdown": 3, "geometry": {"source": "holes", "points": [[13, 10, 5]]}}));
    let thread = run(
        &mut s,
        "cam.operation.thread",
        json!({"name": "Thread", "pitch": 1.0, "passes": 2, "geometry": {"source": "holes", "points": [[13, 10, 5]]}, "heights": {"bottom": {"from": "model_top", "offset": -6}}}),
    );
    let tap = run(&mut s, "cam.operation.tap", json!({"name": "Tap", "pitch": 1.0, "geometry": {"source": "holes", "points": [[13, 10, 5]]}}));
    let adaptive = run(&mut s, "cam.operation.adaptive3d", json!({"name": "Adaptive 3D", "stepdown": 2, "optimal_load": 1.0}));
    let morph = run(
        &mut s,
        "cam.operation.morph",
        json!({"name": "Morph", "stepover": 2, "geometry": {"source": "rails", "first": [[2, 2, 10], [38, 2, 10]], "second": [[2, 28, 10], [38, 28, 10]]}}),
    );
    let g = run(&mut s, "cam.generate", json!({}));
    let ops = g["setups"][0]["operations"].as_array().unwrap();
    for o in ops {
        assert_ne!(o["status"], "error", "{o}");
        assert!(o["stats"]["moves"].as_u64().unwrap() > 0, "{o}");
    }
    let by_id = |id: &Value| ops.iter().find(|o| &o["id"] == id).unwrap().clone();
    // The slot has three offset passes per level (centre and the two walls) at three levels
    // (from the stock top, 1 mm above the part, 2 mm into it at 1 mm a level).
    let sl = by_id(&slot["id"]);
    assert_eq!(sl["notice"]["info"].as_str().unwrap().split(':').next(), Some("slot"), "{sl}");
    assert_eq!(sl["notice"]["values"]["levels"], 3, "{sl}");
    assert_eq!(sl["notice"]["values"]["passes"], 9, "{sl}");
    assert!((sl["stats"]["min_z"].as_f64().unwrap() - 8.0).abs() < 1e-6);
    let tr = by_id(&trace["id"]);
    assert!((tr["stats"]["min_z"].as_f64().unwrap() - 9.5).abs() < 1e-6, "{tr}");
    // Engraving a 1 mm wide groove with a 60° V: depth = 0.5 / tan 30° = 0.866.
    let en = by_id(&engrave["id"]);
    assert!((en["stats"]["min_z"].as_f64().unwrap() - (10.0 - 0.866)).abs() < 0.01, "{en}");
    // Circular milling of the 6 mm hole with a 3 mm tool: two levels, rings at the wall.
    let ci = by_id(&circular["id"]);
    assert_eq!(ci["notice"]["values"]["holes"], 1, "{ci}");
    assert!(ci["notice"]["values"]["rings"].as_u64().unwrap() >= 4, "{ci}");
    // The thread climbs 7 mm (from the stock top, 1 mm above the part) at 1 mm per turn, twice.
    let th = by_id(&thread["id"]);
    assert!((th["notice"]["values"]["turns"].as_f64().unwrap() - 7.0).abs() < 1e-6, "{th}");
    assert_eq!(th["notice"]["values"]["passes"], 2);
    let tp = run(&mut s, "cam.toolpath", json!({"operation": thread["id"], "limit": 100000}));
    let r = (tp["bounds"]["max"][0].as_f64().unwrap() - 13.0).abs();
    assert!((r - 1.5).abs() < 0.05, "thread radius {r}: {}", tp["bounds"]);
    let ta = by_id(&tap["id"]);
    assert_eq!(ta["notice"]["values"]["cycle"], "tap");
    assert!((ta["notice"]["values"]["tap_feed_mm_min"].as_f64().unwrap() - 10000.0).abs() < 1e-6, "{ta}");
    let ad = by_id(&adaptive["id"]);
    assert!(ad["notice"]["values"]["rings"].as_u64().unwrap() > 0, "{ad}");
    let mo = by_id(&morph["id"]);
    assert!(mo["notice"]["values"]["passes"].as_u64().unwrap() >= 13, "{mo}");
    // On the top face between the rails, down to the part's bottom where it crosses the hole.
    let tp = run(&mut s, "cam.toolpath", json!({"operation": morph["id"], "limit": 100000}));
    let zs: Vec<f64> = tp["moves"].as_array().unwrap().iter().filter(|m| m[0] == "cut").map(|m| m[3].as_f64().unwrap()).collect();
    assert!(zs.iter().all(|z| *z >= -1e-6 && *z <= 10.0 + 1e-6), "{zs:?}");
    assert!(zs.iter().filter(|z| (**z - 10.0).abs() < 1e-6).count() > zs.len() / 2, "mostly on the top face");
    // The makera post writes G84 as an expanded cycle and the generic one as a canned cycle.
    let p = run(&mut s, "cam.post", json!({"post": "generic", "allow_unknown_machine": true, "allow_unverified": true}));
    assert!(p["gcode"].as_str().unwrap().contains("G84"), "{}", &p["gcode"].as_str().unwrap()[..300]);
}

#[test]
fn laser_programs_post_in_makera_laser_mode() {
    let mut s = block();
    let kit = run(&mut s, "cam.tool.kit", json!({"material": "wood", "machine": "carvera"}));
    let tools = kit["tools"].as_array().unwrap();
    let laser = tools.iter().find(|t| t["kind"] == "laser").unwrap_or_else(|| panic!("{kit}"))["id"].as_u64().unwrap();
    let flat = tools[0]["id"].as_u64().unwrap();
    run(&mut s, "cam.setup.create", json!({"name": "Carvera", "machine": "carvera"}));
    let rect = json!([[[5, 5], [35, 5], [35, 25], [5, 25]]]);
    run(
        &mut s,
        "cam.operation.face",
        json!({"tool": flat, "stepover": 2, "stepdown": 0.5, "heights": {"bottom": {"from": "model_top", "offset": 0}}}),
    );
    let engrave = run(
        &mut s,
        "cam.operation.laser_engrave",
        json!({"tool": laser, "power": 0.4, "speed": 2500, "line_interval": 0.5, "geometry": {"source": "loops", "loops": rect}}),
    );
    let cut = run(
        &mut s,
        "cam.operation.laser_cut",
        json!({"tool": laser, "power": 1.0, "speed": 250, "passes": 2, "geometry": {"source": "loops", "loops": rect}}),
    );
    // A cutter cannot run a laser operation.
    let e = fails(&mut s, "cam.operation.laser_cut", json!({"tool": flat, "geometry": {"source": "loops", "loops": rect}}));
    let _ = e;
    let g = run(&mut s, "cam.generate", json!({}));
    let ops = g["setups"][0]["operations"].as_array().unwrap();
    let by = |id: &Value| ops.iter().find(|o| &o["id"] == id).unwrap().clone();
    let en = by(&engrave["id"]);
    assert_eq!(en["status"], "ok", "{en}");
    // 20 mm tall region at 0.5 mm: about 40 lines.
    let lines = en["notice"]["values"]["lines"].as_u64().unwrap();
    assert!((38..=42).contains(&lines), "{en}");
    let cu = by(&cut["id"]);
    assert_eq!(cu["notice"]["values"]["passes"], 2, "{cu}");
    // The stock simulation leaves laser work alone.
    let sim = run(&mut s, "cam.simulate", json!({}));
    assert_eq!(sim["notice"]["values"]["gouge_cells"], 0, "{}", sim["notice"]);
    let post = run(&mut s, "cam.post", json!({"allow_unknown_machine": true, "allow_unverified": true}));
    let code = post["gcode"].as_str().unwrap();
    let on = code.find("\nM321\n").unwrap_or_else(|| panic!("{code}"));
    let off = code.find("\nM322\n").unwrap_or_else(|| panic!("{code}"));
    assert!(on < off && code[..on].contains("M6 T1"), "milling first, then the laser");
    let laser_part = &code[on..off];
    assert!(laser_part.contains("\nG0 Z0\n"), "focus at the work's Z0");
    assert!(laser_part.contains("S0.4") && laser_part.contains("S1.0"), "power as a fraction");
    assert!(laser_part.contains("F2500.0") && laser_part.contains("F250.0"));
    for l in laser_part.lines().filter(|l| l.starts_with("G1") || l.starts_with("G0 X")) {
        assert!(!l.contains('Z'), "no Z in laser mode: {l}");
    }
    // A laser program on a machine without a laser module is an error.
    run(&mut s, "cam.machine.set", json!({"machine": "three_axis", "setup": g["setups"][0]["id"]}));
    let g = run(&mut s, "cam.generate", json!({}));
    let en = g["setups"][0]["operations"].as_array().unwrap().iter().find(|o| o["id"] == engrave["id"]).unwrap().clone();
    assert!(en["notice"]["issues"].as_array().unwrap().iter().any(|i| i["code"] == "no_laser"), "{en}");
}

#[test]
fn turning_on_the_rotary_axis_faces_grooves_and_threads() {
    let mut s = Session::default();
    run(&mut s, "solid.cylinder", json!({"diameter": 20, "height": 60, "base": [-30, 0, 0], "axis": "X", "body_name": "Shaft"}));
    let flat = add_flat(&mut s, 3.0);
    let v = run(&mut s, "cam.tool.add", json!({"name": "60° V", "kind": "chamfer", "tip_angle_deg": 60, "diameter": 6}))["id"].as_u64().unwrap();
    let setup = run(
        &mut s,
        "cam.setup.create",
        json!({"name": "Rotary", "machine": "carvera_4axis", "stock": {"mode": "fixed_cylinder", "axis": "x", "radius": 11, "start": -30, "end": 33}}),
    )["id"]
        .as_u64()
        .unwrap();
    let face = run(&mut s, "cam.operation.turn_face", json!({"tool": flat, "stepdown": 1}));
    let groove = run(&mut s, "cam.operation.turn_groove", json!({"tool": flat, "position": 0, "width": 4, "depth": 2, "stepdown": 1}));
    let thread = run(&mut s, "cam.operation.turn_thread", json!({"tool": v, "pitch": 1.5, "passes": 3, "start": -25, "length": 15}));
    let profile = run(&mut s, "cam.operation.turn_profile", json!({"tool": flat, "stepover": 30}));
    let kinds = run(&mut s, "cam.operation.kinds", json!({"type": "turn_thread"}));
    assert_eq!(kinds["kinds"][0]["axes"], 4);
    let g = run(&mut s, "cam.generate", json!({"setup": setup}));
    let ops = g["setups"][0]["operations"].as_array().unwrap();
    for o in ops {
        assert_ne!(o["status"], "error", "{o}");
    }
    let by = |id: &Value| ops.iter().find(|o| &o["id"] == id).unwrap().clone();
    // Facing back 3 mm of stock at 1 mm a level.
    let fa = by(&face["id"]);
    assert_eq!(fa["notice"]["values"]["levels"], 3, "{fa}");
    assert!((fa["notice"]["values"]["face_x_mm"].as_f64().unwrap() - 30.0).abs() < 1e-6, "{fa}");
    // The groove's floor is 2 mm below the 11 mm stock radius.
    let gr = by(&groove["id"]);
    assert!((gr["notice"]["values"]["radius_mm"].as_f64().unwrap() - 9.0).abs() < 1e-6, "{gr}");
    // Ten turns of 1.5 mm over 15 mm, three passes, each cut point at the pass radius.
    let th = by(&thread["id"]);
    assert!((th["notice"]["values"]["turns"].as_f64().unwrap() - 10.0).abs() < 1e-9, "{th}");
    assert_eq!(th["notice"]["values"]["passes"], 3);
    let depth = th["notice"]["values"]["thread_depth_mm"].as_f64().unwrap();
    assert!((depth - 0.6134 * 1.5).abs() < 1e-3, "{th}");
    let tp = run(&mut s, "cam.toolpath", json!({"operation": thread["id"], "limit": 200000}));
    let cuts: Vec<&Value> = tp["moves"].as_array().unwrap().iter().filter(|m| m[0] == "cut").collect();
    assert!(cuts.len() > 300, "{}", cuts.len());
    let rmin = cuts.iter().map(|m| (m[2].as_f64().unwrap().powi(2) + m[3].as_f64().unwrap().powi(2)).sqrt()).fold(f64::INFINITY, f64::min);
    assert!((rmin - (11.0 - depth)).abs() < 0.01, "deepest pass at {rmin}");
    let xs: Vec<f64> = cuts.iter().map(|m| m[1].as_f64().unwrap()).collect();
    assert!(xs.iter().all(|x| *x >= -25.0 - 1e-6 && *x <= -10.0 + 1e-6));
    assert_ne!(by(&profile["id"])["status"], "error");
    // The makera post writes the turns as A words with the tool vertical.
    let post = run(&mut s, "cam.post", json!({"setup": setup, "allow_unknown_machine": true, "allow_unverified": true}));
    assert_eq!(post["post"], "makera");
    let code = post["gcode"].as_str().unwrap();
    assert!(code.lines().filter(|l| l.contains(" A")).count() > 300, "{}", &code[..600]);
}

#[test]
fn a_roughing_cut_reports_its_spindle_load_for_the_jobs_material() {
    let mut s = block();
    let t = run(
        &mut s,
        "cam.tool.add",
        json!({"name": "6 mm 2-flute", "kind": "flat", "diameter": 6, "flutes": 2, "flute_length": 22, "overall_length": 60,
               "feeds": {"spindle_rpm": 15000, "cutting": 1500, "plunge": 300}}),
    )["id"]
        .as_u64()
        .unwrap();
    run(&mut s, "cam.setup.create", json!({"name": "Top", "machine": "carvera"}));
    let op = run(&mut s, "cam.operation.adaptive3d", json!({"tool": t, "stepdown": 4, "optimal_load": 0.9}))["id"].as_u64().unwrap();
    let notice = |s: &mut Session| {
        run(s, "cam.generate", json!({}));
        run(s, "cam.notices", json!({}))["notices"].as_array().unwrap().iter().find(|n| n["operation"] == op).unwrap().clone()
    };
    let codes = |n: &Value| n["issues"].as_array().unwrap().iter().map(|i| i["code"].as_str().unwrap().to_string()).collect::<Vec<_>>();
    // No material: the load is not guessed.
    let n = notice(&mut s);
    assert!(codes(&n).contains(&"material_unknown".to_string()) && n["values"]["spindle_load"].is_null(), "{n}");
    // 6061: about 170 W of the Carvera's 200 W, reported as little margin.
    run(&mut s, "cam.job.set", json!({"material": "aluminium"}));
    let n = notice(&mut s);
    let load = &n["values"]["spindle_load"];
    assert!((load["power_w"].as_f64().unwrap() - 170.0).abs() < 5.0, "{n}");
    assert!(codes(&n).contains(&"spindle_margin".to_string()), "{n}");
    // A wider cut is past the spindle: a warning, not a refusal.
    run(&mut s, "cam.operation.set", json!({"operation": op, "optimal_load": 1.3}));
    let n = notice(&mut s);
    assert!(codes(&n).contains(&"spindle_overload".to_string()) && n["status"] == "warning", "{n}");
    // The same cut in wood is light; changing the material regenerates the operation.
    run(&mut s, "cam.job.set", json!({"material": "wood"}));
    let n = notice(&mut s);
    assert!(!codes(&n).iter().any(|c| c.starts_with("spindle_")), "{n}");
    assert!(fails(&mut s, "cam.job.set", json!({"material": "unobtainium"})).contains("unknown material"));
}

#[test]
fn rest_roughing_cuts_only_what_the_larger_tool_left() {
    let mut s = block();
    let big = add_flat(&mut s, 6.0);
    let small = add_flat(&mut s, 3.0);
    // Stock 10 mm around the part, cleared in a ring around it: a frame of stock stays, as when
    // the frame holds the part.
    let stock = json!({"mode": "relative_box", "x_neg": 10, "x_pos": 10, "y_neg": 10, "y_pos": 10, "z_neg": 0, "z_pos": 1});
    run(&mut s, "cam.setup.create", json!({"name": "Top", "machine": *TEST_MILL, "stock": stock}));
    let leave =
        json!({"stock_to_leave_radial": 0.3, "stock_to_leave_axial": 0.2, "boundary": {"source": "part", "containment": "outside", "offset": 4}});
    let with = |p: Value| {
        let mut p = p;
        p.as_object_mut().unwrap().extend(leave.as_object().unwrap().clone());
        p
    };
    run(&mut s, "cam.operation.adaptive3d", with(json!({"tool": big, "stepdown": 3})));
    let rest = run(&mut s, "cam.operation.adaptive3d", with(json!({"tool": small, "stepdown": 3, "rest_machining": true})))["id"].as_u64().unwrap();
    let full = run(&mut s, "cam.operation.adaptive3d", with(json!({"tool": small, "stepdown": 3})))["id"].as_u64().unwrap();
    run(&mut s, "cam.generate", json!({}));
    use solidcraft_geom::prelude::*;
    // The passes alone: ramping down into the hole is longer than the passes in it.
    let length = |id: u64| -> f64 {
        let moves = &s.cam.operations[&id].toolpath.moves;
        moves.windows(2).filter(|w| w[1].kind == solidcraft_cam::toolpath::MoveKind::Cut).map(|w| w[0].to.dist(w[1].to)).sum()
    };
    let (rest_len, full_len) = (length(rest), length(full));
    // The 6 mm tool leaves the pocket's corners and the 6 mm hole; the frame of stock beyond the
    // ring and the 0.3 mm skin on every wall are not rest material for the 3 mm tool.
    assert!(rest_len > 0.0, "the corners and the hole are left for the small tool");
    // About 1 % of a full rough here; keeping or dropping whole loops of the free region
    // retraced the ring along the frame and every wall (over 5 %).
    assert!(rest_len < full_len * 0.03, "rest roughing retraced the part: {rest_len:.0} mm against {full_len:.0} mm for the whole part");
}

#[test]
fn a_silhouette_read_on_a_grid_is_in_the_operations_notice() {
    // Two bodies a hair apart, whose outline cannot be followed between them; and one alone.
    for (bodies, expected) in [(2, 1), (1, 0)] {
        let mut s = Session::default();
        for k in 0..bodies {
            run(
                &mut s,
                "solid.box",
                json!({"length": 20, "width": 30, "height": 10, "corner": [k as f64 * 20.03, 0, 0], "body_name": format!("Part {k}")}),
            );
        }
        let tool = add_flat(&mut s, 3.0);
        run(&mut s, "cam.setup.create", json!({"name": "Top", "machine": *TEST_MILL}));
        run(&mut s, "cam.operation.contour2d", json!({"tool": tool, "geometry": {"source": "silhouette"}, "stepdown": 2}));
        run(&mut s, "cam.generate", json!({}));
        let n = run(&mut s, "cam.notices", json!({}));
        let issues = n["notices"][0]["issues"].as_array().cloned().unwrap_or_default();
        assert_eq!(issues.iter().filter(|i| i["code"] == "outline_grid" && i["severity"] == "warning").count(), expected, "{bodies} bodies: {n}");
    }
}

#[test]
fn tabs_go_where_the_part_meets_the_contour() {
    // A web cut from above, 3 mm deep, leaving tabs 2 mm high at its bottom. Round a block every
    // tab meets its wall. Round a boss on a wider base, the part's widest outline is the base's,
    // which ends below the cut: no tab meets anything. The outline within the cut's heights is
    // the boss's, and every tab holds it.
    let tabs = |boss: bool, within_heights: bool| {
        let mut s = Session::default();
        if boss {
            run(&mut s, "solid.box", json!({"length": 50, "width": 30, "height": 5, "body_name": "Part"}));
            run(&mut s, "solid.box", json!({"length": 30, "width": 20, "height": 5, "corner": [10, 5, 5], "operation": "join", "targets": ["Part"]}));
        } else {
            run(&mut s, "solid.box", json!({"length": 50, "width": 30, "height": 10, "body_name": "Part"}));
        }
        let tool = add_flat(&mut s, 3.0);
        let setup = run(&mut s, "cam.setup.create", json!({"name": "Top", "machine": *TEST_MILL}))["id"].as_u64().unwrap();
        let op = run(
            &mut s,
            "cam.operation.contour2d",
            json!({"tool": tool, "geometry": {"source": "silhouette", "within_heights": within_heights}, "stepdown": 1.5, "tabs": 4,
                   "tab_width": 4, "tab_height": 2, "heights": {"bottom": {"from": "model_top", "offset": -3}}}),
        )["id"]
            .as_u64()
            .unwrap();
        run(&mut s, "cam.generate", json!({}));
        let n = run(&mut s, "cam.notices", json!({}));
        let sim = run(&mut s, "cam.simulate", json!({"setup": setup}));
        assert_eq!(sim["total"]["gouge_cells"], 0, "boss {boss}, within heights {within_heights}: {}", sim["notice"]);
        assert_eq!(sim["total"]["gouge_moves"], 0, "boss {boss}, within heights {within_heights}: {}", sim["notice"]);
        n["notices"].as_array().unwrap().iter().find(|o| o["operation"] == op).cloned().unwrap()
    };
    let block = tabs(false, false);
    assert_eq!(block["values"]["tabs_placed"], 4, "{block}");
    let widest = tabs(true, false);
    assert_eq!(widest["values"]["tabs_placed"], 0, "{widest}");
    assert!(widest["issues"].as_array().is_some_and(|i| i.iter().any(|x| x["code"] == "tabs_unsupported")), "{widest}");
    let section = tabs(true, true);
    assert_eq!(section["values"]["tabs_placed"], 4, "{section}");
}

#[test]
fn a_waterline_inside_the_parts_outline_does_not_gouge_along_the_boundary() {
    // Inside the outline the boundary crosses the part's top: the levels below the top met the
    // blocked cells outside it, read as the floor, and ran along the edge through the part.
    let mut s = block();
    let tool = add_flat(&mut s, 3.0);
    let setup = run(&mut s, "cam.setup.create", json!({"name": "Top", "machine": *TEST_MILL}))["id"].as_u64().unwrap();
    run(
        &mut s,
        "cam.operation.contour3d",
        json!({"tool": tool, "stepdown": 1, "boundary": {"source": "part", "containment": "inside", "offset": 0}}),
    );
    run(&mut s, "cam.generate", json!({}));
    let sim = run(&mut s, "cam.simulate", json!({"setup": setup}));
    assert_eq!(sim["total"]["gouge_cells"], 0, "{}", sim["notice"]);
    assert_eq!(sim["total"]["gouge_moves"], 0, "{}", sim["notice"]);
}

#[test]
fn a_cut_within_the_operations_tolerance_or_over_cut_is_no_gouge() {
    // Finishing over a ball with a coarse tolerance, and with 0.3 mm asked off the part: neither
    // is a wrong cut.
    let mut s = Session::default();
    run(&mut s, "solid.sphere", json!({"radius": 12, "center": [0, 0, 0], "body_name": "Part"}));
    let tool =
        run(&mut s, "cam.tool.add", json!({"name": "6 mm ball", "kind": "ball", "diameter": 6, "flute_length": 20, "overall_length": 50}))["id"]
            .as_u64()
            .unwrap();
    let setup = run(&mut s, "cam.setup.create", json!({"name": "Top", "machine": *TEST_MILL}))["id"].as_u64().unwrap();
    let heights = json!({"bottom": {"from": "model_top", "offset": -8}});
    let id = |v: Value| v["id"].as_u64().unwrap();
    let coarse = id(run(&mut s, "cam.operation.parallel", json!({"tool": tool, "stepover": 1.5, "tolerance": 0.2, "heights": heights})));
    let over = id(run(
        &mut s,
        "cam.operation.parallel",
        json!({"tool": tool, "stepover": 1.5, "stock_to_leave_radial": -0.3, "stock_to_leave_axial": -0.3, "heights": heights}),
    ));
    run(&mut s, "cam.generate", json!({}));
    let sim = run(&mut s, "cam.simulate", json!({"setup": setup}));
    for op in [coarse, over] {
        let r = sim["operations"].as_array().unwrap().iter().find(|o| o["id"] == op).unwrap();
        assert_eq!(r["report"]["gouge_moves"], 0, "operation {op}: {}", r["notice"]);
    }
    assert_eq!(sim["total"]["gouge_moves"], 0, "{}", sim["notice"]);
}

#[test]
fn the_simulation_reports_a_surface_left_uncut_above_the_bottom_height() {
    // A rough that stops 2 mm above the pocket's floor leaves the floor, a surface facing the
    // tool, uncut: the simulation says how much and where. Cut to the floor, nothing is left.
    let uncut = |bottom: Value| {
        let mut s = block();
        let tool = add_flat(&mut s, 3.0);
        let setup = run(&mut s, "cam.setup.create", json!({"name": "Top", "machine": *TEST_MILL}))["id"].as_u64().unwrap();
        run(&mut s, "cam.operation.adaptive3d", json!({"tool": tool, "stepdown": 2, "heights": {"bottom": bottom}}));
        run(&mut s, "cam.generate", json!({}));
        let sim = run(&mut s, "cam.simulate", json!({"setup": setup}));
        let issue = sim["notice"]["issues"].as_array().and_then(|i| i.iter().find(|x| x["code"] == "uncut")).cloned();
        (sim["notice"]["values"]["uncut_area_mm2"].as_f64().unwrap(), issue)
    };
    let (area, issue) = uncut(json!({"from": "model_top", "offset": -2}));
    assert!(area > 100.0, "most of the 16 x 10 mm pocket floor: {area}");
    let issue = issue.expect("an uncut warning");
    assert_eq!(issue["severity"], "warning", "{issue}");
    let at = &issue["suggestion"]["uncut_at"];
    let (x, y) = (at[0].as_f64().unwrap(), at[1].as_f64().unwrap());
    assert!((20.0..=36.0).contains(&x) && (10.0..=20.0).contains(&y), "in the pocket: {issue}");
    let (area, issue) = uncut(json!({"from": "model_bottom", "offset": 0}));
    assert!(area < 10.0 && issue.is_none(), "cut to the floor: {area} {issue:?}");
}

#[test]
fn the_simulation_reports_moves_cut_deeper_than_the_stepdown() {
    // An outside profile at a 1 mm stepdown around the block, in stock 10 mm wider on every
    // side. Started at the stock's top it takes 1 mm a level: nothing is too deep. Started 4 mm
    // below the top, its first level takes 5 mm at once with the whole tool in the stock: the
    // report counts those moves, names the deepest and warns, and the view marks the same moves.
    let job = |top: f64| {
        let mut s = block();
        let tool = add_flat(&mut s, 6.0);
        let stock = json!({"mode": "relative_box", "x_neg": 10, "x_pos": 10, "y_neg": 10, "y_pos": 10, "z_pos": 0});
        let setup = run(&mut s, "cam.setup.create", json!({"name": "Top", "machine": *TEST_MILL, "stock": stock}))["id"].as_u64().unwrap();
        let op = run(
            &mut s,
            "cam.operation.add",
            json!({"setup": setup, "type": "contour2d", "tool": tool, "name": "Outside", "side": "outside", "stepdown": 1,
                   "geometry": {"source": "silhouette"},
                   "heights": {"top": {"from": "stock_top", "offset": top}, "bottom": {"from": "model_top", "offset": -6}}}),
        )["id"]
            .as_u64()
            .unwrap();
        run(&mut s, "cam.generate", json!({"setup": setup}));
        let sim = run(&mut s, "cam.simulate", json!({"setup": setup}));
        let show = run(&mut s, "cam.simulate.show", json!({"setup": setup, "progress": 1.0}));
        let marked = s.cam.preview.as_ref().map_or(0, |p| p.over_depth.len());
        (op, sim, show, marked)
    };
    let issue = |v: &Value| v["issues"].as_array().and_then(|i| i.iter().find(|x| x["code"] == "over_depth")).cloned();

    let (_, sim, show, marked) = job(0.0);
    assert_eq!(sim["total"]["over_depth_moves"], 0, "{}", sim["notice"]);
    assert_eq!(sim["notice"]["values"]["over_depth_moves"], 0, "{}", sim["notice"]);
    assert!(sim["total"].get("over_depth_worst").is_none(), "{}", sim["total"]);
    assert!(issue(&sim["notice"]).is_none(), "{}", sim["notice"]);
    assert_eq!(show["over_depth_moves"], 0, "{show}");
    assert_eq!(marked, 0);

    let (op, sim, show, marked) = job(-4.0);
    let n = sim["total"]["over_depth_moves"].as_u64().unwrap();
    assert!(n > 0, "{}", sim["notice"]);
    let worst = &sim["total"]["over_depth_worst"];
    assert_eq!(worst["operation"], op, "{worst}");
    assert_eq!(worst["operation_name"], "Outside", "{worst}");
    let depth = worst["depth_mm"].as_f64().unwrap();
    assert!((depth - 5.0).abs() < 0.3, "the first level takes 5 mm: {worst}");
    assert!(worst["width_mm"].as_f64().unwrap() > 1.5, "{worst}");
    assert_eq!(worst["stepdown_mm"], 1.0, "{worst}");
    let i = issue(&sim["notice"]).expect("an over_depth warning");
    assert_eq!(i["severity"], "warning", "{i}");
    assert_eq!(i["suggestion"]["move"], worst["move"], "{i}");
    // The operation's own report counts the same moves; the view marks them.
    let per_op = &sim["operations"][0]["report"];
    assert_eq!(per_op["over_depth_moves"].as_u64(), Some(n), "{per_op}");
    assert_eq!(show["over_depth_moves"].as_u64(), Some(n), "{show}");
    assert!(issue(&show["notice"]).is_some(), "{}", show["notice"]);
    assert_eq!(marked as u64, n);
}

#[test]
fn operations_are_parametric_steps_each_depending_on_the_ones_before() {
    let mut s = block();
    let flat = add_flat(&mut s, 6.0);
    let small = add_flat(&mut s, 3.0);
    let setup = run(&mut s, "cam.setup.create", json!({"name": "Top"}))["id"].as_u64().unwrap();
    let face =
        run(&mut s, "cam.operation.face", json!({"tool": flat, "stepover": 4, "heights": {"bottom": {"from": "model_top", "offset": 0}}}))["id"]
            .as_u64()
            .unwrap();
    let rough = run(&mut s, "cam.operation.pocket3d", json!({"tool": flat, "stepover": 3, "stepdown": 3}))["id"].as_u64().unwrap();
    let rest =
        run(&mut s, "cam.operation.pocket3d", json!({"tool": small, "stepover": 1.5, "stepdown": 3, "rest_machining": true}))["id"].as_u64().unwrap();
    let g = run(&mut s, "cam.generate", json!({}));
    assert_eq!(g["regenerated"], 3, "{g}");
    let stale = |s: &mut Session| -> Vec<bool> {
        run(s, "cam.notices", json!({}))["notices"]
            .as_array()
            .unwrap()
            .iter()
            .map(|n| n["stale"].as_bool().unwrap_or_else(|| panic!("{n}")))
            .collect()
    };
    assert_eq!(stale(&mut s), vec![false, false, false]);
    // Nothing changed: generating again reuses every toolpath.
    let g = run(&mut s, "cam.generate", json!({}));
    assert_eq!((g["regenerated"].as_u64(), g["reused"].as_u64()), (Some(0), Some(3)), "{g}");
    // Regenerating one operation by itself makes every operation below it stale (their rest
    // machining read its old toolpath) and leaves those above it as they were.
    let g = run(&mut s, "cam.generate", json!({"operation": rough}));
    assert_eq!(g["regenerated"], 1, "{g}");
    assert_eq!(stale(&mut s), vec![false, false, true]);
    // The next Generate redoes only the stale one.
    let g = run(&mut s, "cam.generate", json!({}));
    assert_eq!((g["regenerated"].as_u64(), g["reused"].as_u64()), (Some(1), Some(2)), "{g}");
    assert_eq!(stale(&mut s), vec![false, false, false]);
    // From the first operation, everything below goes stale.
    run(&mut s, "cam.generate", json!({"operation": face}));
    assert_eq!(stale(&mut s), vec![false, true, true]);
    let g = run(&mut s, "cam.generate", json!({}));
    assert_eq!((g["regenerated"].as_u64(), g["reused"].as_u64()), (Some(2), Some(1)), "{g}");
    // all: true regenerates every operation, and each one below a regenerated one stays current.
    let g = run(&mut s, "cam.generate", json!({"all": true}));
    assert_eq!(g["regenerated"], 3, "{g}");
    assert_eq!(stale(&mut s), vec![false, false, false]);
    // Editing the second operation leaves the first as it was, clears its own toolpath (it is
    // not generated any more, and nothing of it is drawn) and makes the third stale; posting now
    // says so. A new name alone keeps the toolpath.
    run(&mut s, "cam.operation.set", json!({"operation": rough, "name": "Rough"}));
    assert_eq!(stale(&mut s), vec![false, false, false]);
    run(&mut s, "cam.operation.set", json!({"operation": rough, "stepdown": 2}));
    assert_eq!(stale(&mut s), vec![false, true, true]);
    let n = run(&mut s, "cam.notices", json!({}));
    assert_eq!(n["notices"][1]["status"], "not generated", "{n}");
    let list = run(&mut s, "cam.operation.list", json!({}));
    assert_eq!(list["operations"][1]["generated"], false, "{list}");
    assert!(!super::cam::shown_toolpaths(&s).iter().any(|x| x.0 == rough), "its toolpath is no longer drawn");
    let post = run(&mut s, "cam.post", json!({"allow_unknown_machine": true, "allow_unverified": true}));
    assert!(post["notice"]["issues"].as_array().unwrap().iter().any(|i| i["code"] == "stale"), "{}", post["notice"]);
    let g = run(&mut s, "cam.generate", json!({}));
    assert_eq!((g["regenerated"].as_u64(), g["reused"].as_u64()), (Some(2), Some(1)), "{g}");
    assert_eq!(stale(&mut s), vec![false, false, false]);
    // A tool change reaches only the operations from the first that uses it.
    run(&mut s, "cam.tool.set", json!({"tool": small, "feeds": {"cutting": 500}}));
    assert_eq!(stale(&mut s), vec![false, false, true]);
    // Changing a parent invalidates its children: the operations that use a changed tool lose
    // their toolpaths, and so does every operation of a changed setup or machine. New names keep
    // them.
    let generated = |s: &mut Session| -> Vec<bool> {
        run(s, "cam.operation.list", json!({}))["operations"].as_array().unwrap().iter().map(|o| o["generated"].as_bool() != Some(false)).collect()
    };
    assert_eq!(generated(&mut s), vec![true, true, false]);
    run(&mut s, "cam.generate", json!({}));
    run(&mut s, "cam.tool.set", json!({"tool": small, "name": "Small flat"}));
    run(&mut s, "cam.setup.set", json!({"setup": setup, "name": "Top side"}));
    assert_eq!(generated(&mut s), vec![true, true, true]);
    assert_eq!(stale(&mut s), vec![false, false, false]);
    run(&mut s, "cam.setup.set", json!({"setup": setup, "origin": [0, 0, 1]}));
    assert_eq!(generated(&mut s), vec![false, false, false]);
    assert!(super::cam::shown_toolpaths(&s).is_empty(), "nothing of the setup is drawn");
    run(&mut s, "cam.generate", json!({}));
    run(&mut s, "cam.machine.set", json!({"setup": setup, "rapid_feed": 4000}));
    assert_eq!(generated(&mut s), vec![false, false, false]);
    run(&mut s, "cam.generate", json!({}));
    // Suppressing the first operation changes everything after it.
    run(&mut s, "cam.generate", json!({}));
    run(&mut s, "cam.operation.set", json!({"operation": face, "enabled": false}));
    let n = run(&mut s, "cam.notices", json!({}));
    let rows = n["notices"].as_array().unwrap();
    assert!(rows[0]["status"] == "disabled" && rows[1]["stale"] == true && rows[2]["stale"] == true, "{n}");
    run(&mut s, "cam.operation.set", json!({"operation": face, "enabled": true}));
    run(&mut s, "cam.generate", json!({}));
    // Reordering: the moved operation and those after its old and new places go stale.
    let m = run(&mut s, "cam.operation.move", json!({"operation": rest, "before": rough}));
    assert_eq!(m["order"], json!([face, rest, rough]), "{m}");
    assert_eq!(stale(&mut s), vec![false, true, true]);
    let m = run(&mut s, "cam.operation.move", json!({"operation": rest, "down": true}));
    assert_eq!(m["order"], json!([face, rough, rest]));
    // Into another setup (as a drop in the Browser): at its end, or before one of its operations.
    let other = run(&mut s, "cam.setup.create", json!({"name": "Other"}))["id"].as_u64().unwrap();
    let m = run(&mut s, "cam.operation.move", json!({"operation": rest, "setup": other}));
    assert_eq!((m["setup"].as_u64(), m["order"].clone()), (Some(other), json!([rest])), "{m}");
    let m = run(&mut s, "cam.operation.move", json!({"operation": rough, "before": rest}));
    assert_eq!(m["order"], json!([rough, rest]), "{m}");
    let m = run(&mut s, "cam.operation.move", json!({"operation": rough, "setup": setup, "to": 1}));
    assert_eq!(m["order"], json!([face, rough]), "{m}");
    let m = run(&mut s, "cam.operation.move", json!({"operation": rest, "after": rough}));
    assert_eq!(m["order"], json!([face, rough, rest]), "{m}");
    assert!(fails(&mut s, "cam.operation.move", json!({"operation": rest, "setup": 99_999})).contains("no setup"));
    run(&mut s, "cam.setup.remove", json!({"setup": other}));
    // The model changing makes every operation stale.
    run(&mut s, "cam.generate", json!({}));
    run(&mut s, "solid.box", json!({"length": 5, "width": 5, "height": 5, "corner": [0, 0, 10], "operation": "join", "targets": ["Block"]}));
    assert_eq!(stale(&mut s), vec![true, true, true]);
    // Duplicating puts the copy right after the original.
    let d = run(&mut s, "cam.operation.duplicate", json!({"operation": face}));
    assert_eq!(d["index"], 1);
    let ops = run(&mut s, "cam.operation.list", json!({"setup": setup}));
    assert!(ops["operations"][1]["name"].as_str().unwrap().ends_with("(copy)"), "{ops}");
    // all: true regenerates every operation.
    let g = run(&mut s, "cam.generate", json!({"all": true}));
    assert_eq!(g["regenerated"], 4, "{g}");
}

#[test]
fn toolpaths_show_and_hide_on_the_workpiece() {
    let mut s = block();
    let flat = add_flat(&mut s, 6.0);
    let setup = run(&mut s, "cam.setup.create", json!({}))["id"].as_u64().unwrap();
    let a = run(&mut s, "cam.operation.face", json!({"tool": flat, "stepover": 4, "heights": {"bottom": {"from": "model_top", "offset": 0}}}))["id"]
        .as_u64()
        .unwrap();
    let b = run(&mut s, "cam.operation.contour2d", json!({"tool": flat, "side": "outside", "geometry": {"source": "silhouette"}}))["id"]
        .as_u64()
        .unwrap();
    // Nothing drawn before generating; both after.
    assert!(super::cam::shown_toolpaths(&s).is_empty());
    run(&mut s, "cam.generate", json!({}));
    let shown = |s: &Session| super::cam::shown_toolpaths(s).into_iter().map(|x| x.0).collect::<Vec<_>>();
    assert_eq!(shown(&s), vec![a, b]);
    // The eye hides one; the design is not changed and nothing goes on the undo stack.
    let undo = s.undo.len();
    let doc = s.doc.to_json();
    run(&mut s, "cam.toolpath.visibility", json!({"operation": a, "visible": false}));
    assert_eq!(shown(&s), vec![b]);
    assert_eq!((s.undo.len(), s.doc.to_json()), (undo, doc));
    // A setup's eye hides all of its operations; all: true shows every one again.
    run(&mut s, "cam.toolpath.visibility", json!({"setup": setup, "visible": false}));
    assert!(shown(&s).is_empty());
    run(&mut s, "cam.toolpath.visibility", json!({"all": true, "visible": true}));
    assert_eq!(shown(&s), vec![a, b]);
    // The simulation draws each operation's path only while its eye is on.
    run(&mut s, "cam.simulate.show", json!({"progress": 0.5}));
    let preview = s.cam.preview.clone().unwrap();
    let ops_in = |lines: &[(u64, Vec<solidcore_record::Vec3>)]| lines.iter().map(|(op, _)| *op).collect::<std::collections::BTreeSet<_>>();
    let mut all_ops = ops_in(&preview.path_done);
    all_ops.extend(ops_in(&preview.path_todo));
    assert_eq!(all_ops, [a, b].into_iter().collect(), "both operations have simulation paths");
    let cam = solidcraft_viewport::Camera::default();
    let lines_with_all = crate::view::scene(&s, &cam).unwrap().lines.len();
    run(&mut s, "cam.toolpath.visibility", json!({"operation": a, "visible": false}));
    let lines_without_a = crate::view::scene(&s, &cam).unwrap().lines.len();
    let a_lines = preview.path_done.iter().chain(&preview.path_todo).filter(|(op, _)| *op == a).count();
    assert_eq!(lines_with_all - lines_without_a, a_lines, "hiding the face drops exactly its simulation lines");
    run(&mut s, "cam.toolpath.visibility", json!({"operation": a, "visible": true}));
    run(&mut s, "cam.simulate.hide", json!({}));
    // A suppressed operation draws nothing, whatever its eye.
    run(&mut s, "cam.operation.set", json!({"operation": a, "enabled": false}));
    assert_eq!(shown(&s), vec![b]);
    // Bad requests are refused; a deleted operation leaves the hidden set.
    fails(&mut s, "cam.toolpath.visibility", json!({"visible": false}));
    fails(&mut s, "cam.toolpath.visibility", json!({"operation": 9999, "visible": false}));
    run(&mut s, "cam.toolpath.visibility", json!({"operation": b, "visible": false}));
    run(&mut s, "cam.operation.remove", json!({"operation": b}));
    assert!(s.cam.hidden.is_empty());
}

#[test]
fn regenerate_chain_brings_dependencies_and_dependents_current() {
    let mut s = block();
    let flat = add_flat(&mut s, 6.0);
    let small = add_flat(&mut s, 3.0);
    run(&mut s, "cam.setup.create", json!({}));
    let face =
        run(&mut s, "cam.operation.face", json!({"tool": flat, "stepover": 4, "heights": {"bottom": {"from": "model_top", "offset": 0}}}))["id"]
            .as_u64()
            .unwrap();
    let rough = run(&mut s, "cam.operation.pocket3d", json!({"tool": flat, "stepover": 3, "stepdown": 3}))["id"].as_u64().unwrap();
    let rest =
        run(&mut s, "cam.operation.pocket3d", json!({"tool": small, "stepover": 1.5, "stepdown": 3, "rest_machining": true}))["id"].as_u64().unwrap();
    let contour = run(&mut s, "cam.operation.contour2d", json!({"tool": flat, "side": "outside", "geometry": {"source": "silhouette"}}))["id"]
        .as_u64()
        .unwrap();
    let stale = |s: &mut Session| -> Vec<bool> {
        run(s, "cam.notices", json!({}))["notices"]
            .as_array()
            .unwrap()
            .iter()
            .map(|n| n["stale"].as_bool().unwrap_or_else(|| panic!("{n}")))
            .collect()
    };
    // Nothing generated yet: the chain through the third regenerates everything (its
    // dependencies above it, it, and the one below).
    let g = run(&mut s, "cam.generate", json!({"operation": rest, "chain": true}));
    assert_eq!(g["regenerated"], 4, "{g}");
    assert_eq!(stale(&mut s), vec![false, false, false, false]);
    // The first edited: the chain through the third redoes the first (a stale dependency), the
    // second and third (below a regenerated one) and the fourth.
    run(&mut s, "cam.operation.set", json!({"operation": face, "stepover": 3}));
    let g = run(&mut s, "cam.generate", json!({"operation": rest, "chain": true}));
    assert_eq!((g["regenerated"].as_u64(), g["reused"].as_u64()), (Some(4), Some(0)), "{g}");
    // Everything current: the chain through the third keeps the two above it and regenerates
    // it and the one below.
    let g = run(&mut s, "cam.generate", json!({"operation": rest, "chain": true}));
    assert_eq!((g["regenerated"].as_u64(), g["reused"].as_u64()), (Some(2), Some(2)), "{g}");
    let ids: Vec<u64> =
        g["setups"][0]["operations"].as_array().unwrap().iter().filter(|o| o["reused"] != true).map(|o| o["id"].as_u64().unwrap()).collect();
    assert_eq!(ids, vec![rest, contour]);
    assert_eq!(stale(&mut s), vec![false, false, false, false]);
    let _ = rough;
}

#[test]
fn a_second_setup_turns_the_part_over_and_starts_from_what_the_first_left() {
    let mut s = block();
    // A 10 x 10 x 2 pocket in the bottom face too.
    run(&mut s, "solid.box", json!({"length": 10, "width": 10, "height": 3, "corner": [5, 15, -1], "operation": "cut", "targets": ["Block"]}));
    let tool = add_flat(&mut s, 6.0);
    let small = add_flat(&mut s, 3.0);
    let top = run(
        &mut s,
        "cam.setup.create",
        json!({"name": "Top", "stock": {"mode": "relative_box", "x_neg": 2, "x_pos": 2, "y_neg": 2, "y_pos": 2, "z_pos": 1}}),
    );
    let top_id = top["id"].as_u64().unwrap();
    assert!(top["stock_from"].is_null());
    let face = run(
        &mut s,
        "cam.operation.face",
        json!({"setup": top_id, "tool": tool, "stepover": 4, "heights": {"bottom": {"from": "model_top", "offset": 0}}}),
    )["id"]
        .as_u64()
        .unwrap();
    run(&mut s, "cam.operation.pocket3d", json!({"setup": top_id, "tool": small, "stepover": 1.5, "stepdown": 3}));
    // The bottom: turned over about x, its stock what the top setup leaves (the default for a
    // later setup), its origin at the turned-over stock's front-left top corner.
    // `flip: true` names no axis: refused, not silently machined from the top again.
    let e = fails(&mut s, "cam.setup.create", json!({"name": "Bottom", "flip": true}));
    assert!(e.contains("`x` or `y`"), "{e}");
    let bottom = run(&mut s, "cam.setup.create", json!({"name": "Bottom", "flip": "x"}));
    let bottom_id = bottom["id"].as_u64().unwrap();
    assert_eq!(bottom["stock"]["mode"], "from_setup");
    assert_eq!(bottom["stock_from"]["setup"], top_id);
    let r = &bottom["stock_resolved"];
    let num = |v: &Value| v.as_f64().unwrap();
    assert!(num(&r["min"][0]).abs() < 1e-9 && num(&r["min"][1]).abs() < 1e-9 && num(&r["max"][2]).abs() < 1e-9, "origin at the corner: {r}");
    assert!((num(&r["min"][2]) + 11.0).abs() < 1e-9, "the whole stock below the origin: {r}");
    assert!((num(&bottom["wcs"]["z"][2]) + 1.0).abs() < 1e-9, "tool axis turned over: {}", bottom["wcs"]);
    let rest = run(
        &mut s,
        "cam.operation.pocket3d",
        json!({"setup": bottom_id, "tool": small, "stepover": 1.5, "stepdown": 3, "rest_machining": true}),
    )["id"]
        .as_u64()
        .unwrap();
    let g = run(&mut s, "cam.generate", json!({}));
    assert_eq!(g["regenerated"], 3, "{g}");
    for st in g["setups"].as_array().unwrap() {
        for op in st["operations"].as_array().unwrap() {
            assert_ne!(op["status"], "error", "{op}");
        }
        assert!(st["notice"]["issues"].as_array().is_none_or(|i| i.iter().all(|x| x["code"] != "stock_from_setup")), "{st}");
    }
    // The bottom's stock is what the top left, and machining it does not gouge the part.
    let top_sim = run(&mut s, "cam.simulate", json!({"setup": top_id}));
    let bottom_sim = run(&mut s, "cam.simulate", json!({"setup": bottom_id}));
    let left = num(&top_sim["total"]["remaining_volume_mm3"]);
    let start = num(&bottom_sim["notice"]["values"]["initial_stock_mm3"]);
    assert!((start - left).abs() < left * 0.02, "carried over {start} vs left {left}");
    assert!(start < num(&top_sim["notice"]["values"]["initial_stock_mm3"]) - 500.0, "the top's cuts are gone from the bottom's stock");
    assert_eq!(bottom_sim["notice"]["values"]["stock_from_setup"], top_id);
    assert_eq!(bottom_sim["total"]["gouge_cells"], 0, "{}", bottom_sim["notice"]);
    // What is left on the part's own outline is measured apart from the stock around it.
    let on_part = num(&bottom_sim["notice"]["values"]["rest_on_part_mm3"]);
    assert!(on_part > 0.0 && on_part < num(&bottom_sim["notice"]["values"]["rest_volume_mm3"]), "{}", bottom_sim["notice"]);
    // Parametric across setups: changing the top makes the bottom stale; generating brings both current.
    run(&mut s, "cam.operation.set", json!({"operation": face, "stepover": 3}));
    let n = run(&mut s, "cam.notices", json!({}));
    let stale = |n: &Value, id: u64| n["notices"].as_array().unwrap().iter().find(|o| o["operation"] == id).map(|o| o["stale"].clone());
    assert_eq!(stale(&n, rest), Some(json!(true)), "{n}");
    let g = run(&mut s, "cam.generate", json!({}));
    assert_eq!(g["regenerated"], 3, "the top's chain and the bottom after it: {g}");
    let n = run(&mut s, "cam.notices", json!({}));
    assert_eq!(stale(&n, rest), Some(json!(false)), "{n}");
    // Rest machining on the bottom never cuts more than without it (the top cleared the sides).
    let with_rest = s.cam.operations.get(&rest).unwrap().stats.time_s;
    run(&mut s, "cam.operation.set", json!({"operation": rest, "rest_machining": false}));
    run(&mut s, "cam.generate", json!({"setup": bottom_id}));
    let without = s.cam.operations.get(&rest).unwrap().stats.time_s;
    assert!(with_rest <= without + 1e-6, "rest {with_rest} s, without {without} s");
    // A turned-over setup with stock of its own also has its origin at the stock's corner.
    let own = run(
        &mut s,
        "cam.setup.create",
        json!({"name": "Own", "flip": "y", "stock": {"mode": "relative_box", "x_neg": 2, "x_pos": 2, "y_neg": 2, "y_pos": 2, "z_neg": 1}}),
    );
    let r = &own["stock_resolved"];
    assert!(num(&r["min"][0]).abs() < 1e-6 && num(&r["min"][1]).abs() < 1e-6 && num(&r["max"][2]).abs() < 1e-6, "{r}");
    // Stock comes only from an earlier setup.
    let e = fails(&mut s, "cam.setup.set", json!({"setup": bottom_id, "stock": {"mode": "from_setup", "setup": bottom_id}}));
    assert!(e.contains("not an earlier setup"), "{e}");
    let e = fails(&mut s, "cam.setup.set", json!({"setup": top_id, "stock": {"mode": "from_setup"}}));
    assert!(e.contains("is the first"), "{e}");
    // Removing the top hands its stock to the bottom, which is then the first setup.
    run(&mut s, "cam.setup.remove", json!({"setup": top_id}));
    let list = run(&mut s, "cam.setup.list", json!({}));
    assert_eq!(list["setups"][0]["stock"]["mode"], "relative_box", "{list}");
}

#[test]
fn area_operations_machine_within_a_boundary_chosen_for_them() {
    let mut s = block();
    let tool = add_flat(&mut s, 6.0);
    // A big block of stock around the part: 30 mm on every side.
    let st = run(
        &mut s,
        "cam.setup.create",
        json!({"stock": {"mode": "relative_box", "x_neg": 30, "x_pos": 30, "y_neg": 30, "y_pos": 30, "z_pos": 1}}),
    )["id"]
        .as_u64()
        .unwrap();
    let rough =
        run(&mut s, "cam.operation.adaptive3d", json!({"setup": st, "tool": tool, "stepdown": 3, "optimal_load": 1.5}))["id"].as_u64().unwrap();
    let g = run(&mut s, "cam.generate", json!({}));
    let op = &g["setups"][0]["operations"][0];
    assert_eq!(op["notice"]["values"]["boundary_source"], "part", "{op}");
    assert_eq!(op["notice"]["values"]["boundary_containment"], "outside");
    let issues = op["notice"]["issues"].as_array().unwrap();
    assert!(issues.iter().any(|i| i["code"] == "boundary" && i["message"].as_str().unwrap().contains("roughing around the part")), "{issues:?}");
    let around = s.cam.operations.get(&rough).unwrap().stats.time_s;
    let tp = run(&mut s, "cam.toolpath", json!({"operation": rough, "limit": 1}));
    let lo = tp["bounds"]["min"][0].as_f64().unwrap();
    assert!(lo > -7.0, "stays around the 40 × 30 part, not across the stock: {}", tp["bounds"]);
    // The whole stock, asked for by name: much longer.
    run(&mut s, "cam.operation.set", json!({"operation": rough, "boundary": "stock"}));
    run(&mut s, "cam.generate", json!({}));
    let whole = s.cam.operations.get(&rough).unwrap().stats.time_s;
    assert!(whole > around * 1.5, "whole stock {whole} s vs around the part {around} s");
    // A bad boundary is refused, with what it takes.
    let e = fails(&mut s, "cam.operation.set", json!({"operation": rough, "boundary": {"containment": "sideways"}}));
    assert!(e.contains("containment"), "{e}");
    // Finishing the top: the tool's centre on the part.
    let ball = run(&mut s, "cam.tool.add", json!({"name": "6 ball", "kind": "ball", "diameter": 6, "flute_length": 20, "overall_length": 50}))["id"]
        .as_u64()
        .unwrap();
    let fin = run(&mut s, "cam.operation.parallel", json!({"setup": st, "tool": ball, "stepover": 1}))["id"].as_u64().unwrap();
    run(&mut s, "cam.generate", json!({}));
    let n = run(&mut s, "cam.notices", json!({}));
    let fin_n = n["notices"].as_array().unwrap().iter().find(|o| o["operation"] == fin).unwrap();
    assert_eq!(fin_n["values"]["boundary_containment"], "center", "{fin_n}");
    let area = fin_n["values"]["boundary_area_mm2"].as_f64().unwrap();
    assert!((area - 1200.0).abs() < 40.0, "the 40 × 30 outline: {area}");
}

#[test]
fn the_origin_goes_to_a_coordinate_a_point_of_the_stock_or_model_or_a_placed_point() {
    use solidcore_record::Vec3;
    use solidcraft_geom::prelude::*;
    let mut s = block();
    add_flat(&mut s, 6.0);
    let id = run(&mut s, "cam.setup.create", json!({"name": "Top"}))["id"].as_u64().unwrap();
    let origin = |s: &Session| s.doc.manufacture.setup(id).unwrap().wcs.origin;
    let near = |a: Vec3, b: [f64; 3]| (a - Vec3::new(b[0], b[1], b[2])).len() < 1e-6;
    // A coordinate, as a pick on the model gives it.
    run(&mut s, "cam.setup.set", json!({"setup": id, "origin": [10, 10, 10]}));
    assert!(near(origin(&s), [10.0, 10.0, 10.0]), "{:?}", origin(&s));
    // The stock's top front-left corner (the default point), and the model's centre top: the
    // stock is 1 mm round the 40 × 30 × 10 block and 1 mm above it.
    run(&mut s, "cam.setup.set", json!({"setup": id, "origin_at": {}}));
    assert!(near(origin(&s), [-1.0, -1.0, 11.0]), "{:?}", origin(&s));
    run(&mut s, "cam.setup.set", json!({"setup": id, "origin_at": {"of": "model", "x": "center", "y": "center", "z": "top"}}));
    assert!(near(origin(&s), [20.0, 15.0, 10.0]), "{:?}", origin(&s));
    // The relative stock stays round the model wherever the origin is.
    let b = super::cam::stock_shape_for_tests(&s, id).bounds();
    assert!((b.min.x + 21.0).abs() < 1e-6 && (b.max.z - 1.0).abs() < 1e-6, "{b:?}");
    // A point the designer placed.
    run(&mut s, "construct.point.vertex", json!({"point": {"vertex": [40, 30, 10]}, "name": "Datum"}));
    run(&mut s, "cam.setup.set", json!({"setup": id, "origin": {"point": "Datum"}}));
    assert!(near(origin(&s), [40.0, 30.0, 10.0]), "{:?}", origin(&s));
    // A fixed box is given from the origin: moving the origin keeps it where it is.
    run(&mut s, "cam.setup.set", json!({"setup": id, "origin": [0, 0, 0], "stock": {"mode": "fixed_box", "min": [-2, -2, 0], "max": [42, 32, 12]}}));
    run(&mut s, "cam.setup.set", json!({"setup": id, "origin_at": {"x": "left", "y": "front", "z": "top"}}));
    assert!(near(origin(&s), [-2.0, -2.0, 12.0]), "{:?}", origin(&s));
    let b = super::cam::stock_shape_for_tests(&s, id).bounds();
    assert!(b.min.x.abs() < 1e-6 && (b.max.x - 44.0).abs() < 1e-6 && (b.min.z + 12.0).abs() < 1e-6, "{b:?}");
    // Bad requests say what they take.
    assert!(fails(&mut s, "cam.setup.set", json!({"setup": id, "origin": {"point": "Nowhere"}})).contains("no construction point"));
    assert!(fails(&mut s, "cam.setup.set", json!({"setup": id, "origin_at": {"x": "sideways"}})).contains("left"));
    assert!(fails(&mut s, "cam.setup.set", json!({"setup": id, "origin": [1e9, 0, 0]})).contains("origin"));
    assert!(fails(&mut s, "cam.setup.set", json!({"setup": id, "origin": [0, 0, 0], "origin_at": {}})).contains("not both"));
    assert!(fails(&mut s, "cam.setup.set", json!({"setup": id, "origin": "here"})).contains("coordinate"));
}

#[test]
fn machines_are_files_a_design_can_add_to() {
    let mut s = block();
    // The shipped files: every machine with its documentation, Makera's among them.
    let list = run(&mut s, "cam.machine.list", json!({}));
    let carvera = list["machines"].as_array().unwrap().iter().find(|m| m["preset"] == "carvera").unwrap().clone();
    assert_eq!((carvera["from"].as_str(), carvera["kit"].as_str()), (Some("shipped"), Some("makera_essential")), "{carvera}");
    assert!(carvera["sources"][0]["from"].as_str().unwrap().contains("Makera"), "{carvera}");
    let four = list["machines"].as_array().unwrap().iter().find(|m| m["preset"] == "carvera_4axis").unwrap();
    assert_eq!((four["option_of"].as_str(), four["axes"].as_u64()), (Some("carvera"), Some(4)));
    // A machine of the user's own: checked, kept with the design, named by a setup like any other.
    let file = json!({
        "format": "solidcraft-machine/1",
        "id": "shop_router",
        "aliases": ["router"],
        "summary": "The shop's 600 × 400 router",
        "machine": {"name": "Shop router", "work_area": [600, 400, 90], "spindle_rpm_max": 24000, "max_feed": 8000, "collets": [6, 8]},
        "options": [{"id": "shop_router_4axis", "machine": {"name": "Shop router + A", "kinematics": {"kind": "four_axis", "rotary": {"name": "A", "direction": [1, 0, 0], "pivot": [0, 0, 0], "min_deg": -99999, "max_deg": 99999, "on_table": true}}}}],
    });
    let d = run(&mut s, "cam.machine.define", json!({"machine_file": file}));
    assert_eq!(d["machines"], json!(["shop_router", "shop_router_4axis"]), "{d}");
    assert!(d["notice"]["issues"].as_array().unwrap().iter().any(|i| i["code"] == "no_sources"), "{d}");
    let setup = run(&mut s, "cam.setup.create", json!({"machine": "router"}))["id"].as_u64().unwrap();
    let st = s.doc.manufacture.setup(setup).unwrap();
    assert_eq!((st.machine.name.as_str(), st.machine.work_area.x), ("Shop router", 600.0));
    let list = run(&mut s, "cam.machine.list", json!({}));
    assert!(list["machines"].as_array().unwrap().iter().any(|m| m["preset"] == "shop_router_4axis" && m["from"] == "design"));
    // Saved with the design, and undone like any edit.
    let saved = serde_json::to_value(&s.doc.manufacture).unwrap();
    assert_eq!(saved["machines"][0]["id"], "shop_router");
    // Bad files are refused with what is wrong, and leave the design as it was.
    for bad in [
        json!({"format": "solidcraft-machine/1", "id": "x", "machine": {"name": "x", "max_feed": -5}}),
        json!({"format": "other", "id": "x", "machine": {"name": "x"}}),
        json!({"format": "solidcraft-machine/1", "id": "Bad Id", "machine": {"name": "x"}}),
        json!("not an object"),
    ] {
        assert!(!fails(&mut s, "cam.machine.define", json!({"machine_file": bad})).is_empty());
    }
    assert_eq!(s.doc.manufacture.machines.len(), 1);
    assert!(fails(&mut s, "cam.setup.create", json!({"machine": "nowhere"})).contains("cam.machine.define"));
}

/// The benchmark part for the analysis: a 100 × 70 × 20 block with a closed 40 × 30 × 8 pocket
/// holding a 10 × 10 island 6 mm high, a Ø6 through hole, a Ø5 blind hole 10 mm deep (an M6
/// tap drill), an open 5 mm step along the back, and a T-slot closed at both ends (an undercut).
fn benchmark_part() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 100, "width": 70, "height": 20, "body_name": "Part"}));
    let cut = |s: &mut Session, l: f64, w: f64, h: f64, at: [f64; 3]| {
        run(s, "solid.box", json!({"length": l, "width": w, "height": h, "corner": at, "operation": "cut", "targets": ["Part"]}));
    };
    cut(&mut s, 40.0, 30.0, 8.0, [5.0, 5.0, 12.0]);
    run(&mut s, "solid.box", json!({"length": 10, "width": 10, "height": 6, "corner": [20, 15, 12], "operation": "join", "targets": ["Part"]}));
    run(&mut s, "solid.cylinder", json!({"diameter": 6, "height": 22, "base": [70, 15, -1], "operation": "cut", "targets": ["Part"]}));
    run(&mut s, "solid.cylinder", json!({"diameter": 5, "height": 11, "base": [85, 15, 10], "operation": "cut", "targets": ["Part"]}));
    cut(&mut s, 45.0, 20.0, 5.0, [55.0, 50.0, 15.0]);
    // The T-slot: a 6 mm neck from the top, and a 14 mm wide slot under it, closed at both ends.
    cut(&mut s, 30.0, 6.0, 10.0, [55.0, 35.0, 10.0]);
    cut(&mut s, 30.0, 14.0, 4.0, [55.0, 31.0, 10.0]);
    s
}

#[test]
fn the_analysis_finds_the_features_their_access_and_the_machines_limits() {
    let mut s = benchmark_part();
    // No machine named: the analysis still reports, and says nothing was checked.
    let a = run(&mut s, "cam.analyze", json!({}));
    let codes =
        |a: &Value| -> Vec<String> { a["notice"]["issues"].as_array().unwrap().iter().map(|i| i["code"].as_str().unwrap().to_string()).collect() };
    assert!(codes(&a).contains(&"machine_unknown".to_string()), "{}", a["notice"]);
    let features =
        |a: &Value, kind: &str| -> Vec<Value> { a["features"].as_array().unwrap().iter().filter(|f| f["kind"] == kind).cloned().collect() };
    // The pocket: 8 deep, its sharp corners reported.
    let pockets = features(&a, "pocket");
    let pocket =
        pockets.iter().find(|p| (p["values"]["depth_mm"].as_f64().unwrap() - 8.0).abs() < 1e-6).unwrap_or_else(|| panic!("{:#}", a["features"]));
    assert!(pocket["values"]["sharp_inside_corners"].as_u64().unwrap() >= 4, "{pocket}");
    assert!(pocket["values"]["largest_roughing_tool_mm"].as_f64().unwrap() > 5.0, "{pocket}");
    assert!(codes(&a).contains(&"sharp_inside_corner".to_string()));
    // The island in it, 6 high.
    let islands = features(&a, "island");
    assert!(islands.iter().any(|i| (i["values"]["height_mm"].as_f64().unwrap() - 6.0).abs() < 1e-6), "{:#}", a["features"]);
    // The holes: one through, one blind with its tap.
    let holes = features(&a, "hole");
    assert!(holes.iter().any(|h| h["values"]["through"] == true && (h["values"]["diameter_mm"].as_f64().unwrap() - 6.0).abs() < 1e-3), "{holes:#?}");
    let blind = holes.iter().find(|h| (h["values"]["diameter_mm"].as_f64().unwrap() - 5.0).abs() < 1e-3).unwrap_or_else(|| panic!("{holes:#?}"));
    assert_eq!((blind["values"]["through"].as_bool(), blind["values"]["tap_drill_for"].as_str()), (Some(false), Some("M6")), "{blind}");
    assert!((blind["values"]["depth_mm"].as_f64().unwrap() - 10.0).abs() < 1e-3, "{blind}");
    // The open step at the back.
    assert!(features(&a, "step").iter().any(|f| (f["values"]["depth_mm"].as_f64().unwrap() - 5.0).abs() < 1e-6), "{:#}", a["features"]);
    // The T-slot's hidden faces: no straight tool reaches them.
    assert!(!features(&a, "undercut").is_empty() && codes(&a).contains(&"undercut".to_string()), "{}", a["notice"]);
    // From the top first; the top reaches most of the part.
    // Everything a straight tool reaches, it reaches from the top: one setup, the flat bottom
    // left as the stock's.
    assert_eq!(a["directions"], json!(["+z"]), "{}", a["notice"]);
    assert_eq!(a["notice"]["values"]["flat_bottom"], true);
    assert!(!codes(&a).contains(&"needs_second_side".to_string()), "{}", a["notice"]);
    // Judged against a Carvera: it fits, and nothing says the machine is unknown.
    let a = run(&mut s, "cam.analyze", json!({"machine": "carvera"}));
    assert!(!codes(&a).contains(&"machine_unknown".to_string()), "{}", a["notice"]);
    assert_eq!(a["fit"]["fits"], true, "{}", a["fit"]);
    assert_eq!(a["limits"]["tool_slots"], 6, "{}", a["limits"]);
    assert!(a["limits"]["smallest_tool_mm"].as_f64().unwrap() <= 5.0 + 1e-6, "{}", a["limits"]);
    // Too big for a Z1 when the stock is a large block.
    run(
        &mut s,
        "cam.setup.create",
        json!({"machine": "z1", "stock": {"mode": "relative_box", "x_neg": 60, "x_pos": 60, "y_neg": 10, "y_pos": 10, "z_pos": 1}}),
    );
    let a = run(&mut s, "cam.analyze", json!({}));
    assert!(codes(&a).contains(&"exceeds_work_area".to_string()), "{}", a["notice"]);
    // Faces on request, each with its role and the directions that reach it.
    let a = run(&mut s, "cam.analyze", json!({"faces": true}));
    assert!(a["faces"].as_array().unwrap().iter().any(|f| f["role"] == "hole"));
}

#[test]
fn a_machine_nobody_named_is_reported_and_its_program_refused() {
    let mut s = block();
    let flat = add_flat(&mut s, 6.0);
    let st = run(&mut s, "cam.setup.create", json!({"name": "Top"}));
    assert_eq!(st["machine"]["known"], false, "{st}");
    assert_eq!(st["notice"]["issues"][0]["code"], "machine_unknown", "{st}");
    run(&mut s, "cam.operation.face", json!({"tool": flat, "stepover": 4, "heights": {"bottom": {"from": "model_top", "offset": 0}}}));
    run(&mut s, "cam.generate", json!({}));
    let n = run(&mut s, "cam.notices", json!({}));
    assert!(n.to_string().contains("machine_unknown"), "{n}");
    let e = fails(&mut s, "cam.post", json!({}));
    assert!(e.contains("machine_unknown") && e.contains("cam.machine.set"), "{e}");
    let i = run(&mut s, "cam.inspect", json!({}));
    assert!(i["attention"].to_string().contains("machine_unknown"), "{i}");
    // Named, it is checked and posts.
    let id = st["id"].as_u64().unwrap();
    run(&mut s, "cam.machine.set", json!({"setup": id, "machine": "carvera"}));
    run(&mut s, "cam.generate", json!({}));
    let p = run(&mut s, "cam.post", json!({"allow_unverified": true}));
    assert!(!p["notice"].to_string().contains("machine_unknown"), "{}", p["notice"]);
}

#[test]
fn a_pocket_in_the_bottom_asks_for_the_other_side() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 60, "width": 40, "height": 15, "body_name": "Part"}));
    run(&mut s, "solid.box", json!({"length": 20, "width": 20, "height": 5, "corner": [20, 10, 0], "operation": "cut", "targets": ["Part"]}));
    let a = run(&mut s, "cam.analyze", json!({"machine": "carvera"}));
    assert_eq!(a["directions"], json!(["+z", "-z"]), "{}", a["notice"]);
    assert!(
        a["notice"]["issues"].as_array().unwrap().iter().any(|i| i["code"] == "needs_second_side" || i["code"] == "setups_needed"),
        "{}",
        a["notice"]
    );
}

/// A blade, 60 x 30 x `thick`, with a round boss across its end: a 14 mm boss along y, 20
/// long, with a 4 mm hole through it.
fn paddle(thick: f64) -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 60, "width": 30, "height": thick, "body_name": "Paddle"}));
    run(
        &mut s,
        "solid.cylinder",
        json!({"radius": 7, "height": 20, "base": [65, 5, thick / 2.0], "axis": "Y", "operation": "join", "targets": ["Paddle"]}),
    );
    run(
        &mut s,
        "solid.cylinder",
        json!({"diameter": 4, "height": 24, "base": [65, 3, thick / 2.0], "axis": "Y", "operation": "cut", "targets": ["Paddle"]}),
    );
    s
}

#[test]
fn workholding_compares_the_ways_to_hold_a_part_and_holds_a_blade_by_its_boss() {
    let mut s = paddle(10.0);
    let w = run(&mut s, "cam.workholding", json!({"machine": "carvera"}));
    let strategies = w["strategies"].as_array().unwrap();
    let by = |id: &str| strategies.iter().find(|st| st["id"] == id).cloned().unwrap_or_else(|| panic!("{id}: {w:#}"));
    // Every strategy is reported, the feasible ones first, best first.
    assert_eq!(strategies.len(), 6, "{w:#}");
    let scores: Vec<f64> = strategies.iter().filter_map(|st| st["score"].as_f64()).collect();
    assert!(scores.windows(2).all(|p| p[0] <= p[1]), "{scores:?}");
    // The boss's hole takes a pin, its two flat ends a clamp: nothing to file, found again exactly.
    let pin = by("pin");
    assert_eq!(pin["feasible"], true, "{pin:#}");
    assert!((pin["values"]["hole"]["diameter_mm"].as_f64().unwrap() - 4.0).abs() < 0.05, "{pin:#}");
    assert_eq!(pin["values"]["clamp_faces"].as_array().unwrap().len(), 2, "{pin:#}");
    assert!((pin["values"]["boss_radius_mm"].as_f64().unwrap() - 7.0).abs() < 0.05, "{pin:#}");
    assert_eq!(pin["costs"]["hand_finish"]["points"], 0.0);
    assert!(pin["fixtures"].as_array().unwrap().iter().any(|f| f["name"] == "Pin" && f["shape"] == "cylinder"), "{pin:#}");
    // A post per turned setup, each named for its setup, beside the boss and clear of the part.
    let posts: Vec<&Value> = pin["fixtures"].as_array().unwrap().iter().filter(|f| f["shape"] == "box").collect();
    assert_eq!(posts.len(), 2, "{pin:#}");
    assert!(posts.iter().all(|p| p["max"][1].as_f64().unwrap() <= 5.0 - 3.0 + 1e-6), "{posts:?}");
    // The clamp's grip against turning: an M3.7-ish bolt's preload, friction at the washers.
    let slip = pin["values"]["clamp"]["slip_force_at_far_end_n"].as_f64().unwrap();
    assert!(slip > 10.0 && slip < 500.0, "{pin:#}");
    // A 10 mm blade 55 mm out barely bends (δ = F L³ / 3EI is a few microns), so the pin wins:
    // sprues and a stub leave spots to file.
    let d = pin["values"]["deflection_mm"].as_f64().unwrap();
    assert!(d > 0.0005 && d < 0.02, "{pin:#}");
    let (sprues, stub) = (by("sprues"), by("stub"));
    assert!(sprues["costs"]["hand_finish"]["points"].as_f64().unwrap() > 0.0 && stub["costs"]["hand_finish"]["points"].as_f64().unwrap() > 0.0);
    assert!(pin["score"].as_f64().unwrap() < sprues["score"].as_f64().unwrap(), "{w:#}");
    // The clamp's friction alone turns the part under a hard roughing cut 55 mm out: reported.
    assert!(pin["issues"].as_array().unwrap().iter().any(|i| i["code"] == "pin_torque"), "{pin:#}");
    // Its long straight sides are parallel walls a vise can grip too, the tool coming from above.
    assert_eq!(by("vise")["feasible"], true, "{:#}", by("vise"));
    assert_eq!(by("vise")["values"]["jaw_gap_mm"], 30.0);
    // A Carvera without its rotary module cannot use a chuck; with it, it can.
    assert_eq!(by("rotary")["feasible"], false);
    assert!(by("rotary")["issues"].to_string().contains("no_rotary"));
    let w4 = run(&mut s, "cam.workholding", json!({"machine": "carvera_4axis", "strategy": "rotary"}));
    assert_eq!(w4["strategies"].as_array().unwrap().len(), 1, "{w4:#}");
    assert_eq!(w4["strategies"][0]["feasible"], true, "{w4:#}");
    // A 3 mm blade held by its boss bends over 0.1 mm under the cut: flex is reported, and
    // the frame, holding it all round, is preferred.
    let mut thin = paddle(3.0);
    let w3 = run(&mut thin, "cam.workholding", json!({"machine": "carvera"}));
    let pin3 = w3["strategies"].as_array().unwrap().iter().find(|st| st["id"] == "pin").cloned().unwrap();
    assert!(pin3["values"]["deflection_mm"].as_f64().unwrap() > 0.05, "{pin3:#}");
    assert!(pin3["issues"].as_array().unwrap().iter().any(|i| i["code"] == "flex"), "{pin3:#}");
    assert_ne!(w3["recommended"], "pin", "{w3:#}");
    // A stiffer part bends less: the same paddle in plastic bends ~25 times as far.
    let wp = run(&mut s, "cam.workholding", json!({"machine": "carvera", "material": "plastic", "strategy": "pin"}));
    let dp = wp["strategies"][0]["values"]["deflection_mm"].as_f64().unwrap();
    assert!(dp > d * 20.0, "{d} {dp}");
    assert!(fails(&mut s, "cam.workholding", json!({"strategy": "glue"})).contains("unknown strategy"));
}

#[test]
fn workholding_finds_a_vise_grip_on_a_block_and_a_waist_for_tabs() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 30, "height": 10, "body_name": "Block"}));
    let w = run(&mut s, "cam.workholding", json!({"machine": "carvera"}));
    let by = |id: &str| w["strategies"].as_array().unwrap().iter().find(|st| st["id"] == id).cloned().unwrap();
    // Parallel walls 30 or 40 apart, with all of their 10 mm height to grip.
    let vise = by("vise");
    assert_eq!(vise["feasible"], true, "{vise:#}");
    assert!(vise["values"]["grip_mm"].as_f64().unwrap() >= 9.9, "{vise:#}");
    // A block's edge is a wall from top to bottom: no single waist height to need, so tabs work.
    assert_eq!(by("tabs")["feasible"], true, "{:#}", by("tabs"));
    // No hole: no pin.
    assert_eq!(by("pin")["feasible"], false);
}

#[test]
fn mach3_post_stops_the_spindle_before_each_manual_tool_change() {
    let mut s = block();
    let flat = add_flat(&mut s, 6.0);
    let drill = run(
        &mut s,
        "cam.tool.add",
        json!({"name": "5 mm drill", "kind": "drill", "diameter": 5, "flute_length": 30, "overall_length": 60, "feeds": {"plunge": 150, "coolant": "flood"}}),
    )["id"]
        .as_u64()
        .unwrap();
    let setup = run(
        &mut s,
        "cam.setup.create",
        json!({"name": "Top", "machine": TEST_MILL.clone(), "stock": {"mode": "relative_box", "x_neg": 1, "x_pos": 1, "y_neg": 1, "y_pos": 1, "z_pos": 1}}),
    )["id"]
        .as_u64()
        .unwrap();
    run(
        &mut s,
        "cam.operation.add",
        json!({"setup": setup, "type": "pocket2d", "tool": flat, "name": "Pocket", "stepover": 2, "stepdown": 2, "geometry": {"source": "faces", "points": [[28, 15, 6]]}}),
    );
    run(
        &mut s,
        "cam.operation.add",
        json!({"setup": setup, "type": "drill", "tool": drill, "name": "Drill", "cycle": "peck", "peck": 2, "break_through": 1, "geometry": {"source": "holes", "points": [[13, 10, 5]]}}),
    );
    run(&mut s, "cam.generate", json!({"setup": setup}));
    let post = run(&mut s, "cam.post", json!({"setup": setup, "post": "mach3", "allow_unverified": true}));
    assert_eq!(post["post"], "mach3");
    let g = post["gcode"].as_str().unwrap();
    let lines: Vec<&str> = g.lines().map(str::trim).collect();
    assert!(lines.contains(&"G21 G90 G94 G17 G40 G49 G80"), "{g}");
    // Two tools: the second change comes after the spindle and coolant are off and Z is parked,
    // so hands near the tool at Mach3's M6 stop never meet a turning spindle.
    let changes: Vec<usize> = lines.iter().enumerate().filter(|(_, l)| l.starts_with('T') && l.ends_with("M6")).map(|(i, _)| i).collect();
    assert_eq!(changes.len(), 2, "{g}");
    let before = &lines[changes[0] + 1..changes[1]];
    let m5 = before.iter().rposition(|l| *l == "M5").expect("M5 before the second tool change");
    let m9 = before.iter().rposition(|l| *l == "M9").expect("M9 before the second tool change");
    let park = before.iter().rposition(|l| *l == "G53 G0 Z0").expect("park before the second tool change");
    assert!(m5 < m9 && m9 < park, "{g}");
    assert!(lines.iter().any(|l| l.starts_with("G43 H")), "{g}");
    let g83 = lines.iter().position(|l| l.starts_with("G83")).expect("a G83 peck cycle");
    assert!(lines[g83..].iter().any(|l| l.starts_with("G80")), "{g}");
    assert!(lines.iter().rev().find(|l| !l.is_empty() && **l != "%").is_some_and(|l| *l == "M30"), "{g}");
    assert_eq!(solidcraft_cam::post::Post::mach3().extension, "tap");
    // Mach4 is not claimed: it was never run there.
    let e = fails(&mut s, "cam.post", json!({"setup": setup, "post": "mach4"}));
    assert!(e.contains("mach4"), "{e}");
}

#[test]
fn the_example_shop_library_adds_every_tool_with_its_number() {
    let lib: Value = serde_json::from_str(include_str!("../../../../examples/cam/rotary-shop-tools.json")).unwrap();
    let tools = lib["tools"].as_array().unwrap();
    assert_eq!(tools.len(), 129);
    let mut s = Session::default();
    for t in tools {
        let added = run(&mut s, "cam.tool.add", t.clone());
        assert_eq!(added["number"], t["number"], "{t}");
        // A tool is longer than its flutes: there is a shank to hold.
        assert!(added["overall_length"].as_f64().unwrap() > added["flute_length"].as_f64().unwrap(), "{added}");
    }
    let list = run(&mut s, "cam.tool.list", json!({}));
    let numbers: std::collections::BTreeSet<u64> = list["tools"].as_array().unwrap().iter().map(|t| t["number"].as_u64().unwrap()).collect();
    assert_eq!(numbers.len(), 129, "two tools share a number");
    // Size and shape only: no tool presets speeds or feeds.
    assert_eq!(tools.iter().filter(|t| t.get("feeds").is_some()).count(), 0);
}

#[test]
fn face_with_no_heights_stops_at_the_model_top() {
    // The general default bottom (the model's bottom) faced the whole part away: a Face given no
    // heights cut 11 levels from the stock top down to z = 0 on this 10 mm block.
    let mut s = block();
    let flat = add_flat(&mut s, 6.0);
    let stock = json!({"mode": "relative_box", "x_neg": 2, "x_pos": 2, "y_neg": 2, "y_pos": 2, "z_pos": 1});
    run(&mut s, "cam.setup.create", json!({"name": "Top", "machine": TEST_MILL.clone(), "stock": stock}));
    let op = run(&mut s, "cam.operation.face", json!({"tool": flat, "stepover": 4, "stepdown": 1}));
    assert_eq!(op["heights"]["bottom"], json!({"from": "model_top", "offset": 0.0}), "{op}");
    let id = op["id"].as_u64().unwrap();
    let g = run(&mut s, "cam.generate", json!({}));
    let face = &g["setups"][0]["operations"][0];
    assert!(face["notice"]["issues"].as_array().unwrap().iter().all(|i| i["code"] != "face_below_model_top"), "{face}");
    let tp = run(&mut s, "cam.toolpath", json!({"operation": id, "limit": 100000}));
    assert!((tp["bounds"]["min"][2].as_f64().unwrap() - 10.0).abs() < 1e-6, "{}", tp["bounds"]);
    // Asked for, a deeper Face still goes deeper, with a warning that says what it does.
    run(&mut s, "cam.operation.set", json!({"operation": id, "heights": {"bottom": {"from": "model_bottom", "offset": 0}}}));
    let g = run(&mut s, "cam.generate", json!({}));
    let face = &g["setups"][0]["operations"][0];
    let warned = face["notice"]["issues"].as_array().unwrap().iter().any(|i| i["code"] == "face_below_model_top" && i["severity"] == "warning");
    assert!(warned, "{face}");
    // Leaving Face puts the general default back; other changes of type keep the bottom; coming
    // back to Face sets the model's top again.
    run(&mut s, "cam.operation.set", json!({"operation": id, "heights": {"bottom": {"from": "model_top", "offset": 0}}}));
    let pocket = run(&mut s, "cam.operation.set", json!({"operation": id, "type": "pocket2d"}));
    assert_eq!(pocket["heights"]["bottom"], json!({"from": "model_bottom", "offset": 0.0}), "{pocket}");
    let pocket = run(&mut s, "cam.operation.set", json!({"operation": id, "heights": {"bottom": {"from": "model_top", "offset": 0}}}));
    assert_eq!(pocket["heights"]["bottom"]["from"], "model_top");
    let adaptive = run(&mut s, "cam.operation.set", json!({"operation": id, "type": "adaptive2d"}));
    assert_eq!(adaptive["heights"]["bottom"], json!({"from": "model_top", "offset": 0.0}), "an explicit bottom is kept: {adaptive}");
    let face = run(&mut s, "cam.operation.set", json!({"operation": id, "type": "face"}));
    assert_eq!(face["heights"]["bottom"], json!({"from": "model_top", "offset": 0.0}), "{face}");
}

#[test]
fn a_bore_of_holes_of_different_sizes_bores_each_to_its_own_size() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 60, "width": 30, "height": 10, "body_name": "Part"}));
    run(&mut s, "solid.hole", json!({"position": [15, 15, 10], "diameter": 8, "depth": 10}));
    run(&mut s, "solid.hole", json!({"position": [40, 15, 10], "diameter": 16, "depth": 10}));
    let setup = run(&mut s, "cam.setup.create", json!({}))["id"].as_u64().unwrap();
    let tool = run(&mut s, "cam.tool.add", json!({"name": "4 mm", "kind": "flat", "diameter": 4, "flute_length": 20}))["id"].as_u64().unwrap();
    run(
        &mut s,
        "cam.operation.add",
        json!({"setup": setup, "type": "bore", "tool": tool, "geometry": {"source": "faces", "points": [[19, 15, 5], [48, 15, 5]]}}),
    );
    run(&mut s, "cam.generate", json!({"setup": setup}));
    let sim = run(&mut s, "cam.simulate", json!({"setup": setup}));
    assert!(!sim.to_string().contains("below the model"), "each hole bored to its own size, none oversize: {sim}");
    // Picked with Holes (the clicks on each hole's wall), small hole first: the small one is not
    // bored to the big one's size.
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 60, "width": 30, "height": 10, "body_name": "Part"}));
    run(&mut s, "solid.hole", json!({"position": [15, 15, 10], "diameter": 8, "depth": 10}));
    run(&mut s, "solid.hole", json!({"position": [40, 15, 10], "diameter": 16, "depth": 10}));
    let setup = run(&mut s, "cam.setup.create", json!({}))["id"].as_u64().unwrap();
    let tool = run(&mut s, "cam.tool.add", json!({"name": "4 mm", "kind": "flat", "diameter": 4, "flute_length": 20}))["id"].as_u64().unwrap();
    run(
        &mut s,
        "cam.operation.add",
        json!({"setup": setup, "type": "bore", "tool": tool, "geometry": {"source": "holes", "points": [[19, 15, 5], [48, 15, 5]]}}),
    );
    run(&mut s, "cam.generate", json!({"setup": setup}));
    let sim = run(&mut s, "cam.simulate", json!({"setup": setup}));
    assert!(!sim.to_string().contains("below the model"), "holes picked one by one keep their own sizes: {sim}");
}

/// A 96 x 64 x 12 plate with a round pocket `pocket` across, 4 deep, in the middle and four
/// 6.8 mm holes, in stock of its own size: a 4 mm end mill for the pocket, a drill for the holes.
fn plate() -> (Session, u64) {
    let mut s = Session::default();
    run(&mut s, "parameters.change", json!({"name": "pocket", "expression": "32 mm"}));
    run(&mut s, "solid.box", json!({"length": 96, "width": 64, "height": 12, "body_name": "Plate"}));
    run(&mut s, "solid.cylinder", json!({"diameter": "pocket", "height": 4, "base": [48, 32, 8], "operation": "cut", "targets": ["Plate"]}));
    for (x, y) in [(12, 12), (84, 12), (12, 52), (84, 52)] {
        run(&mut s, "solid.cylinder", json!({"diameter": 6.8, "height": 14, "base": [x, y, -1], "operation": "cut", "targets": ["Plate"]}));
    }
    let mill = add_flat(&mut s, 4.0);
    let drill = run(&mut s, "cam.tool.add", json!({"name": "6.8 drill", "kind": "drill", "diameter": 6.8, "flute_length": 40, "overall_length": 70}))
        ["id"]
        .as_u64()
        .unwrap();
    let setup =
        run(&mut s, "cam.setup.create", json!({"machine": TEST_MILL.clone(), "stock": {"mode": "fixed_box", "min": [0, 0, 0], "max": [96, 64, 12]}}))
            ["id"]
            .as_u64()
            .unwrap();
    run(
        &mut s,
        "cam.operation.pocket2d",
        json!({"setup": setup, "tool": mill, "stepover": 1.5, "stepdown": 2, "geometry": {"source": "faces", "points": [[48, 32, 8]]}}),
    );
    run(
        &mut s,
        "cam.operation.drill",
        json!({"setup": setup, "tool": drill, "break_through": 0.5, "geometry": {"source": "holes", "points": [[15.4, 12, 6], [87.4, 12, 6], [15.4, 52, 6], [87.4, 52, 6]]}}),
    );
    (s, setup)
}

#[test]
fn a_finish_after_roughing_that_left_stock_ramps_in_and_can_be_posted() {
    // 0.5 mm is left on a flat top, then finished with a 6 mm bull nose that does not cut at its
    // centre: each pass starts on the part, where it used to plunge.
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 50, "width": 40, "height": 10, "body_name": "Part"}));
    let mill = add_flat(&mut s, 6.0);
    let bull = run(
        &mut s,
        "cam.tool.add",
        json!({"name": "bull", "kind": "bull", "diameter": 6, "corner_radius": 1, "flute_length": 20, "overall_length": 50}),
    )["id"]
        .as_u64()
        .unwrap();
    let setup =
        run(&mut s, "cam.setup.create", json!({"machine": TEST_MILL.clone(), "stock": {"mode": "fixed_box", "min": [0, 0, 0], "max": [50, 40, 12]}}))
            ["id"]
            .as_u64()
            .unwrap();
    run(
        &mut s,
        "cam.operation.add",
        json!({"setup": setup, "type": "pocket3d", "tool": mill, "stepover": 3, "stepdown": 2, "stock_to_leave_axial": 0.5, "heights": {"bottom": 9}}),
    );
    let finish = run(
        &mut s,
        "cam.operation.add",
        json!({"setup": setup, "type": "parallel", "tool": bull, "stepover": 3, "heights": {"bottom": 9}, "boundary": {"source": "stock", "containment": "inside"}}),
    )["id"]
        .as_u64()
        .unwrap();
    let g = run(&mut s, "cam.generate", json!({}));
    let notice = &g["setups"][0]["operations"][1]["notice"];
    assert!(!notice.to_string().contains("plunge_into_solid"), "{notice}");
    assert!(notice["values"]["entries_ramped"].as_u64().is_some_and(|n| n > 0), "{notice}");
    // Told to plunge, it is still an error.
    run(&mut s, "cam.operation.set", json!({"operation": finish, "linking": {"ramp": {"type": "plunge"}}}));
    let g = run(&mut s, "cam.generate", json!({}));
    assert!(g["setups"][0]["operations"][1]["notice"].to_string().contains("plunge_into_solid"), "{g}");
}

#[test]
fn a_tool_that_cannot_cut_at_its_centre_is_stopped_from_drilling_before_posting() {
    let (mut s, setup) = plate();
    let ops = s.doc.manufacture.setup(setup).unwrap().operations.clone();
    let (pocket, holes, mill, drill) = (ops[0].id, ops[1].id, ops[0].tool, ops[1].tool);
    let codes = |v: &Value| -> Vec<(String, String)> {
        let text = |x: &Value| x.as_str().unwrap_or("").to_string();
        v["issues"].as_array().into_iter().flatten().map(|i| (text(&i["severity"]), text(&i["code"]))).collect()
    };
    let of = |v: &Value, k: usize| codes(&v["setups"][0]["operations"][k]["notice"]);
    // A flat end mill may not until it is said; a drill may. The pocket is entered by a helix.
    let list = run(&mut s, "cam.tool.list", json!({}));
    assert_eq!((&list["tools"][0]["center_cutting"], &list["tools"][1]["center_cutting"]), (&json!(false), &json!(true)), "{list}");
    run(&mut s, "cam.generate", json!({}));
    assert_eq!(run(&mut s, "cam.post", json!({"setup": setup}))["verified"], "pass");
    // Told to plunge, it is an error, and nothing is posted.
    run(&mut s, "cam.operation.set", json!({"operation": pocket, "linking": {"ramp": {"type": "plunge"}}}));
    let g = run(&mut s, "cam.generate", json!({}));
    let error = |c: &str| ("error".to_string(), c.to_string());
    assert!(of(&g, 0).contains(&error("plunge_into_solid")), "{g}");
    let v = run(&mut s, "cam.verify", json!({}));
    assert_eq!(v["result"], "fail", "{v}");
    assert!(codes(&v["notice"]).contains(&error("plunge_into_solid")), "{v}");
    let e = fails(&mut s, "cam.post", json!({"setup": setup}));
    assert!(e.contains("does not cut at its centre"), "{e}");
    // With a tool that can, the same toolpath is what was asked for.
    run(&mut s, "cam.tool.set", json!({"tool": mill, "center_cutting": true}));
    let g = run(&mut s, "cam.generate", json!({}));
    assert!(!of(&g, 0).iter().any(|c| c.1 == "plunge_into_solid"), "{g}");
    assert_eq!(run(&mut s, "cam.post", json!({"setup": setup}))["verified"], "pass");
    // The holes drilled with a tool that cannot: no toolpath, and an error that says why.
    run(&mut s, "cam.tool.set", json!({"tool": drill, "center_cutting": false}));
    let g = run(&mut s, "cam.generate", json!({}));
    assert!(of(&g, 1).contains(&error("not_center_cutting")), "{g}");
    assert!(s.cam.operations[&holes].toolpath.is_empty());
    assert_eq!(run(&mut s, "cam.verify", json!({}))["result"], "fail");
    // Another kind of tool starts over, unless it is said again.
    let t = run(&mut s, "cam.tool.set", json!({"tool": mill, "kind": "bull", "corner_radius": 0.5}));
    assert_eq!(t["center_cutting"], false, "{t}");
    let t = run(&mut s, "cam.tool.set", json!({"tool": mill, "kind": "flat", "center_cutting": true}));
    assert_eq!(t["center_cutting"], true, "{t}");
    fails(&mut s, "cam.tool.set", json!({"tool": mill, "center_cutting": "yes"}));
}

#[test]
fn a_pocket_made_larger_after_its_toolpath_is_caught_before_posting() {
    let (mut s, setup) = plate();
    // Nothing generated yet: not a pass, and nothing to post.
    assert_eq!(run(&mut s, "cam.verify", json!({}))["result"], "out_of_date");
    run(&mut s, "cam.generate", json!({}));
    let v = run(&mut s, "cam.verify", json!({}));
    assert_eq!((&v["result"], &v["region_count"]), (&json!("pass"), &json!(0)), "{v}");
    assert!(super::cam_verify::shown(&s).is_some_and(|c| c.patches.is_empty()), "the part is coloured, nothing on it off");
    // A drill that stops with its tip at the bottom leaves its cone in the hole.
    let holes = s.doc.manufacture.setup(setup).unwrap().operations[1].id;
    run(&mut s, "cam.operation.set", json!({"operation": holes, "break_through": 0}));
    run(&mut s, "cam.generate", json!({}));
    let v = run(&mut s, "cam.verify", json!({}));
    assert_eq!(
        (&v["result"], &v["regions"][0]["finding"], &v["regions"][0]["operation"]),
        (&json!("fail"), &json!("cut_short"), &json!(holes)),
        "{v}"
    );
    run(&mut s, "cam.operation.set", json!({"operation": holes, "break_through": 0.5}));
    run(&mut s, "cam.generate", json!({}));
    let post = run(&mut s, "cam.post", json!({"setup": setup}));
    assert_eq!(post["verified"], "pass", "{}", post["notice"]);
    // 32 to 44 mm: the toolpath still cuts the old pocket, 6 mm short all round.
    run(&mut s, "parameters.change", json!({"name": "pocket", "expression": "44 mm"}));
    assert!(super::cam_verify::shown(&s).is_none(), "the old colours went with the old part");
    let v = run(&mut s, "cam.verify", json!({}));
    assert_eq!((&v["result"], v["stale"].as_array().map(Vec::len)), (&json!("out_of_date"), Some(2)), "{v}");
    let ring = &v["regions"][0];
    assert_eq!((&ring["finding"], &ring["wrong"]), (&json!("untouched"), &json!(true)), "{v}");
    // The ring's floor, pi (22^2 - 16^2), and the wall the tool never reached, pi 44 x 4.
    let area = ring["area_mm2"].as_f64().unwrap();
    assert!((area - (716.3 + 552.9)).abs() < 40.0, "{ring}");
    assert!((ring["deviation_mm"].as_f64().unwrap() - 4.0).abs() < 0.1, "4 mm down to it, less than the 6 across: {ring}");
    // Refused, with nothing written, until it is said to be all right.
    let file = std::env::temp_dir().join(format!("solidcraft_cam_verify_{}.nc", std::process::id()));
    let path = file.to_string_lossy().to_string();
    let e = fails(&mut s, "cam.post", json!({"setup": setup, "path": path}));
    assert!(e.contains("unverified") && e.contains("allow_unverified") && e.contains("changed since"), "{e}");
    assert!(!file.exists());
    let post = run(&mut s, "cam.post", json!({"setup": setup, "allow_unverified": true}));
    assert!(post["notice"]["issues"].as_array().unwrap().iter().any(|i| i["code"] == "unverified"), "{}", post["notice"]);
    // Generated again, it is right again.
    run(&mut s, "cam.generate", json!({}));
    assert_eq!(run(&mut s, "cam.verify", json!({}))["result"], "pass");
    assert_eq!(run(&mut s, "cam.post", json!({"setup": setup}))["verified"], "pass");
    // Hiding the simulation clears the colours.
    run(&mut s, "cam.simulate.hide", json!({}));
    assert!(super::cam_verify::shown(&s).is_none());
}

#[test]
fn a_verified_part_says_what_was_left_on_purpose_and_what_was_not_checked() {
    let (mut s, setup) = plate();
    let pocket = s.doc.manufacture.setup(setup).unwrap().operations[0].id;
    // Stock left on purpose is no failure. The tools have no holder: said, not passed over.
    run(&mut s, "cam.operation.set", json!({"operation": pocket, "stock_to_leave_axial": 0.3}));
    run(&mut s, "cam.generate", json!({}));
    let v = run(&mut s, "cam.verify", json!({}));
    assert_eq!(v["result"], "pass", "{v}");
    assert!(v["regions"].as_array().unwrap().iter().any(|r| r["finding"] == "stock_to_leave" && r["wrong"] == false), "{v}");
    let codes =
        |v: &Value| -> Vec<String> { v["notice"]["issues"].as_array().unwrap().iter().map(|i| i["code"].as_str().unwrap().to_string()).collect() };
    assert!(codes(&v).contains(&"holder_not_checked".to_string()), "{v}");
    // A toolpath for the wrong pocket, up to date but wrong: a circle of 32 in a pocket of 44.
    run(&mut s, "parameters.change", json!({"name": "pocket", "expression": "44 mm"}));
    let circle: Vec<[f64; 2]> =
        (0..128).map(|k| f64::from(k) * std::f64::consts::TAU / 128.0).map(|a| [48.0 + 16.0 * a.cos(), 32.0 + 16.0 * a.sin()]).collect();
    run(
        &mut s,
        "cam.operation.set",
        json!({"operation": pocket, "stock_to_leave_axial": 0, "geometry": {"source": "loops", "loops": [circle]}, "heights": {"bottom": {"from": "model_top", "offset": -4}}}),
    );
    run(&mut s, "cam.generate", json!({}));
    let v = run(&mut s, "cam.verify", json!({}));
    assert_eq!((&v["result"], &v["regions"][0]["finding"]), (&json!("fail"), &json!("untouched")), "{v}");
    let e = fails(&mut s, "cam.post", json!({"setup": setup}));
    assert!(e.contains("fail") && e.contains("no tool has been"), "{e}");
    // A second setup of its own stock is not taken for the same workpiece.
    run(&mut s, "cam.setup.create", json!({"name": "Other", "stock": {"mode": "relative_box"}}));
    let v = run(&mut s, "cam.verify", json!({"setup": setup, "show": false}));
    assert!(codes(&v).contains(&"setups_left_out".to_string()), "{v}");
    for bad in [json!({"tolerance": 0}), json!({"cell": 99}), json!({"min_area": "x"}), json!({"setup": 999})] {
        fails(&mut s, "cam.verify", bad);
    }
}

#[test]
fn the_undercut_warning_leaves_ordinary_parts_alone() {
    let hidden = |s: &mut Session| {
        let setup = run(s, "cam.setup.create", json!({"name": "Top"}))["id"].clone();
        let sim = run(s, "cam.simulate", json!({"setup": setup}));
        let warned = sim["notice"]["issues"].as_array().is_some_and(|l| l.iter().any(|i| i["code"] == "undercut"));
        (sim["notice"]["values"]["hidden_area_mm2"].as_f64().unwrap_or(0.0), warned)
    };
    // A plate with a round boss, a bore through it, a fillet on top and one at the foot.
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 60, "width": 60, "height": 8, "corner": [-30, -30, 0], "body_name": "Part"}));
    run(&mut s, "solid.cylinder", json!({"diameter": 22, "height": 20, "base": [0, 0, 8], "operation": "join", "targets": ["Part"]}));
    run(&mut s, "solid.cylinder", json!({"diameter": 8, "height": 40, "base": [0, 0, -5], "operation": "cut", "targets": ["Part"]}));
    run(&mut s, "solid.fillet", json!({"edges": [[11, 0, 28]], "radius": 2, "body": "Part"}));
    run(&mut s, "solid.fillet", json!({"edges": [[11, 0, 8]], "radius": 3, "body": "Part"}));
    let boss = hidden(&mut s);
    // A shaft lying on its side: hidden only below its widest line, which faces down.
    let mut s = Session::default();
    run(&mut s, "solid.cylinder", json!({"diameter": 40, "height": 80, "axis": [1, 0, 0], "body_name": "Shaft"}));
    let shaft = hidden(&mut s);
    // Two boxes stacked as separate bodies: the face they share is inside the part.
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 40, "height": 10, "body_name": "Low"}));
    run(&mut s, "solid.box", json!({"length": 20, "width": 20, "height": 10, "corner": [10, 10, 10], "operation": "new", "body_name": "High"}));
    let stacked = hidden(&mut s);
    // A hole through from the side: its lower half is hidden.
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 30, "height": 20, "body_name": "Block"}));
    run(
        &mut s,
        "solid.cylinder",
        json!({"diameter": 8, "height": 50, "base": [-5, 15, 10], "axis": [1, 0, 0], "operation": "cut", "targets": ["Block"]}),
    );
    let drilled = hidden(&mut s);
    let all = format!("boss {boss:?}, shaft {shaft:?}, stacked {stacked:?}, drilled {drilled:?}");
    for (area, warned) in [boss, shaft, stacked] {
        assert!(area < 1.0 && !warned, "{all}");
    }
    assert!((drilled.0 - std::f64::consts::PI * 4.0 * 40.0).abs() < 60.0 && drilled.1, "{all}");
}

#[test]
fn an_undercut_warning_allows_for_a_tilted_operation_in_the_setup() {
    // A slot in the front of a block, 10 mm deep, its floor out of reach from above.
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 30, "height": 20, "body_name": "Block"}));
    run(&mut s, "solid.box", json!({"length": 60, "width": 20, "height": 7, "corner": [-10, -10, 6], "operation": "cut", "targets": ["Block"]}));
    let tool = add_flat(&mut s, 6.0);
    let setup = run(
        &mut s,
        "cam.setup.create",
        json!({"name": "Top", "machine": {"preset": "trunnion_ac", "work_area": [500, 400, 300], "spindle_rpm_max": 20000}}),
    )["id"]
        .clone();
    let undercut = |s: &mut Session| {
        let sim = run(s, "cam.simulate", json!({"setup": setup}));
        let issues = sim["notice"]["issues"].as_array().cloned().unwrap_or_default();
        issues.iter().find(|i| i["code"] == "undercut").map(|i| i["severity"].as_str().unwrap_or("").to_string())
    };
    assert_eq!(undercut(&mut s).as_deref(), Some("warning"));
    // The slot milled from the front, in the same setup.
    run(
        &mut s,
        "cam.operation.add",
        json!({"setup": setup, "type": "pocket2d", "tool": tool, "orientation": {"origin": [0, 0, 0], "z": [0, -1, 0], "x": [1, 0, 0]},
            "geometry": {"source": "loops", "loops": [[[-5, 6], [45, 6], [45, 13], [-5, 13]]]},
            "heights": {"bottom": {"from": "model_top", "offset": -10}}}),
    );
    let g = run(&mut s, "cam.generate", json!({"setup": setup}));
    assert_ne!(g["setups"][0]["operations"][0]["status"], "error", "{g}");
    assert_eq!(undercut(&mut s).as_deref(), Some("info"));
}
