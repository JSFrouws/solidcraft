//! Tests of the CAM algorithms against analytic values.

use solidcore_record::{Vec2, Vec3};
use solidcraft_geom::prelude::*;
use solidcraft_geom::{Aabb3, Mesh};

use crate::dropcutter::DropMesh;
use crate::frame::Frame;
use crate::heightmap::HeightMap;
use crate::linking::{Heights, ResolvedHeights};
use crate::machine::{Kinematics, Machine, forward_axis, inverse_angles, post_kinematics};
use crate::offset::{inward_family, offset_set};
use crate::ops::{Context, OpKind, ResolvedGeometry, generate};
use crate::polyline::{self, rect};
use crate::post::{Post, PostOperation, post_program};
use crate::setup::{Geometry, Operation, StockShape};
use crate::simulate::{CutAllowance, SimOperation, Simulator, StockMap, model_map, simulate};
use crate::tool::{Tool, ToolKind};
use crate::toolpath::{Move, MoveKind, Toolpath};
use crate::verify::{Finding, VerifyOp, VerifyReport, verify};

fn close(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

/// A closed box mesh from `min` to `max` (outward normals).
fn box_mesh(min: Vec3, max: Vec3) -> Mesh {
    let p = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    let v = [
        p(min.x, min.y, min.z),
        p(max.x, min.y, min.z),
        p(max.x, max.y, min.z),
        p(min.x, max.y, min.z),
        p(min.x, min.y, max.z),
        p(max.x, min.y, max.z),
        p(max.x, max.y, max.z),
        p(min.x, max.y, max.z),
    ];
    let tris: Vec<[u32; 3]> = vec![
        [0, 2, 1],
        [0, 3, 2], // bottom
        [4, 5, 6],
        [4, 6, 7], // top
        [0, 1, 5],
        [0, 5, 4], // front
        [1, 2, 6],
        [1, 6, 5], // right
        [2, 3, 7],
        [2, 7, 6], // back
        [3, 0, 4],
        [3, 4, 7], // left
    ];
    Mesh { positions: v.to_vec(), normals: vec![Vec3::new(0.0, 0.0, 1.0); 8], triangles: tris, ..Default::default() }
}

/// A UV sphere.
fn sphere_mesh(c: Vec3, r: f64, n: usize) -> Mesh {
    let mut pos = Vec::new();
    let mut tris = Vec::new();
    for i in 0..=n {
        let phi = std::f64::consts::PI * i as f64 / n as f64;
        for j in 0..n {
            let th = std::f64::consts::TAU * j as f64 / n as f64;
            pos.push(c + Vec3::new(phi.sin() * th.cos(), phi.sin() * th.sin(), phi.cos()) * r);
        }
    }
    let idx = |i: usize, j: usize| (i * n + (j % n)) as u32;
    for i in 0..n {
        for j in 0..n {
            tris.push([idx(i, j), idx(i + 1, j), idx(i + 1, j + 1)]);
            tris.push([idx(i, j), idx(i + 1, j + 1), idx(i, j + 1)]);
        }
    }
    Mesh { positions: pos, normals: Vec::new(), triangles: tris, ..Default::default() }
}

/// A bumpy height field: `n` x `n` quads over `size` mm, vertices jittered in x and y and set
/// at random heights (a seeded generator), so the tool rests on vertices and edges as often as
/// on facets.
fn terrain_mesh(n: usize, size: f64, seed: u64) -> Mesh {
    let mut s = seed;
    let mut rnd = || {
        s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (s >> 11) as f64 / (1u64 << 53) as f64
    };
    let step = size / n as f64;
    let mut pos = Vec::new();
    for j in 0..=n {
        for i in 0..=n {
            let jx = if i == 0 || i == n { 0.0 } else { (rnd() - 0.5) * 0.6 * step };
            let jy = if j == 0 || j == n { 0.0 } else { (rnd() - 0.5) * 0.6 * step };
            pos.push(Vec3::new(i as f64 * step + jx - size * 0.5, j as f64 * step + jy - size * 0.5, rnd() * 3.0));
        }
    }
    let idx = |i: usize, j: usize| (j * (n + 1) + i) as u32;
    let mut tris = Vec::new();
    for j in 0..n {
        for i in 0..n {
            tris.push([idx(i, j), idx(i + 1, j), idx(i + 1, j + 1)]);
            tris.push([idx(i, j), idx(i + 1, j + 1), idx(i, j + 1)]);
        }
    }
    Mesh { positions: pos, normals: Vec::new(), triangles: tris, ..Default::default() }
}

fn flat(d: f64) -> Tool {
    Tool::new(1, "flat", ToolKind::FlatEnd, d)
}

fn ball(d: f64) -> Tool {
    Tool::new(2, "ball", ToolKind::BallEnd, d)
}

#[test]
fn the_pruning_bound_never_falls_below_a_contact() {
    // The drop cutter skips a triangle whose bound (its top less the tool profile at its
    // nearest point) cannot beat the best contact so far. The contacts are computed another
    // way and can come out a few units in the last place above the bound (a bull nose on a
    // sphere does): never by as much as the slack the pruning allows.
    let bull = Tool::new(3, "bull", ToolKind::BullNose { corner_radius: 2.0 }, 8.0);
    for (name, mesh) in [("sphere", sphere_mesh(Vec3::new(0.37, -0.21, 1.3), 11.7, 48)), ("terrain", terrain_mesh(20, 40.0, 3))] {
        let mesh = DropMesh::new(&mesh);
        for tool in [ball(6.0), bull.clone(), flat(8.0)] {
            let mut worst = f64::NEG_INFINITY;
            for i in 0..50 {
                for j in 0..50 {
                    let xy = Vec2::new(-22.0 + 44.0 * (i as f64 + 0.37) / 50.0, -22.0 + 44.0 * (j as f64 + 0.61) / 50.0);
                    worst = worst.max(mesh.bound_excess(&tool, xy));
                }
            }
            assert!(worst <= crate::dropcutter::PRUNE_SLACK * 1e-3, "{name} {}: a contact {worst:e} mm above its bound", tool.name);
        }
    }
}

#[test]
fn pruned_drop_matches_the_unpruned_one_bit_for_bit() {
    // Over a sphere on a box (curved faces, flat tops, near-ties everywhere), with a ball, a
    // bull nose and a flat end mill, straight down and in a tilted frame, the pruned drop finds
    // the very contact the full search finds: same height to the bit, same triangle.
    let mut mesh = sphere_mesh(Vec3::new(0.37, -0.21, 4.0), 12.0, 40);
    mesh.append(&box_mesh(Vec3::new(-25.0, -20.0, -10.0), Vec3::new(25.0, 20.0, 0.0)), 0);
    let mesh = DropMesh::new(&mesh);
    let bull = Tool::new(3, "bull", ToolKind::BullNose { corner_radius: 2.0 }, 8.0);
    let tilted = Frame::new(Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.3, -0.2, 1.0), Vec3::new(1.0, 0.0, 0.0)).unwrap();
    let n = 60;
    for tool in [ball(6.0), bull, flat(8.0)] {
        for frame in [Frame::IDENTITY, tilted] {
            let mut differ = 0;
            for i in 0..n {
                for j in 0..n {
                    let xy = Vec2::new(-30.0 + 60.0 * i as f64 / (n - 1) as f64, -25.0 + 50.0 * j as f64 / (n - 1) as f64);
                    let same = match (mesh.drop(&tool, &frame, xy, -40.0), mesh.drop_unpruned(&tool, &frame, xy, -40.0)) {
                        (None, None) => true,
                        (Some(a), Some(b)) => a.z.to_bits() == b.z.to_bits() && a.triangle == b.triangle,
                        _ => false,
                    };
                    differ += usize::from(!same);
                }
            }
            assert_eq!(differ, 0, "{}: {differ} of {} drops differ", tool.name, n * n);
        }
    }
}

#[test]
fn cut_many_matches_cutting_one_move_at_a_time() {
    // Moves of all kinds (short ramps, long passes, plunges, partly off the stock), cut in one
    // parallel batch, give the very same heights as cutting them in order.
    let shape = StockShape::Box { min: Vec3::new(0.0, 0.0, -20.0), max: Vec3::new(60.0, 45.0, 0.0) };
    let mut seed = 12345u64;
    let mut rnd = |lo: f64, hi: f64| {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        lo + (hi - lo) * ((seed >> 11) as f64 / (1u64 << 53) as f64)
    };
    let mut segs = Vec::new();
    for k in 0..3000 {
        let a = Vec3::new(rnd(-5.0, 65.0), rnd(-5.0, 50.0), rnd(-22.0, 2.0));
        let len = if k % 3 == 0 { 0.3 } else { 15.0 };
        let b = if k % 7 == 0 { Vec3::new(a.x, a.y, a.z - 3.0) } else { Vec3::new(a.x + rnd(-len, len), a.y + rnd(-len, len), a.z + rnd(-1.0, 1.0)) };
        segs.push((a, b));
    }
    for tool in [ball(6.0), flat(8.0)] {
        for with_floor in [false, true] {
            let mut one = StockMap::new(&shape, 0.25).unwrap();
            if with_floor {
                let f = HeightMap::from_fn(one.map.bounds(), 0.25, |p| -15.0 + 0.1 * p.x).unwrap();
                one.floor = Some(HeightMap {
                    origin: one.map.origin,
                    cell: one.map.cell,
                    nx: one.map.nx,
                    ny: one.map.ny,
                    z: f.z[..one.map.z.len()].to_vec(),
                });
            }
            let mut many = one.clone();
            for (a, b) in &segs {
                one.cut(&tool, *a, *b);
            }
            many.cut_many(&tool, &segs);
            assert_eq!(one.map.z.len(), many.map.z.len());
            assert!(one.map.z.iter().zip(&many.map.z).all(|(x, y)| x.to_bits() == y.to_bits()), "{} floor {with_floor}", tool.name);
        }
    }
}

#[test]
fn rectangle_offsets_grow_and_shrink() {
    let r = rect(Vec2::new(0.0, 0.0), Vec2::new(40.0, 20.0));
    let grown = offset_set(std::slice::from_ref(&r), 5.0, 0.01).unwrap();
    assert_eq!(grown.len(), 1);
    // Area of a rounded rectangle: 50x30 minus the corners: 4·(25 - 25π/4).
    let want = 50.0 * 30.0 - 4.0 * (25.0 - 25.0 * std::f64::consts::FRAC_PI_4);
    assert!(close(polyline::set_area(&grown), want, 1.0), "{} vs {want}", polyline::set_area(&grown));
    let shrunk = offset_set(std::slice::from_ref(&r), -5.0, 0.01).unwrap();
    assert_eq!(shrunk.len(), 1);
    assert!(close(polyline::set_area(&shrunk), 30.0 * 10.0, 0.05), "{}", polyline::set_area(&shrunk));
    // Shrinking past the half-width leaves nothing.
    assert!(offset_set(&[r], -10.5, 0.01).unwrap().is_empty());
}

/// A closed prism for the outline tests: the convex `section` in (x, y), from `z0` to `z1`.
fn upright(section: &[Vec2], z0: f64, z1: f64) -> Mesh {
    let n = section.len();
    let mut m = Mesh::default();
    for z in [z0, z1] {
        m.positions.extend(section.iter().map(|p| Vec3::new(p.x, p.y, z)));
    }
    for i in 0..n {
        let j = (i + 1) % n;
        let (a, b, c, d) = (i as u32, j as u32, (n + j) as u32, (n + i) as u32);
        m.triangles.push([a, b, c]);
        m.triangles.push([a, c, d]);
    }
    for i in 1..n.saturating_sub(1) {
        m.triangles.push([0, (i + 1) as u32, i as u32]);
        m.triangles.push([n as u32, (n + i) as u32, (n + i + 1) as u32]);
    }
    m
}

/// The triangles of all `meshes` in one, for the outline tests.
fn together(meshes: Vec<Mesh>) -> Mesh {
    let mut out = Mesh::default();
    for m in meshes {
        let base = out.positions.len() as u32;
        out.positions.extend(m.positions);
        out.triangles.extend(m.triangles.iter().map(|t| [t[0] + base, t[1] + base, t[2] + base]));
    }
    out
}

#[test]
fn the_outline_of_a_part_follows_its_edges_not_the_steps_of_a_grid() {
    // A 300 mm kite with no edge along the grid, which is read 0.3 mm coarse at this size. The
    // outline ran in steps of a cell along each edge, and Scallop's outer passes sawed 0.1 to
    // 0.2 mm from side to side with it, the machine braking at every step.
    let kite = vec![Vec2::new(0.0, 20.0), Vec2::new(170.0, 0.0), Vec2::new(300.0, 45.0), Vec2::new(120.0, 70.0)];
    let outline = crate::boundary::silhouette(&DropMesh::new(&upright(&kite, 0.0, 10.0)), 0.003).unwrap();
    assert_eq!(outline.len(), 1);
    let off = outline[0].iter().map(|p| polyline::distance_to_set(std::slice::from_ref(&kite), *p)).fold(0.0, f64::max);
    assert!(off < 0.01, "a point of the outline is {off:.3} mm off the edge");
    assert!(close(polyline::set_area(&outline), polyline::signed_area(&kite).abs(), 1.0), "{}", polyline::set_area(&outline));
    // Straight edges come out as straight lines: a point at each corner and few more.
    assert!(outline[0].len() < 40, "{} points", outline[0].len());
}

#[test]
fn the_outline_keeps_a_fin_under_a_millimetre_wide_wherever_it_sits_on_a_three_metre_bar() {
    // A 3 m bar with a fin 0.6 mm wide standing 0.8 mm out of its side. Read on a grid (2.5 mm
    // coarse at this size) the fin fell between the samples at most places along the bar, and
    // no pass ran round it.
    for k in 0..12 {
        let x = 700.0 + k as f64 * 0.37;
        let bar = box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(3000.0, 40.0, 20.0));
        let fin = box_mesh(Vec3::new(x, 40.0, 0.0), Vec3::new(x + 0.6, 40.8, 12.0));
        let outline = crate::boundary::silhouette(&DropMesh::new(&together(vec![bar, fin])), 0.003).unwrap();
        assert_eq!(outline.len(), 1, "fin at {x}");
        let area = polyline::set_area(&outline);
        assert!(close(area, 3000.0 * 40.0 + 0.6 * 0.8, 0.02), "fin at {x}: outline of {area:.3} mm²");
        for corner in [Vec2::new(x, 40.8), Vec2::new(x + 0.6, 40.8)] {
            let d = outline[0].iter().map(|p| p.dist(corner)).fold(f64::INFINITY, f64::min);
            assert!(d < 0.01, "fin at {x}: its corner is {d:.3} mm from the outline's nearest point");
        }
    }
}

#[test]
fn a_coarse_tolerance_still_gets_the_outline_of_the_mesh_itself() {
    // The same fin and kite with a roughing tolerance. The outline read on a grid, which the
    // traced one is checked against, was then only as near the edge as the tolerance, the check
    // stayed as strict, and every part got the grid's outline: the fin gone, and the kite's
    // sides in steps. (The bar lies at an angle: along an axis the grid is near by luck.)
    let turned = |x0: f64, y0: f64, x1: f64, y1: f64, top: f64| {
        let at = |x: f64, y: f64| Vec2::new(x * 0.96 - y * 0.28, x * 0.28 + y * 0.96);
        upright(&[at(x0, y0), at(x1, y0), at(x1, y1), at(x0, y1)], 0.0, top)
    };
    let kite = vec![Vec2::new(0.0, 20.0), Vec2::new(170.0, 0.0), Vec2::new(300.0, 45.0), Vec2::new(120.0, 70.0)];
    for tol in [0.05, 0.1, 0.2] {
        for k in 0..6 {
            let x = 700.0 + k as f64 * 0.37;
            let parts = vec![turned(0.0, 0.0, 3000.0, 40.0, 20.0), turned(x, 40.0, x + 0.6, 40.8, 12.0)];
            let outline = crate::boundary::silhouette(&DropMesh::new(&together(parts)), tol).unwrap();
            let area = polyline::set_area(&outline);
            assert!(close(area, 3000.0 * 40.0 + 0.6 * 0.8, 0.02), "tolerance {tol}, fin at {x}: outline of {area:.3} mm²");
        }
        let outline = crate::boundary::silhouette(&DropMesh::new(&upright(&kite, 0.0, 10.0)), tol).unwrap();
        assert_eq!(outline.len(), 1);
        assert_eq!(outline[0].len(), 4, "tolerance {tol}: the kite has {} corners", outline[0].len());
        assert!(close(polyline::set_area(&outline), polyline::signed_area(&kite).abs(), 0.01), "tolerance {tol}: {}", polyline::set_area(&outline));
    }
}

#[test]
fn the_outline_follows_a_wavy_side_of_a_long_part() {
    // A 1.2 m part whose side waves 1 mm in and out every 4 mm. Read on a grid (1 mm coarse at
    // this size) the outline cut straight across the waves between one sample and the next.
    let wave = |x: f64| 30.0 + (x * std::f64::consts::TAU / 4.0).sin();
    let n = 4800;
    let mut m = Mesh::default();
    for i in 0..=n {
        let x = 1200.0 * i as f64 / n as f64;
        m.positions.push(Vec3::new(x, 0.0, 5.0));
        m.positions.push(Vec3::new(x, wave(x), 5.0));
    }
    for i in 0..n as u32 {
        m.triangles.push([2 * i, 2 * i + 2, 2 * i + 3]);
        m.triangles.push([2 * i, 2 * i + 3, 2 * i + 1]);
    }
    let outline = crate::boundary::silhouette(&DropMesh::new(&m), 0.003).unwrap();
    assert_eq!(outline.len(), 1);
    let off = (0..=n)
        .map(|i| {
            let x = 1200.0 * i as f64 / n as f64;
            polyline::distance_to_set(&outline, Vec2::new(x, wave(x)))
        })
        .fold(0.0, f64::max);
    assert!(off < 0.01, "the outline runs {off:.3} mm off the wavy side");
}

#[test]
fn the_outline_of_a_part_with_an_overhang_is_that_of_both_together() {
    // A slab with a wider cap standing over it crosswise: seen from above, a plus sign. The
    // edges of the two cross; the pieces of each under or over the other are no outline.
    let slab = box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(40.0, 10.0, 5.0));
    let stem = box_mesh(Vec3::new(18.0, 3.0, 5.0), Vec3::new(22.0, 7.0, 20.0));
    let cap = box_mesh(Vec3::new(10.0, -5.0, 20.0), Vec3::new(30.0, 15.0, 25.0));
    let outline = crate::boundary::silhouette(&DropMesh::new(&together(vec![slab, stem, cap])), 0.003).unwrap();
    assert_eq!(outline.len(), 1);
    assert_eq!(outline[0].len(), 12, "{:?}", outline[0]);
    assert!(close(polyline::set_area(&outline), 40.0 * 10.0 + 20.0 * 20.0 - 20.0 * 10.0, 1e-6), "{}", polyline::set_area(&outline));
}

/// A waisted bar with a trough along its top, meshed the way a kernel meshes a real part, and
/// worse: 21 patches of the top each with their own division and their own points along the
/// lines where they meet (so no edge of one is an edge of its neighbour, and points of one lie
/// part way along the edges of the other), every point a few microns out of place (so the
/// patches gap and overlap by as much), a wall that leans a hair out and in by turns, a skirt
/// 0.02 mm wide of quads that share no points, a triangle of no area and one laid twice. With
/// it, the outline it should give: the skirt's foot on one side, the top's edge on the other.
/// The part is turned by `turn` about its corner and that corner put at `at`.
fn badly_meshed_part(at: Vec2, turn: f64, seed: u64) -> (Mesh, Vec<Vec2>) {
    let noise = |k: usize| -> f64 {
        let mut h = (k as u64 + seed * 1_000_003).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0xD1B5_4A32_D192_ED03;
        h ^= h >> 29;
        h = h.wrapping_mul(0xBF58_476D_1CE4_E5B9);
        h ^= h >> 32;
        (h % 2001) as f64 / 1000.0 - 1.0
    };
    let sag = |x: f64| 6.0 * (x * std::f64::consts::PI / 200.0).sin();
    let (low, high) = (|x: f64| -38.0 + sag(x), |x: f64| 38.0 - sag(x));
    let mut m = Mesh::default();
    let mut serial = 0usize;
    let (sin, cos) = turn.sin_cos();
    let placed = move |x: f64, y: f64| at + Vec2::new(x * cos - y * sin, x * sin + y * cos);
    // A point of its own, a couple of microns from where it belongs.
    let mut put = |m: &mut Mesh, x: f64, y: f64, z: f64| -> u32 {
        serial += 2;
        let p = placed(x, y) + Vec2::new(2e-3 * noise(serial), 2e-3 * noise(serial + 1));
        m.positions.push(Vec3::new(p.x, p.y, z));
        (m.positions.len() - 1) as u32
    };
    let xs = [0.0, 23.0, 61.0, 88.0, 131.0, 150.0, 187.0, 200.0];
    let vs = [0.0, 0.31, 0.72, 1.0];
    for i in 0..xs.len() - 1 {
        for j in 0..vs.len() - 1 {
            let (nu, nv) = (12 + (i * 7 + j * 5) % 9, 3 + (i * 3 + j * 4) % 5);
            let mut grid = Vec::new();
            for b in 0..=nv {
                for a in 0..=nu {
                    let x = xs[i] + (xs[i + 1] - xs[i]) * a as f64 / nu as f64;
                    let v = vs[j] + (vs[j + 1] - vs[j]) * b as f64 / nv as f64;
                    grid.push(put(&mut m, x, low(x) + v * (high(x) - low(x)), 20.0 + 6.0 * (2.0 * v - 1.0).powi(2)));
                }
            }
            for b in 0..nv {
                for a in 0..nu {
                    let k = |a: usize, b: usize| grid[b * (nu + 1) + a];
                    m.triangles.push([k(a, b), k(a + 1, b), k(a + 1, b + 1)]);
                    m.triangles.push([k(a, b), k(a + 1, b + 1), k(a, b + 1)]);
                }
            }
        }
    }
    // The wall under the high side, its foot a micron and a half out or in by turns.
    for k in 0..53 {
        let (x0, x1) = (200.0 * k as f64 / 53.0, 200.0 * (k + 1) as f64 / 53.0);
        let lean = if k % 2 == 0 { 1.5e-3 } else { -1.5e-3 };
        let (b0, b1) = (put(&mut m, x0, high(x0) + lean, 0.0), put(&mut m, x1, high(x1) + lean, 0.0));
        let (t0, t1) = (put(&mut m, x0, high(x0), 26.0), put(&mut m, x1, high(x1), 26.0));
        m.triangles.extend([[b0, t1, b1], [b0, t0, t1]]);
    }
    // Under the low side a wall down to z = 2, and from there a skirt that stands 0.02 mm out.
    for k in 0..41 {
        let (x0, x1) = (200.0 * k as f64 / 41.0, 200.0 * (k + 1) as f64 / 41.0);
        let (b0, b1) = (put(&mut m, x0, low(x0), 2.0), put(&mut m, x1, low(x1), 2.0));
        let (t0, t1) = (put(&mut m, x0, low(x0), 26.0), put(&mut m, x1, low(x1), 26.0));
        m.triangles.extend([[b0, b1, t1], [b0, t1, t0]]);
    }
    for k in 0..67 {
        let (x0, x1) = (200.0 * k as f64 / 67.0, 200.0 * (k + 1) as f64 / 67.0);
        let (b0, b1) = (put(&mut m, x0, low(x0) - 0.02, 0.0), put(&mut m, x1, low(x1) - 0.02, 0.0));
        let (t0, t1) = (put(&mut m, x0, low(x0), 2.0), put(&mut m, x1, low(x1), 2.0));
        m.triangles.extend([[b0, b1, t1], [b0, t1, t0]]);
    }
    let first = m.triangles[0];
    m.triangles.push(first);
    m.triangles.push([first[0], first[0], first[1]]);
    let n = 4000;
    let foot = (0..=n).map(|i| 200.0 * i as f64 / n as f64).map(|x| placed(x, low(x) - 0.02));
    let edge = (0..=n).rev().map(|i| 200.0 * i as f64 / n as f64).map(|x| placed(x, high(x)));
    (m, foot.chain(edge).collect())
}

#[test]
fn the_outline_of_a_badly_meshed_part_is_still_that_of_the_part() {
    // Two such parts 2.5 m apart, so the grid is 2 mm coarse and cannot stand in. Followed edge
    // by edge, the outline ran into every gap between two patches and back out, millimetres
    // deep and microns wide, and round each quad of the skirt.
    // A fin between them, narrower than the grid sees: found only from the mesh's own edges.
    // And all of it again with the points elsewhere and the parts turned, so that no line of
    // either runs along an axis.
    for (seed, turn) in [(0, 0.0), (1, 0.3), (2, 1.27), (3, -2.1)] {
        let (a, edge_a) = badly_meshed_part(Vec2::new(0.0, 0.0), turn, seed);
        let (b, edge_b) = badly_meshed_part(Vec2::new(2500.0, 13.0), turn + 0.4, seed + 10);
        let fin = box_mesh(Vec3::new(1249.9, -5.0, 0.0), Vec3::new(1250.5, -4.2, 26.0));
        let outline = crate::boundary::silhouette(&DropMesh::new(&together(vec![a, b, fin])), 0.003).unwrap();
        assert_eq!(outline.len(), 3, "turned {turn}: {} loops", outline.len());
        let wanted = [edge_a, edge_b, rect(Vec2::new(1249.9, -5.0), Vec2::new(1250.5, -4.2))];
        let off = outline.iter().flatten().map(|p| polyline::distance_to_set(&wanted, *p)).fold(0.0, f64::max);
        assert!(off < 0.01, "turned {turn}: a point of the outline is {off:.4} mm off the part's edge");
        let missed = wanted.iter().flatten().map(|p| polyline::distance_to_set(&outline, *p)).fold(0.0, f64::max);
        assert!(missed < 0.01, "turned {turn}: the outline passes {missed:.4} mm from a point of the part's edge");
        let area: f64 = wanted.iter().map(|l| polyline::signed_area(l).abs()).sum();
        assert!(close(polyline::set_area(&outline), area, 1.0), "turned {turn}: {} against {area}", polyline::set_area(&outline));
        // The outline runs as smoothly as the part's sides: no more points than the mesh has
        // along them (some 240 a part), so no step into a gap and back.
        assert!(outline.iter().all(|l| l.len() < 700), "turned {turn}: {:?}", outline.iter().map(Vec::len).collect::<Vec<_>>());
    }
}

#[test]
fn the_outline_of_a_frame_leaves_out_the_hole_and_keeps_a_fin() {
    // Four bars laid as a frame 3 m long, each ending against the side of the next, and a fin
    // 0.6 mm wide on its outside: the outline is the frame's outside with the fin, not the hole.
    let bar = |x0: f64, y0: f64, x1: f64, y1: f64| box_mesh(Vec3::new(x0, y0, 0.0), Vec3::new(x1, y1, 10.0));
    let frame = vec![
        bar(0.0, 0.0, 3000.0, 20.0),
        bar(0.0, 80.0, 3000.0, 100.0),
        bar(0.0, 20.0, 20.0, 80.0),
        bar(2980.0, 20.0, 3000.0, 80.0),
        bar(1234.5, 100.0, 1235.1, 100.8),
    ];
    let outline = crate::boundary::silhouette(&DropMesh::new(&together(frame)), 0.003).unwrap();
    assert_eq!(outline.len(), 1);
    assert_eq!(outline[0].len(), 8, "{:?}", outline[0]);
    assert!(close(polyline::set_area(&outline), 3000.0 * 100.0 + 0.6 * 0.8, 1e-6), "{}", polyline::set_area(&outline));
}

#[test]
fn the_outline_at_a_height_follows_the_part_there_not_the_steps_of_a_grid() {
    // A kite-shaped tower on a 300 mm slab, and a cap that overhangs the slab. Between 8 and
    // 12 mm up the part is the tower; under 4 mm it is the slab; where the cap is, the part
    // counts from its top to its underside, so the cap's overhang (underside at 30) is out.
    let kite = vec![Vec2::new(40.0, 20.0), Vec2::new(170.0, 5.0), Vec2::new(280.0, 45.0), Vec2::new(120.0, 70.0)];
    let slab = box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(300.0, 80.0, 5.0));
    let cap = box_mesh(Vec3::new(290.0, 30.0, 30.0), Vec3::new(320.0, 50.0, 35.0));
    let mesh = DropMesh::new(&together(vec![slab, upright(&kite, 5.0, 20.0), cap]));
    let tower = crate::boundary::section(&mesh, 8.0, 12.0, 0.003).unwrap();
    let wanted = [kite.clone(), rect(Vec2::new(290.0, 30.0), Vec2::new(300.0, 50.0))];
    assert_eq!(tower.len(), 2, "{tower:?}");
    let off = tower.iter().flatten().map(|p| polyline::distance_to_set(&wanted, *p)).fold(0.0, f64::max);
    assert!(off < 0.01, "a point of the outline is {off:.3} mm off the tower's edge");
    assert_eq!(tower.iter().map(Vec::len).sum::<usize>(), 8, "{tower:?}");
    assert!(close(polyline::set_area(&tower), polyline::signed_area(&kite).abs() + 200.0, 1e-6), "{}", polyline::set_area(&tower));
    let foot = crate::boundary::section(&mesh, 0.0, 4.0, 0.003).unwrap();
    assert_eq!(foot.len(), 1);
    assert!(close(polyline::set_area(&foot), 300.0 * 80.0, 1e-6), "{}", polyline::set_area(&foot));
    // A sloping face is cut where it passes the height: a ball of 30 mm, from halfway up its
    // upper half, is a circle of 30 mm times the root of three quarters.
    let ball = DropMesh::new(&sphere_mesh(Vec3::new(0.0, 0.0, 0.0), 30.0, 96));
    let ring = crate::boundary::section(&ball, 14.99, 40.0, 0.003).unwrap();
    assert_eq!(ring.len(), 1);
    let off = ring[0].iter().map(|p| (p.len() - 30.0 * 0.75f64.sqrt()).abs()).fold(0.0, f64::max);
    assert!(off < 0.03, "a point of the ball's outline is {off:.3} mm off its circle");
}

/// A disc of 200 mm and, a metre and a half off, a cap over the height band 8 to 12 mm beside a
/// foot under it, which between them leave a gap `gap` wide at its middle and 10 mm long, closed
/// at both ends: material above the band on one side, below it on the other, none in it.
fn a_cap_beside_a_foot(gap: f64) -> Vec<Mesh> {
    let foot = |section: [Vec2; 4]| upright(&section, 0.0, 5.0);
    vec![
        upright(&(0..300).map(|i| Vec2::from_angle(i as f64 * std::f64::consts::TAU / 300.0) * 100.0).collect::<Vec<_>>(), 0.0, 20.0),
        box_mesh(Vec3::new(1480.0, 0.0, 15.0), Vec3::new(1500.0, 10.0, 20.0)),
        foot([Vec2::new(1500.0, 0.0), Vec2::new(1510.0, 0.0), Vec2::new(1510.0, 5.0), Vec2::new(1500.0 + gap, 5.0)]),
        foot([Vec2::new(1500.0 + gap, 5.0), Vec2::new(1510.0, 5.0), Vec2::new(1510.0, 10.0), Vec2::new(1500.0, 10.0)]),
    ]
}

#[test]
fn an_outline_round_nothing_is_left_out_and_a_real_one_as_small_is_kept() {
    // The gap's two sides pass within the join distance of both regions, so they were walked
    // round as a loop of their own, 10 mm long with nothing in it: 3 edges of some 300, under
    // the one in fifty that may be wrong. A fin and a rib as narrow as the gap, both real and
    // both far too small for the grid (1.4 mm coarse here), stay.
    let mut parts = a_cap_beside_a_foot(0.01);
    parts.push(box_mesh(Vec3::new(700.3, 0.0, 0.0), Vec3::new(700.9, 0.8, 20.0)));
    parts.push(box_mesh(Vec3::new(800.3, 0.0, 0.0), Vec3::new(800.312, 10.0, 20.0)));
    let outline = crate::boundary::section(&DropMesh::new(&together(parts)), 8.0, 12.0, 0.003).unwrap();
    let at = |x: f64| outline.iter().filter(|l| polyline::bounds(l).inflated(0.1).contains(Vec2::new(x, 0.4))).count();
    assert_eq!(at(1500.0), 0, "a loop round the gap, where the part is not");
    assert_eq!((at(0.0), at(700.6), at(800.306)), (1, 1, 1), "the disc, the fin and the rib");
    assert_eq!(outline.len(), 3);
}

#[test]
fn an_outline_read_on_a_grid_says_so() {
    use crate::boundary::{Containment, Plan, Source, outline, region};
    // Two blocks a hair apart: beside the edges that face each other the part is on both sides,
    // so the traced outline is not trusted.
    let blocks = [(0.0, 40.0), (40.01, 80.0)].map(|(x0, x1)| box_mesh(Vec3::new(x0, 0.0, 0.0), Vec3::new(x1, 40.0, 10.0)));
    let near = DropMesh::new(&together(blocks.to_vec()));
    let tool = flat(6.0);
    let notice_of = |part: &DropMesh, fixtures: Option<&DropMesh>, tol: f64| {
        let mut ctx = ctx_3d(&tool, part, heights(12.0, 0.0));
        ctx.tolerance = tol;
        ctx.fixtures = fixtures;
        ctx.boundary = Plan { fixtures_as_solids: false, ..Plan::fixed(Source::Part, Containment::Center) };
        let mut n = crate::notice::Notice::default();
        region(&ctx).unwrap().1.add_to(&mut n);
        n.issues.into_iter().filter(|i| i.code == "outline_grid").map(|i| i.message).collect::<Vec<_>>()
    };
    let said = notice_of(&near, None, 0.003);
    assert_eq!(said.len(), 1, "{said:?}");
    assert!(said[0].starts_with("the outline of the part was read on a grid of 0.0"), "{}", said[0]);
    // The same of the fixtures; and nothing of a part whose edges are followed, however coarse
    // the tolerance.
    let alone = DropMesh::new(&box_mesh(Vec3::new(-20.0, 0.0, 0.0), Vec3::new(20.0, 40.0, 10.0)));
    let said = notice_of(&alone, Some(&near), 0.003);
    assert!(said.len() == 1 && said[0].starts_with("the outline of the fixtures"), "{said:?}");
    for tol in [0.003, 0.05, 0.1, 0.2] {
        assert!(notice_of(&alone, None, tol).is_empty(), "tolerance {tol}");
    }
    // A loop that runs round a real block and then round the gap beside it is neither kept, with
    // the gap, nor left out, with the block.
    let mut parts = a_cap_beside_a_foot(0.01);
    parts.push(box_mesh(Vec3::new(1500.0, 10.0, 0.0), Vec3::new(1520.0, 30.0, 20.0)));
    let mixed = outline(&DropMesh::new(&together(parts)), Some((8.0, 12.0)), 0.003).unwrap();
    assert!(mixed.grid.is_some_and(|cell| cell > 1.0), "{:?}", mixed.grid);
    assert_eq!(mixed.loops.len(), 2, "the disc and the block");
}

#[test]
fn the_outline_of_the_rest_stock_follows_a_wall_of_the_part() {
    // Stock left 10 mm high over a 60 mm square, known on a grid of 0.5 mm, round a kite-shaped
    // boss as high as the stock. The stock ends at the boss's wall, which runs along no line of
    // the grid: the outline there is the wall, not the grid's steps along it.
    let kite = vec![Vec2::new(12.0, 20.0), Vec2::new(31.0, 9.0), Vec2::new(50.0, 33.0), Vec2::new(24.0, 49.0)];
    let mut bounds = solidcraft_geom::Aabb2::default();
    bounds.add(Vec2::new(-5.0, -5.0));
    bounds.add(Vec2::new(65.0, 65.0));
    let mut rest = HeightMap::new(bounds, 0.5, -20.0).unwrap();
    for j in 0..rest.ny {
        for i in 0..rest.nx {
            let p = rest.point(i, j);
            if p.x > 0.1 && p.x < 59.9 && p.y > 0.1 && p.y < 59.9 {
                rest.set(i, j, 10.0);
            }
        }
    }
    let part = DropMesh::new(&together(vec![box_mesh(Vec3::new(-5.0, -5.0, -3.0), Vec3::new(65.0, 65.0, 0.0)), upright(&kite, 0.0, 10.0)]));
    let outline = crate::boundary::rest_outline(&rest, &part, 0.003).unwrap();
    assert_eq!(outline.len(), 2, "{} loops", outline.len());
    let hole = outline.iter().find(|l| polyline::signed_area(l) < 0.0).unwrap();
    let off = hole.iter().map(|p| polyline::distance_to_set(std::slice::from_ref(&kite), *p)).fold(0.0, f64::max);
    assert!(off < 0.01, "a point of the outline is {off:.3} mm off the boss's wall");
    assert!(close(polyline::signed_area(hole).abs(), polyline::signed_area(&kite).abs(), 0.5), "{}", polyline::signed_area(hole));
}

#[test]
fn the_outline_of_the_rest_stock_is_as_fine_as_a_round_wall() {
    // The same stock round a round boss of 30 mm: the outline was put on the wall and then
    // thinned out to half a cell of the grid, which took it 0.08 mm off again.
    let ring = polyline::circle(Vec2::new(30.0, 30.0), 15.0, 0.0005);
    let mut bounds = solidcraft_geom::Aabb2::default();
    bounds.add(Vec2::new(-5.0, -5.0));
    bounds.add(Vec2::new(65.0, 65.0));
    let rest = HeightMap::from_fn(bounds, 0.5, |p| if p.x.min(p.y) > 0.1 && p.x.max(p.y) < 59.9 { 10.0 } else { -20.0 }).unwrap();
    let part = DropMesh::new(&together(vec![box_mesh(Vec3::new(-5.0, -5.0, -3.0), Vec3::new(65.0, 65.0, 0.0)), upright(&ring, 0.0, 10.0)]));
    let outline = crate::boundary::rest_outline(&rest, &part, 0.003).unwrap();
    assert_eq!(outline.len(), 2, "{} loops", outline.len());
    let hole = outline.iter().find(|l| polyline::signed_area(l) < 0.0).unwrap();
    let off = ring.iter().map(|p| polyline::distance_to_set(std::slice::from_ref(hole), *p)).fold(0.0, f64::max);
    assert!(off < 0.01, "the outline passes {off:.3} mm from the boss's wall");
    // No more points than one for every place the wall crosses a line of the grid.
    assert!(hole.len() < 250, "{} points", hole.len());
}

#[test]
fn a_boundary_less_a_keep_out_keeps_its_own_edges() {
    // A kite with a bite taken by a clamp's keep-out that lies across one of its edges at an
    // angle. Sampled on a grid, every edge of what was left ran in steps, the kite's too.
    let kite = vec![Vec2::new(0.0, 20.0), Vec2::new(170.0, 0.0), Vec2::new(300.0, 45.0), Vec2::new(120.0, 70.0)];
    let turned = |x: f64, y: f64| Vec2::new(150.0 + x * 0.8 - y * 0.6, 8.0 + x * 0.6 + y * 0.8);
    let clamp = vec![turned(-20.0, -15.0), turned(20.0, -15.0), turned(20.0, 15.0), turned(-20.0, 15.0)];
    let left = crate::boundary::subtract(std::slice::from_ref(&kite), std::slice::from_ref(&clamp), 0.003).unwrap().loops;
    assert_eq!(left.len(), 1);
    let bite = polyline::signed_area(&crate::boundary::clip_convex(&clamp, &kite)).abs();
    assert!(bite > 100.0, "{bite}");
    assert!(close(polyline::set_area(&left), polyline::signed_area(&kite).abs() - bite, 1e-6), "{}", polyline::set_area(&left));
    let edges = [kite.clone(), clamp.clone()];
    let off = left[0].iter().map(|p| polyline::distance_to_set(&edges, *p)).fold(0.0, f64::max);
    assert!(off < 1e-9, "a point of what is left is {off:e} mm off the edges it came from");
    assert_eq!(left[0].len(), 9, "{:?}", left[0]);

    // A keep-out wholly inside leaves a hole; one that lies wholly outside leaves all as it was.
    let plate = rect(Vec2::new(0.0, 0.0), Vec2::new(3000.0, 100.0));
    let holed =
        crate::boundary::subtract(std::slice::from_ref(&plate), &[rect(Vec2::new(1000.3, 40.2), Vec2::new(1000.9, 41.0))], 0.003).unwrap().loops;
    assert_eq!(holed.len(), 2);
    assert!(close(polyline::set_area(&holed), 3000.0 * 100.0 - 0.6 * 0.8, 1e-6), "{}", polyline::set_area(&holed));
    let same = crate::boundary::subtract(std::slice::from_ref(&kite), &[rect(Vec2::new(400.0, 0.0), Vec2::new(420.0, 20.0))], 0.003).unwrap().loops;
    assert_eq!(same, vec![kite.clone()]);

    // A keep-out that ends on the boundary's own edge, and one that takes the middle out of a
    // bar: the edges they share are no edge of what is left, and two pieces are two loops.
    let bar = rect(Vec2::new(0.0, 0.0), Vec2::new(40.0, 20.0));
    let end = crate::boundary::subtract(std::slice::from_ref(&bar), &[rect(Vec2::new(30.0, 0.0), Vec2::new(50.0, 20.0))], 0.003).unwrap().loops;
    assert_eq!(end.len(), 1);
    assert_eq!(end[0].len(), 4, "{:?}", end[0]);
    assert!(close(polyline::set_area(&end), 30.0 * 20.0, 1e-9), "{}", polyline::set_area(&end));
    let halves = crate::boundary::subtract(std::slice::from_ref(&bar), &[rect(Vec2::new(15.0, -5.0), Vec2::new(25.0, 25.0))], 0.003).unwrap().loops;
    assert_eq!(halves.len(), 2);
    assert!(close(polyline::set_area(&halves), 30.0 * 20.0, 1e-9), "{}", polyline::set_area(&halves));

    // The fin on the three-metre bar is still there once a clamp elsewhere is kept clear of.
    let mut finned = rect(Vec2::new(0.0, 0.0), Vec2::new(3000.0, 40.0));
    finned.splice(3..3, [Vec2::new(700.6, 40.0), Vec2::new(700.6, 40.8), Vec2::new(700.0, 40.8), Vec2::new(700.0, 40.0)]);
    let clamp = polyline::circle(Vec2::new(2000.0, 40.0), 25.0, 0.003);
    let clear = crate::boundary::subtract(std::slice::from_ref(&finned), std::slice::from_ref(&clamp), 0.003).unwrap().loops;
    assert_eq!(clear.len(), 1);
    for corner in [Vec2::new(700.0, 40.8), Vec2::new(700.6, 40.8)] {
        assert!(clear[0].iter().any(|p| p.dist(corner) < 1e-9), "the fin's corner {corner:?} is gone");
    }
    // (Half the clamp's circle, which is drawn with chords a hair inside it.)
    let bite = std::f64::consts::PI * 25.0 * 25.0 / 2.0;
    assert!(close(polyline::set_area(&clear), 3000.0 * 40.0 + 0.48 - bite, 0.3), "{}", polyline::set_area(&clear));
}

#[test]
fn shrinking_a_thin_wedge_never_loses_it() {
    // A 60 mm wedge, 4 mm wide at its foot. Of its outline as grids of several sizes see it, the
    // loop round the tip could not be stitched at some steps, and the whole wedge was gone: an
    // empty result and no error, and Scallop's passes along the tip with it.
    let mut lost = 0;
    for cell in [0.05, 0.1, 0.15, 0.25] {
        let wedge = grid_wedge(cell);
        let area = polyline::set_area(&wedge);
        for d in [0.01, 0.03, 0.05, 0.08, 0.1, 0.15, 0.2, 0.3, 0.4] {
            let unchecked = crate::offset::offset_unchecked(&wedge, -d, 0.01).unwrap();
            lost += (polyline::set_area(&unchecked) < 1.0) as usize;
            let shrunk = offset_set(&wedge, -d, 0.01).unwrap();
            // The two long edges and the foot move in by d; the steps cost up to a cell more.
            let kept = polyline::set_area(&shrunk);
            assert!(kept >= area - 125.0 * (d + cell) - 0.01, "cell {cell}, shrunk by {d}: {kept:.2} of {area:.2} mm² kept");
            // The tip is narrower than 2d for its last 30 d mm: the shrunk wedge ends there.
            let tip = polyline::bounds_of(&shrunk).max.x;
            assert!(tip >= 60.0 - 30.0 * (d + cell) - 1.0, "cell {cell}, shrunk by {d}: ends at {tip:.2}");
        }
    }
    // What this test is for: without the check these are lost.
    assert!(lost >= 4, "{lost} shrinks lose the wedge without the check");
}

#[test]
fn island_merges_into_wall_when_offset_closes_the_gap() {
    let outer = rect(Vec2::new(0.0, 0.0), Vec2::new(40.0, 40.0));
    let island: Vec<Vec2> = rect(Vec2::new(16.0, 16.0), Vec2::new(24.0, 24.0)).into_iter().rev().collect();
    let region = polyline::normalize_set(&[outer, island]);
    assert!(close(polyline::set_area(&region), 1600.0 - 64.0, 1e-6));
    // Offset inward by 3: a 34x34 outer with a 14x14 (rounded) hole.
    let shrunk = offset_set(&region, -3.0, 0.01).unwrap();
    assert_eq!(shrunk.len(), 2, "{shrunk:?}");
    let hole_area = 14.0 * 14.0 - 4.0 * (9.0 - 9.0 * std::f64::consts::FRAC_PI_4);
    assert!(close(polyline::set_area(&shrunk), 34.0 * 34.0 - hole_area, 1.0), "{}", polyline::set_area(&shrunk));
    // Offset inward by 9: the 8 mm ring around the island closes: two... no, the gap between
    // the island (16..24) and the wall is 16, so 9 leaves 16 - 9 - 9 < 0: nothing between
    // them on the sides but still the corners? The remaining region is the 22x22 square minus
    // a 26x26 rounded hole: empty.
    // What remains are four small slivers at the corners, between the shrunk outer square
    // (9..31) and the island's rounded offset (radius 9 about its corners): the corner (9, 9)
    // is 9.9 from (16, 16). Each sliver is under 1 mm².
    let gone = offset_set(&region, -9.0, 0.01).unwrap();
    assert_eq!(gone.len(), 4, "{gone:?}");
    assert!(polyline::set_area(&gone) < 4.0, "{}", polyline::set_area(&gone));
}

#[test]
fn inward_family_fills_a_pocket() {
    let r = rect(Vec2::new(0.0, 0.0), Vec2::new(30.0, 20.0));
    let fam = inward_family(&[r], 4.0, 0.01, 100).unwrap();
    // 10 mm half-width: rings at 0, 4, 8 → 3 rings.
    assert_eq!(fam.len(), 3, "{}", fam.len());
    assert!(close(polyline::set_area(&fam[2]), 14.0 * 4.0, 0.05));
}

#[test]
fn shrinking_a_region_never_loses_what_lies_deeper_than_the_step() {
    use crate::offset::lost_more_than_offset_can;
    // Two separate areas, and a band 10 mm wide: a shrink by 3.2 keeps the middle of each.
    let a = rect(Vec2::new(0.0, 0.0), Vec2::new(20.0, 20.0));
    let b = rect(Vec2::new(40.0, 0.0), Vec2::new(60.0, 20.0));
    let two = polyline::normalize_set(&[a.clone(), b]);
    let good = offset_set(&two, -3.2, 0.005).unwrap();
    assert!(!lost_more_than_offset_can(&two, &good, 3.2, 0.005));
    // An offset that dropped one of them (as a stitching failure on a jagged outline did, and
    // the level's material was then left for the next level down to take at once) is caught.
    let one = offset_set(&[a], -3.2, 0.005).unwrap();
    assert!(lost_more_than_offset_can(&two, &one, 3.2, 0.005));
    let hole: Vec<Vec2> = rect(Vec2::new(10.0, 10.0), Vec2::new(30.0, 30.0)).into_iter().rev().collect();
    let band = polyline::normalize_set(&[rect(Vec2::new(0.0, 0.0), Vec2::new(40.0, 40.0)), hole]);
    let kept = offset_set(&band, -3.2, 0.005).unwrap();
    assert!(!lost_more_than_offset_can(&band, &kept, 3.2, 0.005));
    // Losing the whole band is within the perimeter bound, but its middle is 5 mm from the edge.
    assert!(lost_more_than_offset_can(&band, &[], 3.2, 0.005));
    // A band thinner than two steps may vanish.
    let thin_hole: Vec<Vec2> = rect(Vec2::new(3.0, 3.0), Vec2::new(37.0, 37.0)).into_iter().rev().collect();
    let thin = polyline::normalize_set(&[rect(Vec2::new(0.0, 0.0), Vec2::new(40.0, 40.0)), thin_hole]);
    assert!(!lost_more_than_offset_can(&thin, &[], 3.2, 0.005));
    let fam = inward_family(&two, 3.2, 0.005, 100).unwrap();
    assert!(fam.iter().skip(1).take(2).all(|ring| ring.len() == 2), "both areas keep their rings");
}

/// A pocket3d level as roughing sees it: the region of a bumpy cutter-location map below `z`
/// (contours on a grid of `cell`, simplified, shrunk by a cell), for the `k`-th level of the
/// seeded surface. Their outlines are jagged at the cell size, as real ones are.
fn bumpy_level(seed: u64, k: usize) -> Vec<polyline::Poly> {
    let mut s = seed.wrapping_mul(0x9E3779B97F4A7C15) ^ 77;
    let mut rnd = || {
        s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (s >> 11) as f64 / (1u64 << 53) as f64
    };
    let bumps: Vec<(f64, f64, f64, f64)> = (0..12).map(|_| (rnd() * 80.0, rnd() * 60.0, 4.0 + rnd() * 14.0, (rnd() - 0.3) * 30.0)).collect();
    let cell = 0.25 + rnd() * 0.3;
    let b = solidcraft_geom::Aabb2 { min: Vec2::new(0.0, 0.0), max: Vec2::new(80.0, 60.0) };
    let map = HeightMap::from_fn(b, cell, |p| bumps.iter().map(|(x, y, w, h)| h * (-((p.x - x).powi(2) + (p.y - y).powi(2)) / (w * w)).exp()).sum())
        .unwrap();
    let neg = HeightMap { z: map.z.iter().map(|v| -v).collect(), ..map.clone() };
    let mut z = 0.0;
    for j in 0..=k {
        z = -10.0 + 3.0 * j as f64 + rnd();
    }
    let loops: Vec<_> = neg.contours(-z).iter().map(|l| polyline::simplify_closed(l, cell)).filter(|l| l.len() >= 3).collect();
    polyline::normalize_set(&offset_set(&loops, -cell, cell * 0.1).unwrap_or(loops))
}

/// Distance from `p` to the nearest edge of any loop of `set`.
fn distance_to_edges(set: &[polyline::Poly], p: Vec2) -> f64 {
    let mut best = f64::INFINITY;
    for l in set {
        for (k, a) in l.iter().enumerate() {
            let b = l[(k + 1) % l.len()];
            let ab = b - *a;
            let t = if ab.dot(ab) > 0.0 { ((p - *a).dot(ab) / ab.dot(ab)).clamp(0.0, 1.0) } else { 0.0 };
            best = best.min((*a + ab * t).dist(p));
        }
    }
    best
}

fn inside_set(set: &[polyline::Poly], p: Vec2) -> bool {
    set.iter().filter(|l| polyline::contains(l, p)).count() % 2 == 1
}

#[test]
fn pocket_rings_keep_every_point_deeper_than_the_stepover() {
    // Roughing clears each level with rings, each the one before shrunk by the stepover. On
    // the jagged outlines a cutter-location map gives, the shrink used to drop a loop or come
    // back empty now and then: that level cut only its outer rings and left the middle, and
    // the level below then took the material of both levels in one pass (a 3 mm stepdown
    // became a 6 mm or deeper cut, across the full tool). These levels of seeded bumpy
    // surfaces are ones where it happened. Every point more than a stepover (and a little)
    // inside a ring must still be inside the next ring.
    let (step, tol) = (3.2, 0.005);
    for (seed, k) in [(28u64, 5usize), (61, 5), (121, 4), (127, 6), (202, 4), (323, 6), (339, 4), (386, 7)] {
        let region = bumpy_level(seed, k);
        let rings = inward_family(&region, step, tol, 40).unwrap();
        for (r, pair) in rings.windows(2).enumerate() {
            let (outer, inner) = (&pair[0], &pair[1]);
            let mut lost: Option<(Vec2, f64)> = None;
            for i in 0..400 {
                for j in 0..300 {
                    let p = Vec2::new(i as f64 * 0.2 + 0.1, j as f64 * 0.2 + 0.1);
                    if !inside_set(outer, p) || inside_set(inner, p) {
                        continue;
                    }
                    let d = distance_to_edges(outer, p);
                    if d > step + 0.05 && lost.is_none_or(|(_, w)| d > w) {
                        lost = Some((p, d));
                    }
                }
            }
            if let Some((p, d)) = lost {
                panic!(
                    "seed {seed} level {k}: ring {} dropped ({:.2}, {:.2}), {d:.2} mm inside ring {r} (more than the {step} mm stepover): that material is left for the next level down",
                    r + 1,
                    p.x,
                    p.y
                );
            }
        }
    }
}

/// A tooth `len` long with a tip of `deg` at the origin, widening towards -x onto a 30 mm block.
fn tooth(deg: f64, len: f64) -> Vec<Vec2> {
    let h = len * (deg * 0.5).to_radians().tan();
    let v = Vec2::new;
    vec![v(0.0, 0.0), v(-len, h), v(-len, 30.0), v(-len - 30.0, 30.0), v(-len - 30.0, -30.0), v(-len, -30.0), v(-len, -h)]
}

/// The cutting stretches of a toolpath: runs of `Cut` moves with the point they start from.
fn cut_runs(tp: &Toolpath) -> Vec<(f64, Vec<Vec3>)> {
    let mut out: Vec<(f64, Vec<Vec3>)> = Vec::new();
    let mut open = false;
    for w in tp.moves.windows(2) {
        if w[1].kind == MoveKind::Cut {
            if !open {
                out.push((w[1].feed, vec![w[0].to]));
            }
            out.last_mut().unwrap().1.push(w[1].to);
        }
        open = w[1].kind == MoveKind::Cut;
    }
    out
}

#[test]
fn gentle_tips_cut_each_flank_from_past_the_tip_to_the_thick_part() {
    // A 20 degree tooth, 60 mm long, in a contour 6 mm deep at stepdown 3 with an 8 mm flat.
    // Without a fibre direction the tip is treated until it is 10 mm thick, 28.8 mm along each
    // flank; with the fibre at 15 degrees to the tooth, 6.29 mm; at 30 degrees to it, 7.5 mm.
    use crate::ops::{Direction, Side};
    use crate::tips::GentleTips;
    let tool = flat(8.0);
    let part = tooth(20.0, 60.0);
    let set = GentleTips { enabled: true, thickness_along: 5.0, thickness_across: 10.0, ..Default::default() };
    let kind = |direction| OpKind::Contour2d {
        side: Side::Outside,
        stepdown: 3.0,
        direction,
        roughing_passes: 0,
        roughing_stepover: 0.0,
        finishing_passes: 1,
        finishing_stepover: 0.0,
        tabs: 0,
        tab_width: 0.0,
        tab_height: 0.0,
    };
    let edge = |p: Vec3| polyline::distance_to_set(std::slice::from_ref(&part), Vec2::new(p.x, p.y));
    for (fibre, thick) in [(None, 10.0), (Some(15.0f64), 5.0 + 5.0 * 15f64.to_radians().sin()), (Some(90.0), 10.0), (Some(30.0), 7.5)] {
        for direction in [Direction::Climb, Direction::Conventional] {
            let mut ctx = ctx_2d(&tool, vec![part.clone()], heights(0.0, -6.0));
            ctx.fibre = fibre.map(|a: f64| Vec2::from_angle(a.to_radians()));
            let mut o = op(kind(direction));
            o.gentle_tips = set;
            let (tp, notice) = generate(&o, &ctx).unwrap();
            assert_eq!(notice.values["gentle_tips"], 1, "{notice:?}");
            let runs = cut_runs(&tp);
            let (slow, normal): (Vec<_>, Vec<_>) = runs.iter().partition(|r| r.0 < tool.feeds.cutting - 1e-9);
            // Two flanks in turn at 4 depths of 1.5 mm, and the rest of the pass at 2 of 3 mm.
            assert_eq!((slow.len(), normal.len()), (8, 2));
            let reach = thick * 0.5 / 10f64.to_radians().sin();
            for (k, (feed, pts)) in slow.iter().enumerate() {
                assert!(close(*feed, tool.feeds.cutting * 0.5, 1e-9));
                assert!(close(pts[0].z, -1.5 * (k / 2 + 1) as f64, 1e-9), "{:?}", pts[0]);
                // It goes down 2 mm clear of the tip, on the right flank (y < 0) first, and only
                // moves away from the tip.
                assert!(close(edge(pts[0]), 6.0, 0.02), "{}", edge(pts[0]));
                let y = if k % 2 == 0 { -1.0 } else { 1.0 };
                assert!(pts.iter().all(|p| p.y * y > 0.0) && pts.windows(2).all(|w| w[1].x < w[0].x), "{pts:?}");
                // On the surface to where the part is thick enough, then 0.3 mm off it in 10 mm.
                let end = pts[pts.len() - 1];
                assert!(close(edge(end), 4.3, 0.005), "{}", edge(end));
                let on = pts.iter().skip(1).filter(|p| edge(**p) < 4.001).map(|p| -p.x).fold(0.0, f64::max);
                assert!(close(on, reach * 10f64.to_radians().cos() + 4.0 * -10f64.to_radians().sin(), 0.2), "{on} {reach}");
            }
            for (_, pts) in &normal {
                // The normal finish comes nowhere near the tip and starts and ends off the surface.
                assert!(close(edge(pts[0]), 4.3, 0.005) && close(edge(pts[pts.len() - 1]), 4.3, 0.005));
                assert!(pts.iter().all(|p| p.x < -(reach - 13.5) * 0.98 + 1.0), "{reach}");
                // Climb goes clockwise round the part: along the left flank towards the tip.
                assert_eq!(pts[0].y < 0.0, direction == Direction::Climb);
            }
            assert!(tp.moves.iter().filter(|m| m.to.z < 0.0).all(|m| edge(m.to) >= 4.0 - 0.011));
            // At the bottom, all of the outline is cut to size.
            let floor: Vec<Vec<Vec2>> = runs.iter().filter(|r| r.1[0].z < -5.9).map(|r| r.1.iter().map(|p| Vec2::new(p.x, p.y)).collect()).collect();
            for q in polyline::densify(&part, 0.5) {
                let d = floor.iter().flat_map(|r| r.windows(2)).map(|w| polyline::point_segment(q, w[0], w[1]).0).fold(f64::INFINITY, f64::min);
                // (An inside corner keeps the tool's radius.)
                let corner = part.iter().skip(1).any(|c| c.x > -61.0 && c.dist(q) < 4.0);
                assert!(corner || close(d, 4.0, 0.02), "{q:?} {d}");
            }
        }
    }
}

#[test]
fn gentle_tips_leave_other_shapes_alone() {
    use crate::ops::{Direction, Side};
    use crate::tips::GentleTips;
    let tool = flat(8.0);
    let v = Vec2::new;
    let kind = |side| OpKind::Contour2d {
        side,
        stepdown: 3.0,
        direction: Direction::Climb,
        roughing_passes: 0,
        roughing_stepover: 0.0,
        finishing_passes: 1,
        finishing_stepover: 0.0,
        tabs: 0,
        tab_width: 0.0,
        tab_height: 0.0,
    };
    let run = |part: &Vec<Vec2>, side, set: GentleTips| {
        let ctx = ctx_2d(&tool, vec![part.clone()], heights(0.0, -3.0));
        let mut o = op(kind(side));
        o.gentle_tips = set;
        generate(&o, &ctx).unwrap()
    };
    let on = GentleTips { enabled: true, thickness_along: 5.0, thickness_across: 10.0, ..Default::default() };
    // A square, a 55 degree tooth, a thin bar with a square end, and the sharp corner of a
    // pocket (which is no tip of the part): the same path as without the setting.
    let bar = vec![v(0.0, -1.0), v(40.0, -1.0), v(40.0, 1.0), v(0.0, 1.0)];
    for (part, side) in [
        (polyline::rect(v(0.0, 0.0), v(30.0, 30.0)), Side::Outside),
        (tooth(55.0, 30.0), Side::Outside),
        (bar, Side::Outside),
        (tooth(25.0, 60.0), Side::Inside),
    ] {
        let (tp, notice) = run(&part, side, on);
        assert_eq!(tp, run(&part, side, GentleTips::default()).0);
        assert_eq!(notice.values["gentle_tips"], 0);
    }
    // A rounded tip (1 mm) is one tip. A kite's short flanks are cut whole, all by tip passes.
    let mut round = tooth(20.0, 60.0);
    let c = v(-1.0 / 10f64.to_radians().sin(), 0.0);
    round.splice(0..1, (0..=16).map(|i| c + Vec2::from_angle((-80.0 + 10.0 * i as f64).to_radians())));
    let (tp, notice) = run(&round, Side::Outside, on);
    assert_eq!(notice.values["gentle_tips"], 1, "{notice:?}");
    // Its end is cut too, half of it with each side: no pass goes round it.
    let runs: Vec<Vec<Vec2>> = cut_runs(&tp).iter().map(|r| r.1.iter().map(|p| v(p.x, p.y)).collect()).collect();
    for q in polyline::densify(&round, 0.2).into_iter().filter(|q| q.x > -20.0) {
        let d = runs.iter().flat_map(|r| r.windows(2)).map(|w| polyline::point_segment(q, w[0], w[1]).0).fold(f64::INFINITY, f64::min);
        assert!(close(d, 4.0, 0.02), "{q:?} {d}");
    }
    assert!(runs.iter().all(|r| r[0].x < 0.0 || r.iter().all(|p| p.y > -0.01) || r.iter().all(|p| p.y < 0.01)), "{runs:?}");
    let kite = vec![v(3.0, 0.0), v(0.0, 17.0), v(-3.0, 0.0), v(0.0, -11.2)];
    let (tp, notice) = run(&kite, Side::Outside, on);
    assert_eq!(notice.values["gentle_tips"], 2, "{notice:?}");
    assert!(cut_runs(&tp).iter().all(|r| r.0 < tool.feeds.cutting - 1e-9) && cut_runs(&tp).len() == 8);
    // A sliver with a tip at both ends of each side: each half from its own tip, none round one.
    let sliver = vec![v(0.0, 0.0), v(40.0, -4.0), v(80.0, 0.0), v(40.0, 4.0)];
    let long = vec![v(0.0, 0.0), v(60.0, 0.0), v(30.0, 5.0)];
    // (The third ends at 5 and 20 degrees, so its waist is a corner of only 12.5.)
    let uneven = vec![v(0.0, 0.0), v(45.8, -2.0), v(57.14, 0.0), v(45.8, 2.0)];
    for part in [sliver, long, uneven] {
        let (tp, notice) = run(&part, Side::Outside, on);
        assert_eq!(notice.values["gentle_tips"], 2, "{notice:?}");
        let tips: Vec<Vec2> = part.iter().copied().filter(|p| p.y == 0.0).collect();
        for (_, pts) in cut_runs(&tp) {
            for w in pts.windows(2).skip(1) {
                let q = v(w[0].x, w[0].y);
                assert!(tips.iter().all(|t| q.dist(*t) > 3.99), "{q:?}");
            }
            let last = pts[pts.len() - 1];
            assert!(pts.windows(2).all(|w| (w[1].x - w[0].x) * (pts[1].x - pts[0].x) > 0.0), "{pts:?}");
            // To the widest place (or the middle of a side) and little past it.
            let run = v(last.x, last.y).dist(v(pts[0].x, pts[0].y));
            assert!(run < 4.5 + 45.9 + 3.1, "{run}");
            assert!(tips.iter().all(|t| v(last.x, last.y).dist(*t) > 8.0), "a pass ends at a tip: {last:?}");
        }
    }
    // A wall beside the tip leaves no room to go down there: as usual, with a warning.
    let ctx = {
        let mut c = ctx_2d(&tool, vec![tooth(20.0, 60.0), polyline::rect(v(8.05, -20.0), v(20.0, 20.0))], heights(0.0, -3.0));
        c.fibre = Some(v(0.0, 1.0));
        c
    };
    let mut o = op(kind(Side::Outside));
    o.gentle_tips = GentleTips { start_clearance: 6.0, ..on };
    let (_, notice) = generate(&o, &ctx).unwrap();
    assert!(notice.issues.iter().any(|i| i.code == "gentle_tips_no_room"), "{notice:?}");
    // Settings out of range are refused, not used.
    for bad in [
        GentleTips { stepdown: 0.0, ..on },
        GentleTips { exit_offset: f64::NAN, ..on },
        GentleTips { max_angle_deg: 200.0, ..on },
        GentleTips { thickness_along: -1.0, ..on },
    ] {
        let ctx = ctx_2d(&tool, vec![tooth(20.0, 60.0)], heights(0.0, -3.0));
        let mut o = op(kind(Side::Outside));
        o.gentle_tips = bad;
        assert!(generate(&o, &ctx).is_err());
    }
}

#[test]
fn gentle_tips_wall_step_side_order_and_slow_length() {
    // A 20 degree tooth, 6 mm deep: two levels of 3 mm, four steps of 1.5 mm at the tip.
    use crate::ops::{Direction, Side};
    use crate::tips::GentleTips;
    let tool = flat(8.0);
    let part = tooth(20.0, 60.0);
    let edge = |p: Vec3| polyline::distance_to_set(std::slice::from_ref(&part), Vec2::new(p.x, p.y));
    let run = |set: GentleTips| {
        let mut o = op(OpKind::Contour2d {
            side: Side::Outside,
            stepdown: 3.0,
            direction: Direction::Climb,
            roughing_passes: 0,
            roughing_stepover: 0.0,
            finishing_passes: 1,
            finishing_stepover: 0.0,
            tabs: 0,
            tab_width: 0.0,
            tab_height: 0.0,
        });
        o.gentle_tips = set;
        generate(&o, &ctx_2d(&tool, vec![part.clone()], heights(0.0, -6.0))).unwrap().0
    };
    let on = GentleTips { enabled: true, ..Default::default() };
    let slow = tool.feeds.cutting * 0.5;
    // The closest each pass comes to the part, tip passes and normal finish apart.
    let closest = |set: GentleTips| {
        let runs = cut_runs(&run(set));
        let of = |tip: bool| -> Vec<f64> {
            runs.iter()
                .filter(|r| (r.0 < tool.feeds.cutting - 1e-9) == tip)
                .map(|r| r.1.iter().map(|p| edge(*p)).fold(f64::INFINITY, f64::min) - 4.0)
                .collect()
        };
        (of(true), of(false))
    };
    for (wall_step, tips, rest) in
        [(0.0, [0.0, 0.0, 0.0, 0.0], [0.0, 0.0]), (0.05, [0.0, 0.05, 0.1, 0.15], [0.05, 0.15]), (-0.02, [0.06, 0.04, 0.02, 0.0], [0.04, 0.0])]
    {
        let (a, b) = closest(GentleTips { wall_step, ..on });
        assert_eq!((a.len(), b.len()), (8, 2));
        assert!(a.iter().enumerate().all(|(k, d)| close(*d, tips[k / 2], 0.011)), "{wall_step}: {a:?}");
        assert!(b.iter().zip(rest).all(|(d, want)| close(*d, want, 0.011)), "{wall_step}: {b:?}");
    }
    // The left side (y > 0) first.
    let runs = cut_runs(&run(GentleTips { left_first: true, ..on }));
    let sides: Vec<bool> = runs.iter().filter(|r| close(r.0, slow, 1e-9)).map(|r| r.1[0].y > 0.0).collect();
    assert_eq!(sides, [true, false, true, false, true, false, true, false]);
    // Slow to where the tip is 2 mm thick, 5.8 mm along the flank; the same path as without.
    let tp = run(GentleTips { slow_thickness: 2.0, ..on });
    let length = |feed: f64, tp: &Toolpath| -> f64 {
        tp.moves.windows(2).filter(|w| w[1].kind == MoveKind::Cut && close(w[1].feed, feed, 1e-9)).map(|w| w[0].to.dist(w[1].to)).sum()
    };
    let past = (36f64 - 16.0).sqrt();
    assert!(close(length(slow, &tp), 8.0 * (past + 5.76), 1.0), "{}", length(slow, &tp));
    let all = run(on);
    let cut = |tp: &Toolpath| length(slow, tp) + length(tool.feeds.cutting, tp);
    assert!(close(cut(&tp), cut(&all), 1e-6));
}

#[test]
fn tips_are_found_on_a_ragged_outline() {
    // The outline of a part as read off a grid: a 14 degree tooth with steps of up to 0.1 mm and
    // its point missing, with a notch in what is left. One tip, whichever way it points.
    use crate::tips::{GentleTips, Rule, plan};
    let set = GentleTips { enabled: true, max_angle_deg: 30.0, ..Default::default() };
    let v = Vec2::new;
    let h = 7f64.to_radians().tan();
    let mut part = vec![v(-1.2, 0.05), v(-1.0, 0.2), v(-1.9, 1.9 * h + 0.1)];
    part.extend((2..60).map(|i| v(-(i as f64) * 1.0 - 1.0, (i as f64 + 1.0) * h + [0.1, -0.04, 0.06, -0.1][i % 4])));
    part.extend([v(-61.0, 30.0), v(-90.0, 30.0), v(-90.0, -30.0), v(-61.0, -30.0)]);
    part.extend((2..60).rev().map(|i| v(-(i as f64) * 1.0 - 1.0, -(i as f64 + 1.0) * h + [-0.1, 0.1, 0.0, 0.07][i % 4])));
    part.extend([v(-1.6, -1.6 * h), v(-1.3, -0.35)]);
    for turn in 0..12 {
        let a = Vec2::from_angle(turn as f64 * 0.55);
        let part: Vec<Vec2> = part.iter().map(|p| v(p.x * a.x - p.y * a.y, p.x * a.y + p.y * a.x)).collect();
        assert!(polyline::is_ccw(&part));
        let ring = crate::offset::offset_set(std::slice::from_ref(&part), 4.0, 0.01).unwrap();
        let found = plan(std::slice::from_ref(&part), &ring[0], 4.0, &set, &Rule::new(&set, 8.0, None), 0.01, None).unwrap().unwrap_or_default();
        assert_eq!((found.tips.len(), found.no_room), (1, 0), "{turn}: {found:?}");
        let tip = &found.tips[0];
        assert!(close(tip.angle_deg, 14.0, 4.0), "{turn}: {}", tip.angle_deg);
        // Both passes start past the point, on either side of it.
        for (path, side) in [(&tip.right, -1.0), (&tip.left, 1.0)] {
            let p = v(path[0].dot(a), a.x * path[0].y - a.y * path[0].x);
            assert!(p.x > 1.5 && p.y * side > 2.0, "{turn}: {p:?}");
        }
    }
}

#[test]
fn operations_that_clear_levels_cut_tips_on_their_own_passes() {
    // A 20 degree tooth, 60 mm long and 9 mm high, in a block: roughed in 3D (rings and
    // adaptive), pocketed as an island, and finished in waterlines. With gentle tips nothing
    // cuts the tip at the full feed, the same material goes, and nothing gouges the part.
    use crate::ops::Direction;
    use crate::simulate::over_depth;
    use crate::tips::GentleTips;
    let tool = flat(8.0);
    let (part, h) = (tooth(20.0, 60.0), 60.0 * 10f64.to_radians().tan());
    let v = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    let mut solid = box_mesh(v(-90.0, -30.0, 0.0), v(-60.0, 30.0, 9.0));
    let k = solid.positions.len() as u32;
    let tri = [(0.0, 0.0), (-60.0, h), (-60.0, -h)];
    solid.positions.extend(tri.map(|(x, y)| v(x, y, 0.0)));
    solid.positions.extend(tri.map(|(x, y)| v(x, y, 9.0)));
    solid.normals.clear();
    for t in [[0, 2, 1], [3, 4, 5], [0, 1, 4], [0, 4, 3], [2, 0, 3], [2, 3, 5], [1, 2, 5], [1, 5, 4]] {
        solid.triangles.push(t.map(|i| i + k));
    }
    let mesh = DropMesh::new(&solid);
    let dir = Default::default;
    let rough = OpKind::Pocket3d { stepover: 3.2, stepdown: 3.0, direction: dir(), flat_area_detection: true, order_by_depth: false };
    let by_depth =
        OpKind::Pocket3d { stepover: 3.2, stepdown: 3.0, direction: Direction::Conventional, flat_area_detection: true, order_by_depth: true };
    let adaptive = OpKind::Adaptive3d { optimal_load: 2.5, stepdown: 3.0, minimum_radius: 0.0, direction: dir(), flat_area_detection: true };
    let pocket = OpKind::Pocket2d { stepover: 3.2, stepdown: 3.0, direction: dir(), inside_out: true, finishing_stepover: 0.0 };
    let wall = OpKind::Pocket2d { stepover: 3.2, stepdown: 3.0, direction: dir(), inside_out: false, finishing_stepover: 0.5 };
    let adaptive2 = OpKind::Adaptive2d { optimal_load: 2.5, stepdown: 3.0, minimum_radius: 0.0, direction: dir() };
    let lines = OpKind::Contour3d { stepdown: 3.0, direction: dir(), slope_min_deg: 0.0, slope_max_deg: 90.0, flat_area_detection: true };
    for kind in [rough, by_depth, adaptive, pocket, wall, adaptive2, lines] {
        let name = format!("{kind:?}");
        let clears = !matches!(kind, OpKind::Contour3d { .. });
        let mut ctx = ctx_3d(&tool, &mesh, heights(9.0, 0.0));
        ctx.stock = StockShape::Box { min: v(-110.0, -50.0, 0.0), max: v(20.0, 50.0, 9.0) };
        ctx.geometry.loops = vec![polyline::rect(Vec2::new(-110.0, -50.0), Vec2::new(20.0, 50.0)), part.clone()];
        ctx.fibre = Some(Vec2::new(0.0, 1.0));
        let run = |set: GentleTips| {
            let mut o = op(kind.clone());
            o.gentle_tips = set;
            let (tp, notice) = generate(&o, &ctx).unwrap();
            let mut stock = StockMap::new(&ctx.stock, 0.4).unwrap();
            let model = model_map(&mesh, &stock.map, -1.0);
            let ops = [SimOperation { id: 1, name: "op".into(), tool: tool.clone(), toolpath: std::sync::Arc::new(tp.clone()) }];
            let deep = over_depth(&stock, &ops, &[Some(3.0)], 1.1, 2.0);
            let rep = simulate(&mut stock, &tool, &tp, None, Some(&model), Some(&mesh), None, 0.05).unwrap();
            assert_eq!(rep.gouge_cells, 0, "{name} {}: {} mm at {:?}", set.enabled, rep.gouge_max_mm, rep.gouge_at);
            (tp, notice, stock.map.integrate(|z| z.max(0.0)), deep.len())
        };
        let (_, _, left, _) = run(GentleTips::default());
        let (tp, notice, left_gentle, deep) = run(GentleTips { enabled: true, ..Default::default() });
        assert_eq!(notice.values["gentle_tips"], 1, "{name}: {notice:?}");
        assert!(close(notice.values["gentle_tips_sharpest_deg"].as_f64().unwrap(), 20.0, 1.5), "{name}: {notice:?}");
        assert!(!notice.issues.iter().any(|i| i.code.starts_with("gentle_tips")), "{name}: {notice:?}");
        let (mut slow, mut beside) = (0, 0);
        for w in tp.moves.windows(2).filter(|w| w[1].kind == MoveKind::Cut && w[1].to.z < 9.0) {
            let near = polyline::point_segment(Vec2::ZERO, Vec2::new(w[0].to.x, w[0].to.y), Vec2::new(w[1].to.x, w[1].to.y)).0;
            if w[1].feed <= tool.feeds.cutting * 0.5 + 1e-9 {
                slow += 1;
                assert!(w[1].to.x < w[0].to.x, "{name}: a tip pass towards the tip: {:?}", w[1]);
            } else {
                // Beside the tip only clear of it, where its own passes have cut.
                let clear = polyline::distance_to_set(std::slice::from_ref(&part), Vec2::new(w[1].to.x, w[1].to.y));
                assert!(near > 5.0 || clear > 4.2, "{name}: {:?} cuts the tip at the full feed", w[1]);
                // The ring next to it and the pass round the tip, at 70 %.
                let eased = close(w[1].feed, tool.feeds.cutting * 0.7, 1e-9);
                beside += eased as usize;
                assert!(eased || near > 5.6 || clear < 5.0, "{name}: {:?} goes round the tip at the full feed", w[1]);
            }
        }
        assert!(slow > 0, "{name}");
        if clears {
            assert!(beside > 0, "{name}");
            assert_eq!(deep, 0, "{name}");
            assert!((left_gentle - left).abs() < left * 0.002, "{name}: {left_gentle} mm3 left, {left} without");
        }
    }
    // Finishing that follows the surface keeps its passes, and says so.
    let ctx = ctx_3d(&tool, &mesh, heights(9.0, 0.0));
    let mut o = op(OpKind::Scallop { stepover: 2.0, direction: dir() });
    let plain = generate(&o, &ctx).unwrap().0;
    o.gentle_tips.enabled = true;
    let (tp, notice) = generate(&o, &ctx).unwrap();
    assert_eq!(tp, plain);
    assert!(notice.issues.iter().any(|i| i.code == "gentle_tips"));
}

#[test]
fn over_depth_finds_a_cut_deeper_than_the_stepdown() {
    // A 40 × 20 × 10 block cut with a 6 mm flat at stepdown 1: three level passes along y = 5,
    // 1 mm apart, are within the step; a pass along y = 15 straight at 3 mm deep is not, and
    // is the only move reported (deeper than 110 % of the step, the whole tool in it).
    let shape = StockShape::Box { min: Vec3::new(0.0, 0.0, -10.0), max: Vec3::new(40.0, 20.0, 0.0) };
    let stock = StockMap::new(&shape, 0.2).unwrap();
    let mut tp = Toolpath::new();
    tp.rapid(Vec3::new(-5.0, 5.0, 5.0)).unwrap();
    for k in 1..=3 {
        let z = -(k as f64);
        tp.cut(Vec3::new(-5.0, 5.0, z), 500.0).unwrap();
        tp.cut(Vec3::new(45.0, 5.0, z), 500.0).unwrap();
        tp.rapid(Vec3::new(45.0, 5.0, 5.0)).unwrap();
        tp.rapid(Vec3::new(-5.0, 5.0, 5.0)).unwrap();
    }
    tp.rapid(Vec3::new(-5.0, 15.0, 5.0)).unwrap();
    tp.cut(Vec3::new(-5.0, 15.0, -3.0), 500.0).unwrap();
    tp.cut(Vec3::new(45.0, 15.0, -3.0), 500.0).unwrap();
    let ops = [SimOperation { id: 1, name: "rough".into(), tool: flat(6.0), toolpath: std::sync::Arc::new(tp) }];
    let found = crate::simulate::over_depth(&stock, &ops, &[Some(1.0)], 1.1, 0.1);
    assert_eq!(found.len(), 1, "{found:?}");
    assert!((found[0].depth - 3.0).abs() < 1e-6 && found[0].width > 2.0, "{:?}", found[0]);
    assert!((found[0].to.y - 15.0).abs() < 1e-9);
    // Without a stepdown nothing is checked; with a larger step nothing is too deep.
    assert!(crate::simulate::over_depth(&stock, &ops, &[None], 1.1, 0.1).is_empty());
    assert!(crate::simulate::over_depth(&stock, &ops, &[Some(3.0)], 1.1, 0.1).is_empty());
}

#[test]
fn the_simulation_report_counts_over_deep_moves_and_names_the_deepest() {
    // The seeded 3 mm pass of a 1 mm stepdown program: the report counts it, names its
    // operation and move, and its notice warns with `over_depth`; a clean report says zero.
    use crate::simulate::{OVER_DEPTH_FACTOR, OVER_DEPTH_MIN_WIDTH, SimulationReport, over_depth};
    let shape = StockShape::Box { min: Vec3::new(0.0, 0.0, -10.0), max: Vec3::new(40.0, 20.0, 0.0) };
    let stock = StockMap::new(&shape, 0.2).unwrap();
    let mut tp = Toolpath::new();
    tp.rapid(Vec3::new(-5.0, 5.0, 5.0)).unwrap();
    tp.cut(Vec3::new(-5.0, 5.0, -1.0), 500.0).unwrap();
    tp.cut(Vec3::new(45.0, 5.0, -1.0), 500.0).unwrap();
    tp.rapid(Vec3::new(45.0, 5.0, 5.0)).unwrap();
    tp.rapid(Vec3::new(-5.0, 15.0, 5.0)).unwrap();
    tp.cut(Vec3::new(-5.0, 15.0, -3.0), 500.0).unwrap();
    tp.cut(Vec3::new(45.0, 15.0, -3.0), 500.0).unwrap();
    let ops = [SimOperation { id: 7, name: "rough".into(), tool: flat(6.0), toolpath: std::sync::Arc::new(tp) }];
    let steps = [Some(1.0)];
    let found = over_depth(&stock, &ops, &steps, OVER_DEPTH_FACTOR, OVER_DEPTH_MIN_WIDTH);
    let mut rep = SimulationReport::default();
    rep.set_over_depth(&found, &ops, &steps, None);
    assert_eq!(rep.over_depth_moves, 1, "{found:?}");
    let w = rep.over_depth_worst.clone().unwrap();
    assert_eq!((w.operation, w.operation_name.as_str(), w.move_index), (7, "rough", 6), "{w:?}");
    assert!((w.depth_mm - 3.0).abs() < 1e-6 && w.width_mm > 2.0 && w.stepdown_mm == 1.0, "{w:?}");
    let n = rep.notice().to_json();
    assert_eq!(n["values"]["over_depth_moves"], 1, "{n}");
    let issue = n["issues"].as_array().and_then(|i| i.iter().find(|x| x["code"] == "over_depth")).cloned().unwrap();
    assert_eq!(issue["severity"], "warning", "{issue}");
    assert_eq!(issue["suggestion"]["move"], 6, "{issue}");
    // A per-operation report for another operation, and a clean one, count nothing.
    rep.set_over_depth(&found, &ops, &steps, Some(1));
    assert_eq!((rep.over_depth_moves, rep.over_depth_worst.is_none()), (0, true));
    let n = SimulationReport::default().notice().to_json();
    assert_eq!(n["values"]["over_depth_moves"], 0, "{n}");
    assert!(n["issues"].as_array().is_none_or(|i| i.iter().all(|x| x["code"] != "over_depth")), "{n}");
}

/// A bumpy 80 × 60 mm terrain from `seed` (ten bumps and dips up to 15 mm, a 1 mm mesh) and
/// the tolerance to rough it at, as the fuzzing that found the over-deep cuts made them.
fn bumpy_terrain(seed: u64) -> (DropMesh, f64) {
    let mut s = seed.wrapping_mul(0x9E3779B97F4A7C15) ^ 991;
    let mut rnd = || {
        s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (s >> 11) as f64 / (1u64 << 53) as f64
    };
    let bumps: Vec<(f64, f64, f64, f64)> = (0..10).map(|_| (rnd() * 80.0, rnd() * 60.0, 5.0 + rnd() * 12.0, (rnd() - 0.4) * 25.0)).collect();
    let h = |x: f64, y: f64| bumps.iter().map(|(bx, by, w, a)| a * (-((x - bx).powi(2) + (y - by).powi(2)) / (w * w)).exp()).sum::<f64>();
    let (n, m) = (80usize, 60usize);
    let mut pos = Vec::new();
    for j in 0..=m {
        for i in 0..=n {
            pos.push(Vec3::new(i as f64, j as f64, h(i as f64, j as f64)));
        }
    }
    let idx = |i: usize, j: usize| (j * (n + 1) + i) as u32;
    let mut tris = Vec::new();
    for j in 0..m {
        for i in 0..n {
            tris.push([idx(i, j), idx(i + 1, j), idx(i + 1, j + 1)]);
            tris.push([idx(i, j), idx(i + 1, j + 1), idx(i, j + 1)]);
        }
    }
    let tol = 0.02 + rnd() * 0.06;
    (DropMesh::new(&Mesh { positions: pos, normals: Vec::new(), triangles: tris, ..Default::default() }), tol)
}

#[test]
fn roughing_never_cuts_deeper_than_the_stepdown() {
    // Roughing an 8 mm flat end mill down a bumpy terrain at a 3 mm stepdown, then replaying
    // the program on the stock: no move may bite more than 10 % deeper than the stepdown
    // across a quarter of the tool or more (`over_depth`). On these terrains, levels whose
    // rings lost part of the region left it for the level below, which then cut 5 to 9 mm deep
    // at once; on two of them the polygon offset cannot be made to hold at all and the grid
    // shrink takes over. Adaptive clearing, on its own terrains: rounding a level's region
    // dropped its thin parts (the strip between the part and the boundary, the neck between
    // two hills), so a link at the bottom level clipped the stock left standing there; and on
    // terrain 6 it lost two hills' islands at one level, plunged 12 mm into the stock between
    // them and cut both hills down to that level. Nor may the program cut into the part.
    use crate::simulate::over_depth;
    let tool = flat(8.0);
    let pocket = OpKind::Pocket3d { stepover: 3.2, stepdown: 3.0, direction: Default::default(), flat_area_detection: false, order_by_depth: false };
    let adaptive =
        OpKind::Adaptive3d { optimal_load: 1.5, stepdown: 3.0, minimum_radius: 0.0, direction: Default::default(), flat_area_detection: true };
    let cases = [0u64, 4, 7, 24].map(|s| (s, &pocket)).into_iter().chain([0u64, 3, 6, 17].map(|s| (s, &adaptive)));
    for (seed, kind) in cases {
        let (mesh, tol) = bumpy_terrain(seed);
        let mut ctx = ctx_3d(&tool, &mesh, heights(mesh.bounds.max.z + 2.0, mesh.bounds.min.z));
        ctx.tolerance = tol;
        let o = op(kind.clone());
        let name = o.kind.type_name();
        let (tp, _) = generate(&o, &ctx).unwrap_or_else(|e| panic!("terrain {seed}: {name} failed: {e}"));
        let stock = StockMap::new(&ctx.stock, 0.25).unwrap();
        let model = model_map(&mesh, &stock.map, mesh.bounds.min.z - 1.0);
        let rep = simulate(&mut stock.clone(), &tool, &tp, None, Some(&model), Some(&mesh), None, 0.05).unwrap();
        assert_eq!(
            rep.gouge_cells, 0,
            "terrain {seed}, {name}: the program cuts into the part, {:.2} mm deep at {:?}",
            rep.gouge_max_mm, rep.gouge_at
        );
        let ops = [SimOperation { id: 1, name: "rough".into(), tool: tool.clone(), toolpath: std::sync::Arc::new(tp) }];
        let found = over_depth(&stock, &ops, &[Some(3.0)], 1.1, 0.25);
        if let Some(f) = found.iter().max_by(|a, b| a.depth.total_cmp(&b.depth)) {
            panic!(
                "terrain {seed}, {name}: {} moves cut deeper than 3.3 mm; move {} to ({:.1}, {:.1}, {:.1}) cuts {:.2} mm deep, {:.1} mm into the tool",
                found.len(),
                f.move_index,
                f.to.x,
                f.to.y,
                f.to.z,
                f.depth,
                f.width
            );
        }
    }
}

#[test]
fn links_and_entries_lift_and_ramp_over_uncut_stock() {
    // A 40 × 20 × 15 block, an 8 mm flat at a 3 mm stepdown. A slot along y = 5 is taken down
    // to z = -8 in three steps; then a stay-down link at z = -8 crosses to y = 15, where the
    // block still stands 8 mm above the level, and a pass runs along it. Elsewhere, an entry
    // plunges straight from above the block to z = -10 before a pass along y = 15 further on.
    // The link must lift over the block and both entries must ramp: replayed, none of the
    // links, plunges or ramps cuts deeper than 3.3 mm (only the passes themselves, which take
    // the full depth here, may).
    use crate::linking::{Linker, Linking, guard_links_and_entries};
    use crate::simulate::over_depth;
    let tool = flat(8.0);
    let shape = StockShape::Box { min: Vec3::new(0.0, 0.0, -15.0), max: Vec3::new(40.0, 20.0, 0.0) };
    let mut tp = Toolpath::new();
    tp.rapid(Vec3::new(-6.0, 5.0, 5.0)).unwrap();
    for z in [-3.0, -6.0, -8.0] {
        tp.push(crate::toolpath::Move::new(MoveKind::Plunge, Vec3::new(-6.0, 5.0, z), 300.0)).unwrap();
        tp.cut(Vec3::new(20.0, 5.0, z), 1000.0).unwrap();
        if z > -8.0 {
            tp.rapid(Vec3::new(20.0, 5.0, 5.0)).unwrap();
            tp.rapid(Vec3::new(-6.0, 5.0, 5.0)).unwrap();
        }
    }
    tp.push(crate::toolpath::Move::new(MoveKind::Link, Vec3::new(20.0, 15.0, -8.0), 1000.0)).unwrap();
    tp.cut(Vec3::new(10.0, 15.0, -8.0), 1000.0).unwrap();
    tp.rapid(Vec3::new(10.0, 15.0, 5.0)).unwrap();
    tp.rapid(Vec3::new(30.0, 15.0, 5.0)).unwrap();
    tp.push(crate::toolpath::Move::new(MoveKind::Plunge, Vec3::new(30.0, 15.0, -10.0), 300.0)).unwrap();
    tp.cut(Vec3::new(30.0, 5.0, -10.0), 1000.0).unwrap();
    tp.rapid(Vec3::new(30.0, 5.0, 5.0)).unwrap();
    let lk = Linker { tool: &tool, heights: heights(0.0, -15.0), linking: Linking::default(), tolerance: 0.01 };
    let replay = |tp: &Toolpath| {
        let ops = [SimOperation { id: 1, name: "rough".into(), tool: tool.clone(), toolpath: std::sync::Arc::new(tp.clone()) }];
        let found = over_depth(&StockMap::new(&shape, 0.25).unwrap(), &ops, &[Some(3.0)], 1.1, 0.0);
        found.iter().map(|f| tp.moves[f.move_index].kind).filter(|k| *k != MoveKind::Cut).collect::<Vec<_>>()
    };
    assert_eq!(replay(&tp), vec![MoveKind::Link, MoveKind::Plunge], "the unguarded program bites");
    let mut stock = StockMap::new(&shape, 0.5).unwrap();
    let g = guard_links_and_entries(&mut tp, &lk, &mut stock, 3.0).unwrap();
    assert_eq!((g.links_lifted, g.entries_ramped, g.entries_plunged), (1, 2, 0), "{g:?}");
    assert_eq!(replay(&tp), vec![], "links and entries keep to the stepdown");
    // The level's first entries, 3 mm each, stay plunges; the passes are where they were.
    assert_eq!(tp.moves.iter().filter(|m| m.kind == MoveKind::Plunge && m.to.y == 5.0 && m.to.x == -6.0).count(), 3);
    let ends: Vec<Vec3> = tp.moves.iter().filter(|m| m.kind == MoveKind::Cut).map(|m| m.to).collect();
    assert_eq!(ends.len(), 5);
    assert!(ends.contains(&Vec3::new(10.0, 15.0, -8.0)) && ends.contains(&Vec3::new(30.0, 5.0, -10.0)));
    // With plunging chosen, the entries stay plunges and say so.
    let plunge = Linking { ramp: crate::linking::Ramp::Plunge, ..Default::default() };
    let lk = Linker { linking: plunge, ..lk };
    let mut tp2 = Toolpath::new();
    tp2.rapid(Vec3::new(30.0, 15.0, 5.0)).unwrap();
    tp2.push(crate::toolpath::Move::new(MoveKind::Plunge, Vec3::new(30.0, 15.0, -10.0), 300.0)).unwrap();
    tp2.cut(Vec3::new(30.0, 5.0, -10.0), 1000.0).unwrap();
    let g = guard_links_and_entries(&mut tp2, &lk, &mut StockMap::new(&shape, 0.5).unwrap(), 3.0).unwrap();
    assert_eq!((g.entries_ramped, g.entries_plunged), (0, 1));
}

#[test]
fn guarded_ramps_clear_the_stock_along_their_track_and_helix_entries_are_checked() {
    // Two entries the guard must turn into ramps that keep to a 3 mm stepdown: one where the
    // stock is lower at the entry than along the pass it ramps on, one that starts a helix by
    // going straight down through stock left standing above the level it starts from.
    use crate::linking::{Linker, Linking, guard_links_and_entries};
    use crate::simulate::over_depth;
    use crate::toolpath::Move;
    let tool = flat(8.0);
    let shape = StockShape::Box { min: Vec3::new(0.0, 0.0, -15.0), max: Vec3::new(40.0, 20.0, 0.0) };
    let lk = Linker { tool: &tool, heights: heights(0.0, -15.0), linking: Linking::default(), tolerance: 0.01 };
    let replay = |tp: &Toolpath| {
        let ops = [SimOperation { id: 1, name: "rough".into(), tool: tool.clone(), toolpath: std::sync::Arc::new(tp.clone()) }];
        let found = over_depth(&StockMap::new(&shape, 0.25).unwrap(), &ops, &[Some(3.0)], 1.1, 0.0);
        found.iter().map(|f| tp.moves[f.move_index].kind).filter(|k| *k != MoveKind::Cut).collect::<Vec<_>>()
    };
    // 1. A slot to z = -5 ends at x = 14; the entry there goes to z = -10 (5 mm of stock), and
    // the pass runs on along x into the block, which stands 10 mm above the level.
    let mut tp = Toolpath::new();
    tp.rapid(Vec3::new(-6.0, 10.0, 5.0)).unwrap();
    tp.push(Move::new(MoveKind::Plunge, Vec3::new(-6.0, 10.0, -5.0), 300.0)).unwrap();
    tp.cut(Vec3::new(14.0, 10.0, -5.0), 1000.0).unwrap();
    tp.rapid(Vec3::new(14.0, 10.0, 5.0)).unwrap();
    tp.push(Move::new(MoveKind::Plunge, Vec3::new(14.0, 10.0, -10.0), 300.0)).unwrap();
    tp.cut(Vec3::new(34.0, 10.0, -10.0), 1000.0).unwrap();
    let g = guard_links_and_entries(&mut tp, &lk, &mut StockMap::new(&shape, 0.5).unwrap(), 3.0).unwrap();
    assert_eq!((g.entries_ramped, g.entries_plunged), (1, 0), "{g:?}");
    assert_eq!(replay(&tp), vec![], "the ramp starts above the block, not at the slot's floor");
    // 2. A helix about (18, 10) from z = -6 to -9, begun by a straight ramp move down from
    // above the block to z = -6: through 6 mm of stock no earlier level took.
    let mut tp = Toolpath::new();
    tp.rapid(Vec3::new(20.0, 10.0, 5.0)).unwrap();
    tp.push(Move::new(MoveKind::Ramp, Vec3::new(20.0, 10.0, -6.0), 300.0)).unwrap();
    let n = 96;
    for k in 1..=n {
        let t = k as f64 / n as f64;
        let a = t * 4.0 * std::f64::consts::TAU;
        tp.push(Move::new(MoveKind::Ramp, Vec3::new(18.0 + 2.0 * a.cos(), 10.0 + 2.0 * a.sin(), -6.0 - 3.0 * t), 300.0)).unwrap();
    }
    tp.cut(Vec3::new(30.0, 10.0, -9.0), 1000.0).unwrap();
    assert!(replay(&tp).contains(&MoveKind::Ramp), "the unguarded helix entry bites");
    let g = guard_links_and_entries(&mut tp, &lk, &mut StockMap::new(&shape, 0.5).unwrap(), 3.0).unwrap();
    assert_eq!((g.entries_ramped, g.entries_plunged), (1, 0), "{g:?}");
    assert_eq!(replay(&tp), vec![], "the helix is entered by a ramp from above the block");
}

#[test]
fn a_link_over_tall_stock_goes_no_higher_than_a_retract() {
    // A slot at z = -8 in a 15 mm block, then a link across stock standing up to z = 0. With
    // the retract height at 0.5 a lift to 1 mm over the stock would pass it: the tool retracts and
    // crosses at the rapid rate. With it at 5, the lift is the lower of the two and stays.
    use crate::linking::{Linker, Linking, guard_links_and_entries};
    use crate::toolpath::Move;
    let tool = flat(8.0);
    let shape = StockShape::Box { min: Vec3::new(0.0, 0.0, -15.0), max: Vec3::new(40.0, 20.0, 0.0) };
    let crossing = |retract: f64, clearance: f64| {
        let mut tp = Toolpath::new();
        tp.rapid(Vec3::new(-6.0, 5.0, 5.0)).unwrap();
        tp.push(Move::new(MoveKind::Plunge, Vec3::new(-6.0, 5.0, -8.0), 300.0)).unwrap();
        tp.cut(Vec3::new(20.0, 5.0, -8.0), 1000.0).unwrap();
        tp.push(Move::new(MoveKind::Link, Vec3::new(20.0, 15.0, -8.0), 1000.0)).unwrap();
        tp.cut(Vec3::new(10.0, 15.0, -8.0), 1000.0).unwrap();
        let mut h = heights(0.0, -15.0);
        (h.retract, h.clearance) = (retract, clearance);
        let lk = Linker { tool: &tool, heights: h, linking: Linking::default(), tolerance: 0.01 };
        let g = guard_links_and_entries(&mut tp, &lk, &mut StockMap::new(&shape, 0.5).unwrap(), 3.0).unwrap();
        assert_eq!((g.links_lifted, g.entries_ramped), (1, 1), "{g:?}");
        let mut stock = StockMap::new(&shape, 0.25).unwrap();
        let rep = simulate(&mut stock, &tool, &tp, None, None, None, None, 0.05).unwrap();
        assert_eq!(rep.rapid_collisions, 0, "{rep:?}");
        let over = tp.moves.iter().skip(3).find(|m| m.to.y == 15.0).copied().unwrap();
        (over.kind, over.to.z)
    };
    assert_eq!(crossing(0.5, 10.0), (MoveKind::Rapid, 0.5));
    // With the retract height in the stock, the lift stays.
    let (kind, z) = crossing(-0.5, 10.0);
    assert!(kind == MoveKind::Link && close(z, 1.0, 0.01), "{kind:?} at {z}");
    let (kind, z) = crossing(5.0, 10.0);
    assert!(kind == MoveKind::Link && close(z, 1.0, 0.01), "{kind:?} at {z}");
}

#[test]
fn a_tilted_move_is_checked_along_its_length() {
    // The tool held along +x beside a post: a long link passes the post half way, with both
    // ends clear of it. The shank is 10 to 60 mm from the tip, the post 6 mm wide at x 20..30.
    use crate::toolpath::Move;
    let mesh = DropMesh::new(&box_mesh(Vec3::new(20.0, -3.0, 0.0), Vec3::new(30.0, 3.0, 40.0)));
    let shape = StockShape::Box { min: Vec3::new(-10.0, -50.0, 0.0), max: Vec3::new(40.0, 50.0, 40.0) };
    let mut tool = flat(6.0);
    (tool.flute_length, tool.overall_length) = (10.0, 60.0);
    let (x, turned) = (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.8, 0.6, 0.0));
    let run = |z: f64, first: Vec3| {
        let mut tp = Toolpath::new();
        tp.push(Move::new(MoveKind::Link, Vec3::new(0.0, -40.0, z), 1000.0).with_axis(first)).unwrap();
        tp.push(Move::new(MoveKind::Link, Vec3::new(0.0, 40.0, z), 1000.0).with_axis(x)).unwrap();
        simulate(&mut StockMap::new(&shape, 1.0).unwrap(), &tool, &tp, None, None, Some(&mesh), None, 0.05).unwrap().shank_collisions
    };
    assert_eq!(run(20.0, x), 1, "through the post");
    assert_eq!(run(43.0, x), 0, "touching its top");
    assert_eq!(run(50.0, x), 0, "over it");
    // A move that turns the tool is checked where it ends: the path between is the machine's.
    assert_eq!(run(20.0, turned), 0);
}

#[test]
fn adaptive_corner_rounding_keeps_square_corners_and_thin_necks() {
    // A square corner moves in by (√2 - 1) r when rounded: it keeps the full radius even at a
    // small load. A 2 mm neck between two areas would be dropped whole: that area is rounded
    // smaller instead, keeps the neck, and is counted.
    use crate::ops::two_d::round_corners;
    let (min_r, load, tol) = (4.0, 0.5, 0.01);
    let r = rect(Vec2::new(0.0, 0.0), Vec2::new(30.0, 20.0));
    let (out, reduced) = round_corners(std::slice::from_ref(&r), min_r, load, tol).unwrap();
    assert_eq!(reduced, 0);
    assert!(polyline::set_area(&out) < 600.0 - 2.0, "the corners are rounded");
    let pts = [
        (0.0, 0.0),
        (20.0, 0.0),
        (20.0, 9.0),
        (30.0, 9.0),
        (30.0, 0.0),
        (50.0, 0.0),
        (50.0, 20.0),
        (30.0, 20.0),
        (30.0, 11.0),
        (20.0, 11.0),
        (20.0, 20.0),
        (0.0, 20.0),
    ];
    let neck: Vec<Vec2> = pts.iter().map(|&(x, y)| Vec2::new(x, y)).collect();
    let (out, reduced) = round_corners(&[neck], min_r, load, tol).unwrap();
    assert_eq!(reduced, 1);
    assert!(polyline::set_contains(&out, Vec2::new(25.0, 10.0)), "the neck is kept");
}

#[test]
fn the_grid_shrink_agrees_with_the_polygon_offset() {
    // The fallback for outlines the polygon offset cannot stitch: on shapes it can, both give
    // the same region to within a cell (step / 32).
    let (step, tol) = (3.2, 0.005);
    let a = rect(Vec2::new(0.0, 0.0), Vec2::new(20.0, 20.0));
    let b = rect(Vec2::new(40.0, 0.0), Vec2::new(60.0, 30.0));
    let hole: Vec<Vec2> = rect(Vec2::new(45.0, 10.0), Vec2::new(55.0, 20.0)).into_iter().rev().collect();
    for set in [vec![a.clone()], polyline::normalize_set(&[a, b, hole])] {
        let poly = offset_set(&set, -step, tol).unwrap();
        let grid = crate::offset::shrink_on_grid(&set, step, tol).unwrap();
        assert_eq!(grid.len(), poly.len(), "same loops");
        let (ga, pa) = (polyline::set_area(&grid), polyline::set_area(&poly));
        let perimeter: f64 = poly.iter().map(|p| polyline::perimeter(p)).sum();
        assert!((ga - pa).abs() < perimeter * step / 32.0, "areas {ga:.2} vs {pa:.2}");
    }
}

#[test]
fn scanline_clips_to_region_with_hole() {
    let outer = rect(Vec2::new(0.0, 0.0), Vec2::new(10.0, 10.0));
    let hole: Vec<Vec2> = rect(Vec2::new(4.0, 4.0), Vec2::new(6.0, 6.0)).into_iter().rev().collect();
    let spans = polyline::scanline(&[outer, hole], 5.0);
    assert_eq!(spans.len(), 2);
    assert!(close(spans[0].0, 0.0, 1e-9) && close(spans[0].1, 4.0, 1e-9));
    assert!(close(spans[1].0, 6.0, 1e-9) && close(spans[1].1, 10.0, 1e-9));
}

#[test]
fn drop_cutter_on_box_top_edge_and_side() {
    let m = DropMesh::new(&box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 20.0, 10.0)));
    let t = flat(6.0);
    // Over the middle: the top face.
    let c = m.drop_z(&t, Vec2::new(10.0, 10.0), -100.0).unwrap();
    assert!(close(c.z, 10.0, 1e-9), "{}", c.z);
    // Partly over the edge (x = 21, radius 3 reaches to 18): still the top.
    let c = m.drop_z(&t, Vec2::new(21.0, 10.0), -100.0).unwrap();
    assert!(close(c.z, 10.0, 1e-9), "{}", c.z);
    // Beyond the edge: nothing.
    assert!(m.drop_z(&t, Vec2::new(24.0, 10.0), -100.0).is_none());
    // Ball tool over the edge at x = 22: the ball (r=3) touches the vertical edge line x=20,
    // z=10 at horizontal distance 2: tip z = 10 - (3 - sqrt(9 - 4)) = 10 - 0.7639.
    let b = ball(6.0);
    let c = m.drop_z(&b, Vec2::new(22.0, 10.0), -100.0).unwrap();
    assert!(close(c.z, 10.0 - (3.0 - 5f64.sqrt()), 1e-6), "{}", c.z);
    // Bull nose r=3, corner 1 at x = 22.5: the torus's centre circle (radius 2) comes within
    // 0.5 of the edge, so the ball of radius 1 sits sqrt(1 - 0.25) above it: tip z = 9.866.
    let mut bn = Tool::new(3, "bull", ToolKind::BullNose { corner_radius: 1.0 }, 6.0);
    bn.flute_length = 10.0;
    let c = m.drop_z(&bn, Vec2::new(22.5, 10.0), -100.0).unwrap();
    assert!(close(c.z, 10.0 - 1.0 + 0.75f64.sqrt(), 1e-6), "{}", c.z);
    // Directly over the edge the flat part reaches it: tip z = 10.
    let c = m.drop_z(&bn, Vec2::new(22.0, 10.0), -100.0).unwrap();
    assert!(close(c.z, 10.0, 1e-6), "{}", c.z);
    // Over the corner vertex (20, 20, 10) with the ball at (22, 22): rho = 2√2.
    let c = m.drop_z(&b, Vec2::new(22.0, 22.0), -100.0).unwrap();
    let rho = (8.0f64).sqrt();
    assert!(close(c.z, 10.0 - (3.0 - (9.0 - rho * rho).sqrt()), 1e-6), "{}", c.z);
}

#[test]
fn drop_cutter_on_sphere_matches_offset_sphere() {
    let r = 10.0;
    let m = DropMesh::new(&sphere_mesh(Vec3::new(0.0, 0.0, 0.0), r, 96));
    let b = ball(4.0);
    // A ball of radius 2 touching a sphere of radius 10: centre at distance 12. At x=5 the
    // centre height is sqrt(144 - 25); tip is 2 lower. The mesh is faceted so allow 0.05.
    let c = m.drop_z(&b, Vec2::new(5.0, 0.0), -100.0).unwrap();
    let want = (144.0f64 - 25.0).sqrt() - 2.0;
    assert!(close(c.z, want, 0.05), "{} vs {want}", c.z);
    // Flat tool at the pole: touches the sphere top.
    let f = flat(4.0);
    let c = m.drop_z(&f, Vec2::new(0.0, 0.0), -100.0).unwrap();
    assert!(close(c.z, 10.0, 0.02), "{}", c.z);
}

#[test]
fn drop_cutter_in_a_tilted_frame() {
    // A box dropped along -x: the frame's z is world x.
    let m = DropMesh::new(&box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 20.0, 10.0)));
    let frame = Frame::new(Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)).unwrap();
    let c = m.drop(&flat(4.0), &frame, Vec2::new(10.0, 5.0), -100.0).unwrap();
    assert!(close(c.z, 20.0, 1e-9), "{}", c.z);
}

#[test]
fn heightmap_contours_of_a_cone() {
    let mut b = solidcraft_geom::Aabb2::default();
    b.add(Vec2::new(-10.0, -10.0));
    b.add(Vec2::new(10.0, 10.0));
    let h = HeightMap::from_fn(b, 0.1, |p| 10.0 - p.len()).unwrap();
    let loops = h.contours(5.0);
    assert_eq!(loops.len(), 1);
    // A circle of radius 5.
    assert!(close(polyline::set_area(&loops), 25.0 * std::f64::consts::PI, 0.5), "{}", polyline::set_area(&loops));
    assert!(polyline::is_ccw(&loops[0]));
}

fn heights(top: f64, bottom: f64) -> ResolvedHeights {
    ResolvedHeights { clearance: top + 10.0, retract: top + 5.0, feed: top + 2.0, top, bottom }
}

fn ctx_2d<'a>(tool: &'a Tool, loops: Vec<Vec<Vec2>>, h: ResolvedHeights) -> Context<'a> {
    Context {
        tool,
        model: None,
        fixtures: None,
        model_bounds: Aabb3::default(),
        stock: StockShape::Box { min: Vec3::new(-50.0, -50.0, -10.0), max: Vec3::new(50.0, 50.0, 0.0) },
        frame: Frame::IDENTITY,
        heights: h,
        geometry: ResolvedGeometry { loops: polyline::normalize_set(&loops), ..Default::default() },
        tolerance: 0.01,
        stock_to_leave_radial: 0.0,
        stock_to_leave_axial: 0.0,
        rest: None,
        rest_floor: None,
        boundary: crate::boundary::Plan::fixed(crate::boundary::Source::Selection, crate::boundary::Containment::Outside),
        boundary_cache: Default::default(),
        fibre: None,
        accelerated: Default::default(),
    }
}

fn op(kind: OpKind) -> Operation {
    Operation {
        id: 1,
        name: "op".into(),
        enabled: true,
        tool: 1,
        orientation: None,
        geometry: Geometry::Loops { loops: Vec::new() },
        heights: Heights::default(),
        linking: Default::default(),
        tolerance: 0.01,
        stock_to_leave_radial: 0.0,
        stock_to_leave_axial: 0.0,
        rest_machining: false,
        boundary: Default::default(),
        gentle_tips: Default::default(),
        kind,
    }
}

fn cutting_bounds(tp: &Toolpath) -> (Vec3, Vec3) {
    let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut hi = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for m in tp.moves.iter().filter(|m| m.kind == MoveKind::Cut) {
        lo = lo.min(m.to);
        hi = hi.max(m.to);
    }
    (lo, hi)
}

#[test]
fn pocket_2d_stays_inside_and_reaches_the_bottom() {
    let tool = flat(6.0);
    let ctx = ctx_2d(&tool, vec![rect(Vec2::new(0.0, 0.0), Vec2::new(40.0, 30.0))], heights(0.0, -6.0));
    let o = op(OpKind::Pocket2d { stepover: 2.0, stepdown: 3.0, direction: Default::default(), inside_out: true, finishing_stepover: 0.0 });
    let (tp, notice) = generate(&o, &ctx).unwrap();
    assert!(!tp.is_empty());
    let (lo, hi) = cutting_bounds(&tp);
    // Tool centre stays 3 mm (radius) inside the walls.
    assert!(lo.x >= 3.0 - 1e-6 && lo.y >= 3.0 - 1e-6 && hi.x <= 37.0 + 1e-6 && hi.y <= 27.0 + 1e-6, "{lo:?} {hi:?}");
    assert!(close(lo.z, -6.0, 1e-9), "{}", lo.z);
    assert_eq!(notice.values["levels"], 2);
    assert_eq!(notice.status(), "ok", "{:?}", notice.issues);
    // Every cutting move is below the top; every rapid is at or above the retract height
    // unless it is the descent to the feed height.
    for m in &tp.moves {
        if m.kind == MoveKind::Cut {
            assert!(m.to.z <= 0.0 + 1e-9);
        }
    }
}

#[test]
fn pocket_with_a_stepover_over_the_radius_leaves_no_islands() {
    // A 12 mm tool at a 9 mm stepover in a 42 x 26 pocket: the tool centre's area is 30 x 14,
    // its middle 7 mm in, short of the second ring (9 mm in). The rings alone left a band
    // 6..8 mm in uncut (the user's Flat Finish islands, 2026-11-22).
    let tool = flat(12.0);
    let ctx = ctx_2d(&tool, vec![rect(Vec2::new(0.0, 0.0), Vec2::new(42.0, 26.0))], heights(0.0, -1.0));
    let o = op(OpKind::Pocket2d { stepover: 9.0, stepdown: 1.0, direction: Default::default(), inside_out: true, finishing_stepover: 0.0 });
    let (tp, _) = generate(&o, &ctx).unwrap();
    let cuts: Vec<(Vec2, Vec2)> = tp
        .moves
        .windows(2)
        .filter(|w| w[1].kind == MoveKind::Cut)
        .map(|w| (Vec2::new(w[0].to.x, w[0].to.y), Vec2::new(w[1].to.x, w[1].to.y)))
        .collect();
    // Every point of the pocket floor is under the tool somewhere (within its radius of a cut).
    let mut missed = Vec::new();
    for j in 0..=26 {
        for i in 0..=42 {
            let q = Vec2::new(f64::from(i), f64::from(j));
            let near = cuts.iter().any(|(a, b)| polyline::point_segment(q, *a, *b).0 <= 6.0 + 1e-6);
            if !near {
                missed.push(q);
            }
        }
    }
    // The pocket's corners are rounded by the tool: only points within the corner fillets
    // (farther than the radius from both walls' tool paths) may be missed.
    missed.retain(|q| {
        let cx = if q.x < 21.0 { 6.0 } else { 36.0 };
        let cy = if q.y < 13.0 { 6.0 } else { 20.0 };
        let in_corner = (q.x < 6.0 || q.x > 36.0) && (q.y < 6.0 || q.y > 20.0);
        !(in_corner && q.dist(Vec2::new(cx, cy)) > 6.0 - 1e-6)
    });
    assert!(missed.is_empty(), "uncut: {missed:?}");
}

#[test]
fn pocket_too_small_for_tool_reports_an_issue() {
    let tool = flat(12.0);
    let ctx = ctx_2d(&tool, vec![rect(Vec2::new(0.0, 0.0), Vec2::new(10.0, 10.0))], heights(0.0, -2.0));
    let o = op(OpKind::Pocket2d { stepover: 2.0, stepdown: 3.0, direction: Default::default(), inside_out: true, finishing_stepover: 0.0 });
    let (tp, notice) = generate(&o, &ctx).unwrap();
    assert!(tp.is_empty());
    assert!(notice.issues.iter().any(|i| i.code == "tool_too_large"), "{:?}", notice.issues);
}

#[test]
fn contour_2d_outside_offsets_by_the_radius() {
    let tool = flat(6.0);
    let ctx = ctx_2d(&tool, vec![rect(Vec2::new(0.0, 0.0), Vec2::new(40.0, 30.0))], heights(0.0, -5.0));
    let o = op(OpKind::Contour2d {
        side: crate::ops::Side::Outside,
        stepdown: 5.0,
        direction: Default::default(),
        roughing_passes: 0,
        roughing_stepover: 0.0,
        finishing_passes: 1,
        finishing_stepover: 0.0,
        tabs: 0,
        tab_width: 0.0,
        tab_height: 0.0,
    });
    let (tp, _) = generate(&o, &ctx).unwrap();
    let (lo, hi) = cutting_bounds(&tp);
    assert!(close(lo.x, -3.0, 1e-6) && close(hi.x, 43.0, 1e-6) && close(lo.y, -3.0, 1e-6) && close(hi.y, 33.0, 1e-6), "{lo:?} {hi:?}");
    // Climb on an outer contour: clockwise. Signed area of the cut loop's XY is negative.
    let xy: Vec<Vec2> = tp.moves.iter().filter(|m| m.kind == MoveKind::Cut).map(|m| Vec2::new(m.to.x, m.to.y)).collect();
    assert!(polyline::signed_area(&xy) < 0.0);
}

#[test]
fn face_covers_the_stock() {
    let tool = flat(10.0);
    let mut ctx = ctx_2d(&tool, Vec::new(), heights(0.0, -1.0));
    ctx.stock = StockShape::Box { min: Vec3::new(0.0, 0.0, -10.0), max: Vec3::new(50.0, 30.0, 0.0) };
    let o = op(OpKind::Face { stepover: 8.0, stepdown: 1.0, angle_deg: 0.0, direction: crate::ops::Direction::Both, extension: 0.0 });
    let (tp, _) = generate(&o, &ctx).unwrap();
    let (lo, hi) = cutting_bounds(&tp);
    assert!(lo.x <= -4.9 && hi.x >= 54.9, "{lo:?} {hi:?}");
    assert!(close(lo.z, -1.0, 1e-9));
}

#[test]
fn drill_cycles_and_canned_post() {
    let mut tool = Tool::new(5, "drill 5", ToolKind::Drill { tip_angle_deg: 118.0 }, 5.0);
    tool.flute_length = 40.0;
    tool.overall_length = 60.0;
    let mut ctx = ctx_2d(&tool, Vec::new(), heights(0.0, -10.0));
    ctx.geometry.holes = vec![Vec3::new(10.0, 10.0, 0.0), Vec3::new(30.0, 10.0, 0.0)];
    ctx.geometry.hole_diameter = 5.0;
    let o = op(OpKind::Drill {
        cycle: crate::toolpath::DrillCycleKind::Peck,
        peck: 3.0,
        dwell_s: 0.0,
        pitch: 0.0,
        break_through: 0.0,
        optimize_order: true,
    });
    let (tp, notice) = generate(&o, &ctx).unwrap();
    assert_eq!(tp.cycles.len(), 2);
    assert_eq!(notice.values["holes"], 2);
    assert!(close(tp.stats(5000.0, None).min_z, -10.0, 1e-9));
    let prog = post_program(&Post::generic(), &Machine::three_axis(), "holes", &[PostOperation { name: "drill", tool: &tool, toolpath: &tp }], 0.01)
        .unwrap();
    assert!(prog.gcode.contains("G83"), "{}", prog.gcode);
    assert!(prog.gcode.contains("Q3.0"), "{}", prog.gcode);
    assert!(prog.gcode.contains("T5 M6"), "{}", prog.gcode);
    assert!(prog.gcode.ends_with("M30\n%\n"), "{}", prog.gcode);
}

fn ctx_3d<'a>(tool: &'a Tool, mesh: &'a DropMesh, h: ResolvedHeights) -> Context<'a> {
    Context {
        tool,
        model: Some(mesh),
        fixtures: None,
        model_bounds: mesh.bounds,
        stock: StockShape::Box {
            min: Vec3::new(mesh.bounds.min.x - 2.0, mesh.bounds.min.y - 2.0, mesh.bounds.min.z),
            max: Vec3::new(mesh.bounds.max.x + 2.0, mesh.bounds.max.y + 2.0, mesh.bounds.max.z + 2.0),
        },
        frame: Frame::IDENTITY,
        heights: h,
        geometry: ResolvedGeometry::default(),
        tolerance: 0.05,
        stock_to_leave_radial: 0.0,
        stock_to_leave_axial: 0.0,
        rest: None,
        rest_floor: None,
        boundary: crate::boundary::Plan::fixed(crate::boundary::Source::Stock, crate::boundary::Containment::Outside),
        boundary_cache: Default::default(),
        fibre: None,
        accelerated: Default::default(),
    }
}

/// A finely faceted height field `z = f(x, y)` over a rectangle, `n` facets along each side.
fn height_mesh(lo: Vec2, hi: Vec2, nx: usize, ny: usize, f: impl Fn(f64, f64) -> f64) -> Mesh {
    let mut pos = Vec::new();
    let mut tris = Vec::new();
    for j in 0..=ny {
        for i in 0..=nx {
            let (x, y) = (lo.x + (hi.x - lo.x) * i as f64 / nx as f64, lo.y + (hi.y - lo.y) * j as f64 / ny as f64);
            pos.push(Vec3::new(x, y, f(x, y)));
        }
    }
    let idx = |i: usize, j: usize| (j * (nx + 1) + i) as u32;
    for j in 0..ny {
        for i in 0..nx {
            tris.push([idx(i, j), idx(i + 1, j), idx(i + 1, j + 1)]);
            tris.push([idx(i, j), idx(i + 1, j + 1), idx(i, j + 1)]);
        }
    }
    Mesh { positions: pos, normals: Vec::new(), triangles: tris, ..Default::default() }
}

/// A saddle `z = k x y` over a square, finely faceted: its slope grows with the distance from
/// the middle and its level lines cross the circles of equal slope.
fn saddle_mesh(half: f64, k: f64, n: usize) -> Mesh {
    height_mesh(Vec2::new(-half, -half), Vec2::new(half, half), n, n, |x, y| k * x * y)
}

/// The runs of cutting moves of a toolpath, each with the point it starts from.
fn cutting_runs(tp: &Toolpath) -> Vec<Vec<Vec3>> {
    let mut runs: Vec<Vec<Vec3>> = Vec::new();
    let mut cur: Vec<Vec3> = Vec::new();
    let mut at: Option<Vec3> = None;
    for m in &tp.moves {
        if m.kind == MoveKind::Cut {
            if cur.is_empty()
                && let Some(a) = at
            {
                cur.push(a);
            }
            cur.push(m.to);
        } else if cur.len() >= 2 {
            runs.push(std::mem::take(&mut cur));
        } else {
            cur.clear();
        }
        at = Some(m.to);
    }
    if cur.len() >= 2 {
        runs.push(cur);
    }
    runs
}

#[test]
fn steep_and_shallow_passes_end_on_the_same_slope_line() {
    // On a saddle the 40 degree line is (nearly) a circle that both the raster rows and the
    // level lines cross. Every pass that stops there stops where the slope is 40 degrees: on
    // one shared line, not each at its last sample (up to a sample spacing, over a degree of
    // slope here, off it: the two sets of ends then left a ridge between them).
    let mesh = DropMesh::new(&saddle_mesh(25.0, 0.05, 100));
    let tool = ball(10.0);
    let mut ctx = ctx_3d(&tool, &mesh, heights(32.0, -32.0));
    ctx.tolerance = 0.05;
    let o = op(OpKind::SteepShallow {
        threshold_deg: 40.0,
        steep_stepdown: 1.0,
        shallow_stepover: 1.0,
        angle_deg: 0.0,
        steep_first: true,
        steep_direction: crate::ops::Direction::Climb,
    });
    let (tp, _) = generate(&o, &ctx).unwrap();
    let cl = |p: Vec2| ctx.drop(&tool, p, -100.0).map_or(-100.0, |c| c.z);
    let slope = |p: Vec2| {
        let h = 0.25;
        let zx = (cl(p + Vec2::new(h, 0.0)) - cl(p - Vec2::new(h, 0.0))) / (2.0 * h);
        let zy = (cl(p + Vec2::new(0.0, h)) - cl(p - Vec2::new(0.0, h))) / (2.0 * h);
        zx.hypot(zy).atan().to_degrees()
    };
    let (mut steep_ends, mut shallow_ends, mut worst) = (0, 0, 0.0f64);
    for run in cutting_runs(&tp) {
        let level = run.iter().all(|p| (p.z - run[0].z).abs() < 1e-9);
        for end in [run[0], run[run.len() - 1]] {
            let e = Vec2::new(end.x, end.y);
            // Ends inside the saddle, away from its rim, and near the limit: the seam.
            if e.len() > 19.0 {
                continue;
            }
            let s = slope(e);
            if (s - 40.0).abs() > 4.0 {
                continue;
            }
            if level {
                steep_ends += 1;
            } else {
                shallow_ends += 1;
            }
            worst = worst.max((s - 40.0).abs());
        }
    }
    assert!(steep_ends > 10 && shallow_ends > 10, "{steep_ends} steep, {shallow_ends} shallow ends at the seam");
    assert!(worst < 0.5, "a pass ends {worst:.2} degrees off the 40 degree line");
}

#[test]
fn parallel_finishing_follows_a_sphere() {
    let mesh = DropMesh::new(&sphere_mesh(Vec3::new(0.0, 0.0, 0.0), 10.0, 64));
    let tool = ball(4.0);
    let ctx = ctx_3d(&tool, &mesh, heights(12.0, 0.0));
    let o = op(OpKind::Parallel { stepover: 2.0, angle_deg: 0.0, direction: crate::ops::Direction::Both, slope_min_deg: 0.0, slope_max_deg: 90.0 });
    let (tp, notice) = generate(&o, &ctx).unwrap();
    assert!(!tp.is_empty());
    // Cuts over the sphere sit on the offset sphere (radius 12, tip 2 lower): check the
    // highest cut point is the pole.
    let top = tp.moves.iter().filter(|m| m.kind == MoveKind::Cut).map(|m| m.to.z).fold(f64::NEG_INFINITY, f64::max);
    assert!(close(top, 10.0, 0.1), "{top}");
    for m in tp.moves.iter().filter(|m| m.kind == MoveKind::Cut) {
        let d = Vec2::new(m.to.x, m.to.y).len();
        if d < 8.0 {
            let want = (144.0 - d * d).sqrt() - 2.0;
            assert!(close(m.to.z, want, 0.15), "{:?} want z {want}", m.to);
        }
    }
    assert!(notice.values["passes"].as_u64().unwrap() >= 5);
}

/// A 10 mm wide, 10 mm tall block right across a 40 x 20 x 2 mm plate: its boxes and its mesh.
/// The block's walls stand at x = 15 and x = 25.
fn block_on_a_plate() -> ([(Vec3, Vec3); 2], Mesh) {
    let boxes = [(Vec3::new(0.0, 0.0, 0.0), Vec3::new(40.0, 20.0, 2.0)), (Vec3::new(15.0, 0.0, 2.0), Vec3::new(25.0, 20.0, 12.0))];
    let mut part = Mesh::default();
    for (lo, hi) in boxes {
        let b = box_mesh(lo, hi);
        let base = part.positions.len() as u32;
        part.positions.extend(b.positions);
        part.normals.extend(b.normals);
        part.triangles.extend(b.triangles.iter().map(|t| [t[0] + base, t[1] + base, t[2] + base]));
    }
    (boxes, part)
}

#[test]
fn steep_shallow_runs_waterlines_down_vertical_walls() {
    // A vertical wall is a cliff in the CL map, a drop within a cell or two, not a slope:
    // smoothed together with the flats on either side it read as a gentle slope, waterline
    // dropped it, and raster rows along the wall left it standing. Waterlines must run down
    // both walls of the block, and finish them, whichever way the raster rows run.
    let (_, part) = block_on_a_plate();
    let mesh = DropMesh::new(&part);
    let tools = [ball(6.0), Tool::new(3, "bull", ToolKind::BullNose { corner_radius: 1.0 }, 8.0), flat(6.0)];
    for tool in &tools {
        let (r, rc) = (tool.radius(), tool.corner_radius());
        for angle in [0.0, 90.0] {
            let mut ctx = ctx_3d(tool, &mesh, heights(14.0, 0.0));
            ctx.tolerance = 0.02;
            let o = op(OpKind::SteepShallow {
                threshold_deg: 40.0,
                steep_stepdown: 0.5,
                shallow_stepover: 0.5,
                angle_deg: angle,
                steep_first: true,
                steep_direction: crate::ops::Direction::Climb,
            });
            let (tp, _) = generate(&o, &ctx).unwrap();
            let what = format!("{} at {angle} degrees", tool.name);
            // Levels whose waterlines run along each wall, the tool against it: at each level the
            // level moves beside the wall (in one run or several, gaps under 0.5 mm, which the
            // tool's width covers) span its length.
            let runs = cutting_runs(&tp);
            for wall_x in [15.0 - r, 25.0 + r] {
                let mut spans: Vec<(f64, f64, f64)> = Vec::new();
                for run in &runs {
                    for w in run.windows(2) {
                        let (a, b) = (w[0], w[1]);
                        if (a.z - b.z).abs() < 1e-9 && (a.x - wall_x).abs() < 0.05 && (b.x - wall_x).abs() < 0.05 {
                            spans.push((a.z, a.y.min(b.y), a.y.max(b.y)));
                        }
                    }
                }
                spans.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
                let mut levels = 0;
                let mut k = 0;
                while k < spans.len() {
                    let z = spans[k].0;
                    let mut reach = f64::NEG_INFINITY;
                    let mut covered = true;
                    while k < spans.len() && (spans[k].0 - z).abs() < 1e-6 {
                        let (_, lo, hi) = spans[k];
                        if lo > 3.0 && lo > reach + 0.5 && reach < 17.0 {
                            covered = false;
                        }
                        reach = reach.max(hi);
                        k += 1;
                    }
                    if covered && reach > 17.0 && z > 2.2 && z < 9.0 {
                        levels += 1;
                    }
                }
                assert!(levels >= 12, "{what}: waterlines at {levels} levels down the wall at x = {wall_x}");
            }
            // Material left on the walls: at points on each wall, the horizontal gap to the
            // nearest tool position along the cutting moves (tool positions every 0.05 mm,
            // bucketed by y; those within a radius along the wall are searched).
            let mut by_y: std::collections::HashMap<i64, Vec<Vec3>> = std::collections::HashMap::new();
            let mut from: Option<Vec3> = None;
            for m in &tp.moves {
                if let (MoveKind::Cut, Some(a)) = (m.kind, from) {
                    let n = ((m.to - a).len() / 0.05).ceil().max(1.0) as usize;
                    for k in 0..=n {
                        let p = a.lerp(m.to, k as f64 / n as f64);
                        by_y.entry((p.y / 0.1).round() as i64).or_default().push(p);
                    }
                }
                from = Some(m.to);
            }
            let mut worst = (0.0f64, Vec3::new(0.0, 0.0, 0.0));
            for wall in [15.0, 25.0] {
                for yi in 0..=28 {
                    let y = 3.0 + yi as f64 * 0.5;
                    // From above the plate's fillet (the tool's corner can't reach into it) to
                    // just below the block's top.
                    let mut z = 2.0 + rc + 0.5;
                    while z <= 11.5 + 1e-9 {
                        let b = (y / 0.1).round() as i64;
                        let reach = (r / 0.1).ceil() as i64 + 1;
                        let gap = (b - reach..=b + reach)
                            .filter_map(|k| by_y.get(&k))
                            .flatten()
                            .filter(|c| z >= c.z)
                            .map(|c| Vec2::new(c.x - wall, c.y - y).len() - tool.radius_at(z - c.z).min(r))
                            .fold(f64::INFINITY, f64::min);
                        if gap > worst.0 {
                            worst = (gap, Vec3::new(wall, y, z));
                        }
                        z += 0.5;
                    }
                }
            }
            assert!(worst.0 < 0.05, "{what}: {:.3} mm left on the wall at {:?}", worst.0, worst.1);
        }
    }
}

#[test]
fn a_loop_that_leaves_the_range_at_its_start_is_not_closed() {
    // A square loop (its first point repeated at the end) that leaves the range only at that
    // first point: one piece, as long as the loop (two points lost, two crossings gained), but
    // open, so the pass does not cut across the gap.
    let pts: Vec<Vec3> = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0), (0.0, 0.0)].iter().map(|&(x, y)| Vec3::new(x, y, 1.0)).collect();
    let margin = |p: Vec2| p.len() - 1.0;
    let (pieces, whole) = crate::ops::three_d::split_where(&pts, |_| true, margin);
    assert_eq!(pieces.len(), 1);
    assert_eq!(pieces[0].len(), pts.len());
    assert!(!whole);
    let (pieces, whole) = crate::ops::three_d::split_where(&pts, |_| true, |_| 1.0);
    assert!(whole && pieces.len() == 1 && pieces[0].len() == pts.len());
}

#[test]
fn parallel_finishing_climbs_a_step_without_cutting_into_it() {
    // A tall block on a plate: the ball climbs 10 mm round the block's edge within one
    // sample spacing, and a straight move between samples cut across that turn into the block.
    let (boxes, part) = block_on_a_plate();
    let mesh = DropMesh::new(&part);
    let tool = ball(6.0);
    let mut ctx = ctx_3d(&tool, &mesh, heights(14.0, 0.0));
    ctx.tolerance = 0.01;
    let o = op(OpKind::Parallel { stepover: 4.0, angle_deg: 0.0, direction: crate::ops::Direction::Both, slope_min_deg: 0.0, slope_max_deg: 90.0 });
    let (tp, _) = generate(&o, &ctx).unwrap();
    // How far the ball, its tip at `p`, reaches into the boxes: its radius less the distance
    // from its centre to the nearest box.
    let into = |p: Vec3| {
        let c = Vec3::new(p.x, p.y, p.z + 3.0);
        let d = boxes
            .iter()
            .map(|(lo, hi)| {
                let q = Vec3::new(c.x.clamp(lo.x, hi.x), c.y.clamp(lo.y, hi.y), c.z.clamp(lo.z, hi.z));
                (c - q).len()
            })
            .fold(f64::INFINITY, f64::min);
        3.0 - d
    };
    let mut worst = 0.0_f64;
    let mut from: Option<Vec3> = None;
    for m in &tp.moves {
        if let (MoveKind::Cut, Some(a)) = (m.kind, from) {
            for k in 1..40 {
                worst = worst.max(into(a.lerp(m.to, k as f64 / 40.0)));
            }
        }
        from = Some(m.to);
    }
    assert!(worst <= 0.03, "the ball cuts {worst} mm into the part");
}

/// True when no edge of the loops crosses another.
fn loops_are_simple(set: &[polyline::Poly]) -> bool {
    let segs: Vec<(usize, usize, usize, Vec2, Vec2)> =
        set.iter().enumerate().flat_map(|(l, p)| (0..p.len()).map(move |i| (l, i, p.len(), p[i], p[(i + 1) % p.len()]))).collect();
    for (x, a) in segs.iter().enumerate() {
        for b in &segs[x + 1..] {
            let near = a.0 == b.0 && (a.1 + 1 == b.1 || (a.1 == 0 && b.1 + 1 == b.2));
            if !near && polyline::segments_intersect(a.3, a.4, b.3, b.4, 0.0).is_some() {
                return false;
            }
        }
    }
    true
}

fn scallop_rings_on(
    mesh: &DropMesh,
    tool: &Tool,
    boundary: &[polyline::Poly],
    stepover: f64,
    rule: crate::ops::scallop_rings::Rule,
) -> Vec<Vec<polyline::Poly>> {
    let eval = |p: Vec2| match mesh.drop(tool, &Frame::IDENTITY, p, -50.0) {
        Some(c) => (Vec3::new(p.x, p.y, c.z), c.normal),
        None => (Vec3::new(p.x, p.y, -50.0), Vec3::new(0.0, 0.0, 1.0)),
    };
    let grow = crate::ops::scallop_rings::Grow {
        stepover,
        spacing: stepover * 0.5,
        radius: tool.radius(),
        rule,
        tolerance: 0.01,
        eval: &eval,
        edge: None,
        reach: 0.0,
    };
    crate::ops::scallop_rings::rings(boundary, &grow).unwrap().levels
}

#[test]
fn scallop_rings_on_a_sphere_are_evenly_spaced_circles() {
    use crate::ops::scallop_rings::Rule;
    // A ball of radius 2 on a sphere of radius 10 runs on a sphere of radius 12. Rings from a
    // circle about the pole are circles of latitude.
    let mesh = DropMesh::new(&sphere_mesh(Vec3::new(0.0, 0.0, 0.0), 10.0, 192));
    let tool = ball(4.0);
    let boundary = vec![polyline::circle(Vec2::new(0.0, 0.0), 8.0, 0.001)];
    let so = 0.8;
    // The distance rule: one stepover between the tool's positions. The cusp rule: the ridge a
    // stepover leaves on a flat, which on this crown (the passes fan apart below the tool) is
    // the tool positions sqrt(12/10) stepovers apart.
    for (rule, want) in [(Rule::Distance, so), (Rule::Cusp, so * (12.0f64 / 10.0).sqrt())] {
        let rings = scallop_rings_on(&mesh, &tool, &boundary, so, rule);
        assert!(rings.len() >= 8, "{rule:?}: {} rings", rings.len());
        let mut last: Option<f64> = None;
        for ring in rings.iter().take(rings.len() - 3) {
            assert_eq!(ring.len(), 1, "{rule:?}");
            let radii: Vec<f64> = ring[0].iter().map(|p| p.len()).collect();
            let (lo, hi) = radii.iter().fold((f64::INFINITY, 0.0f64), |(l, h), r| (l.min(*r), h.max(*r)));
            assert!(hi - lo < 0.06, "{rule:?}: a ring is out of round by {}", hi - lo);
            // Points on a ring sit evenly along it.
            let gaps: Vec<f64> = (0..ring[0].len()).map(|i| ring[0][i].dist(ring[0][(i + 1) % ring[0].len()])).collect();
            let (glo, ghi) = gaps.iter().fold((f64::INFINITY, 0.0f64), |(l, h), g| (l.min(*g), h.max(*g)));
            assert!(ghi <= so * 0.5 + 1e-9 && glo > ghi * 0.9, "{rule:?}: gaps {glo}..{ghi}");
            let r = (lo + hi) * 0.5;
            if let Some(prev) = last {
                // Chord between the tool positions at plan radii `prev` and `r` on the R = 12 sphere.
                let chord = 2.0 * 12.0 * (((prev / 12.0).asin() - (r / 12.0).asin()) * 0.5).sin();
                assert!((chord - want).abs() < want * 0.05, "{rule:?}: rings {chord} apart, want {want}");
            }
            last = Some(r);
        }
        assert!(rings.iter().all(|r| loops_are_simple(r)), "{rule:?}");
    }
}

#[test]
fn scallop_rings_meet_on_a_spine_and_split_at_a_neck_without_crossing() {
    use crate::ops::scallop_rings::Rule;
    let mesh = DropMesh::new(&box_mesh(Vec3::new(-40.0, -40.0, -5.0), Vec3::new(40.0, 40.0, 0.0)));
    let tool = ball(4.0);
    let so = 1.0;
    // A long strip: the fronts from its two long sides meet on the centre line.
    let strip = vec![rect(Vec2::new(-20.0, -5.2), Vec2::new(20.0, 5.2))];
    for rule in [Rule::Distance, Rule::Cusp] {
        let rings = scallop_rings_on(&mesh, &tool, &strip, so, rule);
        assert!(rings.iter().all(|r| !r.is_empty() && loops_are_simple(r)), "{rule:?}");
        // 0.5, 1.5 … 4.5 in from the edge, then the closing ring for the strip left between.
        assert!((5..=7).contains(&rings.len()), "{rule:?}: {} rings", rings.len());
        let all: Vec<polyline::Poly> = rings.iter().flatten().cloned().collect();
        let grid = polyline::SegmentGrid::new(&all);
        // No point of the strip is farther from a ring than the passes on a flat are apart.
        let mut worst: f64 = 0.0;
        for i in 0..=400 {
            for j in 0..=20 {
                let p = Vec2::new(-19.5 + 39.0 * i as f64 / 400.0, -4.7 + 9.4 * j as f64 / 20.0);
                worst = worst.max(grid.distance(p));
            }
        }
        assert!(worst <= so * 0.75, "{rule:?}: a point is {worst} mm from the nearest ring");
        // Each ring lies inside the one before.
        for w in rings.windows(2) {
            assert!(w[1].iter().flatten().all(|p| polyline::set_contains(&w[0], *p) || polyline::distance_to_set(&w[0], *p) < 1e-6), "{rule:?}");
        }
    }
    // Two discs joined by a neck: the ring pinches off in the neck and goes on as two.
    let mut dumbbell: polyline::Poly = Vec::new();
    for k in 0..=80 {
        let a = (20.0 + 320.0 * k as f64 / 80.0).to_radians();
        dumbbell.push(Vec2::new(-12.0, 0.0) + Vec2::from_angle(a) * 8.0);
    }
    for k in 0..=80 {
        let a = (20.0 + 320.0 * k as f64 / 80.0).to_radians();
        dumbbell.push(Vec2::new(12.0, 0.0) + Vec2::from_angle(a) * -8.0);
    }
    let dumbbell = polyline::normalize_set(&[dumbbell]);
    let rings = scallop_rings_on(&mesh, &tool, &dumbbell, so, Rule::Distance);
    assert_eq!(rings[0].len(), 1);
    assert!(rings.iter().any(|r| r.len() == 2), "the ring never split: {:?}", rings.iter().map(Vec::len).collect::<Vec<_>>());
    assert!(rings.iter().all(|r| loops_are_simple(r)));
    assert!(rings.len() >= 7 && rings.len() <= 12, "{}", rings.len());
}

#[test]
fn scallop_finishing_follows_a_sphere_ring_by_ring() {
    let mesh = DropMesh::new(&sphere_mesh(Vec3::new(0.0, 0.0, 0.0), 10.0, 64));
    let tool = ball(4.0);
    let mut ctx = ctx_3d(&tool, &mesh, heights(12.0, 0.0));
    ctx.geometry.loops = vec![polyline::circle(Vec2::new(0.0, 0.0), 8.0, 0.01)];
    ctx.boundary = crate::boundary::Plan::fixed(crate::boundary::Source::Selection, crate::boundary::Containment::Center);
    let o = op(OpKind::Scallop { stepover: 1.0, direction: crate::ops::Direction::Climb });
    let (tp, notice) = generate(&o, &ctx).unwrap();
    assert!(notice.values["rings"].as_u64().unwrap() >= 7, "{:?}", notice.values);
    let mut cuts = 0;
    for m in tp.moves.iter().filter(|m| m.kind == MoveKind::Cut) {
        let d = Vec2::new(m.to.x, m.to.y).len();
        assert!(d < 8.0, "{:?} is outside the boundary", m.to);
        assert!(close(m.to.z, (144.0 - d * d).sqrt() - 2.0, 0.1), "{:?}", m.to);
        cuts += 1;
    }
    assert!(cuts > 100);
    // One plunge: every ring is reached from the last along the surface.
    assert_eq!(tp.moves.iter().filter(|m| m.kind == MoveKind::Plunge).count(), 1);
}

/// A dome (a sphere's cap, 10.4 mm across its foot) on a 30 mm square slab.
fn dome_on_a_slab() -> Mesh {
    let mut dome = sphere_mesh(Vec3::new(0.0, 0.0, -6.0), 12.0, 96);
    dome.triangles.retain(|t| t.iter().all(|i| dome.positions[*i as usize].z >= -1e-9));
    let slab = box_mesh(Vec3::new(-15.0, -15.0, -3.0), Vec3::new(15.0, 15.0, 0.0));
    let base = dome.positions.len() as u32;
    dome.positions.extend(slab.positions);
    dome.normals.extend(slab.normals);
    dome.triangles.extend(slab.triangles.iter().map(|t| [t[0] + base, t[1] + base, t[2] + base]));
    dome
}

/// Scallop on `mesh` with a 6 mm ball, 0.8 mm stepover and 0.01 mm tolerance, within
/// `boundary`, by `rule`.
fn scallop_on(mesh: &DropMesh, boundary: crate::boundary::Plan, rule: crate::ops::scallop_rings::Rule) -> (Toolpath, crate::notice::Notice) {
    let tool = ball(6.0);
    let mut ctx = ctx_3d(&tool, mesh, heights(mesh.bounds.max.z, mesh.bounds.min.z));
    ctx.tolerance = 0.01;
    ctx.boundary = boundary;
    let o = op(OpKind::Scallop { stepover: 0.8, direction: crate::ops::Direction::Climb });
    crate::ops::three_d::scallop_with(&o, &ctx, 0.8, crate::ops::Direction::Climb, rule).unwrap()
}

/// How often a cutting pass turns by more than 20 degrees in plan.
fn sharp_turns(tp: &Toolpath) -> usize {
    let cuts: Vec<Vec2> = tp.moves.iter().filter(|m| m.kind == MoveKind::Cut).map(|m| Vec2::new(m.to.x, m.to.y)).collect();
    cuts.windows(3)
        .filter(|w| {
            let (a, b) = (w[1] - w[0], w[2] - w[1]);
            a.len() > 1e-6 && b.len() > 1e-6 && (a.dot(b) / a.len() / b.len()).clamp(-1.0, 1.0).acos().to_degrees() > 20.0
        })
        .count()
}

fn plunges(tp: &Toolpath) -> usize {
    tp.moves.iter().filter(|m| m.kind == MoveKind::Plunge).count()
}

/// The most material a 6 mm ball's toolpath leaves on `mesh` within `half` of the middle in x
/// and y (simulated on a 0.1 mm grid), and where.
fn most_left_within(mesh: &DropMesh, tp: &Toolpath, half: f64) -> (f64, Vec2) {
    let tool = ball(6.0);
    let ctx = ctx_3d(&tool, mesh, heights(mesh.bounds.max.z, mesh.bounds.min.z));
    let mut stock = StockMap::new(&ctx.stock, 0.1).unwrap();
    let model = model_map(mesh, &stock.map, mesh.bounds.min.z - 10.0);
    simulate(&mut stock, &tool, tp, None, Some(&model), Some(mesh), None, 0.01).unwrap();
    let mut worst = (0.0, Vec2::new(0.0, 0.0));
    for j in 0..stock.map.ny {
        for i in 0..stock.map.nx {
            let q = stock.map.point(i, j);
            let left = stock.map.z[j * stock.map.nx + i] - model.z[j * model.nx + i];
            if q.x.abs() <= half && q.y.abs() <= half && left > worst.0 {
                worst = (left, q);
            }
        }
    }
    worst
}

#[test]
fn scallop_finishes_a_bumpy_terrain_without_leaving_an_area_uncut() {
    use crate::boundary::{Containment, Plan, Source};
    use crate::ops::scallop_rings::Rule;
    // Quads 0.75 mm across at random heights up to 3 mm: the ridge a 6 mm ball leaves is nearly
    // nothing over each bump and deep in each hollow, and changes faster along a ring than a
    // ring can follow. Grown by ridge height alone, the rings folded over and whole loops were
    // dropped: 10 rings and 10 plunges where the distance rule makes 19 and 1, and an area round
    // (-2.2, -0.8) left 4.6 mm high.
    let mesh = DropMesh::new(&terrain_mesh(40, 30.0, 3));
    let part = Plan::fixed(Source::Part, Containment::Center);
    let (by_distance, _) = scallop_on(&mesh, part.clone(), Rule::Distance);
    let (tp, notice) = scallop_on(&mesh, part, Rule::Cusp);
    assert!(plunges(&tp) <= plunges(&by_distance) + 1, "{} plunges, {} by distance", plunges(&tp), plunges(&by_distance));
    assert!(notice.values["rings"].as_u64().unwrap() >= 15, "{:?}", notice.values);
    assert!(notice.issues.iter().all(|i| i.code != "scallop_uncut"), "{:?}", notice.issues);
    assert!(notice.issues.iter().any(|i| i.code == "scallop_rule"), "{:?}", notice.issues);
    // No island: nothing inside the part's edge (where the ball cannot reach the hollows)
    // stands higher than the distance rule leaves.
    let (left, at) = most_left_within(&mesh, &tp, 11.0);
    let (left_by_distance, _) = most_left_within(&mesh, &by_distance, 11.0);
    assert!(left <= left_by_distance + 0.1, "{left} mm left at {at:?}, {left_by_distance} by distance");
    // The same with the part grown to the outside and with the stock as the boundary (31 and
    // 19 plunges before).
    for plan in [Plan::fixed(Source::Part, Containment::Outside), Plan::fixed(Source::Stock, Containment::Center)] {
        let (tp, notice) = scallop_on(&mesh, plan.clone(), Rule::Cusp);
        assert!(plunges(&tp) <= 2, "{plan:?}: {} plunges", plunges(&tp));
        assert!(notice.issues.iter().all(|i| i.code != "scallop_uncut"), "{plan:?}: {:?}", notice.issues);
    }
}

#[test]
fn scallop_by_ridge_height_turns_about_as_often_as_by_distance_on_a_dome() {
    use crate::boundary::{Containment, Plan, Source};
    use crate::ops::scallop_rings::Rule;
    // Where the dome meets the slab the ball leaves a fillet no step removes; the ridge rule
    // crowded the passes into that corner, unevenly from point to point (384 turns over 20
    // degrees against 119 by distance).
    let mesh = DropMesh::new(&dome_on_a_slab());
    let part = Plan::fixed(Source::Part, Containment::Center);
    let (by_distance, _) = scallop_on(&mesh, part.clone(), Rule::Distance);
    let (tp, _) = scallop_on(&mesh, part, Rule::Cusp);
    assert!(sharp_turns(&tp) * 4 <= sharp_turns(&by_distance) * 5, "{} turns, {} by distance", sharp_turns(&tp), sharp_turns(&by_distance));
    assert_eq!(plunges(&tp), 1);
    // And it still leaves less than the distance rule.
    let (left, _) = most_left_within(&mesh, &tp, 14.0);
    let (left_by_distance, _) = most_left_within(&mesh, &by_distance, 14.0);
    assert!(left < left_by_distance, "{left} mm left, {left_by_distance} by distance");
}

#[test]
fn scallop_rings_that_stop_short_of_the_middle_leave_a_gap_it_can_find() {
    // One ring round a 20 mm square and nothing inside it: the middle is 10 mm from the ring.
    let rings = crate::ops::scallop_rings::Rings {
        levels: vec![vec![rect(Vec2::new(-10.0, -10.0), Vec2::new(10.0, 10.0))]],
        parents: vec![vec![None]],
        stepped: 0,
        fell_back: 0,
    };
    let (gap, at) = rings.widest_gap(0.4).unwrap();
    assert!(close(gap, 10.0, 0.3) && at.len() < 0.3, "{gap} at {at:?}");
}

#[test]
fn scallop_with_a_ball_reaches_the_faces_edges_on_center_and_runs_outside_on_outside() {
    use crate::boundary::{Containment, Plan, Source};
    use crate::ops::scallop_rings::Rule;
    let mesh = DropMesh::new(&dome_on_a_slab());
    let reach = |tp: &Toolpath| tp.moves.iter().filter(|m| m.kind == MoveKind::Cut).map(|m| m.to.x.abs().max(m.to.y.abs())).fold(0.0, f64::max);
    // `center`: the slab's top runs flat to its edge, so the ball's centre stops on the edge.
    let (center, _) = scallop_on(&mesh, Plan::fixed(Source::Part, Containment::Center), Rule::Cusp);
    assert!(close(reach(&center), 15.0, 0.1), "{}", reach(&center));
    // `outside`: the outline grown by the radius, half a stepover in.
    let (outside, _) = scallop_on(&mesh, Plan::fixed(Source::Part, Containment::Outside), Rule::Cusp);
    assert!(close(reach(&outside), 15.0 + 3.0 - 0.4, 0.1), "{}", reach(&outside));
}

#[test]
fn scallop_reaching_the_faces_edges_keeps_to_the_stock() {
    use crate::boundary::{Containment, Plan, Source};
    // The stock is 20 mm wide, the slab 30 mm: the boundary is the slab's outline clipped to
    // the stock grown by the tool's radius (13 mm from the middle). The first ring follows the
    // faces' edges at 15 mm; the passes and the links between them keep to the boundary's
    // clip, not to the part's outline grown by a radius and a stepover.
    let mesh = DropMesh::new(&dome_on_a_slab());
    let tool = ball(6.0);
    let mut ctx = ctx_3d(&tool, &mesh, heights(mesh.bounds.max.z, mesh.bounds.min.z));
    ctx.tolerance = 0.01;
    ctx.stock = StockShape::Box { min: Vec3::new(-10.0, -15.0, -3.0), max: Vec3::new(10.0, 15.0, 6.0) };
    ctx.boundary = Plan::fixed(Source::Part, Containment::Center);
    let o = op(OpKind::Scallop { stepover: 0.8, direction: crate::ops::Direction::Climb });
    let (tp, _) = generate(&o, &ctx).unwrap();
    let out = tp.moves.iter().filter(|m| m.kind != MoveKind::Rapid).map(|m| m.to.x.abs()).fold(0.0, f64::max);
    assert!(out <= 13.0 + 0.02, "a move {out} mm from the middle, past the stock grown by the radius");
    assert!(out >= 12.5, "{out}");
}

#[test]
fn a_three_axis_finish_reports_a_shank_or_holder_that_meets_the_part() {
    // Waterlines round a block 25 mm tall: the flutes run along its walls, and at the lower
    // levels the parts above them reach the block too.
    let mesh = DropMesh::new(&box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 20.0, 25.0)));
    let run = |tool: &Tool| {
        let mut ctx = ctx_3d(tool, &mesh, heights(25.0, 0.0));
        ctx.stock = StockShape::Box { min: Vec3::new(-8.0, -8.0, 0.0), max: Vec3::new(28.0, 28.0, 25.0) };
        let o = op(OpKind::Contour3d {
            stepdown: 5.0,
            direction: Default::default(),
            slope_min_deg: 0.0,
            slope_max_deg: 90.0,
            flat_area_detection: false,
        });
        let (tp, _) = generate(&o, &ctx).unwrap();
        let mut stock = StockMap::new(&ctx.stock, 0.25).unwrap();
        simulate(&mut stock, tool, &tp, None, None, Some(&mesh), None, 0.01).unwrap()
    };
    let mut tool = flat(6.0);
    (tool.flute_length, tool.overall_length) = (10.0, 40.0);
    // A shank as wide as the tool slides along the walls it finishes: no collision.
    let rep = run(&tool);
    assert_eq!((rep.shank_collisions, rep.holder_collisions), (0, 0), "{rep:?}");
    // A shank 8 mm across is 1 mm into the wall wherever it is beside it: at the levels more
    // than the flutes' length below the block's top.
    tool.shank_diameter = 8.0;
    let rep = run(&tool);
    assert!(rep.shank_collisions > 0, "{rep:?}");
    let notice = rep.notice();
    assert!(notice.issues.iter().any(|i| i.code == "shank_collision"), "{:?}", notice.issues);
    // A holder 20 mm across, 20 mm above the tip, reaches the block at the lowest levels; 40
    // mm above it, never.
    tool.shank_diameter = 6.0;
    (tool.overall_length, tool.holder_diameter) = (20.0, 20.0);
    let rep = run(&tool);
    assert!(rep.holder_collisions > 0 && rep.shank_collisions == 0, "{rep:?}");
    tool.overall_length = 40.0;
    assert_eq!(run(&tool).holder_collisions, 0);
}

#[test]
fn scallop_follows_the_edges_of_a_part_narrower_than_a_stepover() {
    use crate::boundary::{Containment, Plan, Source};
    // The first ring runs half a stepover in, so it ends where the 60 mm tip is a stepover wide
    // (x 48): a 6 mm end mill's centre came no nearer the tip than that, the last 9 mm were out
    // of every pass's reach, and no warning said so. The tool now runs along the tip's edges.
    let mesh = DropMesh::new(&thin_tip());
    for tool in [flat(6.0), Tool::new(3, "bull", ToolKind::BullNose { corner_radius: 1.0 }, 6.0)] {
        let mut ctx = ctx_3d(&tool, &mesh, heights(mesh.bounds.max.z, mesh.bounds.min.z));
        ctx.tolerance = 0.01;
        ctx.boundary = Plan::fixed(Source::Part, Containment::Center);
        let (tp, notice) = generate(&op(OpKind::Scallop { stepover: 0.8, direction: crate::ops::Direction::Both }), &ctx).unwrap();
        let reach = tp.moves.iter().filter(|m| m.kind == MoveKind::Cut).map(|m| m.to.x).fold(f64::MIN, f64::max);
        assert!(reach > 57.0, "{}: the tool came no nearer the tip than x {reach:.2}", tool.name);
        assert!(notice.values["ridge_max"].as_f64().unwrap() < 0.1, "{}: {:?}", tool.name, notice.values);
        assert!(notice.issues.iter().all(|i| i.code != "scallop_uncut" && i.code != "scallop_ridges"), "{}: {:?}", tool.name, notice.issues);
    }
}

#[test]
fn what_a_finish_leaves_standing_is_read_from_exact_drops() {
    use crate::ops::three_d::left_standing;
    // A flat top, and passes of a 6 mm ball along it 0.8 mm apart, from y -10 to 10.
    let mesh = DropMesh::new(&box_mesh(Vec3::new(-15.0, -15.0, -3.0), Vec3::new(15.0, 15.0, 0.0)));
    let tool = ball(6.0);
    let eval = |p: Vec2| {
        let c = mesh.drop_z(&tool, p, -10.0).map_or(-10.0, |c| c.z);
        (Vec3::new(p.x, p.y, c), Vec3::new(0.0, 0.0, 1.0))
    };
    let surface = |_: Vec2| Some(0.0);
    let area = vec![rect(Vec2::new(-10.0, -10.0), Vec2::new(10.0, 10.0))];
    let passes = |skip: &dyn Fn(f64) -> bool| -> Vec<crate::linking::Pass> {
        (0..=25)
            .map(|k| -10.0 + 0.8 * k as f64)
            .filter(|y| !skip(*y))
            .map(|y| crate::linking::Pass { points: vec![Vec3::new(-10.0, y, 0.0), Vec3::new(10.0, y, 0.0)], closed: false })
            .collect()
    };
    let read = |p: &[crate::linking::Pass]| left_standing(p, &tool, &area, &area, 0.2, 0.05, &eval, &surface).unwrap();
    // All the passes: the ridge a 0.8 mm stepover leaves (0.027 mm), nothing over 0.05 mm.
    let all = read(&passes(&|_| false));
    assert!(all.highest < 0.035 && all.over == 0.0 && all.unreached == 0.0, "{:?} {} {}", all.highest, all.over, all.unreached);
    // One pass left out (y 0.4): the ridge between passes 1.6 mm apart, 0.108 mm high on its
    // crest (0.083 mm on the grid's points 0.1 mm to either side).
    let one = read(&passes(&|y| (y - 0.4).abs() < 0.1));
    let crest = 3.0 - (9.0f64 - 0.64).sqrt();
    assert!(one.highest > 0.08 && one.highest <= crest + 1e-6 && (one.at.y - 0.4).abs() < 0.3 && one.over > 0.0, "{} at {:?}", one.highest, one.at);
    assert_eq!(one.unreached, 0.0);
    // Ten left out (y -3.6 to 3.6): a band 2.8 mm wide that no pass comes within 3 mm of.
    let band = read(&passes(&|y| y.abs() < 4.0));
    assert!(close(band.unreached, 2.8 * 20.0, 6.0) && band.highest == 3.0, "{} mm² unreached, {}", band.unreached, band.highest);
}

#[test]
fn scallop_warns_of_the_steps_a_flat_bottom_leaves_on_a_slope() {
    use crate::boundary::{Containment, Plan, Source};
    // A roof sloping 39 degrees. A flat end mill rests on its rim, and each pass a stepover down
    // the slope leaves a step about the stepover times the slope's sine; a ball leaves the ridge
    // the stepover promises.
    let mesh = DropMesh::new(&height_field(Vec2::new(-12.0, -20.0), Vec2::new(12.0, 20.0), 48, |x, _| 10.0 - x.abs() * 0.8));
    let run = |tool: &Tool| {
        let mut ctx = ctx_3d(tool, &mesh, heights(mesh.bounds.max.z, mesh.bounds.min.z));
        ctx.tolerance = 0.01;
        ctx.boundary = Plan::fixed(Source::Part, Containment::Center);
        generate(&op(OpKind::Scallop { stepover: 0.8, direction: crate::ops::Direction::Both }), &ctx).unwrap().1
    };
    let flat_notice = run(&flat(6.0));
    let ridge = flat_notice.values["ridge_max"].as_f64().unwrap();
    assert!(ridge > 0.2, "{ridge}");
    let warning = flat_notice.issues.iter().find(|i| i.code == "scallop_ridges").expect("warned");
    assert!(warning.message.contains("ball end mill"), "{}", warning.message);
    let ball_notice = run(&ball(6.0));
    assert!(ball_notice.values["ridge_max"].as_f64().unwrap() < 0.06, "{:?}", ball_notice.values);
    assert!(ball_notice.issues.iter().all(|i| i.code != "scallop_ridges"), "{:?}", ball_notice.issues);
}

#[test]
fn waterline_contours_of_a_box_are_rectangles_offset_by_the_radius() {
    let mesh = DropMesh::new(&box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 20.0, 10.0)));
    let tool = flat(4.0);
    let mut ctx = ctx_3d(&tool, &mesh, heights(10.0, 0.0));
    ctx.stock = StockShape::Box { min: Vec3::new(-6.0, -6.0, 0.0), max: Vec3::new(26.0, 26.0, 10.0) };
    let o =
        op(OpKind::Contour3d { stepdown: 5.0, direction: Default::default(), slope_min_deg: 0.0, slope_max_deg: 90.0, flat_area_detection: false });
    let (tp, notice) = generate(&o, &ctx).unwrap();
    assert_eq!(notice.values["levels"], 2);
    let (lo, hi) = cutting_bounds(&tp);
    // Tool centre 2 mm (radius) off the walls, within the map's cell.
    assert!(close(lo.x, -2.0, 0.3) && close(hi.x, 22.0, 0.3), "{lo:?} {hi:?}");
    assert!(close(lo.z, 0.0, 1e-9) && close(hi.z, 5.0, 1e-9));
}

#[test]
fn zigzag_waterlines_finish_one_wall_before_the_next() {
    // Two boxes: climb waterlines go from one to the other at every level; zigzag ones run
    // down one box, then the other, stepping down along the wall.
    let mut two = box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 20.0, 10.0));
    let b = box_mesh(Vec3::new(40.0, 0.0, 0.0), Vec3::new(60.0, 20.0, 10.0));
    let base = two.positions.len() as u32;
    two.positions.extend(b.positions);
    two.normals.extend(b.normals);
    two.triangles.extend(b.triangles.iter().map(|t| [t[0] + base, t[1] + base, t[2] + base]));
    let mesh = DropMesh::new(&two);
    let tool = ball(4.0);
    let mut ctx = ctx_3d(&tool, &mesh, heights(10.0, 0.0));
    ctx.stock = StockShape::Box { min: Vec3::new(-6.0, -6.0, 0.0), max: Vec3::new(66.0, 26.0, 10.0) };
    let run = |direction| {
        let o = op(OpKind::Contour3d { stepdown: 1.0, direction, slope_min_deg: 0.0, slope_max_deg: 90.0, flat_area_detection: false });
        generate(&o, &ctx).unwrap().0
    };
    let rapids = |tp: &Toolpath| tp.moves.iter().filter(|m| m.kind == MoveKind::Rapid).count();
    let climb = run(crate::ops::Direction::Climb);
    let zigzag = run(crate::ops::Direction::Both);
    assert!(rapids(&zigzag) * 3 < rapids(&climb), "zigzag {} rapids, climb {}", rapids(&zigzag), rapids(&climb));
    // The same levels are cut, and the first box is finished before the tool moves to the second.
    let cut_len = |tp: &Toolpath| tp.moves.iter().filter(|m| m.kind == MoveKind::Cut).count();
    assert!(cut_len(&zigzag) > 0 && close(cutting_bounds(&zigzag).0.z, cutting_bounds(&climb).0.z, 1e-9));
    let side: Vec<bool> = zigzag.moves.iter().filter(|m| m.kind == MoveKind::Cut).map(|m| m.to.x > 30.0).collect();
    assert_eq!(side.windows(2).filter(|w| w[0] != w[1]).count(), 1, "the tool goes between the boxes more than once");
    // Joining levels along the wall does not cut into the boxes.
    let cell = crate::simulate::stock_cell(&ctx.stock, 0.05).unwrap();
    let mut stock = StockMap::new(&ctx.stock, cell).unwrap();
    let model = model_map(&mesh, &stock.map, -1.0);
    let rep = simulate(&mut stock, &tool, &zigzag, None, Some(&model), Some(&mesh), None, 0.05).unwrap();
    assert_eq!(rep.gouge_cells, 0, "{rep:?}");
}

/// Feed moves that run down a wall: cuts and links that fall more than `fall` and at least four
/// times as far as they go sideways.
fn feeds_down_walls(tp: &Toolpath, fall: f64) -> Vec<(Vec3, Vec3)> {
    let mut at: Option<Vec3> = None;
    let mut out = Vec::new();
    for m in &tp.moves {
        if let (Some(a), MoveKind::Cut | MoveKind::Link) = (at, m.kind)
            && a.z - m.to.z > fall
            && a.z - m.to.z > 4.0 * Vec2::new(a.x, a.y).dist(Vec2::new(m.to.x, m.to.y))
        {
            out.push((a, m.to));
        }
        at = Some(m.to);
    }
    out
}

#[test]
fn waterlines_down_an_outer_wall_stay_whole_and_never_run_down_it_to_the_floor() {
    // Around a part the boundary is the outline grown by the tool's radius: the very line the
    // tool runs on against an outer wall. Points settled on the wall fell in and out of the
    // boundary, each level broke into pieces (or was lost, with stock to leave), and each piece
    // was joined to the next by a link that ran down the wall to the floor and back up.
    use crate::boundary::{Containment, Plan, Source};
    use crate::ops::Direction;
    let mesh = DropMesh::new(&box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 20.0, 10.0)));
    for tool in [ball(6.0), flat(6.0)] {
        for (source, leave) in [(Source::Part, 0.0), (Source::Part, 0.1), (Source::Stock, 0.0)] {
            for direction in [Direction::Both, Direction::Climb] {
                let mut ctx = ctx_3d(&tool, &mesh, heights(10.0, 0.0));
                ctx.tolerance = 0.03;
                ctx.boundary = Plan::fixed(source, Containment::Outside);
                ctx.stock_to_leave_radial = leave;
                ctx.stock_to_leave_axial = leave;
                let what = format!("{} {source:?} {direction:?}, {leave} mm to leave", tool.name);
                let o = op(OpKind::Contour3d { stepdown: 1.0, direction, slope_min_deg: 0.0, slope_max_deg: 90.0, flat_area_detection: false });
                let (tp, _) = generate(&o, &ctx).unwrap();
                let down = feeds_down_walls(&tp, 1.6);
                assert!(down.is_empty(), "{what}: {} feed moves down the wall, the first {:?}", down.len(), down.first());
                let (retracts, _) = rapid_stats(&tp);
                assert!(retracts <= 2, "{what}: {retracts} retracts");
                // Every level goes all the way round: four sides and four quarter circles.
                let round = 80.0 + std::f64::consts::TAU * (tool.radius() + leave);
                for level in 1..=6 {
                    let z = f64::from(level);
                    let length: f64 = cutting_runs(&tp)
                        .iter()
                        .flat_map(|r| r.windows(2))
                        .filter(|w| (w[0].z - z).abs() < 1e-6 && (w[1].z - z).abs() < 1e-6)
                        .map(|w| w[0].dist(w[1]))
                        .sum();
                    assert!((length - round).abs() < 0.03 * round, "{what}: {length:.1} mm cut at z {z}, {round:.1} mm round the box");
                }
                let (into_part, _, at) = deepest_cut_into(&tp, &tool, &mesh, &[], 0.06);
                assert!(into_part <= 0.1, "{what}: the tool goes {into_part} mm into the part at {at:?}");
            }
        }
        // Steep and Shallow runs the same waterlines.
        let mut ctx = ctx_3d(&tool, &mesh, heights(10.0, 0.0));
        ctx.tolerance = 0.03;
        ctx.boundary = Plan::fixed(Source::Part, Containment::Outside);
        let o = op(OpKind::SteepShallow {
            threshold_deg: 40.0,
            steep_stepdown: 1.0,
            shallow_stepover: 1.0,
            angle_deg: 0.0,
            steep_first: true,
            steep_direction: Direction::Both,
        });
        let (tp, _) = generate(&o, &ctx).unwrap();
        let down = feeds_down_walls(&tp, 1.6);
        assert!(down.is_empty(), "{} steep and shallow: {} feed moves down the wall, the first {:?}", tool.name, down.len(), down.first());
    }
}

/// Four bosses of different heights on a plate: three boxes and a half sphere, `gap` apart.
fn bosses_mesh(gap: f64) -> Mesh {
    let w = 20.0;
    let (a, b) = (5.0, 5.0 + w + gap);
    let size = b + w + 5.0;
    let mut all = box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(size, size, 5.0));
    let parts = [
        box_mesh(Vec3::new(a, a, 5.0), Vec3::new(a + w, a + w, 15.0)),
        box_mesh(Vec3::new(b, a, 5.0), Vec3::new(b + w, a + w, 25.0)),
        box_mesh(Vec3::new(a, b, 5.0), Vec3::new(a + w, b + w, 20.0)),
        sphere_mesh(Vec3::new(b + w / 2.0, b + w / 2.0, 5.0), w / 2.0, 24),
    ];
    for m in parts {
        let base = all.positions.len() as u32;
        all.positions.extend(m.positions);
        all.triangles.extend(m.triangles.iter().map(|t| [t[0] + base, t[1] + base, t[2] + base]));
    }
    all.normals.clear();
    all
}

/// Retracts (rapid or retract moves that go up) and the total length of those moves.
fn rapid_stats(tp: &Toolpath) -> (usize, f64) {
    let mut at: Option<Vec3> = None;
    let (mut ups, mut len) = (0, 0.0);
    for m in &tp.moves {
        if matches!(m.kind, MoveKind::Rapid | MoveKind::Retract)
            && let Some(a) = at
        {
            len += m.to.dist(a);
            if m.to.z > a.z + 1e-9 {
                ups += 1;
            }
        }
        at = Some(m.to);
    }
    (ups, len)
}

#[test]
fn zigzag_steep_waterlines_never_cost_more_air_than_climb() {
    // A slope limit cuts each level of a flat end mill's waterlines into short pieces. Chained
    // one by one, zigzag wandered across the bosses' corners and took longer than climb.
    let mesh = DropMesh::new(&bosses_mesh(6.0));
    for tool in [flat(6.0), ball(6.0)] {
        let ctx = ctx_3d(&tool, &mesh, heights(25.0, 0.0));
        let run = |steep_direction| {
            let o = op(OpKind::SteepShallow {
                threshold_deg: 0.0,
                steep_stepdown: 0.5,
                shallow_stepover: 0.0,
                angle_deg: 0.0,
                steep_first: true,
                steep_direction,
            });
            let (tp, notice) = generate(&o, &ctx).unwrap();
            let (retracts, rapid) = rapid_stats(&tp);
            (retracts, rapid, notice.values["time_s"].as_f64().unwrap_or(f64::NAN))
        };
        let climb = run(crate::ops::Direction::Climb);
        let both = run(crate::ops::Direction::Both);
        let name = tool.name.clone();
        assert!(both.0 <= climb.0, "{name}: {} retracts with both, {} with climb", both.0, climb.0);
        assert!(both.1 <= climb.1, "{name}: {:.0} mm of rapids with both, {:.0} with climb", both.1, climb.1);
        assert!(both.2 <= climb.2, "{name}: {:.0} s with both, {:.0} s with climb", both.2, climb.2);
    }
}

#[test]
fn pocket3d_roughs_around_a_box_without_gouging_it() {
    let mesh = DropMesh::new(&box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 20.0, 10.0)));
    let tool = flat(6.0);
    let mut ctx = ctx_3d(&tool, &mesh, heights(12.0, 0.0));
    ctx.stock = StockShape::Box { min: Vec3::new(-10.0, -10.0, 0.0), max: Vec3::new(30.0, 30.0, 12.0) };
    let o = op(OpKind::Pocket3d { stepover: 3.0, stepdown: 4.0, direction: Default::default(), flat_area_detection: true, order_by_depth: false });
    let (tp, notice) = generate(&o, &ctx).unwrap();
    assert!(!tp.is_empty());
    assert_eq!(notice.status(), "ok", "{:?}", notice.issues);
    // No cutting move below z = 10 with the tool within its radius of the box's footprint
    // (the roughing region is one map cell conservative, so allow 0.3 mm).
    for m in tp.moves.iter().filter(|m| m.is_cutting()) {
        let dx = (0.0 - m.to.x).max(m.to.x - 20.0).max(0.0);
        let dy = (0.0 - m.to.y).max(m.to.y - 20.0).max(0.0);
        let d = (dx * dx + dy * dy).sqrt();
        assert!(!(d < 3.0 - 0.3 && m.to.z < 10.0 - 1e-6), "gouge at {:?} (d = {d})", m.to);
    }
    // Simulate: the stock around the box is removed down to z = 0 and the box is not gouged.
    let cell = crate::simulate::stock_cell(&ctx.stock, 0.05).unwrap();
    let mut stock = StockMap::new(&ctx.stock, cell).unwrap();
    let model = model_map(&mesh, &stock.map, -1.0);
    let rep = simulate(&mut stock, &tool, &tp, None, Some(&model), Some(&mesh), None, 0.05).unwrap();
    assert_eq!(rep.gouge_cells, 0, "{rep:?}");
    assert_eq!(rep.rapid_collisions, 0, "{rep:?}");
    // Stock volume 40·40·12 = 19200 minus the box 4000 = 15200 to remove; the tool cannot
    // reach the corner fillets of radius 3 at the box's vertical edges, nor past the stock
    // outline the toolpath did not visit. Expect most of it gone.
    assert!(rep.removed_volume_mm3 > 14_000.0, "{rep:?}");
    // Every cell more than 0.6 mm from the box's walls and outside the corner fillets a 3 mm
    // tool must leave is cut to the floor; the lip along the walls is under 0.6 mm wide.
    for j in 0..stock.map.ny {
        for i in 0..stock.map.nx {
            let z = stock.map.get(i, j).unwrap_or(f64::NEG_INFINITY);
            if !z.is_finite() {
                continue;
            }
            let p = stock.map.point(i, j);
            let dx = (0.0 - p.x).max(p.x - 20.0).max(0.0);
            let dy = (0.0 - p.y).max(p.y - 20.0).max(0.0);
            let near_corner = dx > 0.0 && dy > 0.0 && (dx * dx + dy * dy).sqrt() < 3.5;
            let in_box = p.x >= 0.0 && p.x <= 20.0 && p.y >= 0.0 && p.y <= 20.0;
            if !in_box && !near_corner && dx.max(dy) > 0.6 {
                assert!(z <= 0.3, "stock left at {p:?}: z = {z}");
            }
        }
    }
}

#[test]
fn heights_resolve_and_validate() {
    let h = Heights::default();
    let r = h.resolve((-10.0, 0.0), (-8.0, 0.0)).unwrap();
    assert!(close(r.clearance, 10.0, 1e-9) && close(r.top, 0.0, 1e-9) && close(r.bottom, -8.0, 1e-9));
    let bad = Heights { bottom: crate::linking::Height::new(crate::linking::HeightRef::StockTop, 5.0), ..Heights::default() };
    assert!(bad.resolve((-10.0, 0.0), (-8.0, 0.0)).is_err());
}

#[test]
fn trunnion_inverse_kinematics_round_trips() {
    let m = Machine::trunnion_ac();
    for (a, c) in [(0.0, 0.0), (30.0, 45.0), (-60.0, 120.0), (90.0, -30.0), (15.0, 180.0)] {
        let t = forward_axis(&m.kinematics, a, c);
        let sols = inverse_angles(&m.kinematics, t, 1e-9).unwrap();
        let ok = sols.iter().any(|(p, s)| {
            let f = forward_axis(&m.kinematics, *p, *s);
            (f - t).len() < 1e-7
        });
        assert!(ok, "a={a} c={c} t={t:?} sols={sols:?}");
    }
    // Vertical tool: a = 0.
    let sols = inverse_angles(&m.kinematics, Vec3::new(0.0, 0.0, 1.0), 1e-9).unwrap();
    assert!(close(sols[0].0, 0.0, 1e-9));
    // A 3-axis machine cannot tilt.
    assert!(inverse_angles(&Kinematics::ThreeAxis, Vec3::new(0.0, 1.0, 1.0), 1e-9).is_err());
}

#[test]
fn four_axis_rotary_angles_and_machine_coordinates() {
    let m = Machine::four_axis_a();
    // Tool pointing along +y in the workpiece: the table turned so that the tool (machine +z)
    // appears along +y: A = 90° on a table axis along x. (sign by convention of forward_axis)
    let t = Vec3::new(0.0, 1.0, 0.0);
    let sols = inverse_angles(&m.kinematics, t, 1e-9).unwrap();
    let f = forward_axis(&m.kinematics, sols[0].0, sols[0].1);
    assert!((f - t).len() < 1e-9, "{f:?}");
    // An axis out of the YZ plane is unreachable.
    assert!(inverse_angles(&m.kinematics, Vec3::new(1.0, 0.0, 1.0), 1e-9).is_err());
    // Machine coordinates of a tip at (5, 10, 0) pointing along +y: rotated about x so the tip
    // lies on the machine's z axis above the pivot: y = 0, z = 10.
    let mut tp = Toolpath::new();
    tp.push(crate::toolpath::Move::new(MoveKind::Cut, Vec3::new(5.0, 10.0, 0.0), 500.0).with_axis(t)).unwrap();
    let posted = post_kinematics(&m, &tp, 1e-6).unwrap();
    let p = posted.last().unwrap().pose;
    assert!(close(p.xyz.x, 5.0, 1e-9) && close(p.xyz.y, 0.0, 1e-9) && close(p.xyz.z, 10.0, 1e-9), "{p:?}");
}

#[test]
fn linearisation_subdivides_non_tcp_moves() {
    let mut m = Machine::trunnion_ac();
    m.tcp = false;
    m.linearisation_tolerance = 0.01;
    let mut tp = Toolpath::new();
    tp.push(crate::toolpath::Move::new(MoveKind::Cut, Vec3::new(20.0, 0.0, 0.0), 500.0).with_axis(Vec3::new(0.0, 0.0, 1.0))).unwrap();
    let tilted = Vec3::new(0.0, (30f64).to_radians().sin(), (30f64).to_radians().cos());
    tp.push(crate::toolpath::Move::new(MoveKind::Cut, Vec3::new(20.0, 10.0, 0.0), 500.0).with_axis(tilted)).unwrap();
    let posted = post_kinematics(&m, &tp, 1e-6).unwrap();
    assert!(posted.len() > 2, "{}", posted.len());
    // Every intermediate pose maps back to a tip on the straight line within tolerance.
    for p in &posted {
        let tip = crate::machine::workpiece_tip(&m.kinematics, p.pose.xyz, p.pose.primary_deg, p.pose.secondary_deg);
        assert!(close(tip.x, 20.0, 0.02) && close(tip.z, 0.0, 0.02), "{tip:?}");
    }
    let mut tcp = m.clone();
    tcp.tcp = true;
    let posted = post_kinematics(&tcp, &tp, 1e-6).unwrap();
    assert_eq!(posted.len(), 2);
}

#[test]
fn rotary_operation_points_the_tool_at_the_axis() {
    // A cylinder of radius 10 along x from a box mesh is not round; use a sphere centred on the
    // axis: every radial drop lands at radius 10 + 2 (ball of radius 2 → tip at 10).
    let mesh = DropMesh::new(&sphere_mesh(Vec3::new(0.0, 0.0, 0.0), 10.0, 64));
    let tool = ball(4.0);
    let mut ctx = ctx_3d(&tool, &mesh, heights(12.0, -12.0));
    ctx.stock = StockShape::Cylinder { axis: crate::setup::Axis::X, radius: 12.0, start: -12.0, end: 12.0 };
    let o = op(OpKind::Rotary { along_axis: true, stepover: 30.0, angle_from_deg: 0.0, angle_to_deg: 360.0, inner_radius: 0.0 });
    let (tp, notice) = generate(&o, &ctx).unwrap();
    assert!(!tp.is_empty(), "{notice:?}");
    for m in tp.moves.iter().filter(|m| m.kind == MoveKind::Cut) {
        // The axis is radial (perpendicular to x) and the tip sits along it.
        assert!(m.axis.x.abs() < 1e-9);
        let radial = Vec2::new(m.to.y, m.to.z);
        let along = Vec2::new(m.axis.y, m.axis.z);
        assert!(close(radial.normalized().unwrap_or(along).dot(along), 1.0, 1e-6) || radial.len() < 1e-6, "{m:?}");
        if m.to.x.abs() < 6.0 {
            let want = (12f64.powi(2) - m.to.x * m.to.x).sqrt() - 2.0;
            assert!(close(radial.len(), want, 0.15), "{m:?} want r {want}");
        }
    }
    // Posted through a 4-axis machine, every point has y = 0 in machine coordinates.
    let m4 = Machine::four_axis_a();
    let posted = post_kinematics(&m4, &tp, 1e-6).unwrap();
    for p in &posted {
        assert!(close(p.pose.xyz.y, 0.0, 1e-6), "{p:?}");
    }
    let prog = post_program(&Post::fiveaxis(), &m4, "rotary", &[PostOperation { name: "rotary", tool: &tool, toolpath: &tp }], 0.01).unwrap();
    assert!(prog.gcode.contains(" A"), "{}", &prog.gcode[..prog.gcode.len().min(600)]);
}

#[test]
fn swarf_runs_the_tool_side_along_a_tilted_wall() {
    let tool = flat(6.0);
    let mut ctx = ctx_2d(&tool, Vec::new(), heights(10.0, 0.0));
    // A wall from (0,0,0)-(40,0,0) at the bottom to (0,5,10)-(40,5,10) at the top: tilted
    // 26.57° from vertical.
    ctx.geometry.chain_a = vec![Vec3::new(0.0, 0.0, 0.0), Vec3::new(40.0, 0.0, 0.0)];
    ctx.geometry.chain_b = vec![Vec3::new(0.0, 5.0, 10.0), Vec3::new(40.0, 5.0, 10.0)];
    let o = op(OpKind::Swarf { left: false, passes: 1, extension: 0.0, max_tilt_deg: 0.0 });
    let (tp, notice) = generate(&o, &ctx).unwrap();
    let cuts: Vec<_> = tp.moves.iter().filter(|m| m.kind == MoveKind::Cut).collect();
    assert!(!cuts.is_empty(), "{notice:?}");
    let want_axis = Vec3::new(0.0, 5.0, 10.0).normalized().unwrap();
    for m in &cuts {
        assert!((m.axis - want_axis).len() < 1e-6, "{:?}", m.axis);
        // Right of the direction +x with the axis tilted: side = t × axis = (1,0,0)×(0,.447,.894)
        // = (0, -0.894, 0.447): tip at y = -2.68, z = +1.34.
        assert!(close(m.to.y, -3.0 * 0.894427, 1e-3) && close(m.to.z, 3.0 * 0.447214, 1e-3), "{:?}", m.to);
    }
    let prog =
        post_program(&Post::fiveaxis(), &Machine::trunnion_ac(), "swarf", &[PostOperation { name: "swarf", tool: &tool, toolpath: &tp }], 0.01)
            .unwrap();
    assert!(
        prog.gcode.contains(" A") && prog.gcode.contains(" C") || prog.gcode.contains("A-") || prog.gcode.contains("A2") || prog.gcode.contains("A3"),
        "{}",
        prog.gcode
    );
    // A 3-axis post refuses a tilted toolpath.
    assert!(
        post_program(&Post::generic(), &Machine::three_axis(), "swarf", &[PostOperation { name: "swarf", tool: &tool, toolpath: &tp }], 0.01)
            .is_err()
    );
}

#[test]
fn multi_axis_contour_follows_the_sphere_normal() {
    let mesh = DropMesh::new(&sphere_mesh(Vec3::new(0.0, 0.0, 0.0), 10.0, 64));
    let tool = ball(4.0);
    let ctx = ctx_3d(&tool, &mesh, heights(12.0, 0.0));
    let o = op(OpKind::MultiAxisContour {
        stepover: 3.0,
        angle_deg: 0.0,
        lead_deg: 0.0,
        tilt_deg: 0.0,
        max_tilt_deg: 60.0,
        direction: crate::ops::Direction::Both,
    });
    let (tp, notice) = generate(&o, &ctx).unwrap();
    assert!(!tp.is_empty(), "{notice:?}");
    for m in tp.moves.iter().filter(|m| m.kind == MoveKind::Cut) {
        // Tip on the sphere surface with a 2 mm ball: the ball centre is at radius 12 along the
        // axis from the tip (tip = centre - axis·2), so tip + axis·2 has length 12.
        let centre = m.to + m.axis * 2.0;
        if m.to.z > 2.0 {
            assert!(close(centre.len(), 12.0, 0.2), "{m:?} centre {}", centre.len());
            assert!(crate::frame::angle_between(m.axis, Vec3::new(0.0, 0.0, 1.0)).to_degrees() <= 60.0 + 1e-6);
        }
    }
}

#[test]
fn stock_simulation_removes_a_slot() {
    let shape = StockShape::Box { min: Vec3::new(0.0, 0.0, 0.0), max: Vec3::new(50.0, 20.0, 10.0) };
    let mut stock = StockMap::new(&shape, 0.25).unwrap();
    let v0 = stock.volume();
    assert!(close(v0, 10_000.0, 60.0), "{v0}");
    let tool = flat(6.0);
    let mut tp = Toolpath::new();
    tp.rapid(Vec3::new(-5.0, 10.0, 15.0)).unwrap();
    tp.rapid(Vec3::new(-5.0, 10.0, 8.0)).unwrap();
    tp.cut(Vec3::new(55.0, 10.0, 8.0), 500.0).unwrap();
    let rep = simulate(&mut stock, &tool, &tp, None, None, None, None, 0.01).unwrap();
    // A 6 mm wide, 2 mm deep slot across 50 mm: 600 mm³.
    assert!(close(rep.removed_volume_mm3, 600.0, 40.0), "{rep:?}");
    assert_eq!(rep.rapid_collisions, 0);
    // A rapid through the stock is flagged.
    let mut tp2 = Toolpath::new();
    tp2.rapid(Vec3::new(-5.0, 5.0, 5.0)).unwrap();
    tp2.rapid(Vec3::new(55.0, 5.0, 5.0)).unwrap();
    let rep2 = simulate(&mut stock, &tool, &tp2, None, None, None, None, 0.01).unwrap();
    assert_eq!(rep2.rapid_collisions, 1);
}

#[test]
fn post_writes_modal_words_and_tool_changes() {
    let tool = flat(6.0);
    let mut tp = Toolpath::new();
    tp.rapid(Vec3::new(0.0, 0.0, 10.0)).unwrap();
    tp.rapid(Vec3::new(0.0, 0.0, 1.0)).unwrap();
    tp.push(crate::toolpath::Move::new(MoveKind::Plunge, Vec3::new(0.0, 0.0, -2.0), 200.0)).unwrap();
    tp.cut(Vec3::new(30.0, 0.0, -2.0), 800.0).unwrap();
    tp.cut(Vec3::new(30.0, 20.0, -2.0), 800.0).unwrap();
    let prog =
        post_program(&Post::generic(), &Machine::three_axis(), "test", &[PostOperation { name: "slot", tool: &tool, toolpath: &tp }], 0.01).unwrap();
    let g = &prog.gcode;
    assert!(g.contains("G90 G94 G17 G21"));
    assert!(g.contains("T1 M6"));
    assert!(g.contains("S10000 M3"));
    assert!(g.contains("G0 X0.0 Y0.0 Z10.0"), "{g}");
    assert!(g.contains("G1 Z-2.0 F200.0"), "{g}");
    assert!(g.contains("X30.0 F800.0"), "{g}");
    assert!(g.contains("\nY20.0\n"), "{g}");
    let grbl =
        post_program(&Post::grbl(), &Machine::three_axis(), "test", &[PostOperation { name: "slot", tool: &tool, toolpath: &tp }], 0.01).unwrap();
    assert!(!grbl.gcode.contains("M6") && grbl.gcode.contains(";"), "{}", grbl.gcode);
}

#[test]
fn tool_profile_and_validation() {
    let b = ball(10.0);
    assert!(close(b.profile(0.0), 0.0, 1e-12));
    assert!(close(b.profile(5.0), 5.0, 1e-12));
    assert!(close(b.profile(3.0), 5.0 - 4.0, 1e-12));
    let bn = Tool::new(1, "bn", ToolKind::BullNose { corner_radius: 2.0 }, 10.0);
    assert!(close(bn.profile(3.0), 0.0, 1e-12));
    assert!(close(bn.profile(5.0), 2.0, 1e-12));
    let bad = Tool::new(1, "bad", ToolKind::BullNose { corner_radius: 6.0 }, 10.0);
    assert!(bad.validate().is_err());
    let mut neg = flat(6.0);
    neg.feeds.cutting = -1.0;
    assert!(neg.validate().is_err());
    assert!(close(b.radius_at(20.0), 5.0, 1e-12));
    assert!(close(b.radius_at(100.0), 0.0, 1e-12));
}

#[test]
fn hostile_params_never_panic() {
    let tool = flat(6.0);
    let ctx = ctx_2d(&tool, vec![rect(Vec2::new(0.0, 0.0), Vec2::new(40.0, 30.0))], heights(0.0, -6.0));
    for kind in [
        OpKind::Pocket2d { stepover: f64::NAN, stepdown: 3.0, direction: Default::default(), inside_out: true, finishing_stepover: 0.0 },
        OpKind::Pocket2d { stepover: -2.0, stepdown: f64::INFINITY, direction: Default::default(), inside_out: true, finishing_stepover: 0.0 },
        OpKind::Face { stepover: 1e-12, stepdown: 1e-12, angle_deg: f64::NAN, direction: Default::default(), extension: 0.0 },
        OpKind::Parallel { stepover: 0.0, angle_deg: 0.0, direction: Default::default(), slope_min_deg: 0.0, slope_max_deg: 90.0 },
        OpKind::Thread { pitch: 1.0, passes: 1, external: false },
    ] {
        let _ = generate(&op(kind), &ctx);
    }
    assert!(offset_set(&[vec![Vec2::new(0.0, 0.0), Vec2::new(0.0, 0.0)]], 1.0, 0.01).unwrap().is_empty());
    assert!(offset_set(&[rect(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0))], f64::NAN, 0.01).is_err());
    assert!(HeightMap::new(polyline::bounds(&rect(Vec2::new(0.0, 0.0), Vec2::new(1e6, 1e6))), 0.001, 0.0).is_err());
}

#[test]
fn drill_pecks_do_not_rapid_into_stock() {
    let mut tool = Tool::new(5, "drill 6", ToolKind::Drill { tip_angle_deg: 118.0 }, 6.0);
    tool.flute_length = 30.0;
    tool.overall_length = 60.0;
    let mut ctx = ctx_2d(&tool, Vec::new(), heights(10.0, 0.0));
    ctx.stock = StockShape::Box { min: Vec3::new(-1.0, -1.0, 0.0), max: Vec3::new(41.0, 31.0, 11.0) };
    ctx.geometry.holes = vec![Vec3::new(10.0, 10.0, 10.0)];
    ctx.geometry.hole_diameter = 6.0;
    let o = op(OpKind::Drill {
        cycle: crate::toolpath::DrillCycleKind::Peck,
        peck: 2.0,
        dwell_s: 0.0,
        pitch: 0.0,
        break_through: 1.0,
        optimize_order: true,
    });
    let (tp, _) = generate(&o, &ctx).unwrap();
    let mut stock = StockMap::new(&ctx.stock, 0.25).unwrap();
    // Replay move by move to find the first rapid that hits.
    let mut prev: Option<Vec3> = None;
    for (i, m) in tp.moves.iter().enumerate() {
        if let Some(p) = prev
            && m.kind == MoveKind::Rapid
            && stock.rapid_hits(&tool, p, m.to, 0.05)
        {
            panic!("rapid {i} from {p:?} to {:?} hits the stock", m.to);
        }
        if let Some(p) = prev
            && m.kind != MoveKind::Rapid
        {
            stock.cut(&tool, p, m.to);
        }
        prev = Some(m.to);
    }
}

#[test]
fn makera_post_writes_the_carvera_dialect_and_holds_the_machine_limits() {
    // A 1/8" single-flute tool asked to run faster than the Z1 can: the post writes the Z1's
    // maximum speed and feed and says so.
    let mut tool = flat(3.175);
    tool.feeds.spindle_rpm = 18000.0;
    tool.feeds.cutting = 2000.0;
    tool.shank_diameter = 3.175;
    let mut tp = Toolpath::new();
    tp.rapid(Vec3::new(0.0, 0.0, 10.0)).unwrap();
    tp.rapid(Vec3::new(0.0, 0.0, 1.0)).unwrap();
    tp.push(crate::toolpath::Move::new(MoveKind::Plunge, Vec3::new(0.0, 0.0, -2.0), 200.0)).unwrap();
    tp.cut(Vec3::new(30.0, 0.0, -2.0), 2000.0).unwrap();
    tp.cut(Vec3::new(30.0, 20.0, -2.0), 2000.0).unwrap();
    let z1 = Machine::makera_z1();
    let prog = post_program(&Post::makera(), &z1, "bracket", &[PostOperation { name: "slot", tool: &tool, toolpath: &tp }], 0.01).unwrap();
    let g = &prog.gcode;
    assert!(g.starts_with(";bracket - SolidCraft CAM\n"), "{g}");
    assert!(g.contains("G21 G90 G94 G17\n"), "{g}");
    assert!(g.contains("\nM6 T1\n"), "{g}");
    assert!(!g.contains("G43"), "{g}");
    assert!(g.contains("S13000 M3"), "spindle clamped to the Z1: {g}");
    assert!(g.contains("M7\n"), "air blast: {g}");
    assert!(g.contains("X30.0 F1200.0"), "feed clamped to the Z1: {g}");
    assert!(g.contains("\nG28\n") && g.trim_end().ends_with("M2"), "{g}");
    assert!(!g.contains('%') && !g.contains("G81"), "{g}");
    let codes: Vec<&str> = prog.notice.issues.iter().map(|i| i.code.as_str()).collect();
    assert!(codes.contains(&"spindle_speed") && codes.contains(&"feed_limit"), "{codes:?}");
    assert_eq!(prog.notice.status(), "warning");
    // A 1/4" shank with the Air's collets is fine; a 10 mm shank is not.
    let mut big = flat(10.0);
    big.shank_diameter = 10.0;
    let air = Machine::makera_carvera_air();
    let issues = air.check(&big, &tp);
    assert!(issues.iter().any(|i| i.code == "collet"), "{issues:?}");
    big.shank_diameter = 6.35;
    assert!(air.check(&big, &tp).iter().all(|i| i.code != "collet"));
    // A toolpath wider than the Z1's 200 mm table is an error.
    let mut wide = Toolpath::new();
    wide.rapid(Vec3::new(0.0, 0.0, 5.0)).unwrap();
    wide.cut(Vec3::new(250.0, 0.0, -1.0), 500.0).unwrap();
    let issues = z1.check(&tool, &wide);
    assert!(issues.iter().any(|i| i.code == "work_area" && i.severity == crate::notice::Severity::Error), "{issues:?}");
    assert!(Machine::makera_carvera().check(&tool, &wide).iter().all(|i| i.code != "work_area"));
    // Tools beyond the Carvera's six slots are changed by hand (an info in the notice).
    let carvera = Machine::makera_carvera();
    let mut t7 = flat(3.175);
    t7.number = 7;
    let prog = post_program(
        &Post::makera(),
        &carvera,
        "two",
        &[PostOperation { name: "a", tool: &tool, toolpath: &tp }, PostOperation { name: "b", tool: &t7, toolpath: &tp }],
        0.01,
    )
    .unwrap();
    assert!(prog.notice.issues.iter().any(|i| i.code == "manual_tool_change" && i.message.contains("T7")), "{:?}", prog.notice.issues);
    assert!(prog.gcode.contains("\nM6 T7\n"));
    // Every preset validates, and the 4-axis ones carry a continuous A along X.
    for id in Machine::presets() {
        let m = Machine::preset(id).unwrap();
        m.validate().unwrap();
        if id.ends_with("_4axis") {
            assert_eq!(m.axis_count(), 4);
            assert!(m.rotaries()[0].is_continuous() && m.rotary_capacity.is_some(), "{id}");
        }
    }
    assert_eq!(Machine::preset("Carvera Air").unwrap().model, "Carvera Air");
}

#[test]
fn makera_kit_feeds_stay_within_the_machine() {
    use crate::kits::{Material, makera_essential};
    for m in [Machine::makera_carvera(), Machine::makera_carvera_air(), Machine::makera_z1()] {
        for mat in [Material::Aluminium, Material::Wood, Material::Plastic] {
            let tools = makera_essential(&m, mat);
            // Eleven cutters, and a laser tool for the machine's module.
            assert_eq!(tools.len(), 11 + usize::from(m.laser.is_some()));
            assert_eq!(tools.iter().filter(|t| t.is_laser()).count(), usize::from(m.laser.is_some()));
            for t in tools.iter().filter(|t| !t.is_laser()) {
                t.validate().unwrap();
                assert!(t.feeds.spindle_rpm <= m.spindle_rpm_max + 1e-9, "{} {:?}", t.name, mat);
                assert!(t.feeds.cutting <= m.max_feed + 1e-9 && t.feeds.plunge <= m.max_feed + 1e-9, "{} {:?} {:?}", t.name, mat, t.feeds);
                assert!(t.feeds.cutting >= 20.0 && t.feeds.plunge >= 20.0, "{} {:?} {:?}", t.name, mat, t.feeds);
                assert!(m.check(t, &Toolpath::new()).is_empty(), "{} {:?}", t.name, m.check(t, &Toolpath::new()));
            }
        }
    }
    // Aluminium on the Carvera: the 3.175 mm single flute runs at 12 000 rev/min and about
    // 300 mm/min (0.025 mm chip load); the 1 mm tool is slower.
    let tools = makera_essential(&Machine::makera_carvera(), Material::Aluminium);
    assert!((tools[0].feeds.spindle_rpm - 12000.0).abs() < 1e-9);
    assert!((tools[0].feeds.cutting - 300.0).abs() < 1.0, "{:?}", tools[0].feeds);
    assert!(tools[2].feeds.cutting < tools[0].feeds.cutting);
    // Wood on the Z1: feeds are capped by the Z1's 1 200 mm/min travel.
    let tools = makera_essential(&Machine::makera_z1(), Material::Wood);
    assert!(tools.iter().all(|t| t.feeds.cutting <= 960.0 + 1e-9));
}

#[test]
fn laser_post_modes_per_dialect() {
    let laser = Tool { kind: crate::tool::ToolKind::Laser { wavelength_nm: 445.0 }, ..flat(0.1) };
    let mut tp = Toolpath::new();
    tp.laser = true;
    tp.air = true;
    tp.rapid(Vec3::new(0.0, 0.0, 10.0)).unwrap();
    tp.push(crate::toolpath::Move::new(MoveKind::Cut, Vec3::new(20.0, 0.0, 10.0), 1500.0).with_power(0.5)).unwrap();
    tp.rapid(Vec3::new(20.0, 5.0, 10.0)).unwrap();
    tp.push(crate::toolpath::Move::new(MoveKind::Cut, Vec3::new(0.0, 5.0, 10.0), 1500.0).with_power(0.5)).unwrap();
    let ops = [PostOperation { name: "engrave", tool: &laser, toolpath: &tp }];
    let m = post_program(&Post::makera(), &Machine::makera_carvera_air(), "lz", &ops, 0.01).unwrap();
    let g = &m.gcode;
    assert!(g.contains("M321\nG0 Z0\nM7\n"), "{g}");
    assert!(g.contains("G1 X20.0 F1500.0 S0.5"), "{g}");
    assert!(g.contains("M9\nM322\n"), "{g}");
    assert!(!g.contains("M6 T"), "no tool change for the laser: {g}");
    let grbl = post_program(&Post::grbl(), &Machine::three_axis(), "lz", &ops, 0.01).unwrap();
    assert!(grbl.gcode.contains("M4\n") && grbl.gcode.contains("S500.0"), "{}", grbl.gcode);
    // A laser on a machine without a module.
    let issues = Machine::three_axis().check(&laser, &tp);
    assert!(issues.iter().any(|i| i.code == "no_laser"), "{issues:?}");
    assert!(Machine::makera_z1().check(&laser, &tp).iter().all(|i| i.code != "no_laser"));
}

#[test]
fn simulator_clock_agrees_with_seeking_so_playback_moves_forward() {
    // Two operations whose second starts away from where the first ended: the hop between them
    // takes time on the clock the player seeks by, as it does in the sweep.
    let tool = flat(6.0);
    let mut a = Toolpath::new();
    a.rapid(Vec3::new(0.0, 0.0, 10.0)).unwrap();
    a.push(crate::toolpath::Move::new(MoveKind::Plunge, Vec3::new(0.0, 0.0, -1.0), 300.0)).unwrap();
    a.cut(Vec3::new(30.0, 0.0, -1.0), 600.0).unwrap();
    a.rapid(Vec3::new(30.0, 0.0, 10.0)).unwrap();
    let mut b = Toolpath::new();
    b.rapid(Vec3::new(0.0, 20.0, 10.0)).unwrap();
    b.push(crate::toolpath::Move::new(MoveKind::Plunge, Vec3::new(0.0, 20.0, -1.0), 300.0)).unwrap();
    b.cut(Vec3::new(30.0, 20.0, -1.0), 600.0).unwrap();
    b.rapid(Vec3::new(30.0, 20.0, 10.0)).unwrap();
    let shape = crate::setup::StockShape::Box { min: Vec3::new(-5.0, -5.0, -3.0), max: Vec3::new(35.0, 25.0, 0.0) };
    let ops = vec![
        SimOperation { id: 1, name: "a".into(), tool: tool.clone(), toolpath: std::sync::Arc::new(a) },
        SimOperation { id: 2, name: "b".into(), tool, toolpath: std::sync::Arc::new(b) },
    ];
    let mut sim = Simulator::new(shape, ops, 0.5, 5000.0).unwrap();
    // Play: many small steps forward. The reported progress is what was asked for, and the
    // tool never goes back along the program.
    let mut last_time = -1.0_f64;
    let mut p = 0.0_f64;
    while p < 1.0 {
        p = (p + 0.003).min(1.0);
        let c = sim.cursor_at_fraction(p);
        sim.seek(c).unwrap();
        assert!((sim.progress() - p).abs() < 1e-9, "asked {p}, at {}", sim.progress());
        assert!(sim.time_s >= last_time - 1e-12, "the clock went back at {p}");
        last_time = sim.time_s;
    }
    assert_eq!((sim.cursor.operation, sim.cursor.move_index), (1, 3));
    // Seeking back and forth lands at the same place each time.
    let c = sim.cursor_at_fraction(0.4);
    sim.seek(c).unwrap();
    let (tip, t) = (sim.tip, sim.time_s);
    sim.seek(sim.cursor_at_fraction(0.9)).unwrap();
    sim.seek(sim.cursor_at_fraction(0.4)).unwrap();
    assert!(sim.tip.dist(tip) < 1e-9 && (sim.time_s - t).abs() < 1e-9);
}

#[test]
fn helix_entries_stay_inside_their_region() {
    use crate::ops::Direction;
    // Circular milling of a 4 mm hole with a 2 mm end mill: the tool centre may go no farther
    // than 1 mm from the hole's centre, the helix entry included.
    let tool = flat(2.0);
    let mut ctx = ctx_2d(&tool, Vec::new(), heights(0.0, -6.0));
    ctx.geometry.holes = vec![Vec3::new(10.0, 10.0, 0.0)];
    ctx.geometry.hole_diameter = 4.0;
    let o = op(OpKind::Circular { stepover: 0.0, stepdown: 1.0, direction: Direction::Climb });
    let (tp, _) = generate(&o, &ctx).unwrap();
    let reach = tp.moves.iter().filter(|m| m.kind != MoveKind::Rapid).map(|m| Vec2::new(m.to.x - 10.0, m.to.y - 10.0).len()).fold(0.0, f64::max);
    assert!(reach <= 1.0 + 1e-6, "the tool centre reaches {reach} mm from the hole's centre");
    // A 2D pocket: no move below the top leaves the region the tool centre may visit.
    let ctx = ctx_2d(&tool, vec![rect(Vec2::new(0.0, 0.0), Vec2::new(12.0, 6.0))], heights(0.0, -3.0));
    let o = op(OpKind::Pocket2d { stepover: 0.0, stepdown: 1.0, direction: Direction::Climb, inside_out: true, finishing_stepover: 0.0 });
    let (tp, _) = generate(&o, &ctx).unwrap();
    for m in tp.moves.iter().filter(|m| m.kind != MoveKind::Rapid && m.to.z < -1e-6) {
        assert!(m.to.x >= 1.0 - 1e-6 && m.to.x <= 11.0 + 1e-6 && m.to.y >= 1.0 - 1e-6 && m.to.y <= 5.0 + 1e-6, "{m:?} leaves the pocket");
    }
}

/// A 2D pocket at stepdown 3, its other settings as they are when not given.
fn pocket_2d(stepover: f64, direction: crate::ops::Direction, inside_out: bool) -> OpKind {
    serde_json::from_value(
        serde_json::json!({"type": "pocket2d", "stepover": stepover, "stepdown": 3.0, "direction": direction, "inside_out": inside_out}),
    )
    .unwrap()
}

/// The drilling entries of `tp` into a full block down to `bottom`, and their notice.
fn entries_into(o: &Operation, ctx: &Context, tp: &Toolpath) -> (usize, Option<crate::notice::Issue>) {
    let stock = StockMap::new(&ctx.stock, 0.25).unwrap();
    (crate::linking::solid_entries(tp, ctx.tool, &stock).len(), crate::ops::check_entries(o, ctx.tool, tp, Some(&stock)))
}

fn block(x: f64, y: f64, z: f64) -> StockShape {
    StockShape::Box { min: Vec3::new(-10.0, -10.0, -z), max: Vec3::new(x, y, 0.0) }
}

#[test]
fn end_mills_ramp_wherever_a_helix_or_a_pass_has_room() {
    use crate::ops::Direction;
    // Pockets for an 8 mm flat end mill that does not cut at its centre: a roomy one whose first
    // ring starts at its left (no room on the -x side), narrow ones where no helix fits, and a
    // slanted one. None may be entered straight down, whatever the direction or the ramp.
    let tool = flat(8.0);
    let slanted = |w: f64, a: f64| -> Vec<Vec2> {
        rect(Vec2::new(-20.0, -w / 2.0), Vec2::new(20.0, w / 2.0))
            .iter()
            .map(|p| Vec2::from_angle(p.angle() + a) * p.len() + Vec2::new(40.0, 40.0))
            .collect()
    };
    let shapes = [
        rect(Vec2::new(0.0, 0.0), Vec2::new(40.0, 30.0)),
        rect(Vec2::new(0.0, 0.0), Vec2::new(40.0, 8.6)),
        rect(Vec2::new(0.0, 0.0), Vec2::new(8.4, 40.0)),
        rect(Vec2::new(0.0, 0.0), Vec2::new(40.0, 12.0)),
        slanted(9.0, 0.7),
        slanted(14.0, 2.1),
    ];
    let ramps = [crate::linking::Ramp::Helix { diameter: 6.0, angle_deg: 3.0 }, crate::linking::Ramp::Helix { diameter: 0.0, angle_deg: 2.0 }];
    for (k, shape) in shapes.iter().enumerate() {
        for direction in [Direction::Climb, Direction::Conventional] {
            for inside_out in [true, false] {
                for ramp in ramps {
                    let mut ctx = ctx_2d(&tool, vec![shape.clone()], heights(0.0, -9.0));
                    ctx.stock = block(90.0, 90.0, 12.0);
                    let mut o = op(pocket_2d(3.0, direction, inside_out));
                    o.linking.ramp = ramp;
                    let (tp, _) = generate(&o, &ctx).unwrap();
                    assert!(tp.moves.iter().any(|m| m.kind == MoveKind::Ramp && m.to.z < -8.9), "shape {k} is ramped into");
                    let (n, issue) = entries_into(&o, &ctx, &tp);
                    assert!(n == 0 && issue.is_none(), "shape {k} {direction:?} {inside_out} {ramp:?}: {issue:?}");
                    // Every ramp keeps to its angle, and to where the tool may be.
                    let angle = match ramp {
                        crate::linking::Ramp::Helix { angle_deg, .. } => angle_deg,
                        _ => 0.0,
                    };
                    let cl = offset_set(std::slice::from_ref(shape), -4.0, 0.01).unwrap();
                    for w in tp.moves.windows(2).filter(|w| w[1].kind == MoveKind::Ramp && w[1].to.z < w[0].to.z - 1e-9) {
                        let run = Vec2::new(w[1].to.x - w[0].to.x, w[1].to.y - w[0].to.y).len();
                        let p = Vec2::new(w[1].to.x, w[1].to.y);
                        if run > 1e-6 {
                            let steep = ((w[0].to.z - w[1].to.z) / run).atan().to_degrees();
                            assert!(steep <= angle * 1.05, "shape {k}: {steep} degrees");
                        }
                        assert!(polyline::set_contains(&cl, p) || polyline::distance_to_set(&cl, p) < 0.03, "shape {k}: {p:?} is outside");
                    }
                }
            }
        }
    }
}

#[test]
fn a_plunge_where_nothing_else_fits_is_an_error_or_a_warning_by_the_tool() {
    use crate::linking::Ramp;
    use crate::notice::Severity;
    use crate::ops::{Direction, PLUNGE_INTO_SOLID};
    // An 8.6 mm square pocket: the centre of an 8 mm tool has 0.6 mm to move in.
    let run = |center_cutting: Option<bool>, ramp: Ramp| {
        let tool = Tool { center_cutting, ..flat(8.0) };
        let mut ctx = ctx_2d(&tool, vec![rect(Vec2::new(0.0, 0.0), Vec2::new(8.6, 8.6))], heights(0.0, -3.0));
        ctx.stock = block(20.0, 20.0, 12.0);
        let mut o = op(pocket_2d(0.0, Direction::Climb, true));
        o.linking.ramp = ramp;
        let (tp, _) = generate(&o, &ctx).unwrap();
        entries_into(&o, &ctx, &tp).1.map(|i| (i.severity, i.code))
    };
    let helix = Ramp::Helix { diameter: 0.0, angle_deg: 3.0 };
    let code = PLUNGE_INTO_SOLID.to_string();
    // Not said, a flat end mill may not; nor when plunging was chosen, or by any other ramp.
    for ramp in [helix, Ramp::Plunge, Ramp::Profile { angle_deg: 3.0 }, Ramp::Zigzag { angle_deg: 3.0 }] {
        assert_eq!(run(None, ramp), Some((Severity::Error, code.clone())), "{ramp:?}");
        assert_eq!(run(Some(false), ramp), Some((Severity::Error, code.clone())), "{ramp:?}");
    }
    // One that can: a warning when a ramp angle is set, nothing when plunging was chosen.
    assert_eq!(run(Some(true), helix), Some((Severity::Warning, code)));
    assert_eq!(run(Some(true), Ramp::Plunge), None);
}

#[test]
fn a_ramp_counts_by_how_far_it_goes_whichever_way_it_runs() {
    use crate::toolpath::Move;
    // An 8 mm flat that must travel 4 mm to clear its middle, down 0.5 mm into a block: 4.5 mm of
    // travel is a ramp, 3.5 mm drills, in every direction.
    let tool = flat(8.0);
    let stock = StockMap::new(&block(40.0, 40.0, 12.0), 0.5).unwrap();
    for k in 0..24 {
        for (length, drills) in [(4.5, false), (3.5, true)] {
            let start = Vec3::new(15.0, 15.0, 0.0);
            let d = Vec2::from_angle(k as f64 * std::f64::consts::TAU / 24.0) * length;
            let mut tp = Toolpath::new();
            tp.rapid(start).unwrap();
            tp.push(Move::new(MoveKind::Ramp, Vec3::new(start.x + d.x, start.y + d.y, -0.5), 300.0)).unwrap();
            assert_eq!(!crate::linking::solid_entries(&tp, &tool, &stock).is_empty(), drills, "{length} mm, direction {k}");
        }
    }
}

#[test]
fn surface_finishing_ramps_into_what_the_roughing_left() {
    use crate::linking::Ramp;
    use crate::ops::{PLUNGE_INTO_SOLID, ramp_finishing_entries};
    // A wavy surface with 0.6 mm left on it, finished with a 6 mm bull nose that does not cut at
    // its centre. Every pass used to start with a plunge through that, whatever the ramp setting.
    let tool = Tool::new(3, "bull", ToolKind::BullNose { corner_radius: 1.0 }, 6.0);
    let f = |x: f64, y: f64| 8.0 + (x * 0.2).sin() * 1.2 + y * 0.06;
    let mesh = DropMesh::new(&height_mesh(Vec2::new(0.0, 0.0), Vec2::new(40.0, 30.0), 80, 60, f));
    let mut ctx = ctx_3d(&tool, &mesh, heights(12.0, 0.0));
    ctx.stock = StockShape::Box { min: Vec3::new(0.0, 0.0, 0.0), max: Vec3::new(40.0, 30.0, 12.0) };
    // The passes start on the part, not in the air beside it.
    ctx.boundary = crate::boundary::Plan::fixed(crate::boundary::Source::Stock, crate::boundary::Containment::Inside);
    let mut stock = StockMap::new(&ctx.stock, 0.25).unwrap();
    for j in 0..stock.map.ny {
        for i in 0..stock.map.nx {
            let p = stock.map.point(i, j);
            stock.map.set(i, j, f(p.x, p.y) + 0.6);
        }
    }
    let kinds = ["parallel", "scallop", "spiral", "radial"]
        .map(|t| serde_json::from_value::<OpKind>(serde_json::json!({"type": t, "stepover": 3.0, "step_deg": 15.0})).unwrap());
    for kind in kinds {
        let name = kind.type_name();
        let mut o = op(kind);
        o.linking.ramp = Ramp::Helix { diameter: 0.0, angle_deg: 3.0 };
        let (plain, mut notice) = generate(&o, &ctx).unwrap();
        let issue = crate::ops::check_entries(&o, &tool, &plain, Some(&stock));
        assert_eq!(issue.map(|i| i.code), Some(PLUNGE_INTO_SOLID.to_string()), "{name}");
        let mut tp = plain.clone();
        ramp_finishing_entries(&o, &tool, &mut tp, &stock, &mut notice).unwrap();
        assert!(notice.values["entries_ramped"].as_u64().unwrap() > 0, "{name}");
        assert_eq!(notice.values["moves"], tp.moves.len(), "{name}");
        // Only a pass too short to clear the tool's middle along it still plunges (the spiral has
        // one where a corner of the block cuts it off), and that stays an error.
        let left = crate::linking::solid_entries(&tp, &tool, &stock);
        assert!(left.len() <= usize::from(name == "spiral"), "{name}: {left:?}");
        assert_eq!(crate::ops::check_entries(&o, &tool, &tp, Some(&stock)).is_some(), !left.is_empty(), "{name}");
        for e in left {
            let pass = tp.moves[e.move_index + 1..].iter().take_while(|m| m.kind == MoveKind::Cut);
            let far = pass.map(|m| Vec2::new(m.to.x - e.at.x, m.to.y - e.at.y).len()).fold(0.0, f64::max);
            assert!(far < 3.0, "{name}: {far} mm of pass at {:?}", e.at);
        }
        // The passes are the same, and the ramps cut no deeper than they do.
        let cuts = |tp: &Toolpath| tp.moves.iter().filter(|m| m.kind == MoveKind::Cut).map(|m| m.to).collect::<Vec<_>>();
        assert_eq!(cuts(&plain), cuts(&tp), "{name}");
        let (mut a, mut b) = (stock.clone(), stock.clone());
        simulate(&mut a, &tool, &plain, None, None, None, None, 0.05).unwrap();
        simulate(&mut b, &tool, &tp, None, None, None, None, 0.05).unwrap();
        for j in 0..a.map.ny {
            for i in 0..a.map.nx {
                let (a, b) = (a.map.get(i, j).unwrap(), b.map.get(i, j).unwrap());
                assert!(b > a - 0.02, "{name}: {b} under {a}");
            }
        }
        // Another angle to the surface than the pass itself has: at most the one set.
        for w in tp.moves.windows(2).filter(|w| w[1].kind == MoveKind::Ramp) {
            let (p, q) = (w[0].to, w[1].to);
            let run = Vec2::new(q.x - p.x, q.y - p.y).len();
            let surface = |p: Vec3| ctx.drop(&tool, Vec2::new(p.x, p.y), 0.0).map_or(0.0, |c| c.z);
            let down = (p.z - surface(p)) - (q.z - surface(q));
            assert!(down <= run * 3f64.to_radians().tan() + 0.06, "{name}: {down} mm down over {run} mm");
        }
        // Told to plunge, or with a tool that may, nothing changes.
        let mut same = plain.clone();
        o.linking.ramp = Ramp::Plunge;
        ramp_finishing_entries(&o, &tool, &mut same, &stock, &mut notice).unwrap();
        o.linking.ramp = Ramp::default();
        ramp_finishing_entries(&o, &Tool { center_cutting: Some(true), ..tool.clone() }, &mut same, &stock, &mut notice).unwrap();
        assert_eq!(same, plain, "{name}");
    }
}

#[test]
fn only_material_under_the_middle_of_the_tool_makes_a_plunge_solid() {
    use crate::toolpath::Move;
    // An 8 mm tool cuts a slot along x at z = -3, then goes down beside it: on the slot's own
    // line, 1 mm and 3 mm off it, below its floor, and off the block altogether.
    let tool = flat(8.0);
    let stock = StockMap::new(&block(40.0, 40.0, 12.0), 0.5).unwrap();
    let down = |p: Vec3, tool: &Tool, stock: &StockMap| {
        let mut tp = Toolpath::new();
        tp.rapid(Vec3::new(-20.0, 10.0, 5.0)).unwrap();
        tp.push(Move::new(MoveKind::Plunge, Vec3::new(-20.0, 10.0, -3.0), 300.0)).unwrap();
        tp.cut(Vec3::new(30.0, 10.0, -3.0), 600.0).unwrap();
        tp.rapid(Vec3::new(30.0, 10.0, 5.0)).unwrap();
        tp.rapid(Vec3::new(p.x, p.y, 5.0)).unwrap();
        tp.push(Move::new(MoveKind::Plunge, p, 300.0)).unwrap();
        crate::linking::solid_entries(&tp, tool, stock).first().map(|e| e.depth)
    };
    assert_eq!(down(Vec3::new(10.0, 10.0, -3.0), &tool, &stock), None, "into the slot");
    assert_eq!(down(Vec3::new(10.0, 11.0, -3.0), &tool, &stock), None, "a sliver at the tool's edge");
    assert!(down(Vec3::new(10.0, 13.0, -3.0), &tool, &stock).is_some_and(|d| close(d, 3.0, 1e-6)), "half beside the slot");
    assert!(down(Vec3::new(10.0, 10.0, -7.0), &tool, &stock).is_some_and(|d| close(d, 4.0, 1e-6)), "through the slot's floor");
    assert_eq!(down(Vec3::new(-18.0, 30.0, -9.0), &tool, &stock), None, "beside the block");
    assert_eq!(down(Vec3::new(10.0, 10.0, -3.2), &tool, &stock), None, "a finish pass's worth");
    // A tool finer than the stock map's cells finds its own slot all the same.
    let fine = flat(0.4);
    assert_eq!(down(Vec3::new(10.26, 10.0, -3.0), &fine, &stock), None);
    assert!(down(Vec3::new(10.26, 10.6, -3.0), &fine, &stock).is_some());
}

#[test]
fn a_tool_that_does_not_cut_at_its_centre_neither_drills_nor_bores_a_core() {
    use crate::notice::Severity;
    use crate::ops::{Direction, NOT_CENTER_CUTTING, PLUNGE_INTO_SOLID};
    use crate::toolpath::DrillCycleKind;
    let run = |tool: Tool, kind: OpKind, d: f64| {
        let mut ctx = ctx_2d(&tool, Vec::new(), heights(0.0, -6.0));
        ctx.stock = block(30.0, 30.0, 12.0);
        ctx.geometry.holes = vec![Vec3::new(10.0, 10.0, 0.0)];
        ctx.geometry.hole_diameter = d;
        let o = op(kind);
        let (tp, notice) = generate(&o, &ctx).unwrap();
        let codes: Vec<String> = notice
            .issues
            .iter()
            .chain(entries_into(&o, &ctx, &tp).1.iter())
            .filter(|i| i.severity == Severity::Error)
            .map(|i| i.code.clone())
            .collect();
        (tp.is_empty(), codes)
    };
    let drill = |cycle| OpKind::Drill { cycle, peck: 2.0, dwell_s: 0.0, pitch: 1.0, break_through: 0.0, optimize_order: true };
    let may = Tool { center_cutting: Some(true), ..flat(8.0) };
    let twist = Tool::new(5, "drill", ToolKind::Drill { tip_angle_deg: 118.0 }, 8.0);
    for cycle in [DrillCycleKind::Simple, DrillCycleKind::Peck, DrillCycleKind::ChipBreak] {
        assert_eq!(run(flat(8.0), drill(cycle), 8.0), (true, vec![NOT_CENTER_CUTTING.to_string()]), "{cycle:?}");
        assert_eq!(run(may.clone(), drill(cycle), 8.0), (false, vec![]), "{cycle:?}");
        assert_eq!(run(twist.clone(), drill(cycle), 8.0), (false, vec![]), "{cycle:?}");
        assert!(run(Tool { center_cutting: Some(false), ..twist.clone() }, drill(cycle), 8.0).0, "{cycle:?}");
    }
    assert!(!run(flat(8.0), drill(DrillCycleKind::Tap), 8.0).0, "a tap goes into a hole that is there");
    // A 9 mm bore turns the tool round 1 mm: its middle never leaves the core. A 14 mm one clears it.
    let bore = OpKind::Bore { pitch: 0.5, direction: Direction::Climb };
    assert_eq!(run(flat(8.0), bore.clone(), 9.0), (false, vec![PLUNGE_INTO_SOLID.to_string()]));
    assert_eq!(run(may, bore.clone(), 9.0), (false, vec![]));
    assert_eq!(run(flat(8.0), bore, 14.0), (false, vec![]));
}

#[test]
fn whether_a_tool_cuts_at_its_centre_goes_by_its_kind_until_it_is_said() {
    let t = |kind| Tool::new(1, "t", kind, 6.0).cuts_at_centre();
    assert!(!t(ToolKind::FlatEnd) && !t(ToolKind::BullNose { corner_radius: 1.0 }));
    assert!(t(ToolKind::BallEnd) && t(ToolKind::Drill { tip_angle_deg: 118.0 }) && t(ToolKind::Chamfer { tip_angle_deg: 90.0 }));
    // A design saved before the property reads as not said, and is saved as it was.
    let old = serde_json::to_value(flat(6.0)).unwrap();
    assert!(old.get("center_cutting").is_none());
    let mut said = old.clone();
    said["center_cutting"] = serde_json::json!(true);
    let back: Tool = serde_json::from_value(said).unwrap();
    assert!(back.cuts_at_centre() && serde_json::from_value::<Tool>(old).unwrap() == flat(6.0));
}

#[test]
fn kinds_list_their_defaults_and_fixed_choices() {
    use crate::ops::{OpKind, variants};
    for ty in OpKind::NAMES {
        let d = OpKind::defaults(ty).unwrap_or_default();
        assert_eq!(d["type"], *ty, "{ty} has defaults");
    }
    assert!(OpKind::defaults("nope").is_none());
    let pocket = OpKind::choices("pocket2d");
    let direction = pocket.iter().find(|(k, _)| k == "direction").map(|x| x.1.clone()).unwrap_or_default();
    assert_eq!(direction, ["climb", "conventional", "both"]);
    let drill = OpKind::choices("drill");
    assert!(drill.iter().any(|(k, v)| k == "cycle" && v.iter().any(|c| c == "peck")), "{drill:?}");
    let from = variants::<crate::linking::HeightRef>(serde_json::Value::Null);
    assert!(from.contains(&"stock_top".to_string()) && from.contains(&"model_bottom".to_string()), "{from:?}");
    let ramps = variants::<crate::linking::Ramp>(serde_json::json!({"type": "\u{1}"}));
    assert_eq!(ramps, ["plunge", "helix", "zigzag", "profile"]);
    let sources = variants::<crate::setup::Geometry>(serde_json::json!({"source": "\u{1}"}));
    assert!(sources.contains(&"silhouette".to_string()) && sources.contains(&"holes".to_string()), "{sources:?}");
}

#[test]
fn stock_turned_over_keeps_the_first_sides_cuts() {
    use crate::simulate::StockMap;
    // A 40 × 30 × 10 block with a 10 mm square pocket 5 mm deep in its top.
    let shape = StockShape::Box { min: Vec3::new(0.0, 0.0, 0.0), max: Vec3::new(40.0, 30.0, 10.0) };
    let mut top = StockMap::new(&shape, 0.5).unwrap();
    let flat = Tool::new(1, "flat", ToolKind::FlatEnd, 2.0);
    for k in 0..=10 {
        let y = 10.0 + k as f64;
        top.cut(&flat, Vec3::new(16.0, y, 5.0), Vec3::new(24.0, y, 5.0));
    }
    let before = top.volume();
    assert!((before - (12000.0 - 10.0 * 10.0 * 5.0)).abs() < 150.0, "{before}");
    // Turned over about x: the old bottom is the new top, the origin at its front-left corner.
    let flipped =
        Frame { origin: Vec3::new(0.0, 30.0, 0.0), x: Vec3::new(1.0, 0.0, 0.0), y: Vec3::new(0.0, -1.0, 0.0), z: Vec3::new(0.0, 0.0, -1.0) };
    let (under, exact) = top.transfer(&Frame::IDENTITY, &flipped).unwrap();
    assert!(exact, "a part turned over keeps its columns");
    assert!((under.volume() - before).abs() < before * 0.01, "{} vs {before}", under.volume());
    let b = under.material_bounds();
    assert!(close(b.max.z, 0.0, 1e-9) && close(b.min.z, -10.0, 1e-9), "{b:?}");
    // Over the pocket the material now ends 5 mm down; elsewhere it is 10 mm thick.
    let cell = |x: f64, y: f64| {
        let m = &under.map;
        let (i, j) = (((x - m.origin.x) / m.cell).round() as usize, ((y - m.origin.y) / m.cell).round() as usize);
        (m.get(i, j).unwrap(), under.floor_at(i, j))
    };
    let (t, f) = cell(20.0, 15.0);
    assert!(close(t, 0.0, 1e-9) && close(f, -5.0, 1e-9), "pocket column {t} {f}");
    let (t, f) = cell(5.0, 5.0);
    assert!(close(t, 0.0, 1e-9) && close(f, -10.0, 1e-9), "solid column {t} {f}");
    // Cutting 6 mm from the new top breaks through into the pocket: that column is empty.
    let mut cut = under.clone();
    cut.cut(&flat, Vec3::new(20.0, 15.0, -6.0), Vec3::new(20.0, 15.0, -6.0));
    let m = &cut.map;
    let (i, j) = (((20.0 - m.origin.x) / m.cell).round() as usize, ((15.0 - m.origin.y) / m.cell).round() as usize);
    assert!(m.get(i, j).unwrap() <= cut.floor_at(i, j) + 1e-9, "cut through");
    // A quarter turn is not a column map: the material's box stands in, and says so.
    let side = Frame { origin: Vec3::new(0.0, 0.0, 0.0), x: Vec3::new(1.0, 0.0, 0.0), y: Vec3::new(0.0, 0.0, 1.0), z: Vec3::new(0.0, -1.0, 0.0) };
    let (boxed, exact) = top.transfer(&Frame::IDENTITY, &side).unwrap();
    assert!(!exact);
    assert!(boxed.volume() > before, "the box holds at least the material");
    // The mesh of the turned-over stock has the pocket's floor as a step underneath.
    let mesh = crate::simulate::stock_mesh(&under, 1);
    assert!(mesh.positions.iter().any(|p| close(p.z, -5.0, 1e-9)), "pocket floor drawn");
    // …and shaded as a step: the floor's normals tilt at the pocket's edge.
    assert!(mesh.normals.iter().zip(&mesh.positions).any(|(n, p)| p.z < -4.0 && n.z < 0.0 && n.z > -0.99), "the step is shaded");
}

#[test]
fn a_ball_moving_down_a_slope_cuts_as_deep_as_its_swept_cylinder() {
    // A 6 mm ball from (0, 0, 0) to (20, 0, -6): a slope of 0.3. Away from the ends the cut is
    // the cylinder round the centre line, its lowest line r·√(1 + s²) below the centre's: a
    // little downhill of the point straight under the cell, 0.13 mm lower than the tip there.
    let block = StockShape::Box { min: Vec3::new(-10.0, -10.0, -20.0), max: Vec3::new(30.0, 10.0, 5.0) };
    let mut stock = crate::simulate::StockMap::new(&block, 0.25).unwrap();
    stock.cut(&ball(6.0), Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 0.0, -6.0));
    let m = &stock.map;
    let (r, s) = (3.0f64, 0.3f64);
    let mut worst = 0.0f64;
    let mut cells = 0;
    for j in 0..m.ny {
        for i in 0..m.nx {
            let p = m.point(i, j);
            if !(5.0..=15.0).contains(&p.x) || p.y.abs() > 2.0 {
                continue;
            }
            // The cylinder's bottom at (x, y): (z - r + s x)² + (1 + s²) y² = (1 + s²) r².
            let want = r - s * p.x - ((1.0 + s * s) * (r * r - p.y * p.y)).sqrt();
            worst = worst.max((m.get(i, j).unwrap() - want).abs());
            cells += 1;
        }
    }
    assert!(cells > 100);
    assert!(worst < 1e-4, "the cut is {worst:.4} mm off the swept cylinder");
    // A bull nose with a 3 mm corner (a ball) takes the general search: the same cut.
    let mut searched = crate::simulate::StockMap::new(&block, 0.25).unwrap();
    let bull = Tool::new(3, "bull", ToolKind::BullNose { corner_radius: 3.0 }, 6.0);
    searched.cut(&bull, Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 0.0, -6.0));
    let apart = stock.map.z.iter().zip(&searched.map.z).filter(|(a, _)| a.is_finite()).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
    assert!(apart < 1e-4, "the search and the closed form differ by {apart:.5} mm");
}

#[test]
fn the_simulated_stock_shades_a_round_wall_smoothly() {
    // A round bar stood on end: on the grid its side is a staircase of x- and y-facing steps.
    // Each wall vertex is shaded facing out from the axis, not along the step it stands on.
    let shape = StockShape::Cylinder { axis: crate::setup::Axis::Z, radius: 10.0, start: 0.0, end: 5.0 };
    let stock = crate::simulate::StockMap::new(&shape, 0.25).unwrap();
    let mesh = crate::simulate::stock_mesh(&stock, 1);
    let mut worst = 0.0f64;
    let mut walls = 0;
    for (n, p) in mesh.normals.iter().zip(&mesh.positions) {
        if n.z.abs() > 1e-9 || p.z > 4.9 {
            continue;
        }
        let Some(radial) = Vec3::new(p.x, p.y, 0.0).normalized() else { continue };
        worst = worst.max(n.dot(radial).clamp(-1.0, 1.0).acos().to_degrees());
        walls += 1;
    }
    assert!(walls > 100, "{walls} wall vertices");
    assert!(worst < 5.0, "a wall vertex is shaded {worst:.1} deg off the radial direction");
    // Every face winds outward: the mesh encloses the bar's volume with a positive sign.
    let volume: f64 = mesh
        .triangles
        .iter()
        .map(|t| {
            let [a, b, c] = t.map(|k| mesh.positions[k as usize]);
            a.dot(b.cross(c)) / 6.0
        })
        .sum();
    let bar = std::f64::consts::PI * 100.0 * 5.0;
    // Closed: every edge is used once each way (no gaps where the outline steps diagonally).
    let key = |p: Vec3| ((p.x * 1000.0).round() as i64, (p.y * 1000.0).round() as i64, (p.z * 1000.0).round() as i64);
    let mut edges: std::collections::HashMap<_, i32> = Default::default();
    for t in &mesh.triangles {
        for e in 0..3 {
            let (a, b) = (key(mesh.positions[t[e] as usize]), key(mesh.positions[t[(e + 1) % 3] as usize]));
            *edges.entry((a.min(b), a.max(b))).or_default() += if a < b { 1 } else { -1 };
        }
    }
    assert_eq!(edges.values().filter(|v| **v != 0).count(), 0, "open edges");
    assert!((volume - bar).abs() < bar * 0.03, "enclosed {volume:.0} mm³, the bar {bar:.0}");
    // A round pocket milled into a block: its wall stands within the top surface, between
    // neighbouring vertices, and faces the pocket's axis all the way round.
    let block = StockShape::Box { min: Vec3::new(-15.0, -15.0, 0.0), max: Vec3::new(15.0, 15.0, 5.0) };
    let mut stock = crate::simulate::StockMap::new(&block, 0.25).unwrap();
    stock.cut(&flat(20.0), Vec3::new(0.0, 0.0, 2.0), Vec3::new(0.0, 0.0, 2.0));
    let mesh = crate::simulate::stock_mesh(&stock, 1);
    let mut worst = 0.0f64;
    let mut walls = 0;
    for (n, p) in mesh.normals.iter().zip(&mesh.positions) {
        if n.z < 0.0 || n.z > 0.7 || p.x.abs() > 12.0 || p.y.abs() > 12.0 {
            continue;
        }
        let Some(inward) = Vec3::new(-p.x, -p.y, 0.0).normalized() else { continue };
        let Some(across) = Vec3::new(n.x, n.y, 0.0).normalized() else { continue };
        worst = worst.max(across.dot(inward).clamp(-1.0, 1.0).acos().to_degrees());
        walls += 1;
    }
    assert!(walls > 100, "{walls} pocket wall vertices");
    assert!(worst < 5.0, "a pocket wall vertex faces {worst:.1} deg off the axis");
    // Turned over, the pocket is in the floor: its wall is drawn by the floor's own steps and
    // faces the axis too.
    let block = StockShape::Box { min: Vec3::new(0.0, 0.0, 0.0), max: Vec3::new(30.0, 30.0, 5.0) };
    let mut stock = crate::simulate::StockMap::new(&block, 0.25).unwrap();
    stock.cut(&flat(20.0), Vec3::new(15.0, 15.0, 2.0), Vec3::new(15.0, 15.0, 2.0));
    let flipped =
        Frame { origin: Vec3::new(0.0, 30.0, 0.0), x: Vec3::new(1.0, 0.0, 0.0), y: Vec3::new(0.0, -1.0, 0.0), z: Vec3::new(0.0, 0.0, -1.0) };
    let (under, exact) = stock.transfer(&Frame::IDENTITY, &flipped).unwrap();
    assert!(exact);
    let mesh = crate::simulate::stock_mesh(&under, 1);
    let mut worst = 0.0f64;
    let mut walls = 0;
    for (n, p) in mesh.normals.iter().zip(&mesh.positions) {
        if n.z > 0.0 || n.z < -0.7 || (p.x - 15.0).abs() > 12.0 || (p.y - 15.0).abs() > 12.0 {
            continue;
        }
        let Some(inward) = Vec3::new(15.0 - p.x, 15.0 - p.y, 0.0).normalized() else { continue };
        let Some(across) = Vec3::new(n.x, n.y, 0.0).normalized() else { continue };
        worst = worst.max(across.dot(inward).clamp(-1.0, 1.0).acos().to_degrees());
        walls += 1;
    }
    assert!(walls > 100, "{walls} pocket wall vertices underneath");
    assert!(worst < 5.0, "a pocket wall vertex underneath faces {worst:.1} deg off the axis");
}

#[test]
fn a_short_sprue_is_kept_clear_of_only_at_its_own_heights() {
    // A sprue 2 mm tall at mid height beside a block: roughing keeps the tool clear of it all
    // round, and still clears the stock above it (the stock below it is the other side's).
    use crate::boundary::{Boundary, Containment, Plan, Source};
    let m = DropMesh::new(&box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 20.0, 10.0)));
    let (lo, hi) = (Vec3::new(20.0, 8.0, 4.0), Vec3::new(30.0, 12.0, 6.0));
    let sprue = DropMesh::new(&box_mesh(lo, hi));
    let tool = flat(6.0);
    let mut ctx = ctx_3d(&tool, &m, heights(12.0, 0.0));
    ctx.stock = StockShape::Box { min: Vec3::new(-15.0, -15.0, 0.0), max: Vec3::new(35.0, 35.0, 12.0) };
    ctx.fixtures = Some(&sprue);
    let b = Boundary { source: Source::Part, containment: Containment::Outside, offset: 12.0, fixture_clearance: 0.5, ..Boundary::default() };
    let kind: OpKind = serde_json::from_value(serde_json::json!({ "type": "adaptive3d", "stepdown": 1.0, "optimal_load": 1.0 })).unwrap();
    ctx.boundary = Plan::new(&b, &kind, false, true, false);
    let mut o = op(kind);
    o.tolerance = 0.05;
    let (tp, _) = generate(&o, &ctx).unwrap();
    // How far the flat tool, its tip at `p`, comes within the clearance of the sprue.
    let (r, c) = (3.0, 0.5);
    let into = |p: Vec3| {
        let q = Vec2::new(p.x.clamp(lo.x, hi.x), p.y.clamp(lo.y, hi.y));
        let across = (Vec2::new(p.x, p.y) - q).len();
        if across < r + c && p.z < hi.z + c { (r + c - across).min(hi.z + c - p.z) } else { 0.0 }
    };
    let mut worst = 0.0_f64;
    let mut above = 0;
    let mut from: Option<Vec3> = None;
    for mv in &tp.moves {
        if let (MoveKind::Cut, Some(a)) = (mv.kind, from) {
            for k in 0..=20 {
                let p = a.lerp(mv.to, k as f64 / 20.0);
                worst = worst.max(into(p));
                if p.x > lo.x + 1.0 && p.x < hi.x - 1.0 && p.y > lo.y && p.y < hi.y && p.z > hi.z {
                    above += 1;
                }
            }
        }
        from = Some(mv.to);
    }
    assert!(worst <= 0.06, "the tool comes {worst} mm inside the sprue's clearance");
    assert!(above > 0, "the stock above the sprue is left uncut");
    // The simulation agrees: passing over the sprue clear of it is no collision, and a cut
    // through it is one.
    let mut stock = StockMap::new(&ctx.stock, 0.25).unwrap();
    let rep = simulate(&mut stock, &tool, &tp, None, None, None, Some(&sprue), 0.01).unwrap();
    assert_eq!(rep.fixture_collisions, 0);
    let mut through = Toolpath::new();
    through.rapid(Vec3::new(25.0, 0.0, 20.0)).unwrap();
    through.rapid(Vec3::new(25.0, 0.0, 5.0)).unwrap();
    through.cut(Vec3::new(25.0, 20.0, 5.0), 500.0).unwrap();
    let rep = simulate(&mut stock, &tool, &through, None, None, None, Some(&sprue), 0.01).unwrap();
    assert!(rep.fixture_collisions > 0);
}

#[test]
fn rest_machining_turned_over_cuts_the_web_and_not_the_air_under_it() {
    // What a setup turned over sees: a 1.5 mm web on top of the stock round a block, air under
    // it, and a column of stock standing under a sprue (here 4 x 4 mm at x 28..32, y 8..12).
    let m = DropMesh::new(&box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 20.0, 12.0)));
    let tool = flat(6.0);
    let mut ctx = ctx_3d(&tool, &m, heights(12.0, 0.0));
    ctx.stock = StockShape::Box { min: Vec3::new(-15.0, -15.0, 0.0), max: Vec3::new(35.0, 35.0, 12.0) };
    let b = solidcraft_geom::Aabb2 { min: Vec2::new(-16.0, -16.0), max: Vec2::new(36.0, 36.0) };
    let mut tops = HeightMap::new(b, 0.25, 12.0).unwrap();
    let mut floor = HeightMap::new(b, 0.25, 10.5).unwrap();
    for j in 0..floor.ny {
        for i in 0..floor.nx {
            let p = floor.point(i, j);
            if (28.0..=32.0).contains(&p.x) && (8.0..=12.0).contains(&p.y) {
                floor.set(i, j, 0.0);
            }
            if (0.0..=20.0).contains(&p.x) && (0.0..=20.0).contains(&p.y) {
                tops.set(i, j, 12.0);
                floor.set(i, j, 0.0);
            }
        }
    }
    ctx.rest = Some(&tops);
    ctx.rest_floor = Some(&floor);
    // The sprue the column stands on, kept clear of.
    let sprue = DropMesh::new(&box_mesh(Vec3::new(28.0, 8.0, 2.0), Vec3::new(32.0, 12.0, 4.0)));
    ctx.fixtures = Some(&sprue);
    let kind: OpKind = serde_json::from_value(serde_json::json!({ "type": "adaptive3d", "stepdown": 1.0, "optimal_load": 1.0 })).unwrap();
    ctx.boundary = crate::boundary::Plan::new(
        &crate::boundary::Boundary {
            source: crate::boundary::Source::Part,
            containment: crate::boundary::Containment::Outside,
            offset: 12.0,
            ..Default::default()
        },
        &kind,
        false,
        true,
        true,
    );
    let mut o = op(kind);
    o.tolerance = 0.05;
    let (tp, _) = generate(&o, &ctx).unwrap();
    let cuts: Vec<Vec3> = tp.moves.iter().filter(|m| m.kind == MoveKind::Cut).map(|m| m.to).collect();
    assert!(cuts.iter().any(|p| p.z > 10.0), "the web is cut");
    // The column standing on the sprue is cut down to the sprue (top 4, 1 mm clearance), not
    // left a step-down above it, and never into it.
    let over = cuts.iter().filter(|p| (28.5..=31.5).contains(&p.x) && (8.5..=11.5).contains(&p.y)).map(|p| p.z).fold(f64::INFINITY, f64::min);
    assert!((5.0..5.2).contains(&over), "lowest cut over the sprue {over}");
    let deep: Vec<&Vec3> = cuts.iter().filter(|p| p.z < 10.0).collect();
    assert!(!deep.is_empty(), "the column under the sprue is cut");
    for p in deep {
        assert!(p.x > 28.0 - 3.0 - 1.0 && p.x < 32.0 + 4.0 && p.y > 8.0 - 4.0 && p.y < 12.0 + 4.0, "cuts air under the web at {p:?}");
    }
}

#[test]
fn boundaries_follow_the_part_and_choose_by_what_the_operation_does() {
    use crate::boundary::{Boundary, Containment, Plan, Source, region};
    let kind = |t: &str| -> OpKind { serde_json::from_value(serde_json::json!({ "type": t })).unwrap() };
    // A 20 × 20 block in a 100 × 100 stock, a 6 mm cutter.
    let m = DropMesh::new(&box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 20.0, 10.0)));
    let tool = flat(6.0);
    let mut ctx = ctx_3d(&tool, &m, heights(12.0, 0.0));
    ctx.stock = StockShape::Box { min: Vec3::new(-40.0, -40.0, 0.0), max: Vec3::new(60.0, 60.0, 12.0) };
    let bounds_for = |ctx: &mut Context, plan: Plan| {
        ctx.boundary = plan;
        ctx.boundary_cache = Default::default();
        let (loops, rep) = region(ctx).unwrap();
        (polyline::bounds_of(&loops), rep, loops)
    };
    let auto = Boundary::default();
    // Roughing: the part's outline, the tool outside it and a ring a tool wide cleared around.
    let plan = Plan::new(&auto, &kind("adaptive3d"), false, true, false);
    assert_eq!((plan.source, plan.containment), (Source::Part, Containment::Outside));
    let (b, rep, _) = bounds_for(&mut ctx, plan);
    assert!(close(b.min.x, -6.0, 0.3) && close(b.max.y, 26.0, 0.3), "{b:?}");
    assert!(rep.why.contains("roughing around the part"), "{}", rep.why);
    // Surface finishing: the tool's centre on the part.
    let plan = Plan::new(&auto, &kind("parallel"), false, true, false);
    assert_eq!((plan.source, plan.containment), (Source::Part, Containment::Center));
    let (b, rep, _) = bounds_for(&mut ctx, plan);
    assert!(close(b.min.x, 0.0, 0.3) && close(b.max.x, 20.0, 0.3), "{b:?}");
    assert!((rep.area_mm2 - 400.0).abs() < 15.0, "{}", rep.area_mm2);
    // Walls: the tool outside so it reaches them.
    let plan = Plan::new(&auto, &kind("contour3d"), false, true, false);
    let (b, _, _) = bounds_for(&mut ctx, plan);
    assert!(close(b.min.x, -3.0, 0.3), "{b:?}");
    // No bodies: the stock.
    let plan = Plan::new(&auto, &kind("adaptive3d"), false, false, false);
    assert_eq!(plan.source, Source::Stock);
    // A selection: roughing keeps the tool inside it, finishing machines all of it.
    ctx.geometry.loops = vec![polyline::rect(Vec2::new(0.0, 0.0), Vec2::new(10.0, 10.0))];
    let plan = Plan::new(&auto, &kind("pocket3d"), true, true, false);
    assert_eq!((plan.source, plan.containment), (Source::Selection, Containment::Inside));
    let (b, _, _) = bounds_for(&mut ctx, plan);
    assert!(close(b.min.x, 3.0, 0.05) && close(b.max.x, 7.0, 0.05), "{b:?}");
    let plan = Plan::new(&auto, &kind("scallop"), true, true, false);
    assert_eq!(plan.containment, Containment::Center);
    ctx.geometry.loops.clear();
    // Grown far, the boundary stops at the stock (the tool's edge at its edge).
    let wide = Boundary { source: Source::Part, containment: Containment::Center, offset: 100.0, ..Boundary::default() };
    let (b, rep, _) = bounds_for(&mut ctx, Plan::new(&wide, &kind("parallel"), false, true, false));
    assert!(close(b.min.x, -43.0, 0.3) && close(b.max.x, 63.0, 0.3), "{b:?}");
    assert!(rep.clipped_to_stock);
    // A clamp beside the part is kept clear of by the tool's radius and the clearance.
    let clamp = DropMesh::new(&box_mesh(Vec3::new(30.0, 0.0, 0.0), Vec3::new(40.0, 20.0, 15.0)));
    ctx.fixtures = Some(&clamp);
    let near = Boundary { source: Source::Part, containment: Containment::Outside, offset: 20.0, ..Boundary::default() };
    // A 3D operation keeps clear of it as a solid, so the boundary still covers it ...
    let (_, rep, loops) = bounds_for(&mut ctx, Plan::new(&near, &kind("adaptive3d"), false, true, false));
    assert!(rep.fixtures_avoided);
    assert!(polyline::set_contains(&loops, Vec2::new(35.0, 10.0)), "solid fixtures stay in the boundary");
    // ... and one that keeps clear of its outline has it taken out at every height.
    let mut flat_plan = Plan::new(&near, &kind("adaptive3d"), false, true, false);
    flat_plan.fixtures_as_solids = false;
    let (_, rep, loops) = bounds_for(&mut ctx, flat_plan);
    assert!(rep.fixtures_avoided);
    assert!(!polyline::set_contains(&loops, Vec2::new(35.0, 10.0)), "not over the clamp");
    assert!(!polyline::set_contains(&loops, Vec2::new(27.0, 10.0)), "3 mm radius + 1 mm clearance from the clamp");
    assert!(polyline::set_contains(&loops, Vec2::new(-10.0, 10.0)), "the other side is free");
    ctx.fixtures = None;
    // And the toolpath: adaptive clearing now stays around the part, not across the whole stock.
    ctx.boundary = Plan::new(&auto, &kind("adaptive3d"), false, true, false);
    ctx.boundary_cache = Default::default();
    let mut o = op(kind("adaptive3d"));
    o.tolerance = 0.05;
    if let OpKind::Adaptive3d { stepdown, optimal_load, .. } = &mut o.kind {
        *stepdown = 5.0;
        *optimal_load = 1.0;
    }
    let (tp, notice) = generate(&o, &ctx).unwrap();
    let (lo, hi) = cutting_bounds(&tp);
    assert!(lo.x > -6.5 && hi.x < 26.5, "{lo:?} {hi:?}");
    let _ = notice;
    let r = ctx.boundary_report().unwrap();
    let mut n = crate::notice::Notice::default();
    r.add_to(&mut n);
    assert_eq!(n.values["boundary_source"], "part");
}

#[test]
fn a_selected_pocket_floor_leaves_its_island_standing() {
    use crate::boundary::{Containment, Plan, Source};
    // A 40 × 30 pocket floor at z = 12 with a 10 × 10 island standing to z = 20.
    let floor = box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(40.0, 30.0, 12.0));
    let island = box_mesh(Vec3::new(15.0, 10.0, 0.0), Vec3::new(25.0, 20.0, 20.0));
    let mesh = DropMesh::from_meshes([&floor, &island]);
    let tool = flat(2.0);
    let mut ctx = ctx_3d(&tool, &mesh, heights(20.0, 12.0));
    // The floor face picked: its outline and the island's as a hole.
    let mut hole = polyline::rect(Vec2::new(15.0, 10.0), Vec2::new(25.0, 20.0));
    hole.reverse();
    ctx.geometry.loops = polyline::normalize_set(&[polyline::rect(Vec2::new(0.0, 0.0), Vec2::new(40.0, 30.0)), hole]);
    ctx.boundary = Plan::fixed(Source::Selection, Containment::Inside);
    let o = op(OpKind::Pocket3d { stepover: 0.8, stepdown: 1.0, direction: Default::default(), flat_area_detection: true, order_by_depth: false });
    let (tp, _) = generate(&o, &ctx).unwrap();
    assert!(!tp.is_empty());
    let mut prev: Option<Vec3> = None;
    for m in &tp.moves {
        if let Some(a) = prev
            && (m.is_cutting() || m.kind == MoveKind::Link)
        {
            for k in 0..=10 {
                let p = a + (m.to - a) * (k as f64 / 10.0);
                // Within the tool's radius (less a cell) of the island.
                let (dx, dy) = ((15.0 - p.x).max(p.x - 25.0).max(0.0), (10.0 - p.y).max(p.y - 20.0).max(0.0));
                let inside = (dx * dx + dy * dy).sqrt() < 0.9;
                assert!(!(inside && p.z < 20.0 - 1e-6), "{:?} move into the island at {p:?}", m.kind);
            }
        }
        prev = Some(m.to);
    }
    // And the simulation agrees, and draws no gouge.
    let cell = crate::simulate::stock_cell(&ctx.stock, 0.05).unwrap();
    let mut stock = StockMap::new(&ctx.stock, cell).unwrap();
    let model = model_map(&mesh, &stock.map, -1.0);
    let rep = simulate(&mut stock, &tool, &tp, None, Some(&model), Some(&mesh), None, 0.05).unwrap();
    assert_eq!(rep.gouge_cells, 0, "{rep:?}");
    assert!(crate::simulate::gouge_mesh(&stock, &model, 0.05).triangles.is_empty());
    // A cut through the island is a gouge, drawn where it is.
    stock.cut(&tool, Vec3::new(14.0, 15.0, 13.0), Vec3::new(26.0, 15.0, 13.0));
    let g = crate::simulate::gouge_mesh(&stock, &model, 0.05);
    assert!(!g.triangles.is_empty());
    assert!(g.positions.iter().all(|p| p.x > 14.0 && p.x < 26.0 && p.y > 13.5 && p.y < 16.5), "only along the cut");
}

#[test]
fn a_round_island_in_a_selected_pocket_is_left_standing() {
    use crate::boundary::{Containment, Plan, Source};
    // A 34 × 28 floor at z = 12 with a round island 12 across standing to z = 20, as a joined
    // cylinder comes out of the kernel: a fan of long thin triangles on its top.
    let n = 64;
    let ring: Vec<Vec2> = (0..n)
        .map(|k| {
            let a = k as f64 / n as f64 * std::f64::consts::TAU;
            Vec2::new(25.0 + 6.0 * a.cos(), 22.0 + 6.0 * a.sin())
        })
        .collect();
    let mut cyl = Mesh::default();
    cyl.positions.push(Vec3::new(25.0, 22.0, 20.0));
    for p in &ring {
        cyl.positions.push(Vec3::new(p.x, p.y, 20.0));
        cyl.positions.push(Vec3::new(p.x, p.y, 12.0));
    }
    for k in 0..n as u32 {
        let (a, b) = (1 + 2 * k, 1 + 2 * ((k + 1) % n as u32));
        cyl.triangles.push([0, a, b]);
        cyl.triangles.push([a, a + 1, b + 1]);
        cyl.triangles.push([a, b + 1, b]);
    }
    let floor = box_mesh(Vec3::new(8.0, 8.0, 0.0), Vec3::new(42.0, 36.0, 12.0));
    let mesh = DropMesh::from_meshes([&floor, &cyl]);
    let tool = flat(2.0);
    // Heights as a setup gives them: from the stock's top (well above) to the model's bottom.
    let mut ctx = ctx_3d(&tool, &mesh, heights(37.0, 0.0));
    ctx.stock = StockShape::Box { min: Vec3::new(-1.0, -1.0, 0.0), max: Vec3::new(101.0, 71.0, 37.0) };
    let mut hole = ring.clone();
    hole.reverse();
    ctx.geometry.loops = polyline::normalize_set(&[polyline::rect(Vec2::new(8.0, 8.0), Vec2::new(42.0, 36.0)), hole]);
    ctx.boundary = Plan::fixed(Source::Selection, Containment::Inside);
    // The operation's own tolerance (the default), which sets a fine grid.
    ctx.tolerance = 0.01;
    let o = op(OpKind::Pocket3d { stepover: 0.8, stepdown: 1.0, direction: Default::default(), flat_area_detection: true, order_by_depth: false });
    let (tp, _) = generate(&o, &ctx).unwrap();
    for m in tp.moves.iter().filter(|m| m.is_cutting()) {
        let d = ((m.to.x - 25.0).powi(2) + (m.to.y - 22.0).powi(2)).sqrt();
        assert!(!(d < 6.9 && m.to.z < 20.0 - 1e-6), "cut into the island at {:?} (d = {d})", m.to);
    }
}

#[test]
fn spindle_load_of_a_6mm_rough_in_6061_on_a_carvera() {
    use crate::kits::Material;
    use crate::load::{Engagement, engagement, estimate, issues};
    let carvera = Machine::preset("carvera").unwrap();
    let mut t = flat(6.0);
    t.flutes = 2;
    t.flute_length = 22.0;
    t.feeds.spindle_rpm = 15000.0;
    t.feeds.cutting = 1500.0;
    let load = |t: &Tool, ae: f64| estimate(t, Engagement { ae, ap: 4.0, slotting: false }, Material::Aluminium, &carvera).unwrap();
    let at = |ae: f64| load(&t, ae);
    // 15 % stepover, 4 mm deep: about 170 W of the 200 W spindle, 36 N on average.
    let l = at(0.9);
    assert!(close(l.power_w, 170.0, 3.0) && close(l.force_mean_n, 36.0, 1.0), "{l:?}");
    assert!(close(l.spindle_share, 0.85, 0.02) && close(l.removal_cm3_min, 5.4, 0.01), "{l:?}");
    // 20 % is past the spindle: a warning the person may overrule; 10 % has room.
    let e = Engagement { ae: 1.2, ap: 4.0, slotting: false };
    let codes = |ae: f64| {
        issues(&at(ae), Engagement { ae, ..e }, &t, Material::Aluminium, carvera.axis_drive).iter().map(|i| i.code.clone()).collect::<Vec<_>>()
    };
    assert_eq!(codes(1.2), vec!["spindle_overload"]);
    assert!(codes(0.6).is_empty());
    // Half the speed, half the power: the same cut is twice the share.
    let mut slow = t.clone();
    slow.feeds.spindle_rpm = 7500.0;
    slow.feeds.cutting = 750.0;
    assert!(close(load(&slow, 0.9).spindle_share, 0.85, 0.02), "{:?}", load(&slow, 0.9));
    // The X/Y drives: the peak force (tangential and radial) against what they take, when the
    // machine file says; unknown, nothing is claimed.
    assert!(close(l.axis_force_n, 248.0, 3.0) && l.axis_share == 0.0, "{l:?}");
    let mut weak = carvera.clone();
    weak.axis_force_n = 200.0;
    let w = estimate(&t, Engagement { ae: 0.9, ap: 4.0, slotting: false }, Material::Aluminium, &weak).unwrap();
    let codes_w: Vec<String> =
        issues(&w, e, &t, Material::Aluminium, crate::machine::AxisDrive::OpenLoopStepper).iter().map(|i| i.code.clone()).collect();
    assert!(codes_w.contains(&"axis_overload".to_string()), "{codes_w:?}");
    assert_eq!(carvera.axis_drive, crate::machine::AxisDrive::Servo);
    assert_eq!(Machine::preset("z1").unwrap().axis_drive, crate::machine::AxisDrive::OpenLoopStepper);
    assert_eq!(Machine::preset("z1_pro").unwrap().axis_drive, crate::machine::AxisDrive::ClosedLoopStepper);
    // An adaptive rough's engagement is its load and stepdown, capped by the flutes; a pocket
    // starts with a full-width cut; finishing has none.
    let a = OpKind::Adaptive3d { optimal_load: 0.9, stepdown: 30.0, minimum_radius: 0.0, direction: Default::default(), flat_area_detection: true };
    assert_eq!(engagement(&a, &t), Some(Engagement { ae: 0.9, ap: 22.0, slotting: false }));
    let p = OpKind::Pocket3d { stepover: 0.0, stepdown: 0.0, direction: Default::default(), flat_area_detection: true, order_by_depth: false };
    assert_eq!(engagement(&p, &t).map(|e| (e.ae, e.slotting)), Some((6.0, true)));
}

#[test]
fn a_loop_that_doubles_back_in_a_tiny_zigzag_still_offsets_inward() {
    // A 20 x 20 square whose bottom edge crosses back over itself 0.05 mm (as a corner-rounded
    // contour can): the stitched offset must still close, and the rings fill the pocket.
    let sq: Vec<Vec2> = vec![
        Vec2::new(0.0, 0.0),
        Vec2::new(10.0, 0.0),
        Vec2::new(9.95, 0.03),
        Vec2::new(9.95, -0.02),
        Vec2::new(20.0, 0.0),
        Vec2::new(20.0, 20.0),
        Vec2::new(0.0, 20.0),
    ];
    let clean = polyline::untangle(&sq, 8);
    assert_eq!(clean.len(), 6, "the little loop is cut out at the crossing: {clean:?}");
    let inner = offset_set(std::slice::from_ref(&sq), -0.6, 0.01).unwrap();
    assert_eq!(inner.len(), 1);
    assert!((polyline::set_area(&inner) - 18.8 * 18.8).abs() < 1.0, "{}", polyline::set_area(&inner));
    let fam = inward_family(&[sq], 1.0, 0.01, 100).unwrap();
    assert!(fam.len() > 5, "{}", fam.len());
}

#[test]
fn the_default_post_is_the_machine_s_own_else_by_its_axes() {
    let mut m = Machine::three_axis();
    m.post.clear();
    assert_eq!(Post::default_for(&m), "generic");
    let mut rotary = Machine::four_axis_a();
    rotary.post.clear();
    assert_eq!(Post::default_for(&rotary), "fiveaxis");
    rotary.post = "mach3".into();
    assert_eq!(Post::default_for(&rotary), "mach3");
    // Every built-in machine names a post that exists.
    for e in crate::catalog::builtin() {
        let id = Post::default_for(&e.machine);
        assert!(Post::builtin(id).is_some(), "{}: {id}", e.id);
    }
}

#[test]
fn roughing_keeps_the_tool_off_the_part_at_its_open_edge() {
    // Where a terrain sheet just ends, the free region at a level is traced across a jump in
    // the CL map. Each level's tool positions are checked with the exact drop cutter, every
    // 0.25 mm along every move at the level, with the tool 0.02 mm narrower (a touch at its rim
    // is no cut): none may stand more than 0.1 mm below the surface (the roughing tolerance is up to 0.08 mm). Before,
    // the outline there was simplified by up to a cell and then shrunk by only one, and these
    // terrains lost a sliver up to 0.25 mm wide and 6.6 mm tall off the sheet's edge.
    let tool = flat(8.0);
    let probe = flat(8.0 - 0.04);
    let pocket = OpKind::Pocket3d { stepover: 3.2, stepdown: 3.0, direction: Default::default(), flat_area_detection: false, order_by_depth: false };
    let adaptive =
        OpKind::Adaptive3d { optimal_load: 1.5, stepdown: 3.0, minimum_radius: 0.0, direction: Default::default(), flat_area_detection: true };
    let cases = [4u64, 13, 18].map(|s| (s, &pocket)).into_iter().chain([13u64, 21].map(|s| (s, &adaptive)));
    for (seed, kind) in cases {
        let (mesh, tol) = bumpy_terrain(seed);
        let floor = mesh.bounds.min.z - 50.0;
        let mut ctx = ctx_3d(&tool, &mesh, heights(mesh.bounds.max.z + 2.0, mesh.bounds.min.z));
        ctx.tolerance = tol;
        let o = op(kind.clone());
        let name = o.kind.type_name();
        let (tp, _) = generate(&o, &ctx).unwrap_or_else(|e| panic!("terrain {seed}: {name} failed: {e}"));
        let mut worst = (0.0f64, Vec3::new(0.0, 0.0, 0.0));
        for w in tp.moves.windows(2) {
            let (a, m) = (w[0].to, &w[1]);
            if m.kind == MoveKind::Rapid || (a.z - m.to.z).abs() > 1e-9 {
                continue;
            }
            let n = ((a.dist(m.to) / 0.25).ceil() as usize).max(1);
            for k in 0..=n {
                let p = a + (m.to - a) * (k as f64 / n as f64);
                if let Some(c) = mesh.drop_z(&probe, Vec2::new(p.x, p.y), floor)
                    && c.z - p.z > worst.0
                {
                    worst = (c.z - p.z, p);
                }
            }
        }
        assert!(worst.0 <= 0.1, "terrain {seed}, {name}: the tool cuts {:.2} mm into the part at {:?}", worst.0, worst.1);
        // The simulation's own check along the moves agrees.
        assert_eq!(crate::simulate::move_gouges(&mesh, &tool, &tp, None, 0.05, &CutAllowance::default()), (0, None), "terrain {seed}, {name}");
    }
}

#[test]
fn the_simulation_reports_a_wall_cut_from_the_side() {
    // A 6 mm flat along the side of a 20 × 20 × 10 block, its edge 0.2 mm inside the wall: the
    // columns beside a wall are never counted as gouged, so only the check along the moves
    // sees it.
    let mesh = DropMesh::new(&box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 20.0, 10.0)));
    let shape = StockShape::Box { min: Vec3::new(-8.0, -8.0, 0.0), max: Vec3::new(28.0, 28.0, 10.0) };
    let run = |tool: &Tool, tp: &Toolpath| {
        let mut stock = StockMap::new(&shape, 0.25).unwrap();
        let model = model_map(&mesh, &stock.map, -1.0);
        simulate(&mut stock, tool, tp, None, Some(&model), Some(&mesh), None, 0.05).unwrap()
    };
    let along = |y: f64| {
        let mut tp = Toolpath::new();
        tp.rapid(Vec3::new(-6.0, y, 15.0)).unwrap();
        tp.push(crate::toolpath::Move::new(MoveKind::Plunge, Vec3::new(-6.0, y, 2.0), 300.0)).unwrap();
        tp.cut(Vec3::new(26.0, y, 2.0), 1000.0).unwrap();
        tp.rapid(Vec3::new(26.0, y, 15.0)).unwrap();
        tp
    };
    let tool = flat(6.0);
    let rep = run(&tool, &along(-2.8));
    assert_eq!((rep.gouge_cells, rep.gouge_moves), (0, 1), "{rep:?}");
    let w = rep.gouge_move_worst.unwrap();
    assert!(w.move_index == 2 && close(w.depth_mm, 0.2, 1e-3) && close(w.at.y, -2.8, 1e-9), "{w:?}");
    assert!(rep.notice().issues.iter().any(|i| i.code == "gouge_move"), "{:?}", rep.notice().issues);
    // Along the wall, and within the tolerance of it, nothing is cut.
    for y in [-3.0, -2.95, -2.91] {
        let rep = run(&tool, &along(y));
        assert_eq!((rep.gouge_moves, rep.gouge_move_worst), (0, None), "y {y}");
    }
    // A diagonal across a corner, in by 0.2 mm half way along one long move.
    let mut tp = Toolpath::new();
    let off = (3.0 - 0.2) / 2.0f64.sqrt();
    tp.rapid(Vec3::new(-off - 4.0, -off + 4.0, 15.0)).unwrap();
    tp.push(crate::toolpath::Move::new(MoveKind::Plunge, Vec3::new(-off - 4.0, -off + 4.0, 2.0), 300.0)).unwrap();
    tp.cut(Vec3::new(-off + 4.0, -off - 4.0, 2.0), 1000.0).unwrap();
    assert_eq!(run(&tool, &tp).gouge_moves, 1);
    // A drill is meant to cut into the model, and rapids are checked against the stock.
    let mut tp = Toolpath::new();
    tp.rapid(Vec3::new(10.0, 10.0, 15.0)).unwrap();
    tp.push(crate::toolpath::Move::new(MoveKind::Plunge, Vec3::new(10.0, 10.0, 2.0), 300.0)).unwrap();
    assert_eq!(run(&tool, &tp).gouge_moves, 1);
    assert_eq!(run(&Tool::new(1, "drill", ToolKind::Drill { tip_angle_deg: 118.0 }, 6.0), &tp).gouge_moves, 0);
    let mut rapid = tp.clone();
    rapid.moves[1].kind = MoveKind::Rapid;
    let rep = run(&tool, &rapid);
    assert_eq!((rep.gouge_moves, rep.rapid_collisions), (0, 1), "{rep:?}");
    // The kinds `cam.simulate` leaves out, as they cut into the model on purpose.
    let cuts_in = |ty: &str| serde_json::from_value::<OpKind>(serde_json::json!({ "type": ty })).unwrap().cuts_into_model();
    assert!(["thread", "trace", "engrave"].iter().all(|t| cuts_in(t)));
    assert!(!["contour2d", "pocket2d", "slot", "pocket3d", "scallop"].iter().any(|t| cuts_in(t)));
}

/// Feed moves of `tool` through `points` past the 20 × 20 × 10 block at the origin, checked at
/// 0.05 mm for an operation allowed `allow`: how many cut into it, and the deepest.
fn block_gouges(tool: &Tool, points: &[(f64, f64, f64)], allow: CutAllowance) -> (usize, Option<crate::simulate::MoveGouge>) {
    let mesh = DropMesh::new(&box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 20.0, 10.0)));
    let mut tp = Toolpath::new();
    for (k, &(x, y, z)) in points.iter().enumerate() {
        let p = Vec3::new(x, y, z);
        if k == 0 { tp.rapid(p).unwrap() } else { tp.cut(p, 500.0).unwrap() }
    }
    crate::simulate::move_gouges(&mesh, tool, &tp, None, 0.05, &allow)
}

#[test]
fn a_cut_into_the_model_is_as_deep_as_it_goes_in_not_as_the_wall_is_tall() {
    // 0.2 mm into the side of a 10 mm wall, 8 mm below its top, by each kind of end mill.
    let none = CutAllowance::default();
    let bull = Tool::new(1, "bull", ToolKind::BullNose { corner_radius: 1.0 }, 6.0);
    for tool in [flat(6.0), ball(6.0), bull] {
        let (n, w) = block_gouges(&tool, &[(-6.0, -2.8, 2.0), (26.0, -2.8, 2.0)], none);
        assert!(n == 1 && w.is_some_and(|w| close(w.depth_mm, 0.2, 1e-3)), "{:?}: {w:?}", tool.kind);
    }
    // A plunge is as deep as it goes below the surface, with a tool wider or narrower than that.
    for d in [6.0, 2.0] {
        let (n, w) = block_gouges(&flat(d), &[(10.0, 10.0, 15.0), (10.0, 10.0, 7.0)], none);
        assert!(n == 1 && w.is_some_and(|w| close(w.depth_mm, 3.0, 1e-3)), "{d} mm: {w:?}");
    }
    // A low step hit from the side is no deeper than it is high.
    let (_, w) = block_gouges(&flat(6.0), &[(-6.0, -1.0, 9.5), (26.0, -1.0, 9.5)], none);
    assert!(w.is_some_and(|w| close(w.depth_mm, 0.5, 1e-3)), "{w:?}");
    // The plunge is the worst of a toolpath that also grazes the tall wall.
    let (n, w) = block_gouges(&flat(6.0), &[(-6.0, -2.8, 2.0), (26.0, -2.8, 2.0), (26.0, -2.8, 15.0), (10.0, 10.0, 15.0), (10.0, 10.0, 7.0)], none);
    assert!(n == 2 && w.is_some_and(|w| w.move_index == 4 && close(w.depth_mm, 3.0, 1e-3)), "{n}, {w:?}");
}

#[test]
fn a_bull_nose_cutting_into_a_slope_is_reported() {
    // A 45° ramp, and a 6 mm bull nose run along its contour line `deep` mm into it (square to
    // the slope). Its corner shrinks with it when it is dropped narrower, so 0.12 mm counts past
    // a slack of 0.1 mm, even with a corner radius within that of the tool's radius.
    let ramp = Mesh {
        positions: vec![Vec3::new(-20.0, -20.0, -20.0), Vec3::new(20.0, -20.0, 20.0), Vec3::new(20.0, 20.0, 20.0), Vec3::new(-20.0, 20.0, -20.0)],
        triangles: vec![[0, 1, 2], [0, 2, 3]],
        ..Default::default()
    };
    let mesh = DropMesh::new(&ramp);
    for corner_radius in [1.0, 2.0, 2.95] {
        let tool = Tool::new(1, "bull", ToolKind::BullNose { corner_radius }, 6.0);
        let on = mesh.drop_z(&tool, Vec2::new(0.0, 0.0), -30.0).unwrap().z;
        for (deep, n) in [(0.08, 0), (0.12, 1)] {
            let z = on - deep * 2.0f64.sqrt();
            let mut tp = Toolpath::new();
            tp.rapid(Vec3::new(0.0, -5.0, z)).unwrap();
            tp.cut(Vec3::new(0.0, 5.0, z), 500.0).unwrap();
            let found = crate::simulate::move_gouges(&mesh, &tool, &tp, None, 0.05, &CutAllowance::default());
            assert_eq!(found.0, n, "corner {corner_radius}, {deep} mm deep: {found:?}");
            assert!(found.1.is_none_or(|w| close(w.depth_mm, deep, 1e-3)), "corner {corner_radius}: {found:?}");
        }
    }
}

#[test]
fn a_cut_within_the_operations_own_tolerance_is_no_gouge() {
    // An operation's path may be twice its tolerance off the surface: once where the surface is
    // sampled and once where the path is simplified. Over a dome at 0.2 mm, that is into the part.
    let mesh = DropMesh::new(&dome_on_a_slab());
    let coarse = CutAllowance { tolerance: 0.2, ..Default::default() };
    for tool in [flat(6.0), ball(6.0)] {
        for ty in ["parallel", "contour3d", "scallop", "radial", "spiral"] {
            let kind: OpKind = serde_json::from_value(serde_json::json!({ "type": ty })).unwrap();
            let mut ctx = ctx_3d(&tool, &mesh, heights(mesh.bounds.max.z + 2.0, 0.0));
            ctx.tolerance = 0.2;
            let (tp, _) = generate(&op(kind), &ctx).unwrap();
            let run = |a: CutAllowance| crate::simulate::move_gouges(&mesh, &tool, &tp, None, 0.05, &a);
            // (A flat's radial passes happen to stay within 0.1 mm.)
            assert!(run(CutAllowance::default()).0 > 0 || ty == "radial", "{ty}, {:?}: nothing dips in", tool.kind);
            assert_eq!(run(coarse), (0, None), "{ty}, {:?}", tool.kind);
        }
    }
    // A cut just past that is still reported: 2 × 0.2 mm, and 0.05 mm for the model's facets.
    for (deep, n) in [(0.43, 0), (0.47, 1)] {
        let side = block_gouges(&flat(6.0), &[(-6.0, deep - 3.0, 2.0), (26.0, deep - 3.0, 2.0)], coarse);
        let floor = block_gouges(&flat(6.0), &[(-6.0, 10.0, 10.0 - deep), (26.0, 10.0, 10.0 - deep)], coarse);
        for (count, worst) in [side, floor] {
            assert_eq!(count, n, "{deep}: {worst:?}");
            assert!(worst.is_none_or(|w| close(w.depth_mm, deep, 1e-3)), "{worst:?}");
        }
    }
}

#[test]
fn an_over_cut_asked_for_is_no_gouge() {
    // Negative stock to leave is meant to go into the model: radially into walls, axially into
    // floors, and neither lets the other through.
    let allow = |radial: f64, axial: f64| CutAllowance { tolerance: 0.01, radial, axial };
    let side = |d: f64, a: CutAllowance| block_gouges(&flat(6.0), &[(-6.0, d - 3.0, 2.0), (26.0, d - 3.0, 2.0)], a).0;
    let floor = |d: f64, a: CutAllowance| block_gouges(&flat(6.0), &[(-6.0, 10.0, 10.0 - d), (26.0, 10.0, 10.0 - d)], a).0;
    for (cut, mine, other) in
        [(&side as &dyn Fn(f64, CutAllowance) -> usize, allow(-0.3, 0.0), allow(0.0, -0.3)), (&floor, allow(0.0, -0.3), allow(-0.3, 0.0))]
    {
        // Up to the 0.3 mm asked for and the 0.1 mm slack; 0.02 mm more is a gouge.
        assert_eq!([cut(0.3, mine), cut(0.38, mine), cut(0.42, mine)], [0, 0, 1]);
        assert_eq!([cut(0.08, other), cut(0.12, other), cut(0.3, other)], [0, 1, 1]);
        // Stock left on leaves the check of the model as it is.
        assert_eq!([cut(0.08, allow(0.5, 0.5)), cut(0.12, allow(0.5, 0.5))], [0, 1]);
    }
    // The operations themselves, over a dome with a finer tolerance than the over-cut.
    let mesh = DropMesh::new(&dome_on_a_slab());
    for (radial, axial) in [(-0.3, 0.0), (0.0, -0.3), (-0.3, -0.3)] {
        for ty in ["parallel", "contour3d"] {
            let tool = ball(6.0);
            let kind: OpKind = serde_json::from_value(serde_json::json!({ "type": ty })).unwrap();
            let mut ctx = ctx_3d(&tool, &mesh, heights(mesh.bounds.max.z + 2.0, 0.0));
            (ctx.stock_to_leave_radial, ctx.stock_to_leave_axial) = (radial, axial);
            let (tp, _) = generate(&op(kind), &ctx).unwrap();
            let run = |a: CutAllowance| crate::simulate::move_gouges(&mesh, &tool, &tp, None, 0.05, &a);
            assert!(run(CutAllowance::default()).0 > 0, "{ty} {radial} {axial}: nothing cut in");
            assert_eq!(run(CutAllowance { tolerance: ctx.tolerance, radial, axial }), (0, None), "{ty} {radial} {axial}");
        }
    }
}

#[test]
fn no_3d_operation_is_reported_as_cutting_into_the_model() {
    // 3D operations with each kind of end mill, on smooth, boxy and bumpy parts. (A bull nose
    // only on the box: its drops on a fine curved mesh take minutes over all of these.)
    let parts = [dome_on_a_slab(), box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 20.0, 10.0))].map(|m| DropMesh::new(&m));
    let bumpy = bumpy_terrain(4).0;
    let mut ran = 0;
    for mesh in parts.iter().chain([&bumpy]) {
        for tool in [flat(6.0), ball(6.0), Tool::new(1, "bull", ToolKind::BullNose { corner_radius: 1.0 }, 6.0)] {
            for ty in ["pocket3d", "adaptive3d", "parallel", "contour3d", "steep_shallow", "scallop", "radial", "spiral", "morphed_spiral"] {
                if matches!(tool.kind, ToolKind::BullNose { .. }) && mesh.tris.len() > 12 {
                    continue;
                }
                let kind: OpKind = serde_json::from_value(serde_json::json!({ "type": ty })).unwrap();
                let mut ctx = ctx_3d(&tool, mesh, heights(mesh.bounds.max.z + 2.0, mesh.bounds.min.z));
                ctx.tolerance = 0.02;
                let Ok((tp, _)) = generate(&op(kind), &ctx) else { continue };
                let found = crate::simulate::move_gouges(mesh, &tool, &tp, None, 0.05, &CutAllowance::default());
                assert_eq!(found, (0, None), "{ty} with {:?}", tool.kind);
                ran += usize::from(tp.moves.len() > 10);
            }
        }
    }
    assert!(ran > 50, "{ran}");
}

/// The cells of an accelerator's map the CPU drops again: those the accelerator marked unsure,
/// and both sides of a step of more than four cells between neighbours; nothing else.
#[test]
fn accelerated_maps_recheck_marked_cells_and_cliffs() {
    let bounds = solidcraft_geom::Aabb2 { min: Vec2::new(0.0, 0.0), max: Vec2::new(0.35, 0.35) };
    let mut map = HeightMap::new(bounds, 0.1, 0.0).unwrap();
    assert_eq!((map.nx, map.ny), (5, 5));
    // A step of 0.41 (over four cells) at (1, 1), one of 0.39 at (3, 3); (4, 0) marked.
    map.z[6] = 0.41;
    map.z[18] = 0.39;
    let mut unsure = vec![false; 25];
    unsure[4] = true;
    let redo = crate::accel::recheck(&map, &unsure);
    let mut want = vec![false; 25];
    for k in [6, 1, 5, 7, 11, 4] {
        want[k] = true;
    }
    assert_eq!(redo, want);
    assert_eq!(crate::accel::recheck(&map, &[]), want.iter().enumerate().map(|(k, w)| *w && k != 4).collect::<Vec<_>>());
}

#[test]
fn a_tool_exactly_a_radius_beside_a_wall_stays_on_its_top_edge() {
    // Along a block's side, exactly a radius away, the tool rests on the top edge all the way:
    // up once onto the block and down once off it. A flat end mill touched the edge at some
    // points and missed it at others (rounding of a tangency), so its pass jumped up and down
    // the 10 mm wall 24 times.
    let mut part = box_mesh(Vec3::new(-15.0, -15.0, -3.0), Vec3::new(25.0, 25.0, 0.0));
    let block = box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 20.0, 10.0));
    let base = part.positions.len() as u32;
    part.positions.extend(block.positions);
    part.triangles.extend(block.triangles.iter().map(|t| [t[0] + base, t[1] + base, t[2] + base]));
    part.normals.clear();
    let mesh = DropMesh::new(&part);
    for tool in [ball(6.0), flat(6.0)] {
        for y in [-3.0, 23.0] {
            let zs: Vec<f64> = (0..=200).map(|k| mesh.drop_z(&tool, Vec2::new(-5.0 + k as f64 * 0.15, y), -100.0).map_or(-100.0, |c| c.z)).collect();
            let jumps = zs.windows(2).filter(|w| (w[1] - w[0]).abs() > 1.0).count();
            let on_top = zs.iter().filter(|z| **z > 1.0).count();
            assert_eq!((jumps, on_top), (2, 133), "{:?} at y {y}", tool.kind);
        }
    }
}

/// A square of half-width `h` (counter-clockwise) with its corners rounded by `radii`, in the
/// order (-,-), (+,-), (+,+), (-,+).
fn rounded_square(h: f64, radii: [f64; 4]) -> Vec<Vec2> {
    let corners = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
    let mut out = Vec::new();
    for (k, (sx, sy)) in corners.iter().enumerate() {
        let r = radii[k].clamp(0.0, h);
        let c = Vec2::new(sx * (h - r), sy * (h - r));
        let start = std::f64::consts::FRAC_PI_2 * (k as f64 + 2.0);
        let steps = if r > 0.0 { 12 } else { 0 };
        for i in 0..=steps {
            let a = start + std::f64::consts::FRAC_PI_2 * i as f64 / steps.max(1) as f64;
            out.push(c + Vec2::new(a.cos(), a.sin()) * r);
        }
    }
    out
}

/// A closed prism: the convex `section` in (x, y), from z = `z0` to `z1`.
fn prism(section: &[Vec2], z0: f64, z1: f64) -> Mesh {
    let n = section.len();
    let mut m = Mesh::default();
    for z in [z0, z1] {
        m.positions.extend(section.iter().map(|p| Vec3::new(p.x, p.y, z)));
    }
    for i in 0..n {
        let j = (i + 1) % n;
        let (a, b, c, d) = (i as u32, j as u32, (n + j) as u32, (n + i) as u32);
        m.triangles.push([a, b, c]);
        m.triangles.push([a, c, d]);
    }
    for i in 1..n.saturating_sub(1) {
        m.triangles.push([0, (i + 1) as u32, i as u32]);
        m.triangles.push([n as u32, (n + i) as u32, (n + i + 1) as u32]);
    }
    m
}

/// A surface `z = f(x, y)` over a rectangle, on a grid of `n` by `n` quads.
fn height_field(lo: Vec2, hi: Vec2, n: usize, f: impl Fn(f64, f64) -> f64) -> Mesh {
    let mut m = Mesh::default();
    for j in 0..=n {
        for i in 0..=n {
            let (x, y) = (lo.x + (hi.x - lo.x) * i as f64 / n as f64, lo.y + (hi.y - lo.y) * j as f64 / n as f64);
            m.positions.push(Vec3::new(x, y, f(x, y)));
        }
    }
    let at = |i: usize, j: usize| (j * (n + 1) + i) as u32;
    for j in 0..n {
        for i in 0..n {
            m.triangles.push([at(i, j), at(i + 1, j), at(i + 1, j + 1)]);
            m.triangles.push([at(i, j), at(i + 1, j + 1), at(i, j + 1)]);
        }
    }
    m
}

/// The triangles of all `meshes` in one.
fn merged(meshes: Vec<Mesh>) -> Mesh {
    let mut out = Mesh::default();
    for m in meshes {
        let base = out.positions.len() as u32;
        out.positions.extend(m.positions);
        out.triangles.extend(m.triangles.iter().map(|t| [t[0] + base, t[1] + base, t[2] + base]));
    }
    out
}

/// A 60 mm triangle, 4 mm wide at its foot, sloping up to its tip.
fn thin_tip() -> Mesh {
    let mut m = Mesh::default();
    let k = 120;
    for i in 0..=k {
        let x = 60.0 * i as f64 / k as f64;
        let w = 4.0 * (1.0 - x / 60.0);
        for (y, z) in [(-w * 0.5, 2.0 + x * 0.1), (w * 0.5, 2.0 + x * 0.1)] {
            m.positions.push(Vec3::new(x, y, z));
        }
    }
    for i in 0..k as u32 {
        m.triangles.push([2 * i, 2 * i + 2, 2 * i + 3]);
        m.triangles.push([2 * i, 2 * i + 3, 2 * i + 1]);
    }
    m
}

/// Parts on which a finish can leave material: (name, mesh).
fn finishing_parts() -> Vec<(&'static str, Mesh)> {
    let deg = |a: f64| a.to_radians().tan();
    let slab = || box_mesh(Vec3::new(-15.0, -15.0, -3.0), Vec3::new(15.0, 15.0, 0.0));
    let mut sphere_box = sphere_mesh(Vec3::new(10.0, 10.0, 0.0), 9.0, 80);
    sphere_box = merged(vec![sphere_box, box_mesh(Vec3::new(-8.0, -8.0, 0.0), Vec3::new(4.0, 6.0, 5.5))]);
    vec![
        ("dome", dome_on_a_slab()),
        ("terrain", terrain_mesh(40, 30.0, 3)),
        ("sphere+box", sphere_box),
        ("wall+pillar", wavy_wall_with_pillar().0),
        ("block on plate", merged(vec![slab(), box_mesh(Vec3::new(-8.0, -5.0, 0.0), Vec3::new(8.0, 5.0, 10.0))])),
        (
            "steep cone",
            merged(vec![
                slab(),
                height_field(Vec2::new(-6.0, -6.0), Vec2::new(6.0, 6.0), 96, |x, y| (12.0 - (x * x + y * y).sqrt() * deg(75.0)).max(0.0)),
            ]),
        ),
        ("saddle", height_field(Vec2::new(-15.0, -15.0), Vec2::new(15.0, 15.0), 60, |x, y| (x * x - y * y) / 40.0)),
        ("gable roof", height_field(Vec2::new(-12.0, -20.0), Vec2::new(12.0, 20.0), 48, |x, _| 10.0 - x.abs() * 0.8)),
        ("sliver", height_field(Vec2::new(0.0, 0.0), Vec2::new(60.0, 1.0), 120, |x, y| 2.0 + x * 0.1 + y)),
        ("thin tip", thin_tip()),
        ("round pocket", height_field(Vec2::new(-15.0, -15.0), Vec2::new(15.0, 15.0), 120, |x, y| if x * x + y * y < 36.0 { -8.0 } else { 0.0 })),
        ("two domes", {
            let cap = |c: Vec3| {
                let mut d = sphere_mesh(c + Vec3::new(0.0, 0.0, -6.0), 12.0, 96);
                d.triangles.retain(|t| t.iter().all(|i| d.positions[*i as usize].z >= -1e-9));
                d
            };
            merged(vec![cap(Vec3::new(-12.0, 0.0, 0.0)), cap(Vec3::new(12.0, 0.0, 0.0))])
        }),
        ("v groove", height_field(Vec2::new(-15.0, -15.0), Vec2::new(15.0, 15.0), 120, |x, _| 5.0 - (2.0 - x.abs()).max(0.0) * 2.0)),
    ]
}

/// A wavy wall rising at 45 degrees along x on a thin base, with a square pillar standing
/// square to the wall: the pillar leans back over the lower part of the wall, so the wall
/// under it cannot be seen from above. Returns the part and the pillar's triangles.
fn wavy_wall_with_pillar() -> (Mesh, Vec<[Vec3; 3]>) {
    let mut part = box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(40.0, 60.0, 1.0));
    let wall = |x: f64, y: f64| 3.0 + x + 2.0 * (y * std::f64::consts::TAU / 20.0).sin();
    let (nx, ny) = (80usize, 120usize);
    let base = part.positions.len() as u32;
    for j in 0..=ny {
        for i in 0..=nx {
            let (x, y) = (i as f64 * 0.5, j as f64 * 0.5);
            part.positions.push(Vec3::new(x, y, wall(x, y)));
        }
    }
    let at = |i: usize, j: usize| base + (j * (nx + 1) + i) as u32;
    for j in 0..ny {
        for i in 0..nx {
            part.triangles.push([at(i, j), at(i + 1, j), at(i + 1, j + 1)]);
            part.triangles.push([at(i, j), at(i + 1, j + 1), at(i, j + 1)]);
        }
    }
    // The pillar: 6 mm square, from 2 mm inside the wall to 16 mm out along the wall's normal.
    // Two of its long edges are rounded (radius 2.5): the upper one on the +y side, which a
    // tool from above can reach, and the lower one on that side, under the overhang.
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let (foot, n, u, v) = (Vec3::new(22.0, 30.0, 25.0), Vec3::new(-s, 0.0, s), Vec3::new(0.0, 1.0, 0.0), Vec3::new(s, 0.0, s));
    let section = rounded_square(3.0, [0.0, 2.5, 2.5, 0.0]);
    let placed = prism(&section, -2.0, 16.0);
    let placed = Mesh { positions: placed.positions.iter().map(|p| foot + u * p.x + v * p.y + n * p.z).collect(), ..placed };
    let base = part.positions.len() as u32;
    let pillar = placed
        .triangles
        .iter()
        .map(|t| [placed.positions[t[0] as usize], placed.positions[t[1] as usize], placed.positions[t[2] as usize]])
        .collect();
    part.positions.extend(placed.positions);
    part.triangles.extend(placed.triangles.iter().map(|t| [t[0] + base, t[1] + base, t[2] + base]));
    part.normals.clear();
    (part, pillar)
}

/// How deep the tool goes into the part anywhere along a toolpath, rapids and links included:
/// the tool's own drop height at each point less the height it is at. With `solid`, also how
/// deep a ball of the tool's radius goes into those triangles, measured straight from them.
fn deepest_cut_into(tp: &Toolpath, tool: &Tool, mesh: &DropMesh, solid: &[[Vec3; 3]], slack: f64) -> (f64, f64, Option<Vec3>) {
    let (mut by_drop, mut by_distance, mut at) = (0.0_f64, 0.0_f64, None);
    let mut from: Option<Vec3> = None;
    for m in &tp.moves {
        if let Some(a) = from {
            let steps = ((m.to - a).len() / 0.2).ceil().max(1.0) as usize;
            for k in 0..=steps {
                let p = a.lerp(m.to, k as f64 / steps as f64);
                // A tool that slides along a vertical face touches it at its full radius, where the
                // drop height jumps by the height of the face: the least over a neighbourhood of
                // `slack` is what counts, so going sideways into a wall by less than that passes.
                let rest = [(0.0, 0.0), (1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0), (0.7, 0.7), (-0.7, 0.7), (0.7, -0.7), (-0.7, -0.7)]
                    .iter()
                    .map(|(dx, dy)| mesh.drop_z(tool, Vec2::new(p.x + dx * slack, p.y + dy * slack), -1e6).map_or(0.0, |c| c.z - p.z))
                    .fold(f64::INFINITY, f64::min);
                if rest > by_drop {
                    (by_drop, at) = (rest, Some(p));
                }
                let centre = Vec3::new(p.x, p.y, p.z + tool.radius());
                for t in solid {
                    by_distance = by_distance.max(tool.radius() - crate::dropcutter::point_triangle_distance(centre, t, None));
                }
            }
        }
        from = Some(m.to);
    }
    (by_drop, by_distance, at)
}

#[test]
fn three_axis_operations_pass_over_and_beside_an_overhanging_pillar_never_into_it() {
    // The wall under the pillar is hidden from above. Every operation must treat the pillar
    // and what lies under it as solid: over its top, down past its tip, along its sides.
    use crate::ops::Direction as D;
    let (part, pillar) = wavy_wall_with_pillar();
    let mesh = DropMesh::new(&part);
    let (b, f) = (ball(6.0), flat(6.0));
    let all = (0.0, 90.0);
    let kinds: Vec<(&str, &Tool, OpKind)> = vec![
        ("pocket3d", &f, OpKind::Pocket3d { stepover: 3.0, stepdown: 6.0, direction: D::Climb, flat_area_detection: false, order_by_depth: false }),
        ("parallel across", &b, OpKind::Parallel { stepover: 2.0, angle_deg: 0.0, direction: D::Both, slope_min_deg: all.0, slope_max_deg: all.1 }),
        ("parallel along", &b, OpKind::Parallel { stepover: 2.0, angle_deg: 90.0, direction: D::Both, slope_min_deg: all.0, slope_max_deg: all.1 }),
        (
            "contour3d",
            &b,
            OpKind::Contour3d { stepdown: 2.0, direction: D::Both, slope_min_deg: all.0, slope_max_deg: all.1, flat_area_detection: false },
        ),
        ("scallop", &b, OpKind::Scallop { stepover: 2.0, direction: D::Both }),
        ("spiral", &b, OpKind::Spiral { stepover: 2.0, center: None, max_radius: 0.0 }),
        ("radial", &b, OpKind::Radial { angle_step_deg: 6.0, center: None, inner_radius: 0.0 }),
        ("morphed spiral", &b, OpKind::MorphedSpiral { stepover: 2.0 }),
        (
            "steep and shallow",
            &b,
            OpKind::SteepShallow {
                threshold_deg: 40.0,
                steep_stepdown: 2.0,
                shallow_stepover: 2.0,
                angle_deg: 0.0,
                steep_first: true,
                steep_direction: D::Both,
            },
        ),
        ("project", &b, OpKind::Project {}),
    ];
    let run = |(name, tool, kind): &(&str, &Tool, OpKind)| {
        let mut ctx = ctx_3d(tool, &mesh, heights(45.0, 1.0));
        // For Project: a circle that crosses the pillar's tip and the wall hidden under it.
        ctx.geometry.loops = vec![polyline::circle(Vec2::new(12.0, 30.0), 8.0, 0.01)];
        let (tp, _) = generate(&op(kind.clone()), &ctx).unwrap_or_else(|e| panic!("{name}: {e:?}"));
        assert!(tp.moves.iter().filter(|m| m.kind == MoveKind::Cut).count() > 20, "{name} cuts nothing");
        let ball_only: &[[Vec3; 3]] = if tool.kind == ToolKind::BallEnd { &pillar } else { &[] };
        // Sideways into a vertical face: within the tolerance (0.05), the waterlines too (each
        // point is checked with an exact drop and moved off the wall). Pocket3d's levels are
        // regions from a grid of tool positions (0.2 mm here) and reach up to 0.11 mm into the
        // side of the pillar's rounded upper edge, at z 28.5; that is roughing, with stock left.
        let waterlines = matches!(kind, OpKind::Pocket3d { .. });
        let slack = if waterlines { 0.2 } else { 0.06 };
        let (into_part, into_pillar, at) = deepest_cut_into(&tp, tool, &mesh, ball_only, slack);
        assert!(into_part <= 0.1, "{name}: the tool goes {into_part} mm into the part at {at:?}");
        // Between two dropped points the ball cuts a little across the pillar's edges.
        assert!(into_pillar <= slack.max(0.1), "{name}: the ball goes {into_pillar} mm into the pillar");
        // The hidden wall stays uncut: under the middle of the pillar's overhang the tool is
        // never lower than the pillar, though the wall there is 20 mm further down.
        for m in tp.moves.iter().filter(|m| (m.to.x - 14.0).abs() < 1.0 && (m.to.y - 30.0).abs() < 1.0) {
            assert!(m.to.z > 30.0, "{name}: the tool is under the overhang at {:?}", m.to);
        }
        let cell = crate::simulate::stock_cell(&ctx.stock, 0.2).unwrap();
        let mut stock = StockMap::new(&ctx.stock, cell).unwrap();
        let model = model_map(&mesh, &stock.map, -1.0);
        let rep = simulate(&mut stock, tool, &tp, None, Some(&model), Some(&mesh), None, 0.2).unwrap();
        assert_eq!((rep.gouge_cells, rep.rapid_collisions), (0, 0), "{name}: {rep:?}");
    };
    std::thread::scope(|s| {
        let handles: Vec<_> = kinds.iter().map(|k| s.spawn(move || run(k))).collect();
        for h in handles {
            if let Err(e) = h.join() {
                std::panic::resume_unwind(e);
            }
        }
    });
}

#[test]
fn horizontal_finds_the_flats_not_the_strips_where_a_level_crosses_a_slope() {
    // The wavy wall has no flat face. The cells of tool positions within the tolerance of a
    // height are still many where the level crosses the slopes and the wavy top edge: thin
    // strips, which were counted as hundreds of flat areas.
    let tool = ball(6.0);
    let run = |m: &Mesh| {
        let mesh = DropMesh::new(m);
        let ctx = ctx_3d(&tool, &mesh, heights(45.0, 0.0));
        generate(&op(OpKind::Horizontal { stepover: 2.0, direction: Default::default() }), &ctx).unwrap()
    };
    let (_, notice) = run(&wavy_wall_with_pillar().0);
    assert_eq!(notice.values.get("areas"), Some(&serde_json::json!(0)), "{:?}", notice.values);
    assert!(notice.issues.iter().any(|i| i.code == "no_flat_areas"));
    // A block on a plate: the plate round the block and the block's top, each at its height,
    // never lower: the levels of the band where the ball rolls over the block's edge took
    // the top along, and cut it 0.05 mm under its face.
    let part = merged(vec![
        box_mesh(Vec3::new(-15.0, -15.0, -3.0), Vec3::new(15.0, 15.0, 0.0)),
        box_mesh(Vec3::new(-8.0, -5.0, 0.0), Vec3::new(8.0, 5.0, 10.0)),
    ]);
    let (tp, notice) = run(&part);
    assert_eq!(notice.values.get("areas"), Some(&serde_json::json!(2)), "{:?}", notice.values);
    for m in tp.moves.iter().filter(|m| m.kind == MoveKind::Cut) {
        let face = if m.to.x.abs() < 8.0 && m.to.y.abs() < 5.0 { 10.0 } else { 0.0 };
        assert!(m.to.z >= face - 0.01, "a cut at {:?}", m.to);
    }
}

#[test]
fn the_simulation_reports_the_part_under_its_own_overhang() {
    // The wall under the tilted pillar faces up, but the pillar stands over it: no tool along
    // z reaches it, and the top view the uncut check reads shows only the pillar.
    // The test part is laid over its base plate, not joined to it, so the plate's top counts as
    // hidden too: what the pillar adds is the difference (its triangles come last).
    let (part, pillar) = wavy_wall_with_pillar();
    let mut wall = part.clone();
    wall.triangles.truncate(part.triangles.len() - pillar.len());
    let mesh = DropMesh::new(&part);
    let (area, at) = crate::simulate::hidden(&mesh, None, 0.2, 0.05);
    let (plate, _) = crate::simulate::hidden(&DropMesh::new(&wall), None, 0.2, 0.05);
    // The pillar reaches 11.3 mm out over the wall and is 6 mm wide; the wall under it slopes
    // at 45 degrees, and the pillar's own sides are under its upper half.
    let under = area - plate;
    assert!(under > 60.0 && under < 400.0, "{under} mm² hidden by the pillar");
    let rep = crate::simulate::SimulationReport { hidden_area_mm2: area, hidden_at: at, ..Default::default() };
    assert!(rep.notice().issues.iter().any(|i| i.code == "undercut"));
    // Within a footprint that leaves the pillar out, and on parts with no overhang: nothing.
    // (Only the parts of one surface: the others are meshes laid over each other, not joined,
    // so a face of one under another counts.)
    let aside = solidcraft_geom::Aabb2 { min: Vec2::new(30.0, 0.0), max: Vec2::new(40.0, 60.0) };
    let wall_only = crate::simulate::hidden(&DropMesh::new(&wall), Some(&aside), 0.2, 0.05).0;
    assert!((crate::simulate::hidden(&mesh, Some(&aside), 0.2, 0.05).0 - wall_only).abs() < 0.5);
    let one_surface = ["terrain", "saddle", "gable roof", "sliver", "thin tip", "round pocket", "two domes", "v groove"];
    for (name, part) in finishing_parts().into_iter().filter(|(n, _)| one_surface.contains(n)) {
        let (area, at) = crate::simulate::hidden(&DropMesh::new(&part), None, 0.2, 0.05);
        assert!(area < 0.5, "{name}: {area} mm² hidden, as at {at:?}");
    }
}

/// Every 3D kind with all its numbers set to `v`.
fn three_d_kinds(v: f64) -> Vec<(&'static str, OpKind)> {
    use crate::ops::Direction as D;
    vec![
        ("pocket3d", OpKind::Pocket3d { stepover: v, stepdown: v, direction: D::Climb, flat_area_detection: true, order_by_depth: false }),
        ("adaptive3d", OpKind::Adaptive3d { optimal_load: v, stepdown: v, minimum_radius: v, direction: D::Climb, flat_area_detection: true }),
        ("parallel", OpKind::Parallel { stepover: v, angle_deg: v, direction: D::Both, slope_min_deg: v, slope_max_deg: v }),
        ("contour3d", OpKind::Contour3d { stepdown: v, direction: D::Both, slope_min_deg: v, slope_max_deg: v, flat_area_detection: true }),
        ("scallop", OpKind::Scallop { stepover: v, direction: D::Both }),
        ("pencil", OpKind::Pencil { min_angle_deg: v, passes: 3, stepover: v }),
        ("spiral", OpKind::Spiral { stepover: v, center: Some(Vec2::new(v, v)), max_radius: v }),
        ("radial", OpKind::Radial { angle_step_deg: v, center: Some(Vec2::new(v, v)), inner_radius: v }),
        ("morphed_spiral", OpKind::MorphedSpiral { stepover: v }),
        ("morph", OpKind::Morph { stepover: v, direction: D::Both }),
        ("horizontal", OpKind::Horizontal { stepover: v, direction: D::Climb }),
        (
            "steep_shallow",
            OpKind::SteepShallow {
                threshold_deg: v,
                steep_stepdown: v,
                shallow_stepover: v,
                angle_deg: v,
                steep_first: true,
                steep_direction: D::Both,
            },
        ),
        ("project", OpKind::Project {}),
    ]
}

/// A box with one corner at NaN and infinity, a mesh of zero-area triangles, no mesh at all,
/// and a box a million kilometres from the origin.
fn hostile_meshes() -> Vec<(&'static str, Mesh)> {
    let good = box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 20.0, 10.0));
    let mut nan = good.clone();
    nan.positions[6] = Vec3::new(f64::NAN, 5.0, f64::INFINITY);
    let flat_tri = Mesh {
        positions: vec![Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 0.0), Vec3::new(5.0, 0.0, 0.0)],
        triangles: vec![[0, 1, 2], [0, 0, 0]],
        ..Default::default()
    };
    let mut far = good.clone();
    for p in &mut far.positions {
        *p += Vec3::new(1e9, -1e9, 1e7);
    }
    vec![("box", good), ("nan vertex", nan), ("degenerate", flat_tri), ("empty", Mesh::default()), ("far away", far)]
}

/// Runs one 3D kind on a mesh: no panic, and whatever toolpath comes out has finite moves.
fn generate_3d_checked(tag: &str, m: &Mesh, kind: OpKind) {
    let mesh = DropMesh::new(m);
    let tool = ball(6.0);
    let mut ctx = ctx_3d(&tool, &mesh, heights(12.0, 0.0));
    ctx.geometry.loops = vec![polyline::circle(Vec2::new(10.0, 10.0), 6.0, 0.01)];
    if let Ok((tp, _)) = generate(&op(kind), &ctx) {
        for mv in &tp.moves {
            assert!(mv.to.x.is_finite() && mv.to.y.is_finite() && mv.to.z.is_finite(), "{tag}: a move to {:?}", mv.to);
        }
    }
}

#[test]
fn hostile_numbers_and_meshes_never_panic_in_3d_operations() {
    let meshes = hostile_meshes();
    let mut cases: Vec<(String, &Mesh, OpKind)> = Vec::new();
    for (mname, m) in &meshes {
        let values: &[f64] = if *mname == "box" { &[f64::NAN, 0.0, -1.0, f64::INFINITY, f64::NEG_INFINITY, 1e12] } else { &[1.0] };
        for v in values {
            for (name, kind) in three_d_kinds(*v) {
                cases.push((format!("{mname}/{name}/{v}"), m, kind));
            }
        }
    }
    std::thread::scope(|s| {
        let handles: Vec<_> = cases.into_iter().map(|(tag, m, kind)| s.spawn(move || generate_3d_checked(&tag, m, kind))).collect();
        for h in handles {
            if let Err(e) = h.join() {
                std::panic::resume_unwind(e);
            }
        }
    });
}

#[test]
fn hostile_3d_cases_that_used_to_take_minutes_are_refused_or_done_in_seconds() {
    // They ran for 500 s, 440 s and 130 s: each now sees what it would take before taking it.
    let meshes = hostile_meshes();
    let t0 = std::time::Instant::now();
    let run = |m: &Mesh, kind: OpKind| {
        let mesh = DropMesh::new(m);
        let tool = ball(6.0);
        let mut ctx = ctx_3d(&tool, &mesh, heights(12.0, 0.0));
        ctx.geometry.loops = vec![polyline::circle(Vec2::new(10.0, 10.0), 6.0, 0.01)];
        generate(&op(kind), &ctx)
    };
    // A stepover of a micron, finer than the tolerance: 6000 rings, refused. So is Scallop's,
    // which stopped at its ring cap and said nothing.
    for kind in [OpKind::MorphedSpiral { stepover: 0.001 }, OpKind::Scallop { stepover: 0.001, direction: Default::default() }] {
        let r = run(&meshes[0].1, kind);
        assert!(matches!(r, Err(crate::CamError::Param(_))), "{:?}", r.map(|(tp, _)| tp.moves.len()));
    }
    // Rays from a centre far from the part: only the piece over the boundary is sampled.
    let r = run(&meshes[4].1, OpKind::Radial { angle_step_deg: 1.0, center: Some(Vec2::new(1.0, 1.0)), inner_radius: 1.0 });
    assert!(r.is_ok() || matches!(r, Err(crate::CamError::Geometry(_))), "{:?}", r.err());
    // A stepdown of a micron: 12000 levels, finer than the tolerance, refused.
    let kind =
        OpKind::Adaptive3d { optimal_load: 0.001, stepdown: 0.001, minimum_radius: 0.001, direction: Default::default(), flat_area_detection: true };
    assert!(matches!(run(&meshes[0].1, kind), Err(crate::CamError::Param(_))));
    assert!(t0.elapsed().as_secs() < 30, "took {:?}", t0.elapsed());
}

#[test]
fn scallop_with_a_ball_leaves_only_the_ridge_its_stepover_promises_on_smooth_parts() {
    use crate::boundary::{Containment, Plan, Source};
    // Read from exact drops: the passes leave no ridge over 0.1 mm (the 6 mm ball's ridge for a
    // 0.8 mm stepover is 0.027 mm) where the ball can reach, inside the part's edge or out to the
    // outline grown by the radius, on curved, saddle-shaped, steep and overhung parts.
    let parts: Vec<(&str, Mesh)> =
        finishing_parts().into_iter().filter(|(n, _)| ["dome", "saddle", "steep cone", "two domes", "wall+pillar"].contains(n)).collect();
    let tool = ball(6.0);
    std::thread::scope(|sc| {
        let mut runs = Vec::new();
        for (name, m) in &parts {
            for plan in [Plan::fixed(Source::Part, Containment::Center), Plan::fixed(Source::Part, Containment::Outside)] {
                let tool = &tool;
                runs.push(sc.spawn(move || {
                    let mesh = DropMesh::new(m);
                    let mut ctx = ctx_3d(tool, &mesh, heights(mesh.bounds.max.z, mesh.bounds.min.z));
                    ctx.tolerance = 0.01;
                    ctx.boundary = plan.clone();
                    let (_, notice) = generate(&op(OpKind::Scallop { stepover: 0.8, direction: crate::ops::Direction::Both }), &ctx).unwrap();
                    let ridge = notice.values["ridge_max"].as_f64().unwrap_or(f64::NAN);
                    assert!(ridge <= 0.15, "{name} {:?}: ridges up to {ridge} mm", plan.containment);
                    assert!(
                        notice.issues.iter().all(|i| i.code != "scallop_uncut" && i.code != "scallop_ridges"),
                        "{name} {:?}: {:?}",
                        plan.containment,
                        notice.issues
                    );
                }));
            }
        }
        for r in runs {
            if let Err(e) = r.join() {
                std::panic::resume_unwind(e);
            }
        }
    });
}

/// A 10 mm flat end mill over the whole top of a 40 x 30 block, its tip at `z`.
fn face_at(z: f64) -> Toolpath {
    let mut tp = Toolpath::new();
    tp.rapid(Vec3::new(-10.0, 0.0, 20.0)).unwrap();
    for k in 0..=6 {
        let y = k as f64 * 5.0;
        let (a, b) = if k % 2 == 0 { (-10.0, 50.0) } else { (50.0, -10.0) };
        tp.cut(Vec3::new(a, y, z), 500.0).unwrap();
        tp.cut(Vec3::new(b, y, z), 500.0).unwrap();
    }
    tp
}

fn verify_op<'a>(tool: &'a Tool, toolpath: &'a Toolpath) -> VerifyOp<'a> {
    VerifyOp { id: 7, name: "Face", tool, toolpath, wcs: Frame::IDENTITY, leave: 0.0, tab_height: None, into_model: false, turns: false }
}

/// Stock 40 x 30 x 10, the body 8 high in it.
fn verify_block(ops: &[VerifyOp], body: Vec3) -> VerifyReport {
    let stock = StockShape::Box { min: Vec3::ZERO, max: Vec3::new(40.0, 30.0, 10.0) };
    let mesh = std::sync::Arc::new(box_mesh(Vec3::ZERO, body));
    verify(ops, &stock, &Frame::IDENTITY, &[("Block".to_string(), mesh)], 0.1, None, 1.0).unwrap()
}

#[test]
fn the_finished_part_is_checked_against_the_body() {
    let tool = flat(10.0);
    let body = Vec3::new(40.0, 30.0, 8.0);
    // Faced to the body's height: right all over (the surface is 2 (40·30 + 40·8 + 30·8)).
    let right = face_at(8.0);
    let r = verify_block(&[verify_op(&tool, &right)], body);
    assert!(!r.is_wrong() && r.regions.is_empty(), "{:?}", r.regions);
    assert!(close(r.area_mm2, 3520.0, 1e-6) && close(r.good_area_mm2, 3520.0, 1e-6), "{r:?}");
    // 0.3 mm high: material left over the whole top, where a tool has been.
    let high = face_at(8.3);
    let r = verify_block(&[verify_op(&tool, &high)], body);
    assert!(r.is_wrong() && r.regions.len() == 1, "{:?}", r.regions);
    let g = &r.regions[0];
    assert_eq!((g.finding, g.operation), (Finding::CutShort, Some(7)));
    assert!(close(g.deviation_mm, 0.3, 1e-9) && close(g.area_mm2, 1200.0, 1.0), "{g:?}");
    // The same on purpose.
    let r = verify_block(&[VerifyOp { leave: 0.3, ..verify_op(&tool, &high) }], body);
    assert!(!r.is_wrong() && r.regions[0].finding == Finding::StockToLeave, "{:?}", r.regions);
    // 0.3 mm low: cut into the body, by the surface and by the moves.
    let low = face_at(7.7);
    let r = verify_block(&[verify_op(&tool, &low)], body);
    assert!(r.regions.iter().any(|g| g.finding == Finding::Overcut && close(g.deviation_mm, -0.3, 1e-9)), "{:?}", r.regions);
    assert!(r.gouge_moves > 0 && r.is_wrong());
    // Never machined at all: 2 mm left on the whole top.
    let r = verify_block(&[], body);
    assert_eq!((r.regions.len(), r.regions[0].finding), (1, Finding::Untouched), "{:?}", r.regions);
    assert!(close(r.regions[0].deviation_mm, 2.0, 1e-9), "{:?}", r.regions);
    // The body stands 1 mm out of the stock.
    let r = verify_block(&[], Vec3::new(40.0, 30.0, 11.0));
    assert!(r.is_wrong() && r.regions.iter().any(|g| g.finding == Finding::OutsideStock && close(g.deviation_mm, -1.0, 1e-9)), "{:?}", r.regions);
}

#[test]
fn a_check_sees_a_side_left_standing_and_does_not_pass_what_it_cannot_follow() {
    let tool = flat(10.0);
    // The body stops 3 mm short of the stock's side at x 40; its other faces are the stock's.
    let body = Vec3::new(37.0, 30.0, 8.0);
    let top = face_at(8.0);
    let r = verify_block(&[verify_op(&tool, &top)], body);
    let g = r.regions.iter().find(|g| g.finding.is_wrong()).unwrap();
    assert!(close(g.deviation_mm, 3.0, 0.05) && close(g.area_mm2, 240.0, 8.0), "{g:?}");
    // Cut along the side: a cutter's radius out from it, right; 0.6 mm further out, material left.
    let side = |x: f64| {
        let mut tp = Toolpath::new();
        tp.rapid(Vec3::new(x, -10.0, 20.0)).unwrap();
        tp.cut(Vec3::new(x, -10.0, 0.0), 300.0).unwrap();
        tp.cut(Vec3::new(x, 40.0, 0.0), 500.0).unwrap();
        tp
    };
    let (good, far) = (side(42.0), side(42.6));
    let r = verify_block(&[verify_op(&tool, &top), verify_op(&tool, &good)], body);
    assert!(!r.is_wrong(), "{:?}", r.regions);
    let r = verify_block(&[verify_op(&tool, &top), verify_op(&tool, &far)], body);
    let g = r.regions.iter().find(|g| g.finding.is_wrong()).unwrap();
    assert!(close(g.deviation_mm, 0.6, 0.26), "to within a column: {g:?}");
    // The same finish by a tool that turns as it cuts: not followed, so never right and never
    // wrong either.
    let mut turning = good.clone();
    let tilt = Vec3::new(0.1, 0.0, 1.0).normalized().unwrap();
    turning.push(Move::new(MoveKind::Cut, Vec3::new(42.0, 41.0, 0.0), 500.0).with_axis(tilt)).unwrap();
    let r = verify_block(&[verify_op(&tool, &top), verify_op(&tool, &turning)], body);
    assert_eq!(r.not_followed, vec![7]);
    assert!(!r.is_wrong() && r.regions.iter().any(|g| g.finding == Finding::NotChecked), "{:?}", r.regions);
}

#[test]
fn a_part_turned_over_is_checked_from_both_sides() {
    // A 6 high body in the middle of the 10 high stock: 2 mm off each side.
    let tool = flat(10.0);
    let stock = StockShape::Box { min: Vec3::ZERO, max: Vec3::new(40.0, 30.0, 10.0) };
    let mesh = std::sync::Arc::new(box_mesh(Vec3::new(0.0, 0.0, 2.0), Vec3::new(40.0, 30.0, 8.0)));
    let bodies = [("Block".to_string(), mesh)];
    let tp = face_at(8.0);
    // Turned over about x: the setup's origin at the stock's far bottom corner.
    let over = Frame::new(Vec3::new(0.0, 30.0, 10.0), Vec3::new(0.0, 0.0, -1.0), Vec3::new(1.0, 0.0, 0.0)).unwrap();
    let ops = [verify_op(&tool, &tp), VerifyOp { id: 8, wcs: over, ..verify_op(&tool, &tp) }];
    let r = verify(&ops, &stock, &Frame::IDENTITY, &bodies, 0.1, None, 1.0).unwrap();
    assert!(!r.is_wrong() && r.directions == 2, "{:?}", r.regions);
    let r = verify(&ops[..1], &stock, &Frame::IDENTITY, &bodies, 0.1, None, 1.0).unwrap();
    assert_eq!((r.regions.len(), r.regions[0].finding), (1, Finding::Untouched), "{:?}", r.regions);
    assert!(close(r.regions[0].max.z, 2.0, 1e-9) && close(r.regions[0].area_mm2, 1200.0, 1.0), "the underside: {:?}", r.regions);
}

#[test]
fn horizontal_cuts_narrow_ledges_and_the_whole_of_a_nearly_flat_floor() {
    let tool = flat(6.0);
    let run = |m: &Mesh, top: f64| {
        let mesh = DropMesh::new(m);
        let ctx = ctx_3d(&tool, &mesh, heights(top, 0.0));
        let (tp, notice) = generate(&op(OpKind::Horizontal { stepover: 2.0, direction: Default::default() }), &ctx).unwrap();
        let cuts: Vec<Vec3> = tp.moves.iter().filter(|m| m.kind == MoveKind::Cut).map(|m| m.to).collect();
        (cuts, notice)
    };
    // A ledge beside a wall, two to six cells of the map wide (0.2 mm here): a level that only
    // crosses a slope makes a strip as narrow, but the ledge is level.
    for width in [0.4, 0.8, 1.2] {
        let part = merged(vec![
            box_mesh(Vec3::new(-20.0, 0.0, -3.0), Vec3::new(20.0, 30.0, 0.0)),
            box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 30.0, 5.0)),
            box_mesh(Vec3::new(width, 0.0, 5.0), Vec3::new(20.0, 30.0, 15.0)),
        ]);
        let (cuts, notice) = run(&part, 15.0);
        let on: Vec<&Vec3> = cuts.iter().filter(|p| (p.z - 5.0).abs() < 0.05).collect();
        let (lo, hi) = on.iter().fold((f64::MAX, f64::MIN), |(a, b), p| (a.min(p.y), b.max(p.y)));
        assert!(lo < 1.0 && hi > 29.0, "the {width} mm ledge is cut from y {lo} to {hi}: {:?}", notice.values);
        // (Past the wall's ends the round tool may turn about its corners.)
        let beside = on.iter().filter(|p| (0.0..=30.0).contains(&p.y)).map(|p| p.x).fold(f64::MIN, f64::max);
        assert!(beside <= width - 3.0 + 0.11, "into the wall over the {width} mm ledge: x {beside}");
    }
    // A 40 mm floor that rises 0.05 mm, the tolerance: cut from end to end, and not into it.
    let mut floor = box_mesh(Vec3::new(0.0, 0.0, -5.0), Vec3::new(40.0, 20.0, 1.0));
    for p in floor.positions.iter_mut().filter(|p| p.z > 0.0) {
        p.z += 0.05 * p.x / 40.0;
    }
    let (cuts, notice) = run(&floor, 1.05);
    let (lo, hi) = cuts.iter().fold((f64::MAX, f64::MIN), |(a, b), p| (a.min(p.x), b.max(p.x)));
    assert!(lo < 4.0 && hi > 36.0, "cut from x {lo} to {hi}: {:?}", notice.values);
    for p in &cuts {
        let under = 1.0 + 0.05 * (p.x + 3.0).clamp(0.0, 40.0) / 40.0;
        assert!(p.z >= under - 0.002, "{:.3} mm into the floor at {p:?}", under - p.z);
    }
}

#[test]
fn a_morphed_spiral_over_many_small_areas_is_counted_area_by_area() {
    // 36 pads, 20 x 20 mm and 40 mm apart. The estimate took the turns over all of them
    // together (their common bounds) times the edge of all of them, and refused the job.
    let pads: Vec<Mesh> = (0..36)
        .map(|k| {
            let (x, y) = ((k % 6) as f64 * 60.0, (k / 6) as f64 * 60.0);
            box_mesh(Vec3::new(x, y, 0.0), Vec3::new(x + 20.0, y + 20.0, 5.0))
        })
        .collect();
    let mesh = DropMesh::new(&merged(pads));
    let tool = ball(6.0);
    let mut ctx = ctx_3d(&tool, &mesh, heights(5.0, 0.0));
    ctx.tolerance = 0.01;
    ctx.boundary = crate::boundary::Plan::fixed(crate::boundary::Source::Part, crate::boundary::Containment::Center);
    let (tp, notice) = generate(&op(OpKind::MorphedSpiral { stepover: 0.1 }), &ctx).unwrap();
    assert_eq!(notice.values.get("areas"), Some(&serde_json::json!(36)));
    assert!(tp.moves.len() > 5000, "{} moves", tp.moves.len());
    // One area too fine is still refused before its rings are made.
    let plate = DropMesh::new(&box_mesh(Vec3::ZERO, Vec3::new(1500.0, 1500.0, 5.0)));
    let mut ctx = ctx_3d(&tool, &plate, heights(5.0, 0.0));
    ctx.tolerance = 0.01;
    let r = generate(&op(OpKind::MorphedSpiral { stepover: 0.05 }), &ctx);
    assert!(matches!(r, Err(crate::CamError::TooLarge(_))), "{:?}", r.map(|(tp, _)| tp.moves.len()));
}

#[test]
fn faces_that_touch_another_body_are_not_hidden_under_an_overhang() {
    let hidden = |m: &Mesh| crate::simulate::hidden(&DropMesh::new(m), None, 0.2, 0.05).0;
    let low = box_mesh(Vec3::ZERO, Vec3::new(30.0, 30.0, 10.0));
    // Resting on it, let into it, and the same size as it (every wall flush).
    for (name, upper) in [
        ("resting", box_mesh(Vec3::new(5.0, 5.0, 10.0), Vec3::new(25.0, 25.0, 20.0))),
        ("let in", box_mesh(Vec3::new(5.0, 5.0, 7.0), Vec3::new(25.0, 25.0, 20.0))),
        ("flush", box_mesh(Vec3::new(0.0, 0.0, 10.0), Vec3::new(30.0, 30.0, 20.0))),
    ] {
        let area = hidden(&merged(vec![low.clone(), upper]));
        assert!(area < 0.5, "{name}: {area} mm² hidden");
    }
    // A millimetre of air between them: the face is hidden.
    let area = hidden(&merged(vec![low, box_mesh(Vec3::new(5.0, 5.0, 11.0), Vec3::new(25.0, 25.0, 20.0))]));
    assert!((area - 400.0).abs() < 15.0, "{area} mm² hidden");
}

/// The 60 mm wedge of [`thin_tip`] as a grid of `cell` mm sees it: the steps along its edges.
fn grid_wedge(cell: f64) -> Vec<Vec<Vec2>> {
    let bounds = solidcraft_geom::Aabb2 { min: Vec2::new(-1.0, -3.0), max: Vec2::new(61.0, 3.0) };
    let mut map = HeightMap::new(bounds, cell, 0.0).unwrap();
    for j in 0..map.ny {
        for i in 0..map.nx {
            let p = map.point(i, j);
            if p.x >= 0.0 && p.y.abs() <= 2.0 * (1.0 - p.x / 60.0) {
                map.z[j * map.nx + i] = 1.0;
            }
        }
    }
    map.contours(0.5)
}

#[test]
fn a_default_step_is_never_refused_for_a_coarse_tolerance() {
    // Left at 0, a finishing step is a tenth of the tool: 0.1 mm for a 1 mm ball, finer than a
    // tolerance of 0.15 mm. That was refused as a step the user never typed.
    let mesh = DropMesh::new(&box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(8.0, 8.0, 2.0)));
    let tool = ball(1.0);
    let run = |v: serde_json::Value| {
        let mut ctx = ctx_3d(&tool, &mesh, heights(3.0, 0.0));
        ctx.tolerance = 0.15;
        generate(&op(serde_json::from_value(v).unwrap()), &ctx)
    };
    for ty in ["contour3d", "scallop", "morphed_spiral", "steep_shallow", "pocket3d", "adaptive3d"] {
        let (tp, _) = run(serde_json::json!({ "type": ty })).unwrap_or_else(|e| panic!("{ty}: {e}"));
        assert!(tp.moves.iter().any(|m| m.is_cutting()), "{ty}: nothing is cut");
    }
    // A step that was typed and is finer than the tolerance still is.
    for (ty, step) in [
        ("contour3d", "stepdown"),
        ("scallop", "stepover"),
        ("morphed_spiral", "stepover"),
        ("steep_shallow", "steep_stepdown"),
        ("pocket3d", "stepdown"),
    ] {
        let e = run(serde_json::json!({ "type": ty, step: 0.1 })).map(|_| ()).unwrap_err();
        assert!(e.to_string().contains("finer than the tolerance"), "{ty}: {e}");
    }
}

#[test]
fn an_undercut_beside_tilted_moves_is_not_said_to_stay_uncut() {
    // The check knows only what a tool along z reaches: with tilted moves in the setup it cannot
    // say that the surface stays uncut.
    let report = |checked_moves| crate::simulate::SimulationReport {
        hidden_area_mm2: 50.0,
        hidden_at: Some(Vec3::new(1.0, 2.0, 3.0)),
        checked_moves,
        ..Default::default()
    };
    for (tilted, severity) in [(0, crate::notice::Severity::Warning), (7, crate::notice::Severity::Info)] {
        let n = report(tilted).notice();
        let i = n.issues.iter().find(|i| i.code == "undercut").unwrap();
        assert_eq!(i.severity, severity, "{tilted} tilted moves: {}", i.message);
        assert_eq!(i.message.contains("leaves it uncut"), tilted == 0, "{}", i.message);
    }
}

#[test]
fn the_pass_round_a_tip_survives_a_narrow_channel() {
    // Roughing round a part clears a channel little wider than the tool on its outer side: the
    // tool's centre has 2.9 mm there, less than twice the 1.5 mm the pass keeps off the part.
    let part = tooth(14.0, 60.0);
    let wall = crate::offset::offset_set(std::slice::from_ref(&part), 4.0, 0.01).unwrap();
    let mut set = crate::offset::offset_set(&wall, 2.9, 0.01).unwrap();
    set.extend(wall.iter().map(|p| p.iter().rev().copied().collect::<Vec<_>>()));
    let region = polyline::normalize_set(&set);
    let ring = region.iter().find(|p| polyline::signed_area(p) < 0.0).unwrap();
    let back: Vec<Vec2> = ring.iter().rev().copied().collect();
    let on = crate::tips::GentleTips { enabled: true, feed: 300.0, ..Default::default() };
    let plan = crate::tips::plan(std::slice::from_ref(&part), &back, 4.0, &on, &crate::tips::Rule::new(&on, 8.0, None), 0.02, Some(&region))
        .unwrap()
        .unwrap();
    assert_eq!(plan.tips.len(), 1);
    let round = crate::ops::tip_passes::round_for_test(&region, ring, &plan.tips[0]).unwrap();
    // It keeps 1.5 mm off the wall ring, and reaches back beside both sides of the tip.
    let grid = polyline::SegmentGrid::new(std::slice::from_ref(ring));
    assert!(round.iter().all(|p| (grid.distance(*p) - 1.5).abs() < 0.1), "{round:?}");
    let long: f64 = round.windows(2).map(|w| w[0].dist(w[1])).sum();
    let sides: f64 = [&plan.tips[0].right, &plan.tips[0].left].iter().map(|s| s.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>()).sum();
    assert!(long > sides * 0.9, "{long} of {sides}");
}

/// A tip of `deg` at the origin, `len` long towards -x on a 30 mm block, whose sides are rows of
/// saw teeth: every `pitch` mm the side steps in by `deep` and slopes back out, the step on the
/// side of a tooth away from the tip (`lean` 0.15) or towards it (0.85).
fn saw_tooth(deg: f64, len: f64, pitch: f64, deep: f64, lean: f64) -> Vec<Vec2> {
    let t = (deg * 0.5).to_radians().tan();
    let v = Vec2::new;
    let mut side = Vec::new();
    let mut x = pitch;
    while x < len - 1e-9 {
        side.push(v(-x, x * t));
        side.push(v(-x - pitch * lean, (x * t - deep).max(x * t * 0.4)));
        x += pitch;
    }
    let mut part = vec![v(0.0, 0.0)];
    part.extend(side.iter().copied());
    part.extend([v(-len, len * t), v(-len, 40.0), v(-len - 30.0, 40.0), v(-len - 30.0, -40.0), v(-len, -40.0), v(-len, -len * t)]);
    part.extend(side.iter().rev().map(|p| v(p.x, -p.y)));
    part
}

#[test]
fn tip_passes_run_on_over_saw_teeth() {
    // Two rows of saw teeth that meet in a tip, of several sizes and leaning either way: one tip,
    // and its passes go on over the teeth until the tip is 5 mm thick for good.
    use crate::tips::{GentleTips, Rule, plan};
    let set = GentleTips { enabled: true, thickness_along: 5.0, thickness_across: 5.0, ..Default::default() };
    let sizes = [(2.0, 0.3), (3.0, 0.5), (4.0, 0.5), (4.0, 1.0), (6.0, 1.0), (10.0, 1.0), (10.0, 2.0), (15.0, 2.0)];
    for (deg, lean) in [(14.0, 0.15), (14.0, 0.85), (20.0, 0.15), (20.0, 0.85), (28.0, 0.15), (28.0, 0.85)] {
        for (pitch, deep) in sizes {
            let name = format!("{deg} degrees, teeth of {pitch} x {deep} mm leaning {lean}");
            let part = saw_tooth(deg, 60.0, pitch, deep, lean);
            let ring = &crate::offset::offset_set(std::slice::from_ref(&part), 4.0, 0.01).unwrap()[0];
            let p = plan(std::slice::from_ref(&part), ring, 4.0, &set, &Rule::new(&set, 8.0, None), 0.01, None).unwrap().unwrap();
            assert_eq!((p.tips.len(), p.no_room, p.pieces.len()), (1, 0, 1), "{name}");
            let tip = &p.tips[0];
            // Without teeth the tip is this thick here; with them not before.
            let plain = 2.5 / (deg * 0.5f64).to_radians().tan();
            assert!((5.0..5.6).contains(&tip.thickness), "{name}: {}", tip.thickness);
            for (path, side) in [(&tip.right, -1.0), (&tip.left, 1.0)] {
                let start = polyline::distance_to_set(std::slice::from_ref(&part), path[0]);
                assert!(start > 5.9 && path[0].x > 1.5 && path.iter().all(|p| p.y * side > 0.0), "{name}: {path:?}");
                assert!(path[path.len() - 1].x < 0.5 - plain, "{name}: ends at {:?}", path[path.len() - 1]);
            }
            // Nothing cuts into the part, and nothing of the outline is left out.
            let paths: Vec<&Vec<Vec2>> = [&tip.right, &tip.left].into_iter().chain(&p.pieces).collect();
            for q in paths.iter().flat_map(|p| p.windows(2)).flat_map(|w| crate::ops::sample_segment(w[0], w[1], 0.2)) {
                let d = polyline::distance_to_set(std::slice::from_ref(&part), q);
                assert!(d > 3.97, "{name}: {d} from the part at {q:?}");
            }
            for q in polyline::densify(ring, 0.5).into_iter().filter(|q| q.x < -1.0) {
                let d = paths.iter().flat_map(|p| p.windows(2)).map(|w| polyline::point_segment(q, w[0], w[1]).0).fold(f64::INFINITY, f64::min);
                assert!(d < 0.03, "{name}: {q:?} is not cut, {d}");
            }
        }
    }
    // An arrow head on a thin shaft is no saw: the passes end at its barbs.
    let v = Vec2::new;
    let arrow = [v(0.0, 0.0), v(-20.0, 3.5), v(-19.0, 1.5), v(-34.0, 1.5), v(-34.0, 30.0), v(-60.0, 30.0)];
    let part: Vec<Vec2> = arrow.iter().copied().chain(arrow.iter().skip(1).rev().map(|p| v(p.x, -p.y))).collect();
    let ring = &crate::offset::offset_set(std::slice::from_ref(&part), 1.0, 0.01).unwrap()[0];
    let p = plan(std::slice::from_ref(&part), ring, 1.0, &set, &Rule { thickness_across: 9.0, ..Rule::new(&set, 8.0, None) }, 0.01, None)
        .unwrap()
        .unwrap();
    assert_eq!(p.tips.len(), 1);
    assert!(p.tips[0].right.iter().chain(&p.tips[0].left).all(|q| q.x > -23.5), "{:?}", p.tips);
}

#[test]
fn the_fibre_and_the_cutter_decide_which_tips_are_treated() {
    // Treated or not by the angle of the tip, the side nearest to the fibre and the cutter: with
    // the fibre between the sides or along one, never; from there the limit rises over 30 degrees.
    use crate::tips::{GentleTips, Rule};
    let set = GentleTips { enabled: true, ..Default::default() };
    let x = Vec2::new(1.0, 0.0);
    for (diameter, along, across) in [(4.0, 12.0, 40.0), (6.0, 13.5, 45.0), (8.0, 15.0, 50.0), (13.0, 20.0, 55.0), (18.0, 25.0, 60.0)] {
        let rule = Rule::new(&set, diameter, Some(x * 3.0));
        for angle in [5.0, 20.0, 45.0] {
            // How far the tip is off the fibre, for the side nearest to it at `side`.
            for (side, limit) in [(-2.0, 0.0), (0.0, 0.0), (0.001, along), (15.0, (along + across) * 0.5), (30.0, across), (60.0, across)] {
                let off = side + angle * 0.5;
                for a in [off, -off, 180.0 - off, 180.0 + off] {
                    let got = rule.limit(Vec2::from_angle(f64::to_radians(a)), angle);
                    assert!(close(got, limit, 0.01), "{diameter} mm, {angle} at {a}: {got}, not {limit}");
                }
            }
        }
        assert_eq!(Rule::new(&set, diameter, None).limit(x, 20.0), across);
        assert!(close(rule.thickness(x), diameter * 0.3125, 1e-9) && close(rule.thickness(Vec2::new(0.0, 1.0)), diameter * 0.625, 1e-9));
    }
    // Smaller and larger cutters get the angles of the nearest one; own values go first.
    assert_eq!(Rule::new(&set, 1.0, None).angle_across, 40.0);
    assert_eq!(Rule::new(&set, 50.0, None).angle_along, 25.0);
    let own = Rule::new(&GentleTips { max_angle_deg: 10.0, thickness_along: 3.0, ..set }, 8.0, None);
    assert_eq!((own.angle_along, own.angle_across, own.thickness_along, own.thickness_across), (10.0, 10.0, 3.0, 5.0));

    // On a contour, whichever way the tooth is turned: the angle, how far it is off the fibre and
    // the cutter, and whether it gets passes of its own.
    let kind = OpKind::Contour2d {
        side: crate::ops::Side::Outside,
        stepdown: 3.0,
        direction: Default::default(),
        roughing_passes: 1,
        roughing_stepover: 3.0,
        finishing_passes: 1,
        finishing_stepover: 0.0,
        tabs: 0,
        tab_width: 0.0,
        tab_height: 0.0,
    };
    for (angle, off, diameter, treated) in [
        (20.0, 0.0, 8.0, false),
        (20.0, 9.0, 8.0, false),
        (20.0, 12.0, 8.0, false),
        (20.0, 16.0, 8.0, true),
        (20.0, 90.0, 8.0, true),
        (10.0, 3.0, 8.0, false),
        (10.0, 7.0, 8.0, true),
        (45.0, 40.0, 8.0, false),
        (45.0, 60.0, 8.0, true),
        (20.0, 14.0, 4.0, false),
        (20.0, 14.0, 18.0, true),
        (35.0, 40.0, 4.0, false),
        (35.0, 40.0, 8.0, true),
        (55.0, 90.0, 18.0, true),
    ] {
        let tool = flat(diameter);
        let feed = tool.feeds.cutting;
        for turn in [0.0, 100.0, 217.0] {
            let a = Vec2::from_angle(f64::to_radians(turn));
            let part: Vec<Vec2> = tooth(angle, 30.0).iter().map(|p| Vec2::new(p.x * a.x - p.y * a.y, p.x * a.y + p.y * a.x)).collect();
            let mut ctx = ctx_2d(&tool, vec![part], heights(0.0, -3.0));
            ctx.fibre = Some(Vec2::from_angle(f64::to_radians(turn + off)));
            let mut o = op(kind.clone());
            let plain = generate(&o, &ctx).unwrap().0;
            o.gentle_tips = set;
            let (tp, notice) = generate(&o, &ctx).unwrap();
            let case = format!("{angle} degrees, {off} off the fibre, {diameter} mm, turned {turn}: {notice:?}");
            assert_eq!(notice.values["gentle_tips"], usize::from(treated), "{case}");
            assert_eq!(notice.values.get("gentle_tips_usual").is_some(), !treated, "{case}");
            // The roughing beside it is slower either way.
            assert!(tp.moves.iter().any(|m| m.kind == MoveKind::Cut && close(m.feed, feed * 0.7, 1e-9)), "{case}");
            assert_eq!(tp.moves.iter().any(|m| m.kind == MoveKind::Cut && close(m.feed, feed * 0.5, 1e-9)), treated, "{case}");
            if !treated {
                // The path is the usual one, and its last pass, next to the wall, keeps its feed.
                let length = |tp: &Toolpath| tp.stats(5000.0, None).cutting_length;
                assert!(close(length(&tp), length(&plain), 1e-6), "{case}");
                for w in tp.moves.windows(2).filter(|w| w[1].kind == MoveKind::Cut) {
                    let off = polyline::distance_to_set(&ctx.geometry.loops, Vec2::new((w[0].to.x + w[1].to.x) * 0.5, (w[0].to.y + w[1].to.y) * 0.5));
                    assert!(w[1].feed > feed - 1e-9 || off > diameter * 0.5 + 2.5, "{case}: {off}");
                }
            }
        }
    }
}

#[test]
fn a_tip_along_the_fibre_keeps_its_ring_and_is_roughed_slower() {
    // An island with two teeth of 20 degrees, one along the fibre and one across it, in a pocket:
    // the second gets passes of its own, the ring still goes round the first, at 70 %.
    use crate::tips::GentleTips;
    let tool = flat(8.0);
    let v = Vec2::new;
    let h = 40.0 * 10f64.to_radians().tan();
    let part = vec![
        v(0.0, 0.0),
        v(-40.0, h),
        v(-40.0, 20.0),
        v(-50.0 + h, 20.0),
        v(-50.0, 60.0),
        v(-50.0 - h, 20.0),
        v(-70.0, 20.0),
        v(-70.0, -20.0),
        v(-40.0, -20.0),
        v(-40.0, -h),
    ];
    let wall = polyline::rect(v(-95.0, -45.0), v(25.0, 85.0));
    let mut ctx = ctx_2d(&tool, vec![wall, part], heights(0.0, -3.0));
    ctx.fibre = Some(v(1.0, 0.0));
    let feed = tool.feeds.cutting;
    let pocket = OpKind::Pocket2d { stepover: 3.2, stepdown: 3.0, direction: Default::default(), inside_out: true, finishing_stepover: 0.0 };
    let adaptive = OpKind::Adaptive2d { optimal_load: 2.5, stepdown: 3.0, minimum_radius: 0.0, direction: Default::default() };
    for kind in [pocket, adaptive] {
        let mut o = op(kind);
        o.gentle_tips = GentleTips { enabled: true, ..Default::default() };
        let (tp, notice) = generate(&o, &ctx).unwrap();
        assert_eq!((notice.values["gentle_tips"].as_u64(), notice.values["gentle_tips_usual"].as_u64()), (Some(1), Some(1)), "{notice:?}");
        let mut round = 0;
        for w in tp.moves.windows(2).filter(|w| w[1].kind == MoveKind::Cut) {
            let near = |p: Vec2| polyline::point_segment(p, v(w[0].to.x, w[0].to.y), v(w[1].to.x, w[1].to.y)).0;
            if near(Vec2::ZERO) < 5.0 {
                round += 1;
                assert!(close(w[1].feed, feed * 0.7, 1e-9), "{:?}", w[1]);
            }
            assert!(near(v(-50.0, 60.0)) > 4.5 || w[1].feed < feed * 0.71, "{:?}", w[1]);
            assert!(close(w[1].feed, feed * 0.5, 1e-9) == (w[1].feed < feed * 0.69) && (w[1].feed > feed * 0.6 || w[1].to.y > 15.0), "{:?}", w[1]);
        }
        assert!(round > 2, "{round}");
    }
}

#[test]
fn roughing_beside_a_sharp_tip_runs_slower() {
    // A 20 degree tooth contoured with two roughing passes, 3 mm apart: beside the tip the one
    // next to the wall runs at 70 % of the cutting feed, everything else as before, along the
    // same path. The pocket and adaptive operations are in the test of the levels.
    use crate::tips::GentleTips;
    let tool = flat(8.0);
    let part = tooth(20.0, 60.0);
    let run = |roughing_speed: f64| {
        let mut o = op(OpKind::Contour2d {
            side: crate::ops::Side::Outside,
            stepdown: 3.0,
            direction: Default::default(),
            roughing_passes: 2,
            roughing_stepover: 3.0,
            finishing_passes: 1,
            finishing_stepover: 0.0,
            tabs: 0,
            tab_width: 0.0,
            tab_height: 0.0,
        });
        o.gentle_tips = GentleTips { enabled: true, roughing_speed, ..Default::default() };
        generate(&o, &ctx_2d(&tool, vec![part.clone()], heights(0.0, -3.0))).unwrap().0
    };
    let (full, eased) = (run(1.0), run(0.7));
    let feed = tool.feeds.cutting;
    let length = |tp: &Toolpath| tp.stats(5000.0, None).cutting_length;
    assert!(close(length(&full), length(&eased), 1e-6));
    assert!(full.moves.iter().all(|m| !close(m.feed, feed * 0.7, 1e-9)));
    let mut slowed = 0.0;
    for w in eased.moves.windows(2).filter(|w| w[1].kind == MoveKind::Cut) {
        let q = Vec2::new((w[0].to.x + w[1].to.x) * 0.5, (w[0].to.y + w[1].to.y) * 0.5);
        let off = polyline::distance_to_set(std::slice::from_ref(&part), q) - 4.0;
        if close(w[1].feed, feed * 0.7, 1e-9) {
            slowed += w[0].to.dist(w[1].to);
            assert!((2.9..3.4).contains(&off) && q.x > -45.0, "{q:?} is slowed, {off} mm off");
        } else if close(w[1].feed, feed, 1e-9) {
            // (The finish comes in 0.3 mm off the sides that are cut.)
            assert!(q.x < -20.0 || off > 5.0 || off < 0.31, "{q:?} runs at the full feed, {off} mm off");
        }
    }
    // Round the point and down both sides, 28 to 45 mm each.
    assert!((60.0..110.0).contains(&slowed), "{slowed}");
    let mut o =
        op(OpKind::Pocket3d { stepover: 1.0, stepdown: 1.0, direction: Default::default(), flat_area_detection: false, order_by_depth: false });
    o.gentle_tips = GentleTips { roughing_speed: 0.0, ..Default::default() };
    assert!(o.gentle_tips.check().is_err());
}
