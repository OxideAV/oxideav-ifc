//! The face mesher on boundaries it used to handle badly: loops that
//! bound no region (which must be refused, and at no more than the cost
//! of a valid face), and curved faces whose boundary is sampled much
//! more finely — or much less evenly — than the surface is meshed
//! (whose area must stay the region's).
//!
//! All geometry is generated. Costs are checked by comparing two sizes
//! of one input (a quadratic method grows 64-fold where a near-linear
//! one grows eight-fold) on the best of several runs, with room to
//! spare for an unoptimised build on a busy machine.

use std::collections::HashMap;
use std::time::Instant;

use oxideav_ifc::kernel::{FaceMesher, Surface, triangulate_polygon};
use oxideav_ifc::{GeometryError, Transform, TriMesh};

const TAU: f64 = core::f64::consts::TAU;
const PI: f64 = core::f64::consts::PI;

/// A deterministic generator in `[0, 1)`.
struct Noise(u64);

impl Noise {
    fn next(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        ((self.0 >> 11) as f64) / ((1u64 << 53) as f64)
    }
}

/// Radius of the cylinder the unrolled loops are drawn on.
const R: f64 = 100.0;

/// `(arc length, height)` on the cylinder of radius [`R`] about +z.
fn on_cylinder(p: [f64; 2]) -> [f64; 3] {
    let u = p[0] / R;
    [R * u.cos(), R * u.sin(), p[1]]
}

fn cylinder() -> Surface {
    Surface::cylinder(Transform::IDENTITY, R).unwrap()
}

fn triangle_area(p: [[f64; 3]; 3]) -> f64 {
    let n = triangle_normal(p);
    0.5 * (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt()
}

/// Twice the area vector of a triangle.
fn triangle_normal([a, b, c]: [[f64; 3]; 3]) -> [f64; 3] {
    let (u, v) = (
        [b[0] - a[0], b[1] - a[1], b[2] - a[2]],
        [c[0] - a[0], c[1] - a[1], c[2] - a[2]],
    );
    [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ]
}

fn mesher_area(m: &FaceMesher) -> f64 {
    let pos = m.positions();
    m.triangles()
        .iter()
        .map(|t| triangle_area(t.map(|i| pos[i as usize])))
        .sum()
}

/// Shoelace area of a ring in the plane (or on the unrolled cylinder).
fn ring_area(ring: &[[f64; 2]]) -> f64 {
    let mut a = 0.0;
    for i in 0..ring.len() {
        let (p, q) = (ring[i], ring[(i + 1) % ring.len()]);
        a += p[0] * q[1] - q[0] * p[1];
    }
    a.abs() * 0.5
}

/// Mesh the loops (drawn on the unrolled cylinder, the first one
/// counter-clockwise) as one face of `surface`; the result, the
/// triangle count and the mesh area.
fn cylinder_face(
    surface: &Surface,
    loops: &[Vec<[f64; 2]>],
) -> (Result<(), GeometryError>, usize, f64) {
    let mut m = FaceMesher::new();
    let ids: Vec<Vec<u32>> = loops
        .iter()
        .map(|l| l.iter().map(|&p| m.add_vertex(on_cylinder(p))).collect())
        .collect();
    let r = m.add_surface_face(surface, 1, &ids, true);
    (r, m.triangle_count(), mesher_area(&m))
}

/// An ellipse on the unrolled cylinder: half-width 100 (one radian) in
/// arc length, half-height `b`.
fn ellipse(n: usize, b: f64) -> Vec<[f64; 2]> {
    (0..n)
        .map(|i| {
            let a = TAU * i as f64 / n as f64;
            [120.0 + 100.0 * a.cos(), b * a.sin()]
        })
        .collect()
}

/// The best of `runs` timings of `f`, in seconds.
fn best_time(runs: usize, mut f: impl FnMut()) -> f64 {
    (0..runs)
        .map(|_| {
            let start = Instant::now();
            f();
            start.elapsed().as_secs_f64()
        })
        .fold(f64::INFINITY, f64::min)
}

/// Every directed edge used once, with its opposite used once: a closed
/// oriented surface.
fn open_edges(mesh: &TriMesh) -> usize {
    let mut edges: HashMap<(u32, u32), u32> = HashMap::new();
    for t in &mesh.triangles {
        for i in 0..3 {
            *edges.entry((t[i], t[(i + 1) % 3])).or_insert(0) += 1;
        }
    }
    edges
        .iter()
        .filter(|&(&(a, b), &count)| count != 1 || edges.get(&(b, a)) != Some(&1))
        .count()
}

// ---------------------------------------------------------------------
// Cost of refusing
// ---------------------------------------------------------------------

/// Random points on a curved surface, as one loop: it crosses itself
/// everywhere and wanders over many periods. Refusing it took time
/// quadratic in its size (0.08 s at 20 000 points, 20 s at 400 000).
#[test]
fn refusing_a_curved_loop_is_near_linear() {
    let surfaces = [
        ("cylinder", cylinder()),
        (
            "cone",
            Surface::cone(Transform::IDENTITY, 10.0, 0.4).unwrap(),
        ),
        ("sphere", Surface::sphere(Transform::IDENTITY, R).unwrap()),
        (
            "torus",
            Surface::torus(Transform::IDENTITY, R, 30.0).unwrap(),
        ),
    ];
    for (name, surface) in &surfaces {
        let refuse = |n: usize| -> f64 {
            let mut noise = Noise(5);
            let mut m = FaceMesher::new();
            let ids: Vec<u32> = (0..n)
                .map(|_| {
                    let uv = [noise.next() * 6.0, noise.next() * 1.2 - 0.6];
                    m.add_vertex(surface.point_at(uv))
                })
                .collect();
            let loops = [ids];
            best_time(3, || {
                assert!(
                    m.add_surface_face(surface, 1, &loops, true).is_err(),
                    "{name}: {n} random points meshed"
                );
                assert_eq!(m.triangle_count(), 0);
            })
        };
        let (small, large) = (refuse(15_000), refuse(120_000));
        // Eight times the points: a quadratic method takes 64 times as
        // long (and 13 s at the larger size where this takes 0.05 s).
        assert!(
            large <= 24.0 * small + 0.05,
            "{name}: {small:.4} s at 15 000 points, {large:.4} s at 120 000"
        );
    }
    // And no more than meshing a valid loop of that size costs.
    let n = 120_000;
    let ring: Vec<[f64; 3]> = ellipse(n, 80.0).into_iter().map(on_cylinder).collect();
    let mut noise = Noise(9);
    let scribble: Vec<[f64; 3]> = (0..n)
        .map(|_| on_cylinder([noise.next() * 600.0, noise.next() * 30.0]))
        .collect();
    let surface = cylinder();
    let time = |points: &[[f64; 3]], valid: bool| -> f64 {
        best_time(3, || {
            let mut m = FaceMesher::new();
            let ids: Vec<u32> = points.iter().map(|&p| m.add_vertex(p)).collect();
            assert_eq!(m.add_surface_face(&surface, 1, &[ids], true).is_ok(), valid);
        })
    };
    let (accept, refuse) = (time(&ring, true), time(&scribble, false));
    assert!(
        refuse <= 8.0 * accept + 0.05,
        "meshing {accept:.4} s, refusing {refuse:.4} s"
    );
}

/// A comb in the plane: `n − 2` teeth points along `x`, closed below.
fn comb(n: usize) -> Vec<[f64; 2]> {
    let m = n - 2;
    let mut ring: Vec<[f64; 2]> = (0..m)
        .map(|i| [i as f64, if i % 2 == 0 { 5.0 } else { 10.0 }])
        .collect();
    ring.push([(m - 1) as f64, 1.0]);
    ring.push([0.0, 1.0]);
    ring
}

/// A plane face whose hole repeats or crosses its outer loop. Up to
/// 1 024 points this went through a bridging fallback whose failure was
/// cubic (0.11 s at 1 024 points, 0.4 ms at 1 028).
#[test]
fn refusing_a_small_plane_face_with_a_hole_is_near_linear() {
    let refuse = |n: usize, shift: [f64; 2]| -> f64 {
        let outer = comb(n / 2);
        let hole: Vec<[f64; 2]> = outer
            .iter()
            .map(|p| [p[0] + shift[0], p[1] + shift[1]])
            .collect();
        let mut m = FaceMesher::new();
        let mut ids = |ring: &[[f64; 2]]| -> Vec<u32> {
            ring.iter()
                .map(|p| m.add_vertex([p[0], p[1], 0.0]))
                .collect()
        };
        let (outer, holes) = (ids(&outer), vec![ids(&hole)]);
        best_time(9, || {
            assert_eq!(
                m.add_planar_face(&outer, &holes),
                Err(GeometryError::BadProfile),
                "{n} points, hole shifted by {shift:?}"
            );
            assert_eq!(m.triangle_count(), 0);
        })
    };
    for shift in [[0.0, 0.0], [0.25, 2.0]] {
        let (small, large) = (refuse(256, shift), refuse(1024, shift));
        // Four times the points: a cubic method takes 64 times as long.
        assert!(
            large <= 16.0 * small + 0.002,
            "hole shifted by {shift:?}: {small:.6} s at 256 points, {large:.6} s at 1 024"
        );
        // Nothing changes at the old method's size limit.
        let beyond = refuse(1028, shift);
        assert!(
            large <= 4.0 * beyond + 0.002,
            "hole shifted by {shift:?}: {large:.6} s at 1 024 points, {beyond:.6} s at 1 028"
        );
    }
}

/// A face given many loops costs time (and triangles) in proportion to
/// them: thousands of holes are assigned to the region without testing
/// each against the whole boundary, and loops that bound thousands of
/// separate bands do not each get a face's worth of refinement.
#[test]
fn many_loops_cost_in_proportion() {
    let surface = cylinder();
    // A band around the cylinder with a grid of square holes.
    let band = |holes: usize| -> (usize, f64, f64) {
        let mut m = FaceMesher::new();
        let mut loops: Vec<Vec<u32>> = Vec::new();
        for (z, reversed) in [(0.0, false), (1000.0, true)] {
            let mut ring: Vec<u32> = (0..64)
                .map(|i| {
                    let a = TAU * i as f64 / 64.0;
                    m.add_vertex([R * a.cos(), R * a.sin(), z])
                })
                .collect();
            if reversed {
                ring.reverse();
            }
            loops.push(ring);
        }
        let columns = (holes as f64).sqrt().ceil() as usize;
        for i in 0..holes {
            let x = (i % columns) as f64 / columns as f64 * 600.0;
            let y = (i / columns) as f64 / columns as f64 * 900.0 + 5.0;
            loops.push(
                [[0.0, 0.0], [0.0, 1.0], [1.0, 1.0], [1.0, 0.0]]
                    .iter()
                    .map(|d| m.add_vertex(on_cylinder([x + d[0], y + d[1]])))
                    .collect(),
            );
        }
        let start = Instant::now();
        m.add_surface_face(&surface, 1, &loops, true)
            .unwrap_or_else(|e| panic!("{holes} holes: {e:?}"));
        (
            m.triangle_count(),
            mesher_area(&m),
            start.elapsed().as_secs_f64(),
        )
    };
    let (_, _, small) = band(2_500);
    let (count, area, large) = band(20_000);
    assert!(
        large <= 24.0 * small + 0.05,
        "{small:.4} s with 2 500 holes, {large:.4} s with 20 000"
    );
    let want = TAU * R * 1000.0 - 20_000.0;
    assert!((area - want).abs() <= 0.002 * want, "area {area} vs {want}");
    assert!(count < 400_000, "{count} triangles");

    // Rings around the cylinder, all wound the same way: every pair of
    // neighbours bounds a band. Refinement is shared out of one face's
    // allowance, not granted to each band.
    let rings = 5_000;
    let mut m = FaceMesher::new();
    let loops: Vec<Vec<u32>> = (0..rings)
        .map(|i| {
            (0..4)
                .map(|j| {
                    let a = TAU * j as f64 / 4.0;
                    m.add_vertex([R * a.cos(), R * a.sin(), i as f64])
                })
                .collect()
        })
        .collect();
    let _ = m.add_surface_face(&surface, 1, &loops, true);
    assert!(
        m.triangle_count() <= 200_000 + 64 * rings,
        "{} triangles for {rings} rings (16 million before)",
        m.triangle_count()
    );
}

// ---------------------------------------------------------------------
// Area of densely and unevenly sampled faces
// ---------------------------------------------------------------------

/// A smooth loop on a cylinder, sampled ever more finely. The triangles
/// between its points used to be slivers along the circumference,
/// standing on edge to the surface: 16 % too much area at 30 000 points
/// on the loop of half-height 20, 2.4 times the area at half-height 5,
/// and 4.2 times at 100 000 points — with a quarter to half a million
/// triangles.
#[test]
fn dense_loops_on_a_cylinder_keep_their_area() {
    for step in [None, Some(TAU / 32.0), Some(0.5)] {
        let surface = match step {
            Some(s) => cylinder().with_param_steps(Some(s), None),
            None => cylinder(),
        };
        for b in [100.0, 20.0, 5.0, 1.0] {
            let mut last = f64::NAN;
            for n in [40, 300, 3_000, 30_000, 100_000] {
                let ring = ellipse(n, b);
                let (r, count, area) = cylinder_face(&surface, std::slice::from_ref(&ring));
                r.unwrap_or_else(|e| panic!("step {step:?}, b = {b}, {n} points: {e:?}"));
                let ratio = area / ring_area(&ring);
                // Never over (beyond rounding); under by the chord error
                // of the steps at most.
                assert!(
                    (0.99..=1.00001).contains(&ratio),
                    "step {step:?}, b = {b}, {n} points: area ratio {ratio}"
                );
                if n >= 3_000 {
                    // A dense boundary needs no interior vertex on a
                    // surface that is straight one way.
                    assert!(
                        count <= n + n / 16,
                        "step {step:?}, b = {b}, {n} points: {count} triangles"
                    );
                    // And more points bring the area closer, not
                    // further.
                    assert!(
                        (ratio - 1.0).abs() <= (last - 1.0).abs() + 1e-6,
                        "step {step:?}, b = {b}: ratio {last} then {ratio} at {n} points"
                    );
                }
                last = ratio;
            }
        }
    }
}

/// A rectangle on the unrolled cylinder, 150 long (1.5 rad) and `height`
/// tall, its four sides sampled with the given point counts.
fn rectangle(height: f64, bottom: usize, right: usize, top: usize, left: usize) -> Vec<[f64; 2]> {
    let mut ring: Vec<[f64; 2]> = Vec::new();
    for i in 0..bottom {
        ring.push([150.0 * i as f64 / bottom as f64, 0.0]);
    }
    for i in 0..right {
        ring.push([150.0, height * i as f64 / right as f64]);
    }
    for i in 0..top {
        ring.push([150.0 - 150.0 * i as f64 / top as f64, height]);
    }
    for i in 0..left {
        ring.push([0.0, height - height * i as f64 / left as f64]);
    }
    ring
}

/// One boundary edge spanning 1.5 rad of the cylinder. Its subdivision
/// points were put on the straight chord, 27 units inside the surface,
/// and the face stretched from there to its other sides: 24 % to 67 %
/// too much area on a face 50 tall, 4 to 350 times the area on a thin
/// one. They follow the surface now.
#[test]
fn a_long_boundary_edge_follows_the_surface() {
    let surface = cylinder();
    // (height, bottom, right, top, left), least area ratio.
    let cases = [
        (50.0, 1, 1, 1, 1),
        (50.0, 1, 10, 100, 10),
        (50.0, 1, 1000, 10_000, 1000),
        (50.0, 100, 10, 100, 10),
        (50.0, 1, 1000, 1, 1000),
        (5.0, 1, 1, 200, 1),
        (5.0, 1, 1, 5000, 1),
        (1.0, 1, 1, 200, 1),
        (1.0, 3, 1, 200, 1),
        (1.0, 1, 1, 5000, 1),
        (0.2, 1, 1, 30, 1),
        (0.2, 1, 1, 200, 1),
        (0.2, 1, 1, 5000, 1),
        (0.05, 1, 1, 200, 1),
        (0.05, 1, 1, 5000, 1),
    ];
    for (height, bottom, right, top, left) in cases {
        let ring = rectangle(height, bottom, right, top, left);
        let (r, count, area) = cylinder_face(&surface, std::slice::from_ref(&ring));
        let name = format!("height {height}, sides {bottom}/{right}/{top}/{left}");
        r.unwrap_or_else(|e| panic!("{name}: {e:?}"));
        let ratio = area / ring_area(&ring);
        // A band thinner than the sagitta of a step (0.85 here) cannot
        // be flat-faced to the last per cent with edges a step long;
        // the mesher shortens them where triangles stand on edge.
        let most = if height < 1.5 { 1.02 } else { 1.0005 };
        assert!(
            (0.999..=most).contains(&ratio),
            "{name}: area ratio {ratio}"
        );
        assert!(
            count <= 4 * ring.len() + 4096,
            "{name}: {count} triangles for {} points",
            ring.len()
        );
    }
}

/// Dense loops on surfaces curved both ways. The spherical cap came out
/// 1.7 % over at 60 000 points and the torus patch 25 % over, each with
/// 300 000 to 500 000 triangles.
#[test]
fn dense_loops_on_a_sphere_and_a_torus_keep_their_area() {
    let sphere = Surface::sphere(Transform::IDENTITY, R).unwrap();
    let (major, minor) = (R, 30.0);
    let torus = Surface::torus(Transform::IDENTITY, major, minor).unwrap();
    let (u0, u1, v0, v1) = (0.3, 2.0, -0.5, 1.2);
    let torus_area = minor * (u1 - u0) * (major * (v1 - v0) + minor * (v1.sin() - v0.sin()));
    // Per shape, the area ratio at each size.
    let mut ratios: Vec<(String, Vec<f64>)> = Vec::new();
    for rho in [0.2f64, 1.0] {
        let mut row = Vec::new();
        for n in [60usize, 600, 6_000, 60_000] {
            // A circle of angular radius `rho` about the +x axis,
            // counter-clockwise seen from outside.
            let mut m = FaceMesher::new();
            let ids: Vec<u32> = (0..n)
                .map(|i| {
                    let a = TAU * i as f64 / n as f64;
                    let (c, s) = (rho.cos(), rho.sin());
                    m.add_vertex([R * c, R * s * a.cos(), R * s * a.sin()])
                })
                .collect();
            m.add_surface_face(&sphere, 1, &[ids], true)
                .unwrap_or_else(|e| panic!("cap {rho}, {n} points: {e:?}"));
            // Every triangle faces outwards.
            let pos = m.positions();
            for t in m.triangles() {
                let p = t.map(|i| pos[i as usize]);
                let normal = triangle_normal(p);
                let out = normal[0] * p[0][0] + normal[1] * p[0][1] + normal[2] * p[0][2];
                assert!(out >= 0.0, "cap {rho}, {n} points: {t:?} faces inwards");
            }
            if n >= 6_000 {
                assert!(
                    m.triangle_count() <= n + n / 8 + 2048,
                    "cap {rho}, {n} points: {} triangles",
                    m.triangle_count()
                );
            }
            row.push(mesher_area(&m) / (TAU * R * R * (1.0 - rho.cos())));
        }
        ratios.push((format!("cap of {rho} rad"), row));
    }
    // A patch between parameter lines of the torus: all four sides
    // sampled alike, or the two along `u` only.
    for all_sides in [true, false] {
        let mut row = Vec::new();
        for n in [60usize, 600, 6_000, 60_000] {
            let k = n / 4;
            let mut uv: Vec<[f64; 2]> = Vec::new();
            let side = |uv: &mut Vec<[f64; 2]>, from: [f64; 2], to: [f64; 2], dense: bool| {
                let parts = if dense { k } else { 1 };
                for i in 0..parts {
                    let t = i as f64 / parts as f64;
                    uv.push([
                        from[0] + (to[0] - from[0]) * t,
                        from[1] + (to[1] - from[1]) * t,
                    ]);
                }
            };
            side(&mut uv, [u0, v0], [u1, v0], true);
            side(&mut uv, [u1, v0], [u1, v1], all_sides);
            side(&mut uv, [u1, v1], [u0, v1], true);
            side(&mut uv, [u0, v1], [u0, v0], all_sides);
            let mut m = FaceMesher::new();
            let ids: Vec<u32> = uv
                .iter()
                .map(|&p| m.add_vertex(torus.point_at(p)))
                .collect();
            m.add_surface_face(&torus, 1, &[ids], true)
                .unwrap_or_else(|e| panic!("torus patch, {n} points: {e:?}"));
            if n >= 6_000 {
                assert!(
                    m.triangle_count() <= uv.len() + uv.len() / 4 + 2048,
                    "torus patch, {n} points: {} triangles",
                    m.triangle_count()
                );
            }
            row.push(mesher_area(&m) / torus_area);
        }
        ratios.push((format!("torus patch, all sides dense: {all_sides}"), row));
    }
    for (name, row) in &ratios {
        for &ratio in row {
            // Within the chord error of a 7.5° step either way.
            assert!((0.99..=1.003).contains(&ratio), "{name}: {row:?}");
        }
        // Ten times the points changes nothing once the boundary is
        // finer than the steps.
        assert!((row[3] - row[2]).abs() < 0.001, "{name}: {row:?}");
    }
}

/// A surface meshed with a step in `v` only is swept the other way.
/// (Nothing is refined along `u` then, so the flat triangles cut across
/// the sphere there: the area is only bounded.)
#[test]
fn a_surface_stepped_in_v_only_is_swept_along_v() {
    let sphere = Surface::sphere(Transform::IDENTITY, R)
        .unwrap()
        .with_param_steps(None, Some(TAU / 48.0));
    let (n, rho) = (6_000usize, 0.5f64);
    let mut m = FaceMesher::new();
    let ids: Vec<u32> = (0..n)
        .map(|i| {
            let a = TAU * i as f64 / n as f64;
            let (c, s) = (rho.cos(), rho.sin());
            m.add_vertex([R * c, R * s * a.cos(), R * s * a.sin()])
        })
        .collect();
    m.add_surface_face(&sphere, 1, &[ids], true).unwrap();
    assert!(m.triangle_count() <= n + n / 8, "{}", m.triangle_count());
    let pos = m.positions();
    for t in m.triangles() {
        let p = t.map(|i| pos[i as usize]);
        let normal = triangle_normal(p);
        let out = normal[0] * p[0][0] + normal[1] * p[0][1] + normal[2] * p[0][2];
        assert!(out >= 0.0, "{t:?} faces inwards");
    }
    let ratio = mesher_area(&m) / (TAU * R * R * (1.0 - rho.cos()));
    assert!((0.9..=1.0001).contains(&ratio), "{ratio}");
}

// ---------------------------------------------------------------------
// Watertight solids
// ---------------------------------------------------------------------

fn circle(m: &mut FaceMesher, n: usize, radius: f64, z: f64) -> Vec<u32> {
    (0..n)
        .map(|i| {
            let a = TAU * i as f64 / n as f64;
            m.add_vertex([radius * a.cos(), radius * a.sin(), z])
        })
        .collect()
}

fn reversed(ring: &[u32]) -> Vec<u32> {
    ring.iter().rev().copied().collect()
}

/// A cylinder between two rims of any (and different) density stays
/// closed, with the volume of the solid: the lateral face's chord
/// points are on the surface, and the caps are split along them.
#[test]
fn cylinders_with_rims_of_any_density_are_watertight() {
    let surface = Surface::cylinder(Transform::IDENTITY, 1.0).unwrap();
    for (bottom, top) in [(32, 32), (8, 8), (8, 20_000), (20_000, 20_000), (5, 3_000)] {
        let mut m = FaceMesher::new();
        let low = circle(&mut m, bottom, 1.0, 0.0);
        let high = circle(&mut m, top, 1.0, 2.0);
        m.add_planar_face(&high, &[]).unwrap();
        m.add_planar_face(&reversed(&low), &[]).unwrap();
        m.add_surface_face(&surface, 1, &[low, reversed(&high)], true)
            .unwrap();
        let mesh = m.finish();
        assert_eq!(open_edges(&mesh), 0, "rims of {bottom} and {top} points");
        let ratio = mesh.signed_volume() / (PI * 2.0);
        // The octagon-rimmed cylinder used to lose 3.3 % to its chords,
        // and the one with two dense rims 12 % to its slivers.
        assert!(
            (0.998..=1.00001).contains(&ratio),
            "rims of {bottom} and {top} points: volume ratio {ratio}"
        );
    }
}

/// Solids closed by one disc — a hemisphere, two spherical caps, a cone
/// to its apex — and half a torus closed by two, with rims from 48 to
/// 20 000 points: closed, and of the solid's volume within the steps.
#[test]
fn solids_through_poles_and_seams_are_watertight() {
    for n in [48usize, 1_000, 20_000] {
        for z0 in [0.0f64, 0.8, -0.6] {
            let mut m = FaceMesher::new();
            let rim = circle(&mut m, n, (1.0 - z0 * z0).sqrt(), z0);
            m.add_planar_face(&reversed(&rim), &[]).unwrap();
            let sphere = Surface::sphere(Transform::IDENTITY, 1.0).unwrap();
            m.add_surface_face(&sphere, 1, &[rim], true).unwrap();
            let mesh = m.finish();
            assert_eq!(open_edges(&mesh), 0, "cap above {z0}, {n} points");
            let h = 1.0 - z0;
            let ratio = mesh.signed_volume() / (PI * h * h * (3.0 - h) / 3.0);
            // A shallow cap's volume is all chord error: 2 % of it at
            // 7.5° steps.
            assert!(
                (0.98..=1.0001).contains(&ratio),
                "cap above {z0}, {n} points: volume ratio {ratio}"
            );
        }

        // A cone of height 2 over the unit circle, apex up.
        let frame = Transform {
            cols: [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]],
            translation: [0.0, 0.0, 2.0],
        };
        let cone = Surface::cone(frame, 0.0, (0.5f64).atan()).unwrap();
        let mut m = FaceMesher::new();
        let rim = circle(&mut m, n, 1.0, 0.0);
        m.add_planar_face(&reversed(&rim), &[]).unwrap();
        m.add_surface_face(&cone, 1, &[rim], true).unwrap();
        let mesh = m.finish();
        assert_eq!(open_edges(&mesh), 0, "cone, {n} points");
        let ratio = mesh.signed_volume() / (PI * 2.0 / 3.0);
        assert!(
            (0.998..=1.0001).contains(&ratio),
            "cone, {n} points: volume ratio {ratio}"
        );

        // Half a torus (u from 0 to π) between its two end discs.
        let (major, minor) = (3.0, 1.0);
        let torus = Surface::torus(Transform::IDENTITY, major, minor).unwrap();
        let mut m = FaceMesher::new();
        let section = |m: &mut FaceMesher, u: f64| -> Vec<u32> {
            (0..n)
                .map(|i| m.add_vertex(torus.point_at([u, TAU * i as f64 / n as f64])))
                .collect()
        };
        let (start, end) = (section(&mut m, 0.0), section(&mut m, PI));
        m.add_planar_face(&start, &[]).unwrap();
        m.add_planar_face(&reversed(&end), &[]).unwrap();
        m.add_surface_face(&torus, 1, &[reversed(&start), end], true)
            .unwrap();
        let mesh = m.finish();
        assert_eq!(open_edges(&mesh), 0, "half torus, {n} points");
        let ratio = mesh.signed_volume() / (PI * PI * major * minor * minor);
        assert!(
            (0.99..=1.0001).contains(&ratio),
            "half torus, {n} points: volume ratio {ratio}"
        );
    }
}

// ---------------------------------------------------------------------
// Loops that bound no region
// ---------------------------------------------------------------------

fn plane_face(
    outer: &[[f64; 2]],
    holes: &[Vec<[f64; 2]>],
) -> (Result<(), GeometryError>, usize, f64) {
    let mut m = FaceMesher::new();
    let mut ids = |ring: &[[f64; 2]]| -> Vec<u32> {
        // A tilted plane away from the origin.
        ring.iter()
            .map(|p| m.add_vertex([7.0 + p[0], -3.0 + 0.6 * p[1], 2.0 + 0.8 * p[1]]))
            .collect()
    };
    let outer = ids(outer);
    let holes: Vec<Vec<u32>> = holes.iter().map(|h| ids(h)).collect();
    let r = m.add_planar_face(&outer, &holes);
    (r, m.triangle_count(), mesher_area(&m))
}

fn square(x: f64, y: f64, side: f64) -> Vec<[f64; 2]> {
    vec![[x, y], [x + side, y], [x + side, y + side], [x, y + side]]
}

/// Plane loops that cross themselves were sometimes meshed — a loop
/// turning left all the way around twice as a fan over both turns (its
/// area counted twice), a figure of eight as two triangles of opposite
/// sense — and a hole outside the outer loop was meshed as an island.
#[test]
fn plane_loops_that_bound_no_region_are_refused() {
    let refused = |name: &str, outer: &[[f64; 2]], holes: &[Vec<[f64; 2]>]| {
        let (r, count, _) = plane_face(outer, holes);
        assert!(
            matches!(
                r,
                Err(GeometryError::BadProfile | GeometryError::BadCoordinates)
            ),
            "{name}: {r:?}"
        );
        assert_eq!(count, 0, "{name}: triangles left behind");
        // The 2-D entry point agrees (it has no plane to lose).
        assert_eq!(
            triangulate_polygon(outer, holes).err(),
            Some(GeometryError::BadProfile),
            "{name}"
        );
    };
    // A loop going around twice, turning left at every corner.
    let twice: Vec<[f64; 2]> = (0..40)
        .map(|i| {
            let a = 2.0 * TAU * i as f64 / 40.0;
            let r = 1.0 + 0.5 * i as f64 / 40.0;
            [r * a.cos(), r * a.sin()]
        })
        .collect();
    refused("a loop going around twice", &twice, &[]);
    // Figures of eight: lobes of equal area (no net area at all) and of
    // unequal area, crossing between vertices and at a shared vertex.
    refused(
        "a figure of eight",
        &[[0.0, 0.0], [4.0, 4.0], [4.0, 0.0], [0.0, 4.0]],
        &[],
    );
    refused(
        "a lopsided figure of eight",
        &[[0.0, 0.0], [6.0, 6.0], [6.0, 0.0], [0.0, 4.0]],
        &[],
    );
    refused(
        "a figure of eight through a vertex",
        &[
            [0.0, 0.0],
            [2.0, -1.0],
            [2.0, 1.0],
            [0.0, 0.0],
            [-3.0, -2.0],
            [-3.0, 2.0],
        ],
        &[],
    );
    // Holes that are not holes of the outer loop.
    let outer = square(0.0, 0.0, 4.0);
    refused("a hole outside", &outer, &[square(10.0, 0.0, 1.0)]);
    refused(
        "a hole across the outer loop",
        &outer,
        &[square(3.5, 1.0, 1.0)],
    );
    refused(
        "two holes overlapping",
        &outer,
        &[square(1.0, 1.0, 1.0), square(1.5, 1.5, 1.0)],
    );
    refused(
        "a hole inside a hole",
        &outer,
        &[square(1.0, 1.0, 2.0), square(1.5, 1.5, 1.0)],
    );
    refused(
        "a hole repeating the outer loop",
        &outer,
        std::slice::from_ref(&outer),
    );
    // Random loops of every size, on both sides of the old size limit.
    for n in [5, 16, 64, 200, 1000, 1024, 1025, 5000] {
        for seed in 0..4 {
            let mut noise = Noise(seed + 7);
            let ring: Vec<[f64; 2]> = (0..n)
                .map(|_| [noise.next() * 1000.0, noise.next() * 1000.0])
                .collect();
            // Five random points can happen to be a simple loop.
            let (r, count, area) = plane_face(&ring, &[]);
            match r {
                Ok(()) => {
                    assert!(n == 5, "{n} random points (seed {seed}) meshed");
                    let want = ring_area(&ring);
                    assert!((area - want).abs() <= 1e-9 * want, "{area} vs {want}");
                }
                Err(_) => assert_eq!(count, 0),
            }
        }
    }
}

/// What is still meshed, and as what: the region is the largest loop
/// minus the others, whichever of them is called the outer one; loops
/// may touch.
#[test]
fn plane_loops_that_bound_a_region_are_meshed() {
    let (big, small) = (square(0.0, 0.0, 4.0), square(1.0, 1.0, 1.0));
    for (name, outer, holes, want) in [
        ("a hole", &big, vec![small.clone()], 15.0),
        (
            "the outer loop listed as the hole",
            &small,
            vec![big.clone()],
            15.0,
        ),
        (
            "a hole at an outer vertex",
            &big,
            vec![vec![[0.0, 0.0], [1.0, 2.0], [2.0, 1.0]]],
            14.5,
        ),
        (
            "a hole along an outer edge",
            &big,
            vec![vec![[1.0, 0.0], [2.0, 1.0], [3.0, 0.0]]],
            15.0,
        ),
        (
            "two holes sharing a corner",
            &big,
            vec![square(1.0, 1.0, 1.0), square(2.0, 2.0, 1.0)],
            14.0,
        ),
    ] {
        let (r, _, area) = plane_face(outer, &holes);
        assert_eq!(r, Ok(()), "{name}");
        assert!((area - want).abs() < 1e-9, "{name}: area {area}");
    }
    // A convex loop is still a fan from its first vertex.
    let mut m = FaceMesher::new();
    let ring = circle(&mut m, 12, 1.0, 0.0);
    m.add_planar_face(&ring, &[]).unwrap();
    let fan: Vec<[u32; 3]> = (1..11).map(|i| [0, i, i + 1]).collect();
    assert_eq!(m.triangles(), fan);
}

/// The same on a curved surface: a loop crossing itself and a hole
/// outside the outer loop are refused; a hole inside is cut out.
#[test]
fn curved_loops_that_bound_no_region_are_refused() {
    let surface = cylinder();
    let outer = rectangle(50.0, 20, 5, 20, 5);
    let hole = |x: f64, y: f64| -> Vec<[f64; 2]> {
        // Clockwise, as a hole runs.
        vec![[x, y], [x, y + 10.0], [x + 10.0, y + 10.0], [x + 10.0, y]]
    };
    let (r, _, area) = cylinder_face(&surface, &[outer.clone(), hole(60.0, 20.0)]);
    assert_eq!(r, Ok(()));
    let want = 150.0 * 50.0 - 100.0;
    assert!((area - want).abs() <= 0.001 * want, "{area} vs {want}");

    for (name, loops) in [
        ("a hole outside", vec![outer.clone(), hole(200.0, 20.0)]),
        (
            "a hole beside and above",
            vec![outer.clone(), hole(60.0, 80.0)],
        ),
        (
            "a figure of eight",
            vec![vec![[0.0, 0.0], [100.0, 40.0], [100.0, 0.0], [0.0, 60.0]]],
        ),
    ] {
        let (r, count, _) = cylinder_face(&surface, &loops);
        assert_eq!(r, Err(GeometryError::BadCoordinates), "{name}");
        assert_eq!(count, 0, "{name}: triangles left behind");
    }
}
