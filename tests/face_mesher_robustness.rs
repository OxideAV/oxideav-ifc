//! The face mesher on boundaries it used to handle badly: loops that
//! bound no region (which must be refused, and at no more than the cost
//! of a valid face), and curved faces whose boundary is sampled much
//! more finely — or much less evenly — than the surface is meshed
//! (whose area must stay the region's); what a face costs per triangle
//! and how a caller bounds it; and how area and volume follow the
//! chordal tolerance.
//!
//! All geometry is generated. Costs are checked by comparing two sizes
//! of one input (a quadratic method grows 64-fold where a near-linear
//! one grows eight-fold) on the best of several runs, with room to
//! spare for an unoptimised build on a busy machine.

use std::collections::HashMap;
use std::time::Instant;

use oxideav_ifc::kernel::{FaceLimits, FaceMesher, Surface, triangulate_polygon};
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

/// A ring of `n` points about `centre` in a parameter plane, clockwise
/// when `clockwise` (as a hole runs).
fn ring_about(centre: [f64; 2], radius: f64, n: usize, clockwise: bool) -> Vec<[f64; 2]> {
    let mut ring: Vec<[f64; 2]> = (0..n)
        .map(|i| {
            let a = TAU * i as f64 / n as f64;
            [centre[0] + radius * a.cos(), centre[1] + radius * a.sin()]
        })
        .collect();
    if clockwise {
        ring.reverse();
    }
    ring
}

/// A star of `n` points about `centre`, alternating between `radius`
/// and 0.4 of it.
fn star_about(centre: [f64; 2], radius: f64, n: usize, clockwise: bool) -> Vec<[f64; 2]> {
    let mut ring: Vec<[f64; 2]> = (0..n)
        .map(|i| {
            let a = TAU * i as f64 / n as f64;
            let r = if i % 2 == 0 { radius } else { 0.4 * radius };
            [centre[0] + r * a.cos(), centre[1] + r * a.sin()]
        })
        .collect();
    if clockwise {
        ring.reverse();
    }
    ring
}

/// Mesh loops given in the parameters of `surface` as one face.
fn parameter_loops_face(surface: &Surface, loops: &[Vec<[f64; 2]>]) -> FaceMesher {
    let mut m = FaceMesher::new();
    let ids: Vec<Vec<u32>> = loops
        .iter()
        .map(|l| {
            l.iter()
                .map(|&p| m.add_vertex(surface.point_at(p)))
                .collect()
        })
        .collect();
    let _ = m.add_surface_face(surface, 1, &ids, true);
    m
}

/// A hole that crosses the outer loop is no hole of it. One that stuck
/// out past the side of the outer loop the seam is put on was cut by the
/// seam and came back as a region of its own — the whole surface but the
/// hole — with the outer loop meshed on top: 1 024 boundary points gave
/// 95 000 triangles on a sphere and 184 000 on a torus (0.13 s and
/// 0.39 s), with the area of nearly the whole surface.
#[test]
fn a_hole_across_the_outer_loop_of_a_curved_face_is_refused() {
    let surfaces = [
        (
            "cylinder",
            cylinder().with_param_steps(Some(TAU / 48.0), None),
        ),
        ("sphere", Surface::sphere(Transform::IDENTITY, R).unwrap()),
        (
            "torus",
            Surface::torus(Transform::IDENTITY, R, 30.0).unwrap(),
        ),
    ];
    type Shape = fn([f64; 2], f64, usize, bool) -> Vec<[f64; 2]>;
    let shapes: [(&str, Shape); 2] = [("circle", ring_about), ("star", star_about)];
    for (name, surface) in &surfaces {
        // Parameters per unit of the loops' plane: `v` is a length on
        // the cylinder, an angle elsewhere.
        let scale = if *name == "cylinder" {
            [0.01, 1.0]
        } else {
            [0.01, 0.01]
        };
        let place = |ring: Vec<[f64; 2]>| -> Vec<[f64; 2]> {
            ring.iter()
                .map(|p| [p[0] * scale[0], p[1] * scale[1]])
                .collect()
        };
        for n in [16usize, 512, 4096] {
            let mut valid = f64::INFINITY;
            let mut worst = 0.0f64;
            for (outer_name, outer_shape) in shapes {
                for (hole_name, hole_shape) in shapes {
                    let outer = place(outer_shape([120.0, 0.0], 60.0, n, false));
                    // A hole well inside is cut out.
                    let inside = place(hole_shape([120.0, 0.0], 12.0, n, true));
                    let loops = [outer.clone(), inside];
                    let m = parameter_loops_face(surface, &loops);
                    assert!(
                        m.triangle_count() > 0,
                        "{name}, {n}-point {outer_name} with a {hole_name} hole inside"
                    );
                    valid = valid.min(best_time(3, || {
                        parameter_loops_face(surface, &loops);
                    }));
                    // Holes across the outer loop: on the side the seam
                    // goes, on the far side, above, and larger than it.
                    for (dx, dy, radius) in [
                        (-40.0, 0.0, 60.0),
                        (-40.0, 30.0, 60.0),
                        (-60.0, 0.0, 30.0),
                        (60.0, 0.0, 30.0),
                        (0.0, 50.0, 30.0),
                        (-80.0, 0.0, 60.0),
                    ] {
                        let hole = place(hole_shape([120.0 + dx, dy], radius, n, true));
                        let loops = [outer.clone(), hole];
                        let mut m = FaceMesher::new();
                        let ids: Vec<Vec<u32>> = loops
                            .iter()
                            .map(|l| {
                                l.iter()
                                    .map(|&p| m.add_vertex(surface.point_at(p)))
                                    .collect()
                            })
                            .collect();
                        let case = format!(
                            "{name}, {n}-point {outer_name} with a {hole_name} hole of radius \
                             {radius} at ({dx}, {dy})"
                        );
                        assert_eq!(
                            m.add_surface_face(surface, 1, &ids, true),
                            Err(GeometryError::BadCoordinates),
                            "{case}"
                        );
                        assert_eq!(m.triangle_count(), 0, "{case}");
                        assert_eq!(m.last_face().triangles(), 0, "{case}");
                        worst = worst.max(best_time(3, || {
                            let _ = m.add_surface_face(surface, 1, &ids, true);
                        }));
                    }
                }
            }
            // Refusing costs what meshing the cheapest valid face of
            // these does, within a factor (it was 100 times that).
            assert!(
                worst <= 24.0 * valid + 0.002,
                "{name}, {n} points: meshing {valid:.5} s, refusing {worst:.5} s"
            );
        }
    }
}

/// A plane loop that runs out along a line and back bounds nothing. It
/// passed for convex (no corner turns right) and came out as `n − 2`
/// triangles without area.
#[test]
fn a_plane_loop_collapsed_onto_a_line_is_refused() {
    for n in [3usize, 4, 10, 100, 2000] {
        // Out along x at whole steps, back at half steps.
        let out = n.div_ceil(2);
        let mut line: Vec<f64> = (0..out).map(|i| i as f64).collect();
        line.extend((0..n - out).rev().map(|i| i as f64 + 0.5));
        for tilt in [[1.0, 0.0, 0.0], [0.3, 0.7, 0.11], [-2.0, 0.0, 5.0]] {
            let mut m = FaceMesher::new();
            let ids: Vec<u32> = line
                .iter()
                .map(|&x| m.add_vertex([7.0 + x * tilt[0], -3.0 + x * tilt[1], 2.0 + x * tilt[2]]))
                .collect();
            assert_eq!(
                m.add_planar_face(&ids, &[]),
                Err(GeometryError::BadCoordinates),
                "{n} points along {tilt:?}"
            );
            assert_eq!(m.triangle_count(), 0, "{n} points along {tilt:?}");
        }
        if n >= 3 {
            let flat: Vec<[f64; 2]> = line.iter().map(|&x| [x, 0.0]).collect();
            assert_eq!(
                triangulate_polygon(&flat, &[]).err(),
                Some(GeometryError::BadProfile),
                "{n} points"
            );
        }
    }
    // With a hole it was refused already; a sliver that does have area
    // is still a face.
    let mut m = FaceMesher::new();
    let ids: Vec<u32> = [[0.0, 0.0], [10.0, 0.0], [5.0, 1e-3]]
        .iter()
        .map(|p| m.add_vertex([p[0], p[1], 0.0]))
        .collect();
    assert_eq!(m.add_planar_face(&ids, &[]), Ok(()));
    assert_eq!(m.triangle_count(), 1);
}

/// Rings around a cylinder as one face's loops. Each ring that winds
/// around the axis has the face on one side by the way it is wound. Two
/// rings bound the band between them — whichever way either is wound,
/// as a plane face's hole is a hole either way; rings in pairs wound
/// against each other bound a band a pair. More rings than that wound
/// alike would bound bands lying on top of each other: they used to be
/// meshed so, a ring's band once for every ring below it.
#[test]
fn rings_wound_alike_do_not_stack_bands() {
    let surface = Surface::cylinder(Transform::IDENTITY, 1.0).unwrap();
    let band = TAU * 2.0;
    // Two rims, each wound either way: the same band, on the rims' own
    // vertices — closed against the two caps.
    for (low_reversed, high_reversed) in
        [(false, true), (false, false), (true, true), (true, false)]
    {
        let mut m = FaceMesher::new();
        let low = circle(&mut m, 40, 1.0, 0.0);
        let high = circle(&mut m, 24, 1.0, 2.0);
        m.add_planar_face(&high, &[]).unwrap();
        m.add_planar_face(&reversed(&low), &[]).unwrap();
        let caps = m.triangle_count();
        let flip = |ring: &[u32], yes: bool| if yes { reversed(ring) } else { ring.to_vec() };
        let loops = [flip(&low, low_reversed), flip(&high, high_reversed)];
        let case = format!("rims reversed: {low_reversed}, {high_reversed}");
        m.add_surface_face(&surface, 1, &loops, true)
            .unwrap_or_else(|e| panic!("{case}: {e:?}"));
        let pos = m.positions();
        let area: f64 = m.triangles()[caps..]
            .iter()
            .map(|t| triangle_area(t.map(|i| pos[i as usize])))
            .sum();
        assert!((0.995..=1.0001).contains(&(area / band)), "{case}: {area}");
        // Wound as given or the other way round as a whole; either way
        // the lateral face meets the caps edge to edge.
        if m.signed_volume_from(caps) < 0.0 {
            m.reverse_from(caps);
        }
        let mesh = m.finish();
        assert_eq!(open_edges(&mesh), 0, "{case}");
        let ratio = mesh.signed_volume() / (PI * 2.0);
        assert!((0.995..=1.0001).contains(&ratio), "{case}: volume {ratio}");
    }
    let rings = |count: usize, alternate: bool| -> (Result<(), GeometryError>, usize, f64) {
        let mut m = FaceMesher::new();
        let loops: Vec<Vec<u32>> = (0..count)
            .map(|i| {
                let ring = circle(&mut m, 16, 1.0, 2.0 * i as f64);
                if alternate && i % 2 == 1 {
                    reversed(&ring)
                } else {
                    ring
                }
            })
            .collect();
        let r = m.add_surface_face(&surface, 1, &loops, true);
        (r, m.triangle_count(), mesher_area(&m))
    };
    for count in [3usize, 4, 5, 50, 2000] {
        let (r, triangles, _) = rings(count, false);
        assert_eq!(
            r,
            Err(GeometryError::BadCoordinates),
            "{count} rings wound alike"
        );
        assert_eq!(triangles, 0, "{count} rings wound alike");
    }
    for count in [4usize, 50] {
        let (r, _, area) = rings(count, true);
        assert_eq!(r, Ok(()), "{count} rings in pairs");
        let want = band * (count / 2) as f64;
        assert!(
            (0.99..=1.0001).contains(&(area / want)),
            "{count} rings in pairs: {area}"
        );
    }
    // An odd ring out leaves a band open at one end.
    for count in [3usize, 5] {
        let (r, triangles, _) = rings(count, true);
        assert_eq!(
            r,
            Err(GeometryError::BadCoordinates),
            "{count} rings in turn"
        );
        assert_eq!(triangles, 0);
    }
    // On a sphere a ring bounds a cap on the side it is wound for, so
    // two parallels wound alike claim the smaller cap twice.
    let sphere = Surface::sphere(Transform::IDENTITY, 1.0).unwrap();
    let parallels = |second_reversed: bool| -> Result<(), GeometryError> {
        let mut m = FaceMesher::new();
        let low = circle(&mut m, 32, (1.0f64 - 0.09).sqrt(), -0.3);
        let high = circle(&mut m, 32, (1.0f64 - 0.25).sqrt(), 0.5);
        let high = if second_reversed {
            reversed(&high)
        } else {
            high
        };
        m.add_surface_face(&sphere, 1, &[low, high], true)
    };
    assert_eq!(parallels(true), Ok(()));
    assert_eq!(parallels(false), Err(GeometryError::BadCoordinates));
}

// ---------------------------------------------------------------------
// Area and volume against the chordal tolerance
// ---------------------------------------------------------------------

/// How far `p` is inside the sphere of `radius` about the origin.
fn inside_sphere(p: [f64; 3], radius: f64) -> f64 {
    radius - (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt()
}

/// The points of a triangle furthest from a surface its corners lie on:
/// its centroid and the middles of its edges.
fn probes(p: [[f64; 3]; 3]) -> [[f64; 3]; 4] {
    let mid = |a: [f64; 3], b: [f64; 3]| {
        [
            0.5 * (a[0] + b[0]),
            0.5 * (a[1] + b[1]),
            0.5 * (a[2] + b[2]),
        ]
    };
    [
        [
            (p[0][0] + p[1][0] + p[2][0]) / 3.0,
            (p[0][1] + p[1][1] + p[2][1]) / 3.0,
            (p[0][2] + p[1][2] + p[2][2]) / 3.0,
        ],
        mid(p[0], p[1]),
        mid(p[1], p[2]),
        mid(p[2], p[0]),
    ]
}

/// A chordal tolerance bounds the distance between mesh and surface,
/// also where the surface curves both ways. Each parameter's step used
/// to be given the whole tolerance, so an edge across both steps of a
/// sphere or a torus (and the triangle under it) lay twice the tolerance
/// inside — and a solid's volume was short by twice what the tolerance
/// allows for. Sparse and dense rims alike.
#[test]
fn a_chordal_tolerance_bounds_surfaces_curved_both_ways() {
    for tolerance in [1e-2, 2.5e-3, 6.25e-4] {
        let sphere = Surface::sphere(Transform::IDENTITY, 1.0)
            .unwrap()
            .with_chordal_tolerance(tolerance, 0.5, 1.0);
        for n in [8usize, 300, 5_000] {
            for z0 in [0.0f64, 0.8, -0.6] {
                let mut m = FaceMesher::new();
                let rim = circle(&mut m, n, (1.0 - z0 * z0).sqrt(), z0);
                m.add_planar_face(&reversed(&rim), &[]).unwrap();
                let disc = m.triangle_count();
                m.add_surface_face(&sphere, 1, &[rim], true).unwrap();
                assert!(m.last_face().within_steps());
                let pos = m.positions();
                let deepest = m.triangles()[disc..]
                    .iter()
                    .flat_map(|t| probes(t.map(|i| pos[i as usize])))
                    .map(|p| inside_sphere(p, 1.0))
                    .fold(0.0, f64::max);
                let case = format!("tolerance {tolerance}, cap above {z0}, {n} points");
                assert!(
                    deepest <= 1.001 * tolerance,
                    "{case}: mesh {deepest} inside"
                );
                // The volume is short by at most the tolerance over the
                // cap's area (never over: the mesh is inscribed).
                let h = 1.0 - z0;
                let (volume, area) = (PI * h * h * (3.0 - h) / 3.0, TAU * h);
                let short = volume - m.finish().signed_volume();
                assert!(
                    (-1e-9..=tolerance * area).contains(&short),
                    "{case}: volume short by {short} of {volume}"
                );
            }
        }
    }
    // A quarter of the tolerance, a quarter of the error.
    let short = |tolerance: f64, n: usize| -> f64 {
        let sphere = Surface::sphere(Transform::IDENTITY, 1.0)
            .unwrap()
            .with_chordal_tolerance(tolerance, 0.5, 1.0);
        let mut m = FaceMesher::new();
        let rim = circle(&mut m, n, 1.0, 0.0);
        m.add_planar_face(&reversed(&rim), &[]).unwrap();
        m.add_surface_face(&sphere, 1, &[rim], true).unwrap();
        TAU / 3.0 - m.finish().signed_volume()
    };
    for n in [5_000usize, 20_000] {
        let (coarse, middle, fine) = (short(1e-2, n), short(2.5e-3, n), short(6.25e-4, n));
        assert!(
            coarse > 3.0 * middle && middle > 3.0 * fine && fine > 0.0,
            "{n} points: short by {coarse}, {middle}, {fine}"
        );
    }

    // A torus patch through the outer equator, where both curvatures
    // bend the same way.
    let (major, minor) = (3.0, 1.0);
    for tolerance in [1e-2, 2.5e-3] {
        let torus = Surface::torus(Transform::IDENTITY, major, minor)
            .unwrap()
            .with_chordal_tolerance(tolerance, 0.5, 1.0);
        for k in [1usize, 400] {
            let mut uv: Vec<[f64; 2]> = Vec::new();
            for (from, to) in [
                ([0.3, -0.9], [2.0, -0.9]),
                ([2.0, -0.9], [2.0, 0.9]),
                ([2.0, 0.9], [0.3, 0.9]),
                ([0.3, 0.9], [0.3, -0.9]),
            ] {
                for i in 0..k {
                    let t = i as f64 / k as f64;
                    uv.push([
                        from[0] + (to[0] - from[0]) * t,
                        from[1] + (to[1] - from[1]) * t,
                    ]);
                }
            }
            let m = parameter_loops_face(&torus, std::slice::from_ref(&uv));
            assert!(m.triangle_count() > 0);
            let pos = m.positions();
            let furthest = m
                .triangles()
                .iter()
                .flat_map(|t| probes(t.map(|i| pos[i as usize])))
                .map(|p| {
                    let ring = (p[0] * p[0] + p[1] * p[1]).sqrt() - major;
                    ((ring * ring + p[2] * p[2]).sqrt() - minor).abs()
                })
                .fold(0.0, f64::max);
            assert!(
                furthest <= 1.001 * tolerance,
                "tolerance {tolerance}, {k} points a side: mesh {furthest} off the torus"
            );
        }
    }
}

/// A band thinner than the sagitta of the edges along it, one side a
/// single edge and the other finely sampled, has triangles leaning off
/// the surface (up to 1 % too much area at the default steps). That
/// goes with the chord error: with a tolerance below the band's height
/// the area is the band's.
#[test]
fn thin_bands_converge_with_the_tolerance() {
    // (surface, v per unit of height, exact area of u0..u1 × v0..v1).
    let (u0, u1, v0) = (0.2, 1.7, 0.1);
    type Area = fn(f64, f64, f64, f64) -> f64;
    let cases: [(&str, Surface, f64, Area); 3] = [
        ("cylinder", cylinder(), 1.0, |u0, u1, v0, v1| {
            R * (u1 - u0) * (v1 - v0)
        }),
        (
            "sphere",
            Surface::sphere(Transform::IDENTITY, R).unwrap(),
            1.0 / R,
            |u0, u1, v0, v1| R * R * (u1 - u0) * (v1.sin() - v0.sin()),
        ),
        (
            "torus",
            Surface::torus(Transform::IDENTITY, R, 30.0).unwrap(),
            1.0 / 30.0,
            |u0, u1, v0, v1| 30.0 * (u1 - u0) * (R * (v1 - v0) + 30.0 * (v1.sin() - v0.sin())),
        ),
    ];
    for (name, surface, per_unit, exact) in &cases {
        // A band one unit tall on a surface of radius 100: the default
        // steps' sagitta is 0.21.
        let v1 = v0 + 1.0 * per_unit;
        for (bottom, top) in [(1usize, 30usize), (1, 200), (3, 200), (1, 5000)] {
            let mut uv: Vec<[f64; 2]> = Vec::new();
            for i in 0..bottom {
                uv.push([u0 + (u1 - u0) * i as f64 / bottom as f64, v0]);
            }
            uv.push([u1, v0]);
            for i in 0..top {
                uv.push([u1 - (u1 - u0) * i as f64 / top as f64, v1]);
            }
            uv.push([u0, v1]);
            let want = exact(u0, u1, v0, v1);
            let ratio = |surface: &Surface| -> f64 {
                let m = parameter_loops_face(surface, std::slice::from_ref(&uv));
                assert!(m.last_face().within_steps(), "{name} {bottom}/{top}");
                mesher_area(&m) / want
            };
            let case = format!("{name}, sides of {bottom} and {top} edges");
            let default = ratio(surface);
            assert!((0.99..=1.02).contains(&default), "{case}: {default}");
            // (A tolerance of 0.05 is a twentieth of the band's height.)
            for (tolerance, most) in [(0.05, 0.002), (0.0125, 0.0006)] {
                let fine = ratio(&surface.clone().with_chordal_tolerance(tolerance, 0.5, 0.0));
                assert!(
                    (fine - 1.0).abs() <= most,
                    "{case}: area ratio {fine} at tolerance {tolerance} ({default} by default)"
                );
            }
        }
    }
}

// ---------------------------------------------------------------------
// Cost per triangle, and bounding it
// ---------------------------------------------------------------------

/// Exact area of a polygon with straight edges in the parameters of a
/// sphere of radius `r`, or of a torus (`minor` given).
fn parameter_polygon_area(ring: &[[f64; 2]], r: f64, minor: Option<f64>) -> f64 {
    // Green's theorem with the area element's antiderivative in `v`.
    let mut sum = 0.0;
    for i in 0..ring.len() {
        let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
        let (du, dv) = (b[0] - a[0], b[1] - a[1]);
        // Mean of sin v along the edge.
        let sine = if dv.abs() > 1e-12 {
            (a[1].cos() - b[1].cos()) / dv
        } else {
            a[1].sin()
        };
        sum += du
            * match minor {
                None => r * r * sine,
                Some(minor) => minor * (r * 0.5 * (a[1] + b[1]) + minor * sine),
            };
    }
    sum.abs()
}

/// The comb of [`comb`] laid on a curved surface's parameters: teeth
/// `scale` times as tall, pointing along `v`, the whole 3 rad long.
fn parameter_comb(n: usize, scale: f64) -> Vec<[f64; 2]> {
    let m = n - 2;
    let mut ring: Vec<[f64; 2]> = (0..m)
        .map(|i| {
            let y = if i % 2 == 0 { 5.0 } else { 10.0 };
            [0.1 + 3.0 * i as f64 / (m - 1) as f64, 0.01 * (scale * y)]
        })
        .collect();
    ring.push([3.1, 0.01 * scale]);
    ring.push([0.1, 0.01 * scale]);
    ring.reverse();
    ring
}

/// A boundary with teeth is long without being coarse. Counted by its
/// length it passed for sparsely sampled, was triangulated as it stood
/// and bisected: a 1 000-point comb on a sphere or a torus came to
/// 19 000 triangles in 0.13 s (7 µs a triangle, most of it in re-pairing
/// slivers), a 10 000-point one to 185 000 with 21 % (sphere) and 81 %
/// (torus) too much area. They are swept now.
#[test]
fn toothed_boundaries_are_swept() {
    let sphere = Surface::sphere(Transform::IDENTITY, R).unwrap();
    let torus = Surface::torus(Transform::IDENTITY, R, 30.0).unwrap();
    for (name, surface, minor) in [("sphere", &sphere, None), ("torus", &torus, Some(30.0))] {
        // Teeth 0.05 rad (0.4 of a step) and 0.4 rad (3 steps) tall.
        for (teeth, scale) in [("short", 1.0), ("tall", 8.0)] {
            for n in [1_000usize, 10_000] {
                let ring = parameter_comb(n, scale);
                let m = parameter_loops_face(surface, std::slice::from_ref(&ring));
                let case = format!("{name}, {n}-point comb with {teeth} teeth");
                assert!(m.last_face().within_steps(), "{case}");
                let ratio = mesher_area(&m) / parameter_polygon_area(&ring, R, minor);
                assert!(
                    (0.995..=1.002).contains(&ratio),
                    "{case}: area ratio {ratio}"
                );
                let most = if scale > 1.0 { 12 * n } else { 2 * n };
                assert!(
                    m.triangle_count() <= most,
                    "{case}: {} triangles",
                    m.triangle_count()
                );
            }
        }
        // And at the cost of a smooth loop of as many points.
        let comb = parameter_comb(1_000, 1.0);
        let smooth = ring_about([1.6, 0.0], 0.6, 1_000, false);
        let time = |ring: &Vec<[f64; 2]>| {
            best_time(5, || {
                parameter_loops_face(surface, std::slice::from_ref(ring));
            })
        };
        let (toothed, plain) = (time(&comb), time(&smooth));
        assert!(
            toothed <= 12.0 * plain + 0.002,
            "{name}: comb {toothed:.5} s, smooth loop {plain:.5} s"
        );
    }
}

/// Spikes longer than a step are bisected, as they must be to follow
/// the surface: about 19 triangles a point for a star with spikes 4.6
/// steps long. The mesh is then re-paired and its triangles standing on
/// edge are mended; both used to stop on a large face (a million edge
/// flips; 131 072 triangles looked at), leaving a 10 000-point star
/// 0.6 % over on a cylinder, 0.9 % on a sphere and 3.6 % on a torus.
#[test]
fn large_spiked_faces_are_mended() {
    let n = 10_000;
    let star = star_about([1.2, 0.0], 1.0, n, false);
    let cyl = cylinder().with_param_steps(Some(TAU / 48.0), None);
    let flat: Vec<[f64; 2]> = star.iter().map(|p| [p[0] * R, p[1] * R]).collect();
    let (r, _, area) = cylinder_face(&cyl, std::slice::from_ref(&flat));
    r.unwrap();
    let ratio = area / ring_area(&flat);
    assert!(
        (0.999..=1.0005).contains(&ratio),
        "cylinder: area ratio {ratio}"
    );

    let sphere = Surface::sphere(Transform::IDENTITY, R).unwrap();
    let torus = Surface::torus(Transform::IDENTITY, R, 30.0).unwrap();
    for (name, surface, minor) in [("sphere", &sphere, None), ("torus", &torus, Some(30.0))] {
        let m = parameter_loops_face(surface, std::slice::from_ref(&star));
        assert!(m.last_face().within_steps(), "{name}");
        let ratio = mesher_area(&m) / parameter_polygon_area(&star, R, minor);
        assert!(
            (0.997..=1.006).contains(&ratio),
            "{name}: area ratio {ratio}"
        );
    }
}

/// What a face may cost is the caller's to bound: refinement stops at
/// `FaceLimits::max_triangles`, and `last_face` tells whether it got to
/// the surface's steps.
#[test]
fn a_face_is_refined_within_the_callers_limit() {
    let torus = Surface::torus(Transform::IDENTITY, R, 30.0).unwrap();
    let n = 10_000;
    let star = star_about([1.2, 0.0], 1.0, n, false);
    let mesh = |limits: Option<FaceLimits>| -> (FaceMesher, f64) {
        let mut m = FaceMesher::new();
        if let Some(limits) = limits {
            m.set_face_limits(limits);
        }
        let ids: Vec<u32> = star
            .iter()
            .map(|&p| m.add_vertex(torus.point_at(p)))
            .collect();
        let loops = [ids];
        let mut triangles = 0;
        let time = best_time(3, || {
            let start = m.triangle_count();
            m.add_surface_face(&torus, 1, &loops, true).unwrap();
            triangles = m.last_face().triangles();
            assert_eq!(m.triangle_count() - start, triangles);
            m.truncate(start);
        });
        m.add_surface_face(&torus, 1, &loops, true).unwrap();
        (m, time)
    };
    assert_eq!(FaceMesher::new().face_limits(), FaceLimits::new());
    assert_eq!(FaceLimits::default().max_triangles(), 200_000);
    let (whole, whole_time) = mesh(None);
    assert!(whole.last_face().within_steps());
    assert!(whole.last_face().triangles() > 15 * n);
    // A limit below what the face needs: it is meshed, over all its
    // boundary points, to a small multiple of the limit (or of the
    // boundary, when that is larger) at most.
    for limit in [0usize, 20_000, 50_000] {
        let (cut, time) = mesh(Some(FaceLimits::new().with_max_triangles(limit)));
        let report = cut.last_face();
        assert!(!report.within_steps(), "limit {limit}");
        assert!(report.triangles() >= n - 2, "limit {limit}: {report:?}");
        assert!(
            report.triangles() <= 8 * limit.max(n + n / 4) + 1024,
            "limit {limit}: {report:?}"
        );
        // And in less time than the whole refinement.
        assert!(
            time <= 0.8 * whole_time + 0.002,
            "limit {limit}: {time:.4} s, unlimited {whole_time:.4} s"
        );
    }
    // A limit above it changes nothing.
    let (roomy, _) = mesh(Some(FaceLimits::new().with_max_triangles(5_000_000)));
    assert_eq!(roomy.triangles(), whole.triangles());
    assert_eq!(roomy.last_face(), whole.last_face());

    // A face the default limit cuts short says so, and is whole under a
    // limit that fits it: 60 000 points of teeth three steps tall.
    let sphere = Surface::sphere(Transform::IDENTITY, R).unwrap();
    let comb = parameter_comb(60_000, 8.0);
    let want = parameter_polygon_area(&comb, R, None);
    let short = parameter_loops_face(&sphere, std::slice::from_ref(&comb));
    assert!(!short.last_face().within_steps());
    let mut m = FaceMesher::new();
    m.set_face_limits(FaceLimits::new().with_max_triangles(2_000_000));
    let ids: Vec<u32> = comb
        .iter()
        .map(|&p| m.add_vertex(sphere.point_at(p)))
        .collect();
    m.add_surface_face(&sphere, 1, &[ids], true).unwrap();
    assert!(m.last_face().within_steps(), "{:?}", m.last_face());
    let ratio = mesher_area(&m) / want;
    assert!((0.995..=1.002).contains(&ratio), "area ratio {ratio}");

    // Plane faces and refused faces report too.
    let mut m = FaceMesher::new();
    let ring = circle(&mut m, 12, 1.0, 0.0);
    m.add_planar_face(&ring, &[]).unwrap();
    assert_eq!(m.last_face().triangles(), 10);
    assert!(m.last_face().within_steps());
    assert!(m.add_planar_face(&ring[..2], &[]).is_err());
    assert_eq!(m.last_face().triangles(), 0);
    assert!(!m.last_face().within_steps());
}
