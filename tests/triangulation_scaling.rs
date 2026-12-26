//! The polygon triangulator on generated loops of up to 200 000
//! vertices: combs, spirals, stars, near-collinear slivers, plates with
//! many holes. Each result must cover exactly the region with
//! `n − 2 + 2·holes` counter-clockwise triangles over the input
//! vertices — and arrive in `O(n log n)` time, which the sizes here
//! enforce by themselves (a quadratic method needs minutes for them in
//! an unoptimised build).

#[path = "../examples/support/loops.rs"]
#[allow(dead_code)]
mod loops;

use std::time::{Duration, Instant};

use oxideav_ifc::kernel::{FaceMesher, triangulate_polygon, triangulate_polygon_by_sweep};

/// Check one triangulation of `shape` against the region it must cover.
fn verify(name: &str, shape: &loops::Loops, tris: &[[u32; 3]]) {
    let all: Vec<[f64; 2]> = shape
        .0
        .iter()
        .chain(shape.1.iter().flatten())
        .copied()
        .collect();
    let n = all.len();
    assert_eq!(
        tris.len(),
        n - 2 + 2 * shape.1.len(),
        "{name} ({n} vertices): triangle count"
    );
    let mut got = 0.0;
    for t in tris {
        assert!(t.iter().all(|&v| (v as usize) < n), "{name}: index range");
        let (a, b, c) = (all[t[0] as usize], all[t[1] as usize], all[t[2] as usize]);
        let twice = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        assert!(twice > 0.0, "{name}: clockwise or flat triangle {t:?}");
        got += 0.5 * twice;
    }
    let want = loops::region_area(shape);
    assert!(
        (got - want).abs() <= 1e-9 * want,
        "{name} ({n} vertices): area {got} vs {want}"
    );
}

const SIMPLE_SHAPES: &[&str] = &[
    "comb",
    "square-comb",
    "spiral",
    "star",
    "near-collinear",
    "holes",
    "circle",
];

#[test]
fn generated_loops_triangulate_exactly() {
    for &name in SIMPLE_SHAPES {
        for n in [8, 9, 10, 17, 64, 1_000, 20_000] {
            let shape = loops::shape(name, n).unwrap();
            let tris = triangulate_polygon(&shape.0, &shape.1)
                .unwrap_or_else(|e| panic!("{name} {n}: {e:?}"));
            verify(name, &shape, &tris);
            let tris = triangulate_polygon_by_sweep(&shape.0, &shape.1)
                .unwrap_or_else(|e| panic!("{name} {n} by sweep: {e:?}"));
            verify(name, &shape, &tris);
        }
    }
}

/// Loose enough for an unoptimised build on a loaded machine, and still
/// far below what a quadratic method needs at these sizes.
const TIME_LIMIT: Duration = Duration::from_secs(60);

/// Two shapes the incremental Delaunay construction takes quadratic
/// time on (tens of seconds each at this size even when optimised), at
/// 200 000 vertices.
#[test]
fn large_loops_take_near_linear_time() {
    for name in ["comb", "star"] {
        let shape = loops::shape(name, 200_000).unwrap();
        let start = Instant::now();
        let tris = triangulate_polygon(&shape.0, &shape.1).unwrap();
        let elapsed = start.elapsed();
        verify(name, &shape, &tris);
        assert!(
            elapsed < TIME_LIMIT,
            "{name}: 200 000 vertices took {elapsed:?}"
        );
    }
}

/// A ring that crosses itself everywhere bounds nothing; at 100 000
/// points it must be refused promptly rather than ground through.
#[test]
fn large_self_crossing_ring_is_refused_promptly() {
    let shape = loops::scribble(100_000);
    let start = Instant::now();
    assert!(triangulate_polygon(&shape.0, &shape.1).is_err());
    assert!(triangulate_polygon_by_sweep(&shape.0, &shape.1).is_err());
    assert!(start.elapsed() < TIME_LIMIT);
}

/// The 3-D face entry point on a tilted 64 000-vertex comb with
/// off-plane noise: every triangle is over the loop's own vertex ids,
/// winds with the loop (its normal along the loop's Newell normal), and
/// the triangle areas add up to the loop's area.
#[test]
fn large_planar_face_keeps_vertex_ids_and_winding() {
    let (ring, _) = loops::comb(64_000);
    let n = ring.len();
    // An orthonormal frame tilted off every axis.
    let u = [2.0 / 3.0, 2.0 / 3.0, 1.0 / 3.0];
    let v = [-2.0 / 3.0, 1.0 / 3.0, 2.0 / 3.0];
    let w = [1.0 / 3.0, -2.0 / 3.0, 2.0 / 3.0];
    let mut noise = loops::Noise(42);
    let mut mesher = FaceMesher::new();
    // Ids are handed out in reverse so they differ from ring positions.
    let pts: Vec<[f64; 3]> = ring
        .iter()
        .map(|p| {
            let h = 1e-7 * (noise.next() - 0.5);
            [
                5.0 + p[0] * u[0] + p[1] * v[0] + h * w[0],
                -3.0 + p[0] * u[1] + p[1] * v[1] + h * w[1],
                7.0 + p[0] * u[2] + p[1] * v[2] + h * w[2],
            ]
        })
        .collect();
    let mut ids = vec![0u32; n];
    for i in (0..n).rev() {
        ids[i] = mesher.add_vertex(pts[i]);
    }
    let start = Instant::now();
    mesher.add_planar_face(&ids, &[]).unwrap();
    assert!(start.elapsed() < TIME_LIMIT);
    assert_eq!(mesher.triangle_count(), n - 2);
    // No vertex was added: the triangles are over the loop's ids.
    assert_eq!(mesher.vertex_count(), n);
    let positions = mesher.positions();
    let mut area = 0.0;
    for t in mesher.triangles() {
        assert!(t.iter().all(|&id| (id as usize) < n));
        let (a, b, c) = (
            positions[t[0] as usize],
            positions[t[1] as usize],
            positions[t[2] as usize],
        );
        let (e, f) = (
            [b[0] - a[0], b[1] - a[1], b[2] - a[2]],
            [c[0] - a[0], c[1] - a[1], c[2] - a[2]],
        );
        let cross = [
            e[1] * f[2] - e[2] * f[1],
            e[2] * f[0] - e[0] * f[2],
            e[0] * f[1] - e[1] * f[0],
        ];
        let along = cross[0] * w[0] + cross[1] * w[1] + cross[2] * w[2];
        assert!(along > 0.0, "triangle {t:?} winds against the loop");
        area += 0.5 * along;
    }
    let want = loops::ring_area(&ring);
    assert!(
        (area - want).abs() <= 1e-6 * want,
        "face area {area} vs {want}"
    );
}

/// Rings that touch: a hole meeting the outer ring at a vertex, inside
/// an edge and along an edge; two holes sharing a corner.
#[test]
fn touching_rings_triangulate() {
    let outer = vec![[0.0, 0.0], [4.0, 0.0], [4.0, 4.0], [0.0, 4.0]];
    // (name, holes, region area)
    type Case = (&'static str, Vec<Vec<[f64; 2]>>, f64);
    let cases: [Case; 4] = [
        (
            "hole at an outer vertex",
            vec![vec![[0.0, 0.0], [1.0, 2.0], [2.0, 1.0]]],
            14.5,
        ),
        (
            "hole vertex inside an outer edge",
            vec![vec![[2.0, 0.0], [1.0, 1.0], [3.0, 1.0]]],
            15.0,
        ),
        (
            "hole edge along an outer edge",
            vec![vec![[1.0, 0.0], [2.0, 1.0], [3.0, 0.0]]],
            15.0,
        ),
        (
            "two holes sharing a corner",
            vec![
                vec![[1.0, 1.0], [1.0, 2.0], [2.0, 2.0], [2.0, 1.0]],
                vec![[2.0, 2.0], [2.0, 3.0], [3.0, 3.0], [3.0, 2.0]],
            ],
            14.0,
        ),
    ];
    for (name, holes, want) in cases {
        let all: Vec<[f64; 2]> = outer
            .iter()
            .chain(holes.iter().flatten())
            .copied()
            .collect();
        for (method, result) in [
            ("default", triangulate_polygon(&outer, &holes)),
            ("sweep", triangulate_polygon_by_sweep(&outer, &holes)),
        ] {
            let tris = result.unwrap_or_else(|e| panic!("{name} ({method}): {e:?}"));
            let mut got = 0.0;
            for t in &tris {
                let (a, b, c) = (all[t[0] as usize], all[t[1] as usize], all[t[2] as usize]);
                let twice = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
                assert!(twice > 0.0, "{name} ({method}): triangle {t:?}");
                got += 0.5 * twice;
            }
            assert!(
                (got - want).abs() < 1e-9,
                "{name} ({method}): area {got} vs {want}"
            );
        }
    }
}
