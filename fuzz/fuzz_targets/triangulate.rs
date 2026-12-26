//! Drive the polygon triangulator with hostile ring sets: points on a
//! coarse integer grid (so coincident points, collinear runs, rings
//! that touch, overlap or cross are the norm), split into an outer ring
//! and holes off the input bytes.
//!
//! Nothing may panic or run away. Integer coordinates make every check
//! exact:
//!
//! * the sweep-line triangulator either refuses the input or returns
//!   strictly counter-clockwise triangles over the input indices that
//!   meet edge to edge — no ring point strictly inside a triangle or
//!   inside a triangle edge;
//! * whenever the sweep accepts the input, the default entry point
//!   (constrained Delaunay first) accepts it too and covers exactly the
//!   same area.

#![no_main]

use libfuzzer_sys::fuzz_target;
use oxideav_ifc::kernel::{triangulate_polygon, triangulate_polygon_by_sweep};

type P = [i64; 2];

fn cross(a: P, b: P, c: P) -> i64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

fuzz_target!(|data: &[u8]| {
    if data.len() < 12 {
        return;
    }
    let (head, body) = data.split_at(6);
    let grid = [4i64, 8, 32, 256][(head[0] & 3) as usize];
    // A power-of-two scale and an offset keep the coordinates exact
    // while moving them away from the unit range.
    let shift = (head[0] >> 2) as i32 % 5 * 60 - 120;
    let offset = if head[0] & 0x80 != 0 { 1i64 << 20 } else { 0 };
    let points: Vec<P> = body
        .chunks_exact(2)
        .take(160)
        .map(|c| [c[0] as i64 % grid + offset, c[1] as i64 % grid - offset])
        .collect();
    // Ring sizes: the outer ring, then holes, off the header bytes.
    let mut rings: Vec<Vec<P>> = Vec::new();
    let mut rest = points.as_slice();
    for (k, &b) in head[1..].iter().enumerate() {
        let want = 3 + b as usize % if k == 0 { 48 } else { 8 };
        if rest.len() < want {
            break;
        }
        let (ring, tail) = rest.split_at(want);
        rings.push(ring.to_vec());
        rest = tail;
    }
    if rings.is_empty() {
        return;
    }
    let all: Vec<P> = rings.iter().flatten().copied().collect();
    // Points that carry an edge. A ring collapsed onto one point is no
    // geometry and may lie anywhere.
    let edged: Vec<P> = rings
        .iter()
        .filter(|ring| ring.iter().any(|&p| p != ring[0]))
        .flatten()
        .copied()
        .collect();
    let as_real = |ring: &Vec<P>| -> Vec<[f64; 2]> {
        ring.iter()
            .map(|p| [(p[0] as f64) * 2f64.powi(shift), (p[1] as f64) * 2f64.powi(shift)])
            .collect()
    };
    let outer = as_real(&rings[0]);
    let holes: Vec<Vec<[f64; 2]>> = rings[1..].iter().map(as_real).collect();

    let by_default = triangulate_polygon(&outer, &holes);
    let by_sweep = triangulate_polygon_by_sweep(&outer, &holes);

    let doubled_area = |tris: &[[u32; 3]]| -> i64 {
        tris.iter()
            .map(|t| {
                assert!(t.iter().all(|&v| (v as usize) < all.len()), "index out of range");
                cross(all[t[0] as usize], all[t[1] as usize], all[t[2] as usize])
            })
            .sum()
    };
    let default_area = by_default.as_ref().ok().map(|t| doubled_area(t));

    let Ok(tris) = by_sweep else {
        return;
    };
    for t in &tris {
        let (a, b, c) = (all[t[0] as usize], all[t[1] as usize], all[t[2] as usize]);
        assert!(cross(a, b, c) > 0, "clockwise or flat triangle");
        for &q in &edged {
            if q == a || q == b || q == c {
                continue;
            }
            let (ab, bc, ca) = (cross(a, b, q), cross(b, c, q), cross(c, a, q));
            assert!(
                ab < 0 || bc < 0 || ca < 0,
                "an input point lies inside a triangle or on its edge"
            );
        }
    }
    assert_eq!(
        default_area,
        Some(doubled_area(&tris)),
        "the default method disagrees with the sweep"
    );
});
