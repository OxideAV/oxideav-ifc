//! Synthetic planar loops for triangulation measurements and scaling
//! tests: shapes whose vertex count is a free parameter and whose
//! triangulation stresses a different part of the triangulator each.
//!
//! Every generator returns `(outer, holes)` with a counter-clockwise
//! outer ring, ready for `kernel::triangulate_polygon`. Shared by the
//! `triangulate_shapes` example and the integration tests.

use core::f64::consts::PI;

/// An outer ring and its hole rings.
pub type Loops = (Vec<[f64; 2]>, Vec<Vec<[f64; 2]>>);

/// The shape names [`shape`] understands.
pub const SHAPES: &[&str] = &[
    "comb",
    "square-comb",
    "spiral",
    "star",
    "near-collinear",
    "holes",
    "circle",
    "scribble",
];

/// A deterministic generator in `[0, 1)`.
pub struct Noise(pub u64);

impl Noise {
    pub fn next(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        ((self.0 >> 11) as f64) / ((1u64 << 53) as f64)
    }
}

/// Twice the signed area of a ring (shoelace sum).
pub fn ring_area(ring: &[[f64; 2]]) -> f64 {
    let n = ring.len();
    let mut s = 0.0;
    for i in 0..n {
        let (a, b) = (ring[i], ring[(i + 1) % n]);
        s += a[0] * b[1] - b[0] * a[1];
    }
    0.5 * s
}

/// The region's area: outer minus holes.
pub fn region_area(loops: &Loops) -> f64 {
    ring_area(&loops.0).abs() - loops.1.iter().map(|h| ring_area(h).abs()).sum::<f64>()
}

/// Total vertex count of a loop set.
pub fn vertex_count(loops: &Loops) -> usize {
    loops.0.len() + loops.1.iter().map(Vec::len).sum::<usize>()
}

/// A saw-tooth comb: a flat spine with about `n / 2` tall thin teeth
/// (tooth pitch 1, tooth height `n / 8 + 4`), so every tooth flank is a
/// long edge passing close to many other vertices.
pub fn comb(n: usize) -> Loops {
    let teeth = (n.max(5) - 2) / 2;
    let height = (n / 8 + 4) as f64;
    let mut outer = vec![[0.0, 0.0], [teeth as f64, 0.0]];
    for i in (0..teeth).rev() {
        outer.push([i as f64 + 0.5, height]);
        outer.push([i as f64, 1.0]);
    }
    // The last gullet coincides in x with the first spine vertex but is
    // above it, closing the ring up the left flank.
    (outer, Vec::new())
}

/// A comb with rectangular teeth (four vertices per tooth): long
/// collinear runs of tooth tops and gullets.
pub fn square_comb(n: usize) -> Loops {
    let teeth = (n.max(8) - 4) / 4;
    let height = (n / 16 + 4) as f64;
    let width = 2.0 * teeth as f64 + 1.0;
    let mut outer = vec![[0.0, 0.0], [width, 0.0], [width, 1.0]];
    for i in (0..teeth).rev() {
        let x = 2.0 * i as f64 + 1.0;
        outer.push([x + 1.0, 1.0]);
        outer.push([x + 1.0, height]);
        outer.push([x, height]);
        outer.push([x, 1.0]);
    }
    outer.push([0.0, 1.0]);
    // Drop the duplicate of the first gullet corner at (width, 1).
    outer.dedup();
    (outer, Vec::new())
}

/// A thick Archimedean spiral arm: out along one flank, back along the
/// other; twelve turns once there are vertices enough to round them
/// (48 a turn and flank), fewer below.
pub fn spiral(n: usize) -> Loops {
    let half = n.max(8) / 2;
    let turns = (half as f64 / 48.0).clamp(0.25, 12.0);
    let radius = |t: f64, inner: bool| 1.0 + t * turns + if inner { 0.0 } else { 0.5 };
    let mut outer = Vec::with_capacity(2 * half);
    for i in 0..half {
        let t = i as f64 / (half - 1) as f64;
        let (a, r) = (2.0 * PI * turns * t, radius(t, false));
        outer.push([r * a.cos(), r * a.sin()]);
    }
    for i in (0..half).rev() {
        let t = i as f64 / (half - 1) as f64;
        let (a, r) = (2.0 * PI * turns * t, radius(t, true));
        outer.push([r * a.cos(), r * a.sin()]);
    }
    if ring_area(&outer) < 0.0 {
        outer.reverse();
    }
    (outer, Vec::new())
}

/// A star: radii alternating between 1 and 0.4 around the centre.
pub fn star(n: usize) -> Loops {
    let n = n.max(6) & !1;
    let outer = (0..n)
        .map(|i| {
            let a = 2.0 * PI * i as f64 / n as f64;
            let r = if i % 2 == 0 { 1.0 } else { 0.4 };
            [r * a.cos(), r * a.sin()]
        })
        .collect();
    (outer, Vec::new())
}

/// A long sliver whose two flanks are almost straight: every corner is
/// within 1e-9 (relative) of collinear with its neighbours.
pub fn near_collinear(n: usize) -> Loops {
    let half = n.max(6) / 2;
    let mut noise = Noise(0x1234_5678_9ABC_DEF1);
    let mut outer = Vec::with_capacity(2 * half);
    for i in 0..half {
        outer.push([i as f64, 1e-9 * half as f64 * noise.next()]);
    }
    for i in (0..half).rev() {
        outer.push([i as f64, 1.0 + 1e-9 * half as f64 * noise.next()]);
    }
    (outer, Vec::new())
}

/// A square plate drilled with a `k × k` grid of small square holes
/// (`4 + 4·k²` vertices), holes wound clockwise.
pub fn holes(n: usize) -> Loops {
    let k = ((n.max(8) - 4) as f64 / 4.0).sqrt().floor().max(1.0) as usize;
    let side = k as f64;
    let outer = vec![[0.0, 0.0], [side, 0.0], [side, side], [0.0, side]];
    let mut rings = Vec::with_capacity(k * k);
    for j in 0..k {
        for i in 0..k {
            let (x, y) = (i as f64 + 0.3, j as f64 + 0.3);
            rings.push(vec![[x, y], [x, y + 0.4], [x + 0.4, y + 0.4], [x + 0.4, y]]);
        }
    }
    (outer, rings)
}

/// A regular polygon (the convex baseline; all points cocircular).
pub fn circle(n: usize) -> Loops {
    let n = n.max(3);
    let outer = (0..n)
        .map(|i| {
            let a = 2.0 * PI * i as f64 / n as f64;
            [a.cos(), a.sin()]
        })
        .collect();
    (outer, Vec::new())
}

/// A ring through random points: it crosses itself all over, so it
/// bounds no region — the triangulator has to refuse it (or return
/// something) promptly.
pub fn scribble(n: usize) -> Loops {
    let mut noise = Noise(0x0BAD_5EED_0BAD_5EED);
    let outer = (0..n.max(4))
        .map(|_| [noise.next(), noise.next()])
        .collect();
    (outer, Vec::new())
}

/// Generate the named shape with about `n` vertices.
pub fn shape(name: &str, n: usize) -> Option<Loops> {
    Some(match name {
        "comb" => comb(n),
        "square-comb" => square_comb(n),
        "spiral" => spiral(n),
        "star" => star(n),
        "near-collinear" => near_collinear(n),
        "holes" => holes(n),
        "circle" => circle(n),
        "scribble" => scribble(n),
        _ => return None,
    })
}
