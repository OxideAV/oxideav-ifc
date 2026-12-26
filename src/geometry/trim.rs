//! Parameter-space trimming of curved faces.
//!
//! An `IfcAdvancedFace` on a curved surface is the region of that
//! surface bounded by its edge loops (face-orientation digest §2:
//! the outer bound runs counter-clockwise about the outward normal,
//! holes clockwise; `IfcFaceSurface.SameSense` relates the outward
//! normal to the surface's own). The loops are given as 3-D edge
//! curves, so the face is meshed by
//!
//! 1. inverting every loop vertex into the surface's `(u, v)`
//!    parameters, unwrapping periodic parameters continuously along
//!    the loop (a loop may wind around a cylinder), and orienting the
//!    loops so the face region lies on their **left** in `(u, v)`
//!    (reversing them when `SameSense` is FALSE, because the outward
//!    normal is then `−(∂S/∂u × ∂S/∂v)`);
//! 2. clipping the loops (and, for periodic parameters, their period-
//!    shifted copies) to one fundamental rectangle of the parameter
//!    domain — chains that enter and leave the rectangle are joined by
//!    walking its perimeter counter-clockwise, which introduces the
//!    seam / pole edges the region needs; loops entirely inside stay
//!    whole (counter-clockwise ones are outer boundaries, clockwise
//!    ones holes of the piece containing them);
//! 3. triangulating every resulting polygon-with-holes over its own
//!    vertices, then refining the triangles by midpoint subdivision
//!    until no edge spans more than the surface's parameter step. Every
//!    new vertex is the surface point at its parameters; one on a
//!    boundary chord is a *chord point*, which the neighbouring face
//!    sharing that chord uses too (a chord along a straight parameter
//!    line keeps its plain interpolated points). Every inserted
//!    midpoint is recorded so the final pass re-splits any triangle
//!    edge a neighbour subdivided (no T-junctions inside the face). A
//!    boundary sampled much more finely than the steps is triangulated
//!    by a sweep along a curved parameter instead (see `mesh_piece`),
//!    and triangles left standing on edge to the surface are mended;
//! 4. welding the new vertices by parameter (period images and pole
//!    points collapse to one mesh vertex) and registering the chord
//!    points with the Brep so a later pass can split the *other* face's
//!    triangles along the same chords ([`repair_t_junctions`]).
//!
//! Every step costs time in proportion to the boundary (times a
//! logarithm), whether the loops bound a region or not: a loop that
//! crosses itself, a hole outside the outer loop, loops that wander
//! over many periods are refused at the cost of a valid face of the
//! same size. What bounds a region is decided on areas in parameter
//! space, as for plane faces: each piece's triangles must add up to its
//! outer boundary's area minus its holes', and several pieces filled
//! together (even-odd) to the sum of the pieces (`pieces_are_apart`) —
//! so no part of the surface is claimed twice. The chains the seams cut
//! the loops into must take turns leaving and entering the fundamental
//! rectangle. Refinement (step 3) costs time by the triangle on top,
//! up to `VertexPool::face_triangles` for a face.
//!
//! The result is a closed, consistently oriented mesh when the input
//! Brep is; a face whose loops are inconsistently oriented (a file
//! with a wrong `SameSense` / `Orientation`) is retried with the
//! opposite orientation, since an empty or negative region cannot be
//! what the author meant.

use super::surfaces::{ParamSurface, Uv};
use super::{GeometryError, ProfileArea, VertexPool, triangulate_profile};
use std::collections::HashMap;

/// One loop vertex handed to the trimmer: its mesh vertex and world
/// position (its loop neighbours — the chords it belongs to — follow
/// from the loop order).
#[derive(Debug, Clone, Copy)]
pub(super) struct LoopVertex {
    pub(super) id: u32,
    pub(super) p: [f64; 3],
}

/// A vertex of a clipped parameter-space polygon.
#[derive(Debug, Clone, Copy)]
enum PVert {
    /// A loop vertex: mesh id plus its loop neighbours.
    Loop {
        id: u32,
        uv: Uv,
        prev: u32,
        next: u32,
    },
    /// A point on the chord `a → b` (mesh ids, `a < b`) at fraction `t`;
    /// `ends` are the parameters of the chord's two ends (those of `a`
    /// first) on the parameter line through this point.
    Cross {
        a: u32,
        b: u32,
        t: f64,
        uv: Uv,
        ends: (Uv, Uv),
    },
    /// A point defined by its parameters only (rectangle corners,
    /// subdivision midpoints).
    Grid { uv: Uv },
}

impl PVert {
    fn uv(&self) -> Uv {
        match *self {
            PVert::Loop { uv, .. } | PVert::Cross { uv, .. } | PVert::Grid { uv } => uv,
        }
    }
}

/// One loop in parameter space: its vertices plus the shift its first
/// vertex takes when the loop closes (non-zero when the loop winds
/// around a periodic direction — the closing edge then runs to the
/// period image of the first vertex, not back across the domain).
#[derive(Debug, Clone)]
struct ULoop {
    verts: Vec<PVert>,
    wrap: Uv,
}

impl ULoop {
    /// Edge `i` of the polygon as `(p, q)`, shifted; the closing edge
    /// ends on the wrapped image of the first vertex.
    fn edge(&self, i: usize, shift: Uv) -> (PVert, PVert) {
        let n = self.verts.len();
        let p = shift_vert(&self.verts[i], shift);
        let q = if i + 1 < n {
            shift_vert(&self.verts[i + 1], shift)
        } else {
            shift_vert(
                &self.verts[0],
                [shift[0] + self.wrap[0], shift[1] + self.wrap[1]],
            )
        };
        (p, q)
    }

    fn winds(&self) -> bool {
        self.wrap[0] != 0.0 || self.wrap[1] != 0.0
    }

    /// Reverse the traversal direction, re-unwrapping the parameters
    /// continuously in the new order (vertex 0 stays first).
    fn reverse(&mut self, period_u: Option<f64>, period_v: Option<f64>) {
        let n = self.verts.len();
        self.verts[1..].reverse();
        for v in self.verts.iter_mut() {
            if let PVert::Loop { prev, next, .. } = v {
                core::mem::swap(prev, next);
            }
        }
        let mut prev = self.verts[0].uv();
        for v in self.verts.iter_mut().skip(1) {
            let mut uv = v.uv();
            if let Some(p) = period_u {
                uv[0] = unwrap_near(uv[0], prev[0], p);
            }
            if let Some(p) = period_v {
                uv[1] = unwrap_near(uv[1], prev[1], p);
            }
            set_uv(v, uv);
            prev = uv;
        }
        let (f, l) = (self.verts[0].uv(), self.verts[n - 1].uv());
        self.wrap = [
            period_u.map_or(0.0, |p| unwrap_near(f[0], l[0], p) - f[0]),
            period_v.map_or(0.0, |p| unwrap_near(f[1], l[1], p) - f[1]),
        ];
    }

    /// Parameter bounding box including the wrapped closing point.
    fn bbox(&self) -> (Uv, Uv) {
        let mut lo = [f64::INFINITY; 2];
        let mut hi = [f64::NEG_INFINITY; 2];
        let first = self.verts[0].uv();
        for uv in self.verts.iter().map(PVert::uv).chain(core::iter::once([
            first[0] + self.wrap[0],
            first[1] + self.wrap[1],
        ])) {
            for k in 0..2 {
                lo[k] = lo[k].min(uv[k]);
                hi[k] = hi[k].max(uv[k]);
            }
        }
        (lo, hi)
    }
}

fn set_uv(v: &mut PVert, new: Uv) {
    match v {
        PVert::Loop { uv, .. } | PVert::Cross { uv, .. } | PVert::Grid { uv } => *uv = new,
    }
}

fn shift_vert(v: &PVert, shift: Uv) -> PVert {
    let s = |uv: Uv| [uv[0] + shift[0], uv[1] + shift[1]];
    match *v {
        PVert::Loop { id, uv, prev, next } => PVert::Loop {
            id,
            uv: s(uv),
            prev,
            next,
        },
        PVert::Cross { a, b, t, uv, ends } => PVert::Cross {
            a,
            b,
            t,
            uv: s(uv),
            ends: (s(ends.0), s(ends.1)),
        },
        PVert::Grid { uv } => PVert::Grid { uv: s(uv) },
    }
}

/// A closed region piece in the fundamental rectangle.
struct Piece {
    outer: Vec<PVert>,
    holes: Vec<Vec<PVert>>,
}

/// The parameter rectangle the loops are clipped to.
#[derive(Debug, Clone, Copy)]
struct Rect {
    u0: f64,
    u1: f64,
    v0: f64,
    v1: f64,
}

/// Largest number of triangles refinement may bring one face to unless
/// the caller says otherwise (`VertexPool::face_triangles`): all the
/// pieces the seams cut it into together; a boundary with more points
/// than this still gets its triangles, unrefined.
pub(super) const DEFAULT_FACE_TRIANGLES: usize = 200_000;

/// Largest number of subdivision rounds.
const MAX_REFINE_ROUNDS: usize = 16;

/// Mesh a curved face into `triangles` against the shared `pool`.
/// `loops[0]` is the outer bound; every loop is already in its
/// effective direction (`IfcFaceBound.Orientation` applied) and
/// `same_sense` is the face's `IfcFaceSurface.SameSense`.
pub(super) fn tessellate_curved_face(
    surface: &ParamSurface,
    steps: (Option<f64>, Option<f64>),
    surface_key: u64,
    loops: &[Vec<LoopVertex>],
    same_sense: bool,
    pool: &mut VertexPool,
    triangles: &mut Vec<[u32; 3]>,
) -> Result<(), GeometryError> {
    let uv_loops = parameter_loops(surface, loops, same_sense)?;
    // An outer loop spanning a whole period has edges on the seam; the
    // fundamental rectangle is then centred on it instead.
    let spans = |k: usize, period: Option<f64>| -> bool {
        match (period, uv_loops.first()) {
            (Some(p), Some(l)) => {
                let (lo, hi) = l.bbox();
                hi[k] - lo[k] >= p * (1.0 - 1e-9)
            }
            _ => false,
        }
    };
    let centre_seam = [spans(0, surface.period_u()), spans(1, surface.period_v())];
    mesh_parameter_loops(
        surface,
        steps,
        surface_key,
        uv_loops,
        same_sense,
        SeamPlacement {
            centre: centre_seam,
            ..SeamPlacement::default()
        },
        pool,
        triangles,
    )
}

/// Mesh a face covering a whole closed surface — a sphere (periodic in
/// `u`, closed by its poles in `v`) or a torus (periodic in both) —
/// minus the given hole loops (each in its effective direction, the
/// face on its left about the outward normal). The surface's own
/// parameter extent is the outer boundary: the seams are placed clear
/// of the holes, the two seam sides weld by parameter and a pole row
/// collapses to one vertex.
pub(super) fn tessellate_closed_surface_face(
    surface: &ParamSurface,
    steps: (Option<f64>, Option<f64>),
    surface_key: u64,
    holes: &[Vec<LoopVertex>],
    same_sense: bool,
    pool: &mut VertexPool,
    triangles: &mut Vec<[u32; 3]>,
) -> Result<(), GeometryError> {
    // Closed means: every parameter direction is periodic or runs
    // between two fixed ends of a periodic partner (the sphere's poles).
    let (period_u, period_v) = (surface.period_u(), surface.period_v());
    let closed = period_u.is_some() && (period_v.is_some() || surface.pole_bounded_v());
    if !closed {
        return Err(GeometryError::BadCoordinates);
    }
    let uv_loops = parameter_loops(surface, holes, same_sense)?;
    let anchor = [
        period_u.and_then(|p| widest_free_band(&uv_loops, 0, p)),
        period_v.and_then(|p| widest_free_band(&uv_loops, 1, p)),
    ];
    mesh_parameter_loops(
        surface,
        steps,
        surface_key,
        uv_loops,
        same_sense,
        SeamPlacement {
            centre: [false, false],
            anchor,
            whole_domain: true,
        },
        pool,
        triangles,
    )
}

/// Mesh a region of `surface` bounded by loops given directly in its
/// parameter space (`IfcCurveBoundedSurface` with p-curve boundaries):
/// the outer loop counter-clockwise, holes clockwise, the region on
/// every loop's left; the sheet's normal is `∂S/∂u × ∂S/∂v`.
///
/// Parameter loops are taken as authored — a p-curve is *the* curve in
/// parameter space, so no unwrapping is applied — except that a loop
/// whose last vertex is the period image of its first (a boundary that
/// winds around a periodic direction and closes through the seam) drops
/// that vertex and records the winding as its closing shift. Loop
/// vertices are evaluated on the surface and welded by parameter with
/// the grid vertices of the refinement, so period images and poles are
/// single mesh vertices.
pub(super) fn tessellate_parameter_face(
    surface: &ParamSurface,
    steps: (Option<f64>, Option<f64>),
    surface_key: u64,
    loops: &[Vec<Uv>],
    whole_domain: bool,
    pool: &mut VertexPool,
    triangles: &mut Vec<[u32; 3]>,
) -> Result<(), GeometryError> {
    let (period_u, period_v) = (surface.period_u(), surface.period_v());
    let mut uv_loops: Vec<ULoop> = Vec::with_capacity(loops.len());
    for l in loops {
        // Drop consecutive duplicates (exact parameter repeats).
        let mut pts: Vec<Uv> = Vec::with_capacity(l.len());
        for &uv in l {
            if !uv.iter().all(|c| c.is_finite()) {
                return Err(GeometryError::BadCoordinate);
            }
            if pts.last().is_some_and(|p: &Uv| p == &uv) {
                continue;
            }
            pts.push(uv);
        }
        // A closing vertex equal to the first (raw or as a period
        // image) is implied by the loop; its shift is the winding.
        let mut wrap: Uv = [0.0, 0.0];
        if pts.len() > 1 {
            let (f, l) = (pts[0], pts[pts.len() - 1]);
            let same = |a: f64, b: f64, period: Option<f64>| match period {
                Some(p) => ((a - b) / p - ((a - b) / p).round()).abs() < 1e-9,
                None => (a - b).abs() <= 1e-12 * a.abs().max(b.abs()).max(1.0),
            };
            if same(f[0], l[0], period_u) && same(f[1], l[1], period_v) {
                wrap = [l[0] - f[0], l[1] - f[1]];
                pts.pop();
            }
        }
        let n = pts.len();
        if n < 3 && (n < 2 || (wrap[0] == 0.0 && wrap[1] == 0.0)) {
            return Err(GeometryError::BadProfile);
        }
        // Pool vertices welded by parameter (shared with the grid
        // vertices `mesh_piece` later evaluates).
        let ids: Vec<u32> = pts
            .iter()
            .map(|&uv| {
                let (ku, kv) = surface.weld_key(uv);
                let key = (surface_key, ku, kv);
                match pool.param_weld.get(&key) {
                    Some(&id) => id,
                    None => {
                        let id = pool.push_raw(surface.eval(uv));
                        pool.param_weld.insert(key, id);
                        id
                    }
                }
            })
            .collect();
        // No chords: a lone sheet shares no edge with a neighbouring
        // face, so points inserted on a loop edge are evaluated on the
        // surface (and weld by parameter) instead of being interpolated
        // on the 3-D chord — which also keeps a loop edge running
        // between two parameter images of one welded vertex (a seam)
        // from collapsing.
        let verts: Vec<PVert> = (0..n)
            .map(|i| PVert::Loop {
                id: ids[i],
                uv: pts[i],
                prev: ids[i],
                next: ids[i],
            })
            .collect();
        uv_loops.push(ULoop { verts, wrap });
    }
    // An outer loop spanning a whole period has edges on the seam;
    // the fundamental rectangle is then centred on it instead.
    let spans = |k: usize, period: Option<f64>| -> bool {
        match (period, uv_loops.first()) {
            (Some(p), Some(l)) => {
                let (lo, hi) = l.bbox();
                hi[k] - lo[k] >= p * (1.0 - 1e-9)
            }
            _ => false,
        }
    };
    let (seam, anchor) = if whole_domain {
        // No outer loop: every loop is a hole in the closed surface.
        // The seam of each periodic direction goes through the middle
        // of the widest parameter band no hole reaches, so a hole that
        // does not wind is never cut and no hole edge lies on a seam.
        (
            [false, false],
            [
                period_u.and_then(|p| widest_free_band(&uv_loops, 0, p)),
                period_v.and_then(|p| widest_free_band(&uv_loops, 1, p)),
            ],
        )
    } else {
        ([spans(0, period_u), spans(1, period_v)], [None, None])
    };
    mesh_parameter_loops(
        surface,
        steps,
        surface_key,
        uv_loops,
        true,
        SeamPlacement {
            centre: seam,
            anchor,
            whole_domain,
        },
        pool,
        triangles,
    )
}

/// Where the fundamental rectangle's seams go.
#[derive(Debug, Clone, Copy, Default)]
struct SeamPlacement {
    /// Shift the seam half a period off the outer loop's lowest
    /// parameter (the loop spans the whole period).
    centre: [bool; 2],
    /// An explicit seam position per periodic direction.
    anchor: [Option<f64>; 2],
    /// The loops are holes in a surface closed in both parameters: with
    /// no loop at all the whole rectangle is the region.
    whole_domain: bool,
}

/// The middle of the widest band of parameter `k` (modulo `period`) that
/// no loop's bounding interval covers; `None` when the loops cover the
/// whole period (some loop winds around this direction).
fn widest_free_band(loops: &[ULoop], k: usize, period: f64) -> Option<f64> {
    let mut spans: Vec<(f64, f64)> = Vec::with_capacity(loops.len());
    for l in loops {
        let (lo, hi) = l.bbox();
        let len = hi[k] - lo[k];
        if len >= period || len.is_nan() {
            return None;
        }
        let start = lo[k].rem_euclid(period);
        spans.push((start, start + len));
    }
    if spans.is_empty() {
        return Some(0.0);
    }
    spans.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(core::cmp::Ordering::Equal));
    // Sweep the sorted intervals once around the period; the band from
    // the furthest covered point back to the first start closes the turn.
    let mut covered = spans[0].1;
    let mut best: (f64, f64) = (0.0, 0.0);
    for &(start, end) in &spans[1..] {
        if start - covered > best.1 {
            best = (covered, start - covered);
        }
        covered = covered.max(end);
    }
    let closing = spans[0].0 + period - covered;
    if closing > best.1 {
        best = (covered, closing);
    }
    (best.1 > 1e-9 * period).then_some(best.0 + 0.5 * best.1)
}

/// Orient, clip to the fundamental rectangle, and mesh the parameter
/// loops; retried with the opposite orientation when the region comes
/// out empty (inconsistent flags in the file).
#[allow(clippy::too_many_arguments)]
fn mesh_parameter_loops(
    surface: &ParamSurface,
    steps: (Option<f64>, Option<f64>),
    surface_key: u64,
    uv_loops: Vec<ULoop>,
    same_sense: bool,
    seam: SeamPlacement,
    pool: &mut VertexPool,
    triangles: &mut Vec<[u32; 3]>,
) -> Result<(), GeometryError> {
    for attempt in 0..2 {
        let reversed = (!same_sense) ^ (attempt == 1);
        let mut oriented: Vec<ULoop> = uv_loops.clone();
        if reversed {
            for l in &mut oriented {
                l.reverse(surface.period_u(), surface.period_v());
            }
        }
        let rect = fundamental_rect(surface, &oriented, &seam);
        // The sides of the rectangle that are the loops' own range: the
        // surface neither repeats nor ends there.
        let open = [
            surface.period_u().is_none() && surface.u_extent().is_none(),
            surface.period_v().is_none() && surface.v_extent().is_none(),
        ];
        let mut pieces = clip_to_rect(
            &oriented,
            &rect,
            surface.period_u(),
            surface.period_v(),
            open,
        );
        if pieces.is_empty() && oriented.is_empty() && seam.whole_domain {
            // A closed surface with no boundary at all.
            pieces.push(Piece {
                outer: (0..4)
                    .map(|c| PVert::Grid {
                        uv: perimeter_point(&rect, c as f64),
                    })
                    .collect(),
                holes: Vec::new(),
            });
        }
        // Net region area: outer pieces minus their holes.
        let area: f64 = pieces
            .iter()
            .map(|p| signed_area(&p.outer) + p.holes.iter().map(|h| signed_area(h)).sum::<f64>())
            .sum();
        if pieces.is_empty() || area <= 0.0 {
            continue;
        }
        let mut out: Vec<[u32; 3]> = Vec::new();
        let mut failed = false;
        let mut cut_short = false;
        for piece in &pieces {
            // What the pieces before this one left of the face's
            // triangle allowance.
            let allowance = pool.face_triangles.saturating_sub(out.len());
            match mesh_piece(
                surface,
                steps,
                surface_key,
                piece,
                reversed,
                allowance,
                pool,
                &mut out,
            ) {
                Ok(within_steps) => cut_short |= !within_steps,
                Err(_) => {
                    failed = true;
                    break;
                }
            }
        }
        if failed || out.is_empty() {
            continue;
        }
        triangles.extend(out);
        pool.face_cut_short = cut_short;
        return Ok(());
    }
    Err(GeometryError::BadCoordinates)
}

/// Invert the loops into parameter space with continuous unwrapping;
/// pole vertices (degenerate `u`) are doubled so the boundary follows
/// the pole line between their neighbours' `u` values.
fn parameter_loops(
    surface: &ParamSurface,
    loops: &[Vec<LoopVertex>],
    same_sense: bool,
) -> Result<Vec<ULoop>, GeometryError> {
    let period_u = surface.period_u();
    let period_v = surface.period_v();
    let mut out = Vec::with_capacity(loops.len());
    for l in loops {
        let n = l.len();
        if n < 3 {
            return Err(GeometryError::BadCoordinates);
        }
        // Raw inversions.
        let raw: Vec<(Uv, bool)> = l.iter().map(|v| surface.inverse(v.p)).collect();
        // Unwrap continuously, starting from the first non-degenerate
        // vertex; degenerate ones take the running u. A loop through a
        // pole starts right after it instead: crossing the pole changes
        // u freely, so the jump is placed there and the loop does not
        // wind in u (otherwise a sector spanning half a period or more
        // reads as winding around the axis).
        let mut uv: Vec<Uv> = Vec::with_capacity(n);
        let through_pole = raw.iter().position(|(_, d)| *d);
        let start = match through_pole {
            Some(d) => (1..=n)
                .map(|k| (d + k) % n)
                .find(|&i| !raw[i].1)
                .unwrap_or(0),
            None => raw.iter().position(|(_, d)| !d).unwrap_or(0),
        };
        let mut last: Option<Uv> = None;
        for k in 0..n {
            let i = (start + k) % n;
            let (mut p, degenerate) = raw[i];
            if let Some(prev) = last {
                if degenerate {
                    p[0] = prev[0];
                } else if let Some(pu) = period_u {
                    p[0] = unwrap_near(p[0], prev[0], pu);
                }
                if let Some(pv) = period_v {
                    p[1] = unwrap_near(p[1], prev[1], pv);
                }
            }
            uv.push(p);
            last = Some(p);
        }
        // The closing shift: where the first vertex's image lands when
        // the loop comes back around (a multiple of the period).
        let first = uv[0];
        let last_uv = uv[n - 1];
        let wrap = [
            period_u.map_or(0.0, |p| unwrap_near(first[0], last_uv[0], p) - first[0]),
            period_v.map_or(0.0, |p| unwrap_near(first[1], last_uv[1], p) - first[1]),
        ];
        // Rotate back to the loop's own vertex order.
        uv.rotate_right(start);
        let mut wrap = if start == 0 {
            wrap
        } else {
            // The unwrapping started mid-loop; recompute the closing
            // shift in the loop's own order.
            let (f, l) = (uv[0], uv[n - 1]);
            [
                period_u.map_or(0.0, |p| unwrap_near(f[0], l[0], p) - f[0]),
                period_v.map_or(0.0, |p| unwrap_near(f[1], l[1], p) - f[1]),
            ]
        };
        if through_pole.is_some() {
            // The free u jump sits at the pole (just before `start`), so
            // the loop closes without a u shift.
            wrap[0] = 0.0;
        }
        // A loop running pole to pole and back along one seam (a sphere
        // or spindle torus bounded only by its seam meridian) unwraps to
        // a zero-area polygon: its return run lies one period further
        // on, the jumps happening at the poles.
        if let Some(p) = period_u {
            let poles: Vec<usize> = (0..n).filter(|&i| raw[i].1).collect();
            if poles.len() >= 2 {
                let mut area2 = 0.0;
                let (mut vlo, mut vhi) = (f64::INFINITY, f64::NEG_INFINITY);
                for i in 0..n {
                    let (a, b) = (uv[i], uv[(i + 1) % n]);
                    area2 += a[0] * b[1] - b[0] * a[1];
                    vlo = vlo.min(a[1]);
                    vhi = vhi.max(a[1]);
                }
                if area2.abs() <= 1e-9 * p * (vhi - vlo).max(1e-300) {
                    // Shift the run between the first two poles by one
                    // period, towards the side that leaves the face on
                    // the loop's left (right when the face normal opposes
                    // the surface's): with v decreasing along the run, the
                    // face lies at larger u, so the run moves down.
                    let (d1, d2) = (poles[0], poles[1]);
                    if d2 > d1 + 1 {
                        let dv = uv[d2 - 1][1] - uv[d1 + 1][1];
                        let down = (dv < 0.0) == same_sense;
                        let shift = if down { -p } else { p };
                        for q in uv.iter_mut().take(d2).skip(d1 + 1) {
                            q[0] += shift;
                        }
                    }
                }
            }
        }
        let mut verts: Vec<PVert> = Vec::with_capacity(n + 2);
        for i in 0..n {
            let prev = l[(i + n - 1) % n].id;
            let next = l[(i + 1) % n].id;
            let id = l[i].id;
            if raw[i].1 {
                // Pole: one copy at the previous vertex's u, one at the
                // next vertex's u.
                let u_prev = uv[(i + n - 1) % n][0];
                let u_next = uv[(i + 1) % n][0];
                // The first copy only borders the incoming edge, the
                // second only the outgoing one (between them the boundary
                // runs along the pole line, which is no chord).
                verts.push(PVert::Loop {
                    id,
                    uv: [u_prev, uv[i][1]],
                    prev,
                    next: id,
                });
                verts.push(PVert::Loop {
                    id,
                    uv: [u_next, uv[i][1]],
                    prev: id,
                    next,
                });
            } else {
                verts.push(PVert::Loop {
                    id,
                    uv: uv[i],
                    prev,
                    next,
                });
            }
        }
        out.push(ULoop { verts, wrap });
    }
    Ok(out)
}

/// The image of `x` under period shifts closest to `reference`.
fn unwrap_near(x: f64, reference: f64, period: f64) -> f64 {
    let k = ((reference - x) / period).round();
    x + k * period
}

/// The rectangle the loops are clipped to: one period in a periodic
/// direction, the surface's fixed extent otherwise, or the loops' own
/// range (a cylinder's height is whatever the loops span).
fn fundamental_rect(surface: &ParamSurface, loops: &[ULoop], seam: &SeamPlacement) -> Rect {
    let centre_seam = seam.centre;
    let mut lo = [f64::INFINITY; 2];
    let mut hi = [f64::NEG_INFINITY; 2];
    for l in loops {
        let (llo, lhi) = l.bbox();
        for k in 0..2 {
            lo[k] = lo[k].min(llo[k]);
            hi[k] = hi[k].max(lhi[k]);
        }
    }
    let (u0, u1) = match (surface.period_u(), surface.u_extent()) {
        (Some(p), _) => {
            // Anchor the seam at the outer loop's lowest u so a loop
            // that does not wind is not cut at all — or half a period
            // away when the outer loop spans the whole period (its
            // edges would otherwise lie on the seam itself).
            let a = match seam.anchor[0] {
                Some(a) => a,
                None => {
                    let a = loops.first().map_or(0.0, |l| l.bbox().0[0]);
                    if centre_seam[0] { a - 0.5 * p } else { a }
                }
            };
            (a, a + p)
        }
        (None, Some(e)) => e,
        (None, None) => (lo[0], hi[0]),
    };
    let (v0, v1) = match (surface.period_v(), surface.v_extent()) {
        (Some(p), _) => {
            let a = match seam.anchor[1] {
                Some(a) => a,
                None => {
                    let a = loops.first().map_or(0.0, |l| l.bbox().0[1]);
                    if centre_seam[1] { a - 0.5 * p } else { a }
                }
            };
            (a, a + p)
        }
        (None, Some(e)) => e,
        (None, None) => surface.loop_v_range(lo[1], hi[1]),
    };
    // Guard against a flat range (a loop lying entirely on one line).
    let pad = |a: f64, b: f64| {
        if b - a <= 0.0 {
            (a - 1.0, b + 1.0)
        } else {
            (a, b)
        }
    };
    let (u0, u1) = pad(u0, u1);
    let (v0, v1) = pad(v0, v1);
    Rect { u0, u1, v0, v1 }
}

/// Signed area (shoelace) of a parameter polygon.
fn signed_area(poly: &[PVert]) -> f64 {
    let mut s = 0.0;
    for i in 0..poly.len() {
        let a = poly[i].uv();
        let b = poly[(i + 1) % poly.len()].uv();
        s += a[0] * b[1] - b[0] * a[1];
    }
    0.5 * s
}

/// Ray-casting point-in-polygon in parameter space.
fn point_in_polygon(p: Uv, poly: &[PVert]) -> bool {
    let mut inside = false;
    let n = poly.len();
    for i in 0..n {
        let a = poly[i].uv();
        let b = poly[(i + 1) % n].uv();
        if (a[1] > p[1]) != (b[1] > p[1]) {
            let x = a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]);
            if p[0] < x {
                inside = !inside;
            }
        }
    }
    inside
}

/// One run of loop vertices inside the rectangle, entering at its
/// first vertex and leaving at its last (both on the perimeter).
struct Chain {
    verts: Vec<PVert>,
    t_in: f64,
    t_out: f64,
    /// Whether the chain's first / last vertex lies on the perimeter
    /// (a winding loop copy may start or end at an interior vertex;
    /// such chains are joined with their continuation from the
    /// neighbouring copy before the perimeter walk).
    closed_start: bool,
    closed_end: bool,
}

/// Clip the oriented loops (region on the left) to `rect`, joining
/// perimeter-crossing chains along the perimeter, and assemble the
/// pieces with their holes.
fn clip_to_rect(
    loops: &[ULoop],
    rect: &Rect,
    period_u: Option<f64>,
    period_v: Option<f64>,
    open: [bool; 2],
) -> Vec<Piece> {
    let mut chains: Vec<Chain> = Vec::new();
    let mut inside_loops: Vec<Vec<PVert>> = Vec::new();
    for l in loops {
        if clip_loop_copies(
            l,
            rect,
            period_u,
            period_v,
            DIRECT_COPIES,
            &mut chains,
            &mut inside_loops,
        )
        .is_none()
        {
            // More period copies than any boundary sampled along its
            // length can cross: nothing to mesh.
            return Vec::new();
        }
    }

    merge_open_chains(&mut chains);
    // A chain running along the perimeter *against* its counter-
    // clockwise direction has the region outside the rectangle. Along a
    // seam it is a period image of a loop that bounds the region from
    // the other side, and along a side where the surface ends (a pole
    // line) it bounds nothing: it contributes nothing here. Along an
    // `open` side — the loops' own range, as the height of a cylinder
    // is — it is a rim wound the wrong way round: with other chains to
    // bound a region with, it is taken the other way. The far rim of a
    // band is its far rim whichever way it is wound, as a hole in a
    // plane face is a hole either way.
    let against: Vec<Option<u8>> = chains
        .iter()
        .map(|c| {
            // Only a chain whose every segment runs along a perimeter
            // side (consecutive vertices on a common side) is a
            // perimeter runner; a chord between two perimeter points
            // crosses the interior.
            let runs_along = c
                .verts
                .windows(2)
                .all(|w| perimeter_sides(rect, w[0].uv()) & perimeter_sides(rect, w[1].uv()) != 0);
            if !runs_along {
                return None;
            }
            let mut advance = 0.0;
            for w in c.verts.windows(2) {
                let (a, b) = (
                    perimeter_param(rect, w[0].uv()),
                    perimeter_param(rect, w[1].uv()),
                );
                let d = b - a;
                // Shortest signed step around the perimeter.
                advance += if d > 2.0 {
                    d - 4.0
                } else if d < -2.0 {
                    d + 4.0
                } else {
                    d
                };
            }
            // The sides the whole chain lies on.
            (advance < 0.0).then(|| {
                c.verts
                    .iter()
                    .fold(0xf, |sides, v| sides & perimeter_sides(rect, v.uv()))
            })
        })
        .collect();
    let others = against.iter().any(Option::is_none);
    let mut at = 0;
    chains.retain_mut(|c| {
        let sides = against[at];
        at += 1;
        let Some(sides) = sides else {
            return true;
        };
        // Bottom or top: a side across `v`; left or right: across `u`.
        let rim = (sides & 0b0101 != 0 && open[1]) || (sides & 0b1010 != 0 && open[0]);
        if !(rim && others) {
            return false;
        }
        c.verts.reverse();
        for v in &mut c.verts {
            if let PVert::Loop { prev, next, .. } = v {
                core::mem::swap(prev, next);
            }
        }
        core::mem::swap(&mut c.t_in, &mut c.t_out);
        core::mem::swap(&mut c.closed_start, &mut c.closed_end);
        true
    });
    // The chains that only run along the perimeter where the surface
    // repeats or ends (rows of vertices a caller puts on a pole line or
    // a seam): they bound nothing by themselves. A chain along an open
    // side is a rim of the face, and does.
    let runner: Vec<bool> = chains
        .iter()
        .map(|c| {
            let along = c
                .verts
                .windows(2)
                .all(|w| perimeter_sides(rect, w[0].uv()) & perimeter_sides(rect, w[1].uv()) != 0);
            let sides = c
                .verts
                .iter()
                .fold(0xf, |sides, v| sides & perimeter_sides(rect, v.uv()));
            let rim = (sides & 0b0101 != 0 && open[1]) || (sides & 0b1010 != 0 && open[0]);
            along && !rim
        })
        .collect();
    let mut pieces: Vec<Piece> = Vec::new();
    // Perimeter-walk assembly of the crossing chains.
    let n = chains.len();
    let mut used = vec![false; n];
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&a, &b| {
        chains[a]
            .t_in
            .partial_cmp(&chains[b].t_in)
            .unwrap_or(core::cmp::Ordering::Equal)
    });
    // The chains by entry parameter around the perimeter (ties by
    // index), for the "next entry after this exit" lookup.
    let around = |t: f64| t.rem_euclid(4.0);
    let mut entries: Vec<(f64, usize)> = chains
        .iter()
        .enumerate()
        .map(|(j, c)| (around(c.t_in), j))
        .collect();
    entries.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    for &start in &order {
        if used[start] {
            continue;
        }
        let mut poly: Vec<PVert> = Vec::new();
        let mut cur = start;
        let mut guard = 0;
        // Whether the walk has met nothing but perimeter runners.
        let mut idle = true;
        loop {
            used[cur] = true;
            idle &= runner[cur];
            poly.extend(chains[cur].verts.iter().copied());
            let x = chains[cur].t_out;
            // Next chain: the smallest entry parameter after the exit,
            // cyclically; the current chain itself only if nothing
            // else lies between (it then closes on itself).
            let after = |j: usize| (chains[j].t_in - x).rem_euclid(4.0);
            let from = entries.partition_point(|e| e.0 < around(x));
            let mut best: Option<(f64, usize)> = None;
            for k in 0..n.min(2) {
                let j = entries[(from + k) % n].1;
                let d = after(j);
                if j == cur && d < 1e-12 {
                    continue;
                }
                best = Some((d, j));
                break;
            }
            let best = best.or(Some((4.0, cur)));
            let Some((d, nxt)) = best else { break };
            // Corners passed on the way.
            for c in 1..=4u32 {
                let tc = c as f64;
                let dc = (tc - x).rem_euclid(4.0);
                if dc > 1e-12 && dc < d - 1e-12 {
                    poly.push(PVert::Grid {
                        uv: perimeter_point(rect, tc),
                    });
                }
            }
            // Corners in increasing order of distance: sort the tail.
            let tail_start = poly.len() - corner_count(x, d);
            poly[tail_start..].sort_by(|a, b| {
                let ta = (perimeter_param(rect, a.uv()) - x).rem_euclid(4.0);
                let tb = (perimeter_param(rect, b.uv()) - x).rem_euclid(4.0);
                ta.partial_cmp(&tb).unwrap_or(core::cmp::Ordering::Equal)
            });
            if nxt == start {
                break;
            }
            if used[nxt] {
                if idle {
                    // A stretch of the perimeter beside a region that
                    // is already closed: no piece.
                    poly.clear();
                    break;
                }
                // The boundary leaves the rectangle and the next chain
                // to come back in is not the one this piece started
                // with, but one already walked: the chains do not take
                // turns leaving and entering, as the boundary of a
                // region does (three rims around a cylinder wound alike
                // would bound stacked bands).
                return Vec::new();
            }
            cur = nxt;
            guard += 1;
            if guard > n {
                break;
            }
        }
        dedup_uv(&mut poly);
        if poly.len() >= 3 && signed_area(&poly).abs() > 0.0 {
            pieces.push(Piece {
                outer: poly,
                holes: Vec::new(),
            });
        }
    }

    // Whole loops inside: counter-clockwise → own pieces, clockwise →
    // holes; only holes and no chains → the whole rectangle is the
    // region.
    let walked = pieces.len();
    let mut holes: Vec<Vec<PVert>> = Vec::new();
    for l in inside_loops {
        if signed_area(&l) > 0.0 {
            pieces.push(Piece {
                outer: l,
                holes: Vec::new(),
            });
        } else {
            holes.push(l);
        }
    }
    if pieces.is_empty() && !holes.is_empty() {
        pieces.push(Piece {
            outer: (0..4)
                .map(|c| PVert::Grid {
                    uv: perimeter_point(rect, c as f64),
                })
                .collect(),
            holes: Vec::new(),
        });
    }
    // Each hole goes to the piece containing its first vertex. Looking
    // through the pieces one by one costs holes × piece vertices; past
    // a modest product the pieces' edges are indexed once instead.
    let outer_size: usize = pieces.iter().map(|p| p.outer.len()).sum();
    let lookups = holes.len() + (pieces.len() - walked);
    let index =
        (lookups.saturating_mul(outer_size) > DIRECT_HOLE_TESTS).then(|| EdgeIndex::new(&pieces));
    // Three vertices of a loop are asked: a loop may touch another at a
    // vertex, which then tests either way.
    let probes = |l: &[PVert]| [0, l.len() / 3, 2 * l.len() / 3].map(|k| l[k].uv());
    // A whole loop that came out as a piece of its own must not lie
    // inside another piece: the two would cover that part twice. (It is
    // inside one when a ray from it crosses the other pieces' edges an
    // odd number of times.)
    for i in walked..pieces.len() {
        if pieces.len() == 1 {
            break;
        }
        let inside = probes(&pieces[i].outer)
            .into_iter()
            .filter(|&probe| match &index {
                Some(index) => {
                    let own = crossings_right(probe, &pieces[i].outer);
                    (index.crossings_right(probe) + own) % 2 == 1
                }
                None => pieces
                    .iter()
                    .enumerate()
                    .any(|(j, p)| j != i && point_in_polygon(probe, &p.outer)),
            })
            .count();
        if inside >= 2 {
            return Vec::new();
        }
    }
    for h in holes {
        let owner = probes(&h).into_iter().find_map(|probe| match &index {
            Some(index) => index.piece_containing(probe),
            None => pieces
                .iter()
                .position(|p| point_in_polygon(probe, &p.outer)),
        });
        match owner {
            Some(i) => pieces[i].holes.push(h),
            // A hole outside every piece: the loops bound no region.
            None => return Vec::new(),
        }
    }
    if pieces.len() > 1 && !pieces_are_apart(&pieces) {
        return Vec::new();
    }
    pieces
}

/// Whether several pieces bound a region between them: no piece's
/// boundary crossing another's, none inside another.
///
/// The test is the plane faces' one, on areas (see `RegionArea`): every
/// ring of every piece is filled together by the even-odd rule, and the
/// fill must add up to the pieces' own areas — each outer ring's minus
/// its holes'. Where two pieces overlap, the fill has that part not at
/// all (or once, inside a hole) and the sum of their areas has it twice.
/// One piece alone needs no such test: its triangulation is checked
/// against its area when it is meshed, and that tells a hole across its
/// outer ring. Several pieces are each a region; only this tells that
/// they are not one on top of the other — a hole that sticks out of its
/// outer loop across a seam comes back as a piece covering the rest of
/// the surface, the outer loop within it.
fn pieces_are_apart(pieces: &[Piece]) -> bool {
    let count: usize = pieces
        .iter()
        .map(|p| p.outer.len() + p.holes.iter().map(Vec::len).sum::<usize>())
        .sum();
    let mut pts: Vec<[f64; 2]> = Vec::with_capacity(count);
    let mut rings: Vec<Vec<u32>> = Vec::new();
    // Twice the area the pieces claim, and the sums it is rounded from.
    let (mut claimed, mut total, mut perimeter) = (0.0, 0.0, 0.0);
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    // Areas are summed about one point of the rings, so parameters far
    // from zero lose no digits to cancellation.
    let origin = pieces[0].outer.first().map_or([0.0, 0.0], PVert::uv);
    for piece in pieces {
        for (sign, ring) in
            core::iter::once((1.0, &piece.outer)).chain(piece.holes.iter().map(|h| (-1.0, h)))
        {
            let start = pts.len() as u32;
            let mut doubled = 0.0;
            for (i, v) in ring.iter().enumerate() {
                let (a, b) = (v.uv(), ring[(i + 1) % ring.len()].uv());
                let (ax, ay) = (a[0] - origin[0], a[1] - origin[1]);
                let (bx, by) = (b[0] - origin[0], b[1] - origin[1]);
                doubled += ax * by - bx * ay;
                perimeter += (bx - ax).abs() + (by - ay).abs();
                for k in 0..2 {
                    lo[k] = lo[k].min(a[k]);
                    hi[k] = hi[k].max(a[k]);
                }
                pts.push(a);
            }
            claimed += sign * doubled.abs();
            total += doubled.abs();
            rings.push((start..pts.len() as u32).collect());
        }
    }
    let Ok(tris) = super::sweep::triangulate(&pts, &rings) else {
        // Two boundaries cross.
        return false;
    };
    let mut filled = 0.0;
    for t in &tris {
        let (a, b, c) = (pts[t[0] as usize], pts[t[1] as usize], pts[t[2] as usize]);
        filled += (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    }
    let extent = (hi[0] - lo[0]).max(hi[1] - lo[1]).max(0.0);
    // (A sum that is not finite fails the comparison.)
    (filled - claimed).abs() <= 1e-9 * total + 8e-12 * extent * perimeter
}

/// How many edges of `poly` a ray from `p` towards `+u` crosses (the
/// count whose parity [`point_in_polygon`] returns).
fn crossings_right(p: Uv, poly: &[PVert]) -> usize {
    let n = poly.len();
    (0..n)
        .filter(|&i| {
            let a = poly[i].uv();
            let b = poly[(i + 1) % n].uv();
            (a[1] > p[1]) != (b[1] > p[1])
                && p[0] < a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0])
        })
        .count()
}

/// Largest loops × piece-vertices product still tested loop by loop.
const DIRECT_HOLE_TESTS: usize = 1 << 16;

/// The outer boundaries of a set of disjoint pieces, indexed for "which
/// piece contains this point" in `O(log² n)`: a segment tree over the
/// distinct `v` values, every edge stored at the nodes whose `v`
/// interval it spans entirely, each node's edges ordered by `u`. Edges
/// that do not cross keep one left-to-right order across a node's whole
/// interval, so the first edge right of a point is found by bisection
/// in each node on the way down. The point is inside that edge's piece
/// exactly when the piece's interior lies on the point's side of it.
///
/// Boundaries that cross each other have no such order; the answer is
/// then arbitrary (the pieces do not bound a region either, which the
/// triangulation that follows reports).
struct EdgeIndex {
    /// Distinct `v` values, ascending.
    levels: Vec<f64>,
    edges: Vec<IndexedEdge>,
    /// Per tree node, its edges (indices into `edges`) left to right.
    nodes: Vec<Vec<u32>>,
}

#[derive(Clone, Copy)]
struct IndexedEdge {
    /// Lower and upper end (by `v`).
    lo: Uv,
    hi: Uv,
    piece: u32,
    /// Whether the piece's interior is on the edge's left (`−u`) side.
    interior_left: bool,
}

impl IndexedEdge {
    /// The edge's `u` at height `v` (within its `v` range).
    fn u_at(&self, v: f64) -> f64 {
        let t = (v - self.lo[1]) / (self.hi[1] - self.lo[1]);
        self.lo[0] + t * (self.hi[0] - self.lo[0])
    }
}

impl EdgeIndex {
    fn new(pieces: &[Piece]) -> Self {
        let mut edges: Vec<IndexedEdge> = Vec::new();
        for (i, piece) in pieces.iter().enumerate() {
            let ccw = signed_area(&piece.outer) > 0.0;
            let n = piece.outer.len();
            for k in 0..n {
                let (a, b) = (piece.outer[k].uv(), piece.outer[(k + 1) % n].uv());
                if a[1] == b[1] || !(a[1].is_finite() && b[1].is_finite()) {
                    continue;
                }
                // Interior on the left of the directed edge of a
                // counter-clockwise ring: the `−u` side when it rises.
                let rising = b[1] > a[1];
                let (lo, hi) = if rising { (a, b) } else { (b, a) };
                edges.push(IndexedEdge {
                    lo,
                    hi,
                    piece: i as u32,
                    interior_left: rising == ccw,
                });
            }
        }
        let mut levels: Vec<f64> = edges.iter().flat_map(|e| [e.lo[1], e.hi[1]]).collect();
        levels.sort_by(f64::total_cmp);
        levels.dedup();
        // Leaves are the intervals between successive levels.
        let leaves = levels.len().saturating_sub(1).max(1);
        let size = leaves.next_power_of_two();
        let mut nodes: Vec<Vec<u32>> = vec![Vec::new(); 2 * size];
        for (id, e) in edges.iter().enumerate() {
            let id = id as u32;
            let from = levels.partition_point(|&l| l < e.lo[1]);
            let to = levels.partition_point(|&l| l < e.hi[1]);
            // Canonical nodes of the leaf range [from, to).
            let (mut l, mut r) = (from + size, to + size);
            while l < r {
                if l & 1 == 1 {
                    nodes[l].push(id);
                    l += 1;
                }
                if r & 1 == 1 {
                    r -= 1;
                    nodes[r].push(id);
                }
                l >>= 1;
                r >>= 1;
            }
        }
        // Order each node's edges by `u` in the middle of the node's
        // interval (any height inside it gives the same order).
        for (i, node) in nodes.iter_mut().enumerate().skip(1) {
            if node.len() < 2 {
                continue;
            }
            let depth = usize::BITS - 1 - i.leading_zeros();
            let span = size >> depth;
            let first = (i << (usize::BITS - 1 - size.leading_zeros() - depth)) - size;
            let last = (first + span).min(levels.len() - 1);
            let first = first.min(levels.len() - 1);
            let mid = 0.5 * (levels[first] + levels[last]);
            node.sort_by(|&a, &b| {
                edges[a as usize]
                    .u_at(mid)
                    .total_cmp(&edges[b as usize].u_at(mid))
            });
        }
        Self {
            levels,
            edges,
            nodes,
        }
    }

    /// How many indexed edges a ray from `p` towards `+u` crosses.
    fn crossings_right(&self, p: Uv) -> usize {
        let m = self.levels.len();
        if m < 2 || !(p[1] >= self.levels[0] && p[1] < self.levels[m - 1]) {
            return 0;
        }
        let leaf = self.levels.partition_point(|&l| l <= p[1]) - 1;
        let mut i = leaf + self.nodes.len() / 2;
        let mut count = 0;
        while i >= 1 {
            let node = &self.nodes[i];
            count +=
                node.len() - node.partition_point(|&e| self.edges[e as usize].u_at(p[1]) <= p[0]);
            i >>= 1;
        }
        count
    }

    /// The piece whose outer boundary encloses `p`.
    fn piece_containing(&self, p: Uv) -> Option<usize> {
        let m = self.levels.len();
        if m < 2 || !(p[1] >= self.levels[0] && p[1] < self.levels[m - 1]) {
            return None;
        }
        // The interval [levels[i], levels[i + 1]) holding p's height —
        // the half-open rule of the ray-casting test.
        let leaf = self.levels.partition_point(|&l| l <= p[1]) - 1;
        let mut i = leaf + self.nodes.len() / 2;
        let mut nearest: Option<(f64, IndexedEdge)> = None;
        while i >= 1 {
            let node = &self.nodes[i];
            let at = node.partition_point(|&e| self.edges[e as usize].u_at(p[1]) <= p[0]);
            if let Some(&e) = node.get(at) {
                let e = self.edges[e as usize];
                let u = e.u_at(p[1]);
                if nearest.is_none_or(|(best, _)| u < best) {
                    nearest = Some((u, e));
                }
            }
            i >>= 1;
        }
        let (_, e) = nearest?;
        e.interior_left.then_some(e.piece as usize)
    }
}

/// Number of rectangle corners strictly between perimeter parameters
/// `x` and `x + d` (cyclic).
fn corner_count(x: f64, d: f64) -> usize {
    (1..=4u32)
        .filter(|&c| {
            let dc = (c as f64 - x).rem_euclid(4.0);
            dc > 1e-12 && dc < d - 1e-12
        })
        .count()
}

/// Drop consecutive vertices with identical parameters.
fn dedup_uv(poly: &mut Vec<PVert>) {
    let same = |a: Uv, b: Uv| (a[0] - b[0]).abs() <= 1e-12 && (a[1] - b[1]).abs() <= 1e-12;
    poly.dedup_by(|b, a| same(a.uv(), b.uv()));
    while poly.len() > 1 && same(poly[0].uv(), poly[poly.len() - 1].uv()) {
        poly.pop();
    }
}

/// Perimeter parameter `t ∈ [0, 4)` of a point on the rectangle
/// boundary, counter-clockwise from the `(u0, v0)` corner.
fn perimeter_param(rect: &Rect, p: Uv) -> f64 {
    let w = (rect.u1 - rect.u0).max(f64::MIN_POSITIVE);
    let h = (rect.v1 - rect.v0).max(f64::MIN_POSITIVE);
    // Distances to the four sides.
    let d_bottom = (p[1] - rect.v0).abs();
    let d_right = (p[0] - rect.u1).abs();
    let d_top = (p[1] - rect.v1).abs();
    let d_left = (p[0] - rect.u0).abs();
    let m = d_bottom.min(d_right).min(d_top).min(d_left);
    if m == d_bottom {
        ((p[0] - rect.u0) / w).clamp(0.0, 1.0)
    } else if m == d_right {
        1.0 + ((p[1] - rect.v0) / h).clamp(0.0, 1.0)
    } else if m == d_top {
        2.0 + ((rect.u1 - p[0]) / w).clamp(0.0, 1.0)
    } else {
        3.0 + ((rect.v1 - p[1]) / h).clamp(0.0, 1.0)
    }
}

/// The boundary point at perimeter parameter `t`.
fn perimeter_point(rect: &Rect, t: f64) -> Uv {
    let t = t.rem_euclid(4.0);
    let w = rect.u1 - rect.u0;
    let h = rect.v1 - rect.v0;
    if t < 1.0 {
        [rect.u0 + t * w, rect.v0]
    } else if t < 2.0 {
        [rect.u1, rect.v0 + (t - 1.0) * h]
    } else if t < 3.0 {
        [rect.u1 - (t - 2.0) * w, rect.v1]
    } else {
        [rect.u0, rect.v1 - (t - 3.0) * h]
    }
}

/// Most period copies of a loop that are each clipped edge by edge.
const DIRECT_COPIES: i64 = 4;

/// Clip every period copy of `l` that reaches `rect`. `None` when the
/// loop extends over more copies than its edge count accounts for.
/// Up to `direct` copies are clipped one by one over the whole loop.
///
/// A loop that meanders over many periods has many copies, but each of
/// its edges reaches the rectangle in only a few of them (an edge
/// unwrapped from 3-D points spans at most half a period). Each copy
/// therefore looks at just the edges that reach the rectangle under its
/// shift, and the whole costs time in proportion to the edges, however
/// many copies there are.
fn clip_loop_copies(
    l: &ULoop,
    rect: &Rect,
    period_u: Option<f64>,
    period_v: Option<f64>,
    direct: i64,
    chains: &mut Vec<Chain>,
    inside_loops: &mut Vec<Vec<PVert>>,
) -> Option<()> {
    let n = l.verts.len();
    // Edge–copy pairs any sensible boundary stays below.
    let allowance = 64 * n + 1024;
    let (lo, hi) = l.bbox();
    // The copies `k` (shift `k · period`) under which `[lo, hi]` meets
    // `[r0, r1]`, as an inclusive range.
    let copies = |period: Option<f64>, lo: f64, hi: f64, r0: f64, r1: f64| -> Option<(i64, i64)> {
        let Some(p) = period else {
            return Some((0, 0));
        };
        let (kmin, kmax) = (((r0 - hi) / p).floor(), ((r1 - lo) / p).ceil());
        if !(kmax - kmin < allowance as f64 && kmin.abs() < 1e15 && kmax.abs() < 1e15) {
            return None;
        }
        let (mut kmin, mut kmax) = (kmin as i64, kmax as i64);
        let meets = |k: i64| {
            let s = k as f64 * p;
            hi + s >= r0 && lo + s <= r1
        };
        while kmin <= kmax && !meets(kmin) {
            kmin += 1;
        }
        while kmax >= kmin && !meets(kmax) {
            kmax -= 1;
        }
        Some((kmin, kmax))
    };
    let (ku0, ku1) = copies(period_u, lo[0], hi[0], rect.u0, rect.u1)?;
    let (kv0, kv1) = copies(period_v, lo[1], hi[1], rect.v0, rect.v1)?;
    if ku0 > ku1 || kv0 > kv1 {
        return Some(());
    }
    let shift_of = |ku: i64, kv: i64| -> Uv {
        [
            period_u.map_or(0.0, |p| ku as f64 * p),
            period_v.map_or(0.0, |p| kv as f64 * p),
        ]
    };
    if (ku1 - ku0 + 1).saturating_mul(kv1 - kv0 + 1) <= direct {
        // A handful of copies: each looks at the whole loop.
        let all: Vec<u32> = (0..n as u32).collect();
        for ku in ku0..=ku1 {
            for kv in kv0..=kv1 {
                clip_loop(l, shift_of(ku, kv), rect, &all, chains, inside_loops);
            }
        }
        return Some(());
    }
    // Many copies: file every edge under the copies in which its own
    // bounding box (widened by the clipping tolerance) meets the
    // rectangle.
    let size = (rect.u1 - rect.u0).abs().max((rect.v1 - rect.v0).abs());
    let eps = 1e-9 * size;
    let mut filed: Vec<(i64, i64, u32)> = Vec::new();
    for i in 0..n {
        let (p, q) = l.edge(i, [0.0, 0.0]);
        let (p, q) = (p.uv(), q.uv());
        let span = |k: usize, period: Option<f64>, r0: f64, r1: f64, all: (i64, i64)| {
            // Twice the tolerance: an edge left out is then outside the
            // widened rectangle whatever the rounding of the shift.
            let (elo, ehi) = (p[k].min(q[k]) - 2.0 * eps, p[k].max(q[k]) + 2.0 * eps);
            let (a, b) = copies(period, elo, ehi, r0, r1)?;
            Some((a.max(all.0), b.min(all.1)))
        };
        let (a0, a1) = span(0, period_u, rect.u0, rect.u1, (ku0, ku1))?;
        let (b0, b1) = span(1, period_v, rect.v0, rect.v1, (kv0, kv1))?;
        for ku in a0..=a1 {
            for kv in b0..=b1 {
                if filed.len() >= allowance {
                    return None;
                }
                filed.push((ku, kv, i as u32));
            }
        }
    }
    // Copies in the order of the plain double loop, edges in loop order.
    filed.sort_unstable();
    let mut edges: Vec<u32> = Vec::new();
    let mut at = 0;
    while at < filed.len() {
        let (ku, kv, _) = filed[at];
        edges.clear();
        while at < filed.len() && (filed[at].0, filed[at].1) == (ku, kv) {
            edges.push(filed[at].2);
            at += 1;
        }
        clip_loop(l, shift_of(ku, kv), rect, &edges, chains, inside_loops);
    }
    Some(())
}

/// Clip one (shifted) loop copy: whole-inside loops go to
/// `inside_loops`, perimeter-crossing runs to `chains`. `reaching` lists
/// (ascending) the edges that may reach the rectangle under this shift;
/// every other edge lies wholly outside it.
fn clip_loop(
    l: &ULoop,
    shift: Uv,
    rect: &Rect,
    reaching: &[u32],
    chains: &mut Vec<Chain>,
    inside_loops: &mut Vec<Vec<PVert>>,
) {
    let n = l.verts.len();
    let size = (rect.u1 - rect.u0).abs().max((rect.v1 - rect.v0).abs());
    let eps = 1e-9 * size;
    let inside = |p: Uv| {
        p[0] >= rect.u0 - eps
            && p[0] <= rect.u1 + eps
            && p[1] >= rect.v0 - eps
            && p[1] <= rect.v1 + eps
    };
    // Start at a vertex outside the rectangle so chains are delimited
    // by crossings; a non-winding loop with none is entirely inside. A
    // winding loop with none starts at its first vertex, which then
    // sits on the seam (the rectangle is anchored on the loops). The
    // first such vertex is the tail of the first edge left out of
    // `reaching`, or of the first listed edge that starts outside.
    let unlisted = reaching
        .iter()
        .enumerate()
        .find(|&(k, &e)| e as usize != k)
        .map_or(reaching.len(), |(k, _)| k);
    let outside = reaching
        .iter()
        .position(|&e| !inside(l.edge(e as usize, shift).0.uv()));
    let from = if unlisted < n {
        // Edge `unlisted` is the first one not listed.
        match outside {
            Some(k) if (reaching[k] as usize) < unlisted => k,
            _ => unlisted % reaching.len().max(1),
        }
    } else {
        match outside {
            Some(k) => k,
            None if !l.winds() => {
                inside_loops.push((0..n).map(|i| l.edge(i, shift).0).collect());
                return;
            }
            None => 0,
        }
    };
    let mut cur: Option<Vec<PVert>> = None;
    let near = |a: Uv, b: Uv| (a[0] - b[0]).abs() <= eps && (a[1] - b[1]).abs() <= eps;
    let at = |p: Uv, q: Uv, t: f64| [p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t];
    for k in 0..reaching.len() {
        let (p, q) = l.edge(reaching[(from + k) % reaching.len()] as usize, shift);
        let Some((t0, t1)) = clip_segment(p.uv(), q.uv(), rect) else {
            continue;
        };
        if t0 > 0.0 {
            // Entering: a new chain starts at the entry point, snapped
            // to a segment end that lies (within tolerance) on the
            // boundary.
            let x = at(p.uv(), q.uv(), t0);
            let entry = if near(x, q.uv()) {
                q
            } else if near(x, p.uv()) {
                p
            } else {
                cross_vertex(&p, &q, t0)
            };
            cur = Some(vec![entry]);
        } else if cur.is_none() {
            cur = Some(vec![p]);
        }
        let chain = cur.as_mut().expect("chain open");
        if t1 < 1.0 {
            // Leaving before q.
            let x = at(p.uv(), q.uv(), t1);
            if near(x, q.uv()) {
                push_distinct(chain, q);
            } else if !near(x, p.uv()) {
                push_distinct(chain, cross_vertex(&p, &q, t1));
            }
            let verts = cur.take().expect("chain open");
            close_chain(verts, rect, chains);
        } else {
            push_distinct(chain, q);
        }
    }
    if let Some(verts) = cur.take() {
        close_chain(verts, rect, chains);
    }
}

fn push_distinct(chain: &mut Vec<PVert>, v: PVert) {
    if let Some(last) = chain.last() {
        let (a, b) = (last.uv(), v.uv());
        if (a[0] - b[0]).abs() <= 1e-12 && (a[1] - b[1]).abs() <= 1e-12 {
            return;
        }
    }
    chain.push(v);
}

fn close_chain(mut verts: Vec<PVert>, rect: &Rect, chains: &mut Vec<Chain>) {
    dedup_uv_open(&mut verts);
    if verts.len() < 2 {
        return;
    }
    let t_in = perimeter_param(rect, verts[0].uv());
    let t_out = perimeter_param(rect, verts[verts.len() - 1].uv());
    let closed_start = on_perimeter(rect, verts[0].uv());
    let closed_end = on_perimeter(rect, verts[verts.len() - 1].uv());
    chains.push(Chain {
        verts,
        t_in,
        t_out,
        closed_start,
        closed_end,
    });
}

/// The rectangle sides a parameter point lies on, as a bit set
/// (bottom 1, right 2, top 4, left 8); zero for an interior point.
fn perimeter_sides(rect: &Rect, p: Uv) -> u8 {
    let size = (rect.u1 - rect.u0).abs().max((rect.v1 - rect.v0).abs());
    let eps = 1e-9 * size;
    let mut sides = 0u8;
    if (p[1] - rect.v0).abs() <= eps {
        sides |= 1;
    }
    if (p[0] - rect.u1).abs() <= eps {
        sides |= 2;
    }
    if (p[1] - rect.v1).abs() <= eps {
        sides |= 4;
    }
    if (p[0] - rect.u0).abs() <= eps {
        sides |= 8;
    }
    sides
}

/// Whether a parameter point lies on the rectangle boundary.
fn on_perimeter(rect: &Rect, p: Uv) -> bool {
    let size = (rect.u1 - rect.u0).abs().max((rect.v1 - rect.v0).abs());
    let eps = 1e-9 * size;
    (p[0] - rect.u0).abs() <= eps
        || (p[0] - rect.u1).abs() <= eps
        || (p[1] - rect.v0).abs() <= eps
        || (p[1] - rect.v1).abs() <= eps
}

/// Join chains that end at an interior vertex with the chain (from the
/// neighbouring period copy) that starts there; chains still open
/// afterwards are malformed and dropped.
///
/// "There" is within about 1e-9 in both parameters: the open starts are
/// filed in a grid of that cell size and a tail takes the first chain
/// (in list order) of its own or a neighbouring cell.
fn merge_open_chains(chains: &mut Vec<Chain>) {
    if chains.iter().all(|c| c.closed_start && c.closed_end) {
        return;
    }
    let cell =
        |uv: Uv| -> (i64, i64) { ((uv[0] * 1e9).floor() as i64, (uv[1] * 1e9).floor() as i64) };
    let mut starts: HashMap<(i64, i64), std::collections::BTreeSet<usize>> = HashMap::new();
    for (j, c) in chains.iter().enumerate() {
        if !c.closed_start {
            starts.entry(cell(c.verts[0].uv())).or_default().insert(j);
        }
    }
    let mut slots: Vec<Option<Chain>> = chains.drain(..).map(Some).collect();
    for i in 0..slots.len() {
        // Extend chain `i` until its end is on the perimeter.
        while let Some(tail) = slots[i]
            .as_ref()
            .filter(|head| !head.closed_end)
            .map(|head| head.verts[head.verts.len() - 1].uv())
        {
            let (cu, cv) = cell(tail);
            let mut found: Option<usize> = None;
            for du in -1..=1i64 {
                for dv in -1..=1i64 {
                    let key = (cu.saturating_add(du), cv.saturating_add(dv));
                    let Some(set) = starts.get(&key) else {
                        continue;
                    };
                    if let Some(&j) = set.iter().find(|&&j| j != i)
                        && found.is_none_or(|f| j < f)
                    {
                        found = Some(j);
                    }
                }
            }
            let unfile = |starts: &mut HashMap<(i64, i64), std::collections::BTreeSet<usize>>,
                          c: &Chain,
                          j: usize| {
                if !c.closed_start
                    && let Some(set) = starts.get_mut(&cell(c.verts[0].uv()))
                {
                    set.remove(&j);
                }
            };
            let Some(j) = found else {
                // No continuation: drop the open chain.
                if let Some(c) = slots[i].take() {
                    unfile(&mut starts, &c, i);
                }
                break;
            };
            let Some(mut next) = slots[j].take() else {
                break;
            };
            unfile(&mut starts, &next, j);
            if let Some(head) = slots[i].as_mut() {
                head.verts.extend(next.verts.drain(1..));
                head.t_out = next.t_out;
                head.closed_end = next.closed_end;
            }
        }
    }
    chains.extend(
        slots
            .into_iter()
            .flatten()
            .filter(|c| c.closed_start && c.closed_end),
    );
}

fn dedup_uv_open(poly: &mut Vec<PVert>) {
    let same = |a: Uv, b: Uv| (a[0] - b[0]).abs() <= 1e-12 && (a[1] - b[1]).abs() <= 1e-12;
    poly.dedup_by(|b, a| same(a.uv(), b.uv()));
}

/// The point at fraction `t` along the parameter segment `p → q`: a
/// chord point when both ends are loop vertices of one chord (or one
/// of them a chord point), a plain parameter point otherwise.
fn cross_vertex(p: &PVert, q: &PVert, t: f64) -> PVert {
    let (a, b) = (p.uv(), q.uv());
    let uv = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
    match chord_between(p, q) {
        Some((ca, cb, ta, tb)) => {
            // The chord's parameter line runs through `p` (at chord
            // fraction `ta`) and `q` (at `tb`).
            let at = |tau: f64| -> Uv {
                let w = if tb != ta {
                    (tau - ta) / (tb - ta)
                } else {
                    tau
                };
                [a[0] + (b[0] - a[0]) * w, a[1] + (b[1] - a[1]) * w]
            };
            PVert::Cross {
                a: ca,
                b: cb,
                t: ta + (tb - ta) * t,
                uv,
                ends: (at(0.0), at(1.0)),
            }
        }
        None => PVert::Grid { uv },
    }
}

/// If `p` and `q` lie on one loop chord, that chord `(a, b)` (`a < b`)
/// with the chord fractions of `p` and `q`.
fn chord_between(p: &PVert, q: &PVert) -> Option<(u32, u32, f64, f64)> {
    let chords_of = |v: &PVert| -> Vec<(u32, u32, f64)> {
        match *v {
            PVert::Loop { id, prev, next, .. } => {
                let mut out = Vec::with_capacity(2);
                for other in [prev, next] {
                    if other == id {
                        continue;
                    }
                    let (a, b) = if id < other { (id, other) } else { (other, id) };
                    out.push((a, b, if id == a { 0.0 } else { 1.0 }));
                }
                out
            }
            PVert::Cross { a, b, t, .. } => vec![(a, b, t)],
            PVert::Grid { .. } => Vec::new(),
        }
    };
    let cp = chords_of(p);
    let cq = chords_of(q);
    for &(a, b, tp) in &cp {
        for &(a2, b2, tq) in &cq {
            if a == a2 && b == b2 {
                return Some((a, b, tp, tq));
            }
        }
    }
    None
}

/// Liang–Barsky clip of the segment `p → q` against the (closed)
/// rectangle: the parameter interval `[t0, t1] ⊆ [0, 1]` inside, or
/// `None`. Exact — the caller snaps crossings that fall within
/// tolerance of a segment end onto that end.
fn clip_segment(p: Uv, q: Uv, rect: &Rect) -> Option<(f64, f64)> {
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    let d = [q[0] - p[0], q[1] - p[1]];
    let checks = [
        (-d[0], p[0] - rect.u0),
        (d[0], rect.u1 - p[0]),
        (-d[1], p[1] - rect.v0),
        (d[1], rect.v1 - p[1]),
    ];
    for (pk, qk) in checks {
        if pk == 0.0 {
            if qk < 0.0 {
                return None;
            }
        } else {
            let r = qk / pk;
            if pk < 0.0 {
                if r > t1 {
                    return None;
                }
                if r > t0 {
                    t0 = r;
                }
            } else {
                if r < t0 {
                    return None;
                }
                if r < t1 {
                    t1 = r;
                }
            }
        }
    }
    Some((t0, t1))
}

/// The provenance of a local (per-piece) vertex during refinement.
#[derive(Debug, Clone, Copy)]
enum Local {
    Loop { id: u32, prev: u32, next: u32 },
    Cross { a: u32, b: u32, t: f64 },
    Grid,
}

/// The local (per-piece) vertices of a face being meshed: provenance,
/// parameters and position, index-aligned.
struct LocalVerts {
    kinds: Vec<Local>,
    uvs: Vec<Uv>,
    pos: Vec<[f64; 3]>,
}

impl LocalVerts {
    fn len(&self) -> usize {
        self.kinds.len()
    }

    fn push(&mut self, kind: Local, uv: Uv, p: [f64; 3]) -> u32 {
        self.kinds.push(kind);
        self.uvs.push(uv);
        self.pos.push(p);
        (self.kinds.len() - 1) as u32
    }

    fn truncate(&mut self, len: usize) {
        self.kinds.truncate(len);
        self.uvs.truncate(len);
        self.pos.truncate(len);
    }
}

/// How far the surface point at parameters `uv` — the fraction `f` of
/// the way from `ua` to `ub` — lies from the straight chord between the
/// surface points at `ua` and `ub`. Exactly zero where the surface is
/// straight along that parameter line (a cylinder's ruling, any line in
/// a plane), so those chords keep their plain interpolated points.
fn chord_sag(surface: &ParamSurface, ua: Uv, ub: Uv, uv: Uv, f: f64) -> [f64; 3] {
    let (sa, sb, s) = (surface.eval(ua), surface.eval(ub), surface.eval(uv));
    let sag = [
        s[0] - (sa[0] + (sb[0] - sa[0]) * f),
        s[1] - (sa[1] + (sb[1] - sa[1]) * f),
        s[2] - (sa[2] + (sb[2] - sa[2]) * f),
    ];
    let size = |p: [f64; 3]| p[0].abs().max(p[1].abs()).max(p[2].abs());
    let noise = 1e-11 * (size(sa) + size(sb));
    if size(sag) <= noise || !sag.iter().all(|c| c.is_finite()) {
        [0.0; 3]
    } else {
        sag
    }
}

/// Boundary vertices per step of boundary length (plus a fixed few)
/// beyond which a piece counts as densely sampled.
const DENSE_VERTICES_PER_STEP: f64 = 8.0;

/// The span of the parameter segment `a → b` in steps: the larger of its
/// two extents, each in units of that parameter's step (a parameter
/// without a step is straight and does not count).
fn span_in_steps(steps: (Option<f64>, Option<f64>), a: Uv, b: Uv) -> f64 {
    let along = |k: usize, step: Option<f64>| step.map_or(0.0, |s| (a[k] - b[k]).abs() / s);
    along(0, steps.0).max(along(1, steps.1))
}

/// Triangulate, refine and emit one piece.
/// `steps` is the largest parameter span a mesh edge may cover in `u`
/// / `v` (`ParamSurface::step` unless the caller overrides the
/// density); refinement stops once the piece has more than `allowance`
/// triangles. `Ok(false)` when it was stopped with edges still longer
/// than the steps.
///
/// The boundary polygon is triangulated over its own vertices and the
/// triangles are bisected along every edge that spans more than a step.
/// That is the whole method for an ordinary face. On a boundary sampled
/// much more finely than the steps it is not: the first triangles are
/// then slivers reaching across the face, bisection keeps them slivers
/// (their number grows with boundary points × span / step), and slivers
/// lying along a curved parameter direction have their three corners on
/// one arc — flat triangles standing on edge to the surface, whose area
/// is no part of it. A piece with more than
/// [`DENSE_VERTICES_PER_STEP`] boundary vertices per step of boundary
/// length is therefore meshed by [`dense_triangulation`] instead, as is
/// one the first method runs out of triangles on; and whichever method
/// ran, triangles left standing on edge are bisected further
/// ([`upright_triangles`]).
#[allow(clippy::too_many_arguments)]
fn mesh_piece(
    surface: &ParamSurface,
    steps: (Option<f64>, Option<f64>),
    surface_key: u64,
    piece: &Piece,
    reversed: bool,
    allowance: usize,
    pool: &mut VertexPool,
    out: &mut Vec<[u32; 3]>,
) -> Result<bool, GeometryError> {
    let (su, sv) = surface.metric();
    // Local vertex table.
    let mut verts = LocalVerts {
        kinds: Vec::new(),
        uvs: Vec::new(),
        pos: Vec::new(),
    };
    let add = |v: &PVert, verts: &mut LocalVerts| {
        let uv = v.uv();
        let (kind, p) = match *v {
            PVert::Loop { id, prev, next, .. } => {
                (Local::Loop { id, prev, next }, pool.positions[id as usize])
            }
            PVert::Cross { a, b, t, ends, .. } => {
                let (pa, pb) = (pool.positions[a as usize], pool.positions[b as usize]);
                let sag = chord_sag(surface, ends.0, ends.1, uv, t);
                (
                    Local::Cross { a, b, t },
                    [
                        pa[0] + (pb[0] - pa[0]) * t + sag[0],
                        pa[1] + (pb[1] - pa[1]) * t + sag[1],
                        pa[2] + (pb[2] - pa[2]) * t + sag[2],
                    ],
                )
            }
            PVert::Grid { .. } => (Local::Grid, surface.eval(uv)),
        };
        verts.push(kind, uv, p);
    };
    let scaled = |uv: Uv| [uv[0] * su, uv[1] * sv];
    let mut outer2: Vec<Uv> = Vec::with_capacity(piece.outer.len());
    for v in &piece.outer {
        add(v, &mut verts);
        outer2.push(scaled(v.uv()));
    }
    let mut holes2: Vec<Vec<Uv>> = Vec::with_capacity(piece.holes.len());
    let mut index_table: Vec<u32> = (0..piece.outer.len() as u32).collect();
    // The rings as local vertex lists (for the dense-boundary method).
    let mut rings: Vec<Vec<u32>> = Vec::with_capacity(piece.holes.len() + 1);
    rings.push(index_table.clone());
    for h in &piece.holes {
        // triangulate_profile wants counter-clockwise hole rings.
        let mut ring: Vec<Uv> = Vec::with_capacity(h.len());
        let mut ids: Vec<u32> = Vec::with_capacity(h.len());
        for v in h {
            ids.push(verts.len() as u32);
            add(v, &mut verts);
            ring.push(scaled(v.uv()));
        }
        if super::signed_area_2x(&ring) < 0.0 {
            ring.reverse();
            ids.reverse();
        }
        holes2.push(ring);
        rings.push(ids.clone());
        index_table.extend(ids);
    }
    // A boundary vertex is the surface point at its parameters: grid
    // vertices refinement later creates at the same parameters (above
    // all on a pole / apex line, where the boundary passes through the
    // degenerate point) must reuse it, or the triangles there would
    // hang off a twin vertex the shared-chord repair does not know.
    for (i, k) in verts.kinds.iter().enumerate() {
        if let Local::Loop { id, .. } = *k {
            let (ku, kv) = surface.weld_key(verts.uvs[i]);
            pool.param_weld.entry((surface_key, ku, kv)).or_insert(id);
        }
    }
    let area = ProfileArea {
        outer: outer2,
        holes: holes2,
    };
    // Midpoint refinement.
    let (step_u, step_v) = steps;
    let mut midpoints: HashMap<(u32, u32), u32> = HashMap::new();
    let too_long = |a: Uv, b: Uv| {
        step_u.is_some_and(|s| (a[0] - b[0]).abs() > s * 1.0001)
            || step_v.is_some_and(|s| (a[1] - b[1]).abs() > s * 1.0001)
    };
    let any_too_long = |tris: &[[u32; 3]], verts: &LocalVerts| {
        tris.iter().any(|t| {
            (0..3).any(|i| too_long(verts.uvs[t[i] as usize], verts.uvs[t[(i + 1) % 3] as usize]))
        })
    };
    // Bisect every too-long edge, round after round; `false` when the
    // triangle limit (or the round limit) stopped it short.
    let refine = |tris: &mut Vec<[u32; 3]>,
                  limit: usize,
                  verts: &mut LocalVerts,
                  midpoints: &mut HashMap<(u32, u32), u32>|
     -> bool {
        for _ in 0..MAX_REFINE_ROUNDS {
            if tris.len() > limit {
                break;
            }
            let (next, changed) = split_round(tris, surface, midpoints, verts, &|uvs, a, b| {
                too_long(uvs[a as usize], uvs[b as usize])
            });
            *tris = next;
            if !changed {
                return true;
            }
        }
        !any_too_long(tris, verts)
    };
    let boundary = verts.len();
    // A densely sampled boundary: many vertices for its length in
    // steps, around a region more than a step across (one within a step
    // needs no refining whatever its triangles). A boundary that winds
    // back and forth — the teeth of a comb, a zigzag — is long without
    // being coarse: its length is then taken to be no more than the way
    // around the region's extent. (Unless many of its edges run further
    // than a step along the parameter the dense method sweeps: the two
    // sides of a spike lying that way are bisected each on its own, and
    // the sweep would join one side's long pieces to the other's
    // points in between.)
    let dense = {
        // Counted over the face's own loop edges: a seam or a pole line
        // the clipping added is no sampled boundary.
        let (mut loop_steps, mut loop_edges, mut long_edges) = (0.0, 0usize, 0usize);
        // The parameter [`dense_triangulation`] sweeps along, and its
        // step.
        let swept_step = step_u.map(|s| (0, s)).or(step_v.map(|s| (1, s)));
        for ring in &rings {
            for i in 0..ring.len() {
                let (a, b) = (ring[i] as usize, ring[(i + 1) % ring.len()] as usize);
                if matches!(verts.kinds[a], Local::Grid) || matches!(verts.kinds[b], Local::Grid) {
                    continue;
                }
                let span = span_in_steps(steps, verts.uvs[a], verts.uvs[b]);
                loop_steps += span;
                long_edges +=
                    usize::from(swept_step.is_some_and(|(k, s)| {
                        (verts.uvs[a][k] - verts.uvs[b][k]).abs() > s * 1.0001
                    }));
                loop_edges += 1;
            }
        }
        let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        for uv in &verts.uvs {
            for k in 0..2 {
                lo[k] = lo[k].min(uv[k]);
                hi[k] = hi[k].max(uv[k]);
            }
        }
        if long_edges <= loop_edges / 8 {
            let along = |k: usize, step: Option<f64>| step.map_or(0.0, |s| (hi[k] - lo[k]) / s);
            let around = 2.0 * (along(0, step_u) + along(1, step_v));
            // (Not a number for an empty or unbounded extent: `min`
            // then keeps the length.)
            loop_steps = loop_steps.min(around);
        }
        loop_edges as f64 > DENSE_VERTICES_PER_STEP * loop_steps + 64.0 && too_long(lo, hi)
    };
    // What a piece may grow to whatever the face's allowance says: a
    // boundary of many points is not left with its long edges whole.
    let roomy = |count: usize| allowance.max(count + count / 4);
    let mut limit = allowance;
    // Whether the dense method had the vertices for all its strips.
    let strips_whole = core::cell::Cell::new(true);
    // The triangulation made for a dense boundary, refined.
    let swept = |limit: &mut usize,
                 verts: &mut LocalVerts,
                 midpoints: &mut HashMap<(u32, u32), u32>|
     -> Option<Vec<[u32; 3]>> {
        let extra = roomy(boundary) - boundary;
        match dense_triangulation(surface, steps, &rings, extra, midpoints, verts) {
            Some((mut tris, whole)) => {
                strips_whole.set(whole);
                *limit = roomy(tris.len());
                refine(&mut tris, *limit, verts, midpoints);
                Some(tris)
            }
            None => {
                verts.truncate(boundary);
                midpoints.clear();
                None
            }
        }
    };
    let dense_tris = if dense {
        swept(&mut limit, &mut verts, &mut midpoints)
    } else {
        None
    };
    let mut from_sweep = dense_tris.is_some();
    let tris = match dense_tris {
        Some(tris) => tris,
        None => {
            let cap = triangulate_profile(&area)?;
            let first_triangles = |verts: &LocalVerts| -> Vec<[u32; 3]> {
                let mut tris: Vec<[u32; 3]> = cap
                    .iter()
                    .map(|t| {
                        [
                            index_table[t[0] as usize],
                            index_table[t[1] as usize],
                            index_table[t[2] as usize],
                        ]
                    })
                    .collect();
                // The triangulator may fan long slivers across the
                // region; flip the interior diagonals to the Delaunay
                // configuration (in the metric-scaled parameter space)
                // before refining, so subdivision starts from
                // well-shaped triangles.
                delaunay_flips(&mut tris, &verts.uvs, surface, &HashMap::new(), None, None);
                tris
            };
            let mut tris = first_triangles(&verts);
            if any_too_long(&tris, &verts)
                && !refine(&mut tris, allowance, &mut verts, &mut midpoints)
            {
                // Sliver subdivision ran out of triangles: start over
                // from the triangulation made for a dense boundary — or,
                // should that fail, keep what the allowance gave.
                verts.truncate(boundary);
                midpoints.clear();
                match swept(&mut limit, &mut verts, &mut midpoints) {
                    Some(t) => {
                        from_sweep = true;
                        tris = t;
                    }
                    None => {
                        tris = first_triangles(&verts);
                        refine(&mut tris, allowance, &mut verts, &mut midpoints);
                    }
                }
            }
            tris
        }
    };

    // Conform every edge to the midpoints its neighbours inserted.
    let mut conformed = conform(tris, &midpoints, verts.len(), pool.face_triangles)?;

    // Refinement splits only the too-long edges, which leaves the
    // diagonals of the split triangles arbitrary: flip again. (Not the
    // swept triangles: across the sweep they are as short as the
    // boundary allows, and flipping for shape would lengthen them.)
    if !from_sweep {
        delaunay_flips(
            &mut conformed,
            &verts.uvs,
            surface,
            &midpoints,
            Some(steps),
            None,
        );
    }

    let conformed = upright_triangles(conformed, surface, steps, limit, &mut midpoints, &mut verts);
    // Whether refinement got to the end: no edge left longer than a
    // step (the allowance, or the round limit, stops it short), and no
    // strip left uncut.
    let within_steps = !any_too_long(&conformed, &verts) && (strips_whole.get() || !from_sweep);

    // Emit with welding and chord registration.
    let LocalVerts { kinds, uvs, pos } = verts;
    let mut mesh_id: Vec<Option<u32>> = vec![None; kinds.len()];
    let mut resolve = |i: usize, pool: &mut VertexPool| -> u32 {
        if let Some(id) = mesh_id[i] {
            return id;
        }
        let id = match kinds[i] {
            Local::Loop { id, .. } => id,
            Local::Cross { a, b, t } => {
                let key = (a, b, (t * 1e9).round() as i64);
                if let Some(&id) = pool.chord_weld.get(&key) {
                    id
                } else {
                    let id = pool.push_raw(pos[i]);
                    pool.chord_weld.insert(key, id);
                    pool.chord_points.entry((a, b)).or_default().push((t, id));
                    id
                }
            }
            Local::Grid => {
                let (ku, kv) = surface.weld_key(uvs[i]);
                let key = (surface_key, ku, kv);
                if let Some(&id) = pool.param_weld.get(&key) {
                    id
                } else {
                    let id = pool.push_raw(pos[i]);
                    pool.param_weld.insert(key, id);
                    id
                }
            }
        };
        mesh_id[i] = Some(id);
        id
    };
    for t in conformed {
        let a = resolve(t[0] as usize, pool);
        let b = resolve(t[1] as usize, pool);
        let c = resolve(t[2] as usize, pool);
        if a == b || b == c || c == a {
            continue; // collapsed onto a pole / seam point
        }
        if reversed {
            out.push([a, c, b]);
        } else {
            out.push([a, b, c]);
        }
    }
    Ok(within_steps)
}

/// One refinement round: every triangle edge `split` selects is cut at
/// its (shared) midpoint vertex. Returns the new triangles and whether
/// anything was cut. A triangle and its neighbour see the same answer
/// for their common edge, so the result has no hanging vertex along
/// edges cut in this round.
fn split_round(
    tris: &[[u32; 3]],
    surface: &ParamSurface,
    midpoints: &mut HashMap<(u32, u32), u32>,
    verts: &mut LocalVerts,
    split: &dyn Fn(&[Uv], u32, u32) -> bool,
) -> (Vec<[u32; 3]>, bool) {
    let mut next: Vec<[u32; 3]> = Vec::with_capacity(tris.len());
    let mut changed = false;
    for t in tris {
        let long = [
            split(&verts.uvs, t[0], t[1]),
            split(&verts.uvs, t[1], t[2]),
            split(&verts.uvs, t[2], t[0]),
        ];
        if !long.iter().any(|&l| l) {
            next.push(*t);
            continue;
        }
        changed = true;
        let mut mid = |a: u32, b: u32| -> u32 { midpoint(a, b, surface, midpoints, verts) };
        let [a, b, c] = *t;
        match long {
            [true, true, true] => {
                let (ab, bc, ca) = (mid(a, b), mid(b, c), mid(c, a));
                next.extend([[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]]);
            }
            _ => {
                // Rotate so the first edge is long.
                let (a, b, c, l1, l2) = if long[0] {
                    (a, b, c, long[1], long[2])
                } else if long[1] {
                    (b, c, a, long[2], long[0])
                } else {
                    (c, a, b, long[0], long[1])
                };
                let ab = mid(a, b);
                match (l1, l2) {
                    (false, false) => next.extend([[a, ab, c], [ab, b, c]]),
                    (true, false) => {
                        let bc = mid(b, c);
                        next.extend([[a, ab, c], [ab, bc, c], [ab, b, bc]]);
                    }
                    (false, true) => {
                        let ca = mid(c, a);
                        next.extend([[a, ab, ca], [ab, c, ca], [ab, b, c]]);
                    }
                    (true, true) => unreachable!(),
                }
            }
        }
    }
    (next, changed)
}

/// Cut every triangle edge that has a midpoint vertex (a neighbour
/// inserted it) until none is left.
fn conform(
    tris: Vec<[u32; 3]>,
    midpoints: &HashMap<(u32, u32), u32>,
    vertex_count: usize,
    face_triangles: usize,
) -> Result<Vec<[u32; 3]>, GeometryError> {
    let mut conformed: Vec<[u32; 3]> = Vec::with_capacity(tris.len());
    let mut stack = tris;
    while let Some(t) = stack.pop() {
        let mut split = false;
        for i in 0..3 {
            let (x, y, z) = (t[i], t[(i + 1) % 3], t[(i + 2) % 3]);
            let key = if x < y { (x, y) } else { (y, x) };
            if let Some(&m) = midpoints.get(&key) {
                stack.push([x, m, z]);
                stack.push([m, y, z]);
                split = true;
                break;
            }
        }
        if !split {
            conformed.push(t);
        }
        if conformed.len() + stack.len()
            > face_triangles
                .saturating_mul(4)
                .saturating_add(4 * vertex_count)
        {
            return Err(GeometryError::BadCoordinates);
        }
    }
    Ok(conformed)
}

/// Rounds of [`upright_triangles`], each halving the offending spans.
const MAX_UPRIGHT_ROUNDS: usize = 6;

/// Most triangles [`upright_triangles`] re-pairs as a whole piece, all
/// rounds together. Past that, a round re-pairs only around the vertices
/// it made and the next looks only at the triangles those touch, so a
/// large mesh costs a round in proportion to what is mended.
const MAX_UPRIGHT_WORK: usize = 1 << 17;

/// The smallest span, in steps, an edge is still bisected at to stand a
/// triangle upright.
const UPRIGHT_FLOOR: f64 = 1.0 / 64.0;

/// A triangle stands on edge when the cosine between its normal and the
/// nearest corner normal is below this fraction of the smallest cosine
/// between two corner normals.
const UPRIGHT_COSINE: f64 = 0.95;

/// Mend the triangles that stand on edge to the surface.
///
/// A flat triangle approximates the surface under it when its plane is
/// close to the tangent planes at its corners. Three corners strung
/// along one curved parameter line — a triangle lying along a
/// cylinder's circumference — span a plane that contains the curve's
/// chord and its sagitta instead: nearly perpendicular to the surface,
/// with an area (chord × sagitta) the surface has no counterpart for.
/// The test is on the normals: such a triangle's normal makes a larger
/// angle with all three corner normals than they make with each other.
/// (A well-shaped triangle's normal lies between its corner normals
/// however coarse the steps, and one straddling a crease has corner
/// normals that differ.)
///
/// Such triangles arise where a part of the face is thinner than the
/// sagitta of the edges along it — a narrow band whose one side has
/// edges a whole step long: each of those edges, with a vertex of the
/// other side, lies almost flat along the band. The cure is to cut the
/// long edge at its midpoint on the surface (halving the span quarters
/// the sagitta) and to let the neighbouring triangles regroup around
/// the new vertex by Delaunay flips. Only a triangle's widest edge, in
/// steps, is cut, and only when the triangle is no needle: a needle (one
/// edge much shorter than the others) hangs from a far vertex that
/// needs a nearer neighbour, which cutting the needle does not give it
/// and the flips do. Edges below [`UPRIGHT_FLOOR`] of a step are left,
/// as are triangles at a pole or apex, where the corner normal is
/// undefined, and triangles with no area in parameter space.
fn upright_triangles(
    mut tris: Vec<[u32; 3]>,
    surface: &ParamSurface,
    steps: (Option<f64>, Option<f64>),
    allowance: usize,
    midpoints: &mut HashMap<(u32, u32), u32>,
    verts: &mut LocalVerts,
) -> Vec<[u32; 3]> {
    if steps.0.is_none() && steps.1.is_none() {
        return tris;
    }
    let span = |uvs: &[Uv], a: u32, b: u32| -> f64 {
        span_in_steps(steps, uvs[a as usize], uvs[b as usize])
    };
    let metric = surface.metric();
    // Corner normals, computed on demand: `None` inside for a point
    // where the parameterisation is singular.
    let mut normals: Vec<Option<Option<[f64; 3]>>> = Vec::new();
    let mut normal_at = |i: u32, verts: &LocalVerts| -> Option<[f64; 3]> {
        if normals.len() < verts.len() {
            normals.resize(verts.len(), None);
        }
        *normals[i as usize].get_or_insert_with(|| {
            let (du, dv) = surface.partials(verts.uvs[i as usize]);
            let len = |v: [f64; 3]| super::dot_raw(v, v).sqrt();
            if !(len(du) > 1e-6 * metric.0 && len(dv) > 1e-6 * metric.1) {
                return None;
            }
            let n = super::cross_raw(du, dv);
            let l = len(n);
            (l > 1e-6 * len(du) * len(dv)).then(|| [n[0] / l, n[1] / l, n[2] / l])
        })
    };
    // The pass mends a few triangles; it is not allowed to remesh.
    let allowance = allowance.min(tris.len() + tris.len() / 2 + 1024);
    let mut on_cut: Vec<bool> = Vec::new();
    let mut flipped_over = 0usize;
    // Past the whole-piece allowance, the first vertex the round before
    // made: only triangles with a newer corner are looked at again.
    let mut newer: Option<usize> = None;
    for _ in 0..MAX_UPRIGHT_ROUNDS {
        flipped_over += tris.len();
        if tris.len() > allowance {
            break;
        }
        let local = flipped_over > MAX_UPRIGHT_WORK;
        let mut cut: std::collections::HashSet<(u32, u32)> = std::collections::HashSet::new();
        for t in &tris {
            if let Some(first) = newer
                && t.iter().all(|&v| (v as usize) < first)
            {
                continue;
            }
            let [a, b, c] = t.map(|i| verts.pos[i as usize]);
            let e1 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let e2 = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
            let e3 = [c[0] - b[0], c[1] - b[1], c[2] - b[2]];
            let n = super::cross_raw(e1, e2);
            let twice = super::dot_raw(n, n).sqrt();
            let longest = super::dot_raw(e1, e1)
                .max(super::dot_raw(e2, e2))
                .max(super::dot_raw(e3, e3));
            let has_area = twice > 1e-12 * longest;
            if !has_area {
                continue; // nothing stands anywhere
            }
            // The edges by span: the widest is the one to cut, the
            // narrowest tells a needle.
            let spans = [0, 1, 2].map(|i| span(&verts.uvs, t[i], t[(i + 1) % 3]));
            let widest = (0..3).fold(0, |w, i| if spans[i] > spans[w] { i } else { w });
            let narrowest = spans[0].min(spans[1]).min(spans[2]);
            if !(spans[widest] >= UPRIGHT_FLOOR && narrowest >= 0.25 * spans[widest]) {
                continue;
            }
            // Three corners on one parameter line (up to rounding) span
            // no region of the surface.
            let [pa, pb, pc] = t.map(|i| {
                let uv = verts.uvs[i as usize];
                [uv[0] * metric.0, uv[1] * metric.1]
            });
            let (d1, d2, d3) = (
                [pb[0] - pa[0], pb[1] - pa[1]],
                [pc[0] - pa[0], pc[1] - pa[1]],
                [pc[0] - pb[0], pc[1] - pb[1]],
            );
            let flat = (d1[0] * d2[1] - d1[1] * d2[0]).abs();
            let reach = (d1[0] * d1[0] + d1[1] * d1[1])
                .max(d2[0] * d2[0] + d2[1] * d2[1])
                .max(d3[0] * d3[0] + d3[1] * d3[1]);
            let spans_a_region = flat > 1e-9 * reach;
            if !spans_a_region {
                continue;
            }
            let (Some(na), Some(nb), Some(nc)) = (
                normal_at(t[0], verts),
                normal_at(t[1], verts),
                normal_at(t[2], verts),
            ) else {
                continue;
            };
            let dot = super::dot_raw;
            let own = dot(n, na).max(dot(n, nb)).max(dot(n, nc)) / twice;
            let among = dot(na, nb).min(dot(nb, nc)).min(dot(nc, na));
            if own >= UPRIGHT_COSINE * among {
                continue;
            }
            let (x, y) = (t[widest], t[(widest + 1) % 3]);
            cut.insert((x.min(y), x.max(y)));
        }
        if cut.is_empty() {
            break;
        }
        on_cut.clear();
        on_cut.resize(verts.len(), false);
        for &(a, b) in &cut {
            on_cut[a as usize] = true;
            on_cut[b as usize] = true;
        }
        // A triangle and its neighbour both see a cut edge, so the round
        // leaves no hanging vertex; and no edge that is left has a
        // midpoint on record (the triangles were conformed on entry, and
        // no flip makes an edge that has one).
        let made_from = verts.len();
        let (next, _) = split_round(&tris, surface, midpoints, verts, &|_, a, b| {
            on_cut[a as usize] && on_cut[b as usize] && cut.contains(&(a.min(b), a.max(b)))
        });
        tris = next;
        if local {
            let seeds: Vec<usize> = (0..tris.len())
                .filter(|&i| tris[i].iter().any(|&v| v as usize >= made_from))
                .collect();
            delaunay_flips(
                &mut tris,
                &verts.uvs,
                surface,
                midpoints,
                Some(steps),
                Some(&seeds),
            );
            newer = Some(made_from);
        } else {
            delaunay_flips(&mut tris, &verts.uvs, surface, midpoints, Some(steps), None);
        }
    }
    tris
}

/// Most points a slit gets towards one end, each half as far from it as
/// the one before.
const MAX_SLIT_GRADING: usize = 16;

/// Most strips [`cut_into_strips`] cuts a piece into (its vertices are
/// bounded by the face's triangle allowance).
const MAX_STRIPS: usize = 100_000;

/// A first triangulation for a piece whose boundary is sampled much more
/// finely than the surface steps: no triangle spans much more than a
/// step along a curved parameter, and none is a sliver lying along one.
///
/// * Every boundary edge longer than a step is bisected until none is
///   (the midpoints refinement would insert anyway), and so is every
///   edge several times longer than the boundary's average.
/// * The polygon is then swept *along* a curved parameter — `u` when it
///   has a step — instead of triangulated for shape. A sweep joins each
///   vertex to the vertices that arrived since the last one on the
///   opposite side of its span, so with both sides advancing by at most
///   a step, no triangle is longer than that along the sweep; the
///   triangles stand across the sweep direction, corner to corner
///   between the two sides, whatever the density of either.
/// * When the other parameter is curved as well (a sphere, a torus),
///   the region is first cut into strips one step tall: on every line
///   of that parameter one step apart, the boundary edges crossing it
///   get a vertex there, and the stretch of the line inside the region
///   becomes a slit (an edge with the region on both sides) through
///   grid points one step apart. The sweep cannot join vertices across
///   a slit, so no triangle is taller than a strip.
///
/// Returns counter-clockwise triangles over the local vertices (new
/// ones appended to `verts`) and whether the strips were all cut (not
/// when `extra_points` ran out: the triangles then span several steps
/// across the sweep, and bisecting them leaves slivers along it), or
/// `None` when the sweep refuses the rings.
fn dense_triangulation(
    surface: &ParamSurface,
    steps: (Option<f64>, Option<f64>),
    rings: &[Vec<u32>],
    extra_points: usize,
    midpoints: &mut HashMap<(u32, u32), u32>,
    verts: &mut LocalVerts,
) -> Option<(Vec<[u32; 3]>, bool)> {
    let step = [steps.0, steps.1];
    let too_long =
        |a: Uv, b: Uv| (0..2).any(|k| step[k].is_some_and(|s| (a[k] - b[k]).abs() > s * 1.0001));
    // The sweep axis, and the other one.
    let axis = if step[0].is_some() { 0 } else { 1 };
    let other = 1 - axis;

    let budget = verts.len() + extra_points;
    let on_loop = |verts: &LocalVerts, v: u32| !matches!(verts.kinds[v as usize], Local::Grid);
    // What counts as a long edge of the face's loops: several times the
    // average, measured before anything is added.
    let even = {
        let (mut total, mut count) = (0.0, 0usize);
        for ring in rings {
            for i in 0..ring.len() {
                let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
                if on_loop(verts, a) && on_loop(verts, b) {
                    total += span_in_steps(steps, verts.uvs[a as usize], verts.uvs[b as usize]);
                    count += 1;
                }
            }
        }
        DENSE_VERTICES_PER_STEP * total / count.max(1) as f64
    };
    let mut split: Vec<Vec<u32>> = rings.to_vec();

    // Strips across the sweep, when that direction is curved too. (Cut
    // before any edge is bisected: a seam then gets its vertices where
    // the strips end, the same on both of its sides.)
    let mut whole = true;
    if let (Some(sa), Some(so)) = (step[axis], step[other]) {
        whole = cut_into_strips(surface, &mut split, axis, sa, so, extra_points, verts);
    }

    // Bisect the long boundary edges: those over a step, and those much
    // longer than the loops' edges are on average. The sweep joins a
    // vertex to everything that arrived on the other side of its span
    // since that side's last vertex, so one long edge facing a finely
    // sampled side gets a fan of needles along the sweep — standing on
    // edge wherever the two sides are closer than the edge's sagitta.
    // (Only edges between two vertices of the face's own loops are
    // evened out: a seam or a pole line the clipping added faces nothing
    // but its own other side.)
    let uneven = |verts: &LocalVerts, a: u32, b: u32| {
        on_loop(verts, a)
            && on_loop(verts, b)
            && span_in_steps(steps, verts.uvs[a as usize], verts.uvs[b as usize])
                > even.max(UPRIGHT_FLOOR)
    };
    for ring in split.iter_mut().take(rings.len()) {
        let mut out: Vec<u32> = Vec::with_capacity(ring.len());
        for i in 0..ring.len() {
            let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
            out.push(a);
            // Depth-first over the halves, left to right.
            let mut pending: Vec<(u32, u32, u32)> = vec![(a, b, 0)];
            while let Some((x, y, depth)) = pending.pop() {
                if x == u32::MAX {
                    out.push(y);
                    continue;
                }
                let long =
                    too_long(verts.uvs[x as usize], verts.uvs[y as usize]) || uneven(verts, x, y);
                if !long || depth >= 24 || verts.len() >= budget {
                    continue;
                }
                let m = midpoint(x, y, surface, midpoints, verts);
                pending.push((m, y, depth + 1));
                pending.push((u32::MAX, m, 0));
                pending.push((x, m, depth + 1));
            }
        }
        *ring = out;
    }

    // Sweep along `axis`: the sweep runs up its second coordinate.
    let (mu, mv) = surface.metric();
    let metric = [mu, mv];
    let mut pts: Vec<[f64; 2]> = verts
        .uvs
        .iter()
        .map(|uv| [uv[other] * metric[other], uv[axis] * metric[axis]])
        .collect();
    // The sweep decides by exact arithmetic: vertices meant to lie on
    // one parameter line (a rim, a seam, a meridian) but a rounding
    // apart would be joined into triangles with no area in parameter
    // space — and, along a curved line, a real one in space. Rounding
    // the coordinates to a grid far below any feature puts them back on
    // their line.
    let extent = pts
        .iter()
        .fold(0.0f64, |m, p| m.max(p[0].abs()).max(p[1].abs()));
    if extent > 0.0 && extent.is_finite() {
        let grid = 2f64.powi((extent * 1e-11).log2().round() as i32);
        if grid > 0.0 && grid.is_finite() {
            for p in &mut pts {
                *p = [(p[0] / grid).round() * grid, (p[1] / grid).round() * grid];
            }
        }
    }
    let mut tris = super::sweep::triangulate(&pts, &split).ok()?;
    let ring_points =
        |ring: &Vec<u32>| -> Vec<[f64; 2]> { ring.iter().map(|&i| pts[i as usize]).collect() };
    let region = super::RegionArea::of(&ProfileArea {
        outer: ring_points(&split[0]),
        holes: split[1..].iter().map(ring_points).collect(),
    });
    if !region.is_covered_by(&pts, &tris) {
        return None;
    }
    if axis == 0 {
        // (v, u) mirrors (u, v): restore the winding.
        for t in &mut tris {
            t.swap(1, 2);
        }
    }
    Some((tris, whole))
}

/// Cut the region inside `rings` into strips along `axis`, at most one
/// step `so` of the `other` parameter tall: on each of a set of evenly
/// spaced lines of that parameter, every ring edge crossing the line gets a vertex
/// there (an edge that starts on the line lends its own), and each
/// stretch of the line inside the rings becomes a slit between two such
/// vertices, through the grid points one step `sa` apart between them
/// (and closer ones towards its ends, down to the boundary's own
/// spacing). A slit is a ring that goes along the stretch and back. At most
/// `most` vertices are added; a line that would exceed that, or whose
/// crossings do not pair up, is left out. `false` when some line was
/// left out for want of vertices.
fn cut_into_strips(
    surface: &ParamSurface,
    rings: &mut Vec<Vec<u32>>,
    axis: usize,
    sa: f64,
    so: f64,
    most: usize,
    verts: &mut LocalVerts,
) -> bool {
    let other = 1 - axis;
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for &i in rings.iter().flatten() {
        let uv = verts.uvs[i as usize];
        for k in 0..2 {
            lo[k] = lo[k].min(uv[k]);
            hi[k] = hi[k].max(uv[k]);
        }
    }
    // The lines: strictly between the lowest and the highest vertex,
    // dividing that range evenly into strips of at most a step — a line
    // at a fixed multiple of the step could pass just inside the
    // boundary and leave a strip much thinner than it is long. Where the
    // parameter indexes the samples of a profile the lines are the
    // samples themselves (whole numbers), the surface's creases.
    let levels: Vec<f64> = if surface.index_axis() == Some(other) {
        let (first, last) = (
            (lo[other] / so).floor() + 1.0,
            (hi[other] / so).ceil() - 1.0,
        );
        let few = last - first < MAX_STRIPS as f64;
        if !few {
            return false;
        }
        (0..(last - first + 1.0).max(0.0) as usize)
            .map(|r| (first + r as f64) * so)
            .collect()
    } else {
        let strips = ((hi[other] - lo[other]) / so * (1.0 - 1e-9)).ceil();
        let few = strips < MAX_STRIPS as f64;
        if !few {
            return false;
        }
        let strips = strips.max(1.0) as usize;
        (1..strips)
            .map(|r| lo[other] + (hi[other] - lo[other]) * (r as f64 / strips as f64))
            .collect()
    };
    let rows = levels.len();
    let columns = ((hi[axis] - lo[axis]) / sa).max(1.0);
    if rows == 0 {
        return true;
    }
    if rows as f64 * (columns + 2.0) > most as f64 {
        return false;
    }
    // Whether every line was cut along: one left out for want of
    // vertices leaves triangles as tall as two strips, or more.
    let mut whole = true;
    let (mu, mv) = surface.metric();
    let metric = [mu, mv];

    /// A ring edge crossing a line.
    struct Crossing {
        /// Position along the line.
        x: f64,
        ring: u32,
        /// The edge, by the ring position of its first vertex.
        edge: u32,
        /// Fraction of the edge at the line.
        t: f64,
    }
    let mut crossings: Vec<Vec<Crossing>> = (0..rows).map(|_| Vec::new()).collect();
    let edge_count: usize = rings.iter().map(Vec::len).sum();
    let mut left = 4 * edge_count + 4 * most;
    for (r, ring) in rings.iter().enumerate() {
        for i in 0..ring.len() {
            let a = verts.uvs[ring[i] as usize];
            let b = verts.uvs[ring[(i + 1) % ring.len()] as usize];
            let (low, high) = (a[other].min(b[other]), a[other].max(b[other]));
            // The lines at heights in [low, high): the half-open rule of
            // an even-odd scan.
            let from = levels.partition_point(|&l| l < low);
            let to = levels.partition_point(|&l| l < high);
            for (row, &level) in levels.iter().enumerate().take(to).skip(from) {
                if left == 0 {
                    return false;
                }
                left -= 1;
                let t = (level - a[other]) / (b[other] - a[other]);
                crossings[row].push(Crossing {
                    x: a[axis] + t * (b[axis] - a[axis]),
                    ring: r as u32,
                    edge: i as u32,
                    t,
                });
            }
        }
    }
    // Vertices to insert into ring edges: (ring, edge, fraction, vertex).
    let mut inserted: Vec<(u32, u32, f64, u32)> = Vec::new();
    let mut slits: Vec<Vec<u32>> = Vec::new();
    let mut budget = most;
    for (row, xs) in crossings.iter_mut().enumerate() {
        if xs.len() % 2 == 1 {
            continue;
        }
        xs.sort_by(|p, q| p.x.total_cmp(&q.x));
        let level = levels[row];
        for pair in xs.as_chunks::<2>().0 {
            let (k0, k1) = (
                ((pair[0].x + 0.5 * sa) / sa).ceil(),
                ((pair[1].x - 0.5 * sa) / sa).floor(),
            );
            let between = (k1 - k0 + 1.0).max(0.0);
            if pair[1].x <= pair[0].x {
                continue;
            }
            // (The grid points alone must fit before any is listed.)
            if between + 2.0 > budget as f64 {
                whole = false;
                continue;
            }
            // The crossing's vertex: an end of the edge when the line
            // passes through it, a new vertex on the edge otherwise.
            let mut end = |c: &Crossing, verts: &mut LocalVerts| -> u32 {
                let ring = &rings[c.ring as usize];
                let (a, b) = (
                    ring[c.edge as usize],
                    ring[(c.edge as usize + 1) % ring.len()],
                );
                if c.t <= 1e-9 {
                    a
                } else if c.t >= 1.0 - 1e-9 {
                    b
                } else {
                    let v = edge_point(a, b, c.t, surface, verts);
                    inserted.push((c.ring, c.edge, c.t, v));
                    v
                }
            };
            // Positions along the line: the grid points (none within
            // half a step of an end), and towards an end the boundary
            // meets at a shallow angle a run of points closing in on it
            // by halves, down to the length of the boundary edge
            // crossed there. A slit that ran alongside a finely sampled
            // boundary with one long edge would be joined to it by a
            // fan of needles.
            let mut along: Vec<f64> = Vec::new();
            let mut k = k0;
            while k <= k1 {
                along.push(k * sa);
                k += 1.0;
            }
            // How far along the line the boundary edge crossed reaches
            // — when it crosses at a shallow angle. A boundary crossing
            // steeply needs no closing in on: its vertices near the line
            // are near the slit's end, not along the slit.
            let reach = |c: &Crossing| -> f64 {
                let ring = &rings[c.ring as usize];
                let a = verts.uvs[ring[c.edge as usize] as usize];
                let b = verts.uvs[ring[(c.edge as usize + 1) % ring.len()] as usize];
                let along = (a[axis] - b[axis]).abs();
                let across = (a[other] - b[other]).abs() * metric[other] / metric[axis];
                if along > across { along } else { 0.0 }
            };
            let graded = |from: f64, to: f64, finest: f64| -> Vec<f64> {
                // Points from `from` towards `to`: the gap halved until
                // it is down to `finest`, nearest to `from` first.
                let gap = to - from;
                let mut out = Vec::new();
                let mut part = 0.5;
                while out.len() < MAX_SLIT_GRADING
                    && finest > 0.0
                    && (gap * part).abs() > finest
                    && (gap * part).abs() > 1e-9 * sa
                {
                    out.push(from + gap * part);
                    part *= 0.5;
                }
                out.reverse();
                out
            };
            let (x0, x1) = (pair[0].x, pair[1].x);
            let (inner0, inner1) = match (along.first(), along.last()) {
                (Some(&f), Some(&l)) => (f, l),
                // No grid point: each end grades towards the middle.
                _ => (0.5 * (x0 + x1), 0.5 * (x0 + x1)),
            };
            let mut positions = graded(x0, inner0, reach(&pair[0]));
            if along.is_empty() && x1 - x0 > 1e-9 * sa {
                positions.push(inner0);
            }
            positions.extend(along);
            let mut tail = graded(x1, inner1, reach(&pair[1]));
            tail.reverse();
            positions.extend(tail);
            // No stretch of the slit longer than a step: a longer one
            // would be bisected later, and with it the fan of triangles
            // joining its end to the boundary.
            let mut spaced: Vec<f64> = Vec::with_capacity(positions.len() + 2);
            let mut last = x0;
            for &x in positions.iter().chain(core::iter::once(&x1)) {
                let parts = ((x - last) / sa * (1.0 - 1e-9)).ceil().clamp(1.0, 8.0);
                for part in 1..parts as usize {
                    spaced.push(last + (x - last) * (part as f64 / parts));
                }
                if x < x1 {
                    spaced.push(x);
                }
                last = x;
            }
            let positions = spaced;
            // What the slit adds: its inner points and its two ends.
            if positions.len() + 2 > budget {
                whole = false;
                continue;
            }
            budget -= positions.len() + 2;
            let mut path: Vec<u32> = vec![end(&pair[0], verts)];
            for x in positions {
                let mut uv = [0.0; 2];
                uv[axis] = x;
                uv[other] = level;
                path.push(verts.push(Local::Grid, uv, surface.eval(uv)));
            }
            path.push(end(&pair[1], verts));
            if path[0] == path[path.len() - 1] {
                continue;
            }
            let back: Vec<u32> = path[1..path.len() - 1].iter().rev().copied().collect();
            path.extend(back);
            slits.push(path);
        }
    }
    // Rebuild the rings with their new vertices, each edge's in order.
    inserted.sort_by(|p, q| (p.0, p.1).cmp(&(q.0, q.1)).then(p.2.total_cmp(&q.2)));
    let mut at = 0;
    for (r, ring) in rings.iter_mut().enumerate() {
        if !inserted[at..].first().is_some_and(|i| i.0 as usize == r) {
            continue;
        }
        let mut out: Vec<u32> = Vec::with_capacity(ring.len() + 8);
        for (i, &v) in ring.iter().enumerate() {
            out.push(v);
            while at < inserted.len()
                && (inserted[at].0 as usize, inserted[at].1 as usize) == (r, i)
            {
                out.push(inserted[at].3);
                at += 1;
            }
        }
        *ring = out;
    }
    rings.extend(slits);
    whole
}

/// Flip interior edges of a parameter-space triangulation until every
/// flippable edge is locally Delaunay (no opposite vertex inside the
/// circumcircle of its neighbour), measured in the metric-scaled
/// parameter plane. Edges owned by a single triangle — the region
/// boundary, loop chords, seam and pole lines — are never touched, so
/// no shared chord changes and no T-junction can appear; a flip only
/// re-pairs two triangles of this piece. On a sampled-profile surface
/// (`index_axis`) a diagonal may not cross a profile sample — the
/// surface creases there, and a triangle spanning the crease would cut
/// its corner. A diagonal between two parameter images of one surface
/// point (seam or pole) is never created either — it would weld to
/// nothing, nor is one that refinement already subdivided (`split`:
/// its midpoint vertex sits on that segment). Bounded in flips: 32 per
/// triangle looked at, a million at most. With `seeds`, only those
/// triangles are looked at to begin with (and whatever a flip changes):
/// the regrouping around a few new vertices of a large mesh.
fn delaunay_flips(
    tris: &mut [[u32; 3]],
    uvs: &[Uv],
    surface: &ParamSurface,
    split: &HashMap<(u32, u32), u32>,
    steps: Option<(Option<f64>, Option<f64>)>,
    seeds: Option<&[usize]>,
) {
    // After refinement, a flip may not trade a diagonal within the
    // refinement steps for one that exceeds them (the parameter-space
    // metric is only approximate, so its Delaunay choice can be a long
    // chord that sags off the surface).
    let too_long = |x: u32, y: u32| -> bool {
        let Some((su, sv)) = steps else { return false };
        let (a, b) = (uvs[x as usize], uvs[y as usize]);
        su.is_some_and(|s| (a[0] - b[0]).abs() > s * 1.0001)
            || sv.is_some_and(|s| (a[1] - b[1]).abs() > s * 1.0001)
    };
    let scale = surface.metric();
    let index_axis = surface.index_axis();
    let key = |i: u32| surface.weld_key(uvs[i as usize]);
    let p = |i: u32| -> Uv {
        let uv = uvs[i as usize];
        [uv[0] * scale.0, uv[1] * scale.1]
    };
    let orient =
        |a: Uv, b: Uv, c: Uv| (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    // > 0 when `d` lies strictly inside the circumcircle of the
    // counter-clockwise triangle `a b c`.
    let incircle = |a: Uv, b: Uv, c: Uv, d: Uv| -> f64 {
        let (ax, ay) = (a[0] - d[0], a[1] - d[1]);
        let (bx, by) = (b[0] - d[0], b[1] - d[1]);
        let (cx, cy) = (c[0] - d[0], c[1] - d[1]);
        let (a2, b2, c2) = (ax * ax + ay * ay, bx * bx + by * by, cx * cx + cy * cy);
        let det = ax * (by * c2 - b2 * cy) - ay * (bx * c2 - b2 * cx) + a2 * (bx * cy - by * cx);
        // Relative to the configuration's size⁴: exactly cocircular
        // points (a regular grid) must not flip back and forth.
        let size2 = a2 + b2 + c2;
        det - 1e-9 * size2 * size2
    };
    // Lawson's walk from a fan can take O(n²) flips on n triangles.
    let n = seeds.map_or(tris.len(), <[usize]>::len);
    let mut budget = (n * 32).clamp(64, 1 << 20);
    // Per triangle and edge slot (the edge from corner `i` to the next),
    // the triangle on the edge's other side, maintained across flips: a
    // flip then costs a handful of array writes, where looking the
    // neighbour up by its edge cost several times the arithmetic.
    let mut across = triangle_neighbours(tris, uvs.len());
    // The slot of `t` whose edge starts at vertex `v`.
    let slot = |t: &[u32; 3], v: u32| (0..3).find(|&k| t[k] == v);
    // Lawson's walk: every triangle is checked, and a flip re-queues
    // the two triangles it changed.
    let (mut queued, mut stack) = match seeds {
        None => (vec![true; tris.len()], (0..tris.len()).rev().collect()),
        Some(seeds) => {
            let mut queued = vec![false; tris.len()];
            for &ti in seeds {
                queued[ti] = true;
            }
            let stack: Vec<usize> = seeds.iter().rev().copied().collect();
            (queued, stack)
        }
    };
    while let Some(ti) = stack.pop() {
        queued[ti] = false;
        for i in 0..3 {
            let t = tris[ti];
            let (a, b, c) = (t[i], t[(i + 1) % 3], t[(i + 2) % 3]);
            let tj = across[ti][i];
            if tj == NO_TRIANGLE {
                continue; // boundary edge
            }
            let tj = tj as usize;
            if tj == ti {
                continue;
            }
            let u = tris[tj];
            let Some(k) = (0..3).find(|&k| u[k] == b && u[(k + 1) % 3] == a) else {
                continue;
            };
            let d = u[(k + 2) % 3];
            if d == c || d == a || d == b {
                continue;
            }
            let (pa, pb, pc, pd) = (p(a), p(b), p(c), p(d));
            // Both triangles counter-clockwise and the quad strictly
            // convex (a, b on opposite sides of the new diagonal).
            if orient(pa, pb, pc) <= 0.0 || orient(pb, pa, pd) <= 0.0 {
                continue;
            }
            if orient(pc, pd, pa) * orient(pc, pd, pb) >= 0.0 {
                continue;
            }
            if incircle(pa, pb, pc, pd) <= 0.0 {
                continue;
            }
            if !split.is_empty() && split.contains_key(&(c.min(d), c.max(d))) {
                continue;
            }
            if too_long(c, d) && !too_long(a, b) {
                continue;
            }
            let (kc, kd) = (key(c), key(d));
            if kc == kd || kd == key(a) || kd == key(b) || kc == key(a) || kc == key(b) {
                continue; // a degenerate triangle after welding
            }
            if let Some(k) = index_axis {
                let (x, y) = (uvs[c as usize][k], uvs[d as usize][k]);
                let (lo, hi) = (x.min(y), y.max(x));
                if (hi - 1e-9).ceil() - (lo + 1e-9).floor() > 1.0 {
                    continue; // the new diagonal would cross a crease
                }
            }
            // Flip: (a b c) + (b a d) → (a d c) + (d b c). The four
            // outer edges keep their far sides; two of them change the
            // triangle they belong to.
            let beyond_bc = across[ti][(i + 1) % 3];
            let beyond_ca = across[ti][(i + 2) % 3];
            let beyond_ad = across[tj][(k + 1) % 3];
            let beyond_db = across[tj][(k + 2) % 3];
            tris[ti] = [a, d, c];
            tris[tj] = [d, b, c];
            across[ti] = [beyond_ad, tj as u32, beyond_ca];
            across[tj] = [beyond_db, beyond_bc, ti as u32];
            // The far side of a → d now faces `ti`, that of b → c `tj`.
            for (far, from, to, start) in [(beyond_ad, tj, ti, d), (beyond_bc, ti, tj, c)] {
                if far == NO_TRIANGLE {
                    continue;
                }
                let far = far as usize;
                if let Some(e) = slot(&tris[far], start)
                    && across[far][e] == from as u32
                {
                    across[far][e] = to as u32;
                }
            }
            for idx in [ti, tj] {
                if !queued[idx] {
                    queued[idx] = true;
                    stack.push(idx);
                }
            }
            budget -= 1;
            if budget == 0 {
                return;
            }
            break;
        }
    }
}

/// No triangle on the other side of an edge.
const NO_TRIANGLE: u32 = u32::MAX;

/// For every triangle and edge slot (the directed edge from corner `i`
/// to the next), the triangle that has the opposite directed edge, or
/// [`NO_TRIANGLE`]. An edge more than two triangles share — no proper
/// triangulation has one — goes to the last triangle listed with its
/// reverse. Linear in the triangles (times a logarithm of the largest
/// fan around one vertex).
fn triangle_neighbours(tris: &[[u32; 3]], vertex_count: usize) -> Vec<[u32; 3]> {
    // The directed edges filed under their start vertex, in triangle
    // order: the reverse of `a → b` is looked for among the few edges
    // that start at `b`, with no hashing.
    let mut start = vec![0u32; vertex_count + 1];
    for t in tris {
        for &v in t {
            start[v as usize + 1] += 1;
        }
    }
    for v in 0..vertex_count {
        start[v + 1] += start[v];
    }
    let mut free = start.clone();
    // (End vertex, triangle) of each edge.
    let mut ends: Vec<(u32, u32)> = vec![(0, 0); tris.len() * 3];
    for (ti, t) in tris.iter().enumerate() {
        for i in 0..3 {
            let slot = &mut free[t[i] as usize];
            ends[*slot as usize] = (t[(i + 1) % 3], ti as u32);
            *slot += 1;
        }
    }
    // A vertex with many edges (the hub of a fan) has them sorted, to
    // be bisected.
    const SCANNED: usize = 16;
    for v in 0..vertex_count {
        let from = &mut ends[start[v] as usize..start[v + 1] as usize];
        if from.len() > SCANNED {
            from.sort_unstable();
        }
    }
    let mut across = vec![[NO_TRIANGLE; 3]; tris.len()];
    for (ti, t) in tris.iter().enumerate() {
        for i in 0..3 {
            let (a, b) = (t[i], t[(i + 1) % 3]);
            let from = &ends[start[b as usize] as usize..start[b as usize + 1] as usize];
            // The last triangle with the edge `b → a`.
            let found = if from.len() > SCANNED {
                let end = from.partition_point(|e| e.0 <= a);
                (end > 0 && from[end - 1].0 == a).then(|| from[end - 1].1)
            } else {
                from.iter().rev().find(|e| e.0 == a).map(|e| e.1)
            };
            if let Some(tj) = found {
                across[ti][i] = tj;
            }
        }
    }
    across
}

/// The (shared) midpoint vertex of local edge `a–b` (see [`edge_point`]).
fn midpoint(
    a: u32,
    b: u32,
    surface: &ParamSurface,
    midpoints: &mut HashMap<(u32, u32), u32>,
    verts: &mut LocalVerts,
) -> u32 {
    let key = if a < b { (a, b) } else { (b, a) };
    if let Some(&m) = midpoints.get(&key) {
        return m;
    }
    // Where along the edge to split: the midpoint, unless the surface
    // prefers a breakpoint (a sampled-profile vertex) inside the edge.
    let f = surface.split_fraction(verts.uvs[a as usize], verts.uvs[b as usize]);
    let m = edge_point(a, b, f, surface, verts);
    midpoints.insert(key, m);
    m
}

/// A new vertex on local edge `a–b`, the fraction `f` of the way from
/// `a`: on the surface, at the interpolated parameters. Between two
/// points of one loop chord it is a chord point — the chord's own point
/// there, moved by as much as the surface departs from the straight
/// line between the chord's ends ([`chord_sag`]), so it follows the
/// surface along a curved parameter and is the plain interpolated point
/// along a straight one.
fn edge_point(a: u32, b: u32, f: f64, surface: &ParamSurface, verts: &mut LocalVerts) -> u32 {
    let (ua, ub) = (verts.uvs[a as usize], verts.uvs[b as usize]);
    let uv = [ua[0] + (ub[0] - ua[0]) * f, ua[1] + (ub[1] - ua[1]) * f];
    let as_pvert = |k: Local, uv: Uv| match k {
        Local::Loop { id, prev, next } => PVert::Loop { id, uv, prev, next },
        Local::Cross { a, b, t } => PVert::Cross {
            a,
            b,
            t,
            uv,
            ends: (uv, uv),
        },
        Local::Grid => PVert::Grid { uv },
    };
    let pa = as_pvert(verts.kinds[a as usize], ua);
    let pb = as_pvert(verts.kinds[b as usize], ub);
    // Two parameter images of one mesh vertex (a pole line): the point
    // is that vertex again, so the triangles collapse.
    if let (PVert::Loop { id: ia, .. }, PVert::Loop { id: ib, .. }) = (&pa, &pb)
        && ia == ib
    {
        // A point inside the pole line borders no boundary chord.
        return verts.push(
            Local::Loop {
                id: *ia,
                prev: *ia,
                next: *ia,
            },
            uv,
            verts.pos[a as usize],
        );
    }
    let (kind, p) = match chord_between(&pa, &pb) {
        Some((ca, cb, ta, tb)) => {
            let (qa, qb) = (verts.pos[a as usize], verts.pos[b as usize]);
            let sag = chord_sag(surface, ua, ub, uv, f);
            (
                Local::Cross {
                    a: ca,
                    b: cb,
                    t: ta + (tb - ta) * f,
                },
                [
                    qa[0] + (qb[0] - qa[0]) * f + sag[0],
                    qa[1] + (qb[1] - qa[1]) * f + sag[1],
                    qa[2] + (qb[2] - qa[2]) * f + sag[2],
                ],
            )
        }
        None => (Local::Grid, surface.eval(uv)),
    };
    verts.push(kind, uv, p)
}

/// Split every triangle edge that runs along a loop chord on which
/// another face inserted vertices, so the faces meeting at that chord
/// share their vertices (no T-junctions across faces). Runs once per
/// Brep after all faces are meshed.
pub(super) fn repair_t_junctions(triangles: &mut Vec<[u32; 3]>, pool: &VertexPool) {
    if pool.chord_points.is_empty() {
        return;
    }
    let mut tagged: Vec<([u32; 3], u32)> = triangles.iter().map(|&t| (t, 0)).collect();
    repair_t_junctions_tagged(&mut tagged, pool);
    *triangles = tagged.into_iter().map(|(t, _)| t).collect();
}

/// [`repair_t_junctions`] over triangles carrying a tag (the caller's
/// face id): every triangle a split produces inherits its parent's tag.
pub(super) fn repair_t_junctions_tagged(triangles: &mut Vec<([u32; 3], u32)>, pool: &VertexPool) {
    if pool.chord_points.is_empty() {
        return;
    }
    // Inserted vertex → (chord, t).
    let mut on_chord: HashMap<u32, ((u32, u32), f64)> = HashMap::new();
    for (&chord, pts) in &pool.chord_points {
        for &(t, id) in pts {
            on_chord.insert(id, (chord, t));
        }
    }
    let position_on = |v: u32, chord: (u32, u32)| -> Option<f64> {
        if v == chord.0 {
            Some(0.0)
        } else if v == chord.1 {
            Some(1.0)
        } else {
            on_chord
                .get(&v)
                .and_then(|&(c, t)| if c == chord { Some(t) } else { None })
        }
    };
    // Points strictly between x and y on their common chord, ordered
    // from x to y.
    let between = |x: u32, y: u32| -> Option<Vec<u32>> {
        let chord = if let Some(&(c, _)) = on_chord.get(&x) {
            c
        } else if let Some(&(c, _)) = on_chord.get(&y) {
            c
        } else if x < y {
            (x, y)
        } else {
            (y, x)
        };
        let tx = position_on(x, chord)?;
        let ty = position_on(y, chord)?;
        let pts = pool.chord_points.get(&chord)?;
        let (lo, hi) = if tx < ty { (tx, ty) } else { (ty, tx) };
        let mut inner: Vec<(f64, u32)> = pts
            .iter()
            .filter(|&&(t, id)| t > lo && t < hi && id != x && id != y)
            .copied()
            .collect();
        if inner.is_empty() {
            return None;
        }
        inner.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(core::cmp::Ordering::Equal));
        if tx > ty {
            inner.reverse();
        }
        Some(inner.into_iter().map(|(_, id)| id).collect())
    };
    // Whether all three vertices lie on one chord: such a triangle is
    // collinear in 3-D (zero area) and would only re-fan forever.
    let chord_of = |v: u32| on_chord.get(&v).map(|&(c, _)| c);
    let all_on_one_chord = |t: &[u32; 3]| -> bool {
        let c = chord_of(t[0])
            .or_else(|| chord_of(t[1]))
            .or_else(|| chord_of(t[2]));
        match c {
            Some(c) => t.iter().all(|&v| position_on(v, c).is_some()),
            None => false,
        }
    };
    let mut out: Vec<([u32; 3], u32)> = Vec::with_capacity(triangles.len());
    let mut stack: Vec<([u32; 3], u32)> = core::mem::take(triangles);
    // Every split adds triangles; a hostile chord layout is bounded
    // by this budget (the remainder is emitted unrepaired).
    let mut budget = stack.len() * 8 + 65_536;
    while let Some((t, tag)) = stack.pop() {
        if all_on_one_chord(&t) {
            continue;
        }
        let mut split = false;
        for i in 0..3 {
            let (x, y, z) = (t[i], t[(i + 1) % 3], t[(i + 2) % 3]);
            if let Some(pts) = between(x, y) {
                let mut prev = x;
                for &p in &pts {
                    stack.push(([prev, p, z], tag));
                    prev = p;
                }
                stack.push(([prev, y, z], tag));
                split = true;
                break;
            }
        }
        if !split {
            out.push((t, tag));
        }
        budget -= 1;
        if budget == 0 {
            out.append(&mut stack);
            break;
        }
    }
    *triangles = out;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Transform;
    use crate::geometry::surfaces::{ElementarySurface, SurfaceKind};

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

    fn loop_of(points: &[Uv], wrap: Uv) -> ULoop {
        let n = points.len() as u32;
        ULoop {
            verts: points
                .iter()
                .enumerate()
                .map(|(i, &uv)| PVert::Loop {
                    id: i as u32,
                    uv,
                    prev: (i as u32 + n - 1) % n,
                    next: (i as u32 + 1) % n,
                })
                .collect(),
            wrap,
        }
    }

    /// The clipped chains as comparable numbers.
    fn chain_digest(chains: &[Chain], inside: &[Vec<PVert>]) -> Vec<Vec<[u64; 2]>> {
        let bits = |v: &PVert| [v.uv()[0].to_bits(), v.uv()[1].to_bits()];
        chains
            .iter()
            .map(|c| {
                let mut row: Vec<[u64; 2]> = c.verts.iter().map(bits).collect();
                row.push([c.t_in.to_bits(), c.t_out.to_bits()]);
                row.push([c.closed_start as u64, c.closed_end as u64]);
                row
            })
            .chain(inside.iter().map(|l| l.iter().map(bits).collect()))
            .collect()
    }

    /// A loop spread over many period copies is clipped copy by copy
    /// over just the edges each copy can reach; the chains must be the
    /// ones the plain method finds by clipping the whole loop under
    /// every shift, in the same order.
    #[test]
    fn many_period_copies_clip_like_one_by_one() {
        let tau = core::f64::consts::TAU;
        let rect = Rect {
            u0: 0.5,
            u1: 0.5 + tau,
            v0: -1.0,
            v1: 3.0,
        };
        // A helical band over twelve turns, a scribble that wanders over
        // many periods, and a small loop inside one copy.
        let mut helix: Vec<Uv> = (0..400)
            .map(|i| {
                let t = i as f64 / 399.0;
                [t * 12.0 * tau, t * 2.0]
            })
            .collect();
        let back: Vec<Uv> = helix.iter().rev().map(|p| [p[0], p[1] + 0.3]).collect();
        helix.extend(back);
        let mut noise = Noise(11);
        let mut u = 0.0;
        let scribble: Vec<Uv> = (0..3000)
            .map(|_| {
                u += (noise.next() - 0.5) * 6.0;
                [u, noise.next() * 6.0 - 2.0]
            })
            .collect();
        let small: Vec<Uv> = vec![[1.0, 0.0], [2.0, 0.0], [2.0, 1.0], [1.0, 1.0]];
        for (name, points, period_v) in [
            ("helix", &helix, None),
            ("scribble", &scribble, None),
            ("scribble, two periods", &scribble, Some(3.0)),
            ("small", &small, None),
        ] {
            let l = loop_of(points, [0.0, 0.0]);
            let run = |direct: i64| {
                let (mut chains, mut inside) = (Vec::new(), Vec::new());
                clip_loop_copies(
                    &l,
                    &rect,
                    Some(tau),
                    period_v,
                    direct,
                    &mut chains,
                    &mut inside,
                )
                .expect(name);
                chain_digest(&chains, &inside)
            };
            let (plain, filed) = (run(i64::MAX), run(0));
            assert!(
                name == "small" || plain.len() > 8,
                "{name}: {}",
                plain.len()
            );
            assert_eq!(plain, filed, "{name}");
        }
    }

    /// A loop reaching over more copies than its edges can account for
    /// is refused instead of being walked copy by copy.
    #[test]
    fn absurd_period_spans_are_refused() {
        let rect = Rect {
            u0: 0.0,
            u1: 1.0,
            v0: 0.0,
            v1: 1.0,
        };
        let l = loop_of(&[[0.0, 0.0], [1e15, 0.5], [0.0, 1.0]], [0.0, 0.0]);
        let (mut chains, mut inside) = (Vec::new(), Vec::new());
        assert!(
            clip_loop_copies(
                &l,
                &rect,
                Some(1.0),
                None,
                DIRECT_COPIES,
                &mut chains,
                &mut inside
            )
            .is_none()
        );
    }

    /// The edge index answers "which piece contains this point" as the
    /// ray-casting test does, piece by piece.
    #[test]
    fn edge_index_agrees_with_ray_casting() {
        let mut noise = Noise(5);
        // Star-shaped pieces on a grid of cells, clear of each other.
        let mut pieces: Vec<Piece> = Vec::new();
        for cell in 0..36 {
            let (cx, cy) = ((cell % 6) as f64 * 10.0, (cell / 6) as f64 * 10.0);
            let n = 3 + (noise.next() * 40.0) as usize;
            let mut outer: Vec<PVert> = (0..n)
                .map(|i| {
                    let a = core::f64::consts::TAU * i as f64 / n as f64;
                    let r = 1.0 + 3.0 * noise.next();
                    PVert::Grid {
                        uv: [cx + r * a.cos(), cy + r * a.sin()],
                    }
                })
                .collect();
            if cell % 5 == 0 {
                outer.reverse(); // orientation must not matter
            }
            pieces.push(Piece {
                outer,
                holes: Vec::new(),
            });
        }
        let index = EdgeIndex::new(&pieces);
        let mut inside = 0;
        for _ in 0..20_000 {
            let p = [noise.next() * 70.0 - 5.0, noise.next() * 70.0 - 5.0];
            let want = pieces.iter().position(|q| point_in_polygon(p, &q.outer));
            assert_eq!(index.piece_containing(p), want, "{p:?}");
            inside += want.is_some() as usize;
        }
        assert!(inside > 2_000, "{inside}");
    }

    /// An open chain end is joined to the chain starting at the same
    /// point (first in list order); one with no continuation is dropped.
    #[test]
    fn open_chains_join_in_list_order() {
        let grid = |u: f64, v: f64| PVert::Grid { uv: [u, v] };
        let chain = |pts: &[(f64, f64)], closed_start: bool, closed_end: bool, t: f64| Chain {
            verts: pts.iter().map(|&(u, v)| grid(u, v)).collect(),
            t_in: t,
            t_out: t + 0.5,
            closed_start,
            closed_end,
        };
        let mut chains = vec![
            chain(&[(0.0, 0.0), (1.0, 1.0)], true, false, 0.0),
            chain(&[(5.0, 5.0), (6.0, 6.0)], true, false, 1.0), // no continuation
            chain(&[(1.0, 1.0 + 1e-12), (2.0, 2.0)], false, false, 2.0),
            chain(&[(2.0, 2.0), (3.0, 0.0)], false, true, 3.0),
            chain(&[(1.0, 1.0), (9.0, 9.0)], false, true, 3.5), // later duplicate start
            chain(&[(7.0, 0.0), (8.0, 0.0)], true, true, 0.25),
        ];
        merge_open_chains(&mut chains);
        let ends: Vec<(Uv, Uv, f64)> = chains
            .iter()
            .map(|c| (c.verts[0].uv(), c.verts[c.verts.len() - 1].uv(), c.t_out))
            .collect();
        assert_eq!(
            ends,
            vec![
                ([0.0, 0.0], [3.0, 0.0], 3.5),
                ([7.0, 0.0], [8.0, 0.0], 0.75)
            ]
        );
        assert_eq!(chains[0].verts.len(), 4);
    }

    /// Chord points follow the surface along a curved parameter and stay
    /// on the straight chord along a straight one.
    #[test]
    fn chord_sag_follows_the_curved_parameter_only() {
        let cylinder = ParamSurface::Elementary(ElementarySurface {
            frame: Transform::IDENTITY,
            kind: SurfaceKind::Cylinder { radius: 10.0 },
        });
        // Along a ruling: no sag at all, so the interpolated point is
        // kept bit for bit.
        assert_eq!(
            chord_sag(&cylinder, [0.7, 1.0], [0.7, 5.0], [0.7, 2.0], 0.25),
            [0.0; 3]
        );
        // Around the axis: the sagitta of the half angle, outwards.
        let sag = chord_sag(&cylinder, [0.0, 1.0], [1.0, 1.0], [0.5, 1.0], 0.5);
        let length = (sag[0] * sag[0] + sag[1] * sag[1] + sag[2] * sag[2]).sqrt();
        assert!(
            (length - 10.0 * (1.0 - 0.5f64.cos())).abs() < 1e-12,
            "{length}"
        );
        let outward = [0.5f64.cos(), 0.5f64.sin(), 0.0];
        let along = sag[0] * outward[0] + sag[1] * outward[1];
        assert!((along - length).abs() < 1e-12);
    }
}
