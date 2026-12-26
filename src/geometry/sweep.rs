//! Sweep-line triangulation of a polygon with holes in `O(n log n)`.
//!
//! The rings are read as a set of straight edges that may share end
//! points but do not cross; the region is the even-odd fill of that edge
//! set (inside the outer ring, outside every hole — ring orientation is
//! irrelevant). A line sweeps the plane upwards (events ordered by `y`,
//! ties by `x`, so a horizontal edge counts as rising towards `+x`):
//!
//! * the **front** is the left-to-right sequence of edges the line
//!   currently crosses, kept in a height-balanced sequence tree. Two
//!   neighbouring front edges bound a *span*; counting from the left,
//!   every second span is interior;
//! * every interior span carries the part of the region below the line
//!   that is not triangulated yet. That part is always a *funnel*: a
//!   chain of vertices that is reflex seen from above, all on one flank
//!   of the span, closed by one vertex on the other flank. A new vertex
//!   on the flank opposite the chain sees the whole chain (a fan of
//!   triangles); a new vertex on the chain's own flank cuts the convex
//!   corners off its end;
//! * an event is one distinct point with every edge ending there and
//!   every edge starting there. Spans between two ending edges close,
//!   spans between two starting edges open, the spans left and right of
//!   the point advance by one vertex. A point with starting edges only
//!   that lies in an interior span divides it (the point is joined to
//!   the funnel's newest vertex); a point with ending edges only joins
//!   the spans on its two sides, which then keep both funnels until the
//!   next vertex of the joined span arrives and takes one diagonal to
//!   the joining point.
//!
//! Treating an event as a point rather than a ring vertex is what makes
//! touching configurations ordinary: a hole meeting the outer ring at a
//! vertex, a ring passing twice through one point, doubled edges (a
//! slit or a bridge) are just points with more than two edges. A point
//! lying in the interior of another edge divides that edge there.
//!
//! All decisions are signs of the orientation determinant, evaluated
//! exactly (a floating-point filter, then an error-free expansion sum),
//! so the front order never contradicts itself on valid input. Edges
//! that properly cross are detected when they become neighbours on the
//! front and reported; nothing here loops on bad input — every step
//! consumes an event, an edge or a funnel vertex.

use core::cmp::Ordering;

const NIL: u32 = u32::MAX;

/// Why the sweep gave up.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum SweepError {
    /// Fewer than three points, a non-finite coordinate, a ring index
    /// out of range, or no area at all.
    Degenerate,
    /// Two edges cross away from their end points, or the front order
    /// was contradicted (which only crossing edges can do).
    Crossing,
    /// A point with an odd number of edges: the rings do not bound a
    /// region.
    Unbalanced,
    /// More edge subdivisions than any sensible input needs (many
    /// coincident edges through many collinear points).
    Excessive,
}

// ---------------------------------------------------------------------
// Exact orientation
// ---------------------------------------------------------------------

/// `s = a + b` rounded, and the rounding error, so that `a + b = s + e`
/// exactly.
#[inline]
fn sum_with_error(a: f64, b: f64) -> (f64, f64) {
    let s = a + b;
    let b_part = s - a;
    let a_part = s - b_part;
    (s, (a - a_part) + (b - b_part))
}

/// A sum of doubles held exactly as non-overlapping components of
/// increasing magnitude.
struct ExactSum {
    parts: [f64; 16],
    len: usize,
}

impl ExactSum {
    fn new() -> Self {
        Self {
            parts: [0.0; 16],
            len: 0,
        }
    }

    /// Add one double: carry it through the components, keeping each
    /// rounding error as the new lower component.
    fn add(&mut self, mut x: f64) {
        let mut kept = 0;
        for i in 0..self.len {
            let (s, e) = sum_with_error(x, self.parts[i]);
            if e != 0.0 {
                self.parts[kept] = e;
                kept += 1;
            }
            x = s;
        }
        if x != 0.0 && kept < self.parts.len() {
            self.parts[kept] = x;
            kept += 1;
        }
        self.len = kept;
    }

    /// Add the exact product `a · b`.
    fn add_product(&mut self, a: f64, b: f64) {
        let p = a * b;
        let e = a.mul_add(b, -p);
        self.add(e);
        self.add(p);
    }

    /// A value with the sign of the exact sum (its leading component).
    fn leading(&self) -> f64 {
        if self.len == 0 {
            0.0
        } else {
            self.parts[self.len - 1]
        }
    }
}

/// The orientation determinant `(b − a) × (c − a)` with an exact sign:
/// positive when `c` is left of the directed line `a → b`, zero exactly
/// when the three points are collinear.
///
/// With `u = 2⁻⁵³`: each rounded difference and product carries a
/// relative error of at most `u`, so each of the two products is within
/// `((1 + u)³ − 1)` of its true value and the final subtraction adds
/// `u` of the result — below `4.5 u` of the sum of the two magnitudes.
/// A determinant larger than `8 u` of that sum has a certain sign;
/// anything closer is re-evaluated exactly from the six coordinate
/// products.
pub(super) fn orient(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    const FILTER: f64 = 8.0 * (f64::EPSILON / 2.0);
    let left = (b[0] - a[0]) * (c[1] - a[1]);
    let right = (b[1] - a[1]) * (c[0] - a[0]);
    let det = left - right;
    let bound = FILTER * (left.abs() + right.abs());
    if det > bound || det < -bound {
        return det;
    }
    let mut sum = ExactSum::new();
    sum.add_product(b[0], c[1]);
    sum.add_product(-b[0], a[1]);
    sum.add_product(-a[0], c[1]);
    sum.add_product(-b[1], c[0]);
    sum.add_product(b[1], a[0]);
    sum.add_product(a[1], c[0]);
    sum.leading()
}

// ---------------------------------------------------------------------
// The front: a height-balanced sequence of edges
// ---------------------------------------------------------------------

#[derive(Clone, Copy)]
struct Slot {
    left: u32,
    right: u32,
    up: u32,
    height: u8,
    edge: u32,
}

/// The edges crossing the sweep line, left to right. The sequence has
/// no keys: positions are found by a point-against-edge descent or are
/// given by a neighbouring slot.
struct Front {
    slots: Vec<Slot>,
    spare: Vec<u32>,
    root: u32,
}

impl Front {
    fn new() -> Self {
        Self {
            slots: Vec::new(),
            spare: Vec::new(),
            root: NIL,
        }
    }

    fn height(&self, x: u32) -> i32 {
        if x == NIL {
            0
        } else {
            self.slots[x as usize].height as i32
        }
    }

    fn refresh(&mut self, x: u32) {
        let s = self.slots[x as usize];
        self.slots[x as usize].height = (1 + self.height(s.left).max(self.height(s.right))) as u8;
    }

    /// Make `new` take `old`'s place under `parent`.
    fn relink(&mut self, parent: u32, old: u32, new: u32) {
        if parent == NIL {
            self.root = new;
        } else if self.slots[parent as usize].left == old {
            self.slots[parent as usize].left = new;
        } else {
            self.slots[parent as usize].right = new;
        }
        if new != NIL {
            self.slots[new as usize].up = parent;
        }
    }

    /// Lift the right child of `x` above it; returns the new subtree top.
    fn lift_right(&mut self, x: u32) -> u32 {
        let y = self.slots[x as usize].right;
        let inner = self.slots[y as usize].left;
        let parent = self.slots[x as usize].up;
        self.relink(parent, x, y);
        self.slots[x as usize].right = inner;
        if inner != NIL {
            self.slots[inner as usize].up = x;
        }
        self.slots[y as usize].left = x;
        self.slots[x as usize].up = y;
        self.refresh(x);
        self.refresh(y);
        y
    }

    /// Lift the left child of `x` above it; returns the new subtree top.
    fn lift_left(&mut self, x: u32) -> u32 {
        let y = self.slots[x as usize].left;
        let inner = self.slots[y as usize].right;
        let parent = self.slots[x as usize].up;
        self.relink(parent, x, y);
        self.slots[x as usize].left = inner;
        if inner != NIL {
            self.slots[inner as usize].up = x;
        }
        self.slots[y as usize].right = x;
        self.slots[x as usize].up = y;
        self.refresh(x);
        self.refresh(y);
        y
    }

    /// Restore the height balance from `x` up to the root.
    fn rebalance(&mut self, mut x: u32) {
        while x != NIL {
            self.refresh(x);
            let s = self.slots[x as usize];
            let lean = self.height(s.left) - self.height(s.right);
            if lean > 1 {
                let l = self.slots[s.left as usize];
                if self.height(l.left) < self.height(l.right) {
                    self.lift_right(s.left);
                }
                x = self.lift_left(x);
            } else if lean < -1 {
                let r = self.slots[s.right as usize];
                if self.height(r.right) < self.height(r.left) {
                    self.lift_left(s.right);
                }
                x = self.lift_right(x);
            }
            x = self.slots[x as usize].up;
        }
    }

    fn edge(&self, x: u32) -> u32 {
        self.slots[x as usize].edge
    }

    fn last(&self) -> u32 {
        let mut x = self.root;
        if x == NIL {
            return NIL;
        }
        while self.slots[x as usize].right != NIL {
            x = self.slots[x as usize].right;
        }
        x
    }

    fn prev(&self, mut x: u32) -> u32 {
        let s = self.slots[x as usize];
        if s.left != NIL {
            x = s.left;
            while self.slots[x as usize].right != NIL {
                x = self.slots[x as usize].right;
            }
            return x;
        }
        loop {
            let up = self.slots[x as usize].up;
            if up == NIL || self.slots[up as usize].right == x {
                return up;
            }
            x = up;
        }
    }

    fn next(&self, mut x: u32) -> u32 {
        let s = self.slots[x as usize];
        if s.right != NIL {
            x = s.right;
            while self.slots[x as usize].left != NIL {
                x = self.slots[x as usize].left;
            }
            return x;
        }
        loop {
            let up = self.slots[x as usize].up;
            if up == NIL || self.slots[up as usize].left == x {
                return up;
            }
            x = up;
        }
    }

    /// Insert `edge` immediately left of slot `at` (`NIL`: at the right
    /// end); returns its slot.
    fn insert_before(&mut self, at: u32, edge: u32) -> u32 {
        let fresh = Slot {
            left: NIL,
            right: NIL,
            up: NIL,
            height: 1,
            edge,
        };
        let x = match self.spare.pop() {
            Some(x) => {
                self.slots[x as usize] = fresh;
                x
            }
            None => {
                self.slots.push(fresh);
                (self.slots.len() - 1) as u32
            }
        };
        if self.root == NIL {
            self.root = x;
            return x;
        }
        if at != NIL && self.slots[at as usize].left == NIL {
            self.slots[at as usize].left = x;
            self.slots[x as usize].up = at;
        } else {
            // The rightmost slot of everything left of `at`.
            let mut y = if at == NIL {
                self.root
            } else {
                self.slots[at as usize].left
            };
            while self.slots[y as usize].right != NIL {
                y = self.slots[y as usize].right;
            }
            self.slots[y as usize].right = x;
            self.slots[x as usize].up = y;
        }
        self.rebalance(self.slots[x as usize].up);
        x
    }

    /// Remove slot `x`. A slot with two children hands its place to its
    /// successor's edge instead; that edge and its new slot are returned
    /// so the caller can update the edge's slot reference.
    fn remove(&mut self, x: u32) -> Option<(u32, u32)> {
        let s = self.slots[x as usize];
        let (gone, moved) = if s.left != NIL && s.right != NIL {
            let mut y = s.right;
            while self.slots[y as usize].left != NIL {
                y = self.slots[y as usize].left;
            }
            let edge = self.slots[y as usize].edge;
            self.slots[x as usize].edge = edge;
            (y, Some((edge, x)))
        } else {
            (x, None)
        };
        let g = self.slots[gone as usize];
        let child = if g.left != NIL { g.left } else { g.right };
        self.relink(g.up, gone, child);
        self.rebalance(g.up);
        self.spare.push(gone);
        moved
    }
}

// ---------------------------------------------------------------------
// Funnels and spans
// ---------------------------------------------------------------------

/// The flank of a span a vertex lies on.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Flank {
    Left,
    Right,
}

/// One vertex of a funnel chain and the link below it.
#[derive(Clone, Copy)]
struct Link {
    vertex: u32,
    below: u32,
}

/// The untriangulated part of a span below the sweep line: a vertex
/// chain (newest on top) whose vertices above the bottom one all lie on
/// `flank`.
#[derive(Clone, Copy)]
struct Funnel {
    top: u32,
    flank: Flank,
}

const NO_FUNNEL: Funnel = Funnel {
    top: NIL,
    flank: Flank::Left,
};

/// An interior span. `joined` is present between a joining point and
/// the span's next vertex: `main` is then the funnel left of the joining
/// point and `joined` the one right of it, both topped by that point.
#[derive(Clone, Copy)]
struct Span {
    main: Funnel,
    joined: Funnel,
}

#[derive(Clone, Copy)]
struct Edge {
    /// Lower end (sweep order); moves up when the edge is divided.
    lo: u32,
    /// Upper end.
    hi: u32,
    /// Front slot while the edge crosses the sweep line.
    slot: u32,
    /// The interior span right of the edge, if that side is interior.
    span: u32,
    inside_right: bool,
}

struct Sweep<'a> {
    pts: &'a [[f64; 2]],
    rank: &'a [u32],
    edges: Vec<Edge>,
    front: Front,
    links: Vec<Link>,
    spare_links: Vec<u32>,
    spans: Vec<Span>,
    spare_spans: Vec<u32>,
    triangles: Vec<[u32; 3]>,
    divisions_left: usize,
}

impl Sweep<'_> {
    fn point(&self, v: u32) -> [f64; 2] {
        self.pts[v as usize]
    }

    /// Emit triangle `a b c` counter-clockwise; a triangle without area
    /// is not emitted.
    fn emit(&mut self, a: u32, b: u32, c: u32) {
        let o = orient(self.point(a), self.point(b), self.point(c));
        if o > 0.0 {
            self.triangles.push([a, b, c]);
        } else if o < 0.0 {
            self.triangles.push([a, c, b]);
        }
    }

    fn push(&mut self, f: &mut Funnel, vertex: u32) {
        let link = Link {
            vertex,
            below: f.top,
        };
        f.top = match self.spare_links.pop() {
            Some(i) => {
                self.links[i as usize] = link;
                i
            }
            None => {
                self.links.push(link);
                (self.links.len() - 1) as u32
            }
        };
    }

    fn funnel(&mut self, vertex: u32) -> Funnel {
        let mut f = NO_FUNNEL;
        self.push(&mut f, vertex);
        f
    }

    /// Join `v` to every chain vertex (one triangle per chain segment)
    /// and release the chain.
    fn fan(&mut self, f: Funnel, v: u32) {
        let mut cur = f.top;
        while cur != NIL {
            let Link { vertex, below } = self.links[cur as usize];
            if below != NIL {
                self.emit(v, vertex, self.links[below as usize].vertex);
            }
            self.spare_links.push(cur);
            cur = below;
        }
    }

    /// Add vertex `v`, lying on `flank`, to funnel `f`.
    fn step(&mut self, mut f: Funnel, v: u32, flank: Flank) -> Funnel {
        let top = self.links[f.top as usize];
        if top.below == NIL {
            // Only the bottom vertex so far: `v` starts the chain.
        } else if flank != f.flank {
            // Opposite flank: `v` sees the whole chain, whose newest
            // vertex becomes the bottom of the remaining funnel.
            self.fan(f, v);
            f = self.funnel(top.vertex);
        } else {
            // Same flank: cut off the corners that are convex seen from
            // inside the span.
            loop {
                let t = self.links[f.top as usize];
                if t.below == NIL {
                    break;
                }
                let under = self.links[t.below as usize].vertex;
                let o = orient(self.point(under), self.point(t.vertex), self.point(v));
                let convex = match flank {
                    Flank::Left => o < 0.0,
                    Flank::Right => o > 0.0,
                };
                if !convex {
                    break;
                }
                self.emit(under, t.vertex, v);
                self.spare_links.push(f.top);
                f.top = t.below;
            }
        }
        self.push(&mut f, v);
        f.flank = flank;
        f
    }

    fn open_span(&mut self, main: Funnel) -> u32 {
        let span = Span {
            main,
            joined: NO_FUNNEL,
        };
        match self.spare_spans.pop() {
            Some(i) => {
                self.spans[i as usize] = span;
                i
            }
            None => {
                self.spans.push(span);
                (self.spans.len() - 1) as u32
            }
        }
    }

    /// Vertex `v` arrives on one flank of span `sp`.
    fn advance(&mut self, sp: u32, v: u32, flank: Flank) {
        let Span { main, joined } = self.spans[sp as usize];
        let main = if joined.top == NIL {
            self.step(main, v, flank)
        } else {
            // The diagonal from `v` to the joining point closes the
            // funnel on `v`'s own side; the other one carries on.
            match flank {
                Flank::Right => {
                    self.fan(joined, v);
                    self.step(main, v, Flank::Right)
                }
                Flank::Left => {
                    self.fan(main, v);
                    self.step(joined, v, Flank::Left)
                }
            }
        };
        self.spans[sp as usize] = Span {
            main,
            joined: NO_FUNNEL,
        };
    }

    /// Span `sp` ends at `v` (both of its flanks meet there).
    fn close(&mut self, sp: u32, v: u32) {
        let Span { main, joined } = self.spans[sp as usize];
        self.fan(main, v);
        if joined.top != NIL {
            self.fan(joined, v);
        }
        self.spare_spans.push(sp);
    }

    /// Point `v` lies inside span `sp` and starts edges there: `sp`
    /// keeps the part left of `v`; the part right of it is returned.
    fn divide(&mut self, sp: u32, v: u32) -> u32 {
        let Span { main, joined } = self.spans[sp as usize];
        let (left, right) = if joined.top != NIL {
            (
                self.step(main, v, Flank::Right),
                self.step(joined, v, Flank::Left),
            )
        } else {
            // The diagonal runs to the funnel's newest vertex. The side
            // of it that holds the chain keeps the funnel; the other
            // side starts over from the diagonal.
            let newest = self.links[main.top as usize].vertex;
            let single = self.links[main.top as usize].below == NIL;
            if single || main.flank == Flank::Left {
                let right = self.step(main, v, Flank::Left);
                let fresh = self.funnel(newest);
                (self.step(fresh, v, Flank::Right), right)
            } else {
                let left = self.step(main, v, Flank::Right);
                let fresh = self.funnel(newest);
                (left, self.step(fresh, v, Flank::Left))
            }
        };
        self.spans[sp as usize] = Span {
            main: left,
            joined: NO_FUNNEL,
        };
        self.open_span(right)
    }

    /// `true` when `p` lies on edge `e` (which crosses the sweep line at
    /// `p`'s level) without being its upper end.
    fn passes_through(&self, e: u32, p: u32) -> bool {
        let edge = self.edges[e as usize];
        edge.hi != p && orient(self.point(edge.lo), self.point(edge.hi), self.point(p)) == 0.0
    }

    /// The leftmost front slot whose edge does not have `p` strictly on
    /// its right (`NIL` when `p` is right of the whole front).
    fn locate(&self, p: u32) -> u32 {
        let pp = self.point(p);
        let mut x = self.front.root;
        let mut found = NIL;
        while x != NIL {
            let edge = self.edges[self.front.edge(x) as usize];
            if orient(self.point(edge.lo), self.point(edge.hi), pp) < 0.0 {
                x = self.front.slots[x as usize].right;
            } else {
                found = x;
                x = self.front.slots[x as usize].left;
            }
        }
        found
    }

    /// `true` when edges `e` and `f` cross at a point interior to both.
    fn crosses(&self, e: u32, f: u32) -> bool {
        let (e, f) = (self.edges[e as usize], self.edges[f as usize]);
        let (a, b, c, d) = (
            self.point(e.lo),
            self.point(e.hi),
            self.point(f.lo),
            self.point(f.hi),
        );
        let (o1, o2) = (orient(a, b, c), orient(a, b, d));
        if !((o1 > 0.0 && o2 < 0.0) || (o1 < 0.0 && o2 > 0.0)) {
            return false;
        }
        let (o3, o4) = (orient(c, d, a), orient(c, d, b));
        (o3 > 0.0 && o4 < 0.0) || (o3 < 0.0 && o4 > 0.0)
    }

    fn take_off_front(&mut self, e: u32) {
        let slot = self.edges[e as usize].slot;
        if let Some((moved, to)) = self.front.remove(slot) {
            self.edges[moved as usize].slot = to;
        }
        self.edges[e as usize].slot = NIL;
        self.edges[e as usize].span = NIL;
    }

    /// Process the event at point `p`: `ending` are the edges whose
    /// upper end is `p`, `starting` those whose lower end is `p`. Both
    /// buffers are consumed (`run` is scratch space).
    fn event(
        &mut self,
        p: u32,
        ending: &[u32],
        starting: &mut Vec<u32>,
        run: &mut Vec<u32>,
    ) -> Result<(), SweepError> {
        // The front edges through `p`, left to right: those ending
        // there and those merely passing through it.
        run.clear();
        let (left_nb, right_nb);
        if let Some(&seed) = ending.first() {
            let seed_slot = self.edges[seed as usize].slot;
            if seed_slot == NIL {
                return Err(SweepError::Crossing);
            }
            let mut x = self.front.prev(seed_slot);
            while x != NIL {
                let e = self.front.edge(x);
                if self.edges[e as usize].hi != p && !self.passes_through(e, p) {
                    break;
                }
                run.push(e);
                x = self.front.prev(x);
            }
            left_nb = if x == NIL { NIL } else { self.front.edge(x) };
            run.reverse();
            run.push(seed);
            let mut x = self.front.next(seed_slot);
            while x != NIL {
                let e = self.front.edge(x);
                if self.edges[e as usize].hi != p && !self.passes_through(e, p) {
                    break;
                }
                run.push(e);
                x = self.front.next(x);
            }
            right_nb = if x == NIL { NIL } else { self.front.edge(x) };
        } else {
            let mut x = self.locate(p);
            let before = if x == NIL {
                self.front.last()
            } else {
                self.front.prev(x)
            };
            left_nb = if before == NIL {
                NIL
            } else {
                self.front.edge(before)
            };
            while x != NIL && self.passes_through(self.front.edge(x), p) {
                run.push(self.front.edge(x));
                x = self.front.next(x);
            }
            right_nb = if x == NIL { NIL } else { self.front.edge(x) };
        }
        // Every edge ending here must be in the run; one that is not
        // sits elsewhere on the front, which only crossing edges cause.
        let ended = run
            .iter()
            .filter(|&&e| self.edges[e as usize].hi == p)
            .count();
        if ended != ending.len() {
            return Err(SweepError::Crossing);
        }

        // Below the point: the span left of the run and the span right
        // of it advance, the spans inside it close.
        let left_in = left_nb != NIL && self.edges[left_nb as usize].inside_right;
        let left_span = if left_in {
            self.edges[left_nb as usize].span
        } else {
            NIL
        };
        let mut right_in = left_in;
        let mut right_span = NIL;
        if !run.is_empty() {
            if left_in {
                self.advance(left_span, p, Flank::Right);
            }
            for i in 0..run.len() {
                let edge = self.edges[run[i] as usize];
                if i + 1 < run.len() {
                    if edge.inside_right {
                        self.close(edge.span, p);
                    }
                } else {
                    right_in = edge.inside_right;
                    if right_in {
                        right_span = edge.span;
                        self.advance(right_span, p, Flank::Left);
                    }
                }
            }
            for &e in run.iter() {
                self.take_off_front(e);
                if self.edges[e as usize].hi != p {
                    // Passing through: the part above `p` starts here.
                    self.divisions_left = self
                        .divisions_left
                        .checked_sub(1)
                        .ok_or(SweepError::Excessive)?;
                    self.edges[e as usize].lo = p;
                    starting.push(e);
                }
            }
        }

        if starting.is_empty() {
            // Nothing leaves the point: its two sides become one span.
            if left_in != right_in {
                return Err(SweepError::Unbalanced);
            }
            if left_in {
                // Both spans advanced to `p` above, so each holds one
                // funnel topped by `p`.
                let right = self.spans[right_span as usize].main;
                self.spans[left_span as usize].joined = right;
                self.spare_spans.push(right_span);
            }
            if left_nb != NIL && right_nb != NIL && self.crosses(left_nb, right_nb) {
                return Err(SweepError::Crossing);
            }
            return Ok(());
        }

        // Above the point: the starting edges, left to right. They all
        // point into the half plane above the sweep line, where "left
        // of" is a strict weak order decided by the orientation sign.
        let origin = self.point(p);
        starting.sort_by(|&e, &f| {
            let o = orient(
                origin,
                self.point(self.edges[e as usize].hi),
                self.point(self.edges[f as usize].hi),
            );
            if o < 0.0 {
                Ordering::Less
            } else if o > 0.0 {
                Ordering::Greater
            } else {
                Ordering::Equal
            }
        });
        let at = if right_nb == NIL {
            NIL
        } else {
            self.edges[right_nb as usize].slot
        };
        let mut inside = left_in;
        for &e in starting.iter() {
            inside = !inside;
            let slot = self.front.insert_before(at, e);
            let edge = &mut self.edges[e as usize];
            edge.slot = slot;
            edge.inside_right = inside;
            edge.span = NIL;
        }
        if inside != right_in {
            return Err(SweepError::Unbalanced);
        }
        let (first, last) = (starting[0], starting[starting.len() - 1]);
        for &e in &starting[..starting.len() - 1] {
            if self.edges[e as usize].inside_right {
                let f = self.funnel(p);
                self.edges[e as usize].span = self.open_span(f);
            }
        }
        if right_in {
            self.edges[last as usize].span = if run.is_empty() {
                // `p` lies inside the span right of `left_nb`.
                self.divide(left_span, p)
            } else {
                right_span
            };
        }
        if (left_nb != NIL && self.crosses(left_nb, first))
            || (right_nb != NIL && self.crosses(last, right_nb))
        {
            return Err(SweepError::Crossing);
        }
        Ok(())
    }
}

/// Bring the coordinates into `[−1, 1]` by a power of two (exact), and
/// flush magnitudes below `2⁻⁴⁰⁰` of the largest to zero so no product
/// of two coordinates leaves the range where its rounding error is
/// itself a double — the orientation sign is then exact for every
/// triple.
fn scaled(pts: &[[f64; 2]]) -> Result<Vec<[f64; 2]>, SweepError> {
    let mut largest = 0.0f64;
    for p in pts {
        if !p[0].is_finite() || !p[1].is_finite() {
            return Err(SweepError::Degenerate);
        }
        largest = largest.max(p[0].abs()).max(p[1].abs());
    }
    if largest == 0.0 {
        return Err(SweepError::Degenerate);
    }
    // Two factors: a single power of two for a subnormal extent would
    // overflow.
    let exponent = largest.log2().ceil() as i32;
    let half = exponent / 2;
    let (f1, f2) = (2f64.powi(-half), 2f64.powi(half - exponent));
    let floor = 2f64.powi(-400);
    let snap = |v: f64| {
        let s = v * f1 * f2;
        if s.abs() < floor { 0.0 } else { s }
    };
    Ok(pts.iter().map(|p| [snap(p[0]), snap(p[1])]).collect())
}

/// Triangulate `rings` (`rings[0]` the outer boundary, the rest holes;
/// any orientation) over the points `pts`. Rings are index lists into
/// `pts`. Returns counter-clockwise triangles over `pts` indices;
/// coincident points are addressed through the lowest of their indices.
pub(super) fn triangulate(
    pts: &[[f64; 2]],
    rings: &[Vec<u32>],
) -> Result<Vec<[u32; 3]>, SweepError> {
    let n = pts.len();
    if n < 3 || n > (u32::MAX / 4) as usize {
        return Err(SweepError::Degenerate);
    }
    let pts = scaled(pts)?;

    // Sweep order: by y, then x, then index; coincident points collapse
    // onto the first of their group.
    let mut order: Vec<u32> = (0..n as u32).collect();
    order.sort_unstable_by(|&a, &b| {
        let (p, q) = (pts[a as usize], pts[b as usize]);
        p[1].total_cmp(&q[1])
            .then(p[0].total_cmp(&q[0]))
            .then(a.cmp(&b))
    });
    let mut canon: Vec<u32> = vec![0; n];
    let mut rank: Vec<u32> = vec![0; n];
    let mut events: Vec<u32> = Vec::with_capacity(n);
    for &v in &order {
        match events.last() {
            // `==` rather than bit equality: −0 and +0 are one point.
            Some(&head) if pts[head as usize] == pts[v as usize] => canon[v as usize] = head,
            _ => {
                canon[v as usize] = v;
                rank[v as usize] = events.len() as u32;
                events.push(v);
            }
        }
    }
    drop(order);

    let mut edges: Vec<Edge> = Vec::with_capacity(n);
    for ring in rings {
        for k in 0..ring.len() {
            let (a, b) = (ring[k] as usize, ring[(k + 1) % ring.len()] as usize);
            if a >= n || b >= n {
                return Err(SweepError::Degenerate);
            }
            let (a, b) = (canon[a], canon[b]);
            if a == b {
                continue;
            }
            let (lo, hi) = if rank[a as usize] < rank[b as usize] {
                (a, b)
            } else {
                (b, a)
            };
            edges.push(Edge {
                lo,
                hi,
                slot: NIL,
                span: NIL,
                inside_right: false,
            });
        }
    }
    if edges.len() < 3 {
        return Err(SweepError::Degenerate);
    }
    // Edge lists in event order of their lower and upper ends.
    let mut by_lo: Vec<(u32, u32)> = edges
        .iter()
        .enumerate()
        .map(|(i, e)| (rank[e.lo as usize], i as u32))
        .collect();
    let mut by_hi: Vec<(u32, u32)> = edges
        .iter()
        .enumerate()
        .map(|(i, e)| (rank[e.hi as usize], i as u32))
        .collect();
    by_lo.sort_unstable();
    by_hi.sort_unstable();

    let edge_count = edges.len();
    let mut sweep = Sweep {
        pts: &pts,
        rank: &rank,
        edges,
        front: Front::new(),
        links: Vec::new(),
        spare_links: Vec::new(),
        spans: Vec::new(),
        spare_spans: Vec::new(),
        triangles: Vec::with_capacity(edge_count),
        divisions_left: 8 * edge_count + 64,
    };
    let (mut lo_at, mut hi_at) = (0usize, 0usize);
    let mut ending: Vec<u32> = Vec::new();
    let mut starting: Vec<u32> = Vec::new();
    let mut run: Vec<u32> = Vec::new();
    for &p in &events {
        let r = sweep.rank[p as usize];
        ending.clear();
        starting.clear();
        while hi_at < by_hi.len() && by_hi[hi_at].0 == r {
            ending.push(by_hi[hi_at].1);
            hi_at += 1;
        }
        while lo_at < by_lo.len() && by_lo[lo_at].0 == r {
            starting.push(by_lo[lo_at].1);
            lo_at += 1;
        }
        if ending.is_empty() && starting.is_empty() {
            continue;
        }
        sweep.event(p, &ending, &mut starting, &mut run)?;
    }
    if sweep.front.root != NIL {
        return Err(SweepError::Unbalanced);
    }
    if sweep.triangles.is_empty() {
        return Err(SweepError::Degenerate);
    }
    Ok(sweep.triangles)
}

#[cfg(test)]
mod tests {
    use super::*;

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

    fn area(pts: &[[f64; 2]], tris: &[[u32; 3]]) -> f64 {
        tris.iter()
            .map(|t| 0.5 * orient(pts[t[0] as usize], pts[t[1] as usize], pts[t[2] as usize]))
            .sum()
    }

    /// One ring over consecutive points, or several (`sizes` in order).
    fn rings_of(sizes: &[usize]) -> Vec<Vec<u32>> {
        let mut start = 0u32;
        sizes
            .iter()
            .map(|&k| {
                let ring = (start..start + k as u32).collect();
                start += k as u32;
                ring
            })
            .collect()
    }

    /// Triangulate and check the invariants every result must have:
    /// indices in range, strictly counter-clockwise triangles, the given
    /// area and count, and no input point strictly inside a triangle
    /// edge (the triangles meet edge to edge).
    fn check(pts: &[[f64; 2]], rings: &[Vec<u32>], want_area: f64, want_count: usize) {
        let tris = triangulate(pts, rings).unwrap_or_else(|e| panic!("{e:?}"));
        for t in &tris {
            assert!(t.iter().all(|&v| (v as usize) < pts.len()));
            let (a, b, c) = (pts[t[0] as usize], pts[t[1] as usize], pts[t[2] as usize]);
            assert!(orient(a, b, c) > 0.0, "clockwise or flat triangle {t:?}");
            for (u, v) in [(a, b), (b, c), (c, a)] {
                for &q in pts {
                    if q == u || q == v || orient(u, v, q) != 0.0 {
                        continue;
                    }
                    let along = (q[0] - u[0]) * (v[0] - u[0]) + (q[1] - u[1]) * (v[1] - u[1]);
                    let len2 = (v[0] - u[0]).powi(2) + (v[1] - u[1]).powi(2);
                    assert!(
                        along <= 0.0 || along >= len2,
                        "point {q:?} inside triangle edge {u:?}–{v:?}"
                    );
                }
            }
        }
        let got = area(pts, &tris);
        assert!(
            (got - want_area).abs() <= 1e-9 * want_area.abs().max(1.0),
            "area {got} vs {want_area}"
        );
        assert_eq!(tris.len(), want_count, "triangle count");
    }

    #[test]
    fn orientation_sign_is_exact() {
        // Integer triples whose determinant is −g, 0 or +g for a small g
        // while the two products it is the difference of are near 2⁷⁷:
        // b = a + d and c = a + k·d + s·n, where d × n = g = gcd(d) by
        // the extended Euclidean algorithm. The rounded determinant has
        // no correct bit; the exact one is known in i128.
        fn bezout(a: i64, b: i64) -> (i64, i64, i64) {
            if b == 0 {
                (a, 1, 0)
            } else {
                let (g, x, y) = bezout(b, a % b);
                (g, y, x - (a / b) * y)
            }
        }
        let mut noise = Noise(7);
        for case in 0..20_000i64 {
            let mut int = |span: f64| 1 + (noise.next() * span) as i64;
            let d = [int(6.0e7), int(6.0e7)];
            let (g, x, y) = bezout(d[0], d[1]);
            assert_eq!(d[0] * x + d[1] * y, g);
            let n = [-y, x];
            let (k, s) = (int(3.0e7), case % 3 - 1);
            let a = [int(1.0e9) - 5_0000_0000, int(1.0e9) - 5_0000_0000];
            let b = [a[0] + d[0], a[1] + d[1]];
            let c = [a[0] + k * d[0] + s * n[0], a[1] + k * d[1] + s * n[1]];
            let exact = (b[0] - a[0]) as i128 * (c[1] - a[1]) as i128
                - (b[1] - a[1]) as i128 * (c[0] - a[0]) as i128;
            assert_eq!(exact, (s * g) as i128);
            let f = |p: [i64; 2]| [p[0] as f64, p[1] as f64];
            for (p, q, r, sign) in [(a, b, c, 1), (b, c, a, 1), (c, b, a, -1)] {
                let got = orient(f(p), f(q), f(r));
                assert_eq!(
                    got.partial_cmp(&0.0),
                    (sign * exact).partial_cmp(&0),
                    "case {case}: {p:?} {q:?} {r:?}"
                );
            }
        }
    }

    #[test]
    fn exact_sum_recovers_cancelled_terms() {
        let mut s = ExactSum::new();
        for x in [1e300, 1.0, -1e300, 1e-300, -1.0] {
            s.add(x);
        }
        assert_eq!(s.leading(), 1e-300);
        let mut s = ExactSum::new();
        s.add_product(1.0 + f64::EPSILON, 1.0 - f64::EPSILON);
        s.add(-1.0);
        // (1 + ε)(1 − ε) − 1 = −ε².
        assert_eq!(s.leading(), -f64::EPSILON * f64::EPSILON);
    }

    #[test]
    fn front_keeps_sequence_and_balance() {
        let mut front = Front::new();
        let mut model: Vec<u32> = Vec::new();
        let mut slot_of: Vec<u32> = Vec::new();
        let mut noise = Noise(99);
        for round in 0..20_000u32 {
            let grow = model.len() < 4 || noise.next() < 0.55 || round < 2_000;
            if grow {
                let at = (noise.next() * (model.len() + 1) as f64) as usize;
                let edge = slot_of.len() as u32;
                let before = model.get(at).map_or(NIL, |&e| slot_of[e as usize]);
                slot_of.push(front.insert_before(before, edge));
                model.insert(at.min(model.len()), edge);
            } else {
                let at = (noise.next() * model.len() as f64) as usize;
                let edge = model.remove(at);
                if let Some((moved, to)) = front.remove(slot_of[edge as usize]) {
                    slot_of[moved as usize] = to;
                }
            }
            if round % 997 == 0 || round == 19_999 {
                // In-order walk forwards and backwards.
                let mut walk = Vec::new();
                let mut x = front.last();
                while x != NIL {
                    walk.push(front.edge(x));
                    x = front.prev(x);
                }
                walk.reverse();
                assert_eq!(walk, model);
                if let Some(&first) = model.first() {
                    let mut x = slot_of[first as usize];
                    let mut forward = Vec::new();
                    while x != NIL {
                        forward.push(front.edge(x));
                        x = front.next(x);
                    }
                    assert_eq!(forward, model);
                }
                // Height within the bound of a height-balanced tree.
                let limit = 1.45 * ((model.len() + 2) as f64).log2() + 1.0;
                assert!(front.height(front.root) as f64 <= limit);
            }
        }
    }

    #[test]
    fn square_with_hole() {
        let pts = [
            [0.0, 0.0],
            [4.0, 0.0],
            [4.0, 4.0],
            [0.0, 4.0],
            [1.0, 1.0],
            [3.0, 1.0],
            [3.0, 3.0],
            [1.0, 3.0],
        ];
        check(&pts, &rings_of(&[4, 4]), 12.0, 8);
        // Ring orientation is irrelevant.
        let rings = vec![vec![3, 2, 1, 0], vec![7, 6, 5, 4]];
        check(&pts, &rings, 12.0, 8);
    }

    #[test]
    fn collinear_runs_keep_every_vertex() {
        // A comb whose spine carries 21 collinear points, plus 9 holes.
        let mut pts: Vec<[f64; 2]> = Vec::new();
        for i in 0..=20 {
            pts.push([i as f64, 0.0]);
        }
        for i in (0..=20).rev() {
            pts.push([i as f64, if i % 2 == 0 { 10.0 } else { 5.0 }]);
        }
        let mut sizes = vec![42];
        // Shoelace: the zig-zag top averages 7.5 over width 20.
        let mut want = 150.0;
        for k in 0..9 {
            let x = 1.0 + 2.0 * k as f64;
            pts.extend([
                [x + 0.2, 1.0],
                [x + 0.2, 2.0],
                [x + 0.8, 2.0],
                [x + 0.8, 1.0],
            ]);
            sizes.push(4);
            want -= 0.6;
        }
        check(&pts, &rings_of(&sizes), want, 42 - 2 + 9 * (4 + 2));
    }

    #[test]
    fn rectangle_with_points_on_every_side() {
        // Horizontal runs exercise the tie rule of the sweep order.
        let mut pts = Vec::new();
        for i in 0..8 {
            pts.push([i as f64, 0.0]);
        }
        for j in 0..5 {
            pts.push([8.0, j as f64]);
        }
        for i in 0..8 {
            pts.push([8.0 - i as f64, 5.0]);
        }
        for j in 0..5 {
            pts.push([0.0, 5.0 - j as f64]);
        }
        check(&pts, &rings_of(&[26]), 40.0, 24);
    }

    #[test]
    fn random_star_polygons_with_holes() {
        let mut noise = Noise(0x9E37_79B9_7F4A_7C15);
        for _ in 0..400 {
            let n = 3 + (noise.next() * 60.0) as usize;
            let mut pts: Vec<[f64; 2]> = Vec::new();
            for i in 0..n {
                let a = 2.0 * core::f64::consts::PI * (i as f64 + 0.5 * noise.next()) / n as f64;
                let r = 5.0 + 5.0 * noise.next();
                pts.push([r * a.cos(), r * a.sin()]);
            }
            let mut want = 0.0;
            for i in 0..n {
                let (a, b) = (pts[i], pts[(i + 1) % n]);
                want += 0.5 * (a[0] * b[1] - b[0] * a[1]);
            }
            // Square holes on a grid inside radius 4.2 (every chord of
            // the outer ring stays beyond radius 4.6 once n ≥ 12).
            let holes = if n >= 12 {
                (noise.next() * 7.0) as usize
            } else {
                0
            };
            let mut sizes = vec![n];
            for h in 0..holes.min(6) {
                let (cx, cy) = (-2.5 + (h % 3) as f64 * 2.5, if h < 3 { -1.5 } else { 1.5 });
                let s = 0.3 + 0.6 * noise.next();
                pts.extend([
                    [cx - s, cy - s],
                    [cx - s, cy + s],
                    [cx + s, cy + s],
                    [cx + s, cy - s],
                ]);
                sizes.push(4);
                want -= 4.0 * s * s;
            }
            let count = pts.len() - 2 + 2 * (sizes.len() - 1);
            check(&pts, &rings_of(&sizes), want, count);
        }
    }

    #[test]
    fn random_monotone_free_polygons() {
        // Radial polygons with strongly varying radius have vertices of
        // every kind (dividing, joining, opening, closing) for the sweep.
        let mut noise = Noise(0xDEAD_BEEF_0000_0001);
        for _ in 0..300 {
            let n = 4 + (noise.next() * 200.0) as usize;
            let pts: Vec<[f64; 2]> = (0..n)
                .map(|i| {
                    let a = 2.0 * core::f64::consts::PI * i as f64 / n as f64;
                    let r = 0.05 + noise.next().powi(3);
                    [r * a.cos(), r * a.sin()]
                })
                .collect();
            let mut want = 0.0;
            for i in 0..n {
                let (a, b) = (pts[i], pts[(i + 1) % n]);
                want += 0.5 * (a[0] * b[1] - b[0] * a[1]);
            }
            check(&pts, &rings_of(&[n]), want, n - 2);
        }
    }

    #[test]
    fn hole_touching_outer_ring_at_a_vertex() {
        let pts = [
            [0.0, 0.0],
            [4.0, 0.0],
            [4.0, 4.0],
            [0.0, 4.0],
            [0.0, 0.0],
            [2.0, 1.0],
            [1.0, 2.0],
        ];
        // The corner is one point with four edges: 6 distinct points,
        // the region is a single ring pinched there → 7 − 2 triangles.
        check(&pts, &rings_of(&[4, 3]), 16.0 - 1.5, 5);
    }

    #[test]
    fn hole_touching_outer_ring_inside_an_edge() {
        let pts = [
            [0.0, 0.0],
            [4.0, 0.0],
            [4.0, 4.0],
            [0.0, 4.0],
            [2.0, 0.0],
            [3.0, 1.0],
            [1.0, 1.0],
        ];
        // The bottom edge is divided at (2, 0); `check` verifies no
        // triangle edge runs through that point.
        check(&pts, &rings_of(&[4, 3]), 16.0 - 1.0, 6);
    }

    #[test]
    fn hole_sharing_part_of_an_outer_edge() {
        let pts = [
            [0.0, 0.0],
            [4.0, 0.0],
            [4.0, 4.0],
            [0.0, 4.0],
            [1.0, 0.0],
            [3.0, 0.0],
            [2.0, 1.0],
        ];
        check(&pts, &rings_of(&[4, 3]), 16.0 - 1.0, 5);
    }

    #[test]
    fn holes_touching_each_other() {
        let pts = [
            [0.0, 0.0],
            [6.0, 0.0],
            [6.0, 4.0],
            [0.0, 4.0],
            // Two squares sharing the corner (3, 2).
            [2.0, 1.0],
            [3.0, 1.0],
            [3.0, 2.0],
            [2.0, 2.0],
            [3.0, 2.0],
            [4.0, 2.0],
            [4.0, 3.0],
            [3.0, 3.0],
        ];
        // The two holes act as one eight-vertex ring pinched at the
        // shared corner: (4 + 8) − 2 + 2·1 triangles.
        check(&pts, &rings_of(&[4, 4, 4]), 24.0 - 2.0, 12);
    }

    #[test]
    fn ring_passing_twice_through_a_point() {
        // Two unit squares joined at (1, 1), walked as one ring.
        let pts = [
            [0.0, 0.0],
            [1.0, 0.0],
            [1.0, 1.0],
            [2.0, 1.0],
            [2.0, 2.0],
            [1.0, 2.0],
            [1.0, 1.0],
            [0.0, 1.0],
        ];
        check(&pts, &rings_of(&[8]), 2.0, 4);
    }

    #[test]
    fn bridged_hole_and_spur() {
        // A plate whose hole is reached over a doubled edge (0,0)–(1,1).
        let keyhole = [
            [0.0, 0.0],
            [1.0, 1.0],
            [1.0, 3.0],
            [3.0, 3.0],
            [3.0, 1.0],
            [1.0, 1.0],
            [0.0, 0.0],
            [4.0, 0.0],
            [4.0, 4.0],
            [0.0, 4.0],
        ];
        check(&keyhole, &rings_of(&[10]), 12.0, 8);
        // A square with an antenna (2,2)–(3,3): the antenna has no area.
        let spur = [
            [0.0, 0.0],
            [2.0, 0.0],
            [2.0, 2.0],
            [3.0, 3.0],
            [2.0, 2.0],
            [0.0, 2.0],
        ];
        check(&spur, &rings_of(&[6]), 4.0, 2);
        // An antenna pointing inwards along the diagonal: its tip is a
        // vertex of the triangulation, joined to all four corners.
        let inward = [
            [0.0, 0.0],
            [2.0, 0.0],
            [2.0, 2.0],
            [1.0, 1.0],
            [2.0, 2.0],
            [0.0, 2.0],
        ];
        check(&inward, &rings_of(&[6]), 4.0, 4);
    }

    #[test]
    fn duplicate_and_repeated_points() {
        let pts = [
            [0.0, 0.0],
            [0.0, 0.0],
            [1.0, 0.0],
            [1.0, 1.0],
            [1.0, 1.0],
            [1.0, 1.0],
            [0.0, 1.0],
            [-0.0, 0.0],
        ];
        check(&pts, &rings_of(&[8]), 1.0, 2);
    }

    #[test]
    fn extreme_coordinates() {
        let unit = [[0.0, 0.0], [2.0, 0.0], [1.0, 0.5], [2.0, 2.0], [0.0, 2.0]];
        for scale in [1e-300, 1e-150, 1.0, 1e150, 1e300] {
            let pts: Vec<[f64; 2]> = unit.iter().map(|p| [p[0] * scale, p[1] * scale]).collect();
            let tris = triangulate(&pts, &rings_of(&[5])).unwrap();
            assert_eq!(tris.len(), 3, "scale {scale}");
        }
        // Far from the origin: a unit-sized concave ring at 10⁹.
        let pts: Vec<[f64; 2]> = unit.iter().map(|p| [p[0] + 1e9, p[1] - 3e9]).collect();
        check(&pts, &rings_of(&[5]), 3.0, 3);
        // Subnormal extent.
        let pts: Vec<[f64; 2]> = unit
            .iter()
            .map(|p| [p[0] * 1e-320, p[1] * 1e-320])
            .collect();
        assert_eq!(triangulate(&pts, &rings_of(&[5])).unwrap().len(), 3);
    }

    #[test]
    fn crossing_and_degenerate_rings_are_errors() {
        let bow_tie = [[0.0, 0.0], [1.0, 1.0], [1.0, 0.0], [0.0, 1.0]];
        assert_eq!(
            triangulate(&bow_tie, &rings_of(&[4])),
            Err(SweepError::Crossing)
        );
        let line = [[0.0, 0.0], [1.0, 1.0], [2.0, 2.0], [3.0, 3.0]];
        assert_eq!(
            triangulate(&line, &rings_of(&[4])),
            Err(SweepError::Degenerate)
        );
        let point = [[1.0, 1.0]; 5];
        assert_eq!(
            triangulate(&point, &rings_of(&[5])),
            Err(SweepError::Degenerate)
        );
        let origin = [[0.0, 0.0]; 5];
        assert_eq!(
            triangulate(&origin, &rings_of(&[5])),
            Err(SweepError::Degenerate)
        );
        let nan = [[0.0, 0.0], [1.0, f64::NAN], [1.0, 0.0]];
        assert_eq!(
            triangulate(&nan, &rings_of(&[3])),
            Err(SweepError::Degenerate)
        );
        let square = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
        assert_eq!(
            triangulate(&square, &[vec![0, 1, 2, 9]]),
            Err(SweepError::Degenerate)
        );
    }

    #[test]
    fn coincident_edges_through_collinear_points_stop_at_the_guard() {
        // 2 000 copies of one long edge (a ring running back and forth)
        // over 2 000 points on that edge: every point divides every
        // copy. The division allowance ends it.
        let mut pts = Vec::new();
        let mut ring = Vec::new();
        for _ in 0..2_000 {
            ring.push(pts.len() as u32);
            pts.push([0.0, 0.0]);
            ring.push(pts.len() as u32);
            pts.push([1.0, 0.0]);
        }
        let mut rings = vec![ring];
        let start = pts.len() as u32;
        for i in 1..2_000 {
            pts.push([i as f64 / 2_000.0, 0.0]);
        }
        pts.push([0.5, 1.0]);
        rings.push((start..pts.len() as u32).collect());
        assert_eq!(triangulate(&pts, &rings), Err(SweepError::Excessive));
    }

    #[test]
    fn random_scribbles_terminate() {
        // Rings through random points cross themselves; whatever comes
        // back must be well-formed.
        let mut noise = Noise(0x5EED);
        for _ in 0..2_000 {
            let n = 3 + (noise.next() * 12.0) as usize;
            // A coarse grid makes coincidences and collinearities common.
            let pts: Vec<[f64; 2]> = (0..n)
                .map(|_| [(noise.next() * 5.0).floor(), (noise.next() * 5.0).floor()])
                .collect();
            if let Ok(tris) = triangulate(&pts, &rings_of(&[n])) {
                for t in &tris {
                    assert!(t.iter().all(|&v| (v as usize) < n));
                    assert!(
                        orient(pts[t[0] as usize], pts[t[1] as usize], pts[t[2] as usize]) > 0.0
                    );
                }
                assert!(area(&pts, &tris) <= 16.0 + 1e-9);
            }
        }
    }
}
