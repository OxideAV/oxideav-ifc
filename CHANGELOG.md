# Changelog

All notable changes to this project will be documented in this file.

## [Unreleased]

## [0.0.9](https://github.com/OxideAV/oxideav-ifc/compare/v0.0.8...v0.0.9) - 2026-12-27

### Other

- Require oxideav-core 0.3

## [0.0.8](https://github.com/OxideAV/oxideav-ifc/compare/v0.0.7...v0.0.8) - 2026-12-26

### Other

- README and CHANGELOG for the face mesher's validity rules, tolerance bound and face limits
- face mesher on crossing holes, rings, tolerance, toothed loops and face limits
- curved faces refuse overlapping loops, meter refinement, honour the tolerance both ways

### Fixed

- A hole that crosses the outer loop of a curved face is refused. One that stuck out past the side of the outer loop where the seam is put was cut by the seam and came back as a region of its own — the whole surface but the hole — and the outer loop was meshed on top of it: 1 024 boundary points gave 95 000 triangles on a sphere (0.13 s) and 184 000 on a torus (0.39 s), with the area of nearly the whole surface; a cylinder accepted such a hole too. Whether another loop lay inside that region was asked of three of its vertices only. The pieces a face is cut into are now filled together (even-odd, the sweep-line triangulator) and must add up to the pieces' own areas, the test plane faces already had: `GeometryError::BadCoordinates` in 0.24 ms, where meshing the same loops with the hole inside takes 1.2 ms (sphere) and 2.9 ms (torus). 65 000 points are refused in 0.04 s.
- `FaceMesher::add_planar_face` refuses a loop collapsed onto a line (out along it and back): `GeometryError::BadCoordinates`, as documented for a loop without net area. It passed for convex — no corner turns right — and came out as `n − 2` triangles without area. (The IFC readers' own faces keep the old behaviour: a collapsed face of a Brep adds nothing visible and does not fail its shell.)
- Rings around a cylinder given as one face's loops no longer stack bands. Three or more rings wound the same way were meshed as a band from each ring to the top, one on top of the other (50 rings: 198 000 triangles, 1 225 bands' worth of area for 49). They are refused. Two rings wound the same way came out as the band between them, but with the far rim replaced by a row of grid points (5 600 triangles for two 16-point rims, open against the neighbouring face); they are now the band on both rims' own vertices (288 triangles), whichever way either rim is wound.
- A chordal tolerance bounds the mesh on surfaces curved both ways. `Surface::with_chordal_tolerance` gave each parameter's step the whole tolerance, so on a sphere, a torus or a B-spline patch an edge across both steps (and the triangle under it) lay up to twice the tolerance off the surface. Each step now gets half. A hemisphere with a 5 000-point rim, by tolerance (in radii): volume short by 2.76 % → 1.54 % at 0.01, 0.73 % → 0.40 % at 0.0025, 0.20 % → 0.10 % at 0.000625 — within tolerance × area, and a quarter of the error for a quarter of the tolerance. The default steps (7.5°) are unchanged: 0.69 % short for that hemisphere, 1.7 % for a cap of height 0.2, which is their chord error; the bound is documented on `with_chordal_tolerance`.
- Large faces with spikes keep their area. Re-pairing a refined face stopped after a million edge flips, and the mending of triangles standing on edge after 131 072 triangles, which left a 10 000-point star 0.56 % over on a cylinder, 0.8 % on a sphere and 3.9 % on a torus. Past that size the mending now works around the vertices it adds instead of over the whole face: −0.02 %, −0.04 % and +0.39 %.
- Boundaries with teeth are no longer bisected into slivers. A comb's boundary is long for its extent, so it passed for sparsely sampled, was triangulated as it stood and bisected: a 1 000-point comb on a sphere or torus came to 19 000 triangles in 0.13–0.15 s, a 10 000-point one to 185 000 (sphere, 21 % too much area) and 77 000 (torus, 81 % too much) in 0.3–0.6 s. A boundary with few edges longer than a step along the swept parameter is now measured by the way around its extent and swept: 1 117 and 1 043 triangles in 0.3 ms, 10 118 in 2.5 ms, area within 0.1 %. Teeth three steps tall, 10 000 points: 4.1 times the area on a sphere and 9.5 % over on a torus, now within 0.2 % with 70 000 triangles in 24 ms.
- The strips a dense face on a sphere or torus is cut into are charged the vertices they add (40 were reserved for each slit, however short) and may use the face's whole triangle allowance instead of 100 000 vertices.
- The boundary polygon of an `IfcPolygonalBoundedHalfSpace` must bound a region, by the rule and at the cost of a face's loop. Up to 1 024 points it went to the ear clipper unchecked: a figure of eight was cut into two prisms, a loop going around twice or a scribble into whatever the clipping reached, at a cost growing with the cube of the size. Those are `GeometryError::BadProfile` now, at any size. A valid polygon of up to 1 024 points is still cut by ear clipping (see Changed).

### Performance

- Re-pairing the triangles of a refined curved face (Delaunay flips) keeps each triangle's neighbours in a table instead of looking every edge up in a hash map: 3 to 4.5 times faster, and it was most of the time of a face with long spikes. A 10 000-point star: 150 900 triangles in 0.28 s → 0.10 s on a cylinder (1.83 → 0.63 µs a triangle), 190 000 in 0.33 s → 0.10 s on a sphere, 0.37 s → 0.13 s on a torus. A hemisphere from a 300-point rim: 3.1 → 0.75 µs a triangle. The triangles are the same.
- The curved faces measured — circles, stars and combs of 1 000 to 100 000 points on a cylinder, a sphere and a torus — now cost 0.2–0.9 µs a triangle (it was 1.5–8 µs for stars and combs); the combs above take a hundredth of the time because they take a twentieth of the triangles. A face that runs out of its triangle allowance by bisection and is swept instead still pays for the triangles it discarded (a hemisphere from a 1 000-point rim at 0.05 rad steps: 8 800 triangles in 12 ms).

### Added

- `kernel::FaceLimits` and `FaceMesher::set_face_limits` / `face_limits`: the triangle count at which refinement of one curved face stops (200 000, as before, unless set). Refinement costs time by the triangle and the boundary does not bound it — a spike five steps long takes some forty triangles for its two points — so a reader that meters its work sets the limit before the face is meshed.
- `kernel::FaceReport` and `FaceMesher::last_face`: the triangles the last face added and whether it was meshed to the surface's steps. A face stopped by the limit is still meshed and closed along its boundary, but its area is not bounded by the steps (a 100 000-point star on a sphere under the default limit: 478 000 triangles, 32 % over); `within_steps()` is false for it, and for a face refused.
- Tests (`tests/face_mesher_robustness.rs`, eight more; two in the library for the half-space boundary): holes across the outer loop on a cylinder, sphere and torus at 16 to 4 096 points with the refusal timed against a valid face; collapsed plane loops; rims and rings wound every way, closed against their caps; mesh distance, volume and thin-band area against the tolerance; combs and stars of 1 000 to 60 000 points by triangle count, area and time against a smooth loop; the face limit and report. All eight fail on 0.0.7 (the last does not compile there).

### Changed

- **More loop sets are refused on curved faces** (`GeometryError::BadCoordinates`, no triangle): a hole across the outer loop wherever it crosses, pieces of a face that overlap, three or more rings around a cylinder wound alike, an odd ring out. The chains the seams cut the loops into must take turns leaving and entering the parameter rectangle. Which side of a loop the face is on is still told by the way the loop is wound; the one exception is new and documented on `add_surface_face`: the lowest and highest ring of a face on a cylinder or an extrusion are its rims whichever way they are wound.
- `Surface::with_chordal_tolerance` gives finer steps on spheres, tori and B-spline patches curved along both parameters (about 0.71 of the former step, twice the triangles) — see Fixed. Cylinders, cones, revolutions, extrusions and `with_param_steps` are unchanged, as are the default steps.
- Triangle choice changes for: toothed boundaries (few edges longer than a step along the swept parameter, more than 8 vertices per step of the way around the region's extent), which are swept; faces refined past 131 072 triangles, which are mended; dense faces on a sphere or torus that used to run out of strip vertices. Of 233 generated faces fingerprinted before and after (circles, stars, combs, holed faces, caps, bands, half tori; 5 to 30 000 points; cylinder, sphere, torus), those are the 34 that changed; no test or fixture of this crate changed its output.
- The ear clipper is kept for the prism pieces of a polygonal-bounded half-space up to 1 024 boundary points, behind the validity check, and not replaced by the face triangulation: the Boolean that unites the pieces is sensitive to the decomposition. With Delaunay triangles an 8-point convex boundary that cuts cleanly today came out with 28 open edges, and a 30-chord arc with 25 (measured, then reverted). That Boolean is unreliable beyond a few dozen pieces either way (open shells or `Unsupported` from 30 to 200 boundary points depending on the shape, with either decomposition, in 0.0.7 as now); it is outside this change.

## [0.0.7](https://github.com/OxideAV/oxideav-ifc/compare/v0.0.6...v0.0.7) - 2026-12-26

### Other

- README and CHANGELOG for the face mesher's cost, area and validity rules
- face mesher on loops that bound no region and on dense or uneven curved boundaries
- curved faces in O(n log n) whether meshed or refused; dense and uneven boundaries keep their area
- refuse plane loops that bound no region, at the cost of a valid one

### Fixed

- Refusing a curved face costs what meshing one does. A loop that crosses itself and wanders over many periods (random points on a cylinder, cone, sphere or torus) was clipped once per period copy over all its edges, its pieces joined and its holes placed by scanning everything for each: 0.08 s at 20 000 points, 1.7 s at 100 000, 20 s at 400 000. Each copy now looks only at the edges that reach it, the joins are looked up in sorted lists, and the holes are placed through an index of the pieces' edges: 0.007 s, 0.03 s and 0.16 s. Meshing a valid loop of 120 000 points takes 0.03 s.
- Refusing a small plane face with holes is no longer cubic. Up to 1 024 points, rings the two triangulators refused went on to hole bridging and ear clipping: 0.08 s for 1 024 points when a hole repeats the outer loop, against 0.3 ms at 1 028. That fallback is gone from this path (see Changed); both sizes take 0.3 ms.
- Curved faces with a boundary sampled more finely than the surface is meshed no longer gain area. The first triangles of such a face are slivers across it; bisecting them left slivers lying along the curved parameter — three corners on one arc, standing on edge to the surface. A smooth loop on a cylinder of radius 100 came out 16 % over at 30 000 points (half-height 20), 2.4 times its area at half-height 5 and 4.2 times at 100 000 points, with a quarter to half a million triangles in 0.5 s; a torus patch 25 % over; a cylinder between two 20 000-point rims with 88 % of its volume. Such a boundary (more than 8 vertices per step of its length) is now swept along the curved parameter, which joins the two sides of the face corner to corner; a surface curved both ways is first cut into strips a step tall. The loops above come out at 1.00000 of their area with `n − 2` triangles in 7 ms (30 000 points) and 23 ms (100 000); a torus patch and two spherical caps at 0.994 to 0.998 of theirs from 600 to 60 000 points (0.996 to 1.002 at 60, where nothing changed); the cylinder at 1.00000 of its volume. Triangles still standing on edge where a thin part of a face meets a coarsely sampled side are mended by cutting the long edge and re-pairing by Delaunay flips.
- A boundary edge longer than a step follows the surface. Its subdivision points were interpolated on the straight 3-D chord, so one edge spanning 1.5 rad of a cylinder pulled the face 27 % of the radius inside it: 24 % to 67 % too much area on a face 50 tall, 4 to 350 times the area on a band 5 to 0.05 tall. The points are now on the surface (the chord's own point, moved by the surface's sagitta, so a chord along a ruling keeps its interpolated points bit for bit), still shared with the face on the chord's other side, whose triangles `finish` splits there: 0.9996 to 1.0000 on the tall face, within 1.1 % on the thin bands. A closed cylinder with 8-point rims has 99.84 % of the solid's volume instead of 96.7 %.
- A plane loop that turns left at every corner but goes around twice was taken for convex and fanned over both turns (its inside counted twice), and a figure of eight whose lobes cancel was fanned into two triangles of opposite sense. The convex fast path now requires one revolution and a net area.
- A plane face with a hole outside its outer loop was meshed as the outer loop plus an island; one with overlapping holes, or a hole inside a hole, by the even-odd rule. On a curved surface a hole outside the outer loop was dropped and the face meshed without it. All are errors now.
- One face's refinement allowance (200 000 triangles) covers all the pieces the seams cut it into. Thousands of rings around a cylinder given as one face's loops got the allowance per band: 16 million triangles for 5 000 rings, now 309 000.

### Changed

- **Loops that bound no region are refused, whatever their size.** `FaceMesher::add_planar_face`, `kernel::triangulate_polygon` and every tessellator behind them accept a triangulation only when its triangles add up to the largest ring's area minus the others' (within 10⁻⁹). A ring that crosses itself, a hole outside the outer ring or across it, overlapping holes are `GeometryError::BadProfile` (`BadCoordinates` for an outer loop with no net area), at the cost of a valid input. Before, such rings of up to 1 024 points were bridged and ear-clipped on a best-effort basis and holes outside were filled by the even-odd rule. The largest ring is the outer one wherever it is listed, so a face whose bounds are flagged the wrong way round is the same region as before. No fixture or test of this crate changed its triangles.
- `FaceMesher::add_surface_face` refuses loops that bound no region of the surface (`GeometryError::BadCoordinates`): a hole outside every outer piece, or a second outer loop inside the first, used to be dropped or meshed on top.
- Chord points of a curved face lie on the surface instead of on the chord (see Fixed). The triangles are the same, their vertices closer to the surface; among this crate's tests that moves the lateral face of the 32-gon cylinder (area 12.5538 → 12.5613 of 12.5664) and the two half faces of the cone through its apex (14.0406 → 14.0486 of 14.0496). A planar face next to such a chord is split along the new points by `finish` and takes them on: it stays planar when the chord's parameter line lies in its plane (a cap on a cylinder), and bends by the second-order difference otherwise.
- Triangle choice changes for densely sampled curved faces only (more than 8 boundary vertices per step of boundary length, around a region more than a step across), and for faces that ran out of the triangle allowance: sweep triangles between the boundary points instead of bisected slivers, in the tens of thousands instead of the hundreds of thousands.

### Added

- `tests/face_mesher_robustness.rs` — generated geometry for all of the above: refusal cost at two sizes (curved loops on four surfaces, small plane faces with a hole repeating or crossing the outer loop, thousands of holes and rings), areas of dense and uneven loops on a cylinder, a sphere and a torus from 40 to 100 000 points, closed solids with rims of 5 to 20 000 points through seams, poles and an apex, and the loops that are refused or still meshed. Eleven of its twelve tests fail on 0.0.6.

## [0.0.6](https://github.com/OxideAV/oxideav-ifc/compare/v0.0.5...v0.0.6) - 2026-12-26

### Other

- triangulation wording in the module docs; README table corrections
- triangulate target; README and CHANGELOG for the triangulator
- O(n log n) polygon triangulation for any loop shape
- generated planar loops and a triangulation timing harness

### Fixed

- Polygon triangulation is `O(n log n)` for every loop shape. The constrained Delaunay construction was quadratic on comb-shaped loops and on large cocircular point sets (64 000-vertex comb 9.1 s, 200 000-vertex square-toothed comb 117 s, 200 000-gon 37 s, a 200 000-vertex saw-tooth comb not finished after 55 minutes); those now take 0.06 s, 0.20 s, 0.05 s and 0.21 s. `kernel::triangulate_polygon`, `FaceMesher::add_planar_face` and every tessellator that triangulates a face or a profile cap go through the same path, so callers no longer need to bound loop sizes to stay responsive.
- A hole whose edge lies on the outer ring (or any segment the rings cover twice) was treated as a boundary on both passes and the hole filled in; such a segment is now no boundary (even-odd rule), in the Delaunay path as in the new one.
- A ring that crosses itself and has more than 1024 points is `GeometryError::BadProfile` instead of being handed to the ear-clipping fallback, whose cost grows with the square to the cube of the point count. Smaller ones are ear-clipped as before.

### Added

- A sweep-line triangulator (`geometry::sweep`, internal) behind the Delaunay construction: one sweep over the distinct points, the crossed edges in a height-balanced sequence tree, one funnel of untriangulated vertices per interior span, orientation signs evaluated exactly. Rings may touch at a vertex, inside an edge or along an edge, pass twice through a point or double an edge; crossing edges are detected and reported. It takes over when the Delaunay construction overruns its new work allowance (96 steps per point; ordinary faces use 12 to 45 and keep their exact triangles) or rejects the input.
- `examples/triangulate_shapes` — times the triangulator on generated combs, spirals, stars, near-collinear slivers, plates with a grid of holes, regular polygons and self-crossing scribbles of any size.
- Fuzz target `triangulate`: ring sets on an integer grid, with the sweep-line result checked exactly (counter-clockwise, edge to edge, no ring point inside a triangle) and compared with the default path's area.

### Changed

- Triangle choice changes only for faces the Delaunay construction gives up on — loops costing more than 96 steps per point (combs from about a thousand vertices, stars and circles of tens of thousands) and inputs it rejected as degenerate, which used to be ear-clipped. Those come out as sweep-line triangles: the same vertices, the same counter-clockwise winding, the same count `n − 2 + 2·holes`, the same area, different diagonals and no Delaunay shape guarantee.

## [0.0.5](https://github.com/OxideAV/oxideav-ifc/compare/v0.0.4...v0.0.5) - 2026-12-13

### Other

- Repair rustdoc links and mark literal notation as code
- IfcPointOnCurve / IfcPointOnSurface as point geometry; fuzz: dense-host Booleans
- a source item under a styled mapped item inherits that style; scene tests
- the shared generator's test-only entry point is not dead code
- coverage census, fixture and performance tables; sample bare curve segments
- IFC 4.3 alignment curves, curve sampling, fill areas; operator axes per IfcBaseAxis
- spatial pre-filter and window-localised classifiers; parser: exact-capacity keywords and lists
- linear scene build — hierarchy, opening subtraction, shared representations, thread budget
- toroidal half-spaces, closed-surface faces (torus implicit outer, vertex-loop bounds)
- API hygiene: #[non_exhaustive] on growable enums + parsed records, constructors / with_* setters

### Added

- IFC 4.3 alignment curves (`geometry::alignment`): composite curves of `IfcCurveSegment`s over `IfcLine`, `IfcCircle`, `IfcClothoid` and `IfcCosineSpiral` parents (curvature integrated over arc length from the segment placement; the Annex E listings' transition end points reproduce to 1e-6), `IfcGradientCurve` (base curve lifted to its elevation profile) and `IfcOffsetCurveByDistances` (lateral / vertical offsets interpolated between distances). They serve as directrices of the swept and sectioned solids and as profile / boundary curves, and carry their true distance-along, which linear placements and length-valued sweep trims now use. The remaining spirals, `IfcPolynomialCurve` and `IfcSegmentedReferenceCurve` are refused by keyword (no staged definition).
- `curve_points(step, id)` — any bounded curve item (or a single `IfcCurveSegment`) as a 3-D polyline; `IfcDecoder::with_curves(true)` draws curve items (axis / footprint curves, geometric curve set members, alignments) as line strips.
- `IfcPointOnCurve` / `IfcPointOnSurface` resolve wherever a point is read (vertex geometry, loop corners, locations) — on lines, conics and B-spline curves; on planes, cylinders, spheres, tori and B-spline surfaces; angular parameters in the model unit.
- `IfcAnnotationFillArea` (planar region with inner boundaries), `IfcGeometricSet` / `IfcGeometricCurveSet` (their surface members mesh), `IfcTrimmedCurve` over a 3-D `IfcLine`.

### Fixed

- The curve-dimension query (2-D or 3-D boundary?) visits a bounded number of instances: a wide reference lattice that never reaches a point was walked path by path (found by the fuzz target once it sampled curves).
- `IfcCartesianTransformationOperator2D` axes follow the EXPRESS `IfcBaseAxis`: with `Axis1` alone `U2` is its orthogonal complement (an operator giving `Axis1 = (0, −1)` used to collapse the derived profile), with `Axis2` alone `U1` is derived from it; a 3-D operator with an authored `Axis3` is built from that axis first.

- Scene hierarchy: the project is the scene root, the spatial structure (`IfcRelAggregates`) and element decomposition are nested nodes, and each product hangs under the structure element containing it. Nodes carry `ifc:global_id` / `ifc:class` extras. `Model::aggregating_parent` / `Model::container_of` expose the back edges.
- Opening subtraction: the bodies of the opening elements voiding a host (`IfcRelVoidsElement`) are subtracted from the host's closed body items (bounding boxes first, in the host's local frame) and the openings themselves are not drawn. `IfcDecoder::with_opening_subtraction(false)` restores the as-authored scene.
- `IfcDecoder::with_threads` / `with_execution_context` (item tessellation and opening subtraction on the caller's thread budget; serial by default, identical scene at every budget), `with_instancing` (local-frame meshes shared between products mapping the same source items, placement on the node), and `decode_step` for an already parsed file.
- Mapped items are flattened into their source representation's items: one primitive per source item, the source item's own surface style (else the mapped item's) applied, each source item tessellated once per model.
- Materials: surface-style `Side` `.BOTH.` → two-sided, transparency → blended alpha, `IfcSurfaceStyleRendering` diffuse colour / specular roughness / metal reflectance; unstyled items take the surface style of the product's associated material (`IfcMaterialDefinitionRepresentation`) before the name-only fallback. `IfcIndexedColourMap` on an `IfcPolygonalFaceSet` colours every triangle of a face (`tessellated_face_indices`).
- Scene facts: Z-up, the project length unit (`Scene3D::unit` + `ifc:metres_per_unit`), `ifc:map_conversion` and `ifc:site_geolocation` extras.
- `examples/ifc_load` (stage timings for a file or a generated model of N products sharing mapped representations) and `is_closed_mesh`.

- Half-space solids on an `IfcToroidalSurface` base: `AgreementFlag` TRUE is the inside of the tube, FALSE its outside; the closed tube is the Boolean tool (`IfcHalfSpaceSolid`, and the boxed / polygonal-bounded subtypes restrict it as for the other curved bases).
- `IfcCurveBoundedSurface` with `ImplicitOuter` on a basis closed in both parameters (a torus): the whole surface minus the listed boundaries; both seams are placed in the widest parameter band no boundary reaches, so a hole straddling `u = 0` or `v = 0` is not cut.
- Faces of a closed curved surface bounded by an `IfcVertexLoop` (a whole sphere, a whole torus; optionally with edge-loop holes) mesh over the surface's own parameter extent — watertight through the seams and the sphere's poles.

- `new(..)` (every field, in declaration order) on the parsed records that have no `Default`: `Classification`, `ClassificationReference`, `DocumentInformation`, `DocumentReference`, `ProjectedCrs`, `MapConversion`, `RigidOperation`, `SiteGeolocation`, `HeaderRecord`, `Material`, `MaterialLayer`, `MaterialLayerSet`, `MaterialProfile`, `MaterialProfileSet`, `MaterialConstituent`, `MaterialConstituentSet`, `EntityPart`, `ParsedInstance`, `Property`, `PropertySet`, `Quantity`, `ElementQuantity`, `RuleViolation`, `EntitySchema`, `UnitScale`.
- `with_<field>` setters on the `Default`-able records `StepLimits`, `StepFile`, `Header`, `FileDescription`, `FileName`.

### Changed

- README: representation-item coverage census over the staged IFC4 ADD2 / IFC4X3 ADD2 schemas, per-fixture load table, load / thread / Boolean measurements.
- `mesh_boolean` pre-filters spatially: a polygon whose box misses the other operand's box is kept or dropped unclassified (and unsplit), and a large closed operand met by a small one is classified through the part of it inside a window around the small one (plane cuts with re-capped sections) instead of a partition of every face. A 65 024-triangle sphere minus a box: 15.6 s → 0.07 s, same volume, 2 040 fewer output triangles.
- Parser: keywords and enumeration literals are allocated once at their exact length and argument lists give back their growth slack (−10 % resident memory on a 700 000-instance file, same throughput).
- The scene build is linear in the model size: product ownership, styled items, colour maps and material representations are indexed in one pass (each was a scan of the whole file per product), placement chains and the plane-angle unit are resolved once per model, and a shared `IfcRepresentationMap` source is meshed once however many items map it.
- Surface-style materials are dielectric (`metallic` 0) unless the style says metal; representations identified `Box`, `Clearance`, `Lighting`, `CoG` and `Reference` are not drawn and `Body-FallBack` only stands in for a `Body` that produced nothing; a malformed item no longer drops its whole product.
- A curved half-space selecting the inside of its base (`AgreementFlag` TRUE, no enclosure) uses the finite base solid directly as the Boolean tool — one mesh–mesh Boolean instead of two.
- `#[non_exhaustive]` on the growable enums `Error`, `ClassificationParent`, `ClassificationAssignment`, `DocumentAssignment`, `MaterialAssignment`, `PropertyValue`, `QuantityValue`, `EntityKind`, `SpatialKind`, `RigidCoordinateKind`, `PrefixedDerivedUnit`, and on every record listed under Added. `Value` (the ISO 10303-21 parameter grammar) and `BooleanOperator` (union / intersection / difference) stay exhaustive; `Transform` and `TriMesh` stay plain value types. `GeometryError` stays exhaustive for now because a sibling matches it exhaustively.

## [0.0.4](https://github.com/OxideAV/oxideav-ifc/compare/v0.0.3...v0.0.4) - 2026-10-23

### Other

- edition 2024, MSRV 1.95
- README examples use the current registry API

- edition 2024, MSRV 1.95

## [0.0.3](https://github.com/OxideAV/oxideav-ifc/compare/v0.0.2...v0.0.3) - 2026-10-04

### Other

- chordal density floors at 1° per segment and 1/128 of a B-spline domain
- spindle tori, seam-only pole-to-pole loops, centred seam window
- linear flip budget for the parameter-space Delaunay pass
- constrained Delaunay triangulation for polygons with holes
- faces through a pole (cone sectors ending at the apex) mesh correctly
- sector-aware hole bridges that never cross each other
- join strings wrapped across physical lines
- FaceMesher positions / triangles accessors
- per-triangle tags through FaceMesher (finish_tagged)
- cone faces close through the apex; usable u metric for apex-authored cones
- neutral ISO 10303-42 geometry API (cone + offset surfaces, density control)
- external-mapping (complex entity) instances + user-defined keywords
- WHERE rules for Boolean results, clipping results and the bounded half-spaces
- Swept-disk polygonal fillets: FilletRadius rounds the directrix corners with tangent arcs
- half-spaces on cylindrical / spherical base surfaces carve
- Brep voids are cavities whichever way the file winds them
- mesh_boolean target + daily Fuzz workflow; CSG-tree / face-set-operand / polygonal-half-space intersection pins; package exclude
- Phase 3: IfcSectionedSurface + IfcTriangulatedIrregularNetwork; sectioned stations honour explicit Axis/RefDirection
- Delaunay edge flips before and after refinement — sliver fans become ladders, curved sheets stop over-estimating area
- Phase 3: IfcCurveBoundedSurface — p-curve boundaries (IfcPcurve / IfcSurfaceCurve chains in IfcBoundaryCurves) meshed by the parameter-space trimmer
- Phase 3: mesh–mesh Booleans — non-convex tools via a BSP evaluator with coplanar handling and watertight seam stitching
- curved advanced Brep as a Boolean clipping operand (half-space cut stays watertight at half volume)
- typed entries for the curved-Brep / surface / B-spline / sectioned-spine / bounded-surface entities + IfcAsymmetricIShapeProfileDef
- WHERE rules for advanced Breps, faces, edge loops, oriented edges, toroidal / swept / B-spline surfaces
- Phase 3 bounded surfaces as items: IfcCurveBoundedPlane + IfcRectangularTrimmedSurface
- synthetic advanced-Brep fixture — placed cylinder / sphere / sectioned spine / arc sweep decode with world bboxes, watertight volumes
- Phase 3: IfcSectionedSpine — profiles at explicit placements lofted along a composite spine
- tessellate target + seed corpus; bound the cross-face chord repair
- Phase 3 swept-surface faces: IfcSurfaceOfRevolution / IfcSurfaceOfLinearExtrusion as FaceSurface
- Phase 3 curved advanced Breps: cylindrical / spherical / toroidal / B-spline faces trimmed in parameter space
- Phase 3 edge loops + planar advanced Breps: IfcEdgeLoop / IfcOrientedEdge / IfcEdgeCurve / IfcSubedge over IfcVertexPoints
- Phase 3: IfcAsymmetricIShapeProfileDef (IFC4 + 2x3 layouts) with its WHERE rules
- Phase 3 directrix sweeps: IfcFixedReferenceSweptAreaSolid + IfcSurfaceCurveSweptAreaSolid
- Phase 3 B-spline curves: IfcBSplineCurveWithKnots / rational / 2x3 Bézier as profile boundaries and directrices

### Added

- `kernel::Surface::degenerate_torus` (spindle torus: the axis points are
  poles). Curved faces bounded only by a seam run pole to pole and back
  (a sphere / spindle torus with one meridian edge) unwrap the return run
  one period over, on the side that leaves the face on the loop's left;
  a curved face whose outer loop spans a whole period gets its
  fundamental rectangle centred off the seam (as parameter faces already
  did).
- Constrained Delaunay triangulation (`geometry::cdt`, Lawson insertion in
  Morton order + Sloan-style constraint recovery + parity flood fill)
  for every polygon-with-holes the crate triangulates (profile caps,
  planar faces, trimmed curved-face pieces): any number of holes, no
  bridge selection, `O(n log n)` in practice (a 40 000-point ring pair
  in 0.4 s where ear clipping took tens of seconds); hole bridging +
  ear clipping remains the fallback for degenerate input.
- Trimmed curved faces through a pole / apex (a loop vertex on a
  degenerate parameter line, e.g. a cone sector ending at the apex):
  the loop crosses the pole freely instead of reading as winding when
  its u range is half a period or more; pole copies and pole-line
  midpoints no longer pretend to lie on the adjacent boundary chords
  (whose interpolated points pulled interior triangles onto the chord);
  refinement reuses boundary vertices at equal parameters; post-
  refinement Delaunay flips never trade a short diagonal for one over
  the refinement step.
- Hole bridging (profile / face triangulation): a bridge leaves both
  ends through their interior sector and later bridges may not cross
  earlier ones, so several holes bridged to one outer corner no longer
  stall the ear clipper (a CAD plate with eight holes failed before).
- Phase 1: a physical line break inside a string literal (CAD writers
  wrap long strings at their line length) is dropped instead of being
  a syntax error.
- `kernel`: the ISO 10303-42 curve / surface evaluators and the
  trimmed-face tessellator exposed over neutral data (no IFC entity
  names) so the STEP AP reader `oxideav-step` shares one engine:
  `BSplineCurve` / `BSplineSurface` (neutral constructors, lenient merge
  of repeated knots), `Surface` (plane, cylinder, sphere, torus,
  B-spline, revolution / linear extrusion of a sampled 3-D curve, and
  the new **cone** and **offset** surface kinds; `with_chordal_tolerance`
  / `with_param_steps` density control), `FaceMesher` (shared-vertex
  shell meshing: planar, trimmed curved and parameter-space faces,
  T-junction repair on finish) and `triangulate_polygon`. The trimmer
  now takes its refinement steps from the caller (IFC paths pass the
  surface default, so IFC output is unchanged).
- Phase 1: external-mapping (complex entity) instances
  `#id = (A(…) B(…) …);` parse into `ParsedInstance::parts`
  ([`EntityPart`]) instead of being rejected, with `is_complex` /
  `part` / `has_part` / `keywords` accessors; `references_of` /
  `reachable_from` follow references inside partial records. User-
  defined `!KEYWORD` entity names lex. (Needed by the STEP AP reader
  `oxideav-step`, which reuses this parser.)
- Phase 3: mesh–mesh Booleans — `IfcBooleanResult` UNION / INTERSECTION
  / DIFFERENCE with **non-convex** tools (any closed solid: swept, Brep,
  tessellated, CSG primitive, nested result) and the bounded half-spaces
  (`IfcPolygonalBoundedHalfSpace` / `IfcBoxedHalfSpace`, materialised
  over the operand's extent) evaluate through a binary space partition
  with coplanar handling, seams stitched watertight; `mesh_boolean` /
  `BooleanOperator` are public. The convex-tool-only shortcut is gone
  (a plain `IfcHalfSpaceSolid` keeps the direct plane split).
- Phase 3: `IfcCurveBoundedSurface` with p-curve boundaries —
  `IfcPcurve` reference curves in the basis surface's parameter space,
  `IfcSurfaceCurve` / `IfcIntersectionCurve` / `IfcSeamCurve` (p-curve on
  the basis, else the 3-D curve inverted), `IfcCompositeCurveOnSurface`
  / `IfcBoundaryCurve` / `IfcOuterBoundaryCurve` chains, `ImplicitOuter`
  over bounded and periodic bases; meshed by the parameter-space
  trimmer (loops as authored, winding through the seam). WHERE rules for
  p-curves, surface curves and composite curves on surfaces; typed
  schema entries for the family.
- Phase 3: `IfcSectionedSurface` — open profiles lofted at linear
  placement stations into a sheet (the horizontal solid's station
  expansion, no caps, `NoOffsets`); `IfcSectionedSolidHorizontal` and
  the surface honour explicit `IfcAxis2PlacementLinear` `Axis` /
  `RefDirection` frames (previously refused). WHERE rules for both
  sectioned entities. `IfcTriangulatedIrregularNetwork` reads as its
  triangulated face set (+ `NotClosed`). Typed schema entry for the
  sectioned surface.
- WHERE rules for `IfcBooleanResult` / `IfcBooleanClippingResult`
  (`IfcSweptDiskSolid` accepted despite the schema's DISC literal, digest
  §5.3), `IfcPolygonalBoundedHalfSpace` and `IfcBoxedHalfSpace`.
- `IfcSweptDiskSolidPolygonal.FilletRadius` rounds the directrix
  corners with tangent arcs (radius reduced where a fillet would overrun
  half a segment); WHERE rules `CorrectRadii` / `DirectrixIsPolyline`.
- Half-spaces on `IfcCylindricalSurface` / `IfcSphericalSurface` bases
  (plain, boxed, polygonal-bounded) carve: the solid side is the
  surface's inside for `AgreementFlag` TRUE, its outside for FALSE,
  materialised over the operand's extent (previously `Unsupported`).
- Brep `Voids` shells are cavities whichever way the file wound them
  (a positively wound void shell is reversed by its signed volume).
- `fuzz/` gains the `mesh_boolean` target (hostile operand pairs through
  the Boolean evaluator, partition identities asserted on well-formed
  boxes) and a daily `Fuzz` workflow; both targets ran clean for 4
  minutes each (210k / 377k executions). `[package] exclude` keeps
  `tests/` fixtures and `fuzz/` out of the published package.
- Boolean pins: nested CSG trees over primitives, closed
  `IfcPolygonalFaceSet` operands, INTERSECTION with a concave
  `IfcPolygonalBoundedHalfSpace` (previously `Unsupported`).
- Parameter-space trimmer: Delaunay edge flips (Lawson's walk in the
  metric-scaled parameter plane) before and after midpoint refinement —
  the ear clipper's fans of slivers become well-shaped ladders, so a
  cylinder band refines to its 96 triangles instead of thousands and
  curved sheets no longer over-estimate their area (Schwarz-lantern
  folding); flips never touch boundary / chord / seam edges, diagonals
  that would cross a profile-sample crease, weld into a degenerate
  triangle, or re-create a subdivided edge.
- The parameter-space trimmer's perimeter-runner test now only
  considers chains whose every segment lies along a rectangle side (a
  chord between two perimeter points crosses the interior).

- Phase 3: B-spline curves — `IfcBSplineCurveWithKnots` /
  `IfcRationalBSplineCurveWithKnots` (and the IFC 2x3 `IfcBezierCurve` /
  `IfcRationalBezierCurve`) evaluate by de Boor over the expanded knot
  vector as 2-D profile boundaries and 3-D directrices; swept-disk
  `StartParam` / `EndParam` trim B-spline directrices in their own knot
  parameter; WHERE rules `ConsistentBSpline`, `CorrespondingKnotLists`,
  `SameNumOfWeightsAndPoints`, `WeightsGreaterZero`.
- Phase 3: directrix-swept area solids — `IfcFixedReferenceSweptAreaSolid`
  (+ `IfcDirectrixDerivedReferenceSweptAreaSolid`) and
  `IfcSurfaceCurveSweptAreaSolid` sweep a profile along a 3-D directrix
  with the profile +x following the fixed reference / the reference
  surface normal (plane, cylinder, sphere, torus), mitred corners,
  parameter or `IFCLENGTHMEASURE` trims, closed-path wrap; WHERE rule
  `DirectrixBounded` for the family.
- Phase 3: `IfcAsymmetricIShapeProfileDef` (IFC4 / 4.3 and the IFC 2x3
  12-attribute layout) with fillet / edge radii and flange slopes, plus
  its four WHERE rules.
- Phase 3: `IfcEdgeLoop` face bounds — `IfcOrientedEdge` / `IfcEdgeCurve`
  (line, unbounded conic, any bounded curve) / `IfcEdge` / `IfcSubedge`
  over `IfcVertexPoint`s, edge runs shared between faces; `IfcAdvancedBrep`
  / `IfcAdvancedBrepWithVoids` with planar `IfcAdvancedFace`s tessellate.
- Phase 3: curved advanced faces — `IfcCylindricalSurface`,
  `IfcSphericalSurface`, `IfcToroidalSurface`, `IfcBSplineSurfaceWithKnots`
  / `IfcRationalBSplineSurfaceWithKnots` face surfaces trimmed in parameter
  space (loop inversion + continuous unwrapping, period-image clipping to a
  fundamental rectangle with seam / pole edges, hole-aware ear clipping,
  midpoint refinement, parameter welding, cross-face chord repair).
- Phase 3: `IfcSurfaceOfRevolution` / `IfcSurfaceOfLinearExtrusion` face
  surfaces (sampled `SweptCurve` profile, sample-index parameterisation
  with refinement splitting at the samples, ±ρ axis-side inverse).
- `fuzz/` cargo-fuzz crate with the `tessellate` target and a seed corpus;
  the cross-face chord repair drops chord-collinear triangles and carries a
  split budget (a fuzz-found 6-million-triangle blow-up on a corrupted torus
  Brep).
- Phase 3: `IfcSectionedSpine` (profiles at explicit placements lofted along
  a composite spine with sub-sections at the spine vertices) + its
  `CorrespondingSectionPositions` / `ConsistentProfileTypes` rules; the
  sectioned-solid loft is shared.
- Synthetic fixture `tests/fixtures/synthetic-advanced-brep.ifc` (advanced
  Breps, sectioned spine, directrix sweep as placed products) with decoder
  and geometry tests.
- Phase 3: bounded-surface representation items — `IfcCurveBoundedPlane`
  (2-D or 3-D boundaries, holes) and `IfcRectangularTrimmedSurface` over
  plane / cylinder / sphere / torus / B-spline bases (angle-unit-scaled
  parameters, `Usense` / `Vsense` wrap direction) + the trimmed-surface
  WHERE rules.
- WHERE rules for `IfcAdvancedBrep(WithVoids)`, `IfcAdvancedFace`,
  `IfcEdgeLoop`, `IfcOrientedEdge`, `IfcToroidalSurface`, the swept
  surfaces and the B-spline surfaces (`IfcConstraintsParamBSpline` per
  direction, weight rules).
- Typed schema entries (Phase 2) for the curved-Brep / surface / B-spline
  / sectioned-spine / bounded-surface entities and the asymmetric I profile.
- Curved Breps carve as Boolean operands (half-space clipping of an
  advanced-Brep cylinder pinned watertight at half volume).

## [0.0.2](https://github.com/OxideAV/oxideav-ifc/compare/v0.0.1...v0.0.2) - 2026-08-30

### Other

- README + crate docs: Phase-3 truth after named profiles, tapered sweeps, rules, georeferencing
- EXPRESS WHERE-rule validation for profiles, swept solids and georeferencing
- platform-stable fillet arc segment count
- :transform + synthetic steelwork fixture test
- drop the unused extrude_area wrapper left by the tapered loft
- Phase 3: IfcExtrudedAreaSolidTapered + IfcRevolvedAreaSolidTapered
- Phase 3: IfcDerivedProfileDef + IfcMirroredProfileDef
- Scale on all three axes, IfcMapConversionScaled, IfcRigidOperation; prefixed-derived-unit opt-in policy
- Rectangle-hollow fillet radii; typed schema for named profiles, tapered/surface-curve sweeps, IfcMapConversionScaled, IfcRigidOperation
- Phase 3: named parameterised profiles (I/L/T/U/Z/C, rounded rectangle, trapezium)
- Phase-4 external references + groups/systems/zones bullets
- Phase 4 groups/systems/zones: IfcRelAssignsToGroup + IfcRelServicesBuildings
- Phase 4 external references: classification + document associations
- Phase 4 docs: README semantic-data-layer section + crate-doc refresh
- Phase 4 decoder semantic materials: IfcRelAssociatesMaterial fallback
- Phase 4 type-object slice: EntityKind::TypeObject + 14 common element types
- Phase 4 opening semantics: IfcRelVoidsElement / IfcRelFillsElement graph
- Phase 4 georeferencing: IfcMapConversion/IfcProjectedCRS + site lat/long
- Phase 4 material associations: IfcRelAssociatesMaterial fold + IfcMaterialSelect surface
- Phase 4 unit engine: area/volume/mass/time scales + SI-scaled quantities
- Phase 4 property/quantity sets: IfcRelDefinesByProperties/ByType folds + typed props surface
- Phase-3 refresh — boolean carving, arc curves, swept-disk / sectioned solids, CSG primitives, face orientation
- Phase 3 sectioned solids: IfcSectionedSolidHorizontal level-section lofting
- Phase 3 face orientation: apply IfcFaceBound.Orientation to Brep loops
- Phase 3 CSG primitives + convex Boolean tools
- Phase 3 swept-disk solids: IfcSweptDiskSolid(Polygonal) tubes along 3-D directrix curves
- iterate instance keys directly (clippy 1.97 for_kv_map)
- Phase 3 arcs + trimmed curves: IfcTrimmedCurve conic/line trims, IfcArcIndex, IfcCompositeCurve, plane-angle units
- Phase 3 half-space clipping: carve IfcBooleanResult DIFFERENCE with plane/polygonal/boxed half-space tools
- Phase-3 profile family / boolean composition / styling / units refresh
- Phase 2 unit resolution: length_unit_scale (SI + conversion-based)
- Phase 3 polygonal-face voids + product-named scene nodes
- Phase 3 Brep face holes: inner bounds open + concave faces ear-clipped
- Phase 3 presentation styling: surface-style materials + indexed colour maps
- Phase 3 boolean composition: IfcBooleanResult / IfcBooleanClippingResult
- Phase 3 curve/profile widening: IfcIndexedPolyCurve + IfcCompositeProfileDef
- Phase 3 profile holes: hollow/voided profiles + ear-clipped hole-aware caps
- Phase 3 parameterised profiles: circle / ellipse / IfcCircle outer curve
- add CI / crates.io / docs.rs / MIT-license badges
- Phase 3 revolved-area-solid slice + Phase 2 revolved typing
- Phase 3 mapped-item slice + Phase 2 mapped-item typing
- Phase-3 extruded swept solids — IfcExtrudedAreaSolid → closed prism
- Phase 3 faceted-Brep tessellation (IfcFacetedBrep + surface models)
- Phase 2 typed geometry-primitive slice (point/direction/axis-placement/polyline/shape-representation)
- Phase 3 placement slice: IfcLocalPlacement world-positioning
- Phase 3 tessellation slice: IfcTriangulatedFaceSet / IfcPolygonalFaceSet → Scene3D
- Phase 2: EXPRESS schema typing over the STEP/P21 parser

### Added

- Phase 3 (named parameterised profiles): the `IfcParameterizedProfileDef`
  family with implicit contours now sweeps — `IfcIShapeProfileDef`,
  `IfcLShapeProfileDef`, `IfcTShapeProfileDef`, `IfcUShapeProfileDef`,
  `IfcZShapeProfileDef`, `IfcCShapeProfileDef`,
  `IfcRoundedRectangleProfileDef` and the deprecated
  `IfcTrapeziumProfileDef` — built bbox-centred per the
  parameterised-profiles digest (§0 origin convention; Z overall width
  `2·FlangeWidth − WebThickness`, trapezium centred on its
  `BottomXDim × YDim` rectangle), with tangent-arc fillet / edge radii
  at the documented corners, `FlangeSlope` / `WebSlope` / `LegSlope`
  tilting the inner faces (thickness at the `b/4` station for the
  T/I/U flanges; T-web and L-leg stations are undocumented and taken at
  the face mid-length), the optional 2-D `Position`, and the entity
  WHERE rules enforced (`BadProfile`). Omitted radii resolve as sharp
  corners. Beams / columns using them decode to meshes through every
  swept solid. 18 new tests (area / bbox / symmetry pins).

- Phase 3: `IfcRectangleHollowProfileDef.InnerFilletRadius` /
  `OuterFilletRadius` now round the inner / outer rings (previously
  square). Phase 2: the typed schema slice gains the eight named
  profile entities, `IfcExtrudedAreaSolidTapered` /
  `IfcRevolvedAreaSolidTapered` / `IfcSurfaceCurveSweptAreaSolid` /
  `IfcFixedReferenceSweptAreaSolid`, `IfcMapConversionScaled` and
  `IfcRigidOperation` (attribute orders transcribed from the staged
  EXPRESS).

- Phase 4 (georeferencing, units digest §1): `IfcMapConversionScaled`
  (IFC 4.3) resolves through `map_conversion` / `map_conversion_by_id`
  with its `FactorX/Y/Z` in `MapConversion::factors`;
  `MapConversion::rotation_angle()` (`atan2(XAxisOrdinate,
  XAxisAbscissa)`) and the inverse `from_map`. `IfcRigidOperation` is
  exposed as `RigidOperation` (`rigid_operations` /
  `rigid_operation_by_id`, typed `Length` / `PlaneAngle` pair kind).
- Units (units digest §2): `PrefixedDerivedUnit` policy —
  `area_unit_scale_with` / `volume_unit_scale_with` /
  `named_unit_scale_with` accept the undefined `.MILLI.` +
  `.SQUARE_METRE.` form under an explicit `PrefixScalesLength` opt-in
  (mm² = 10⁻⁶ m²), returning a `UnitScale` that flags the assumption;
  the default functions still refuse it.

- Phase 3: `IfcDerivedProfileDef` (parent area mapped by its 2-D
  Cartesian transformation operator, uniform or non-uniform) and
  `IfcMirroredProfileDef` (derived x-mirror operator) sweep; parent
  chains are depth-capped. Both join the typed schema slice.

- Phase 3 (tapered sweeps): `IfcExtrudedAreaSolidTapered` and
  `IfcRevolvedAreaSolidTapered` — the section varies linearly from
  `SweptArea` to `EndSweptArea` along the sweep (the
  `CorrectProfileAssignment` rule's same-type / derived pairing gives
  the point correspondence; mismatched topology is `BadProfile`);
  holes taper with the outer ring, both caps are triangulated on their
  own section, and a tapered full-turn revolution keeps its end caps.
  3 new tests (frustum volumes, hollow taper, angular interpolation).

- `MapConversion::transform()` — the map conversion as a geometry
  `Transform`, so a world-placed `TriMesh` carries into (eastings,
  northings, orthogonal height) with `TriMesh::transform`. New
  `tests/named_profiles.rs` pins a synthetic IFC 4 steelwork model
  (I-section beam laid along +x, tapered U-section column, millimetre
  units, `IfcMapConversion` georeferencing) through the std-only API
  and the registry decoder.

- New `rules` module — EXPRESS WHERE-rule validation transcribed from
  the staged schema for the entities this round touches:
  `where_rule_violations(step, id)` (`None` = no rules transcribed for
  that entity) and `model_where_rule_violations(step)`, each naming the
  failed rule label. Covered: the eight named profiles, rectangle /
  circle hollow profiles, composite profiles (`InvariantProfileType` /
  `NoRecursion`), swept area solids (`SweptAreaType`,
  `ValidExtrusionDirection`, `AxisStartInXY` / `AxisDirectionInXY`,
  tapered `CorrectProfileAssignment`), swept disk solids
  (`InnerRadiusSize` / `DirectrixBounded`), `IfcMapConversion`
  (`TargetCRSOnlyProjected`) and `IfcRigidOperation`
  (`SameCoordinateType`). 7 new tests.

### Fixed

- `MapConversion::to_map` applied `Scale` to the planar components
  only; the `IfcMapConversion` page states one scale on **all three**
  axes (x, y, z) before the rotation and the unscaled translation.
  Heights are now scaled too.

- Phase 4 (groups / systems / zones): `Model` folds
  `IfcRelAssignsToGroup` (+ the `ByFactor` subtype) and
  `IfcRelServicesBuildings` — `group_members(group)` /
  `groups_of(object)` both directions, `serviced_buildings(system)`,
  and the `groups()` enumeration over the new `EntityKind::Group`
  slice (`IfcGroup` / `IfcSystem` / `IfcZone` / and the
  `IfcDistributionSystem` / `IfcBuildingSystem` subtypes — whose
  `LongName`/`PredefinedType` orders are **reversed** relative to each
  other, transcribed as declared). Groups are typed but stay out of
  `products()` / `spatial_elements()`. 1 new test.

- Phase 4 (external references): new [`external`] module — the
  remaining `IfcRelAssociates` family.
  - `Model::classifications_of(id)` / `Model::documents_of(id)` fold
    `IfcRelAssociatesClassification` / `IfcRelAssociatesDocument`
    (objects may carry several; the occurrence's associations merge
    with its type object's, occurrence-first, de-duplicated).
  - `classification_assignment` resolves the `IfcClassificationSelect`
    — the `IfcClassification` system root (source / edition / name /
    location) or an `IfcClassificationReference` code with its
    `ReferencedSource` chain walked to the root system
    (`ClassificationReference::system()`, depth-capped,
    self-reference dropped); `code()` gives the headline
    Uniclass/OmniClass-style identifier.
  - `document_assignment` resolves the `IfcDocumentSelect` — bare
    `IfcDocumentInformation` metadata (identification / name /
    location / revision / MIME format / confidentiality / status) or
    an `IfcDocumentReference` with its referenced document resolved.
  - Schema entries for the 4 entities + 2 relationships (incl. the
    17-attribute `IfcDocumentInformation` chain); 4 unit tests
    (two-level Uniclass-style chain to the system root,
    self-referential chain termination, occurrence+type merge,
    document reference + bare information).

- Phase 4 (decoder semantic materials): primitives left unstyled by
  the presentation chain now fall back to the owning product's
  **semantic** material association — `Model::material_of`
  (occurrence-overrides-type) resolved through the new material
  module, emitted as a named colourless `Material` deduplicated per
  `IfcMaterialSelect`. The basin fixture's terminal now decodes with
  its type-associated `"Ceramic"` material on the tessellated body;
  surface-styled primitives keep their styled material untouched.
  1 new registry test.

- Phase 4 (type-object slice): new `EntityKind::TypeObject`
  classifying the common element types — 14 new schema entries
  (column / beam / slab / proxy / covering / member / plate / railing
  / roof / stair / furniture types, `IfcDoorType`'s 4-attribute tail,
  and the direct-`IfcTypeProduct` `IfcDoorStyle` / `IfcWindowStyle`
  12-attribute chains) alongside the re-classified wall / window /
  sanitary-terminal types. `Model::is_type_object(id)` (typed kind or
  `RelatingType` target), `Model::type_objects()` enumeration, and
  `property_set_ids` on a **type object** now answers with its own
  `HasPropertySets` (occurrence shadowing does not apply there — the
  `NoRelatedTypeObject` WHERE rule bars direct assignment).

- Phase 4 (opening semantics): `Model` folds `IfcRelVoidsElement` and
  `IfcRelFillsElement` into the void/fill graph — `openings_of(wall)`,
  `voided_element_of(opening)`, `fillers_of(opening)`,
  `filled_opening_of(window)`, and the flattened
  `hosted_fillers(wall)` (a wall's windows/doors through its
  openings). Both directions indexed; back edges keep the first
  relationship. 2 new tests (wall-fixture wall→opening→window chain
  both ways; synthetic double-filled second opening).

- Phase 4 (georeferencing): new [`geo`] module.
  - `map_conversion(step)` — the model's `IfcMapConversion` binding
    (the one whose `SourceCRS` is the
    `IfcGeometricRepresentationContext`), with the `IfcProjectedCRS`
    target resolved (EPSG name, datums, projection/zone, `MapUnit`
    resolvable through `named_unit_scale`). `MapConversion::to_map`
    applies the planar similarity the attributes describe — rotation
    by the normalised (`XAxisAbscissa`, `XAxisOrdinate`) x-axis
    direction, `Scale` on the planar components, translation to
    (`Eastings`, `Northings`, `OrthogonalHeight`); heights translate
    **unscaled** (the staged schema text states no height-scaling
    rule). CRS-to-CRS conversions resolve by id but are not the model
    binding.
  - `site_geolocation(step)` — the first `IfcSite` with
    `RefLatitude`/`RefLongitude`, converted from
    `IfcCompoundPlaneAngleMeasure` (degrees, minutes, seconds[,
    millionths] with consistent sign) to decimal degrees via the
    public `compound_angle_degrees`; `RefElevation` carried along.
  - Schema entries for `IfcMapConversion` / `IfcProjectedCRS`; 5 unit
    tests (3-4-5 rotation + origin/step mapping, identity + planar
    scale defaults, non-model-binding filter, compound-angle
    conversions incl. negative measures, ungeoreferenced model).

- Phase 4 (material associations): new [`material`] module resolving
  the full `IfcMaterialSelect` family.
  - `Model` folds `IfcRelAssociatesMaterial` (object →
    `RelatingMaterial`, first edge wins): `material_of(id)` — a
    directly associated material wins, else the material associated
    with the object's **type** applies (occurrence-overrides-type) —
    and `material_assignment(id)` for the resolved view.
  - `material_assignment(step, id)` → `MaterialAssignment`:
    `IfcMaterial` (name/description/category), `IfcMaterialList`,
    `IfcMaterialLayer(WithOffsets)` + `IfcMaterialLayerSet` (typed
    layers with material / thickness / IsVentilated / category /
    priority and the derived `total_thickness()` per
    `IfcMlsTotalThickness`) + `IfcMaterialLayerSetUsage` (direction /
    sense / offset), `IfcMaterialProfile(WithOffsets)` +
    `IfcMaterialProfileSet` (profile-def `#id`s into the geometry
    layer's profile family) + `IfcMaterialProfileSetUsage(Tapering)`
    (cardinal point), and `IfcMaterialConstituent(Set)` (fractions).
    `MaterialAssignment::name()` gives the headline display name.
  - Schema entries for the 14 material entities +
    `IfcRelAssociatesMaterial`, transcribed from `IFC4_ADD2.exp`.
  - 6 unit tests (plain material, cavity-wall layer-set usage with
    total-thickness and ventilation flags, list + constituent set,
    profile-set usage, occurrence-beats-type precedence, non-material
    target) + a basin-fixture integration test (the occurrence
    inherits Ceramic through its sanitary-terminal type).

- Phase 4 (unit engine): the §8.11.3.11 project-unit walk is
  generalised over a per-dimension table, adding public
  `area_unit_scale` (m²), `volume_unit_scale` (m³), `mass_unit_scale`
  (**kilograms** — the SI name is `.GRAM.`, so an unprefixed gram
  model yields 10⁻³) and `time_unit_scale` (seconds) alongside the
  existing length / plane-angle scales, plus `named_unit_scale(step,
  unit_id, unit_type)` for resolving one `IfcSIUnit` /
  `IfcConversionBasedUnit(WithOffset)` chain directly.
  - A **prefixed** `.SQUARE_METRE.` / `.CUBIC_METRE.` SI unit resolves
    to `None`: whether the prefix scales the base length (mm² = 10⁻⁶
    m²) or the derived unit (10⁻³ m²) is not stated by the staged
    schema text, so no guess is made (docs gap noted); conversion-based
    area/volume chains resolve normally.
  - `Quantity::si_scale` / `Quantity::si_value` — the per-quantity
    `IfcPhysicalSimpleQuantity.Unit` override wins (validated against
    the dimension the quantity kind's WHERE rule requires — a
    mismatched override refuses rather than mis-scales); otherwise the
    model default applies; counts are dimensionless (scale 1).
  - 4 new unit tests (model-default scaling across all six kinds,
    override-beats-default + WR21 mismatch refusal, gram/pound mass
    anchoring, prefixed-area refusal + square-foot conversion chain).

- Phase 4 (property + quantity sets): new [`props`] module — the typed
  semantic-data surface over the Phase-2 schema layer.
  - `Model` now folds `IfcRelDefinesByProperties` (object →
    property-set definitions; single definitions and
    `IfcPropertySetDefinitionSet` aggregates both) and
    `IfcRelDefinesByType` (occurrence → type object, first edge wins
    per the `SET [0:1]` Types inverse): `defined_property_sets(id)`,
    `type_of(id)`, and `property_set_ids(id)` — the applicable sets
    with type-level `HasPropertySets` inherited and **occurrence sets
    shadowing same-named type sets**. `HasPropertySets` reads
    positionally at index 5, valid for every `IfcTypeObject` subtype.
  - `property_set(step, id)` → `PropertySet` (IfcRoot header + named
    members, `property("IsExternal")` lookup); the whole
    `IfcSimpleProperty` family resolves: `IfcPropertySingleValue`,
    `IfcPropertyEnumeratedValue` (+ `IfcPropertyEnumeration`
    reference), `IfcPropertyBoundedValue` (upper/lower/set-point),
    `IfcPropertyListValue`, `IfcPropertyTableValue` (paired columns +
    units + interpolation), `IfcPropertyReferenceValue`, and nested
    `IfcComplexProperty` groups (depth-capped, self-reference dropped).
  - `element_quantity(step, id)` → `ElementQuantity` with the six
    `IfcPhysicalSimpleQuantity` kinds (`Length`/`Area`/`Volume`/
    `Count`/`Weight`/`Time`, each with the optional per-quantity
    named-unit override and `Formula`) and nested
    `IfcPhysicalComplexQuantity` groups.
  - `IfcValue` — the SELECT-typed leaf: keeps the defined-type wrapper
    (`IFCBOOLEAN(.T.)` → `type_name` + payload) with `as_number` /
    `as_str` / `as_bool` / `as_enum` accessors; plain literals accepted.
  - `Model::property_sets(id)` / `Model::element_quantities(id)` —
    resolved convenience walks.
  - Schema entries for the 12 property/quantity entities, the two
    relationships, and the fixture type-object slice (`IfcWallType`,
    `IfcWindowType`, `IfcSanitaryTerminalType`), transcribed from
    `IFC4_ADD2.exp`.
  - 13 unit tests + a new `property_sets` integration suite over the
    wall fixture (`Pset_WallCommon` 10 members with boolean/measure
    assertions, `Pset_WindowCommon` + window-type link) and the basin
    fixture (type link, `HasPropertySets` unset).

- Phase 3 (sectioned solids): `IfcSectionedSolidHorizontal`
  (`Directrix`, `CrossSections`, `CrossSectionPositions`) — the IFC 4.3
  infrastructure/alignment solid — now tessellates per the swept-disk
  digest §2.
  - Each `IfcAxis2PlacementLinear` station resolves its
    `IfcPointByDistanceExpression` (length-measure `DistanceAlong` +
    optional `OffsetLateral`/`OffsetVertical`; a longitudinal offset
    violates `NoLongitudinalOffsets` and is rejected; `IfcParameterValue`
    distances and explicit `Axis`/`RefDirection` tilt overrides surface
    `Unsupported`).
  - The **Horizontal** convention keeps every section LEVEL: profile +y
    maps to global +z and +x to the horizontal lateral direction
    (ẑ × tangent). Sub-stations are interpolated (profile rings and
    offsets blended linearly) at every directrix vertex between
    authored stations, so the loft follows a curved directrix instead
    of jumping station-to-station; profiles may change shape
    station-to-station (ring structure must stay congruent). End caps
    are the hole-aware profile triangulations.
  - 4 new tests: constant-section box (exact 20), tapered 2×1→4×1
    ruled loft (exact 30 = mean-area × length), quarter-circle
    directrix with level-section assertions (volume = area ×
    tessellated path length within 1%), and lateral+vertical station
    offsets (displaced bbox, volume preserved). Phase-2 typed entries
    for `IfcSectionedSolidHorizontal`, `IfcAxis2PlacementLinear`,
    `IfcPointByDistanceExpression`.

- Phase 3 (face orientation): the Brep face walk now applies
  `IfcFaceBound.Orientation` per the staged face-orientation digest —
  a bound flagged FALSE contributes its `IfcPolyLoop` in **reverse**
  of the stored vertex order (the shared-loop reuse case), so the
  effective winding, Newell normal and triangle orientation match the
  face sense and a well-formed `IfcClosedShell` tessellates with
  consistently outward normals (positive `signed_volume`).
  `IfcFaceSurface.SameSense` is documented as relating the face normal
  to the *surface* normal (digest §2.3) — the bound winding is already
  face-relative, so the planar tessellation applies `Orientation` only.
  4 new tests: shared loop under .T./.F. bounds (reversed triangle),
  mixed-orientation tetrahedron closing to +1/6 volume, `SameSense`
  no-flip on a planar `IfcFaceSurface`, and a .F.-flagged inner bound
  still opening its hole (area 16 − 4).

- Phase 3 (CSG primitives + convex Boolean tools): the parametric
  `IfcCsgPrimitive3D` family now tessellates with the per-primitive
  anchoring recorded in the swept-disk digest §3 (the EXPRESS schema
  does not state it): `IfcBlock` and `IfcRectangularPyramid` anchored
  by a base **corner** growing +x/+y/+z, `IfcRightCircularCone`
  standing on its base-circle centre with the apex at +z,
  `IfcRightCircularCylinder` **centred** (axis z ∈ [−H/2, +H/2]),
  `IfcSphere` centred (48×24 lat-long). `IfcCsgSolid` evaluates its
  `TreeRootExpression` (depth-capped).
  - Boolean DIFFERENCE / INTERSECTION now carve with **any closed
    convex solid tool**, not just half-spaces: the tool mesh's
    deduplicated face planes form a convex region (verified closed +
    convex) driving the same plane-splitting/re-capping path — so an
    extruded circular/rectangular tool genuinely cuts an opening.
    Non-convex tools keep the authored-boundary fallback (DIFFERENCE)
    / `Unsupported` (INTERSECTION).
  - 8 new exact-volume tests (corner-anchored block with placed bbox,
    pyramid X·Y·H/3, cone on base, centred cylinder, sphere ≥ 98% of
    (4/3)πR³ with on-sphere vertices, `IfcCsgSolid` block-notched
    cylinder, extruded-circle wall opening 60 − A₄₈(0.5)·3, two-box
    INTERSECTION overlap) + non-convex fallback regression. Phase-2
    typed entries for the five primitives and `IfcCsgSolid`.

- Phase 3 (swept-disk solids): `tessellate_item` now sweeps
  `IfcSweptDiskSolid` / `IfcSweptDiskSolidPolygonal` (`Directrix`,
  `Radius`, `InnerRadius`, `StartParam`, `EndParam`) into a watertight
  tube per the staged swept-disk digest — pipes, rods, railings,
  reinforcement bars.
  - 3-D directrix evaluation (`curve_points_3d`): `IfcPolyline`,
    `IfcIndexedPolyCurve` over `IfcCartesianPointList3D` with
    `IfcLineIndex` and three-point `IfcArcIndex` segments (the 2-D
    circumcircle construction carried out in the plane of the three
    points), `IfcTrimmedCurve` over a 3-D conic, full `IfcCircle` /
    `IfcEllipse`, and `IfcCompositeCurve` chains. `StartParam` /
    `EndParam` are honoured on a full-conic directrix (conic angle in
    the model plane-angle unit); a closed directrix (first ≈ last
    point) wraps seamlessly with no end caps.
  - Ring frames by parallel transport (the minimal rotation carrying
    each tangent to the next — no twist), with **exact elliptical mitre
    junctions**: at each path corner the ring plane is the mitre
    (bisector-normal) plane and the transported ring is stretched by
    1/cos(half-bend) within the bend plane, so a mitred polyline tube's
    volume is exactly cross-section-area × path-length. Solid rods get
    fan caps, `InnerRadius` pipes annular caps + a reversed inner wall.
  - 7 new tests: straight rod and hollow pipe (exact 48-gon volumes +
    radius membership), full-circle directrix torus (closed, volume
    within tessellation bounds, mitre-aware membership band), the
    digest's 3-D arc-directrix hollow pipe against Pappus, quarter-arc
    `StartParam`/`EndParam` trim, exact right-angle mitre volume, and a
    swept-disk first operand of an `IfcBooleanClippingResult`
    (documenting the schema's DISC/DISK WHERE-literal typo — the WHERE
    is deliberately not enforced). Phase-2 typed entries for
    `IfcSweptDiskSolid(Polygonal)`, `IfcTrimmedCurve`,
    `IfcCompositeCurve(Segment)`, `IfcEllipse`, `IfcLine`, `IfcVector`.

- Phase 3 (arcs + trimmed curves): profile boundary curves now cover
  the arc family per the staged arcs/trimmed-curves digest.
  - `IfcTrimmedCurve` over an `IfcCircle` / `IfcEllipse` / `IfcLine`
    basis: Cartesian trims are inverted through the conic
    parameterisation (`u` from `atan2(y/b, x/a)` in the conic frame),
    parameter trims are scaled by the model's plane-angle unit, and
    `MasterRepresentation` picks the authoritative form of a dual trim
    (`CARTESIAN` preferred for `UNSPECIFIED` — the parameter form is
    the digest's degree/radian interoperability hazard).
    `SenseAgreement` TRUE runs counter-clockwise (increasing `u`) from
    Trim1 to Trim2, FALSE clockwise; endpoints never swap. Arc
    tessellation density is `CIRCLE_SEGMENTS`·(swept/2π), ≥ 1.
  - `IfcArcIndex` (start / on-arc mid / end) segments of
    `IfcIndexedPolyCurve` fit the circumscribed circle through the
    three points, direction disambiguated by the mid point; junction
    points between segments are emitted once (position-based, shared
    with `IfcLineIndex` runs).
  - `IfcCompositeCurve` of `IfcCompositeCurveSegment`s (incl. the
    reparametrised subtype): each parent curve's points, reversed when
    `SameSense` is FALSE, junctions deduplicated; nesting bounded by a
    depth cap. Full `IfcEllipse` outer curves are also accepted.
  - New public `plane_angle_unit_scale(&StepFile)` — radians per model
    plane-angle unit, the `.PLANEANGLEUNIT.` analogue of
    `length_unit_scale` (SI radian prefixes + conversion-based degree
    chains). `IfcRevolvedAreaSolid.Angle` is now scaled by it too.
  - 8 new tests with exact inscribed-polygon volume assertions
    (three-point-arc half disc, quarter/long-way circle segments,
    Cartesian-master override of degree-polluted dual trims, degree
    model parameter trims, ellipse quarter segment, full-ellipse
    profile, four-segment stadium composite with a reversed
    `SameSense` segment) + a unit test for the degree/radian scale.

- Phase 3 (half-space clipping): `IfcBooleanResult` /
  `IfcBooleanClippingResult` DIFFERENCE with a half-space tool now
  genuinely **carves** the first operand instead of emitting it as
  authored, per the staged half-space clipping digest.
  - The `IfcHalfSpaceSolid.AgreementFlag` side convention: TRUE → the
    solid (removed) region is the negative side of the `IfcPlane` base
    surface's normal, FALSE → the positive side.
  - `IfcPolygonalBoundedHalfSpace` restricts the cut to the infinite
    prism of its closed 2-D `PolygonalBoundary` in its `Position` frame
    (a concave boundary is ear-clipped into convex prism pieces
    subtracted in sequence); `IfcBoxedHalfSpace` restricts it to its
    `Enclosure` `IfcBoundingBox`.
  - Mechanism: the operand's closed mesh is split by each region plane
    (Sutherland–Hodgman per triangle with shared-edge-canonical cut
    points) and every cut cross-section is **re-capped watertight** —
    boundary edges on the cut plane are chained into loops (leftmost-
    turn successor at pinch vertices, deterministic), grouped into
    outer/hole rings by winding, and triangulated hole-aware, so a cut
    through a hollow body caps as an annulus. The result is a union of
    closed pieces whose internal shared walls cancel exactly in the new
    public `TriMesh::signed_volume()` (divergence-theorem volume).
  - INTERSECTION with a plain / boxed half-space clips the operand to
    the solid side; a non-half-space DIFFERENCE tool still falls back
    to the unmodified first operand (mesh–mesh CSG is a later slice).
  - 9 new geometry tests with exact volume + watertightness (balanced
    directed edges) assertions: agreement-flag both ways, tilted-plane
    half-cube, clipping chains, polygonal-bounded (rectangular and
    concave-L footprints), boxed enclosure limit, half-space
    intersection, full-body clip → empty mesh, non-half-space tool
    fallback. Phase-2 typed entries for `IfcBoxedHalfSpace` and
    `IfcBoundingBox`.

- Phase 2 (unit resolution): new public `length_unit_scale(&StepFile)`
  — metres per model length unit, walked from
  `IfcProject.UnitsInContext` → `IfcUnitAssignment.Units` (§8.11.3.11:
  at most one unit per unit type) → the `.LENGTHUNIT.` unit. Supports
  `IfcSIUnit` (`.METRE.` with the full ISO 80000 decimal-prefix
  multiplier table) and `IfcConversionBasedUnit`(`WithOffset`) through
  its `IfcMeasureWithUnit` factor over a recursively resolved SI base.
  Returns `None` when unresolvable; the decoder keeps raw model units
  (no silent rescale). Typed entries for `IfcUnitAssignment`,
  `IfcSIUnit`, `IfcConversionBasedUnit`, `IfcMeasureWithUnit`. 4 new
  tests: wall fixture millimetres (10⁻³), column fixture inches
  (0.0254 via the real conversion-based chain), synthetic
  foot-through-metre resolution, unitless model → `None`.

- Phase 3 (polygonal-face voids + product-named nodes):
  - `IfcIndexedPolygonalFaceWithVoids.InnerCoordIndices` (§8.8.3.39:
    each inner list is one hole loop of the planar face) is now
    evaluated — polygonal face-set faces with voids leave their holes
    open through the shared plane-projection + bridge/ear-clip
    triangulator (extracted as `triangulate_face_3d`, shared with the
    Brep `IfcFace` walk). Concave plain polygonal faces are ear-clipped
    too (fan spill fixed); convex faces keep the fan output unchanged.
  - The registry decoder names each scene node after the owning
    product's `IfcRoot.Name` (else `KEYWORD#id`, else the shape's
    `#id`), so a decoded `Scene3D` reads as "Column #1" rather than
    anonymous shape ids.
  - 3 new tests (voided polygonal face area 12 + void-avoidance
    centroids, concave polygonal L-face area 3, product-named node on
    the column fixture).

- Phase 3 (Brep face holes + concave faces): `IfcFace` inner bounds are
  now real holes. The outer bound is identified by keyword
  (`IfcFaceOuterBound`, else the first bound); every remaining
  `IfcFaceBound` loop is projected — together with the outer loop —
  onto the face plane (Newell normal, robust for slightly non-planar
  loops) and triangulated hole-aware through the shared bridge +
  ear-clip machinery, so the hole area stays open instead of being
  covered. Convex single-bound faces keep the historical fan fast path
  (identical output); concave single-bound faces are ear-clipped,
  fixing fan spill outside the boundary. Per-bound `Orientation` flags
  remain unapplied (their normative description is not in the staged
  set). 3 new geometry tests with exact area-sum assertions (holed
  face 8 − 0.5 with hole-avoidance centroids, concave L-face area 3,
  holed face on a tilted x = z plane with in-plane areas 200 − 4√2).

- Phase 3 (presentation styling): the registry decoder now emits **one
  primitive per representation item** (new public
  `meshed_items_from_product_shape`) and carries the file's styling
  onto each primitive:
  - `IfcStyledItem` → `IfcSurfaceStyle` (directly or through the
    `IfcPresentationStyleAssignment` wrapper) →
    `IfcSurfaceStyleShading`/`IfcSurfaceStyleRendering.SurfaceColour`
    (`IfcColourRgb`) becomes the primitive's `Material.base_color`,
    with alpha `1 − Transparency`; materials are deduplicated per
    `IfcSurfaceStyle` and named from the style `Name`.
  - `IfcIndexedColourMap` on an `IfcTriangulatedFaceSet` becomes
    per-vertex colours: vertices are split per face (non-indexed
    primitive) so each triangle keeps its flat `ColourIndex` colour;
    the optional `Opacity` supplies alpha and out-of-range / missing
    rows fall back to white. The tessellation-with-individual-colors
    fixture now decodes with its red/green/yellow faces.
  - 2 new end-to-end registry tests (colour-map fixture with per-face
    colour assertions incl. the 11-of-12 `ColourIndex` fallback;
    synthetic styled extruded box asserting material name, RGB and
    alpha 0.75).

- Phase 3 (boolean composition): `tessellate_item` now evaluates
  `IfcBooleanResult` / `IfcBooleanClippingResult` (`Operator`,
  `FirstOperand`, `SecondOperand`, ISO 16739 §8.8.3.5) at the
  surface-mesh level, so CSG / Clipping body representations flow
  through the product-shape walk instead of failing as unsupported.
  - `UNION` merges the two operand boundary meshes (a boundary superset
    of the regularised union); one unsupported operand is tolerated if
    the other produced geometry.
  - `DIFFERENCE` emits the first operand's boundary as authored —
    the subtracted volume is **not yet carved**: exact half-space
    clipping needs the `IfcHalfSpaceSolid.AgreementFlag` side
    convention, which is not in the staged documentation set (docs gap
    filed). Clipping chains (a clipping result as first operand of
    another) nest, bounded by the shared recursion depth cap.
  - `INTERSECTION` is surfaced as `Unsupported` — no boundary-level
    approximation is defensible.
  - 6 new geometry tests (union merge + re-indexing, clipping emits
    first operand bit-identical, two-level clipping chain, intersection
    surfacing, cyclic-operand termination, CSG shape-representation
    walk); Phase-2 typed entries for `IfcBooleanResult`,
    `IfcBooleanClippingResult`, `IfcHalfSpaceSolid`,
    `IfcPolygonalBoundedHalfSpace`, `IfcPlane`.

- Phase 3 (indexed poly curves + composite profiles): profile boundary
  curves may now be `IfcIndexedPolyCurve` over an
  `IfcCartesianPointList2D` — either the whole point list in order (`$`
  `Segments`) or `IfcLineIndex` segments whose shared junction points
  are emitted once (the EXPRESS `Consecutive` WHERE rule); `IfcArcIndex`
  (three-point arc) segments remain `Unsupported` pending their
  semantics doc. `IfcCompositeProfileDef` resolves to the union of its
  component profiles, each swept independently and merged (extrusion and
  revolution both; the EXPRESS `NoRecursion` rule falls out naturally as
  `Unsupported`). 4 new geometry tests (segment-less polycurve,
  junction-sharing line segments, arc surfacing, two-component composite
  with per-component position checks); Phase-2 typed entries for
  `IfcIndexedPolyCurve`, `IfcCartesianPointList2D`,
  `IfcCompositeProfileDef`.

- Phase 3 (profile holes + hole-aware caps): swept-solid profiles now
  resolve to a full `ProfileArea` (outer ring + hole rings), and the
  extrusion / revolution caps are triangulated by hole bridging + ear
  clipping instead of a convex fan.
  - New profile kinds: `IfcArbitraryProfileDefWithVoids` (`InnerCurves`
    become hole rings), `IfcCircleHollowProfileDef` (annulus of `Radius`
    / `Radius − WallThickness`), and `IfcRectangleHollowProfileDef`
    (rectangular tube, `WallThickness` inset; the optional fillet radii
    are not yet applied). Attribute orders transcribed from
    `IFC4_ADD2.exp`; EXPRESS wall-thickness WHERE bounds enforced.
  - Hole side walls are emitted with inward winding for both extrusion
    and revolution; ring orientation is normalised counter-clockwise
    regardless of how the file authored its curves.
  - Bug fix: concave arbitrary profiles previously fan-triangulated
    their caps from vertex 0, spilling triangles outside the profile
    boundary; the ear-clipped caps now cover exactly the profile area
    (regression-tested with an L-profile whose cap area is asserted).
  - 5 new geometry unit tests with vertex-level / area-sum assertions
    (L-profile exact cap area, rectangular tube cap area 12 +
    hole-avoidance centroids, 48-gon annulus area, voided arbitrary
    profile area 15, hollow quarter-revolution counts). Also typed in
    the Phase-2 schema layer (`IfcArbitraryProfileDefWithVoids`,
    `IfcCircleHollowProfileDef`, `IfcRectangleHollowProfileDef`).

- Phase 3 (parameterised-profile widening): `profile_ring` now resolves
  `IfcCircleProfileDef` (`Radius`), `IfcEllipseProfileDef` (`SemiAxis1`
  along X, `SemiAxis2` along Y), and `IfcArbitraryClosedProfileDef`
  outer curves that are a full `IfcCircle` (`IfcConic.Position` +
  `Radius`), so cylinders / elliptic prisms / tori extrude and revolve
  through the same swept-solid paths. Attribute orders transcribed from
  `IFC4_ADD2.exp` (`IfcParameterizedProfileDef.Position` is the shared
  optional `IfcAxis2Placement2D`, applied to every generated ring
  point). Circular boundaries are approximated with 48
  counter-clockwise segments (`CIRCLE_SEGMENTS`, matching the revolve
  density). 5 new geometry unit tests (cylinder counts/radius check,
  positioned circle, ellipse equation, circle outer curve, full-turn
  torus with a vertex-level torus-membership assertion). Also typed in
  the Phase-2 schema layer (`IfcExtrudedAreaSolid`,
  `IfcArbitraryClosedProfileDef`, `IfcRectangleProfileDef`,
  `IfcCircleProfileDef`, `IfcEllipseProfileDef`, `IfcCircle`).

- Phase 3 (revolved-swept-solid slice): `tessellate_item` now revolves
  `IfcRevolvedAreaSolid` (`SweptArea`, `Position`, `Axis`, `Angle`) into
  a tessellated surface of revolution, so revolved bodies flow through
  the same `mesh_from_product_shape` / registry-decoder path into a
  `Scene3D`.
  - The 2-D profile ring (in the `Position` XY-plane, z = 0) is stepped
    through a fan of angular positions about the `Axis`
    `IfcAxis1Placement(Location, Axis)` line by `Angle` radians, via
    Rodrigues' rotation (`rotate_about_axis`). A full 2π revolution wraps
    closed (side walls only); a partial sweep adds fan end caps on the
    open first/last rings. Angular resolution is
    `REVOLVE_SEGMENTS_PER_TURN`(48) scaled by `Angle / 2π`. The optional
    `Position` `IfcAxis2Placement3D` re-places the solid. Attribute and
    derived-axis (`IfcAxis1Placement.Z` default world +Z) orders
    transcribed from `IFC4_ADD2.exp`.
  - Reuses the existing `profile_ring` (so arbitrary-polyline and
    rectangle profiles revolve); `IfcRevolvedAreaSolidTapered` /
    non-rectangle parameterised + curved-curve profiles remain
    `Unsupported`.
  - 6 new geometry unit tests (axis rotation, axis-1 placement defaults,
    full-turn closed wrap, quarter-turn end caps, zero-angle rejection,
    product-shape walk). Also typed in the Phase-2 schema layer
    (`IfcRevolvedAreaSolid`, `IfcAxis1Placement`).
- Phase 3 (mapped-item slice): `tessellate_item` now evaluates
  `IfcMappedItem` (`MappingSource`, `MappingTarget`), so reused /
  instanced representations flow through the same
  `mesh_from_shape_representation` / `mesh_from_product_shape` /
  registry-decoder path into a `Scene3D`.
  - `MappingSource` → `IfcRepresentationMap(MappingOrigin,
    MappedRepresentation)`: the source `IfcShapeRepresentation` is meshed
    in its own frame, lifted into the `MappingOrigin` `IfcAxis2Placement`,
    then placed by `MappingTarget`.
  - `MappingTarget` → `transformation_operator`: resolves
    `IfcCartesianTransformationOperator2D` / `…2DnonUniform` / `…3D` /
    `…3DnonUniform` (`Axis1`, `Axis2`, `LocalOrigin`, `Scale`[, `Axis3`]
    [, `Scale2`, `Scale3`]) to a `Transform`. The orthonormal axis basis
    is the EXPRESS `IfcBaseAxis` derivation (`base_axes`: `U1` =
    normalise(`Axis1`) default world X, `U2` = `Axis2` ⟂ `U1` default
    world Y, `U3` = `U1`×`U2`); each column is scaled by its (uniform or
    per-axis) `Scale` and translated by `LocalOrigin`. Attribute orders
    transcribed from `IFC4_ADD2.exp`.
  - Mapped items may nest (a source representation can itself contain
    `IfcMappedItem`s); recursion is bounded by `MAX_MAP_DEPTH` and a
    self-referential map surfaces `Unsupported` rather than looping.
  - 10 new geometry unit tests (identity / translation / uniform +
    non-uniform scale / rotated axes / mapping-origin fold / nested
    composition / shape-rep walk / self-reference bounding / 2-D
    operator).
- Phase 2 (mapped-item typing): `IfcMappedItem`, `IfcRepresentationMap`,
  and the 3-D Cartesian transformation operators are now in the typed
  schema layer (`EntityKind::Geometry`), with `TypedEntity` accessors
  `mapping_source` / `mapping_target` / `mapping_origin` /
  `mapped_representation`. Attribute orders transcribed from
  `IFC4_ADD2.exp`; 1 new schema unit test walking the mapped-item chain
  by attribute name.
- Phase 3 (extruded-swept-solid slice): `tessellate_item` now sweeps
  `IfcExtrudedAreaSolid` (`SweptArea`, `Position`, `ExtrudedDirection`,
  `Depth`) into a closed prism, so extruded bodies flow through the same
  `mesh_from_product_shape` / registry-decoder path into a `Scene3D`.
  - The 2-D profile is resolved to its outer ring from
    `IfcArbitraryClosedProfileDef` (`OuterCurve` an `IfcPolyline`; a
    duplicated closing point is dropped) or `IfcRectangleProfileDef`
    (centred `XDim`×`YDim`, optional 2-D `Position` applied via the
    EXPRESS `IfcBuild2Axes` derivation). Attribute orders transcribed
    from the staged `IFC4_ADD2.exp` declarations.
  - The ring is swept along `Depth · normalise(ExtrudedDirection)` into a
    bottom cap, an offset top cap, and one side-wall quad per profile
    edge; the optional `Position` `IfcAxis2Placement3D` re-places the
    whole solid (§8.8.3.15: the direction and profile are in the position
    coordinate system).
  - The wall fixture (body / opening / window are polyline-profile
    extrusions) now decodes to three 8-vertex boxes instead of reporting
    `Unsupported`. Revolved / surface-curve / tapered solids,
    non-rectangle parameterised + curved-curve profiles, and `Voids`
    (profile-hole) subtraction remain `Unsupported`.
  - New `GeometryError::BadProfile` variant; 9 new geometry unit tests +
    2 wall-fixture tests; the registry wall test now asserts a 3-box
    scene.
- Phase 3 (faceted-Brep slice): `tessellate_item` now evaluates the
  faceted boundary-representation family in addition to the index-based
  tessellations, so faceted-Brep bodies flow through the same
  `mesh_from_product_shape` / registry-decoder path into a `Scene3D`.
  - `IfcFacetedBrep` / `IfcFacetedBrepWithVoids` (`IfcManifoldSolidBrep.
    Outer : IfcClosedShell` + optional `Voids`), `IfcFaceBasedSurfaceModel`
    (`FbsmFaces`) and `IfcShellBasedSurfaceModel` (`SbsmBoundary`, the
    `IfcShell` SELECT of `IfcClosedShell` / `IfcOpenShell`).
  - Each shell (`IfcConnectedFaceSet.CfsFaces : SET OF IfcFace`) is walked
    to its faces; every face's outer `IfcFaceBound` / `IfcFaceOuterBound`
    resolves to an `IfcPolyLoop` (`Polygon : LIST [3:?] OF
    IfcCartesianPoint`) which is fan-triangulated. Vertices are pooled
    in a `HashMap`-deduplicated table keyed by `IfcCartesianPoint` id, so
    a point shared by several loops (§8.8.3.18 guarantees ≥3) becomes one
    mesh vertex. Attribute orders transcribed from `IFC4_ADD2.exp`.
  - Per-bound `Orientation` and `Voids` boolean subtraction are not yet
    applied (outer surface meshed as authored); advanced (curved) breps
    (`IfcAdvancedBrep` / `IfcFaceSurface`) stay `Unsupported`.
  - 9 new geometry unit tests (tetra point-dedup, quad fan, outer-bound
    preference, `…WithVoids`, face/shell surface models, degenerate-loop
    rejection, Brep-via-`IfcShapeRepresentation`).
- Phase 2 (geometry-primitive slice): the core geometric-representation-
  item entities are now in the typed schema layer
  (`oxideav_ifc::schema`).
  - New `EntityKind::Geometry` plus `SCHEMA` entries for
    `IfcCartesianPoint` (`Coordinates`), `IfcDirection`
    (`DirectionRatios`), `IfcAxis2Placement2D` (`Location`,
    `RefDirection`), `IfcAxis2Placement3D` (`Location`, `Axis`,
    `RefDirection`), `IfcPolyline` (`Points`), and
    `IfcShapeRepresentation` (`ContextOfItems`,
    `RepresentationIdentifier`, `RepresentationType`, `Items`).
    Attribute orders transcribed from the staged `IFC4_ADD2.exp`
    inheritance chains (IfcPoint / IfcPlacement / IfcCurve /
    IfcBoundedCurve / IfcRepresentation / IfcShapeModel supertypes add
    no serialised attributes).
  - `TypedEntity` accessors over the new slice: `coordinates`,
    `direction_ratios`, `location`, `axis`, `ref_direction`, `points`,
    `items`, `context_of_items`, `representation_identifier`,
    `representation_type` (integer literals where REAL is expected are
    widened via `Value::as_number`; `$` slots and missing attributes
    yield `None`).
  - Geometry-kind entities are typed but never enter the spatial-model
    `products()` / `spatial_elements()` enumerations.
  - 6 new schema unit tests (point/direction typing, 2-D + 3-D axis
    placements, polyline point lists, shape-representation resolution,
    spatial-model exclusion) + 2 fixture integration tests walking the
    column's product→shape→placement chain to its placed origin
    `(432, 288, 48)` and the wall's `Axis` polyline — all through the
    typed layer.
- Phase 3 (placement slice): `IfcLocalPlacement` world-positioning.
  - `Transform { cols, translation }` — a 3-D affine map (column-major
    3×3 linear part + translation) with `apply` / `compose` and an
    `IDENTITY` constant.
  - `placement_transform(step, id)` — folds an `IfcObjectPlacement`'s
    `IfcLocalPlacement.PlacementRelTo` chain (leaf → absolute root) into
    one world transform. Each `IfcAxis2Placement3D(Location, Axis,
    RefDirection)` resolves its orthonormal rotation columns through the
    EXPRESS `IfcBuildAxes` derivation (Z = normalise(`Axis`),
    X = `RefDirection` projected ⟂ to Z and normalised, Y = Z × X;
    `IfcFirstProjAxis` / `IfcNormalise` / `IfcCrossProduct` /
    `IfcDotProduct` implemented for the 3-D direction case). Absent
    `Axis`/`RefDirection` default to world Z/X; cyclic `PlacementRelTo`
    chains are bounded by a depth cap.
  - `TriMesh::transformed` / `TriMesh::transform` — map a mesh's
    vertices through a `Transform`.
  - `registry` decoder now positions each tessellated body in world
    space: the owning product (found by back-scanning for the instance
    whose `Representation` references the shape, so proxy products
    outside the typed slice are covered) supplies the placement chain.
    The column fixture's body lands at its placed origin `(432,288,48)`.
  - 11 placement unit tests (default + explicit + rotated axes,
    `RefDirection` orthogonalisation, chain composition, rotation-then-
    translation, cycle bounding, `TriMesh` transform) + a fixture test
    asserting the column's world coordinates + a decoder test asserting
    the placed scene extents.
- Phase 3 (tessellation slice): geometry extraction
  (`oxideav_ifc::geometry`) turning the tessellation representation
  items a product points at into plain triangle meshes. Std-only, so
  available in `--no-default-features` builds.
  - `TriMesh { positions, triangles }` — flat indexed mesh in local
    coordinate space; triangles are zero-based with the one-based STEP
    `CoordIndex` and any optional `PnIndex` indirection resolved.
  - `tessellate_item` — one `IfcTriangulatedFaceSet`
    (`Coordinates`, `Normals`, `Closed`, `CoordIndex`, `PnIndex`) or
    `IfcPolygonalFaceSet` (`Coordinates`, `Closed`, `Faces`, `PnIndex`,
    each `IfcIndexedPolygonalFace` fan-triangulated) → `TriMesh`, both
    reading the shared `IfcCartesianPointList3D` via the
    `IfcTessellatedFaceSet.Coordinates` supertype attribute. Other
    keywords → `GeometryError::Unsupported`.
  - `mesh_from_shape_representation` / `mesh_from_product_shape` — walk
    a product's `Representation` →
    `IfcProductDefinitionShape.Representations` →
    `IfcShapeRepresentation.Items`, merging supported items and
    skipping unsupported geometry styles.
  - `registry` decoder now builds a real `Scene3D`: one node + mesh per
    tessellated `IfcProductDefinitionShape`. Vertices are emitted in
    local space (placement transforms are a later slice); a model with
    no tessellation reports `Unsupported`.
  - 8 geometry unit tests (incl. `PnIndex` indirection, fan
    triangulation, out-of-range / zero-index rejection) + 5 fixture
    integration tests over the real buildingSMART meshes + updated
    registry-decoder tests asserting populated scenes.
- Phase 2: EXPRESS schema typing (`oxideav_ifc::schema`) over the
  Phase-1 positional instance graph, for the core IFC 4 entity slice.
  - `EntitySchema` / `SCHEMA` / `schema_of` — static table mapping
    each entity keyword to its EXPRESS-serialisation attribute names
    (inheritance chain concatenated parent-first), hand-transcribed
    from the staged `IFC4_ADD2.exp` declarations.
  - `TypedEntity` — borrowing view resolving attribute names to
    positional `Value`s (`attr`, `attrs`, `global_id`, `name`,
    `description`, `object_placement`, `representation`,
    `predefined_type`), tolerant of truncated trailing optionals.
  - `Model` — folds `IfcRelAggregates` +
    `IfcRelContainedInSpatialStructure` into a navigable
    project → site → building → storey → space → element tree
    (`project`, `aggregated_children`, `contained_elements`,
    `spatial_elements`, `products`).
  - Slice: `IfcProject`, the four spatial-structure elements, the
    common building elements (wall/column/beam/slab/door/window/
    opening), `IfcLocalPlacement`, `IfcProductDefinitionShape`,
    `IfcGeometricRepresentationContext`, and the two relationships.
  - 11 schema unit tests + 3 typed-model integration tests over the
    staged IFC 4 fixtures (full spatial hierarchy, column-in-site,
    direct containment).
- Phase 1: clean-room STEP physical-file (ISO 10303-21) parser —
  `probe_step` / `parse_step` / `parse_step_with_limits` producing a
  typed `StepFile` (typed `FILE_DESCRIPTION` / `FILE_NAME` /
  `FILE_SCHEMA` header + `#id → ParsedInstance` instance graph).
- Full Part 21 parameter grammar: `$` / `*` placeholders, integers,
  reals, strings with the §6.4.3 escape directives (`''`, `\\`,
  `\X\`, `\X2\`/`\X4\` runs, `\S\`, `\P?\`), `.ENUM.` literals,
  `"hex"` binaries, typed/SELECT parameters, nested aggregates, and
  forward-referencing `#id` entity references.
- Graph utilities: `resolve`, `references_of`, cycle-safe
  `reachable_from`, `dangling_references`.
- DoS hardening (`StepLimits`): input-size, instance-count,
  nesting-depth, and string-length caps.
- `registry` feature (default-on): `IfcDecoder` implementing
  `oxideav_mesh3d::Mesh3DDecoder` (magic probe + structure
  validation), `make_decoder()`, and `register_mesh3d()` under format
  id `"ifc"` / extension `.ifc`.
- Test suite: 31 unit tests + 10 integration tests, including the
  five buildingSMART IFC 4 sample fixtures (CC-BY 4.0) parsed with
  exact instance counts, schema assertions, and spot-checked
  entities.
