//! Phase 3: tessellated-geometry extraction.
//!
//! Phase 1 ([`crate::parser`]) gives a positional instance graph and
//! Phase 2 ([`crate::schema`]) names the attributes of the spatial /
//! product slice. This module turns the *geometric representation
//! items* a product points at into plain triangle meshes — the first
//! Phase-3 slice covers the two tessellation entities:
//!
//! * **`IfcTriangulatedFaceSet`** (`Coordinates`, `Normals`, `Closed`,
//!   `CoordIndex`, `PnIndex`) — a list of triangles, each a triple of
//!   one-based indices into a shared point list (ISO 16739 §8.8.3.47 /
//!   IFC4 EXPRESS `IfcTriangulatedFaceSet`).
//! * **`IfcPolygonalFaceSet`** (`Coordinates`, `Closed`, `Faces`,
//!   `PnIndex`) — a list of `IfcIndexedPolygonalFace` records, each a
//!   convex polygon of one-based indices; this module fan-triangulates
//!   every face (§8.8.3.39 / IFC4 EXPRESS `IfcPolygonalFaceSet`).
//!
//! Both face-set kinds carry their vertices in a shared
//! `IfcCartesianPointList3D` (`CoordList : LIST OF LIST [3:3] OF
//! IfcLengthMeasure`) reached through the supertype attribute
//! `IfcTessellatedFaceSet.Coordinates`. The optional `PnIndex` adds one
//! more one-based indirection: a `CoordIndex` value *i* selects
//! `PnIndex[i]`, which is then the one-based row of the point list
//! (§8.8.3.47, "Use of PnIndex").
//!
//! The output [`TriMesh`] is std-only (no framework dependency), so it
//! is available in `--no-default-features` builds. The `registry`
//! decoder lifts it into an `oxideav_mesh3d::Scene3D`.
//!
//! Alongside the index-based tessellations this module also evaluates
//! the **faceted boundary representation** family, whose faces are
//! explicit polygons of `IfcCartesianPoint` references rather than
//! indices into a shared list:
//!
//! * **`IfcFacetedBrep`** / **`IfcFacetedBrepWithVoids`** — a manifold
//!   solid whose `Outer` (and, for the …WithVoids subtype, each `Voids`)
//!   is an `IfcClosedShell` (§8.8.3.18 / IFC4 EXPRESS
//!   `IfcManifoldSolidBrep.Outer`).
//! * **`IfcFaceBasedSurfaceModel`** (`FbsmFaces : SET OF
//!   IfcConnectedFaceSet`) and **`IfcShellBasedSurfaceModel`**
//!   (`SbsmBoundary : SET OF IfcShell`, the SELECT of
//!   `IfcClosedShell` / `IfcOpenShell`) — collections of shells.
//!
//! Each shell (`IfcConnectedFaceSet.CfsFaces : SET OF IfcFace`) holds
//! `IfcFace`s; every face's outer `IfcFaceBound` (the `IfcFaceOuterBound`
//! when present, else the first bound) carries an `IfcPolyLoop` whose
//! `Polygon : LIST [3:?] OF IfcCartesianPoint` — or an `IfcEdgeLoop`
//! whose oriented edges' `IfcEdgeCurve` geometry is sampled between
//! the edge vertices (`edge_run`), shared between the faces meeting at
//! the edge — is triangulated — convex
//! single-bound loops by a fan, concave loops and faces with inner
//! (hole) bounds by projecting onto the face plane (Newell normal) and
//! triangulating hole-aware, so face holes stay open. The shared vertex
//! table is de-duplicated by `IfcCartesianPoint` id so a point
//! referenced by several loops contributes one mesh vertex (§8.8.3.18:
//! "each Cartesian point shall be referenced by at least three poly
//! loops"). Per-bound `Orientation` flags ARE applied — a FALSE bound
//! contributes its loop reversed, so a closed shell's effective
//! windings yield consistently outward normals (face-orientation
//! digest §2).
//!
//! Beyond the face-set / Brep families this module also sweeps the
//! linear **swept area solid**:
//!
//! * **`IfcExtrudedAreaSolid`** (`SweptArea`, `Position`,
//!   `ExtrudedDirection`, `Depth`) — a 2-D profile area swept along a
//!   direction by a depth into a closed prism (§8.8.3.15). The profile is
//!   resolved to its outer ring from an `IfcArbitraryClosedProfileDef`
//!   (`IfcPolyline` outer curve) or an `IfcRectangleProfileDef`
//!   (centred `XDim`×`YDim`, with an optional 2-D `Position`), then a
//!   bottom cap, a `Depth · ExtrudedDirection`-offset top cap, and a
//!   side-wall quad per profile edge are emitted and re-placed by the
//!   solid's optional `Position` `IfcAxis2Placement3D`.
//!
//! It also resolves the **mapped item** instancing entity:
//!
//! * **`IfcMappedItem`** (`MappingSource`, `MappingTarget`) — the
//!   inserted instance of a source `IfcRepresentationMap`'s
//!   `MappedRepresentation`, meshed in its own frame, lifted into the
//!   map's `MappingOrigin` `IfcAxis2Placement`, then placed by the
//!   `MappingTarget` `IfcCartesianTransformationOperator`
//!   (2D / 3D / 3DnonUniform — orthonormal `IfcBaseAxis` columns scaled
//!   by `Scale`(`/Scale2`/`Scale3`), translated by `LocalOrigin`).
//!   Mapped items may nest (a source representation can contain further
//!   mapped items); recursion is bounded by a depth cap.
//!
//! Swept-solid profiles are resolved as full areas (`ProfileArea`):
//! arbitrary closed profiles (polyline or full-circle outer curves,
//! with or without voids), rectangles (plain and hollow), circles
//! (plain and hollow), and ellipses. Caps are triangulated hole-aware
//! (`triangulate_profile`), so concave and holed profiles mesh
//! correctly; hole side walls are emitted for hollow / voided profiles.
//!
//! Boolean results (`IfcBooleanResult` / `IfcBooleanClippingResult`)
//! are evaluated on the operand meshes: a plain `IfcHalfSpaceSolid`
//! tool splits the first operand along its base plane and re-caps the
//! cut (the `AgreementFlag` side convention of the half-space clipping
//! digest); every other tool — the prism-restricted
//! `IfcPolygonalBoundedHalfSpace`, the box-restricted
//! `IfcBoxedHalfSpace`, and any closed solid, convex or not — goes
//! through the mesh–mesh Boolean of the `csg` submodule (a binary
//! space partition with coplanar handling, seams stitched watertight),
//! so UNION / INTERSECTION / DIFFERENCE all carve genuinely.
//!
//! Profile boundary curves cover arcs: `IfcTrimmedCurve` over a
//! circle / ellipse / line basis (Cartesian and parameter trims,
//! `SenseAgreement`, `MasterRepresentation`, model plane-angle unit
//! applied to parameter trims), `IfcArcIndex` three-point arc segments
//! in `IfcIndexedPolyCurve`, full `IfcEllipse` boundaries,
//! `IfcCompositeCurve` chains with per-segment `SameSense`, and the
//! B-spline family (`IfcBSplineCurveWithKnots`, its rational subtype,
//! the IFC 2x3 Bézier curves — see the `bspline` submodule) in both the
//! 2-D profile plane and as 3-D directrices.
//!
//! **`IfcSweptDiskSolid`** (and its `…Polygonal` subtype) sweeps a disk
//! or annulus along a 3-D directrix (polyline, indexed poly-curve with
//! line/arc segments, trimmed or full circle, composite curve):
//! parallel-transported ring frames, exact elliptical mitre junctions
//! at path corners, end caps on open paths and seamless wrap on closed
//! ones — pipes, rods and rebar mesh watertight.
//!
//! **`IfcSectionedSolidHorizontal`** lofts a series of profiles placed
//! at distance-along stations of a 3-D directrix (the IFC 4.3
//! infrastructure solid): sections are kept **level** (profile +y →
//! global +z, +x → the horizontal lateral direction), lateral /
//! vertical station offsets apply, and sub-stations are interpolated
//! at every directrix vertex so the loft follows the curve.
//!
//! The **CSG primitives** (`IfcBlock`, `IfcRectangularPyramid`,
//! `IfcRightCircularCone`, `IfcRightCircularCylinder`, `IfcSphere`)
//! mesh with their per-primitive anchoring (block/pyramid by base
//! corner, cone on its base centre, cylinder and sphere centred), and
//! `IfcCsgSolid` evaluates its tree root; primitives are Boolean
//! operands like any other closed solid.
//!
//! The tapered sweeps (`IfcExtrudedAreaSolidTapered` /
//! `IfcRevolvedAreaSolidTapered`) loft the section linearly to
//! `EndSweptArea`; the named parameterised profiles (I/L/T/U/Z/C,
//! rounded rectangle, trapezium — see the `profiles` submodule) and
//! derived / mirrored profiles feed every sweep.
//!
//! The **directrix-swept area solids** `IfcFixedReferenceSweptAreaSolid`
//! (+ the 4.3 `IfcDirectrixDerivedReferenceSweptAreaSolid`) and
//! `IfcSurfaceCurveSweptAreaSolid` sweep a profile along a 3-D directrix
//! (any supported 3-D curve incl. B-splines), the profile plane ⟂ the
//! tangent and its +x axis following the `FixedReference` direction /
//! the `ReferenceSurface` normal (elementary surfaces — see the
//! `surfaces` submodule), with mitred corners, `StartParam` / `EndParam`
//! as parameters or `IFCLENGTHMEASURE` distances, and closed-path wrap.
//!
//! `IfcAdvancedBrep` / `IfcAdvancedBrepWithVoids` follow the same
//! shell walk; planar `IfcAdvancedFace`s take the polygon path and
//! curved ones (cylindrical / spherical / toroidal / B-spline /
//! revolved / extruded face surfaces) the parameter-space trimmer of
//! the `trim` submodule.
//!
//! **`IfcSectionedSpine`** lofts profiles placed by explicit
//! `IfcAxis2Placement3D`s along a composite spine, blending
//! sub-sections at the spine vertices between placements.
//!
//! **Bounded surfaces** as representation items — `IfcCurveBoundedPlane`
//! and `IfcRectangularTrimmedSurface` — mesh as open sheets.
//!
//! **`IfcCurveBoundedSurface`** meshes a region of any parameterised
//! basis surface bounded by p-curves (`IfcPcurve` / `IfcSurfaceCurve`
//! chains in `IfcBoundaryCurve`s) through the same trimmer, with an
//! implicit outer boundary at the surface's parameter extents.
//!
//! **`IfcSectionedSurface`** lofts open (CURVE) profiles at linear
//! placement stations into a sheet the way the horizontal sectioned
//! solid lofts areas; both honour a placement's explicit `Axis` /
//! `RefDirection`. `IfcTriangulatedIrregularNetwork` reads as its
//! triangulated face set.

use crate::parser::StepFile;
use crate::value::Value;

mod alignment;
pub(crate) mod bspline;
mod cdt;
mod csg;
pub mod kernel;
mod profiles;
pub(crate) mod session;
mod surfaces;
mod sweep;
mod trim;

pub use csg::{BooleanOperator, mesh_boolean};

/// A flat, indexed triangle mesh in the local coordinate space of the
/// representation item it was extracted from.
///
/// Coordinates are `f64` (the wire carries `IfcLengthMeasure` reals);
/// the registry decoder narrows to `f32` when building a `Scene3D`.
/// `triangles` are **zero-based** triples into `positions` — the
/// one-based STEP indices have already been resolved (and `PnIndex`
/// indirection applied) during extraction.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct TriMesh {
    /// Vertex positions, one `[x, y, z]` per point.
    pub positions: Vec<[f64; 3]>,
    /// Triangle connectivity: zero-based indices into `positions`.
    pub triangles: Vec<[u32; 3]>,
}

impl TriMesh {
    /// Number of triangles.
    pub fn triangle_count(&self) -> usize {
        self.triangles.len()
    }

    /// Number of vertices.
    pub fn vertex_count(&self) -> usize {
        self.positions.len()
    }

    /// `true` when the mesh carries no triangles.
    pub fn is_empty(&self) -> bool {
        self.triangles.is_empty()
    }

    /// Signed enclosed volume by the divergence theorem:
    /// `Σ det(a, b, c) / 6` over the triangles.
    ///
    /// Positive for a watertight mesh whose triangles wind
    /// counter-clockwise seen from outside (outward normals). Only
    /// meaningful for closed meshes; internal coincident face pairs
    /// with opposite winding cancel exactly, so a mesh assembled from
    /// several capped closed pieces still reports the true total.
    pub fn signed_volume(&self) -> f64 {
        let mut six_v = 0.0;
        for t in &self.triangles {
            let a = self.positions[t[0] as usize];
            let b = self.positions[t[1] as usize];
            let c = self.positions[t[2] as usize];
            six_v += a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
                + a[2] * (b[0] * c[1] - b[1] * c[0]);
        }
        six_v / 6.0
    }
}

/// Why tessellation extraction could not produce a mesh.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum GeometryError {
    /// The instance id does not exist in the file.
    MissingInstance(u64),
    /// A representation item is a geometry style this slice does not yet
    /// evaluate (revolved swept solid, advanced Brep, boolean result,
    /// …). Carries the offending entity keyword.
    Unsupported(String),
    /// A face-set's `Coordinates` reference is missing, not an
    /// `IfcCartesianPointList3D`, or otherwise malformed.
    BadCoordinates,
    /// A one-based index (in `CoordIndex` / a face / `PnIndex`) is zero
    /// or points past the end of the list it indexes.
    IndexOutOfRange,
    /// A coordinate row did not have three numeric components.
    BadCoordinate,
    /// A swept-area solid's profile (`SweptArea`) is malformed, of an
    /// unsupported profile kind, or yields fewer than three planar
    /// points.
    BadProfile,
}

impl core::fmt::Display for GeometryError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::MissingInstance(id) => write!(f, "no instance #{id}"),
            Self::Unsupported(kw) => {
                write!(f, "unsupported geometry representation item `{kw}`")
            }
            Self::BadCoordinates => {
                f.write_str("face-set Coordinates is not a valid IfcCartesianPointList3D")
            }
            Self::IndexOutOfRange => f.write_str("tessellation index out of range"),
            Self::BadCoordinate => f.write_str("coordinate row is not three reals"),
            Self::BadProfile => f.write_str("swept-area solid profile is malformed or unsupported"),
        }
    }
}

impl std::error::Error for GeometryError {}

/// Resolve and tessellate one geometric-representation item by id.
///
/// Dispatches on the entity keyword: `IFCTRIANGULATEDFACESET` and
/// `IFCPOLYGONALFACESET` produce a [`TriMesh`]; any other keyword is a
/// [`GeometryError::Unsupported`]. This is the lowest-level entry —
/// most callers want [`mesh_from_shape_representation`] or the
/// `Model`-level walk.
pub fn tessellate_item(step: &StepFile, id: u64) -> Result<TriMesh, GeometryError> {
    let _session = session::Session::enter(step);
    tessellate_item_depth(step, id, 0)
}

/// The largest `IfcMappedItem` / `IfcShapeRepresentation` nesting depth
/// that [`tessellate_item`] will follow. Mapped items may reuse other
/// mapped items (nested blocks); this bound keeps a malformed self-
/// referential map (which the EXPRESS `ApplicableMappedRepr` informal
/// proposition forbids, but a file may still contain) from recursing
/// without end.
const MAX_MAP_DEPTH: usize = 64;

/// Depth-tracked core of [`tessellate_item`]. `depth` counts how many
/// `IfcMappedItem` indirections have been followed so far.
fn tessellate_item_depth(step: &StepFile, id: u64, depth: usize) -> Result<TriMesh, GeometryError> {
    let inst = step.get(id).ok_or(GeometryError::MissingInstance(id))?;
    match inst.keyword.as_str() {
        // IfcTriangulatedIrregularNetwork adds Flags (per-triangle
        // integers with no geometric meaning); the face set is the same.
        "IFCTRIANGULATEDFACESET" | "IFCTRIANGULATEDIRREGULARNETWORK" => {
            triangulated_face_set(step, &inst.args)
        }
        "IFCPOLYGONALFACESET" => polygonal_face_set(step, &inst.args),
        // Faceted boundary representation: Outer (and, for the …WithVoids
        // subtype, Voids) are IfcClosedShells of polygonal IfcFaces.
        "IFCFACETEDBREP" | "IFCFACETEDBREPWITHVOIDS" => faceted_brep(step, &inst.args),
        // Advanced (curved) boundary representation: the same Outer /
        // Voids layout over IfcAdvancedFaces bounded by edge loops.
        "IFCADVANCEDBREP" | "IFCADVANCEDBREPWITHVOIDS" => faceted_brep(step, &inst.args),
        // Surface models: collections of IfcConnectedFaceSet / IfcShell.
        "IFCFACEBASEDSURFACEMODEL" | "IFCSHELLBASEDSURFACEMODEL" => surface_model(step, &inst.args),
        // Swept area solid: sweep a 2-D profile along a direction.
        // The tapered subtype adds EndSweptArea (index 4): the section
        // varies linearly from SweptArea to EndSweptArea along the sweep.
        "IFCEXTRUDEDAREASOLID" | "IFCEXTRUDEDAREASOLIDTAPERED" => {
            extruded_area_solid(step, &inst.args)
        }
        // Revolved area solid: revolve a 2-D profile about an axis line.
        "IFCREVOLVEDAREASOLID" | "IFCREVOLVEDAREASOLIDTAPERED" => {
            revolved_area_solid(step, &inst.args)
        }
        // Swept disk solid: a disk / annulus swept along a 3-D directrix.
        "IFCSWEPTDISKSOLID" | "IFCSWEPTDISKSOLIDPOLYGONAL" => swept_disk_solid(step, &inst.args),
        // Directrix-swept area solids: a profile swept along a 3-D
        // directrix with its frame fixed by a reference direction or a
        // reference surface's normal.
        "IFCFIXEDREFERENCESWEPTAREASOLID"
        | "IFCDIRECTRIXDERIVEDREFERENCESWEPTAREASOLID"
        | "IFCSURFACECURVESWEPTAREASOLID" => {
            directrix_swept_area_solid(step, &inst.keyword, &inst.args)
        }
        // Sectioned solid: profiles lofted at stations along a directrix.
        "IFCSECTIONEDSOLIDHORIZONTAL" => sectioned_solid_horizontal(step, &inst.args),
        // Sectioned surface: open (CURVE) profiles lofted the same way
        // into a sheet.
        "IFCSECTIONEDSURFACE" => sectioned_surface(step, &inst.args),
        // Sectioned spine: profiles placed by explicit placements along
        // a composite spine curve and lofted.
        "IFCSECTIONEDSPINE" => sectioned_spine(step, &inst.args),
        // Bounded surfaces as representation items (open sheets).
        "IFCCURVEBOUNDEDPLANE" => curve_bounded_plane(step, &inst.args),
        // Annotation fill: a planar region between boundary curves.
        "IFCANNOTATIONFILLAREA" => annotation_fill_area(step, &inst.args),
        // A set of points, curves and surfaces: its surfaces mesh.
        "IFCGEOMETRICSET" | "IFCGEOMETRICCURVESET" => geometric_set(step, &inst.args, depth),
        "IFCRECTANGULARTRIMMEDSURFACE" => rectangular_trimmed_surface(step, &inst.args),
        "IFCCURVEBOUNDEDSURFACE" => curve_bounded_surface(step, &inst.args),
        // Parametric CSG primitives (swept-disk digest §3) and the CSG
        // tree root wrapper.
        "IFCBLOCK"
        | "IFCRECTANGULARPYRAMID"
        | "IFCRIGHTCIRCULARCONE"
        | "IFCRIGHTCIRCULARCYLINDER"
        | "IFCSPHERE" => csg_primitive(step, &inst.keyword, &inst.args),
        "IFCCSGSOLID" => {
            // IfcCsgSolid(TreeRootExpression : IfcCsgSelect).
            if depth >= MAX_MAP_DEPTH {
                return Err(GeometryError::Unsupported("IFCCSGSOLID".to_string()));
            }
            let root = inst
                .args
                .first()
                .and_then(Value::as_reference)
                .ok_or(GeometryError::BadCoordinates)?;
            tessellate_item_depth(step, root, depth + 1)
        }
        // Mapped item: instance a source representation under a Cartesian
        // transformation operator.
        "IFCMAPPEDITEM" => mapped_item(step, &inst.args, depth),
        // Boolean composition of two solid operands.
        "IFCBOOLEANRESULT" | "IFCBOOLEANCLIPPINGRESULT" => boolean_result(step, &inst.args, depth),
        other => Err(GeometryError::Unsupported(other.to_string())),
    }
}

// =====================================================================
// IfcBooleanResult (Operator, FirstOperand, SecondOperand)
//
// The result of a regularised Boolean operation on two solid operands
// (ISO 16739 §8.8.3.5): UNION is the set of points in either operand,
// INTERSECTION the points in both, DIFFERENCE the points in the first
// but not the second. IfcBooleanClippingResult restricts the operator
// to DIFFERENCE with a half-space second operand (the common
// "wall clipped by a plane" case).
//
// Evaluation composes the operand *boundary meshes*:
// * A tool that is a plain `IfcHalfSpaceSolid` splits the first
//   operand's closed mesh along its base plane and re-caps the cut
//   (`split_mesh_by_plane`) — exact and watertight. The side
//   convention is the AgreementFlag rule of the half-space digest §2:
//   TRUE selects the negative side of the base plane as the solid
//   (removed) region, FALSE the positive side.
// * Any other tool is evaluated by the mesh–mesh Boolean of the `csg`
//   submodule: the bounded half-spaces (`IfcPolygonalBoundedHalfSpace`
//   — the prism of its 2-D boundary, digest §3 — and `IfcBoxedHalfSpace`
//   — its `Enclosure` box, §4) are first materialised as finite solids
//   covering the first operand's extent, and a solid tool (a CSG
//   primitive, any swept / Brep / tessellated solid, a nested Boolean
//   result) is used as meshed, convex or not.
// * UNION of two closed operands is the regularised union; when an
//   operand is not a closed mesh (an open sheet) the boundaries are
//   merged as authored instead.
// * A DIFFERENCE tool that cannot be meshed (unsupported entity) or is
//   not closed leaves the first operand as authored — visible rather
//   than dropped; INTERSECTION with such a tool is Unsupported.
//
// Operands may be any meshable solid, including nested boolean results
// (clipping chains); recursion shares the mapped-item depth cap.
// =====================================================================
fn boolean_result(step: &StepFile, args: &[Value], depth: usize) -> Result<TriMesh, GeometryError> {
    if depth >= MAX_MAP_DEPTH {
        // A cyclic operand chain (malformed file): stop rather than
        // recurse without end.
        return Err(GeometryError::Unsupported("IFCBOOLEANRESULT".to_string()));
    }
    // Operator : IfcBooleanOperator (index 0) — .UNION. / .INTERSECTION.
    // / .DIFFERENCE.
    let op = match args.first().and_then(Value::as_enum) {
        Some("UNION") => BooleanOperator::Union,
        Some("INTERSECTION") => BooleanOperator::Intersection,
        Some("DIFFERENCE") => BooleanOperator::Difference,
        _ => return Err(GeometryError::BadCoordinates),
    };
    let first = args
        .get(1)
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadCoordinates)?;
    let second = args
        .get(2)
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadCoordinates)?;
    if op == BooleanOperator::Union {
        // Merge both operand boundaries; tolerate one unsupported
        // operand as long as the other produced geometry.
        let a = tessellate_item_depth(step, first, depth + 1);
        let b = tessellate_item_depth(step, second, depth + 1);
        return match (a, b) {
            (Ok(m), Ok(other)) => {
                if csg::is_closed(&m) && csg::is_closed(&other) {
                    mesh_boolean(&m, &other, BooleanOperator::Union)
                } else {
                    let mut m = m;
                    append_mesh(&mut m, other);
                    Ok(m)
                }
            }
            (Ok(m), Err(GeometryError::Unsupported(_)))
            | (Err(GeometryError::Unsupported(_)), Ok(m)) => Ok(m),
            (Err(e), _) | (_, Err(e)) => Err(e),
        };
    }
    let base = tessellate_item_depth(step, first, depth + 1)?;
    // The tool as a finite solid mesh (None: no closed tool).
    let tool: Option<TriMesh> = match half_space_parts(step, second)? {
        // A plain planar half-space takes the direct plane split.
        Some((HalfSpaceBase::Plane(plane), regions)) if regions.is_empty() => {
            let (outside, inside) = split_mesh_by_plane(&base, &plane);
            return Ok(match op {
                BooleanOperator::Difference => outside,
                _ => inside,
            });
        }
        // A restricted planar half-space: the plane joins every
        // restriction region.
        Some((HalfSpaceBase::Plane(plane), regions)) => {
            let regions: Vec<ConvexRegion> = regions
                .into_iter()
                .map(|mut r| {
                    r.push(plane);
                    r
                })
                .collect();
            Some(materialise_regions(&base, &regions)?)
        }
        // A curved base surface: the solid side of a cylinder / sphere
        // is its inside (AgreementFlag TRUE — the surface normal points
        // outward) or its outside; the finite tool covers the operand.
        Some((HalfSpaceBase::Curved { surface, inside }, regions)) => {
            let solid = curved_half_space_solid(&base, &surface)?;
            if inside && regions.is_empty() {
                // The finite solid already covers the operand's extent:
                // it is the tool as it stands.
                return mesh_boolean(&base, &solid, op);
            }
            let envelope = if regions.is_empty() {
                base_envelope(&base)?
            } else {
                materialise_regions(&base, &regions)?
            };
            Some(mesh_boolean(
                &envelope,
                &solid,
                if inside {
                    BooleanOperator::Intersection
                } else {
                    BooleanOperator::Difference
                },
            )?)
        }
        None => match tessellate_item_depth(step, second, depth + 1) {
            Ok(mesh) if csg::is_closed(&mesh) => Some(mesh),
            Ok(_) => None,
            Err(GeometryError::Unsupported(_)) => None,
            Err(e) => return Err(e),
        },
    };
    match (op, tool) {
        (_, Some(tool)) => mesh_boolean(&base, &tool, op),
        (BooleanOperator::Difference, None) => Ok(base),
        _ => Err(GeometryError::Unsupported(
            "IFCBOOLEANRESULT(.INTERSECTION.)".to_string(),
        )),
    }
}

/// The axis-aligned bounding box of `base`, padded by a quarter of its
/// extent plus one unit, as `(lo, hi)`.
fn base_bounds(base: &TriMesh) -> Result<([f64; 3], [f64; 3]), GeometryError> {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for p in &base.positions {
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    if lo.iter().chain(hi.iter()).any(|v| !v.is_finite()) {
        return Err(GeometryError::BadCoordinate);
    }
    let extent = (hi[0] - lo[0]).max(hi[1] - lo[1]).max(hi[2] - lo[2]);
    let margin = 0.25 * extent + 1.0;
    Ok((
        [lo[0] - margin, lo[1] - margin, lo[2] - margin],
        [hi[0] + margin, hi[1] + margin, hi[2] + margin],
    ))
}

/// A box enclosing `base` with margin — the finite stand-in for "all
/// of space" when an infinite tool is materialised.
fn base_envelope(base: &TriMesh) -> Result<TriMesh, GeometryError> {
    let (lo, hi) = base_bounds(base)?;
    Ok(box_mesh(lo, hi))
}

/// The finite solid of a curved half-space base surface, large enough
/// to cover `base`: a cylinder along its axis, or the sphere.
fn curved_half_space_solid(
    base: &TriMesh,
    surface: &surfaces::ElementarySurface,
) -> Result<TriMesh, GeometryError> {
    let (lo, hi) = base_bounds(base)?;
    let frame = &surface.frame;
    let mut mesh = match surface.kind {
        surfaces::SurfaceKind::Cylinder { radius } => {
            // Axial extent of the padded bounds in the cylinder frame.
            let (mut zmin, mut zmax) = (f64::INFINITY, f64::NEG_INFINITY);
            for k in 0..8 {
                let c = [
                    if k & 1 == 0 { lo[0] } else { hi[0] },
                    if k & 2 == 0 { lo[1] } else { hi[1] },
                    if k & 4 == 0 { lo[2] } else { hi[2] },
                ];
                let z = surface.to_local(c)[2];
                zmin = zmin.min(z);
                zmax = zmax.max(z);
            }
            let n = CIRCLE_SEGMENTS as u32;
            let ring = ellipse_ring(radius, radius);
            let mut positions: Vec<[f64; 3]> = ring.iter().map(|&[x, y]| [x, y, zmin]).collect();
            positions.extend(ring.iter().map(|&[x, y]| [x, y, zmax]));
            let mut triangles = Vec::with_capacity(4 * CIRCLE_SEGMENTS);
            for k in 0..n {
                let k1 = (k + 1) % n;
                triangles.push([k, k1, n + k1]);
                triangles.push([k, n + k1, n + k]);
            }
            for k in 1..(n - 1) {
                triangles.push([0, k + 1, k]);
                triangles.push([n, n + k, n + k + 1]);
            }
            TriMesh {
                positions,
                triangles,
            }
        }
        surfaces::SurfaceKind::Sphere { radius } => sphere_mesh(radius),
        // The torus is bounded: the closed tube itself is the solid.
        surfaces::SurfaceKind::Torus { major, minor } => torus_mesh(major, minor),
        surfaces::SurfaceKind::Plane => {
            return Err(GeometryError::Unsupported("IFCPLANE".to_string()));
        }
        surfaces::SurfaceKind::Cone { .. } => {
            return Err(GeometryError::Unsupported("CONICAL_SURFACE".to_string()));
        }
    };
    mesh.transform(frame);
    Ok(mesh)
}

/// The closed tube of a ring torus (`minor < major`) about the local z
/// axis: `S(u, v) = ((R + r cos v) cos u, (R + r cos v) sin u, r sin v)`
/// on a `CIRCLE_SEGMENTS`² grid, wound outward (`∂S/∂u × ∂S/∂v` is the
/// outward normal).
fn torus_mesh(major: f64, minor: f64) -> TriMesh {
    let n = CIRCLE_SEGMENTS;
    let tau = 2.0 * core::f64::consts::PI;
    let mut positions: Vec<[f64; 3]> = Vec::with_capacity(n * n);
    for i in 0..n {
        let u = tau * (i as f64) / (n as f64);
        for j in 0..n {
            let v = tau * (j as f64) / (n as f64);
            let rho = major + minor * v.cos();
            positions.push([rho * u.cos(), rho * u.sin(), minor * v.sin()]);
        }
    }
    let at = |i: usize, j: usize| ((i % n) * n + (j % n)) as u32;
    let mut triangles: Vec<[u32; 3]> = Vec::with_capacity(2 * n * n);
    for i in 0..n {
        for j in 0..n {
            let (a, b, c, d) = (at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
            triangles.push([a, b, c]);
            triangles.push([a, c, d]);
        }
    }
    TriMesh {
        positions,
        triangles,
    }
}

/// A bounded half-space tool (the union of convex plane regions) as a
/// closed solid mesh: every region is cut out of a box enclosing
/// `base` with margin, and the pieces are united.
fn materialise_regions(base: &TriMesh, regions: &[ConvexRegion]) -> Result<TriMesh, GeometryError> {
    let envelope = base_envelope(base)?;
    let mut tool: Option<TriMesh> = None;
    for region in regions {
        let piece = intersect_convex_region(&envelope, region);
        if piece.is_empty() {
            continue;
        }
        tool = Some(match tool {
            None => piece,
            Some(acc) => mesh_boolean(&acc, &piece, BooleanOperator::Union)?,
        });
    }
    Ok(tool.unwrap_or_default())
}

// =====================================================================
// Half-space solids → convex plane regions
//
// Digest: docs/3d/ifc/geometry-halfspace-clipping-digest.md.
//
// * IfcHalfSpaceSolid(BaseSurface, AgreementFlag): the solid is the
//   region on one side of the (unbounded, planar) BaseSurface. With
//   plane normal N and signed distance d = N·(p − Location):
//   AgreementFlag TRUE → solid is d ≤ 0 (negative side), FALSE →
//   d ≥ 0 (positive side).
// * IfcPolygonalBoundedHalfSpace additionally intersects with the
//   infinite prism of a closed 2-D boundary polygon swept along ±Z of
//   its own Position placement. A non-convex polygon is cut into
//   triangles (it must bound a region, as a face's loop must); each
//   triangle prism ∩ half-space is one convex piece and the whole tool
//   is their union.
// * IfcBoxedHalfSpace intersects with its Enclosure IfcBoundingBox
//   (axis-aligned in the solid's coordinate space).
//
// A convex region is represented by its bounding planes with normals
// pointing OUT of the region.
// =====================================================================

/// An oriented plane: a point on it plus a unit normal.
#[derive(Debug, Clone, Copy)]
struct Plane {
    point: [f64; 3],
    normal: [f64; 3],
}

impl Plane {
    /// Signed distance of `p` from the plane (positive on the side the
    /// normal points toward).
    fn signed_distance(&self, p: [f64; 3]) -> f64 {
        dot_raw(
            self.normal,
            [
                p[0] - self.point[0],
                p[1] - self.point[1],
                p[2] - self.point[2],
            ],
        )
    }
}

/// A convex point-set given as the intersection of half-spaces: the
/// region where every plane's signed distance is ≤ 0 (normals point
/// outward).
type ConvexRegion = Vec<Plane>;

/// The dividing surface of a half-space solid, with the AgreementFlag
/// applied.
enum HalfSpaceBase {
    /// A plane whose normal points OUT of the solid (removed) region.
    Plane(Plane),
    /// A cylindrical / spherical base: the solid region is the inside
    /// of the surface (`inside`) or its outside.
    Curved {
        surface: surfaces::ElementarySurface,
        inside: bool,
    },
}

/// Resolve a half-space solid instance to its base and the convex
/// regions restricting it (the prism pieces of a polygonal-bounded
/// half-space, the enclosure box of a boxed one; empty for a plain
/// half-space). Returns `Ok(None)` when the keyword is not a
/// half-space solid at all (so the caller can fall back), and an error
/// when it is one but malformed / resting on an unsupported base
/// surface.
#[allow(clippy::type_complexity)]
fn half_space_parts(
    step: &StepFile,
    id: u64,
) -> Result<Option<(HalfSpaceBase, Vec<ConvexRegion>)>, GeometryError> {
    let inst = step.get(id).ok_or(GeometryError::MissingInstance(id))?;
    match inst.keyword.as_str() {
        "IFCHALFSPACESOLID" => Ok(Some((half_space_base(step, &inst.args)?, Vec::new()))),
        "IFCBOXEDHALFSPACE" => {
            // (BaseSurface, AgreementFlag, Enclosure : IfcBoundingBox).
            let base = half_space_base(step, &inst.args)?;
            let box_id = inst
                .args
                .get(2)
                .and_then(Value::as_reference)
                .ok_or(GeometryError::BadCoordinates)?;
            let region = bounding_box_planes(step, box_id)?;
            Ok(Some((base, vec![region])))
        }
        "IFCPOLYGONALBOUNDEDHALFSPACE" => {
            // (BaseSurface, AgreementFlag, Position, PolygonalBoundary).
            let base = half_space_base(step, &inst.args)?;
            let pos_id = inst
                .args
                .get(2)
                .and_then(Value::as_reference)
                .ok_or(GeometryError::BadCoordinates)?;
            let frame = axis2_placement_3d(step, pos_id)?;
            let boundary_id = inst
                .args
                .get(3)
                .and_then(Value::as_reference)
                .ok_or(GeometryError::BadCoordinates)?;
            let mut ring = close_ring(curve_points_2d(step, boundary_id)?);
            if ring.len() < 3 {
                return Err(GeometryError::BadProfile);
            }
            make_ccw(&mut ring);
            // Triangulate the (possibly concave) boundary polygon; each
            // triangle becomes one convex prism piece. The polygon must
            // bound a region, by the rule (and at the cost) of a face:
            // one that crosses itself is `BadProfile`, at any size.
            let area = ProfileArea {
                outer: ring.clone(),
                holes: Vec::new(),
            };
            let validated = triangulate_profile(&area)?;
            // Which triangles a valid polygon is cut into matters to the
            // Boolean that follows: it unites the prism pieces one by
            // one, and does so most reliably in the order ear clipping
            // gives them (each triangle cut off the rest along one
            // diagonal). Small rings therefore keep that decomposition —
            // when it covers the polygon, as it does unless the ring
            // touches itself.
            let clipped = (ring.len() <= EAR_CLIP_MAX_POINTS)
                .then(|| {
                    ear_clip(
                        ring.iter()
                            .enumerate()
                            .map(|(i, &p)| (i as u32, p))
                            .collect(),
                    )
                    .ok()
                })
                .flatten()
                .filter(|tris| RegionArea::of(&area).is_covered_by(&ring, tris));
            let tris = clipped.unwrap_or(validated);
            let mut regions = Vec::with_capacity(tris.len());
            for [a, b, c] in tris {
                let tri = [ring[a as usize], ring[b as usize], ring[c as usize]];
                let mut region: ConvexRegion = Vec::with_capacity(4);
                for i in 0..3 {
                    let p = tri[i];
                    let q = tri[(i + 1) % 3];
                    // Outward 2-D edge normal of a CCW triangle
                    // (interior on the left of p→q): (dy, −dx).
                    let n2 = [q[1] - p[1], -(q[0] - p[0])];
                    let n3 = [
                        n2[0] * frame.cols[0][0] + n2[1] * frame.cols[1][0],
                        n2[0] * frame.cols[0][1] + n2[1] * frame.cols[1][1],
                        n2[0] * frame.cols[0][2] + n2[1] * frame.cols[1][2],
                    ];
                    let Some(n3) = normalise(n3) else {
                        return Err(GeometryError::BadProfile);
                    };
                    region.push(Plane {
                        point: frame.apply([p[0], p[1], 0.0]),
                        normal: n3,
                    });
                }
                regions.push(region);
            }
            Ok(Some((base, regions)))
        }
        _ => Ok(None),
    }
}

/// The base surface of a half-space with the AgreementFlag applied: a
/// plane oriented so its normal points OUT of the solid (removed)
/// region, or a curved elementary surface with its solid side.
///
/// AgreementFlag TRUE → solid is the negative side of the base-surface
/// normal (for a plane: the outward normal of the removed region is
/// +N; for a cylinder / sphere, whose normal points away from the axis
/// / centre: the inside), FALSE → the positive side (digest §2).
fn half_space_base(step: &StepFile, args: &[Value]) -> Result<HalfSpaceBase, GeometryError> {
    let surface_id = args
        .first()
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadCoordinates)?;
    let agreement = match args.get(1).and_then(Value::as_enum) {
        Some("T") => true,
        Some("F") => false,
        _ => return Err(GeometryError::BadCoordinates),
    };
    let surf = step
        .get(surface_id)
        .ok_or(GeometryError::MissingInstance(surface_id))?;
    match surf.keyword.as_str() {
        "IFCPLANE" => {
            // IfcPlane(Position : IfcAxis2Placement3D): normal = placement Z.
            let pos_id = surf
                .args
                .first()
                .and_then(Value::as_reference)
                .ok_or(GeometryError::BadCoordinates)?;
            let t = axis2_placement_3d(step, pos_id)?;
            let n = t.cols[2];
            Ok(HalfSpaceBase::Plane(Plane {
                point: t.translation,
                normal: if agreement { n } else { [-n[0], -n[1], -n[2]] },
            }))
        }
        // The curved elementary surfaces: the natural normal points
        // away from the axis / centre / tube centre circle, so the
        // negative side is the enclosed region.
        "IFCCYLINDRICALSURFACE" | "IFCSPHERICALSURFACE" | "IFCTOROIDALSURFACE" => {
            Ok(HalfSpaceBase::Curved {
                surface: surfaces::ElementarySurface::from_id(step, surface_id)?,
                inside: agreement,
            })
        }
        // A swept / B-spline base has no closed-form side test here.
        other => Err(GeometryError::Unsupported(other.to_string())),
    }
}

/// The six outward planes of an `IfcBoundingBox(Corner, XDim, YDim,
/// ZDim)` — axis-aligned from `Corner`, growing in +x/+y/+z.
fn bounding_box_planes(step: &StepFile, id: u64) -> Result<ConvexRegion, GeometryError> {
    let inst = step.get(id).ok_or(GeometryError::MissingInstance(id))?;
    if inst.keyword != "IFCBOUNDINGBOX" {
        return Err(GeometryError::BadCoordinates);
    }
    let corner = cartesian_point(step, inst.args.first())?;
    let mut dims = [0.0f64; 3];
    for (i, d) in dims.iter_mut().enumerate() {
        *d = inst
            .args
            .get(1 + i)
            .and_then(Value::as_number)
            .ok_or(GeometryError::BadCoordinate)?;
        if *d <= 0.0 {
            return Err(GeometryError::BadCoordinate);
        }
    }
    let far = [
        corner[0] + dims[0],
        corner[1] + dims[1],
        corner[2] + dims[2],
    ];
    let mut planes = Vec::with_capacity(6);
    for axis in 0..3 {
        let mut n = [0.0; 3];
        n[axis] = -1.0;
        planes.push(Plane {
            point: corner,
            normal: n,
        });
        let mut n = [0.0; 3];
        n[axis] = 1.0;
        planes.push(Plane {
            point: far,
            normal: n,
        });
    }
    Ok(planes)
}

// =====================================================================
// Closed-mesh plane splitting with cut re-capping
//
// `split_mesh_by_plane` cuts a (closed, consistently wound) triangle
// mesh along a plane into the positive-side and negative-side
// sub-meshes, splitting crossing triangles and re-capping each side's
// cut cross-section so both halves stay watertight. Triangles lying
// entirely in the plane are dropped from both sides (the caps
// regenerate the coverage each side actually needs).
//
// The cap is recovered topologically: after distribution, any directed
// edge with no opposite partner whose endpoints both lie on the plane
// is part of the cut boundary; the reversed boundary edges chain into
// closed loops which are triangulated hole-aware (a cut through a
// hollow body yields an annulus). This is plain computational geometry
// layered under the digest's point-set semantics.
// =====================================================================

/// One side of a split under construction.
struct SplitSide {
    positions: Vec<[f64; 3]>,
    triangles: Vec<[u32; 3]>,
    /// Original vertex index → index in `positions`.
    vertex_map: std::collections::HashMap<u32, u32>,
    /// Canonical original edge (min, max) → interpolated cut vertex.
    cut_map: std::collections::HashMap<(u32, u32), u32>,
    /// Indices in `positions` lying on the split plane.
    on_plane: std::collections::HashSet<u32>,
}

impl SplitSide {
    fn new() -> Self {
        Self {
            positions: Vec::new(),
            triangles: Vec::new(),
            vertex_map: std::collections::HashMap::new(),
            cut_map: std::collections::HashMap::new(),
            on_plane: std::collections::HashSet::new(),
        }
    }

    fn intern_vertex(&mut self, orig: u32, pos: [f64; 3], on_plane: bool) -> u32 {
        if let Some(&idx) = self.vertex_map.get(&orig) {
            return idx;
        }
        let idx = self.positions.len() as u32;
        self.positions.push(pos);
        self.vertex_map.insert(orig, idx);
        if on_plane {
            self.on_plane.insert(idx);
        }
        idx
    }

    fn intern_cut(&mut self, a: u32, b: u32, pos: [f64; 3]) -> u32 {
        let key = (a.min(b), a.max(b));
        if let Some(&idx) = self.cut_map.get(&key) {
            return idx;
        }
        let idx = self.positions.len() as u32;
        self.positions.push(pos);
        self.cut_map.insert(key, idx);
        self.on_plane.insert(idx);
        idx
    }
}

/// A clipped-polygon corner: an original vertex or an edge cut point.
#[derive(Clone, Copy)]
enum ClipVertex {
    Orig(u32),
    Cut(u32, u32),
}

/// Split `mesh` along `plane` into the (positive-side, negative-side)
/// sub-meshes, each re-capped along the cut. See the section comment.
fn split_mesh_by_plane(mesh: &TriMesh, plane: &Plane) -> (TriMesh, TriMesh) {
    // Scale-relative snapping tolerance for "on the plane".
    let scale = mesh
        .positions
        .iter()
        .map(|p| p[0].abs().max(p[1].abs()).max(p[2].abs()))
        .fold(1.0f64, f64::max);
    let eps = 1e-9 * scale;

    let dist: Vec<f64> = mesh
        .positions
        .iter()
        .map(|&p| plane.signed_distance(p))
        .collect();
    let side_of = |v: u32| -> i8 {
        let d = dist[v as usize];
        if d > eps {
            1
        } else if d < -eps {
            -1
        } else {
            0
        }
    };
    let cut_point = |a: u32, b: u32| -> [f64; 3] {
        // Canonical (min, max) evaluation so both windings of a shared
        // edge produce the bit-identical intersection point.
        let (a, b) = (a.min(b), a.max(b));
        let (da, db) = (dist[a as usize], dist[b as usize]);
        let t = da / (da - db);
        let pa = mesh.positions[a as usize];
        let pb = mesh.positions[b as usize];
        [
            pa[0] + t * (pb[0] - pa[0]),
            pa[1] + t * (pb[1] - pa[1]),
            pa[2] + t * (pb[2] - pa[2]),
        ]
    };

    let mut pos_side = SplitSide::new();
    let mut neg_side = SplitSide::new();

    for tri in &mesh.triangles {
        let signs = [side_of(tri[0]), side_of(tri[1]), side_of(tri[2])];
        // Entirely in the plane: drop (each side's cap regenerates the
        // coverage it needs, with the winding it needs).
        if signs.iter().all(|&s| s == 0) {
            continue;
        }
        for (side, sign) in [(&mut pos_side, 1i8), (&mut neg_side, -1i8)] {
            // Sutherland–Hodgman: keep the sub-polygon where
            // sign·distance ≥ 0 (on-plane vertices belong to both
            // sides; strict crossings insert a cut vertex).
            let mut poly: Vec<ClipVertex> = Vec::with_capacity(4);
            for i in 0..3 {
                let cur = tri[i];
                let next = tri[(i + 1) % 3];
                let (sc, sn) = (signs[i], signs[(i + 1) % 3]);
                if sc * sign >= 0 {
                    poly.push(ClipVertex::Orig(cur));
                }
                if sc * sn < 0 {
                    poly.push(ClipVertex::Cut(cur, next));
                }
            }
            if poly.len() < 3 {
                continue;
            }
            // Degenerate slivers (e.g. an edge lying in the plane with
            // the third vertex on the other side) resolve to < 3
            // distinct corners; the length check above covers them
            // because on-plane originals are emitted for both sides but
            // cuts only for strict sign changes.
            let ids: Vec<u32> = poly
                .iter()
                .map(|cv| match *cv {
                    ClipVertex::Orig(v) => {
                        side.intern_vertex(v, mesh.positions[v as usize], side_of(v) == 0)
                    }
                    ClipVertex::Cut(a, b) => side.intern_cut(a, b, cut_point(a, b)),
                })
                .collect();
            for w in ids[1..].windows(2) {
                side.triangles.push([ids[0], w[0], w[1]]);
            }
        }
    }

    // Each side's cap faces the removed material: −N for the
    // positive-side mesh, +N for the negative-side mesh.
    let n = plane.normal;
    cap_cut_boundary(&mut pos_side, [-n[0], -n[1], -n[2]]);
    cap_cut_boundary(&mut neg_side, n);

    (
        TriMesh {
            positions: pos_side.positions,
            triangles: pos_side.triangles,
        },
        TriMesh {
            positions: neg_side.positions,
            triangles: neg_side.triangles,
        },
    )
}

/// Close the cut cross-section of one split side: boundary edges whose
/// endpoints lie on the split plane are chained into loops, reversed
/// (a cap must traverse each boundary edge opposite to the surface
/// triangles that own it) and triangulated hole-aware. `cap_normal`
/// is the direction the finished cap must face (toward the removed
/// material).
///
/// At a vertex shared by several boundary loops (a pinch point) the
/// walk takes the most counter-clockwise available continuation in
/// the cap plane ("leftmost turn"), which decomposes the boundary
/// multigraph into non-crossing material-on-the-left loops — the cut
/// boundary of a consistently wound surface is a 1-cycle (in-degree
/// equals out-degree at every vertex), so every walk closes.
///
/// Best-effort by design: a walk that does not close (the input mesh
/// was not watertight along the cut) is skipped rather than failing
/// the whole split.
fn cap_cut_boundary(side: &mut SplitSide, cap_normal: [f64; 3]) {
    use std::collections::HashMap;
    // Net traversal count per directed edge.
    let mut net: HashMap<(u32, u32), i32> = HashMap::new();
    for t in &side.triangles {
        for i in 0..3 {
            let a = t[i];
            let b = t[(i + 1) % 3];
            if a < b {
                *net.entry((a, b)).or_insert(0) += 1;
            } else {
                *net.entry((b, a)).or_insert(0) -= 1;
            }
        }
    }
    // Boundary edges on the plane, REVERSED for the cap winding.
    let mut adj: HashMap<u32, Vec<u32>> = HashMap::new();
    let mut edge_count = 0usize;
    for (&(a, b), &n) in &net {
        if n == 0 || !side.on_plane.contains(&a) || !side.on_plane.contains(&b) {
            continue;
        }
        // n > 0: surface traverses a→b (n times); cap runs b→a.
        let (from, to, count) = if n > 0 { (b, a, n) } else { (a, b, -n) };
        for _ in 0..count {
            adj.entry(from).or_default().push(to);
            edge_count += 1;
        }
    }
    if adj.is_empty() {
        return;
    }
    // 2-D projection basis in the cap plane, oriented so that
    // counter-clockwise in (u, v) is counter-clockwise about the cap
    // normal.
    let Some(n) = normalise(cap_normal) else {
        return;
    };
    let seed = if n[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let d = dot_raw(seed, n);
    let u = normalise([seed[0] - d * n[0], seed[1] - d * n[1], seed[2] - d * n[2]])
        .unwrap_or([1.0, 0.0, 0.0]);
    let v = cross_raw(n, u);
    let project = |i: u32| -> [f64; 2] {
        let p = side.positions[i as usize];
        [dot_raw(p, u), dot_raw(p, v)]
    };
    // Deterministic ordering (HashMap iteration order must not
    // influence the output): walk from the lowest vertex index first
    // and keep each adjacency list sorted.
    let mut starts: Vec<u32> = adj.keys().copied().collect();
    starts.sort_unstable();
    for list in adj.values_mut() {
        list.sort_unstable();
    }
    // Chain directed edges into closed loops, taking the leftmost
    // (most counter-clockwise) turn at every multi-way vertex.
    let mut loops: Vec<Vec<u32>> = Vec::new();
    for start in starts {
        // Multiple loops can start at the same vertex; drain them.
        while let Some(first_choices) = adj.get_mut(&start) {
            if first_choices.is_empty() {
                break;
            }
            let first = first_choices.remove(0);
            let mut ring = vec![start];
            let mut prev = start;
            let mut cur = first;
            let mut closed = cur == start;
            let mut steps = 0usize;
            while !closed {
                ring.push(cur);
                steps += 1;
                if steps > edge_count + 1 {
                    break; // defensive: malformed multigraph
                }
                let Some(candidates) = adj.get_mut(&cur) else {
                    break; // open chain: abandon this walk
                };
                if candidates.is_empty() {
                    break;
                }
                // Leftmost turn: maximise the CCW angle from the
                // incoming direction to each candidate direction.
                let p_prev = project(prev);
                let p_cur = project(cur);
                let d_in = [p_cur[0] - p_prev[0], p_cur[1] - p_prev[1]];
                let mut best_i = 0usize;
                let mut best_angle = f64::NEG_INFINITY;
                for (i, &cand) in candidates.iter().enumerate() {
                    let p_cand = project(cand);
                    let d_out = [p_cand[0] - p_cur[0], p_cand[1] - p_cur[1]];
                    let cross = d_in[0] * d_out[1] - d_in[1] * d_out[0];
                    let dot = d_in[0] * d_out[0] + d_in[1] * d_out[1];
                    let angle = cross.atan2(dot);
                    if angle > best_angle {
                        best_angle = angle;
                        best_i = i;
                    }
                }
                let next = candidates.remove(best_i);
                prev = cur;
                cur = next;
                closed = cur == start;
            }
            if closed && ring.len() >= 3 {
                loops.push(ring);
            }
        }
    }
    if loops.is_empty() {
        return;
    }
    // Group loops into outer boundaries and their holes via each loop's
    // Newell normal (outers wind with the cap, holes against it).
    let as_pairs = |ring: &[u32]| -> Vec<(u32, [f64; 3])> {
        ring.iter()
            .map(|&i| (i, side.positions[i as usize]))
            .collect()
    };
    let mut outers: Vec<Vec<(u32, [f64; 3])>> = Vec::new();
    let mut holes: Vec<Vec<(u32, [f64; 3])>> = Vec::new();
    for ring in &loops {
        let pts: Vec<[f64; 3]> = ring.iter().map(|&i| side.positions[i as usize]).collect();
        let nn = newell_normal(&pts);
        if dot_raw(nn, n) >= 0.0 {
            outers.push(as_pairs(ring));
        } else {
            holes.push(as_pairs(ring));
        }
    }
    // Assign each hole to the outer whose projected polygon contains
    // its first vertex (single-outer caps take the fast path).
    for outer in &outers {
        let owned: Vec<Vec<(u32, [f64; 3])>> = if outers.len() == 1 {
            std::mem::take(&mut holes)
        } else {
            let mut owned = Vec::new();
            let mut rest = Vec::new();
            for hole in holes.drain(..) {
                if hole
                    .first()
                    .is_some_and(|&(_, p)| point_in_loop_3d(p, outer, n))
                {
                    owned.push(hole);
                } else {
                    rest.push(hole);
                }
            }
            holes = rest;
            owned
        };
        // Best-effort: a degenerate cap loop is skipped, not fatal.
        let _ = triangulate_face_3d(outer, &owned, &mut side.triangles);
    }
}

/// `true` when `p` (a point in the loop's plane) lies inside the closed
/// 3-D loop, tested by even–odd ray casting in a 2-D projection ⟂ to
/// `normal`.
fn point_in_loop_3d(p: [f64; 3], ring: &[(u32, [f64; 3])], normal: [f64; 3]) -> bool {
    let Some(n) = normalise(normal) else {
        return false;
    };
    let seed = if n[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let d = dot_raw(seed, n);
    let u = normalise([seed[0] - d * n[0], seed[1] - d * n[1], seed[2] - d * n[2]])
        .unwrap_or([1.0, 0.0, 0.0]);
    let v = cross_raw(n, u);
    let project = |q: [f64; 3]| [dot_raw(q, u), dot_raw(q, v)];
    let pt = project(p);
    let mut inside = false;
    for i in 0..ring.len() {
        let a = project(ring[i].1);
        let b = project(ring[(i + 1) % ring.len()].1);
        if (a[1] > pt[1]) != (b[1] > pt[1]) {
            let x = a[0] + (pt[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]);
            if x > pt[0] {
                inside = !inside;
            }
        }
    }
    inside
}

/// `mesh ∩ region` for one convex plane region: successively keep the
/// negative (inside) side of every outward plane, re-capped.
fn intersect_convex_region(mesh: &TriMesh, region: &ConvexRegion) -> TriMesh {
    let mut remainder = mesh.clone();
    for plane in region {
        if remainder.is_empty() {
            break;
        }
        let (_, inside) = split_mesh_by_plane(&remainder, plane);
        remainder = inside;
    }
    remainder
}

// =====================================================================
// CSG primitives — IfcCsgPrimitive3D family (swept-disk digest §3)
//
// Each primitive carries a Position IfcAxis2Placement3D (attribute 0)
// and is anchored at the placement origin per the digest's table:
// IfcBlock / IfcRectangularPyramid by a base CORNER growing +x/+y/+z,
// IfcRightCircularCone standing on its base-circle centre,
// IfcRightCircularCylinder CENTRED (axis z ∈ [−H/2, +H/2]), IfcSphere
// centred. Circular sections use CIRCLE_SEGMENTS; the sphere uses
// CIRCLE_SEGMENTS slices × SPHERE_STACKS latitude bands.
// =====================================================================

/// Latitude bands of the tessellated `IfcSphere`.
const SPHERE_STACKS: usize = 24;

fn csg_primitive(step: &StepFile, keyword: &str, args: &[Value]) -> Result<TriMesh, GeometryError> {
    let num = |i: usize| -> Result<f64, GeometryError> {
        let v = args
            .get(i)
            .and_then(Value::as_number)
            .ok_or(GeometryError::BadCoordinate)?;
        if v <= 0.0 {
            return Err(GeometryError::BadProfile);
        }
        Ok(v)
    };
    let mut mesh = match keyword {
        "IFCBLOCK" => {
            // (Position, XLength, YLength, ZLength): corner at origin.
            let (x, y, z) = (num(1)?, num(2)?, num(3)?);
            box_mesh([0.0, 0.0, 0.0], [x, y, z])
        }
        "IFCRECTANGULARPYRAMID" => {
            // (Position, XLength, YLength, Height): base corner at the
            // origin in the xy-plane, apex over the base centre.
            let (x, y, h) = (num(1)?, num(2)?, num(3)?);
            let apex = 4u32;
            TriMesh {
                positions: vec![
                    [0.0, 0.0, 0.0],
                    [x, 0.0, 0.0],
                    [x, y, 0.0],
                    [0.0, y, 0.0],
                    [x / 2.0, y / 2.0, h],
                ],
                triangles: vec![
                    // Base (faces −z).
                    [0, 2, 1],
                    [0, 3, 2],
                    // Sides (outward).
                    [0, 1, apex],
                    [1, 2, apex],
                    [2, 3, apex],
                    [3, 0, apex],
                ],
            }
        }
        "IFCRIGHTCIRCULARCONE" => {
            // (Position, Height, BottomRadius): base-circle centre at
            // the origin, apex at +z.
            let (h, r) = (num(1)?, num(2)?);
            let n = CIRCLE_SEGMENTS as u32;
            let mut positions: Vec<[f64; 3]> = ellipse_ring(r, r)
                .into_iter()
                .map(|[x, y]| [x, y, 0.0])
                .collect();
            positions.push([0.0, 0.0, h]); // apex
            let apex = n;
            let mut triangles = Vec::with_capacity(2 * CIRCLE_SEGMENTS);
            for k in 0..n {
                let k1 = (k + 1) % n;
                triangles.push([k, k1, apex]); // side, outward
            }
            for k in 1..(n - 1) {
                triangles.push([0, k + 1, k]); // base, faces −z
            }
            TriMesh {
                positions,
                triangles,
            }
        }
        "IFCRIGHTCIRCULARCYLINDER" => {
            // (Position, Height, Radius): CENTRED on the origin, axis
            // along z from −H/2 to +H/2.
            let (h, r) = (num(1)?, num(2)?);
            let n = CIRCLE_SEGMENTS as u32;
            let ring = ellipse_ring(r, r);
            let mut positions: Vec<[f64; 3]> =
                ring.iter().map(|&[x, y]| [x, y, -h / 2.0]).collect();
            positions.extend(ring.iter().map(|&[x, y]| [x, y, h / 2.0]));
            let mut triangles = Vec::with_capacity(4 * CIRCLE_SEGMENTS);
            for k in 0..n {
                let k1 = (k + 1) % n;
                triangles.push([k, k1, n + k1]); // wall
                triangles.push([k, n + k1, n + k]);
            }
            for k in 1..(n - 1) {
                triangles.push([0, k + 1, k]); // bottom, faces −z
                triangles.push([n, n + k, n + k + 1]); // top, faces +z
            }
            TriMesh {
                positions,
                triangles,
            }
        }
        "IFCSPHERE" => {
            // (Position, Radius): centred on the origin.
            let r = num(1)?;
            sphere_mesh(r)
        }
        _ => unreachable!("dispatch covers the primitive keywords"),
    };
    // Position : IfcAxis2Placement3D (attribute 0) re-places the
    // primitive; `$` leaves it in local space.
    if let Some(pos_id) = args.first().and_then(Value::as_reference) {
        let xform = axis2_placement_3d(step, pos_id)?;
        mesh.transform(&xform);
    }
    Ok(mesh)
}

/// An axis-aligned box mesh from `min` to `max`, outward winding.
fn box_mesh(min: [f64; 3], max: [f64; 3]) -> TriMesh {
    let p = |x: usize, y: usize, z: usize| {
        [
            if x == 0 { min[0] } else { max[0] },
            if y == 0 { min[1] } else { max[1] },
            if z == 0 { min[2] } else { max[2] },
        ]
    };
    // Vertex k encodes (x, y, z) bits: k = x + 2y + 4z.
    let positions = vec![
        p(0, 0, 0),
        p(1, 0, 0),
        p(0, 1, 0),
        p(1, 1, 0),
        p(0, 0, 1),
        p(1, 0, 1),
        p(0, 1, 1),
        p(1, 1, 1),
    ];
    let quads: [[u32; 4]; 6] = [
        [0, 2, 3, 1], // z = min, faces −z
        [4, 5, 7, 6], // z = max, faces +z
        [0, 1, 5, 4], // y = min, faces −y
        [2, 6, 7, 3], // y = max, faces +y
        [0, 4, 6, 2], // x = min, faces −x
        [1, 3, 7, 5], // x = max, faces +x
    ];
    let mut triangles = Vec::with_capacity(12);
    for q in quads {
        triangles.push([q[0], q[1], q[2]]);
        triangles.push([q[0], q[2], q[3]]);
    }
    TriMesh {
        positions,
        triangles,
    }
}

/// A latitude/longitude sphere of radius `r` about the origin:
/// `SPHERE_STACKS` bands × `CIRCLE_SEGMENTS` slices, pole fans.
fn sphere_mesh(r: f64) -> TriMesh {
    use core::f64::consts::PI;
    let slices = CIRCLE_SEGMENTS;
    let stacks = SPHERE_STACKS;
    let mut positions: Vec<[f64; 3]> = Vec::with_capacity((stacks - 1) * slices + 2);
    // Interior latitude rings (excluding the poles).
    for s in 1..stacks {
        let phi = -PI / 2.0 + PI * (s as f64) / (stacks as f64);
        let (rc, z) = (r * phi.cos(), r * phi.sin());
        for k in 0..slices {
            let theta = 2.0 * PI * (k as f64) / (slices as f64);
            positions.push([rc * theta.cos(), rc * theta.sin(), z]);
        }
    }
    let south = positions.len() as u32;
    positions.push([0.0, 0.0, -r]);
    let north = positions.len() as u32;
    positions.push([0.0, 0.0, r]);

    let n = slices as u32;
    let ring = |s: usize, k: u32| -> u32 { ((s - 1) as u32) * n + (k % n) };
    let mut triangles: Vec<[u32; 3]> = Vec::new();
    // South pole fan (ring 1 winds CCW seen from +z; the fan must face
    // −z / outward below).
    for k in 0..n {
        triangles.push([south, ring(1, k + 1), ring(1, k)]);
    }
    // Latitude bands.
    for s in 1..(stacks - 1) {
        for k in 0..n {
            let (a, b) = (ring(s, k), ring(s, k + 1));
            let (c, d) = (ring(s + 1, k), ring(s + 1, k + 1));
            triangles.push([a, b, d]);
            triangles.push([a, d, c]);
        }
    }
    // North pole fan.
    for k in 0..n {
        triangles.push([north, ring(stacks - 1, k), ring(stacks - 1, k + 1)]);
    }
    TriMesh {
        positions,
        triangles,
    }
}

/// Tessellate every supported item of an `IfcShapeRepresentation`,
/// merging the per-item meshes into one [`TriMesh`].
///
/// `IfcShapeRepresentation` serialises as
/// `(ContextOfItems, RepresentationIdentifier, RepresentationType,
/// Items)`; `Items` (argument index 3) is the list of
/// representation-item references. Items whose keyword is not a
/// supported tessellation are skipped (a representation commonly mixes
/// an axis/box item with the body mesh); if **no** item yielded
/// geometry the first unsupported keyword is surfaced as the error so
/// the caller can tell "empty" from "all-unsupported".
pub fn mesh_from_shape_representation(
    step: &StepFile,
    shape_rep_id: u64,
) -> Result<TriMesh, GeometryError> {
    let _session = session::Session::enter(step);
    mesh_from_shape_representation_depth(step, shape_rep_id, 0)
}

/// Depth-tracked core of [`mesh_from_shape_representation`]. `depth` is
/// the `IfcMappedItem` nesting depth carried through to
/// [`tessellate_item_depth`].
fn mesh_from_shape_representation_depth(
    step: &StepFile,
    shape_rep_id: u64,
    depth: usize,
) -> Result<TriMesh, GeometryError> {
    let inst = step
        .get(shape_rep_id)
        .ok_or(GeometryError::MissingInstance(shape_rep_id))?;
    // Items is the 4th positional attribute (index 3).
    let items = inst
        .args
        .get(3)
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadCoordinates)?;

    let mut merged = TriMesh::default();
    let mut first_unsupported: Option<GeometryError> = None;
    let mut produced = false;

    for item in items {
        let Some(item_id) = item.as_reference() else {
            continue;
        };
        match tessellate_item_depth(step, item_id, depth) {
            Ok(mesh) => {
                append_mesh(&mut merged, mesh);
                produced = true;
            }
            Err(e @ GeometryError::Unsupported(_)) => {
                if first_unsupported.is_none() {
                    first_unsupported = Some(e);
                }
            }
            // A malformed *supported* item is a hard error.
            Err(other) => return Err(other),
        }
    }

    if produced {
        Ok(merged)
    } else {
        Err(first_unsupported.unwrap_or(GeometryError::BadCoordinates))
    }
}

/// Tessellate every shape representation reachable from a product's
/// `Representation`, merging the result into one [`TriMesh`].
///
/// The walk is `IfcProduct.Representation` →
/// `IfcProductDefinitionShape.Representations` (a list of
/// `IfcShapeRepresentation`) → each representation's `Items`. Shape
/// representations that contain only unsupported items contribute
/// nothing (an axis / box / swept-solid representation alongside the
/// tessellated body is the common case); the merged mesh is returned as
/// long as **some** representation produced geometry. If none did, the
/// first unsupported keyword encountered is surfaced.
///
/// `product_def_shape_id` is the `#id` of the `IfcProductDefinitionShape`
/// (i.e. the value of a product's `Representation` attribute — see
/// [`crate::TypedEntity::representation`]).
pub fn mesh_from_product_shape(
    step: &StepFile,
    product_def_shape_id: u64,
) -> Result<TriMesh, GeometryError> {
    let _session = session::Session::enter(step);
    let inst = step
        .get(product_def_shape_id)
        .ok_or(GeometryError::MissingInstance(product_def_shape_id))?;
    // IfcProductDefinitionShape: (Name, Description, Representations).
    // Representations is the 3rd attribute (index 2): a list of
    // IfcRepresentation (here IfcShapeRepresentation) references.
    let reps = inst
        .args
        .get(2)
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadCoordinates)?;

    let mut merged = TriMesh::default();
    let mut first_unsupported: Option<GeometryError> = None;
    let mut produced = false;

    for rep in reps {
        let Some(rep_id) = rep.as_reference() else {
            continue;
        };
        match mesh_from_shape_representation(step, rep_id) {
            Ok(mesh) => {
                append_mesh(&mut merged, mesh);
                produced = true;
            }
            Err(e @ GeometryError::Unsupported(_)) => {
                if first_unsupported.is_none() {
                    first_unsupported = Some(e);
                }
            }
            // A representation that exists but has no usable Items list
            // (BadCoordinates) is tolerated — it may be a non-body
            // representation (axis, footprint) we don't model.
            Err(GeometryError::BadCoordinates) => {}
            Err(other) => return Err(other),
        }
    }

    if produced {
        Ok(merged)
    } else {
        Err(first_unsupported.unwrap_or(GeometryError::BadCoordinates))
    }
}

/// Tessellate every supported representation item of a product shape
/// **individually**, returning one `(item id, mesh)` pair per item that
/// produced geometry.
///
/// Same walk as [`mesh_from_product_shape`], but the per-item
/// granularity is preserved so callers can attach per-item presentation
/// (surface styles, colour maps) to each mesh. Items with unsupported
/// geometry styles are skipped; if **no** item produced geometry the
/// first unsupported keyword is surfaced.
pub fn meshed_items_from_product_shape(
    step: &StepFile,
    product_def_shape_id: u64,
) -> Result<Vec<(u64, TriMesh)>, GeometryError> {
    let _session = session::Session::enter(step);
    let inst = step
        .get(product_def_shape_id)
        .ok_or(GeometryError::MissingInstance(product_def_shape_id))?;
    // IfcProductDefinitionShape.Representations (index 2).
    let reps = inst
        .args
        .get(2)
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadCoordinates)?;

    let mut out: Vec<(u64, TriMesh)> = Vec::new();
    let mut first_unsupported: Option<GeometryError> = None;
    for rep in reps {
        let Some(rep_id) = rep.as_reference() else {
            continue;
        };
        let Some(rep_inst) = step.get(rep_id) else {
            return Err(GeometryError::MissingInstance(rep_id));
        };
        // IfcShapeRepresentation.Items (index 3); a representation with
        // no usable Items list is tolerated (axis / footprint styles).
        let Some(items) = rep_inst.args.get(3).and_then(Value::as_list) else {
            continue;
        };
        for item in items {
            let Some(item_id) = item.as_reference() else {
                continue;
            };
            match tessellate_item(step, item_id) {
                Ok(mesh) if !mesh.is_empty() => out.push((item_id, mesh)),
                Ok(_) => {}
                Err(e @ GeometryError::Unsupported(_)) => {
                    if first_unsupported.is_none() {
                        first_unsupported = Some(e);
                    }
                }
                Err(other) => return Err(other),
            }
        }
    }
    if out.is_empty() {
        Err(first_unsupported.unwrap_or(GeometryError::BadCoordinates))
    } else {
        Ok(out)
    }
}

impl TriMesh {
    /// Return a copy of this mesh with every vertex mapped through
    /// `xform` (triangle connectivity is unchanged).
    pub fn transformed(&self, xform: &Transform) -> TriMesh {
        TriMesh {
            positions: self.positions.iter().map(|p| xform.apply(*p)).collect(),
            triangles: self.triangles.clone(),
        }
    }

    /// Map every vertex through `xform` in place.
    pub fn transform(&mut self, xform: &Transform) {
        for p in &mut self.positions {
            *p = xform.apply(*p);
        }
    }
}

// =====================================================================
// IfcLocalPlacement world-positioning
//
// A product's `ObjectPlacement` is (for the common case) an
// `IfcLocalPlacement(PlacementRelTo, RelativePlacement)` where
// `RelativePlacement` is an `IfcAxis2Placement3D(Location, Axis,
// RefDirection)`. Each placement defines an affine map from the
// product's local space into the coordinate space of its parent
// placement (`PlacementRelTo`); chaining the maps from a leaf up to the
// root (where `PlacementRelTo` is absent) gives the world transform.
//
// The rotation columns are the three orthonormal axes derived by the
// EXPRESS `IfcBuildAxes(Axis, RefDirection)` function (IFC4 EXPRESS,
// `IfcGeometricConstraintResource` / `IfcGeometryResource`):
//   Z = normalise(Axis)                     (default [0,0,1])
//   X = first-proj-axis(Z, RefDirection)    (RefDirection made ⟂ to Z)
//   Y = normalise(Z × X)
// and the translation is the placement `Location`.
// =====================================================================

/// A 3-D affine transform: a 3×3 linear part (column-major: `cols[0]`
/// is the image of the local X axis, etc.) plus a translation.
///
/// Built from an `IfcAxis2Placement3D`, where the columns are the
/// orthonormal placement axes (`P[1]`, `P[2]`, `P[3]`) derived per the
/// EXPRESS `IfcBuildAxes` function and the translation is the placement
/// `Location`. Composition follows the `IfcLocalPlacement.PlacementRelTo`
/// chain.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Transform {
    /// Column-major 3×3 linear part: `cols[i]` is the world-space image
    /// of local basis vector *i* (X, Y, Z).
    pub cols: [[f64; 3]; 3],
    /// Translation (the placement origin in parent space).
    pub translation: [f64; 3],
}

impl Default for Transform {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl Transform {
    /// The identity transform (no rotation, no translation).
    pub const IDENTITY: Transform = Transform {
        cols: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        translation: [0.0, 0.0, 0.0],
    };

    /// Map a local point into this transform's parent space:
    /// `R · p + t`.
    pub fn apply(&self, p: [f64; 3]) -> [f64; 3] {
        let [cx, cy, cz] = self.cols;
        [
            cx[0] * p[0] + cy[0] * p[1] + cz[0] * p[2] + self.translation[0],
            cx[1] * p[0] + cy[1] * p[1] + cz[1] * p[2] + self.translation[1],
            cx[2] * p[0] + cy[2] * p[1] + cz[2] * p[2] + self.translation[2],
        ]
    }

    /// Map a parent-space point back into local space (the inverse of
    /// [`Transform::apply`]), by the 3×3 inverse of the linear part;
    /// a singular linear part maps every point to the origin.
    pub(crate) fn invert_point(&self, p: [f64; 3]) -> [f64; 3] {
        let [cx, cy, cz] = self.cols;
        let d = [
            p[0] - self.translation[0],
            p[1] - self.translation[1],
            p[2] - self.translation[2],
        ];
        // Columns of the inverse = rows of adj(M) / det(M).
        let det = cx[0] * (cy[1] * cz[2] - cz[1] * cy[2]) - cy[0] * (cx[1] * cz[2] - cz[1] * cx[2])
            + cz[0] * (cx[1] * cy[2] - cy[1] * cx[2]);
        if det.abs() <= f64::MIN_POSITIVE {
            return [0.0; 3];
        }
        let r0 = cross_raw(cy, cz);
        let r1 = cross_raw(cz, cx);
        let r2 = cross_raw(cx, cy);
        [
            dot_raw(r0, d) / det,
            dot_raw(r1, d) / det,
            dot_raw(r2, d) / det,
        ]
    }

    /// Compose two transforms: `self ∘ other` applies `other` first,
    /// then `self` (i.e. `self.compose(other).apply(p) ==
    /// self.apply(other.apply(p))`). Used to fold a child placement into
    /// its parent's coordinate space.
    pub fn compose(&self, other: &Transform) -> Transform {
        let mut cols = [[0.0; 3]; 3];
        for (j, col) in other.cols.iter().enumerate() {
            // The image of `other`'s j-th column under `self`'s linear
            // part (no translation — these are direction vectors).
            let [sx, sy, sz] = self.cols;
            cols[j] = [
                sx[0] * col[0] + sy[0] * col[1] + sz[0] * col[2],
                sx[1] * col[0] + sy[1] * col[1] + sz[1] * col[2],
                sx[2] * col[0] + sy[2] * col[1] + sz[2] * col[2],
            ];
        }
        Transform {
            cols,
            translation: self.apply(other.translation),
        }
    }
}

/// Resolve the **world** transform of an `IfcObjectPlacement` id by
/// folding its `IfcLocalPlacement.PlacementRelTo` chain from this
/// placement up to the (absolute) root.
///
/// `world = root ∘ … ∘ parent ∘ self`. A placement whose `PlacementRelTo`
/// is `$` is absolute (its transform is composed against the identity).
/// A self-referential or cyclic `PlacementRelTo` chain is broken at the
/// `max_depth` cap and the partial composition returned (the file is
/// malformed, but extraction stays bounded).
///
/// Only `IfcLocalPlacement` with an `IfcAxis2Placement3D` relative
/// placement is interpreted; any other placement kind (grid / linear /
/// 2-D) contributes identity, so its geometry stays in local space
/// rather than being dropped.
pub fn placement_transform(step: &StepFile, placement_id: u64) -> Result<Transform, GeometryError> {
    // Walk parent-ward collecting each link's local transform, then fold
    // root-first so the outermost placement is applied last.
    const MAX_DEPTH: usize = 4096;
    let _session = session::Session::enter(step);
    let mut chain: Vec<Transform> = Vec::new();
    // The world transform of the first ancestor already resolved in
    // this session (thousands of products share a storey placement).
    let mut world = Transform::IDENTITY;
    let mut current = Some(placement_id);
    let mut depth = 0usize;
    while let Some(id) = current {
        if depth >= MAX_DEPTH {
            break;
        }
        if let Some(known) = session::placement(step, id) {
            world = known;
            break;
        }
        depth += 1;
        let inst = step.get(id).ok_or(GeometryError::MissingInstance(id))?;
        match inst.keyword.as_str() {
            "IFCLOCALPLACEMENT" => {
                // (PlacementRelTo, RelativePlacement)
                let rel_id = inst
                    .args
                    .get(1)
                    .and_then(Value::as_reference)
                    .ok_or(GeometryError::BadCoordinates)?;
                chain.push(axis2_placement_3d(step, rel_id)?);
                current = inst.args.first().and_then(Value::as_reference);
            }
            // Non-local placement kinds are not interpreted in this slice;
            // treat as identity (geometry stays in its local frame).
            _ => break,
        }
    }
    // Fold root-first: world = root ∘ … ∘ leaf.
    for link in chain.iter().rev() {
        world = world.compose(link);
    }
    // A chain cut by the depth cap is not a placement's true transform.
    if depth < MAX_DEPTH {
        session::remember_placement(step, placement_id, world);
    }
    Ok(world)
}

/// Build the affine transform of one `IfcAxis2Placement3D`
/// (`Location`, `Axis`, `RefDirection`) per the EXPRESS `IfcBuildAxes`
/// derivation. `$`/absent `Axis` and `RefDirection` default to the
/// world Z and X directions.
fn axis2_placement_3d(step: &StepFile, id: u64) -> Result<Transform, GeometryError> {
    let inst = step.get(id).ok_or(GeometryError::MissingInstance(id))?;
    if inst.keyword != "IFCAXIS2PLACEMENT3D" {
        // A 2-D or other placement is out of this slice's scope — keep
        // the geometry in local space rather than mis-transforming it.
        return Ok(Transform::IDENTITY);
    }
    let location = cartesian_point(step, inst.args.first())?;
    let axis = direction(step, inst.args.get(1))?;
    let ref_dir = direction(step, inst.args.get(2))?;
    let [x, y, z] = build_axes(axis, ref_dir);
    Ok(Transform {
        cols: [x, y, z],
        translation: location,
    })
}

/// Resolve an `IfcCartesianPoint` reference to a 3-D coordinate,
/// zero-padding a 2-D point's Z to 0.
fn cartesian_point(step: &StepFile, arg: Option<&Value>) -> Result<[f64; 3], GeometryError> {
    let id = arg
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadCoordinates)?;
    let inst = step.get(id).ok_or(GeometryError::MissingInstance(id))?;
    match inst.keyword.as_str() {
        "IFCCARTESIANPOINT" => {}
        "IFCPOINTONCURVE" | "IFCPOINTONSURFACE" => return parametric_point(step, inst),
        _ => return Err(GeometryError::BadCoordinates),
    }
    let comps = inst
        .args
        .first()
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadCoordinate)?;
    if comps.len() < 2 || comps.len() > 3 {
        return Err(GeometryError::BadCoordinate);
    }
    let mut out = [0.0f64; 3];
    for (i, c) in comps.iter().enumerate() {
        out[i] = c.as_number().ok_or(GeometryError::BadCoordinate)?;
    }
    Ok(out)
}

/// A point given by parameters on a basis curve or surface.
///
/// `IfcPointOnCurve(BasisCurve, PointParameter)` on the curves whose
/// parameterisation the trims already use: an `IfcLine` (`Pnt + u ·
/// Magnitude · Orientation`), an `IfcCircle` / `IfcEllipse` (the angle
/// from the placement's x axis, in the model plane-angle unit) and the
/// B-spline curves (their knot parameter). `IfcPointOnSurface(
/// BasisSurface, PointParameterU, PointParameterV)` on the surfaces
/// with a schema parameterisation (plane, cylinder, sphere, torus,
/// B-spline; angular parameters in the model unit).
fn parametric_point(
    step: &StepFile,
    inst: &crate::parser::ParsedInstance,
) -> Result<[f64; 3], GeometryError> {
    // The basis may itself be placed by parametric points; a file
    // that closes that chain into a loop must not recurse for ever.
    thread_local! {
        static NESTING: core::cell::Cell<u32> = const { core::cell::Cell::new(0) };
    }
    struct Nested;
    impl Drop for Nested {
        fn drop(&mut self) {
            NESTING.with(|n| n.set(n.get() - 1));
        }
    }
    if NESTING.with(|n| n.get()) >= 2 {
        return Err(GeometryError::BadCoordinates);
    }
    NESTING.with(|n| n.set(n.get() + 1));
    let _nested = Nested;
    let basis = inst
        .args
        .first()
        .and_then(|v| step.resolve(v))
        .ok_or(GeometryError::BadCoordinates)?;
    let param = |i: usize| -> Result<f64, GeometryError> {
        match inst.args.get(i) {
            Some(Value::Typed { args, .. }) => args.first().and_then(Value::as_number),
            Some(v) => v.as_number(),
            None => None,
        }
        .filter(|v| v.is_finite())
        .ok_or(GeometryError::BadCoordinate)
    };
    let angle = session::angle_scale(step);
    if inst.keyword == "IFCPOINTONSURFACE" {
        let surface = surfaces::ParamSurface::from_id(step, basis.id)?;
        if !surface.has_schema_parameters() {
            return Err(GeometryError::Unsupported(basis.keyword.clone()));
        }
        let (au, av) = surface.angular();
        let u = param(1)? * if au { angle } else { 1.0 };
        let v = param(2)? * if av { angle } else { 1.0 };
        return Ok(surface.eval([u, v]));
    }
    let u = param(1)?;
    match basis.keyword.as_str() {
        "IFCLINE" => {
            let origin = cartesian_point(step, basis.args.first())?;
            let vector = basis
                .args
                .get(1)
                .and_then(|v| step.resolve(v))
                .ok_or(GeometryError::BadCoordinates)?;
            let unit = direction(step, vector.args.first())?
                .and_then(normalise)
                .ok_or(GeometryError::BadCoordinates)?;
            let d = u * vector
                .args
                .get(1)
                .and_then(Value::as_number)
                .ok_or(GeometryError::BadCoordinate)?;
            Ok([
                origin[0] + d * unit[0],
                origin[1] + d * unit[1],
                origin[2] + d * unit[2],
            ])
        }
        "IFCCIRCLE" | "IFCELLIPSE" => {
            let placement = basis
                .args
                .first()
                .and_then(|v| step.resolve(v))
                .ok_or(GeometryError::BadCoordinates)?;
            if placement.keyword == "IFCAXIS2PLACEMENT2D" {
                let conic = conic_2d(step, &basis.keyword, &basis.args)?;
                let p = conic.point_at(u * angle);
                Ok([p[0], p[1], 0.0])
            } else {
                Ok(conic_3d(step, &basis.keyword, &basis.args)?.point_at(u * angle))
            }
        }
        "IFCBSPLINECURVEWITHKNOTS"
        | "IFCRATIONALBSPLINECURVEWITHKNOTS"
        | "IFCBEZIERCURVE"
        | "IFCRATIONALBEZIERCURVE" => {
            let curve = bspline::BSplineCurve::from_instance(step, &basis.keyword, &basis.args)?;
            let (lo, hi) = curve.domain();
            Ok(curve.point_at(u.clamp(lo, hi)))
        }
        other => Err(GeometryError::Unsupported(other.to_string())),
    }
}

/// Resolve an optional `IfcDirection` reference to a 3-D ratio vector
/// (`$`/absent → `None`), zero-padding a 2-D direction's Z to 0.
fn direction(step: &StepFile, arg: Option<&Value>) -> Result<Option<[f64; 3]>, GeometryError> {
    let id = match arg {
        None | Some(Value::Unset) => return Ok(None),
        Some(v) => v.as_reference().ok_or(GeometryError::BadCoordinates)?,
    };
    let inst = step.get(id).ok_or(GeometryError::MissingInstance(id))?;
    if inst.keyword != "IFCDIRECTION" {
        return Err(GeometryError::BadCoordinates);
    }
    let comps = inst
        .args
        .first()
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadCoordinate)?;
    if comps.len() < 2 || comps.len() > 3 {
        return Err(GeometryError::BadCoordinate);
    }
    let mut out = [0.0f64; 3];
    for (i, c) in comps.iter().enumerate() {
        out[i] = c.as_number().ok_or(GeometryError::BadCoordinate)?;
    }
    Ok(Some(out))
}

// --- EXPRESS placement-axis derivation (IfcBuildAxes) ---------------
//
// These mirror the EXPRESS functions IfcBuildAxes / IfcFirstProjAxis /
// IfcNormalise / IfcCrossProduct / IfcDotProduct, restricted to the 3-D
// real-vector case (no IfcVector magnitude wrapper — every input here is
// an IfcDirection).

/// `IfcBuildAxes(Axis, RefDirection)` → the orthonormal placement axes
/// `[X, Y, Z]` (returned as `[P1, P2, P3]`).
fn build_axes(axis: Option<[f64; 3]>, ref_dir: Option<[f64; 3]>) -> [[f64; 3]; 3] {
    // D1 = NVL(normalise(Axis), [0,0,1]); the default Z direction.
    let d1 = axis.and_then(normalise).unwrap_or([0.0, 0.0, 1.0]);
    let d2 = first_proj_axis(d1, ref_dir);
    // P2 = normalise(D1 × D2); D1 and D2 are already orthonormal so the
    // cross product has unit magnitude, but normalise for numerical
    // hygiene. P3 = D1 (the Z axis).
    let p2 = normalise(cross(d1, d2)).unwrap_or_else(|| cross(d1, d2));
    [d2, p2, d1]
}

/// `IfcFirstProjAxis(ZAxis, Arg)` → the placement X axis: `Arg` (or a
/// default) projected into the plane ⟂ `ZAxis`, then normalised.
fn first_proj_axis(z_axis: [f64; 3], arg: Option<[f64; 3]>) -> [f64; 3] {
    let z = normalise(z_axis).unwrap_or([0.0, 0.0, 1.0]);
    // Choose V: the given RefDirection (normalised), or a world axis not
    // parallel to Z when RefDirection is absent.
    let v = match arg.and_then(normalise) {
        Some(v) => v,
        None => {
            if z != [1.0, 0.0, 0.0] {
                [1.0, 0.0, 0.0]
            } else {
                [0.0, 1.0, 0.0]
            }
        }
    };
    // XVec = (V · Z) · Z ; XAxis = normalise(V − XVec).
    let vz = dot(v, z);
    let x_vec = [vz * z[0], vz * z[1], vz * z[2]];
    let diff = [v[0] - x_vec[0], v[1] - x_vec[1], v[2] - x_vec[2]];
    // If V is parallel to Z the difference is ~0; fall back to a world
    // axis ⟂ to Z so the basis stays well-formed.
    normalise(diff).unwrap_or_else(|| {
        let fallback = if z != [1.0, 0.0, 0.0] {
            [1.0, 0.0, 0.0]
        } else {
            [0.0, 1.0, 0.0]
        };
        let d = dot(fallback, z);
        let proj = [
            fallback[0] - d * z[0],
            fallback[1] - d * z[1],
            fallback[2] - d * z[2],
        ];
        normalise(proj).unwrap_or([1.0, 0.0, 0.0])
    })
}

/// `IfcNormalise` for a 3-D direction: unit vector, or `None` for a
/// zero-magnitude input.
fn normalise(v: [f64; 3]) -> Option<[f64; 3]> {
    let mag = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if mag > 0.0 {
        Some([v[0] / mag, v[1] / mag, v[2] / mag])
    } else {
        None
    }
}

/// `IfcDotProduct` of two 3-D directions (both normalised first, per the
/// EXPRESS definition).
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    let a = normalise(a).unwrap_or(a);
    let b = normalise(b).unwrap_or(b);
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// `IfcCrossProduct` orientation of two 3-D directions (both normalised
/// first, per the EXPRESS definition; the magnitude wrapper is dropped).
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    let a = normalise(a).unwrap_or(a);
    let b = normalise(b).unwrap_or(b);
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Append `src` onto `dst`, offsetting `src`'s triangle indices by the
/// vertex count already in `dst`.
fn append_mesh(dst: &mut TriMesh, src: TriMesh) {
    let base = dst.positions.len() as u32;
    dst.positions.extend(src.positions);
    dst.triangles.extend(
        src.triangles
            .into_iter()
            .map(|[a, b, c]| [a + base, b + base, c + base]),
    );
}

// ---------------------------------------------------------------------
// IfcTriangulatedFaceSet
//   args: Coordinates, Normals, Closed, CoordIndex, PnIndex
// ---------------------------------------------------------------------
fn triangulated_face_set(step: &StepFile, args: &[Value]) -> Result<TriMesh, GeometryError> {
    let positions = coordinates(step, args.first())?;
    let pn = pn_index(args.get(4))?;
    // CoordIndex: LIST OF LIST [3:3] OF positive-integer (index 3).
    let coord_index = args
        .get(3)
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadCoordinates)?;

    let n = positions.len();
    let mut triangles = Vec::with_capacity(coord_index.len());
    for tri in coord_index {
        let row = tri.as_list().ok_or(GeometryError::IndexOutOfRange)?;
        if row.len() != 3 {
            return Err(GeometryError::IndexOutOfRange);
        }
        let a = resolve_vertex(&row[0], &pn, n)?;
        let b = resolve_vertex(&row[1], &pn, n)?;
        let c = resolve_vertex(&row[2], &pn, n)?;
        triangles.push([a, b, c]);
    }
    Ok(TriMesh {
        positions,
        triangles,
    })
}

// ---------------------------------------------------------------------
// IfcPolygonalFaceSet
//   args: Coordinates, Closed, Faces, PnIndex
//   Faces: LIST OF IfcIndexedPolygonalFace (CoordIndex : LIST [3:?])
//     …WithVoids adds InnerCoordIndices : LIST OF LIST [3:?] — each
//     inner list is one hole loop of the planar face (§8.8.3.39).
// ---------------------------------------------------------------------
fn polygonal_face_set(step: &StepFile, args: &[Value]) -> Result<TriMesh, GeometryError> {
    polygonal_face_set_tagged(step, args, None)
}

/// The triangles of a tessellated face set together with the zero-based
/// index of the authored face each one came from — what a per-face
/// presentation map (`IfcIndexedColourMap.ColourIndex`, one entry per
/// face) needs. A triangulated face set maps one to one; a polygonal
/// face contributes as many triangles as its triangulation produced.
/// `None` for any other item kind.
pub fn tessellated_face_indices(step: &StepFile, id: u64) -> Option<(TriMesh, Vec<u32>)> {
    let inst = step.get(id)?;
    match inst.keyword.as_str() {
        "IFCTRIANGULATEDFACESET" | "IFCTRIANGULATEDIRREGULARNETWORK" => {
            let mesh = triangulated_face_set(step, &inst.args).ok()?;
            let faces = (0..mesh.triangles.len() as u32).collect();
            Some((mesh, faces))
        }
        "IFCPOLYGONALFACESET" => {
            let mut faces = Vec::new();
            let mesh = polygonal_face_set_tagged(step, &inst.args, Some(&mut faces)).ok()?;
            Some((mesh, faces))
        }
        _ => None,
    }
}

fn polygonal_face_set_tagged(
    step: &StepFile,
    args: &[Value],
    mut face_of: Option<&mut Vec<u32>>,
) -> Result<TriMesh, GeometryError> {
    let positions = coordinates(step, args.first())?;
    let pn = pn_index(args.get(3))?;
    // Faces is the 3rd attribute (index 2).
    let faces = args
        .get(2)
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadCoordinates)?;

    let n = positions.len();
    let mut triangles = Vec::new();
    // Resolve one loop of wire indices into (mesh index, position) pairs.
    let resolve_loop = |loop_indices: &[Value]| -> Result<Vec<(u32, [f64; 3])>, GeometryError> {
        if loop_indices.len() < 3 {
            return Err(GeometryError::IndexOutOfRange);
        }
        let mut out = Vec::with_capacity(loop_indices.len());
        for v in loop_indices {
            let idx = resolve_vertex(v, &pn, n)?;
            out.push((idx, positions[idx as usize]));
        }
        Ok(out)
    };
    for (face_index, face_ref) in faces.iter().enumerate() {
        let before = triangles.len();
        let face_id = face_ref
            .as_reference()
            .ok_or(GeometryError::BadCoordinates)?;
        let face = step
            .get(face_id)
            .ok_or(GeometryError::MissingInstance(face_id))?;
        // IfcIndexedPolygonalFace (and …WithVoids): CoordIndex is the
        // first attribute (index 0).
        let loop_indices = face
            .args
            .first()
            .and_then(Value::as_list)
            .ok_or(GeometryError::BadCoordinates)?;
        let outer = resolve_loop(loop_indices)?;
        // IfcIndexedPolygonalFaceWithVoids.InnerCoordIndices (index 1):
        // each inner list is one hole loop.
        let mut holes: Vec<Vec<(u32, [f64; 3])>> = Vec::new();
        if face.keyword == "IFCINDEXEDPOLYGONALFACEWITHVOIDS" {
            let inner = face
                .args
                .get(1)
                .and_then(Value::as_list)
                .ok_or(GeometryError::BadCoordinates)?;
            for hole in inner {
                let hole_indices = hole.as_list().ok_or(GeometryError::BadCoordinates)?;
                holes.push(resolve_loop(hole_indices)?);
            }
        }
        triangulate_face_3d(&outer, &holes, &mut triangles)?;
        if let Some(tags) = face_of.as_deref_mut() {
            tags.resize(tags.len() + (triangles.len() - before), face_index as u32);
        }
    }
    Ok(TriMesh {
        positions,
        triangles,
    })
}

/// Whether `mesh` is a closed surface (every directed edge balanced by
/// its reverse).
pub fn is_closed_mesh(mesh: &TriMesh) -> bool {
    csg::is_closed(mesh)
}

/// The frame of an `IfcRepresentationMap.MappingOrigin` followed by an
/// `IfcMappedItem.MappingTarget` operator: the transform a mapped
/// item applies to its source representation.
#[cfg(feature = "registry")]
pub(crate) fn mapped_item_transform(
    step: &StepFile,
    origin_id: u64,
    target_id: u64,
) -> Result<Transform, GeometryError> {
    let origin = axis2_placement_3d(step, origin_id)?;
    let target = transformation_operator(step, target_id)?;
    Ok(target.compose(&origin))
}

// ---------------------------------------------------------------------
// Faceted boundary representation
//
//   IfcManifoldSolidBrep.Outer : IfcClosedShell        (attr index 0)
//   IfcFacetedBrep        : SUBTYPE OF IfcManifoldSolidBrep (no new attrs)
//   IfcFacetedBrepWithVoids(Outer, Voids : SET OF IfcClosedShell)
//   IfcConnectedFaceSet.CfsFaces : SET OF IfcFace       (attr index 0)
//   IfcFace.Bounds : SET OF IfcFaceBound                (attr index 0)
//   IfcFaceBound(Bound : IfcLoop, Orientation)          (Bound index 0)
//   IfcPolyLoop.Polygon : LIST [3:?] OF IfcCartesianPoint (attr index 0)
//
// The faces reference IfcCartesianPoints directly, so vertices are
// pooled into a shared table keyed by point id (a point shared by N
// loops becomes one mesh vertex) and each face's outer loop is
// fan-triangulated.
// ---------------------------------------------------------------------

/// A growing, point-id-deduplicated vertex pool used while walking a
/// Brep / surface-model face graph.
#[derive(Debug)]
struct VertexPool {
    positions: Vec<[f64; 3]>,
    /// Map from `IfcCartesianPoint` instance id → its index in
    /// `positions`. A point referenced by several poly loops resolves to
    /// the same mesh vertex.
    index_of: std::collections::HashMap<u64, u32>,
    /// Sampled runs of `IfcEdge`s by instance id, in the edge's own
    /// `EdgeStart → EdgeEnd` direction: the two faces sharing an edge
    /// reuse one vertex run, which keeps the Brep watertight.
    edge_runs: std::collections::HashMap<u64, Vec<(u32, [f64; 3])>>,
    /// Vertices curved-face trimming inserted on loop chords: chord
    /// `(a, b)` (mesh ids, `a < b`) → `(fraction from a, vertex)`.
    chord_points: std::collections::HashMap<(u32, u32), Vec<(f64, u32)>>,
    /// Welding of chord points by `(a, b, quantised t)`.
    chord_weld: std::collections::HashMap<(u32, u32, i64), u32>,
    /// Welding of surface-evaluated points by `(surface instance,
    /// quantised parameters)`.
    param_weld: std::collections::HashMap<(u64, i64, i64), u32>,
    /// Most triangles refinement may bring one curved face to.
    face_triangles: usize,
    /// Set by the curved-face mesher when the face it last meshed was
    /// left with edges longer than the surface's steps (the allowance
    /// above ran out).
    face_cut_short: bool,
}

impl VertexPool {
    fn new() -> Self {
        Self {
            positions: Vec::new(),
            index_of: std::collections::HashMap::new(),
            edge_runs: std::collections::HashMap::new(),
            chord_points: std::collections::HashMap::new(),
            chord_weld: std::collections::HashMap::new(),
            param_weld: std::collections::HashMap::new(),
            face_triangles: trim::DEFAULT_FACE_TRIANGLES,
            face_cut_short: false,
        }
    }

    /// Append a vertex that is not an `IfcCartesianPoint` instance (an
    /// interior sample of a curved edge), returning its index.
    fn push_raw(&mut self, p: [f64; 3]) -> u32 {
        let idx = self.positions.len() as u32;
        self.positions.push(p);
        idx
    }

    /// Resolve (or insert) the `IfcCartesianPoint` with id `point_id`,
    /// returning its zero-based index in the pool.
    fn intern(&mut self, step: &StepFile, point_id: u64) -> Result<u32, GeometryError> {
        if let Some(&idx) = self.index_of.get(&point_id) {
            return Ok(idx);
        }
        let p = cartesian_point(step, Some(&Value::Reference(point_id)))?;
        let idx = self.positions.len() as u32;
        self.positions.push(p);
        self.index_of.insert(point_id, idx);
        Ok(idx)
    }
}

/// Tessellate an `IfcFacetedBrep` / `IfcFacetedBrepWithVoids`. The
/// `Outer` closed shell (attribute index 0) is meshed; the optional
/// `Voids` shells (index 1, …WithVoids only) are appended as cavities,
/// wound into the material whichever way the file wound them.
fn faceted_brep(step: &StepFile, args: &[Value]) -> Result<TriMesh, GeometryError> {
    let outer = args
        .first()
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadCoordinates)?;
    let mut pool = VertexPool::new();
    let mut triangles = Vec::new();
    connected_face_set(step, outer, &mut pool, &mut triangles)?;
    // IfcFacetedBrepWithVoids.Voids : SET OF IfcClosedShell (attr index 1).
    // A void is a cavity: its shell must wind INTO the material (so the
    // solid's volume is the outer volume minus the void's). Whichever
    // way the file wound it, the shell's own signed volume tells — a
    // positively wound void shell is reversed.
    if let Some(voids) = args.get(1).and_then(Value::as_list) {
        for v in voids {
            let Some(shell_id) = v.as_reference() else {
                continue;
            };
            let start = triangles.len();
            connected_face_set(step, shell_id, &mut pool, &mut triangles)?;
            let void = TriMesh {
                positions: pool.positions.clone(),
                triangles: triangles[start..].to_vec(),
            };
            if void.signed_volume() > 0.0 {
                for t in &mut triangles[start..] {
                    t.swap(1, 2);
                }
            }
        }
    }
    trim::repair_t_junctions(&mut triangles, &pool);
    Ok(TriMesh {
        positions: pool.positions,
        triangles,
    })
}

/// Tessellate an `IfcFaceBasedSurfaceModel` (`FbsmFaces`) or
/// `IfcShellBasedSurfaceModel` (`SbsmBoundary`). Both carry their shells
/// as a SET in attribute index 0: a list of `IfcConnectedFaceSet`
/// (face-based) or `IfcShell` SELECT references (shell-based, the SELECT
/// resolving to `IfcClosedShell` / `IfcOpenShell`, both connected face
/// sets). Every shell's faces are merged into one mesh over a shared
/// vertex pool.
fn surface_model(step: &StepFile, args: &[Value]) -> Result<TriMesh, GeometryError> {
    let shells = args
        .first()
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadCoordinates)?;
    let mut pool = VertexPool::new();
    let mut triangles = Vec::new();
    for shell in shells {
        let shell_id = shell.as_reference().ok_or(GeometryError::BadCoordinates)?;
        connected_face_set(step, shell_id, &mut pool, &mut triangles)?;
    }
    trim::repair_t_junctions(&mut triangles, &pool);
    Ok(TriMesh {
        positions: pool.positions,
        triangles,
    })
}

// ---------------------------------------------------------------------
// IfcExtrudedAreaSolid
//
//   IfcSweptAreaSolid.SweptArea : IfcProfileDef      (attr index 0)
//   IfcSweptAreaSolid.Position  : OPTIONAL IfcAxis2Placement3D (index 1)
//   IfcExtrudedAreaSolid.ExtrudedDirection : IfcDirection (index 2)
//   IfcExtrudedAreaSolid.Depth  : IfcPositiveLengthMeasure (index 3)
//
// The profile (a closed 2-D area) is swept along ExtrudedDirection by
// Depth. Both ExtrudedDirection and the profile are expressed in the
// solid's `Position` coordinate system (ISO 16739 §8.8.3.15); the whole
// result is then mapped into the representation's local space by the
// `Position` IfcAxis2Placement3D affine.
//
// The mesh built here is a closed prism over the profile area: a bottom
// cap, a top cap offset by `Depth · ExtrudedDirection`, and a quad side
// wall per boundary edge (outer ring and hole rings alike). The caps are
// ear-clipped through `triangulate_profile`, so concave outer boundaries
// and profile holes (hollow / voided profile kinds) triangulate
// correctly.
//
// IfcExtrudedAreaSolidTapered adds EndSweptArea (index 4). The EXPRESS
// CorrectProfileAssignment rule (IfcTaperedSweptAreaProfiles) requires
// the end profile to be of the same parameterised type as the start, or
// an IfcDerivedProfileDef of it — which is what makes the vertex
// correspondence between the two contours well defined: the solid is
// the loft whose cross-section varies linearly from SweptArea at the
// base to EndSweptArea at Depth. A pair whose resolved rings do not
// share a point count (the rule violated) is BadProfile.
// ---------------------------------------------------------------------
fn extruded_area_solid(step: &StepFile, args: &[Value]) -> Result<TriMesh, GeometryError> {
    // SweptArea (profile) — attribute index 0.
    let profile_id = args
        .first()
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadProfile)?;
    let areas = profile_areas(step, profile_id)?;
    let end_areas = tapered_end_areas(step, args.get(4), &areas)?;

    // ExtrudedDirection (index 2) and Depth (index 3), both in the
    // Position coordinate system.
    let dir = direction(step, args.get(2))?.ok_or(GeometryError::BadCoordinates)?;
    let depth = args
        .get(3)
        .and_then(Value::as_number)
        .ok_or(GeometryError::BadCoordinate)?;
    // The sweep vector: Depth times the (normalised) extruded direction.
    let d = normalise(dir).unwrap_or(dir);
    let sweep = [d[0] * depth, d[1] * depth, d[2] * depth];

    // One closed prism per profile area (a composite profile is the
    // union of its component areas), merged into a single mesh.
    let mut mesh = TriMesh::default();
    for (i, area) in areas.iter().enumerate() {
        let top = end_areas.as_ref().map_or(area, |e| &e[i]);
        append_mesh(&mut mesh, loft_area(area, top, sweep)?);
    }

    // Position: OPTIONAL IfcAxis2Placement3D (index 1). When present it
    // re-places the whole swept solid; absent → local identity.
    if let Some(pos_id) = args.get(1).and_then(Value::as_reference) {
        let xform = axis2_placement_3d(step, pos_id)?;
        mesh.transform(&xform);
    }
    Ok(mesh)
}

/// Resolve a tapered sweep's `EndSweptArea` (the attribute value, if the
/// item is a `…Tapered` subtype) against the start areas: `None` for a
/// plain sweep, else the end areas with ring-for-ring point
/// correspondence verified.
fn tapered_end_areas(
    step: &StepFile,
    end_arg: Option<&Value>,
    start: &[ProfileArea],
) -> Result<Option<Vec<ProfileArea>>, GeometryError> {
    let Some(end_id) = end_arg.and_then(Value::as_reference) else {
        return Ok(None);
    };
    let end = profile_areas(step, end_id)?;
    if end.len() != start.len() || start.iter().zip(&end).any(|(a, b)| !a.same_topology(b)) {
        return Err(GeometryError::BadProfile);
    }
    Ok(Some(end))
}

/// Linear interpolation of two topology-matched areas.
fn lerp_area(a: &ProfileArea, b: &ProfileArea, t: f64) -> ProfileArea {
    let lerp_ring = |ra: &[[f64; 2]], rb: &[[f64; 2]]| -> Vec<[f64; 2]> {
        ra.iter()
            .zip(rb)
            .map(|(p, q)| [p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t])
            .collect()
    };
    ProfileArea {
        outer: lerp_ring(&a.outer, &b.outer),
        holes: a
            .holes
            .iter()
            .zip(&b.holes)
            .map(|(h, k)| lerp_ring(h, k))
            .collect(),
    }
}

/// Build the closed loft from `bottom` (at the profile plane) to `top`
/// (translated by `sweep`); the two areas must share ring topology. A
/// plain extrusion passes the same area for both.
fn loft_area(
    bottom: &ProfileArea,
    top_area: &ProfileArea,
    sweep: [f64; 3],
) -> Result<TriMesh, GeometryError> {
    if !bottom.same_topology(top_area) {
        return Err(GeometryError::BadProfile);
    }
    let area = bottom;
    let total = area.point_count();
    let mut positions: Vec<[f64; 3]> = Vec::with_capacity(total * 2);
    // Bottom rings (profile plane, local z = 0): outer, then each hole.
    for ring in area.rings() {
        for &[x, y] in ring {
            positions.push([x, y, 0.0]);
        }
    }
    // Top rings (top area + sweep), same order.
    for ring in top_area.rings() {
        for &[x, y] in ring {
            positions.push([x + sweep[0], y + sweep[1], sweep[2]]);
        }
    }

    // Caps: the hole-aware profile triangulation (indices address the
    // concatenated rings in the same order as `positions`); the top
    // cap is triangulated on its own area.
    let cap = triangulate_profile(area)?;
    let top_cap = if core::ptr::eq(area, top_area) {
        cap.clone()
    } else {
        triangulate_profile(top_area)?
    };
    let top = total as u32;
    let mut triangles: Vec<[u32; 3]> = Vec::with_capacity(cap.len() * 2 + total * 2);
    // Bottom cap wound to face away from the sweep (reversed), top cap
    // in profile (CCW) winding.
    for &[a, b, c] in &cap {
        triangles.push([a, c, b]);
    }
    for &[a, b, c] in &top_cap {
        triangles.push([top + a, top + b, top + c]);
    }
    // Side walls: one quad (two triangles) per ring edge. Hole walls are
    // wound opposite the outer wall so their faces look into the hole.
    let mut offset = 0u32;
    for (ri, ring) in area.rings().enumerate() {
        let k = ring.len();
        for i in 0..k {
            let b0 = offset + i as u32;
            let b1 = offset + ((i + 1) % k) as u32;
            let t0 = top + b0;
            let t1 = top + b1;
            if ri == 0 {
                triangles.push([b0, b1, t1]);
                triangles.push([b0, t1, t0]);
            } else {
                triangles.push([b1, b0, t0]);
                triangles.push([b1, t0, t1]);
            }
        }
        offset += k as u32;
    }

    Ok(TriMesh {
        positions,
        triangles,
    })
}

// ---------------------------------------------------------------------
// IfcRevolvedAreaSolid (IfcSweptAreaSolid + Axis : IfcAxis1Placement,
//   Angle : IfcPlaneAngleMeasure)
//   inherited args: SweptArea (0), Position (1); own: Axis (2), Angle (3)
//
// The 2-D profile (in the Position XY-plane, z = 0) is revolved about the
// `Axis` line by `Angle` radians (right-hand rule about the axis
// direction). Per the EXPRESS WHERE rules `AxisStartInXY` /
// `AxisDirectionInXY`, both the axis Location and its direction lie in the
// XY-plane. We approximate the revolution by stepping the profile ring
// through a fan of intermediate angular positions, emitting a ring of
// vertices at each step; the side walls stitch adjacent rings, and (for a
// partial, non-2π revolution) the first/last profile rings cap the open
// ends. A full 2π revolution wraps closed with no end caps.
//
// The angular resolution is a fixed segment count — a faithful tessellated
// approximation of the analytic surface of revolution (the spec defines
// the exact swept surface; the mesh density is an extraction choice).
// ---------------------------------------------------------------------

/// Number of angular segments per full 2π of revolution. The actual
/// segment count for a partial sweep is scaled by `Angle / 2π`, with at
/// least one segment.
const REVOLVE_SEGMENTS_PER_TURN: usize = 48;

fn revolved_area_solid(step: &StepFile, args: &[Value]) -> Result<TriMesh, GeometryError> {
    // SweptArea (index 0).
    let profile_id = args
        .first()
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadProfile)?;
    let areas = profile_areas(step, profile_id)?;
    // IfcRevolvedAreaSolidTapered.EndSweptArea (index 4): the section
    // varies linearly with the swept angle.
    let end_areas = tapered_end_areas(step, args.get(4), &areas)?;

    // Axis : IfcAxis1Placement (index 2) — its Location and direction.
    let axis_id = args
        .get(2)
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadCoordinates)?;
    let (axis_origin, axis_dir) = axis1_placement(step, axis_id)?;

    // Angle : IfcPlaneAngleMeasure (index 3), in the model's declared
    // plane-angle unit (radians when the model declares none).
    let angle = args
        .get(3)
        .and_then(Value::as_number)
        .ok_or(GeometryError::BadCoordinate)?
        * session::angle_scale(step);
    if angle == 0.0 {
        return Err(GeometryError::BadProfile);
    }

    // One surface of revolution per profile area (a composite profile is
    // the union of its component areas), merged into a single mesh.
    let mut mesh = TriMesh::default();
    for (i, area) in areas.iter().enumerate() {
        let end = end_areas.as_ref().map(|e| &e[i]);
        append_mesh(
            &mut mesh,
            revolve_area(area, end, axis_origin, axis_dir, angle)?,
        );
    }

    // Position: OPTIONAL IfcAxis2Placement3D (index 1) re-places the solid.
    if let Some(pos_id) = args.get(1).and_then(Value::as_reference) {
        let xform = axis2_placement_3d(step, pos_id)?;
        mesh.transform(&xform);
    }
    Ok(mesh)
}

/// Build the tessellated surface of revolution of one [`ProfileArea`]
/// about the axis line through `axis_origin` with direction `axis_dir`,
/// swept by `angle` radians. With an `end` area (a tapered revolution)
/// the section interpolates linearly with the angle; a tapered full
/// turn does not wrap (its first and last sections differ) and keeps
/// both end caps.
fn revolve_area(
    area: &ProfileArea,
    end: Option<&ProfileArea>,
    axis_origin: [f64; 3],
    axis_dir: [f64; 3],
    angle: f64,
) -> Result<TriMesh, GeometryError> {
    // Segment count proportional to the swept angle (≥1).
    let frac = (angle.abs() / (2.0 * core::f64::consts::PI)).min(1.0);
    let segments = ((REVOLVE_SEGMENTS_PER_TURN as f64 * frac).ceil() as usize).max(1);
    let two_pi = 2.0 * core::f64::consts::PI;
    // A full turn (within tolerance) wraps closed: no end caps, and the
    // last ring coincides with the first.
    let full_turn = end.is_none() && ((angle.abs() - two_pi).abs() < 1e-9 || angle.abs() > two_pi);
    let ring_count = if full_turn { segments } else { segments + 1 };

    // One "slice" per angular step: the concatenated profile rings
    // (outer, then each hole) rotated into position.
    let n = area.point_count();
    let mut positions: Vec<[f64; 3]> = Vec::with_capacity(n * ring_count);
    for s in 0..ring_count {
        // Angular position of this slice (the last slice of a full turn
        // is not emitted separately — it reuses slice 0).
        let t = (s as f64) / (segments as f64);
        let theta = angle * t;
        let section = end.map(|e| lerp_area(area, e, t));
        for ring in section.as_ref().unwrap_or(area).rings() {
            for &[x, y] in ring {
                let p = [x, y, 0.0];
                positions.push(rotate_about_axis(p, axis_origin, axis_dir, theta));
            }
        }
    }

    let mut triangles: Vec<[u32; 3]> = Vec::new();
    // Side walls: stitch each adjacent pair of slices, ring by ring.
    // Hole-ring walls are wound opposite the outer wall so their faces
    // look into the revolved hole channel.
    for s in 0..segments {
        let a = ((s % ring_count) * n) as u32;
        let b = (((s + 1) % ring_count) * n) as u32;
        let mut offset = 0u32;
        for (ri, ring) in area.rings().enumerate() {
            let k = ring.len();
            for i in 0..k {
                let i_next = offset + ((i + 1) % k) as u32;
                let i = offset + i as u32;
                if ri == 0 {
                    // Quad (a+i, a+i_next, b+i_next, b+i).
                    triangles.push([a + i, a + i_next, b + i_next]);
                    triangles.push([a + i, b + i_next, b + i]);
                } else {
                    triangles.push([a + i_next, a + i, b + i]);
                    triangles.push([a + i_next, b + i, b + i_next]);
                }
            }
            offset += k as u32;
        }
    }
    // End caps for a partial revolution: the hole-aware profile
    // triangulation applied to the first and last slices (the open ends
    // of the swept volume).
    if !full_turn {
        let cap = triangulate_profile(area)?;
        let end_cap = match end {
            Some(e) => triangulate_profile(e)?,
            None => cap.clone(),
        };
        let last = (segments * n) as u32;
        for &[a, b, c] in &cap {
            triangles.push([a, c, b]);
        }
        for &[a, b, c] in &end_cap {
            triangles.push([last + a, last + b, last + c]);
        }
    }

    Ok(TriMesh {
        positions,
        triangles,
    })
}

/// Resolve an `IfcAxis1Placement(Location, Axis)` to its `(origin,
/// direction)` pair. `Axis` is `OPTIONAL`; the EXPRESS derived `Z`
/// defaults it to world +Z (`[0,0,1]`).
fn axis1_placement(step: &StepFile, id: u64) -> Result<([f64; 3], [f64; 3]), GeometryError> {
    let inst = step.get(id).ok_or(GeometryError::MissingInstance(id))?;
    if inst.keyword != "IFCAXIS1PLACEMENT" {
        return Err(GeometryError::BadCoordinates);
    }
    let origin = cartesian_point(step, inst.args.first())?;
    let dir = direction(step, inst.args.get(1))?
        .and_then(normalise)
        .unwrap_or([0.0, 0.0, 1.0]);
    Ok((origin, dir))
}

/// Rotate point `p` about the line through `origin` with unit direction
/// `axis` by `theta` radians (right-hand rule), via Rodrigues' rotation
/// formula applied to the offset `v = p − origin`.
fn rotate_about_axis(p: [f64; 3], origin: [f64; 3], axis: [f64; 3], theta: f64) -> [f64; 3] {
    let k = normalise(axis).unwrap_or([0.0, 0.0, 1.0]);
    let v = [p[0] - origin[0], p[1] - origin[1], p[2] - origin[2]];
    let c = theta.cos();
    let s = theta.sin();
    let kv = dot_raw(k, v);
    let kxv = cross_raw(k, v);
    // v_rot = v·cosθ + (k×v)·sinθ + k·(k·v)·(1−cosθ).
    let r = [
        v[0] * c + kxv[0] * s + k[0] * kv * (1.0 - c),
        v[1] * c + kxv[1] * s + k[1] * kv * (1.0 - c),
        v[2] * c + kxv[2] * s + k[2] * kv * (1.0 - c),
    ];
    [r[0] + origin[0], r[1] + origin[1], r[2] + origin[2]]
}

/// Raw dot product (no re-normalisation — unlike [`dot`], which the
/// EXPRESS `IfcDotProduct` definition normalises its inputs first).
fn dot_raw(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Raw cross product (no input re-normalisation — unlike [`cross`]).
fn cross_raw(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

// =====================================================================
// IfcSweptDiskSolid (Directrix, Radius, InnerRadius, StartParam,
// EndParam) — swept-disk digest §1.
//
// A disk of `Radius` (an annulus when `InnerRadius` is present) rides
// along the 3-D `Directrix`, held perpendicular to the directrix
// tangent: pipes, rods, railings, rebar. The directrix must be bounded
// (or carry both trim parameters — supported here for a full-circle
// directrix, whose parameter is the conic angle).
//
// The tube frame is propagated by parallel transport: an initial
// normal ⟂ to the first tangent is rotated by the minimal rotation
// carrying each tangent onto the next, which avoids the twisting a
// fixed reference axis would produce on curved paths. A closed
// directrix (first point ≈ last) wraps without end caps.
// =====================================================================

fn swept_disk_solid(step: &StepFile, args: &[Value]) -> Result<TriMesh, GeometryError> {
    let directrix_id = args
        .first()
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadCoordinates)?;
    let radius = args
        .get(1)
        .and_then(Value::as_number)
        .ok_or(GeometryError::BadCoordinate)?;
    if radius <= 0.0 {
        return Err(GeometryError::BadProfile);
    }
    // InnerRadius : OPTIONAL (index 2); EXPRESS InnerRadiusSize
    // requires Radius > InnerRadius.
    let inner = match args.get(2) {
        None | Some(Value::Unset) => None,
        Some(v) => {
            let r = v.as_number().ok_or(GeometryError::BadCoordinate)?;
            if r <= 0.0 || r >= radius {
                return Err(GeometryError::BadProfile);
            }
            Some(r)
        }
    };
    // StartParam / EndParam (indices 3, 4): only meaningful here for a
    // full-conic directrix, whose parameter is the angle.
    let start_param = match args.get(3) {
        None | Some(Value::Unset) => None,
        Some(v) => Some(v.as_number().ok_or(GeometryError::BadCoordinate)?),
    };
    let end_param = match args.get(4) {
        None | Some(Value::Unset) => None,
        Some(v) => Some(v.as_number().ok_or(GeometryError::BadCoordinate)?),
    };

    let mut path = directrix_points_3d(step, directrix_id, start_param, end_param)?;
    // Collapse coincident consecutive points, then detect closure.
    let same_point = |a: [f64; 3], b: [f64; 3]| {
        let scale = a.iter().chain(b.iter()).fold(1.0f64, |m, c| m.max(c.abs()));
        (a[0] - b[0]).abs() <= 1e-9 * scale
            && (a[1] - b[1]).abs() <= 1e-9 * scale
            && (a[2] - b[2]).abs() <= 1e-9 * scale
    };
    path.dedup_by(|a, b| same_point(*a, *b));
    let closed = path.len() > 2 && same_point(path[0], path[path.len() - 1]);
    if closed {
        path.pop();
    }
    if path.len() < 2 {
        return Err(GeometryError::BadProfile);
    }
    // IfcSweptDiskSolidPolygonal.FilletRadius (index 5): round every
    // corner of the polyline directrix with a tangent arc.
    if let Some(fillet) = args.get(5).filter(|v| !v.is_unset()) {
        let r = fillet.as_number().ok_or(GeometryError::BadCoordinate)?;
        if r < 0.0 {
            return Err(GeometryError::BadProfile);
        }
        if r > 0.0 {
            path = fillet_polyline(&path, closed, r);
            if path.len() < 2 {
                return Err(GeometryError::BadProfile);
            }
        }
    }

    // Per-segment unit directions, then per-point mitre data: the ring
    // plane normal is the bisector of the incoming and outgoing
    // segment directions, and the ring is stretched by 1/cos(half
    // bend) along the in-plane mitre direction so the junction is the
    // exact cylinder∩mitre-plane ellipse (a plain circle would pinch
    // the elbow).
    let n_path = path.len();
    let n_seg = if closed { n_path } else { n_path - 1 };
    let mut seg_dirs: Vec<[f64; 3]> = Vec::with_capacity(n_seg);
    for i in 0..n_seg {
        let a = path[i];
        let b = path[(i + 1) % n_path];
        seg_dirs.push(
            normalise([b[0] - a[0], b[1] - a[1], b[2] - a[2]]).ok_or(GeometryError::BadProfile)?,
        );
    }
    // (tangent, bend-plane normal, stretch) per path point.
    let mut tangents: Vec<[f64; 3]> = Vec::with_capacity(n_path);
    let mut mitres: Vec<([f64; 3], f64)> = Vec::with_capacity(n_path);
    for i in 0..n_path {
        let (d_in, d_out) = if closed {
            (seg_dirs[(i + n_seg - 1) % n_seg], seg_dirs[i % n_seg])
        } else if i == 0 {
            (seg_dirs[0], seg_dirs[0])
        } else if i == n_path - 1 {
            (seg_dirs[n_seg - 1], seg_dirs[n_seg - 1])
        } else {
            (seg_dirs[i - 1], seg_dirs[i])
        };
        let t = normalise([d_in[0] + d_out[0], d_in[1] + d_out[1], d_in[2] + d_out[2]])
            .ok_or(GeometryError::BadProfile)?; // 180° fold: no mitre plane
        let cos_half = dot_raw(t, d_out).clamp(-1.0, 1.0);
        if cos_half <= 1e-9 {
            return Err(GeometryError::BadProfile);
        }
        let bend = normalise(cross_raw(d_in, d_out));
        tangents.push(t);
        mitres.push((bend.unwrap_or([0.0; 3]), 1.0 / cos_half));
    }

    // Parallel-transport frames: (u, v) ⟂ tangent at every path point.
    let t0 = tangents[0];
    let seed = if t0[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let d0 = dot_raw(seed, t0);
    let mut u = normalise([
        seed[0] - d0 * t0[0],
        seed[1] - d0 * t0[1],
        seed[2] - d0 * t0[2],
    ])
    .ok_or(GeometryError::BadProfile)?;
    let mut frames: Vec<([f64; 3], [f64; 3])> = Vec::with_capacity(n_path);
    for i in 0..n_path {
        if i > 0 {
            // Rotate u by the minimal rotation tangents[i-1] → tangents[i].
            let (ta, tb) = (tangents[i - 1], tangents[i]);
            let axis = cross_raw(ta, tb);
            let sin = dot_raw(axis, axis).sqrt();
            let cos = dot_raw(ta, tb).clamp(-1.0, 1.0);
            if sin > 1e-12 {
                let angle = sin.atan2(cos);
                u = rotate_about_axis(u, [0.0; 3], axis, angle);
            }
            // Numerical hygiene: keep u exactly ⟂ to the new tangent.
            let d = dot_raw(u, tangents[i]);
            u = normalise([
                u[0] - d * tangents[i][0],
                u[1] - d * tangents[i][1],
                u[2] - d * tangents[i][2],
            ])
            .ok_or(GeometryError::BadProfile)?;
        }
        frames.push((u, cross_raw(tangents[i], u)));
    }

    // Ring emission: outer ring (and inner ring for an annulus) at
    // every path point. Ring point k of ring i indexes
    // i·ring_len + k (+ inner_offset for the inner tube). The mitre
    // stretch is applied to the ring vector's component ⟂ to the bend
    // normal (within the mitre plane).
    let ring_len = CIRCLE_SEGMENTS;
    let ring_point = |i: usize, r: f64, k: usize| {
        let theta = 2.0 * core::f64::consts::PI * (k as f64) / (ring_len as f64);
        let (fu, fv) = frames[i];
        let (c, s) = (theta.cos(), theta.sin());
        let mut w = [
            r * (c * fu[0] + s * fv[0]),
            r * (c * fu[1] + s * fv[1]),
            r * (c * fu[2] + s * fv[2]),
        ];
        let (bend, stretch) = mitres[i];
        if (stretch - 1.0).abs() > 1e-15 {
            let wb = dot_raw(w, bend);
            for (wc, bc) in w.iter_mut().zip(bend) {
                *wc = wb * bc + (*wc - wb * bc) * stretch;
            }
        }
        let centre = path[i];
        [centre[0] + w[0], centre[1] + w[1], centre[2] + w[2]]
    };
    let mut positions: Vec<[f64; 3]> = Vec::with_capacity(n_path * ring_len * 2);
    for i in 0..n_path {
        for k in 0..ring_len {
            positions.push(ring_point(i, radius, k));
        }
    }
    let inner_offset = positions.len() as u32;
    if let Some(ri) = inner {
        for i in 0..n_path {
            for k in 0..ring_len {
                positions.push(ring_point(i, ri, k));
            }
        }
    }

    let mut triangles: Vec<[u32; 3]> = Vec::new();
    let spans = if closed { n_path } else { n_path - 1 };
    for i in 0..spans {
        let a = (i * ring_len) as u32;
        let b = (((i + 1) % n_path) * ring_len) as u32;
        for k in 0..ring_len {
            let k1 = ((k + 1) % ring_len) as u32;
            let k = k as u32;
            // Outer wall: outward normals (the ring winds CCW about
            // the tangent, so around-then-along traversal faces out).
            triangles.push([a + k, a + k1, b + k1]);
            triangles.push([a + k, b + k1, b + k]);
            if inner.is_some() {
                // Inner wall: reversed (faces into the bore).
                let (ia, ib) = (inner_offset + a, inner_offset + b);
                triangles.push([ia + k, ib + k1, ia + k1]);
                triangles.push([ia + k, ib + k, ib + k1]);
            }
        }
    }
    if !closed {
        // End caps: a disk fan (solid rod) or annulus (pipe) on each
        // open end, facing outward along ∓tangent.
        let last = ((n_path - 1) * ring_len) as u32;
        if let Some(_ri) = inner {
            let cap = |out: &mut Vec<[u32; 3]>, ring0: u32, reverse: bool| {
                for k in 0..ring_len {
                    let k1 = (k + 1) % ring_len;
                    let (o0, o1) = (ring0 + k as u32, ring0 + k1 as u32);
                    let (i0, i1) = (
                        inner_offset + ring0 + k as u32,
                        inner_offset + ring0 + k1 as u32,
                    );
                    if reverse {
                        out.push([o0, i1, i0]);
                        out.push([o0, o1, i1]);
                    } else {
                        out.push([o0, i0, i1]);
                        out.push([o0, i1, o1]);
                    }
                }
            };
            // `reverse: false` faces −tangent (the start), `true`
            // faces +tangent (the end).
            cap(&mut triangles, 0, false);
            cap(&mut triangles, last, true);
        } else {
            for k in 1..(ring_len - 1) {
                let k = k as u32;
                // Start cap faces −tangent (reverse of ring winding).
                triangles.push([0, k + 1, k]);
                // End cap faces +tangent.
                triangles.push([last, last + k, last + k + 1]);
            }
        }
    }

    Ok(TriMesh {
        positions,
        triangles,
    })
}

// =====================================================================
// IfcFixedReferenceSweptAreaSolid / IfcSurfaceCurveSweptAreaSolid
// (SweptArea, Position, Directrix, StartParam, EndParam,
//  FixedReference | ReferenceSurface)
//
// EXPRESS (IFC4X3_ADD2, IFC4): IfcDirectrixCurveSweptAreaSolid adds
// Directrix + optional StartParam / EndParam (IfcCurveMeasureSelect in
// 4.3, IfcParameterValue in IFC4) to IfcSweptAreaSolid(SweptArea,
// Position); the two concrete subtypes add FixedReference :
// IfcDirection, respectively ReferenceSurface : IfcSurface.
// IfcDirectrixDerivedReferenceSweptAreaSolid (4.3) subtypes the fixed-
// reference solid without new attributes. IFC 2x3 has only the
// surface-curve form, with mandatory parameters, in the same order.
// WHERE DirectrixBounded: both parameters, or a conic / bounded
// directrix.
//
// Profile frame along the directrix (this crate's reading of the
// schema — the staged digests do not spell it out): at every directrix
// point the profile plane is perpendicular to the directrix tangent t
// (profile +z → t); the profile +x axis follows the REFERENCE — the
// FixedReference direction, or the ReferenceSurface normal at that
// point — projected perpendicular to t and normalised; profile +y is
// t × x, so (x, y, t) is right-handed and a counter-clockwise profile
// stays counter-clockwise about the direction of travel. The directrix
// and the reference are read in the solid's Position coordinate
// system, which then places the whole solid (as the revolved solid's
// axis is). Corners of the sampled directrix are mitred: each section
// is the profile prism of the outgoing segment cut by the bisector
// plane (the ring is projected onto that plane along the segment
// direction), so a straight polyline sweep is exactly area × length
// and a closed directrix wraps without seams.
// =====================================================================

/// A `StartParam` / `EndParam` value: a curve parameter (plain number
/// or `IFCPARAMETERVALUE(...)`) or an `IFCLENGTHMEASURE(...)` distance
/// along the directrix.
#[derive(Debug, Clone, Copy, PartialEq)]
enum CurveMeasure {
    Param(f64),
    Length(f64),
}

/// Parse an optional `IfcCurveMeasureSelect` / `IfcParameterValue`
/// attribute.
fn curve_measure(arg: Option<&Value>) -> Result<Option<CurveMeasure>, GeometryError> {
    match arg {
        None | Some(Value::Unset) => Ok(None),
        Some(Value::Typed { keyword, args }) => {
            let v = args
                .first()
                .and_then(Value::as_number)
                .ok_or(GeometryError::BadCoordinate)?;
            match keyword.as_str() {
                "IFCLENGTHMEASURE" | "IFCNONNEGATIVELENGTHMEASURE" | "IFCPOSITIVELENGTHMEASURE" => {
                    Ok(Some(CurveMeasure::Length(v)))
                }
                _ => Ok(Some(CurveMeasure::Param(v))),
            }
        }
        Some(v) => Ok(Some(CurveMeasure::Param(
            v.as_number().ok_or(GeometryError::BadCoordinate)?,
        ))),
    }
}

/// Resolve a directrix under start / end measures: parameter measures
/// go through [`directrix_points_3d`] (conic angle / B-spline knot
/// parameter); length measures trim the sampled run by distance along
/// it.
fn directrix_points_measured(
    step: &StepFile,
    id: u64,
    start: Option<CurveMeasure>,
    end: Option<CurveMeasure>,
) -> Result<Vec<[f64; 3]>, GeometryError> {
    let param = |m: Option<CurveMeasure>| match m {
        Some(CurveMeasure::Param(p)) => Some(p),
        _ => None,
    };
    let length = |m: Option<CurveMeasure>| match m {
        Some(CurveMeasure::Length(l)) => Some(l),
        _ => None,
    };
    let path = directrix_points_3d(step, id, param(start), param(end))?;
    let (s0, s1) = (length(start), length(end));
    if s0.is_none() && s1.is_none() {
        return Ok(path);
    }
    // Distance along the sampled run (an alignment curve's own
    // stations, else the chord sum).
    let cum = directrix_stations(step, id, &path);
    let total = cum.last().copied().unwrap_or(0.0);
    let s0 = s0.unwrap_or(0.0).clamp(0.0, total);
    let s1 = s1.unwrap_or(total).clamp(0.0, total);
    if s1 <= s0 {
        return Err(GeometryError::BadProfile);
    }
    let point_at = |s: f64| -> [f64; 3] {
        let i = cum.partition_point(|&c| c < s).clamp(1, path.len() - 1);
        let (a, b) = (path[i - 1], path[i]);
        let seg = cum[i] - cum[i - 1];
        let t = if seg > 0.0 {
            (s - cum[i - 1]) / seg
        } else {
            0.0
        };
        [
            a[0] + (b[0] - a[0]) * t,
            a[1] + (b[1] - a[1]) * t,
            a[2] + (b[2] - a[2]) * t,
        ]
    };
    let mut out = vec![point_at(s0)];
    for (i, &c) in cum.iter().enumerate() {
        if c > s0 && c < s1 {
            push_point_3d(&mut out, path[i]);
        }
    }
    push_point_3d(&mut out, point_at(s1));
    Ok(out)
}

fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

/// Cap on `directrix points × profile points` for a directrix sweep
/// (a hostile B-spline directrix times a dense composite profile).
const MAX_SWEEP_SECTION_POINTS: usize = 4_000_000;

/// How the profile +x axis is chosen along a directrix sweep.
enum SweepReference<'a> {
    Fixed([f64; 3]),
    Surface(&'a surfaces::ElementarySurface),
}

fn directrix_swept_area_solid(
    step: &StepFile,
    keyword: &str,
    args: &[Value],
) -> Result<TriMesh, GeometryError> {
    // SweptArea (0).
    let profile_id = args
        .first()
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadProfile)?;
    let areas = profile_areas(step, profile_id)?;
    // Directrix (2), StartParam (3), EndParam (4).
    let directrix_id = args
        .get(2)
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadCoordinates)?;
    let start = curve_measure(args.get(3))?;
    let end = curve_measure(args.get(4))?;
    let mut path = directrix_points_measured(step, directrix_id, start, end)?;
    let same_point = |a: [f64; 3], b: [f64; 3]| {
        let scale = a.iter().chain(b.iter()).fold(1.0f64, |m, c| m.max(c.abs()));
        (a[0] - b[0]).abs() <= 1e-9 * scale
            && (a[1] - b[1]).abs() <= 1e-9 * scale
            && (a[2] - b[2]).abs() <= 1e-9 * scale
    };
    path.dedup_by(|a, b| same_point(*a, *b));
    let closed = path.len() > 2 && same_point(path[0], path[path.len() - 1]);
    if closed {
        path.pop();
    }
    if path.len() < 2 {
        return Err(GeometryError::BadProfile);
    }
    // The reference (5): a direction or a surface.
    let surface;
    let reference = if keyword == "IFCSURFACECURVESWEPTAREASOLID" {
        let sid = args
            .get(5)
            .and_then(Value::as_reference)
            .ok_or(GeometryError::BadCoordinates)?;
        surface = surfaces::ElementarySurface::from_id(step, sid)?;
        SweepReference::Surface(&surface)
    } else {
        let d = direction(step, args.get(5))?
            .and_then(normalise)
            .ok_or(GeometryError::BadCoordinates)?;
        SweepReference::Fixed(d)
    };

    let n_path = path.len();
    let n_seg = if closed { n_path } else { n_path - 1 };
    let mut seg_dirs: Vec<[f64; 3]> = Vec::with_capacity(n_seg);
    for i in 0..n_seg {
        let a = path[i];
        let b = path[(i + 1) % n_path];
        seg_dirs.push(
            normalise([b[0] - a[0], b[1] - a[1], b[2] - a[2]]).ok_or(GeometryError::BadProfile)?,
        );
    }

    let section_points: usize = areas.iter().map(ProfileArea::point_count).sum();
    if section_points.saturating_mul(n_path) > MAX_SWEEP_SECTION_POINTS {
        return Err(GeometryError::BadProfile);
    }

    // Per path point: the outgoing segment direction (the frame's z),
    // the bisector plane normal, and the profile x / y axes.
    struct Section {
        centre: [f64; 3],
        d_out: [f64; 3],
        mitre: [f64; 3],
        x: [f64; 3],
        y: [f64; 3],
    }
    let mut sections: Vec<Section> = Vec::with_capacity(n_path);
    for i in 0..n_path {
        let (d_in, d_out) = if closed {
            (seg_dirs[(i + n_seg - 1) % n_seg], seg_dirs[i % n_seg])
        } else if i == 0 {
            (seg_dirs[0], seg_dirs[0])
        } else if i == n_path - 1 {
            (seg_dirs[n_seg - 1], seg_dirs[n_seg - 1])
        } else {
            (seg_dirs[i - 1], seg_dirs[i])
        };
        let mitre = normalise([d_in[0] + d_out[0], d_in[1] + d_out[1], d_in[2] + d_out[2]])
            .ok_or(GeometryError::BadProfile)?; // a 180° fold has no mitre plane
        if dot_raw(mitre, d_out) <= 1e-9 {
            return Err(GeometryError::BadProfile);
        }
        // Reference direction at this point, projected ⟂ d_out.
        let r = match &reference {
            SweepReference::Fixed(d) => *d,
            SweepReference::Surface(s) => s.normal_at(path[i]).ok_or(GeometryError::BadProfile)?,
        };
        let rd = dot_raw(r, d_out);
        let x = normalise([
            r[0] - rd * d_out[0],
            r[1] - rd * d_out[1],
            r[2] - rd * d_out[2],
        ])
        .ok_or(GeometryError::BadProfile)?; // reference parallel to the tangent
        let y = cross_raw(d_out, x);
        sections.push(Section {
            centre: path[i],
            d_out,
            mitre,
            x,
            y,
        });
    }

    // Emit one closed sweep per profile area (composite profiles are the
    // union of their components), merged.
    let mut mesh = TriMesh::default();
    for area in &areas {
        let n = area.point_count();
        let mut positions: Vec<[f64; 3]> = Vec::with_capacity(n * n_path);
        for s in &sections {
            for ring in area.rings() {
                for &[px, py] in ring {
                    // Profile point in the plane ⟂ d_out …
                    let w = [
                        px * s.x[0] + py * s.y[0],
                        px * s.x[1] + py * s.y[1],
                        px * s.x[2] + py * s.y[2],
                    ];
                    // … projected onto the mitre plane along d_out.
                    let k = -dot_raw(w, s.mitre) / dot_raw(s.d_out, s.mitre);
                    positions.push([
                        s.centre[0] + w[0] + k * s.d_out[0],
                        s.centre[1] + w[1] + k * s.d_out[1],
                        s.centre[2] + w[2] + k * s.d_out[2],
                    ]);
                }
            }
        }
        let mut triangles: Vec<[u32; 3]> = Vec::with_capacity(n * n_seg * 2);
        for si in 0..n_seg {
            let a = (si * n) as u32;
            let b = (((si + 1) % n_path) * n) as u32;
            let mut offset = 0u32;
            for (ri, ring) in area.rings().enumerate() {
                let k = ring.len();
                for i in 0..k {
                    let i_next = offset + ((i + 1) % k) as u32;
                    let i = offset + i as u32;
                    if ri == 0 {
                        triangles.push([a + i, a + i_next, b + i_next]);
                        triangles.push([a + i, b + i_next, b + i]);
                    } else {
                        triangles.push([a + i_next, a + i, b + i]);
                        triangles.push([a + i_next, b + i, b + i_next]);
                    }
                }
                offset += k as u32;
            }
        }
        if !closed {
            let cap = triangulate_profile(area)?;
            let last = ((n_path - 1) * n) as u32;
            for &[a, b, c] in &cap {
                triangles.push([a, c, b]);
                triangles.push([last + a, last + b, last + c]);
            }
        }
        append_mesh(
            &mut mesh,
            TriMesh {
                positions,
                triangles,
            },
        );
    }

    // Position (1): re-places the whole solid.
    if let Some(pos_id) = args.get(1).and_then(Value::as_reference) {
        let xform = axis2_placement_3d(step, pos_id)?;
        mesh.transform(&xform);
    }
    Ok(mesh)
}

// =====================================================================
// Bounded surfaces as representation items
//
// IfcCurveBoundedPlane(BasisSurface : IfcPlane, OuterBoundary : IfcCurve,
//   InnerBoundaries : SET OF IfcCurve) — the plane region inside the
//   outer boundary minus the inner ones. The boundary curves are read
//   in the plane's own coordinate system when they are 2-D (the common
//   authoring), and as 3-D curves lying on the plane otherwise; the
//   sheet is triangulated hole-aware with its normal along the plane's
//   local +z.
// IfcRectangularTrimmedSurface(BasisSurface, U1, V1, U2, V2, Usense,
//   Vsense) — the basis surface restricted to a parameter rectangle.
//   The parameters address the basis surface's own parameterisation
//   (the placement-implied one of the `surfaces` submodule: lengths
//   along the plane's x / y, angles from the local +x axis for the
//   cylinder / sphere / torus — scaled by the model's plane-angle
//   unit — knot values for B-spline patches). `Usense` / `Vsense`
//   FALSE runs a periodic parameter the other way round the axis
//   (UsenseCompatible only fixes the sense to the value order on
//   non-periodic bases); the sheet's normal follows the traversal
//   senses. Sampled-profile bases (revolution / extrusion surfaces)
//   carry no schema parameter and are refused.
// =====================================================================

/// The coordinate count of the first `IfcCartesianPoint` /
/// `IfcCartesianPointList{2,3}D` a curve refers to (`None` if it has
/// none within the nesting bound).
pub(crate) fn curve_dimension(step: &StepFile, id: u64, depth: usize) -> Option<usize> {
    // The search follows every reference; a budget of visits keeps a
    // hostile reference graph (wide, deep, pointless) from being walked
    // path by path.
    let mut budget = MAX_DIMENSION_VISITS;
    curve_dimension_within(step, id, depth, &mut budget)
}

/// Most instances one dimension query may visit.
const MAX_DIMENSION_VISITS: usize = 4096;

fn curve_dimension_within(
    step: &StepFile,
    id: u64,
    depth: usize,
    budget: &mut usize,
) -> Option<usize> {
    if depth >= MAX_CURVE_DEPTH || *budget == 0 {
        return None;
    }
    *budget -= 1;
    let inst = step.get(id)?;
    match inst.keyword.as_str() {
        "IFCCARTESIANPOINT" => inst
            .args
            .first()
            .and_then(Value::as_list)
            .map(<[Value]>::len),
        "IFCCARTESIANPOINTLIST2D" => Some(2),
        "IFCCARTESIANPOINTLIST3D" => Some(3),
        // Lifted out of the plane of their 2-D base / basis curve.
        "IFCGRADIENTCURVE" | "IFCSEGMENTEDREFERENCECURVE" | "IFCOFFSETCURVEBYDISTANCES" => Some(3),
        _ => {
            let mut refs = Vec::new();
            for a in &inst.args {
                a.collect_references(&mut refs);
            }
            refs.into_iter()
                .find_map(|r| curve_dimension_within(step, r, depth + 1, budget))
        }
    }
}

fn curve_bounded_plane(step: &StepFile, args: &[Value]) -> Result<TriMesh, GeometryError> {
    let plane_id = args
        .first()
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadCoordinates)?;
    let plane = step
        .get(plane_id)
        .ok_or(GeometryError::MissingInstance(plane_id))?;
    if plane.keyword != "IFCPLANE" {
        return Err(GeometryError::Unsupported(plane.keyword.clone()));
    }
    let pos_id = plane
        .args
        .first()
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadCoordinates)?;
    let frame = axis2_placement_3d(step, pos_id)?;
    planar_region(step, &frame, args.get(1), args.get(2))
}

/// `IfcAnnotationFillArea(OuterBoundary, InnerBoundaries)`: a planar
/// filled region — 2-D boundaries lie in the xy-plane of the
/// representation, 3-D ones are taken as authored — triangulated
/// hole-aware with its normal along +z.
fn annotation_fill_area(step: &StepFile, args: &[Value]) -> Result<TriMesh, GeometryError> {
    planar_region(step, &Transform::IDENTITY, args.first(), args.get(1))
}

/// A planar region bounded by an outer curve and optional inner
/// curves, in the plane of `frame`.
fn planar_region(
    step: &StepFile,
    frame: &Transform,
    outer: Option<&Value>,
    inner: Option<&Value>,
) -> Result<TriMesh, GeometryError> {
    let outer_id = outer
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadCoordinates)?;
    let inner_ids: Vec<u64> = match inner {
        None | Some(Value::Unset) => Vec::new(),
        Some(v) => v
            .as_list()
            .ok_or(GeometryError::BadCoordinates)?
            .iter()
            .filter_map(Value::as_reference)
            .collect(),
    };
    // A boundary in the plane's 2-D system is lifted through the
    // placement; a 3-D one is taken as authored.
    let ring = |curve_id: u64| -> Result<Vec<[f64; 3]>, GeometryError> {
        let pts = if curve_dimension(step, curve_id, 0) == Some(2) {
            close_ring(curve_points_2d(step, curve_id)?)
                .into_iter()
                .map(|[x, y]| frame.apply([x, y, 0.0]))
                .collect()
        } else {
            let mut pts = curve_points_3d(step, curve_id, 0)?;
            if pts.len() > 1 && dist(pts[0], pts[pts.len() - 1]) <= 1e-9 {
                pts.pop();
            }
            pts
        };
        if pts.len() < 3 {
            return Err(GeometryError::BadProfile);
        }
        Ok(pts)
    };
    let mut positions: Vec<[f64; 3]> = Vec::new();
    let mut add_loop = |pts: Vec<[f64; 3]>| -> Vec<(u32, [f64; 3])> {
        let base = positions.len() as u32;
        positions.extend_from_slice(&pts);
        pts.into_iter()
            .enumerate()
            .map(|(i, p)| (base + i as u32, p))
            .collect()
    };
    let mut outer = add_loop(ring(outer_id)?);
    // Wind the outer loop counter-clockwise about the plane normal.
    let n = newell_normal(&outer.iter().map(|&(_, p)| p).collect::<Vec<_>>());
    if dot_raw(n, frame.cols[2]) < 0.0 {
        outer.reverse();
    }
    let mut holes = Vec::with_capacity(inner_ids.len());
    for id in inner_ids {
        holes.push(add_loop(ring(id)?));
    }
    let mut triangles = Vec::new();
    triangulate_face_3d(&outer, &holes, &mut triangles)?;
    Ok(TriMesh {
        positions,
        triangles,
    })
}

/// `IfcGeometricSet(Elements)`: the meshable members (surfaces) merged.
/// Points and curves have no area; a set of only those is reported by
/// its first curve / point keyword (see [`curve_points`] for curves).
fn geometric_set(step: &StepFile, args: &[Value], depth: usize) -> Result<TriMesh, GeometryError> {
    if depth >= MAX_MAP_DEPTH {
        return Err(GeometryError::Unsupported("IFCGEOMETRICSET".to_string()));
    }
    let elements = args
        .first()
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadCoordinates)?;
    let mut merged = TriMesh::default();
    let mut refused: Option<GeometryError> = None;
    for element in elements {
        let Some(id) = element.as_reference() else {
            continue;
        };
        // Elements : SET OF IfcGeometricSetSelect — points, curves and
        // surfaces only; of those the bounded surfaces mesh. (A set is
        // not a member of a set: nothing here recurses.)
        let Some(member) = step.get(id) else {
            continue;
        };
        if !matches!(
            member.keyword.as_str(),
            "IFCCURVEBOUNDEDPLANE"
                | "IFCCURVEBOUNDEDSURFACE"
                | "IFCRECTANGULARTRIMMEDSURFACE"
                | "IFCSECTIONEDSURFACE"
                | "IFCANNOTATIONFILLAREA"
        ) {
            refused.get_or_insert(GeometryError::Unsupported(member.keyword.clone()));
            continue;
        }
        match tessellate_item_depth(step, id, depth + 1) {
            Ok(mesh) => append_mesh(&mut merged, mesh),
            Err(e @ GeometryError::Unsupported(_)) => {
                refused.get_or_insert(e);
            }
            Err(e) => return Err(e),
        }
    }
    if merged.is_empty() {
        return Err(refused.unwrap_or(GeometryError::BadCoordinates));
    }
    Ok(merged)
}

/// Sample any bounded curve item into a 3-D polyline (a 2-D curve lies
/// in z = 0): polylines, indexed poly-curves, full and trimmed conics,
/// trimmed lines, composite curves, the B-spline family, and the
/// IFC 4.3 alignment curves — composite curves of `IfcCurveSegment`s
/// over lines, circles, clothoids and cosine spirals,
/// `IfcGradientCurve` and `IfcOffsetCurveByDistances`.
pub fn curve_points(step: &StepFile, id: u64) -> Result<Vec<[f64; 3]>, GeometryError> {
    let _session = session::Session::enter(step);
    if alignment::stationed(step, id, 0)?.is_none() && curve_dimension(step, id, 0) == Some(2) {
        return Ok(curve_points_2d(step, id)?
            .into_iter()
            .map(|p| [p[0], p[1], 0.0])
            .collect());
    }
    curve_points_3d(step, id, 0)
}

/// The distance along curve `directrix_id` at each of its samples
/// `path`: true stations for an alignment curve, the chord sum for
/// anything else.
fn directrix_stations(step: &StepFile, directrix_id: u64, path: &[[f64; 3]]) -> Vec<f64> {
    if let Some(stations) = alignment::stations(step, directrix_id, path.len()) {
        return stations;
    }
    let mut cumulative = Vec::with_capacity(path.len());
    let mut total = 0.0;
    cumulative.push(0.0);
    for w in path.windows(2) {
        total += dist(w[0], w[1]);
        cumulative.push(total);
    }
    cumulative
}

/// Cap on the grid cells of one rectangular trimmed surface.
const MAX_TRIMMED_CELLS: usize = 262_144;

fn rectangular_trimmed_surface(step: &StepFile, args: &[Value]) -> Result<TriMesh, GeometryError> {
    let basis_id = args
        .first()
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadCoordinates)?;
    let surface = surfaces::ParamSurface::from_id(step, basis_id)?;
    if !surface.has_schema_parameters() {
        let kw = step
            .get(basis_id)
            .map_or_else(String::new, |i| i.keyword.clone());
        return Err(GeometryError::Unsupported(kw));
    }
    let param = |i: usize| -> Result<f64, GeometryError> {
        match args.get(i) {
            Some(Value::Typed { args, .. }) => args.first().and_then(Value::as_number),
            Some(v) => v.as_number(),
            None => None,
        }
        .filter(|v| v.is_finite())
        .ok_or(GeometryError::BadCoordinate)
    };
    let (mut u1, mut v1, mut u2, mut v2) = (param(1)?, param(2)?, param(3)?, param(4)?);
    let sense = |i: usize| !matches!(args.get(i).and_then(Value::as_enum), Some("F"));
    let (usense, vsense) = (sense(5), sense(6));
    // Angular parameters follow the model's plane-angle unit.
    let angle_scale = session::angle_scale(step);
    let (au, av) = surface.angular();
    if au {
        u1 *= angle_scale;
        u2 *= angle_scale;
    }
    if av {
        v1 *= angle_scale;
        v2 *= angle_scale;
    }
    if u1 == u2 || v1 == v2 {
        return Err(GeometryError::BadProfile);
    }
    // Traversal range: on a periodic parameter the sense picks which
    // way round; on a bounded one the value order does.
    let range = |a: f64, b: f64, forward: bool, period: Option<f64>| -> (f64, f64) {
        match period {
            Some(p) => {
                if forward {
                    let mut b = b;
                    while b <= a {
                        b += p;
                    }
                    (a, b)
                } else {
                    let mut b = b;
                    while b >= a {
                        b -= p;
                    }
                    (a, b)
                }
            }
            None => (a, b),
        }
    };
    let (ua, ub) = range(u1, u2, usense, surface.period_u());
    let (va, vb) = range(v1, v2, vsense, surface.period_v());
    let (step_u, step_v) = surface.step();
    let cells = |a: f64, b: f64, st: Option<f64>| -> usize {
        match st {
            Some(s) if s > 0.0 => (((b - a).abs() / s).ceil() as usize).clamp(1, 4096),
            _ => 1,
        }
    };
    let (nu, nv) = (cells(ua, ub, step_u), cells(va, vb, step_v));
    if nu.saturating_mul(nv) > MAX_TRIMMED_CELLS {
        return Err(GeometryError::BadProfile);
    }
    let mut positions: Vec<[f64; 3]> = Vec::with_capacity((nu + 1) * (nv + 1));
    for i in 0..=nu {
        let u = ua + (ub - ua) * (i as f64) / (nu as f64);
        for j in 0..=nv {
            let v = va + (vb - va) * (j as f64) / (nv as f64);
            positions.push(surface.eval([u, v]));
        }
    }
    // Normal: ∂S/∂u' × ∂S/∂v' with u', v' running as traversed — the
    // grid is laid out in traversal order, so its natural winding
    // already carries both senses.
    let mut triangles: Vec<[u32; 3]> = Vec::with_capacity(nu * nv * 2);
    let idx = |i: usize, j: usize| (i * (nv + 1) + j) as u32;
    for i in 0..nu {
        for j in 0..nv {
            let (a, b, c, d) = (idx(i, j), idx(i + 1, j), idx(i + 1, j + 1), idx(i, j + 1));
            triangles.push([a, b, c]);
            triangles.push([a, c, d]);
        }
    }
    // Drop triangles collapsed onto a pole / seam point.
    triangles.retain(|t| {
        let (p, q, r) = (
            positions[t[0] as usize],
            positions[t[1] as usize],
            positions[t[2] as usize],
        );
        dist(p, q) > 0.0 && dist(q, r) > 0.0 && dist(r, p) > 0.0
    });
    Ok(TriMesh {
        positions,
        triangles,
    })
}

// =====================================================================
// IfcCurveBoundedSurface (BasisSurface, Boundaries, ImplicitOuter)
//
// A region of any supported basis surface bounded by curves given in
// the surface's OWN parameter space: each boundary is an
// IfcBoundaryCurve (IfcOuterBoundaryCurve for the outer one) — an
// IfcCompositeCurveOnSurface whose segments' parent curves are
// IfcPcurve(BasisSurface, ReferenceCurve) records (the 2-D
// ReferenceCurve *is* the curve in (u, v)) or IfcSurfaceCurve records
// (a 3-D Curve3D with its AssociatedGeometry p-curves; the p-curve on
// this basis is used when present, else the 3-D samples are inverted).
// ImplicitOuter TRUE means the basis surface's own parameter extent is
// the outer boundary and every listed curve is a hole. Parameters
// address the basis surface's parameterisation exactly as for
// IfcRectangularTrimmedSurface (angular ones scaled by the model
// plane-angle unit); the sheet is meshed by the parameter-space
// trimmer with its normal along ∂S/∂u × ∂S/∂v.
// =====================================================================

fn curve_bounded_surface(step: &StepFile, args: &[Value]) -> Result<TriMesh, GeometryError> {
    let basis_id = args
        .first()
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadCoordinates)?;
    let surface = surfaces::ParamSurface::from_id(step, basis_id)?;
    if !surface.has_schema_parameters() {
        let kw = step
            .get(basis_id)
            .map_or_else(String::new, |i| i.keyword.clone());
        return Err(GeometryError::Unsupported(kw));
    }
    let boundary_ids: Vec<u64> = args
        .get(1)
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadCoordinates)?
        .iter()
        .filter_map(Value::as_reference)
        .collect();
    let implicit_outer = matches!(args.get(2).and_then(Value::as_enum), Some("T"));
    let angle_scale = session::angle_scale(step);
    let (au, av) = surface.angular();
    let scale = [
        if au { angle_scale } else { 1.0 },
        if av { angle_scale } else { 1.0 },
    ];
    let mut outers: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut holes: Vec<Vec<[f64; 2]>> = Vec::new();
    for bid in boundary_ids {
        let inst = step.get(bid).ok_or(GeometryError::MissingInstance(bid))?;
        let is_outer = inst.keyword == "IFCOUTERBOUNDARYCURVE";
        let pts = curve_on_surface_points(step, bid, basis_id, &surface, scale, 0)?;
        if implicit_outer || !is_outer {
            holes.push(pts);
        } else {
            outers.push(pts);
        }
    }
    let mut implicit: Vec<Vec<[f64; 2]>> = Vec::new();
    // A basis closed in both parameters (a torus) has no boundary of its
    // own: the implicit outer is empty and every listed curve a hole.
    let closed_basis = surface.period_u().is_some() && surface.period_v().is_some();
    let mut outer = if implicit_outer && closed_basis {
        Vec::new()
    } else if implicit_outer {
        // The basis surface's own extent bounds the region; a surface
        // unbounded in a parameter has no implicit outer boundary. A
        // periodic direction is closed by two loops winding around it
        // (one per bounded end, opposite ways) instead of a rectangle
        // whose sides would lie on the seam.
        let (u0, u1) = surface.u_extent().ok_or(GeometryError::BadProfile)?;
        let (v0, v1) = surface.v_extent().ok_or(GeometryError::BadProfile)?;
        let (step_u, step_v) = surface.step();
        let samples = |a: f64, b: f64, st: Option<f64>| -> Vec<f64> {
            let n = match st {
                Some(s) if s > 0.0 => (((b - a).abs() / s).ceil() as usize).clamp(4, 4096),
                _ => 4,
            };
            (0..=n)
                .map(|k| a + (b - a) * (k as f64) / (n as f64))
                .collect()
        };
        match (surface.period_u().is_some(), surface.period_v().is_some()) {
            (false, false) => vec![[u0, v0], [u1, v0], [u1, v1], [u0, v1]],
            (true, false) => {
                let us = samples(u0, u1, step_u);
                let bottom: Vec<[f64; 2]> = us.iter().map(|&u| [u, v0]).collect();
                let top: Vec<[f64; 2]> = us.iter().rev().map(|&u| [u, v1]).collect();
                implicit.push(top);
                bottom
            }
            (false, true) => {
                let vs = samples(v0, v1, step_v);
                let right: Vec<[f64; 2]> = vs.iter().map(|&v| [u1, v]).collect();
                let left: Vec<[f64; 2]> = vs.iter().rev().map(|&v| [u0, v]).collect();
                implicit.push(left);
                right
            }
            (true, true) => unreachable!("closed bases are handled above"),
        }
    } else {
        match outers.len() {
            1 => outers.pop().expect("one outer"),
            // No curve flagged as the outer boundary: a single boundary
            // can only be the outer one.
            0 if holes.len() == 1 => holes.pop().expect("one boundary"),
            _ => return Err(GeometryError::BadProfile),
        }
    };
    // Outer counter-clockwise, holes clockwise (region on the left); a
    // loop that winds around a periodic direction (zero closed area)
    // is left as authored — the trimmer retries the other sense when
    // the region comes out empty.
    let orient = |ring: &mut Vec<[f64; 2]>, ccw: bool| {
        let a = signed_area_2x(ring);
        if a != 0.0 && (a > 0.0) != ccw {
            ring.reverse();
        }
    };
    orient(&mut outer, true);
    for h in &mut holes {
        orient(h, false);
    }
    let whole_domain = implicit_outer && closed_basis;
    let mut loops: Vec<Vec<[f64; 2]>> = Vec::with_capacity(holes.len() + 2);
    if !whole_domain {
        loops.push(outer);
    }
    loops.extend(implicit);
    loops.extend(holes);
    let mut pool = VertexPool::new();
    let mut triangles: Vec<[u32; 3]> = Vec::new();
    trim::tessellate_parameter_face(
        &surface,
        surface.step(),
        basis_id,
        &loops,
        whole_domain,
        &mut pool,
        &mut triangles,
    )?;
    let mut mesh = TriMesh {
        positions: pool.positions,
        triangles,
    };
    // Loop vertices of a boundary that bounds no region (a pole row
    // whose region lies entirely on the other side) stay unreferenced.
    drop_unreferenced_vertices(&mut mesh);
    Ok(mesh)
}

/// Remove vertices no triangle references, re-indexing the rest.
fn drop_unreferenced_vertices(mesh: &mut TriMesh) {
    let mut used = vec![false; mesh.positions.len()];
    for t in &mesh.triangles {
        for &i in t {
            if let Some(u) = used.get_mut(i as usize) {
                *u = true;
            }
        }
    }
    if used.iter().all(|&u| u) {
        return;
    }
    let mut remap: Vec<u32> = vec![u32::MAX; mesh.positions.len()];
    let mut positions: Vec<[f64; 3]> = Vec::with_capacity(mesh.positions.len());
    for (i, &p) in mesh.positions.iter().enumerate() {
        if used[i] {
            remap[i] = positions.len() as u32;
            positions.push(p);
        }
    }
    for t in &mut mesh.triangles {
        for i in t.iter_mut() {
            *i = remap[*i as usize];
        }
    }
    mesh.positions = positions;
}

/// Sample a curve-on-surface into the parameter space of `basis_id`
/// (`scale` converts authored p-curve coordinates to the surface's
/// internal parameters — the plane-angle unit on angular ones).
fn curve_on_surface_points(
    step: &StepFile,
    id: u64,
    basis_id: u64,
    surface: &surfaces::ParamSurface,
    scale: [f64; 2],
    depth: usize,
) -> Result<Vec<[f64; 2]>, GeometryError> {
    if depth >= MAX_CURVE_DEPTH {
        return Err(GeometryError::BadProfile);
    }
    let inst = step.get(id).ok_or(GeometryError::MissingInstance(id))?;
    match inst.keyword.as_str() {
        // IfcPcurve(BasisSurface, ReferenceCurve): the 2-D reference
        // curve in the basis surface's parameter space.
        "IFCPCURVE" => {
            let pc_basis = inst
                .args
                .first()
                .and_then(Value::as_reference)
                .ok_or(GeometryError::BadCoordinates)?;
            if pc_basis != basis_id {
                // Parameters of another surface mean nothing here.
                return Err(GeometryError::Unsupported("IFCPCURVE".to_string()));
            }
            let curve_id = inst
                .args
                .get(1)
                .and_then(Value::as_reference)
                .ok_or(GeometryError::BadCoordinates)?;
            let pts = curve_points_2d_depth(step, curve_id, depth + 1)?;
            Ok(pts
                .into_iter()
                .map(|p| [p[0] * scale[0], p[1] * scale[1]])
                .collect())
        }
        // IfcSurfaceCurve(Curve3D, AssociatedGeometry, MasterRepresentation)
        // and its IfcIntersectionCurve / IfcSeamCurve subtypes.
        "IFCSURFACECURVE" | "IFCINTERSECTIONCURVE" | "IFCSEAMCURVE" => {
            let pcurves = inst.args.get(1).and_then(Value::as_list).unwrap_or(&[]);
            let on_basis = pcurves.iter().filter_map(Value::as_reference).find(|&pid| {
                step.get(pid).is_some_and(|pc| {
                    pc.keyword == "IFCPCURVE"
                        && pc.args.first().and_then(Value::as_reference) == Some(basis_id)
                })
            });
            if let Some(pid) = on_basis {
                return curve_on_surface_points(step, pid, basis_id, surface, scale, depth + 1);
            }
            // No p-curve on this basis: invert the 3-D curve, keeping
            // periodic parameters continuous along the curve.
            let curve_id = inst
                .args
                .first()
                .and_then(Value::as_reference)
                .ok_or(GeometryError::BadCoordinates)?;
            let pts3 = curve_points_3d(step, curve_id, depth + 1)?;
            let (pu, pv) = (surface.period_u(), surface.period_v());
            let mut out: Vec<[f64; 2]> = Vec::with_capacity(pts3.len());
            let mut prev: Option<[f64; 2]> = None;
            for p in pts3 {
                let (mut uv, degenerate) = surface.inverse(p);
                if let Some(q) = prev {
                    let near = |x: f64, reference: f64, period: f64| {
                        let d = x - reference;
                        reference + d - (d / period).round() * period
                    };
                    if degenerate {
                        uv[0] = q[0];
                    } else if let Some(period) = pu {
                        uv[0] = near(uv[0], q[0], period);
                    }
                    if let Some(period) = pv {
                        uv[1] = near(uv[1], q[1], period);
                    }
                }
                out.push(uv);
                prev = Some(uv);
            }
            Ok(out)
        }
        // Composite curves on the surface: concatenate the segments'
        // parent curves, each reversed when SameSense is FALSE.
        "IFCCOMPOSITECURVEONSURFACE"
        | "IFCBOUNDARYCURVE"
        | "IFCOUTERBOUNDARYCURVE"
        | "IFCCOMPOSITECURVE" => {
            let segments = inst
                .args
                .first()
                .and_then(Value::as_list)
                .ok_or(GeometryError::BadProfile)?;
            let mut out: Vec<[f64; 2]> = Vec::new();
            for seg in segments {
                let sid = seg.as_reference().ok_or(GeometryError::BadProfile)?;
                let sinst = step.get(sid).ok_or(GeometryError::MissingInstance(sid))?;
                if sinst.keyword != "IFCCOMPOSITECURVESEGMENT"
                    && sinst.keyword != "IFCREPARAMETRISEDCOMPOSITECURVESEGMENT"
                {
                    return Err(GeometryError::Unsupported(sinst.keyword.clone()));
                }
                let same_sense = match sinst.args.get(1).and_then(Value::as_enum) {
                    Some("T") => true,
                    Some("F") => false,
                    _ => return Err(GeometryError::BadProfile),
                };
                let parent_id = sinst
                    .args
                    .get(2)
                    .and_then(Value::as_reference)
                    .ok_or(GeometryError::BadProfile)?;
                let mut pts =
                    curve_on_surface_points(step, parent_id, basis_id, surface, scale, depth + 1)?;
                if !same_sense {
                    pts.reverse();
                }
                for p in pts {
                    push_point_2d(&mut out, p);
                }
            }
            if out.len() < 2 {
                return Err(GeometryError::BadProfile);
            }
            Ok(out)
        }
        // A bare 2-D curve is read as a curve in parameter space.
        _ if curve_dimension(step, id, depth) == Some(2) => {
            let pts = curve_points_2d_depth(step, id, depth + 1)?;
            Ok(pts
                .into_iter()
                .map(|p| [p[0] * scale[0], p[1] * scale[1]])
                .collect())
        }
        other => Err(GeometryError::Unsupported(other.to_string())),
    }
}

// =====================================================================
// IfcSectionedSolidHorizontal (Directrix, CrossSections,
// CrossSectionPositions) — swept-disk digest §2.
//
// Profiles are placed at stations along a 3-D directrix and lofted.
// Each station is an IfcAxis2PlacementLinear whose Location is an
// IfcPointByDistanceExpression (distance-along + optional lateral /
// vertical offsets; the NoLongitudinalOffsets WHERE rule forbids a
// longitudinal one). The "Horizontal" convention keeps every
// cross-section LEVEL: the profile's local +y maps to global +z and
// its local +x to the horizontal lateral direction ẑ × tangent —
// sections stay upright instead of tilting with the directrix.
// =====================================================================

fn sectioned_solid_horizontal(step: &StepFile, args: &[Value]) -> Result<TriMesh, GeometryError> {
    let directrix_id = args
        .first()
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadCoordinates)?;
    let sections = args
        .get(1)
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadCoordinates)?;
    let stations = args
        .get(2)
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadCoordinates)?;
    // CorrespondingSectionPositions: profiles and positions pair up.
    if sections.len() != stations.len() || sections.len() < 2 {
        return Err(GeometryError::BadProfile);
    }
    let rings_of = |id: u64| -> Result<Vec<Vec<[f64; 2]>>, GeometryError> {
        Ok(profile_area(step, id)?.rings().cloned().collect())
    };
    let station_rings = sectioned_station_rings(step, directrix_id, sections, stations, &rings_of)?;
    let first_id = sections[0]
        .as_reference()
        .ok_or(GeometryError::BadProfile)?;
    let last_id = sections[sections.len() - 1]
        .as_reference()
        .ok_or(GeometryError::BadProfile)?;
    loft_station_rings(
        &station_rings,
        &profile_area(step, first_id)?,
        &profile_area(step, last_id)?,
    )
}

/// Realise the sections of a sectioned solid / surface: profiles
/// (`rings_of` resolves a profile id to its 2-D rings) placed at
/// `IfcAxis2PlacementLinear` stations along the directrix, with a
/// sub-station blended in at every directrix vertex between authored
/// stations, each in its level frame (or the placement's own axes).
/// Returns `[station][ring][vertex]` in 3-D.
fn sectioned_station_rings(
    step: &StepFile,
    directrix_id: u64,
    sections: &[Value],
    stations: &[Value],
    rings_of: &dyn Fn(u64) -> Result<Vec<Vec<[f64; 2]>>, GeometryError>,
) -> Result<Vec<Vec<Vec<[f64; 3]>>>, GeometryError> {
    let path = curve_points_3d(step, directrix_id, 0)?;
    if path.len() < 2 {
        return Err(GeometryError::BadProfile);
    }
    // Distances along the path for the station lookup (an alignment
    // curve's own stations, else the chord sum).
    let cumulative = directrix_stations(step, directrix_id, &path);
    let total = cumulative.last().copied().unwrap_or(0.0);
    // (point, unit tangent) at a distance along the tessellated path,
    // clamped to the ends.
    let point_at = |dist: f64| -> Result<([f64; 3], [f64; 3]), GeometryError> {
        let dist = dist.clamp(0.0, total);
        let seg = match cumulative.iter().rposition(|&c| c <= dist) {
            Some(i) if i + 1 < path.len() => i,
            _ => path.len() - 2,
        };
        let (a, b) = (path[seg], path[seg + 1]);
        let len = (cumulative[seg + 1] - cumulative[seg]).max(1e-300);
        let t = (dist - cumulative[seg]) / len;
        let p = [
            a[0] + t * (b[0] - a[0]),
            a[1] + t * (b[1] - a[1]),
            a[2] + t * (b[2] - a[2]),
        ];
        let tangent =
            normalise([b[0] - a[0], b[1] - a[1], b[2] - a[2]]).ok_or(GeometryError::BadProfile)?;
        Ok((p, tangent))
    };

    // Resolve the authored stations: distance-along, offsets, and the
    // 2-D profile rings.
    struct Station {
        dist: f64,
        off_lat: f64,
        off_vert: f64,
        rings: Vec<Vec<[f64; 2]>>,
        /// Explicit section frame `(x, y)` from the placement's
        /// `Axis` / `RefDirection`, if authored.
        frame: Option<([f64; 3], [f64; 3])>,
    }
    let mut authored: Vec<Station> = Vec::with_capacity(sections.len());
    for (sec, sta) in sections.iter().zip(stations) {
        let profile_id = sec.as_reference().ok_or(GeometryError::BadProfile)?;
        let rings = rings_of(profile_id)?;
        let sta_id = sta.as_reference().ok_or(GeometryError::BadCoordinates)?;
        let (dist, off_lat, off_vert, axes) = linear_placement_station(step, sta_id)?;
        // The loft needs identical ring structure station to station
        // (the SectionsSameType WHERE rule keeps profiles congruent).
        if let Some(prev) = authored.last() {
            if prev.rings.len() != rings.len()
                || prev
                    .rings
                    .iter()
                    .zip(&rings)
                    .any(|(a, b)| a.len() != b.len())
            {
                return Err(GeometryError::BadProfile);
            }
            if dist <= prev.dist {
                return Err(GeometryError::BadProfile);
            }
        }
        // An explicit frame: Z = Axis (else the tangent), X =
        // RefDirection projected ⟂ Z (else the level lateral), Y = Z × X
        // — the IfcBuildAxes derivation on the linear placement.
        let frame = match axes {
            (None, None) => None,
            (axis, refdir) => {
                let (p, tangent) = point_at(dist)?;
                let _ = p;
                let z = axis.and_then(normalise).unwrap_or(tangent);
                let seed = match refdir {
                    Some(r) => r,
                    None => cross_raw([0.0, 0.0, 1.0], tangent),
                };
                let d = dot_raw(seed, z);
                let x = normalise([seed[0] - d * z[0], seed[1] - d * z[1], seed[2] - d * z[2]])
                    .ok_or(GeometryError::BadCoordinates)?;
                Some((x, cross_raw(z, x)))
            }
        };
        authored.push(Station {
            dist,
            off_lat,
            off_vert,
            rings,
            frame,
        });
    }

    // Expand: between consecutive authored stations, insert a
    // sub-station at every directrix vertex strictly between their
    // distances, blending the profile rings and offsets linearly — the
    // loft follows the directrix rather than jumping station to
    // station in a straight line.
    let mut expanded: Vec<Station> = Vec::new();
    for w in 0..(authored.len() - 1) {
        let (lo, hi) = (authored[w].dist, authored[w + 1].dist);
        let blend = |t: f64| -> Station {
            let a = &authored[w];
            let b = &authored[w + 1];
            // Explicit frames blend by rotation (a level station
            // contributes its own level frame).
            let level_frame = |st: &Station| -> Option<([f64; 3], [f64; 3])> {
                let (_, tangent) = point_at(st.dist).ok()?;
                let lateral = normalise(cross_raw([0.0, 0.0, 1.0], tangent))?;
                Some((lateral, [0.0, 0.0, 1.0]))
            };
            let frame = match (a.frame, b.frame) {
                (None, None) => None,
                (fa, fb) => match (fa.or_else(|| level_frame(a)), fb.or_else(|| level_frame(b))) {
                    (Some((xa, ya)), Some((xb, yb))) => {
                        Some((slerp_dir(xa, xb, t), slerp_dir(ya, yb, t)))
                    }
                    _ => None,
                },
            };
            Station {
                dist: lo + t * (hi - lo),
                off_lat: a.off_lat + t * (b.off_lat - a.off_lat),
                off_vert: a.off_vert + t * (b.off_vert - a.off_vert),
                frame,
                rings: a
                    .rings
                    .iter()
                    .zip(&b.rings)
                    .map(|(ra, rb)| {
                        ra.iter()
                            .zip(rb)
                            .map(|(pa, pb)| {
                                [pa[0] + t * (pb[0] - pa[0]), pa[1] + t * (pb[1] - pa[1])]
                            })
                            .collect()
                    })
                    .collect(),
            }
        };
        expanded.push(blend(0.0));
        for &c in &cumulative {
            if c > lo + 1e-12 && c < hi - 1e-12 {
                expanded.push(blend((c - lo) / (hi - lo)));
            }
        }
    }
    {
        let last = authored.last().expect("≥ 2 stations checked above");
        expanded.push(Station {
            dist: last.dist,
            off_lat: last.off_lat,
            off_vert: last.off_vert,
            rings: last.rings.clone(),
            frame: last.frame,
        });
    }

    // Realise each expanded station's rings in 3-D with its level
    // frame.
    let mut station_rings: Vec<Vec<Vec<[f64; 3]>>> = Vec::with_capacity(expanded.len());
    for st in &expanded {
        let (p, tangent) = point_at(st.dist)?;
        // Level frame: lateral = ẑ × tangent (horizontal), up = ẑ —
        // unless the placement authored its own axes.
        let lateral =
            normalise(cross_raw([0.0, 0.0, 1.0], tangent)).ok_or(GeometryError::BadProfile)?; // vertical directrix: no level frame
        let (ex, ey) = st.frame.unwrap_or((lateral, [0.0, 0.0, 1.0]));
        let centre = [
            p[0] + st.off_lat * lateral[0],
            p[1] + st.off_lat * lateral[1],
            p[2] + st.off_lat * lateral[2] + st.off_vert,
        ];
        station_rings.push(
            st.rings
                .iter()
                .map(|ring| {
                    ring.iter()
                        .map(|&[x, y]| {
                            [
                                centre[0] + x * ex[0] + y * ey[0],
                                centre[1] + x * ex[1] + y * ey[1],
                                centre[2] + x * ex[2] + y * ey[2],
                            ]
                        })
                        .collect()
                })
                .collect(),
        );
    }
    Ok(station_rings)
}

/// Rotate unit direction `a` toward `b` by the fraction `t` of the
/// angle between them (about `a × b`); anti-parallel or degenerate
/// inputs fall back to the linear blend.
fn slerp_dir(a: [f64; 3], b: [f64; 3], t: f64) -> [f64; 3] {
    let (Some(a), Some(b)) = (normalise(a), normalise(b)) else {
        return a;
    };
    let axis = cross_raw(a, b);
    let sin = dot_raw(axis, axis).sqrt();
    let cos = dot_raw(a, b).clamp(-1.0, 1.0);
    if sin <= 1e-12 {
        return [
            a[0] + (b[0] - a[0]) * t,
            a[1] + (b[1] - a[1]) * t,
            a[2] + (b[2] - a[2]) * t,
        ];
    }
    rotate_about_axis(a, [0.0; 3], axis, sin.atan2(cos) * t)
}

/// Stitch a run of realised section rings into a closed loft: walls
/// between consecutive stations ring by ring (hole walls wound inward),
/// the first section's cap facing backward and the last one's forward.
///
/// `station_rings[s][r]` is ring `r` (outer first, then holes — the
/// [`ProfileArea::rings`] order, so `first_cap` / `last_cap`
/// triangulations index the concatenated rings directly) of station
/// `s`; every station must share the ring structure.
fn loft_station_rings(
    station_rings: &[Vec<Vec<[f64; 3]>>],
    first_cap: &ProfileArea,
    last_cap: &ProfileArea,
) -> Result<TriMesh, GeometryError> {
    if station_rings.len() < 2 {
        return Err(GeometryError::BadProfile);
    }
    let ring_lens: Vec<usize> = station_rings[0].iter().map(Vec::len).collect();
    if station_rings.iter().any(|rings| {
        rings.len() != ring_lens.len() || rings.iter().zip(&ring_lens).any(|(r, &k)| r.len() != k)
    }) {
        return Err(GeometryError::BadProfile);
    }
    // Vertex layout: per station, the concatenated rings.
    let per_station: usize = ring_lens.iter().sum();
    let mut positions: Vec<[f64; 3]> = Vec::with_capacity(per_station * station_rings.len());
    for rings in station_rings {
        for ring in rings {
            positions.extend_from_slice(ring);
        }
    }

    let mut triangles: Vec<[u32; 3]> = Vec::new();
    // Walls between consecutive stations, ring by ring (hole walls
    // wound inward). Rings are CCW about the loft axis.
    for s in 0..(station_rings.len() - 1) {
        let a0 = (s * per_station) as u32;
        let b0 = ((s + 1) * per_station) as u32;
        let mut offset = 0u32;
        for (ri, &k) in ring_lens.iter().enumerate() {
            for i in 0..k {
                let i1 = ((i + 1) % k) as u32;
                let i = i as u32;
                let (a, b) = (a0 + offset, b0 + offset);
                if ri == 0 {
                    triangles.push([a + i, a + i1, b + i1]);
                    triangles.push([a + i, b + i1, b + i]);
                } else {
                    triangles.push([a + i, b + i1, a + i1]);
                    triangles.push([a + i, b + i, b + i1]);
                }
            }
            offset += k as u32;
        }
    }
    // End caps: the first station's profile triangulation reversed
    // (faces backward), the last station's forward.
    let cap = triangulate_profile(first_cap)?;
    if cap.iter().flatten().any(|&i| i as usize >= per_station) {
        return Err(GeometryError::BadProfile);
    }
    for &[a, b, c] in &cap {
        triangles.push([a, c, b]);
    }
    let cap = triangulate_profile(last_cap)?;
    if cap.iter().flatten().any(|&i| i as usize >= per_station) {
        return Err(GeometryError::BadProfile);
    }
    let base = ((station_rings.len() - 1) * per_station) as u32;
    for &[a, b, c] in &cap {
        triangles.push([base + a, base + b, base + c]);
    }

    Ok(TriMesh {
        positions,
        triangles,
    })
}

// =====================================================================
// IfcSectionedSurface (Directrix, CrossSectionPositions, CrossSections)
//
// The IFC 4.3 surface counterpart of the sectioned solid: open
// (CURVE-typed) profiles placed at IfcAxis2PlacementLinear stations
// along a 3-D directrix and lofted into a sheet — no caps, and no
// station offsets (WHERE NoOffsets). Sections stand in the same level
// frame as the horizontal solid's unless a placement authors its own
// Axis / RefDirection; a closed profile lofts into an open-ended tube.
// =====================================================================

fn sectioned_surface(step: &StepFile, args: &[Value]) -> Result<TriMesh, GeometryError> {
    let directrix_id = args
        .first()
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadCoordinates)?;
    // Note the attribute order: positions before sections.
    let stations = args
        .get(1)
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadCoordinates)?;
    let sections = args
        .get(2)
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadCoordinates)?;
    if sections.len() != stations.len() || sections.len() < 2 {
        return Err(GeometryError::BadProfile);
    }
    // The sampled profiles must agree on open / closed.
    let closed_profile = core::cell::Cell::new(None::<bool>);
    let mismatch = core::cell::Cell::new(false);
    let rings_of = |id: u64| -> Result<Vec<Vec<[f64; 2]>>, GeometryError> {
        let (pts, closed) = surfaces::profile_curve(step, id)?;
        match closed_profile.get() {
            None => closed_profile.set(Some(closed)),
            Some(c) if c != closed => mismatch.set(true),
            _ => {}
        }
        Ok(vec![pts])
    };
    let station_rings = sectioned_station_rings(step, directrix_id, sections, stations, &rings_of)?;
    if mismatch.get() {
        return Err(GeometryError::BadProfile);
    }
    // Offsets are forbidden on a sectioned surface (NoOffsets): the
    // station reader folds them into the ring positions, so check the
    // placements directly.
    for sta in stations {
        let sta_id = sta.as_reference().ok_or(GeometryError::BadCoordinates)?;
        let (_, off_lat, off_vert, _) = linear_placement_station(step, sta_id)?;
        if off_lat != 0.0 || off_vert != 0.0 {
            return Err(GeometryError::BadProfile);
        }
    }
    loft_station_strips(&station_rings, closed_profile.get().unwrap_or(false))
}

/// Stitch a run of realised section polylines into an open sheet:
/// quads between consecutive stations, no caps. `closed` joins each
/// polyline's last vertex back to its first (a tube).
fn loft_station_strips(
    station_rings: &[Vec<Vec<[f64; 3]>>],
    closed: bool,
) -> Result<TriMesh, GeometryError> {
    if station_rings.len() < 2 || station_rings.iter().any(|r| r.len() != 1) {
        return Err(GeometryError::BadProfile);
    }
    let k = station_rings[0][0].len();
    if k < 2 || station_rings.iter().any(|r| r[0].len() != k) {
        return Err(GeometryError::BadProfile);
    }
    let mut positions: Vec<[f64; 3]> = Vec::with_capacity(k * station_rings.len());
    for rings in station_rings {
        positions.extend_from_slice(&rings[0]);
    }
    let mut triangles: Vec<[u32; 3]> = Vec::new();
    let segments = if closed { k } else { k - 1 };
    for s in 0..(station_rings.len() - 1) {
        let a = (s * k) as u32;
        let b = ((s + 1) * k) as u32;
        for i in 0..segments {
            let i1 = ((i + 1) % k) as u32;
            let i = i as u32;
            triangles.push([a + i, a + i1, b + i1]);
            triangles.push([a + i, b + i1, b + i]);
        }
    }
    Ok(TriMesh {
        positions,
        triangles,
    })
}

// =====================================================================
// IfcSectionedSpine (SpineCurve, CrossSections, CrossSectionPositions)
//
// EXPRESS (IFC 2x3 / 4 / 4.3 alike): a composite spine curve, ≥ 2
// profiles, and one IfcAxis2Placement3D per profile; WHERE
// CorrespondingSectionPositions (equal counts), ConsistentProfileTypes,
// SpineCurveDim (3-D spine). Each profile is placed by its own
// placement (profile xy-plane → placement frame) and consecutive
// sections are lofted. To follow a curved spine between two authored
// placements, a sub-section is inserted at every spine vertex strictly
// between the placements' stations (their origins projected onto the
// sampled spine), blending the profile rings, the placement offset
// from the spine and the frame axes linearly — the same expansion the
// IFC 4.3 sectioned solid uses for its distance-along stations.
// =====================================================================

fn sectioned_spine(step: &StepFile, args: &[Value]) -> Result<TriMesh, GeometryError> {
    let spine_id = args
        .first()
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadCoordinates)?;
    let sections = args
        .get(1)
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadProfile)?;
    let placements = args
        .get(2)
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadCoordinates)?;
    if sections.len() != placements.len() || sections.len() < 2 {
        return Err(GeometryError::BadProfile);
    }
    let spine = curve_points_3d(step, spine_id, 0)?;
    if spine.len() < 2 {
        return Err(GeometryError::BadProfile);
    }
    let mut cumulative: Vec<f64> = Vec::with_capacity(spine.len());
    let mut total = 0.0;
    cumulative.push(0.0);
    for w in spine.windows(2) {
        total += dist(w[0], w[1]);
        cumulative.push(total);
    }
    // Nearest spine point to `p`: (distance-along, point).
    let project = |p: [f64; 3]| -> (f64, [f64; 3]) {
        let mut best = (f64::INFINITY, 0.0, spine[0]);
        for (i, w) in spine.windows(2).enumerate() {
            let d = [w[1][0] - w[0][0], w[1][1] - w[0][1], w[1][2] - w[0][2]];
            let len2 = dot_raw(d, d);
            let f = if len2 > 0.0 {
                (dot_raw([p[0] - w[0][0], p[1] - w[0][1], p[2] - w[0][2]], d) / len2)
                    .clamp(0.0, 1.0)
            } else {
                0.0
            };
            let q = [w[0][0] + d[0] * f, w[0][1] + d[1] * f, w[0][2] + d[2] * f];
            let dd = dist(p, q);
            if dd < best.0 {
                best = (
                    dd,
                    cumulative[i] + (cumulative[i + 1] - cumulative[i]) * f,
                    q,
                );
            }
        }
        (best.1, best.2)
    };
    let point_at = |s: f64| -> [f64; 3] {
        let i = cumulative
            .partition_point(|&c| c < s)
            .clamp(1, spine.len() - 1);
        let (a, b) = (spine[i - 1], spine[i]);
        let seg = cumulative[i] - cumulative[i - 1];
        let t = if seg > 0.0 {
            (s - cumulative[i - 1]) / seg
        } else {
            0.0
        };
        [
            a[0] + (b[0] - a[0]) * t,
            a[1] + (b[1] - a[1]) * t,
            a[2] + (b[2] - a[2]) * t,
        ]
    };

    struct Station {
        dist: f64,
        offset: [f64; 3],
        x: [f64; 3],
        z: [f64; 3],
        rings: Vec<Vec<[f64; 2]>>,
    }
    let mut authored: Vec<Station> = Vec::with_capacity(sections.len());
    let mut first_area: Option<ProfileArea> = None;
    let mut last_area: Option<ProfileArea> = None;
    for (si, (sec, pl)) in sections.iter().zip(placements).enumerate() {
        let profile_id = sec.as_reference().ok_or(GeometryError::BadProfile)?;
        let area = profile_area(step, profile_id)?;
        let pl_id = pl.as_reference().ok_or(GeometryError::BadCoordinates)?;
        let frame = axis2_placement_3d(step, pl_id)?;
        let (dist_along, on_spine) = project(frame.translation);
        let rings: Vec<Vec<[f64; 2]>> = area.rings().cloned().collect();
        if let Some(prev) = authored.last()
            && (prev.rings.len() != rings.len()
                || prev
                    .rings
                    .iter()
                    .zip(&rings)
                    .any(|(a, b)| a.len() != b.len())
                || dist_along <= prev.dist)
        {
            return Err(GeometryError::BadProfile);
        }
        authored.push(Station {
            dist: dist_along,
            offset: [
                frame.translation[0] - on_spine[0],
                frame.translation[1] - on_spine[1],
                frame.translation[2] - on_spine[2],
            ],
            x: frame.cols[0],
            z: frame.cols[2],
            rings,
        });
        if si == 0 {
            first_area = Some(area);
        } else {
            last_area = Some(area);
        }
    }
    let section_points: usize = authored[0].rings.iter().map(Vec::len).sum();
    if section_points.saturating_mul(spine.len() + authored.len()) > MAX_SWEEP_SECTION_POINTS {
        return Err(GeometryError::BadProfile);
    }

    // Expand with sub-stations at the spine vertices between authored
    // stations.
    let lerp3 = |a: [f64; 3], b: [f64; 3], t: f64| {
        [
            a[0] + (b[0] - a[0]) * t,
            a[1] + (b[1] - a[1]) * t,
            a[2] + (b[2] - a[2]) * t,
        ]
    };
    let mut expanded: Vec<Station> = Vec::new();
    for w in 0..(authored.len() - 1) {
        let (a, b) = (&authored[w], &authored[w + 1]);
        let blend = |t: f64| -> Station {
            Station {
                dist: a.dist + t * (b.dist - a.dist),
                offset: lerp3(a.offset, b.offset, t),
                x: slerp_dir(a.x, b.x, t),
                z: slerp_dir(a.z, b.z, t),
                rings: a
                    .rings
                    .iter()
                    .zip(&b.rings)
                    .map(|(ra, rb)| {
                        ra.iter()
                            .zip(rb)
                            .map(|(pa, pb)| {
                                [pa[0] + t * (pb[0] - pa[0]), pa[1] + t * (pb[1] - pa[1])]
                            })
                            .collect()
                    })
                    .collect(),
            }
        };
        expanded.push(blend(0.0));
        for &c in &cumulative {
            if c > a.dist + 1e-12 && c < b.dist - 1e-12 {
                expanded.push(blend((c - a.dist) / (b.dist - a.dist)));
            }
        }
    }
    {
        let last = authored.last().expect("≥ 2 stations checked above");
        expanded.push(Station {
            dist: last.dist,
            offset: last.offset,
            x: last.x,
            z: last.z,
            rings: last.rings.clone(),
        });
    }

    // Realise the rings: origin = spine point + blended offset, axes
    // re-orthonormalised from the blended z / x (IfcBuildAxes).
    let mut station_rings: Vec<Vec<Vec<[f64; 3]>>> = Vec::with_capacity(expanded.len());
    for st in &expanded {
        let p = point_at(st.dist);
        let origin = [
            p[0] + st.offset[0],
            p[1] + st.offset[1],
            p[2] + st.offset[2],
        ];
        let [x, y, _z] = build_axes(normalise(st.z), normalise(st.x));
        station_rings.push(
            st.rings
                .iter()
                .map(|ring| {
                    ring.iter()
                        .map(|&[px, py]| {
                            [
                                origin[0] + px * x[0] + py * y[0],
                                origin[1] + px * x[1] + py * y[1],
                                origin[2] + px * x[2] + py * y[2],
                            ]
                        })
                        .collect()
                })
                .collect(),
        );
    }
    loft_station_rings(
        &station_rings,
        &first_area.ok_or(GeometryError::BadProfile)?,
        &last_area.ok_or(GeometryError::BadProfile)?,
    )
}

/// Resolve an `IfcAxis2PlacementLinear` station to `(distance-along,
/// lateral offset, vertical offset)`.
///
/// The placement's `Location` must be an `IfcPointByDistanceExpression`
/// (`DistanceAlong`, `OffsetLateral`, `OffsetVertical`,
/// `OffsetLongitudinal`, `BasisCurve`); a longitudinal offset violates
/// the `NoLongitudinalOffsets` WHERE rule. The fourth element carries
/// the placement's optional explicit `(Axis, RefDirection)`.
#[allow(clippy::type_complexity)]
fn linear_placement_station(
    step: &StepFile,
    id: u64,
) -> Result<(f64, f64, f64, (Option<[f64; 3]>, Option<[f64; 3]>)), GeometryError> {
    let inst = step.get(id).ok_or(GeometryError::MissingInstance(id))?;
    if inst.keyword != "IFCAXIS2PLACEMENTLINEAR" {
        return Err(GeometryError::Unsupported(inst.keyword.clone()));
    }
    // (Location, Axis, RefDirection).
    let axes = (
        direction(step, inst.args.get(1))?,
        direction(step, inst.args.get(2))?,
    );
    let loc_id = inst
        .args
        .first()
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadCoordinates)?;
    let loc = step
        .get(loc_id)
        .ok_or(GeometryError::MissingInstance(loc_id))?;
    if loc.keyword != "IFCPOINTBYDISTANCEEXPRESSION" {
        return Err(GeometryError::Unsupported(loc.keyword.clone()));
    }
    // DistanceAlong : IfcCurveMeasureSelect — a length measure (typed
    // or bare real); a parameter value needs the basis curve's own
    // parameterisation and is unsupported here.
    let dist = match loc.args.first() {
        Some(v @ (Value::Real(_) | Value::Integer(_))) => v.as_number(),
        Some(Value::Typed { keyword, args })
            if keyword == "IFCNONNEGATIVELENGTHMEASURE" || keyword == "IFCLENGTHMEASURE" =>
        {
            args.first().and_then(Value::as_number)
        }
        Some(Value::Typed { keyword, .. }) if keyword == "IFCPARAMETERVALUE" => {
            return Err(GeometryError::Unsupported(
                "IFCPOINTBYDISTANCEEXPRESSION(IFCPARAMETERVALUE)".to_string(),
            ));
        }
        _ => None,
    }
    .ok_or(GeometryError::BadCoordinate)?;
    let opt_num = |i: usize| -> Result<f64, GeometryError> {
        match loc.args.get(i) {
            None | Some(Value::Unset) => Ok(0.0),
            Some(v) => v.as_number().ok_or(GeometryError::BadCoordinate),
        }
    };
    let off_lat = opt_num(1)?;
    let off_vert = opt_num(2)?;
    // OffsetLongitudinal (index 3) must be absent per the WHERE rule.
    if loc.args.get(3).is_some_and(|v| !v.is_unset()) {
        return Err(GeometryError::BadProfile);
    }
    Ok((dist, off_lat, off_vert, axes))
}

/// Replace every corner of a polyline with a circular arc of radius
/// `radius` tangent to both adjacent segments (a closed polyline has a
/// corner at every vertex, an open one at its interior vertices). The
/// tangent points sit `radius · tan(θ/2)` from the corner along each
/// segment (θ the turning angle); where that would overrun half of an
/// adjacent segment the radius is reduced for that corner so the arcs
/// never overlap. Arcs are sampled at the circle density.
fn fillet_polyline(path: &[[f64; 3]], closed: bool, radius: f64) -> Vec<[f64; 3]> {
    let n = path.len();
    let seg_len = |i: usize| dist(path[i], path[(i + 1) % n]);
    let mut out: Vec<[f64; 3]> = Vec::with_capacity(n * 4);
    let corners = if closed { 0..n } else { 1..n.saturating_sub(1) };
    if !closed {
        out.push(path[0]);
    }
    for i in corners {
        let prev = path[(i + n - 1) % n];
        let p = path[i];
        let next = path[(i + 1) % n];
        let (Some(d_in), Some(d_out)) = (
            normalise([p[0] - prev[0], p[1] - prev[1], p[2] - prev[2]]),
            normalise([next[0] - p[0], next[1] - p[1], next[2] - p[2]]),
        ) else {
            out.push(p);
            continue;
        };
        let cos_t = dot_raw(d_in, d_out).clamp(-1.0, 1.0);
        let theta = cos_t.acos();
        let axis = cross_raw(d_in, d_out);
        let Some(axis) = normalise(axis) else {
            out.push(p); // straight through (or a hairpin): no arc
            continue;
        };
        if !(1e-9..=core::f64::consts::PI - 1e-9).contains(&theta) {
            out.push(p);
            continue;
        }
        // Tangent distance, limited to half of each adjacent segment.
        let half_in = 0.5 * seg_len((i + n - 1) % n);
        let half_out = 0.5 * seg_len(i);
        let t = (radius * (theta / 2.0).tan()).min(half_in).min(half_out);
        let r = t / (theta / 2.0).tan();
        if r <= 0.0 || !r.is_finite() {
            out.push(p);
            continue;
        }
        let start = [p[0] - t * d_in[0], p[1] - t * d_in[1], p[2] - t * d_in[2]];
        // Centre: from the start point, perpendicular to d_in within
        // the bend plane, on the inside of the turn.
        let inward = cross_raw(axis, d_in);
        let centre = [
            start[0] + r * inward[0],
            start[1] + r * inward[1],
            start[2] + r * inward[2],
        ];
        let u = [-inward[0], -inward[1], -inward[2]]; // centre → start
        let w = cross_raw(axis, u); // = d_in
        let k = ((theta / (2.0 * core::f64::consts::PI / CIRCLE_SEGMENTS as f64)).ceil() as usize)
            .max(2);
        for j in 0..=k {
            let phi = theta * (j as f64) / (k as f64);
            let (c, s) = (phi.cos(), phi.sin());
            out.push([
                centre[0] + r * (c * u[0] + s * w[0]),
                centre[1] + r * (c * u[1] + s * w[1]),
                centre[2] + r * (c * u[2] + s * w[2]),
            ]);
        }
    }
    if !closed {
        out.push(path[n - 1]);
    }
    out
}

/// Evaluate a swept-disk directrix into a 3-D point run. `start` /
/// `end` trim parameters are honoured for a full-conic directrix
/// (their unit is the model plane-angle unit); a bounded directrix
/// must not carry them here (surfaced as unsupported when it does).
fn directrix_points_3d(
    step: &StepFile,
    id: u64,
    start: Option<f64>,
    end: Option<f64>,
) -> Result<Vec<[f64; 3]>, GeometryError> {
    let inst = step.get(id).ok_or(GeometryError::MissingInstance(id))?;
    if inst.keyword == "IFCCIRCLE" {
        // Full circle, or an arc when both trim parameters are given.
        let conic = conic_3d(step, &inst.keyword, &inst.args)?;
        let two_pi = 2.0 * core::f64::consts::PI;
        let (u1, sweep) = match (start, end) {
            (Some(s), Some(e)) => {
                let scale = session::angle_scale(step);
                let (s, e) = (s * scale, e * scale);
                let mut d = (e - s).rem_euclid(two_pi);
                if d < 1e-12 {
                    d = two_pi;
                }
                (s, d)
            }
            _ => (0.0, two_pi),
        };
        let segments = ((CIRCLE_SEGMENTS as f64 * sweep / two_pi).ceil() as usize).max(2);
        return Ok((0..=segments)
            .map(|i| conic.point_at(u1 + sweep * (i as f64) / (segments as f64)))
            .collect());
    }
    if matches!(
        inst.keyword.as_str(),
        "IFCBSPLINECURVEWITHKNOTS"
            | "IFCRATIONALBSPLINECURVEWITHKNOTS"
            | "IFCBEZIERCURVE"
            | "IFCRATIONALBEZIERCURVE"
    ) {
        // A B-spline directrix carries its own knot parameterisation:
        // the trim parameters select a sub-range of the domain.
        let curve = bspline::BSplineCurve::from_instance(step, &inst.keyword, &inst.args)?;
        let (d0, d1) = curve.domain();
        let (t0, t1) = (start.unwrap_or(d0), end.unwrap_or(d1));
        let mut out: Vec<[f64; 3]> = Vec::new();
        for p in curve.sample_range(t0, t1) {
            push_point_3d(&mut out, p);
        }
        return Ok(out);
    }
    if start.is_some() || end.is_some() {
        // Parameter-trimming any other non-conic directrix needs that
        // curve's own parameterisation — not modelled in this slice.
        return Err(GeometryError::Unsupported(format!(
            "{}(StartParam/EndParam)",
            inst.keyword
        )));
    }
    curve_points_3d(step, id, 0)
}

/// A 3-D conic: placement frame + semi-axes (`a == b` for a circle).
struct Conic3D {
    origin: [f64; 3],
    x_axis: [f64; 3],
    y_axis: [f64; 3],
    a: f64,
    b: f64,
}

impl Conic3D {
    fn point_at(&self, u: f64) -> [f64; 3] {
        let (c, s) = (u.cos(), u.sin());
        [
            self.origin[0] + self.a * c * self.x_axis[0] + self.b * s * self.y_axis[0],
            self.origin[1] + self.a * c * self.x_axis[1] + self.b * s * self.y_axis[1],
            self.origin[2] + self.a * c * self.x_axis[2] + self.b * s * self.y_axis[2],
        ]
    }

    fn param_of(&self, p: [f64; 3]) -> f64 {
        let d = [
            p[0] - self.origin[0],
            p[1] - self.origin[1],
            p[2] - self.origin[2],
        ];
        (dot_raw(d, self.y_axis) / self.b).atan2(dot_raw(d, self.x_axis) / self.a)
    }
}

/// Resolve an `IfcCircle` / `IfcEllipse` with a 3-D placement.
fn conic_3d(step: &StepFile, keyword: &str, args: &[Value]) -> Result<Conic3D, GeometryError> {
    let pos_id = args
        .first()
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadProfile)?;
    let frame = axis2_placement_3d(step, pos_id)?;
    let (a, b) = if keyword == "IFCCIRCLE" {
        let r = args
            .get(1)
            .and_then(Value::as_number)
            .ok_or(GeometryError::BadProfile)?;
        (r, r)
    } else {
        let a = args
            .get(1)
            .and_then(Value::as_number)
            .ok_or(GeometryError::BadProfile)?;
        let b = args
            .get(2)
            .and_then(Value::as_number)
            .ok_or(GeometryError::BadProfile)?;
        (a, b)
    };
    if a <= 0.0 || b <= 0.0 {
        return Err(GeometryError::BadProfile);
    }
    Ok(Conic3D {
        origin: frame.translation,
        x_axis: frame.cols[0],
        y_axis: frame.cols[1],
        a,
        b,
    })
}

/// Resolve a bounded 3-D curve to a point run: `IfcPolyline`,
/// `IfcIndexedPolyCurve` over an `IfcCartesianPointList3D` (line and
/// three-point-arc segments), `IfcTrimmedCurve` over a 3-D conic, and
/// `IfcCompositeCurve` chains of the above.
fn curve_points_3d(step: &StepFile, id: u64, depth: usize) -> Result<Vec<[f64; 3]>, GeometryError> {
    if depth >= MAX_CURVE_DEPTH {
        return Err(GeometryError::BadProfile);
    }
    let inst = step.get(id).ok_or(GeometryError::MissingInstance(id))?;
    if let Some(run) = alignment::stationed(step, id, depth)? {
        return Ok(run.points);
    }
    match inst.keyword.as_str() {
        "IFCPOLYLINE" => {
            let points = inst
                .args
                .first()
                .and_then(Value::as_list)
                .ok_or(GeometryError::BadProfile)?;
            let mut out = Vec::with_capacity(points.len());
            for p in points {
                out.push(cartesian_point(step, Some(p))?);
            }
            Ok(out)
        }
        "IFCCIRCLE" | "IFCELLIPSE" => {
            let conic = conic_3d(step, &inst.keyword, &inst.args)?;
            let two_pi = 2.0 * core::f64::consts::PI;
            Ok((0..=CIRCLE_SEGMENTS)
                .map(|i| conic.point_at(two_pi * (i as f64) / (CIRCLE_SEGMENTS as f64)))
                .collect())
        }
        "IFCTRIMMEDCURVE" => trimmed_curve_points_3d(step, &inst.args),
        "IFCBSPLINECURVEWITHKNOTS"
        | "IFCRATIONALBSPLINECURVEWITHKNOTS"
        | "IFCBEZIERCURVE"
        | "IFCRATIONALBEZIERCURVE" => {
            let curve = bspline::BSplineCurve::from_instance(step, &inst.keyword, &inst.args)?;
            let mut out: Vec<[f64; 3]> = Vec::new();
            for p in curve.sample() {
                push_point_3d(&mut out, p);
            }
            Ok(out)
        }
        "IFCCOMPOSITECURVE" => {
            let segments = inst
                .args
                .first()
                .and_then(Value::as_list)
                .ok_or(GeometryError::BadProfile)?;
            let mut out: Vec<[f64; 3]> = Vec::new();
            for seg in segments {
                let sid = seg.as_reference().ok_or(GeometryError::BadProfile)?;
                let sinst = step.get(sid).ok_or(GeometryError::MissingInstance(sid))?;
                if sinst.keyword != "IFCCOMPOSITECURVESEGMENT"
                    && sinst.keyword != "IFCREPARAMETRISEDCOMPOSITECURVESEGMENT"
                {
                    return Err(GeometryError::Unsupported(sinst.keyword.clone()));
                }
                let same_sense = match sinst.args.get(1).and_then(Value::as_enum) {
                    Some("T") => true,
                    Some("F") => false,
                    _ => return Err(GeometryError::BadProfile),
                };
                let parent_id = sinst
                    .args
                    .get(2)
                    .and_then(Value::as_reference)
                    .ok_or(GeometryError::BadProfile)?;
                let mut pts = curve_points_3d(step, parent_id, depth + 1)?;
                if !same_sense {
                    pts.reverse();
                }
                for p in pts {
                    push_point_3d(&mut out, p);
                }
            }
            if out.len() < 2 {
                return Err(GeometryError::BadProfile);
            }
            Ok(out)
        }
        "IFCINDEXEDPOLYCURVE" => {
            let points_id = inst
                .args
                .first()
                .and_then(Value::as_reference)
                .ok_or(GeometryError::BadProfile)?;
            let pts = cartesian_point_list_3d_rows(step, points_id)?;
            let resolve = |v: &Value| -> Result<[f64; 3], GeometryError> {
                let raw = v.as_integer().ok_or(GeometryError::IndexOutOfRange)?;
                if raw < 1 || raw as usize > pts.len() {
                    return Err(GeometryError::IndexOutOfRange);
                }
                Ok(pts[(raw - 1) as usize])
            };
            match inst.args.get(1) {
                None | Some(Value::Unset) => Ok(pts),
                Some(Value::List(segments)) => {
                    let mut out: Vec<[f64; 3]> = Vec::new();
                    for seg in segments {
                        let (kw, sargs) = seg.as_typed().ok_or(GeometryError::BadProfile)?;
                        let idxs = sargs
                            .first()
                            .and_then(Value::as_list)
                            .ok_or(GeometryError::BadProfile)?;
                        match kw {
                            "IFCLINEINDEX" => {
                                for v in idxs {
                                    push_point_3d(&mut out, resolve(v)?);
                                }
                            }
                            "IFCARCINDEX" => {
                                if idxs.len() != 3 {
                                    return Err(GeometryError::BadProfile);
                                }
                                let a = resolve(&idxs[0])?;
                                let b = resolve(&idxs[1])?;
                                let c = resolve(&idxs[2])?;
                                for p in three_point_arc_3d(a, b, c)? {
                                    push_point_3d(&mut out, p);
                                }
                            }
                            other => {
                                return Err(GeometryError::Unsupported(other.to_string()));
                            }
                        }
                    }
                    Ok(out)
                }
                Some(_) => Err(GeometryError::BadProfile),
            }
        }
        other => Err(GeometryError::Unsupported(other.to_string())),
    }
}

/// Append `p` to a 3-D point run, skipping coincident repeats.
fn push_point_3d(out: &mut Vec<[f64; 3]>, p: [f64; 3]) {
    if let Some(last) = out.last() {
        let scale = last.iter().fold(1.0f64, |m, c| m.max(c.abs()));
        if (last[0] - p[0]).abs() <= 1e-9 * scale
            && (last[1] - p[1]).abs() <= 1e-9 * scale
            && (last[2] - p[2]).abs() <= 1e-9 * scale
        {
            return;
        }
    }
    out.push(p);
}

/// `IfcTrimmedCurve` over a 3-D conic basis (the swept-disk directrix
/// case). Cartesian trims are inverted through the conic frame,
/// parameter trims scaled by the model plane-angle unit;
/// `SenseAgreement` / `MasterRepresentation` as in the 2-D evaluator.
fn trimmed_curve_points_3d(
    step: &StepFile,
    args: &[Value],
) -> Result<Vec<[f64; 3]>, GeometryError> {
    let basis_id = args
        .first()
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadProfile)?;
    let basis = step
        .get(basis_id)
        .ok_or(GeometryError::MissingInstance(basis_id))?;
    if basis.keyword == "IFCLINE" {
        // IfcLine(Pnt, Dir : IfcVector(Orientation, Magnitude)): the
        // point at parameter u is Pnt + u · Magnitude · Orientation.
        let origin = cartesian_point(step, basis.args.first())?;
        let vector = basis
            .args
            .get(1)
            .and_then(|v| step.resolve(v))
            .ok_or(GeometryError::BadProfile)?;
        let unit = direction(step, vector.args.first())?
            .and_then(normalise)
            .ok_or(GeometryError::BadProfile)?;
        let magnitude = vector
            .args
            .get(1)
            .and_then(Value::as_number)
            .filter(|m| *m > 0.0)
            .ok_or(GeometryError::BadProfile)?;
        let master = args
            .get(4)
            .and_then(Value::as_enum)
            .unwrap_or("UNSPECIFIED");
        let end = |trim: &TrimSelect| -> Result<[f64; 3], GeometryError> {
            let by_param = trim.param.map(|u| {
                let d = u * magnitude;
                [
                    origin[0] + d * unit[0],
                    origin[1] + d * unit[1],
                    origin[2] + d * unit[2],
                ]
            });
            match master {
                "PARAMETER" => by_param.or(trim.point),
                _ => trim.point.or(by_param),
            }
            .ok_or(GeometryError::BadProfile)
        };
        let a = end(&trim_select(step, args.get(1))?)?;
        let b = end(&trim_select(step, args.get(2))?)?;
        if dist(a, b) <= 0.0 {
            return Err(GeometryError::BadProfile);
        }
        // Trim1 → Trim2 already is the direction of travel: a FALSE
        // SenseAgreement on a line names the same segment.
        return Ok(vec![a, b]);
    }
    if basis.keyword != "IFCCIRCLE" && basis.keyword != "IFCELLIPSE" {
        return Err(GeometryError::Unsupported(basis.keyword.clone()));
    }
    let conic = conic_3d(step, &basis.keyword, &basis.args)?;
    let trim1 = trim_select(step, args.get(1))?;
    let trim2 = trim_select(step, args.get(2))?;
    let sense = match args.get(3).and_then(Value::as_enum) {
        Some("T") => true,
        Some("F") => false,
        _ => return Err(GeometryError::BadProfile),
    };
    let master = args
        .get(4)
        .and_then(Value::as_enum)
        .unwrap_or("UNSPECIFIED");
    let angle_scale = session::angle_scale(step);
    let angle_of = |trim: &TrimSelect| -> Result<f64, GeometryError> {
        let by_param = trim.param.map(|p| p * angle_scale);
        let by_point = trim.point.map(|p| conic.param_of(p));
        match master {
            "PARAMETER" => by_param.or(by_point),
            _ => by_point.or(by_param),
        }
        .ok_or(GeometryError::BadProfile)
    };
    let u1 = angle_of(&trim1)?;
    let u2 = angle_of(&trim2)?;
    let two_pi = 2.0 * core::f64::consts::PI;
    let mut sweep = if sense {
        (u2 - u1).rem_euclid(two_pi)
    } else {
        (u1 - u2).rem_euclid(two_pi)
    };
    if sweep < 1e-12 {
        sweep = two_pi;
    }
    let segments = ((CIRCLE_SEGMENTS as f64 * sweep / two_pi).ceil() as usize).max(1);
    let dir = if sense { 1.0 } else { -1.0 };
    Ok((0..=segments)
        .map(|i| conic.point_at(u1 + dir * sweep * (i as f64) / (segments as f64)))
        .collect())
}

/// The circular arc through three 3-D points (start, on-arc mid, end):
/// the 2-D three-point construction carried out in the plane of the
/// triangle.
fn three_point_arc_3d(
    a: [f64; 3],
    b: [f64; 3],
    c: [f64; 3],
) -> Result<Vec<[f64; 3]>, GeometryError> {
    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    let n = normalise(cross_raw(ab, ac)).ok_or(GeometryError::BadProfile)?;
    let u = normalise(ab).ok_or(GeometryError::BadProfile)?;
    let v = cross_raw(n, u);
    let project = |p: [f64; 3]| -> [f64; 2] {
        let d = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];
        [dot_raw(d, u), dot_raw(d, v)]
    };
    let arc = three_point_arc(project(a), project(b), project(c))?;
    Ok(arc
        .into_iter()
        .map(|[x, y]| {
            [
                a[0] + x * u[0] + y * v[0],
                a[1] + x * u[1] + y * v[1],
                a[2] + x * u[2] + y * v[2],
            ]
        })
        .collect())
}

/// The rows of an `IfcCartesianPointList3D` (`CoordList : LIST OF LIST
/// [3:3]`), tolerating 2-D rows by zero-padding Z.
fn cartesian_point_list_3d_rows(step: &StepFile, id: u64) -> Result<Vec<[f64; 3]>, GeometryError> {
    let inst = step.get(id).ok_or(GeometryError::MissingInstance(id))?;
    if inst.keyword != "IFCCARTESIANPOINTLIST3D" && inst.keyword != "IFCCARTESIANPOINTLIST2D" {
        return Err(GeometryError::BadProfile);
    }
    let rows = inst
        .args
        .first()
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadProfile)?;
    let mut out = Vec::with_capacity(rows.len());
    for row in rows {
        let comps = row.as_list().ok_or(GeometryError::BadCoordinate)?;
        if comps.len() < 2 || comps.len() > 3 {
            return Err(GeometryError::BadCoordinate);
        }
        let mut p = [0.0f64; 3];
        for (i, c) in comps.iter().enumerate() {
            p[i] = c.as_number().ok_or(GeometryError::BadCoordinate)?;
        }
        out.push(p);
    }
    Ok(out)
}

// =====================================================================
// IfcMappedItem  (MappingSource, MappingTarget)
//
// A mapped item is the inserted instance of a *source* representation
// (an IfcRepresentationMap, "block / cell / macro definition") placed by
// a Cartesian transformation operator (MappingTarget). It lets one
// representation reuse another — and mapped items may themselves nest
// (a source representation can contain further IfcMappedItems).
//
//   IfcMappedItem
//     MappingSource : IfcRepresentationMap
//       MappingOrigin       : IfcAxis2Placement   (the source frame)
//       MappedRepresentation: IfcShapeRepresentation
//     MappingTarget : IfcCartesianTransformationOperator(2D|3D[nonUniform])
//       Axis1, Axis2, LocalOrigin, Scale [, Axis3] [, Scale2, Scale3]
//
// The source representation's geometry is authored about the
// MappingOrigin placement; the target operator maps that frame to its
// destination. The effective placement of the mapped geometry is
//   target_operator ∘ mapping_origin
// (both are affine frames; we mesh the source items in their own local
// space, lift them into the source MappingOrigin frame, then apply the
// target operator). The Axis2-default case — MappingOrigin at the world
// origin and an identity operator — leaves the source geometry exactly
// where it was authored, which is the common IFC case.
// =====================================================================

fn mapped_item(step: &StepFile, args: &[Value], depth: usize) -> Result<TriMesh, GeometryError> {
    if depth >= MAX_MAP_DEPTH {
        // A self-referential / over-deep map chain: stop following it
        // (the file violates the ApplicableMappedRepr informal
        // proposition) rather than recurse without bound.
        return Err(GeometryError::Unsupported("IFCMAPPEDITEM".to_string()));
    }
    // MappingSource (index 0) : IfcRepresentationMap.
    let map_id = args
        .first()
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadCoordinates)?;
    let map = step
        .get(map_id)
        .ok_or(GeometryError::MissingInstance(map_id))?;
    if map.keyword != "IFCREPRESENTATIONMAP" {
        return Err(GeometryError::Unsupported(map.keyword.clone()));
    }
    // IfcRepresentationMap(MappingOrigin, MappedRepresentation).
    let origin_id = map
        .args
        .first()
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadCoordinates)?;
    let mapped_rep_id = map
        .args
        .get(1)
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadCoordinates)?;

    // Mesh the source representation's items (recursing one level deeper
    // so nested mapped items are bounded). Vertices come out in the
    // source representation's own local frame.
    // The source is meshed once per session however many items map it
    // (at depth 0 only: a deeper first visit could hit the depth cap a
    // shallower one would not).
    let mut mesh = if depth == 0 {
        match &*session::representation(step, mapped_rep_id, || {
            mesh_from_shape_representation_depth(step, mapped_rep_id, 1)
        }) {
            Ok(mesh) => mesh.clone(),
            Err(e) => return Err(e.clone()),
        }
    } else {
        mesh_from_shape_representation_depth(step, mapped_rep_id, depth + 1)?
    };

    // MappingOrigin : IfcAxis2Placement (2D or 3D); fold it in first so
    // the source geometry sits in the map's reference frame.
    let origin = axis2_placement_3d(step, origin_id)?;
    if origin != Transform::IDENTITY {
        mesh.transform(&origin);
    }

    // MappingTarget (index 1) : IfcCartesianTransformationOperator.
    let target_id = args
        .get(1)
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadCoordinates)?;
    let target = transformation_operator(step, target_id)?;
    mesh.transform(&target);

    Ok(mesh)
}

/// Resolve an `IfcCartesianTransformationOperator` (2D / 3D /
/// 3DnonUniform) to a [`Transform`].
///
/// Common attributes (`IfcCartesianTransformationOperator`):
/// `(Axis1, Axis2, LocalOrigin, Scale)`; the 3-D subtype adds `Axis3`
/// (index 4) and the non-uniform 3-D subtype `Scale2`, `Scale3`
/// (indices 5, 6).
///
/// The operator's axes are derived by the EXPRESS `IfcBaseAxis`
/// function: it orthonormalises the supplied `Axis1`/`Axis2`(/`Axis3`),
/// defaulting any absent axis to the corresponding world axis. We reuse
/// the placement [`build_axes`] derivation (`Axis2`→ref-X, `Axis3`→Z is
/// not the operator convention, so the operator orders its columns
/// directly): column *i* is `U[i] · Scl[i]`, translation is
/// `LocalOrigin`. A `$`/absent `Scale` is 1.0 (the non-uniform `Scale2`
/// / `Scale3` default to that uniform `Scale`).
fn transformation_operator(step: &StepFile, id: u64) -> Result<Transform, GeometryError> {
    let inst = step.get(id).ok_or(GeometryError::MissingInstance(id))?;
    let is_3d = matches!(
        inst.keyword.as_str(),
        "IFCCARTESIANTRANSFORMATIONOPERATOR3D" | "IFCCARTESIANTRANSFORMATIONOPERATOR3DNONUNIFORM"
    );
    let is_2d = matches!(
        inst.keyword.as_str(),
        "IFCCARTESIANTRANSFORMATIONOPERATOR2D" | "IFCCARTESIANTRANSFORMATIONOPERATOR2DNONUNIFORM"
    );
    if !is_3d && !is_2d {
        return Err(GeometryError::Unsupported(inst.keyword.clone()));
    }
    let args = &inst.args;
    // Axis1, Axis2 (both OPTIONAL IfcDirection); Axis3 only on the 3-D
    // subtype (index 4).
    let axis1 = direction(step, args.first())?;
    let axis2 = direction(step, args.get(1))?;
    let axis3 = if is_3d {
        direction(step, args.get(4))?
    } else {
        None
    };
    // LocalOrigin : IfcCartesianPoint (index 2).
    let local_origin = cartesian_point(step, args.get(2))?;
    // Scale : OPTIONAL IfcReal (index 3), default 1.0.
    let scale = args.get(3).and_then(Value::as_number).unwrap_or(1.0);

    // U = IfcBaseAxis: orthonormal [U1, U2, U3]. Axis1 seeds X, Axis2
    // seeds Y; the third is their cross product. We derive it from the
    // shared build_axes machinery by treating Axis1 as the reference X
    // direction in the plane ⟂ to the Z built from Axis1×Axis2 — but the
    // operator's convention is simpler: U1 = normalise(Axis1) (default
    // world X), U2 = the component of Axis2 ⟂ U1 (default world Y), U3 =
    // U1 × U2 (3-D only).
    let u = base_axes(axis1, axis2, axis3, is_3d);

    // Per-column scale: uniform Scale for the 2-D / uniform-3-D operators;
    // Scale2 / Scale3 (indices 5, 6) override columns 2 / 3 on the
    // non-uniform 3-D subtype (default to the uniform Scale).
    let (s1, s2, s3) = if inst.keyword == "IFCCARTESIANTRANSFORMATIONOPERATOR3DNONUNIFORM" {
        let s2 = args.get(5).and_then(Value::as_number).unwrap_or(scale);
        let s3 = args.get(6).and_then(Value::as_number).unwrap_or(scale);
        (scale, s2, s3)
    } else if inst.keyword == "IFCCARTESIANTRANSFORMATIONOPERATOR2DNONUNIFORM" {
        // 2-D non-uniform: Scale2 at index 4.
        let s2 = args.get(4).and_then(Value::as_number).unwrap_or(scale);
        (scale, s2, scale)
    } else {
        (scale, scale, scale)
    };

    Ok(Transform {
        cols: [
            [u[0][0] * s1, u[0][1] * s1, u[0][2] * s1],
            [u[1][0] * s2, u[1][1] * s2, u[1][2] * s2],
            [u[2][0] * s3, u[2][1] * s3, u[2][2] * s3],
        ],
        translation: local_origin,
    })
}

/// `IfcBaseAxis(Dim, Axis1, Axis2[, Axis3])` → orthonormal axes
/// `[U1, U2, U3]`.
///
/// Follows the EXPRESS function: in 2-D `Axis1` leads and `U2` is its
/// orthogonal complement (turned over when `Axis2` points the other
/// way); in 3-D an authored `Axis3` leads, `U1` / `U2` being `Axis1` /
/// `Axis2` made orthogonal to it. A 3-D operator without `Axis3` whose
/// other axes leave the xy-plane has no orthonormal reading under the
/// function (its default `Axis3` is world Z); it is read leniently as
/// `U1 = Axis1`, `U2 = Axis2 ⟂ U1`, `U3 = U1 × U2`. For the 2-D case
/// `U3` is world Z.
fn base_axes(
    axis1: Option<[f64; 3]>,
    axis2: Option<[f64; 3]>,
    axis3: Option<[f64; 3]>,
    is_3d: bool,
) -> [[f64; 3]; 3] {
    if !is_3d {
        // The 2-D branch of IfcBaseAxis: Axis1 leads and U2 is its
        // orthogonal complement (−y, x), turned over when Axis2 points
        // the other way; with only Axis2, U1 is the complement's
        // negative (y, −x).
        let flat = |a: Option<[f64; 3]>| a.and_then(|a| normalise([a[0], a[1], 0.0]));
        let (u1, u2) = match (flat(axis1), flat(axis2)) {
            (Some(u1), a2) => {
                let mut u2 = [-u1[1], u1[0], 0.0];
                if a2.is_some_and(|a2| dot(a2, u2) < 0.0) {
                    u2 = [-u2[0], -u2[1], 0.0];
                }
                (u1, u2)
            }
            (None, Some(u2)) => ([u2[1], -u2[0], 0.0], u2),
            (None, None) => ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
        };
        return [u1, u2, [0.0, 0.0, 1.0]];
    }
    if let Some(d1) = axis3.and_then(normalise) {
        // The 3-D branch: Axis3 leads (IfcFirstProjAxis /
        // IfcSecondProjAxis) — U1 is Axis1 made ⟂ to it, U2 is Axis2
        // (default world Y) made ⟂ to both. A left-handed result is a
        // mirror, as authored.
        let d2 = first_proj_axis(d1, axis1);
        let v = axis2.unwrap_or([0.0, 1.0, 0.0]);
        let (vz, vx) = (dot(v, d1), dot(v, d2));
        let y = [
            v[0] - vz * d1[0] - vx * d2[0],
            v[1] - vz * d1[1] - vx * d2[1],
            v[2] - vz * d1[2] - vx * d2[2],
        ];
        if let Some(y) = normalise(y) {
            return [d2, y, d1];
        }
    }
    let u1 = axis1.and_then(normalise).unwrap_or([1.0, 0.0, 0.0]);
    // U2: Axis2 made ⟂ to U1, or world Y projected ⟂ to U1.
    let raw2 = axis2.and_then(normalise).unwrap_or([0.0, 1.0, 0.0]);
    let d = dot(raw2, u1);
    let proj = [
        raw2[0] - d * u1[0],
        raw2[1] - d * u1[1],
        raw2[2] - d * u1[2],
    ];
    let u2 = normalise(proj).unwrap_or_else(|| {
        // Axis2 parallel to U1: pick a world axis ⟂ to U1.
        let fallback = if u1 != [0.0, 1.0, 0.0] {
            [0.0, 1.0, 0.0]
        } else {
            [0.0, 0.0, 1.0]
        };
        let d = dot(fallback, u1);
        normalise([
            fallback[0] - d * u1[0],
            fallback[1] - d * u1[1],
            fallback[2] - d * u1[2],
        ])
        .unwrap_or([0.0, 1.0, 0.0])
    });
    let u3 = if is_3d {
        // Axis3 (if supplied) is orthonormalised against the U1/U2 plane;
        // otherwise U1 × U2.
        match axis3.and_then(normalise) {
            Some(a3) => {
                let d1 = dot(a3, u1);
                let d2 = dot(a3, u2);
                let proj = [
                    a3[0] - d1 * u1[0] - d2 * u2[0],
                    a3[1] - d1 * u1[1] - d2 * u2[1],
                    a3[2] - d1 * u1[2] - d2 * u2[2],
                ];
                normalise(proj)
                    .unwrap_or_else(|| normalise(cross(u1, u2)).unwrap_or([0.0, 0.0, 1.0]))
            }
            None => normalise(cross(u1, u2)).unwrap_or([0.0, 0.0, 1.0]),
        }
    } else {
        [0.0, 0.0, 1.0]
    };
    [u1, u2, u3]
}

/// Number of segments a full circle / ellipse profile boundary is
/// approximated with (matches [`REVOLVE_SEGMENTS_PER_TURN`], so a
/// revolved circle and a circle profile have consistent density).
const CIRCLE_SEGMENTS: usize = 48;

/// Resolve an `IfcProfileDef` to its outer-boundary ring as a list of
/// 2-D `[x, y]` points (no duplicated closing vertex).
///
/// Supported profile kinds:
/// * `IfcArbitraryClosedProfileDef(ProfileType, ProfileName, OuterCurve)`
///   — the `OuterCurve` (attribute index 2) is a supported planar curve
///   (see [`curve_points_2d`]).
/// * `IfcRectangleProfileDef(ProfileType, ProfileName, Position, XDim,
///   YDim)` — a rectangle centred on its 2-D `Position` origin with full
///   widths `XDim` (index 3) / `YDim` (index 4); the optional `Position`
///   `IfcAxis2Placement2D` offsets/rotates it in the profile plane.
/// * `IfcCircleProfileDef(ProfileType, ProfileName, Position, Radius)` —
///   a circle of `Radius` (index 3) centred on its `Position` origin
///   (IFC4 EXPRESS `IfcCircleProfileDef`; the parameterised-profile
///   `Position` is inherited from `IfcParameterizedProfileDef`).
/// * `IfcEllipseProfileDef(ProfileType, ProfileName, Position,
///   SemiAxis1, SemiAxis2)` — an ellipse with semi-axis `SemiAxis1`
///   (index 3) along the profile X axis and `SemiAxis2` (index 4) along
///   Y (IFC4 EXPRESS `IfcEllipseProfileDef`).
///
/// Circular boundaries are approximated with [`CIRCLE_SEGMENTS`]
/// counter-clockwise segments. Any other profile keyword is
/// [`GeometryError::Unsupported`].
fn profile_ring(step: &StepFile, profile_id: u64) -> Result<Vec<[f64; 2]>, GeometryError> {
    let inst = step
        .get(profile_id)
        .ok_or(GeometryError::MissingInstance(profile_id))?;
    match inst.keyword.as_str() {
        "IFCARBITRARYCLOSEDPROFILEDEF" | "IFCARBITRARYPROFILEDEFWITHVOIDS" => {
            // OuterCurve : IfcCurve — attribute index 2. (The …WithVoids
            // inner curves are handled by [`profile_area`].)
            let curve_id = inst
                .args
                .get(2)
                .and_then(Value::as_reference)
                .ok_or(GeometryError::BadProfile)?;
            let ring = curve_points_2d(step, curve_id)?;
            Ok(close_ring(ring))
        }
        "IFCRECTANGLEPROFILEDEF" => {
            // (ProfileType, ProfileName, Position, XDim, YDim).
            let xdim = inst
                .args
                .get(3)
                .and_then(Value::as_number)
                .ok_or(GeometryError::BadProfile)?;
            let ydim = inst
                .args
                .get(4)
                .and_then(Value::as_number)
                .ok_or(GeometryError::BadProfile)?;
            let (hx, hy) = (xdim / 2.0, ydim / 2.0);
            // Centred rectangle, counter-clockwise from the −x/−y corner.
            let ring = vec![[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]];
            positioned_profile_ring(step, inst.args.get(2), ring)
        }
        "IFCCIRCLEPROFILEDEF" => {
            // (ProfileType, ProfileName, Position, Radius).
            let radius = inst
                .args
                .get(3)
                .and_then(Value::as_number)
                .ok_or(GeometryError::BadProfile)?;
            if radius <= 0.0 {
                return Err(GeometryError::BadProfile);
            }
            positioned_profile_ring(step, inst.args.get(2), ellipse_ring(radius, radius))
        }
        "IFCELLIPSEPROFILEDEF" => {
            // (ProfileType, ProfileName, Position, SemiAxis1, SemiAxis2).
            let a = inst
                .args
                .get(3)
                .and_then(Value::as_number)
                .ok_or(GeometryError::BadProfile)?;
            let b = inst
                .args
                .get(4)
                .and_then(Value::as_number)
                .ok_or(GeometryError::BadProfile)?;
            if a <= 0.0 || b <= 0.0 {
                return Err(GeometryError::BadProfile);
            }
            positioned_profile_ring(step, inst.args.get(2), ellipse_ring(a, b))
        }
        // Named parameterised profiles (I/L/T/U/Z/C, rounded rectangle,
        // trapezium) — implicit contours built in the bbox-centred local
        // frame, then placed by their optional 2-D Position.
        other => match profiles::parameterised_ring(step, other, &inst.args)? {
            Some(ring) => positioned_profile_ring(step, inst.args.get(2), ring),
            None => Err(GeometryError::Unsupported(other.to_string())),
        },
    }
}

/// Apply a parameterised profile's optional 2-D `Position` placement
/// (an `IfcAxis2Placement2D` reference, or `$`) to every ring point.
fn positioned_profile_ring(
    step: &StepFile,
    pos_arg: Option<&Value>,
    mut ring: Vec<[f64; 2]>,
) -> Result<Vec<[f64; 2]>, GeometryError> {
    if let Some(pos_id) = pos_arg.and_then(Value::as_reference) {
        let pl = axis2_placement_2d(step, pos_id)?;
        for p in &mut ring {
            *p = pl.apply(*p);
        }
    }
    Ok(ring)
}

/// A counter-clockwise ellipse ring centred on the origin with semi-axis
/// `a` along X and `b` along Y, approximated with [`CIRCLE_SEGMENTS`]
/// segments (no duplicated closing point). `a == b` gives a circle.
fn ellipse_ring(a: f64, b: f64) -> Vec<[f64; 2]> {
    let mut ring = Vec::with_capacity(CIRCLE_SEGMENTS);
    for i in 0..CIRCLE_SEGMENTS {
        let theta = 2.0 * core::f64::consts::PI * (i as f64) / (CIRCLE_SEGMENTS as f64);
        ring.push([a * theta.cos(), b * theta.sin()]);
    }
    ring
}

/// Resolve a bounded planar curve to a list of 2-D `[x, y]` points (a
/// third component, if present, is dropped — a closed profile curve is
/// planar).
///
/// Supported curve kinds:
/// * `IfcPolyline` (`Points : LIST OF IfcCartesianPoint`, attribute
///   index 0) — the points as authored.
/// * `IfcCircle` / `IfcEllipse` — a full conic in the profile plane,
///   approximated with [`CIRCLE_SEGMENTS`] segments about its 2-D
///   `Position` (IFC4 EXPRESS `IfcConic.Position`).
/// * `IfcTrimmedCurve` over a conic or line basis — see
///   [`trimmed_curve_points_2d`] (arcs digest §2).
/// * `IfcIndexedPolyCurve` with `IfcLineIndex` and `IfcArcIndex`
///   (three-point arc) segments (arcs digest §3).
/// * `IfcCompositeCurve` of `IfcCompositeCurveSegment`s whose parent
///   curves are any of the above, honouring per-segment `SameSense`.
///
/// Other curve kinds are surfaced as `Unsupported` with their keyword
/// so callers can tell why.
fn curve_points_2d(step: &StepFile, id: u64) -> Result<Vec<[f64; 2]>, GeometryError> {
    curve_points_2d_depth(step, id, 0)
}

/// Nesting bound for curve resolution (composite curves may nest other
/// composite curves; a malformed self-referential graph must not
/// recurse without end).
const MAX_CURVE_DEPTH: usize = 32;

/// Depth-tracked core of [`curve_points_2d`].
fn curve_points_2d_depth(
    step: &StepFile,
    id: u64,
    depth: usize,
) -> Result<Vec<[f64; 2]>, GeometryError> {
    if depth >= MAX_CURVE_DEPTH {
        return Err(GeometryError::BadProfile);
    }
    let inst = step.get(id).ok_or(GeometryError::MissingInstance(id))?;
    match inst.keyword.as_str() {
        "IFCPOLYLINE" => {
            let points = inst
                .args
                .first()
                .and_then(Value::as_list)
                .ok_or(GeometryError::BadProfile)?;
            let mut out = Vec::with_capacity(points.len());
            for p in points {
                let pt = cartesian_point(step, Some(p))?;
                out.push([pt[0], pt[1]]);
            }
            Ok(out)
        }
        "IFCCIRCLE" | "IFCELLIPSE" => {
            // Full conic: IfcConic(Position) + Radius / SemiAxis1+2.
            let conic = conic_2d(step, &inst.keyword, &inst.args)?;
            Ok((0..CIRCLE_SEGMENTS)
                .map(|i| {
                    let u = 2.0 * core::f64::consts::PI * (i as f64) / (CIRCLE_SEGMENTS as f64);
                    conic.point_at(u)
                })
                .collect())
        }
        "IFCTRIMMEDCURVE" => trimmed_curve_points_2d(step, &inst.args),
        "IFCCOMPOSITECURVE" => composite_curve_points_2d(step, &inst.args, depth),
        // B-spline family (IFC4 …WithKnots, IFC 2x3 Bézier): evaluated
        // by de Boor over the expanded knot vector, sampled per span.
        "IFCBSPLINECURVEWITHKNOTS"
        | "IFCRATIONALBSPLINECURVEWITHKNOTS"
        | "IFCBEZIERCURVE"
        | "IFCRATIONALBEZIERCURVE" => {
            let curve = bspline::BSplineCurve::from_instance(step, &inst.keyword, &inst.args)?;
            let mut out: Vec<[f64; 2]> = Vec::new();
            for p in curve.sample() {
                push_point_2d(&mut out, [p[0], p[1]]);
            }
            Ok(out)
        }
        "IFCINDEXEDPOLYCURVE" => {
            // IfcIndexedPolyCurve(Points : IfcCartesianPointList,
            // Segments : OPTIONAL LIST OF IfcSegmentIndexSelect,
            // SelfIntersect). With `$` Segments the curve is the point
            // list in order (IFC4 EXPRESS `IfcIndexedPolyCurve`); with
            // Segments each `IfcLineIndex` contributes its indexed
            // points in sequence and each `IfcArcIndex` a three-point
            // circular arc (arcs digest §3.1: start, on-arc mid,
            // end — the circumscribed circle of the triangle). The
            // EXPRESS `Consecutive` WHERE rule makes adjacent segments
            // share their junction point, which is emitted once.
            let points_id = inst
                .args
                .first()
                .and_then(Value::as_reference)
                .ok_or(GeometryError::BadProfile)?;
            let pts = cartesian_point_list_2d(step, points_id)?;
            let resolve = |v: &Value| -> Result<[f64; 2], GeometryError> {
                let raw = v.as_integer().ok_or(GeometryError::IndexOutOfRange)?;
                if raw < 1 || raw as usize > pts.len() {
                    return Err(GeometryError::IndexOutOfRange);
                }
                Ok(pts[(raw - 1) as usize])
            };
            match inst.args.get(1) {
                None | Some(Value::Unset) => Ok(pts),
                Some(Value::List(segments)) => {
                    let mut out: Vec<[f64; 2]> = Vec::new();
                    for seg in segments {
                        let (kw, sargs) = seg.as_typed().ok_or(GeometryError::BadProfile)?;
                        let idxs = sargs
                            .first()
                            .and_then(Value::as_list)
                            .ok_or(GeometryError::BadProfile)?;
                        match kw {
                            "IFCLINEINDEX" => {
                                for v in idxs {
                                    push_point_2d(&mut out, resolve(v)?);
                                }
                            }
                            "IFCARCINDEX" => {
                                // LIST [3:3]: start, mid (on the arc),
                                // end.
                                if idxs.len() != 3 {
                                    return Err(GeometryError::BadProfile);
                                }
                                let a = resolve(&idxs[0])?;
                                let b = resolve(&idxs[1])?;
                                let c = resolve(&idxs[2])?;
                                for p in three_point_arc(a, b, c)? {
                                    push_point_2d(&mut out, p);
                                }
                            }
                            other => {
                                return Err(GeometryError::Unsupported(other.to_string()));
                            }
                        }
                    }
                    Ok(out)
                }
                Some(_) => Err(GeometryError::BadProfile),
            }
        }
        other => Err(GeometryError::Unsupported(other.to_string())),
    }
}

/// Append `p` to a 2-D point run, skipping it when it coincides with
/// the previous point (segment junctions are emitted once).
fn push_point_2d(out: &mut Vec<[f64; 2]>, p: [f64; 2]) {
    if let Some(last) = out.last() {
        let scale = last[0].abs().max(last[1].abs()).max(1.0);
        if (last[0] - p[0]).abs() <= 1e-9 * scale && (last[1] - p[1]).abs() <= 1e-9 * scale {
            return;
        }
    }
    out.push(p);
}

// =====================================================================
// Arcs and trimmed curves (arcs digest §1–§2)
//
// A conic's natural parameter u traces
//   circle:  C(u) = O + R (cos u · x̂ + sin u · ŷ)
//   ellipse: C(u) = O + a·cos u · x̂ + b·sin u · ŷ
// with u = 0 on +x̂ and increasing counter-clockwise. IfcTrimmedCurve
// bounds a basis conic/line between Trim1 and Trim2, each given as a
// Cartesian point and/or a parameter value, with MasterRepresentation
// choosing the authoritative form and SenseAgreement the traversal
// direction (TRUE = increasing u from Trim1 to Trim2).
// =====================================================================

/// A 2-D conic (circle when `a == b`): placement frame + semi-axes.
struct Conic2D {
    frame: Placement2D,
    a: f64,
    b: f64,
}

impl Conic2D {
    /// The conic point at natural parameter `u` (radians).
    fn point_at(&self, u: f64) -> [f64; 2] {
        self.frame.apply([self.a * u.cos(), self.b * u.sin()])
    }

    /// The natural parameter of a point on (or near) the conic.
    fn param_of(&self, p: [f64; 2]) -> f64 {
        let dx = [p[0] - self.frame.origin[0], p[1] - self.frame.origin[1]];
        let x = dx[0] * self.frame.x_axis[0] + dx[1] * self.frame.x_axis[1];
        let y = dx[0] * self.frame.y_axis[0] + dx[1] * self.frame.y_axis[1];
        (y / self.b).atan2(x / self.a)
    }
}

/// Resolve an `IfcCircle` / `IfcEllipse` instance to its [`Conic2D`].
fn conic_2d(step: &StepFile, keyword: &str, args: &[Value]) -> Result<Conic2D, GeometryError> {
    let pos_id = args
        .first()
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadProfile)?;
    let frame = axis2_placement_2d(step, pos_id)?;
    let (a, b) = if keyword == "IFCCIRCLE" {
        let r = args
            .get(1)
            .and_then(Value::as_number)
            .ok_or(GeometryError::BadProfile)?;
        (r, r)
    } else {
        let a = args
            .get(1)
            .and_then(Value::as_number)
            .ok_or(GeometryError::BadProfile)?;
        let b = args
            .get(2)
            .and_then(Value::as_number)
            .ok_or(GeometryError::BadProfile)?;
        (a, b)
    };
    if a <= 0.0 || b <= 0.0 {
        return Err(GeometryError::BadProfile);
    }
    Ok(Conic2D { frame, a, b })
}

/// One parsed `IfcTrimmingSelect` set: at most one Cartesian point and
/// one parameter value (EXPRESS `TrimValuesConsistent`).
#[derive(Default)]
struct TrimSelect {
    point: Option<[f64; 3]>,
    param: Option<f64>,
}

/// Parse one trim SET [1:2] (attribute value: an aggregate of
/// `IfcCartesianPoint` references and/or `IFCPARAMETERVALUE(x)` typed
/// parameters).
fn trim_select(step: &StepFile, arg: Option<&Value>) -> Result<TrimSelect, GeometryError> {
    let items = arg
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadProfile)?;
    let mut out = TrimSelect::default();
    for item in items {
        match item {
            Value::Reference(_) => {
                out.point = Some(cartesian_point(step, Some(item))?);
            }
            Value::Typed { keyword, args } if keyword == "IFCPARAMETERVALUE" => {
                out.param = Some(
                    args.first()
                        .and_then(Value::as_number)
                        .ok_or(GeometryError::BadProfile)?,
                );
            }
            _ => return Err(GeometryError::BadProfile),
        }
    }
    if out.point.is_none() && out.param.is_none() {
        return Err(GeometryError::BadProfile);
    }
    Ok(out)
}

/// Evaluate an `IfcTrimmedCurve(BasisCurve, Trim1, Trim2,
/// SenseAgreement, MasterRepresentation)` into a 2-D point run
/// (arcs digest §2).
///
/// * Conic basis (`IfcCircle` / `IfcEllipse`): the trims resolve to
///   natural-parameter angles — a Cartesian trim through
///   `Conic2D::param_of`, a parameter trim scaled by the model's
///   plane-angle unit ([`plane_angle_unit_scale`], radians when the
///   model declares none). `MasterRepresentation` picks the
///   authoritative form when a trim carries both (`CARTESIAN` is
///   preferred for `UNSPECIFIED` too — the parameter form is the
///   degree/radian interoperability hazard the digest flags).
///   `SenseAgreement` TRUE runs counter-clockwise (increasing u) from
///   Trim1 to Trim2, FALSE clockwise; the endpoints never swap.
/// * Line basis (`IfcLine(Pnt, Dir : IfcVector)`): Cartesian trims are
///   used directly; parameter trims evaluate `Pnt + u·Magnitude·dir̂`.
fn trimmed_curve_points_2d(
    step: &StepFile,
    args: &[Value],
) -> Result<Vec<[f64; 2]>, GeometryError> {
    let basis_id = args
        .first()
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadProfile)?;
    let basis = step
        .get(basis_id)
        .ok_or(GeometryError::MissingInstance(basis_id))?;
    let trim1 = trim_select(step, args.get(1))?;
    let trim2 = trim_select(step, args.get(2))?;
    let sense = match args.get(3).and_then(Value::as_enum) {
        Some("T") => true,
        Some("F") => false,
        _ => return Err(GeometryError::BadProfile),
    };
    let master = args
        .get(4)
        .and_then(Value::as_enum)
        .unwrap_or("UNSPECIFIED");

    match basis.keyword.as_str() {
        "IFCCIRCLE" | "IFCELLIPSE" => {
            let conic = conic_2d(step, &basis.keyword, &basis.args)?;
            // Angle-unit scale for parameter trims (radians default).
            let angle_scale = session::angle_scale(step);
            let angle_of = |trim: &TrimSelect| -> Result<f64, GeometryError> {
                let by_param = trim.param.map(|p| p * angle_scale);
                let by_point = trim.point.map(|p| conic.param_of([p[0], p[1]]));
                match master {
                    "PARAMETER" => by_param.or(by_point),
                    // CARTESIAN preference is also the UNSPECIFIED
                    // fallback (digest §2.3).
                    _ => by_point.or(by_param),
                }
                .ok_or(GeometryError::BadProfile)
            };
            let u1 = angle_of(&trim1)?;
            let u2 = angle_of(&trim2)?;
            let two_pi = 2.0 * core::f64::consts::PI;
            // Swept angle in the traversal direction, in (0, 2π]
            // (coincident trims read as a full turn).
            let mut sweep = if sense {
                (u2 - u1).rem_euclid(two_pi)
            } else {
                (u1 - u2).rem_euclid(two_pi)
            };
            if sweep < 1e-12 {
                sweep = two_pi;
            }
            let segments = ((CIRCLE_SEGMENTS as f64 * sweep / two_pi).ceil() as usize).max(1);
            let dir = if sense { 1.0 } else { -1.0 };
            Ok((0..=segments)
                .map(|i| conic.point_at(u1 + dir * sweep * (i as f64) / (segments as f64)))
                .collect())
        }
        "IFCLINE" => {
            // IfcLine(Pnt : IfcCartesianPoint, Dir : IfcVector);
            // IfcVector(Orientation : IfcDirection, Magnitude).
            let pnt = cartesian_point(step, basis.args.first())?;
            let vec_id = basis
                .args
                .get(1)
                .and_then(Value::as_reference)
                .ok_or(GeometryError::BadProfile)?;
            let vec = step
                .get(vec_id)
                .ok_or(GeometryError::MissingInstance(vec_id))?;
            if vec.keyword != "IFCVECTOR" {
                return Err(GeometryError::BadProfile);
            }
            let orientation = direction(step, vec.args.first())?
                .and_then(normalise)
                .ok_or(GeometryError::BadProfile)?;
            let magnitude = vec
                .args
                .get(1)
                .and_then(Value::as_number)
                .ok_or(GeometryError::BadProfile)?;
            let point_of = |trim: &TrimSelect| -> Result<[f64; 2], GeometryError> {
                let by_param = trim.param.map(|u| {
                    [
                        pnt[0] + u * magnitude * orientation[0],
                        pnt[1] + u * magnitude * orientation[1],
                    ]
                });
                let by_point = trim.point.map(|p| [p[0], p[1]]);
                match master {
                    "PARAMETER" => by_param.or(by_point),
                    _ => by_point.or(by_param),
                }
                .ok_or(GeometryError::BadProfile)
            };
            Ok(vec![point_of(&trim1)?, point_of(&trim2)?])
        }
        // The EXPRESS NoTrimOfBoundedCurves WHERE rule forbids bounded
        // bases; anything else (unsupported unbounded basis) surfaces.
        other => Err(GeometryError::Unsupported(other.to_string())),
    }
}

/// Evaluate an `IfcCompositeCurve(Segments, SelfIntersect)` into one
/// 2-D point run: each `IfcCompositeCurveSegment(Transition, SameSense,
/// ParentCurve)` contributes its parent's points — reversed when
/// `SameSense` is FALSE — with shared junction points emitted once.
fn composite_curve_points_2d(
    step: &StepFile,
    args: &[Value],
    depth: usize,
) -> Result<Vec<[f64; 2]>, GeometryError> {
    if alignment::has_curve_segments(step, args) {
        // IFC 4.3 curve segments place and trim their parents themselves.
        return alignment::composite_points_2d(step, args);
    }
    let segments = args
        .first()
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadProfile)?;
    let mut out: Vec<[f64; 2]> = Vec::new();
    for seg in segments {
        let sid = seg.as_reference().ok_or(GeometryError::BadProfile)?;
        let sinst = step.get(sid).ok_or(GeometryError::MissingInstance(sid))?;
        // IfcCompositeCurveSegment (and the Reparametrised subtype,
        // which appends ParamLength after these): Transition(0),
        // SameSense(1), ParentCurve(2).
        if sinst.keyword != "IFCCOMPOSITECURVESEGMENT"
            && sinst.keyword != "IFCREPARAMETRISEDCOMPOSITECURVESEGMENT"
        {
            return Err(GeometryError::Unsupported(sinst.keyword.clone()));
        }
        let same_sense = match sinst.args.get(1).and_then(Value::as_enum) {
            Some("T") => true,
            Some("F") => false,
            _ => return Err(GeometryError::BadProfile),
        };
        let parent_id = sinst
            .args
            .get(2)
            .and_then(Value::as_reference)
            .ok_or(GeometryError::BadProfile)?;
        let mut pts = curve_points_2d_depth(step, parent_id, depth + 1)?;
        if !same_sense {
            pts.reverse();
        }
        for p in pts {
            push_point_2d(&mut out, p);
        }
    }
    if out.len() < 2 {
        return Err(GeometryError::BadProfile);
    }
    Ok(out)
}

/// The circular arc through three 2-D points — start, a point ON the
/// arc, end (arcs digest §3.1). The circle is the circumscribed circle
/// of the triangle; the traversal direction is whichever of the two
/// arcs from start to end passes through the middle point. Returns the
/// tessellated run INCLUDING both endpoints; collinear input is an
/// error (no finite circle).
fn three_point_arc(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> Result<Vec<[f64; 2]>, GeometryError> {
    // Circumcentre via the perpendicular-bisector linear system.
    let d = 2.0 * (a[0] * (b[1] - c[1]) + b[0] * (c[1] - a[1]) + c[0] * (a[1] - b[1]));
    let scale = [a, b, c]
        .iter()
        .map(|p| p[0].abs().max(p[1].abs()))
        .fold(1.0f64, f64::max);
    if d.abs() <= 1e-12 * scale * scale {
        return Err(GeometryError::BadProfile);
    }
    let a2 = a[0] * a[0] + a[1] * a[1];
    let b2 = b[0] * b[0] + b[1] * b[1];
    let c2 = c[0] * c[0] + c[1] * c[1];
    let centre = [
        (a2 * (b[1] - c[1]) + b2 * (c[1] - a[1]) + c2 * (a[1] - b[1])) / d,
        (a2 * (c[0] - b[0]) + b2 * (a[0] - c[0]) + c2 * (b[0] - a[0])) / d,
    ];
    let radius = ((a[0] - centre[0]).powi(2) + (a[1] - centre[1]).powi(2)).sqrt();
    let angle_of = |p: [f64; 2]| (p[1] - centre[1]).atan2(p[0] - centre[0]);
    let (ua, ub, uc) = (angle_of(a), angle_of(b), angle_of(c));
    let two_pi = 2.0 * core::f64::consts::PI;
    // Counter-clockwise angular distances from the start.
    let ccw_b = (ub - ua).rem_euclid(two_pi);
    let ccw_c = (uc - ua).rem_euclid(two_pi);
    // The arc passes through the mid point: CCW when the mid comes
    // before the end going counter-clockwise, else CW.
    let (sweep, dir) = if ccw_b <= ccw_c {
        (ccw_c, 1.0)
    } else {
        ((ua - uc).rem_euclid(two_pi), -1.0)
    };
    let segments = ((CIRCLE_SEGMENTS as f64 * sweep / two_pi).ceil() as usize).max(1);
    Ok((0..=segments)
        .map(|i| {
            let u = ua + dir * sweep * (i as f64) / (segments as f64);
            [centre[0] + radius * u.cos(), centre[1] + radius * u.sin()]
        })
        .collect())
}

/// Resolve an `IfcCartesianPointList2D` (`CoordList : LIST OF LIST
/// [2:2] OF IfcLengthMeasure`) — or, leniently, a 3-D point list whose
/// Z is dropped — to 2-D points.
fn cartesian_point_list_2d(step: &StepFile, id: u64) -> Result<Vec<[f64; 2]>, GeometryError> {
    let inst = step.get(id).ok_or(GeometryError::MissingInstance(id))?;
    if inst.keyword != "IFCCARTESIANPOINTLIST2D" && inst.keyword != "IFCCARTESIANPOINTLIST3D" {
        return Err(GeometryError::BadProfile);
    }
    let rows = inst
        .args
        .first()
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadProfile)?;
    let mut out = Vec::with_capacity(rows.len());
    for row in rows {
        let comps = row.as_list().ok_or(GeometryError::BadCoordinate)?;
        if comps.len() < 2 || comps.len() > 3 {
            return Err(GeometryError::BadCoordinate);
        }
        let x = comps[0].as_number().ok_or(GeometryError::BadCoordinate)?;
        let y = comps[1].as_number().ok_or(GeometryError::BadCoordinate)?;
        out.push([x, y]);
    }
    Ok(out)
}

/// A 2-D profile area: one outer boundary ring plus zero or more hole
/// rings, all counter-clockwise, none with a duplicated closing vertex.
///
/// The mesh vertex order of a swept solid concatenates the rings
/// (outer first, then each hole), so a ring point's index is its ring
/// offset plus its position within the ring.
struct ProfileArea {
    outer: Vec<[f64; 2]>,
    holes: Vec<Vec<[f64; 2]>>,
}

impl ProfileArea {
    /// Total number of boundary points across all rings.
    fn point_count(&self) -> usize {
        self.outer.len() + self.holes.iter().map(Vec::len).sum::<usize>()
    }

    /// The rings in mesh-vertex order: outer first, then each hole.
    fn rings(&self) -> impl Iterator<Item = &Vec<[f64; 2]>> {
        core::iter::once(&self.outer).chain(self.holes.iter())
    }

    /// Whether `other` has the same ring count and per-ring point count
    /// (so the two can be lofted point-for-point).
    fn same_topology(&self, other: &ProfileArea) -> bool {
        self.outer.len() == other.outer.len()
            && self.holes.len() == other.holes.len()
            && self
                .holes
                .iter()
                .zip(&other.holes)
                .all(|(a, b)| a.len() == b.len())
    }
}

/// Resolve an `IfcProfileDef` to its full [`ProfileArea`] — the outer
/// ring plus any inner (hole) rings.
///
/// Beyond the single-ring kinds of [`profile_ring`] this resolves:
/// * `IfcDerivedProfileDef(…, ParentProfile, Operator, Label)` — the
///   parent profile's area mapped by the 2-D Cartesian transformation
///   operator (translation / rotation / uniform or per-axis scale), and
///   `IfcMirroredProfileDef`, whose derived operator mirrors x.
/// * `IfcArbitraryProfileDefWithVoids(…, OuterCurve, InnerCurves)` — the
///   `InnerCurves : SET [1:?] OF IfcCurve` (attribute index 3) become
///   hole rings (IFC4 EXPRESS `IfcArbitraryProfileDefWithVoids`).
/// * `IfcCircleHollowProfileDef(…, Position, Radius, WallThickness)` —
///   an annulus: outer circle of `Radius` (index 3), inner circle of
///   `Radius − WallThickness` (index 4); the EXPRESS WR1 requires
///   `WallThickness < Radius`.
/// * `IfcRectangleHollowProfileDef(…, Position, XDim, YDim,
///   WallThickness, InnerFilletRadius, OuterFilletRadius)` — a
///   rectangular tube: the inner rectangle is `XDim − 2·WallThickness` ×
///   `YDim − 2·WallThickness` (`WallThickness` at index 5); the optional
///   `InnerFilletRadius` / `OuterFilletRadius` (indices 6/7) round the
///   inner / outer ring corners with tangent arcs (omitted → square).
///
/// Ring orientation is normalised: every returned ring is
/// counter-clockwise (holes are re-oriented during cap triangulation).
fn profile_area(step: &StepFile, profile_id: u64) -> Result<ProfileArea, GeometryError> {
    profile_area_depth(step, profile_id, 0)
}

/// Nesting bound for `IfcDerivedProfileDef.ParentProfile` chains.
const MAX_DERIVED_PROFILE_DEPTH: usize = 16;

/// Depth-tracked core of [`profile_area`] (`depth` counts derived-profile
/// indirections).
fn profile_area_depth(
    step: &StepFile,
    profile_id: u64,
    depth: usize,
) -> Result<ProfileArea, GeometryError> {
    let inst = step
        .get(profile_id)
        .ok_or(GeometryError::MissingInstance(profile_id))?;
    let mut area = match inst.keyword.as_str() {
        // IfcDerivedProfileDef(ProfileType, ProfileName, ParentProfile,
        // Operator : IfcCartesianTransformationOperator2D, Label): the
        // parent's area mapped by the 2-D operator. IfcMirroredProfileDef
        // derives its Operator (`*` on the wire) as the x-mirror
        // (Axis1 = (−1, 0), Axis2 = (0, 1), origin (0, 0), scale 1).
        "IFCDERIVEDPROFILEDEF" | "IFCMIRROREDPROFILEDEF" => {
            if depth >= MAX_DERIVED_PROFILE_DEPTH {
                return Err(GeometryError::Unsupported(inst.keyword.clone()));
            }
            let parent_id = inst
                .args
                .get(2)
                .and_then(Value::as_reference)
                .ok_or(GeometryError::BadProfile)?;
            let mut parent = profile_area_depth(step, parent_id, depth + 1)?;
            let map: Box<dyn Fn([f64; 2]) -> [f64; 2]> = if inst.keyword == "IFCMIRROREDPROFILEDEF"
            {
                Box::new(|p: [f64; 2]| [-p[0], p[1]])
            } else {
                let op_id = inst
                    .args
                    .get(3)
                    .and_then(Value::as_reference)
                    .ok_or(GeometryError::BadProfile)?;
                let xform = transformation_operator(step, op_id)?;
                Box::new(move |p: [f64; 2]| {
                    let q = xform.apply([p[0], p[1], 0.0]);
                    [q[0], q[1]]
                })
            };
            for ring in core::iter::once(&mut parent.outer).chain(parent.holes.iter_mut()) {
                for p in ring.iter_mut() {
                    *p = map(*p);
                }
            }
            parent
        }
        "IFCARBITRARYPROFILEDEFWITHVOIDS" => {
            let outer = profile_ring(step, profile_id)?;
            // InnerCurves : SET [1:?] OF IfcCurve (attribute index 3).
            let inner = inst
                .args
                .get(3)
                .and_then(Value::as_list)
                .ok_or(GeometryError::BadProfile)?;
            let mut holes = Vec::with_capacity(inner.len());
            for c in inner {
                let cid = c.as_reference().ok_or(GeometryError::BadProfile)?;
                let ring = close_ring(curve_points_2d(step, cid)?);
                if ring.len() < 3 {
                    return Err(GeometryError::BadProfile);
                }
                holes.push(ring);
            }
            ProfileArea { outer, holes }
        }
        "IFCCIRCLEHOLLOWPROFILEDEF" => {
            // (ProfileType, ProfileName, Position, Radius, WallThickness).
            let radius = inst
                .args
                .get(3)
                .and_then(Value::as_number)
                .ok_or(GeometryError::BadProfile)?;
            let wall = inst
                .args
                .get(4)
                .and_then(Value::as_number)
                .ok_or(GeometryError::BadProfile)?;
            if radius <= 0.0 || wall <= 0.0 || wall >= radius {
                return Err(GeometryError::BadProfile);
            }
            let pos = inst.args.get(2);
            let outer = positioned_profile_ring(step, pos, ellipse_ring(radius, radius))?;
            let r_in = radius - wall;
            let hole = positioned_profile_ring(step, pos, ellipse_ring(r_in, r_in))?;
            ProfileArea {
                outer,
                holes: vec![hole],
            }
        }
        "IFCRECTANGLEHOLLOWPROFILEDEF" => {
            // (ProfileType, ProfileName, Position, XDim, YDim,
            //  WallThickness, InnerFilletRadius, OuterFilletRadius).
            let xdim = inst
                .args
                .get(3)
                .and_then(Value::as_number)
                .ok_or(GeometryError::BadProfile)?;
            let ydim = inst
                .args
                .get(4)
                .and_then(Value::as_number)
                .ok_or(GeometryError::BadProfile)?;
            let wall = inst
                .args
                .get(5)
                .and_then(Value::as_number)
                .ok_or(GeometryError::BadProfile)?;
            // EXPRESS ValidWallThickness: WallThickness < XDim/2 ∧ < YDim/2.
            if wall <= 0.0 || wall >= xdim / 2.0 || wall >= ydim / 2.0 {
                return Err(GeometryError::BadProfile);
            }
            // InnerFilletRadius (6) / OuterFilletRadius (7): optional,
            // omitted → sharp. The EXPRESS ValidInnerRadius /
            // ValidOuterRadius rules bound each by half the ring it
            // rounds; the outer must clear the wall (OuterFilletRadius ≥
            // WallThickness keeps the wall constant round the bend, but
            // the schema only bounds it above, so any fitting value is
            // accepted).
            let fillet = |index: usize| -> Result<f64, GeometryError> {
                match inst.args.get(index).and_then(Value::as_number) {
                    None => Ok(0.0),
                    Some(r) if r >= 0.0 => Ok(r),
                    Some(_) => Err(GeometryError::BadProfile),
                }
            };
            let r_in = fillet(6)?;
            let r_out = fillet(7)?;
            let (ix, iy) = (xdim / 2.0 - wall, ydim / 2.0 - wall);
            if r_in > ix || r_in > iy || r_out > xdim / 2.0 || r_out > ydim / 2.0 {
                return Err(GeometryError::BadProfile);
            }
            let rect = |hx: f64, hy: f64, r: f64| {
                profiles::round_corners(&[
                    profiles::corner(-hx, -hy, r),
                    profiles::corner(hx, -hy, r),
                    profiles::corner(hx, hy, r),
                    profiles::corner(-hx, hy, r),
                ])
            };
            let pos = inst.args.get(2);
            let outer = positioned_profile_ring(step, pos, rect(xdim / 2.0, ydim / 2.0, r_out)?)?;
            let hole = positioned_profile_ring(step, pos, rect(ix, iy, r_in)?)?;
            ProfileArea {
                outer,
                holes: vec![hole],
            }
        }
        // Every single-ring profile kind (and the unsupported-keyword
        // error path) comes from profile_ring.
        _ => ProfileArea {
            outer: profile_ring(step, profile_id)?,
            holes: Vec::new(),
        },
    };
    if area.outer.len() < 3 {
        return Err(GeometryError::BadProfile);
    }
    // Normalise every ring counter-clockwise so wall winding and cap
    // triangulation see a consistent orientation regardless of how the
    // file authored its curves.
    make_ccw(&mut area.outer);
    for h in &mut area.holes {
        make_ccw(h);
    }
    Ok(area)
}

/// Resolve an `IfcProfileDef` to one or more [`ProfileArea`]s.
///
/// `IfcCompositeProfileDef(ProfileType, ProfileName, Profiles, Label)`
/// is the union of its component profiles (`Profiles : SET [2:?] OF
/// IfcProfileDef`, attribute index 2; the EXPRESS `NoRecursion` WHERE
/// rule forbids nested composites) — each component becomes its own
/// area, swept independently and merged. Every other profile kind
/// resolves to a single [`profile_area`].
fn profile_areas(step: &StepFile, profile_id: u64) -> Result<Vec<ProfileArea>, GeometryError> {
    let inst = step
        .get(profile_id)
        .ok_or(GeometryError::MissingInstance(profile_id))?;
    if inst.keyword != "IFCCOMPOSITEPROFILEDEF" {
        return Ok(vec![profile_area(step, profile_id)?]);
    }
    let profiles = inst
        .args
        .get(2)
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadProfile)?;
    if profiles.len() < 2 {
        return Err(GeometryError::BadProfile);
    }
    let mut areas = Vec::with_capacity(profiles.len());
    for p in profiles {
        let pid = p.as_reference().ok_or(GeometryError::BadProfile)?;
        // A nested composite falls through profile_area → profile_ring,
        // which surfaces it as Unsupported (the NoRecursion WHERE rule
        // forbids it anyway).
        areas.push(profile_area(step, pid)?);
    }
    Ok(areas)
}

/// Twice the signed area of a 2-D ring (positive when
/// counter-clockwise) — the shoelace sum.
fn signed_area_2x(ring: &[[f64; 2]]) -> f64 {
    let mut sum = 0.0;
    for i in 0..ring.len() {
        let a = ring[i];
        let b = ring[(i + 1) % ring.len()];
        sum += a[0] * b[1] - b[0] * a[1];
    }
    sum
}

/// Reverse a ring in place if it is clockwise.
fn make_ccw(ring: &mut [[f64; 2]]) {
    if signed_area_2x(ring) < 0.0 {
        ring.reverse();
    }
}

/// 2-D cross product of `(b − a)` × `(c − a)` — positive when `c` lies
/// to the left of the directed line `a → b`.
fn cross2(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

/// Largest ring [`ear_clip`] is used for (its cost grows with the square
/// of the point count on a ring that bounds a region; rings that do not
/// never reach it).
const EAR_CLIP_MAX_POINTS: usize = 1024;

/// Triangulate a [`ProfileArea`] cap — an outer polygon with holes.
/// Returned triangle indices address the concatenated ring points (outer
/// first, then each hole, matching [`ProfileArea::rings`]) and wind
/// counter-clockwise in the profile plane; coincident points are
/// addressed through the first of them.
///
/// This is plain computational geometry, not IFC semantics: the EXPRESS
/// schema defines the profile *area*; how the planar caps are decomposed
/// into triangles is an extraction choice. Two methods are tried in
/// turn:
///
/// 1. constrained Delaunay ([`cdt`]) under a work allowance linear in
///    the point count — well-shaped triangles for every input it handles
///    in linear time, which is all ordinary faces;
/// 2. the sweep-line triangulator ([`sweep`]): `O(n log n)` whatever the
///    shape, exact predicates, any touching configuration — for the
///    inputs the first method gives up on (too costly, or degenerate
///    beyond its tolerances).
///
/// A result is only accepted when its triangles add up to the outer
/// ring's area minus the holes' ([`RegionArea`]). A ring set that is not
/// a valid region — a ring crossing itself, a hole outside the outer
/// ring or across it, overlapping holes — is
/// [`GeometryError::BadProfile`], at the same `O(n log n)` cost as a
/// valid one.
fn triangulate_profile(area: &ProfileArea) -> Result<Vec<[u32; 3]>, GeometryError> {
    let mut pts: Vec<[f64; 2]> = Vec::with_capacity(area.point_count());
    let mut rings: Vec<Vec<u32>> = Vec::with_capacity(area.holes.len() + 1);
    for ring in area.rings() {
        let start = pts.len() as u32;
        pts.extend_from_slice(ring);
        rings.push((start..pts.len() as u32).collect());
    }
    let region = RegionArea::of(area);
    if let Ok(t) = cdt::triangulate(&pts, &rings)
        && region.is_covered_by(&pts, &t)
    {
        return Ok(t);
    }
    match sweep::triangulate(&pts, &rings) {
        Ok(t) if region.is_covered_by(&pts, &t) => Ok(t),
        _ => Err(GeometryError::BadProfile),
    }
}

/// The area a valid ring set bounds — the outer ring's area minus every
/// hole's — and the slack a triangulation of it is allowed. The outer
/// ring is the one of largest area, as it must be to enclose the others:
/// a file that lists a hole first, or flags the wrong bound as the outer
/// one, describes the same region.
///
/// Both triangulators fill the rings' edge set by the even-odd rule,
/// which is the region only when the rings are valid: each ring simple
/// (it may touch itself, not cross), every hole inside the outer ring,
/// no two holes overlapping. The triangle areas then add up to exactly
/// this figure. They do not when a ring crosses itself (the lobes of a
/// figure of eight cancel in the ring's signed area and add in the
/// fill; a part wound twice counts twice in the signed area and not at
/// all in the fill), when a hole lies outside the outer ring or across
/// it (the fill gains what the difference loses), or when two holes
/// overlap. One pass over the result therefore tells a valid ring set
/// from an invalid one, whichever triangulator produced it.
struct RegionArea {
    /// Twice the area.
    doubled: f64,
    slack: f64,
}

impl RegionArea {
    fn of(area: &ProfileArea) -> Self {
        // Areas are summed about the first point, so a ring set far from
        // the origin loses no digits to cancellation.
        let origin = area.outer.first().copied().unwrap_or([0.0, 0.0]);
        let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        let mut perimeter = 0.0;
        let mut ring_area = |ring: &[[f64; 2]]| -> f64 {
            let mut sum = 0.0;
            for i in 0..ring.len() {
                let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
                let (ax, ay) = (a[0] - origin[0], a[1] - origin[1]);
                let (bx, by) = (b[0] - origin[0], b[1] - origin[1]);
                sum += ax * by - bx * ay;
                perimeter += (bx - ax).abs() + (by - ay).abs();
                for k in 0..2 {
                    lo[k] = lo[k].min(a[k]);
                    hi[k] = hi[k].max(a[k]);
                }
            }
            sum.abs()
        };
        let mut largest = ring_area(&area.outer);
        let mut total = largest;
        for hole in &area.holes {
            let a = ring_area(hole);
            largest = largest.max(a);
            total += a;
        }
        let extent = (hi[0] - lo[0]).max(hi[1] - lo[1]).max(0.0);
        Self {
            doubled: 2.0 * largest - total,
            // Rounding of the two sums, plus what merging points closer
            // than 1e-12 of the extent (the Delaunay construction does)
            // can move the boundary by.
            slack: 1e-9 * total + 8e-12 * extent * perimeter,
        }
    }

    /// Whether `tris` (counter-clockwise, over `pts`) add up to the
    /// region's area.
    fn is_covered_by(&self, pts: &[[f64; 2]], tris: &[[u32; 3]]) -> bool {
        let mut sum = 0.0;
        for t in tris {
            let (a, b, c) = (pts[t[0] as usize], pts[t[1] as usize], pts[t[2] as usize]);
            sum += (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        }
        // A sum that is not finite fails the comparison.
        self.doubled > 0.0 && (sum - self.doubled).abs() <= self.slack
    }
}

/// Ear-clip a (weakly) simple counter-clockwise polygon into triangles
/// over the vertices' original indices. Bridge splices duplicate
/// vertices, so containment tests skip points coincident with the ear's
/// corners. A degenerate pass (no strict ear found) drops the flattest
/// vertex to guarantee termination on collinear spurs.
fn ear_clip(mut poly: Vec<(u32, [f64; 2])>) -> Result<Vec<[u32; 3]>, GeometryError> {
    if poly.len() < 3 {
        return Err(GeometryError::BadProfile);
    }
    // Scale-relative epsilon for area / orientation comparisons.
    let scale = poly
        .iter()
        .map(|(_, p)| p[0].abs().max(p[1].abs()))
        .fold(1.0f64, f64::max);
    let eps = 1e-12 * scale * scale;

    let mut tris: Vec<[u32; 3]> = Vec::with_capacity(poly.len().saturating_sub(2));
    while poly.len() > 3 {
        let n = poly.len();
        let mut clipped = false;
        for i in 0..n {
            let prev = poly[(i + n - 1) % n];
            let cur = poly[i];
            let next = poly[(i + 1) % n];
            let cr = cross2(prev.1, cur.1, next.1);
            if cr <= eps {
                continue; // reflex or flat corner: not an ear
            }
            if any_point_inside(&poly, prev.1, cur.1, next.1, eps) {
                continue;
            }
            tris.push([prev.0, cur.0, next.0]);
            poly.remove(i);
            clipped = true;
            break;
        }
        if !clipped {
            // No strict ear (collinear spur / duplicated bridge run):
            // drop the flattest corner to make progress; emit it only if
            // it has real area.
            let n = poly.len();
            let (mut flat_i, mut flat_cr) = (0usize, f64::INFINITY);
            for i in 0..n {
                let cr = cross2(poly[(i + n - 1) % n].1, poly[i].1, poly[(i + 1) % n].1).abs();
                if cr < flat_cr {
                    flat_cr = cr;
                    flat_i = i;
                }
            }
            if flat_cr > eps {
                // Nothing flat and no ear: the polygon is malformed
                // (self-intersecting profile) — stop rather than loop.
                return Err(GeometryError::BadProfile);
            }
            poly.remove(flat_i);
            if poly.len() < 3 {
                break;
            }
        }
    }
    if poly.len() == 3 {
        let cr = cross2(poly[0].1, poly[1].1, poly[2].1);
        if cr.abs() > eps {
            tris.push([poly[0].0, poly[1].0, poly[2].0]);
        }
    }
    if tris.is_empty() {
        return Err(GeometryError::BadProfile);
    }
    Ok(tris)
}

/// `true` when any polygon vertex other than the ear's own corners lies
/// inside (or on the boundary of) triangle `a b c`.
fn any_point_inside(
    poly: &[(u32, [f64; 2])],
    a: [f64; 2],
    b: [f64; 2],
    c: [f64; 2],
    eps: f64,
) -> bool {
    let same =
        |u: [f64; 2], v: [f64; 2]| (u[0] - v[0]).abs() < 1e-12 && (u[1] - v[1]).abs() < 1e-12;
    for &(_, p) in poly {
        // Skip the corners themselves and their bridge duplicates.
        if same(p, a) || same(p, b) || same(p, c) {
            continue;
        }
        let d1 = cross2(a, b, p);
        let d2 = cross2(b, c, p);
        let d3 = cross2(c, a, p);
        if d1 >= -eps && d2 >= -eps && d3 >= -eps {
            return true;
        }
    }
    false
}

/// The sweep-line triangulation alone (see [`triangulate_profile`]).
fn sweep_profile(area: &ProfileArea) -> Result<Vec<[u32; 3]>, GeometryError> {
    let mut pts: Vec<[f64; 2]> = Vec::with_capacity(area.point_count());
    let mut rings: Vec<Vec<u32>> = Vec::with_capacity(area.holes.len() + 1);
    for ring in area.rings() {
        let start = pts.len() as u32;
        pts.extend_from_slice(ring);
        rings.push((start..pts.len() as u32).collect());
    }
    match sweep::triangulate(&pts, &rings) {
        Ok(t) if RegionArea::of(area).is_covered_by(&pts, &t) => Ok(t),
        _ => Err(GeometryError::BadProfile),
    }
}

/// Drop a duplicated closing vertex from a profile ring (an `IfcPolyline`
/// outer curve commonly repeats its first point as the last), so the
/// extrusion side-wall loop does not generate a degenerate quad.
fn close_ring(mut ring: Vec<[f64; 2]>) -> Vec<[f64; 2]> {
    if ring.len() >= 2 {
        let first = ring[0];
        let last = ring[ring.len() - 1];
        let eq = (first[0] - last[0]).abs() < 1e-12 && (first[1] - last[1]).abs() < 1e-12;
        if eq {
            ring.pop();
        }
    }
    ring
}

/// A 2-D affine placement (the profile-plane analogue of [`Transform`]):
/// an origin plus the orthonormal `x_axis` / `y_axis` of an
/// `IfcAxis2Placement2D`.
struct Placement2D {
    origin: [f64; 2],
    x_axis: [f64; 2],
    y_axis: [f64; 2],
}

impl Placement2D {
    /// Map a local 2-D point into the placement's parent plane.
    fn apply(&self, p: [f64; 2]) -> [f64; 2] {
        [
            self.origin[0] + self.x_axis[0] * p[0] + self.y_axis[0] * p[1],
            self.origin[1] + self.x_axis[1] * p[0] + self.y_axis[1] * p[1],
        ]
    }
}

/// Build the 2-D affine of an `IfcAxis2Placement2D(Location,
/// RefDirection)`. The X axis is `RefDirection` normalised (default world
/// +X); Y is the 90° counter-clockwise rotation of X (EXPRESS
/// `IfcBuild2Axes`).
fn axis2_placement_2d(step: &StepFile, id: u64) -> Result<Placement2D, GeometryError> {
    let inst = step.get(id).ok_or(GeometryError::MissingInstance(id))?;
    if inst.keyword != "IFCAXIS2PLACEMENT2D" {
        return Err(GeometryError::BadProfile);
    }
    let loc = cartesian_point(step, inst.args.first())?;
    let origin = [loc[0], loc[1]];
    // RefDirection (index 1) → X axis; default world +X.
    let x_axis = match direction(step, inst.args.get(1))? {
        Some(d) => {
            let mag = (d[0] * d[0] + d[1] * d[1]).sqrt();
            if mag > 0.0 {
                [d[0] / mag, d[1] / mag]
            } else {
                [1.0, 0.0]
            }
        }
        None => [1.0, 0.0],
    };
    // Y = 90° CCW rotation of X (EXPRESS IfcBuild2Axes: [-X.y, X.x]).
    let y_axis = [-x_axis[1], x_axis[0]];
    Ok(Placement2D {
        origin,
        x_axis,
        y_axis,
    })
}

/// Walk an `IfcConnectedFaceSet` (or its `IfcClosedShell` / `IfcOpenShell`
/// subtypes), triangulating each member `IfcFace` into `triangles`
/// against the shared `pool`. `CfsFaces` is attribute index 0.
fn connected_face_set(
    step: &StepFile,
    shell_id: u64,
    pool: &mut VertexPool,
    triangles: &mut Vec<[u32; 3]>,
) -> Result<(), GeometryError> {
    let inst = step
        .get(shell_id)
        .ok_or(GeometryError::MissingInstance(shell_id))?;
    match inst.keyword.as_str() {
        "IFCCLOSEDSHELL" | "IFCOPENSHELL" | "IFCCONNECTEDFACESET" => {}
        other => return Err(GeometryError::Unsupported(other.to_string())),
    }
    let faces = inst
        .args
        .first()
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadCoordinates)?;
    for face_ref in faces {
        let face_id = face_ref
            .as_reference()
            .ok_or(GeometryError::BadCoordinates)?;
        face(step, face_id, pool, triangles)?;
    }
    Ok(())
}

/// Triangulate one `IfcFace`: pick its outer bound (the
/// `IfcFaceOuterBound` if any, else the first `IfcFaceBound`), gather
/// the remaining bounds as inner (hole) loops, and triangulate the
/// polygon-with-holes. `Bounds` is attribute index 0;
/// `IfcFaceBound.Bound` (the loop) is its attribute index 0.
///
/// A single convex outer loop takes the fan fast path (the historical
/// behaviour); a concave loop or a face with inner bounds is projected
/// onto its own plane (Newell normal) and triangulated hole-aware
/// through the shared [`triangulate_profile`] machinery, so face holes
/// are left open instead of being covered.
///
/// Per-bound `Orientation` flags ARE applied (face-orientation digest
/// §2.1): a bound whose `Orientation` is FALSE contributes its loop in
/// **reverse** of the stored vertex order, so the effective winding —
/// and hence the Newell normal / triangle orientation — matches the
/// face sense. For an `IfcFaceSurface`, `SameSense` relates the face
/// normal to the underlying *surface* normal (§2.3); the bound winding
/// is already expressed relative to the face, so the planar
/// tessellation applies `Orientation` only and `SameSense` does not
/// flip the loop-derived triangles.
fn face(
    step: &StepFile,
    face_id: u64,
    pool: &mut VertexPool,
    triangles: &mut Vec<[u32; 3]>,
) -> Result<(), GeometryError> {
    let inst = step
        .get(face_id)
        .ok_or(GeometryError::MissingInstance(face_id))?;
    // IfcFace (and the IfcFaceSurface / IfcAdvancedFace subtypes) carry
    // Bounds at index 0; IfcFaceSurface adds FaceSurface (1) and
    // SameSense (2) *after* it, so the index is stable.
    // A curved FaceSurface (anything but an IfcPlane) routes the loops
    // through the parameter-space trimmer; `SameSense` (index 2) then
    // decides which side of the surface normal is outward.
    let mut curved: Option<(u64, bool)> = None;
    match inst.keyword.as_str() {
        "IFCFACE" => {}
        "IFCFACESURFACE" | "IFCADVANCEDFACE" => {
            let sid = inst
                .args
                .get(1)
                .and_then(Value::as_reference)
                .ok_or(GeometryError::BadCoordinates)?;
            let surface = step.get(sid).ok_or(GeometryError::MissingInstance(sid))?;
            if surface.keyword != "IFCPLANE" {
                let same_sense = !matches!(inst.args.get(2).and_then(Value::as_enum), Some("F"));
                curved = Some((sid, same_sense));
            }
        }
        other => return Err(GeometryError::Unsupported(other.to_string())),
    }
    let bounds = inst
        .args
        .first()
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadCoordinates)?;
    if bounds.is_empty() {
        return Err(GeometryError::BadCoordinates);
    }

    // Prefer the IfcFaceOuterBound as the outer loop; fall back to the
    // first bound. (A face may carry just one untyped IfcFaceBound for
    // its outer loop.) Every other bound is an inner (hole) loop.
    let mut bound_ids: Vec<u64> = Vec::with_capacity(bounds.len());
    for b in bounds {
        let Some(bid) = b.as_reference() else {
            continue;
        };
        // Validate existence early for a precise error.
        step.get(bid).ok_or(GeometryError::MissingInstance(bid))?;
        bound_ids.push(bid);
    }
    if bound_ids.is_empty() {
        return Err(GeometryError::BadCoordinates);
    }
    // A bound whose loop is an IfcVertexLoop marks a face with no edge
    // boundary there: on a closed curved surface (a whole sphere, a
    // whole torus) the surface's own extent is the outer boundary, and
    // every edge / poly loop left is a hole in it.
    if let Some((sid, same_sense)) = curved {
        let is_vertex_loop = |bid: u64| -> bool {
            step.get(bid)
                .and_then(|b| b.args.first().and_then(Value::as_reference))
                .and_then(|lid| step.get(lid))
                .is_some_and(|l| l.keyword == "IFCVERTEXLOOP")
        };
        if bound_ids.iter().any(|&bid| is_vertex_loop(bid)) {
            bound_ids.retain(|&bid| !is_vertex_loop(bid));
            let surface = surfaces::ParamSurface::from_id(step, sid)?;
            let mut loops: Vec<Vec<trim::LoopVertex>> = Vec::with_capacity(bound_ids.len());
            for bid in bound_ids {
                let b = step.get(bid).ok_or(GeometryError::MissingInstance(bid))?;
                let loop_id = b
                    .args
                    .first()
                    .and_then(Value::as_reference)
                    .ok_or(GeometryError::BadCoordinates)?;
                let mut l = interned_loop(step, loop_id, pool)?;
                if matches!(b.args.get(1).and_then(Value::as_enum), Some("F")) {
                    l.reverse();
                }
                loops.push(
                    l.iter()
                        .map(|&(id, p)| trim::LoopVertex { id, p })
                        .collect(),
                );
            }
            return trim::tessellate_closed_surface_face(
                &surface,
                surface.step(),
                sid,
                &loops,
                same_sense,
                pool,
                triangles,
            );
        }
    }
    let outer_pos = bound_ids
        .iter()
        .position(|&bid| {
            step.get(bid)
                .is_some_and(|b| b.keyword == "IFCFACEOUTERBOUND")
        })
        .unwrap_or(0);
    let outer_bid = bound_ids.remove(outer_pos);

    // IfcFaceBound(Bound : IfcLoop, Orientation : IfcBoolean): Bound is
    // attribute index 0, Orientation index 1. Orientation FALSE means
    // the loop's effective direction is the REVERSE of its stored
    // vertex order (digest §2.1); a missing/derived flag reads TRUE.
    let bound_parts = |bid: u64| -> Result<(u64, bool), GeometryError> {
        let inst = step.get(bid).ok_or(GeometryError::MissingInstance(bid))?;
        let loop_id = inst
            .args
            .first()
            .and_then(Value::as_reference)
            .ok_or(GeometryError::BadCoordinates)?;
        let same_order = !matches!(inst.args.get(1).and_then(Value::as_enum), Some("F"));
        Ok((loop_id, same_order))
    };

    // Intern the outer loop (encounter order — this keeps the pooled
    // vertex numbering identical to the historical fan path), applying
    // the effective direction.
    let (outer_loop_id, outer_same) = bound_parts(outer_bid)?;
    let mut outer = interned_loop(step, outer_loop_id, pool)?;
    if !outer_same {
        outer.reverse();
    }

    // Inner bounds → hole loops (same orientation handling; the
    // hole-aware triangulator additionally normalises hole winding
    // against the outer loop's plane).
    let mut holes: Vec<Vec<(u32, [f64; 3])>> = Vec::with_capacity(bound_ids.len());
    for bid in bound_ids {
        let (loop_id, same) = bound_parts(bid)?;
        let mut hole = interned_loop(step, loop_id, pool)?;
        if !same {
            hole.reverse();
        }
        holes.push(hole);
    }

    if let Some((sid, same_sense)) = curved {
        let surface = surfaces::ParamSurface::from_id(step, sid)?;
        let to_loop = |l: &[(u32, [f64; 3])]| -> Vec<trim::LoopVertex> {
            l.iter()
                .map(|&(id, p)| trim::LoopVertex { id, p })
                .collect()
        };
        let mut loops: Vec<Vec<trim::LoopVertex>> = Vec::with_capacity(holes.len() + 1);
        loops.push(to_loop(&outer));
        for h in &holes {
            loops.push(to_loop(h));
        }
        return trim::tessellate_curved_face(
            &surface,
            surface.step(),
            sid,
            &loops,
            same_sense,
            pool,
            triangles,
        );
    }

    triangulate_face_3d(&outer, &holes, triangles)
}

/// Triangulate one planar 3-D polygon-with-holes into `triangles`,
/// where every loop vertex carries its final mesh index.
///
/// A convex hole-free loop takes the fan fast path; otherwise the loops
/// are projected onto the polygon plane (Newell normal — robust for
/// slightly non-planar loops) and triangulated hole-aware through
/// [`triangulate_profile`]. Shared by the faceted-Brep `IfcFace` walk
/// and the `IfcIndexedPolygonalFace(WithVoids)` evaluation.
fn triangulate_face_3d(
    outer: &[(u32, [f64; 3])],
    holes: &[Vec<(u32, [f64; 3])>],
    triangles: &mut Vec<[u32; 3]>,
) -> Result<(), GeometryError> {
    if holes.is_empty() && convex_loop(outer) {
        // Fan from the first vertex — the planar convex fast path.
        for w in outer[1..].windows(2) {
            triangles.push([outer[0].0, w[0].0, w[1].0]);
        }
        return Ok(());
    }

    // Project the face onto its own plane and triangulate hole-aware.
    let pts3: Vec<[f64; 3]> = outer.iter().map(|&(_, p)| p).collect();
    let n = newell_normal(&pts3);
    if no_net_area(n, loop_perimeter(outer)) {
        return Err(GeometryError::BadCoordinates);
    }
    let Some(n) = normalise(n) else {
        return Err(GeometryError::BadCoordinates);
    };
    // In-plane orthonormal basis (u, v) with v = n × u, so the outer
    // loop projects counter-clockwise (the Newell normal is the side the
    // loop winds counter-clockwise around).
    let seed = if n[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let d = dot_raw(seed, n);
    let u = normalise([seed[0] - d * n[0], seed[1] - d * n[1], seed[2] - d * n[2]])
        .unwrap_or([1.0, 0.0, 0.0]);
    let v = cross_raw(n, u);
    let origin = pts3[0];
    let project = |p: [f64; 3]| -> [f64; 2] {
        let r = [p[0] - origin[0], p[1] - origin[1], p[2] - origin[2]];
        [dot_raw(r, u), dot_raw(r, v)]
    };

    // Build the profile area; the mesh indices are carried in a parallel
    // concatenated table so triangulator output maps back to the mesh.
    let mut index_table: Vec<u32> = outer.iter().map(|&(i, _)| i).collect();
    let outer_2d: Vec<[f64; 2]> = outer.iter().map(|&(_, p)| project(p)).collect();
    let mut hole_2d: Vec<Vec<[f64; 2]>> = Vec::with_capacity(holes.len());
    for hole in holes {
        let mut ring: Vec<[f64; 2]> = hole.iter().map(|&(_, p)| project(p)).collect();
        let mut ids: Vec<u32> = hole.iter().map(|&(i, _)| i).collect();
        // triangulate_profile expects counter-clockwise hole rings.
        if signed_area_2x(&ring) < 0.0 {
            ring.reverse();
            ids.reverse();
        }
        hole_2d.push(ring);
        index_table.extend(ids);
    }
    let area = ProfileArea {
        outer: outer_2d,
        holes: hole_2d,
    };
    let cap = triangulate_profile(&area)?;
    for [a, b, c] in cap {
        triangles.push([
            index_table[a as usize],
            index_table[b as usize],
            index_table[c as usize],
        ]);
    }
    Ok(())
}

/// Resolve one `IfcPolyLoop` (`Polygon : LIST [3:?] OF
/// IfcCartesianPoint`, attribute index 0) into `(pooled vertex index,
/// position)` pairs, interning each point through the shared `pool`;
/// or one `IfcEdgeLoop` (`EdgeList : LIST [1:?] OF IfcOrientedEdge`)
/// by chaining its edges' sampled runs (see [`edge_run`]) — each
/// oriented edge contributes its run (reversed when `Orientation` is
/// FALSE) minus its last vertex, which the next edge starts with
/// (`IfcLoopHeadToTail`). A vertex loop (`IfcVertexLoop`) has no
/// area and is surfaced as `Unsupported`.
fn interned_loop(
    step: &StepFile,
    loop_id: u64,
    pool: &mut VertexPool,
) -> Result<Vec<(u32, [f64; 3])>, GeometryError> {
    let inst = step
        .get(loop_id)
        .ok_or(GeometryError::MissingInstance(loop_id))?;
    if inst.keyword == "IFCEDGELOOP" {
        let edges = inst
            .args
            .first()
            .and_then(Value::as_list)
            .ok_or(GeometryError::BadCoordinates)?;
        let mut out: Vec<(u32, [f64; 3])> = Vec::new();
        for e in edges {
            let eid = e.as_reference().ok_or(GeometryError::BadCoordinates)?;
            let einst = step.get(eid).ok_or(GeometryError::MissingInstance(eid))?;
            // IfcOrientedEdge(EdgeStart*, EdgeEnd*, EdgeElement, Orientation);
            // a bare edge (lenient) is taken as-is.
            let (element, forward) = if einst.keyword == "IFCORIENTEDEDGE" {
                let el = einst
                    .args
                    .get(2)
                    .and_then(Value::as_reference)
                    .ok_or(GeometryError::BadCoordinates)?;
                let fwd = !matches!(einst.args.get(3).and_then(Value::as_enum), Some("F"));
                (el, fwd)
            } else {
                (eid, true)
            };
            let mut run = edge_run(step, element, pool, 0)?;
            if !forward {
                run.reverse();
            }
            for &(idx, p) in &run[..run.len() - 1] {
                if !matches!(out.last(), Some(&(last, _)) if last == idx) {
                    out.push((idx, p));
                }
            }
        }
        // IsClosed: the last edge ends where the first began — drop a
        // duplicated closing vertex if the chain repeated it.
        if out.len() > 1 && out[0].0 == out[out.len() - 1].0 {
            out.pop();
        }
        if out.len() < 3 {
            return Err(GeometryError::IndexOutOfRange);
        }
        return Ok(out);
    }
    if inst.keyword != "IFCPOLYLOOP" {
        return Err(GeometryError::Unsupported(inst.keyword.clone()));
    }
    let polygon = inst
        .args
        .first()
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadCoordinates)?;
    if polygon.len() < 3 {
        return Err(GeometryError::IndexOutOfRange);
    }
    let mut out = Vec::with_capacity(polygon.len());
    for p in polygon {
        let pid = p.as_reference().ok_or(GeometryError::BadCoordinates)?;
        let idx = pool.intern(step, pid)?;
        out.push((idx, pool.positions[idx as usize]));
    }
    Ok(out)
}

/// Resolve an `IfcVertexPoint(VertexGeometry : IfcPoint)` to its pooled
/// vertex (the geometry must be an `IfcCartesianPoint`).
fn vertex_point(step: &StepFile, vid: u64, pool: &mut VertexPool) -> Result<u32, GeometryError> {
    let inst = step.get(vid).ok_or(GeometryError::MissingInstance(vid))?;
    if inst.keyword != "IFCVERTEXPOINT" {
        return Err(GeometryError::Unsupported(inst.keyword.clone()));
    }
    let pid = inst
        .args
        .first()
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadCoordinates)?;
    pool.intern(step, pid)
}

/// Nesting bound for `IfcSubedge.ParentEdge` / oriented-edge chains.
const MAX_EDGE_DEPTH: usize = 16;

/// The sampled vertex run of one `IfcEdge` in its own direction —
/// `EdgeStart` first, `EdgeEnd` last, interior samples between — cached
/// per edge id in the pool so the faces sharing the edge share the run.
///
/// * `IfcEdge(EdgeStart, EdgeEnd)` — a straight edge: the two vertices.
/// * `IfcEdgeCurve(EdgeStart, EdgeEnd, EdgeGeometry, SameSense)` — the
///   portion of `EdgeGeometry` between the vertices, traversed in the
///   curve's own sense when `SameSense` is TRUE, against it otherwise:
///   an `IfcLine` contributes no interior points; an unbounded
///   `IfcCircle` / `IfcEllipse` is sampled from the start vertex's
///   conic parameter to the end vertex's in that sense (coincident
///   vertices = the full conic); any bounded curve
///   ([`curve_points_3d`]) is sampled whole, reversed for `SameSense`
///   FALSE, and its end samples are replaced by the vertex points.
/// * `IfcSubedge(EdgeStart, EdgeEnd, ParentEdge)` — the parent's run
///   clipped to the samples between the sub-edge's vertices (nearest
///   parent samples), so a subdivided edge stays on its parent curve.
/// * `IfcOrientedEdge` — resolved through its element (reversed for
///   `Orientation` FALSE); not cached under its own id.
fn edge_run(
    step: &StepFile,
    edge_id: u64,
    pool: &mut VertexPool,
    depth: usize,
) -> Result<Vec<(u32, [f64; 3])>, GeometryError> {
    if let Some(run) = pool.edge_runs.get(&edge_id) {
        return Ok(run.clone());
    }
    if depth >= MAX_EDGE_DEPTH {
        return Err(GeometryError::BadCoordinates);
    }
    let inst = step
        .get(edge_id)
        .ok_or(GeometryError::MissingInstance(edge_id))?;
    let args = &inst.args;
    match inst.keyword.as_str() {
        "IFCORIENTEDEDGE" => {
            let el = args
                .get(2)
                .and_then(Value::as_reference)
                .ok_or(GeometryError::BadCoordinates)?;
            let mut run = edge_run(step, el, pool, depth + 1)?;
            if matches!(args.get(3).and_then(Value::as_enum), Some("F")) {
                run.reverse();
            }
            return Ok(run);
        }
        "IFCEDGE" | "IFCEDGECURVE" | "IFCSUBEDGE" => {}
        other => return Err(GeometryError::Unsupported(other.to_string())),
    }
    let start = vertex_point(
        step,
        args.first()
            .and_then(Value::as_reference)
            .ok_or(GeometryError::BadCoordinates)?,
        pool,
    )?;
    let end = vertex_point(
        step,
        args.get(1)
            .and_then(Value::as_reference)
            .ok_or(GeometryError::BadCoordinates)?,
        pool,
    )?;
    let (p_start, p_end) = (pool.positions[start as usize], pool.positions[end as usize]);
    let mut run: Vec<(u32, [f64; 3])> = vec![(start, p_start)];
    match inst.keyword.as_str() {
        "IFCEDGECURVE" => {
            let geom_id = args
                .get(2)
                .and_then(Value::as_reference)
                .ok_or(GeometryError::BadCoordinates)?;
            let same_sense = !matches!(args.get(3).and_then(Value::as_enum), Some("F"));
            let geom = step
                .get(geom_id)
                .ok_or(GeometryError::MissingInstance(geom_id))?;
            let interior: Vec<[f64; 3]> = match geom.keyword.as_str() {
                "IFCLINE" => Vec::new(),
                "IFCCIRCLE" | "IFCELLIPSE" => {
                    let conic = conic_3d(step, &geom.keyword, &geom.args)?;
                    let two_pi = 2.0 * core::f64::consts::PI;
                    let (u1, u2) = (conic.param_of(p_start), conic.param_of(p_end));
                    let mut sweep = if same_sense {
                        (u2 - u1).rem_euclid(two_pi)
                    } else {
                        (u1 - u2).rem_euclid(two_pi)
                    };
                    if sweep < 1e-9 {
                        sweep = two_pi;
                    }
                    let segments =
                        ((CIRCLE_SEGMENTS as f64 * sweep / two_pi).ceil() as usize).max(1);
                    let dir = if same_sense { 1.0 } else { -1.0 };
                    (1..segments)
                        .map(|i| conic.point_at(u1 + dir * sweep * (i as f64) / (segments as f64)))
                        .collect()
                }
                _ => {
                    let mut pts = curve_points_3d(step, geom_id, 0)?;
                    if !same_sense {
                        pts.reverse();
                    }
                    // Tolerate a bounded curve authored end-to-start.
                    if pts.len() > 1 && dist(pts[0], p_start) > dist(pts[pts.len() - 1], p_start) {
                        pts.reverse();
                    }
                    if pts.len() > 2 {
                        pts[1..pts.len() - 1].to_vec()
                    } else {
                        Vec::new()
                    }
                }
            };
            for p in interior {
                let idx = pool.push_raw(p);
                run.push((idx, p));
            }
        }
        "IFCSUBEDGE" => {
            let parent = args
                .get(2)
                .and_then(Value::as_reference)
                .ok_or(GeometryError::BadCoordinates)?;
            let parent_run = edge_run(step, parent, pool, depth + 1)?;
            let nearest = |p: [f64; 3]| {
                parent_run
                    .iter()
                    .enumerate()
                    .min_by(|a, b| {
                        dist(a.1.1, p)
                            .partial_cmp(&dist(b.1.1, p))
                            .unwrap_or(core::cmp::Ordering::Equal)
                    })
                    .map_or(0, |(i, _)| i)
            };
            let (a, b) = (nearest(p_start), nearest(p_end));
            if a < b {
                run.extend(parent_run[a + 1..b].iter().copied());
            } else if b < a {
                run.extend(parent_run[b + 1..a].iter().rev().copied());
            }
        }
        _ => {}
    }
    run.push((end, p_end));
    pool.edge_runs.insert(edge_id, run.clone());
    Ok(run)
}

/// Newell's method: the (unnormalised) plane normal of a closed 3-D
/// polygon — robust for slightly non-planar loops, and oriented so the
/// loop winds counter-clockwise when viewed from the normal's side.
fn newell_normal(pts: &[[f64; 3]]) -> [f64; 3] {
    let mut n = [0.0f64; 3];
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        n[0] += (a[1] - b[1]) * (a[2] + b[2]);
        n[1] += (a[2] - b[2]) * (a[0] + b[0]);
        n[2] += (a[0] - b[0]) * (a[1] + b[1]);
    }
    n
}

/// The length of a closed 3-D loop.
fn loop_perimeter(pts: &[(u32, [f64; 3])]) -> f64 {
    (0..pts.len())
        .map(|i| {
            let (a, b) = (pts[i].1, pts[(i + 1) % pts.len()].1);
            let e = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            dot_raw(e, e).sqrt()
        })
        .sum()
}

/// Whether a loop's Newell normal `n` (twice its area vector) is only
/// rounding: the loop is collapsed onto a line, or its lobes cancel as
/// those of a figure of eight do. Either way it has no plane.
fn no_net_area(n: [f64; 3], perimeter: f64) -> bool {
    // (A length that is not a number has none either.)
    let some = dot_raw(n, n).sqrt() > 1e-12 * perimeter * perimeter;
    !some
}

/// `true` when a 3-D loop is convex: every consecutive edge pair's
/// cross product points along the loop's Newell normal (within a
/// scale-relative tolerance, collinear corners allowed), and the loop
/// turns through one full revolution — a loop that only ever turns left
/// but goes around twice crosses itself.
fn convex_loop(pts: &[(u32, [f64; 3])]) -> bool {
    let pts3: Vec<[f64; 3]> = pts.iter().map(|&(_, p)| p).collect();
    let n = newell_normal(&pts3);
    let scale = pts3
        .iter()
        .map(|p| p[0].abs().max(p[1].abs()).max(p[2].abs()))
        .fold(1.0f64, f64::max);
    let eps = 1e-12 * scale * scale;
    let len = pts3.len();
    let corner = |i: usize| -> ([f64; 3], [f64; 3]) {
        let a = pts3[i];
        let b = pts3[(i + 1) % len];
        let c = pts3[(i + 2) % len];
        (
            [b[0] - a[0], b[1] - a[1], b[2] - a[2]],
            [c[0] - b[0], c[1] - b[1], c[2] - b[2]],
        )
    };
    let perimeter = loop_perimeter(pts);
    let unit = match normalise(n) {
        Some(unit) if !no_net_area(n, perimeter) => unit,
        // No net area: a loop collapsed onto a line (which the fan
        // renders as nothing), unless some corner does turn — then its
        // lobes cancel.
        _ => {
            let flat = (1e-9 * perimeter * perimeter).max(eps);
            return (0..len).all(|i| {
                let (e1, e2) = corner(i);
                let c = cross_raw(e1, e2);
                dot_raw(c, c).sqrt() <= flat
            });
        }
    };
    for i in 0..len {
        let (e1, e2) = corner(i);
        if dot_raw(cross_raw(e1, e2), n) < -eps {
            return false;
        }
    }
    // Every corner turns left (or not at all), so the turning angles
    // between successive edges add up to a whole number of revolutions:
    // one for a convex loop. Edges of rounding size (coincident points
    // a welded mesh leaves in a loop) have no direction and are passed
    // over.
    let edge = |i: usize| corner(i).0;
    let least = (1e-9 * perimeter).powi(2);
    let mut edges = (0..len).map(edge).filter(|&e| dot_raw(e, e) > least);
    let Some(first) = edges.next() else {
        return true;
    };
    let mut turned = 0.0;
    let mut last = first;
    for e in edges.chain(core::iter::once(first)) {
        turned += dot_raw(cross_raw(last, e), unit).atan2(dot_raw(last, e));
        last = e;
    }
    turned < 3.0 * core::f64::consts::PI
}

/// Resolve the `Coordinates` reference (the first face-set attribute) to
/// the `IfcCartesianPointList3D` point rows.
fn coordinates(
    step: &StepFile,
    coords_arg: Option<&Value>,
) -> Result<Vec<[f64; 3]>, GeometryError> {
    let id = coords_arg
        .and_then(Value::as_reference)
        .ok_or(GeometryError::BadCoordinates)?;
    let inst = step.get(id).ok_or(GeometryError::MissingInstance(id))?;
    if inst.keyword != "IFCCARTESIANPOINTLIST3D" {
        return Err(GeometryError::BadCoordinates);
    }
    // CoordList: LIST OF LIST [3:3] OF IfcLengthMeasure (index 0).
    let rows = inst
        .args
        .first()
        .and_then(Value::as_list)
        .ok_or(GeometryError::BadCoordinates)?;
    let mut out = Vec::with_capacity(rows.len());
    for row in rows {
        let comps = row.as_list().ok_or(GeometryError::BadCoordinate)?;
        if comps.len() != 3 {
            return Err(GeometryError::BadCoordinate);
        }
        let x = comps[0].as_number().ok_or(GeometryError::BadCoordinate)?;
        let y = comps[1].as_number().ok_or(GeometryError::BadCoordinate)?;
        let z = comps[2].as_number().ok_or(GeometryError::BadCoordinate)?;
        out.push([x, y, z]);
    }
    Ok(out)
}

/// Parse the optional `PnIndex` attribute into a flat one-based table,
/// or `None` when absent (`$`).
///
/// `PnIndex : LIST OF IfcPositiveInteger` — each entry is itself a
/// one-based row number into the point list; a `CoordIndex` value *i*
/// then selects `PnIndex[i]` (ISO 16739 §8.8.3.47).
fn pn_index(arg: Option<&Value>) -> Result<Option<Vec<usize>>, GeometryError> {
    match arg {
        None | Some(Value::Unset) => Ok(None),
        Some(Value::List(items)) => {
            let mut out = Vec::with_capacity(items.len());
            for it in items {
                let v = it.as_integer().ok_or(GeometryError::IndexOutOfRange)?;
                if v < 1 {
                    return Err(GeometryError::IndexOutOfRange);
                }
                out.push(v as usize);
            }
            Ok(Some(out))
        }
        Some(_) => Err(GeometryError::IndexOutOfRange),
    }
}

/// Turn one wire index value (a positive integer, one-based) into a
/// zero-based vertex index into a point list of length `n`, applying the
/// optional `PnIndex` indirection.
fn resolve_vertex(value: &Value, pn: &Option<Vec<usize>>, n: usize) -> Result<u32, GeometryError> {
    let raw = value.as_integer().ok_or(GeometryError::IndexOutOfRange)?;
    if raw < 1 {
        return Err(GeometryError::IndexOutOfRange);
    }
    let one_based = match pn {
        // CoordIndex selects PnIndex[i] (both one-based); the result is
        // the one-based point-list row.
        Some(table) => *table
            .get((raw - 1) as usize)
            .ok_or(GeometryError::IndexOutOfRange)?,
        None => raw as usize,
    };
    if one_based < 1 || one_based > n {
        return Err(GeometryError::IndexOutOfRange);
    }
    Ok((one_based - 1) as u32)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::parser::parse_step;

    fn wrap(data: &str) -> String {
        format!(
            "ISO-10303-21;\nHEADER;\n\
             FILE_DESCRIPTION((''),'2;1');\n\
             FILE_NAME('t.ifc','2026-06-12T00:00:00',('a'),('o'),'p','s','auth');\n\
             FILE_SCHEMA(('IFC4'));\nENDSEC;\nDATA;\n{data}\nENDSEC;\nEND-ISO-10303-21;\n"
        )
    }

    fn parse(data: &str) -> StepFile {
        parse_step(wrap(data).as_bytes()).expect("parse failed")
    }

    /// Nine-control-point rational quadratic B-spline: a full circle of
    /// radius `r` as four exact quarter arcs (weights `1, √2/2` alternating,
    /// knots `0..4` with end multiplicity 3, interior 2).
    fn nurbs_circle(first_id: u64, r: f64) -> String {
        let w = core::f64::consts::FRAC_1_SQRT_2;
        let pts = [
            (r, 0.0),
            (r, r),
            (0.0, r),
            (-r, r),
            (-r, 0.0),
            (-r, -r),
            (0.0, -r),
            (r, -r),
            (r, 0.0),
        ];
        let mut out = String::new();
        for (i, (x, y)) in pts.iter().enumerate() {
            out.push_str(&format!(
                "#{}=IFCCARTESIANPOINT(({x:?},{y:?}));\n",
                first_id + i as u64
            ));
        }
        let refs: Vec<String> = (0..9).map(|i| format!("#{}", first_id + i)).collect();
        out.push_str(&format!(
            "#{}=IFCRATIONALBSPLINECURVEWITHKNOTS(2,({}),.CIRCULAR_ARC.,.T.,.F.,(3,2,2,2,3),(0.,1.,2.,3.,4.),.UNSPECIFIED.,(1.,{w:?},1.,{w:?},1.,{w:?},1.,{w:?},1.));\n",
            first_id + 9,
            refs.join(",")
        ));
        out
    }

    /// Axis-aligned bounding box of a mesh.
    fn bbox(m: &TriMesh) -> ([f64; 3], [f64; 3]) {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for p in &m.positions {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        (lo, hi)
    }

    fn assert_bbox(m: &TriMesh, lo: [f64; 3], hi: [f64; 3]) {
        assert_bbox_tol(m, lo, hi, 1e-9);
    }

    /// Bounding-box pin with a tolerance — a polyline-sampled arc
    /// directrix has its end sections ⟂ the end chords (not the exact
    /// tangents) and mitred corners that overshoot the arc slightly.
    fn assert_bbox_tol(m: &TriMesh, lo: [f64; 3], hi: [f64; 3], tol: f64) {
        let (l, h) = bbox(m);
        for k in 0..3 {
            assert!((l[k] - lo[k]).abs() < tol, "min[{k}] {l:?} vs {lo:?}");
            assert!((h[k] - hi[k]).abs() < tol, "max[{k}] {h:?} vs {hi:?}");
        }
    }

    /// Every mesh edge is shared by exactly two triangles with opposite
    /// direction (a closed, consistently oriented 2-manifold).
    fn assert_watertight(m: &TriMesh) {
        let mut edges: std::collections::HashMap<(u32, u32), i32> =
            std::collections::HashMap::new();
        for t in &m.triangles {
            for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                let key = if a < b { (a, b) } else { (b, a) };
                *edges.entry(key).or_insert(0) += if a < b { 1 } else { -1 };
            }
        }
        let mut bad: Vec<String> = edges
            .iter()
            .filter(|(_, n)| **n != 0)
            .map(|(e, n)| {
                format!(
                    "edge {e:?} ({:?} → {:?}) count {n}",
                    m.positions[e.0 as usize], m.positions[e.1 as usize]
                )
            })
            .collect();
        bad.sort();
        assert!(
            bad.is_empty(),
            "{} unpaired edges, e.g.\n{}",
            bad.len(),
            bad[..bad.len().min(12)].join("\n")
        );
    }

    /// A 4 × 2 rectangle profile plus the X-direction, Y/Z references.
    const RECT_AND_DIRS: &str = "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,4.,2.);\n\
        #2=IFCDIRECTION((0.,0.,1.));\n#3=IFCDIRECTION((0.,1.,0.));\n\
        #4=IFCCARTESIANPOINT((0.,0.,0.));\n#5=IFCCARTESIANPOINT((5.,0.,0.));\n\
        #6=IFCPOLYLINE((#4,#5));\n";

    #[test]
    fn fixed_reference_sweep_along_a_line_is_a_prism_with_the_reference_as_profile_x() {
        // Profile +x follows the FixedReference (⟂ the tangent), +y is
        // tangent × x: the 4-wide profile axis lands along the
        // reference, the 2-high one along the third axis.
        let f = parse(&format!(
            "{RECT_AND_DIRS}\
             #10=IFCFIXEDREFERENCESWEPTAREASOLID(#1,$,#6,$,$,#2);\n\
             #11=IFCFIXEDREFERENCESWEPTAREASOLID(#1,$,#6,$,$,#3);\n\
             #12=IFCDIRECTRIXDERIVEDREFERENCESWEPTAREASOLID(#1,$,#6,$,$,#2);"
        ));
        let z_ref = tessellate_item(&f, 10).unwrap();
        assert_bbox(&z_ref, [0.0, -1.0, -2.0], [5.0, 1.0, 2.0]);
        assert!((z_ref.signed_volume() - 40.0).abs() < 1e-9);
        assert_watertight(&z_ref);
        let y_ref = tessellate_item(&f, 11).unwrap();
        assert_bbox(&y_ref, [0.0, -2.0, -1.0], [5.0, 2.0, 1.0]);
        assert!((y_ref.signed_volume() - 40.0).abs() < 1e-9);
        // The 4.3 directrix-derived subtype reads the same attributes.
        assert_eq!(tessellate_item(&f, 12).unwrap(), z_ref);
    }

    #[test]
    fn fixed_reference_sweep_mitres_polyline_corners_exactly() {
        // An L-shaped path: two 5-long legs meeting at a right angle,
        // reference +Z (⟂ the bend plane). The mitred prism volume is
        // exactly area × path length, and the mesh is watertight.
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,2.,2.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #4=IFCCARTESIANPOINT((0.,0.,0.));\n#5=IFCCARTESIANPOINT((5.,0.,0.));\n\
             #6=IFCCARTESIANPOINT((5.,5.,0.));\n\
             #7=IFCPOLYLINE((#4,#5,#6));\n\
             #10=IFCFIXEDREFERENCESWEPTAREASOLID(#1,$,#7,$,$,#2);",
        );
        let m = tessellate_item(&f, 10).unwrap();
        assert!(
            (m.signed_volume() - 40.0).abs() < 1e-9,
            "{}",
            m.signed_volume()
        );
        assert_bbox(&m, [0.0, -1.0, -1.0], [6.0, 5.0, 1.0]);
        assert_watertight(&m);
    }

    #[test]
    fn fixed_reference_sweep_along_an_arc_follows_pappus() {
        // A quarter-circle directrix of radius 10 with a centred 4 × 2
        // profile: V = A · R · θ (the centroid rides the directrix);
        // the inscribed polyline path is 0.07 % short.
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,4.,2.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #4=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #5=IFCAXIS2PLACEMENT3D(#4,$,$);\n\
             #6=IFCCIRCLE(#5,10.);\n\
             #7=IFCCARTESIANPOINT((10.,0.,0.));\n#8=IFCCARTESIANPOINT((0.,10.,0.));\n\
             #9=IFCTRIMMEDCURVE(#6,(#7),(#8),.T.,.CARTESIAN.);\n\
             #10=IFCFIXEDREFERENCESWEPTAREASOLID(#1,$,#9,$,$,#2);\n\
             #11=IFCFIXEDREFERENCESWEPTAREASOLID(#1,$,#6,IFCPARAMETERVALUE(0.),IFCPARAMETERVALUE(1.5707963267948966),#2);",
        );
        let m = tessellate_item(&f, 10).unwrap();
        let exact = 8.0 * 10.0 * core::f64::consts::FRAC_PI_2;
        let v = m.signed_volume();
        assert!((v - exact).abs() / exact < 2e-3, "{v} vs {exact}");
        assert_watertight(&m);
        // Reference +Z → the 4-wide axis is vertical, the 2-high one
        // radial: r ∈ [9, 11], z ∈ [−2, 2].
        assert_bbox_tol(&m, [0.0, 0.0, -2.0], [11.0, 11.0, 2.0], 0.07);
        for p in &m.positions {
            let r = (p[0] * p[0] + p[1] * p[1]).sqrt();
            assert!(r > 9.0 - 0.01 && r < 11.0 + 0.01, "{p:?}");
        }
        // The same arc expressed as a full circle plus parameter trims.
        let trimmed = tessellate_item(&f, 11).unwrap();
        assert!((trimmed.signed_volume() - v).abs() < 1e-6);
    }

    #[test]
    fn fixed_reference_sweep_around_a_closed_circle_is_a_ring() {
        // A full-circle directrix wraps seamlessly: no caps, and the
        // volume is A · 2πR (polygonal path).
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,4.,2.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #4=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #5=IFCAXIS2PLACEMENT3D(#4,$,$);\n\
             #6=IFCCIRCLE(#5,10.);\n\
             #10=IFCFIXEDREFERENCESWEPTAREASOLID(#1,$,#6,$,$,#2);",
        );
        let m = tessellate_item(&f, 10).unwrap();
        assert_eq!(m.vertex_count(), 48 * 4);
        assert_eq!(m.triangle_count(), 48 * 4 * 2);
        assert_watertight(&m);
        let n = CIRCLE_SEGMENTS as f64;
        let path = 2.0 * n * 10.0 * (core::f64::consts::PI / n).sin();
        assert!((m.signed_volume() - 8.0 * path).abs() < 1e-6);
    }

    #[test]
    fn surface_curve_sweep_takes_the_reference_surface_normal() {
        // Along a straight line on a plane whose normal is +Z the
        // surface-curve sweep equals the fixed-reference sweep with +Z;
        // around a circle on a coaxial cylinder the normal is radial,
        // so the 4-wide profile axis goes radial (r ∈ [6, 14]) and the
        // 2-high one vertical.
        let f = parse(&format!(
            "{RECT_AND_DIRS}\
             #7=IFCAXIS2PLACEMENT3D(#4,$,$);\n\
             #8=IFCPLANE(#7);\n\
             #9=IFCCYLINDRICALSURFACE(#7,10.);\n\
             #10=IFCSURFACECURVESWEPTAREASOLID(#1,$,#6,$,$,#8);\n\
             #11=IFCFIXEDREFERENCESWEPTAREASOLID(#1,$,#6,$,$,#2);\n\
             #12=IFCCIRCLE(#7,10.);\n\
             #13=IFCSURFACECURVESWEPTAREASOLID(#1,$,#12,$,$,#9);\n\
             #14=IFCSPHERICALSURFACE(#7,10.);\n\
             #15=IFCSURFACECURVESWEPTAREASOLID(#1,$,#12,$,$,#14);\n\
             #16=IFCTOROIDALSURFACE(#7,7.,3.);\n\
             #17=IFCSURFACECURVESWEPTAREASOLID(#1,$,#12,$,$,#16);\n\
             #18=IFCBSPLINESURFACEWITHKNOTS(1,1,((#4,#4),(#4,#4)),.PLANE_SURF.,.F.,.F.,.F.,(2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.);\n\
             #19=IFCSURFACECURVESWEPTAREASOLID(#1,$,#12,$,$,#18);"
        ));
        assert_eq!(
            tessellate_item(&f, 10).unwrap(),
            tessellate_item(&f, 11).unwrap()
        );
        let ring = tessellate_item(&f, 13).unwrap();
        assert_bbox_tol(&ring, [-12.0, -12.0, -1.0], [12.0, 12.0, 1.0], 0.01);
        for p in &ring.positions {
            let r = (p[0] * p[0] + p[1] * p[1]).sqrt();
            assert!(r > 8.0 - 0.01 && r < 12.0 + 0.01, "{p:?}");
        }
        assert_watertight(&ring);
        // On the equator of a sphere / the outer equator of a torus
        // (major 7 + minor 3 = 10) the normal is the same outward radial.
        for id in [15, 17] {
            let other = tessellate_item(&f, id).unwrap();
            assert_eq!(other.triangles, ring.triangles);
            for (a, b) in other.positions.iter().zip(&ring.positions) {
                assert!(dist(*a, *b) < 1e-9, "#{id}: {a:?} vs {b:?}");
            }
        }
        // Other reference surfaces are surfaced by keyword.
        assert_eq!(
            tessellate_item(&f, 19).unwrap_err(),
            GeometryError::Unsupported("IFCBSPLINESURFACEWITHKNOTS".to_string())
        );
    }

    #[test]
    fn directrix_sweep_length_measures_trim_along_the_path() {
        // IFC 4.3 IfcCurveMeasureSelect: IFCLENGTHMEASURE trims by
        // distance along the directrix; IFCPARAMETERVALUE on a polyline
        // has no defined parameterisation and is refused.
        let f = parse(&format!(
            "{RECT_AND_DIRS}\
             #10=IFCFIXEDREFERENCESWEPTAREASOLID(#1,$,#6,IFCLENGTHMEASURE(1.),IFCLENGTHMEASURE(3.5),#2);\n\
             #11=IFCFIXEDREFERENCESWEPTAREASOLID(#1,$,#6,IFCPARAMETERVALUE(0.),IFCPARAMETERVALUE(1.),#2);\n\
             #12=IFCFIXEDREFERENCESWEPTAREASOLID(#1,$,#6,IFCLENGTHMEASURE(4.),IFCLENGTHMEASURE(2.),#2);"
        ));
        let m = tessellate_item(&f, 10).unwrap();
        assert_bbox(&m, [1.0, -1.0, -2.0], [3.5, 1.0, 2.0]);
        assert!((m.signed_volume() - 20.0).abs() < 1e-9);
        assert!(matches!(
            tessellate_item(&f, 11).unwrap_err(),
            GeometryError::Unsupported(k) if k == "IFCPOLYLINE(StartParam/EndParam)"
        ));
        assert_eq!(
            tessellate_item(&f, 12).unwrap_err(),
            GeometryError::BadProfile
        );
    }

    #[test]
    fn directrix_sweep_rejects_a_reference_along_the_tangent_and_applies_position() {
        let f = parse(&format!(
            "{RECT_AND_DIRS}\
             #7=IFCDIRECTION((1.,0.,0.));\n\
             #10=IFCFIXEDREFERENCESWEPTAREASOLID(#1,$,#6,$,$,#7);\n\
             #8=IFCCARTESIANPOINT((0.,0.,100.));\n\
             #9=IFCAXIS2PLACEMENT3D(#8,$,$);\n\
             #11=IFCFIXEDREFERENCESWEPTAREASOLID(#1,#9,#6,$,$,#2);"
        ));
        assert_eq!(
            tessellate_item(&f, 10).unwrap_err(),
            GeometryError::BadProfile
        );
        let m = tessellate_item(&f, 11).unwrap();
        assert_bbox(&m, [0.0, -1.0, 98.0], [5.0, 1.0, 102.0]);
    }

    /// A unit cube `[0,1]³` as an `IfcAdvancedBrep` of six planar
    /// `IfcAdvancedFace`s over `IfcPlane`s, bounded by `IfcEdgeLoop`s of
    /// `IfcOrientedEdge`s that share twelve `IfcEdgeCurve`s (`IfcLine`
    /// geometry) between eight `IfcVertexPoint`s. Instance ids: points
    /// 1–8, vertices 11–18, lines 21–32 (+ their placements), edge
    /// curves 41–52, oriented edges 100+, loops / bounds / faces 200+,
    /// shell 300, brep 301.
    fn cube_advanced_brep() -> String {
        let corners = [
            (0., 0., 0.),
            (1., 0., 0.),
            (1., 1., 0.),
            (0., 1., 0.),
            (0., 0., 1.),
            (1., 0., 1.),
            (1., 1., 1.),
            (0., 1., 1.),
        ];
        let mut s = String::new();
        for (i, (x, y, z)) in corners.iter().enumerate() {
            s.push_str(&format!(
                "#{}=IFCCARTESIANPOINT(({x:?},{y:?},{z:?}));\n",
                i + 1
            ));
            s.push_str(&format!("#{}=IFCVERTEXPOINT(#{});\n", i + 11, i + 1));
        }
        // Edges (start, end) by corner index: 4 bottom, 4 top, 4 vertical.
        let edges = [
            (0, 1),
            (1, 2),
            (2, 3),
            (3, 0),
            (4, 5),
            (5, 6),
            (6, 7),
            (7, 4),
            (0, 4),
            (1, 5),
            (2, 6),
            (3, 7),
        ];
        s.push_str("#60=IFCDIRECTION((1.,0.,0.));\n#61=IFCVECTOR(#60,1.);\n");
        for (i, (a, b)) in edges.iter().enumerate() {
            // The line direction is irrelevant for an IfcLine edge
            // (only the vertices bound it); reuse one vector.
            s.push_str(&format!("#{}=IFCLINE(#{},#61);\n", 21 + i, a + 1));
            s.push_str(&format!(
                "#{}=IFCEDGECURVE(#{},#{},#{},.T.);\n",
                41 + i,
                a + 11,
                b + 11,
                21 + i
            ));
        }
        // Faces as (edge index, orientation) loops, CCW seen from outside.
        let faces: [([(usize, bool); 4], &str); 6] = [
            (
                [(3, false), (2, false), (1, false), (0, false)],
                "0.,0.,-1.",
            ), // bottom
            ([(4, true), (5, true), (6, true), (7, true)], "0.,0.,1."), // top
            ([(0, true), (9, true), (4, false), (8, false)], "0.,-1.,0."), // front y=0
            ([(1, true), (10, true), (5, false), (9, false)], "1.,0.,0."), // right x=1
            ([(2, true), (11, true), (6, false), (10, false)], "0.,1.,0."), // back y=1
            ([(3, true), (8, true), (7, false), (11, false)], "-1.,0.,0."), // left x=0
        ];
        let mut face_ids = Vec::new();
        for (fi, (loop_edges, normal)) in faces.iter().enumerate() {
            let base = 100 + fi as u64 * 10;
            let mut oriented = Vec::new();
            for (k, (e, fwd)) in loop_edges.iter().enumerate() {
                let id = base + k as u64;
                s.push_str(&format!(
                    "#{id}=IFCORIENTEDEDGE(*,*,#{},{});\n",
                    41 + e,
                    if *fwd { ".T." } else { ".F." }
                ));
                oriented.push(format!("#{id}"));
            }
            let lp = 200 + fi as u64 * 10;
            s.push_str(&format!("#{lp}=IFCEDGELOOP(({}));\n", oriented.join(",")));
            s.push_str(&format!("#{}=IFCFACEOUTERBOUND(#{lp},.T.);\n", lp + 1));
            s.push_str(&format!("#{}=IFCDIRECTION(({normal}));\n", lp + 2));
            s.push_str(&format!(
                "#{}=IFCAXIS2PLACEMENT3D(#1,#{},$);\n",
                lp + 3,
                lp + 2
            ));
            s.push_str(&format!("#{}=IFCPLANE(#{});\n", lp + 4, lp + 3));
            s.push_str(&format!(
                "#{}=IFCADVANCEDFACE((#{}),#{},.T.);\n",
                lp + 5,
                lp + 1,
                lp + 4
            ));
            face_ids.push(format!("#{}", lp + 5));
        }
        s.push_str(&format!("#300=IFCCLOSEDSHELL(({}));\n", face_ids.join(",")));
        s.push_str("#301=IFCADVANCEDBREP(#300);\n");
        s
    }

    #[test]
    fn advanced_brep_of_planar_faces_over_edge_loops_is_a_watertight_cube() {
        let f = parse(&cube_advanced_brep());
        let m = tessellate_item(&f, 301).unwrap();
        assert_eq!(m.vertex_count(), 8, "shared edge runs, no duplicates");
        assert_eq!(m.triangle_count(), 12);
        assert!((m.signed_volume() - 1.0).abs() < 1e-12);
        assert_watertight(&m);
        assert_bbox(&m, [0.0; 3], [1.0; 3]);
    }

    #[test]
    fn advanced_brep_with_voids_and_polyloop_mix() {
        // The …WithVoids subtype carries an inner shell (a faceted
        // IfcFace over an IfcPolyLoop is accepted inside the same brep);
        // the void shell's volume is subtracted by its inward winding.
        let mut src = cube_advanced_brep();
        // A 0.5-cube void at [0.25,0.75]³ with outward-wound faces
        // reversed (interior shell) via Orientation FALSE.
        let c = [
            (0.25, 0.25, 0.25),
            (0.75, 0.25, 0.25),
            (0.75, 0.75, 0.25),
            (0.25, 0.75, 0.25),
            (0.25, 0.25, 0.75),
            (0.75, 0.25, 0.75),
            (0.75, 0.75, 0.75),
            (0.25, 0.75, 0.75),
        ];
        for (i, (x, y, z)) in c.iter().enumerate() {
            src.push_str(&format!(
                "#{}=IFCCARTESIANPOINT(({x:?},{y:?},{z:?}));\n",
                401 + i
            ));
        }
        let faces = [
            [0, 3, 2, 1],
            [4, 5, 6, 7],
            [0, 1, 5, 4],
            [1, 2, 6, 5],
            [2, 3, 7, 6],
            [3, 0, 4, 7],
        ];
        let mut ids = Vec::new();
        for (i, fc) in faces.iter().enumerate() {
            let pts: Vec<String> = fc.iter().map(|k| format!("#{}", 401 + k)).collect();
            src.push_str(&format!("#{}=IFCPOLYLOOP(({}));\n", 420 + i, pts.join(",")));
            src.push_str(&format!(
                "#{}=IFCFACEOUTERBOUND(#{},.F.);\n",
                430 + i,
                420 + i
            ));
            src.push_str(&format!("#{}=IFCFACE((#{}));\n", 440 + i, 430 + i));
            ids.push(format!("#{}", 440 + i));
        }
        src.push_str(&format!("#450=IFCCLOSEDSHELL(({}));\n", ids.join(",")));
        src.push_str("#451=IFCADVANCEDBREPWITHVOIDS(#300,(#450));\n");
        let f = parse(&src);
        let m = tessellate_item(&f, 451).unwrap();
        assert_eq!(m.vertex_count(), 16);
        assert!((m.signed_volume() - (1.0 - 0.125)).abs() < 1e-12);
        assert_watertight(&m);
    }

    #[test]
    fn edge_curve_over_a_full_circle_bounds_a_disk_face() {
        // A planar face whose single edge is a full IfcCircle (start ==
        // end vertex): the loop is the 48-gon, fan-triangulated.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCCARTESIANPOINT((2.,0.,0.));\n\
             #3=IFCVERTEXPOINT(#2);\n\
             #4=IFCAXIS2PLACEMENT3D(#1,$,$);\n#5=IFCCIRCLE(#4,2.);\n\
             #6=IFCEDGECURVE(#3,#3,#5,.T.);\n\
             #7=IFCORIENTEDEDGE(*,*,#6,.T.);\n\
             #8=IFCEDGELOOP((#7));\n#9=IFCFACEOUTERBOUND(#8,.T.);\n\
             #10=IFCPLANE(#4);\n#11=IFCADVANCEDFACE((#9),#10,.T.);\n\
             #12=IFCOPENSHELL((#11));\n#13=IFCSHELLBASEDSURFACEMODEL((#12));\n\
             #14=IFCEDGECURVE(#3,#3,#5,.F.);\n\
             #15=IFCORIENTEDEDGE(*,*,#14,.T.);\n\
             #16=IFCEDGELOOP((#15));\n#17=IFCFACEOUTERBOUND(#16,.T.);\n\
             #18=IFCADVANCEDFACE((#17),#10,.T.);\n\
             #19=IFCOPENSHELL((#18));\n#20=IFCSHELLBASEDSURFACEMODEL((#19));",
        );
        let m = tessellate_item(&f, 13).unwrap();
        assert_eq!(m.vertex_count(), 48);
        assert_eq!(m.triangle_count(), 46);
        // Area of the inscribed 48-gon, wound +Z (CCW as authored).
        let n = CIRCLE_SEGMENTS as f64;
        let area = 0.5 * n * 4.0 * (2.0 * core::f64::consts::PI / n).sin();
        let mut signed = 0.0;
        for t in &m.triangles {
            let (a, b, c) = (
                m.positions[t[0] as usize],
                m.positions[t[1] as usize],
                m.positions[t[2] as usize],
            );
            signed += 0.5 * ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]));
        }
        assert!((signed - area).abs() < 1e-9, "{signed} vs {area}");
        // SameSense FALSE runs the circle clockwise: the same disk wound
        // the other way.
        let r = tessellate_item(&f, 20).unwrap();
        let mut signed_r = 0.0;
        for t in &r.triangles {
            let (a, b, c) = (
                r.positions[t[0] as usize],
                r.positions[t[1] as usize],
                r.positions[t[2] as usize],
            );
            signed_r += 0.5 * ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]));
        }
        assert!((signed_r + area).abs() < 1e-9, "{signed_r} vs {area}");
    }

    #[test]
    fn edge_loop_with_bounded_curves_and_subedges() {
        // A square face whose edges are a polyline (authored reversed,
        // SameSense FALSE), a semicircle on an unbounded IfcCircle, a
        // sub-edge of a longer edge, and a bare IfcEdge — the loop
        // chains through all of them.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCCARTESIANPOINT((4.,0.,0.));\n\
             #3=IFCCARTESIANPOINT((4.,4.,0.));\n#4=IFCCARTESIANPOINT((0.,4.,0.));\n\
             #5=IFCCARTESIANPOINT((0.,8.,0.));\n#6=IFCCARTESIANPOINT((2.,0.,0.));\n\
             #7=IFCCARTESIANPOINT((4.,2.,0.));\n\
             #11=IFCVERTEXPOINT(#1);\n#12=IFCVERTEXPOINT(#2);\n#13=IFCVERTEXPOINT(#3);\n\
             #14=IFCVERTEXPOINT(#4);\n#15=IFCVERTEXPOINT(#5);\n\
             #20=IFCPOLYLINE((#2,#6,#1));\n\
             #21=IFCEDGECURVE(#11,#12,#20,.F.);\n\
             #22=IFCAXIS2PLACEMENT3D(#7,$,$);\n#23=IFCCIRCLE(#22,2.);\n\
             #24=IFCEDGECURVE(#12,#13,#23,.T.);\n\
             #25=IFCEDGE(#13,#14);\n\
             #26=IFCPOLYLINE((#5,#4,#1));\n#27=IFCEDGECURVE(#15,#11,#26,.T.);\n\
             #28=IFCSUBEDGE(#14,#11,#27);\n\
             #30=IFCORIENTEDEDGE(*,*,#21,.T.);\n#31=IFCORIENTEDEDGE(*,*,#24,.T.);\n\
             #32=IFCORIENTEDEDGE(*,*,#25,.T.);\n#33=IFCORIENTEDEDGE(*,*,#28,.T.);\n\
             #34=IFCEDGELOOP((#30,#31,#32,#33));\n#35=IFCFACEBOUND(#34,.T.);\n\
             #36=IFCFACE((#35));\n#37=IFCOPENSHELL((#36));\n\
             #38=IFCSHELLBASEDSURFACEMODEL((#37));",
        );
        let m = tessellate_item(&f, 38).unwrap();
        // Vertices: the four corners, the polyline midpoint (2,0,0), the
        // 23 interior samples of the semicircle (24 segments), plus the
        // parent edge's far vertex (0,8,0) and its (0,4,0) sample, which
        // the sub-edge leaves unused; the sub-edge adds none of its own.
        assert_eq!(m.vertex_count(), 5 + 23 + 2);
        let used: std::collections::HashSet<u32> =
            m.triangles.iter().flat_map(|t| t.iter().copied()).collect();
        assert_eq!(used.len(), 28);
        let mut signed = 0.0;
        for t in &m.triangles {
            let (a, b, c) = (
                m.positions[t[0] as usize],
                m.positions[t[1] as usize],
                m.positions[t[2] as usize],
            );
            signed += 0.5 * ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]));
        }
        // The square plus the semicircular bulge (r = 2, 24-gon half).
        let n = CIRCLE_SEGMENTS as f64;
        let half_disk = 0.5 * (0.5 * n * 4.0 * (2.0 * core::f64::consts::PI / n).sin());
        assert!((signed - (16.0 + half_disk)).abs() < 1e-9, "{signed}");
        let (lo, hi) = bbox(&m);
        assert!((hi[0] - 6.0).abs() < 1e-9 && lo[0].abs() < 1e-9);
    }

    /// A closed cylinder r = 1, z ∈ [0, 2]: the side is one
    /// IfcAdvancedFace on an IfcCylindricalSurface bounded by the two
    /// full-circle edge curves, the caps are planar advanced faces on
    /// the same circles.
    const CYLINDER_BREP: &str = "#1=IFCCARTESIANPOINT((1.,0.,0.));\n#2=IFCCARTESIANPOINT((1.,0.,2.));\n\
        #11=IFCVERTEXPOINT(#1);\n#12=IFCVERTEXPOINT(#2);\n\
        #20=IFCCARTESIANPOINT((0.,0.,0.));\n#21=IFCAXIS2PLACEMENT3D(#20,$,$);\n\
        #22=IFCCIRCLE(#21,1.);\n\
        #23=IFCCARTESIANPOINT((0.,0.,2.));\n#24=IFCAXIS2PLACEMENT3D(#23,$,$);\n\
        #25=IFCCIRCLE(#24,1.);\n\
        #30=IFCEDGECURVE(#11,#11,#22,.T.);\n#31=IFCEDGECURVE(#12,#12,#25,.T.);\n\
        #40=IFCORIENTEDEDGE(*,*,#30,.T.);\n#41=IFCEDGELOOP((#40));\n#42=IFCFACEOUTERBOUND(#41,.T.);\n\
        #43=IFCORIENTEDEDGE(*,*,#31,.F.);\n#44=IFCEDGELOOP((#43));\n#45=IFCFACEBOUND(#44,.T.);\n\
        #46=IFCCYLINDRICALSURFACE(#21,1.);\n#47=IFCADVANCEDFACE((#42,#45),#46,.T.);\n\
        #50=IFCPLANE(#21);\n\
        #51=IFCORIENTEDEDGE(*,*,#30,.F.);\n#52=IFCEDGELOOP((#51));\n#53=IFCFACEOUTERBOUND(#52,.T.);\n\
        #54=IFCADVANCEDFACE((#53),#50,.F.);\n\
        #55=IFCORIENTEDEDGE(*,*,#31,.T.);\n#56=IFCEDGELOOP((#55));\n#57=IFCFACEOUTERBOUND(#56,.T.);\n\
        #58=IFCPLANE(#24);\n#59=IFCADVANCEDFACE((#57),#58,.T.);\n\
        #60=IFCCLOSEDSHELL((#47,#54,#59));\n#61=IFCADVANCEDBREP(#60);\n";

    #[test]
    fn advanced_brep_cylinder_side_face_is_watertight() {
        let f = parse(CYLINDER_BREP);
        let m = tessellate_item(&f, 61).unwrap();
        assert_watertight(&m);
        let exact = core::f64::consts::PI * 2.0;
        let v = m.signed_volume();
        assert!(v < exact && (exact - v) / exact < 5e-3, "{v} vs {exact}");
        // Every vertex sits on the cylinder or a cap rim.
        for p in &m.positions {
            let r = p[0].hypot(p[1]);
            assert!((r - 1.0).abs() < 1e-9, "{p:?}");
            assert!(p[2] >= -1e-12 && p[2] <= 2.0 + 1e-12);
        }
        assert_bbox_tol(&m, [-1.0, -1.0, 0.0], [1.0, 1.0, 2.0], 1e-9);
    }

    #[test]
    fn closed_surface_faces_bounded_by_a_vertex_loop() {
        // A whole sphere (r = 2) and a whole torus (R = 3, r = 1), each
        // one face whose only bound is a vertex loop: the surface's own
        // parameter extent is the boundary. Both close through their
        // seams (and the sphere's poles) with outward normals and no
        // sliver triangles; SameSense FALSE turns the solid inside out.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #3=IFCSPHERICALSURFACE(#2,2.);\n#4=IFCTOROIDALSURFACE(#2,3.,1.);\n\
             #5=IFCCARTESIANPOINT((2.,0.,0.));\n#6=IFCVERTEXPOINT(#5);\n\
             #7=IFCVERTEXLOOP(#6);\n#8=IFCFACEOUTERBOUND(#7,.T.);\n\
             #10=IFCADVANCEDFACE((#8),#3,.T.);\n#11=IFCCLOSEDSHELL((#10));\n\
             #12=IFCADVANCEDBREP(#11);\n\
             #20=IFCADVANCEDFACE((#8),#4,.T.);\n#21=IFCCLOSEDSHELL((#20));\n\
             #22=IFCADVANCEDBREP(#21);\n\
             #30=IFCFACESURFACE((#8),#3,.F.);\n#31=IFCCLOSEDSHELL((#30));\n\
             #32=IFCFACETEDBREP(#31);",
        );
        let pi = core::f64::consts::PI;
        for (id, exact) in [
            (12u64, 4.0 / 3.0 * pi * 8.0),
            (22, 2.0 * pi * pi * 3.0),
            (32, -4.0 / 3.0 * pi * 8.0),
        ] {
            let m = tessellate_item(&f, id).unwrap();
            assert_watertight(&m);
            let v = m.signed_volume();
            assert!(
                v.abs() < exact.abs() && (exact - v).abs() / exact.abs() < 1e-2,
                "#{id}: {v} vs {exact}"
            );
            assert_eq!(v > 0.0, exact > 0.0, "#{id}");
            let (open, quality) = open_edges_and_quality(&m);
            assert!(open.is_empty(), "#{id}");
            assert!(quality > 1e-3, "#{id}: sliver triangle, quality {quality}");
        }
    }

    #[test]
    fn sphere_face_with_a_vertex_loop_outer_and_an_edge_loop_hole() {
        // A ball r = 2 truncated at z = 1: the spherical face has a
        // vertex-loop outer bound and the cut circle (radius √3) as an
        // inner bound; a planar disk closes it. Volume of the ball
        // below z = 1 is π·(2r³/3 + r²h − h³/3) with h = 1.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #3=IFCSPHERICALSURFACE(#2,2.);\n\
             #5=IFCCARTESIANPOINT((0.,0.,-2.));\n#6=IFCVERTEXPOINT(#5);\n\
             #7=IFCVERTEXLOOP(#6);\n#8=IFCFACEOUTERBOUND(#7,.T.);\n\
             #40=IFCCARTESIANPOINT((0.,0.,1.));\n#41=IFCAXIS2PLACEMENT3D(#40,$,$);\n\
             #42=IFCCIRCLE(#41,1.7320508075688772);\n\
             #43=IFCCARTESIANPOINT((1.7320508075688772,0.,1.));\n#44=IFCVERTEXPOINT(#43);\n\
             #45=IFCEDGECURVE(#44,#44,#42,.T.);\n\
             #46=IFCORIENTEDEDGE(*,*,#45,.F.);\n#47=IFCEDGELOOP((#46));\n#48=IFCFACEBOUND(#47,.T.);\n\
             #50=IFCADVANCEDFACE((#8,#48),#3,.T.);\n\
             #51=IFCORIENTEDEDGE(*,*,#45,.T.);\n#52=IFCEDGELOOP((#51));\n\
             #53=IFCFACEOUTERBOUND(#52,.T.);\n#54=IFCPLANE(#41);\n\
             #55=IFCADVANCEDFACE((#53),#54,.T.);\n\
             #60=IFCCLOSEDSHELL((#50,#55));\n#61=IFCADVANCEDBREP(#60);",
        );
        let m = tessellate_item(&f, 61).unwrap();
        assert_watertight(&m);
        let exact = core::f64::consts::PI * (16.0 / 3.0 + 4.0 - 1.0 / 3.0);
        let v = m.signed_volume();
        assert!(v < exact && (exact - v) / exact < 1e-2, "{v} vs {exact}");
        assert!(m.positions.iter().all(|p| p[2] <= 1.0 + 1e-9));
        let (_, quality) = open_edges_and_quality(&m);
        assert!(quality > 1e-3, "sliver triangle, quality {quality}");
    }

    #[test]
    fn advanced_brep_cylinder_with_inconsistent_flags_still_meshes() {
        // SameSense FALSE on the side with the loops as authored: the
        // region would be empty, so the trimmer retries flipped and the
        // solid still closes with outward normals.
        let src = CYLINDER_BREP.replace(
            "#47=IFCADVANCEDFACE((#42,#45),#46,.T.);",
            "#47=IFCADVANCEDFACE((#42,#45),#46,.F.);",
        );
        let f = parse(&src);
        let m = tessellate_item(&f, 61).unwrap();
        assert_watertight(&m);
        assert!(m.signed_volume() > 6.0);
    }

    #[test]
    fn advanced_brep_sphere_from_two_hemispheres() {
        // Two advanced faces on one IfcSphericalSurface split by the
        // equator circle: the poles are welded, the seam closes.
        let f = parse(
            "#1=IFCCARTESIANPOINT((1.,0.,0.));\n#11=IFCVERTEXPOINT(#1);\n\
             #20=IFCCARTESIANPOINT((0.,0.,0.));\n#21=IFCAXIS2PLACEMENT3D(#20,$,$);\n\
             #22=IFCCIRCLE(#21,1.);\n#30=IFCEDGECURVE(#11,#11,#22,.T.);\n\
             #46=IFCSPHERICALSURFACE(#21,1.);\n\
             #40=IFCORIENTEDEDGE(*,*,#30,.T.);\n#41=IFCEDGELOOP((#40));\n#42=IFCFACEOUTERBOUND(#41,.T.);\n\
             #47=IFCADVANCEDFACE((#42),#46,.T.);\n\
             #50=IFCORIENTEDEDGE(*,*,#30,.F.);\n#51=IFCEDGELOOP((#50));\n#52=IFCFACEOUTERBOUND(#51,.T.);\n\
             #53=IFCADVANCEDFACE((#52),#46,.T.);\n\
             #60=IFCCLOSEDSHELL((#47,#53));\n#61=IFCADVANCEDBREP(#60);",
        );
        let m = tessellate_item(&f, 61).unwrap();
        assert_watertight(&m);
        let exact = 4.0 / 3.0 * core::f64::consts::PI;
        let v = m.signed_volume();
        assert!(v < exact && (exact - v) / exact < 1.5e-2, "{v} vs {exact}");
        for p in &m.positions {
            let r = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
            assert!((r - 1.0).abs() < 1e-9, "{p:?}");
        }
        let (lo, hi) = bbox(&m);
        assert!(
            (hi[2] - 1.0).abs() < 1e-9 && (lo[2] + 1.0).abs() < 1e-9,
            "poles reached"
        );
    }

    #[test]
    fn advanced_brep_torus_from_two_halves() {
        // Major 3, minor 1, split by the circles z = ±1 (radius 3) into
        // the outer and inner half tubes; both parameters wrap.
        let f = parse(
            "#1=IFCCARTESIANPOINT((3.,0.,1.));\n#2=IFCCARTESIANPOINT((3.,0.,-1.));\n\
             #11=IFCVERTEXPOINT(#1);\n#12=IFCVERTEXPOINT(#2);\n\
             #20=IFCCARTESIANPOINT((0.,0.,0.));\n#21=IFCAXIS2PLACEMENT3D(#20,$,$);\n\
             #23=IFCCARTESIANPOINT((0.,0.,1.));\n#24=IFCAXIS2PLACEMENT3D(#23,$,$);\n\
             #25=IFCCIRCLE(#24,3.);\n\
             #26=IFCCARTESIANPOINT((0.,0.,-1.));\n#27=IFCAXIS2PLACEMENT3D(#26,$,$);\n\
             #28=IFCCIRCLE(#27,3.);\n\
             #30=IFCEDGECURVE(#11,#11,#25,.T.);\n#31=IFCEDGECURVE(#12,#12,#28,.T.);\n\
             #46=IFCTOROIDALSURFACE(#21,3.,1.);\n\
             #40=IFCORIENTEDEDGE(*,*,#31,.T.);\n#41=IFCEDGELOOP((#40));\n#42=IFCFACEOUTERBOUND(#41,.T.);\n\
             #43=IFCORIENTEDEDGE(*,*,#30,.F.);\n#44=IFCEDGELOOP((#43));\n#45=IFCFACEBOUND(#44,.T.);\n\
             #47=IFCADVANCEDFACE((#42,#45),#46,.T.);\n\
             #50=IFCORIENTEDEDGE(*,*,#30,.T.);\n#51=IFCEDGELOOP((#50));\n#52=IFCFACEOUTERBOUND(#51,.T.);\n\
             #53=IFCORIENTEDEDGE(*,*,#31,.F.);\n#54=IFCEDGELOOP((#53));\n#55=IFCFACEBOUND(#54,.T.);\n\
             #56=IFCADVANCEDFACE((#52,#55),#46,.T.);\n\
             #60=IFCCLOSEDSHELL((#47,#56));\n#61=IFCADVANCEDBREP(#60);",
        );
        let m = tessellate_item(&f, 61).unwrap();
        assert_watertight(&m);
        let exact = 2.0 * core::f64::consts::PI.powi(2) * 3.0;
        let v = m.signed_volume();
        assert!(v < exact && (exact - v) / exact < 1.5e-2, "{v} vs {exact}");
        for p in &m.positions {
            let rho = p[0].hypot(p[1]);
            let d = ((rho - 3.0).powi(2) + p[2] * p[2]).sqrt();
            assert!((d - 1.0).abs() < 1e-9, "{p:?}");
        }
    }

    #[test]
    fn advanced_brep_quarter_cylinder_wedge_is_exact() {
        // A quarter-cylinder wedge (r = 1, h = 1): the side face is a
        // non-winding loop on the cylinder (two arcs + two generators),
        // the other four faces are planar.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCCARTESIANPOINT((1.,0.,0.));\n\
             #3=IFCCARTESIANPOINT((0.,1.,0.));\n#4=IFCCARTESIANPOINT((0.,0.,1.));\n\
             #5=IFCCARTESIANPOINT((1.,0.,1.));\n#6=IFCCARTESIANPOINT((0.,1.,1.));\n\
             #11=IFCVERTEXPOINT(#1);\n#12=IFCVERTEXPOINT(#2);\n#13=IFCVERTEXPOINT(#3);\n\
             #14=IFCVERTEXPOINT(#4);\n#15=IFCVERTEXPOINT(#5);\n#16=IFCVERTEXPOINT(#6);\n\
             #20=IFCAXIS2PLACEMENT3D(#1,$,$);\n#21=IFCCIRCLE(#20,1.);\n\
             #22=IFCAXIS2PLACEMENT3D(#4,$,$);\n#23=IFCCIRCLE(#22,1.);\n\
             #24=IFCDIRECTION((1.,0.,0.));\n#25=IFCVECTOR(#24,1.);\n#26=IFCLINE(#1,#25);\n\
             #30=IFCEDGECURVE(#12,#13,#21,.T.);\n\
             #31=IFCEDGECURVE(#15,#16,#23,.T.);\n\
             #32=IFCEDGECURVE(#11,#12,#26,.T.);\n#33=IFCEDGECURVE(#11,#13,#26,.T.);\n\
             #34=IFCEDGECURVE(#14,#15,#26,.T.);\n#35=IFCEDGECURVE(#14,#16,#26,.T.);\n\
             #36=IFCEDGECURVE(#12,#15,#26,.T.);\n#37=IFCEDGECURVE(#13,#16,#26,.T.);\n\
             #38=IFCEDGECURVE(#11,#14,#26,.T.);\n\
             #40=IFCORIENTEDEDGE(*,*,#30,.T.);\n#41=IFCORIENTEDEDGE(*,*,#37,.T.);\n\
             #42=IFCORIENTEDEDGE(*,*,#31,.F.);\n#43=IFCORIENTEDEDGE(*,*,#36,.F.);\n\
             #44=IFCEDGELOOP((#40,#41,#42,#43));\n#45=IFCFACEOUTERBOUND(#44,.T.);\n\
             #46=IFCCYLINDRICALSURFACE(#20,1.);\n#47=IFCADVANCEDFACE((#45),#46,.T.);\n\
             #50=IFCORIENTEDEDGE(*,*,#33,.T.);\n#51=IFCORIENTEDEDGE(*,*,#30,.F.);\n\
             #52=IFCORIENTEDEDGE(*,*,#32,.F.);\n#53=IFCEDGELOOP((#50,#51,#52));\n\
             #54=IFCFACEOUTERBOUND(#53,.T.);\n#55=IFCPLANE(#20);\n#56=IFCADVANCEDFACE((#54),#55,.F.);\n\
             #60=IFCORIENTEDEDGE(*,*,#34,.T.);\n#61=IFCORIENTEDEDGE(*,*,#31,.T.);\n\
             #62=IFCORIENTEDEDGE(*,*,#35,.F.);\n#63=IFCEDGELOOP((#60,#61,#62));\n\
             #64=IFCFACEOUTERBOUND(#63,.T.);\n#65=IFCPLANE(#22);\n#66=IFCADVANCEDFACE((#64),#65,.T.);\n\
             #70=IFCORIENTEDEDGE(*,*,#32,.T.);\n#71=IFCORIENTEDEDGE(*,*,#36,.T.);\n\
             #72=IFCORIENTEDEDGE(*,*,#34,.F.);\n#73=IFCORIENTEDEDGE(*,*,#38,.F.);\n\
             #74=IFCEDGELOOP((#70,#71,#72,#73));\n#75=IFCFACEOUTERBOUND(#74,.T.);\n\
             #76=IFCDIRECTION((0.,-1.,0.));\n#77=IFCAXIS2PLACEMENT3D(#1,#76,$);\n#78=IFCPLANE(#77);\n\
             #79=IFCADVANCEDFACE((#75),#78,.T.);\n\
             #80=IFCORIENTEDEDGE(*,*,#38,.T.);\n#81=IFCORIENTEDEDGE(*,*,#35,.T.);\n\
             #82=IFCORIENTEDEDGE(*,*,#37,.F.);\n#83=IFCORIENTEDEDGE(*,*,#33,.F.);\n\
             #84=IFCEDGELOOP((#80,#81,#82,#83));\n#85=IFCFACEOUTERBOUND(#84,.T.);\n\
             #86=IFCDIRECTION((-1.,0.,0.));\n#87=IFCAXIS2PLACEMENT3D(#1,#86,$);\n#88=IFCPLANE(#87);\n\
             #89=IFCADVANCEDFACE((#85),#88,.T.);\n\
             #90=IFCCLOSEDSHELL((#47,#56,#66,#79,#89));\n#91=IFCADVANCEDBREP(#90);",
        );
        let m = tessellate_item(&f, 91).unwrap();
        assert_watertight(&m);
        // Between the inscribed 12-segment prism (the caps and arcs)
        // and the exact wedge: the side's interior refinement points
        // sit on the true cylinder between the arc samples.
        let n = CIRCLE_SEGMENTS as f64;
        let sector = 12.0 * 0.5 * (2.0 * core::f64::consts::PI / n).sin();
        let v = m.signed_volume();
        assert!(
            v >= sector - 1e-9 && v <= core::f64::consts::FRAC_PI_4,
            "{v}"
        );
        for p in &m.positions {
            let r = p[0].hypot(p[1]);
            assert!(r <= 1.0 + 1e-9 && p[0] >= -1e-9 && p[1] >= -1e-9, "{p:?}");
        }
        // 6 corners + 11 interior arc samples on each arc, plus the
        // side's interior points.
        assert!(m.vertex_count() >= 6 + 22);
    }

    #[test]
    fn advanced_brep_with_a_bspline_top_face_repairs_shared_chords() {
        // The unit cube with its top face on a bilinear B-spline patch:
        // the patch subdivides its straight boundary chords, and the
        // planar side faces are re-split along them.
        let src = cube_advanced_brep().replace(
            "#214=IFCPLANE(#213);",
            "#214=IFCBSPLINESURFACEWITHKNOTS(1,1,((#5,#8),(#6,#7)),.PLANE_SURF.,.F.,.F.,.F.,(2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.);",
        );
        assert_ne!(src, cube_advanced_brep());
        let f = parse(&src);
        let m = tessellate_item(&f, 301).unwrap();
        assert_watertight(&m);
        assert!(
            (m.signed_volume() - 1.0).abs() < 1e-9,
            "{}",
            m.signed_volume()
        );
        assert!(m.vertex_count() > 8 + 4 * 23);
        assert_bbox(&m, [0.0; 3], [1.0; 3]);
    }

    #[test]
    fn bspline_surface_face_bulges_within_its_control_hull() {
        // A biquadratic patch over [0,2]×[0,2] with its centre control
        // point raised: the face area exceeds the flat 4, every vertex
        // stays inside the control hull, and a rational variant with
        // unit weights matches it.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCCARTESIANPOINT((0.,1.,0.));\n\
             #3=IFCCARTESIANPOINT((0.,2.,0.));\n#4=IFCCARTESIANPOINT((1.,0.,0.));\n\
             #5=IFCCARTESIANPOINT((1.,1.,2.));\n#6=IFCCARTESIANPOINT((1.,2.,0.));\n\
             #7=IFCCARTESIANPOINT((2.,0.,0.));\n#8=IFCCARTESIANPOINT((2.,1.,0.));\n\
             #9=IFCCARTESIANPOINT((2.,2.,0.));\n\
             #10=IFCBSPLINESURFACEWITHKNOTS(2,2,((#1,#2,#3),(#4,#5,#6),(#7,#8,#9)),.UNSPECIFIED.,.F.,.F.,.F.,(3,3),(3,3),(0.,1.),(0.,1.),.UNSPECIFIED.);\n\
             #11=IFCVERTEXPOINT(#1);\n#12=IFCVERTEXPOINT(#3);\n#13=IFCVERTEXPOINT(#9);\n#14=IFCVERTEXPOINT(#7);\n\
             #20=IFCDIRECTION((1.,0.,0.));\n#21=IFCVECTOR(#20,1.);\n#22=IFCLINE(#1,#21);\n\
             #30=IFCEDGECURVE(#11,#12,#22,.T.);\n#31=IFCEDGECURVE(#12,#13,#22,.T.);\n\
             #32=IFCEDGECURVE(#13,#14,#22,.T.);\n#33=IFCEDGECURVE(#14,#11,#22,.T.);\n\
             #40=IFCORIENTEDEDGE(*,*,#30,.F.);\n#41=IFCORIENTEDEDGE(*,*,#31,.F.);\n\
             #42=IFCORIENTEDEDGE(*,*,#32,.F.);\n#43=IFCORIENTEDEDGE(*,*,#33,.F.);\n\
             #44=IFCEDGELOOP((#43,#42,#41,#40));\n#45=IFCFACEOUTERBOUND(#44,.T.);\n\
             #46=IFCADVANCEDFACE((#45),#10,.T.);\n#47=IFCOPENSHELL((#46));\n\
             #48=IFCSHELLBASEDSURFACEMODEL((#47));\n\
             #50=IFCRATIONALBSPLINESURFACEWITHKNOTS(2,2,((#1,#2,#3),(#4,#5,#6),(#7,#8,#9)),.UNSPECIFIED.,.F.,.F.,.F.,(3,3),(3,3),(0.,1.),(0.,1.),.UNSPECIFIED.,((1.,1.,1.),(1.,1.,1.),(1.,1.,1.)));\n\
             #51=IFCADVANCEDFACE((#45),#50,.T.);\n#52=IFCOPENSHELL((#51));\n\
             #53=IFCSHELLBASEDSURFACEMODEL((#52));",
        );
        let m = tessellate_item(&f, 48).unwrap();
        let area: f64 = m
            .triangles
            .iter()
            .map(|t| {
                let (a, b, c) = (
                    m.positions[t[0] as usize],
                    m.positions[t[1] as usize],
                    m.positions[t[2] as usize],
                );
                let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
                let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
                let n = cross_raw(ab, ac);
                0.5 * dot_raw(n, n).sqrt()
            })
            .sum();
        assert!(area > 4.5 && area < 8.0, "{area}");
        let (lo, hi) = bbox(&m);
        assert!(
            lo[2] >= -1e-9 && hi[2] <= 2.0 && hi[2] > 0.4,
            "{lo:?} {hi:?}"
        );
        assert!(m.triangle_count() > 500);
        let r = tessellate_item(&f, 53).unwrap();
        assert_eq!(r.triangle_count(), m.triangle_count());
        for (a, b) in r.positions.iter().zip(&m.positions) {
            assert!(dist(*a, *b) < 1e-9);
        }
    }

    #[test]
    fn surface_of_revolution_face_closes_a_cylinder_about_y() {
        // The side of a cylinder about +Y (radius 1, y ∈ [0, 2]) as an
        // IfcSurfaceOfRevolution of the open profile x = 1 (which lies
        // on the negative side of the axis frame, exercising the ±ρ
        // branch of the inverse), plus two planar caps.
        let f = parse(
            "#1=IFCCARTESIANPOINT((1.,0.,0.));\n#2=IFCCARTESIANPOINT((1.,2.,0.));\n\
             #11=IFCVERTEXPOINT(#1);\n#12=IFCVERTEXPOINT(#2);\n\
             #20=IFCCARTESIANPOINT((0.,0.,0.));\n#21=IFCDIRECTION((0.,1.,0.));\n\
             #22=IFCDIRECTION((1.,0.,0.));\n#23=IFCAXIS2PLACEMENT3D(#20,#21,#22);\n\
             #24=IFCCIRCLE(#23,1.);\n\
             #25=IFCCARTESIANPOINT((0.,2.,0.));\n#26=IFCAXIS2PLACEMENT3D(#25,#21,#22);\n\
             #27=IFCCIRCLE(#26,1.);\n\
             #30=IFCEDGECURVE(#11,#11,#24,.T.);\n#31=IFCEDGECURVE(#12,#12,#27,.T.);\n\
             #35=IFCCARTESIANPOINT((1.,0.));\n#36=IFCCARTESIANPOINT((1.,2.));\n\
             #37=IFCPOLYLINE((#35,#36));\n#38=IFCARBITRARYOPENPROFILEDEF(.CURVE.,$,#37);\n\
             #39=IFCAXIS1PLACEMENT(#20,#21);\n\
             #46=IFCSURFACEOFREVOLUTION(#38,$,#39);\n\
             #40=IFCORIENTEDEDGE(*,*,#30,.T.);\n#41=IFCEDGELOOP((#40));\n#42=IFCFACEOUTERBOUND(#41,.T.);\n\
             #43=IFCORIENTEDEDGE(*,*,#31,.F.);\n#44=IFCEDGELOOP((#43));\n#45=IFCFACEBOUND(#44,.T.);\n\
             #47=IFCADVANCEDFACE((#42,#45),#46,.T.);\n\
             #50=IFCPLANE(#23);\n\
             #51=IFCORIENTEDEDGE(*,*,#30,.F.);\n#52=IFCEDGELOOP((#51));\n#53=IFCFACEOUTERBOUND(#52,.T.);\n\
             #54=IFCADVANCEDFACE((#53),#50,.F.);\n\
             #55=IFCORIENTEDEDGE(*,*,#31,.T.);\n#56=IFCEDGELOOP((#55));\n#57=IFCFACEOUTERBOUND(#56,.T.);\n\
             #58=IFCPLANE(#26);\n#59=IFCADVANCEDFACE((#57),#58,.T.);\n\
             #60=IFCCLOSEDSHELL((#47,#54,#59));\n#61=IFCADVANCEDBREP(#60);",
        );
        let m = tessellate_item(&f, 61).unwrap();
        assert_watertight(&m);
        let exact = 2.0 * core::f64::consts::PI;
        let v = m.signed_volume();
        assert!(v < exact && (exact - v) / exact < 5e-3, "{v} vs {exact}");
        for p in &m.positions {
            assert!((p[0].hypot(p[2]) - 1.0).abs() < 1e-9, "{p:?}");
            assert!(p[1] >= -1e-12 && p[1] <= 2.0 + 1e-12);
        }
    }

    #[test]
    fn surface_of_linear_extrusion_face_over_a_closed_profile() {
        // The cylinder brep with its side on an IfcSurfaceOfLinearExtrusion
        // of a closed circle profile (periodic sample-index parameter).
        let src = CYLINDER_BREP.replace(
            "#46=IFCCYLINDRICALSURFACE(#21,1.);",
            "#70=IFCCARTESIANPOINT((0.,0.));\n#71=IFCAXIS2PLACEMENT2D(#70,$);\n\
             #72=IFCCIRCLE(#71,1.);\n#73=IFCARBITRARYCLOSEDPROFILEDEF(.CURVE.,$,#72);\n\
             #74=IFCDIRECTION((0.,0.,1.));\n\
             #46=IFCSURFACEOFLINEAREXTRUSION(#73,#21,#74,2.);",
        );
        assert_ne!(src, CYLINDER_BREP);
        let f = parse(&src);
        let m = tessellate_item(&f, 61).unwrap();
        assert_watertight(&m);
        let exact = 2.0 * core::f64::consts::PI;
        let v = m.signed_volume();
        assert!(v < exact && (exact - v) / exact < 5e-3, "{v} vs {exact}");
        for p in &m.positions {
            assert!((p[0].hypot(p[1]) - 1.0).abs() < 1e-9, "{p:?}");
        }
    }

    #[test]
    fn surface_of_linear_extrusion_face_over_an_open_arc() {
        // A half-cylinder sheet: a semicircular open profile extruded
        // along +Z by 2, bounded by the two arcs and two generators.
        let f = parse(
            "#1=IFCCARTESIANPOINT((1.,0.,0.));\n#2=IFCCARTESIANPOINT((-1.,0.,0.));\n\
             #3=IFCCARTESIANPOINT((1.,0.,2.));\n#4=IFCCARTESIANPOINT((-1.,0.,2.));\n\
             #11=IFCVERTEXPOINT(#1);\n#12=IFCVERTEXPOINT(#2);\n#13=IFCVERTEXPOINT(#3);\n\
             #14=IFCVERTEXPOINT(#4);\n\
             #20=IFCCARTESIANPOINT((0.,0.,0.));\n#21=IFCAXIS2PLACEMENT3D(#20,$,$);\n\
             #22=IFCCIRCLE(#21,1.);\n\
             #23=IFCCARTESIANPOINT((0.,0.,2.));\n#24=IFCAXIS2PLACEMENT3D(#23,$,$);\n\
             #25=IFCCIRCLE(#24,1.);\n\
             #26=IFCDIRECTION((0.,0.,1.));\n#27=IFCVECTOR(#26,1.);\n#28=IFCLINE(#20,#27);\n\
             #30=IFCEDGECURVE(#11,#12,#22,.T.);\n#31=IFCEDGECURVE(#12,#14,#28,.T.);\n\
             #32=IFCEDGECURVE(#13,#14,#25,.T.);\n#33=IFCEDGECURVE(#11,#13,#28,.T.);\n\
             #40=IFCORIENTEDEDGE(*,*,#30,.T.);\n#41=IFCORIENTEDEDGE(*,*,#31,.T.);\n\
             #42=IFCORIENTEDEDGE(*,*,#32,.F.);\n#43=IFCORIENTEDEDGE(*,*,#33,.F.);\n\
             #44=IFCEDGELOOP((#40,#41,#42,#43));\n#45=IFCFACEOUTERBOUND(#44,.T.);\n\
             #70=IFCCARTESIANPOINT((0.,0.));\n#71=IFCAXIS2PLACEMENT2D(#70,$);\n\
             #72=IFCCIRCLE(#71,1.);\n#73=IFCCARTESIANPOINT((1.,0.));\n#74=IFCCARTESIANPOINT((-1.,0.));\n\
             #75=IFCTRIMMEDCURVE(#72,(#73),(#74),.T.,.CARTESIAN.);\n\
             #76=IFCARBITRARYOPENPROFILEDEF(.CURVE.,$,#75);\n\
             #46=IFCSURFACEOFLINEAREXTRUSION(#76,#21,#26,2.);\n\
             #47=IFCADVANCEDFACE((#45),#46,.T.);\n#48=IFCOPENSHELL((#47));\n\
             #49=IFCSHELLBASEDSURFACEMODEL((#48));",
        );
        let m = tessellate_item(&f, 49).unwrap();
        let area: f64 = m
            .triangles
            .iter()
            .map(|t| {
                let (a, b, c) = (
                    m.positions[t[0] as usize],
                    m.positions[t[1] as usize],
                    m.positions[t[2] as usize],
                );
                let n = cross_raw(
                    [b[0] - a[0], b[1] - a[1], b[2] - a[2]],
                    [c[0] - a[0], c[1] - a[1], c[2] - a[2]],
                );
                0.5 * dot_raw(n, n).sqrt()
            })
            .sum();
        // 24 chords of the half circle × height 2.
        let n = CIRCLE_SEGMENTS as f64;
        let expected = 2.0 * 24.0 * 2.0 * (core::f64::consts::PI / n).sin();
        assert!((area - expected).abs() < 1e-9, "{area} vs {expected}");
        for p in &m.positions {
            assert!(
                (p[0].hypot(p[1]) - 1.0).abs() < 1e-9 && p[1] >= -1e-9,
                "{p:?}"
            );
        }
    }

    #[test]
    fn swept_surface_face_with_a_bad_profile_is_rejected() {
        // An extrusion direction inside the profile plane sweeps no
        // surface graph; a swept surface over a missing profile fails
        // on the profile.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #70=IFCCARTESIANPOINT((0.,0.));\n#71=IFCAXIS2PLACEMENT2D(#70,$);\n\
             #72=IFCCIRCLE(#71,1.);\n#73=IFCARBITRARYCLOSEDPROFILEDEF(.CURVE.,$,#72);\n\
             #74=IFCDIRECTION((1.,0.,0.));\n\
             #3=IFCSURFACEOFLINEAREXTRUSION(#73,#2,#74,1.);\n\
             #4=IFCVERTEXPOINT(#1);\n#12=IFCCARTESIANPOINT((1.,0.,0.));\n\
             #13=IFCCARTESIANPOINT((0.,1.,0.));\n#14=IFCVERTEXPOINT(#12);\n#15=IFCVERTEXPOINT(#13);\n\
             #5=IFCEDGE(#4,#14);\n#16=IFCEDGE(#14,#15);\n#17=IFCEDGE(#15,#4);\n\
             #6=IFCORIENTEDEDGE(*,*,#5,.T.);\n#18=IFCORIENTEDEDGE(*,*,#16,.T.);\n\
             #19=IFCORIENTEDEDGE(*,*,#17,.T.);\n\
             #7=IFCEDGELOOP((#6,#18,#19));\n#8=IFCFACEOUTERBOUND(#7,.T.);\n\
             #9=IFCADVANCEDFACE((#8),#3,.T.);\n#10=IFCCLOSEDSHELL((#9));\n\
             #11=IFCADVANCEDBREP(#10);",
        );
        assert_eq!(
            tessellate_item(&f, 11).unwrap_err(),
            GeometryError::BadProfile
        );
    }

    /// A sectioned spine along the straight composite spine
    /// (0,0,0)→(0,0,10) with `bottom` / `top` profiles placed at z = 0
    /// and z = 10 (axis +Z, ref +X).
    fn straight_spine(bottom: &str, top: &str) -> String {
        format!(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCCARTESIANPOINT((0.,0.,10.));\n\
             #3=IFCPOLYLINE((#1,#2));\n#4=IFCCOMPOSITECURVESEGMENT(.CONTINUOUS.,.T.,#3);\n\
             #5=IFCCOMPOSITECURVE((#4),.F.);\n\
             #6=IFCAXIS2PLACEMENT3D(#1,$,$);\n#7=IFCAXIS2PLACEMENT3D(#2,$,$);\n\
             #10={bottom}\n#11={top}\n\
             #20=IFCSECTIONEDSPINE(#5,(#10,#11),(#6,#7));"
        )
    }

    #[test]
    fn sectioned_spine_straight_prism_and_frustum() {
        let f = parse(&straight_spine(
            "IFCRECTANGLEPROFILEDEF(.AREA.,$,$,2.,2.);",
            "IFCRECTANGLEPROFILEDEF(.AREA.,$,$,2.,2.);",
        ));
        let m = tessellate_item(&f, 20).unwrap();
        assert_watertight(&m);
        assert!(
            (m.signed_volume() - 40.0).abs() < 1e-9,
            "{}",
            m.signed_volume()
        );
        assert_bbox(&m, [-1.0, -1.0, 0.0], [1.0, 1.0, 10.0]);
        // A 2×2 → 4×4 loft is the frustum h/3·(A₁ + A₂ + √(A₁A₂)).
        let f = parse(&straight_spine(
            "IFCRECTANGLEPROFILEDEF(.AREA.,$,$,2.,2.);",
            "IFCRECTANGLEPROFILEDEF(.AREA.,$,$,4.,4.);",
        ));
        let m = tessellate_item(&f, 20).unwrap();
        assert_watertight(&m);
        let frustum = 10.0 / 3.0 * (4.0 + 16.0 + 8.0);
        assert!(
            (m.signed_volume() - frustum).abs() < 1e-9,
            "{}",
            m.signed_volume()
        );
        // Mismatched ring structure (hollow vs solid) is refused.
        let f = parse(&straight_spine(
            "IFCRECTANGLEPROFILEDEF(.AREA.,$,$,2.,2.);",
            "IFCRECTANGLEHOLLOWPROFILEDEF(.AREA.,$,$,4.,4.,0.5,$,$);",
        ));
        assert_eq!(
            tessellate_item(&f, 20).unwrap_err(),
            GeometryError::BadProfile
        );
    }

    #[test]
    fn sectioned_spine_follows_a_curved_spine_between_placements() {
        // A quarter-circle spine of radius 10 in the xy-plane with a
        // centred 4 × 2 section at each end, the frames tangent to the
        // arc: sub-sections at every spine vertex make the loft follow
        // the arc (Pappus: V = A·R·π/2 up to the chord error plus the
        // tilt of the vertex sections against their straight prisms,
        // ~0.3 % at the circle density), instead of a straight jump
        // between the two placements.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #3=IFCCIRCLE(#2,10.);\n\
             #4=IFCCARTESIANPOINT((10.,0.,0.));\n#5=IFCCARTESIANPOINT((0.,10.,0.));\n\
             #6=IFCTRIMMEDCURVE(#3,(#4),(#5),.T.,.CARTESIAN.);\n\
             #7=IFCCOMPOSITECURVESEGMENT(.CONTINUOUS.,.T.,#6);\n#8=IFCCOMPOSITECURVE((#7),.F.);\n\
             #10=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,4.,2.);\n\
             #11=IFCDIRECTION((0.,1.,0.));\n#12=IFCDIRECTION((0.,0.,1.));\n\
             #13=IFCAXIS2PLACEMENT3D(#4,#11,#12);\n\
             #14=IFCDIRECTION((-1.,0.,0.));\n\
             #15=IFCAXIS2PLACEMENT3D(#5,#14,#12);\n\
             #20=IFCSECTIONEDSPINE(#8,(#10,#10),(#13,#15));",
        );
        let m = tessellate_item(&f, 20).unwrap();
        assert_watertight(&m);
        let exact = 8.0 * 10.0 * core::f64::consts::FRAC_PI_2;
        let v = m.signed_volume();
        assert!(v < exact && (exact - v) / exact < 5e-3, "{v} vs {exact}");
        // 13 stations (the 12 arc chords) × 4 ring points.
        assert_eq!(m.vertex_count(), 13 * 4);
        for p in &m.positions {
            let r = p[0].hypot(p[1]);
            assert!(r > 9.0 - 0.05 && r < 11.0 + 0.05, "{p:?}");
            assert!(p[2].abs() <= 2.0 + 1e-9);
        }
    }

    /// Total triangle area of a mesh.
    fn mesh_area(m: &TriMesh) -> f64 {
        m.triangles
            .iter()
            .map(|t| {
                let (a, b, c) = (
                    m.positions[t[0] as usize],
                    m.positions[t[1] as usize],
                    m.positions[t[2] as usize],
                );
                let n = cross_raw(
                    [b[0] - a[0], b[1] - a[1], b[2] - a[2]],
                    [c[0] - a[0], c[1] - a[1], c[2] - a[2]],
                );
                0.5 * dot_raw(n, n).sqrt()
            })
            .sum()
    }

    /// Area-weighted mean normal of a mesh (unnormalised).
    fn mesh_normal_sum(m: &TriMesh) -> [f64; 3] {
        let mut n = [0.0; 3];
        for t in &m.triangles {
            let (a, b, c) = (
                m.positions[t[0] as usize],
                m.positions[t[1] as usize],
                m.positions[t[2] as usize],
            );
            let x = cross_raw(
                [b[0] - a[0], b[1] - a[1], b[2] - a[2]],
                [c[0] - a[0], c[1] - a[1], c[2] - a[2]],
            );
            for k in 0..3 {
                n[k] += x[k];
            }
        }
        n
    }

    #[test]
    fn curve_bounded_plane_with_2d_and_3d_boundaries() {
        // A 2 × 2 square with a circular hole, authored in the plane's
        // 2-D system, on a plane whose normal is +Y (so the sheet lies
        // in xz); and the same square as a 3-D polyline on the xy-plane.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCDIRECTION((0.,1.,0.));\n\
             #3=IFCAXIS2PLACEMENT3D(#1,#2,$);\n#4=IFCPLANE(#3);\n\
             #10=IFCCARTESIANPOINT((-1.,-1.));\n#11=IFCCARTESIANPOINT((1.,-1.));\n\
             #12=IFCCARTESIANPOINT((1.,1.));\n#13=IFCCARTESIANPOINT((-1.,1.));\n\
             #14=IFCPOLYLINE((#10,#11,#12,#13,#10));\n\
             #15=IFCCARTESIANPOINT((0.,0.));\n#16=IFCAXIS2PLACEMENT2D(#15,$);\n\
             #17=IFCCIRCLE(#16,0.5);\n\
             #20=IFCCURVEBOUNDEDPLANE(#4,#14,(#17));\n\
             #30=IFCAXIS2PLACEMENT3D(#1,$,$);\n#31=IFCPLANE(#30);\n\
             #32=IFCCARTESIANPOINT((0.,0.,0.));\n#33=IFCCARTESIANPOINT((2.,0.,0.));\n\
             #34=IFCCARTESIANPOINT((2.,3.,0.));\n#35=IFCCARTESIANPOINT((0.,3.,0.));\n\
             #36=IFCPOLYLINE((#32,#33,#34,#35));\n\
             #40=IFCCURVEBOUNDEDPLANE(#31,#36,$);\n\
             #41=IFCPOLYLINE((#35,#34,#33,#32));\n\
             #42=IFCCURVEBOUNDEDPLANE(#31,#41,());",
        );
        let m = tessellate_item(&f, 20).unwrap();
        let n = CIRCLE_SEGMENTS as f64;
        let hole = 0.5 * n * 0.25 * (2.0 * core::f64::consts::PI / n).sin();
        assert!(
            (mesh_area(&m) - (4.0 - hole)).abs() < 1e-9,
            "{}",
            mesh_area(&m)
        );
        assert!(m.positions.iter().all(|p| p[1].abs() < 1e-12));
        // Normal along the plane's +Y axis.
        let ns = mesh_normal_sum(&m);
        assert!(
            ns[1] > 0.0 && ns[0].abs() < 1e-9 && ns[2].abs() < 1e-9,
            "{ns:?}"
        );
        let m = tessellate_item(&f, 40).unwrap();
        assert!((mesh_area(&m) - 6.0).abs() < 1e-9);
        assert!(mesh_normal_sum(&m)[2] > 0.0);
        // A clockwise-authored 3-D boundary is re-wound to the plane normal.
        let r = tessellate_item(&f, 42).unwrap();
        assert!((mesh_area(&r) - 6.0).abs() < 1e-9);
        assert!(mesh_normal_sum(&r)[2] > 0.0);
    }

    #[test]
    fn rectangular_trimmed_plane_and_cylinder() {
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #3=IFCPLANE(#2);\n\
             #10=IFCRECTANGULARTRIMMEDSURFACE(#3,0.,0.,3.,2.,.T.,.T.);\n\
             #11=IFCRECTANGULARTRIMMEDSURFACE(#3,3.,0.,0.,2.,.F.,.T.);\n\
             #20=IFCCYLINDRICALSURFACE(#2,1.);\n\
             #21=IFCRECTANGULARTRIMMEDSURFACE(#20,0.,0.,1.5707963267948966,2.,.T.,.T.);\n\
             #22=IFCRECTANGULARTRIMMEDSURFACE(#20,0.,0.,1.5707963267948966,2.,.F.,.T.);\n\
             #30=IFCSPHERICALSURFACE(#2,1.);\n\
             #31=IFCRECTANGULARTRIMMEDSURFACE(#30,0.,0.,6.283185307179586,1.5707963267948966,.T.,.T.);\n\
             #40=IFCCARTESIANPOINT((1.,0.));\n#41=IFCCARTESIANPOINT((1.,2.));\n\
             #42=IFCPOLYLINE((#40,#41));\n#43=IFCARBITRARYOPENPROFILEDEF(.CURVE.,$,#42);\n\
             #47=IFCDIRECTION((0.,1.,0.));\n\
             #44=IFCAXIS1PLACEMENT(#1,#47);\n#45=IFCSURFACEOFREVOLUTION(#43,$,#44);\n\
             #46=IFCRECTANGULARTRIMMEDSURFACE(#45,0.,0.,1.,1.,.T.,.T.);",
        );
        let m = tessellate_item(&f, 10).unwrap();
        assert_eq!(m.triangle_count(), 2);
        assert!((mesh_area(&m) - 6.0).abs() < 1e-12);
        assert!(mesh_normal_sum(&m)[2] > 0.0);
        assert_bbox(&m, [0.0, 0.0, 0.0], [3.0, 2.0, 0.0]);
        // U2 < U1 with Usense FALSE: the same rectangle, normal flipped.
        let m = tessellate_item(&f, 11).unwrap();
        assert!((mesh_area(&m) - 6.0).abs() < 1e-12);
        assert!(mesh_normal_sum(&m)[2] < 0.0);
        // Quarter cylinder: 12 chords × height 2, outward normal.
        let n = CIRCLE_SEGMENTS as f64;
        let quarter = 12.0 * 2.0 * 2.0 * (core::f64::consts::PI / n).sin();
        let m = tessellate_item(&f, 21).unwrap();
        assert!((mesh_area(&m) - quarter).abs() < 1e-9, "{}", mesh_area(&m));
        assert!(m.positions.iter().all(|p| p[0] >= -1e-12 && p[1] >= -1e-12));
        let ns = mesh_normal_sum(&m);
        assert!(ns[0] > 0.0 && ns[1] > 0.0, "{ns:?}");
        // Usense FALSE goes the long way round: three quarters.
        let m = tessellate_item(&f, 22).unwrap();
        assert!(
            (mesh_area(&m) - 3.0 * quarter).abs() < 1e-9,
            "{}",
            mesh_area(&m)
        );
        // Northern hemisphere: the pole row collapses, area ≈ 2π.
        let m = tessellate_item(&f, 31).unwrap();
        let exact = 2.0 * core::f64::consts::PI;
        let a = mesh_area(&m);
        assert!(a < exact && (exact - a) / exact < 1e-2, "{a}");
        assert!(m.positions.iter().all(|p| p[2] >= -1e-12));
        // A sampled-profile basis carries no schema parameters.
        assert_eq!(
            tessellate_item(&f, 46).unwrap_err(),
            GeometryError::Unsupported("IFCSURFACEOFREVOLUTION".to_string())
        );
    }

    #[test]
    fn curve_bounded_surface_on_a_plane_with_a_hole() {
        // p-curve boundaries in the plane's own (u, v): a 4×2 rectangle
        // outer minus a 1×1 square hole — exact area 7, normal +z.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #3=IFCPLANE(#2);\n\
             #10=IFCCARTESIANPOINT((0.,0.));\n#11=IFCCARTESIANPOINT((4.,0.));\n\
             #12=IFCCARTESIANPOINT((4.,2.));\n#13=IFCCARTESIANPOINT((0.,2.));\n\
             #14=IFCPOLYLINE((#10,#11,#12,#13,#10));\n#15=IFCPCURVE(#3,#14);\n\
             #16=IFCCOMPOSITECURVESEGMENT(.CONTINUOUS.,.T.,#15);\n\
             #17=IFCOUTERBOUNDARYCURVE((#16),.F.);\n\
             #20=IFCCARTESIANPOINT((1.,0.5));\n#21=IFCCARTESIANPOINT((2.,0.5));\n\
             #22=IFCCARTESIANPOINT((2.,1.5));\n#23=IFCCARTESIANPOINT((1.,1.5));\n\
             #24=IFCPOLYLINE((#20,#21,#22,#23,#20));\n#25=IFCPCURVE(#3,#24);\n\
             #26=IFCCOMPOSITECURVESEGMENT(.CONTINUOUS.,.T.,#25);\n\
             #27=IFCBOUNDARYCURVE((#26),.F.);\n\
             #30=IFCCURVEBOUNDEDSURFACE(#3,(#17,#27),.F.);\n\
             #31=IFCCURVEBOUNDEDSURFACE(#3,(#27,#17),.F.);\n\
             #32=IFCCURVEBOUNDEDSURFACE(#3,(#27),.T.);",
        );
        let m = tessellate_item(&f, 30).unwrap();
        assert!((mesh_area(&m) - 7.0).abs() < 1e-9, "{}", mesh_area(&m));
        assert!(mesh_normal_sum(&m)[2] > 0.0);
        assert!(m.positions.iter().all(|p| p[2] == 0.0));
        assert_bbox(&m, [0.0, 0.0, 0.0], [4.0, 2.0, 0.0]);
        // Boundaries is a SET: order does not matter.
        let m2 = tessellate_item(&f, 31).unwrap();
        assert!((mesh_area(&m2) - 7.0).abs() < 1e-9);
        // An implicit outer boundary needs a bounded basis.
        assert_eq!(
            tessellate_item(&f, 32).unwrap_err(),
            GeometryError::BadProfile
        );
    }

    #[test]
    fn curve_bounded_surface_cylinder_band_closes_through_the_seam() {
        // A p-curve rectangle spanning the full u period on a cylinder
        // of radius 2 between v = 0 and v = 5: the sheet closes across
        // the seam (its only open edges are the two rims), area ≈ 2π·2·5.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #3=IFCCYLINDRICALSURFACE(#2,2.);\n\
             #10=IFCCARTESIANPOINT((0.,0.));\n#11=IFCCARTESIANPOINT((6.283185307179586,0.));\n\
             #12=IFCCARTESIANPOINT((6.283185307179586,5.));\n#13=IFCCARTESIANPOINT((0.,5.));\n\
             #14=IFCPOLYLINE((#10,#11,#12,#13,#10));\n#15=IFCPCURVE(#3,#14);\n\
             #16=IFCCOMPOSITECURVESEGMENT(.CONTINUOUS.,.T.,#15);\n\
             #17=IFCOUTERBOUNDARYCURVE((#16),.F.);\n\
             #30=IFCCURVEBOUNDEDSURFACE(#3,(#17),.F.);",
        );
        let m = tessellate_item(&f, 30).unwrap();
        let exact = 2.0 * core::f64::consts::PI * 2.0 * 5.0;
        let a = mesh_area(&m);
        assert!(a < exact && (exact - a) / exact < 5e-3, "{a} vs {exact}");
        for p in &m.positions {
            assert!((p[0].hypot(p[1]) - 2.0).abs() < 1e-9, "{p:?}");
        }
        // Open edges only on the rims.
        let mut net: std::collections::HashMap<(u32, u32), i32> = std::collections::HashMap::new();
        for t in &m.triangles {
            for i in 0..3 {
                let (x, y) = (t[i], t[(i + 1) % 3]);
                *net.entry((x.min(y), x.max(y))).or_insert(0) += if x < y { 1 } else { -1 };
            }
        }
        for ((x, y), n) in net {
            if n != 0 {
                let (zx, zy) = (m.positions[x as usize][2], m.positions[y as usize][2]);
                assert!(zx == zy && (zx == 0.0 || zx == 5.0), "open edge {x}-{y}");
            }
        }
        // Outward normals.
        for t in &m.triangles {
            let (p, q, r) = (
                m.positions[t[0] as usize],
                m.positions[t[1] as usize],
                m.positions[t[2] as usize],
            );
            let n = cross_raw(
                [q[0] - p[0], q[1] - p[1], q[2] - p[2]],
                [r[0] - p[0], r[1] - p[1], r[2] - p[2]],
            );
            assert!(n[0] * p[0] + n[1] * p[1] > 0.0, "inward triangle {t:?}");
        }
    }

    #[test]
    fn curve_bounded_surface_sphere_with_implicit_outer_and_a_polar_hole() {
        // ImplicitOuter on a unit sphere: the whole sphere minus a cap
        // above latitude 60° (a winding p-curve hole at v = π/3, run in
        // −u so the kept region lies on its left): area =
        // 4π − 2π(1 − sin 60°).
        let mut pts = String::new();
        let mut ids = Vec::new();
        // The boundary closes at the period image of its start point
        // (u = −2π), the authored form of a loop that winds.
        for k in 0..=48 {
            let u = -2.0 * core::f64::consts::PI * (k as f64) / 48.0;
            pts.push_str(&format!(
                "#{}=IFCCARTESIANPOINT(({u},1.0471975511965976));\n",
                100 + k
            ));
            ids.push(format!("#{}", 100 + k));
        }
        let f = parse(&format!(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #3=IFCSPHERICALSURFACE(#2,1.);\n{pts}\
             #14=IFCPOLYLINE(({}));\n#15=IFCPCURVE(#3,#14);\n\
             #16=IFCCOMPOSITECURVESEGMENT(.CONTINUOUS.,.T.,#15);\n\
             #17=IFCBOUNDARYCURVE((#16),.F.);\n\
             #30=IFCCURVEBOUNDEDSURFACE(#3,(#17),.T.);",
            ids.join(",")
        ));
        let m = tessellate_item(&f, 30).unwrap();
        let pi = core::f64::consts::PI;
        let exact = 4.0 * pi - 2.0 * pi * (1.0 - (pi / 3.0).sin());
        let a = mesh_area(&m);
        assert!(a < exact && (exact - a) / exact < 1e-2, "{a} vs {exact}");
        // Nothing above the cap's latitude.
        let zmax = (pi / 3.0).sin();
        assert!(m.positions.iter().all(|p| p[2] <= zmax + 1e-9));
        assert!(m.positions.iter().any(|p| p[2] < -0.99));
    }

    /// A closed p-curve polyline boundary (hole) on basis `#3`:
    /// instances `base..base + n + 3`, the boundary curve at
    /// `base + n + 3`.
    fn pcurve_boundary(base: u64, pts: &[[f64; 2]]) -> (String, u64) {
        let mut src = String::new();
        let mut ids = Vec::new();
        for (k, p) in pts.iter().chain(pts.first()).enumerate() {
            let id = base + k as u64;
            src.push_str(&format!(
                "#{id}=IFCCARTESIANPOINT(({:?},{:?}));\n",
                p[0], p[1]
            ));
            ids.push(format!("#{id}"));
        }
        let n = base + pts.len() as u64 + 1;
        src.push_str(&format!(
            "#{n}=IFCPOLYLINE(({}));\n#{}=IFCPCURVE(#3,#{n});\n\
             #{}=IFCCOMPOSITECURVESEGMENT(.CONTINUOUS.,.T.,#{});\n\
             #{}=IFCBOUNDARYCURVE((#{}),.F.);\n",
            ids.join(","),
            n + 1,
            n + 2,
            n + 1,
            n + 3,
            n + 2
        ));
        (src, n + 3)
    }

    /// Edges traversed an unbalanced number of times, and the smallest
    /// triangle quality (twice the area over the squared longest edge).
    fn open_edges_and_quality(m: &TriMesh) -> (Vec<(u32, u32)>, f64) {
        let mut net: std::collections::HashMap<(u32, u32), i32> = std::collections::HashMap::new();
        let mut worst = f64::INFINITY;
        for t in &m.triangles {
            let p: Vec<[f64; 3]> = t.iter().map(|&i| m.positions[i as usize]).collect();
            let mut longest = 0.0f64;
            for i in 0..3 {
                let (x, y) = (t[i], t[(i + 1) % 3]);
                *net.entry((x.min(y), x.max(y))).or_insert(0) += if x < y { 1 } else { -1 };
                longest = longest.max(dist(p[i], p[(i + 1) % 3]));
            }
            let n = cross_raw(
                [p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]],
                [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]],
            );
            let area2 = dot_raw(n, n).sqrt();
            worst = worst.min(area2 / (longest * longest));
        }
        let mut open: Vec<(u32, u32)> = net
            .into_iter()
            .filter(|&(_, n)| n != 0)
            .map(|(e, _)| e)
            .collect();
        open.sort_unstable();
        (open, worst)
    }

    #[test]
    fn curve_bounded_surface_torus_with_implicit_outer() {
        // ImplicitOuter on a torus (R = 3, r = 1), a surface closed in
        // both parameters: the whole tube minus rectangular parameter
        // holes. One hole straddles u = 0 and one v = 0, so both seams
        // have to be placed clear of them; the sheet closes through
        // both seams (open edges only on the hole rims) with no sliver
        // triangles, normals outward.
        let (major, minor) = (3.0f64, 1.0f64);
        let rects: [[f64; 4]; 3] = [
            [-0.4, 0.5, 0.6, 1.4],  // straddles the u seam
            [2.0, 2.9, -0.5, 0.45], // straddles the v seam
            [4.0, 4.6, 2.5, 3.6],   // on the inner side of the tube
        ];
        let hole_area = |r: &[f64; 4]| {
            minor
                * ((r[1] - r[0]) * major * (r[3] - r[2])
                    + (r[1] - r[0]) * minor * (r[3].sin() - r[2].sin()))
        };
        let full = 4.0 * core::f64::consts::PI.powi(2) * major * minor;
        let mut src = String::from(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #3=IFCTOROIDALSURFACE(#2,3.,1.);\n",
        );
        let mut bounds = Vec::new();
        for (k, r) in rects.iter().enumerate() {
            let (s, id) = pcurve_boundary(
                100 + 20 * k as u64,
                &[[r[0], r[2]], [r[1], r[2]], [r[1], r[3]], [r[0], r[3]]],
            );
            src.push_str(&s);
            bounds.push(id);
        }
        src.push_str(&format!(
            "#30=IFCCURVEBOUNDEDSURFACE(#3,(#{}),.T.);\n\
             #31=IFCCURVEBOUNDEDSURFACE(#3,(#{},#{},#{}),.T.);",
            bounds[0], bounds[0], bounds[1], bounds[2]
        ));
        let f = parse(&src);
        for (id, holes) in [(30u64, &rects[..1]), (31, &rects[..])] {
            let m = tessellate_item(&f, id).unwrap();
            let exact = full - holes.iter().map(hole_area).sum::<f64>();
            let a = mesh_area(&m);
            assert!(
                a < exact && (exact - a) / exact < 1e-2,
                "#{id}: {a} vs {exact}"
            );
            // Every vertex on the torus.
            for p in &m.positions {
                let d = (p[0].hypot(p[1]) - major).hypot(p[2]);
                assert!((d - minor).abs() < 1e-9, "{p:?}");
            }
            let (open, quality) = open_edges_and_quality(&m);
            assert!(quality > 1e-3, "#{id}: sliver triangle, quality {quality}");
            // The open edges are exactly the hole rims: every open-edge
            // vertex lies on one of the hole rectangles' boundaries.
            assert!(!open.is_empty());
            let tau = 2.0 * core::f64::consts::PI;
            for (x, y) in open {
                for i in [x, y] {
                    let p = m.positions[i as usize];
                    let u = p[1].atan2(p[0]);
                    let v = p[2].atan2(p[0].hypot(p[1]) - major);
                    let near = |a: f64, b: f64| {
                        let d = (a - b).rem_euclid(tau);
                        d.min(tau - d) < 1e-9
                    };
                    let within =
                        |a: f64, lo: f64, hi: f64| (a - lo).rem_euclid(tau) <= hi - lo + 1e-9;
                    assert!(
                        holes.iter().any(|r| {
                            ((near(u, r[0]) || near(u, r[1])) && within(v, r[2], r[3]))
                                || ((near(v, r[2]) || near(v, r[3])) && within(u, r[0], r[1]))
                        }),
                        "#{id}: open edge off the hole rims at u {u} v {v}"
                    );
                }
            }
            // Outward normals: away from the tube centre circle.
            for t in &m.triangles {
                let (p, q, r) = (
                    m.positions[t[0] as usize],
                    m.positions[t[1] as usize],
                    m.positions[t[2] as usize],
                );
                let n = cross_raw(
                    [q[0] - p[0], q[1] - p[1], q[2] - p[2]],
                    [r[0] - p[0], r[1] - p[1], r[2] - p[2]],
                );
                let c = [
                    (p[0] + q[0] + r[0]) / 3.0,
                    (p[1] + q[1] + r[1]) / 3.0,
                    (p[2] + q[2] + r[2]) / 3.0,
                ];
                let rho = c[0].hypot(c[1]);
                let out = [c[0] - major * c[0] / rho, c[1] - major * c[1] / rho, c[2]];
                assert!(dot_raw(n, out) > 0.0, "#{id}: inward triangle {t:?}");
            }
        }
    }

    #[test]
    fn curve_bounded_surface_sphere_with_an_equatorial_hole_closes_at_the_poles() {
        // ImplicitOuter on a sphere with one small hole on the equator:
        // the sheet closes through the seam meridian and both poles —
        // open edges only on the hole rim, each pole a single vertex,
        // no sliver triangles around them.
        let r = [1.0f64, 1.5, -0.25, 0.25];
        let (s, id) = pcurve_boundary(
            100,
            &[[r[0], r[2]], [r[1], r[2]], [r[1], r[3]], [r[0], r[3]]],
        );
        let f = parse(&format!(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #3=IFCSPHERICALSURFACE(#2,2.);\n{s}\
             #30=IFCCURVEBOUNDEDSURFACE(#3,(#{id}),.T.);"
        ));
        let m = tessellate_item(&f, 30).unwrap();
        let exact =
            4.0 * core::f64::consts::PI * 4.0 - 4.0 * (r[1] - r[0]) * (r[3].sin() - r[2].sin());
        let a = mesh_area(&m);
        assert!(a < exact && (exact - a) / exact < 1e-2, "{a} vs {exact}");
        let (open, quality) = open_edges_and_quality(&m);
        assert!(quality > 1e-3, "sliver triangle, quality {quality}");
        for (x, y) in open {
            for i in [x, y] {
                let p = m.positions[i as usize];
                assert!(
                    p[2].abs() <= 2.0 * 0.25f64.sin() + 1e-9,
                    "open edge at {p:?}"
                );
            }
        }
        for pole in [2.0, -2.0] {
            let n = m
                .positions
                .iter()
                .filter(|p| (p[2] - pole).abs() < 1e-9)
                .count();
            assert_eq!(n, 1, "pole {pole}");
        }
    }

    #[test]
    fn curve_bounded_surface_from_surface_curves_inverts_3d_geometry() {
        // Boundaries as IfcSurfaceCurves whose only p-curves live on
        // another surface: the 3-D circles are inverted on the cylinder
        // (radius 1) — a band between z = 0 and z = 3, area ≈ 6π.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #3=IFCCYLINDRICALSURFACE(#2,1.);\n#4=IFCPLANE(#2);\n\
             #5=IFCCARTESIANPOINT((0.,0.,3.));\n#6=IFCAXIS2PLACEMENT3D(#5,$,$);\n\
             #7=IFCCIRCLE(#2,1.);\n#8=IFCCIRCLE(#6,1.);\n\
             #9=IFCCARTESIANPOINT((0.,0.));\n#10=IFCCARTESIANPOINT((1.,0.));\n\
             #11=IFCPOLYLINE((#9,#10));\n#12=IFCPCURVE(#4,#11);\n\
             #13=IFCSURFACECURVE(#7,(#12),.CURVE3D.);\n\
             #14=IFCSURFACECURVE(#8,(#12),.CURVE3D.);\n\
             #15=IFCCOMPOSITECURVESEGMENT(.CONTINUOUS.,.T.,#13);\n\
             #16=IFCOUTERBOUNDARYCURVE((#15),.F.);\n\
             #17=IFCCOMPOSITECURVESEGMENT(.CONTINUOUS.,.F.,#14);\n\
             #18=IFCBOUNDARYCURVE((#17),.F.);\n\
             #30=IFCCURVEBOUNDEDSURFACE(#3,(#16,#18),.F.);",
        );
        let m = tessellate_item(&f, 30).unwrap();
        let exact = 6.0 * core::f64::consts::PI;
        let a = mesh_area(&m);
        assert!(a < exact && (exact - a) / exact < 5e-3, "{a} vs {exact}");
        assert_bbox(&m, [-1.0, -1.0, 0.0], [1.0, 1.0, 3.0]);
    }

    #[test]
    fn advanced_brep_is_a_boolean_operand() {
        // The curved cylinder Brep clipped by the half-space above z = 1
        // (AgreementFlag FALSE: the positive side is the removed
        // region): the watertight remainder is the lower half.
        let src = format!(
            "{CYLINDER_BREP}\
             #70=IFCCARTESIANPOINT((0.,0.,1.));\n#71=IFCAXIS2PLACEMENT3D(#70,$,$);\n\
             #72=IFCPLANE(#71);\n#73=IFCHALFSPACESOLID(#72,.F.);\n\
             #74=IFCBOOLEANCLIPPINGRESULT(.DIFFERENCE.,#61,#73);"
        );
        let f = parse(&src);
        let whole = tessellate_item(&f, 61).unwrap();
        let m = tessellate_item(&f, 74).unwrap();
        assert_watertight(&m);
        let v = m.signed_volume();
        assert!((v - whole.signed_volume() / 2.0).abs() < 1e-6, "{v}");
        assert_bbox_tol(&m, [-1.0, -1.0, 0.0], [1.0, 1.0, 1.0], 1e-9);
    }

    #[test]
    fn nurbs_circle_profile_extrudes_like_a_circle_profile() {
        // The rational quadratic circle meshes at the IfcCircle density
        // (48 segments) and its extrusion volume matches π r² h to the
        // polygon-inscription error.
        let src = format!(
            "{}#20=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#10);\n\
             #21=IFCDIRECTION((0.,0.,1.));\n\
             #22=IFCEXTRUDEDAREASOLID(#20,$,#21,3.);",
            nurbs_circle(1, 2.0)
        );
        let f = parse(&src);
        let m = tessellate_item(&f, 22).unwrap();
        assert_eq!(m.vertex_count(), 96, "48-gon ring, top and bottom");
        for p in &m.positions {
            let r = (p[0] * p[0] + p[1] * p[1]).sqrt();
            assert!((r - 2.0).abs() < 1e-9, "sample off the circle: {p:?}");
        }
        let exact = core::f64::consts::PI * 4.0 * 3.0;
        let v = m.signed_volume();
        assert!((v - exact).abs() / exact < 5e-3, "{v} vs {exact}");
        assert!(v < exact, "inscribed polygon underestimates");
    }

    #[test]
    fn bspline_directrix_sweeps_a_disk_with_parameter_trims() {
        // A degree-1 B-spline directrix is its control polygon: the
        // swept disk matches the IfcPolyline sweep exactly, and
        // StartParam / EndParam trim to the curve's own knot domain.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCCARTESIANPOINT((0.,0.,10.));\n\
             #3=IFCBSPLINECURVEWITHKNOTS(1,(#1,#2),.POLYLINE_FORM.,.F.,.F.,(2,2),(0.,10.),.UNSPECIFIED.);\n\
             #4=IFCPOLYLINE((#1,#2));\n\
             #10=IFCSWEPTDISKSOLID(#3,1.,$,$,$);\n\
             #11=IFCSWEPTDISKSOLID(#4,1.,$,$,$);\n\
             #12=IFCSWEPTDISKSOLID(#3,1.,$,2.,7.);",
        );
        let a = tessellate_item(&f, 10).unwrap();
        let b = tessellate_item(&f, 11).unwrap();
        assert_eq!(a, b);
        let trimmed = tessellate_item(&f, 12).unwrap();
        assert!((trimmed.signed_volume() - a.signed_volume() / 2.0).abs() < 1e-9);
        let zs: Vec<f64> = trimmed.positions.iter().map(|p| p[2]).collect();
        assert!(
            zs.iter()
                .all(|z| (*z - 2.0).abs() < 1e-9 || (*z - 7.0).abs() < 1e-9)
        );
    }

    #[test]
    fn cubic_bspline_directrix_tube_volume_tracks_arc_length() {
        // A cubic through a gentle S: the tube volume ≈ π r² × path
        // length (straight-segment sweep of a slowly bending path).
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCCARTESIANPOINT((10.,0.,0.));\n\
             #3=IFCCARTESIANPOINT((20.,5.,0.));\n#4=IFCCARTESIANPOINT((30.,5.,0.));\n\
             #5=IFCBSPLINECURVEWITHKNOTS(3,(#1,#2,#3,#4),.UNSPECIFIED.,.F.,.F.,(4,4),(0.,1.),.UNSPECIFIED.);\n\
             #10=IFCSWEPTDISKSOLID(#5,0.5,$,$,$);",
        );
        let m = tessellate_item(&f, 10).unwrap();
        // Path length from the sampled directrix.
        let pts = curve_points_3d(&f, 5, 0).unwrap();
        assert!(pts.len() >= 40, "{}", pts.len());
        let len: f64 = pts
            .windows(2)
            .map(|w| {
                ((w[1][0] - w[0][0]).powi(2)
                    + (w[1][1] - w[0][1]).powi(2)
                    + (w[1][2] - w[0][2]).powi(2))
                .sqrt()
            })
            .sum();
        assert!(len > 30.0 && len < 32.0, "{len}");
        let n = CIRCLE_SEGMENTS as f64;
        let disk = 0.5 * n * 0.25 * (2.0 * core::f64::consts::PI / n).sin();
        let v = m.signed_volume();
        assert!(
            (v - disk * len).abs() / (disk * len) < 1e-2,
            "{v} vs {}",
            disk * len
        );
    }

    #[test]
    fn ifc2x3_bezier_profile_is_its_control_polygon_at_degree_one() {
        // IfcBezierCurve (no knot list): degree 1 over four points is
        // the closed triangle; the extrusion volume is area × depth.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.));\n#2=IFCCARTESIANPOINT((4.,0.));\n\
             #3=IFCCARTESIANPOINT((0.,3.));\n\
             #4=IFCBEZIERCURVE(1,(#1,#2,#3,#1),.POLYLINE_FORM.,.T.,.F.);\n\
             #5=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#4);\n\
             #6=IFCDIRECTION((0.,0.,1.));\n\
             #7=IFCEXTRUDEDAREASOLID(#5,$,#6,2.);\n\
             #8=IFCRATIONALBEZIERCURVE(2,(#1,#2,#3),.UNSPECIFIED.,.F.,.F.,(1.,2.,1.));\n\
             #9=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#8);\n\
             #10=IFCEXTRUDEDAREASOLID(#9,$,#6,2.);",
        );
        let m = tessellate_item(&f, 7).unwrap();
        assert_eq!(m.vertex_count(), 6);
        assert!((m.signed_volume() - 12.0).abs() < 1e-9);
        // A rational quadratic Bézier from (0,0) to (0,3) pulled toward
        // (4,0) stays inside its control triangle: closed by the
        // extractor it encloses less than the triangle, more than
        // nothing, and every sample lies in the triangle's bounding box.
        let curved = tessellate_item(&f, 10).unwrap();
        let v = curved.signed_volume();
        assert!(v > 0.0 && v < 12.0, "{v}");
        assert!(
            curved
                .positions
                .iter()
                .all(|p| p[0] >= -1e-12 && p[0] <= 4.0 && p[1] >= -1e-12 && p[1] <= 3.0)
        );
    }

    #[test]
    fn malformed_bspline_is_rejected() {
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCCARTESIANPOINT((1.,0.,0.));\n\
             #3=IFCCARTESIANPOINT((1.,1.,0.));\n\
             #4=IFCBSPLINECURVEWITHKNOTS(2,(#1,#2,#3),.UNSPECIFIED.,.F.,.F.,(3,2),(0.,1.),.UNSPECIFIED.);\n\
             #5=IFCBSPLINECURVEWITHKNOTS(2,(#1,#2,#3),.UNSPECIFIED.,.F.,.F.,(3,3),(1.,1.),.UNSPECIFIED.);\n\
             #6=IFCRATIONALBSPLINECURVEWITHKNOTS(2,(#1,#2,#3),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.,(1.,0.,1.));\n\
             #7=IFCBEZIERCURVE(2,(#1,#2),.UNSPECIFIED.,.F.,.F.);",
        );
        for id in [4, 5, 6, 7] {
            assert_eq!(
                curve_points_3d(&f, id, 0).unwrap_err(),
                GeometryError::BadProfile,
                "#{id}"
            );
        }
    }

    #[test]
    fn triangulated_unit_tetra() {
        // 4 points, 1 triangle (1-based indices into the point list).
        let f = parse(
            "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(0.,1.,0.),(0.,0.,1.)));\n\
             #2=IFCTRIANGULATEDFACESET(#1,$,.T.,((1,2,3),(1,3,4)),$);",
        );
        let m = tessellate_item(&f, 2).unwrap();
        assert_eq!(m.vertex_count(), 4);
        assert_eq!(m.triangle_count(), 2);
        // 1-based → 0-based.
        assert_eq!(m.triangles[0], [0, 1, 2]);
        assert_eq!(m.triangles[1], [0, 2, 3]);
        assert_eq!(m.positions[3], [0.0, 0.0, 1.0]);
    }

    #[test]
    fn triangulated_with_pn_index_indirection() {
        // PnIndex remaps CoordIndex values to point rows: CoordIndex
        // value 1 → PnIndex[1] = 3 → point row 3 (0-based vertex 2).
        let f = parse(
            "#1=IFCCARTESIANPOINTLIST3D(((9.,9.,9.),(8.,8.,8.),(0.,0.,0.),(1.,0.,0.),(0.,1.,0.)));\n\
             #2=IFCTRIANGULATEDFACESET(#1,$,.T.,((1,2,3)),(3,4,5));",
        );
        let m = tessellate_item(&f, 2).unwrap();
        // CoordIndex (1,2,3) → PnIndex rows (3,4,5) → 0-based (2,3,4).
        assert_eq!(m.triangles, vec![[2, 3, 4]]);
        assert_eq!(m.positions[2], [0.0, 0.0, 0.0]);
    }

    #[test]
    fn polygonal_quad_fan_triangulates() {
        // One quad face (4 indices) fan-triangulates into 2 triangles.
        let f = parse(
            "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(1.,1.,0.),(0.,1.,0.)));\n\
             #2=IFCINDEXEDPOLYGONALFACE((1,2,3,4));\n\
             #3=IFCPOLYGONALFACESET(#1,$,(#2),$);",
        );
        let m = tessellate_item(&f, 3).unwrap();
        assert_eq!(m.vertex_count(), 4);
        assert_eq!(m.triangle_count(), 2);
        assert_eq!(m.triangles[0], [0, 1, 2]);
        assert_eq!(m.triangles[1], [0, 2, 3]);
    }

    #[test]
    fn polygonal_face_with_voids_leaves_hole_open() {
        // A 4×4 square face (area 16) with a central 2×2 void (area 4)
        // via IfcIndexedPolygonalFaceWithVoids.InnerCoordIndices.
        let f = parse(
            "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(4.,0.,0.),(4.,4.,0.),(0.,4.,0.),\
             (1.,1.,0.),(3.,1.,0.),(3.,3.,0.),(1.,3.,0.)));\n\
             #2=IFCINDEXEDPOLYGONALFACEWITHVOIDS((1,2,3,4),((5,6,7,8)));\n\
             #3=IFCPOLYGONALFACESET(#1,.F.,(#2),$);",
        );
        let m = tessellate_item(&f, 3).unwrap();
        assert_eq!(m.vertex_count(), 8);
        // Face area = 16 − 4; no triangle centroid inside the void.
        let area: f64 = m
            .triangles
            .iter()
            .map(|t| {
                let a = m.positions[t[0] as usize];
                let b = m.positions[t[1] as usize];
                let c = m.positions[t[2] as usize];
                0.5 * ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])).abs()
            })
            .sum();
        assert!((area - 12.0).abs() < 1e-9, "{area}");
        for t in &m.triangles {
            let ps: Vec<[f64; 3]> = t.iter().map(|&v| m.positions[v as usize]).collect();
            let cx = (ps[0][0] + ps[1][0] + ps[2][0]) / 3.0;
            let cy = (ps[0][1] + ps[1][1] + ps[2][1]) / 3.0;
            assert!(
                !(1.0..3.0).contains(&cx) || !(1.0..3.0).contains(&cy),
                "triangle centroid ({cx},{cy}) inside the void"
            );
        }
    }

    #[test]
    fn polygonal_concave_face_covers_exact_area() {
        // A concave L-shaped polygonal face (area 3): the ear-clipped
        // path must not spill outside the notch.
        let f = parse(
            "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(2.,0.,0.),(2.,1.,0.),(1.,1.,0.),\
             (1.,2.,0.),(0.,2.,0.)));\n\
             #2=IFCINDEXEDPOLYGONALFACE((1,2,3,4,5,6));\n\
             #3=IFCPOLYGONALFACESET(#1,.F.,(#2),$);",
        );
        let m = tessellate_item(&f, 3).unwrap();
        let area: f64 = m
            .triangles
            .iter()
            .map(|t| {
                let a = m.positions[t[0] as usize];
                let b = m.positions[t[1] as usize];
                let c = m.positions[t[2] as usize];
                0.5 * ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])).abs()
            })
            .sum();
        assert!((area - 3.0).abs() < 1e-9, "{area}");
    }

    #[test]
    fn shape_representation_skips_unsupported_items() {
        // A representation mixing an unsupported item (an annotation
        // text literal) with a triangulated body still yields the body
        // mesh.
        let f = parse(
            "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(0.,1.,0.)));\n\
             #2=IFCTRIANGULATEDFACESET(#1,$,.T.,((1,2,3)),$);\n\
             #3=IFCTEXTLITERAL('x',#9,.LEFT.);\n\
             #4=IFCSHAPEREPRESENTATION(#8,'Body','Tessellation',(#3,#2));",
        );
        let m = mesh_from_shape_representation(&f, 4).unwrap();
        assert_eq!(m.triangle_count(), 1);
    }

    #[test]
    fn all_unsupported_surfaces_keyword() {
        let f = parse(
            "#3=IFCTEXTLITERAL('x',#9,.LEFT.);\n\
             #4=IFCSHAPEREPRESENTATION(#8,'Body','SweptSolid',(#3));",
        );
        let err = mesh_from_shape_representation(&f, 4).unwrap_err();
        assert_eq!(
            err,
            GeometryError::Unsupported("IFCTEXTLITERAL".to_string())
        );
    }

    #[test]
    fn out_of_range_index_is_error() {
        let f = parse(
            "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.)));\n\
             #2=IFCTRIANGULATEDFACESET(#1,$,.T.,((1,2,3)),$);",
        );
        assert_eq!(
            tessellate_item(&f, 2).unwrap_err(),
            GeometryError::IndexOutOfRange
        );
    }

    #[test]
    fn zero_index_rejected() {
        let f = parse(
            "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(0.,1.,0.)));\n\
             #2=IFCTRIANGULATEDFACESET(#1,$,.T.,((0,1,2)),$);",
        );
        assert_eq!(
            tessellate_item(&f, 2).unwrap_err(),
            GeometryError::IndexOutOfRange
        );
    }

    fn approx(a: [f64; 3], b: [f64; 3]) {
        for i in 0..3 {
            assert!((a[i] - b[i]).abs() < 1e-9, "axis {i}: {a:?} != {b:?}");
        }
    }

    #[test]
    fn default_axes_are_world_identity() {
        // Axis = $, RefDirection = $ → X=[1,0,0] Y=[0,1,0] Z=[0,0,1].
        let [x, y, z] = build_axes(None, None);
        approx(x, [1.0, 0.0, 0.0]);
        approx(y, [0.0, 1.0, 0.0]);
        approx(z, [0.0, 0.0, 1.0]);
    }

    #[test]
    fn explicit_z_and_x_axes_round_trip() {
        // Axis=[0,0,1] RefDirection=[1,0,0] is the canonical identity
        // basis, just written out explicitly.
        let [x, y, z] = build_axes(Some([0.0, 0.0, 1.0]), Some([1.0, 0.0, 0.0]));
        approx(x, [1.0, 0.0, 0.0]);
        approx(y, [0.0, 1.0, 0.0]);
        approx(z, [0.0, 0.0, 1.0]);
    }

    #[test]
    fn ref_direction_is_orthogonalised_against_axis() {
        // Z=[0,0,1], RefDirection=[1,1,0] (not unit, not ⟂ to Z but
        // already in-plane): X must be normalised [1,1,0], Y = Z×X.
        let [x, y, z] = build_axes(Some([0.0, 0.0, 1.0]), Some([1.0, 1.0, 0.0]));
        let s = 1.0 / 2f64.sqrt();
        approx(x, [s, s, 0.0]);
        approx(z, [0.0, 0.0, 1.0]);
        // Y = Z × X = [-s, s, 0].
        approx(y, [-s, s, 0.0]);
    }

    #[test]
    fn ref_direction_projected_out_of_plane_component() {
        // Z=[0,0,1], RefDirection=[1,0,1]: the Z component is projected
        // away, leaving X=[1,0,0].
        let [x, _y, z] = build_axes(Some([0.0, 0.0, 1.0]), Some([1.0, 0.0, 1.0]));
        approx(z, [0.0, 0.0, 1.0]);
        approx(x, [1.0, 0.0, 0.0]);
    }

    #[test]
    fn rotated_axis_builds_orthonormal_basis() {
        // Z pointing along world +X. Default RefDirection handling must
        // still yield an orthonormal right-handed basis.
        let [x, y, z] = build_axes(Some([1.0, 0.0, 0.0]), None);
        approx(z, [1.0, 0.0, 0.0]);
        // X ⟂ Z, Y = Z × X — verify orthonormality + handedness.
        assert!((dot(x, z)).abs() < 1e-9);
        assert!((dot(y, z)).abs() < 1e-9);
        assert!((dot(x, y)).abs() < 1e-9);
        approx(cross(z, x), y);
    }

    #[test]
    fn placement_transform_translates_to_location() {
        // A single absolute IfcLocalPlacement at (10,20,30), identity
        // rotation → a point at local origin maps to (10,20,30).
        let f = parse(
            "#1=IFCCARTESIANPOINT((10.,20.,30.));\n\
             #2=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #3=IFCLOCALPLACEMENT($,#2);",
        );
        let t = placement_transform(&f, 3).unwrap();
        approx(t.apply([0.0, 0.0, 0.0]), [10.0, 20.0, 30.0]);
        approx(t.apply([1.0, 2.0, 3.0]), [11.0, 22.0, 33.0]);
    }

    #[test]
    fn placement_transform_composes_chain() {
        // Parent translates by (100,0,0); child translates by (0,5,0)
        // relative to parent → world (100,5,0) for the child origin.
        let f = parse(
            "#1=IFCCARTESIANPOINT((100.,0.,0.));\n\
             #2=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #3=IFCLOCALPLACEMENT($,#2);\n\
             #4=IFCCARTESIANPOINT((0.,5.,0.));\n\
             #5=IFCAXIS2PLACEMENT3D(#4,$,$);\n\
             #6=IFCLOCALPLACEMENT(#3,#5);",
        );
        let t = placement_transform(&f, 6).unwrap();
        approx(t.apply([0.0, 0.0, 0.0]), [100.0, 5.0, 0.0]);
        approx(t.apply([1.0, 1.0, 1.0]), [101.0, 6.0, 1.0]);
    }

    #[test]
    fn placement_transform_rotation_then_translation() {
        // Z=+Y (90° rotation mapping local +Z onto world +Y) with a
        // translation: verify the rotation is applied to local axes
        // before the translation.
        // Axis (local Z) = world +Y; RefDirection (local X) = world +X.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCDIRECTION((0.,1.,0.));\n\
             #3=IFCDIRECTION((1.,0.,0.));\n\
             #4=IFCAXIS2PLACEMENT3D(#1,#2,#3);\n\
             #5=IFCLOCALPLACEMENT($,#4);",
        );
        let t = placement_transform(&f, 5).unwrap();
        // local +Z (0,0,1) → world +Y (0,1,0).
        approx(t.apply([0.0, 0.0, 1.0]), [0.0, 1.0, 0.0]);
        // local +X (1,0,0) → world +X (1,0,0).
        approx(t.apply([1.0, 0.0, 0.0]), [1.0, 0.0, 0.0]);
    }

    #[test]
    fn placement_cycle_is_bounded() {
        // A self-referential PlacementRelTo must not loop forever.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #3=IFCLOCALPLACEMENT(#3,#2);",
        );
        // Should return Ok within the depth cap (identity translation).
        let t = placement_transform(&f, 3).unwrap();
        approx(t.apply([7.0, 8.0, 9.0]), [7.0, 8.0, 9.0]);
    }

    #[test]
    fn trimesh_transform_applies_to_all_vertices() {
        let mut m = TriMesh {
            positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]],
            triangles: vec![],
        };
        let t = Transform {
            cols: Transform::IDENTITY.cols,
            translation: [5.0, 0.0, 0.0],
        };
        let moved = m.transformed(&t);
        approx(moved.positions[0], [5.0, 0.0, 0.0]);
        approx(moved.positions[1], [6.0, 0.0, 0.0]);
        m.transform(&t);
        approx(m.positions[0], [5.0, 0.0, 0.0]);
    }

    #[test]
    fn faceted_brep_tetra_dedups_shared_points() {
        // A 4-point tetrahedron as an IfcFacetedBrep: 4 triangular faces,
        // each an IfcFaceOuterBound over an IfcPolyLoop. The 4 points are
        // shared across faces and must pool to exactly 4 vertices.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCCARTESIANPOINT((1.,0.,0.));\n\
             #3=IFCCARTESIANPOINT((0.,1.,0.));\n\
             #4=IFCCARTESIANPOINT((0.,0.,1.));\n\
             #10=IFCPOLYLOOP((#1,#2,#3));\n\
             #11=IFCPOLYLOOP((#1,#2,#4));\n\
             #12=IFCPOLYLOOP((#1,#3,#4));\n\
             #13=IFCPOLYLOOP((#2,#3,#4));\n\
             #20=IFCFACEOUTERBOUND(#10,.T.);\n\
             #21=IFCFACEOUTERBOUND(#11,.T.);\n\
             #22=IFCFACEOUTERBOUND(#12,.T.);\n\
             #23=IFCFACEOUTERBOUND(#13,.T.);\n\
             #30=IFCFACE((#20));\n\
             #31=IFCFACE((#21));\n\
             #32=IFCFACE((#22));\n\
             #33=IFCFACE((#23));\n\
             #40=IFCCLOSEDSHELL((#30,#31,#32,#33));\n\
             #41=IFCFACETEDBREP(#40);",
        );
        let m = tessellate_item(&f, 41).unwrap();
        // 4 unique cartesian points → 4 pooled vertices (not 12).
        assert_eq!(m.vertex_count(), 4);
        // 4 triangular faces → 4 triangles.
        assert_eq!(m.triangle_count(), 4);
        // First face (#1,#2,#3) pools to vertices 0,1,2 in encounter order.
        assert_eq!(m.triangles[0], [0, 1, 2]);
        assert_eq!(m.positions[0], [0.0, 0.0, 0.0]);
        assert_eq!(m.positions[3], [0.0, 0.0, 1.0]);
    }

    #[test]
    fn faceted_brep_quad_face_fan_triangulates() {
        // A single 4-point face fan-triangulates into 2 triangles, and an
        // untyped IfcFaceBound (no IfcFaceOuterBound) is accepted as the
        // outer loop.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCCARTESIANPOINT((1.,0.,0.));\n\
             #3=IFCCARTESIANPOINT((1.,1.,0.));\n\
             #4=IFCCARTESIANPOINT((0.,1.,0.));\n\
             #10=IFCPOLYLOOP((#1,#2,#3,#4));\n\
             #20=IFCFACEBOUND(#10,.T.);\n\
             #30=IFCFACE((#20));\n\
             #40=IFCCLOSEDSHELL((#30));\n\
             #41=IFCFACETEDBREP(#40);",
        );
        let m = tessellate_item(&f, 41).unwrap();
        assert_eq!(m.vertex_count(), 4);
        assert_eq!(m.triangle_count(), 2);
        assert_eq!(m.triangles[0], [0, 1, 2]);
        assert_eq!(m.triangles[1], [0, 2, 3]);
    }

    #[test]
    fn face_bound_orientation_false_reverses_loop() {
        // Two identical faces sharing one stored loop, one bound .T.
        // and one .F. (the digest §2.1 shared-loop reuse case): the .F.
        // face must triangulate with the reverse winding.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCCARTESIANPOINT((1.,0.,0.));\n\
             #3=IFCCARTESIANPOINT((0.,1.,0.));\n\
             #10=IFCPOLYLOOP((#1,#2,#3));\n\
             #20=IFCFACEOUTERBOUND(#10,.T.);\n\
             #21=IFCFACEOUTERBOUND(#10,.F.);\n\
             #30=IFCFACE((#20));\n\
             #31=IFCFACE((#21));\n\
             #40=IFCOPENSHELL((#30,#31));\n\
             #41=IFCSHELLBASEDSURFACEMODEL((#40));",
        );
        let m = tessellate_item(&f, 41).unwrap();
        assert_eq!(m.triangle_count(), 2);
        // Stored order for the .T. bound; reversed for the .F. bound.
        assert_eq!(m.triangles[0], [0, 1, 2]);
        assert_eq!(m.triangles[1], [2, 1, 0]);
    }

    #[test]
    fn closed_shell_mixed_orientations_yield_outward_normals() {
        // A unit-ish tetrahedron authored with consistently OUTWARD
        // effective windings, two of them stored reversed and flagged
        // .F.: the shell must enclose volume 1/6 POSITIVELY (digest
        // §2.2/§4: outer bounds CCW seen from outside after applying
        // Orientation).
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCCARTESIANPOINT((1.,0.,0.));\n\
             #3=IFCCARTESIANPOINT((0.,1.,0.));\n\
             #4=IFCCARTESIANPOINT((0.,0.,1.));\n\
             /* outward loops: bottom (1,3,2), sides (1,2,4),(2,3,4),(3,1,4) */\n\
             #10=IFCPOLYLOOP((#1,#3,#2));\n\
             #11=IFCPOLYLOOP((#1,#2,#4));\n\
             /* stored REVERSED, flagged .F. → effective (2,3,4)/(3,1,4) */\n\
             #12=IFCPOLYLOOP((#4,#3,#2));\n\
             #13=IFCPOLYLOOP((#4,#1,#3));\n\
             #20=IFCFACEOUTERBOUND(#10,.T.);\n\
             #21=IFCFACEOUTERBOUND(#11,.T.);\n\
             #22=IFCFACEOUTERBOUND(#12,.F.);\n\
             #23=IFCFACEOUTERBOUND(#13,.F.);\n\
             #30=IFCFACE((#20));\n\
             #31=IFCFACE((#21));\n\
             #32=IFCFACE((#22));\n\
             #33=IFCFACE((#23));\n\
             #40=IFCCLOSEDSHELL((#30,#31,#32,#33));\n\
             #41=IFCFACETEDBREP(#40);",
        );
        let m = tessellate_item(&f, 41).unwrap();
        assert_closed(&m);
        assert_eq!(m.vertex_count(), 4);
        assert!(
            (m.signed_volume() - 1.0 / 6.0).abs() < 1e-12,
            "{}",
            m.signed_volume()
        );
    }

    #[test]
    fn face_surface_same_sense_keeps_loop_winding() {
        // IfcFaceSurface.SameSense relates the face normal to the
        // SURFACE normal (digest §2.3); the bound winding is already
        // face-relative, so the planar tessellation is unchanged by
        // SameSense — only Orientation flips the loop.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCCARTESIANPOINT((1.,0.,0.));\n\
             #3=IFCCARTESIANPOINT((0.,1.,0.));\n\
             #5=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #6=IFCPLANE(#5);\n\
             #10=IFCPOLYLOOP((#1,#2,#3));\n\
             #20=IFCFACEOUTERBOUND(#10,.T.);\n\
             #30=IFCFACESURFACE((#20),#6,.F.);\n\
             #40=IFCOPENSHELL((#30));\n\
             #41=IFCSHELLBASEDSURFACEMODEL((#40));",
        );
        let m = tessellate_item(&f, 41).unwrap();
        assert_eq!(m.triangles, vec![[0, 1, 2]]);
    }

    #[test]
    fn inner_bound_orientation_false_still_opens_hole() {
        // A holed face whose inner bound is stored CCW but flagged .F.
        // (effective CW, the digest §2.2 hole convention): the hole
        // stays open and the meshed area is outer − hole.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCCARTESIANPOINT((4.,0.,0.));\n\
             #3=IFCCARTESIANPOINT((4.,4.,0.));\n\
             #4=IFCCARTESIANPOINT((0.,4.,0.));\n\
             #5=IFCCARTESIANPOINT((1.,1.,0.));\n\
             #6=IFCCARTESIANPOINT((3.,1.,0.));\n\
             #7=IFCCARTESIANPOINT((3.,3.,0.));\n\
             #8=IFCCARTESIANPOINT((1.,3.,0.));\n\
             #10=IFCPOLYLOOP((#1,#2,#3,#4));\n\
             #11=IFCPOLYLOOP((#5,#6,#7,#8));\n\
             #20=IFCFACEOUTERBOUND(#10,.T.);\n\
             #21=IFCFACEBOUND(#11,.F.);\n\
             #30=IFCFACE((#20,#21));\n\
             #40=IFCOPENSHELL((#30));\n\
             #41=IFCSHELLBASEDSURFACEMODEL((#40));",
        );
        let m = tessellate_item(&f, 41).unwrap();
        let area: f64 = m
            .triangles
            .iter()
            .map(|t| {
                let a = m.positions[t[0] as usize];
                let b = m.positions[t[1] as usize];
                let c = m.positions[t[2] as usize];
                0.5 * ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])).abs()
            })
            .sum();
        assert!((area - 12.0).abs() < 1e-9, "{area}");
    }

    /// Sum of the 3-D areas of every triangle in the mesh.
    fn surface_area(m: &TriMesh) -> f64 {
        m.triangles
            .iter()
            .map(|t| {
                let a = m.positions[t[0] as usize];
                let b = m.positions[t[1] as usize];
                let c = m.positions[t[2] as usize];
                let e1 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
                let e2 = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
                let x = [
                    e1[1] * e2[2] - e1[2] * e2[1],
                    e1[2] * e2[0] - e1[0] * e2[2],
                    e1[0] * e2[1] - e1[1] * e2[0],
                ];
                0.5 * (x[0] * x[0] + x[1] * x[1] + x[2] * x[2]).sqrt()
            })
            .sum()
    }

    #[test]
    fn faceted_brep_inner_bound_is_a_hole() {
        // A face listing an inner IfcFaceBound (a triangle of area 0.5)
        // ahead of its IfcFaceOuterBound (a triangle of area 8): the
        // outer loop is identified by keyword regardless of order and
        // the inner loop is left open, so the meshed area is 8 − 0.5.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCCARTESIANPOINT((4.,0.,0.));\n\
             #3=IFCCARTESIANPOINT((0.,4.,0.));\n\
             #5=IFCCARTESIANPOINT((1.,1.,0.));\n\
             #6=IFCCARTESIANPOINT((2.,1.,0.));\n\
             #7=IFCCARTESIANPOINT((1.,2.,0.));\n\
             #10=IFCPOLYLOOP((#5,#6,#7));\n\
             #11=IFCPOLYLOOP((#1,#2,#3));\n\
             #20=IFCFACEBOUND(#10,.T.);\n\
             #21=IFCFACEOUTERBOUND(#11,.T.);\n\
             #30=IFCFACE((#20,#21));\n\
             #40=IFCCLOSEDSHELL((#30));\n\
             #41=IFCFACETEDBREP(#40);",
        );
        let m = tessellate_item(&f, 41).unwrap();
        // Outer (3 points, interned first) + hole (3 points).
        assert_eq!(m.vertex_count(), 6);
        assert_eq!(m.positions[0], [0.0, 0.0, 0.0]);
        assert_eq!(m.positions[1], [4.0, 0.0, 0.0]);
        assert!(
            (surface_area(&m) - 7.5).abs() < 1e-9,
            "{}",
            surface_area(&m)
        );
        // No triangle centroid falls inside the open hole.
        for t in &m.triangles {
            let ps: Vec<[f64; 3]> = t.iter().map(|&v| m.positions[v as usize]).collect();
            let cx = (ps[0][0] + ps[1][0] + ps[2][0]) / 3.0;
            let cy = (ps[0][1] + ps[1][1] + ps[2][1]) / 3.0;
            // Inside-hole test for the (1,1)-(2,1)-(1,2) triangle.
            let inside = cx > 1.0 && cy > 1.0 && (cx - 1.0) + (cy - 1.0) < 1.0;
            assert!(!inside, "cap triangle centroid ({cx},{cy}) in the hole");
        }
    }

    #[test]
    fn faceted_brep_concave_face_covers_exact_area() {
        // A concave L-shaped face (2×2 square minus its 1×1 top-right
        // corner, area 3) on the z = 5 plane: the fan fast path would
        // spill outside the notch; the projected ear clip must not.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,5.));\n\
             #2=IFCCARTESIANPOINT((2.,0.,5.));\n\
             #3=IFCCARTESIANPOINT((2.,1.,5.));\n\
             #4=IFCCARTESIANPOINT((1.,1.,5.));\n\
             #5=IFCCARTESIANPOINT((1.,2.,5.));\n\
             #6=IFCCARTESIANPOINT((0.,2.,5.));\n\
             #10=IFCPOLYLOOP((#1,#2,#3,#4,#5,#6));\n\
             #20=IFCFACEOUTERBOUND(#10,.T.);\n\
             #30=IFCFACE((#20));\n\
             #40=IFCCLOSEDSHELL((#30));\n\
             #41=IFCFACETEDBREP(#40);",
        );
        let m = tessellate_item(&f, 41).unwrap();
        assert_eq!(m.vertex_count(), 6);
        assert_eq!(m.triangle_count(), 4);
        assert!((surface_area(&m) - 3.0).abs() < 1e-9);
    }

    #[test]
    fn faceted_brep_holed_face_on_tilted_plane() {
        // A rectangular face with a rectangular hole, lying in the
        // tilted x = z plane (spanning the (1,0,1)/√2 and Y directions).
        // Projection through the Newell normal must recover the exact
        // in-plane areas: outer 10√2 × 10√2 = 200, hole 2√2 × 2 = 4√2.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCCARTESIANPOINT((10.,0.,10.));\n\
             #3=IFCCARTESIANPOINT((10.,14.142135623730951,10.));\n\
             #4=IFCCARTESIANPOINT((0.,14.142135623730951,0.));\n\
             #5=IFCCARTESIANPOINT((4.,5.,4.));\n\
             #6=IFCCARTESIANPOINT((6.,5.,6.));\n\
             #7=IFCCARTESIANPOINT((6.,7.,6.));\n\
             #8=IFCCARTESIANPOINT((4.,7.,4.));\n\
             #10=IFCPOLYLOOP((#1,#2,#3,#4));\n\
             #11=IFCPOLYLOOP((#5,#6,#7,#8));\n\
             #20=IFCFACEOUTERBOUND(#10,.T.);\n\
             #21=IFCFACEBOUND(#11,.T.);\n\
             #30=IFCFACE((#20,#21));\n\
             #40=IFCCLOSEDSHELL((#30));\n\
             #41=IFCFACETEDBREP(#40);",
        );
        let m = tessellate_item(&f, 41).unwrap();
        assert_eq!(m.vertex_count(), 8);
        let outer = 200.0f64;
        let hole = 2.0f64 * 2f64.sqrt() * 2.0;
        assert!(
            (surface_area(&m) - (outer - hole)).abs() < 1e-6,
            "{}",
            surface_area(&m)
        );
    }

    #[test]
    fn faceted_brep_with_voids_includes_inner_shell() {
        // IfcFacetedBrepWithVoids(Outer, Voids): both shells contribute.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCCARTESIANPOINT((1.,0.,0.));\n\
             #3=IFCCARTESIANPOINT((0.,1.,0.));\n\
             #4=IFCCARTESIANPOINT((0.,0.,1.));\n\
             #5=IFCCARTESIANPOINT((0.,0.,2.));\n\
             #10=IFCPOLYLOOP((#1,#2,#3));\n\
             #11=IFCPOLYLOOP((#1,#2,#4));\n\
             #20=IFCFACEOUTERBOUND(#10,.T.);\n\
             #21=IFCFACEOUTERBOUND(#11,.T.);\n\
             #30=IFCFACE((#20));\n\
             #31=IFCFACE((#21));\n\
             #40=IFCCLOSEDSHELL((#30));\n\
             #41=IFCCLOSEDSHELL((#31));\n\
             #42=IFCFACETEDBREPWITHVOIDS(#40,(#41));",
        );
        let m = tessellate_item(&f, 42).unwrap();
        // Outer (#1,#2,#3) + void (#1,#2,#4): 4 pooled points, 2 triangles.
        assert_eq!(m.vertex_count(), 4);
        assert_eq!(m.triangle_count(), 2);
    }

    #[test]
    fn face_based_surface_model_merges_face_sets() {
        // IfcFaceBasedSurfaceModel(FbsmFaces : SET OF IfcConnectedFaceSet).
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCCARTESIANPOINT((1.,0.,0.));\n\
             #3=IFCCARTESIANPOINT((0.,1.,0.));\n\
             #10=IFCPOLYLOOP((#1,#2,#3));\n\
             #20=IFCFACEOUTERBOUND(#10,.T.);\n\
             #30=IFCFACE((#20));\n\
             #40=IFCCONNECTEDFACESET((#30));\n\
             #41=IFCFACEBASEDSURFACEMODEL((#40));",
        );
        let m = tessellate_item(&f, 41).unwrap();
        assert_eq!(m.vertex_count(), 3);
        assert_eq!(m.triangle_count(), 1);
    }

    #[test]
    fn shell_based_surface_model_meshes_open_shell() {
        // IfcShellBasedSurfaceModel(SbsmBoundary : SET OF IfcShell);
        // the IfcShell SELECT resolves to an IfcOpenShell here.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCCARTESIANPOINT((1.,0.,0.));\n\
             #3=IFCCARTESIANPOINT((1.,1.,0.));\n\
             #4=IFCCARTESIANPOINT((0.,1.,0.));\n\
             #10=IFCPOLYLOOP((#1,#2,#3,#4));\n\
             #20=IFCFACEOUTERBOUND(#10,.T.);\n\
             #30=IFCFACE((#20));\n\
             #40=IFCOPENSHELL((#30));\n\
             #41=IFCSHELLBASEDSURFACEMODEL((#40));",
        );
        let m = tessellate_item(&f, 41).unwrap();
        assert_eq!(m.vertex_count(), 4);
        assert_eq!(m.triangle_count(), 2);
    }

    #[test]
    fn brep_degenerate_loop_is_error() {
        // A poly loop with fewer than 3 points is malformed.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCCARTESIANPOINT((1.,0.,0.));\n\
             #10=IFCPOLYLOOP((#1,#2));\n\
             #20=IFCFACEOUTERBOUND(#10,.T.);\n\
             #30=IFCFACE((#20));\n\
             #40=IFCCLOSEDSHELL((#30));\n\
             #41=IFCFACETEDBREP(#40);",
        );
        assert_eq!(
            tessellate_item(&f, 41).unwrap_err(),
            GeometryError::IndexOutOfRange
        );
    }

    #[test]
    fn brep_via_shape_representation() {
        // A Brep body reached through an IfcShapeRepresentation, the path
        // the registry decoder takes.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCCARTESIANPOINT((1.,0.,0.));\n\
             #3=IFCCARTESIANPOINT((0.,1.,0.));\n\
             #10=IFCPOLYLOOP((#1,#2,#3));\n\
             #20=IFCFACEOUTERBOUND(#10,.T.);\n\
             #30=IFCFACE((#20));\n\
             #40=IFCCLOSEDSHELL((#30));\n\
             #41=IFCFACETEDBREP(#40);\n\
             #50=IFCSHAPEREPRESENTATION(#8,'Body','Brep',(#41));",
        );
        let m = mesh_from_shape_representation(&f, 50).unwrap();
        assert_eq!(m.triangle_count(), 1);
    }

    #[test]
    fn extruded_rectangle_is_a_box() {
        // A 2×4 rectangle profile extruded +Z by 3 → a closed box.
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,2.,4.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,3.);",
        );
        let m = tessellate_item(&f, 3).unwrap();
        // 4 ring points → 8 vertices (bottom + top).
        assert_eq!(m.vertex_count(), 8);
        // 2 cap fans (2 tris each) + 4 side quads (2 tris each) = 12.
        assert_eq!(m.triangle_count(), 12);
        // Rectangle is centred: x in [-1,1], y in [-2,2].
        for p in &m.positions[..4] {
            assert!((p[0].abs() - 1.0).abs() < 1e-9);
            assert!((p[1].abs() - 2.0).abs() < 1e-9);
            approx(*p, [p[0], p[1], 0.0]);
        }
        // Top ring lifted to z = 3.
        for p in &m.positions[4..] {
            assert!((p[2] - 3.0).abs() < 1e-9);
        }
    }

    #[test]
    fn extruded_arbitrary_polyline_profile() {
        // A triangle profile (closing point repeated) extruded +Z by 2.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.));\n\
             #2=IFCCARTESIANPOINT((10.,0.));\n\
             #3=IFCCARTESIANPOINT((0.,10.));\n\
             #4=IFCPOLYLINE((#1,#2,#3,#1));\n\
             #5=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#4);\n\
             #6=IFCDIRECTION((0.,0.,1.));\n\
             #7=IFCEXTRUDEDAREASOLID(#5,$,#6,2.);",
        );
        let m = tessellate_item(&f, 7).unwrap();
        // Duplicated closing point dropped → 3 ring points → 6 vertices.
        assert_eq!(m.vertex_count(), 6);
        // 2 cap fans (1 tri each) + 3 side quads (2 each) = 8 triangles.
        assert_eq!(m.triangle_count(), 8);
        approx(m.positions[0], [0.0, 0.0, 0.0]);
        approx(m.positions[3], [0.0, 0.0, 2.0]);
        approx(m.positions[4], [10.0, 0.0, 2.0]);
    }

    #[test]
    fn extruded_solid_position_replaces_result() {
        // A unit square extruded +Z by 1, then repositioned by a
        // Position whose Location is (100, 0, 0).
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.));\n\
             #2=IFCCARTESIANPOINT((1.,0.));\n\
             #3=IFCCARTESIANPOINT((1.,1.));\n\
             #4=IFCCARTESIANPOINT((0.,1.));\n\
             #5=IFCPOLYLINE((#1,#2,#3,#4,#1));\n\
             #6=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#5);\n\
             #7=IFCDIRECTION((0.,0.,1.));\n\
             #8=IFCCARTESIANPOINT((100.,0.,0.));\n\
             #9=IFCAXIS2PLACEMENT3D(#8,$,$);\n\
             #10=IFCEXTRUDEDAREASOLID(#6,#9,#7,1.);",
        );
        let m = tessellate_item(&f, 10).unwrap();
        assert_eq!(m.vertex_count(), 8);
        // Every vertex shifted +100 in X by the Position.
        approx(m.positions[0], [100.0, 0.0, 0.0]);
        approx(m.positions[2], [101.0, 1.0, 0.0]);
        // Top ring: z = 1, still +100 in X.
        approx(m.positions[4], [100.0, 0.0, 1.0]);
    }

    #[test]
    fn extruded_oblique_direction_shears_top() {
        // A non-axis-aligned ExtrudedDirection shears the top cap.
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,2.,2.);\n\
             #2=IFCDIRECTION((1.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,2.);",
        );
        let m = tessellate_item(&f, 3).unwrap();
        // Sweep = 2 * normalise([1,0,1]) = [√2, 0, √2].
        let s = 2f64.sqrt();
        // Bottom ring at z=0, top ring offset by [√2,0,√2].
        approx(m.positions[0], [-1.0, -1.0, 0.0]);
        approx(m.positions[4], [-1.0 + s, -1.0, s]);
    }

    #[test]
    fn extruded_rectangle_with_2d_position_offsets_ring() {
        // The rectangle's 2-D Position translates the centred ring.
        let f = parse(
            "#1=IFCCARTESIANPOINT((5.,7.));\n\
             #2=IFCAXIS2PLACEMENT2D(#1,$);\n\
             #3=IFCRECTANGLEPROFILEDEF(.AREA.,$,#2,2.,2.);\n\
             #4=IFCDIRECTION((0.,0.,1.));\n\
             #5=IFCEXTRUDEDAREASOLID(#3,$,#4,1.);",
        );
        let m = tessellate_item(&f, 5).unwrap();
        // Centred unit-half rectangle around (5,7): corner at (4,6).
        approx(m.positions[0], [4.0, 6.0, 0.0]);
        approx(m.positions[2], [6.0, 8.0, 0.0]);
    }

    #[test]
    fn extruded_unsupported_profile_surfaces_keyword() {
        // A centre-line profile is out of this slice → Unsupported(keyword).
        let f = parse(
            "#1=IFCCENTERLINEPROFILEDEF(.AREA.,$,#9,2.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,1.);",
        );
        assert_eq!(
            tessellate_item(&f, 3).unwrap_err(),
            GeometryError::Unsupported("IFCCENTERLINEPROFILEDEF".to_string())
        );
    }

    #[test]
    fn extruded_circle_profile_is_a_cylinder() {
        // A circle profile of radius 3 extruded +Z by 5 → a closed
        // 48-segment cylinder.
        let f = parse(
            "#1=IFCCIRCLEPROFILEDEF(.AREA.,$,$,3.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,5.);",
        );
        let m = tessellate_item(&f, 3).unwrap();
        // 48 ring points → 96 vertices (bottom + top).
        assert_eq!(m.vertex_count(), 96);
        // 2 cap fans (46 tris each) + 48 side quads (2 each) = 188.
        assert_eq!(m.triangle_count(), 188);
        // The ring starts at theta = 0: (radius, 0).
        approx(m.positions[0], [3.0, 0.0, 0.0]);
        // Quarter turn (12 of 48 segments): (0, radius).
        approx(m.positions[12], [0.0, 3.0, 0.0]);
        // Every bottom vertex sits on the radius-3 circle at z = 0, every
        // top vertex at z = 5.
        for p in &m.positions[..48] {
            assert!(((p[0] * p[0] + p[1] * p[1]).sqrt() - 3.0).abs() < 1e-9);
            assert!(p[2].abs() < 1e-12);
        }
        for p in &m.positions[48..] {
            assert!((p[2] - 5.0).abs() < 1e-9);
        }
    }

    #[test]
    fn extruded_circle_profile_position_offsets_centre() {
        // The parameterised profile's 2-D Position shifts the circle
        // centre to (10, 20).
        let f = parse(
            "#1=IFCCARTESIANPOINT((10.,20.));\n\
             #2=IFCAXIS2PLACEMENT2D(#1,$);\n\
             #3=IFCCIRCLEPROFILEDEF(.AREA.,$,#2,2.);\n\
             #4=IFCDIRECTION((0.,0.,1.));\n\
             #5=IFCEXTRUDEDAREASOLID(#3,$,#4,1.);",
        );
        let m = tessellate_item(&f, 5).unwrap();
        approx(m.positions[0], [12.0, 20.0, 0.0]);
        for p in &m.positions[..48] {
            let (dx, dy) = (p[0] - 10.0, p[1] - 20.0);
            assert!(((dx * dx + dy * dy).sqrt() - 2.0).abs() < 1e-9);
        }
    }

    #[test]
    fn extruded_ellipse_profile_semi_axes() {
        // SemiAxis1 = 4 along X, SemiAxis2 = 1 along Y.
        let f = parse(
            "#1=IFCELLIPSEPROFILEDEF(.AREA.,$,$,4.,1.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,2.);",
        );
        let m = tessellate_item(&f, 3).unwrap();
        assert_eq!(m.vertex_count(), 96);
        // theta = 0 → (4, 0); quarter turn → (0, 1).
        approx(m.positions[0], [4.0, 0.0, 0.0]);
        approx(m.positions[12], [0.0, 1.0, 0.0]);
        // Every bottom vertex satisfies the ellipse equation.
        for p in &m.positions[..48] {
            let e = (p[0] / 4.0).powi(2) + p[1].powi(2);
            assert!((e - 1.0).abs() < 1e-9);
        }
    }

    #[test]
    fn arbitrary_profile_with_circle_outer_curve() {
        // An IfcArbitraryClosedProfileDef whose OuterCurve is an
        // IfcCircle centred at (5, 0) with radius 1.
        let f = parse(
            "#1=IFCCARTESIANPOINT((5.,0.));\n\
             #2=IFCAXIS2PLACEMENT2D(#1,$);\n\
             #3=IFCCIRCLE(#2,1.);\n\
             #4=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#3);\n\
             #5=IFCDIRECTION((0.,0.,1.));\n\
             #6=IFCEXTRUDEDAREASOLID(#4,$,#5,1.);",
        );
        let m = tessellate_item(&f, 6).unwrap();
        assert_eq!(m.vertex_count(), 96);
        approx(m.positions[0], [6.0, 0.0, 0.0]);
        for p in &m.positions[..48] {
            let (dx, dy) = (p[0] - 5.0, p[1]);
            assert!(((dx * dx + dy * dy).sqrt() - 1.0).abs() < 1e-9);
        }
    }

    /// Sum of the (absolute) areas of every triangle whose three
    /// vertices all sit in the z = 0 plane — i.e. the bottom cap of a
    /// +Z extrusion.
    fn cap_area_z0(m: &TriMesh) -> f64 {
        m.triangles
            .iter()
            .filter(|t| t.iter().all(|&v| m.positions[v as usize][2].abs() < 1e-9))
            .map(|t| {
                let a = m.positions[t[0] as usize];
                let b = m.positions[t[1] as usize];
                let c = m.positions[t[2] as usize];
                0.5 * ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])).abs()
            })
            .sum()
    }

    #[test]
    fn extruded_concave_profile_caps_cover_exact_area() {
        // An L-shaped (concave) profile: a 2×2 square missing its 1×1
        // top-right corner (area 3). A naive cap fan from vertex 0 would
        // spill outside the notch; the ear-clipped cap must cover
        // exactly 3 area units.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.));\n\
             #2=IFCCARTESIANPOINT((2.,0.));\n\
             #3=IFCCARTESIANPOINT((2.,1.));\n\
             #4=IFCCARTESIANPOINT((1.,1.));\n\
             #5=IFCCARTESIANPOINT((1.,2.));\n\
             #6=IFCCARTESIANPOINT((0.,2.));\n\
             #7=IFCPOLYLINE((#1,#2,#3,#4,#5,#6,#1));\n\
             #8=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#7);\n\
             #9=IFCDIRECTION((0.,0.,1.));\n\
             #10=IFCEXTRUDEDAREASOLID(#8,$,#9,1.);",
        );
        let m = tessellate_item(&f, 10).unwrap();
        assert_eq!(m.vertex_count(), 12);
        // 4 cap triangles per cap + 6 side quads = 4 + 4 + 12 = 20.
        assert_eq!(m.triangle_count(), 20);
        assert!((cap_area_z0(&m) - 3.0).abs() < 1e-9, "{}", cap_area_z0(&m));
    }

    #[test]
    fn extruded_rectangle_hollow_profile_is_a_tube() {
        // A 4×4 rectangle with wall thickness 1: outer ring 4 points,
        // inner hole ring 4 points (2×2), cap area 16 − 4 = 12.
        let f = parse(
            "#1=IFCRECTANGLEHOLLOWPROFILEDEF(.AREA.,$,$,4.,4.,1.,$,$);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,2.);",
        );
        let m = tessellate_item(&f, 3).unwrap();
        // 8 profile points × 2 (bottom + top).
        assert_eq!(m.vertex_count(), 16);
        // The hole ring occupies indices 4..8: 2×2 centred rectangle.
        for p in &m.positions[4..8] {
            assert!((p[0].abs() - 1.0).abs() < 1e-9);
            assert!((p[1].abs() - 1.0).abs() < 1e-9);
        }
        assert!((cap_area_z0(&m) - 12.0).abs() < 1e-9);
        // Every cap triangle avoids the hole: its centroid is outside
        // the open inner square.
        for t in &m.triangles {
            let ps: Vec<[f64; 3]> = t.iter().map(|&v| m.positions[v as usize]).collect();
            if ps.iter().any(|p| p[2].abs() > 1e-9) {
                continue; // side wall / top cap
            }
            let cx = (ps[0][0] + ps[1][0] + ps[2][0]) / 3.0;
            let cy = (ps[0][1] + ps[1][1] + ps[2][1]) / 3.0;
            assert!(
                cx.abs() > 1.0 - 1e-9 || cy.abs() > 1.0 - 1e-9,
                "cap triangle centroid ({cx},{cy}) inside the hole"
            );
        }
    }

    #[test]
    fn extruded_rectangle_hollow_fillets_round_both_rings() {
        // 40×20 tube, wall 4, inner fillet 2, outer fillet 6: area =
        // (800 − 4k·36) − (32·12 − 4k·4) with k = 1 − π/4.
        let f = parse(
            "#1=IFCRECTANGLEHOLLOWPROFILEDEF(.AREA.,$,$,40.,20.,4.,2.,6.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,1.);",
        );
        let m = tessellate_item(&f, 3).unwrap();
        let k = 1.0 - core::f64::consts::FRAC_PI_4;
        let expect = (800.0 - 4.0 * k * 36.0) - (384.0 - 4.0 * k * 4.0);
        assert!((m.signed_volume() - expect).abs() < expect * 2e-3);
        // Rounded rings have more than four points each.
        assert!(m.vertex_count() > 16);
        // An inner fillet larger than the inner half-height is rejected.
        let f = parse(
            "#1=IFCRECTANGLEHOLLOWPROFILEDEF(.AREA.,$,$,40.,20.,4.,7.,$);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,1.);",
        );
        assert_eq!(
            tessellate_item(&f, 3).unwrap_err(),
            GeometryError::BadProfile
        );
    }

    #[test]
    fn extruded_circle_hollow_profile_is_an_annulus() {
        // Radius 5, wall 2 → outer ring r=5, hole ring r=3; the cap area
        // is the 48-gon annulus area.
        let f = parse(
            "#1=IFCCIRCLEHOLLOWPROFILEDEF(.AREA.,$,$,5.,2.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,1.);",
        );
        let m = tessellate_item(&f, 3).unwrap();
        assert_eq!(m.vertex_count(), 48 * 2 * 2);
        // Bottom vertices sit on one of the two circles.
        for p in &m.positions[..96] {
            let r = (p[0] * p[0] + p[1] * p[1]).sqrt();
            assert!((r - 5.0).abs() < 1e-9 || (r - 3.0).abs() < 1e-9);
        }
        // Regular 48-gon area = ½·n·r²·sin(2π/n); annulus = outer − inner.
        let n = 48.0f64;
        let gon = |r: f64| 0.5 * n * r * r * (2.0 * core::f64::consts::PI / n).sin();
        assert!((cap_area_z0(&m) - (gon(5.0) - gon(3.0))).abs() < 1e-6);
    }

    #[test]
    fn extruded_arbitrary_profile_with_voids() {
        // A 4×4 polyline square with a 1×1 polyline void at its centre:
        // cap area 16 − 1 = 15.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.));\n\
             #2=IFCCARTESIANPOINT((4.,0.));\n\
             #3=IFCCARTESIANPOINT((4.,4.));\n\
             #4=IFCCARTESIANPOINT((0.,4.));\n\
             #5=IFCPOLYLINE((#1,#2,#3,#4,#1));\n\
             #6=IFCCARTESIANPOINT((1.5,1.5));\n\
             #7=IFCCARTESIANPOINT((2.5,1.5));\n\
             #8=IFCCARTESIANPOINT((2.5,2.5));\n\
             #9=IFCCARTESIANPOINT((1.5,2.5));\n\
             #10=IFCPOLYLINE((#6,#7,#8,#9,#6));\n\
             #11=IFCARBITRARYPROFILEDEFWITHVOIDS(.AREA.,$,#5,(#10));\n\
             #12=IFCDIRECTION((0.,0.,1.));\n\
             #13=IFCEXTRUDEDAREASOLID(#11,$,#12,1.);",
        );
        let m = tessellate_item(&f, 13).unwrap();
        assert_eq!(m.vertex_count(), 16);
        assert!((cap_area_z0(&m) - 15.0).abs() < 1e-9);
    }

    #[test]
    fn revolved_hollow_profile_quarter_turn_counts() {
        // A 2×2/wall-0.5 hollow rectangle centred at x = 5, revolved 90°
        // about the Y axis: 12 segments → 13 slices of 8 points, walls
        // for both rings, hole-aware end caps.
        let f = parse(
            "#1=IFCCARTESIANPOINT((5.,0.));\n\
             #2=IFCAXIS2PLACEMENT2D(#1,$);\n\
             #3=IFCRECTANGLEHOLLOWPROFILEDEF(.AREA.,$,#2,2.,2.,0.5,$,$);\n\
             #4=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #5=IFCDIRECTION((0.,1.,0.));\n\
             #6=IFCAXIS1PLACEMENT(#4,#5);\n\
             #7=IFCREVOLVEDAREASOLID(#3,$,#6,1.5707963267948966);",
        );
        let m = tessellate_item(&f, 7).unwrap();
        assert_eq!(m.vertex_count(), 13 * 8);
        // Walls: 12 segments × 8 edges × 2 tris; caps: 8 tris × 2 ends.
        assert_eq!(m.triangle_count(), 12 * 8 * 2 + 16);
    }

    #[test]
    fn extruded_indexed_polycurve_without_segments() {
        // An IfcIndexedPolyCurve with `$` Segments is the point list in
        // order: a unit square from an IfcCartesianPointList2D.
        let f = parse(
            "#1=IFCCARTESIANPOINTLIST2D(((0.,0.),(1.,0.),(1.,1.),(0.,1.)));\n\
             #2=IFCINDEXEDPOLYCURVE(#1,$,.F.);\n\
             #3=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#2);\n\
             #4=IFCDIRECTION((0.,0.,1.));\n\
             #5=IFCEXTRUDEDAREASOLID(#3,$,#4,2.);",
        );
        let m = tessellate_item(&f, 5).unwrap();
        assert_eq!(m.vertex_count(), 8);
        assert_eq!(m.triangle_count(), 12);
        assert!((cap_area_z0(&m) - 1.0).abs() < 1e-9);
        approx(m.positions[0], [0.0, 0.0, 0.0]);
        approx(m.positions[6], [1.0, 1.0, 2.0]);
    }

    #[test]
    fn extruded_indexed_polycurve_line_segments_share_junctions() {
        // Two IfcLineIndex segments (1,2,3) + (3,4,1): the shared
        // junction 3 and the closing 1 are emitted once → a 4-point
        // square ring.
        let f = parse(
            "#1=IFCCARTESIANPOINTLIST2D(((0.,0.),(2.,0.),(2.,2.),(0.,2.)));\n\
             #2=IFCINDEXEDPOLYCURVE(#1,(IFCLINEINDEX((1,2,3)),IFCLINEINDEX((3,4,1))),.F.);\n\
             #3=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#2);\n\
             #4=IFCDIRECTION((0.,0.,1.));\n\
             #5=IFCEXTRUDEDAREASOLID(#3,$,#4,1.);",
        );
        let m = tessellate_item(&f, 5).unwrap();
        assert_eq!(m.vertex_count(), 8);
        assert!((cap_area_z0(&m) - 4.0).abs() < 1e-9);
    }

    #[test]
    fn indexed_polycurve_arc_segment_tessellates() {
        // IfcArcIndex (1,2,3) through (0,0)–(1,1)–(2,0) is the upper
        // semicircle of the circle centred (1,0), radius 1 (arcs digest
        // §3.1: the circumscribed circle through start / on-arc mid /
        // end). Closed by the implicit chord, the profile is a half
        // disc; its inscribed 24-segment polygon area is 12·sin(π/24),
        // so the depth-1 extrusion has exactly that volume.
        let f = parse(
            "#1=IFCCARTESIANPOINTLIST2D(((0.,0.),(1.,1.),(2.,0.)));\n\
             #2=IFCINDEXEDPOLYCURVE(#1,(IFCARCINDEX((1,2,3))),.F.);\n\
             #3=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#2);\n\
             #4=IFCDIRECTION((0.,0.,1.));\n\
             #5=IFCEXTRUDEDAREASOLID(#3,$,#4,1.);",
        );
        let m = tessellate_item(&f, 5).unwrap();
        assert_closed(&m);
        let want = 12.0 * (core::f64::consts::PI / 24.0).sin();
        assert!(
            (m.signed_volume() - want).abs() < 1e-9,
            "{} != {want}",
            m.signed_volume()
        );
        // Every arc vertex is at distance 1 from the arc centre (1,0).
        for p in &m.positions {
            if p[1] > 1e-9 {
                let d = ((p[0] - 1.0).powi(2) + p[1] * p[1]).sqrt();
                assert!((d - 1.0).abs() < 1e-9, "arc vertex {p:?}");
            }
        }
    }

    #[test]
    fn trimmed_circle_quarter_arc_parameter_trims() {
        // Unit circle trimmed from u = 0 to u = π/2, SenseAgreement .T.
        // (counter-clockwise): a quarter arc closed by its chord — the
        // circular segment. 12-segment inscribed polygon area:
        // 6·sin(π/24) − 1/2 (arc fan minus the chord triangle).
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.));\n\
             #2=IFCAXIS2PLACEMENT2D(#1,$);\n\
             #3=IFCCIRCLE(#2,1.);\n\
             #4=IFCTRIMMEDCURVE(#3,(IFCPARAMETERVALUE(0.)),(IFCPARAMETERVALUE(1.5707963267948966)),.T.,.PARAMETER.);\n\
             #5=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#4);\n\
             #6=IFCDIRECTION((0.,0.,1.));\n\
             #7=IFCEXTRUDEDAREASOLID(#5,$,#6,1.);",
        );
        let m = tessellate_item(&f, 7).unwrap();
        assert_closed(&m);
        let want = 6.0 * (core::f64::consts::PI / 24.0).sin() - 0.5;
        assert!(
            (m.signed_volume() - want).abs() < 1e-9,
            "{} != {want}",
            m.signed_volume()
        );
        // The quarter arc stays in the first quadrant.
        assert!(m.positions.iter().all(|p| p[0] >= -1e-9 && p[1] >= -1e-9));
    }

    #[test]
    fn trimmed_circle_sense_false_takes_long_way() {
        // Same trims, SenseAgreement .F.: the arc runs CLOCKWISE from
        // Trim1 to Trim2 — the 3π/2 long way through the lower half
        // (digest §2.2: endpoints never swap, only the traversal
        // sense). 36-segment polygon area: 18·sin(π/24) + 1/2.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.));\n\
             #2=IFCAXIS2PLACEMENT2D(#1,$);\n\
             #3=IFCCIRCLE(#2,1.);\n\
             #4=IFCTRIMMEDCURVE(#3,(IFCPARAMETERVALUE(0.)),(IFCPARAMETERVALUE(1.5707963267948966)),.F.,.PARAMETER.);\n\
             #5=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#4);\n\
             #6=IFCDIRECTION((0.,0.,1.));\n\
             #7=IFCEXTRUDEDAREASOLID(#5,$,#6,1.);",
        );
        let m = tessellate_item(&f, 7).unwrap();
        assert_closed(&m);
        let want = 18.0 * (core::f64::consts::PI / 24.0).sin() + 0.5;
        assert!(
            (m.signed_volume() - want).abs() < 1e-9,
            "{} != {want}",
            m.signed_volume()
        );
        // The long arc dips through the bottom of the circle.
        assert!(m.positions.iter().any(|p| p[1] < -0.99));
    }

    #[test]
    fn trimmed_circle_cartesian_master_wins_over_parameter() {
        // Each trim carries BOTH a Cartesian point and a parameter
        // written in degrees (the interoperability hazard of digest
        // §1); MasterRepresentation .CARTESIAN. must make the points
        // authoritative, yielding the same quarter segment as the
        // parameter-trim test.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.));\n\
             #2=IFCAXIS2PLACEMENT2D(#1,$);\n\
             #3=IFCCIRCLE(#2,1.);\n\
             #10=IFCCARTESIANPOINT((1.,0.));\n\
             #11=IFCCARTESIANPOINT((0.,1.));\n\
             #4=IFCTRIMMEDCURVE(#3,(#10,IFCPARAMETERVALUE(0.)),(#11,IFCPARAMETERVALUE(90.)),.T.,.CARTESIAN.);\n\
             #5=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#4);\n\
             #6=IFCDIRECTION((0.,0.,1.));\n\
             #7=IFCEXTRUDEDAREASOLID(#5,$,#6,1.);",
        );
        let m = tessellate_item(&f, 7).unwrap();
        assert_closed(&m);
        let want = 6.0 * (core::f64::consts::PI / 24.0).sin() - 0.5;
        assert!(
            (m.signed_volume() - want).abs() < 1e-9,
            "{} != {want}",
            m.signed_volume()
        );
    }

    #[test]
    fn trimmed_curve_degree_model_scales_parameters() {
        // A model declaring a degree plane-angle unit
        // (IfcConversionBasedUnit over the SI radian): parameter trims
        // 0 → 90 with .PARAMETER. master must read as a quarter turn.
        let f = parse(
            "#100=IFCPROJECT('x',$,$,$,$,$,$,$,#101);\n\
             #101=IFCUNITASSIGNMENT((#102));\n\
             #102=IFCCONVERSIONBASEDUNIT(*,.PLANEANGLEUNIT.,'DEGREE',#103);\n\
             #103=IFCMEASUREWITHUNIT(IFCPLANEANGLEMEASURE(0.017453292519943295),#104);\n\
             #104=IFCSIUNIT(*,.PLANEANGLEUNIT.,$,.RADIAN.);\n\
             #1=IFCCARTESIANPOINT((0.,0.));\n\
             #2=IFCAXIS2PLACEMENT2D(#1,$);\n\
             #3=IFCCIRCLE(#2,1.);\n\
             #4=IFCTRIMMEDCURVE(#3,(IFCPARAMETERVALUE(0.)),(IFCPARAMETERVALUE(90.)),.T.,.PARAMETER.);\n\
             #5=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#4);\n\
             #6=IFCDIRECTION((0.,0.,1.));\n\
             #7=IFCEXTRUDEDAREASOLID(#5,$,#6,1.);",
        );
        let m = tessellate_item(&f, 7).unwrap();
        assert_closed(&m);
        let want = 6.0 * (core::f64::consts::PI / 24.0).sin() - 0.5;
        assert!(
            (m.signed_volume() - want).abs() < 1e-9,
            "{} != {want}",
            m.signed_volume()
        );
    }

    #[test]
    fn trimmed_ellipse_quarter_by_cartesian_trims() {
        // Ellipse a = 2, b = 1 trimmed from (2,0) to (0,1) counter-
        // clockwise: the parameter of a Cartesian trim comes from
        // atan2(y/b, x/a). Segment polygon area: 12·sin(π/24) − 1
        // (elliptic fan minus the chord triangle of cross = 2).
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.));\n\
             #2=IFCAXIS2PLACEMENT2D(#1,$);\n\
             #3=IFCELLIPSE(#2,2.,1.);\n\
             #10=IFCCARTESIANPOINT((2.,0.));\n\
             #11=IFCCARTESIANPOINT((0.,1.));\n\
             #4=IFCTRIMMEDCURVE(#3,(#10),(#11),.T.,.CARTESIAN.);\n\
             #5=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#4);\n\
             #6=IFCDIRECTION((0.,0.,1.));\n\
             #7=IFCEXTRUDEDAREASOLID(#5,$,#6,1.);",
        );
        let m = tessellate_item(&f, 7).unwrap();
        assert_closed(&m);
        let want = 12.0 * (core::f64::consts::PI / 24.0).sin() - 1.0;
        assert!(
            (m.signed_volume() - want).abs() < 1e-9,
            "{} != {want}",
            m.signed_volume()
        );
    }

    #[test]
    fn ellipse_full_outer_curve_profile() {
        // A full IfcEllipse (a = 2, b = 1) as the profile outer curve:
        // the inscribed 48-gon has area 48·sin(π/24) (≈ π·a·b).
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.));\n\
             #2=IFCAXIS2PLACEMENT2D(#1,$);\n\
             #3=IFCELLIPSE(#2,2.,1.);\n\
             #5=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#3);\n\
             #6=IFCDIRECTION((0.,0.,1.));\n\
             #7=IFCEXTRUDEDAREASOLID(#5,$,#6,1.);",
        );
        let m = tessellate_item(&f, 7).unwrap();
        assert_closed(&m);
        let want = 48.0 * (core::f64::consts::PI / 24.0).sin();
        assert!(
            (m.signed_volume() - want).abs() < 1e-9,
            "{} != {want}",
            m.signed_volume()
        );
        // Ellipse equation holds on the boundary.
        for p in &m.positions {
            let e = (p[0] / 2.0).powi(2) + p[1].powi(2);
            assert!((e - 1.0).abs() < 1e-9, "{p:?}");
        }
    }

    #[test]
    fn composite_curve_stadium_profile() {
        // A stadium: two straight edges + two semicircular end caps as
        // an IfcCompositeCurve of four segments. The third segment's
        // polyline is authored REVERSED with SameSense .F. (digest:
        // the segment contributes its parent's points in reverse).
        // Area: 2×2 rectangle + two 24-segment half discs
        // = 4 + 24·sin(π/24). Junction points are emitted once:
        // 50 boundary vertices → 100 mesh vertices for the prism.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,-1.));\n\
             #2=IFCCARTESIANPOINT((2.,-1.));\n\
             #3=IFCPOLYLINE((#1,#2));\n\
             #4=IFCCARTESIANPOINT((2.,0.));\n\
             #5=IFCAXIS2PLACEMENT2D(#4,$);\n\
             #6=IFCCIRCLE(#5,1.);\n\
             #7=IFCTRIMMEDCURVE(#6,(IFCPARAMETERVALUE(-1.5707963267948966)),(IFCPARAMETERVALUE(1.5707963267948966)),.T.,.PARAMETER.);\n\
             #8=IFCCARTESIANPOINT((0.,1.));\n\
             #9=IFCCARTESIANPOINT((2.,1.));\n\
             #10=IFCPOLYLINE((#8,#9));\n\
             #11=IFCCARTESIANPOINT((0.,0.));\n\
             #12=IFCAXIS2PLACEMENT2D(#11,$);\n\
             #13=IFCCIRCLE(#12,1.);\n\
             #14=IFCTRIMMEDCURVE(#13,(IFCPARAMETERVALUE(1.5707963267948966)),(IFCPARAMETERVALUE(4.71238898038469)),.T.,.PARAMETER.);\n\
             #20=IFCCOMPOSITECURVESEGMENT(.CONTINUOUS.,.T.,#3);\n\
             #21=IFCCOMPOSITECURVESEGMENT(.CONTINUOUS.,.T.,#7);\n\
             #22=IFCCOMPOSITECURVESEGMENT(.CONTINUOUS.,.F.,#10);\n\
             #23=IFCCOMPOSITECURVESEGMENT(.CONTINUOUS.,.T.,#14);\n\
             #24=IFCCOMPOSITECURVE((#20,#21,#22,#23),.F.);\n\
             #25=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#24);\n\
             #26=IFCDIRECTION((0.,0.,1.));\n\
             #27=IFCEXTRUDEDAREASOLID(#25,$,#26,1.);",
        );
        let m = tessellate_item(&f, 27).unwrap();
        assert_closed(&m);
        let want = 4.0 + 24.0 * (core::f64::consts::PI / 24.0).sin();
        assert!(
            (m.signed_volume() - want).abs() < 1e-9,
            "{} != {want}",
            m.signed_volume()
        );
        assert_eq!(m.vertex_count(), 100);
    }

    #[test]
    fn extruded_composite_profile_unions_components() {
        // Two 1×1 rectangles side by side (centres at x = ±2) → two
        // separate prisms in one mesh: 16 vertices, 24 triangles, total
        // bottom-cap area 2.
        let f = parse(
            "#1=IFCCARTESIANPOINT((-2.,0.));\n\
             #2=IFCAXIS2PLACEMENT2D(#1,$);\n\
             #3=IFCRECTANGLEPROFILEDEF(.AREA.,$,#2,1.,1.);\n\
             #4=IFCCARTESIANPOINT((2.,0.));\n\
             #5=IFCAXIS2PLACEMENT2D(#4,$);\n\
             #6=IFCRECTANGLEPROFILEDEF(.AREA.,$,#5,1.,1.);\n\
             #7=IFCCOMPOSITEPROFILEDEF(.AREA.,$,(#3,#6),$);\n\
             #8=IFCDIRECTION((0.,0.,1.));\n\
             #9=IFCEXTRUDEDAREASOLID(#7,$,#8,3.);",
        );
        let m = tessellate_item(&f, 9).unwrap();
        assert_eq!(m.vertex_count(), 16);
        assert_eq!(m.triangle_count(), 24);
        assert!((cap_area_z0(&m) - 2.0).abs() < 1e-9);
        // Component prisms stay centred on their own Positions.
        assert!(m.positions[..8].iter().all(|p| p[0] < 0.0));
        assert!(m.positions[8..].iter().all(|p| p[0] > 0.0));
    }

    #[test]
    fn derived_profile_applies_2d_operator() {
        // A 2×4 rectangle scaled ×2 about its origin and moved to
        // (10, 0): an 4×8 box centred at (10, 0).
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,2.,4.);\n\
             #4=IFCCARTESIANPOINT((10.,0.));\n\
             #5=IFCCARTESIANTRANSFORMATIONOPERATOR2D($,$,#4,2.);\n\
             #6=IFCDERIVEDPROFILEDEF(.AREA.,$,#1,#5,$);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#6,$,#2,1.);",
        );
        let m = tessellate_item(&f, 3).unwrap();
        assert!((m.signed_volume() - 32.0).abs() < 1e-9);
        let xs: Vec<f64> = m.positions.iter().map(|p| p[0]).collect();
        assert!(
            xs.iter()
                .all(|x| (x - 8.0).abs() < 1e-9 || (x - 12.0).abs() < 1e-9)
        );
        // Non-uniform 2-D operator: Scale2 stretches y only.
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,2.,4.);\n\
             #4=IFCCARTESIANPOINT((0.,0.));\n\
             #5=IFCCARTESIANTRANSFORMATIONOPERATOR2DNONUNIFORM($,$,#4,1.,3.);\n\
             #6=IFCDERIVEDPROFILEDEF(.AREA.,$,#1,#5,$);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#6,$,#2,1.);",
        );
        let m = tessellate_item(&f, 3).unwrap();
        assert!((m.signed_volume() - 24.0).abs() < 1e-9);
    }

    #[test]
    fn mirrored_profile_flips_x() {
        // An L-section (vertical leg on the left) mirrored: the vertical
        // leg lands on the right; area unchanged; the operator is `*`.
        let f = parse(
            "#1=IFCLSHAPEPROFILEDEF(.AREA.,$,$,100.,60.,8.,$,$,$);\n\
             #6=IFCMIRROREDPROFILEDEF(.AREA.,$,#1,*,$);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#6,$,#2,1.);",
        );
        let m = tessellate_item(&f, 3).unwrap();
        assert!(
            (m.signed_volume() - 1216.0).abs() < 1e-9,
            "{}",
            m.signed_volume()
        );
        assert!(
            m.positions
                .iter()
                .any(|p| (p[0] - 22.0).abs() < 1e-9 && (p[1] - 50.0).abs() < 1e-9)
        );
        // A derived profile whose parent is itself is bounded.
        let f = parse(
            "#6=IFCMIRROREDPROFILEDEF(.AREA.,$,#6,*,$);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#6,$,#2,1.);",
        );
        assert!(tessellate_item(&f, 3).is_err());
    }

    #[test]
    fn extruded_tapered_lofts_to_end_profile() {
        // A 4×4 square tapering to a 2×2 square over depth 3: a
        // frustum, volume = h/3·(A1 + A2 + √(A1·A2)) = 1·(16+4+8) = 28.
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,4.,4.);\n\
             #4=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,2.,2.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLIDTAPERED(#1,$,#2,3.,#4);",
        );
        let m = tessellate_item(&f, 3).unwrap();
        assert!(
            (m.signed_volume() - 28.0).abs() < 1e-9,
            "{}",
            m.signed_volume()
        );
        assert_eq!(m.vertex_count(), 8);
        // Top ring is the small square at z = 3.
        for p in &m.positions[4..] {
            assert!((p[0].abs() - 1.0).abs() < 1e-9 && (p[2] - 3.0).abs() < 1e-9);
        }
        // Via a derived end profile (scale ½ about the origin): same.
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,4.,4.);\n\
             #5=IFCCARTESIANPOINT((0.,0.));\n\
             #6=IFCCARTESIANTRANSFORMATIONOPERATOR2D($,$,#5,0.5);\n\
             #4=IFCDERIVEDPROFILEDEF(.AREA.,$,#1,#6,$);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLIDTAPERED(#1,$,#2,3.,#4);",
        );
        let m = tessellate_item(&f, 3).unwrap();
        assert!((m.signed_volume() - 28.0).abs() < 1e-9);
    }

    #[test]
    fn extruded_tapered_hollow_profiles_keep_holes() {
        // A tube 10×10 wall 1 tapering to 6×6 wall 1: the hole tapers
        // with it. Volume = frustum(outer) − frustum(inner) over depth 3:
        // outer 100→36: (100+36+60)=196; inner 64→16: (64+16+32)=112.
        let f = parse(
            "#1=IFCRECTANGLEHOLLOWPROFILEDEF(.AREA.,$,$,10.,10.,1.,$,$);\n\
             #4=IFCRECTANGLEHOLLOWPROFILEDEF(.AREA.,$,$,6.,6.,1.,$,$);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLIDTAPERED(#1,$,#2,3.,#4);",
        );
        let m = tessellate_item(&f, 3).unwrap();
        assert!(
            (m.signed_volume() - 84.0).abs() < 1e-9,
            "{}",
            m.signed_volume()
        );
        // Mismatched topology (rectangle → circle) violates the
        // CorrectProfileAssignment rule → BadProfile.
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,4.,4.);\n\
             #4=IFCCIRCLEPROFILEDEF(.AREA.,$,$,1.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLIDTAPERED(#1,$,#2,3.,#4);",
        );
        assert_eq!(
            tessellate_item(&f, 3).unwrap_err(),
            GeometryError::BadProfile
        );
    }

    #[test]
    fn revolved_tapered_interpolates_with_angle() {
        // A 2×2 square at x ∈ [4, 6] revolved a quarter turn about the
        // y-axis, tapering to a 1×1 square at x ∈ [4.5, 5.5]: sections
        // shrink with the angle, both end caps present, positive volume
        // between the two constant-section revolutions.
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,#10,2.,2.);\n\
             #4=IFCRECTANGLEPROFILEDEF(.AREA.,$,#10,1.,1.);\n\
             #10=IFCAXIS2PLACEMENT2D(#11,$);\n#11=IFCCARTESIANPOINT((5.,0.));\n\
             #5=IFCAXIS1PLACEMENT(#6,#7);\n#6=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #7=IFCDIRECTION((0.,1.,0.));\n\
             #3=IFCREVOLVEDAREASOLIDTAPERED(#1,$,#5,1.5707963267948966,#4);",
        );
        let m = tessellate_item(&f, 3).unwrap();
        let big = 4.0 * core::f64::consts::FRAC_PI_2 * 5.0; // Pappus, area 4
        let small = 1.0 * core::f64::consts::FRAC_PI_2 * 5.0;
        let v = m.signed_volume().abs();
        assert!(v < big && v > small, "{v} not between {small} and {big}");
        // The last ring is the small square.
        let n = m.vertex_count();
        let last = &m.positions[n - 4..];
        for p in last {
            assert!((p[1].abs() - 0.5).abs() < 1e-9);
        }
        // A tapered full turn keeps its end caps (does not wrap).
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,#10,2.,2.);\n\
             #4=IFCRECTANGLEPROFILEDEF(.AREA.,$,#10,1.,1.);\n\
             #10=IFCAXIS2PLACEMENT2D(#11,$);\n#11=IFCCARTESIANPOINT((5.,0.));\n\
             #5=IFCAXIS1PLACEMENT(#6,#7);\n#6=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #7=IFCDIRECTION((0.,1.,0.));\n\
             #3=IFCREVOLVEDAREASOLIDTAPERED(#1,$,#5,6.283185307179586,#4);",
        );
        let m = tessellate_item(&f, 3).unwrap();
        assert_eq!(m.vertex_count(), 4 * 49);
    }

    #[test]
    fn boolean_union_merges_operand_boundaries() {
        // UNION of two triangulated face sets: both boundaries appear in
        // the result (a boundary superset of the regularised union).
        let f = parse(
            "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(0.,1.,0.)));\n\
             #2=IFCTRIANGULATEDFACESET(#1,$,.T.,((1,2,3)),$);\n\
             #3=IFCCARTESIANPOINTLIST3D(((5.,0.,0.),(6.,0.,0.),(5.,1.,0.)));\n\
             #4=IFCTRIANGULATEDFACESET(#3,$,.T.,((1,2,3)),$);\n\
             #5=IFCBOOLEANRESULT(.UNION.,#2,#4);",
        );
        let m = tessellate_item(&f, 5).unwrap();
        assert_eq!(m.vertex_count(), 6);
        assert_eq!(m.triangle_count(), 2);
        approx(m.positions[0], [0.0, 0.0, 0.0]);
        approx(m.positions[3], [5.0, 0.0, 0.0]);
        // The second operand's triangle is re-indexed past the first's
        // vertices.
        assert_eq!(m.triangles[1], [3, 4, 5]);
    }

    /// Assert the mesh is watertight: every directed edge is balanced
    /// by its reverse (net traversal zero per undirected edge).
    fn assert_closed(m: &TriMesh) {
        let mut net: std::collections::HashMap<(u32, u32), i32> = std::collections::HashMap::new();
        for t in &m.triangles {
            for i in 0..3 {
                let a = t[i];
                let b = t[(i + 1) % 3];
                if a < b {
                    *net.entry((a, b)).or_insert(0) += 1;
                } else {
                    *net.entry((b, a)).or_insert(0) -= 1;
                }
            }
        }
        for (edge, n) in net {
            assert_eq!(n, 0, "unbalanced edge {edge:?}");
        }
    }

    #[test]
    fn boolean_clipping_carves_half_space_above() {
        // A 2×4×3 wall body clipped by the plane z = 2 with
        // AgreementFlag .F.: the solid (removed) half-space is the
        // POSITIVE side of the plane normal (digest §2), so the top
        // metre is carved off, leaving 2·4·2 = 16 volume in z ∈ [0,2].
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,2.,4.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,3.);\n\
             #4=IFCCARTESIANPOINT((0.,0.,2.));\n\
             #5=IFCAXIS2PLACEMENT3D(#4,$,$);\n\
             #6=IFCPLANE(#5);\n\
             #7=IFCHALFSPACESOLID(#6,.F.);\n\
             #8=IFCBOOLEANCLIPPINGRESULT(.DIFFERENCE.,#3,#7);",
        );
        let m = tessellate_item(&f, 8).unwrap();
        assert_closed(&m);
        assert!(
            (m.signed_volume() - 16.0).abs() < 1e-9,
            "{}",
            m.signed_volume()
        );
        assert!(m.positions.iter().all(|p| p[2] <= 2.0 + 1e-9));
        assert!(m.positions.iter().any(|p| p[2] == 0.0));
    }

    #[test]
    fn boolean_clipping_agreement_true_keeps_positive_side() {
        // Same wall, AgreementFlag .T.: the removed half-space is the
        // NEGATIVE side (below z = 2), keeping the 2·4·1 = 8 top slab.
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,2.,4.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,3.);\n\
             #4=IFCCARTESIANPOINT((0.,0.,2.));\n\
             #5=IFCAXIS2PLACEMENT3D(#4,$,$);\n\
             #6=IFCPLANE(#5);\n\
             #7=IFCHALFSPACESOLID(#6,.T.);\n\
             #8=IFCBOOLEANCLIPPINGRESULT(.DIFFERENCE.,#3,#7);",
        );
        let m = tessellate_item(&f, 8).unwrap();
        assert_closed(&m);
        assert!(
            (m.signed_volume() - 8.0).abs() < 1e-9,
            "{}",
            m.signed_volume()
        );
        assert!(m.positions.iter().all(|p| p[2] >= 2.0 - 1e-9));
    }

    #[test]
    fn boolean_clipping_tilted_plane_exact_volume() {
        // Unit cube (x, y ∈ [−0.5, 0.5], z ∈ [0, 1]) clipped by the
        // tilted plane x + z = 0.5 (normal (1,0,1)/√2 through
        // (0,0,0.5)), AgreementFlag .T. (remove the negative side):
        // the kept wedge {x + z ≥ 0.5} is exactly half the cube.
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,1.,1.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,1.);\n\
             #4=IFCCARTESIANPOINT((0.,0.,0.5));\n\
             #5=IFCDIRECTION((1.,0.,1.));\n\
             #6=IFCDIRECTION((0.,1.,0.));\n\
             #7=IFCAXIS2PLACEMENT3D(#4,#5,#6);\n\
             #8=IFCPLANE(#7);\n\
             #9=IFCHALFSPACESOLID(#8,.T.);\n\
             #10=IFCBOOLEANCLIPPINGRESULT(.DIFFERENCE.,#3,#9);",
        );
        let m = tessellate_item(&f, 10).unwrap();
        assert_closed(&m);
        assert!(
            (m.signed_volume() - 0.5).abs() < 1e-9,
            "{}",
            m.signed_volume()
        );
        // Every kept vertex satisfies x + z ≥ 0.5.
        assert!(m.positions.iter().all(|p| p[0] + p[2] >= 0.5 - 1e-9));
    }

    #[test]
    fn boolean_clipping_chains_carve_in_sequence() {
        // Clipping results chain (the first operand of a clipping may
        // itself be a clipping): the first clip removes below z = 0.5;
        // the second (same tool) is then a no-op on the remaining slab.
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,1.,1.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,1.);\n\
             #4=IFCCARTESIANPOINT((0.,0.,0.5));\n\
             #5=IFCAXIS2PLACEMENT3D(#4,$,$);\n\
             #6=IFCPLANE(#5);\n\
             #7=IFCHALFSPACESOLID(#6,.T.);\n\
             #8=IFCBOOLEANCLIPPINGRESULT(.DIFFERENCE.,#3,#7);\n\
             #9=IFCBOOLEANCLIPPINGRESULT(.DIFFERENCE.,#8,#7);",
        );
        let m = tessellate_item(&f, 9).unwrap();
        assert_closed(&m);
        assert!(
            (m.signed_volume() - 0.5).abs() < 1e-9,
            "{}",
            m.signed_volume()
        );
        assert!(m.positions.iter().all(|p| p[2] >= 0.5 - 1e-9));
    }

    #[test]
    fn polygonal_bounded_halfspace_cuts_only_footprint() {
        // 4×4×2 slab (x, y ∈ [−2, 2], z ∈ [0, 2]); the polygonal
        // boundary restricts the z ≥ 1 removal (plane z = 1, flag .F.)
        // to the x ∈ [0, 2] half → a 2×4×1 notch: 32 − 8 = 24.
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,4.,4.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,2.);\n\
             #4=IFCCARTESIANPOINT((0.,0.,1.));\n\
             #5=IFCAXIS2PLACEMENT3D(#4,$,$);\n\
             #6=IFCPLANE(#5);\n\
             #10=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #11=IFCAXIS2PLACEMENT3D(#10,$,$);\n\
             #12=IFCCARTESIANPOINT((0.,-2.));\n\
             #13=IFCCARTESIANPOINT((2.,-2.));\n\
             #14=IFCCARTESIANPOINT((2.,2.));\n\
             #15=IFCCARTESIANPOINT((0.,2.));\n\
             #16=IFCPOLYLINE((#12,#13,#14,#15,#12));\n\
             #17=IFCPOLYGONALBOUNDEDHALFSPACE(#6,.F.,#11,#16);\n\
             #18=IFCBOOLEANCLIPPINGRESULT(.DIFFERENCE.,#3,#17);",
        );
        let m = tessellate_item(&f, 18).unwrap();
        assert_closed(&m);
        assert!(
            (m.signed_volume() - 24.0).abs() < 1e-9,
            "{}",
            m.signed_volume()
        );
        // The x < 0 half keeps its full height; the notch bottom stays.
        assert!(m.positions.iter().any(|p| p[0] < 0.0 && p[2] == 2.0));
        assert!(m.positions.iter().all(|p| p[0] <= 1e-9
            || p[2] <= 1.0 + 1e-9
            || p[0] >= 2.0 - 1e-9
            || p[1] <= -2.0 + 1e-9
            || p[1] >= 2.0 - 1e-9));
    }

    #[test]
    fn polygonal_bounded_halfspace_concave_boundary() {
        // Concave L-shaped boundary (area 3) over a 4×4×2 slab, plane
        // z = 1 flag .F.: removed volume = 3·1 → 32 − 3 = 29. The L is
        // ear-clipped into convex prism pieces whose internal shared
        // walls must cancel exactly.
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,4.,4.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,2.);\n\
             #4=IFCCARTESIANPOINT((0.,0.,1.));\n\
             #5=IFCAXIS2PLACEMENT3D(#4,$,$);\n\
             #6=IFCPLANE(#5);\n\
             #10=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #11=IFCAXIS2PLACEMENT3D(#10,$,$);\n\
             #12=IFCCARTESIANPOINT((0.,0.));\n\
             #13=IFCCARTESIANPOINT((2.,0.));\n\
             #14=IFCCARTESIANPOINT((2.,1.));\n\
             #15=IFCCARTESIANPOINT((1.,1.));\n\
             #16=IFCCARTESIANPOINT((1.,2.));\n\
             #17=IFCCARTESIANPOINT((0.,2.));\n\
             #18=IFCPOLYLINE((#12,#13,#14,#15,#16,#17,#12));\n\
             #19=IFCPOLYGONALBOUNDEDHALFSPACE(#6,.F.,#11,#18);\n\
             #20=IFCBOOLEANCLIPPINGRESULT(.DIFFERENCE.,#3,#19);",
        );
        let m = tessellate_item(&f, 20).unwrap();
        assert_closed(&m);
        assert!(
            (m.signed_volume() - 29.0).abs() < 1e-9,
            "{}",
            m.signed_volume()
        );
    }

    /// A slab cut by a polygonal-bounded half-space whose boundary is
    /// the given ring (flag .F. above the plane z = 1).
    fn slab_minus_polygonal_halfspace(ring: &[[f64; 2]]) -> Result<TriMesh, GeometryError> {
        let mut text = String::from(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,4.,4.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,2.);\n\
             #4=IFCCARTESIANPOINT((0.,0.,1.));\n\
             #5=IFCAXIS2PLACEMENT3D(#4,$,$);\n\
             #6=IFCPLANE(#5);\n\
             #10=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #11=IFCAXIS2PLACEMENT3D(#10,$,$);\n",
        );
        let first = 100;
        let mut refs: Vec<String> = Vec::with_capacity(ring.len() + 1);
        for (i, p) in ring.iter().enumerate() {
            text += &format!(
                "#{}=IFCCARTESIANPOINT(({:?},{:?}));\n",
                first + i,
                p[0],
                p[1]
            );
            refs.push(format!("#{}", first + i));
        }
        refs.push(format!("#{first}"));
        text += &format!(
            "#20=IFCPOLYLINE(({}));\n\
             #21=IFCPOLYGONALBOUNDEDHALFSPACE(#6,.F.,#11,#20);\n\
             #22=IFCBOOLEANCLIPPINGRESULT(.DIFFERENCE.,#3,#21);",
            refs.join(",")
        );
        tessellate_item(&parse(&text), 22)
    }

    /// The file of a slab and a polygonal-bounded half-space over
    /// `ring`, and the half-space's prism pieces.
    fn polygonal_halfspace_pieces(ring: &[[f64; 2]]) -> Result<usize, GeometryError> {
        let mut text = String::from(
            "#4=IFCCARTESIANPOINT((0.,0.,1.));\n\
             #5=IFCAXIS2PLACEMENT3D(#4,$,$);\n\
             #6=IFCPLANE(#5);\n\
             #10=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #11=IFCAXIS2PLACEMENT3D(#10,$,$);\n",
        );
        let first = 100;
        let mut refs: Vec<String> = Vec::with_capacity(ring.len() + 1);
        for (i, p) in ring.iter().enumerate() {
            text += &format!(
                "#{}=IFCCARTESIANPOINT(({:?},{:?}));\n",
                first + i,
                p[0],
                p[1]
            );
            refs.push(format!("#{}", first + i));
        }
        refs.push(format!("#{first}"));
        text += &format!(
            "#20=IFCPOLYLINE(({}));\n\
             #21=IFCPOLYGONALBOUNDEDHALFSPACE(#6,.F.,#11,#20);",
            refs.join(",")
        );
        let (_, regions) = half_space_parts(&parse(&text), 21)?.expect("a half-space");
        // Every piece is a triangle's prism: three walls.
        assert!(regions.iter().all(|r| r.len() == 3));
        Ok(regions.len())
    }

    /// The boundary polygon of a polygonal-bounded half-space must
    /// bound a region, like a face's loop, on either side of the 1 024
    /// points up to which it is ear clipped: a valid one is cut into
    /// `n − 2` prisms, one that crosses itself is refused — it used to
    /// be clipped as far as the clipping got, at a cost growing with the
    /// cube of its size.
    #[test]
    fn polygonal_bounded_halfspace_boundary_must_bound_a_region() {
        let tau = core::f64::consts::TAU;
        // A gear: concave at every other point.
        let gear = |n: usize| -> Vec<[f64; 2]> {
            (0..n)
                .map(|i| {
                    let a = tau * i as f64 / n as f64;
                    let r = if i % 2 == 0 { 1.5 } else { 1.0 };
                    [r * a.cos(), r * a.sin()]
                })
                .collect()
        };
        for n in [4usize, 8, 200, 1024, 1026, 1500, 6000] {
            assert_eq!(
                polygonal_halfspace_pieces(&gear(n)),
                Ok(n - 2),
                "{n} points"
            );
        }
        // A figure of eight; a loop going around twice; a scribble.
        let eight = [[-1.0, -1.0], [1.0, 1.0], [1.0, -1.0], [-1.0, 1.5]];
        assert_eq!(
            polygonal_halfspace_pieces(&eight),
            Err(GeometryError::BadProfile)
        );
        let twice = |n: usize| -> Vec<[f64; 2]> {
            (0..n)
                .map(|i| {
                    let a = 2.0 * tau * i as f64 / n as f64;
                    let r = 1.0 + 0.5 * i as f64 / n as f64;
                    [r * a.cos(), r * a.sin()]
                })
                .collect()
        };
        let scribble = |n: usize| -> Vec<[f64; 2]> {
            let mut state = 11u64;
            let mut next = move || {
                state = state
                    .wrapping_mul(6_364_136_223_846_793_005)
                    .wrapping_add(1_442_695_040_888_963_407);
                (state >> 11) as f64 / (1u64 << 53) as f64
            };
            (0..n).map(|_| [next() * 3.0, next() * 3.0]).collect()
        };
        for n in [40usize, 200, 1024, 1026, 1500] {
            for (name, ring) in [("twice around", twice(n)), ("a scribble", scribble(n))] {
                assert_eq!(
                    polygonal_halfspace_pieces(&ring),
                    Err(GeometryError::BadProfile),
                    "{n} points, {name}"
                );
            }
        }
        // Refusing is near-linear below the ear clipper's limit too: four
        // times the points took 64 times as long.
        let refuse = |n: usize| -> f64 {
            let ring = scribble(n);
            (0..5)
                .map(|_| {
                    let start = std::time::Instant::now();
                    assert!(polygonal_halfspace_pieces(&ring).is_err());
                    start.elapsed().as_secs_f64()
                })
                .fold(f64::INFINITY, f64::min)
        };
        let (small, large) = (refuse(256), refuse(1024));
        assert!(
            large <= 16.0 * small + 0.01,
            "{small:.5} s at 256 points, {large:.5} s at 1 024"
        );
    }

    /// The cut itself, on boundaries small enough for the Boolean that
    /// unites the prism pieces: the decomposition is the one it has
    /// always been given.
    #[test]
    fn polygonal_bounded_halfspace_cut_is_closed_for_small_boundaries() {
        let tau = core::f64::consts::TAU;
        let gear: Vec<[f64; 2]> = (0..8)
            .map(|i| {
                let a = tau * i as f64 / 8.0;
                let r = if i % 2 == 0 { 1.5 } else { 1.2 };
                [r * a.cos(), r * a.sin()]
            })
            .collect();
        // Half a disc of 28 chords, closed below.
        let mut arc: Vec<[f64; 2]> = (0..29)
            .map(|i| {
                let a = 0.5 * tau * i as f64 / 28.0;
                [1.5 * a.cos(), 1.5 * a.sin() - 0.5]
            })
            .collect();
        arc.push([0.0, -1.5]);
        for (name, ring) in [("a gear", gear), ("an arc", arc)] {
            let m =
                slab_minus_polygonal_halfspace(&ring).unwrap_or_else(|e| panic!("{name}: {e:?}"));
            assert_closed(&m);
            let want = 32.0 - 0.5 * signed_area_2x(&ring).abs();
            assert!(
                (m.signed_volume() - want).abs() < 1e-9,
                "{name}: volume {} vs {want}",
                m.signed_volume()
            );
        }
    }

    #[test]
    fn boxed_halfspace_cut_limited_to_enclosure() {
        // 2×2×2 cube (x, y ∈ [−1, 1], z ∈ [0, 2]); plane z = 1 flag
        // .F. would shave the whole top half, but the Enclosure box
        // (corner (−1,−1,0), dims 1×2×3) limits it to x ∈ [−1, 0]:
        // removed 1·2·1 = 2 → volume 6.
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,2.,2.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,2.);\n\
             #4=IFCCARTESIANPOINT((0.,0.,1.));\n\
             #5=IFCAXIS2PLACEMENT3D(#4,$,$);\n\
             #6=IFCPLANE(#5);\n\
             #7=IFCCARTESIANPOINT((-1.,-1.,0.));\n\
             #8=IFCBOUNDINGBOX(#7,1.,2.,3.);\n\
             #9=IFCBOXEDHALFSPACE(#6,.F.,#8);\n\
             #10=IFCBOOLEANCLIPPINGRESULT(.DIFFERENCE.,#3,#9);",
        );
        let m = tessellate_item(&f, 10).unwrap();
        assert_closed(&m);
        assert!(
            (m.signed_volume() - 6.0).abs() < 1e-9,
            "{}",
            m.signed_volume()
        );
        // Full height survives on the x > 0 side.
        assert!(m.positions.iter().any(|p| p[0] > 0.0 && p[2] == 2.0));
    }

    #[test]
    fn boolean_intersection_with_halfspace_clips_to_solid_side() {
        // INTERSECTION with a half-space keeps the solid side: the
        // 2×4×3 wall ∩ {z ≤ 2} (flag .T.) is the 16-volume bottom.
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,2.,4.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,3.);\n\
             #4=IFCCARTESIANPOINT((0.,0.,2.));\n\
             #5=IFCAXIS2PLACEMENT3D(#4,$,$);\n\
             #6=IFCPLANE(#5);\n\
             #7=IFCHALFSPACESOLID(#6,.T.);\n\
             #8=IFCBOOLEANRESULT(.INTERSECTION.,#3,#7);",
        );
        let m = tessellate_item(&f, 8).unwrap();
        assert_closed(&m);
        assert!(
            (m.signed_volume() - 16.0).abs() < 1e-9,
            "{}",
            m.signed_volume()
        );
        assert!(m.positions.iter().all(|p| p[2] <= 2.0 + 1e-9));
    }

    #[test]
    fn halfspace_clip_missing_whole_body_yields_empty_mesh() {
        // A clip plane below the whole body with flag .F. (remove
        // everything above): the entire solid is carved away.
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,1.,1.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,1.);\n\
             #4=IFCCARTESIANPOINT((0.,0.,-5.));\n\
             #5=IFCAXIS2PLACEMENT3D(#4,$,$);\n\
             #6=IFCPLANE(#5);\n\
             #7=IFCHALFSPACESOLID(#6,.F.);\n\
             #8=IFCBOOLEANCLIPPINGRESULT(.DIFFERENCE.,#3,#7);",
        );
        let m = tessellate_item(&f, 8).unwrap();
        assert!(m.is_empty());
    }

    #[test]
    fn difference_with_nonconvex_tool_carves() {
        // Mesh–mesh subtraction with a NON-convex tool: an L-profile
        // prism covering the quadrant x, y ≥ 0 of a centred unit cube
        // (coplanar top and bottom faces) removes exactly a quarter.
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,1.,1.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,1.);\n\
             #10=IFCCARTESIANPOINT((0.,0.));\n\
             #11=IFCCARTESIANPOINT((2.,0.));\n\
             #12=IFCCARTESIANPOINT((2.,1.));\n\
             #13=IFCCARTESIANPOINT((1.,1.));\n\
             #14=IFCCARTESIANPOINT((1.,2.));\n\
             #15=IFCCARTESIANPOINT((0.,2.));\n\
             #16=IFCPOLYLINE((#10,#11,#12,#13,#14,#15,#10));\n\
             #17=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#16);\n\
             #18=IFCEXTRUDEDAREASOLID(#17,$,#2,1.);\n\
             #4=IFCBOOLEANRESULT(.DIFFERENCE.,#3,#18);\n\
             #5=IFCBOOLEANRESULT(.INTERSECTION.,#3,#18);\n\
             #6=IFCBOOLEANRESULT(.UNION.,#3,#18);",
        );
        let d = tessellate_item(&f, 4).unwrap();
        assert_closed(&d);
        assert!(
            (d.signed_volume() - 0.75).abs() < 1e-9,
            "{}",
            d.signed_volume()
        );
        let i = tessellate_item(&f, 5).unwrap();
        assert_closed(&i);
        assert!(
            (i.signed_volume() - 0.25).abs() < 1e-9,
            "{}",
            i.signed_volume()
        );
        // A − B and A ∩ B partition A; A ∪ B = A + B − A ∩ B.
        let u = tessellate_item(&f, 6).unwrap();
        assert_closed(&u);
        assert!(
            (u.signed_volume() - (1.0 + 3.0 - 0.25)).abs() < 1e-9,
            "{}",
            u.signed_volume()
        );
    }

    #[test]
    fn difference_with_convex_extruded_tool_carves_opening() {
        // A 10×2×3 wall minus an extruded circular tool (radius 0.5,
        // through the full height): the opening genuinely carves —
        // volume 60 − A₄₈(0.5)·3, exactly.
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,10.,2.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,3.);\n\
             #4=IFCCIRCLEPROFILEDEF(.AREA.,$,$,0.5);\n\
             #5=IFCCARTESIANPOINT((0.,0.,-1.));\n\
             #6=IFCAXIS2PLACEMENT3D(#5,$,$);\n\
             #7=IFCEXTRUDEDAREASOLID(#4,#6,#2,5.);\n\
             #8=IFCBOOLEANRESULT(.DIFFERENCE.,#3,#7);",
        );
        let m = tessellate_item(&f, 8).unwrap();
        assert_closed(&m);
        let want = 60.0 - disk_polygon_area(0.5) * 3.0;
        assert!(
            (m.signed_volume() - want).abs() < 1e-9,
            "{} != {want}",
            m.signed_volume()
        );
    }

    #[test]
    fn intersection_with_convex_tool_keeps_overlap() {
        // Two unit boxes overlapping by 0.5 in x: INTERSECTION keeps
        // exactly the 0.5·1·1 overlap.
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,1.,1.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,1.);\n\
             #4=IFCCARTESIANPOINT((0.5,0.,0.));\n\
             #5=IFCAXIS2PLACEMENT3D(#4,$,$);\n\
             #6=IFCEXTRUDEDAREASOLID(#1,#5,#2,1.);\n\
             #7=IFCBOOLEANRESULT(.INTERSECTION.,#3,#6);",
        );
        let m = tessellate_item(&f, 7).unwrap();
        assert_closed(&m);
        assert!(
            (m.signed_volume() - 0.5).abs() < 1e-9,
            "{}",
            m.signed_volume()
        );
        assert!(
            m.positions
                .iter()
                .all(|p| p[0] >= -1e-9 && p[0] <= 0.5 + 1e-9)
        );
    }

    #[test]
    fn csg_block_anchored_at_corner() {
        // IfcBlock grows from its placement origin into +x/+y/+z
        // (digest §3.1: corner anchoring, NOT centred).
        let f = parse(
            "#1=IFCCARTESIANPOINT((10.,20.,30.));\n\
             #2=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #3=IFCBLOCK(#2,2.,3.,4.);",
        );
        let m = tessellate_item(&f, 3).unwrap();
        assert_closed(&m);
        assert!(
            (m.signed_volume() - 24.0).abs() < 1e-9,
            "{}",
            m.signed_volume()
        );
        for (axis, (lo, hi)) in [(0, (10.0, 12.0)), (1, (20.0, 23.0)), (2, (30.0, 34.0))] {
            let min = m.positions.iter().map(|p| p[axis]).fold(f64::MAX, f64::min);
            let max = m.positions.iter().map(|p| p[axis]).fold(f64::MIN, f64::max);
            assert!((min - lo).abs() < 1e-9 && (max - hi).abs() < 1e-9);
        }
    }

    #[test]
    fn csg_pyramid_base_corner_apex_centred() {
        // IfcRectangularPyramid: base corner at the origin, apex over
        // the base centre at Height; volume X·Y·H/3.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #3=IFCRECTANGULARPYRAMID(#2,3.,2.,4.);",
        );
        let m = tessellate_item(&f, 3).unwrap();
        assert_closed(&m);
        assert!(
            (m.signed_volume() - 8.0).abs() < 1e-9,
            "{}",
            m.signed_volume()
        );
        assert!(m.positions.contains(&[1.5, 1.0, 4.0]));
    }

    #[test]
    fn csg_cone_stands_on_base() {
        // IfcRightCircularCone: base-circle centre at the origin, apex
        // at z = Height; volume A₄₈(R)·H/3.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #3=IFCRIGHTCIRCULARCONE(#2,6.,2.);",
        );
        let m = tessellate_item(&f, 3).unwrap();
        assert_closed(&m);
        let want = disk_polygon_area(2.0) * 2.0; // A·H/3, H = 6
        assert!(
            (m.signed_volume() - want).abs() < 1e-9,
            "{} != {want}",
            m.signed_volume()
        );
        assert!(m.positions.contains(&[0.0, 0.0, 6.0]));
        assert!(m.positions.iter().all(|p| p[2] >= -1e-9));
    }

    #[test]
    fn csg_cylinder_is_centred_on_axis() {
        // IfcRightCircularCylinder: CENTRED — z ∈ [−H/2, +H/2]
        // (digest §3.1 calls out the corner-vs-centre inconsistency).
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #3=IFCRIGHTCIRCULARCYLINDER(#2,4.,1.5);",
        );
        let m = tessellate_item(&f, 3).unwrap();
        assert_closed(&m);
        let want = disk_polygon_area(1.5) * 4.0;
        assert!(
            (m.signed_volume() - want).abs() < 1e-9,
            "{} != {want}",
            m.signed_volume()
        );
        let zmin = m.positions.iter().map(|p| p[2]).fold(f64::MAX, f64::min);
        let zmax = m.positions.iter().map(|p| p[2]).fold(f64::MIN, f64::max);
        assert!((zmin + 2.0).abs() < 1e-9 && (zmax - 2.0).abs() < 1e-9);
    }

    #[test]
    fn csg_sphere_centred_volume() {
        // IfcSphere: centred; the 24×48 lat-long tessellation carries
        // ≈ 99% of (4/3)πR³, watertight.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #3=IFCSPHERE(#2,2.);",
        );
        let m = tessellate_item(&f, 3).unwrap();
        assert_closed(&m);
        let analytic = 4.0 / 3.0 * core::f64::consts::PI * 8.0;
        let v = m.signed_volume();
        assert!(v > 0.98 * analytic && v < analytic, "{v} vs {analytic}");
        // Every vertex on the sphere.
        for p in &m.positions {
            let d = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
            assert!((d - 2.0).abs() < 1e-9, "{p:?}");
        }
    }

    #[test]
    fn csg_solid_evaluates_boolean_tree() {
        // IfcCsgSolid wraps a CSG tree root: a cylinder notched by a
        // corner-anchored block (the digest's §3.2 example shape).
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #3=IFCRIGHTCIRCULARCYLINDER(#2,10.,3.);\n\
             #4=IFCCARTESIANPOINT((0.,0.,3.));\n\
             #5=IFCAXIS2PLACEMENT3D(#4,$,$);\n\
             #6=IFCBLOCK(#5,20.,20.,20.);\n\
             #7=IFCBOOLEANRESULT(.DIFFERENCE.,#3,#6);\n\
             #8=IFCCSGSOLID(#7);",
        );
        // The block corner-anchored at (0,0,3) covers the quadrant
        // x, y ≥ 0 for z ≥ 3: the cylinder (z ∈ [−5, 5]) loses a
        // quarter of its top 2 units.
        let m = tessellate_item(&f, 8).unwrap();
        assert_closed(&m);
        let a = disk_polygon_area(3.0);
        let want = a * 10.0 - (a / 4.0) * 2.0;
        assert!(
            (m.signed_volume() - want).abs() < 1e-9,
            "{} != {want}",
            m.signed_volume()
        );
    }

    #[test]
    fn faceted_brep_void_shell_is_a_cavity_whichever_way_it_winds() {
        // A unit cube with a 0.5-cube void authored OUTWARD-wound (as
        // if it were an outer shell): the void is still a cavity —
        // volume 1 − 0.125, watertight, no inward outer faces.
        let mut src = String::new();
        let corners = |base: u64, lo: f64, hi: f64| -> String {
            let c = [
                (lo, lo, lo),
                (hi, lo, lo),
                (hi, hi, lo),
                (lo, hi, lo),
                (lo, lo, hi),
                (hi, lo, hi),
                (hi, hi, hi),
                (lo, hi, hi),
            ];
            let mut s = String::new();
            for (i, (x, y, z)) in c.iter().enumerate() {
                s.push_str(&format!(
                    "#{}=IFCCARTESIANPOINT(({x:?},{y:?},{z:?}));\n",
                    base + i as u64
                ));
            }
            // Outward-wound faces.
            let faces = [
                [0, 3, 2, 1],
                [4, 5, 6, 7],
                [0, 1, 5, 4],
                [1, 2, 6, 5],
                [2, 3, 7, 6],
                [3, 0, 4, 7],
            ];
            for (i, fc) in faces.iter().enumerate() {
                let pts: Vec<String> = fc.iter().map(|k| format!("#{}", base + k)).collect();
                s.push_str(&format!(
                    "#{}=IFCPOLYLOOP(({}));\n#{}=IFCFACEOUTERBOUND(#{},.T.);\n#{}=IFCFACE((#{}));\n",
                    base + 10 + i as u64,
                    pts.join(","),
                    base + 20 + i as u64,
                    base + 10 + i as u64,
                    base + 30 + i as u64,
                    base + 20 + i as u64
                ));
            }
            let faces: Vec<String> = (0..6).map(|i| format!("#{}", base + 30 + i)).collect();
            s.push_str(&format!(
                "#{}=IFCCLOSEDSHELL(({}));\n",
                base + 40,
                faces.join(",")
            ));
            s
        };
        src.push_str(&corners(100, 0.0, 1.0));
        src.push_str(&corners(200, 0.25, 0.75));
        src.push_str("#300=IFCFACETEDBREPWITHVOIDS(#140,(#240));\n#301=IFCFACETEDBREP(#240);");
        let f = parse(&src);
        let void = tessellate_item(&f, 301).unwrap();
        assert!((void.signed_volume() - 0.125).abs() < 1e-12);
        let m = tessellate_item(&f, 300).unwrap();
        assert_closed(&m);
        assert!(
            (m.signed_volume() - 0.875).abs() < 1e-12,
            "{}",
            m.signed_volume()
        );
    }

    #[test]
    fn csg_tree_nests_primitives_exactly() {
        // (sphere − tilted cylinder) ∪ disjoint block, as an IfcCsgSolid
        // tree: watertight, and the pieces partition exactly —
        // vol(S − C) + vol(S ∩ C) = vol(S), the union adds the block.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #3=IFCSPHERE(#2,3.);\n\
             #4=IFCDIRECTION((0.,0.6,0.8));\n#5=IFCDIRECTION((1.,0.,0.));\n\
             #6=IFCAXIS2PLACEMENT3D(#1,#4,#5);\n\
             #7=IFCRIGHTCIRCULARCYLINDER(#6,10.,1.);\n\
             #8=IFCCARTESIANPOINT((10.,10.,10.));\n#9=IFCAXIS2PLACEMENT3D(#8,$,$);\n\
             #10=IFCBLOCK(#9,1.,2.,3.);\n\
             #11=IFCBOOLEANRESULT(.DIFFERENCE.,#3,#7);\n\
             #12=IFCBOOLEANRESULT(.INTERSECTION.,#3,#7);\n\
             #13=IFCBOOLEANRESULT(.UNION.,#11,#10);\n\
             #14=IFCCSGSOLID(#13);",
        );
        let sphere = tessellate_item(&f, 3).unwrap();
        let d = tessellate_item(&f, 11).unwrap();
        let i = tessellate_item(&f, 12).unwrap();
        let tree = tessellate_item(&f, 14).unwrap();
        for m in [&d, &i, &tree] {
            assert_closed(m);
        }
        let vs = sphere.signed_volume();
        assert!(
            (d.signed_volume() + i.signed_volume() - vs).abs() < 1e-9 * vs,
            "{} + {} != {vs}",
            d.signed_volume(),
            i.signed_volume()
        );
        assert!(i.signed_volume() > 0.9 * core::f64::consts::PI * 6.0);
        assert!(
            (tree.signed_volume() - (d.signed_volume() + 6.0)).abs() < 1e-9 * vs,
            "{}",
            tree.signed_volume()
        );
    }

    #[test]
    fn boolean_with_closed_polygonal_face_set_operands() {
        // Two closed IfcPolygonalFaceSet unit cubes offset by 0.5 in x:
        // tessellated operands carve like any other solid.
        let cube = |id: u64, pts: u64, x0: f64| {
            let faces: Vec<String> = [
                [1, 4, 3, 2],
                [5, 6, 7, 8],
                [1, 2, 6, 5],
                [2, 3, 7, 6],
                [3, 4, 8, 7],
                [4, 1, 5, 8],
            ]
            .iter()
            .enumerate()
            .map(|(k, f)| {
                format!(
                    "#{}=IFCINDEXEDPOLYGONALFACE(({},{},{},{}));\n",
                    pts + 1 + k as u64,
                    f[0],
                    f[1],
                    f[2],
                    f[3]
                )
            })
            .collect();
            format!(
                "#{pts}=IFCCARTESIANPOINTLIST3D((({x0},0.,0.),({x1},0.,0.),({x1},1.,0.),({x0},1.,0.),\
                 ({x0},0.,1.),({x1},0.,1.),({x1},1.,1.),({x0},1.,1.)));\n{}\
                 #{id}=IFCPOLYGONALFACESET(#{pts},.T.,(#{a},#{b},#{c},#{d},#{e},#{g}),$);\n",
                faces.concat(),
                x1 = x0 + 1.0,
                a = pts + 1,
                b = pts + 2,
                c = pts + 3,
                d = pts + 4,
                e = pts + 5,
                g = pts + 6,
            )
        };
        let src = format!(
            "{}{}#50=IFCBOOLEANRESULT(.DIFFERENCE.,#10,#30);\n\
             #51=IFCBOOLEANRESULT(.INTERSECTION.,#10,#30);\n\
             #52=IFCBOOLEANRESULT(.UNION.,#10,#30);",
            cube(10, 20, 0.0),
            cube(30, 40, 0.5)
        );
        let f = parse(&src);
        let a = tessellate_item(&f, 10).unwrap();
        assert!((a.signed_volume() - 1.0).abs() < 1e-12);
        for (id, want) in [(50u64, 0.5), (51, 0.5), (52, 1.5)] {
            let m = tessellate_item(&f, id).unwrap();
            assert_closed(&m);
            assert!(
                (m.signed_volume() - want).abs() < 1e-9,
                "#{id}: {}",
                m.signed_volume()
            );
        }
    }

    #[test]
    fn intersection_with_polygonal_bounded_halfspace_keeps_footprint() {
        // A 4×4×2 box ∩ (half-space below z = 1, restricted to a concave
        // L footprint of area 3): the L prism of height 1, watertight.
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,4.,4.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,2.);\n\
             #4=IFCCARTESIANPOINT((0.,0.,1.));\n#5=IFCAXIS2PLACEMENT3D(#4,$,$);\n\
             #6=IFCPLANE(#5);\n\
             #7=IFCCARTESIANPOINT((0.,0.,0.));\n#8=IFCAXIS2PLACEMENT3D(#7,$,$);\n\
             #10=IFCCARTESIANPOINT((0.,0.));\n#11=IFCCARTESIANPOINT((2.,0.));\n\
             #12=IFCCARTESIANPOINT((2.,1.));\n#13=IFCCARTESIANPOINT((1.,1.));\n\
             #14=IFCCARTESIANPOINT((1.,2.));\n#15=IFCCARTESIANPOINT((0.,2.));\n\
             #16=IFCPOLYLINE((#10,#11,#12,#13,#14,#15,#10));\n\
             #17=IFCPOLYGONALBOUNDEDHALFSPACE(#6,.T.,#8,#16);\n\
             #18=IFCBOOLEANRESULT(.INTERSECTION.,#3,#17);\n\
             #19=IFCBOOLEANRESULT(.DIFFERENCE.,#3,#17);",
        );
        let i = tessellate_item(&f, 18).unwrap();
        assert_closed(&i);
        assert!(
            (i.signed_volume() - 3.0).abs() < 1e-9,
            "{}",
            i.signed_volume()
        );
        assert_bbox(&i, [0.0, 0.0, 0.0], [2.0, 2.0, 1.0]);
        let d = tessellate_item(&f, 19).unwrap();
        assert_closed(&d);
        assert!(
            (d.signed_volume() - 29.0).abs() < 1e-9,
            "{}",
            d.signed_volume()
        );
    }

    #[test]
    fn curved_half_spaces_carve_cylinders_and_spheres() {
        // A 4×4×2 box (z ∈ [0, 2]) against half-spaces on curved bases:
        // a cylinder r = 1 on the z axis (AgreementFlag TRUE = the
        // inside, the negative side of the outward surface normal), the
        // same cylinder's outside (FALSE), a sphere r = 1 at the box
        // centre, and a boxed half-space limiting the cylinder to the
        // [0, 2]³ octant. Volumes follow the 48-gon disk / the
        // tessellated sphere exactly; every result is watertight.
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,4.,4.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,2.);\n\
             #4=IFCCARTESIANPOINT((0.,0.,0.));\n#5=IFCAXIS2PLACEMENT3D(#4,$,$);\n\
             #6=IFCCYLINDRICALSURFACE(#5,1.);\n\
             #7=IFCHALFSPACESOLID(#6,.T.);\n#8=IFCHALFSPACESOLID(#6,.F.);\n\
             #10=IFCBOOLEANRESULT(.DIFFERENCE.,#3,#7);\n\
             #11=IFCBOOLEANRESULT(.DIFFERENCE.,#3,#8);\n\
             #12=IFCBOOLEANRESULT(.INTERSECTION.,#3,#7);\n\
             #20=IFCCARTESIANPOINT((0.,0.,1.));\n#21=IFCAXIS2PLACEMENT3D(#20,$,$);\n\
             #22=IFCSPHERICALSURFACE(#21,1.);\n#23=IFCHALFSPACESOLID(#22,.T.);\n\
             #24=IFCBOOLEANRESULT(.DIFFERENCE.,#3,#23);\n\
             #30=IFCBOUNDINGBOX(#4,2.,2.,2.);\n\
             #31=IFCBOXEDHALFSPACE(#6,.T.,#30);\n\
             #32=IFCBOOLEANRESULT(.DIFFERENCE.,#3,#31);",
        );
        let disk = disk_polygon_area(1.0) * 2.0;
        let cases = [
            (10u64, 32.0 - disk),
            (11, disk),
            (12, disk),
            (24, 32.0 - sphere_mesh(1.0).signed_volume()),
            (32, 32.0 - disk / 4.0),
        ];
        for (id, want) in cases {
            let m = tessellate_item(&f, id).unwrap();
            assert_closed(&m);
            assert!(
                (m.signed_volume() - want).abs() < 1e-9,
                "#{id}: {} != {want}",
                m.signed_volume()
            );
        }
        let m = tessellate_item(&f, 11).unwrap();
        assert!(m.positions.iter().all(|p| p[0].hypot(p[1]) <= 1.0 + 1e-9));
    }

    #[test]
    fn toroidal_half_space_carves_the_tube() {
        // A 10×10×2 slab centred on the origin (z ∈ [−1, 1]) against a
        // half-space whose base is a torus (R = 3, r = 0.5) in the slab's
        // mid-plane: AgreementFlag TRUE is the inside of the tube (the
        // negative side of the outward surface normal), FALSE everything
        // else. The tube lies wholly inside the slab, so the volumes
        // follow the tessellated torus exactly and partition the slab.
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,10.,10.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #40=IFCCARTESIANPOINT((0.,0.,-1.));\n#41=IFCAXIS2PLACEMENT3D(#40,$,$);\n\
             #3=IFCEXTRUDEDAREASOLID(#1,#41,#2,2.);\n\
             #4=IFCCARTESIANPOINT((0.,0.,0.));\n#5=IFCAXIS2PLACEMENT3D(#4,$,$);\n\
             #6=IFCTOROIDALSURFACE(#5,3.,0.5);\n\
             #7=IFCHALFSPACESOLID(#6,.T.);\n#8=IFCHALFSPACESOLID(#6,.F.);\n\
             #10=IFCBOOLEANRESULT(.DIFFERENCE.,#3,#7);\n\
             #11=IFCBOOLEANRESULT(.DIFFERENCE.,#3,#8);\n\
             #12=IFCBOOLEANRESULT(.INTERSECTION.,#3,#7);\n\
             #20=IFCCARTESIANPOINT((0.,0.,1.));\n#21=IFCAXIS2PLACEMENT3D(#20,$,$);\n\
             #22=IFCTOROIDALSURFACE(#21,3.,0.5);\n#23=IFCHALFSPACESOLID(#22,.T.);\n\
             #24=IFCBOOLEANCLIPPINGRESULT(.DIFFERENCE.,#3,#23);",
        );
        let tube = torus_mesh(3.0, 0.5);
        assert_closed(&tube);
        let tube_vol = tube.signed_volume();
        // Pappus: 2π²Rr² up to the chord error of the 48-gons.
        let exact = 2.0 * core::f64::consts::PI.powi(2) * 3.0 * 0.25;
        assert!(tube_vol < exact && (exact - tube_vol) / exact < 1e-2);
        for (id, want) in [(10u64, 200.0 - tube_vol), (11, tube_vol), (12, tube_vol)] {
            let m = tessellate_item(&f, id).unwrap();
            assert_closed(&m);
            assert!(
                (m.signed_volume() - want).abs() < 1e-6,
                "#{id}: {} != {want}",
                m.signed_volume()
            );
        }
        // A tube centred on the slab's top face: half of it is carved
        // out as an open groove.
        let m = tessellate_item(&f, 24).unwrap();
        assert_closed(&m);
        assert!(
            (m.signed_volume() - (200.0 - 0.5 * tube_vol)).abs() < 1e-6,
            "{}",
            m.signed_volume()
        );
    }

    #[test]
    fn swept_disk_polygonal_fillets_the_corner() {
        // An L-shaped polyline (10 along x, then 10 along y) swept by a
        // disk r = 1 with FilletRadius 3: the corner becomes a quarter
        // arc, so the volume is the disk × (7 + arc polyline + 7)
        // exactly (mitred sweep of a centred profile), and the sharp
        // outer corner region is empty.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n#2=IFCCARTESIANPOINT((10.,0.,0.));\n\
             #3=IFCCARTESIANPOINT((10.,10.,0.));\n#4=IFCPOLYLINE((#1,#2,#3));\n\
             #5=IFCSWEPTDISKSOLIDPOLYGONAL(#4,1.,$,$,$,3.);\n\
             #6=IFCSWEPTDISKSOLIDPOLYGONAL(#4,1.,$,$,$,$);",
        );
        let m = tessellate_item(&f, 5).unwrap();
        assert_closed(&m);
        let k = 12.0; // quarter turn at 48 segments per turn
        let arc = k * 2.0 * 3.0 * (core::f64::consts::FRAC_PI_4 / k).sin();
        let want = disk_polygon_area(1.0) * (14.0 + arc);
        assert!(
            (m.signed_volume() - want).abs() < 1e-9,
            "{} != {want}",
            m.signed_volume()
        );
        let sharp = m
            .positions
            .iter()
            .map(|p| p[0] - p[1])
            .fold(f64::NEG_INFINITY, f64::max);
        assert!(sharp < 9.7, "{sharp}");
        // Without a fillet the mitred corner reaches x − y = 12.
        let m = tessellate_item(&f, 6).unwrap();
        let sharp = m
            .positions
            .iter()
            .map(|p| p[0] - p[1])
            .fold(f64::NEG_INFINITY, f64::max);
        assert!((sharp - 12.0).abs() < 1e-9, "{sharp}");
    }

    #[test]
    fn boolean_intersection_is_unsupported() {
        let f = parse(
            "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(0.,1.,0.)));\n\
             #2=IFCTRIANGULATEDFACESET(#1,$,.T.,((1,2,3)),$);\n\
             #3=IFCBOOLEANRESULT(.INTERSECTION.,#2,#2);",
        );
        assert_eq!(
            tessellate_item(&f, 3).unwrap_err(),
            GeometryError::Unsupported("IFCBOOLEANRESULT(.INTERSECTION.)".to_string())
        );
    }

    #[test]
    fn boolean_cyclic_operand_chain_is_bounded() {
        // A self-referential first operand must terminate at the depth
        // cap instead of recursing without end.
        let f = parse(
            "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(0.,1.,0.)));\n\
             #2=IFCTRIANGULATEDFACESET(#1,$,.T.,((1,2,3)),$);\n\
             #3=IFCBOOLEANRESULT(.DIFFERENCE.,#3,#2);",
        );
        assert_eq!(
            tessellate_item(&f, 3).unwrap_err(),
            GeometryError::Unsupported("IFCBOOLEANRESULT".to_string())
        );
    }

    #[test]
    fn boolean_union_via_shape_representation() {
        // A CSG body representation carrying a boolean result flows
        // through the representation walk.
        let f = parse(
            "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(0.,1.,0.)));\n\
             #2=IFCTRIANGULATEDFACESET(#1,$,.T.,((1,2,3)),$);\n\
             #3=IFCBOOLEANRESULT(.UNION.,#2,#2);\n\
             #4=IFCSHAPEREPRESENTATION(#8,'Body','CSG',(#3));",
        );
        let m = mesh_from_shape_representation(&f, 4).unwrap();
        assert_eq!(m.triangle_count(), 2);
    }

    /// Area of the inscribed CIRCLE_SEGMENTS-gon of a radius-`r`
    /// circle: (n/2)·r²·sin(2π/n).
    fn disk_polygon_area(r: f64) -> f64 {
        24.0 * r * r * (core::f64::consts::PI / 24.0).sin()
    }

    #[test]
    fn swept_disk_straight_pipe_exact_volume() {
        // A solid rod: disk radius 1 swept along a straight 5-unit
        // polyline directrix → a 48-gon prism, volume A₄₈·5.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCCARTESIANPOINT((0.,0.,5.));\n\
             #3=IFCPOLYLINE((#1,#2));\n\
             #4=IFCSWEPTDISKSOLID(#3,1.,$,$,$);",
        );
        let m = tessellate_item(&f, 4).unwrap();
        assert_closed(&m);
        let want = disk_polygon_area(1.0) * 5.0;
        assert!(
            (m.signed_volume() - want).abs() < 1e-9,
            "{} != {want}",
            m.signed_volume()
        );
        // Every wall vertex is at distance 1 from the axis.
        for p in &m.positions {
            let d = (p[0] * p[0] + p[1] * p[1]).sqrt();
            assert!((d - 1.0).abs() < 1e-9, "{p:?}");
        }
    }

    #[test]
    fn swept_disk_hollow_pipe_annular_volume() {
        // InnerRadius present → a hollow pipe with annular caps:
        // volume (A₄₈(R) − A₄₈(r))·L, wall vertices on both radii.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCCARTESIANPOINT((0.,0.,5.));\n\
             #3=IFCPOLYLINE((#1,#2));\n\
             #4=IFCSWEPTDISKSOLID(#3,1.,0.6,$,$);",
        );
        let m = tessellate_item(&f, 4).unwrap();
        assert_closed(&m);
        let want = (disk_polygon_area(1.0) - disk_polygon_area(0.6)) * 5.0;
        assert!(
            (m.signed_volume() - want).abs() < 1e-9,
            "{} != {want}",
            m.signed_volume()
        );
        for p in &m.positions {
            let d = (p[0] * p[0] + p[1] * p[1]).sqrt();
            assert!((d - 1.0).abs() < 1e-9 || (d - 0.6).abs() < 1e-9, "{p:?}");
        }
    }

    #[test]
    fn swept_disk_circle_directrix_wraps_torus() {
        // A full IfcCircle directrix (R = 5 about the world Z axis)
        // wraps closed — no end caps — into a torus of volume
        // ≈ 2π²·R·r² (within tessellation shrinkage).
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #3=IFCCIRCLE(#2,5.);\n\
             #4=IFCSWEPTDISKSOLID(#3,1.,$,$,$);",
        );
        let m = tessellate_item(&f, 4).unwrap();
        assert_closed(&m);
        let analytic = 2.0 * core::f64::consts::PI.powi(2) * 5.0;
        let v = m.signed_volume();
        assert!(v > 0.0 && (v - analytic).abs() < 0.02 * analytic, "{v}");
        // Torus membership: every ring lies on a mitre plane between
        // two 48-gon path chords, so the distance from the R = 5
        // circle is between r and r/cos(π/48) (the mitre stretch).
        let stretch = 1.0 / (core::f64::consts::PI / 48.0).cos();
        for p in &m.positions {
            let ring = (((p[0] * p[0] + p[1] * p[1]).sqrt() - 5.0).powi(2) + p[2] * p[2]).sqrt();
            assert!(
                ring >= 1.0 - 1e-9 && ring <= stretch + 1e-9,
                "{p:?} ring {ring}"
            );
        }
    }

    #[test]
    fn swept_disk_three_point_arc_directrix() {
        // The digest's hollow-pipe example: a 3-D IfcArcIndex directrix
        // through (0,0,0)–(500,0,300)–(1000,0,0), outer 50 / inner 45.
        // The circumcircle has centre (500,0,−800/3), radius √321111.…
        // and the swept volume is annulus-area × arc-length (Pappus)
        // within tessellation tolerance.
        let f = parse(
            "#10=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(500.,0.,300.),(1000.,0.,0.)));\n\
             #11=IFCINDEXEDPOLYCURVE(#10,(IFCARCINDEX((1,2,3))),$);\n\
             #20=IFCSWEPTDISKSOLID(#11,50.,45.,$,$);",
        );
        let m = tessellate_item(&f, 20).unwrap();
        assert_closed(&m);
        // Circumcircle of the three points (exact): centre z0 solves
        // 500² + z0² = (300 − z0)² → z0 = −800/3.
        let z0 = -800.0 / 3.0;
        let rc = (500.0f64.powi(2) + z0 * z0).sqrt();
        let half_angle = (500.0 / (-z0)).atan();
        let arc_len = rc * 2.0 * half_angle;
        let analytic = core::f64::consts::PI * (50.0f64.powi(2) - 45.0f64.powi(2)) * arc_len;
        let v = m.signed_volume();
        assert!(
            v > 0.0 && (v - analytic).abs() < 0.02 * analytic,
            "{v} vs {analytic}"
        );
    }

    #[test]
    fn swept_disk_trimmed_conic_params_quarter() {
        // StartParam/EndParam on a full-circle directrix trim the sweep
        // to the parameter range (conic angle): a quarter of the R = 10
        // ring, end-capped, volume ≈ A(r)·(π/2·10).
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #3=IFCCIRCLE(#2,10.);\n\
             #4=IFCSWEPTDISKSOLID(#3,1.,$,0.,1.5707963267948966);",
        );
        let m = tessellate_item(&f, 4).unwrap();
        assert_closed(&m);
        let analytic = core::f64::consts::PI * (core::f64::consts::PI / 2.0) * 10.0;
        let v = m.signed_volume();
        assert!(
            v > 0.0 && (v - analytic).abs() < 0.02 * analytic,
            "{v} vs {analytic}"
        );
        // The sweep stays in the first quadrant (x, y ≥ −r).
        assert!(
            m.positions
                .iter()
                .all(|p| p[0] >= -1.0 - 1e-9 && p[1] >= -1.0 - 1e-9)
        );
    }

    #[test]
    fn swept_disk_polygonal_mitres_corner_exactly() {
        // IfcSweptDiskSolidPolygonal: a right-angle polyline directrix.
        // The corner ring is the exact cylinder∩mitre-plane ellipse
        // (the transported ring stretched by 1/cos(45°) in the bend
        // plane), so each leg is an obliquely-cut prism through the
        // corner point and the volume is EXACTLY area × total length.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCCARTESIANPOINT((5.,0.,0.));\n\
             #3=IFCCARTESIANPOINT((5.,5.,0.));\n\
             #4=IFCPOLYLINE((#1,#2,#3));\n\
             #5=IFCSWEPTDISKSOLIDPOLYGONAL(#4,0.5,$,$,$,$);",
        );
        let m = tessellate_item(&f, 5).unwrap();
        assert_closed(&m);
        let want = disk_polygon_area(0.5) * 10.0;
        assert!(
            (m.signed_volume() - want).abs() < 1e-9,
            "{} != {want}",
            m.signed_volume()
        );
    }

    #[test]
    fn sectioned_solid_constant_section_box() {
        // Two identical 2×1 rectangles at stations 0 and 10 along a
        // straight x-axis directrix: a 10×2×1 box. Level convention:
        // profile x → lateral (ẑ × x̂ = ŷ), profile y → global z.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCCARTESIANPOINT((10.,0.,0.));\n\
             #3=IFCPOLYLINE((#1,#2));\n\
             #4=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,2.,1.);\n\
             #10=IFCPOINTBYDISTANCEEXPRESSION(IFCNONNEGATIVELENGTHMEASURE(0.),$,$,$,#3);\n\
             #11=IFCAXIS2PLACEMENTLINEAR(#10,$,$);\n\
             #12=IFCPOINTBYDISTANCEEXPRESSION(IFCNONNEGATIVELENGTHMEASURE(10.),$,$,$,#3);\n\
             #13=IFCAXIS2PLACEMENTLINEAR(#12,$,$);\n\
             #20=IFCSECTIONEDSOLIDHORIZONTAL(#3,(#4,#4),(#11,#13));",
        );
        let m = tessellate_item(&f, 20).unwrap();
        assert_closed(&m);
        assert!(
            (m.signed_volume() - 20.0).abs() < 1e-9,
            "{}",
            m.signed_volume()
        );
        // Level sections: the profile height lands on global z.
        assert!(
            m.positions
                .iter()
                .all(|p| p[2].abs() <= 0.5 + 1e-9 && p[1].abs() <= 1.0 + 1e-9)
        );
    }

    #[test]
    fn sectioned_surface_lofts_open_profiles_into_a_sheet() {
        // A V-shaped open profile at stations 0 and 10 of a straight
        // x-axis directrix: two 10 × √2 strips (area 20√2), level
        // (profile x → ŷ, profile y → ẑ). With explicit placement axes
        // (Axis = tangent, RefDirection = ẑ) the section tilts: x → ẑ,
        // y → −ŷ.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCCARTESIANPOINT((10.,0.,0.));\n\
             #3=IFCPOLYLINE((#1,#2));\n\
             #4=IFCCARTESIANPOINT((-1.,0.));\n#5=IFCCARTESIANPOINT((0.,1.));\n\
             #6=IFCCARTESIANPOINT((1.,0.));\n#7=IFCPOLYLINE((#4,#5,#6));\n\
             #8=IFCARBITRARYOPENPROFILEDEF(.CURVE.,$,#7);\n\
             #10=IFCPOINTBYDISTANCEEXPRESSION(IFCNONNEGATIVELENGTHMEASURE(0.),$,$,$,#3);\n\
             #11=IFCAXIS2PLACEMENTLINEAR(#10,$,$);\n\
             #12=IFCPOINTBYDISTANCEEXPRESSION(IFCNONNEGATIVELENGTHMEASURE(10.),$,$,$,#3);\n\
             #13=IFCAXIS2PLACEMENTLINEAR(#12,$,$);\n\
             #20=IFCSECTIONEDSURFACE(#3,(#11,#13),(#8,#8));\n\
             #30=IFCDIRECTION((1.,0.,0.));\n#31=IFCDIRECTION((0.,0.,1.));\n\
             #32=IFCAXIS2PLACEMENTLINEAR(#10,#30,#31);\n\
             #33=IFCAXIS2PLACEMENTLINEAR(#12,#30,#31);\n\
             #34=IFCSECTIONEDSURFACE(#3,(#32,#33),(#8,#8));\n\
             #40=IFCPOINTBYDISTANCEEXPRESSION(IFCNONNEGATIVELENGTHMEASURE(10.),1.,$,$,#3);\n\
             #41=IFCAXIS2PLACEMENTLINEAR(#40,$,$);\n\
             #42=IFCSECTIONEDSURFACE(#3,(#11,#41),(#8,#8));",
        );
        let m = tessellate_item(&f, 20).unwrap();
        assert_eq!(m.triangle_count(), 4);
        let want = 20.0 * 2f64.sqrt();
        assert!((mesh_area(&m) - want).abs() < 1e-9, "{}", mesh_area(&m));
        assert_bbox(&m, [0.0, -1.0, 0.0], [10.0, 1.0, 1.0]);
        let m = tessellate_item(&f, 34).unwrap();
        assert!((mesh_area(&m) - want).abs() < 1e-9, "{}", mesh_area(&m));
        assert_bbox(&m, [0.0, -1.0, -1.0], [10.0, 0.0, 1.0]);
        // NoOffsets: a lateral offset is refused.
        assert_eq!(
            tessellate_item(&f, 42).unwrap_err(),
            GeometryError::BadProfile
        );
    }

    #[test]
    fn sectioned_solid_honours_explicit_station_axes() {
        // The same box as the constant-section case, but the
        // placements author Axis = tangent and RefDirection = ẑ: the
        // 2×1 rectangle stands with its x along z and y along −y.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCCARTESIANPOINT((10.,0.,0.));\n\
             #3=IFCPOLYLINE((#1,#2));\n\
             #4=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,2.,1.);\n\
             #10=IFCPOINTBYDISTANCEEXPRESSION(IFCNONNEGATIVELENGTHMEASURE(0.),$,$,$,#3);\n\
             #30=IFCDIRECTION((1.,0.,0.));\n#31=IFCDIRECTION((0.,0.,1.));\n\
             #11=IFCAXIS2PLACEMENTLINEAR(#10,#30,#31);\n\
             #12=IFCPOINTBYDISTANCEEXPRESSION(IFCNONNEGATIVELENGTHMEASURE(10.),$,$,$,#3);\n\
             #13=IFCAXIS2PLACEMENTLINEAR(#12,#30,#31);\n\
             #20=IFCSECTIONEDSOLIDHORIZONTAL(#3,(#4,#4),(#11,#13));",
        );
        let m = tessellate_item(&f, 20).unwrap();
        assert_closed(&m);
        assert!(
            (m.signed_volume().abs() - 20.0).abs() < 1e-9,
            "{}",
            m.signed_volume()
        );
        assert_bbox(&m, [0.0, -0.5, -1.0], [10.0, 0.5, 1.0]);
    }

    #[test]
    fn triangulated_irregular_network_is_a_face_set() {
        // IfcTriangulatedIrregularNetwork adds a Flags list after
        // PnIndex; the triangles read like any triangulated face set.
        let f = parse(
            "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(1.,1.,0.5),(0.,1.,0.5)));\n\
             #2=IFCTRIANGULATEDIRREGULARNETWORK(#1,$,.F.,((1,2,3),(1,3,4)),$,(0,0));",
        );
        let m = tessellate_item(&f, 2).unwrap();
        assert_eq!(m.triangle_count(), 2);
        assert_eq!(m.vertex_count(), 4);
        assert_eq!(m.triangles[1], [0, 2, 3]);
    }

    #[test]
    fn sectioned_solid_tapered_sections() {
        // A 2×1 rectangle tapering to 4×1 over 10 units: the ruled
        // loft's volume is ∫ width(t)·1 dt = (2+4)/2 · 10 = 30.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCCARTESIANPOINT((10.,0.,0.));\n\
             #3=IFCPOLYLINE((#1,#2));\n\
             #4=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,2.,1.);\n\
             #5=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,4.,1.);\n\
             #10=IFCPOINTBYDISTANCEEXPRESSION(IFCNONNEGATIVELENGTHMEASURE(0.),$,$,$,#3);\n\
             #11=IFCAXIS2PLACEMENTLINEAR(#10,$,$);\n\
             #12=IFCPOINTBYDISTANCEEXPRESSION(IFCNONNEGATIVELENGTHMEASURE(10.),$,$,$,#3);\n\
             #13=IFCAXIS2PLACEMENTLINEAR(#12,$,$);\n\
             #20=IFCSECTIONEDSOLIDHORIZONTAL(#3,(#4,#5),(#11,#13));",
        );
        let m = tessellate_item(&f, 20).unwrap();
        assert_closed(&m);
        assert!(
            (m.signed_volume() - 30.0).abs() < 1e-9,
            "{}",
            m.signed_volume()
        );
    }

    #[test]
    fn sectioned_solid_follows_curved_directrix_level() {
        // A constant 2×1 section along a quarter-circle directrix
        // (R = 10 in the XY plane): sub-stations are inserted at every
        // directrix vertex, so the solid follows the curve; sections
        // stay LEVEL (all z within the profile height) and the volume
        // is area × path length within tessellation tolerance.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCAXIS2PLACEMENT3D(#1,$,$);\n\
             #3=IFCCIRCLE(#2,10.);\n\
             #4=IFCTRIMMEDCURVE(#3,(IFCPARAMETERVALUE(0.)),(IFCPARAMETERVALUE(1.5707963267948966)),.T.,.PARAMETER.);\n\
             #5=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,2.,1.);\n\
             #10=IFCPOINTBYDISTANCEEXPRESSION(IFCNONNEGATIVELENGTHMEASURE(0.),$,$,$,#4);\n\
             #11=IFCAXIS2PLACEMENTLINEAR(#10,$,$);\n\
             #12=IFCPOINTBYDISTANCEEXPRESSION(IFCNONNEGATIVELENGTHMEASURE(15.707963267948966),$,$,$,#4);\n\
             #13=IFCAXIS2PLACEMENTLINEAR(#12,$,$);\n\
             #20=IFCSECTIONEDSOLIDHORIZONTAL(#4,(#5,#5),(#11,#13));",
        );
        let m = tessellate_item(&f, 20).unwrap();
        assert_closed(&m);
        // Polyline arc length of the 12-segment quarter circle.
        let chord = 2.0 * 10.0 * (core::f64::consts::PI / 48.0).sin();
        let path_len = 12.0 * chord;
        let v = m.signed_volume();
        assert!(
            v > 0.0 && (v - 2.0 * path_len).abs() < 0.01 * 2.0 * path_len,
            "{v} vs {}",
            2.0 * path_len
        );
        // Level sections: profile height stays on global z.
        assert!(m.positions.iter().all(|p| p[2].abs() <= 0.5 + 1e-9));
        // The solid actually follows the curve into the y > 5 region.
        assert!(m.positions.iter().any(|p| p[1] > 5.0));
    }

    #[test]
    fn sectioned_solid_lateral_vertical_offsets() {
        // OffsetLateral / OffsetVertical displace a station's section
        // from the directrix: both ends shifted +1 lateral (ŷ) and
        // +2 vertical → the whole box rides offset but keeps volume.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCCARTESIANPOINT((10.,0.,0.));\n\
             #3=IFCPOLYLINE((#1,#2));\n\
             #4=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,2.,1.);\n\
             #10=IFCPOINTBYDISTANCEEXPRESSION(IFCNONNEGATIVELENGTHMEASURE(0.),1.,2.,$,#3);\n\
             #11=IFCAXIS2PLACEMENTLINEAR(#10,$,$);\n\
             #12=IFCPOINTBYDISTANCEEXPRESSION(IFCNONNEGATIVELENGTHMEASURE(10.),1.,2.,$,#3);\n\
             #13=IFCAXIS2PLACEMENTLINEAR(#12,$,$);\n\
             #20=IFCSECTIONEDSOLIDHORIZONTAL(#3,(#4,#4),(#11,#13));",
        );
        let m = tessellate_item(&f, 20).unwrap();
        assert_closed(&m);
        assert!(
            (m.signed_volume() - 20.0).abs() < 1e-9,
            "{}",
            m.signed_volume()
        );
        let ymin = m.positions.iter().map(|p| p[1]).fold(f64::MAX, f64::min);
        let zmin = m.positions.iter().map(|p| p[2]).fold(f64::MAX, f64::min);
        assert!((ymin - 0.0).abs() < 1e-9 && (zmin - 1.5).abs() < 1e-9);
    }

    #[test]
    fn clipped_swept_disk_first_operand() {
        // An IfcSweptDiskSolid as the FIRST operand of a clipping
        // (accepted per the digest despite the schema's DISC/DISK WHERE
        // typo): the straight rod is halved by the z = 2.5 plane.
        let f = parse(
            "#1=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #2=IFCCARTESIANPOINT((0.,0.,5.));\n\
             #3=IFCPOLYLINE((#1,#2));\n\
             #4=IFCSWEPTDISKSOLID(#3,1.,$,$,$);\n\
             #5=IFCCARTESIANPOINT((0.,0.,2.5));\n\
             #6=IFCAXIS2PLACEMENT3D(#5,$,$);\n\
             #7=IFCPLANE(#6);\n\
             #8=IFCHALFSPACESOLID(#7,.F.);\n\
             #9=IFCBOOLEANCLIPPINGRESULT(.DIFFERENCE.,#4,#8);",
        );
        let m = tessellate_item(&f, 9).unwrap();
        assert_closed(&m);
        let want = disk_polygon_area(1.0) * 2.5;
        assert!(
            (m.signed_volume() - want).abs() < 1e-9,
            "{} != {want}",
            m.signed_volume()
        );
        assert!(m.positions.iter().all(|p| p[2] <= 2.5 + 1e-9));
    }

    #[test]
    fn revolved_circle_profile_makes_torus() {
        // A radius-1 circle profile centred at x = 5, revolved a full
        // turn about the Y axis through the origin → a torus: every
        // vertex is 1 away from the circle of radius 5 about the Y axis.
        let f = parse(
            "#1=IFCCARTESIANPOINT((5.,0.));\n\
             #2=IFCAXIS2PLACEMENT2D(#1,$);\n\
             #3=IFCCIRCLEPROFILEDEF(.AREA.,$,#2,1.);\n\
             #4=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #5=IFCDIRECTION((0.,1.,0.));\n\
             #6=IFCAXIS1PLACEMENT(#4,#5);\n\
             #7=IFCREVOLVEDAREASOLID(#3,$,#6,6.283185307179586);",
        );
        let m = tessellate_item(&f, 7).unwrap();
        // 48 rings of 48 points, wrapped closed (no end caps).
        assert_eq!(m.vertex_count(), 48 * 48);
        assert_eq!(m.triangle_count(), 48 * 48 * 2);
        for p in &m.positions {
            // Distance from the Y axis in the XZ plane, paired with the
            // Y offset: (r - 5)² + y² = 1².
            let r = (p[0] * p[0] + p[2] * p[2]).sqrt();
            let d = ((r - 5.0).powi(2) + p[1] * p[1]).sqrt();
            assert!((d - 1.0).abs() < 1e-9, "vertex {p:?} off the torus");
        }
    }

    #[test]
    fn extruded_via_product_shape_walk() {
        // The full product → shape → extruded-solid path the registry
        // decoder takes for a swept-solid body.
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,2.,2.);\n\
             #2=IFCDIRECTION((0.,0.,1.));\n\
             #3=IFCEXTRUDEDAREASOLID(#1,$,#2,5.);\n\
             #4=IFCSHAPEREPRESENTATION(#8,'Body','SweptSolid',(#3));\n\
             #5=IFCPRODUCTDEFINITIONSHAPE($,$,(#4));",
        );
        let m = mesh_from_product_shape(&f, 5).unwrap();
        assert_eq!(m.vertex_count(), 8);
        assert_eq!(m.triangle_count(), 12);
    }

    #[test]
    fn merged_meshes_offset_indices() {
        let mut dst = TriMesh {
            positions: vec![[0.0; 3], [1.0; 3]],
            triangles: vec![[0, 1, 0]],
        };
        let src = TriMesh {
            positions: vec![[2.0; 3], [3.0; 3]],
            triangles: vec![[0, 1, 0]],
        };
        append_mesh(&mut dst, src);
        assert_eq!(dst.vertex_count(), 4);
        assert_eq!(dst.triangles, vec![[0, 1, 0], [2, 3, 2]]);
    }

    // --- IfcMappedItem ------------------------------------------------

    /// A source representation map (origin at the world origin) containing
    /// one triangulated body, instanced by an identity 3-D operator,
    /// reproduces the body unchanged.
    #[test]
    fn mapped_item_identity_operator_reproduces_source() {
        let f = parse(
            "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(0.,1.,0.)));\n\
             #2=IFCTRIANGULATEDFACESET(#1,$,.T.,((1,2,3)),$);\n\
             #3=IFCSHAPEREPRESENTATION(#8,'Body','Tessellation',(#2));\n\
             #10=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #11=IFCAXIS2PLACEMENT3D(#10,$,$);\n\
             #12=IFCREPRESENTATIONMAP(#11,#3);\n\
             #20=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #21=IFCCARTESIANTRANSFORMATIONOPERATOR3D($,$,#20,$,$);\n\
             #22=IFCMAPPEDITEM(#12,#21);",
        );
        let m = tessellate_item(&f, 22).unwrap();
        assert_eq!(m.vertex_count(), 3);
        assert_eq!(m.triangle_count(), 1);
        approx(m.positions[0], [0.0, 0.0, 0.0]);
        approx(m.positions[1], [1.0, 0.0, 0.0]);
        approx(m.positions[2], [0.0, 1.0, 0.0]);
    }

    /// The target operator's `LocalOrigin` translates the whole instance.
    #[test]
    fn mapped_item_operator_translation() {
        let f = parse(
            "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(0.,1.,0.)));\n\
             #2=IFCTRIANGULATEDFACESET(#1,$,.T.,((1,2,3)),$);\n\
             #3=IFCSHAPEREPRESENTATION(#8,'Body','Tessellation',(#2));\n\
             #11=IFCAXIS2PLACEMENT3D(#10,$,$);\n\
             #10=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #12=IFCREPRESENTATIONMAP(#11,#3);\n\
             #20=IFCCARTESIANPOINT((10.,20.,30.));\n\
             #21=IFCCARTESIANTRANSFORMATIONOPERATOR3D($,$,#20,$,$);\n\
             #22=IFCMAPPEDITEM(#12,#21);",
        );
        let m = tessellate_item(&f, 22).unwrap();
        approx(m.positions[0], [10.0, 20.0, 30.0]);
        approx(m.positions[1], [11.0, 20.0, 30.0]);
        approx(m.positions[2], [10.0, 21.0, 30.0]);
    }

    /// A uniform `Scale` on the operator scales the instanced geometry.
    #[test]
    fn mapped_item_uniform_scale() {
        let f = parse(
            "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(2.,0.,0.),(0.,2.,0.)));\n\
             #2=IFCTRIANGULATEDFACESET(#1,$,.T.,((1,2,3)),$);\n\
             #3=IFCSHAPEREPRESENTATION(#8,'Body','Tessellation',(#2));\n\
             #10=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #11=IFCAXIS2PLACEMENT3D(#10,$,$);\n\
             #12=IFCREPRESENTATIONMAP(#11,#3);\n\
             #20=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #21=IFCCARTESIANTRANSFORMATIONOPERATOR3D($,$,#20,3.,$);\n\
             #22=IFCMAPPEDITEM(#12,#21);",
        );
        let m = tessellate_item(&f, 22).unwrap();
        // Each axis scaled by 3: (2,0,0) → (6,0,0); (0,2,0) → (0,6,0).
        approx(m.positions[1], [6.0, 0.0, 0.0]);
        approx(m.positions[2], [0.0, 6.0, 0.0]);
    }

    /// The non-uniform 3-D operator applies a distinct scale per axis.
    #[test]
    fn mapped_item_nonuniform_scale() {
        let f = parse(
            "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(0.,1.,0.),(0.,0.,1.)));\n\
             #2=IFCTRIANGULATEDFACESET(#1,$,.T.,((1,2,3),(1,2,4)),$);\n\
             #3=IFCSHAPEREPRESENTATION(#8,'Body','Tessellation',(#2));\n\
             #10=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #11=IFCAXIS2PLACEMENT3D(#10,$,$);\n\
             #12=IFCREPRESENTATIONMAP(#11,#3);\n\
             #20=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #21=IFCCARTESIANTRANSFORMATIONOPERATOR3DNONUNIFORM($,$,#20,2.,$,5.,7.);\n\
             #22=IFCMAPPEDITEM(#12,#21);",
        );
        let m = tessellate_item(&f, 22).unwrap();
        // Scale=2 on X, Scale2=5 on Y, Scale3=7 on Z.
        approx(m.positions[1], [2.0, 0.0, 0.0]);
        approx(m.positions[2], [0.0, 5.0, 0.0]);
        approx(m.positions[3], [0.0, 0.0, 7.0]);
    }

    /// An explicit `Axis1`/`Axis2` operator rotates the basis: Axis1=+Y,
    /// Axis2=−X gives a 90° rotation about Z (local +X → world +Y).
    #[test]
    fn mapped_item_rotated_axes() {
        let f = parse(
            "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(0.,1.,0.)));\n\
             #2=IFCTRIANGULATEDFACESET(#1,$,.T.,((1,2,3)),$);\n\
             #3=IFCSHAPEREPRESENTATION(#8,'Body','Tessellation',(#2));\n\
             #10=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #11=IFCAXIS2PLACEMENT3D(#10,$,$);\n\
             #12=IFCREPRESENTATIONMAP(#11,#3);\n\
             #20=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #30=IFCDIRECTION((0.,1.,0.));\n\
             #31=IFCDIRECTION((-1.,0.,0.));\n\
             #21=IFCCARTESIANTRANSFORMATIONOPERATOR3D(#30,#31,#20,$,$);\n\
             #22=IFCMAPPEDITEM(#12,#21);",
        );
        let m = tessellate_item(&f, 22).unwrap();
        // U1 = +Y, U2 = −X: local +X (point #2 = (1,0,0)) → world +Y.
        approx(m.positions[1], [0.0, 1.0, 0.0]);
        // local +Y (point #3 = (0,1,0)) → world −X.
        approx(m.positions[2], [-1.0, 0.0, 0.0]);
    }

    /// The `MappingOrigin` placement frame is folded in before the target
    /// operator: a non-identity origin translation shifts the source.
    #[test]
    fn mapped_item_mapping_origin_applied() {
        let f = parse(
            "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(0.,1.,0.)));\n\
             #2=IFCTRIANGULATEDFACESET(#1,$,.T.,((1,2,3)),$);\n\
             #3=IFCSHAPEREPRESENTATION(#8,'Body','Tessellation',(#2));\n\
             #10=IFCCARTESIANPOINT((100.,0.,0.));\n\
             #11=IFCAXIS2PLACEMENT3D(#10,$,$);\n\
             #12=IFCREPRESENTATIONMAP(#11,#3);\n\
             #20=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #21=IFCCARTESIANTRANSFORMATIONOPERATOR3D($,$,#20,$,$);\n\
             #22=IFCMAPPEDITEM(#12,#21);",
        );
        let m = tessellate_item(&f, 22).unwrap();
        // MappingOrigin at (100,0,0) translates the whole source.
        approx(m.positions[0], [100.0, 0.0, 0.0]);
        approx(m.positions[1], [101.0, 0.0, 0.0]);
    }

    /// Mapped items may nest: an outer map whose source representation
    /// contains another mapped item, each with its own operator
    /// translation, accumulates both offsets.
    #[test]
    fn mapped_item_nested_composes() {
        let f = parse(
            "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(0.,1.,0.)));\n\
             #2=IFCTRIANGULATEDFACESET(#1,$,.T.,((1,2,3)),$);\n\
             #3=IFCSHAPEREPRESENTATION(#8,'Body','Tessellation',(#2));\n\
             #10=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #11=IFCAXIS2PLACEMENT3D(#10,$,$);\n\
             #12=IFCREPRESENTATIONMAP(#11,#3);\n\
             #20=IFCCARTESIANPOINT((1.,0.,0.));\n\
             #21=IFCCARTESIANTRANSFORMATIONOPERATOR3D($,$,#20,$,$);\n\
             #22=IFCMAPPEDITEM(#12,#21);\n\
             #30=IFCSHAPEREPRESENTATION(#8,'Body','MappedRepresentation',(#22));\n\
             #31=IFCREPRESENTATIONMAP(#11,#30);\n\
             #40=IFCCARTESIANPOINT((0.,10.,0.));\n\
             #41=IFCCARTESIANTRANSFORMATIONOPERATOR3D($,$,#40,$,$);\n\
             #42=IFCMAPPEDITEM(#31,#41);",
        );
        let m = tessellate_item(&f, 42).unwrap();
        // Inner op +X then outer op +10Y: origin point (0,0,0) → (1,10,0).
        approx(m.positions[0], [1.0, 10.0, 0.0]);
    }

    /// A mapped item flows through the `IfcShapeRepresentation` walk
    /// alongside (skipped) unsupported items.
    #[test]
    fn mapped_item_via_shape_representation() {
        let f = parse(
            "#1=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1.,0.,0.),(0.,1.,0.)));\n\
             #2=IFCTRIANGULATEDFACESET(#1,$,.T.,((1,2,3)),$);\n\
             #3=IFCSHAPEREPRESENTATION(#8,'Body','Tessellation',(#2));\n\
             #10=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #11=IFCAXIS2PLACEMENT3D(#10,$,$);\n\
             #12=IFCREPRESENTATIONMAP(#11,#3);\n\
             #20=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #21=IFCCARTESIANTRANSFORMATIONOPERATOR3D($,$,#20,$,$);\n\
             #22=IFCMAPPEDITEM(#12,#21);\n\
             #50=IFCSHAPEREPRESENTATION(#8,'Body','MappedRepresentation',(#22));",
        );
        let m = mesh_from_shape_representation(&f, 50).unwrap();
        assert_eq!(m.triangle_count(), 1);
    }

    /// A self-referential mapped-item chain is bounded by the depth cap
    /// and surfaces `Unsupported` rather than recursing without end.
    #[test]
    fn mapped_item_self_reference_is_bounded() {
        let f = parse(
            "#10=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #11=IFCAXIS2PLACEMENT3D(#10,$,$);\n\
             #20=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #21=IFCCARTESIANTRANSFORMATIONOPERATOR3D($,$,#20,$,$);\n\
             #30=IFCSHAPEREPRESENTATION(#8,'Body','MappedRepresentation',(#42));\n\
             #31=IFCREPRESENTATIONMAP(#11,#30);\n\
             #42=IFCMAPPEDITEM(#31,#21);",
        );
        // #42 maps a representation (#30) whose only item is #42 itself.
        assert_eq!(
            tessellate_item(&f, 42).unwrap_err(),
            GeometryError::Unsupported("IFCMAPPEDITEM".to_string())
        );
    }

    /// The bare `transformation_operator` resolver: a 2-D operator with a
    /// scale yields a planar scaled basis with the `LocalOrigin`
    /// translation.
    #[test]
    fn transformation_operator_2d_scaled() {
        let f = parse(
            "#1=IFCCARTESIANPOINT((4.,5.));\n\
             #2=IFCCARTESIANTRANSFORMATIONOPERATOR2D($,$,#1,2.);",
        );
        let t = transformation_operator(&f, 2).unwrap();
        approx(t.translation, [4.0, 5.0, 0.0]);
        approx(t.apply([1.0, 0.0, 0.0]), [6.0, 5.0, 0.0]);
        approx(t.apply([0.0, 1.0, 0.0]), [4.0, 7.0, 0.0]);
    }

    // --- IfcRevolvedAreaSolid -----------------------------------------

    /// `rotate_about_axis`: a 90° turn about the world Z axis through the
    /// origin maps +X → +Y, and is unaffected by Z.
    #[test]
    fn rotate_about_z_axis_quarter_turn() {
        let q = core::f64::consts::FRAC_PI_2;
        approx(
            rotate_about_axis([1.0, 0.0, 5.0], [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], q),
            [0.0, 1.0, 5.0],
        );
        // Rotation about an offset axis line (through (2,0,0)).
        approx(
            rotate_about_axis([3.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 0.0, 1.0], q),
            [2.0, 1.0, 0.0],
        );
    }

    /// `IfcAxis1Placement` with an absent `Axis` defaults its direction to
    /// world +Z; an explicit direction is normalised.
    #[test]
    fn axis1_placement_defaults_and_explicit() {
        let f = parse(
            "#1=IFCCARTESIANPOINT((1.,2.,0.));\n\
             #2=IFCAXIS1PLACEMENT(#1,$);\n\
             #3=IFCDIRECTION((0.,2.,0.));\n\
             #4=IFCAXIS1PLACEMENT(#1,#3);",
        );
        let (o, d) = axis1_placement(&f, 2).unwrap();
        approx(o, [1.0, 2.0, 0.0]);
        approx(d, [0.0, 0.0, 1.0]);
        let (_, d2) = axis1_placement(&f, 4).unwrap();
        approx(d2, [0.0, 1.0, 0.0]);
    }

    /// A full 2π revolution of a unit square (offset from the axis) about
    /// world Z wraps closed: `segments` rings, no end caps, side walls
    /// only. With 48 segments × 4 profile verts that is 192 verts and
    /// 48·4·2 = 384 triangles.
    #[test]
    fn revolved_full_turn_wraps_closed() {
        let f = parse(
            "#1=IFCCARTESIANPOINT((2.,0.));\n\
             #2=IFCCARTESIANPOINT((3.,0.));\n\
             #3=IFCCARTESIANPOINT((3.,1.));\n\
             #4=IFCCARTESIANPOINT((2.,1.));\n\
             #5=IFCPOLYLINE((#1,#2,#3,#4,#1));\n\
             #6=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#5);\n\
             #10=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #11=IFCDIRECTION((0.,0.,1.));\n\
             #12=IFCAXIS1PLACEMENT(#10,#11);\n\
             #20=IFCREVOLVEDAREASOLID(#6,$,#12,6.283185307179586);",
        );
        let m = tessellate_item(&f, 20).unwrap();
        assert_eq!(m.vertex_count(), 48 * 4);
        assert_eq!(m.triangle_count(), 48 * 4 * 2);
        // The profile lies in the XY-plane (z = 0) and is revolved about
        // the world Z axis, so every vertex stays at z = 0 and its
        // distance from the Z axis equals its in-plane radius — between
        // the profile's nearest corner (2,0)→r=2 and farthest (3,1)→
        // r=√10≈3.162.
        for p in &m.positions {
            let r = (p[0] * p[0] + p[1] * p[1]).sqrt();
            assert!(r > 1.99 && r < 3.17, "radius {r}");
            assert!(p[2].abs() < 1e-9, "z {}", p[2]);
        }
    }

    /// A quarter turn (π/2) is a *partial* revolution: `segments + 1`
    /// rings plus two fan end caps. The first ring stays in the profile
    /// plane (y = 0); the last ring is rotated 90° (x → y).
    #[test]
    fn revolved_quarter_turn_has_end_caps() {
        let f = parse(
            "#1=IFCCARTESIANPOINT((2.,0.));\n\
             #2=IFCCARTESIANPOINT((3.,0.));\n\
             #3=IFCCARTESIANPOINT((3.,1.));\n\
             #4=IFCCARTESIANPOINT((2.,1.));\n\
             #5=IFCPOLYLINE((#1,#2,#3,#4,#1));\n\
             #6=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#5);\n\
             #10=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #11=IFCDIRECTION((0.,0.,1.));\n\
             #12=IFCAXIS1PLACEMENT(#10,#11);\n\
             #20=IFCREVOLVEDAREASOLID(#6,$,#12,1.5707963267948966);",
        );
        let m = tessellate_item(&f, 20).unwrap();
        // 48 * (π/2)/(2π) = 12 segments → 13 rings × 4 verts = 52.
        assert_eq!(m.vertex_count(), 52);
        // 12 segments side walls (12·4·2 = 96) + 2 end caps (2·2 = 4) = 100.
        assert_eq!(m.triangle_count(), 12 * 4 * 2 + 2 * 2);
        // First ring in the profile plane (y = 0).
        approx(m.positions[0], [2.0, 0.0, 0.0]);
        // Last ring rotated 90° about Z: (2,0,0) → (0,2,0).
        approx(m.positions[48], [0.0, 2.0, 0.0]);
    }

    /// A zero `Angle` is a degenerate revolution → `BadProfile`.
    #[test]
    fn revolved_zero_angle_rejected() {
        let f = parse(
            "#1=IFCCARTESIANPOINT((2.,0.));\n\
             #2=IFCCARTESIANPOINT((3.,0.));\n\
             #3=IFCCARTESIANPOINT((3.,1.));\n\
             #5=IFCPOLYLINE((#1,#2,#3,#1));\n\
             #6=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#5);\n\
             #10=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #12=IFCAXIS1PLACEMENT(#10,$);\n\
             #20=IFCREVOLVEDAREASOLID(#6,$,#12,0.);",
        );
        assert_eq!(
            tessellate_item(&f, 20).unwrap_err(),
            GeometryError::BadProfile
        );
    }

    /// The revolved solid flows through the product-shape walk the
    /// registry decoder takes.
    #[test]
    fn revolved_via_product_shape_walk() {
        let f = parse(
            "#1=IFCRECTANGLEPROFILEDEF(.AREA.,$,#30,2.,2.);\n\
             #30=IFCAXIS2PLACEMENT2D(#31,$);\n\
             #31=IFCCARTESIANPOINT((5.,0.));\n\
             #10=IFCCARTESIANPOINT((0.,0.,0.));\n\
             #11=IFCDIRECTION((0.,0.,1.));\n\
             #12=IFCAXIS1PLACEMENT(#10,#11);\n\
             #20=IFCREVOLVEDAREASOLID(#1,$,#12,3.141592653589793);\n\
             #40=IFCSHAPEREPRESENTATION(#8,'Body','SweptSolid',(#20));\n\
             #41=IFCPRODUCTDEFINITIONSHAPE($,$,(#40));",
        );
        let m = mesh_from_product_shape(&f, 41).unwrap();
        // Half turn: 24 segments → 25 rings × 4 verts = 100.
        assert_eq!(m.vertex_count(), 100);
        assert!(m.triangle_count() > 0);
    }
    fn loop_3d(points: &[[f64; 2]]) -> Vec<(u32, [f64; 3])> {
        // On a tilted plane, away from the origin.
        points
            .iter()
            .enumerate()
            .map(|(i, p)| (i as u32, [3.0 + p[0], -2.0 + 0.6 * p[1], 5.0 + 0.8 * p[1]]))
            .collect()
    }

    /// The fan fast path is for convex loops only: a loop that turns
    /// left at every corner but goes around twice crosses itself, and a
    /// figure of eight has no net area to give it a side.
    #[test]
    fn convex_loop_goes_around_once() {
        let polygon = |n: usize, turns: f64| -> Vec<[f64; 2]> {
            (0..n)
                .map(|i| {
                    let a = turns * core::f64::consts::TAU * i as f64 / n as f64;
                    let r = 1.0 + 0.5 * i as f64 / n as f64 * (turns - 1.0);
                    [r * a.cos(), r * a.sin()]
                })
                .collect()
        };
        assert!(convex_loop(&loop_3d(&polygon(40, 1.0))));
        assert!(!convex_loop(&loop_3d(&polygon(40, 2.0))));
        assert!(!convex_loop(&loop_3d(&polygon(60, 3.0))));
        // Collinear corners and coincident points (a welded mesh leaves
        // both in a loop) do not count as turns.
        let mut square = vec![
            [0.0, 0.0],
            [1.0, 0.0],
            [2.0, 0.0],
            [2.0, 2.0],
            [2.0, 2.0 + 4e-16],
            [2.0, 2.0],
            [0.0, 2.0],
        ];
        assert!(convex_loop(&loop_3d(&square)));
        square.swap(1, 2); // a spur along the bottom edge
        assert!(!convex_loop(&loop_3d(&square)));
        // A figure of eight with equal lobes: no net area.
        let eight = [[0.0, 0.0], [4.0, 4.0], [4.0, 0.0], [0.0, 4.0]];
        assert!(!convex_loop(&loop_3d(&eight)));
        // A loop collapsed onto a line keeps the (empty) fan.
        assert!(convex_loop(&loop_3d(&[[0.0, 0.0], [1.0, 0.0], [3.0, 0.0]])));
    }

    /// The area rule: a triangulation is accepted only when it adds up
    /// to the largest ring minus the others.
    #[test]
    fn region_area_tells_valid_ring_sets() {
        let square = |x: f64, y: f64, side: f64| -> Vec<[f64; 2]> {
            vec![[x, y], [x + side, y], [x + side, y + side], [x, y + side]]
        };
        let ok = |outer: Vec<[f64; 2]>, holes: Vec<Vec<[f64; 2]>>| -> Option<f64> {
            let area = ProfileArea { outer, holes };
            let tris = triangulate_profile(&area).ok()?;
            let all: Vec<[f64; 2]> = area.rings().flatten().copied().collect();
            Some(
                tris.iter()
                    .map(|t| {
                        0.5 * cross2(all[t[0] as usize], all[t[1] as usize], all[t[2] as usize])
                    })
                    .sum(),
            )
        };
        // Far from the origin, so the sums have something to cancel.
        let far = 1e7;
        assert_eq!(
            ok(
                square(far, far, 4.0),
                vec![square(far + 1.0, far + 1.0, 1.0)]
            ),
            Some(15.0)
        );
        // The outer ring listed as a hole is still the outer ring.
        assert_eq!(
            ok(
                square(far + 1.0, far + 1.0, 1.0),
                vec![square(far, far, 4.0)]
            ),
            Some(15.0)
        );
        // A hole outside, across, or over another hole; a hole within a
        // hole; the outer ring twice.
        assert_eq!(
            ok(square(0.0, 0.0, 4.0), vec![square(10.0, 0.0, 1.0)]),
            None
        );
        assert_eq!(ok(square(0.0, 0.0, 4.0), vec![square(3.5, 1.0, 1.0)]), None);
        assert_eq!(
            ok(
                square(0.0, 0.0, 4.0),
                vec![square(1.0, 1.0, 1.0), square(1.5, 1.5, 1.0)]
            ),
            None
        );
        assert_eq!(
            ok(
                square(0.0, 0.0, 4.0),
                vec![square(1.0, 1.0, 2.0), square(1.5, 1.5, 1.0)]
            ),
            None
        );
        assert_eq!(ok(square(0.0, 0.0, 4.0), vec![square(0.0, 0.0, 4.0)]), None);
        // A ring through one point twice: two lobes wound the same way
        // bound a region, wound opposite ways they are a figure of eight.
        let lobes = |flip: bool| -> Vec<[f64; 2]> {
            let mut ring = vec![[0.0, 0.0], [2.0, -1.0], [2.0, 1.0], [0.0, 0.0]];
            let left = [[-2.0, 1.0], [-2.0, -1.0]];
            ring.extend(if flip { [left[1], left[0]] } else { left });
            ring
        };
        assert_eq!(ok(lobes(false), vec![]), Some(4.0));
        assert_eq!(ok(lobes(true), vec![]), None);
    }
}
