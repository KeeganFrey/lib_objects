# lib_objects — Shapes, mass and materials

This page covers everything built on the math layer: the shape types,
their ownership rules and queries, convex hulls, triangle meshes and OBJ
loading, compounds, mass properties and materials (design note §6–§9). Like
[math.md](math.md), it explains conventions and reasoning; it does not repeat the
per-function reference.

<!-- Header names below are plain text on purpose: Doxygen links them to the
     header pages, while relative Markdown links break in the HTML. -->

**The headers are the reference.** Every type and function is documented in
lobj_shape.h, lobj_mass.h, lobj_material.h and lobj_obj.h (in
`include/lib_objects/`). To browse them as HTML, build the `docs` target
(needs Doxygen):

```sh
cmake --build build --target lobj_docs   # output: build/docs/html/index.html
```

---

## 1. Using it

```c
#include "lib_objects/lobj_shape.h"     /* shapes, hulls, meshes, compounds */
#include "lib_objects/lobj_mass.h"      /* mass properties */
#include "lib_objects/lobj_material.h"  /* materials (header-only) */
#include "lib_objects/lobj_obj.h"       /* OBJ loading */
```

Fixed-size shapes, their queries and mass properties need no context.
Variable-size shapes (hulls, meshes, compounds) are created in a `lobj_ctx`,
which supplies the allocator and must outlive them (design note §4):

```c
lobj_result err;
lobj_ctx *lobj = lobj_init(NULL, &err);          /* default allocator */

lobj_shape hull;
lobj_convex_hull_create(lobj, points, count, &hull, &err);
if (err == LOBJ_OK) {
    lobj_mass_props mp = lobj_mass_props_from_shape(&hull, 1000, &err);
    /* ... */
    lobj_shape_unref(lobj, &hull, &err);
}
lobj_shutdown(lobj);
```

Every function that can fail writes `*err`, on success too, so a caller
never reads a stale code.

## 2. Shape types

`lobj_shape` is a small tagged union: a `type` and one member per type.
Zero-initializing it gives `LOBJ_SHAPE_NONE`.

| Type                     | Made with                        | Stored        | Mass | Phase |
|--------------------------|----------------------------------|---------------|------|-------|
| `LOBJ_SHAPE_SPHERE`      | `lobj_shape_sphere(radius)`      | in the struct | yes  | 1     |
| `LOBJ_SHAPE_BOX`         | `lobj_shape_box(half_extents)`   | in the struct | yes  | 1     |
| `LOBJ_SHAPE_CAPSULE`     | `lobj_shape_capsule(r, half_h)`  | in the struct | yes  | 1     |
| `LOBJ_SHAPE_CYLINDER`    | `lobj_shape_cylinder(r, half_h)` | in the struct | yes  | 2     |
| `LOBJ_SHAPE_CONVEX_HULL` | `lobj_convex_hull_create()`      | heap          | yes  | 2     |
| `LOBJ_SHAPE_MESH`        | `lobj_mesh_create()`, OBJ loader | heap          | no   | 3     |
| `LOBJ_SHAPE_COMPOUND`    | `lobj_compound_create()`         | heap          | yes  | 4     |
| `LOBJ_SHAPE_PLANE`       | —                                | —             | —    | none  |

- Every shape is in its own **local space**, centered on the origin (hulls
  and meshes: where their points are). Capsules and cylinders lie along
  local **Y**. Units are meters.
- The fixed-size constructors only fill in the struct; they do not check
  dimensions. Bad dimensions are caught by `lobj_mass_props_from_shape()`
  and `lobj_compound_create()`, and the queries give unspecified results
  for them.
- **Plane** has no phase in the design yet. Its enum value is reserved;
  compounds reject it and it has no mass.
- A triangle mesh need not be closed, so it has no volume or mass. It is
  for static geometry: use `lobj_mass_props_static()` for it.

## 3. Ownership and reference counting

Heap shapes are immutable after creation and reference counted (design note
§9.2). A `lobj_shape` holding one is either **owned** (it carries a
reference that must be released) or **borrowed** (a plain struct copy that
relies on someone else's reference).

- Creation returns an owned shape with a count of 1.
- `lobj_shape_ref()` takes another reference and returns an owned copy.
- `lobj_shape_unref()` releases one and empties the struct; the last one
  frees the data with the context's allocator. Unref'ing an empty shape does
  nothing, so cleanup code need not check.
- Fixed-size shapes go through the same calls (ref is a copy, unref only
  empties), so code can treat every shape alike.
- A heap shape belongs to the context that created it. `lobj_shape_unref()`
  with a different context fails with `LOBJ_ERR_INVALID_ARG` and leaves the
  shape alone; `lobj_shape_ref()` asserts in debug builds.
- The count is atomic and the data never changes, so one shape can be read,
  referenced and released from several threads at once (design note §4.5).

A compound takes its own reference to each child, so the caller can release
its children before or after the compound.

## 4. Queries

`lobj_shape_local_aabb()`, `lobj_shape_world_aabb()`, `lobj_shape_volume()`
and `lobj_shape_support()` are pure: no context, no allocation.

- The **world AABB** is computed per shape rather than by transforming the
  local box, so it stays tight under rotation (a rotated sphere's box does
  not grow). Hulls and meshes go through their vertices.
- The **support point** is the point of the shape furthest in a direction,
  the building block for GJK/EPA in the physics engine. The direction need
  not be unit length; for a zero direction some surface point is returned.
- **Volume** is 0 for meshes. For a compound it is the sum of its
  children's volumes: overlaps are counted once per child.
- For `LOBJ_SHAPE_NONE` the boxes are empty (`lobj_aabb_empty()`), the
  volume is 0 and the support point is the origin.

## 5. Convex hulls

`lobj_convex_hull_create()` runs Quickhull over a point set and keeps only
the points that are corners of the hull. The surface is stored as
counter-clockwise triangles, so a flat face (a side of a cube) is split into
several. The stored vertices are the original input points, bit for bit.

**Robustness.** Whether a point is in front of a face is decided exactly,
never with a tolerance. A tolerance lets nearly coplanar faces meet at
slightly reflex edges, and on large flat regions that can turn later
triangles inside out. The exact test makes the hull convex for every finite
input:

1. A floating-point filter answers almost every call.
2. When it cannot be sure (nearly coplanar points), or when the double
   computation could overflow or underflow, the determinant is evaluated in
   integers: every finite double is an integer times a power of two, so the
   result is exact at any scale and for any spread of magnitudes, from
   subnormals to the largest `real`. The integers are only as wide as the
   spread of exponents needs, usually two or three 32-bit words.

The one tolerance is used up front: input whose points are all within about
four units of `real` rounding (relative to the size of the input) of a
single point, line or plane is rejected with `LOBJ_ERR_INVALID_ARG`, since
its hull would be a sliver of rounding noise. Nearly coplanar input that
passes can still give thin sliver triangles; they are correct, just thin.

**Mass properties** are computed once at creation, by splitting the hull
into tetrahedra from its vertex centroid, in double.

## 6. Triangle meshes and OBJ files

`lobj_mesh_create()` copies vertex and index arrays as given: degenerate
triangles and unused vertices are kept. Indices are 32-bit.

### UVs and normals

A mesh can also carry texture coordinates (`lobj_vec2`) and normals for
whoever draws it. Pass them to `lobj_mesh_create_from_desc()` in a
`lobj_mesh_desc`; `lobj_mesh_create()` is the same call with positions only.

Positions, UVs and normals each have their own array and their own index
array, as in an OBJ file. Every index array has one entry per triangle
corner, so corner `k` uses `vertices[indices[k]]`, `uvs[uv_indices[k]]` and
`normals[normal_indices[k]]`:

```c
const lobj_mesh *m = shape.mesh;
const uint32_t *vi = lobj_mesh_indices(m);
const uint32_t *ti = lobj_mesh_uv_indices(m);     /* NULL: no UVs */
const uint32_t *ni = lobj_mesh_normal_indices(m); /* NULL: no normals */
for (size_t k = 0; k < 3 * lobj_mesh_triangle_count(m); k++) {
    lobj_vec3 p = lobj_mesh_vertices(m)[vi[k]];
    if (ti && ti[k] != LOBJ_MESH_NO_INDEX) { lobj_vec2 uv = lobj_mesh_uvs(m)[ti[k]]; }
    if (ni && ni[k] != LOBJ_MESH_NO_INDEX) { lobj_vec3 n = lobj_mesh_normals(m)[ni[k]]; }
}
```

The reason for separate indices rather than one index per vertex: at a
texture seam or a hard edge, one position needs a different UV or normal
on each side. Welding them into GPU-style vertices would duplicate the
position, which splits the surface the physics engine sees. Keeping the
streams separate leaves the collision geometry exactly as authored and
loses nothing; a renderer can build its own welded vertex buffer from the
`(position, uv, normal)` triples.

- UVs and normals are optional and independent. A mesh without them returns
  a count of 0 and NULL arrays.
- A corner with no UV or no normal has `LOBJ_MESH_NO_INDEX` (`UINT32_MAX`),
  so faces with and without them can be mixed. Counts of UVs and normals are
  therefore limited to `UINT32_MAX - 1`.
- Normals are stored as given: not normalized, not computed when missing.
- They have no effect on the queries or on mass properties.
- Non-finite UVs or normals and out-of-range indices give
  `LOBJ_ERR_INVALID_ARG`. The mesh is still one allocation.

### OBJ files

lobj_obj.h reads a Wavefront OBJ file, from memory
(`lobj_mesh_parse_obj()`) or from a file (`lobj_mesh_load_obj()`):

- `v`, `vt`, `vn` and `f` are read. Polygons are split into triangle fans,
  which is right for convex polygons, and each corner keeps its UV and
  normal index. Groups, materials and any other statement are ignored, and
  all objects in the file go into one mesh.
- Face references can be positive (1-based) or negative (relative), in the
  forms `i`, `i/t`, `i//n` and `i/t/n`, for positions, UVs and normals
  alike. A `t` or `n` index that refers to a `vt` or `vn` that does not
  exist is an error.
- `vt u [v [w]]`: `v` defaults to 0 and `w` is ignored. `vn x y z` is kept
  as given.
- If the file has any `vt` lines the mesh keeps all of them, used or not
  (like unused positions); corners without a `t` field get
  `LOBJ_MESH_NO_INDEX`. A file with no `vt` lines gives a mesh with no UVs.
  Normals work the same way.
- Numbers are parsed without the C locale, so `1.5` reads correctly after
  `setlocale()`. A coordinate that is not a finite `real` is an error.
- Malformed text gives `LOBJ_ERR_PARSE`; a file that cannot be opened or
  read gives `LOBJ_ERR_IO`.

## 7. Compounds

`lobj_compound_create()` takes an array of children, each a shape and a
`lobj_transform` placing it in the compound's local space. The array is
copied and the compound is immutable afterwards (design note §9.3).

- Children may be any shape except `NONE` and plane, including other
  compounds and meshes (a compound containing a mesh then has no mass).
- Each child rotation is normalized when stored. A rotation that is zero or
  not finite, such as a zero-initialized transform, is rejected.
- Children are not merged: where they overlap, volume and mass are counted
  once for each child.
- **Mass properties** combine the children's with the parallel-axis
  theorem, each child's inertia rotated into the compound's frame.

## 8. Mass properties

`lobj_mass_props_from_shape(shape, density, &err)` gives the mass, center
of mass and full 3×3 inertia tensor (about the center of mass, in local
space, not diagonalized) of a shape of uniform density, plus their
inverses. `lobj_mass_props_static()` is the all-zero value for static,
infinite-mass objects: an inverse mass of 0 is what the engine uses.

The formulas run in double whatever `real` is, so intermediate values such
as `r⁵` do not overflow before the result is known. The call then fails with
`LOBJ_ERR_INVALID_ARG`, returning the static value, when:

- the density or a dimension is not finite and positive (a capsule's
  half-height may be 0), or the type has no mass (none, plane, mesh, or a
  compound containing one);
- the result does not fit in `real`: a mass that is not positive and
  finite, or an inertia or inverse entry that is not finite. With `real` =
  `float` this happens for very small or very large shapes, whose `r⁵`
  underflows or overflows.

## 9. Materials

lobj_material.h is plain data and header-only.

- `lobj_material` holds density, static and dynamic friction, and
  restitution. `lobj_material_make()` does not check; use
  `lobj_material_is_valid()`, which also rejects NaN.
- There is no helper for combining the materials of two touching objects
  (decision D12): how to mix friction and restitution is up to the engine.
- `lobj_render_material` is a linear RGBA color and an optional texture
  handle that the library stores but never owns or reads.

Preset materials (steel, wood, rubber, ...) are test helpers in
`tests/test_materials.h`, not part of the library (design note §7).

## 10. Tests

Each module has its own test file in `tests/`, and those files are the
specification for the edge cases (design note §10): `test_shape.c`,
`test_mass.c`, `test_material.c`, `test_hull.c`, `test_mesh.c`,
`test_obj.c` and `test_compound.c`. They hold whether `real` is `float` or
`double`. Among them: invalid dimensions and NaN input, `float` underflow
and overflow in mass properties, hulls from jittered flat faces and at
extreme scales, OBJ UVs and normals across seams and mixed face forms,
malformed OBJ text, nested compounds, allocator failures, and shapes
released with the wrong context.
