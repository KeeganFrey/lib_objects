# lib_objects — Design Note

**Status:** Draft v0.5 — planes, mesh material slots, MTL files, versioning
**Language:** C
**Target:** Library for handling object geometry and properties

> **Open decisions** are marked **🔶 DECISION**, with the options and a
> suggested default (**→ Suggested**). Everything else in this document is
> decided. All decisions are summarized in [§12](#12-decision-summary).

---

## 1. Purpose

`lib_objects` defines the **data** that describes physical objects in a 3D
simulation:

- **Geometry**: the shape of an object (sphere, box, capsule, convex hull, mesh…)
- **Material**: surface and bulk properties (density, friction, restitution)
- **Mass properties**: mass, center of mass, inertia tensor
- **Basic geometric queries** needed by any physics engine (bounding boxes,
  support functions, volume)
- **Rendering characteristics**: the colors, textures and lighting properties of
  the shape

## 2. Scope and non-goals

**In scope**
- Plain C data types for shapes, materials, and mass properties
- The minimal 3D math needed to describe them (`vec3`, `quat`, `mat3`, transform)
- Pure functions that compute derived data from shapes (AABB, volume, mass
  properties, support point)
- Creation/destruction of shapes that own variable-size data (hulls, meshes)
- OBJ file loading
- Standalone math library

**Non-goals (for now)**
- Collision detection between pairs of shapes (narrow phase)
- Broad phase / spatial partitioning
- Constraint solving, integration, time stepping
- Rendering
- File formats other than OBJ and the MTL files it refers to (glTF, etc.)
- Loading images: texture file names are passed on, never opened (§7.1)
- Soft bodies, fluids, cloth
- Transforms and dynamic characteristics of the objects will be in other libraries

---

## 3. Conventions

The library is written in C17. All compiled programs should have
the .exe extension on Windows and .x on Linux/macOS. All
non-integer numbers are a typedef `real` in place of float or double; if floating point
accuracy errors are found this will make it easy to switch to double or a more
exotic system like Q24.8. This should also help to keep all of the
libraries/engines the same by having them not define `real` multiple times. All
matrices will be column major and act on column vectors. Any
functions/structs/macros specific to the objects library should have the prefix
lobj_.

Other style conventions:
- To use the library, a `lobj_init()` call is made setting up a `lobj_ctx`
  (`struct lobj_ctx`). This allows for shared access to library-lifetime
  objects such as user-defined allocators. See [§4](#4-library-context-lobj_ctx).
- Types: `lobj_vec3`, `lobj_shape`, `lobj_material` (lowercase, `typedef struct`)
- Functions: `lobj_<module>_<verb>` — e.g. `lobj_shape_compute_aabb`,
  `lobj_vec3_add`
- Constants / enum values: `LOBJ_SHAPE_SPHERE`
- Small math functions are `static inline` in headers
- Public headers are the API reference: every public type and function has
  a Doxygen comment (`/** ... */` with `@brief`, `@param`, `@param[out] err`
  and `@return` where they add information). One-line `/** ... */` comments
  are enough for trivial functions. Comments in `src/` are plain `/* */`.
  Files in `docs/` explain conventions and reasoning, and do not repeat the
  per-function reference (e.g. [math.md](math.md))
- Functions take inputs by `const` pointer for structs larger than a `vec4`,
  return small values by value
- No global mutable state
- Functions that can fail (allocation, invalid input, etc.) have a
  `lobj_result *err` pointer passed in. The `lobj_result` enum will have values
  `LOBJ_OK` == 0, `LOBJ_ERR_OUT_OF_MEMORY`, `LOBJ_ERR_INVALID_ARG` as well as
  anything else found to be needed during development. Every such function
  **always** writes `*err`, including `LOBJ_OK` on success, so callers never
  need to initialize it. `err` must not be NULL.

The library will also contain a test suite to make sure that APIs meet the
specifications set out and new changes do not break the already merged code.
These tests will be standalone C unless the library exposes a Python API,
in which case pytest will be used.

For the implementation, the simulation and coordinates will use
the right-hand rule convention. Y will be up/down. The units will
be metric. If applicable, rotations will use quaternions. All shapes are defined
in their own local space, centered on the origin (or with an explicit local
center). World placement will be a separate transform done by the physics and
rendering engines respectively.

---

## 4. Library context (`lobj_ctx`)

Every program that uses the library creates a **context** with `lobj_init()`
and passes it to the functions that need library-wide state. The context
replaces global variables: it keeps the "no global mutable state" rule while
still giving the library one place to find the allocator and other settings.

### 4.1 Why a context

- **Allocator in one place.** Functions that allocate don't each need an
  `lobj_allocator *` parameter, and every allocation and free is guaranteed to
  go through the same allocator.
- **Room to grow without API breaks.** New library-wide settings (logging,
  tolerances, debug tracking) are added to the context, not to dozens of
  function signatures.
- **No hidden globals.** Two parts of a program (or two tests) can use the
  library independently with different settings.

### 4.2 API

The type is named `lobj_ctx`; the parameter and variable holding it are
conventionally named `lobj`. Because the type and variable names differ, a
`lobj` variable never hides the type: a second context can be declared in the
same scope, and `sizeof(lobj_ctx)` always means the struct.

```c
/* Opaque: contents live in the .c file. Both `lobj_ctx *` and
 * `struct lobj_ctx *` may be used. */
typedef struct lobj_ctx lobj_ctx;

/* lobj_allocator is defined in §9; in the headers it is declared before this. */
typedef struct {
    /* NULL = default malloc/free. Copied into the context at init. */
    const lobj_allocator *allocator;
    /* Future: log callback, tolerances, debug flags, ... */
} lobj_desc;

/* desc may be NULL to use all defaults. Returns NULL on failure. */
lobj_ctx *lobj_init(const lobj_desc *desc, lobj_result *err);

/* Frees the context. Every object created with it must already be released. */
void      lobj_shutdown(lobj_ctx *lobj);
```

The context itself is allocated with the allocator given in `desc`, so a
program that supplies its own allocator never sees a hidden `malloc`.

The struct is **opaque** (its contents are only defined in the `.c` file).
Users configure it through `lobj_desc` at init. Fields can then be added or
reordered later without breaking code that uses the library.

### 4.3 Contents (initial)

| Field          | Mutable after init?  | Purpose                                         |
|----------------|----------------------|-------------------------------------------------|
| `allocator`    | No                   | Copy of the user allocator, or the malloc/free default |
| `live_objects` | Yes, atomically      | Debug builds only: count of live heap objects, checked at shutdown to catch leaks |

Candidates for later: a log/error callback, default geometric tolerances (e.g.
the epsilon used when building convex hulls), and allocation statistics.

### 4.4 Rules

1. **Only functions that need it take it.** Functions that allocate, free, or
   read library-wide settings take `lobj_ctx *lobj` as their **first**
   parameter. Pure functions (math, volume, AABB, support, mass properties) do
   **not**, so they stay usable anywhere and can be `static inline`.
2. **Same context for create and release.** An object must be released with
   the context that created it, and the context must outlive every object
   created from it. Each heap object stores a pointer to its context, so debug
   builds assert that the right context is passed, and `lobj_shutdown` asserts
   that `live_objects` is 0.
3. **Shared objects.** `lobj_shape_ref` and `lobj_shape_unref` (§9) take the
   context, because the final release frees memory through its allocator.
4. **Multiple contexts are allowed**, for example a separate context with an
   arena allocator for a level loader. Objects are never moved between
   contexts.
5. **The allocator is fixed at init.** It can only be set through `lobj_desc`
   when calling `lobj_init`; there is no function to change it afterwards.
   This means:
   - no thread can ever read the allocator while another changes it, so no
     lock is needed;
   - memory is always freed by the same allocator that allocated it. If the
     allocator could change, every existing block would have to remember which
     allocator it came from, or be moved, which is complex and error-prone.

   A program that needs a different allocator creates another context (rule 4).

### 4.5 Thread safety

Contexts and shapes may be shared across threads.

- **Configuration is immutable after `lobj_init`** (the allocator and any
  future settings), so threads can read it without locks.
- **The only state that changes after init is counters**: object refcounts
  (§9) and the debug `live_objects` count. These are updated with C11
  atomics (`<stdatomic.h>`), so no locks are needed for them either.
- **Shape data never changes after creation** (hulls, meshes and compounds are
  immutable), so any number of threads may read a shared shape at once.
- **The allocator must be thread-safe**, because several threads may create or
  release objects at the same time. The default `malloc`/`free` already is;
  a custom allocator (such as an arena) must either be thread-safe or be used
  by only one thread at a time.

> **Note on MSVC:** `<stdatomic.h>` needs Visual Studio 2022 17.5 or later with
> the `/experimental:c11atomics` flag. If that is a problem, the atomic
> operations can be wrapped in a small `lobj_atomic.h` that uses the
> `Interlocked*` functions on MSVC and `<stdatomic.h>` everywhere else.

### 4.6 Example

```c
lobj_result err;
lobj_ctx *lobj = lobj_init(NULL, &err);       /* default allocator */
if (!lobj) { /* handle err */ }

lobj_shape hull;
lobj_convex_hull_create(lobj, points, count, &hull, &err);
if (err != LOBJ_OK) { /* hull is LOBJ_SHAPE_NONE; handle err */ }

lobj_aabb box = lobj_shape_local_aabb(&hull); /* pure: no context needed */

lobj_shape shared = lobj_shape_ref(lobj, &hull);  /* refcount 2 */
/* ... hand `shared` to another object or thread ... */

lobj_shape_unref(lobj, &shared, &err);         /* refcount 1 */
lobj_shape_unref(lobj, &hull, &err);           /* refcount 0: freed */
lobj_shutdown(lobj);
```

---

## 5. Math types

Minimal set; only what shapes and mass properties need.
Padding may be added to `lobj_vec3` in the future if needed.

`real` is deliberately **not** prefixed: it is shared by all of the
libraries/engines (§3). It should live in one small shared header (e.g.
`real.h`) that each library includes, so it is only defined in one place.
Everything else is specific to this library and uses the `lobj_` prefix.

```c
typedef float real;                     /* shared; see above */

typedef struct { real x, y, z, w; }		lobj_quat;
typedef struct { real x, y; }			lobj_vec2;	/* texture coordinates */
typedef struct { real x, y, z; }		lobj_vec3;
typedef struct { real x, y, z, w; }		lobj_vec4;
/* column-major */
typedef struct { lobj_vec3 c[3]; }		lobj_mat3;
typedef struct { lobj_vec4 c[4]; }		lobj_mat4;

typedef struct {
	lobj_vec3 position;
	lobj_quat rotation;
} lobj_transform;

typedef struct {
	lobj_vec3 min;
	lobj_vec3 max;
} lobj_aabb;
```

---

## 6. Shapes

### 6.1 Shape types

| Shape        | Parameters                              | Size     | Phase |
|--------------|-----------------------------------------|----------|-------|
| Sphere       | radius                                  | fixed    | 1     |
| Box          | half-extents (x, y, z)                  | fixed    | 1     |
| Capsule      | radius, half-height (along local Y)     | fixed    | 1     |
| Cylinder     | radius, half-height                     | fixed    | 2     |
| Convex hull  | vertices (+ faces/edges for collision)  | variable | 2     |
| Triangle mesh| vertices, indices (static only); optional UVs and normals with per-corner indices, optional material slots per triangle | variable | 3     |
|.obj file load| mesh that loads using a .obj input, keeping `vt`, `vn` and `usemtl` | variable | 3     |
| Compound     | list of (child shape, local transform)  | variable | 4     |
| Plane        | normal, offset (half-space, infinite, static only) | fixed | 5 |

### 6.2 Representation

Shapes are a **tagged union**:

```c
typedef enum {
	LOBJ_SHAPE_NONE = 0,	/* empty; a zero-initialized lobj_shape */
	LOBJ_SHAPE_SPHERE,
	LOBJ_SHAPE_BOX,
	LOBJ_SHAPE_CAPSULE,
	LOBJ_SHAPE_CYLINDER,
	LOBJ_SHAPE_PLANE,
	LOBJ_SHAPE_CONVEX_HULL,
	LOBJ_SHAPE_MESH,
	LOBJ_SHAPE_COMPOUND,
	LOBJ_SHAPE_COUNT
} lobj_shape_type;

typedef struct { real radius; }					lobj_sphere;
typedef struct { lobj_vec3 half_extents; }			lobj_box;
typedef struct { real radius, half_height; }		lobj_capsule;
typedef struct { real radius, half_height; }		lobj_cylinder;
/* Half-space dot(normal, p) <= offset (see §6.4); normal is unit length. */
typedef struct { lobj_vec3 normal; real offset; }	lobj_plane;
/* Opaque, heap-owned, refcounted (§9.2): */
typedef struct lobj_convex_hull lobj_convex_hull;
typedef struct lobj_mesh        lobj_mesh;
typedef struct lobj_compound    lobj_compound;

typedef struct {
	lobj_shape_type type;
	union {
		lobj_sphere			sphere;
		lobj_box			box;
		lobj_capsule		capsule;
		lobj_cylinder		cylinder;
		lobj_plane			plane;
		lobj_convex_hull	*hull;
		lobj_mesh			*mesh;
		lobj_compound		*compound;
	};
} lobj_shape;
```

### 6.3 Shape queries (pure functions)

```c
lobj_aabb  lobj_shape_local_aabb(const lobj_shape *s);
lobj_aabb  lobj_shape_world_aabb(const lobj_shape *s, const lobj_transform *t);
real       lobj_shape_volume(const lobj_shape *s);
lobj_vec3  lobj_shape_support(const lobj_shape *s, lobj_vec3 dir); /* for GJK later */
```

The **support function** (furthest point in a direction) is included now
because it's trivial for primitive shapes and is the key building block for
collision detection (GJK/EPA) in the engine.

### 6.4 Planes (phase 5)

A plane is the **half-space** `dot(normal, p) <= offset`: the solid is
behind the plane and the normal points out of it, like a hull's face
normals. A ground plane is `lobj_shape_plane((0, 1, 0), 0)`.

A half-space rather than a bare surface, because that is what a physics
engine needs from a ground or wall: an object that tunnels a little way
through it is still inside and gets pushed back out. The renderer only
needs the boundary, which is the same either way.

Being unbounded, a plane is **static only** and fits poorly into queries
written for finite shapes. Each query still has a defined answer:

| Query        | Plane                                                                 |
|--------------|-----------------------------------------------------------------------|
| Volume       | +infinity (the half-space)                                            |
| Local AABB   | Infinite on every side, except along an axis that the normal lies exactly on, where the side the normal points to is bounded by `offset` |
| World AABB   | The same, for the placed normal and offset                           |
| Support      | `offset * normal` when the direction is the normal (within rounding); otherwise ±infinity in the coordinates the half-space runs off to |
| Mass         | Rejected: `lobj_mass_props_static()` (§8)                             |
| Compound     | Rejected as a child: a compound's bounds and mass must be finite      |

GJK and EPA cannot use an infinite support point, so the physics engine is
expected to test planes against other shapes itself (a plane test is a
single support query on the other shape along `-normal`).

---

## 7. Materials
Friction has separate static and dynamic coefficients. There is no helper for
combining the materials of two touching objects at the moment.

```c
typedef struct {
    /* kg/m^3 */
	real density;
    /* coefficient, >= 0 */
	real static_friction;
    /* coefficient, >= 0 */
	real dynamic_friction;
    /* 0 = no bounce, 1 = perfectly elastic */
	real restitution;
} lobj_material;

/* Color will be used if texture is NULL */
typedef struct {
	lobj_vec4 color;          /* linear rgba */
	void *texture;            /* renderer-owned handle, see below */
} lobj_render_material;

```
Test files will have access to preset materials. If required, these may be
changed to allow per triangle values of friction.

**The texture handle belongs to the renderer.** This library stores the
pointer and never reads, copies, frees or compares what it points at. The
renderer defines the handle type, creates and destroys the texture, and
decides how it combines with `color`. Whoever creates a texture keeps it
alive while any material pointing at it may still be drawn. A material is a
plain value: copying it copies the pointer, not the texture.

### 7.1 Material slots and MTL files

One OBJ file often uses several materials (`usemtl`), so a mesh can carry
**material slots**: a list of names and one slot index per triangle
(`lobj_mesh_desc`, `LOBJ_MESH_NO_INDEX` for none). Slots are per triangle,
not per corner, because a material changes between faces, never within one.
Like UVs and normals, slots never affect the queries or mass properties.

The names are only identifiers. What they mean comes from an **MTL
library** (`lobj_mtl.h`): an immutable, heap-owned list of named materials,
each with a diffuse color (`Kd`, with `d`/`Tr` as alpha) and the file name
of its diffuse texture (`map_Kd`). It is created and destroyed rather than
reference counted, because nothing shares it the way compounds share
shapes. `lobj_mesh_load_obj_with_mtl()` loads an OBJ file and every MTL file
it names into one library, and `lobj_mtl_find()` maps a slot name to its
material.

The texture is a **file name, not an image**: decoding images is a
renderer's job (lib_render uses stb_image), so this library never opens it.
Other MTL properties (specular, ambient, bump maps, ...) are ignored until
something needs them.

Physical materials per triangle (friction that varies across a mesh) are
not part of this; the slots could be used for it later.

---

## 8. Mass properties

```c
typedef struct {
	/* kg */
	real mass;
	/* 0 for static/infinite-mass objects */
	real inv_mass;
	/* in shape local space */       
	lobj_vec3 center_of_mass;
	 /* about center of mass, local space */ 
	lobj_mat3 inertia;
	lobj_mat3 inv_inertia;
} lobj_mass_props;

/* Mass properties of a dynamic shape. Pure: no context needed. */
lobj_mass_props lobj_mass_props_from_shape(const lobj_shape *s, real density,
                                           lobj_result *err);

/* Mass properties of a static / infinite-mass object: everything 0. */
lobj_mass_props lobj_mass_props_static(void);
```

`lobj_mass_props_from_shape` fails with `LOBJ_ERR_INVALID_ARG` and returns
`lobj_mass_props_static()` when:

- `density` is not finite and positive (this also rejects NaN and infinity;
  implementations test `!(density > 0) || !isfinite(density)`, because
  `NaN <= 0` is false);
- any dimension is invalid. Each one is checked individually, not just the
  resulting volume (two negative box half-extents would give a positive
  volume):
  - sphere, capsule, cylinder: `radius > 0`, `half_height >= 0` (capsule) or
    `> 0` (cylinder), all finite;
  - box: every half-extent `> 0` and finite;
  - convex hull: validated when it is created (§9.2). Very small or nearly
    flat hulls are still caught by the check on the computed result below;
- the shape is a **plane** or a **triangle mesh**. Both are static-only
  (§6.1): a plane has infinite volume, and a mesh need not be closed, so it
  has no well-defined volume. Use `lobj_mass_props_static()` for them;
- the shape is a **compound with a plane or mesh child** (at any depth),
  because part of it has no defined mass;
- the shape is `LOBJ_SHAPE_NONE`;
- the **computed** result is unusable, even though every input passed the
  checks above. With `real` = `float`, valid inputs can still underflow or
  overflow: a sphere of radius `1e-20` has a volume of 0, and one of radius
  `1e20` has an infinite mass. So the function computes the inverses and
  then requires that the mass is positive and finite, and that `inv_mass` and
  every entry of `inertia` and `inv_inertia` are finite. Checking the
  computed inverses directly (rather than testing a determinant against 0)
  catches inverses that overflow, and does not falsely reject small but valid
  shapes whose determinant underflows to 0.

How each shape is computed:

- Primitives use closed-form formulas.
- Convex hulls compute mass properties by decomposing into tetrahedra
  (standard approach; Phase 2). Triangle meshes are static-only and are
  rejected as above.
- Compound shapes combine their children: each child's inertia tensor is first
  rotated into the compound's space (`R · I · Rᵀ`, where `R` is the child's
  rotation), then shifted to the compound's center of mass with the
  parallel-axis theorem. Every child must itself be valid for
  `lobj_mass_props_from_shape`.
- Inertia tensor is not diagonalized
- For infinite-mass / static objects, `inv_mass = 0` and
  `inv_inertia = 0`, obtained with `lobj_mass_props_static()`

---

## 9. Memory management

Fixed-size shapes (sphere, box, capsule, cylinder, plane) live entirely inside
`lobj_shape`, with no allocation. Variable-size shapes (hulls, meshes,
compounds) need heap memory.

### 9.1 Allocator

Heap memory is allocated with `malloc`/`free` by default. A
program that builds on the library can supply its own `lobj_allocator` through
`lobj_desc` when calling `lobj_init` (§4.2). The allocator is fixed for the
lifetime of the context (§4.4 rule 5) and must be thread-safe (§4.5).

```c
typedef struct lobj_allocator {
    void *(*alloc)(size_t size, void *user);
    void  (*free)(void *ptr, void *user);
    void  *user;
} lobj_allocator;
```

### 9.2 Sharing and reference counting

Shapes with heap data are shared by pointer, and the
**library** manages their reference count through `lobj_shape_ref` and
`lobj_shape_unref`. This is the standard C pattern (GObject's
`g_object_ref`/`g_object_unref`, cairo, CoreFoundation, FFmpeg's
`av_buffer_ref`/`av_buffer_unref`).

```c
/* Create: the new shape starts with refcount 1, owned by the caller.
 * On failure *out is set to LOBJ_SHAPE_NONE (safe to unref, does nothing).
 * Fails with LOBJ_ERR_INVALID_ARG for fewer than 4 points, non-finite
 * coordinates, or points that are all coplanar (zero volume). */
void lobj_convex_hull_create(lobj_ctx *lobj, const lobj_vec3 *points,
                             size_t count, lobj_shape *out, lobj_result *err);

/* +1. Returns an owned copy that must later be passed to lobj_shape_unref. */
lobj_shape lobj_shape_ref(lobj_ctx *lobj, const lobj_shape *s);

/* -1. Frees the heap data when the count reaches 0. Sets *s to an empty shape. */
void       lobj_shape_unref(lobj_ctx *lobj, lobj_shape *s, lobj_result *err);
```

Rules:

- **The refcount lives in the heap object** (`lobj_convex_hull`, `lobj_mesh`,
  `lobj_compound`), next to the pointer to its context. `lobj_shape` stays a
  small value type.
- **Owned vs. borrowed.** A shape returned by a `*_create` function or by
  `lobj_shape_ref` is **owned** and must be passed to `lobj_shape_unref`
  exactly once. A plain struct copy (`lobj_shape b = a;`) is **borrowed**: it
  may be used while an owner keeps the shape alive, but must never be unref'd.
  This rules out the double free that would happen if two struct copies were
  both destroyed.
- **Every `*_create` function sets `*out` on failure** to an empty shape
  (`LOBJ_SHAPE_NONE`), so callers never see an uninitialized shape. Calling
  `lobj_shape_unref` on an empty shape does nothing.
- **Fixed-size shapes behave the same way.** For spheres, boxes, capsules,
  cylinders and planes, `ref` is a plain copy and `unref` does nothing, so
  callers can treat every shape identically.
- **Compounds hold their own references to their children** (§9.3); they do
  not take ownership away from the caller.
- **Children must come from the same context as the compound.** Compound
  creation fails with `LOBJ_ERR_INVALID_ARG` if any heap-owned child was
  created with a different context (each heap object stores its context, so
  this is checked directly). Otherwise shutting down the child's context
  would leave the compound pointing at freed memory, and releasing the
  compound would free the child with the wrong allocator. Fixed-size children
  have no context and are always accepted.
- **Thread-safe.** The count is updated atomically (§4.5), so different
  threads may ref and unref the same shape.
- **No deep copy.** Shape data is immutable after creation, so two references
  behave exactly like two copies. A `lobj_shape_clone` can be added later if
  a use case appears (e.g. building a modified mesh), but nothing depends on it.
- `lobj_shape_unref` replaces the earlier `lobj_shape_destroy`. Code that never
  shares shapes simply calls create once and `unref` once.

### 9.3 Compounds and their children

A compound is built **in one call** from an array of children, each with its
own transform relative to the compound:

```c
typedef struct {
    lobj_shape     shape;   /* borrowed: the compound takes its own reference */
    lobj_transform local;   /* child placement in the compound's local space */
} lobj_compound_child;

/* Fails with LOBJ_ERR_INVALID_ARG (and sets *out to LOBJ_SHAPE_NONE) if
 * count == 0, any child is LOBJ_SHAPE_NONE, any heap-owned child was
 * created with a different context, or any child transform is invalid:
 * its position must be finite and its rotation a finite, non-zero
 * quaternion. The rotation is normalized when stored, so a zero-initialized
 * transform (quaternion 0,0,0,0) is rejected rather than silently accepted. */
void lobj_compound_create(lobj_ctx *lobj, const lobj_compound_child *children,
                          size_t count, lobj_shape *out, lobj_result *err);
```

**The compound takes a reference, not ownership.** Creating a compound calls
`lobj_shape_ref` on each child, so the compound holds **its own** reference
alongside the caller's. The caller still owns the reference it had and must
`unref` it as usual, before or after the compound; the order does not
matter. A child is freed only when its last reference is released.

```c
lobj_convex_hull_create(lobj, pts, n, &leg, &err);          /* leg: 1 (caller)       */

lobj_compound_child kids[] = { { leg, leg_transform } };
lobj_compound_create(lobj, kids, 1, &table, &err);          /* leg: 2 (+ compound)   */

lobj_shape_unref(lobj, &leg, &err);                         /* leg: 1                */
lobj_shape_unref(lobj, &table, &err);                       /* table freed; leg: 0,
                                                               freed                 */
```

This keeps one rule for every shape: **each `*_create` or `lobj_shape_ref`
made by the caller is matched by exactly one `lobj_shape_unref` from the
caller.** Nothing the caller creates is ever freed on its behalf, and a
forgotten `unref` is reported by the debug `live_objects` check at
`lobj_shutdown`.

**Compounds are immutable.** Like every other shape, a compound cannot gain or
lose children after it is created, which is what keeps sharing across threads
lock-free (§4.5). Because a compound must have at least one child, there is no
empty or partially built state for callers to check. To change a compound,
create a new one from the updated child list and `unref` the old one; this is
cheap because children are shared, not copied.

**Alternatives considered:**

- *Transferring ownership* (the compound takes over the caller's reference).
  Rejected: some objects the caller creates would then be freed by the
  library instead, breaking the "every create is matched by your own `unref`"
  rule.
- *Children owned only by the user* (the compound borrows them without a
  reference). Rejected: nothing stops a child from being freed while a
  compound still points at it, and adding or removing children later would
  make compounds mutable, so sharing them across threads would need locks.

---

## 10. Project layout, build, and testing

```
lib_objects/
├── include/lib_objects/   public headers
│   ├── real.h             shared `real` typedef
│   ├── lobj_result.h      lobj_result codes (used by math and ctx)
│   ├── lobj_ctx.h
│   ├── lobj_math.h        header-only, public
│   ├── lobj_shape.h       shapes, hulls, meshes, compounds
│   ├── lobj_material.h    header-only
│   ├── lobj_mass.h
│   ├── lobj_obj.h         OBJ loading
│   ├── lobj_mtl.h         MTL material libraries
│   └── lobj_version.h     version macros (the one place it is written)
├── src/                   implementation (.c)
├── tests/                 unit tests
├── examples/
├── docs/
│   ├── design.md          (this file)
│   ├── math.md            math conventions and edge cases
│   └── shapes.md          shapes, mass and materials: conventions
└── CMakeLists.txt
```

**Build system:** the library, tests and examples are built with **CMake**. It
works with Visual Studio, MinGW, Linux and macOS, and integrates with VS Code.

**Use as a subproject.** Other libraries (lib_render, lib_physics) include
lib_objects as a git submodule with `add_subdirectory()` and link
`lib_objects::lib_objects`. Built that way, its tests are off by default
(`LOBJ_BUILD_TESTS` defaults to on only for a top-level build) and its
Doxygen target is `lobj_docs`, so it takes no common target names.

**Version.** `lobj_version.h` holds `LOBJ_VERSION_MAJOR/MINOR/PATCH`, and
CMake reads it for `project(... VERSION)`, so the number is written once. A
consumer can check it with `#if LOBJ_VERSION < LOBJ_MAKE_VERSION(...)`.
While the major version is 0, the minor version goes up whenever the API
changes in a way that can break callers.

**Tests** live in `tests/`, one test file per module (for example
`tests/test_shape.c`), and are built and run through CMake's `ctest`. Test-only
helpers such as the preset materials (§7) also go in `tests/`.

> **🔶 DECISION D18 — Test framework**
> - **Unity** (ThrowTheSwitch) — small, popular C test framework
> - **utest.h** / **greatest** — single-header, zero setup
> - Hand-rolled `assert`-based tests
>
> **→ Suggested: a single-header framework (utest.h or greatest)** — no
> install step, easy to vendor into `tests/`.

**What to test first:** volumes and mass properties against known formulas,
AABBs of rotated shapes, support functions in axis and diagonal directions,
and floating-point tolerance helpers.

**Numeric edge cases are specified by tests, not by this note.** This note
states the rule ("fails with `LOBJ_ERR_INVALID_ARG` if the result is not
finite", "the rotation must be a finite, non-zero quaternion") but not every
input that triggers it. The exact cases are pinned down by unit tests in
`tests/`, which are the reference for them: NaN and infinite inputs, zero and
negative dimensions, `float` underflow and overflow (very small or very large
shapes), degenerate geometry (coplanar hull points, empty compounds),
zero-initialized transforms, and objects from the wrong context. When an
implementation finds a new edge case, it gets a test, and this note changes
only if the rule itself changes.

**Compiler warnings:** build with `-Wall -Wextra -Wpedantic` (GCC/Clang) or
`/W4` (MSVC), and treat warnings as errors in CI.

---

## 11. Milestones

Milestones M1–M4 match the **Phase** column of the shape table in §6.1.

1. **M0 — Skeleton:** build system, shared `real` header, math header,
   `lobj_init`/`lobj_shutdown` context, test framework, CI build.
2. **M1 — Primitives (phase 1):** sphere, box, capsule; AABB, volume, support,
   mass properties; materials. Fully tested.
3. **M2 — Cylinder and convex hulls (phase 2):** cylinder; hull construction
   from points (Quickhull), mass properties via tetrahedral decomposition,
   allocator in use.
4. **M3 — Meshes and OBJ loading (phase 3):** triangle meshes (immutable after
   creation, queried through functions), OBJ file loading into meshes.
5. **M4 — Compounds (phase 4):** compound shapes, mass properties via the
   parallel-axis theorem.
6. **M5 — Render data and planes (phase 5):** UVs and normals on meshes,
   material slots from `usemtl`, MTL libraries, the renderer-owned texture
   contract, the plane shape, version macros. Done as lib_objects 0.2.0,
   before work on lib_render starts.
7. **Then:** the physics and rendering engines build on top of M1–M5.

---

## 12. Decision summary

| ID  | Topic                     | Decision                                                  | See  |
|-----|---------------------------|-----------------------------------------------------------|------|
| D1  | Motion state              | Not in this library; transforms/dynamics live elsewhere   | §2   |
| D2  | C standard                | C17                                                       | §3   |
| D3  | Scalar precision          | Shared `typedef float real;` (switchable)                 | §3   |
| D4  | Coordinate system         | Right-handed, Y-up                                        | §3   |
| D5  | Units                     | Metric (SI)                                               | §3   |
| D6  | Symbol prefix             | `lobj_` (`LOBJ_` for constants)                           | §3   |
| D7  | Math library              | Standalone math library                                   | §2   |
| D8  | `vec3` padding / SIMD     | 3 components for now; padding may be added later          | §5   |
| D9  | First shapes              | Sphere, box, capsule (phases in §6.1)                     | §6.1 |
| D10 | Shape representation      | Tagged union                                              | §6.2 |
| D11 | Friction model            | Separate static + dynamic                                 | §7   |
| D12 | Material combining        | No helper for now                                         | §7   |
| D13 | Inertia storage           | Full 3×3, not diagonalized                                | §8   |
| D14 | Static objects            | `inv_mass = 0`, `inv_inertia = 0` via `lobj_mass_props_static()` | §8 |
| D15 | Allocation                | malloc/free default; user allocator set only at `lobj_init` | §4, §9 |
| D16 | Shared shape data         | Library-managed refcount: `lobj_shape_ref` / `lobj_shape_unref` | §9.2 |
| D19 | Context type              | `lobj_ctx`, passed as `lobj_ctx *lobj`                    | §4   |
| D20 | Threads                   | Contexts and shapes shareable; atomic counters only       | §4.5 |
| D17 | Build system              | CMake; usable as a subproject                             | §10  |
| D21 | Plane                     | Half-space `dot(n, p) <= offset`, static only, phase 5    | §6.4 |
| D22 | Texture handle            | Owned and defined by the renderer; stored, never read     | §7   |
| D23 | Mesh materials            | Named slots, one per triangle; MTL libraries map names to colors and texture file names | §7.1 |
| D24 | Version                   | `lobj_version.h`, read by CMake                           | §10  |
| D18 | Test framework            | **Open** — suggested: single-header (utest.h / greatest)  | §10  |
