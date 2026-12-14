# lib_objects — Design Note

**Status:** Draft v0.3 — context, refcounting and thread safety
**Language:** C
**Target:** Library for handling object geometry and properties

> **How to use this document**
> Sections marked **🔶 DECISION** need your input. Each lists the options and a
> suggested default (**→ Suggested**). Accept it, change it, or write your own,
> then replace the marker with **✅ DECIDED:** and your choice.
> A summary of all open decisions is in [§12](#12-decision-summary).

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
- **✅ DECIDED:** Standalone math library

**Non-goals (for now)**
- Collision detection between pairs of shapes (narrow phase)
- Broad phase / spatial partitioning
- Constraint solving, integration, time stepping
- Rendering
- Non-OBJ files (glTF, etc.)
- Soft bodies, fluids, cloth
**✅ DECIDED:**
- Transforms and dynamic characteristics of the objects will be in other libraries

---

## 3. Conventions

**✅ DECIDED:** The library is written in C17. All compiled programs should have
the .exe extension on Windows and .x on Linux/macOS. **✅ DECIDED:** All
non-integer numbers are a typedef `real` in place of float or double; if floating point
accuracy errors are found this will make it easy to switch to double or a more
exotic system like Q24.8. This should also help to keep all of the
libraries/engines the same by having them not define `real` multiple times. All
matrices will be column major and act on column vectors. **✅ DECIDED:** Any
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
- Functions take inputs by `const` pointer for structs larger than a `vec4`,
  return small values by value
- No global mutable state
- Functions that can fail (allocation, invalid input, etc.) have a
`lobj_result *err` pointer passed in. The `lobj_result` enum will have values
`LOBJ_OK` == 0, `LOBJ_ERR_OUT_OF_MEMORY`, `LOBJ_ERR_INVALID_ARG` as well as
anything else found to be needed during development.

The library will also contain a test suite to make sure that APIs meet the
specifications set out and new changes do not break the already merged code.
These tests will be standalone C unless the library exposes a Python API,
in which case pytest will be used.

**✅ DECIDED:** For the implementation, the simulation and coordinates will use
the right-hand rule convention. Y will be up/down. **✅ DECIDED:** The units will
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

**✅ DECIDED:** contexts and shapes may be shared across threads.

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
**✅ DECIDED:** Note: padding may be added to vec3 if needed in the future.

`real` is deliberately **not** prefixed: it is shared by all of the
libraries/engines (§3). It should live in one small shared header (e.g.
`real.h`) that each library includes, so it is only defined in one place.
Everything else is specific to this library and uses the `lobj_` prefix.

```c
typedef float real;                     /* shared; see above */

typedef struct { real x, y, z, w; }		lobj_quat;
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
**✅ DECIDED:**
| Shape        | Parameters                              | Size     | Phase |
|--------------|-----------------------------------------|----------|-------|
| Sphere       | radius                                  | fixed    | 1     |
| Box          | half-extents (x, y, z)                  | fixed    | 1     |
| Capsule      | radius, half-height (along local Y)     | fixed    | 1     |
| Cylinder     | radius, half-height                     | fixed    | 2     |
| Convex hull  | vertices (+ faces/edges for collision)  | variable | 2     |
| .obj file    | vertices, indices (static after load)   | variable | 3     |
| Triangle mesh| vertices, indices (static only)         | variable | 3     |
| Compound     | list of (child shape, local transform)  | variable | 4     |
| Plane        | normal, offset (infinite, static only)  | fixed    | ?     |

### 6.2 Representation

**✅ DECIDED:** option (a):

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
/* Points p with dot(normal, p) == offset; normal is unit length. */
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

---

## 7. Materials
**✅ DECIDED:** Dynamic + static friction
**✅ DECIDED:** No combine helper at the moment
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
	lobj_vec4 color;          /* rgba */
	/* Not sure on this one at the moment. This will likely need to be loaded
     * from a file.
     */
	void *texture;
} lobj_render_material;

```
Test files will have access to preset materials. If required, these may be
changed to allow per triangle values of friction.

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

- `density <= 0`, or the shape has zero volume (would divide by zero in
  `inv_mass = 1 / mass`);
- the shape is a **plane** or a **triangle mesh**. Both are static-only
  (§6.1): a plane has infinite volume, and a mesh need not be closed, so it
  has no well-defined volume. Use `lobj_mass_props_static()` for them;
- the shape is `LOBJ_SHAPE_NONE`.

- Primitives use closed-form formulas.
- Convex hulls / meshes compute mass properties by decomposing into
  tetrahedra (standard approach; Phase 2+).
- Compound shapes combine children with the parallel-axis theorem.
- **✅ DECIDED:** Inertia tensor is not diagonalized
- **✅ DECIDED:** For infinite-mass / static objects, `inv_mass = 0` and
  `inv_inertia = 0`, obtained with `lobj_mass_props_static()`

---

## 9. Memory management

Fixed-size shapes (sphere, box, capsule, cylinder, plane) live entirely inside
`lobj_shape`, with no allocation. Variable-size shapes (hulls, meshes,
compounds) need heap memory.

### 9.1 Allocator

**✅ DECIDED:** Heap memory is allocated with `malloc`/`free` by default. A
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

**✅ DECIDED:** Shapes with heap data are shared by pointer, and the
**library** manages their reference count through `lobj_shape_ref` and
`lobj_shape_unref`. This is the standard C pattern (GObject's
`g_object_ref`/`g_object_unref`, cairo, CoreFoundation, FFmpeg's
`av_buffer_ref`/`av_buffer_unref`).

```c
/* Create: the new shape starts with refcount 1, owned by the caller. */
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
- **Fixed-size shapes behave the same way.** For spheres, boxes, capsules,
  cylinders and planes, `ref` is a plain copy and `unref` does nothing, so
  callers can treat every shape identically.
- **Compounds own references to their children.** Creating a compound refs
  each child; releasing the compound unrefs them.
- **Thread-safe.** The count is updated atomically (§4.5), so different
  threads may ref and unref the same shape.
- **No deep copy.** Shape data is immutable after creation, so two references
  behave exactly like two copies. A `lobj_shape_clone` can be added later if
  a use case appears (e.g. building a modified mesh), but nothing depends on it.
- `lobj_shape_unref` replaces the earlier `lobj_shape_destroy`. Code that never
  shares shapes simply calls create once and `unref` once.

---

## 10. Project layout, build, and testing

```
lib_objects/
├── include/lib_objects/   public headers
│   ├── lobj_math.h
│   ├── lobj_shape.h
│   ├── lobj_material.h
│   └── lobj_mass.h
├── src/                   implementation (.c)
├── tests/                 unit tests
├── examples/
├── docs/
│   └── design.md          (this file)
└── CMakeLists.txt
```

> **🔶 DECISION D17 — Build system**
> - **CMake** — de facto standard, works with Visual Studio, MinGW, Linux, macOS
> - Plain Makefile — simpler, but awkward on Windows
> - Meson — clean, less common
>
> **→ Suggested: CMake.** You're on Windows; CMake integrates with Visual
> Studio / VS Code and everything else.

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
6. **Then:** the physics and rendering engines build on top of M1/M2.

The plane shape has no phase yet.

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
| D17 | Build system              | **Open** — suggested: CMake                               | §10  |
| D18 | Test framework            | **Open** — suggested: single-header (utest.h / greatest)  | §10  |
