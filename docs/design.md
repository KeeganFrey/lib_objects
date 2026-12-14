# lib_objects — Design Note

**Status:** Draft v0.2 — with user edits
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
- To use the library, a `lobj_init()` call is made setting up a `struct lobj`.
  This allows for shared access to library-lifetime objects such as
  user-defined allocators. See [§4](#4-library-context-struct-lobj).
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

## 4. Library context (`struct lobj`)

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

```c
typedef struct lobj lobj;              /* opaque: contents live in the .c file */

typedef struct {
    /* NULL = default malloc/free. Copied into the context at init. */
    const lobj_allocator *allocator;
    /* Future: log callback, tolerances, debug flags, ... */
} lobj_desc;

/* desc may be NULL to use all defaults. Returns NULL on failure. */
lobj *lobj_init(const lobj_desc *desc, lobj_result *err);

/* Frees the context. All objects created with it must already be destroyed. */
void  lobj_shutdown(lobj *lobj);
```

The context itself is allocated with the allocator given in `desc`, so a
program that supplies its own allocator never sees a hidden `malloc`.

The struct is **opaque** (its contents are only defined in the `.c` file).
Users configure it through `lobj_desc` at init. Fields can then be added or
reordered later without breaking code that uses the library.

### 4.3 Contents (initial)

| Field          | Purpose                                                  |
|----------------|----------------------------------------------------------|
| `allocator`    | Copy of the user allocator, or the malloc/free default   |
| `live_objects` | Debug builds only: count of live heap objects, checked at shutdown to catch leaks |

Candidates for later: a log/error callback, default geometric tolerances (e.g.
the epsilon used when building convex hulls), and allocation statistics.

### 4.4 Rules

1. **Only functions that need it take it.** Functions that allocate, free, or
   read library-wide settings take `lobj *lobj` as their **first** parameter.
   Pure functions (math, volume, AABB, support, mass properties of primitives)
   do **not**, so they stay usable anywhere and can be `static inline`.
2. **Same context for create and destroy.** An object must be destroyed or
   released with the context that created it. The context must outlive every
   object created from it. Debug builds assert this at `lobj_shutdown`.
3. **Shared objects.** Retaining and releasing a refcounted shape (§9) takes
   the context, because the final release frees memory.
4. **Multiple contexts are allowed**, for example a separate context with an
   arena allocator for a level loader. Objects are never moved between
   contexts.
5. **Thread safety.** The context is read-only after `lobj_init`, so it may be
   shared between threads. The allocator must itself be thread-safe if
   library functions are called from several threads at once. Any mutable
   state added later (statistics, debug counters) must be atomic.

### 4.5 Example

```c
lobj_result err;
lobj *lobj = lobj_init(NULL, &err);        /* default allocator */
if (!lobj) { /* handle err */ }

lobj_shape hull;
lobj_convex_hull_create(lobj, points, count, &hull, &err);

lobj_aabb box = lobj_shape_local_aabb(&hull);  /* pure: no context needed */

lobj_shape_destroy(lobj, &hull, &err);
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
	LOBJ_SHAPE_SPHERE,
	LOBJ_SHAPE_BOX,
	LOBJ_SHAPE_CAPSULE,
	LOBJ_SHAPE_CONVEX_HULL,
	LOBJ_SHAPE_MESH,
	LOBJ_SHAPE_COMPOUND,
	LOBJ_SHAPE_COUNT
} lobj_shape_type;

typedef struct { real radius; }					lobj_sphere;
typedef struct { lobj_vec3 half_extents; }			lobj_box;
typedef struct { real radius, half_height; }		lobj_capsule;
typedef struct lobj_convex_hull lobj_convex_hull;	/* opaque, heap-owned */
typedef struct lobj_mesh        lobj_mesh;			/* opaque, heap-owned */

typedef struct {
	lobj_shape_type type;
	union {
		lobj_sphere			sphere;
		lobj_box			box;
		lobj_capsule		capsule;
		lobj_convex_hull	*hull;
		lobj_mesh			*mesh;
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

lobj_mass_props lobj_mass_props_from_shape(const lobj_shape *s, real density);
```

- Primitives use closed-form formulas.
- Convex hulls / meshes compute mass properties by decomposing into
  tetrahedra (standard approach; Phase 2+).
- Compound shapes combine children with the parallel-axis theorem.
- **✅ DECIDED:** Inertia tensor is not diagonalized
- **✅ DECIDED:** For infinite-mass / static objects, `inv_mass = 0` and
  `inv_inertia = 0`

---

## 9. Memory management

Fixed-size shapes (sphere, box, capsule) live entirely inside `lobj_shape` — no
allocation. Variable-size shapes (hulls, meshes, compounds) need heap memory.
**✅ DECIDED:** This heap memory allocation defaults to malloc/free but
something that builds on the library can use the `struct lobj_allocator` to set
a different alloc/free. **✅ DECIDED:** If an object is to be duplicated, it is
shared via pointer with a refcount and managed by the user.

```c
typedef struct {
    void *(*alloc)(size_t size, void *user);
    void  (*free)(void *ptr, void *user);
    void  *user;
} lobj_allocator;

void lobj_convex_hull_create(lobj *lobj, const lobj_vec3 *points,
                             size_t count, lobj_shape *out, lobj_result *err);
void lobj_shape_destroy(lobj *lobj, lobj_shape *s, lobj_result *err);
```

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
| D14 | Static objects            | `inv_mass = 0`, `inv_inertia = 0`                         | §8   |
| D15 | Allocation                | malloc/free default; user allocator via `lobj_init`       | §4, §9 |
| D16 | Shared shape data         | Shared pointer, refcounted, user-managed                  | §9   |
| D17 | Build system              | **Open** — suggested: CMake                               | §10  |
| D18 | Test framework            | **Open** — suggested: single-header (utest.h / greatest)  | §10  |
