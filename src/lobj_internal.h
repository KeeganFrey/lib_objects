/* Private to the library: the context layout, allocation helpers and the
 * layout of the heap-owned shapes. */
#ifndef LOBJ_INTERNAL_H
#define LOBJ_INTERNAL_H

#include "lib_objects/lobj_ctx.h"
#include "lib_objects/lobj_shape.h"

#include <float.h>
#include <math.h>
#include <stdatomic.h>
#include <stdint.h>
#include <string.h>

struct lobj_ctx {
    /* Copy of the user allocator, or the malloc/free default. Never changes
     * after lobj_init (§4.4 rule 5), so it is read without locks. */
    lobj_allocator allocator;
#ifndef NDEBUG
    /* Live heap objects created with this context; must be 0 at shutdown. */
    atomic_size_t live_objects;
#endif
};

static inline void *lobj__alloc(lobj_ctx *lobj, size_t size)
{
    return lobj->allocator.alloc(size, lobj->allocator.user);
}

static inline void lobj__free(lobj_ctx *lobj, void *ptr)
{
    if (ptr)
        lobj->allocator.free(ptr, lobj->allocator.user);
}

/* Allocates count * size bytes, or returns NULL if that overflows or the
 * allocator fails. */
static inline void *lobj__alloc_array(lobj_ctx *lobj, size_t count, size_t size)
{
    if (size != 0 && count > SIZE_MAX / size)
        return NULL;
    size_t bytes = count * size;
    return lobj__alloc(lobj, bytes > 0 ? bytes : 1);
}

/* Makes room for at least `need` elements of `size` bytes in *ptr, which
 * holds *cap. The allocator has no realloc, so this allocates, copies and
 * frees. Returns false (leaving *ptr and *cap unchanged) on overflow or
 * allocation failure. */
static inline bool lobj__reserve(lobj_ctx *lobj, void **ptr, size_t *cap,
                                 size_t need, size_t size)
{
    if (need <= *cap)
        return true;
    size_t new_cap = *cap ? *cap : 16;
    while (new_cap < need) {
        if (new_cap > SIZE_MAX / 2)
            return false;
        new_cap *= 2;
    }
    void *p = lobj__alloc_array(lobj, new_cap, size);
    if (!p)
        return false;
    if (*ptr) {
        memcpy(p, *ptr, *cap * size);
        lobj__free(lobj, *ptr);
    }
    *ptr = p;
    *cap = new_cap;
    return true;
}

/* Pi in double, for computations done in double. */
#define LOBJ_PI_D 3.14159265358979323846

/* d converted to `real`, or +/-infinity if it is beyond the range of
 * `real`. A plain cast of an out-of-range double to float is undefined
 * behavior (C17 6.3.1.5). NaN stays NaN. */
static inline real lobj__real_from_double(double d)
{
    const double max = sizeof(real) == sizeof(float) ? (double)FLT_MAX : DBL_MAX;
    if (d > max)
        return (real)INFINITY;
    if (d < -max)
        return -(real)INFINITY;
    return (real)d;
}

/* Call when a heap object (hull, mesh, compound) is created / finally freed. */
static inline void lobj__object_created(lobj_ctx *lobj)
{
#ifndef NDEBUG
    atomic_fetch_add_explicit(&lobj->live_objects, 1, memory_order_relaxed);
#else
    (void)lobj;
#endif
}

static inline void lobj__object_destroyed(lobj_ctx *lobj)
{
#ifndef NDEBUG
    atomic_fetch_sub_explicit(&lobj->live_objects, 1, memory_order_relaxed);
#else
    (void)lobj;
#endif
}

/* ---- heap-owned shapes (§9.2) ------------------------------------------- */

/* First member of every heap shape: its context and reference count. */
typedef struct {
    lobj_ctx     *lobj;
    atomic_size_t refcount;
} lobj__object;

static inline void lobj__object_init(lobj__object *o, lobj_ctx *lobj)
{
    o->lobj = lobj;
    atomic_init(&o->refcount, 1);
    lobj__object_created(lobj);
}

/* The header of a heap shape, or NULL for a fixed-size or empty shape. */
lobj__object *lobj__shape_object(const lobj_shape *s);

/* Convex hull. Allocated as one block: this struct, then the vertices, then
 * the indices. Immutable after creation. */
struct lobj_convex_hull {
    lobj__object base;
    size_t       vertex_count;
    size_t       triangle_count;
    lobj_vec3   *vertices;     /* vertex_count */
    uint32_t    *indices;      /* 3 * triangle_count, counter-clockwise
                                  seen from outside */
    lobj_aabb    aabb;         /* local */
    real         volume;
    lobj_vec3    centroid;     /* center of mass for uniform density */
    lobj_mat3    unit_inertia; /* about the centroid, for density 1 */
};

void lobj__hull_destroy(lobj_convex_hull *h);

/* Triangle mesh. One block: this struct, then the real arrays (vertices,
 * normals, uvs), then the index arrays, so each array is aligned for its
 * type. Immutable after creation. */
struct lobj_mesh {
    lobj__object base;
    size_t       vertex_count;
    size_t       triangle_count;
    size_t       uv_count;       /* 0 if none */
    size_t       normal_count;   /* 0 if none */
    lobj_vec3   *vertices;       /* vertex_count */
    uint32_t    *indices;        /* 3 * triangle_count */
    lobj_vec2   *uvs;            /* uv_count, or NULL */
    uint32_t    *uv_indices;     /* 3 * triangle_count, or NULL */
    lobj_vec3   *normals;        /* normal_count, or NULL */
    uint32_t    *normal_indices; /* 3 * triangle_count, or NULL */
    lobj_aabb    aabb;           /* local */
};

void lobj__mesh_destroy(lobj_mesh *m);

/* Compound. One block: this struct, then the children. Each child shape is
 * a reference owned by the compound. Immutable after creation. */
struct lobj_compound {
    lobj__object         base;
    size_t               count;
    lobj_compound_child *children; /* count, rotations normalized */
    lobj_aabb            aabb;     /* local */
    real                 volume;   /* sum of the children's volumes */
};

void lobj__compound_destroy(lobj_compound *c);
lobj_aabb lobj__compound_world_aabb(const lobj_compound *c, const lobj_transform *t);
lobj_vec3 lobj__compound_support(const lobj_compound *c, lobj_vec3 dir);

/* Support point of a set of points: the first point with the largest dot
 * product with dir. count must be > 0. */
lobj_vec3 lobj__points_support(const lobj_vec3 *points, size_t count, lobj_vec3 dir);

/* Box around a set of points after transforming them by t. */
lobj_aabb lobj__points_world_aabb(const lobj_vec3 *points, size_t count,
                                  const lobj_transform *t);

#endif /* LOBJ_INTERNAL_H */
