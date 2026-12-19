#include "lobj_internal.h"

#include "lib_objects/lobj_shape.h"

#include <assert.h>

/* ---- point sets (hulls, meshes) ----------------------------------------- */

lobj_vec3 lobj__points_support(const lobj_vec3 *points, size_t count, lobj_vec3 dir)
{
    size_t best = 0;
    real best_d = lobj_vec3_dot(points[0], dir);
    for (size_t i = 1; i < count; i++) {
        real d = lobj_vec3_dot(points[i], dir);
        if (d > best_d) {
            best_d = d;
            best = i;
        }
    }
    return points[best];
}

lobj_aabb lobj__points_world_aabb(const lobj_vec3 *points, size_t count,
                                  const lobj_transform *t)
{
    lobj_aabb b = lobj_aabb_empty();
    for (size_t i = 0; i < count; i++)
        b = lobj_aabb_expand_point(&b, lobj_transform_point(t, points[i]));
    return b;
}

/* ---- sphere ------------------------------------------------------------- */

static lobj_aabb sphere_local_aabb(const lobj_sphere *sp)
{
    return lobj_aabb_from_center(lobj_vec3_zero(), lobj_vec3_splat(sp->radius));
}

static lobj_vec3 sphere_support(const lobj_sphere *sp, lobj_vec3 dir)
{
    lobj_result err;
    lobj_vec3 n = lobj_vec3_normalize(dir, &err);
    if (err != LOBJ_OK)
        n = lobj_vec3_make(0, 1, 0); /* any surface point will do */
    return lobj_vec3_scale(n, sp->radius);
}

/* ---- box ---------------------------------------------------------------- */

static lobj_aabb box_local_aabb(const lobj_box *b)
{
    return lobj_aabb_from_center(lobj_vec3_zero(), b->half_extents);
}

/* +1 for x >= 0 (including -0 and zero directions), else -1. */
static real sign_pos(real x)
{
    return x < 0 ? (real)-1 : (real)1;
}

static lobj_vec3 box_support(const lobj_box *b, lobj_vec3 dir)
{
    /* The corner in the octant of dir. */
    return lobj_vec3_make(sign_pos(dir.x) * b->half_extents.x,
                          sign_pos(dir.y) * b->half_extents.y,
                          sign_pos(dir.z) * b->half_extents.z);
}

/* ---- capsule ------------------------------------------------------------ */

static lobj_aabb capsule_local_aabb(const lobj_capsule *c)
{
    return lobj_aabb_from_center(
        lobj_vec3_zero(),
        lobj_vec3_make(c->radius, c->half_height + c->radius, c->radius));
}

static lobj_aabb capsule_world_aabb(const lobj_capsule *c, const lobj_transform *t)
{
    /* Box around the two end points of the core segment, grown by radius. */
    lobj_vec3 a = lobj_transform_point(t, lobj_vec3_make(0, c->half_height, 0));
    lobj_vec3 b = lobj_transform_point(t, lobj_vec3_make(0, -c->half_height, 0));
    lobj_vec3 r = lobj_vec3_splat(c->radius);
    return lobj_aabb_make(lobj_vec3_sub(lobj_vec3_min(a, b), r),
                          lobj_vec3_add(lobj_vec3_max(a, b), r));
}

static lobj_vec3 capsule_support(const lobj_capsule *c, lobj_vec3 dir)
{
    /* Support of the core segment plus support of the sphere. */
    lobj_sphere sp = { c->radius };
    lobj_vec3 p = sphere_support(&sp, dir);
    p.y += sign_pos(dir.y) * c->half_height;
    return p;
}

/* ---- cylinder ----------------------------------------------------------- */

static lobj_aabb cylinder_local_aabb(const lobj_cylinder *c)
{
    return lobj_aabb_from_center(
        lobj_vec3_zero(), lobj_vec3_make(c->radius, c->half_height, c->radius));
}

/* Exact: along world axis i the cylinder reaches h |a_i| from its unit
 * axis a, plus r sqrt(1 - a_i^2) from the rim of a cap (the cap disk's
 * extent). sqrt(1 - a_i^2) is computed as sqrt(a_j^2 + a_k^2): the same for
 * a unit axis, but without the cancellation that turns a rounding error of
 * 1e-7 in a_i^2 into an extent error of 3e-4 when a_i is near 1. */
static real cylinder_extent(real ai, real aj, real ak, real r, real h)
{
    return h * lobj_real_abs(ai) + r * lobj_real_sqrt(aj * aj + ak * ak);
}

static lobj_aabb cylinder_world_aabb(const lobj_cylinder *c, const lobj_transform *t)
{
    lobj_vec3 a = lobj_transform_direction(t, lobj_vec3_make(0, 1, 0));
    real r = c->radius, h = c->half_height;
    lobj_vec3 e = lobj_vec3_make(cylinder_extent(a.x, a.y, a.z, r, h),
                                 cylinder_extent(a.y, a.z, a.x, r, h),
                                 cylinder_extent(a.z, a.x, a.y, r, h));
    return lobj_aabb_from_center(t->position, e);
}

static lobj_vec3 cylinder_support(const lobj_cylinder *c, lobj_vec3 dir)
{
    /* A point on the rim of the cap facing dir. With no sideways component
     * the cap center is just as far, and is returned. */
    lobj_result err;
    lobj_vec3 radial = lobj_vec3_normalize(lobj_vec3_make(dir.x, 0, dir.z), &err);
    lobj_vec3 p = lobj_vec3_scale(radial, c->radius); /* zero on failure */
    p.y = sign_pos(dir.y) * c->half_height;
    return p;
}

/* ---- plane (half-space dot(n, p) <= d) --------------------------------- */

/* Box of the half-space with normal n and offset d: infinite, except along
 * an axis that n lies exactly on, where the side n points to is bounded. */
static lobj_aabb halfspace_aabb(lobj_vec3 n, real d)
{
    const real inf = (real)INFINITY;
    lobj_aabb b = lobj_aabb_make(lobj_vec3_splat(-inf), lobj_vec3_splat(inf));
    real c[3] = { n.x, n.y, n.z };
    real *mn[3] = { &b.min.x, &b.min.y, &b.min.z };
    real *mx[3] = { &b.max.x, &b.max.y, &b.max.z };
    for (int i = 0; i < 3; i++) {
        if (c[i] != 0 && c[(i + 1) % 3] == 0 && c[(i + 2) % 3] == 0) {
            /* c_i * x_i <= d */
            real bound = d / c[i];
            if (c[i] > 0)
                *mx[i] = bound;
            else
                *mn[i] = bound;
        }
    }
    return b;
}

static lobj_aabb plane_world_aabb(const lobj_plane *pl, const lobj_transform *t)
{
    /* Placed plane: normal R n, through the placed point t(d n). */
    lobj_vec3 n = lobj_transform_direction(t, pl->normal);
    lobj_vec3 p = lobj_transform_point(t, lobj_vec3_scale(pl->normal, pl->offset));
    return halfspace_aabb(n, lobj_vec3_dot(n, p));
}

/* inf * sign(x) per component, or base where x is 0. */
static real toward(real x, real base)
{
    return x > 0 ? (real)INFINITY : x < 0 ? -(real)INFINITY : base;
}

static lobj_vec3 plane_support(const lobj_plane *pl, lobj_vec3 dir)
{
    lobj_vec3 n = pl->normal;
    lobj_vec3 base = lobj_vec3_scale(n, pl->offset);
    real along = lobj_vec3_dot(dir, n);
    lobj_vec3 in_plane = lobj_vec3_sub(dir, lobj_vec3_scale(n, along));
    /* Treat dir as the normal when its sideways part is only rounding. */
    const real eps = (real)(sizeof(real) == sizeof(float) ? 1e-6 : 1e-14);
    bool sideways = lobj_vec3_length_sq(in_plane) > eps * eps * lobj_vec3_length_sq(dir);
    lobj_vec3 u;
    if (along > 0 && !sideways)
        return base;            /* every boundary point is as far: the nearest */
    else if (along > 0 || (along == 0 && sideways))
        u = in_plane;           /* slide along the boundary */
    else
        u = dir;                /* into the solid, without end (or dir is 0) */
    return lobj_vec3_make(toward(u.x, base.x), toward(u.y, base.y), toward(u.z, base.z));
}

/* ---- dispatch ----------------------------------------------------------- */

lobj_aabb lobj_shape_local_aabb(const lobj_shape *s)
{
    switch (s->type) {
    case LOBJ_SHAPE_SPHERE: return sphere_local_aabb(&s->sphere);
    case LOBJ_SHAPE_BOX:    return box_local_aabb(&s->box);
    case LOBJ_SHAPE_CAPSULE: return capsule_local_aabb(&s->capsule);
    case LOBJ_SHAPE_CYLINDER: return cylinder_local_aabb(&s->cylinder);
    case LOBJ_SHAPE_PLANE:  return halfspace_aabb(s->plane.normal, s->plane.offset);
    case LOBJ_SHAPE_CONVEX_HULL: return s->hull->aabb;
    case LOBJ_SHAPE_MESH:        return s->mesh->aabb;
    case LOBJ_SHAPE_COMPOUND:    return s->compound->aabb;
    default:                return lobj_aabb_empty();
    }
}

lobj_aabb lobj_shape_world_aabb(const lobj_shape *s, const lobj_transform *t)
{
    switch (s->type) {
    case LOBJ_SHAPE_SPHERE:
        /* Rotation does not change a sphere. */
        return lobj_aabb_from_center(t->position, lobj_vec3_splat(s->sphere.radius));
    case LOBJ_SHAPE_BOX: {
        /* Exact for a box: its corners are the extreme points. */
        lobj_aabb local = box_local_aabb(&s->box);
        return lobj_aabb_transform(&local, t);
    }
    case LOBJ_SHAPE_CAPSULE:
        return capsule_world_aabb(&s->capsule, t);
    case LOBJ_SHAPE_CYLINDER:
        return cylinder_world_aabb(&s->cylinder, t);
    case LOBJ_SHAPE_PLANE:
        return plane_world_aabb(&s->plane, t);
    case LOBJ_SHAPE_CONVEX_HULL:
        return lobj__points_world_aabb(s->hull->vertices, s->hull->vertex_count, t);
    case LOBJ_SHAPE_MESH:
        return lobj__points_world_aabb(s->mesh->vertices, s->mesh->vertex_count, t);
    case LOBJ_SHAPE_COMPOUND:
        return lobj__compound_world_aabb(s->compound, t);
    default:
        return lobj_aabb_empty();
    }
}

real lobj_shape_volume(const lobj_shape *s)
{
    switch (s->type) {
    /* Primitives in double, so that r^3 neither underflows nor loses
     * precision before the result is rounded to `real` (see lobj_mass.c). */
    case LOBJ_SHAPE_SPHERE: {
        double r = s->sphere.radius;
        return lobj__real_from_double(4.0 / 3 * LOBJ_PI_D * r * r * r);
    }
    case LOBJ_SHAPE_BOX: {
        lobj_vec3 h = s->box.half_extents;
        return lobj__real_from_double(8.0 * h.x * h.y * h.z);
    }
    case LOBJ_SHAPE_CAPSULE: {
        double r = s->capsule.radius, h = s->capsule.half_height;
        return lobj__real_from_double(LOBJ_PI_D * r * r * (2 * h + 4.0 / 3 * r));
    }
    case LOBJ_SHAPE_CYLINDER: {
        double r = s->cylinder.radius, h = s->cylinder.half_height;
        return lobj__real_from_double(LOBJ_PI_D * r * r * 2 * h);
    }
    case LOBJ_SHAPE_PLANE:
        return (real)INFINITY; /* the half-space behind it */
    case LOBJ_SHAPE_CONVEX_HULL:
        return s->hull->volume;
    case LOBJ_SHAPE_COMPOUND:
        return s->compound->volume;
    default:
        return 0;
    }
}

lobj_vec3 lobj_shape_support(const lobj_shape *s, lobj_vec3 dir)
{
    switch (s->type) {
    case LOBJ_SHAPE_SPHERE: return sphere_support(&s->sphere, dir);
    case LOBJ_SHAPE_BOX:    return box_support(&s->box, dir);
    case LOBJ_SHAPE_CAPSULE: return capsule_support(&s->capsule, dir);
    case LOBJ_SHAPE_CYLINDER: return cylinder_support(&s->cylinder, dir);
    case LOBJ_SHAPE_PLANE:  return plane_support(&s->plane, dir);
    case LOBJ_SHAPE_CONVEX_HULL:
        return lobj__points_support(s->hull->vertices, s->hull->vertex_count, dir);
    case LOBJ_SHAPE_MESH:
        /* The support of a mesh is that of its convex hull: a vertex. */
        return lobj__points_support(s->mesh->vertices, s->mesh->vertex_count, dir);
    case LOBJ_SHAPE_COMPOUND:
        return lobj__compound_support(s->compound, dir);
    default:                return lobj_vec3_zero();
    }
}

/* ---- reference counting ------------------------------------------------- */

lobj__object *lobj__shape_object(const lobj_shape *s)
{
    switch (s->type) {
    case LOBJ_SHAPE_CONVEX_HULL: return &s->hull->base;
    case LOBJ_SHAPE_MESH:        return &s->mesh->base;
    case LOBJ_SHAPE_COMPOUND:    return &s->compound->base;
    default:                     return NULL;
    }
}

static void destroy(lobj_shape *s)
{
    switch (s->type) {
    case LOBJ_SHAPE_CONVEX_HULL: lobj__hull_destroy(s->hull); break;
    case LOBJ_SHAPE_MESH:        lobj__mesh_destroy(s->mesh); break;
    case LOBJ_SHAPE_COMPOUND:    lobj__compound_destroy(s->compound); break;
    default:                     break;
    }
}

lobj_shape lobj_shape_ref(lobj_ctx *lobj, const lobj_shape *s)
{
    lobj__object *o = lobj__shape_object(s);
    if (o) {
        assert(o->lobj == lobj); /* §4.4 rule 2 */
        /* Relaxed is enough: the caller already holds a reference, so the
         * object cannot be freed concurrently. */
        atomic_fetch_add_explicit(&o->refcount, 1, memory_order_relaxed);
    }
    (void)lobj;
    return *s;
}

void lobj_shape_unref(lobj_ctx *lobj, lobj_shape *s, lobj_result *err)
{
    assert(err != NULL);
    lobj__object *o = lobj__shape_object(s);
    if (o) {
        if (o->lobj != lobj) {
            *err = LOBJ_ERR_INVALID_ARG; /* would free with the wrong allocator */
            return;
        }
        /* acq_rel: the thread that frees must see every other thread's
         * last use of the object. */
        if (atomic_fetch_sub_explicit(&o->refcount, 1, memory_order_acq_rel) == 1)
            destroy(s);
    }
    *s = lobj_shape_none();
    *err = LOBJ_OK;
}
