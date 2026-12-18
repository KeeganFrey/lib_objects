#include "lobj_internal.h"

#include "lib_objects/lobj_shape.h"

#include <assert.h>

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

/* ---- dispatch ----------------------------------------------------------- */

lobj_aabb lobj_shape_local_aabb(const lobj_shape *s)
{
    switch (s->type) {
    case LOBJ_SHAPE_SPHERE: return sphere_local_aabb(&s->sphere);
    case LOBJ_SHAPE_BOX:    return box_local_aabb(&s->box);
    case LOBJ_SHAPE_CAPSULE: return capsule_local_aabb(&s->capsule);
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
    default:
        return lobj_aabb_empty();
    }
}

real lobj_shape_volume(const lobj_shape *s)
{
    switch (s->type) {
    case LOBJ_SHAPE_SPHERE: {
        real r = s->sphere.radius;
        return (real)4 / 3 * LOBJ_PI * r * r * r;
    }
    case LOBJ_SHAPE_BOX: {
        lobj_vec3 h = s->box.half_extents;
        return 8 * h.x * h.y * h.z;
    }
    case LOBJ_SHAPE_CAPSULE: {
        real r = s->capsule.radius, h = s->capsule.half_height;
        return LOBJ_PI * r * r * (2 * h + (real)4 / 3 * r);
    }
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
    default:                return lobj_vec3_zero();
    }
}

/* ---- reference counting ------------------------------------------------- */

lobj_shape lobj_shape_ref(lobj_ctx *lobj, const lobj_shape *s)
{
    (void)lobj; /* fixed-size shapes have no context */
    return *s;
}

void lobj_shape_unref(lobj_ctx *lobj, lobj_shape *s, lobj_result *err)
{
    assert(err != NULL);
    (void)lobj;
    *s = lobj_shape_none();
    *err = LOBJ_OK;
}
