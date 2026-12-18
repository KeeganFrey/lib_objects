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

/* ---- dispatch ----------------------------------------------------------- */

lobj_aabb lobj_shape_local_aabb(const lobj_shape *s)
{
    switch (s->type) {
    case LOBJ_SHAPE_SPHERE: return sphere_local_aabb(&s->sphere);
    default:                return lobj_aabb_empty();
    }
}

lobj_aabb lobj_shape_world_aabb(const lobj_shape *s, const lobj_transform *t)
{
    switch (s->type) {
    case LOBJ_SHAPE_SPHERE:
        /* Rotation does not change a sphere. */
        return lobj_aabb_from_center(t->position, lobj_vec3_splat(s->sphere.radius));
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
    default:
        return 0;
    }
}

lobj_vec3 lobj_shape_support(const lobj_shape *s, lobj_vec3 dir)
{
    switch (s->type) {
    case LOBJ_SHAPE_SPHERE: return sphere_support(&s->sphere, dir);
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
