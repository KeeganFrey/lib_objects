/* Compound shapes (design note §8, §9.3, phase 4). */
#include "lobj_internal.h"

#include <assert.h>

/* A child shape type that can go into a compound. The plane has no
 * implementation yet (§11), so it is rejected like an unknown type. */
static bool valid_child_type(lobj_shape_type t)
{
    return t > LOBJ_SHAPE_NONE && t < LOBJ_SHAPE_COUNT && t != LOBJ_SHAPE_PLANE;
}

void lobj_compound_create(lobj_ctx *lobj, const lobj_compound_child *children,
                          size_t count, lobj_shape *out, lobj_result *err)
{
    assert(lobj != NULL && out != NULL && err != NULL);
    *out = lobj_shape_none();
    if (count == 0 || !children) {
        *err = LOBJ_ERR_INVALID_ARG;
        return;
    }

    /* Validate everything before taking any reference, so a failure leaves
     * every child's refcount unchanged. */
    for (size_t i = 0; i < count; i++) {
        const lobj_compound_child *ch = &children[i];
        if (!valid_child_type(ch->shape.type) || !lobj_vec3_is_finite(ch->local.position)) {
            *err = LOBJ_ERR_INVALID_ARG;
            return;
        }
        lobj__object *o = lobj__shape_object(&ch->shape);
        if (o && o->lobj != lobj) {
            *err = LOBJ_ERR_INVALID_ARG; /* §9.2: same context only */
            return;
        }
        lobj_result qerr;
        lobj_quat_normalize(ch->local.rotation, &qerr);
        if (qerr != LOBJ_OK) {
            *err = LOBJ_ERR_INVALID_ARG; /* zero or non-finite rotation */
            return;
        }
    }

    if (count > (SIZE_MAX - sizeof(lobj_compound)) / sizeof(lobj_compound_child)) {
        *err = LOBJ_ERR_OUT_OF_MEMORY;
        return;
    }
    lobj_compound *c = lobj__alloc(lobj, sizeof(lobj_compound) +
                                             count * sizeof(lobj_compound_child));
    if (!c) {
        *err = LOBJ_ERR_OUT_OF_MEMORY;
        return;
    }
    c->count = count;
    c->children = (lobj_compound_child *)(c + 1);
    c->aabb = lobj_aabb_empty();
    c->volume = 0;
    for (size_t i = 0; i < count; i++) {
        lobj_compound_child *ch = &c->children[i];
        lobj_result qerr;
        ch->shape = lobj_shape_ref(lobj, &children[i].shape);
        ch->local.position = children[i].local.position;
        ch->local.rotation = lobj_quat_normalize(children[i].local.rotation, &qerr);
        lobj_aabb b = lobj_shape_world_aabb(&ch->shape, &ch->local);
        c->aabb = lobj_aabb_union(&c->aabb, &b);
        c->volume += lobj_shape_volume(&ch->shape);
    }
    lobj__object_init(&c->base, lobj);

    out->type = LOBJ_SHAPE_COMPOUND;
    out->compound = c;
    *err = LOBJ_OK;
}

void lobj__compound_destroy(lobj_compound *c)
{
    lobj_ctx *lobj = c->base.lobj;
    for (size_t i = 0; i < c->count; i++) {
        lobj_result err;
        lobj_shape_unref(lobj, &c->children[i].shape, &err); /* same context */
    }
    lobj__object_destroyed(lobj);
    lobj__free(lobj, c);
}

lobj_aabb lobj__compound_world_aabb(const lobj_compound *c, const lobj_transform *t)
{
    lobj_aabb b = lobj_aabb_empty();
    for (size_t i = 0; i < c->count; i++) {
        lobj_transform ct = lobj_transform_mul(t, &c->children[i].local);
        lobj_aabb cb = lobj_shape_world_aabb(&c->children[i].shape, &ct);
        b = lobj_aabb_union(&b, &cb);
    }
    return b;
}

lobj_vec3 lobj__compound_support(const lobj_compound *c, lobj_vec3 dir)
{
    lobj_vec3 best = lobj_vec3_zero();
    real best_d = 0;
    for (size_t i = 0; i < c->count; i++) {
        const lobj_compound_child *ch = &c->children[i];
        /* Ask the child in its own frame, then bring the point back. */
        lobj_vec3 local_dir = lobj_quat_rotate(lobj_quat_conjugate(ch->local.rotation), dir);
        lobj_vec3 p = lobj_transform_point(&ch->local,
                                           lobj_shape_support(&ch->shape, local_dir));
        real d = lobj_vec3_dot(p, dir);
        if (i == 0 || d > best_d) {
            best = p;
            best_d = d;
        }
    }
    return best;
}

size_t lobj_compound_child_count(const lobj_compound *c) { return c->count; }
const lobj_compound_child *lobj_compound_children(const lobj_compound *c) { return c->children; }
