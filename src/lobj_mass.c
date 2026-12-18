#include "lobj_internal.h"

#include "lib_objects/lobj_mass.h"

#include <assert.h>

lobj_mass_props lobj_mass_props_static(void)
{
    lobj_mass_props mp;
    mp.mass = 0;
    mp.inv_mass = 0;
    mp.center_of_mass = lobj_vec3_zero();
    mp.inertia = lobj_mat3_zero();
    mp.inv_inertia = lobj_mat3_zero();
    return mp;
}

/* A dimension that must be strictly positive (radius, half-extent). */
static bool positive(real x)
{
    return x > 0 && lobj_real_is_finite(x);
}

/* A dimension that may be zero (capsule half-height). */
static bool non_negative(real x)
{
    return x >= 0 && lobj_real_is_finite(x);
}

/* Fills in the inverses and applies the §8 check on the computed result:
 * mass positive and finite, inv_mass and every entry of inertia and
 * inv_inertia finite. Checking the computed inverses (not a determinant)
 * catches overflow without rejecting small but valid shapes. */
static lobj_mass_props finish(real mass, lobj_vec3 com, const lobj_mat3 *inertia,
                              lobj_result *err)
{
    lobj_mass_props mp;
    if (!(mass > 0) || !lobj_real_is_finite(mass) || !lobj_vec3_is_finite(com) ||
        !lobj_mat3_is_finite(inertia))
        goto fail;
    mp.mass = mass;
    mp.inv_mass = 1 / mass;
    if (!lobj_real_is_finite(mp.inv_mass))
        goto fail;
    mp.center_of_mass = com;
    mp.inertia = *inertia;
    mp.inv_inertia = lobj_mat3_inverse(inertia, err);
    if (*err != LOBJ_OK)
        goto fail;
    *err = LOBJ_OK;
    return mp;

fail:
    *err = LOBJ_ERR_INVALID_ARG;
    return lobj_mass_props_static();
}

static lobj_mass_props invalid(lobj_result *err)
{
    *err = LOBJ_ERR_INVALID_ARG;
    return lobj_mass_props_static();
}

/* ---- primitives (closed form, about the origin) ------------------------- */

static lobj_mass_props sphere_mass(const lobj_sphere *sp, real density,
                                   lobj_result *err)
{
    real r = sp->radius;
    if (!positive(r))
        return invalid(err);
    real m = density * (real)4 / 3 * LOBJ_PI * r * r * r;
    real i = (real)2 / 5 * m * r * r;
    lobj_mat3 inertia = lobj_mat3_diag(lobj_vec3_splat(i));
    return finish(m, lobj_vec3_zero(), &inertia, err);
}

static lobj_mass_props box_mass(const lobj_box *b, real density, lobj_result *err)
{
    lobj_vec3 h = b->half_extents;
    if (!positive(h.x) || !positive(h.y) || !positive(h.z))
        return invalid(err);
    real m = density * 8 * h.x * h.y * h.z;
    /* m/12 * (size_a^2 + size_b^2) with size = 2 * half-extent. */
    real xx = h.x * h.x, yy = h.y * h.y, zz = h.z * h.z;
    lobj_mat3 inertia = lobj_mat3_diag(lobj_vec3_make(
        m / 3 * (yy + zz), m / 3 * (xx + zz), m / 3 * (xx + yy)));
    return finish(m, lobj_vec3_zero(), &inertia, err);
}

/* Cylinder part plus two hemispheres. Each hemisphere has its center of
 * mass 3r/8 from its flat face, so about the capsule center the two
 * together add ms (2r^2/5 + h^2 + 3hr/4) to the transverse axes. */
static lobj_mass_props capsule_mass(const lobj_capsule *c, real density,
                                    lobj_result *err)
{
    real r = c->radius, h = c->half_height;
    if (!positive(r) || !non_negative(h))
        return invalid(err);
    real rr = r * r;
    real mc = density * LOBJ_PI * rr * 2 * h;           /* cylinder */
    real ms = density * (real)4 / 3 * LOBJ_PI * rr * r; /* both caps */
    real iy = mc * rr / 2 + ms * (real)2 / 5 * rr;
    real ixz = mc * (rr / 4 + h * h / 3) +
               ms * ((real)2 / 5 * rr + h * h + (real)3 / 4 * h * r);
    lobj_mat3 inertia = lobj_mat3_diag(lobj_vec3_make(ixz, iy, ixz));
    return finish(mc + ms, lobj_vec3_zero(), &inertia, err);
}

static lobj_mass_props cylinder_mass(const lobj_cylinder *c, real density,
                                     lobj_result *err)
{
    real r = c->radius, h = c->half_height;
    if (!positive(r) || !positive(h))
        return invalid(err);
    real rr = r * r;
    real m = density * LOBJ_PI * rr * 2 * h;
    /* m (3r^2 + H^2) / 12 with H = 2h. */
    real ixz = m * (rr / 4 + h * h / 3);
    lobj_mat3 inertia = lobj_mat3_diag(lobj_vec3_make(ixz, m * rr / 2, ixz));
    return finish(m, lobj_vec3_zero(), &inertia, err);
}

/* Computed once at creation for density 1 (lobj_hull.c); scales linearly. */
static lobj_mass_props hull_mass(const lobj_convex_hull *h, real density,
                                 lobj_result *err)
{
    lobj_mat3 inertia = lobj_mat3_scale(&h->unit_inertia, density);
    return finish(density * h->volume, h->centroid, &inertia, err);
}

/* Parallel-axis term m (|d|^2 Id - d d^T). */
static lobj_mat3 point_mass_inertia(real m, lobj_vec3 d)
{
    lobj_mat3 dd = lobj_mat3_outer(d, d);
    lobj_mat3 t = lobj_mat3_diag(lobj_vec3_splat(lobj_vec3_dot(d, d)));
    t = lobj_mat3_sub(&t, &dd);
    return lobj_mat3_scale(&t, m);
}

/* Children combined in one pass (§8): each child inertia is rotated into
 * the compound frame (R I R^T) and shifted with the parallel-axis theorem
 * to a reference point, then the total is shifted from there to the
 * compound's center of mass. The reference is the center of the
 * compound's box, which is close to the center of mass, so the final
 * shift subtracts small numbers. Any child without a defined mass (a mesh,
 * at any depth) makes the whole compound fail. */
static lobj_mass_props compound_mass(const lobj_compound *c, real density,
                                     lobj_result *err)
{
    lobj_vec3 ref = lobj_aabb_center(&c->aabb);
    real mass = 0;
    lobj_vec3 first = lobj_vec3_zero(); /* sum of m (com - ref) */
    lobj_mat3 inertia = lobj_mat3_zero(); /* about ref */
    for (size_t i = 0; i < c->count; i++) {
        const lobj_compound_child *ch = &c->children[i];
        lobj_mass_props mp = lobj_mass_props_from_shape(&ch->shape, density, err);
        if (*err != LOBJ_OK)
            return invalid(err);
        lobj_vec3 d = lobj_vec3_sub(lobj_transform_point(&ch->local, mp.center_of_mass), ref);
        lobj_mat3 r = lobj_mat3_from_quat(ch->local.rotation);
        lobj_mat3 rotated = lobj_mat3_rotate_tensor(&r, &mp.inertia);
        lobj_mat3 shift = point_mass_inertia(mp.mass, d);
        inertia = lobj_mat3_add(&inertia, &rotated);
        inertia = lobj_mat3_add(&inertia, &shift);
        mass += mp.mass;
        first = lobj_vec3_madd(first, d, mp.mass);
    }
    if (!(mass > 0) || !lobj_real_is_finite(mass))
        return invalid(err);
    lobj_vec3 offset = lobj_vec3_scale(first, 1 / mass); /* com - ref */
    lobj_mat3 back = point_mass_inertia(mass, offset);
    inertia = lobj_mat3_sub(&inertia, &back);
    return finish(mass, lobj_vec3_add(ref, offset), &inertia, err);
}

/* ---- dispatch ----------------------------------------------------------- */

lobj_mass_props lobj_mass_props_from_shape(const lobj_shape *s, real density,
                                           lobj_result *err)
{
    assert(err != NULL);
    /* !(density > 0) also rejects NaN. */
    if (!(density > 0) || !lobj_real_is_finite(density))
        return invalid(err);

    switch (s->type) {
    case LOBJ_SHAPE_SPHERE: return sphere_mass(&s->sphere, density, err);
    case LOBJ_SHAPE_BOX:    return box_mass(&s->box, density, err);
    case LOBJ_SHAPE_CAPSULE: return capsule_mass(&s->capsule, density, err);
    case LOBJ_SHAPE_CYLINDER: return cylinder_mass(&s->cylinder, density, err);
    case LOBJ_SHAPE_CONVEX_HULL: return hull_mass(s->hull, density, err);
    case LOBJ_SHAPE_COMPOUND: return compound_mass(s->compound, density, err);
    /* None, plane, and triangle mesh (static only: no defined volume). */
    default:                return invalid(err);
    }
}
