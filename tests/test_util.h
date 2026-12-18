/* Shared helpers for the shape, mass and loader tests. */
#ifndef TEST_UTIL_H
#define TEST_UTIL_H

#include "lib_objects/lobj_math.h"

#include <float.h>

#define EPS ((real)1e-5)

/* Any value that is not LOBJ_OK, to prove *err is always written. */
#define ERR_GARBAGE ((lobj_result)0x7f)

#define V3(x, y, z) lobj_vec3_make((real)(x), (real)(y), (real)(z))

/* Dimensions whose cube underflows to 0 / overflows to infinity in `real`,
 * and the largest `real`, so the edge-case tests hold whether `real` is
 * float or double (real.h allows either). */
#define REAL_IS_FLOAT (sizeof(real) == sizeof(float))
#define TINY_DIM ((real)(REAL_IS_FLOAT ? 1e-20 : 1e-200))
#define HUGE_DIM ((real)(REAL_IS_FLOAT ? 1e20 : 1e200))
#define REAL_MAX_VALUE ((real)(REAL_IS_FLOAT ? FLT_MAX : DBL_MAX))
#define NEAR(a, b) lobj_real_approx_eq((a), (b), EPS)
#define VNEAR(a, b) lobj_vec3_approx_eq((a), (b), EPS)

static inline int aabb_near(lobj_aabb b, lobj_vec3 min, lobj_vec3 max)
{
    return VNEAR(b.min, min) && VNEAR(b.max, max);
}

static inline int mat3_is_zero(const lobj_mat3 *m)
{
    for (int j = 0; j < 3; j++)
        if (m->c[j].x != 0 || m->c[j].y != 0 || m->c[j].z != 0)
            return 0;
    return 1;
}

/* inertia * inv_inertia is the identity (to EPS). */
static inline int is_inverse(const lobj_mat3 *a, const lobj_mat3 *b)
{
    lobj_mat3 p = lobj_mat3_mul(a, b);
    lobj_mat3 id = lobj_mat3_identity();
    return lobj_mat3_approx_eq(&p, &id, (real)1e-4);
}

#endif /* TEST_UTIL_H */
