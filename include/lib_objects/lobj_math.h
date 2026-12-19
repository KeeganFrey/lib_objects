/**
 * @file lobj_math.h
 * @brief Minimal 3D math for lib_objects (design note §3, §5).
 *
 * Public and header-only: every function is `static inline`, takes no
 * context and has no side effects, so it can be used anywhere.
 * See docs/math.md for an overview and examples.
 *
 * Conventions:
 * - Right-handed coordinates, Y up.
 * - Matrices are column major and multiply column vectors: `v' = M * v`.
 *   `m.c[j]` is column j, so the element at row i, column j is `m.c[j].<i>`.
 * - Quaternions are (x, y, z, w) with w the scalar part. Rotation functions
 *   expect unit quaternions; normalize with lobj_quat_normalize().
 * - Structs larger than a vec4 (mat3, mat4, transform, aabb) are passed by
 *   const pointer; everything is returned by value.
 * - Functions that can fail take a `lobj_result *err` and always write it.
 *   On failure they return a zero value (zero vector, quaternion or matrix),
 *   never a guess such as the identity.
 * - Nothing here checks for NaN or infinity unless it says so.
 */
#ifndef LOBJ_MATH_H
#define LOBJ_MATH_H

#ifdef __cplusplus
#include <cmath>
#else
#include <math.h>
#include <stdbool.h>
#endif
#include <stddef.h>

#include "real.h"
#include "lib_objects/lobj_result.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @defgroup lobj_math Math
 * @brief Vectors, quaternions, matrices, transforms and bounding boxes.
 * @{
 */

/* ------------------------------------------------------------------------ */
/** @name Types (§5)
 *  @{ */

/** Quaternion (x, y, z, w), w is the scalar part. Unit length for rotations. */
typedef struct {
    real x; /**< Vector part, x. */
    real y; /**< Vector part, y. */
    real z; /**< Vector part, z. */
    real w; /**< Scalar part: cos(angle / 2) for a rotation. */
} lobj_quat;

/** 2D vector, such as a texture coordinate (u, v). */
typedef struct {
    real x; /**< X component, or u. */
    real y; /**< Y component, or v. */
} lobj_vec2;

/** 3D vector or point. */
typedef struct {
    real x; /**< X component. */
    real y; /**< Y component (up). */
    real z; /**< Z component. */
} lobj_vec3;

/** 4D vector: homogeneous point (w = 1), direction (w = 0), or RGBA color. */
typedef struct {
    real x; /**< X component, or red. */
    real y; /**< Y component, or green. */
    real z; /**< Z component, or blue. */
    real w; /**< 1 for a point, 0 for a direction, or alpha. */
} lobj_vec4;

/** 3x3 matrix, column major. */
typedef struct {
    lobj_vec3 c[3]; /**< Columns: `c[j]` is column j. */
} lobj_mat3;

/** 4x4 matrix, column major. */
typedef struct {
    lobj_vec4 c[4]; /**< Columns: `c[j]` is column j. */
} lobj_mat4;

/** Rigid transform: rotate, then translate. */
typedef struct {
    lobj_vec3 position; /**< Translation, applied after the rotation. */
    lobj_quat rotation; /**< Unit quaternion. */
} lobj_transform;

/** Axis-aligned bounding box. Empty when any `min` component exceeds `max`. */
typedef struct {
    lobj_vec3 min; /**< Smallest corner. */
    lobj_vec3 max; /**< Largest corner. */
} lobj_aabb;

/** @} */

/* ------------------------------------------------------------------------ */
/** @name Scalars
 *  @{ */

/** Pi as a `real`. */
#define LOBJ_PI ((real)3.14159265358979323846)

/** @cond INTERNAL */
/* Calls the float, double or long double version of a <math.h> function to
 * match `real`, so switching the typedef in real.h needs no changes here.
 * C uses _Generic; C++ has no _Generic but overloads std:: functions on the
 * argument type, which gives the same result. isfinite is a macro in C and a
 * function template in C++. */
#ifdef __cplusplus
#define LOBJ__RMATH(fn, x) std::fn(x)
#define LOBJ__ISFINITE(x)  std::isfinite(x)
#else
#define LOBJ__RMATH(fn, x) \
    _Generic((real)0, float: fn##f, long double: fn##l, default: fn)(x)
#define LOBJ__ISFINITE(x)  isfinite(x)
#endif
/** @endcond */

/** Square root, in the precision of `real`. */
static inline real lobj_real_sqrt(real x) { return LOBJ__RMATH(sqrt, x); }
/** Absolute value, in the precision of `real`. */
static inline real lobj_real_abs(real x)  { return LOBJ__RMATH(fabs, x); }
/** Sine of an angle in radians, in the precision of `real`. */
static inline real lobj_real_sin(real x)  { return LOBJ__RMATH(sin, x); }
/** Cosine of an angle in radians, in the precision of `real`. */
static inline real lobj_real_cos(real x)  { return LOBJ__RMATH(cos, x); }

/** Smaller of a and b. */
static inline real lobj_real_min(real a, real b) { return a < b ? a : b; }
/** Larger of a and b. */
static inline real lobj_real_max(real a, real b) { return a > b ? a : b; }

/** x limited to the range [lo, hi]. */
static inline real lobj_real_clamp(real x, real lo, real hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

/** Linear interpolation: a at t = 0, b at t = 1. t is not clamped. */
static inline real lobj_real_lerp(real a, real b, real t)
{
    return a + (b - a) * t;
}

/** True unless x is NaN or +/-infinity. */
static inline bool lobj_real_is_finite(real x) { return LOBJ__ISFINITE(x); }

/**
 * @brief Tolerant comparison: `|a - b| <= eps * max(1, |a|, |b|)`.
 *
 * Absolute tolerance near zero and relative tolerance for large values.
 * Infinities are equal only to the same infinity: without that check an
 * infinite value would make the tolerance infinite and match anything.
 *
 * @param a   First value.
 * @param b   Second value.
 * @param eps Tolerance, for example `1e-5` for float.
 * @return False if either value is NaN, or if exactly one is infinite or
 *         they are infinities of opposite sign.
 */
static inline bool lobj_real_approx_eq(real a, real b, real eps)
{
    if (a == b)
        return true; /* also equal infinities */
    if (!lobj_real_is_finite(a) || !lobj_real_is_finite(b))
        return false;
    real scale = lobj_real_max((real)1,
                               lobj_real_max(lobj_real_abs(a), lobj_real_abs(b)));
    return lobj_real_abs(a - b) <= eps * scale;
}

/** @} */

/* ------------------------------------------------------------------------ */
/** @name vec2
 *  Only what texture coordinates need.
 *  @{ */

/** Vector from components. */
static inline lobj_vec2 lobj_vec2_make(real x, real y)
{
    lobj_vec2 r = { x, y };
    return r;
}

/** True if no component is NaN or infinite. */
static inline bool lobj_vec2_is_finite(lobj_vec2 a)
{
    return lobj_real_is_finite(a.x) && lobj_real_is_finite(a.y);
}

/** lobj_real_approx_eq() on every component. */
static inline bool lobj_vec2_approx_eq(lobj_vec2 a, lobj_vec2 b, real eps)
{
    return lobj_real_approx_eq(a.x, b.x, eps) && lobj_real_approx_eq(a.y, b.y, eps);
}

/** @} */

/* ------------------------------------------------------------------------ */
/** @name vec3
 *  @{ */

/** Vector from components. */
static inline lobj_vec3 lobj_vec3_make(real x, real y, real z)
{
    lobj_vec3 r = { x, y, z };
    return r;
}

/** (0, 0, 0). */
static inline lobj_vec3 lobj_vec3_zero(void)    { return lobj_vec3_make(0, 0, 0); }
/** (s, s, s). */
static inline lobj_vec3 lobj_vec3_splat(real s) { return lobj_vec3_make(s, s, s); }

/** a + b. */
static inline lobj_vec3 lobj_vec3_add(lobj_vec3 a, lobj_vec3 b)
{
    return lobj_vec3_make(a.x + b.x, a.y + b.y, a.z + b.z);
}

/** a - b. */
static inline lobj_vec3 lobj_vec3_sub(lobj_vec3 a, lobj_vec3 b)
{
    return lobj_vec3_make(a.x - b.x, a.y - b.y, a.z - b.z);
}

/** -a. */
static inline lobj_vec3 lobj_vec3_neg(lobj_vec3 a)
{
    return lobj_vec3_make(-a.x, -a.y, -a.z);
}

/** a * s. */
static inline lobj_vec3 lobj_vec3_scale(lobj_vec3 a, real s)
{
    return lobj_vec3_make(a.x * s, a.y * s, a.z * s);
}

/** Component-wise product. */
static inline lobj_vec3 lobj_vec3_mul(lobj_vec3 a, lobj_vec3 b)
{
    return lobj_vec3_make(a.x * b.x, a.y * b.y, a.z * b.z);
}

/** a + b * s. */
static inline lobj_vec3 lobj_vec3_madd(lobj_vec3 a, lobj_vec3 b, real s)
{
    return lobj_vec3_make(a.x + b.x * s, a.y + b.y * s, a.z + b.z * s);
}

/** Dot product. */
static inline real lobj_vec3_dot(lobj_vec3 a, lobj_vec3 b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

/** Cross product, right-handed: `cross(X, Y) == Z`. */
static inline lobj_vec3 lobj_vec3_cross(lobj_vec3 a, lobj_vec3 b)
{
    return lobj_vec3_make(a.y * b.z - a.z * b.y,
                          a.z * b.x - a.x * b.z,
                          a.x * b.y - a.y * b.x);
}

/** Squared length. Cheaper than lobj_vec3_length() for comparisons. */
static inline real lobj_vec3_length_sq(lobj_vec3 a) { return lobj_vec3_dot(a, a); }
/** Length. Overflows for components beyond about 1e19 with float. */
static inline real lobj_vec3_length(lobj_vec3 a)    { return lobj_real_sqrt(lobj_vec3_dot(a, a)); }

/** Distance between points a and b. */
static inline real lobj_vec3_distance(lobj_vec3 a, lobj_vec3 b)
{
    return lobj_vec3_length(lobj_vec3_sub(a, b));
}

/** Component-wise minimum. */
static inline lobj_vec3 lobj_vec3_min(lobj_vec3 a, lobj_vec3 b)
{
    return lobj_vec3_make(lobj_real_min(a.x, b.x), lobj_real_min(a.y, b.y),
                          lobj_real_min(a.z, b.z));
}

/** Component-wise maximum. */
static inline lobj_vec3 lobj_vec3_max(lobj_vec3 a, lobj_vec3 b)
{
    return lobj_vec3_make(lobj_real_max(a.x, b.x), lobj_real_max(a.y, b.y),
                          lobj_real_max(a.z, b.z));
}

/** Component-wise absolute value. */
static inline lobj_vec3 lobj_vec3_abs(lobj_vec3 a)
{
    return lobj_vec3_make(lobj_real_abs(a.x), lobj_real_abs(a.y),
                          lobj_real_abs(a.z));
}

/** Linear interpolation: a at t = 0, b at t = 1. t is not clamped. */
static inline lobj_vec3 lobj_vec3_lerp(lobj_vec3 a, lobj_vec3 b, real t)
{
    return lobj_vec3_make(lobj_real_lerp(a.x, b.x, t),
                          lobj_real_lerp(a.y, b.y, t),
                          lobj_real_lerp(a.z, b.z, t));
}

/** Component i of v: x for 0, y for 1, z for 2. */
static inline real lobj_vec3_get(lobj_vec3 v, int i)
{
    return i == 0 ? v.x : (i == 1 ? v.y : v.z);
}

/** True if no component is NaN or infinite. */
static inline bool lobj_vec3_is_finite(lobj_vec3 a)
{
    return lobj_real_is_finite(a.x) && lobj_real_is_finite(a.y) &&
           lobj_real_is_finite(a.z);
}

/** lobj_real_approx_eq() on every component. */
static inline bool lobj_vec3_approx_eq(lobj_vec3 a, lobj_vec3 b, real eps)
{
    return lobj_real_approx_eq(a.x, b.x, eps) &&
           lobj_real_approx_eq(a.y, b.y, eps) &&
           lobj_real_approx_eq(a.z, b.z, eps);
}

/**
 * @brief Unit vector in the direction of a.
 *
 * The vector is scaled by its largest component first, so very small and
 * very large (but finite) vectors normalize correctly instead of underflowing
 * or overflowing in the length calculation.
 *
 * @param a        Vector to normalize.
 * @param[out] err Always written: LOBJ_OK, or LOBJ_ERR_INVALID_ARG if a is
 *                 zero or not finite. Must not be NULL.
 * @return The unit vector, or the zero vector on failure.
 */
static inline lobj_vec3 lobj_vec3_normalize(lobj_vec3 a, lobj_result *err)
{
    if (!lobj_vec3_is_finite(a)) {
        *err = LOBJ_ERR_INVALID_ARG;
        return lobj_vec3_zero();
    }
    real m = lobj_real_max(lobj_real_abs(a.x),
                           lobj_real_max(lobj_real_abs(a.y), lobj_real_abs(a.z)));
    if (!(m > 0)) {
        *err = LOBJ_ERR_INVALID_ARG;
        return lobj_vec3_zero();
    }
    lobj_vec3 s = lobj_vec3_make(a.x / m, a.y / m, a.z / m); /* in [-1, 1] */
    real len = lobj_vec3_length(s);                           /* in [1, sqrt 3] */
    *err = LOBJ_OK;
    return lobj_vec3_make(s.x / len, s.y / len, s.z / len);
}

/** @} */

/* ------------------------------------------------------------------------ */
/** @name vec4
 *  @{ */

/** Vector from components. */
static inline lobj_vec4 lobj_vec4_make(real x, real y, real z, real w)
{
    lobj_vec4 r = { x, y, z, w };
    return r;
}

/** (v.x, v.y, v.z, w). Use w = 1 for a point and w = 0 for a direction. */
static inline lobj_vec4 lobj_vec4_from_vec3(lobj_vec3 v, real w)
{
    return lobj_vec4_make(v.x, v.y, v.z, w);
}

/** (v.x, v.y, v.z), dropping w. */
static inline lobj_vec3 lobj_vec4_xyz(lobj_vec4 v)
{
    return lobj_vec3_make(v.x, v.y, v.z);
}

/** a + b. */
static inline lobj_vec4 lobj_vec4_add(lobj_vec4 a, lobj_vec4 b)
{
    return lobj_vec4_make(a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w);
}

/** a - b. */
static inline lobj_vec4 lobj_vec4_sub(lobj_vec4 a, lobj_vec4 b)
{
    return lobj_vec4_make(a.x - b.x, a.y - b.y, a.z - b.z, a.w - b.w);
}

/** a * s. */
static inline lobj_vec4 lobj_vec4_scale(lobj_vec4 a, real s)
{
    return lobj_vec4_make(a.x * s, a.y * s, a.z * s, a.w * s);
}

/** Dot product. */
static inline real lobj_vec4_dot(lobj_vec4 a, lobj_vec4 b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
}

/** True if no component is NaN or infinite. */
static inline bool lobj_vec4_is_finite(lobj_vec4 a)
{
    return lobj_real_is_finite(a.x) && lobj_real_is_finite(a.y) &&
           lobj_real_is_finite(a.z) && lobj_real_is_finite(a.w);
}

/** @} */

/* ------------------------------------------------------------------------ */
/** @name Quaternions
 *  @{ */

/** Quaternion from components; w is the scalar part. */
static inline lobj_quat lobj_quat_make(real x, real y, real z, real w)
{
    lobj_quat r = { x, y, z, w };
    return r;
}

/** The identity rotation (0, 0, 0, 1). */
static inline lobj_quat lobj_quat_identity(void) { return lobj_quat_make(0, 0, 0, 1); }

/** 4D dot product. `|dot(a, b)|` near 1 means the rotations are nearly equal. */
static inline real lobj_quat_dot(lobj_quat a, lobj_quat b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
}

/** Length. 1 for a rotation. */
static inline real lobj_quat_length(lobj_quat q)
{
    return lobj_real_sqrt(lobj_quat_dot(q, q));
}

/** True if no component is NaN or infinite. */
static inline bool lobj_quat_is_finite(lobj_quat q)
{
    return lobj_real_is_finite(q.x) && lobj_real_is_finite(q.y) &&
           lobj_real_is_finite(q.z) && lobj_real_is_finite(q.w);
}

/** (-x, -y, -z, w): the inverse of a unit quaternion. */
static inline lobj_quat lobj_quat_conjugate(lobj_quat q)
{
    return lobj_quat_make(-q.x, -q.y, -q.z, q.w);
}

/**
 * @brief Hamilton product a * b.
 *
 * Rotating by the result applies b first, then a, matching matrix order.
 */
static inline lobj_quat lobj_quat_mul(lobj_quat a, lobj_quat b)
{
    return lobj_quat_make(a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                          a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                          a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
                          a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z);
}

/**
 * @brief Unit quaternion in the direction of q.
 *
 * This is the check used for transform rotations (§9.3): a zero-initialized
 * quaternion is rejected rather than silently accepted. Scaled by the
 * largest component first, like lobj_vec3_normalize().
 *
 * @param q        Quaternion to normalize.
 * @param[out] err Always written: LOBJ_OK, or LOBJ_ERR_INVALID_ARG if q is
 *                 zero or not finite. Must not be NULL.
 * @return The unit quaternion, or the zero quaternion on failure.
 */
static inline lobj_quat lobj_quat_normalize(lobj_quat q, lobj_result *err)
{
    if (!lobj_quat_is_finite(q)) {
        *err = LOBJ_ERR_INVALID_ARG;
        return lobj_quat_make(0, 0, 0, 0);
    }
    real m = lobj_real_max(lobj_real_max(lobj_real_abs(q.x), lobj_real_abs(q.y)),
                           lobj_real_max(lobj_real_abs(q.z), lobj_real_abs(q.w)));
    if (!(m > 0)) {
        *err = LOBJ_ERR_INVALID_ARG;
        return lobj_quat_make(0, 0, 0, 0);
    }
    lobj_quat s = lobj_quat_make(q.x / m, q.y / m, q.z / m, q.w / m);
    real len = lobj_quat_length(s); /* in [1, 2] */
    *err = LOBJ_OK;
    return lobj_quat_make(s.x / len, s.y / len, s.z / len, s.w / len);
}

/**
 * @brief Rotation about an axis, following the right-hand rule.
 *
 * @param axis     Rotation axis; need not be unit length.
 * @param angle    Angle in radians. Positive is counter-clockwise when
 *                 looking down the axis towards the origin.
 * @param[out] err Always written: LOBJ_OK, or LOBJ_ERR_INVALID_ARG if the
 *                 axis is zero or not finite, or the angle is not finite.
 *                 Must not be NULL.
 * @return The unit quaternion, or the zero quaternion on failure.
 */
static inline lobj_quat lobj_quat_from_axis_angle(lobj_vec3 axis, real angle,
                                                  lobj_result *err)
{
    lobj_vec3 n = lobj_vec3_normalize(axis, err);
    if (*err != LOBJ_OK || !lobj_real_is_finite(angle)) {
        *err = LOBJ_ERR_INVALID_ARG;
        return lobj_quat_make(0, 0, 0, 0);
    }
    real s = lobj_real_sin(angle * (real)0.5);
    return lobj_quat_make(n.x * s, n.y * s, n.z * s,
                          lobj_real_cos(angle * (real)0.5));
}

/** v rotated by the unit quaternion q (`q * v * conj(q)`). */
static inline lobj_vec3 lobj_quat_rotate(lobj_quat q, lobj_vec3 v)
{
    /* v + 2w(u x v) + 2 u x (u x v), with u = q.xyz */
    lobj_vec3 u = lobj_vec3_make(q.x, q.y, q.z);
    lobj_vec3 t = lobj_vec3_scale(lobj_vec3_cross(u, v), 2);
    return lobj_vec3_add(lobj_vec3_madd(v, t, q.w), lobj_vec3_cross(u, t));
}

/** @} */

/* ------------------------------------------------------------------------ */
/** @name mat3
 *  @{ */

/** Matrix from its three columns. */
static inline lobj_mat3 lobj_mat3_from_cols(lobj_vec3 c0, lobj_vec3 c1, lobj_vec3 c2)
{
    lobj_mat3 m = { { c0, c1, c2 } };
    return m;
}

/** All zeros. */
static inline lobj_mat3 lobj_mat3_zero(void)
{
    return lobj_mat3_from_cols(lobj_vec3_zero(), lobj_vec3_zero(), lobj_vec3_zero());
}

/** Diagonal matrix with d on the diagonal. */
static inline lobj_mat3 lobj_mat3_diag(lobj_vec3 d)
{
    return lobj_mat3_from_cols(lobj_vec3_make(d.x, 0, 0),
                               lobj_vec3_make(0, d.y, 0),
                               lobj_vec3_make(0, 0, d.z));
}

/** Identity matrix. */
static inline lobj_mat3 lobj_mat3_identity(void)
{
    return lobj_mat3_diag(lobj_vec3_splat(1));
}

/** Row i (0, 1 or 2) of m. */
static inline lobj_vec3 lobj_mat3_row(const lobj_mat3 *m, int i)
{
    return lobj_vec3_make(lobj_vec3_get(m->c[0], i), lobj_vec3_get(m->c[1], i),
                          lobj_vec3_get(m->c[2], i));
}

/** Transpose of m. */
static inline lobj_mat3 lobj_mat3_transpose(const lobj_mat3 *m)
{
    return lobj_mat3_from_cols(lobj_mat3_row(m, 0), lobj_mat3_row(m, 1),
                               lobj_mat3_row(m, 2));
}

/** a + b. */
static inline lobj_mat3 lobj_mat3_add(const lobj_mat3 *a, const lobj_mat3 *b)
{
    return lobj_mat3_from_cols(lobj_vec3_add(a->c[0], b->c[0]),
                               lobj_vec3_add(a->c[1], b->c[1]),
                               lobj_vec3_add(a->c[2], b->c[2]));
}

/** a - b. */
static inline lobj_mat3 lobj_mat3_sub(const lobj_mat3 *a, const lobj_mat3 *b)
{
    return lobj_mat3_from_cols(lobj_vec3_sub(a->c[0], b->c[0]),
                               lobj_vec3_sub(a->c[1], b->c[1]),
                               lobj_vec3_sub(a->c[2], b->c[2]));
}

/** m * s. */
static inline lobj_mat3 lobj_mat3_scale(const lobj_mat3 *m, real s)
{
    return lobj_mat3_from_cols(lobj_vec3_scale(m->c[0], s),
                               lobj_vec3_scale(m->c[1], s),
                               lobj_vec3_scale(m->c[2], s));
}

/** m * v. */
static inline lobj_vec3 lobj_mat3_mul_vec3(const lobj_mat3 *m, lobj_vec3 v)
{
    lobj_vec3 r = lobj_vec3_scale(m->c[0], v.x);
    r = lobj_vec3_madd(r, m->c[1], v.y);
    return lobj_vec3_madd(r, m->c[2], v.z);
}

/** a * b: applying the result applies b first, then a. */
static inline lobj_mat3 lobj_mat3_mul(const lobj_mat3 *a, const lobj_mat3 *b)
{
    return lobj_mat3_from_cols(lobj_mat3_mul_vec3(a, b->c[0]),
                               lobj_mat3_mul_vec3(a, b->c[1]),
                               lobj_mat3_mul_vec3(a, b->c[2]));
}

/**
 * @brief Outer product a * bᵀ (column vector times row vector).
 *
 * Used by the parallel-axis theorem:
 * `I + m * (dot(d, d) * E - outer(d, d))`.
 */
static inline lobj_mat3 lobj_mat3_outer(lobj_vec3 a, lobj_vec3 b)
{
    return lobj_mat3_from_cols(lobj_vec3_scale(a, b.x),
                               lobj_vec3_scale(a, b.y),
                               lobj_vec3_scale(a, b.z));
}

/** Sum of the diagonal. */
static inline real lobj_mat3_trace(const lobj_mat3 *m)
{
    return m->c[0].x + m->c[1].y + m->c[2].z;
}

/** Determinant. */
static inline real lobj_mat3_det(const lobj_mat3 *m)
{
    return lobj_vec3_dot(m->c[0], lobj_vec3_cross(m->c[1], m->c[2]));
}

/** True if no entry is NaN or infinite. */
static inline bool lobj_mat3_is_finite(const lobj_mat3 *m)
{
    return lobj_vec3_is_finite(m->c[0]) && lobj_vec3_is_finite(m->c[1]) &&
           lobj_vec3_is_finite(m->c[2]);
}

/** lobj_real_approx_eq() on every entry. */
static inline bool lobj_mat3_approx_eq(const lobj_mat3 *a, const lobj_mat3 *b,
                                       real eps)
{
    return lobj_vec3_approx_eq(a->c[0], b->c[0], eps) &&
           lobj_vec3_approx_eq(a->c[1], b->c[1], eps) &&
           lobj_vec3_approx_eq(a->c[2], b->c[2], eps);
}

/**
 * @brief Inverse of m.
 *
 * Following §8, a singular matrix is detected by checking the computed
 * inverse, not by comparing the determinant to 0 or an epsilon. That catches
 * inverses that overflow, and does not reject small but valid matrices (such
 * as the inertia of a tiny shape) whose determinant underflows.
 *
 * To make that work with `float`, m is first divided by its largest absolute
 * entry s, so the determinant of the scaled matrix stays near 1 for any
 * well-conditioned m, however large or small; then `inv(m) = inv(m / s) / s`.
 * A diagonal matrix of 1e-20 (determinant 1e-60, which is 0 in float) inverts
 * to 1e20, while one of 1e-39 fails because its true inverse, 1e39, is
 * beyond the range of float.
 *
 * @param m        Matrix to invert.
 * @param[out] err Always written: LOBJ_OK, or LOBJ_ERR_INVALID_ARG if m is
 *                 not finite or any entry of the result is not finite.
 *                 Must not be NULL.
 * @return The inverse, or the zero matrix on failure.
 */
static inline lobj_mat3 lobj_mat3_inverse(const lobj_mat3 *m, lobj_result *err)
{
    if (!lobj_mat3_is_finite(m)) {
        *err = LOBJ_ERR_INVALID_ARG;
        return lobj_mat3_zero();
    }
    real s = 0;
    for (int j = 0; j < 3; j++) {
        lobj_vec3 a = lobj_vec3_abs(m->c[j]);
        s = lobj_real_max(s, lobj_real_max(a.x, lobj_real_max(a.y, a.z)));
    }
    if (!(s > 0)) {
        *err = LOBJ_ERR_INVALID_ARG;
        return lobj_mat3_zero();
    }
    lobj_vec3 c0 = lobj_vec3_make(m->c[0].x / s, m->c[0].y / s, m->c[0].z / s);
    lobj_vec3 c1 = lobj_vec3_make(m->c[1].x / s, m->c[1].y / s, m->c[1].z / s);
    lobj_vec3 c2 = lobj_vec3_make(m->c[2].x / s, m->c[2].y / s, m->c[2].z / s);

    /* Rows of the adjugate are the cross products of pairs of columns. */
    lobj_vec3 r0 = lobj_vec3_cross(c1, c2);
    lobj_vec3 r1 = lobj_vec3_cross(c2, c0);
    lobj_vec3 r2 = lobj_vec3_cross(c0, c1);
    real d = lobj_vec3_dot(c0, r0); /* det(m / s), at most about 5.2 */
    if (d == 0) {
        *err = LOBJ_ERR_INVALID_ARG;
        return lobj_mat3_zero();
    }

    /* inv(m) = (adj(m/s) / det(m/s)) / s. Dividing by d and s separately
     * (never by d * s, which can overflow to infinity for s near FLT_MAX and
     * turn every entry into 0, or underflow for tiny s) keeps every
     * intermediate in range unless the true inverse itself is not. */
    lobj_mat3 inv = lobj_mat3_from_cols(
        lobj_vec3_make(r0.x / d / s, r1.x / d / s, r2.x / d / s),
        lobj_vec3_make(r0.y / d / s, r1.y / d / s, r2.y / d / s),
        lobj_vec3_make(r0.z / d / s, r1.z / d / s, r2.z / d / s));
    if (!lobj_mat3_is_finite(&inv)) {
        *err = LOBJ_ERR_INVALID_ARG;
        return lobj_mat3_zero();
    }
    *err = LOBJ_OK;
    return inv;
}

/** Rotation matrix of the unit quaternion q. */
static inline lobj_mat3 lobj_mat3_from_quat(lobj_quat q)
{
    real xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    real xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    real wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    return lobj_mat3_from_cols(
        lobj_vec3_make(1 - 2 * (yy + zz), 2 * (xy + wz),     2 * (xz - wy)),
        lobj_vec3_make(2 * (xy - wz),     1 - 2 * (xx + zz), 2 * (yz + wx)),
        lobj_vec3_make(2 * (xz + wy),     2 * (yz - wx),     1 - 2 * (xx + yy)));
}

/**
 * @brief r * m * rᵀ: a tensor expressed in a rotated frame.
 *
 * Takes a tensor such as an inertia tensor from a child's frame to its
 * parent's frame (§8).
 *
 * @param r Rotation from child to parent frame (orthonormal).
 * @param m Tensor in the child's frame.
 * @return The tensor in the parent's frame.
 */
static inline lobj_mat3 lobj_mat3_rotate_tensor(const lobj_mat3 *r,
                                                const lobj_mat3 *m)
{
    lobj_mat3 rt = lobj_mat3_transpose(r);
    lobj_mat3 rm = lobj_mat3_mul(r, m);
    return lobj_mat3_mul(&rm, &rt);
}

/** @} */

/* ------------------------------------------------------------------------ */
/** @name mat4
 *  @{ */

/** Matrix from its four columns. */
static inline lobj_mat4 lobj_mat4_from_cols(lobj_vec4 c0, lobj_vec4 c1,
                                            lobj_vec4 c2, lobj_vec4 c3)
{
    lobj_mat4 m = { { c0, c1, c2, c3 } };
    return m;
}

/** Identity matrix. */
static inline lobj_mat4 lobj_mat4_identity(void)
{
    return lobj_mat4_from_cols(lobj_vec4_make(1, 0, 0, 0), lobj_vec4_make(0, 1, 0, 0),
                               lobj_vec4_make(0, 0, 1, 0), lobj_vec4_make(0, 0, 0, 1));
}

/** m * v. */
static inline lobj_vec4 lobj_mat4_mul_vec4(const lobj_mat4 *m, lobj_vec4 v)
{
    lobj_vec4 r = lobj_vec4_scale(m->c[0], v.x);
    r = lobj_vec4_add(r, lobj_vec4_scale(m->c[1], v.y));
    r = lobj_vec4_add(r, lobj_vec4_scale(m->c[2], v.z));
    return lobj_vec4_add(r, lobj_vec4_scale(m->c[3], v.w));
}

/** a * b: applying the result applies b first, then a. */
static inline lobj_mat4 lobj_mat4_mul(const lobj_mat4 *a, const lobj_mat4 *b)
{
    return lobj_mat4_from_cols(lobj_mat4_mul_vec4(a, b->c[0]),
                               lobj_mat4_mul_vec4(a, b->c[1]),
                               lobj_mat4_mul_vec4(a, b->c[2]),
                               lobj_mat4_mul_vec4(a, b->c[3]));
}

/** Transpose of m. */
static inline lobj_mat4 lobj_mat4_transpose(const lobj_mat4 *m)
{
    return lobj_mat4_from_cols(
        lobj_vec4_make(m->c[0].x, m->c[1].x, m->c[2].x, m->c[3].x),
        lobj_vec4_make(m->c[0].y, m->c[1].y, m->c[2].y, m->c[3].y),
        lobj_vec4_make(m->c[0].z, m->c[1].z, m->c[2].z, m->c[3].z),
        lobj_vec4_make(m->c[0].w, m->c[1].w, m->c[2].w, m->c[3].w));
}

/** @} */

/* ------------------------------------------------------------------------ */
/** @name Transforms
 *  Rigid transforms: rotate, then translate.
 *  @{ */

/** No rotation, no translation. */
static inline lobj_transform lobj_transform_identity(void)
{
    lobj_transform t = { lobj_vec3_make(0, 0, 0), lobj_quat_make(0, 0, 0, 1) };
    return t;
}

/** Transform from a position and a unit quaternion. */
static inline lobj_transform lobj_transform_make(lobj_vec3 position,
                                                 lobj_quat rotation)
{
    lobj_transform t = { position, rotation };
    return t;
}

/** Point p transformed by t: `R * p + position`. */
static inline lobj_vec3 lobj_transform_point(const lobj_transform *t, lobj_vec3 p)
{
    return lobj_vec3_add(lobj_quat_rotate(t->rotation, p), t->position);
}

/** Direction d transformed by t: rotation only, no translation. */
static inline lobj_vec3 lobj_transform_direction(const lobj_transform *t,
                                                 lobj_vec3 d)
{
    return lobj_quat_rotate(t->rotation, d);
}

/** a * b: applying the result applies b first, then a. */
static inline lobj_transform lobj_transform_mul(const lobj_transform *a,
                                                const lobj_transform *b)
{
    return lobj_transform_make(lobj_transform_point(a, b->position),
                               lobj_quat_mul(a->rotation, b->rotation));
}

/** Inverse of t. Exact for a unit rotation; no failure case. */
static inline lobj_transform lobj_transform_inverse(const lobj_transform *t)
{
    lobj_quat inv = lobj_quat_conjugate(t->rotation);
    return lobj_transform_make(lobj_vec3_neg(lobj_quat_rotate(inv, t->position)),
                               inv);
}

/** t as a 4x4 matrix, for renderers. */
static inline lobj_mat4 lobj_transform_to_mat4(const lobj_transform *t)
{
    lobj_mat3 r = lobj_mat3_from_quat(t->rotation);
    return lobj_mat4_from_cols(lobj_vec4_from_vec3(r.c[0], 0),
                               lobj_vec4_from_vec3(r.c[1], 0),
                               lobj_vec4_from_vec3(r.c[2], 0),
                               lobj_vec4_from_vec3(t->position, 1));
}

/**
 * @brief True if t is finite and its rotation is unit length.
 *
 * Use lobj_quat_normalize() instead to accept any non-zero rotation.
 *
 * @param t   Transform to check.
 * @param eps Allowed difference between the squared length of the rotation
 *            and 1.
 */
static inline bool lobj_transform_is_valid(const lobj_transform *t, real eps)
{
    return lobj_vec3_is_finite(t->position) && lobj_quat_is_finite(t->rotation) &&
           lobj_real_abs(lobj_quat_dot(t->rotation, t->rotation) - 1) <= eps;
}

/** @} */

/* ------------------------------------------------------------------------ */
/** @name Bounding boxes
 *  @{ */

/**
 * @brief An empty box (min = +inf, max = -inf).
 *
 * It contains nothing, and expanding it by any point gives a box around that
 * point, so it is the starting value for accumulating a box.
 */
static inline lobj_aabb lobj_aabb_empty(void)
{
    lobj_aabb b = { lobj_vec3_splat((real)INFINITY), lobj_vec3_splat(-(real)INFINITY) };
    return b;
}

/** Box from its corners. */
static inline lobj_aabb lobj_aabb_make(lobj_vec3 min, lobj_vec3 max)
{
    lobj_aabb b = { min, max };
    return b;
}

/** Box from its center and half-extents. */
static inline lobj_aabb lobj_aabb_from_center(lobj_vec3 center, lobj_vec3 half_extents)
{
    return lobj_aabb_make(lobj_vec3_sub(center, half_extents),
                          lobj_vec3_add(center, half_extents));
}

/** True if b contains no points (some min component exceeds max, or is NaN). */
static inline bool lobj_aabb_is_empty(const lobj_aabb *b)
{
    return !(b->min.x <= b->max.x && b->min.y <= b->max.y && b->min.z <= b->max.z);
}

/** Smallest box containing b and p. */
static inline lobj_aabb lobj_aabb_expand_point(const lobj_aabb *b, lobj_vec3 p)
{
    return lobj_aabb_make(lobj_vec3_min(b->min, p), lobj_vec3_max(b->max, p));
}

/** Smallest box containing a and b. */
static inline lobj_aabb lobj_aabb_union(const lobj_aabb *a, const lobj_aabb *b)
{
    return lobj_aabb_make(lobj_vec3_min(a->min, b->min), lobj_vec3_max(a->max, b->max));
}

/**
 * @brief Smallest box containing all points.
 *
 * @param points Array of count points; may be NULL if count is 0.
 * @param count  Number of points.
 * @return The box, or an empty box if count is 0.
 */
static inline lobj_aabb lobj_aabb_from_points(const lobj_vec3 *points, size_t count)
{
    lobj_aabb b = lobj_aabb_empty();
    for (size_t i = 0; i < count; i++)
        b = lobj_aabb_expand_point(&b, points[i]);
    return b;
}

/** @cond INTERNAL */
/* Midpoint and half-span of [lo, hi] that neither overflow for large values
 * nor lose precision for subnormal ones.
 *
 * Halving is exact for any value of magnitude >= 1, so when either bound is
 * that large each bound is halved first: nothing can overflow and the only
 * rounding is in the final add or subtract. When both are below 1, nothing
 * can overflow either, and lo + (hi - lo) / 2 keeps subnormals exact
 * (halving them first would round away their lowest bit: an earlier version
 * turned a center of 3 * FLT_TRUE_MIN into 4).
 *
 * MSVC's optimizer constant-folds both branches when the inputs are
 * constants and reports C4756 ("overflow in constant arithmetic") for the
 * branch that is not taken, e.g. hi - lo for bounds of +/-3e38. That is a
 * false positive, so it is disabled for these two helpers only. */
static inline bool lobj__halve_first(real lo, real hi)
{
    return lobj_real_abs(lo) >= 1 || lobj_real_abs(hi) >= 1;
}

#ifdef _MSC_VER
#pragma warning(push)
#pragma warning(disable : 4756)
#endif

static inline real lobj__midpoint(real lo, real hi)
{
    if (lobj__halve_first(lo, hi))
        return lo * (real)0.5 + hi * (real)0.5;
    return lo + (hi - lo) * (real)0.5;
}

static inline real lobj__half_span(real lo, real hi)
{
    if (lobj__halve_first(lo, hi))
        return hi * (real)0.5 - lo * (real)0.5;
    return (hi - lo) * (real)0.5;
}

#ifdef _MSC_VER
#pragma warning(pop)
#endif
/** @endcond */

/** Center of b. Not meaningful for an empty box.
 *  Does not overflow for any finite box, and is exact for a degenerate one. */
static inline lobj_vec3 lobj_aabb_center(const lobj_aabb *b)
{
    return lobj_vec3_make(lobj__midpoint(b->min.x, b->max.x),
                          lobj__midpoint(b->min.y, b->max.y),
                          lobj__midpoint(b->min.z, b->max.z));
}

/** Half of the size of b along each axis. Not meaningful for an empty box.
 *  Does not overflow for any finite box. */
static inline lobj_vec3 lobj_aabb_half_extents(const lobj_aabb *b)
{
    return lobj_vec3_make(lobj__half_span(b->min.x, b->max.x),
                          lobj__half_span(b->min.y, b->max.y),
                          lobj__half_span(b->min.z, b->max.z));
}

/** True if p is inside b. Points on the boundary are inside. */
static inline bool lobj_aabb_contains_point(const lobj_aabb *b, lobj_vec3 p)
{
    return p.x >= b->min.x && p.x <= b->max.x && p.y >= b->min.y &&
           p.y <= b->max.y && p.z >= b->min.z && p.z <= b->max.z;
}

/** True if a and b overlap. Boxes that only touch overlap. */
static inline bool lobj_aabb_overlaps(const lobj_aabb *a, const lobj_aabb *b)
{
    return a->min.x <= b->max.x && a->max.x >= b->min.x &&
           a->min.y <= b->max.y && a->max.y >= b->min.y &&
           a->min.z <= b->max.z && a->max.z >= b->min.z;
}

/**
 * @brief Box around b after transforming it by t.
 *
 * The result contains every transformed point of b, but is generally larger
 * than the tightest box around the transformed shape; shape queries can do
 * better per shape.
 *
 * @param b Box in local space.
 * @param t Transform to apply.
 * @return The transformed box. An empty box stays empty.
 */
static inline lobj_aabb lobj_aabb_transform(const lobj_aabb *b, const lobj_transform *t)
{
    if (lobj_aabb_is_empty(b))
        return lobj_aabb_empty();
    lobj_mat3 r = lobj_mat3_from_quat(t->rotation);
    lobj_mat3 abs_r = lobj_mat3_from_cols(lobj_vec3_abs(r.c[0]), lobj_vec3_abs(r.c[1]),
                                          lobj_vec3_abs(r.c[2]));
    lobj_vec3 center = lobj_transform_point(t, lobj_aabb_center(b));
    lobj_vec3 half = lobj_aabb_half_extents(b);
    return lobj_aabb_from_center(center, lobj_mat3_mul_vec3(&abs_r, half));
}

/** @} */

/** @} */ /* end of group lobj_math */

#ifdef __cplusplus
}
#endif

#endif /* LOBJ_MATH_H */
