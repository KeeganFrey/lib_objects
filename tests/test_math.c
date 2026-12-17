/* Tests for lobj_math.h (design note §3, §5, §8). These pin down the numeric
 * edge cases for the math functions (§10): zero, NaN and infinite inputs,
 * and float underflow and overflow. */
#include "lib_objects/lobj_math.h"
#include "test_check.h"

#include <float.h>

#define EPS ((real)1e-5)

/* Any value that is not LOBJ_OK, to prove *err is always written. */
#define ERR_GARBAGE ((lobj_result)0x7f)

#define V3(x, y, z) lobj_vec3_make((real)(x), (real)(y), (real)(z))
#define NEAR(a, b) lobj_real_approx_eq((a), (b), EPS)
#define VNEAR(a, b) lobj_vec3_approx_eq((a), (b), EPS)

static const lobj_vec3 X = { 1, 0, 0 };
static const lobj_vec3 Y = { 0, 1, 0 };
static const lobj_vec3 Z = { 0, 0, 1 };

static int is_zero_quat(lobj_quat q)
{
    return q.x == 0 && q.y == 0 && q.z == 0 && q.w == 0;
}

/* ---- scalars ----------------------------------------------------------- */

static void scalar_helpers(void)
{
    CHECK(NEAR(lobj_real_sqrt(16), 4));
    CHECK(lobj_real_abs(-2) == 2);
    CHECK(lobj_real_min(1, 2) == 1 && lobj_real_max(1, 2) == 2);
    CHECK(lobj_real_clamp(5, 0, 1) == 1);
    CHECK(lobj_real_clamp(-5, 0, 1) == 0);
    CHECK(lobj_real_clamp((real)0.5, 0, 1) == (real)0.5);
    CHECK(lobj_real_lerp(2, 4, (real)0.5) == 3);
    CHECK(NEAR(lobj_real_sin(LOBJ_PI / 2), 1));
    CHECK(NEAR(lobj_real_cos(LOBJ_PI), -1));
}

static void finite_checks(void)
{
    CHECK(lobj_real_is_finite(1));
    CHECK(!lobj_real_is_finite((real)NAN));
    CHECK(!lobj_real_is_finite((real)INFINITY));
    CHECK(!lobj_real_is_finite(-(real)INFINITY));
    CHECK(lobj_vec3_is_finite(V3(1, 2, 3)));
    CHECK(!lobj_vec3_is_finite(V3(1, NAN, 3)));
    CHECK(!lobj_vec3_is_finite(V3(1, 2, INFINITY)));
}

static void approx_eq(void)
{
    CHECK(lobj_real_approx_eq(1, 1 + (real)1e-7, EPS));
    CHECK(!lobj_real_approx_eq(1, (real)1.001, EPS));
    /* Relative for large values, absolute near zero. */
    CHECK(lobj_real_approx_eq((real)1e10, (real)1.000001e10, EPS));
    CHECK(lobj_real_approx_eq(0, (real)1e-7, EPS));
    CHECK(!lobj_real_approx_eq((real)NAN, (real)NAN, EPS));
    CHECK(!lobj_real_approx_eq((real)NAN, 1, EPS));
    /* An infinity must not make the tolerance infinite and match anything. */
    CHECK(!lobj_real_approx_eq((real)INFINITY, (real)3e38, EPS));
    CHECK(!lobj_real_approx_eq(0, -(real)INFINITY, EPS));
    CHECK(!lobj_real_approx_eq((real)INFINITY, -(real)INFINITY, EPS));
    CHECK(lobj_real_approx_eq((real)INFINITY, (real)INFINITY, EPS));
    CHECK(lobj_real_approx_eq((real)3e38, (real)3.0000001e38, EPS));
}

/* ---- vec3 -------------------------------------------------------------- */

static void vec3_arithmetic(void)
{
    lobj_vec3 a = V3(1, 2, 3), b = V3(4, 5, 6);
    CHECK(VNEAR(lobj_vec3_add(a, b), V3(5, 7, 9)));
    CHECK(VNEAR(lobj_vec3_sub(a, b), V3(-3, -3, -3)));
    CHECK(VNEAR(lobj_vec3_neg(a), V3(-1, -2, -3)));
    CHECK(VNEAR(lobj_vec3_scale(a, 2), V3(2, 4, 6)));
    CHECK(VNEAR(lobj_vec3_mul(a, b), V3(4, 10, 18)));
    CHECK(VNEAR(lobj_vec3_madd(a, b, 2), V3(9, 12, 15)));
    CHECK(lobj_vec3_dot(a, b) == 32);
    CHECK(lobj_vec3_length_sq(a) == 14);
    CHECK(NEAR(lobj_vec3_length(V3(3, 4, 0)), 5));
    CHECK(NEAR(lobj_vec3_distance(a, b), lobj_real_sqrt(27)));
    CHECK(VNEAR(lobj_vec3_min(V3(1, 5, 3), V3(4, 2, 6)), V3(1, 2, 3)));
    CHECK(VNEAR(lobj_vec3_max(V3(1, 5, 3), V3(4, 2, 6)), V3(4, 5, 6)));
    CHECK(VNEAR(lobj_vec3_abs(V3(-1, 2, -3)), V3(1, 2, 3)));
    CHECK(VNEAR(lobj_vec3_lerp(a, b, (real)0.5), V3(2.5, 3.5, 4.5)));
    CHECK(lobj_vec3_get(a, 0) == 1 && lobj_vec3_get(a, 1) == 2 &&
          lobj_vec3_get(a, 2) == 3);
}

static void vec3_cross_is_right_handed(void)
{
    CHECK(VNEAR(lobj_vec3_cross(X, Y), Z));
    CHECK(VNEAR(lobj_vec3_cross(Y, Z), X));
    CHECK(VNEAR(lobj_vec3_cross(Z, X), Y));
    CHECK(VNEAR(lobj_vec3_cross(Y, X), lobj_vec3_neg(Z)));
    lobj_vec3 a = V3(1, 2, 3), b = V3(-2, 0.5, 4);
    lobj_vec3 c = lobj_vec3_cross(a, b);
    CHECK(NEAR(lobj_vec3_dot(c, a), 0));
    CHECK(NEAR(lobj_vec3_dot(c, b), 0));
}

static void vec3_normalize(void)
{
    lobj_result err = ERR_GARBAGE;
    lobj_vec3 n = lobj_vec3_normalize(V3(3, 0, 4), &err);
    CHECK(err == LOBJ_OK);
    CHECK(VNEAR(n, V3(0.6, 0, 0.8)));

    n = lobj_vec3_normalize(V3(-2, -2, -2), &err);
    CHECK(err == LOBJ_OK);
    CHECK(NEAR(lobj_vec3_length(n), 1));
}

static void vec3_normalize_extreme_magnitudes(void)
{
    lobj_result err = ERR_GARBAGE;

    /* length_sq underflows to 0 in float, but the vector is valid. */
    lobj_vec3 n = lobj_vec3_normalize(V3(3e-30, 0, 4e-30), &err);
    CHECK(err == LOBJ_OK);
    CHECK(VNEAR(n, V3(0.6, 0, 0.8)));

    /* Smallest positive subnormal float. */
    err = ERR_GARBAGE;
    n = lobj_vec3_normalize(V3(0, FLT_TRUE_MIN, 0), &err);
    CHECK(err == LOBJ_OK);
    CHECK(VNEAR(n, Y));

    /* length_sq overflows to infinity in float, but the vector is valid. */
    err = ERR_GARBAGE;
    n = lobj_vec3_normalize(V3(3e30, 0, -4e30), &err);
    CHECK(err == LOBJ_OK);
    CHECK(VNEAR(n, V3(0.6, 0, -0.8)));

    err = ERR_GARBAGE;
    n = lobj_vec3_normalize(V3(FLT_MAX, FLT_MAX, FLT_MAX), &err);
    CHECK(err == LOBJ_OK);
    CHECK(NEAR(lobj_vec3_length(n), 1));
}

static void vec3_normalize_invalid(void)
{
    lobj_vec3 bad[] = {
        V3(0, 0, 0), V3(-0.0, 0, 0), V3(NAN, 1, 1), V3(1, INFINITY, 1),
        V3(1, 1, -INFINITY),
    };
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        lobj_result err = ERR_GARBAGE;
        lobj_vec3 n = lobj_vec3_normalize(bad[i], &err);
        CHECK(err == LOBJ_ERR_INVALID_ARG);
        CHECK(n.x == 0 && n.y == 0 && n.z == 0);
    }
}

/* ---- vec4 -------------------------------------------------------------- */

static void vec4_basics(void)
{
    lobj_vec4 a = lobj_vec4_make(1, 2, 3, 4), b = lobj_vec4_make(5, 6, 7, 8);
    CHECK(lobj_vec4_dot(a, b) == 70);
    lobj_vec4 s = lobj_vec4_add(a, lobj_vec4_scale(b, 2));
    CHECK(s.x == 11 && s.y == 14 && s.z == 17 && s.w == 20);
    lobj_vec4 d = lobj_vec4_sub(b, a);
    CHECK(d.x == 4 && d.y == 4 && d.z == 4 && d.w == 4);
    CHECK(VNEAR(lobj_vec4_xyz(lobj_vec4_from_vec3(V3(1, 2, 3), 9)), V3(1, 2, 3)));
    CHECK(lobj_vec4_from_vec3(V3(1, 2, 3), 9).w == 9);
    CHECK(!lobj_vec4_is_finite(lobj_vec4_make(0, 0, 0, NAN)));
}

/* ---- quat -------------------------------------------------------------- */

static lobj_quat axis_angle(lobj_vec3 axis, real angle)
{
    lobj_result err;
    lobj_quat q = lobj_quat_from_axis_angle(axis, angle, &err);
    CHECK(err == LOBJ_OK);
    return q;
}

static void quat_identity_does_nothing(void)
{
    lobj_quat id = lobj_quat_identity();
    lobj_vec3 v = V3(1, -2, 3);
    CHECK(VNEAR(lobj_quat_rotate(id, v), v));
    lobj_quat q = axis_angle(V3(1, 1, 0), 1);
    lobj_quat a = lobj_quat_mul(id, q), b = lobj_quat_mul(q, id);
    CHECK(NEAR(lobj_quat_dot(a, q), 1) && NEAR(lobj_quat_dot(b, q), 1));
}

static void quat_rotations_follow_right_hand_rule(void)
{
    real h = LOBJ_PI / 2;
    /* +90 degrees about Y: X -> -Z, Z -> X. */
    lobj_quat qy = axis_angle(Y, h);
    CHECK(VNEAR(lobj_quat_rotate(qy, X), lobj_vec3_neg(Z)));
    CHECK(VNEAR(lobj_quat_rotate(qy, Z), X));
    CHECK(VNEAR(lobj_quat_rotate(qy, Y), Y));
    /* +90 degrees about Z: X -> Y. About X: Y -> Z. */
    CHECK(VNEAR(lobj_quat_rotate(axis_angle(Z, h), X), Y));
    CHECK(VNEAR(lobj_quat_rotate(axis_angle(X, h), Y), Z));
    /* Axis need not be unit length. */
    CHECK(VNEAR(lobj_quat_rotate(axis_angle(V3(0, 0, 7), h), X), Y));
}

static void quat_mul_composes_right_to_left(void)
{
    real h = LOBJ_PI / 2;
    lobj_quat a = axis_angle(Z, h); /* X -> Y */
    lobj_quat b = axis_angle(Y, h); /* X -> -Z */
    /* mul(a, b) applies b first: X -> -Z -> (a leaves Z alone) -Z. */
    CHECK(VNEAR(lobj_quat_rotate(lobj_quat_mul(a, b), X), lobj_vec3_neg(Z)));
    /* mul(b, a) applies a first: X -> Y -> (b leaves Y alone) Y. */
    CHECK(VNEAR(lobj_quat_rotate(lobj_quat_mul(b, a), X), Y));

    lobj_vec3 v = V3(0.3, -1.2, 2.5);
    lobj_quat c = axis_angle(V3(1, 2, 3), (real)0.7);
    lobj_quat d = axis_angle(V3(-2, 1, 0.5), (real)-1.9);
    CHECK(VNEAR(lobj_quat_rotate(lobj_quat_mul(c, d), v),
                lobj_quat_rotate(c, lobj_quat_rotate(d, v))));
}

static void quat_conjugate_inverts(void)
{
    lobj_quat q = axis_angle(V3(1, 2, 3), (real)0.7);
    lobj_vec3 v = V3(4, 5, -6);
    CHECK(VNEAR(lobj_quat_rotate(lobj_quat_conjugate(q),
                                 lobj_quat_rotate(q, v)), v));
    lobj_quat p = lobj_quat_mul(q, lobj_quat_conjugate(q));
    CHECK(NEAR(p.x, 0) && NEAR(p.y, 0) && NEAR(p.z, 0) && NEAR(p.w, 1));
}

static void quat_rotation_preserves_length(void)
{
    lobj_quat q = axis_angle(V3(-1, 0.5, 2), (real)2.3);
    lobj_vec3 v = V3(3, -7, 1);
    CHECK(NEAR(lobj_vec3_length(lobj_quat_rotate(q, v)), lobj_vec3_length(v)));
}

static void quat_normalize(void)
{
    lobj_result err = ERR_GARBAGE;
    lobj_quat q = lobj_quat_normalize(lobj_quat_make(0, 0, 0, 5), &err);
    CHECK(err == LOBJ_OK);
    CHECK(q.x == 0 && q.y == 0 && q.z == 0 && NEAR(q.w, 1));

    err = ERR_GARBAGE;
    q = lobj_quat_normalize(lobj_quat_make(1, 1, 1, 1), &err);
    CHECK(err == LOBJ_OK);
    CHECK(NEAR(q.x, 0.5) && NEAR(q.w, 0.5));

    /* Extreme but valid magnitudes. */
    err = ERR_GARBAGE;
    q = lobj_quat_normalize(lobj_quat_make(1e-30f, 0, 0, 1e-30f), &err);
    CHECK(err == LOBJ_OK);
    CHECK(NEAR(lobj_quat_length(q), 1));
    err = ERR_GARBAGE;
    q = lobj_quat_normalize(lobj_quat_make(FLT_MAX, 0, -FLT_MAX, 0), &err);
    CHECK(err == LOBJ_OK);
    CHECK(NEAR(lobj_quat_length(q), 1));
}

static void quat_normalize_invalid(void)
{
    /* The zero quaternion is what a zero-initialized transform holds (§9.3). */
    lobj_quat bad[] = {
        lobj_quat_make(0, 0, 0, 0), lobj_quat_make(NAN, 0, 0, 1),
        lobj_quat_make(0, INFINITY, 0, 1), lobj_quat_make(0, 0, 0, -INFINITY),
    };
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        lobj_result err = ERR_GARBAGE;
        CHECK(is_zero_quat(lobj_quat_normalize(bad[i], &err)));
        CHECK(err == LOBJ_ERR_INVALID_ARG);
    }
}

static void quat_from_axis_angle_invalid(void)
{
    lobj_result err = ERR_GARBAGE;
    CHECK(is_zero_quat(lobj_quat_from_axis_angle(V3(0, 0, 0), 1, &err)));
    CHECK(err == LOBJ_ERR_INVALID_ARG);

    err = ERR_GARBAGE;
    CHECK(is_zero_quat(lobj_quat_from_axis_angle(V3(NAN, 0, 1), 1, &err)));
    CHECK(err == LOBJ_ERR_INVALID_ARG);

    err = ERR_GARBAGE;
    CHECK(is_zero_quat(lobj_quat_from_axis_angle(Y, (real)NAN, &err)));
    CHECK(err == LOBJ_ERR_INVALID_ARG);

    err = ERR_GARBAGE;
    CHECK(is_zero_quat(lobj_quat_from_axis_angle(Y, (real)INFINITY, &err)));
    CHECK(err == LOBJ_ERR_INVALID_ARG);
}

/* ---- mat3 -------------------------------------------------------------- */

static lobj_mat3 sample_mat3(void)
{
    /* Columns; det = 1*(5*10-6*8) - 4*(2*10-3*8) + 7*(2*6-3*5) = 2+16-21 = -3 */
    return lobj_mat3_from_cols(V3(1, 2, 3), V3(4, 5, 6), V3(7, 8, 10));
}

static void mat3_layout_is_column_major(void)
{
    lobj_mat3 m = sample_mat3();
    /* Element (row 0, column 1) is the x of column 1. */
    CHECK(VNEAR(lobj_mat3_row(&m, 0), V3(1, 4, 7)));
    CHECK(VNEAR(lobj_mat3_row(&m, 2), V3(3, 6, 10)));
    /* M * e_j is column j. */
    CHECK(VNEAR(lobj_mat3_mul_vec3(&m, Y), m.c[1]));
    CHECK(VNEAR(lobj_mat3_mul_vec3(&m, V3(1, 1, 1)), V3(12, 15, 19)));

    lobj_mat3 t = lobj_mat3_transpose(&m);
    CHECK(VNEAR(t.c[0], V3(1, 4, 7)));
    lobj_mat3 tt = lobj_mat3_transpose(&t);
    CHECK(lobj_mat3_approx_eq(&tt, &m, EPS));
}

static void mat3_arithmetic(void)
{
    lobj_mat3 m = sample_mat3(), id = lobj_mat3_identity();
    lobj_mat3 p = lobj_mat3_mul(&m, &id), q = lobj_mat3_mul(&id, &m);
    CHECK(lobj_mat3_approx_eq(&p, &m, EPS));
    CHECK(lobj_mat3_approx_eq(&q, &m, EPS));

    lobj_mat3 two = lobj_mat3_add(&m, &m), s = lobj_mat3_scale(&m, 2);
    CHECK(lobj_mat3_approx_eq(&two, &s, EPS));
    lobj_mat3 z = lobj_mat3_sub(&m, &m), zero = lobj_mat3_zero();
    CHECK(lobj_mat3_approx_eq(&z, &zero, EPS));

    CHECK(lobj_mat3_trace(&m) == 16);
    CHECK(NEAR(lobj_mat3_det(&m), -3));
    CHECK(NEAR(lobj_mat3_det(&id), 1));

    /* (A B) v == A (B v) */
    lobj_mat3 b = lobj_mat3_from_cols(V3(0, 1, 2), V3(-1, 3, 0.5), V3(2, 2, -1));
    lobj_mat3 ab = lobj_mat3_mul(&m, &b);
    lobj_vec3 v = V3(0.5, -1, 2);
    CHECK(VNEAR(lobj_mat3_mul_vec3(&ab, v),
                lobj_mat3_mul_vec3(&m, lobj_mat3_mul_vec3(&b, v))));

    lobj_mat3 o = lobj_mat3_outer(V3(1, 2, 3), V3(4, 5, 6));
    CHECK(VNEAR(lobj_mat3_row(&o, 1), V3(8, 10, 12)));

    lobj_mat3 d = lobj_mat3_diag(V3(2, 3, 4));
    CHECK(VNEAR(lobj_mat3_mul_vec3(&d, V3(1, 1, 1)), V3(2, 3, 4)));
}

static void mat3_inverse(void)
{
    lobj_mat3 m = sample_mat3(), id = lobj_mat3_identity();
    lobj_result err = ERR_GARBAGE;
    lobj_mat3 inv = lobj_mat3_inverse(&m, &err);
    CHECK(err == LOBJ_OK);
    lobj_mat3 p = lobj_mat3_mul(&m, &inv), q = lobj_mat3_mul(&inv, &m);
    CHECK(lobj_mat3_approx_eq(&p, &id, EPS));
    CHECK(lobj_mat3_approx_eq(&q, &id, EPS));

    err = ERR_GARBAGE;
    lobj_mat3 iid = lobj_mat3_inverse(&id, &err);
    CHECK(err == LOBJ_OK);
    CHECK(lobj_mat3_approx_eq(&iid, &id, EPS));
}

static void mat3_inverse_extreme_magnitudes(void)
{
    /* det = 1e-60 is 0 in float, but the inverse (1e20) is representable:
     * the tiny-shape inertia case from §8. */
    lobj_result err = ERR_GARBAGE;
    lobj_mat3 tiny = lobj_mat3_diag(V3(1e-20, 2e-20, 4e-20));
    lobj_mat3 inv = lobj_mat3_inverse(&tiny, &err);
    CHECK(err == LOBJ_OK);
    CHECK(VNEAR(lobj_vec3_scale(lobj_mat3_row(&inv, 0), (real)1e-20), X));
    CHECK(NEAR(inv.c[2].z * (real)4e-20, 1));

    /* det = 1e60 overflows in float; the inverse is still representable. */
    err = ERR_GARBAGE;
    lobj_mat3 huge = lobj_mat3_diag(V3(1e20, 1e20, 1e20));
    inv = lobj_mat3_inverse(&huge, &err);
    CHECK(err == LOBJ_OK);
    CHECK(NEAR(inv.c[1].y * (real)1e20, 1));

    /* Entries near FLT_MAX with det(m / s) = 2: det(m / s) * s overflows to
     * infinity, which used to turn every entry into 0 and report LOBJ_OK.
     * The true inverse (about 1.7e-39) is subnormal but representable. */
    err = ERR_GARBAGE;
    real big = (real)3e38;
    lobj_mat3 near_max = lobj_mat3_from_cols(V3(big, -big, 0), V3(big, big, 0),
                                             V3(0, 0, big));
    inv = lobj_mat3_inverse(&near_max, &err);
    CHECK(err == LOBJ_OK);
    CHECK(inv.c[0].x > 0); /* not the all-zero matrix */
    lobj_mat3 prod = lobj_mat3_mul(&near_max, &inv), id = lobj_mat3_identity();
    /* Subnormal results carry fewer significant bits, so a looser tolerance. */
    CHECK(lobj_mat3_approx_eq(&prod, &id, (real)1e-4));

    /* The mirror case: small entries with a small det(m / s), where
     * det(m / s) * s used to lose precision in the subnormal range. */
    err = ERR_GARBAGE;
    real small = (real)1e-36;
    lobj_mat3 near_min = lobj_mat3_from_cols(V3(small, 0, 0), V3(0, small / 64, 0),
                                             V3(0, 0, small / 64));
    inv = lobj_mat3_inverse(&near_min, &err);
    CHECK(err == LOBJ_OK);
    prod = lobj_mat3_mul(&near_min, &inv);
    CHECK(lobj_mat3_approx_eq(&prod, &id, EPS));

    /* A true inverse beyond float range fails. */
    err = ERR_GARBAGE;
    lobj_mat3 sub = lobj_mat3_diag(V3(1e-39, 1e-39, 1e-39));
    inv = lobj_mat3_inverse(&sub, &err);
    CHECK(err == LOBJ_ERR_INVALID_ARG);
}

static void mat3_inverse_invalid(void)
{
    lobj_mat3 zero = lobj_mat3_zero();
    lobj_mat3 bad[] = {
        lobj_mat3_zero(),
        /* Singular matrices. The largest entry is a power of two so the
         * scaling inside lobj_mat3_inverse is exact and det is exactly 0. */
        /* rank 2: third column = first + second */
        lobj_mat3_from_cols(V3(1, 2, 3), V3(1, 2, 5), V3(2, 4, 8)),
        /* rank 1 */
        lobj_mat3_from_cols(V3(1, 2, 4), V3(2, 4, 8), V3(-1, -2, -4)),
        lobj_mat3_diag(V3(1, NAN, 1)),
        /* Infinite input whose adjugate / det would look finite. */
        lobj_mat3_diag(V3(INFINITY, 1, 1)),
    };
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        lobj_result err = ERR_GARBAGE;
        lobj_mat3 inv = lobj_mat3_inverse(&bad[i], &err);
        CHECK(err == LOBJ_ERR_INVALID_ARG);
        CHECK(lobj_mat3_approx_eq(&inv, &zero, 0));
    }
}

static void mat3_from_quat_matches_rotate(void)
{
    lobj_quat q = axis_angle(V3(1, -2, 0.5), (real)1.3);
    lobj_mat3 r = lobj_mat3_from_quat(q);
    lobj_vec3 v = V3(2, 0.5, -3);
    CHECK(VNEAR(lobj_mat3_mul_vec3(&r, v), lobj_quat_rotate(q, v)));
    /* Rotation matrices are orthonormal with det +1. */
    lobj_mat3 rt = lobj_mat3_transpose(&r), p = lobj_mat3_mul(&r, &rt);
    lobj_mat3 id = lobj_mat3_identity();
    CHECK(lobj_mat3_approx_eq(&p, &id, EPS));
    CHECK(NEAR(lobj_mat3_det(&r), 1));
}

static void mat3_rotate_tensor(void)
{
    /* Box inertia diag(a, b, c) rotated 90 degrees about Z swaps a and b. */
    lobj_mat3 r = lobj_mat3_from_quat(axis_angle(Z, LOBJ_PI / 2));
    lobj_mat3 inertia = lobj_mat3_diag(V3(1, 2, 3));
    lobj_mat3 rotated = lobj_mat3_rotate_tensor(&r, &inertia);
    lobj_mat3 expect = lobj_mat3_diag(V3(2, 1, 3));
    CHECK(lobj_mat3_approx_eq(&rotated, &expect, EPS));
    /* The trace is invariant under rotation. */
    lobj_mat3 r2 = lobj_mat3_from_quat(axis_angle(V3(1, 1, 1), (real)0.4));
    lobj_mat3 rot2 = lobj_mat3_rotate_tensor(&r2, &inertia);
    CHECK(NEAR(lobj_mat3_trace(&rot2), 6));
}

/* ---- mat4 -------------------------------------------------------------- */

static void mat4_basics(void)
{
    lobj_mat4 id = lobj_mat4_identity();
    lobj_vec4 v = lobj_vec4_make(1, 2, 3, 1);
    lobj_vec4 r = lobj_mat4_mul_vec4(&id, v);
    CHECK(r.x == 1 && r.y == 2 && r.z == 3 && r.w == 1);

    lobj_mat4 m = lobj_mat4_from_cols(
        lobj_vec4_make(1, 2, 3, 4), lobj_vec4_make(5, 6, 7, 8),
        lobj_vec4_make(9, 10, 11, 12), lobj_vec4_make(13, 14, 15, 16));
    lobj_mat4 mi = lobj_mat4_mul(&m, &id);
    lobj_mat4 t = lobj_mat4_transpose(&m);
    CHECK(mi.c[2].z == 11 && mi.c[3].x == 13);
    CHECK(t.c[0].y == 5 && t.c[3].x == 4);
}

/* ---- transform --------------------------------------------------------- */

static lobj_transform sample_transform(void)
{
    return lobj_transform_make(V3(1, 2, 3), axis_angle(V3(0.2, 1, -0.4), (real)0.9));
}

static void transform_point_and_direction(void)
{
    lobj_transform t = lobj_transform_make(V3(10, 0, 0), axis_angle(Y, LOBJ_PI / 2));
    /* Rotate first, then translate. */
    CHECK(VNEAR(lobj_transform_point(&t, X), V3(10, 0, -1)));
    CHECK(VNEAR(lobj_transform_direction(&t, X), V3(0, 0, -1)));

    lobj_transform id = lobj_transform_identity();
    CHECK(VNEAR(lobj_transform_point(&id, V3(4, 5, 6)), V3(4, 5, 6)));
}

static void transform_compose_and_inverse(void)
{
    lobj_transform a = sample_transform();
    lobj_transform b = lobj_transform_make(V3(-3, 0.5, 2),
                                           axis_angle(V3(1, 0, 1), (real)-2.1));
    lobj_vec3 p = V3(0.7, -1.1, 4);

    lobj_transform ab = lobj_transform_mul(&a, &b);
    CHECK(VNEAR(lobj_transform_point(&ab, p),
                lobj_transform_point(&a, lobj_transform_point(&b, p))));

    lobj_transform inv = lobj_transform_inverse(&a);
    CHECK(VNEAR(lobj_transform_point(&inv, lobj_transform_point(&a, p)), p));
    lobj_transform round = lobj_transform_mul(&a, &inv);
    CHECK(VNEAR(round.position, V3(0, 0, 0)));
    CHECK(NEAR(lobj_real_abs(round.rotation.w), 1));
}

static void transform_to_mat4_matches(void)
{
    lobj_transform t = sample_transform();
    lobj_mat4 m = lobj_transform_to_mat4(&t);
    lobj_vec3 p = V3(-2, 3, 0.5);
    lobj_vec4 r = lobj_mat4_mul_vec4(&m, lobj_vec4_from_vec3(p, 1));
    CHECK(VNEAR(lobj_vec4_xyz(r), lobj_transform_point(&t, p)));
    CHECK(NEAR(r.w, 1));
    /* Directions (w = 0) are not translated. */
    r = lobj_mat4_mul_vec4(&m, lobj_vec4_from_vec3(p, 0));
    CHECK(VNEAR(lobj_vec4_xyz(r), lobj_transform_direction(&t, p)));
}

static void transform_is_valid(void)
{
    lobj_transform t = sample_transform();
    CHECK(lobj_transform_is_valid(&t, EPS));
    lobj_transform zeroed = { { 0, 0, 0 }, { 0, 0, 0, 0 } };
    CHECK(!lobj_transform_is_valid(&zeroed, EPS));
    lobj_transform unnorm = lobj_transform_make(V3(0, 0, 0), lobj_quat_make(0, 0, 0, 2));
    CHECK(!lobj_transform_is_valid(&unnorm, EPS));
    lobj_transform nan_pos = lobj_transform_make(V3(NAN, 0, 0), lobj_quat_identity());
    CHECK(!lobj_transform_is_valid(&nan_pos, EPS));
}

/* ---- aabb -------------------------------------------------------------- */

static void aabb_empty_and_points(void)
{
    lobj_aabb e = lobj_aabb_empty();
    CHECK(lobj_aabb_is_empty(&e));
    CHECK(!lobj_aabb_contains_point(&e, V3(0, 0, 0)));

    lobj_aabb one = lobj_aabb_expand_point(&e, V3(1, 2, 3));
    CHECK(!lobj_aabb_is_empty(&one));
    CHECK(VNEAR(one.min, V3(1, 2, 3)) && VNEAR(one.max, V3(1, 2, 3)));

    lobj_vec3 pts[] = { V3(1, -1, 0), V3(-2, 3, 5), V3(0, 0, -4) };
    lobj_aabb b = lobj_aabb_from_points(pts, 3);
    CHECK(VNEAR(b.min, V3(-2, -1, -4)) && VNEAR(b.max, V3(1, 3, 5)));
    CHECK(VNEAR(lobj_aabb_center(&b), V3(-0.5, 1, 0.5)));
    CHECK(VNEAR(lobj_aabb_half_extents(&b), V3(1.5, 2, 4.5)));

    lobj_aabb none = lobj_aabb_from_points(pts, 0);
    CHECK(lobj_aabb_is_empty(&none));
}

static void aabb_queries(void)
{
    lobj_aabb a = lobj_aabb_from_center(V3(0, 0, 0), V3(1, 1, 1));
    CHECK(lobj_aabb_contains_point(&a, V3(1, 1, 1))); /* boundary */
    CHECK(!lobj_aabb_contains_point(&a, V3(1.01, 0, 0)));

    lobj_aabb touch = lobj_aabb_make(V3(1, -1, -1), V3(2, 1, 1));
    lobj_aabb apart = lobj_aabb_make(V3(1.5, -1, -1), V3(2, 1, 1));
    CHECK(lobj_aabb_overlaps(&a, &touch));
    CHECK(!lobj_aabb_overlaps(&a, &apart));

    lobj_aabb u = lobj_aabb_union(&a, &apart);
    CHECK(VNEAR(u.min, V3(-1, -1, -1)) && VNEAR(u.max, V3(2, 1, 1)));
    lobj_aabb e = lobj_aabb_empty();
    lobj_aabb ue = lobj_aabb_union(&a, &e);
    CHECK(VNEAR(ue.min, a.min) && VNEAR(ue.max, a.max));
}

static void aabb_extreme_magnitudes(void)
{
    real big = (real)3e38;

    /* min + max would overflow: both near FLT_MAX with the same sign. */
    lobj_aabb far = lobj_aabb_make(V3(big, big, -big), V3(big, big, -big));
    CHECK(VNEAR(lobj_aabb_center(&far), V3(big, big, -big)));
    CHECK(VNEAR(lobj_aabb_half_extents(&far), V3(0, 0, 0)));

    /* max - min would overflow: spanning almost the whole float range. */
    lobj_aabb wide = lobj_aabb_make(V3(-big, -big, -big), V3(big, big, big));
    CHECK(VNEAR(lobj_aabb_center(&wide), V3(0, 0, 0)));
    CHECK(VNEAR(lobj_aabb_half_extents(&wide), V3(big, big, big)));

    /* Mixed: one huge bound, one tiny, opposite signs. */
    lobj_aabb lopsided = lobj_aabb_make(V3(-big, 0, 0), V3(FLT_TRUE_MIN, 0, 0));
    CHECK(VNEAR(lobj_aabb_center(&lopsided), V3(-big / 2, 0, 0)));
    CHECK(VNEAR(lobj_aabb_half_extents(&lopsided), V3(big / 2, 0, 0)));

    /* A far-away box survives an identity transform. */
    lobj_transform id = lobj_transform_identity();
    lobj_aabb moved = lobj_aabb_transform(&far, &id);
    CHECK(lobj_vec3_is_finite(moved.min) && lobj_vec3_is_finite(moved.max));
    CHECK(VNEAR(moved.min, far.min) && VNEAR(moved.max, far.max));
}

/* Subnormal boxes. Compared with == because approx_eq's absolute tolerance
 * (eps near zero) would accept any subnormal as equal to any other. */
static void aabb_subnormal_exact(void)
{
    const real t = FLT_TRUE_MIN; /* smallest positive subnormal */

    /* Degenerate box at an odd multiple of t: halving each bound first
     * rounded 1.5t up to 2t, giving a center of 4t instead of 3t. */
    lobj_aabb point = lobj_aabb_make(V3(3 * t, -3 * t, 5 * t), V3(3 * t, -3 * t, 5 * t));
    lobj_vec3 c = lobj_aabb_center(&point);
    CHECK(c.x == 3 * t && c.y == -3 * t && c.z == 5 * t);
    lobj_vec3 h = lobj_aabb_half_extents(&point);
    CHECK(h.x == 0 && h.y == 0 && h.z == 0);

    /* Representable results are exact: [t, 3t] has center 2t, half t;
     * [-3t, 3t] has center 0, half 3t. */
    lobj_aabb tiny = lobj_aabb_make(V3(t, -3 * t, -7 * t), V3(3 * t, 3 * t, 7 * t));
    c = lobj_aabb_center(&tiny);
    h = lobj_aabb_half_extents(&tiny);
    CHECK(c.x == 2 * t && c.y == 0 && c.z == 0);
    CHECK(h.x == t && h.y == 3 * t && h.z == 7 * t);

    /* An identity transform leaves a subnormal box unchanged. */
    lobj_transform id = lobj_transform_identity();
    lobj_aabb moved = lobj_aabb_transform(&point, &id);
    CHECK(moved.min.x == 3 * t && moved.max.x == 3 * t);
    CHECK(moved.min.z == 5 * t && moved.max.z == 5 * t);
}

static void aabb_transform(void)
{
    lobj_aabb b = lobj_aabb_make(V3(-1, -2, -3), V3(1, 2, 3));

    /* 90 degrees about Y swaps the X and Z extents, then translates. */
    lobj_transform t = lobj_transform_make(V3(10, 0, 0), axis_angle(Y, LOBJ_PI / 2));
    lobj_aabb r = lobj_aabb_transform(&b, &t);
    CHECK(VNEAR(r.min, V3(7, -2, -1)) && VNEAR(r.max, V3(13, 2, 1)));

    /* For any rotation, every transformed corner is inside the result. */
    lobj_transform s = sample_transform();
    lobj_aabb rs = lobj_aabb_transform(&b, &s);
    for (int i = 0; i < 8; i++) {
        lobj_vec3 c = V3(i & 1 ? 1 : -1, i & 2 ? 2 : -2, i & 4 ? 3 : -3);
        lobj_vec3 p = lobj_transform_point(&s, c);
        /* Small slack for rounding at the boundary. */
        lobj_aabb grown = lobj_aabb_from_center(lobj_aabb_center(&rs),
            lobj_vec3_add(lobj_aabb_half_extents(&rs), lobj_vec3_splat(EPS)));
        CHECK(lobj_aabb_contains_point(&grown, p));
    }

    lobj_aabb e = lobj_aabb_empty();
    lobj_aabb te = lobj_aabb_transform(&e, &s);
    CHECK(lobj_aabb_is_empty(&te));
}

int main(void)
{
    RUN(scalar_helpers);
    RUN(finite_checks);
    RUN(approx_eq);
    RUN(vec3_arithmetic);
    RUN(vec3_cross_is_right_handed);
    RUN(vec3_normalize);
    RUN(vec3_normalize_extreme_magnitudes);
    RUN(vec3_normalize_invalid);
    RUN(vec4_basics);
    RUN(quat_identity_does_nothing);
    RUN(quat_rotations_follow_right_hand_rule);
    RUN(quat_mul_composes_right_to_left);
    RUN(quat_conjugate_inverts);
    RUN(quat_rotation_preserves_length);
    RUN(quat_normalize);
    RUN(quat_normalize_invalid);
    RUN(quat_from_axis_angle_invalid);
    RUN(mat3_layout_is_column_major);
    RUN(mat3_arithmetic);
    RUN(mat3_inverse);
    RUN(mat3_inverse_extreme_magnitudes);
    RUN(mat3_inverse_invalid);
    RUN(mat3_from_quat_matches_rotate);
    RUN(mat3_rotate_tensor);
    RUN(mat4_basics);
    RUN(transform_point_and_direction);
    RUN(transform_compose_and_inverse);
    RUN(transform_to_mat4_matches);
    RUN(transform_is_valid);
    RUN(aabb_empty_and_points);
    RUN(aabb_queries);
    RUN(aabb_extreme_magnitudes);
    RUN(aabb_subnormal_exact);
    RUN(aabb_transform);
    return TEST_EXIT_CODE();
}
