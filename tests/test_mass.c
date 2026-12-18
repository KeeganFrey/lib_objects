/* Tests for lobj_mass_props_from_shape (design note §8): closed-form values,
 * invalid densities and dimensions, and float underflow / overflow of the
 * computed result. */
#include "lib_objects/lobj_mass.h"
#include "test_check.h"
#include "test_util.h"

#include <float.h>

static int is_static(const lobj_mass_props *mp)
{
    return mp->mass == 0 && mp->inv_mass == 0 &&
           lobj_vec3_approx_eq(mp->center_of_mass, lobj_vec3_zero(), 0) &&
           mat3_is_zero(&mp->inertia) && mat3_is_zero(&mp->inv_inertia);
}

/* Expects failure with LOBJ_ERR_INVALID_ARG and a static result. */
static int rejects(lobj_shape s, real density)
{
    lobj_result err = ERR_GARBAGE;
    lobj_mass_props mp = lobj_mass_props_from_shape(&s, density, &err);
    return err == LOBJ_ERR_INVALID_ARG && is_static(&mp);
}

static int diag_near(const lobj_mat3 *m, real x, real y, real z)
{
    lobj_mat3 d = lobj_mat3_diag(V3(x, y, z));
    return lobj_mat3_approx_eq(m, &d, EPS);
}

static void static_props(void)
{
    lobj_mass_props mp = lobj_mass_props_static();
    CHECK(is_static(&mp));
}

static void density_checks(void)
{
    lobj_shape s = lobj_shape_sphere(1);
    CHECK(rejects(s, 0));
    CHECK(rejects(s, -1));
    CHECK(rejects(s, (real)NAN));
    CHECK(rejects(s, (real)INFINITY));
    CHECK(rejects(lobj_shape_none(), 1));
}

/* ---- sphere ------------------------------------------------------------- */

static void sphere_mass(void)
{
    lobj_shape s = lobj_shape_sphere(2);
    lobj_result err = ERR_GARBAGE;
    lobj_mass_props mp = lobj_mass_props_from_shape(&s, 3, &err);
    CHECK(err == LOBJ_OK);
    real m = 3 * (real)4 / 3 * LOBJ_PI * 8;
    CHECK(NEAR(mp.mass, m));
    CHECK(NEAR(mp.inv_mass, 1 / m));
    CHECK(VNEAR(mp.center_of_mass, V3(0, 0, 0)));
    real i = (real)2 / 5 * m * 4;
    CHECK(diag_near(&mp.inertia, i, i, i));
    CHECK(is_inverse(&mp.inertia, &mp.inv_inertia));
}

static void sphere_invalid(void)
{
    CHECK(rejects(lobj_shape_sphere(0), 1));
    CHECK(rejects(lobj_shape_sphere(-1), 1));
    CHECK(rejects(lobj_shape_sphere((real)NAN), 1));
    CHECK(rejects(lobj_shape_sphere((real)INFINITY), 1));
    /* Valid inputs whose result underflows (volume 0) or overflows. */
    CHECK(rejects(lobj_shape_sphere(TINY_DIM), 1));
    CHECK(rejects(lobj_shape_sphere(HUGE_DIM), 1));
    CHECK(rejects(lobj_shape_sphere(1), REAL_MAX_VALUE));
}

static void no_intermediate_overflow(void)
{
    /* density * 4 alone would overflow float, but the mass (4e8 kg for
     * float, similar for double) is representable: it must be accepted. */
    real density = REAL_MAX_VALUE / 2;
    real r = REAL_IS_FLOAT ? (real)1e-10 : (real)1e-100;
    lobj_shape s = lobj_shape_sphere(r);
    lobj_result err = ERR_GARBAGE;
    lobj_mass_props mp = lobj_mass_props_from_shape(&s, density, &err);
    CHECK(err == LOBJ_OK);
    double rd = r, expect = (double)density * (4.0 / 3 * 3.14159265358979 * rd * rd * rd);
    CHECK(lobj_real_approx_eq(mp.mass, (real)expect, (real)1e-5));
}

/* ---- box ---------------------------------------------------------------- */

static void box_mass(void)
{
    lobj_shape s = lobj_shape_box(V3(1, 2, 3));
    lobj_result err = ERR_GARBAGE;
    lobj_mass_props mp = lobj_mass_props_from_shape(&s, 2, &err);
    CHECK(err == LOBJ_OK);
    real m = 2 * 48;
    CHECK(NEAR(mp.mass, m));
    CHECK(VNEAR(mp.center_of_mass, V3(0, 0, 0)));
    /* m/12 * (b^2 + c^2) with full sizes 2, 4, 6. */
    CHECK(diag_near(&mp.inertia, m / 12 * (16 + 36), m / 12 * (4 + 36),
                    m / 12 * (4 + 16)));
    CHECK(is_inverse(&mp.inertia, &mp.inv_inertia));
}

static void box_invalid(void)
{
    CHECK(rejects(lobj_shape_box(V3(0, 1, 1)), 1));
    CHECK(rejects(lobj_shape_box(V3(1, -1, 1)), 1));
    /* Two negative half-extents would give a positive volume (§8). */
    CHECK(rejects(lobj_shape_box(V3(-1, -1, 1)), 1));
    CHECK(rejects(lobj_shape_box(V3(1, 1, NAN)), 1));
    CHECK(rejects(lobj_shape_box(V3(INFINITY, 1, 1)), 1));
    CHECK(rejects(lobj_shape_box(lobj_vec3_splat(TINY_DIM)), 1));
    CHECK(rejects(lobj_shape_box(lobj_vec3_splat(HUGE_DIM)), 1));
}

/* ---- capsule ------------------------------------------------------------ */

static void capsule_mass(void)
{
    lobj_shape s = lobj_shape_capsule(1, 1);
    lobj_result err = ERR_GARBAGE;
    lobj_mass_props mp = lobj_mass_props_from_shape(&s, 1, &err);
    CHECK(err == LOBJ_OK);
    /* Cylinder 2 pi plus caps 4/3 pi. */
    CHECK(NEAR(mp.mass, LOBJ_PI * (real)10 / 3));
    CHECK(VNEAR(mp.center_of_mass, V3(0, 0, 0)));
    /* Hand-computed: Iyy = pi (1 + 1.6/3), Ixx = pi (7/6 + 8.6/3). */
    real iy = LOBJ_PI * (1 + (real)1.6 / 3);
    real ix = LOBJ_PI * ((real)7 / 6 + (real)8.6 / 3);
    CHECK(diag_near(&mp.inertia, ix, iy, ix));
    CHECK(is_inverse(&mp.inertia, &mp.inv_inertia));
}

static void capsule_zero_height_is_sphere(void)
{
    lobj_shape c = lobj_shape_capsule(2, 0), sp = lobj_shape_sphere(2);
    lobj_result err;
    lobj_mass_props a = lobj_mass_props_from_shape(&c, 1, &err);
    CHECK(err == LOBJ_OK);
    lobj_mass_props b = lobj_mass_props_from_shape(&sp, 1, &err);
    CHECK(NEAR(a.mass, b.mass));
    CHECK(lobj_mat3_approx_eq(&a.inertia, &b.inertia, EPS));
}

static void capsule_invalid(void)
{
    CHECK(rejects(lobj_shape_capsule(0, 1), 1));
    CHECK(rejects(lobj_shape_capsule(-1, 1), 1));
    CHECK(rejects(lobj_shape_capsule(1, -1), 1));
    CHECK(rejects(lobj_shape_capsule(1, (real)NAN), 1));
    CHECK(rejects(lobj_shape_capsule(1, (real)INFINITY), 1));
    CHECK(rejects(lobj_shape_capsule(TINY_DIM, 0), 1));
    CHECK(rejects(lobj_shape_capsule(HUGE_DIM, 1), 1));
}

/* ---- cylinder ----------------------------------------------------------- */

static void cylinder_mass(void)
{
    lobj_shape s = lobj_shape_cylinder(1, 2);
    lobj_result err = ERR_GARBAGE;
    lobj_mass_props mp = lobj_mass_props_from_shape(&s, 2, &err);
    CHECK(err == LOBJ_OK);
    real m = 2 * LOBJ_PI * 4;
    CHECK(NEAR(mp.mass, m));
    /* m (3r^2 + H^2) / 12 with H = 4; m r^2 / 2 about the axis. */
    CHECK(diag_near(&mp.inertia, m * 19 / 12, m / 2, m * 19 / 12));
    CHECK(is_inverse(&mp.inertia, &mp.inv_inertia));
}

static void cylinder_invalid(void)
{
    CHECK(rejects(lobj_shape_cylinder(1, 0), 1)); /* unlike a capsule */
    CHECK(rejects(lobj_shape_cylinder(0, 1), 1));
    CHECK(rejects(lobj_shape_cylinder(-1, 1), 1));
    CHECK(rejects(lobj_shape_cylinder(1, -1), 1));
    CHECK(rejects(lobj_shape_cylinder((real)NAN, 1), 1));
    CHECK(rejects(lobj_shape_cylinder(1, (real)INFINITY), 1));
    CHECK(rejects(lobj_shape_cylinder(TINY_DIM, TINY_DIM), 1));
    CHECK(rejects(lobj_shape_cylinder(HUGE_DIM, 1), 1));
}

int main(void)
{
    RUN(static_props);
    RUN(density_checks);
    RUN(sphere_mass);
    RUN(sphere_invalid);
    RUN(no_intermediate_overflow);
    RUN(box_mass);
    RUN(box_invalid);
    RUN(capsule_mass);
    RUN(capsule_zero_height_is_sphere);
    RUN(capsule_invalid);
    RUN(cylinder_mass);
    RUN(cylinder_invalid);
    return TEST_EXIT_CODE();
}
