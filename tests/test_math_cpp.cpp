// lobj_math.h must compile and behave the same as C++ (it has extern "C"
// guards and is a public header). This is a smoke test of the C++ path, not
// a repeat of test_math.c: it covers the scalar helpers, whose C++
// implementation differs (std:: overloads instead of _Generic), and one
// function from each group.
#include "lib_objects/lobj_math.h"
#include "lib_objects/lobj_ctx.h"
#include "lib_objects/lobj_mass.h"
#include "lib_objects/lobj_material.h"
#include "lib_objects/lobj_mtl.h"
#include "lib_objects/lobj_obj.h"
#include "lib_objects/lobj_shape.h"
#include "lib_objects/lobj_version.h"
#include "test_check.h"

#include <limits>
#include <type_traits>

#define EPS ((real)1e-5)

static void scalars_use_real_precision(void)
{
    // The C++ path must pick the float overload, like _Generic does in C.
    static_assert(std::is_same<decltype(LOBJ__RMATH(sqrt, real(2))), real>::value,
                  "LOBJ__RMATH must call the overload for real");
    static_assert(std::is_same<decltype(LOBJ__RMATH(fabs, real(2))), real>::value,
                  "LOBJ__RMATH must call the overload for real");
    CHECK(lobj_real_approx_eq(lobj_real_sqrt(16), 4, EPS));
    CHECK(lobj_real_abs(-2) == 2);
    CHECK(lobj_real_approx_eq(lobj_real_sin(LOBJ_PI / 2), 1, EPS));
    CHECK(lobj_real_approx_eq(lobj_real_cos(LOBJ_PI), -1, EPS));
    CHECK(lobj_real_is_finite(1));
    CHECK(!lobj_real_is_finite(std::numeric_limits<real>::quiet_NaN()));
    CHECK(!lobj_real_is_finite(std::numeric_limits<real>::infinity()));
}

static void one_of_each(void)
{
    lobj_result err = LOBJ_ERR_OUT_OF_MEMORY;
    lobj_vec3 n = lobj_vec3_normalize(lobj_vec3_make(3, 0, 4), &err);
    CHECK(err == LOBJ_OK);
    CHECK(lobj_vec3_approx_eq(n, lobj_vec3_make((real)0.6, 0, (real)0.8), EPS));

    lobj_quat q = lobj_quat_from_axis_angle(lobj_vec3_make(0, 1, 0), LOBJ_PI / 2, &err);
    CHECK(err == LOBJ_OK);
    CHECK(lobj_vec3_approx_eq(lobj_quat_rotate(q, lobj_vec3_make(1, 0, 0)),
                              lobj_vec3_make(0, 0, -1), EPS));

    lobj_mat3 m = lobj_mat3_diag(lobj_vec3_make(2, 4, 8));
    lobj_mat3 inv = lobj_mat3_inverse(&m, &err);
    CHECK(err == LOBJ_OK);
    CHECK(lobj_real_approx_eq(inv.c[2].z, (real)0.125, EPS));

    lobj_quat zero = lobj_quat_normalize(lobj_quat_make(0, 0, 0, 0), &err);
    CHECK(err == LOBJ_ERR_INVALID_ARG);
    CHECK(zero.w == 0);

    lobj_transform t = lobj_transform_make(lobj_vec3_make(1, 2, 3), q);
    lobj_mat4 tm = lobj_transform_to_mat4(&t);
    CHECK(tm.c[3].x == 1 && tm.c[3].w == 1);

    lobj_aabb b = lobj_aabb_empty();
    CHECK(lobj_aabb_is_empty(&b));
}

static void context_links_from_cpp(void)
{
    lobj_result err;
    lobj_ctx *lobj = lobj_init(nullptr, &err);
    CHECK(lobj != nullptr && err == LOBJ_OK);
    lobj_shutdown(lobj);
}

// The shape and mass headers are public too: check they compile and link.
static void shapes_link_from_cpp(void)
{
    lobj_shape s = lobj_shape_sphere(1);
    CHECK(lobj_real_approx_eq(lobj_shape_volume(&s), real(4) / 3 * LOBJ_PI, EPS));
    lobj_result err;
    lobj_mass_props mp = lobj_mass_props_from_shape(&s, 1, &err);
    CHECK(err == LOBJ_OK && mp.mass > 0);
}

int main()
{
    RUN(scalars_use_real_precision);
    RUN(one_of_each);
    RUN(context_links_from_cpp);
    RUN(shapes_link_from_cpp);
    return TEST_EXIT_CODE();
}
