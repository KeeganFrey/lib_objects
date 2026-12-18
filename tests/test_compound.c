/* Tests for compound shapes (design note §8, §9.3): validation, the
 * reference-taking ownership rule, queries, mass properties via the
 * parallel-axis theorem, nesting and out-of-memory handling. */
#include "lib_objects/lobj_mass.h"
#include "lib_objects/lobj_shape.h"
#include "test_alloc.h"
#include "test_check.h"
#include "test_util.h"

#include <string.h>

static lobj_ctx *ctx(void)
{
    lobj_result err;
    return lobj_init(NULL, &err);
}

static lobj_quat rot(lobj_vec3 axis, real angle)
{
    lobj_result err;
    return lobj_quat_from_axis_angle(axis, angle, &err);
}

static lobj_compound_child child(lobj_shape s, lobj_vec3 pos, lobj_quat q)
{
    lobj_compound_child c;
    c.shape = s;
    c.local = lobj_transform_make(pos, q);
    return c;
}

static lobj_mass_props props(const lobj_shape *s, real density)
{
    lobj_result err;
    lobj_mass_props mp = lobj_mass_props_from_shape(s, density, &err);
    CHECK(err == LOBJ_OK);
    return mp;
}

static int props_near(const lobj_mass_props *a, const lobj_mass_props *b)
{
    return NEAR(a->mass, b->mass) &&
           lobj_vec3_approx_eq(a->center_of_mass, b->center_of_mass, (real)1e-4) &&
           lobj_mat3_approx_eq(&a->inertia, &b->inertia, (real)1e-4);
}

static void two_boxes_make_one(void)
{
    /* Two unit cubes side by side are a 2 x 1 x 1 box. */
    lobj_ctx *lobj = ctx();
    lobj_shape cube = lobj_shape_box(V3(0.5, 0.5, 0.5));
    lobj_compound_child kids[2] = {
        child(cube, V3(-0.5, 0, 0), lobj_quat_identity()),
        child(cube, V3(0.5, 0, 0), lobj_quat_identity()),
    };
    lobj_shape s;
    lobj_result err = ERR_GARBAGE;
    lobj_compound_create(lobj, kids, 2, &s, &err);
    CHECK(err == LOBJ_OK && s.type == LOBJ_SHAPE_COMPOUND);
    if (err != LOBJ_OK)
        return;
    CHECK(lobj_compound_child_count(s.compound) == 2);

    lobj_shape box = lobj_shape_box(V3(1, 0.5, 0.5));
    CHECK(aabb_near(lobj_shape_local_aabb(&s), V3(-1, -0.5, -0.5), V3(1, 0.5, 0.5)));
    CHECK(NEAR(lobj_shape_volume(&s), 2));
    lobj_mass_props a = props(&s, 5), b = props(&box, 5);
    CHECK(props_near(&a, &b));
    CHECK(is_inverse(&a.inertia, &a.inv_inertia));

    lobj_shape_unref(lobj, &s, &err);
    lobj_shutdown(lobj);
}

static void rotated_child(void)
{
    /* A (1, 2, 3) box turned 90 degrees about Y is a (3, 2, 1) box. */
    lobj_ctx *lobj = ctx();
    lobj_compound_child kid =
        child(lobj_shape_box(V3(1, 2, 3)), V3(0, 0, 0), rot(V3(0, 1, 0), LOBJ_PI / 2));
    lobj_shape s;
    lobj_result err;
    lobj_compound_create(lobj, &kid, 1, &s, &err);
    CHECK(err == LOBJ_OK);
    lobj_shape box = lobj_shape_box(V3(3, 2, 1));
    CHECK(aabb_near(lobj_shape_local_aabb(&s), V3(-3, -2, -1), V3(3, 2, 1)));
    lobj_mass_props a = props(&s, 1), b = props(&box, 1);
    CHECK(props_near(&a, &b));
    lobj_shape_unref(lobj, &s, &err);
    lobj_shutdown(lobj);
}

static void offset_and_parallel_axis(void)
{
    lobj_ctx *lobj = ctx();
    lobj_shape sp = lobj_shape_sphere(1);
    lobj_mass_props one = props(&sp, 1);

    /* One sphere moved to (2, 0, 0): same inertia, moved center of mass. */
    lobj_compound_child kid = child(sp, V3(2, 0, 0), lobj_quat_identity());
    lobj_shape s;
    lobj_result err;
    lobj_compound_create(lobj, &kid, 1, &s, &err);
    lobj_mass_props a = props(&s, 1);
    CHECK(NEAR(a.mass, one.mass));
    CHECK(VNEAR(a.center_of_mass, V3(2, 0, 0)));
    CHECK(lobj_mat3_approx_eq(&a.inertia, &one.inertia, (real)1e-4));
    lobj_shape_unref(lobj, &s, &err);

    /* Two spheres at x = 1 and x = 4: center 2.5, and the y/z inertia
     * gains m d^2 for d = 1.5 each. */
    lobj_compound_child kids[2] = {
        child(sp, V3(1, 0, 0), lobj_quat_identity()),
        child(sp, V3(4, 0, 0), lobj_quat_identity()),
    };
    lobj_compound_create(lobj, kids, 2, &s, &err);
    a = props(&s, 1);
    real m = one.mass, i0 = one.inertia.c[0].x;
    CHECK(NEAR(a.mass, 2 * m));
    CHECK(VNEAR(a.center_of_mass, V3(2.5, 0, 0)));
    lobj_mat3 expect = lobj_mat3_diag(V3(2 * i0, 2 * i0 + 2 * m * (real)2.25,
                                         2 * i0 + 2 * m * (real)2.25));
    CHECK(lobj_mat3_approx_eq(&a.inertia, &expect, (real)1e-4));

    /* Support and world box. */
    CHECK(VNEAR(lobj_shape_support(&s, V3(1, 0, 0)), V3(5, 0, 0)));
    CHECK(VNEAR(lobj_shape_support(&s, V3(-1, 0, 0)), V3(0, 0, 0)));
    CHECK(VNEAR(lobj_shape_support(&s, V3(0, 1, 0)), V3(1, 1, 0)));
    lobj_transform t = lobj_transform_make(V3(0, 0, 10), rot(V3(0, 0, 1), LOBJ_PI / 2));
    /* x -> y after 90 degrees about Z. */
    CHECK(aabb_near(lobj_shape_world_aabb(&s, &t), V3(-1, 0, 9), V3(1, 5, 11)));
    lobj_shape_unref(lobj, &s, &err);
    lobj_shutdown(lobj);
}

static void rotated_child_support(void)
{
    /* A capsule lying along X (rotated child): support along +X is its tip. */
    lobj_ctx *lobj = ctx();
    lobj_compound_child kid = child(lobj_shape_capsule(1, 2), V3(0, 0, 3),
                                    rot(V3(0, 0, 1), LOBJ_PI / 2));
    lobj_shape s;
    lobj_result err;
    lobj_compound_create(lobj, &kid, 1, &s, &err);
    CHECK(VNEAR(lobj_shape_support(&s, V3(-1, 0, 0)), V3(-3, 0, 3)));
    CHECK(aabb_near(lobj_shape_local_aabb(&s), V3(-3, -1, 2), V3(3, 1, 4)));
    lobj_shape_unref(lobj, &s, &err);
    lobj_shutdown(lobj);
}

static void nested_and_shared(void)
{
    test_alloc_state st = { 0, 0, -1 };
    lobj_ctx *lobj = test_ctx(&st);
    lobj_vec3 pts[8] = { { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 }, { 1, 1, 0 },
                         { 0, 0, 1 }, { 1, 0, 1 }, { 0, 1, 1 }, { 1, 1, 1 } };
    lobj_shape leg, inner, table;
    lobj_result err;
    lobj_convex_hull_create(lobj, pts, 8, &leg, &err); /* leg: 1 */
    CHECK(err == LOBJ_OK);

    /* The same hull twice in one compound, then that compound nested. */
    lobj_compound_child kids[2] = {
        child(leg, V3(-2, 0, 0), lobj_quat_identity()),
        child(leg, V3(2, 0, 0), lobj_quat_identity()),
    };
    lobj_compound_create(lobj, kids, 2, &inner, &err); /* leg: 3 */
    CHECK(err == LOBJ_OK);
    lobj_compound_child outer[2] = {
        child(inner, V3(0, 1, 0), lobj_quat_identity()),
        child(lobj_shape_box(V3(3, 0.1, 1)), V3(0, 2.1, 0.5), lobj_quat_identity()),
    };
    lobj_compound_create(lobj, outer, 2, &table, &err);
    CHECK(err == LOBJ_OK);
    CHECK(test_live_blocks(&st) == 4); /* ctx, hull, two compounds */
    /* Two unit hulls plus a 6 x 0.2 x 2 top. */
    CHECK(NEAR(lobj_shape_volume(&table), (real)4.4));
    CHECK(aabb_near(lobj_shape_local_aabb(&table), V3(-3, 1, -0.5), V3(3, 2.2, 1.5)));
    lobj_mass_props mp = props(&table, 1);
    CHECK(NEAR(mp.mass, (real)4.4));

    /* The caller releases its references in any order (§9.3). */
    lobj_shape_unref(lobj, &leg, &err);   /* leg: 2 */
    lobj_shape_unref(lobj, &inner, &err); /* inner: 1 (held by table) */
    CHECK(test_live_blocks(&st) == 4);
    CHECK(NEAR(lobj_shape_volume(&table), (real)4.4));
    lobj_shape_unref(lobj, &table, &err); /* everything freed */
    CHECK(err == LOBJ_OK && test_live_blocks(&st) == 1);
    lobj_shutdown(lobj);
    CHECK(test_live_blocks(&st) == 0);
}

static void mesh_child_has_no_mass(void)
{
    lobj_ctx *lobj = ctx();
    lobj_vec3 v[3] = { { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 } };
    uint32_t idx[3] = { 0, 1, 2 };
    lobj_shape mesh, mid, top;
    lobj_result err;
    lobj_mesh_create(lobj, v, 3, idx, 3, &mesh, &err);
    lobj_compound_child kids[2] = {
        child(lobj_shape_sphere(1), V3(0, 0, 0), lobj_quat_identity()),
        child(mesh, V3(0, 5, 0), lobj_quat_identity()),
    };
    lobj_compound_create(lobj, kids, 2, &mid, &err);
    CHECK(err == LOBJ_OK); /* allowed: queries still work */
    CHECK(aabb_near(lobj_shape_local_aabb(&mid), V3(-1, -1, -1), V3(1, 6, 1)));

    lobj_compound_child wrap = child(mid, V3(0, 0, 0), lobj_quat_identity());
    lobj_compound_create(lobj, &wrap, 1, &top, &err);
    CHECK(err == LOBJ_OK);

    /* ... but there is no mass, at any depth (§8). */
    err = ERR_GARBAGE;
    lobj_mass_props mp = lobj_mass_props_from_shape(&mid, 1, &err);
    CHECK(err == LOBJ_ERR_INVALID_ARG && mp.mass == 0);
    err = ERR_GARBAGE;
    mp = lobj_mass_props_from_shape(&top, 1, &err);
    CHECK(err == LOBJ_ERR_INVALID_ARG && mp.mass == 0);

    lobj_shape_unref(lobj, &top, &err);
    lobj_shape_unref(lobj, &mid, &err);
    lobj_shape_unref(lobj, &mesh, &err);
    lobj_shutdown(lobj);
}

static void invalid_child_dimensions_fail_mass(void)
{
    lobj_ctx *lobj = ctx();
    lobj_compound_child kid = child(lobj_shape_sphere(-1), V3(0, 0, 0), lobj_quat_identity());
    lobj_shape s;
    lobj_result err;
    lobj_compound_create(lobj, &kid, 1, &s, &err);
    CHECK(err == LOBJ_OK); /* dimensions are checked by the mass function */
    lobj_mass_props mp = lobj_mass_props_from_shape(&s, 1, &err);
    CHECK(err == LOBJ_ERR_INVALID_ARG && mp.mass == 0);
    lobj_shape_unref(lobj, &s, &err);
    lobj_shutdown(lobj);
}

static int rejected(lobj_ctx *lobj, const lobj_compound_child *kids, size_t n)
{
    lobj_shape s = lobj_shape_sphere(1);
    lobj_result err = ERR_GARBAGE;
    lobj_compound_create(lobj, kids, n, &s, &err);
    return err == LOBJ_ERR_INVALID_ARG && s.type == LOBJ_SHAPE_NONE;
}

static void invalid_input(void)
{
    test_alloc_state st = { 0, 0, -1 };
    lobj_ctx *lobj = test_ctx(&st);
    lobj_shape sp = lobj_shape_sphere(1);
    lobj_compound_child ok = child(sp, V3(0, 0, 0), lobj_quat_identity());

    CHECK(rejected(lobj, &ok, 0));
    CHECK(rejected(lobj, NULL, 1));

    lobj_compound_child c = ok;
    c.shape = lobj_shape_none();
    CHECK(rejected(lobj, &c, 1));
    c.shape.type = LOBJ_SHAPE_PLANE;
    CHECK(rejected(lobj, &c, 1));
    c.shape.type = LOBJ_SHAPE_COUNT;
    CHECK(rejected(lobj, &c, 1));

    c = ok;
    c.local.position.y = (real)NAN;
    CHECK(rejected(lobj, &c, 1));
    c = ok;
    c.local.position.z = (real)INFINITY;
    CHECK(rejected(lobj, &c, 1));
    c = ok;
    c.local.rotation = lobj_quat_make(0, 0, 0, 0); /* zero-initialized */
    CHECK(rejected(lobj, &c, 1));
    c = ok;
    c.local.rotation = lobj_quat_make(0, (real)NAN, 0, 1);
    CHECK(rejected(lobj, &c, 1));
    lobj_compound_child zero;
    memset(&zero, 0, sizeof zero); /* zero-initialized transform */
    zero.shape = sp;
    CHECK(rejected(lobj, &zero, 1));

    /* A heap child from another context. */
    lobj_ctx *other = ctx();
    lobj_vec3 pts[4] = { { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
    lobj_shape h;
    lobj_result err;
    lobj_convex_hull_create(other, pts, 4, &h, &err);
    c = ok;
    c.shape = h;
    CHECK(rejected(lobj, &c, 1));

    /* One bad child among good ones takes no reference on the good ones. */
    lobj_shape mine;
    lobj_convex_hull_create(lobj, pts, 4, &mine, &err);
    lobj_compound_child mixed[2] = { child(mine, V3(0, 0, 0), lobj_quat_identity()), c };
    CHECK(rejected(lobj, mixed, 2));
    lobj_shape_unref(lobj, &mine, &err); /* frees it: refcount was still 1 */
    CHECK(test_live_blocks(&st) == 1);

    lobj_shape_unref(other, &h, &err);
    lobj_shutdown(other);
    lobj_shutdown(lobj);
}

static void rotation_normalized(void)
{
    lobj_ctx *lobj = ctx();
    lobj_compound_child kid = child(lobj_shape_box(V3(1, 2, 3)), V3(1, 0, 0),
                                    lobj_quat_make(0, 0, 0, 5));
    lobj_shape s;
    lobj_result err;
    lobj_compound_create(lobj, &kid, 1, &s, &err);
    CHECK(err == LOBJ_OK);
    const lobj_compound_child *c = lobj_compound_children(s.compound);
    CHECK(c[0].local.rotation.w == 1 && c[0].local.rotation.x == 0);
    CHECK(c[0].shape.type == LOBJ_SHAPE_BOX);
    CHECK(aabb_near(lobj_shape_local_aabb(&s), V3(0, -2, -3), V3(2, 2, 3)));
    lobj_shape_unref(lobj, &s, &err);
    lobj_shutdown(lobj);
}

static void out_of_memory(void)
{
    test_alloc_state st = { 0, 0, -1 };
    lobj_ctx *lobj = test_ctx(&st);
    lobj_vec3 pts[4] = { { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
    lobj_shape h, s = lobj_shape_sphere(1);
    lobj_result err;
    lobj_convex_hull_create(lobj, pts, 4, &h, &err);
    CHECK(err == LOBJ_OK);
    st.fail_after = st.allocs; /* every allocation from here on fails */

    lobj_compound_child kid = child(h, V3(0, 0, 0), lobj_quat_identity());
    err = ERR_GARBAGE;
    lobj_compound_create(lobj, &kid, 1, &s, &err);
    CHECK(err == LOBJ_ERR_OUT_OF_MEMORY && s.type == LOBJ_SHAPE_NONE);
    lobj_shape_unref(lobj, &h, &err); /* no reference was taken */
    CHECK(test_live_blocks(&st) == 1);
    lobj_shutdown(lobj);
    CHECK(test_live_blocks(&st) == 0);
}

int main(void)
{
    RUN(two_boxes_make_one);
    RUN(rotated_child);
    RUN(offset_and_parallel_axis);
    RUN(rotated_child_support);
    RUN(nested_and_shared);
    RUN(mesh_child_has_no_mass);
    RUN(invalid_child_dimensions_fail_mass);
    RUN(invalid_input);
    RUN(rotation_normalized);
    RUN(out_of_memory);
    return TEST_EXIT_CODE();
}
