/* Tests for triangle meshes (design note §6.1, §8, §9.2): creation and
 * validation, queries, static-only mass, refcounting and out-of-memory. */
#include "lib_objects/lobj_mass.h"
#include "lib_objects/lobj_shape.h"
#include "test_alloc.h"
#include "test_check.h"
#include "test_util.h"

/* An open mesh: a 2 x 2 quad in the XZ plane at y = 1, plus a vertex that
 * no triangle uses. */
static const lobj_vec3 quad_v[5] = {
    { -1, 1, -1 }, { 1, 1, -1 }, { 1, 1, 1 }, { -1, 1, 1 }, { 0, 5, 0 },
};
static const uint32_t quad_i[6] = { 0, 2, 1, 0, 3, 2 };

static lobj_ctx *ctx(void)
{
    lobj_result err;
    return lobj_init(NULL, &err);
}

static void create_and_read(void)
{
    lobj_ctx *lobj = ctx();
    lobj_shape s;
    lobj_result err = ERR_GARBAGE;
    lobj_mesh_create(lobj, quad_v, 5, quad_i, 6, &s, &err);
    CHECK(err == LOBJ_OK && s.type == LOBJ_SHAPE_MESH);
    if (err != LOBJ_OK)
        return;
    CHECK(lobj_mesh_vertex_count(s.mesh) == 5);
    CHECK(lobj_mesh_triangle_count(s.mesh) == 2);
    /* The data is copied, not referenced. */
    CHECK(lobj_mesh_vertices(s.mesh) != quad_v);
    CHECK(lobj_mesh_indices(s.mesh) != quad_i);
    for (int i = 0; i < 5; i++)
        CHECK(VNEAR(lobj_mesh_vertices(s.mesh)[i], quad_v[i]));
    for (int i = 0; i < 6; i++)
        CHECK(lobj_mesh_indices(s.mesh)[i] == quad_i[i]);
    lobj_shape_unref(lobj, &s, &err);
    CHECK(err == LOBJ_OK && s.type == LOBJ_SHAPE_NONE);
    lobj_shutdown(lobj);
}

static void queries(void)
{
    lobj_ctx *lobj = ctx();
    lobj_shape s;
    lobj_result err;
    lobj_mesh_create(lobj, quad_v, 5, quad_i, 6, &s, &err);
    CHECK(err == LOBJ_OK);

    /* The box covers every vertex, used or not. */
    CHECK(aabb_near(lobj_shape_local_aabb(&s), V3(-1, 1, -1), V3(1, 5, 1)));
    lobj_quat q = lobj_quat_from_axis_angle(V3(1, 0, 0), LOBJ_PI / 2, &err);
    lobj_transform t = lobj_transform_make(V3(0, 0, 10), q);
    /* (x, y, z) -> (x, -z, y) + (0, 0, 10) */
    CHECK(aabb_near(lobj_shape_world_aabb(&s, &t), V3(-1, -1, 11), V3(1, 1, 15)));

    CHECK(lobj_shape_volume(&s) == 0);
    CHECK(VNEAR(lobj_shape_support(&s, V3(1, 0, 1)), V3(1, 1, 1)));
    CHECK(VNEAR(lobj_shape_support(&s, V3(0, 1, 0)), V3(0, 5, 0)));

    /* Static only: no mass (§8). */
    err = ERR_GARBAGE;
    lobj_mass_props mp = lobj_mass_props_from_shape(&s, 1, &err);
    CHECK(err == LOBJ_ERR_INVALID_ARG && mp.mass == 0 && mp.inv_mass == 0);

    lobj_shape_unref(lobj, &s, &err);
    lobj_shutdown(lobj);
}

static int rejected(const lobj_vec3 *v, size_t nv, const uint32_t *idx, size_t ni)
{
    lobj_ctx *lobj = ctx();
    lobj_shape s = lobj_shape_sphere(1);
    lobj_result err = ERR_GARBAGE;
    lobj_mesh_create(lobj, v, nv, idx, ni, &s, &err);
    lobj_shutdown(lobj);
    return err == LOBJ_ERR_INVALID_ARG && s.type == LOBJ_SHAPE_NONE;
}

static void invalid_input(void)
{
    CHECK(rejected(NULL, 5, quad_i, 6));
    CHECK(rejected(quad_v, 5, NULL, 6));
    CHECK(rejected(quad_v, 0, quad_i, 6));
    CHECK(rejected(quad_v, 5, quad_i, 0));
    CHECK(rejected(quad_v, 5, quad_i, 4)); /* not a multiple of 3 */

    uint32_t bad_i[3] = { 0, 1, 5 };      /* out of range */
    CHECK(rejected(quad_v, 5, bad_i, 3));

    lobj_vec3 v[3] = { { 0, 0, 0 }, { 1, 0, 0 }, { 0, (real)NAN, 0 } };
    uint32_t tri[3] = { 0, 1, 2 };
    CHECK(rejected(v, 3, tri, 3));
    v[2].y = (real)INFINITY;
    CHECK(rejected(v, 3, tri, 3));
}

static void degenerate_triangles_allowed(void)
{
    lobj_ctx *lobj = ctx();
    lobj_vec3 v[2] = { { 0, 0, 0 }, { 1, 0, 0 } };
    uint32_t idx[3] = { 0, 1, 1 };
    lobj_shape s;
    lobj_result err;
    lobj_mesh_create(lobj, v, 2, idx, 3, &s, &err);
    CHECK(err == LOBJ_OK && lobj_mesh_triangle_count(s.mesh) == 1);
    lobj_shape_unref(lobj, &s, &err);
    lobj_shutdown(lobj);
}

static void refcount_and_oom(void)
{
    test_alloc_state st = { 0, 0, -1 };
    lobj_ctx *lobj = test_ctx(&st);
    lobj_shape a, b;
    lobj_result err;
    lobj_mesh_create(lobj, quad_v, 5, quad_i, 6, &a, &err);
    CHECK(err == LOBJ_OK && test_live_blocks(&st) == 2);
    b = lobj_shape_ref(lobj, &a);
    lobj_shape_unref(lobj, &a, &err);
    CHECK(test_live_blocks(&st) == 2 && lobj_mesh_triangle_count(b.mesh) == 2);
    lobj_shape_unref(lobj, &b, &err);
    CHECK(test_live_blocks(&st) == 1);
    lobj_shutdown(lobj);
    CHECK(test_live_blocks(&st) == 0);

    st.fail_after = 0;
    lobj = test_ctx(&st);
    lobj_shape s = lobj_shape_sphere(1);
    err = ERR_GARBAGE;
    lobj_mesh_create(lobj, quad_v, 5, quad_i, 6, &s, &err);
    CHECK(err == LOBJ_ERR_OUT_OF_MEMORY && s.type == LOBJ_SHAPE_NONE);
    lobj_shutdown(lobj);
    CHECK(test_live_blocks(&st) == 0);
}

int main(void)
{
    RUN(create_and_read);
    RUN(queries);
    RUN(invalid_input);
    RUN(degenerate_triangles_allowed);
    RUN(refcount_and_oom);
    return TEST_EXIT_CODE();
}
