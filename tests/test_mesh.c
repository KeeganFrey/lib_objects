/* Tests for triangle meshes (design note §6.1, §8, §9.2): creation and
 * validation, UVs and normals, queries, static-only mass, refcounting and
 * out-of-memory. */
#include "lib_objects/lobj_mass.h"
#include "lib_objects/lobj_shape.h"
#include "test_alloc.h"
#include "test_check.h"
#include "test_util.h"

#include <string.h>

/* An open mesh: a 2 x 2 quad in the XZ plane at y = 1, plus a vertex that
 * no triangle uses. */
static const lobj_vec3 quad_v[5] = {
    { -1, 1, -1 }, { 1, 1, -1 }, { 1, 1, 1 }, { -1, 1, 1 }, { 0, 5, 0 },
};
static const uint32_t quad_i[6] = { 0, 2, 1, 0, 3, 2 };

/* UVs and normals for the quad. A seam on the shared edge 0-2 gives those
 * corners a different UV on each triangle, and the last corner has no UV.
 * The first normal is not unit length, to show normals are kept as given. */
static const lobj_vec2 quad_uv[5] = {
    { 0, 0 }, { 1, 0 }, { 1, 1 }, { 0, 1 }, { (real)0.5, (real)0.5 },
};
static const uint32_t quad_uv_i[6] = { 0, 2, 1, 4, 3, LOBJ_MESH_NO_INDEX };
static const lobj_vec3 quad_n[2] = { { 0, 2, 0 }, { 0, 1, 0 } };
static const uint32_t quad_n_i[6] = { 0, 0, 0, 1, 1, 1 };

static lobj_mesh_desc quad_desc(void)
{
    lobj_mesh_desc d;
    memset(&d, 0, sizeof d);
    d.vertices = quad_v;
    d.vertex_count = 5;
    d.indices = quad_i;
    d.index_count = 6;
    d.uvs = quad_uv;
    d.uv_count = 5;
    d.uv_indices = quad_uv_i;
    d.normals = quad_n;
    d.normal_count = 2;
    d.normal_indices = quad_n_i;
    return d;
}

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
    /* No UVs or normals. */
    CHECK(lobj_mesh_uv_count(s.mesh) == 0 && lobj_mesh_uvs(s.mesh) == NULL &&
          lobj_mesh_uv_indices(s.mesh) == NULL);
    CHECK(lobj_mesh_normal_count(s.mesh) == 0 && lobj_mesh_normals(s.mesh) == NULL &&
          lobj_mesh_normal_indices(s.mesh) == NULL);
    lobj_shape_unref(lobj, &s, &err);
    CHECK(err == LOBJ_OK && s.type == LOBJ_SHAPE_NONE);
    lobj_shutdown(lobj);
}

static void uvs_and_normals(void)
{
    lobj_ctx *lobj = ctx();
    lobj_mesh_desc d = quad_desc();
    lobj_shape s;
    lobj_result err = ERR_GARBAGE;
    lobj_mesh_create_from_desc(lobj, &d, &s, &err);
    CHECK(err == LOBJ_OK && s.type == LOBJ_SHAPE_MESH);
    if (err != LOBJ_OK)
        return;
    const lobj_mesh *m = s.mesh;
    CHECK(lobj_mesh_vertex_count(m) == 5 && lobj_mesh_triangle_count(m) == 2);
    for (int i = 0; i < 5; i++)
        CHECK(VNEAR(lobj_mesh_vertices(m)[i], quad_v[i]));
    for (int i = 0; i < 6; i++)
        CHECK(lobj_mesh_indices(m)[i] == quad_i[i]);

    /* Copied, not referenced. */
    CHECK(lobj_mesh_uv_count(m) == 5);
    CHECK(lobj_mesh_uvs(m) != NULL && lobj_mesh_uvs(m) != quad_uv);
    CHECK(lobj_mesh_uv_indices(m) != NULL && lobj_mesh_uv_indices(m) != quad_uv_i);
    for (int i = 0; i < 5; i++)
        CHECK(lobj_vec2_approx_eq(lobj_mesh_uvs(m)[i], quad_uv[i], EPS));
    for (int i = 0; i < 6; i++)
        CHECK(lobj_mesh_uv_indices(m)[i] == quad_uv_i[i]);

    CHECK(lobj_mesh_normal_count(m) == 2);
    CHECK(lobj_mesh_normals(m) != NULL && lobj_mesh_normals(m) != quad_n);
    CHECK(VNEAR(lobj_mesh_normals(m)[0], V3(0, 2, 0))); /* not normalized */
    CHECK(VNEAR(lobj_mesh_normals(m)[1], V3(0, 1, 0)));
    for (int i = 0; i < 6; i++)
        CHECK(lobj_mesh_normal_indices(m)[i] == quad_n_i[i]);

    /* Attributes do not change the geometry queries. */
    CHECK(aabb_near(lobj_shape_local_aabb(&s), V3(-1, 1, -1), V3(1, 5, 1)));
    lobj_shape_unref(lobj, &s, &err);
    CHECK(err == LOBJ_OK);

    /* Normals only, and UVs only. */
    d = quad_desc();
    d.uvs = NULL;
    d.uv_count = 0;
    d.uv_indices = NULL;
    lobj_mesh_create_from_desc(lobj, &d, &s, &err);
    CHECK(err == LOBJ_OK);
    if (err == LOBJ_OK) {
        CHECK(lobj_mesh_uvs(s.mesh) == NULL && lobj_mesh_uv_indices(s.mesh) == NULL);
        CHECK(lobj_mesh_normal_count(s.mesh) == 2 &&
              lobj_mesh_normal_indices(s.mesh)[5] == 1);
        lobj_shape_unref(lobj, &s, &err);
    }
    d = quad_desc();
    d.normals = NULL;
    d.normal_count = 0;
    d.normal_indices = NULL;
    lobj_mesh_create_from_desc(lobj, &d, &s, &err);
    CHECK(err == LOBJ_OK);
    if (err == LOBJ_OK) {
        CHECK(lobj_mesh_normals(s.mesh) == NULL &&
              lobj_mesh_normal_indices(s.mesh) == NULL);
        CHECK(lobj_mesh_uv_count(s.mesh) == 5 &&
              lobj_mesh_uv_indices(s.mesh)[5] == LOBJ_MESH_NO_INDEX);
        lobj_shape_unref(lobj, &s, &err);
    }
    lobj_shutdown(lobj);
}

static int desc_rejected(const lobj_mesh_desc *d)
{
    lobj_ctx *lobj = ctx();
    lobj_shape s = lobj_shape_sphere(1);
    lobj_result err = ERR_GARBAGE;
    lobj_mesh_create_from_desc(lobj, d, &s, &err);
    lobj_shutdown(lobj);
    return err == LOBJ_ERR_INVALID_ARG && s.type == LOBJ_SHAPE_NONE;
}

static void invalid_attributes(void)
{
    CHECK(desc_rejected(NULL));

    lobj_mesh_desc d = quad_desc();
    d.uv_indices = NULL;                    /* UVs without indices */
    CHECK(desc_rejected(&d));
    d = quad_desc();
    d.uvs = NULL;                           /* indices without UVs */
    CHECK(desc_rejected(&d));
    d = quad_desc();
    d.uv_count = 0;                         /* arrays for a count of 0 */
    CHECK(desc_rejected(&d));
    d = quad_desc();
    d.normal_count = 0;
    CHECK(desc_rejected(&d));
    d = quad_desc();
    d.normal_indices = NULL;
    CHECK(desc_rejected(&d));

    uint32_t bad[6] = { 0, 1, 2, 3, 4, 5 }; /* 5 is out of range */
    d = quad_desc();
    d.uv_indices = bad;
    CHECK(desc_rejected(&d));
    uint32_t bad_n[6] = { 0, 0, 0, 1, 1, 2 };
    d = quad_desc();
    d.normal_indices = bad_n;
    CHECK(desc_rejected(&d));

    lobj_vec2 uv[5] = { { 0, 0 }, { 1, 0 }, { 1, 1 }, { 0, (real)NAN }, { 0, 0 } };
    d = quad_desc();
    d.uvs = uv;
    CHECK(desc_rejected(&d));
    uv[3].y = (real)INFINITY;
    CHECK(desc_rejected(&d));
    lobj_vec3 n[2] = { { 0, 1, 0 }, { (real)NAN, 0, 0 } };
    d = quad_desc();
    d.normals = n;
    CHECK(desc_rejected(&d));

    /* A count of UINT32_MAX would make LOBJ_MESH_NO_INDEX a valid index. */
    d = quad_desc();
    d.uv_count = UINT32_MAX;
    CHECK(desc_rejected(&d));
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
    lobj_mesh_desc d = quad_desc();
    s = lobj_shape_sphere(1);
    err = ERR_GARBAGE;
    lobj_mesh_create_from_desc(lobj, &d, &s, &err);
    CHECK(err == LOBJ_ERR_OUT_OF_MEMORY && s.type == LOBJ_SHAPE_NONE);
    lobj_shutdown(lobj);
    CHECK(test_live_blocks(&st) == 0);

    /* With attributes the mesh is still one block. */
    test_alloc_state st2 = { 0, 0, -1 };
    lobj = test_ctx(&st2);
    lobj_mesh_create_from_desc(lobj, &d, &s, &err);
    CHECK(err == LOBJ_OK && test_live_blocks(&st2) == 2);
    lobj_shape_unref(lobj, &s, &err);
    lobj_shutdown(lobj);
    CHECK(test_live_blocks(&st2) == 0);
}

/* Material slots: one name per slot, one slot per triangle. */
static void material_slots(void)
{
    lobj_ctx *lobj = ctx();
    char name0[] = "wood";
    const char *names[2] = { name0, "" };
    const uint32_t tri_slot[2] = { 1, LOBJ_MESH_NO_INDEX };
    lobj_mesh_desc d = quad_desc();
    d.material_names = names;
    d.material_count = 2;
    d.material_indices = tri_slot;

    lobj_shape s;
    lobj_result err = ERR_GARBAGE;
    lobj_mesh_create_from_desc(lobj, &d, &s, &err);
    CHECK(err == LOBJ_OK);
    if (err == LOBJ_OK) {
        name0[0] = 'X'; /* the names were copied */
        CHECK(lobj_mesh_material_count(s.mesh) == 2);
        CHECK(strcmp(lobj_mesh_material_name(s.mesh, 0), "wood") == 0);
        CHECK(strcmp(lobj_mesh_material_name(s.mesh, 1), "") == 0);
        const uint32_t *mi = lobj_mesh_material_indices(s.mesh);
        CHECK(mi && mi[0] == 1 && mi[1] == LOBJ_MESH_NO_INDEX);
        /* The other attributes are unaffected. */
        CHECK(lobj_mesh_uv_count(s.mesh) == 5 && lobj_mesh_normal_count(s.mesh) == 2);
        CHECK(lobj_mesh_uv_indices(s.mesh)[2] == 1);
        lobj_shape_unref(lobj, &s, &err);
    }

    /* Without slots: count 0, NULL indices. */
    lobj_mesh_create(lobj, quad_v, 5, quad_i, 6, &s, &err);
    CHECK(err == LOBJ_OK && lobj_mesh_material_count(s.mesh) == 0 &&
          lobj_mesh_material_indices(s.mesh) == NULL);
    lobj_shape_unref(lobj, &s, &err);

    /* Slots only, without UVs or normals. */
    lobj_mesh_desc d2;
    memset(&d2, 0, sizeof d2);
    d2.vertices = quad_v;
    d2.vertex_count = 5;
    d2.indices = quad_i;
    d2.index_count = 6;
    d2.material_names = names;
    d2.material_count = 1;
    const uint32_t both0[2] = { 0, 0 };
    d2.material_indices = both0;
    lobj_mesh_create_from_desc(lobj, &d2, &s, &err);
    CHECK(err == LOBJ_OK && lobj_mesh_uvs(s.mesh) == NULL &&
          lobj_mesh_material_indices(s.mesh)[1] == 0);
    lobj_shape_unref(lobj, &s, &err);

    /* Invalid slot data. */
    lobj_mesh_desc bad = d;
    const uint32_t out_of_range[2] = { 0, 2 };
    bad.material_indices = out_of_range;
    s = lobj_shape_sphere(1);
    err = ERR_GARBAGE;
    lobj_mesh_create_from_desc(lobj, &bad, &s, &err);
    CHECK(err == LOBJ_ERR_INVALID_ARG && s.type == LOBJ_SHAPE_NONE);

    bad = d;
    bad.material_indices = NULL;
    lobj_mesh_create_from_desc(lobj, &bad, &s, &err);
    CHECK(err == LOBJ_ERR_INVALID_ARG);

    bad = d;
    bad.material_names = NULL;
    lobj_mesh_create_from_desc(lobj, &bad, &s, &err);
    CHECK(err == LOBJ_ERR_INVALID_ARG);

    bad = d;
    bad.material_count = 0; /* arrays given for a count of 0 */
    lobj_mesh_create_from_desc(lobj, &bad, &s, &err);
    CHECK(err == LOBJ_ERR_INVALID_ARG);

    const char *null_name[2] = { "a", NULL };
    bad = d;
    bad.material_names = null_name;
    lobj_mesh_create_from_desc(lobj, &bad, &s, &err);
    CHECK(err == LOBJ_ERR_INVALID_ARG && s.type == LOBJ_SHAPE_NONE);

    /* Still one allocation, and freed on out-of-memory. */
    test_alloc_state st = { 0, 0, -1 };
    lobj_ctx *counted = test_ctx(&st);
    lobj_mesh_create_from_desc(counted, &d, &s, &err);
    CHECK(err == LOBJ_OK && test_live_blocks(&st) == 2);
    lobj_shape_unref(counted, &s, &err);
    lobj_shutdown(counted);
    CHECK(test_live_blocks(&st) == 0);
    st.fail_after = 0;
    counted = test_ctx(&st);
    lobj_mesh_create_from_desc(counted, &d, &s, &err);
    CHECK(err == LOBJ_ERR_OUT_OF_MEMORY && s.type == LOBJ_SHAPE_NONE);
    lobj_shutdown(counted);
    CHECK(test_live_blocks(&st) == 0);

    lobj_shutdown(lobj);
}

int main(void)
{
    RUN(material_slots);
    RUN(create_and_read);
    RUN(uvs_and_normals);
    RUN(invalid_attributes);
    RUN(queries);
    RUN(invalid_input);
    RUN(degenerate_triangles_allowed);
    RUN(refcount_and_oom);
    return TEST_EXIT_CODE();
}
