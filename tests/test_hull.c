/* Tests for convex hulls (design note §6, §8, §9.2): construction,
 * degenerate input, queries, mass properties via tetrahedra, reference
 * counting and out-of-memory handling. */
#include "lib_objects/lobj_mass.h"
#include "lib_objects/lobj_shape.h"
#include "test_alloc.h"
#include "test_check.h"
#include "test_util.h"

/* Deterministic pseudo-random numbers in [-1, 1]. */
static unsigned long rng_state = 12345;
static real rnd(void)
{
    rng_state = rng_state * 1103515245UL + 12345UL;
    return (real)((rng_state >> 8) & 0xffffff) / (real)0x7fffff - 1;
}

static lobj_ctx *ctx(void)
{
    lobj_result err;
    return lobj_init(NULL, &err);
}

static const lobj_vec3 cube[8] = {
    { -1, -1, -1 }, { 1, -1, -1 }, { -1, 1, -1 }, { 1, 1, -1 },
    { -1, -1, 1 },  { 1, -1, 1 },  { -1, 1, 1 },  { 1, 1, 1 },
};

/* Every point is on or behind every face plane of the hull, every face has
 * a non-zero area, and the surface is closed: V - E + F = 2. */
static int hull_is_valid(const lobj_convex_hull *h, const lobj_vec3 *pts, size_t n)
{
    const lobj_vec3 *v = lobj_convex_hull_vertices(h);
    const uint32_t *idx = lobj_convex_hull_indices(h);
    size_t nv = lobj_convex_hull_vertex_count(h);
    size_t nt = lobj_convex_hull_triangle_count(h);
    if ((long)nv - (long)(3 * nt / 2) + (long)nt != 2)
        return 0;
    for (size_t t = 0; t < nt; t++) {
        if (idx[3 * t] >= nv || idx[3 * t + 1] >= nv || idx[3 * t + 2] >= nv)
            return 0;
        lobj_vec3 a = v[idx[3 * t]], b = v[idx[3 * t + 1]], c = v[idx[3 * t + 2]];
        lobj_vec3 nrm = lobj_vec3_cross(lobj_vec3_sub(b, a), lobj_vec3_sub(c, a));
        real len = lobj_vec3_length(nrm);
        if (!(len > 0))
            return 0;
        nrm = lobj_vec3_scale(nrm, 1 / len);
        for (size_t i = 0; i < n; i++)
            if (lobj_vec3_dot(nrm, lobj_vec3_sub(pts[i], a)) > (real)1e-4)
                return 0;
    }
    return 1;
}

static void cube_hull(void)
{
    lobj_ctx *lobj = ctx();
    /* Corners, duplicates, the center, and points on faces and edges. */
    lobj_vec3 pts[20];
    for (int i = 0; i < 8; i++)
        pts[i] = cube[i];
    pts[8] = cube[3];
    pts[9] = cube[0];
    pts[10] = V3(0, 0, 0);
    pts[11] = V3(0.5, -0.2, 0.1);
    pts[12] = V3(1, 0, 0);    /* face centers */
    pts[13] = V3(0, -1, 0);
    pts[14] = V3(0, 0, 1);
    pts[15] = V3(1, 1, 0);    /* edge midpoints */
    pts[16] = V3(-1, 0, -1);
    pts[17] = V3(0.3, 0.7, -1);
    pts[18] = V3(-0.9, 0.9, 0.9);
    pts[19] = V3(1, 0.25, -0.5);

    lobj_shape s;
    lobj_result err = ERR_GARBAGE;
    lobj_convex_hull_create(lobj, pts, 20, &s, &err);
    CHECK(err == LOBJ_OK);
    CHECK(s.type == LOBJ_SHAPE_CONVEX_HULL && s.hull != NULL);
    if (err != LOBJ_OK)
        return;
    CHECK(lobj_convex_hull_vertex_count(s.hull) == 8);
    CHECK(lobj_convex_hull_triangle_count(s.hull) == 12);
    CHECK(hull_is_valid(s.hull, pts, 20));

    CHECK(NEAR(lobj_shape_volume(&s), 8));
    CHECK(aabb_near(lobj_shape_local_aabb(&s), V3(-1, -1, -1), V3(1, 1, 1)));
    CHECK(VNEAR(lobj_shape_support(&s, V3(1, 2, 3)), V3(1, 1, 1)));
    CHECK(VNEAR(lobj_shape_support(&s, V3(-1, 0.1, -0.1)), V3(-1, 1, -1)));

    /* Same mass properties as the equivalent box. */
    lobj_shape box = lobj_shape_box(V3(1, 1, 1));
    lobj_mass_props a = lobj_mass_props_from_shape(&s, 3, &err);
    CHECK(err == LOBJ_OK);
    lobj_mass_props b = lobj_mass_props_from_shape(&box, 3, &err);
    CHECK(NEAR(a.mass, b.mass));
    CHECK(VNEAR(a.center_of_mass, V3(0, 0, 0)));
    CHECK(lobj_mat3_approx_eq(&a.inertia, &b.inertia, (real)1e-4));
    CHECK(is_inverse(&a.inertia, &a.inv_inertia));

    lobj_shape_unref(lobj, &s, &err);
    CHECK(err == LOBJ_OK && s.type == LOBJ_SHAPE_NONE);
    lobj_shutdown(lobj);
}

static void offset_tetrahedron(void)
{
    lobj_ctx *lobj = ctx();
    lobj_vec3 o = V3(10, -5, 2);
    lobj_vec3 pts[4] = { o, lobj_vec3_add(o, V3(1, 0, 0)), lobj_vec3_add(o, V3(0, 1, 0)),
                         lobj_vec3_add(o, V3(0, 0, 1)) };
    lobj_shape s;
    lobj_result err;
    lobj_convex_hull_create(lobj, pts, 4, &s, &err);
    CHECK(err == LOBJ_OK);
    if (err != LOBJ_OK)
        return;
    CHECK(lobj_convex_hull_triangle_count(s.hull) == 4);
    CHECK(NEAR(lobj_shape_volume(&s), (real)1 / 6));

    lobj_mass_props mp = lobj_mass_props_from_shape(&s, 6, &err);
    CHECK(err == LOBJ_OK);
    CHECK(NEAR(mp.mass, 1));
    CHECK(VNEAR(mp.center_of_mass, lobj_vec3_add(o, V3(0.25, 0.25, 0.25))));
    /* Unit right tetrahedron of mass 1: E[x^2] = 1/10, E[xy] = 1/20, so
     * about the centroid the covariance is 3/80 on the diagonal and -1/80
     * off it, and I = trace(C) Id - C has 6/80 and +1/80. */
    lobj_mat3 expect = lobj_mat3_from_cols(
        V3((real)6 / 80, (real)1 / 80, (real)1 / 80),
        V3((real)1 / 80, (real)6 / 80, (real)1 / 80),
        V3((real)1 / 80, (real)1 / 80, (real)6 / 80));
    CHECK(lobj_mat3_approx_eq(&mp.inertia, &expect, (real)1e-4));

    /* The world AABB transforms every vertex. */
    lobj_transform t = lobj_transform_make(V3(1, 1, 1), lobj_quat_identity());
    lobj_aabb wb = lobj_shape_world_aabb(&s, &t);
    CHECK(aabb_near(wb, lobj_vec3_add(o, V3(1, 1, 1)), lobj_vec3_add(o, V3(2, 2, 2))));

    lobj_shape_unref(lobj, &s, &err);
    lobj_shutdown(lobj);
}

static void rotated_world_aabb(void)
{
    lobj_ctx *lobj = ctx();
    lobj_shape s;
    lobj_result err;
    lobj_convex_hull_create(lobj, cube, 8, &s, &err);
    CHECK(err == LOBJ_OK);
    lobj_quat q = lobj_quat_from_axis_angle(V3(0, 0, 1), LOBJ_PI / 4, &err);
    lobj_transform t = lobj_transform_make(V3(0, 0, 0), q);
    real r2 = lobj_real_sqrt(2);
    CHECK(aabb_near(lobj_shape_world_aabb(&s, &t), V3(-r2, -r2, -1), V3(r2, r2, 1)));
    lobj_shape_unref(lobj, &s, &err);
    lobj_shutdown(lobj);
}

static void sphere_cloud(void)
{
    /* Points on a sphere: every point is a hull vertex. */
    enum { N = 400 };
    static lobj_vec3 pts[N];
    for (int i = 0; i < N; i++) {
        lobj_result err;
        lobj_vec3 v;
        do {
            v = V3(rnd(), rnd(), rnd());
        } while (lobj_vec3_length(v) < (real)0.1);
        pts[i] = lobj_vec3_scale(lobj_vec3_normalize(v, &err), 2);
    }
    lobj_ctx *lobj = ctx();
    lobj_shape s;
    lobj_result err;
    lobj_convex_hull_create(lobj, pts, N, &s, &err);
    CHECK(err == LOBJ_OK);
    if (err != LOBJ_OK)
        return;
    CHECK(lobj_convex_hull_vertex_count(s.hull) == N);
    CHECK(lobj_convex_hull_triangle_count(s.hull) == 2 * N - 4);
    CHECK(hull_is_valid(s.hull, pts, N));
    real v = lobj_shape_volume(&s), sphere = (real)4 / 3 * LOBJ_PI * 8;
    CHECK(v < sphere && v > (real)0.95 * sphere);

    lobj_mass_props mp = lobj_mass_props_from_shape(&s, 1, &err);
    CHECK(err == LOBJ_OK);
    CHECK(lobj_vec3_length(mp.center_of_mass) < (real)0.05);
    lobj_shape_unref(lobj, &s, &err);
    lobj_shutdown(lobj);
}

static void box_cloud(void)
{
    /* Random points in a box: the hull contains them all and is convex. */
    enum { N = 2000 };
    static lobj_vec3 pts[N];
    for (int i = 0; i < N; i++)
        pts[i] = V3(3 * rnd(), rnd(), (real)0.5 * rnd());
    lobj_ctx *lobj = ctx();
    lobj_shape s;
    lobj_result err;
    lobj_convex_hull_create(lobj, pts, N, &s, &err);
    CHECK(err == LOBJ_OK);
    if (err != LOBJ_OK)
        return;
    CHECK(hull_is_valid(s.hull, pts, N));
    CHECK(lobj_shape_volume(&s) < 12);
    lobj_shape_unref(lobj, &s, &err);
    lobj_shutdown(lobj);
}

static void flat_faces_with_many_points(void)
{
    /* A grid on every face of a cube: coplanar points must not break the
     * hull or add vertices. */
    static lobj_vec3 pts[6 * 25];
    int n = 0;
    for (int axis = 0; axis < 3; axis++)
        for (int side = -1; side <= 1; side += 2)
            for (int i = 0; i < 5; i++)
                for (int j = 0; j < 5; j++) {
                    real a = (real)(i - 2) / 2, b = (real)(j - 2) / 2;
                    real c[3];
                    c[axis] = (real)side;
                    c[(axis + 1) % 3] = a;
                    c[(axis + 2) % 3] = b;
                    pts[n++] = V3(c[0], c[1], c[2]);
                }
    lobj_ctx *lobj = ctx();
    lobj_shape s;
    lobj_result err;
    lobj_convex_hull_create(lobj, pts, (size_t)n, &s, &err);
    CHECK(err == LOBJ_OK);
    if (err != LOBJ_OK)
        return;
    CHECK(lobj_convex_hull_vertex_count(s.hull) == 8);
    CHECK(hull_is_valid(s.hull, pts, (size_t)n));
    CHECK(NEAR(lobj_shape_volume(&s), 8));
    lobj_shape_unref(lobj, &s, &err);
    lobj_shutdown(lobj);
}

static void degenerate_stress(void)
{
    /* Inputs full of coplanar and cospherical points: integer lattices,
     * points rounded to a coarse grid, and points on a cylinder. Each hull
     * must be built, contain every point and be closed. */
    static lobj_vec3 pts[1000];
    int bad = 0;
    for (int trial = 0; trial < 60; trial++) {
        size_t n = 0;
        int kind = trial % 3;
        if (kind == 0) {
            int k = 2 + trial % 9; /* k^3 lattice */
            for (int x = 0; x < k; x++)
                for (int y = 0; y < k; y++)
                    for (int z = 0; z < k && n < 1000; z++)
                        pts[n++] = V3(x, y, z);
        } else if (kind == 1) {
            n = 50 + (size_t)trial * 10;
            for (size_t i = 0; i < n; i++) /* rounded to 1/4 */
                pts[i] = V3((int)(rnd() * 8) / (real)4, (int)(rnd() * 8) / (real)4,
                            (int)(rnd() * 8) / (real)4);
        } else {
            n = 200;
            for (size_t i = 0; i < n; i++) {
                real a = 2 * LOBJ_PI * (real)(i % 20) / 20;
                pts[i] = V3(lobj_real_cos(a), (real)(i / 20) / 3, lobj_real_sin(a));
            }
        }
        lobj_ctx *lobj = ctx();
        lobj_shape s;
        lobj_result err;
        lobj_convex_hull_create(lobj, pts, n, &s, &err);
        if (err != LOBJ_OK || !hull_is_valid(s.hull, pts, n))
            bad++;
        if (err == LOBJ_OK)
            lobj_shape_unref(lobj, &s, &err);
        lobj_shutdown(lobj);
    }
    CHECK(bad == 0);
}

static int rejected(const lobj_vec3 *pts, size_t n)
{
    lobj_ctx *lobj = ctx();
    lobj_shape s = lobj_shape_sphere(1); /* must be overwritten */
    lobj_result err = ERR_GARBAGE;
    lobj_convex_hull_create(lobj, pts, n, &s, &err);
    lobj_shutdown(lobj);
    return err == LOBJ_ERR_INVALID_ARG && s.type == LOBJ_SHAPE_NONE;
}

static void invalid_input(void)
{
    CHECK(rejected(cube, 3));
    CHECK(rejected(NULL, 0));
    CHECK(rejected(NULL, 8));

    lobj_vec3 pts[8];
    for (int i = 0; i < 8; i++)
        pts[i] = cube[i];
    pts[5].y = (real)NAN;
    CHECK(rejected(pts, 8));
    pts[5].y = (real)INFINITY;
    CHECK(rejected(pts, 8));

    /* Coincident, collinear and coplanar points. */
    lobj_vec3 same[5] = { { 1, 2, 3 }, { 1, 2, 3 }, { 1, 2, 3 }, { 1, 2, 3 }, { 1, 2, 3 } };
    CHECK(rejected(same, 5));
    lobj_vec3 zero[4] = { { 0, 0, 0 }, { 0, 0, 0 }, { 0, 0, 0 }, { 0, 0, 0 } };
    CHECK(rejected(zero, 4));
    lobj_vec3 line[5] = { { 0, 0, 0 }, { 1, 1, 1 }, { 2, 2, 2 }, { -3, -3, -3 }, { 5, 5, 5 } };
    CHECK(rejected(line, 5));
    lobj_vec3 plane[6] = { { 0, 0, 0 }, { 1, 0, 1 }, { 0, 1, 1 },
                           { 1, 1, 2 }, { 2, 3, 5 }, { -1, 4, 3 } }; /* z = x + y */
    CHECK(rejected(plane, 6));
}

static void tiny_and_huge_hulls(void)
{
    /* Very small and very large hulls are built; the mass check rejects
     * them when float under/overflows (§8). */
    lobj_vec3 pts[8];
    lobj_result err;
    lobj_ctx *lobj = ctx();

    for (int i = 0; i < 8; i++)
        pts[i] = lobj_vec3_scale(cube[i], (real)1e-15);
    lobj_shape s;
    lobj_convex_hull_create(lobj, pts, 8, &s, &err);
    CHECK(err == LOBJ_OK);
    lobj_mass_props mp = lobj_mass_props_from_shape(&s, 1, &err);
    CHECK(err == LOBJ_ERR_INVALID_ARG && mp.mass == 0);
    lobj_shape_unref(lobj, &s, &err);

    for (int i = 0; i < 8; i++)
        pts[i] = lobj_vec3_scale(cube[i], (real)1e15);
    lobj_convex_hull_create(lobj, pts, 8, &s, &err);
    CHECK(err == LOBJ_OK);
    mp = lobj_mass_props_from_shape(&s, 1, &err);
    CHECK(err == LOBJ_ERR_INVALID_ARG && mp.mass == 0);
    lobj_shape_unref(lobj, &s, &err);

    lobj_shutdown(lobj);
}

static void refcount_and_allocator(void)
{
    test_alloc_state st = { 0, 0, -1 };
    lobj_ctx *lobj = test_ctx(&st);
    lobj_shape a;
    lobj_result err;
    lobj_convex_hull_create(lobj, cube, 8, &a, &err);
    CHECK(err == LOBJ_OK);
    CHECK(test_live_blocks(&st) == 2); /* context + hull: temporaries freed */

    lobj_shape b = lobj_shape_ref(lobj, &a);
    CHECK(b.hull == a.hull);
    lobj_shape_unref(lobj, &a, &err);
    CHECK(err == LOBJ_OK && a.type == LOBJ_SHAPE_NONE);
    CHECK(test_live_blocks(&st) == 2); /* b still holds it */
    CHECK(NEAR(lobj_shape_volume(&b), 8));
    lobj_shape_unref(lobj, &b, &err);
    CHECK(err == LOBJ_OK && test_live_blocks(&st) == 1);

    lobj_shutdown(lobj);
    CHECK(test_live_blocks(&st) == 0);
}

static void wrong_context_unref(void)
{
    lobj_ctx *a = ctx(), *b = ctx();
    lobj_shape s;
    lobj_result err;
    lobj_convex_hull_create(a, cube, 8, &s, &err);
    CHECK(err == LOBJ_OK);
    err = ERR_GARBAGE;
    lobj_shape_unref(b, &s, &err);
    CHECK(err == LOBJ_ERR_INVALID_ARG);
    CHECK(s.type == LOBJ_SHAPE_CONVEX_HULL); /* left unchanged */
    lobj_shape_unref(a, &s, &err);
    CHECK(err == LOBJ_OK);
    lobj_shutdown(a);
    lobj_shutdown(b);
}

static void out_of_memory(void)
{
    /* Fail the 1st, 2nd, ... allocation until creation succeeds. Every
     * failure must report OOM, return an empty shape and leak nothing. */
    enum { N = 300 };
    static lobj_vec3 pts[N];
    for (int i = 0; i < N; i++)
        pts[i] = V3(rnd(), rnd(), rnd());
    int failures = 0;
    for (long k = 0; k < 1000; k++) {
        test_alloc_state st = { 0, 0, k };
        lobj_ctx *lobj = test_ctx(&st);
        lobj_shape s = lobj_shape_sphere(1);
        lobj_result err = ERR_GARBAGE;
        lobj_convex_hull_create(lobj, pts, N, &s, &err);
        if (err == LOBJ_OK) {
            lobj_shape_unref(lobj, &s, &err);
            lobj_shutdown(lobj);
            CHECK(test_live_blocks(&st) == 0);
            break;
        }
        failures++;
        CHECK(err == LOBJ_ERR_OUT_OF_MEMORY);
        CHECK(s.type == LOBJ_SHAPE_NONE);
        lobj_shutdown(lobj);
        CHECK(test_live_blocks(&st) == 0);
    }
    CHECK(failures > 3); /* the loop really exercised several failure points */
}

int main(void)
{
    RUN(cube_hull);
    RUN(offset_tetrahedron);
    RUN(rotated_world_aabb);
    RUN(sphere_cloud);
    RUN(box_cloud);
    RUN(flat_faces_with_many_points);
    RUN(degenerate_stress);
    RUN(invalid_input);
    RUN(tiny_and_huge_hulls);
    RUN(refcount_and_allocator);
    RUN(wrong_context_unref);
    RUN(out_of_memory);
    return TEST_EXIT_CODE();
}
