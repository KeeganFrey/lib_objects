/* Tests for the shape queries in lobj_shape.h (design note §6.3, §9.2):
 * local and world AABBs (including rotated shapes), volumes and support
 * points in axis and diagonal directions. */
#include "lib_objects/lobj_shape.h"
#include "test_check.h"
#include "test_util.h"

static lobj_quat rot(lobj_vec3 axis, real angle)
{
    lobj_result err;
    return lobj_quat_from_axis_angle(axis, angle, &err);
}

/* ---- none --------------------------------------------------------------- */

static void none_shape(void)
{
    lobj_shape s = lobj_shape_none();
    lobj_shape zero = { 0 };
    lobj_transform t = lobj_transform_identity();
    CHECK(s.type == LOBJ_SHAPE_NONE && zero.type == LOBJ_SHAPE_NONE);
    lobj_aabb b = lobj_shape_local_aabb(&s);
    CHECK(lobj_aabb_is_empty(&b));
    b = lobj_shape_world_aabb(&s, &t);
    CHECK(lobj_aabb_is_empty(&b));
    CHECK(lobj_shape_volume(&s) == 0);
    CHECK(VNEAR(lobj_shape_support(&s, V3(1, 0, 0)), V3(0, 0, 0)));

    /* An out-of-range type behaves like none. */
    lobj_shape bad = lobj_shape_none();
    bad.type = LOBJ_SHAPE_COUNT;
    b = lobj_shape_local_aabb(&bad);
    CHECK(lobj_aabb_is_empty(&b));
    CHECK(lobj_shape_volume(&bad) == 0);
}

/* ---- sphere ------------------------------------------------------------- */

static void sphere_queries(void)
{
    lobj_shape s = lobj_shape_sphere(2);
    CHECK(s.type == LOBJ_SHAPE_SPHERE && s.sphere.radius == 2);
    CHECK(aabb_near(lobj_shape_local_aabb(&s), V3(-2, -2, -2), V3(2, 2, 2)));
    CHECK(NEAR(lobj_shape_volume(&s), (real)4 / 3 * LOBJ_PI * 8));

    CHECK(VNEAR(lobj_shape_support(&s, V3(1, 0, 0)), V3(2, 0, 0)));
    CHECK(VNEAR(lobj_shape_support(&s, V3(0, -5, 0)), V3(0, -2, 0)));
    real d = 2 / lobj_real_sqrt(3);
    CHECK(VNEAR(lobj_shape_support(&s, V3(1, 1, -1)), V3(d, d, -d)));
    /* Zero direction: still a point on the surface. */
    CHECK(NEAR(lobj_vec3_length(lobj_shape_support(&s, V3(0, 0, 0))), 2));
}

static void sphere_world_aabb(void)
{
    lobj_shape s = lobj_shape_sphere(1);
    lobj_transform t = lobj_transform_make(V3(1, 2, 3), rot(V3(1, 1, 0), (real)0.7));
    CHECK(aabb_near(lobj_shape_world_aabb(&s, &t), V3(0, 1, 2), V3(2, 3, 4)));
}

/* ---- box ---------------------------------------------------------------- */

static void box_queries(void)
{
    lobj_shape s = lobj_shape_box(V3(1, 2, 3));
    CHECK(s.type == LOBJ_SHAPE_BOX);
    CHECK(aabb_near(lobj_shape_local_aabb(&s), V3(-1, -2, -3), V3(1, 2, 3)));
    CHECK(NEAR(lobj_shape_volume(&s), 48));

    CHECK(VNEAR(lobj_shape_support(&s, V3(1, 1, 1)), V3(1, 2, 3)));
    CHECK(VNEAR(lobj_shape_support(&s, V3(-1, 0.5, -0.1)), V3(-1, 2, -3)));
    /* Axis direction: any point of the face is valid; a corner is returned. */
    lobj_vec3 p = lobj_shape_support(&s, V3(0, 0, -1));
    CHECK(NEAR(p.z, -3));
    /* Zero direction: a corner. */
    CHECK(VNEAR(lobj_shape_support(&s, V3(0, 0, 0)), V3(1, 2, 3)));
}

static void box_world_aabb(void)
{
    lobj_shape s = lobj_shape_box(V3(1, 2, 3));
    /* 90 degrees about Y swaps the x and z extents. */
    lobj_transform t = lobj_transform_make(V3(10, 0, 0), rot(V3(0, 1, 0), LOBJ_PI / 2));
    CHECK(aabb_near(lobj_shape_world_aabb(&s, &t), V3(7, -2, -1), V3(13, 2, 1)));
    /* 45 degrees about Z on a unit cube: x and y extents become sqrt 2. */
    lobj_shape cube = lobj_shape_box(V3(1, 1, 1));
    t = lobj_transform_make(V3(0, 0, 0), rot(V3(0, 0, 1), LOBJ_PI / 4));
    real r2 = lobj_real_sqrt(2);
    CHECK(aabb_near(lobj_shape_world_aabb(&cube, &t), V3(-r2, -r2, -1), V3(r2, r2, 1)));
}

/* ---- capsule ------------------------------------------------------------ */

static void capsule_queries(void)
{
    lobj_shape s = lobj_shape_capsule(1, 2);
    CHECK(s.type == LOBJ_SHAPE_CAPSULE);
    CHECK(aabb_near(lobj_shape_local_aabb(&s), V3(-1, -3, -1), V3(1, 3, 1)));
    CHECK(NEAR(lobj_shape_volume(&s), LOBJ_PI * 4 + (real)4 / 3 * LOBJ_PI));

    CHECK(VNEAR(lobj_shape_support(&s, V3(0, 1, 0)), V3(0, 3, 0)));
    CHECK(VNEAR(lobj_shape_support(&s, V3(0, -1, 0)), V3(0, -3, 0)));
    CHECK(VNEAR(lobj_shape_support(&s, V3(1, 0, 0)), V3(1, 2, 0)));
    real d = 1 / lobj_real_sqrt(2);
    CHECK(VNEAR(lobj_shape_support(&s, V3(0, -1, -1)), V3(0, -2 - d, -d)));

    /* Half-height 0 is a sphere. */
    lobj_shape sp = lobj_shape_capsule(2, 0);
    CHECK(NEAR(lobj_shape_volume(&sp), (real)4 / 3 * LOBJ_PI * 8));
}

static void capsule_world_aabb(void)
{
    lobj_shape s = lobj_shape_capsule(1, 2);
    /* Lying along X after 90 degrees about Z. */
    lobj_transform t = lobj_transform_make(V3(0, 5, 0), rot(V3(0, 0, 1), LOBJ_PI / 2));
    CHECK(aabb_near(lobj_shape_world_aabb(&s, &t), V3(-3, 4, -1), V3(3, 6, 1)));
    /* 45 degrees: tighter than the transformed local box. */
    t = lobj_transform_make(V3(0, 0, 0), rot(V3(0, 0, 1), LOBJ_PI / 4));
    real e = 2 / lobj_real_sqrt(2) + 1;
    CHECK(aabb_near(lobj_shape_world_aabb(&s, &t), V3(-e, -e, -1), V3(e, e, 1)));
}

/* ---- cylinder ----------------------------------------------------------- */

static void cylinder_queries(void)
{
    lobj_shape s = lobj_shape_cylinder(1, 2);
    CHECK(s.type == LOBJ_SHAPE_CYLINDER);
    CHECK(aabb_near(lobj_shape_local_aabb(&s), V3(-1, -2, -1), V3(1, 2, 1)));
    CHECK(NEAR(lobj_shape_volume(&s), LOBJ_PI * 4));

    CHECK(VNEAR(lobj_shape_support(&s, V3(1, 1, 0)), V3(1, 2, 0)));
    CHECK(VNEAR(lobj_shape_support(&s, V3(0, -1, -3)), V3(0, -2, -1)));
    real d = 1 / lobj_real_sqrt(2);
    CHECK(VNEAR(lobj_shape_support(&s, V3(1, -0.1, 1)), V3(d, -2, d)));
    /* Straight up: the cap center (any cap point is as far). */
    CHECK(VNEAR(lobj_shape_support(&s, V3(0, 1, 0)), V3(0, 2, 0)));
}

static void cylinder_world_aabb(void)
{
    lobj_shape s = lobj_shape_cylinder(1, 2);
    lobj_transform t = lobj_transform_make(V3(1, 1, 1), lobj_quat_identity());
    CHECK(aabb_near(lobj_shape_world_aabb(&s, &t), V3(0, -1, 0), V3(2, 3, 2)));
    /* Lying along Z after 90 degrees about X. */
    t = lobj_transform_make(V3(0, 0, 0), rot(V3(1, 0, 0), LOBJ_PI / 2));
    CHECK(aabb_near(lobj_shape_world_aabb(&s, &t), V3(-1, -1, -2), V3(1, 1, 2)));
    /* 45 degrees about Z: x and y reach h/sqrt2 + r/sqrt2. */
    t = lobj_transform_make(V3(0, 0, 0), rot(V3(0, 0, 1), LOBJ_PI / 4));
    real e = 3 / lobj_real_sqrt(2);
    CHECK(aabb_near(lobj_shape_world_aabb(&s, &t), V3(-e, -e, -1), V3(e, e, 1)));
}

/* ---- reference counting of fixed-size shapes ---------------------------- */

static void fixed_ref_unref(void)
{
    lobj_result err;
    lobj_ctx *lobj = lobj_init(NULL, &err);
    CHECK(lobj != NULL);

    lobj_shape a = lobj_shape_sphere(1);
    lobj_shape b = lobj_shape_ref(lobj, &a);
    CHECK(b.type == LOBJ_SHAPE_SPHERE && b.sphere.radius == 1);

    err = ERR_GARBAGE;
    lobj_shape_unref(lobj, &b, &err);
    CHECK(err == LOBJ_OK && b.type == LOBJ_SHAPE_NONE);
    lobj_shape_unref(lobj, &a, &err);
    CHECK(err == LOBJ_OK && a.type == LOBJ_SHAPE_NONE);

    /* Unref of an empty shape does nothing. */
    err = ERR_GARBAGE;
    lobj_shape_unref(lobj, &a, &err);
    CHECK(err == LOBJ_OK && a.type == LOBJ_SHAPE_NONE);

    lobj_shutdown(lobj);
}

/* ---- plane -------------------------------------------------------------- */

static int is_pinf(real x) { return x > 0 && !lobj_real_is_finite(x); }
static int is_ninf(real x) { return x < 0 && !lobj_real_is_finite(x); }

static void plane_queries(void)
{
    /* Ground at y = 2, solid below. */
    lobj_shape s = lobj_shape_plane(V3(0, 1, 0), 2);
    CHECK(s.type == LOBJ_SHAPE_PLANE);
    CHECK(VNEAR(s.plane.normal, V3(0, 1, 0)) && s.plane.offset == 2);
    lobj_shape t = lobj_shape_plane_through(V3(0, 1, 0), V3(5, 2, -7));
    CHECK(t.plane.offset == 2);

    CHECK(is_pinf(lobj_shape_volume(&s)));

    /* Axis-aligned normal: bounded above only. */
    lobj_aabb b = lobj_shape_local_aabb(&s);
    CHECK(is_ninf(b.min.x) && is_ninf(b.min.y) && is_ninf(b.min.z));
    CHECK(is_pinf(b.max.x) && b.max.y == 2 && is_pinf(b.max.z));
    CHECK(!lobj_aabb_is_empty(&b));

    /* Negative axis normal: solid is y >= 3, bounded below. */
    lobj_shape ceil = lobj_shape_plane(V3(0, -1, 0), -3);
    b = lobj_shape_local_aabb(&ceil);
    CHECK(b.min.y == 3 && is_pinf(b.max.y) && is_ninf(b.min.x));

    /* Tilted normal: infinite everywhere. */
    real h = lobj_real_sqrt((real)0.5);
    lobj_shape tilt = lobj_shape_plane(V3(h, h, 0), 0);
    b = lobj_shape_local_aabb(&tilt);
    CHECK(is_ninf(b.min.x) && is_ninf(b.min.y) && is_ninf(b.min.z));
    CHECK(is_pinf(b.max.x) && is_pinf(b.max.y) && is_pinf(b.max.z));

    /* Support along the normal: the closest point to the origin. */
    CHECK(VNEAR(lobj_shape_support(&s, V3(0, 3, 0)), V3(0, 2, 0)));
    CHECK(VNEAR(lobj_shape_support(&tilt, V3(1, 1, 0)), V3(0, 0, 0)));
    /* Zero direction: a point on the plane. */
    CHECK(VNEAR(lobj_shape_support(&s, V3(0, 0, 0)), V3(0, 2, 0)));
    /* Up and sideways: slides along the plane, y stays on it. */
    lobj_vec3 p = lobj_shape_support(&s, V3(1, 1, 0));
    CHECK(is_pinf(p.x) && p.y == 2 && p.z == 0);
    /* Exactly sideways. */
    p = lobj_shape_support(&s, V3(0, 0, -1));
    CHECK(p.x == 0 && p.y == 2 && is_ninf(p.z));
    /* Into the solid: infinitely far along dir. */
    p = lobj_shape_support(&s, V3(1, -1, 0));
    CHECK(is_pinf(p.x) && is_ninf(p.y) && p.z == 0);
    p = lobj_shape_support(&s, V3(0, -1, 0));
    CHECK(p.x == 0 && is_ninf(p.y) && p.z == 0);
}

static void plane_world_aabb(void)
{
    lobj_shape s = lobj_shape_plane(V3(0, 1, 0), 2);

    /* Moved up by 1: the bound moves with it. */
    lobj_transform t = lobj_transform_make(V3(4, 1, -3), lobj_quat_identity());
    lobj_aabb b = lobj_shape_world_aabb(&s, &t);
    CHECK(NEAR(b.max.y, 3) && is_ninf(b.min.y) && is_pinf(b.max.x));

    /* Turned upside down (180 degrees about z): normal (0, -1, 0) through
     * (0, -2, 0) after the move up by 1 gives y >= -1. The rotated normal
     * is (~0, -1, 0); whether x is exactly 0 depends on rounding, so only
     * the infinite sides are checked strictly. */
    t = lobj_transform_make(V3(0, 1, 0), rot(V3(0, 0, 1), (real)3.14159265358979));
    b = lobj_shape_world_aabb(&s, &t);
    CHECK(is_pinf(b.max.y) && is_ninf(b.min.x) && is_pinf(b.max.x));

    /* Turned 90 degrees about z: normal (-1, 0, 0) up to rounding. */
    t = lobj_transform_make(V3(0, 0, 0), rot(V3(0, 0, 1), (real)(3.14159265358979 / 2)));
    b = lobj_shape_world_aabb(&s, &t);
    CHECK(is_pinf(b.max.x) && is_ninf(b.min.y) && is_pinf(b.max.y));
}

int main(void)
{
    RUN(none_shape);
    RUN(sphere_queries);
    RUN(sphere_world_aabb);
    RUN(box_queries);
    RUN(box_world_aabb);
    RUN(capsule_queries);
    RUN(capsule_world_aabb);
    RUN(cylinder_queries);
    RUN(cylinder_world_aabb);
    RUN(plane_queries);
    RUN(plane_world_aabb);
    RUN(fixed_ref_unref);
    return TEST_EXIT_CODE();
}
