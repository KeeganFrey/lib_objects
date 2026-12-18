/**
 * @file lobj_shape.h
 * @brief Shapes and the pure queries on them (design note §6, §9).
 *
 * A shape is a small tagged union (lobj_shape). Fixed-size shapes live
 * entirely inside it; variable-size shapes point at immutable, refcounted
 * heap data owned by a context.
 */
#ifndef LOBJ_SHAPE_H
#define LOBJ_SHAPE_H

#include "lib_objects/lobj_ctx.h"
#include "lib_objects/lobj_math.h"
#include "lib_objects/lobj_result.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @defgroup lobj_shape Shapes
 * @brief Shape types, constructors, queries and reference counting.
 * @{
 */

/* ------------------------------------------------------------------------ */
/** @name Types (§6.2)
 *  @{ */

/** Which member of lobj_shape is in use. */
typedef enum {
    LOBJ_SHAPE_NONE = 0,    /**< Empty; a zero-initialized lobj_shape. */
    LOBJ_SHAPE_SPHERE,      /**< lobj_shape::sphere. */
    LOBJ_SHAPE_BOX,         /**< lobj_shape::box. */
    LOBJ_SHAPE_CAPSULE,     /**< lobj_shape::capsule. */
    LOBJ_SHAPE_CYLINDER,    /**< lobj_shape::cylinder. */
    LOBJ_SHAPE_PLANE,       /**< Reserved: the plane has no phase yet (§11). */
    LOBJ_SHAPE_CONVEX_HULL, /**< Reserved for the convex hull shape. */
    LOBJ_SHAPE_MESH,        /**< Reserved for the triangle mesh shape. */
    LOBJ_SHAPE_COMPOUND,    /**< Reserved for the compound shape. */
    LOBJ_SHAPE_COUNT        /**< Number of shape types; not a shape. */
} lobj_shape_type;

/** Sphere centered on the origin. */
typedef struct {
    real radius; /**< Radius in meters; must be > 0. */
} lobj_sphere;

/** Axis-aligned box centered on the origin. */
typedef struct {
    lobj_vec3 half_extents; /**< Half the size along x, y, z; each > 0. */
} lobj_box;

/**
 * @brief Capsule along local Y, centered on the origin.
 *
 * A cylinder of length `2 * half_height` capped by two hemispheres, so its
 * total height is `2 * (half_height + radius)`. A half_height of 0 is a
 * sphere.
 */
typedef struct {
    real radius;      /**< Radius of the cylinder and caps; must be > 0. */
    real half_height; /**< Half the length of the cylinder part; >= 0. */
} lobj_capsule;

/** Cylinder along local Y, centered on the origin, with flat caps. */
typedef struct {
    real radius;      /**< Radius; must be > 0. */
    real half_height; /**< Half the height; must be > 0. */
} lobj_cylinder;

/**
 * @brief A shape: a type tag and the matching data.
 *
 * Zero-initializing gives LOBJ_SHAPE_NONE. Copying the struct makes a
 * borrowed copy (§9.2); see lobj_shape_ref().
 */
typedef struct {
    lobj_shape_type type; /**< Which union member is valid. */
    union {
        lobj_sphere sphere; /**< Valid when type is LOBJ_SHAPE_SPHERE. */
        lobj_box    box;    /**< Valid when type is LOBJ_SHAPE_BOX. */
        lobj_capsule capsule; /**< Valid when type is LOBJ_SHAPE_CAPSULE. */
        lobj_cylinder cylinder; /**< Valid when type is LOBJ_SHAPE_CYLINDER. */
    };
} lobj_shape;

/** @} */

/* ------------------------------------------------------------------------ */
/** @name Fixed-size constructors
 *  These only fill in the struct. Dimensions are not checked here; they are
 *  checked by lobj_mass_props_from_shape() and lobj_compound_create().
 *  @{ */

/** An empty shape (LOBJ_SHAPE_NONE). */
static inline lobj_shape lobj_shape_none(void)
{
#ifdef __cplusplus
    lobj_shape s = {};
#else
    lobj_shape s = {0};
#endif
    return s;
}

/** Sphere of the given radius, centered on the origin. */
static inline lobj_shape lobj_shape_sphere(real radius)
{
    lobj_shape s = lobj_shape_none();
    s.type = LOBJ_SHAPE_SPHERE;
    s.sphere.radius = radius;
    return s;
}

/** Box with the given half-extents, centered on the origin. */
static inline lobj_shape lobj_shape_box(lobj_vec3 half_extents)
{
    lobj_shape s = lobj_shape_none();
    s.type = LOBJ_SHAPE_BOX;
    s.box.half_extents = half_extents;
    return s;
}

/** Capsule along local Y; see lobj_capsule. */
static inline lobj_shape lobj_shape_capsule(real radius, real half_height)
{
    lobj_shape s = lobj_shape_none();
    s.type = LOBJ_SHAPE_CAPSULE;
    s.capsule.radius = radius;
    s.capsule.half_height = half_height;
    return s;
}

/** Cylinder along local Y; see lobj_cylinder. */
static inline lobj_shape lobj_shape_cylinder(real radius, real half_height)
{
    lobj_shape s = lobj_shape_none();
    s.type = LOBJ_SHAPE_CYLINDER;
    s.cylinder.radius = radius;
    s.cylinder.half_height = half_height;
    return s;
}

/** @} */

/* ------------------------------------------------------------------------ */
/** @name Queries (§6.3)
 *  Pure functions: no context, no allocation, no side effects. Results for a
 *  shape with invalid dimensions (such as a negative radius) are
 *  unspecified.
 *  @{ */

/**
 * @brief Bounding box of s in its own local space.
 * @return The box, or an empty box (lobj_aabb_empty()) for LOBJ_SHAPE_NONE
 *         or an unknown type.
 */
lobj_aabb lobj_shape_local_aabb(const lobj_shape *s);

/**
 * @brief Bounding box of s after placing it with t.
 *
 * Tighter than transforming the local box for shapes whose extent depends
 * on the rotation (spheres, capsules, cylinders, hulls, meshes).
 *
 * @param s Shape.
 * @param t Placement; its rotation must be a unit quaternion.
 * @return The box, or an empty box for LOBJ_SHAPE_NONE or an unknown type.
 */
lobj_aabb lobj_shape_world_aabb(const lobj_shape *s, const lobj_transform *t);

/**
 * @brief Volume of s in cubic meters.
 * @return The volume, or 0 for LOBJ_SHAPE_NONE or an unknown type.
 */
real      lobj_shape_volume(const lobj_shape *s);

/**
 * @brief Support point: a point of s that is furthest in direction dir.
 *
 * The building block for GJK/EPA collision detection in the engine.
 *
 * @param s   Shape.
 * @param dir Direction in local space; need not be unit length. If it is
 *            zero, some point on the surface of s is returned.
 * @return The support point in local space, or the zero vector for
 *         LOBJ_SHAPE_NONE or an unknown type.
 */
lobj_vec3 lobj_shape_support(const lobj_shape *s, lobj_vec3 dir);

/** @} */

/* ------------------------------------------------------------------------ */
/** @name Reference counting (§9.2)
 *  For fixed-size shapes ref is a plain copy and unref only empties the
 *  shape, so every shape can be handled the same way.
 *  @{ */

/**
 * @brief Takes a new reference to s (+1).
 *
 * @param lobj Context that created s. Debug builds assert that it matches.
 * @param s    Shape to reference; may be borrowed.
 * @return An owned copy that must later be passed to lobj_shape_unref().
 */
lobj_shape lobj_shape_ref(lobj_ctx *lobj, const lobj_shape *s);

/**
 * @brief Releases an owned reference (-1) and sets *s to LOBJ_SHAPE_NONE.
 *
 * Frees the heap data when the last reference is released. Unref'ing an
 * empty shape does nothing.
 *
 * @param lobj     Context that created s.
 * @param s        Owned shape to release.
 * @param[out] err Always written. Must not be NULL.
 *                 - LOBJ_OK on success.
 *                 - LOBJ_ERR_INVALID_ARG if s was created with a different
 *                   context; *s is then left unchanged.
 */
void       lobj_shape_unref(lobj_ctx *lobj, lobj_shape *s, lobj_result *err);

/** @} */

/** @} */ /* end of group lobj_shape */

#ifdef __cplusplus
}
#endif

#endif /* LOBJ_SHAPE_H */
