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

#include <stddef.h>
#include <stdint.h>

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
    LOBJ_SHAPE_PLANE,       /**< lobj_shape::plane. */
    LOBJ_SHAPE_CONVEX_HULL, /**< lobj_shape::hull. */
    LOBJ_SHAPE_MESH,        /**< lobj_shape::mesh. */
    LOBJ_SHAPE_COMPOUND,    /**< lobj_shape::compound. */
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
 * @brief Infinite plane: the half-space behind its boundary (static only).
 *
 * The solid region is every point p with `dot(normal, p) <= offset`; its
 * boundary, the plane itself, is `dot(normal, p) == offset`. The normal
 * points out of the solid, like a hull's face normals, so a ground plane
 * is `normal = (0, 1, 0)`, `offset = 0`.
 *
 * A plane is unbounded, so it is for static geometry only: it has no mass
 * (use lobj_mass_props_static()), cannot be a compound child, and its
 * bounding box and support point are infinite in most directions (see
 * lobj_shape_local_aabb() and lobj_shape_support()).
 */
typedef struct {
    lobj_vec3 normal; /**< Unit outward normal. */
    real      offset; /**< Signed distance of the plane from the origin
                           along normal. */
} lobj_plane;

/**
 * @brief Convex hull of a point set (opaque, heap-owned, refcounted).
 *
 * Created with lobj_convex_hull_create() and read through the
 * lobj_convex_hull_* accessors. Immutable after creation, so it may be read
 * from any number of threads at once (§4.5).
 */
typedef struct lobj_convex_hull lobj_convex_hull;

/**
 * @brief Triangle mesh (opaque, heap-owned, refcounted, static only).
 *
 * Created with lobj_mesh_create(), lobj_mesh_create_from_desc() or loaded
 * from an OBJ file, and read through the lobj_mesh_* accessors. It may also
 * carry texture coordinates and normals for rendering, indexed per
 * triangle corner. Immutable after creation. A mesh need
 * not be closed, so it has no volume or mass: use it for static geometry
 * with lobj_mass_props_static().
 */
typedef struct lobj_mesh lobj_mesh;

/**
 * @brief Compound of child shapes (opaque, heap-owned, refcounted).
 *
 * Created in one call with lobj_compound_create() and immutable afterwards
 * (§9.3). Holds its own reference to each child.
 */
typedef struct lobj_compound lobj_compound;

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
        lobj_plane plane;       /**< Valid when type is LOBJ_SHAPE_PLANE. */
        lobj_convex_hull *hull; /**< Valid when type is LOBJ_SHAPE_CONVEX_HULL. */
        lobj_mesh *mesh;        /**< Valid when type is LOBJ_SHAPE_MESH. */
        lobj_compound *compound; /**< Valid when type is LOBJ_SHAPE_COMPOUND. */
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

/** Plane `dot(normal, p) == offset`, solid behind it; see lobj_plane.
 *  normal should be unit length; it is stored as given. */
static inline lobj_shape lobj_shape_plane(lobj_vec3 normal, real offset)
{
    lobj_shape s = lobj_shape_none();
    s.type = LOBJ_SHAPE_PLANE;
    s.plane.normal = normal;
    s.plane.offset = offset;
    return s;
}

/** Plane through point with the given unit normal, solid behind it. */
static inline lobj_shape lobj_shape_plane_through(lobj_vec3 normal, lobj_vec3 point)
{
    return lobj_shape_plane(normal, lobj_vec3_dot(normal, point));
}

/** @} */

/* ------------------------------------------------------------------------ */
/** @name Convex hulls (§9.2)
 *  @{ */

/**
 * @brief Builds the convex hull of a point set (Quickhull).
 *
 * The hull keeps only the input points that are its corners; points inside
 * it or exactly on its surface are dropped. Whether a point is in front of
 * a face is decided exactly, for any finite input whatever its scale, so
 * the result is convex even for nearly coplanar input, which can give thin
 * sliver triangles. Its
 * surface is stored as triangles, so a flat face of the hull (such as a
 * side of a cube) is split into several triangles. The new shape starts
 * with a reference count of 1, owned by the caller.
 *
 * Volume, center of mass and inertia are computed once here, by splitting
 * the hull into tetrahedra.
 *
 * @param lobj     Context; its allocator is used for the hull and for
 *                 temporary memory.
 * @param points   Array of count points; may be NULL only if count is 0.
 * @param count    Number of points; duplicates are allowed.
 * @param[out] out The new shape. Set to LOBJ_SHAPE_NONE on failure.
 * @param[out] err Always written. Must not be NULL.
 *                 - LOBJ_OK on success.
 *                 - LOBJ_ERR_INVALID_ARG for fewer than 4 points, more than
 *                   INT32_MAX points, a non-finite coordinate, or points
 *                   that are all (nearly) coincident, collinear or coplanar.
 *                 - LOBJ_ERR_OUT_OF_MEMORY if the allocator failed.
 */
void lobj_convex_hull_create(lobj_ctx *lobj, const lobj_vec3 *points,
                             size_t count, lobj_shape *out, lobj_result *err);

/** Number of hull vertices (corners). */
size_t           lobj_convex_hull_vertex_count(const lobj_convex_hull *h);
/** The hull vertices; lobj_convex_hull_vertex_count() of them. */
const lobj_vec3 *lobj_convex_hull_vertices(const lobj_convex_hull *h);
/** Number of triangles on the hull surface. */
size_t           lobj_convex_hull_triangle_count(const lobj_convex_hull *h);
/** Vertex indices, three per triangle, counter-clockwise seen from outside
 *  (so the right-hand normal points out). */
const uint32_t  *lobj_convex_hull_indices(const lobj_convex_hull *h);

/** @} */

/* ------------------------------------------------------------------------ */
/** @name Triangle meshes
 *  @{ */

/**
 * @brief "No attribute" in a mesh's UV or normal index array: that
 * triangle corner has no texture coordinate or no normal.
 */
#define LOBJ_MESH_NO_INDEX UINT32_MAX

/**
 * @brief Everything a triangle mesh is made from, for
 * lobj_mesh_create_from_desc().
 *
 * Positions, texture coordinates (UVs) and normals each have their own
 * array and their own index array, as in an OBJ file. Every index array has
 * one entry per triangle corner (index_count entries), so corner k of the
 * mesh uses position `vertices[indices[k]]`, UV `uvs[uv_indices[k]]` and
 * normal `normals[normal_indices[k]]`. A corner can then have a different
 * UV or normal on each triangle that shares its position, as at a texture
 * seam or a hard edge, without the position being duplicated.
 *
 * UVs and normals are optional and independent of each other. To leave one
 * out, set its count to 0 and both of its pointers to NULL (a
 * zero-initialized desc has neither). An index of LOBJ_MESH_NO_INDEX means
 * that one corner has no UV or normal.
 *
 * Normals are stored as given: they are not normalized, and need not be
 * unit length.
 *
 * **Material slots** are also optional. A mesh can name material_count
 * slots and give each triangle the slot it is drawn with, so one mesh can
 * use several render materials (an OBJ file's `usemtl` groups). The names
 * only identify the slots; what a name means (for example a material in an
 * MTL library, see lobj_mtl_find()) is up to the caller. A triangle with
 * LOBJ_MESH_NO_INDEX has no slot. Like UVs and normals, slots do not affect
 * any query or mass property.
 */
typedef struct {
    const lobj_vec3 *vertices;       /**< vertex_count positions. */
    size_t           vertex_count;   /**< 1 to UINT32_MAX. */
    const uint32_t  *indices;        /**< index_count position indices,
                                          three per triangle,
                                          counter-clockwise seen from the
                                          front. */
    size_t           index_count;    /**< A non-zero multiple of 3. */

    const lobj_vec2 *uvs;            /**< uv_count texture coordinates, or
                                          NULL if uv_count is 0. */
    size_t           uv_count;       /**< 0 to UINT32_MAX - 1. */
    const uint32_t  *uv_indices;     /**< index_count UV indices, each
                                          < uv_count or LOBJ_MESH_NO_INDEX;
                                          NULL if uv_count is 0. */

    const lobj_vec3 *normals;        /**< normal_count normals, or NULL if
                                          normal_count is 0. */
    size_t           normal_count;   /**< 0 to UINT32_MAX - 1. */
    const uint32_t  *normal_indices; /**< index_count normal indices, each
                                          < normal_count or
                                          LOBJ_MESH_NO_INDEX; NULL if
                                          normal_count is 0. */

    const char *const *material_names; /**< material_count NUL-terminated
                                            slot names (each non-NULL, may
                                            be empty), copied into the mesh;
                                            NULL if material_count is 0. */
    size_t           material_count;   /**< 0 to UINT32_MAX - 1. */
    const uint32_t  *material_indices; /**< index_count / 3 slot indices,
                                            one per triangle, each
                                            < material_count or
                                            LOBJ_MESH_NO_INDEX; NULL if
                                            material_count is 0. */
} lobj_mesh_desc;

/**
 * @brief Creates a triangle mesh, with optional UVs, normals and material
 * slots, from copies of the arrays in desc.
 *
 * Degenerate (zero-area) triangles, unused vertices, UVs, normals and
 * material slots are kept as given. The new shape starts with a reference
 * count of 1, owned by the caller. UVs, normals and material slots do not
 * affect any query or mass property: they are kept for whoever draws the
 * mesh.
 *
 * @param lobj     Context; its allocator is used for the mesh.
 * @param desc     The arrays; see lobj_mesh_desc. Must not be NULL.
 * @param[out] out The new shape. Set to LOBJ_SHAPE_NONE on failure.
 * @param[out] err Always written. Must not be NULL.
 *                 - LOBJ_OK on success.
 *                 - LOBJ_ERR_INVALID_ARG if desc is NULL, a required array
 *                   is NULL, a count is out of range, an array is given
 *                   for a count of 0, an index is out of range, a
 *                   material name is NULL, or a position, UV or normal is
 *                   not finite.
 *                 - LOBJ_ERR_OUT_OF_MEMORY if the allocator failed.
 */
void lobj_mesh_create_from_desc(lobj_ctx *lobj, const lobj_mesh_desc *desc,
                                lobj_shape *out, lobj_result *err);

/**
 * @brief Creates a triangle mesh without UVs or normals from copies of the
 * given arrays.
 *
 * Same as lobj_mesh_create_from_desc() with only the position arrays set.
 * Degenerate (zero-area) triangles and unused vertices are kept as given.
 * The new shape starts with a reference count of 1, owned by the caller.
 *
 * @param lobj         Context; its allocator is used for the mesh.
 * @param vertices     Array of vertex_count points.
 * @param vertex_count Number of vertices; 1 to UINT32_MAX.
 * @param indices      Array of index_count vertex indices, three per
 *                     triangle. Counter-clockwise seen from the front.
 * @param index_count  Number of indices; a non-zero multiple of 3.
 * @param[out] out     The new shape. Set to LOBJ_SHAPE_NONE on failure.
 * @param[out] err     Always written. Must not be NULL.
 *                     - LOBJ_OK on success.
 *                     - LOBJ_ERR_INVALID_ARG if an array is NULL, a count is
 *                       out of range, an index is >= vertex_count, or a
 *                       vertex is not finite.
 *                     - LOBJ_ERR_OUT_OF_MEMORY if the allocator failed.
 */
void lobj_mesh_create(lobj_ctx *lobj, const lobj_vec3 *vertices, size_t vertex_count,
                      const uint32_t *indices, size_t index_count, lobj_shape *out,
                      lobj_result *err);

/** Number of vertices. */
size_t           lobj_mesh_vertex_count(const lobj_mesh *m);
/** The vertices; lobj_mesh_vertex_count() of them. */
const lobj_vec3 *lobj_mesh_vertices(const lobj_mesh *m);
/** Number of triangles. */
size_t           lobj_mesh_triangle_count(const lobj_mesh *m);
/** Vertex indices, three per triangle. */
const uint32_t  *lobj_mesh_indices(const lobj_mesh *m);

/** Number of texture coordinates; 0 if the mesh has none. */
size_t           lobj_mesh_uv_count(const lobj_mesh *m);
/** The texture coordinates, or NULL if there are none. */
const lobj_vec2 *lobj_mesh_uvs(const lobj_mesh *m);
/** UV indices, one per triangle corner (3 * lobj_mesh_triangle_count()),
 *  each < lobj_mesh_uv_count() or LOBJ_MESH_NO_INDEX; NULL if the mesh has
 *  no UVs. */
const uint32_t  *lobj_mesh_uv_indices(const lobj_mesh *m);

/** Number of normals; 0 if the mesh has none. */
size_t           lobj_mesh_normal_count(const lobj_mesh *m);
/** The normals, as given (not normalized), or NULL if there are none. */
const lobj_vec3 *lobj_mesh_normals(const lobj_mesh *m);
/** Normal indices, one per triangle corner, each < lobj_mesh_normal_count()
 *  or LOBJ_MESH_NO_INDEX; NULL if the mesh has no normals. */
const uint32_t  *lobj_mesh_normal_indices(const lobj_mesh *m);

/** Number of material slots; 0 if the mesh has none. */
size_t           lobj_mesh_material_count(const lobj_mesh *m);
/** Name of material slot i (< lobj_mesh_material_count()); owned by the
 *  mesh. */
const char      *lobj_mesh_material_name(const lobj_mesh *m, size_t i);
/** Slot of each triangle (lobj_mesh_triangle_count() entries), each
 *  < lobj_mesh_material_count() or LOBJ_MESH_NO_INDEX; NULL if the mesh has
 *  no material slots. */
const uint32_t  *lobj_mesh_material_indices(const lobj_mesh *m);

/** @} */

/* ------------------------------------------------------------------------ */
/** @name Compounds (§9.3)
 *  @{ */

/** A child of a compound and its placement. */
typedef struct {
    lobj_shape     shape; /**< Borrowed: the compound takes its own reference. */
    lobj_transform local; /**< Child placement in the compound's local space. */
} lobj_compound_child;

/**
 * @brief Creates a compound from an array of children.
 *
 * The compound calls lobj_shape_ref() on each child, so it holds its own
 * reference alongside the caller's. The caller keeps its references and
 * releases them as usual, before or after the compound (§9.3). A child may
 * itself be a compound. Each child rotation is normalized when stored.
 *
 * Overlapping children are not merged: the volume and mass of the overlap
 * are counted once for each child.
 *
 * @param lobj      Context; its allocator is used for the compound.
 * @param children  Array of count children.
 * @param count     Number of children; must be > 0.
 * @param[out] out  The new shape (refcount 1, owned by the caller). Set to
 *                  LOBJ_SHAPE_NONE on failure, in which case no child
 *                  reference is taken.
 * @param[out] err  Always written. Must not be NULL.
 *                  - LOBJ_OK on success.
 *                  - LOBJ_ERR_INVALID_ARG if count is 0, children is NULL,
 *                    a child is LOBJ_SHAPE_NONE, a plane or an unknown type,
 *                    a heap-owned child was created with a different
 *                    context, or a child transform is invalid: its position
 *                    must be finite and its rotation a finite, non-zero
 *                    quaternion (a zero-initialized transform is rejected).
 *                  - LOBJ_ERR_OUT_OF_MEMORY if the allocator failed.
 */
void lobj_compound_create(lobj_ctx *lobj, const lobj_compound_child *children,
                          size_t count, lobj_shape *out, lobj_result *err);

/** Number of children. */
size_t                     lobj_compound_child_count(const lobj_compound *c);
/** The children, with normalized rotations; lobj_compound_child_count() of
 *  them. Their shapes are borrowed from the compound. */
const lobj_compound_child *lobj_compound_children(const lobj_compound *c);

/** @} */

/* ------------------------------------------------------------------------ */
/** @name Queries (§6.3)
 *  Pure functions: no context, no allocation, no side effects. Results for a
 *  shape with invalid dimensions (such as a negative radius) are
 *  unspecified.
 *  @{ */

/**
 * @brief Bounding box of s in its own local space.
 *
 * A plane's box is infinite on every side, except when its normal lies
 * exactly along an axis: then the box is bounded on the side the normal
 * points to (for normal (0, 1, 0) and offset d, y runs from -infinity to
 * d).
 *
 * @return The box, or an empty box (lobj_aabb_empty()) for LOBJ_SHAPE_NONE
 *         or an unknown type.
 */
lobj_aabb lobj_shape_local_aabb(const lobj_shape *s);

/**
 * @brief Bounding box of s after placing it with t.
 *
 * Tighter than transforming the local box for shapes whose extent depends
 * on the rotation (spheres, capsules, cylinders, hulls, meshes). A plane is
 * placed first and then boxed as in lobj_shape_local_aabb(), so it has a
 * finite face only if its placed normal lies exactly along an axis.
 *
 * @param s Shape.
 * @param t Placement; its rotation must be a unit quaternion.
 * @return The box, or an empty box for LOBJ_SHAPE_NONE or an unknown type.
 */
lobj_aabb lobj_shape_world_aabb(const lobj_shape *s, const lobj_transform *t);

/**
 * @brief Volume of s in cubic meters.
 * @return The volume, or 0 for a triangle mesh (which need not be closed),
 *         LOBJ_SHAPE_NONE or an unknown type, and +infinity for a plane
 *         (the half-space behind it). For a compound, the sum of its
 *         children's volumes (overlaps are counted more than once).
 */
real      lobj_shape_volume(const lobj_shape *s);

/**
 * @brief Support point: a point of s that is furthest in direction dir.
 *
 * The building block for GJK/EPA collision detection in the engine.
 *
 * A plane is unbounded, so GJK cannot use it and the engine should handle
 * planes on their own. Its support point is still defined: if dir is the
 * plane's normal (within rounding), it is the point of the plane closest to
 * the origin, `offset * normal`. Otherwise the half-space reaches infinitely
 * far along dir (if dir points into the solid) or along dir's component in
 * the plane (if it points out of it), and the result has +/-infinity in
 * every coordinate where that direction is non-zero and the coordinate of
 * `offset * normal` elsewhere.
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
