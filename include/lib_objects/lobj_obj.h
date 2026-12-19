/**
 * @file lobj_obj.h
 * @brief Loading triangle meshes from Wavefront OBJ files (design note §6.1).
 *
 * Reads `v` (vertex positions), `vt` (texture coordinates), `vn` (normals)
 * and `f` (faces). Faces with more than three vertices are split into a
 * triangle fan, which is correct for convex polygons. Texture coordinates
 * and normals are kept on the mesh with their own per-corner indices (see
 * lobj_mesh_desc), so a position is never duplicated because of them.
 * Groups, objects, smoothing groups and materials are accepted and ignored,
 * as is any other statement. All objects in the file go into one mesh.
 *
 * Numbers are parsed without the C locale, so a program that has called
 * setlocale() still reads `1.5` correctly. Line continuations (a
 * backslash at the end of a line) are not supported.
 */
#ifndef LOBJ_OBJ_H
#define LOBJ_OBJ_H

#include <stddef.h>

#include "lib_objects/lobj_ctx.h"
#include "lib_objects/lobj_result.h"
#include "lib_objects/lobj_shape.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @defgroup lobj_obj OBJ loading
 * @brief Triangle meshes from Wavefront OBJ text.
 * @{
 */

/**
 * @brief Parses OBJ text into a triangle mesh.
 *
 * Vertex indices may be positive (1-based) or negative (relative to the
 * last vertex read so far), in any of the forms `i`, `i/t`, `i//n` and
 * `i/t/n`; texture and normal indices work the same way against the `vt`
 * and `vn` lists. Extra vertex components (such as `w` or vertex colors)
 * are ignored. A `vt` needs at least u; v defaults to 0 and w is ignored.
 * A `vn` needs x, y and z and is kept as given, not normalized.
 *
 * If the file has any `vt` statements the mesh keeps all of them, and a
 * face corner without a texture index gets LOBJ_MESH_NO_INDEX; with none,
 * the mesh has no UVs (lobj_mesh_uvs() is NULL). Normals work the same
 * way.
 *
 * @param lobj     Context; its allocator is used for the mesh and for
 *                 temporary memory.
 * @param text     OBJ text; need not be NUL-terminated. May be NULL only if
 *                 length is 0.
 * @param length   Length of text in bytes.
 * @param[out] out The new mesh (LOBJ_SHAPE_MESH, refcount 1, owned by the
 *                 caller). Set to LOBJ_SHAPE_NONE on failure.
 * @param[out] err Always written. Must not be NULL.
 *                 - LOBJ_OK on success.
 *                 - LOBJ_ERR_PARSE if a `v`, `vt`, `vn` or `f` statement
 *                   is malformed, a coordinate is not a finite `real`, an
 *                   index is 0 or refers to a vertex, texture coordinate or
 *                   normal that does not exist, or the text has no faces.
 *                 - LOBJ_ERR_OUT_OF_MEMORY if the allocator failed.
 */
void lobj_mesh_parse_obj(lobj_ctx *lobj, const char *text, size_t length,
                         lobj_shape *out, lobj_result *err);

/**
 * @brief Loads an OBJ file into a triangle mesh.
 *
 * Reads the whole file, then behaves like lobj_mesh_parse_obj().
 *
 * @param lobj     Context.
 * @param path     File name, passed to fopen().
 * @param[out] out The new mesh. Set to LOBJ_SHAPE_NONE on failure.
 * @param[out] err Always written. Must not be NULL. As for
 *                 lobj_mesh_parse_obj(), plus LOBJ_ERR_IO if the file
 *                 cannot be opened or read, and LOBJ_ERR_INVALID_ARG if
 *                 path is NULL.
 */
void lobj_mesh_load_obj(lobj_ctx *lobj, const char *path, lobj_shape *out,
                        lobj_result *err);

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* LOBJ_OBJ_H */
