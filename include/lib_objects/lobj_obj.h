/**
 * @file lobj_obj.h
 * @brief Loading triangle meshes from Wavefront OBJ files (design note §6.1).
 *
 * Reads `v` (vertex positions), `vt` (texture coordinates), `vn` (normals)
 * and `f` (faces). Faces with more than three vertices are split into a
 * triangle fan, which is correct for convex polygons. Texture coordinates
 * and normals are kept on the mesh with their own per-corner indices (see
 * lobj_mesh_desc), so a position is never duplicated because of them.
 *
 * `usemtl name` gives the faces after it a material slot (see
 * lobj_mesh_desc): each distinct name becomes one slot, in the order the
 * names first appear, and faces before the first `usemtl` have no slot. The
 * name is the rest of the line, trimmed. `mtllib` names the MTL files that
 * define those materials; lobj_mesh_load_obj_with_mtl() reads them.
 *
 * Groups, objects, smoothing groups and any other statement are accepted
 * and ignored. All objects in the file go into one mesh.
 *
 * Numbers are parsed without the C locale, so a program that has called
 * setlocale() still reads `1.5` correctly. Line continuations (a
 * backslash at the end of a line) are not supported.
 */
#ifndef LOBJ_OBJ_H
#define LOBJ_OBJ_H

#include <stddef.h>

#include "lib_objects/lobj_ctx.h"
#include "lib_objects/lobj_mtl.h"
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
 *                   normal that does not exist, a `usemtl` has no name, or
 *                   the text has no faces.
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

/**
 * @brief Loads an OBJ file and the MTL files it names.
 *
 * Loads the mesh like lobj_mesh_load_obj(), then reads every file named by
 * the OBJ's `mtllib` statements into one material library (see
 * lobj_mtl.h). Relative names are relative to the directory of path;
 * absolute ones (such as `/x.mtl` or `C:/x.mtl`) are used as they are. Each `mtllib`
 * line is first tried as one file name, since exporters write names with
 * spaces; if no such file exists and the line has several words, each word
 * is a file, as the OBJ format specifies. Names are opened as written, so
 * an untrusted OBJ file can make this read any MTL file it names (only
 * ever parsed as MTL). Look up a mesh's material slots in it by name:
 *
 * @code
 * for (size_t i = 0; i < lobj_mesh_material_count(mesh.mesh); i++) {
 *     const lobj_mtl_material *m =
 *         lobj_mtl_find(mtl, lobj_mesh_material_name(mesh.mesh, i));
 *     // m is NULL if no MTL file defines that name
 * }
 * @endcode
 *
 * If two files define the same name, the first file listed wins. An OBJ
 * file without `mtllib` gives a library with no materials.
 *
 * @param lobj     Context.
 * @param path     OBJ file name, passed to fopen().
 * @param[out] out The new mesh. Set to LOBJ_SHAPE_NONE on failure.
 * @param[out] mtl The new library, owned by the caller and freed with
 *                 lobj_mtl_destroy(). Set to NULL on failure.
 * @param[out] err Always written. Must not be NULL. As for
 *                 lobj_mesh_load_obj() and lobj_mtl_parse(); LOBJ_ERR_IO
 *                 also when a named MTL file cannot be opened or read.
 *                 Nothing is returned unless both files load.
 */
void lobj_mesh_load_obj_with_mtl(lobj_ctx *lobj, const char *path, lobj_shape *out,
                                 lobj_mtl **mtl, lobj_result *err);

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* LOBJ_OBJ_H */
