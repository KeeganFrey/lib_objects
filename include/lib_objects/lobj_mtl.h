/**
 * @file lobj_mtl.h
 * @brief Material libraries from Wavefront MTL files (design note §7.1).
 *
 * An MTL file names the materials that an OBJ file's `usemtl` statements
 * refer to. This module reads the parts a renderer needs to draw a mesh
 * with lobj_render_material: each material's name, its diffuse color and
 * opacity, and the file name of its diffuse texture. Loading the texture
 * image is up to the renderer.
 *
 * Read statements:
 * - `newmtl name` starts a material. The name is the rest of the line,
 *   with surrounding whitespace removed.
 * - `Kd r [g b]`: diffuse color. With one value, g and b equal r. The
 *   `Kd spectral ...` and `Kd xyz ...` forms are skipped, leaving the color
 *   as it was, so they do not fail the file.
 * - `d a` (also `d -halo a`): opacity, 1 = opaque.
 * - `Tr t`: transparency, the opposite of `d` (opacity = 1 - t). Whichever
 *   of `d` and `Tr` comes last wins.
 * - `map_Kd [options] file`: diffuse texture. Options (such as `-s 1 1 1`
 *   or `-clamp on`) are skipped; the file name is the rest of the line, so
 *   it may contain spaces.
 *
 * Every other statement (Ka, Ks, Ns, illum, other maps, ...) is accepted
 * and ignored. Numbers are parsed without the C locale.
 */
#ifndef LOBJ_MTL_H
#define LOBJ_MTL_H

#include <stddef.h>

#include "lib_objects/lobj_ctx.h"
#include "lib_objects/lobj_material.h"
#include "lib_objects/lobj_math.h"
#include "lib_objects/lobj_result.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @defgroup lobj_mtl MTL material libraries
 * @brief Named render materials read from MTL text.
 * @{
 */

/** One material of an MTL file. All strings belong to the library. */
typedef struct lobj_mtl_material {
    const char *name;        /**< From `newmtl`; never NULL, may be empty. */
    lobj_vec4   color;       /**< Diffuse RGB from `Kd` and opacity from
                                  `d`/`Tr` in alpha. Used as given, as
                                  linear values like lobj_render_material.
                                  Defaults to (1, 1, 1, 1), so a material
                                  with only a texture shows the texture
                                  unchanged. */
    const char *diffuse_map; /**< File name from `map_Kd` as written, which
                                  is normally relative to the MTL file, or
                                  NULL if there is none. */
} lobj_mtl_material;

/**
 * @brief A material library (opaque, heap-owned, immutable).
 *
 * Created by lobj_mtl_parse(), lobj_mtl_load() or
 * lobj_mesh_load_obj_with_mtl(), and freed with lobj_mtl_destroy(). It is
 * not a shape and is not reference counted. Immutable, so it may be read
 * from any number of threads at once.
 */
typedef struct lobj_mtl lobj_mtl;

/**
 * @brief Parses MTL text into a material library.
 *
 * Text with no `newmtl` statement gives a library with no materials.
 *
 * @param lobj     Context; its allocator is used for the library and for
 *                 temporary memory.
 * @param text     MTL text; need not be NUL-terminated. May be NULL only if
 *                 length is 0.
 * @param length   Length of text in bytes.
 * @param[out] out The new library, owned by the caller. Set to NULL on
 *                 failure.
 * @param[out] err Always written. Must not be NULL.
 *                 - LOBJ_OK on success.
 *                 - LOBJ_ERR_PARSE if `newmtl` has no name, a `Kd` (other
 *                   than the spectral and xyz forms), `d` or `Tr` value is
 *                   missing or not a finite number, `map_Kd`
 *                   has no file name, or one of those statements comes
 *                   before the first `newmtl`.
 *                 - LOBJ_ERR_INVALID_ARG if text is NULL with a non-zero
 *                   length.
 *                 - LOBJ_ERR_OUT_OF_MEMORY if the allocator failed.
 */
void lobj_mtl_parse(lobj_ctx *lobj, const char *text, size_t length, lobj_mtl **out,
                    lobj_result *err);

/**
 * @brief Loads an MTL file into a material library.
 *
 * Reads the whole file, then behaves like lobj_mtl_parse().
 *
 * @param lobj     Context.
 * @param path     File name, passed to fopen().
 * @param[out] out The new library. Set to NULL on failure.
 * @param[out] err Always written. Must not be NULL. As for
 *                 lobj_mtl_parse(), plus LOBJ_ERR_IO if the file cannot be
 *                 opened or read, and LOBJ_ERR_INVALID_ARG if path is NULL.
 */
void lobj_mtl_load(lobj_ctx *lobj, const char *path, lobj_mtl **out, lobj_result *err);

/**
 * @brief Frees a material library. NULL does nothing.
 * @param lobj Context that created mtl. Debug builds assert that it matches.
 * @param mtl  Library to free; its strings become invalid.
 */
void lobj_mtl_destroy(lobj_ctx *lobj, lobj_mtl *mtl);

/** Number of materials, in the order they appear in the text. */
size_t lobj_mtl_count(const lobj_mtl *mtl);

/** The materials; lobj_mtl_count() of them. */
const lobj_mtl_material *lobj_mtl_materials(const lobj_mtl *mtl);

/**
 * @brief The first material with the given name, or NULL.
 *
 * Names are compared exactly (case-sensitive). If a name appears more than
 * once, the first definition is returned.
 */
const lobj_mtl_material *lobj_mtl_find(const lobj_mtl *mtl, const char *name);

/**
 * @brief Render material with the color of m and no texture.
 *
 * The texture is left NULL because only the renderer can load
 * `m->diffuse_map` and create a texture handle (see lobj_render_material).
 */
static inline lobj_render_material lobj_mtl_render_material(const lobj_mtl_material *m)
{
    return lobj_render_material_color(m->color);
}

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* LOBJ_MTL_H */
