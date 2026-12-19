/**
 * @file lobj_material.h
 * @brief Physical and render materials (design note §7).
 *
 * Plain data. There is no helper for combining the materials of two
 * touching objects (D12); that is up to the physics engine.
 */
#ifndef LOBJ_MATERIAL_H
#define LOBJ_MATERIAL_H

#include "lib_objects/lobj_math.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @defgroup lobj_material Materials
 * @brief Surface and bulk properties, and render characteristics.
 * @{
 */

/** Surface and bulk properties of a physical material. */
typedef struct {
    real density;          /**< kg/m^3; finite and > 0. */
    real static_friction;  /**< Coefficient, finite and >= 0. */
    real dynamic_friction; /**< Coefficient, finite and >= 0. */
    real restitution;      /**< 0 = no bounce, 1 = perfectly elastic. */
} lobj_material;

/**
 * @brief How a shape is drawn. `color` is used when `texture` is NULL.
 *
 * **The texture handle belongs to the renderer.** This library never reads,
 * copies, frees or compares what `texture` points at; it only stores the
 * pointer. The renderer defines the handle type, creates and destroys it,
 * and decides how it combines with `color`. Whoever creates the texture
 * must keep it alive for as long as any lobj_render_material that points at
 * it may be drawn, and must not destroy it while the renderer may still be
 * using it. A material is a plain value: copying it copies the pointer, not
 * the texture.
 */
typedef struct {
    lobj_vec4 color;   /**< Linear RGBA, each in [0, 1]. */
    void     *texture; /**< Renderer-defined texture handle, or NULL. Not
                            owned or interpreted by this library; see
                            above. */
} lobj_render_material;

/** Material from its four properties. Not checked; see lobj_material_is_valid(). */
static inline lobj_material lobj_material_make(real density, real static_friction,
                                               real dynamic_friction,
                                               real restitution)
{
    lobj_material m;
    m.density = density;
    m.static_friction = static_friction;
    m.dynamic_friction = dynamic_friction;
    m.restitution = restitution;
    return m;
}

/**
 * @brief True if every property of m is in range.
 *
 * Density finite and > 0, both friction coefficients finite and >= 0, and
 * restitution in [0, 1]. NaN fails every check.
 */
static inline bool lobj_material_is_valid(const lobj_material *m)
{
    return m->density > 0 && lobj_real_is_finite(m->density) &&
           m->static_friction >= 0 && lobj_real_is_finite(m->static_friction) &&
           m->dynamic_friction >= 0 && lobj_real_is_finite(m->dynamic_friction) &&
           m->restitution >= 0 && m->restitution <= 1;
}

/** Render material with a plain color and no texture. */
static inline lobj_render_material lobj_render_material_color(lobj_vec4 color)
{
    lobj_render_material r;
    r.color = color;
    r.texture = NULL;
    return r;
}

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* LOBJ_MATERIAL_H */
