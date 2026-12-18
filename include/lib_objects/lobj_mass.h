/**
 * @file lobj_mass.h
 * @brief Mass properties of shapes (design note §8).
 */
#ifndef LOBJ_MASS_H
#define LOBJ_MASS_H

#include "lib_objects/lobj_math.h"
#include "lib_objects/lobj_result.h"
#include "lib_objects/lobj_shape.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @defgroup lobj_mass Mass properties
 * @brief Mass, center of mass and inertia tensor of a shape.
 * @{
 */

/** Mass properties of a body. All zero for a static / infinite-mass body. */
typedef struct {
    real      mass;           /**< kg. */
    real      inv_mass;       /**< 1 / mass; 0 for static objects. */
    lobj_vec3 center_of_mass; /**< In shape local space. */
    lobj_mat3 inertia;        /**< About the center of mass, local space,
                                   kg m^2. Full 3x3, not diagonalized. */
    lobj_mat3 inv_inertia;    /**< Inverse of `inertia`; 0 for static
                                   objects. */
} lobj_mass_props;

/**
 * @brief Mass properties of a dynamic shape of uniform density.
 *
 * Pure: no context needed.
 *
 * @param s        Shape.
 * @param density  kg/m^3; must be finite and > 0.
 * @param[out] err Always written. Must not be NULL.
 *                 - LOBJ_OK on success.
 *                 - LOBJ_ERR_INVALID_ARG if the density or any dimension is
 *                   invalid, the shape type has no defined mass (none,
 *                   plane, triangle mesh, or a compound containing one), or
 *                   the computed result is not usable: mass not positive
 *                   and finite, or any inverse or inertia entry not finite
 *                   (for example a very small or very large shape with
 *                   `real` = float).
 * @return The mass properties, or lobj_mass_props_static() on failure.
 */
lobj_mass_props lobj_mass_props_from_shape(const lobj_shape *s, real density,
                                           lobj_result *err);

/** Mass properties of a static / infinite-mass object: everything 0. */
lobj_mass_props lobj_mass_props_static(void);

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* LOBJ_MASS_H */
