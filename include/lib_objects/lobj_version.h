/**
 * @file lobj_version.h
 * @brief Library version (design note §10).
 *
 * This header is the one place the version is written: CMakeLists.txt reads
 * it for `project(... VERSION)`. A program that includes lib_objects as a
 * git submodule can check it at compile time, for example
 *
 * @code
 * #if LOBJ_VERSION < LOBJ_MAKE_VERSION(0, 2, 0)
 * #error "lib_objects 0.2.0 or later is needed"
 * #endif
 * @endcode
 *
 * While the major version is 0, the minor version changes whenever the API
 * changes in a way that can break callers, and the patch version for
 * everything else.
 */
#ifndef LOBJ_VERSION_H
#define LOBJ_VERSION_H

#define LOBJ_VERSION_MAJOR 0 /**< Major version. */
#define LOBJ_VERSION_MINOR 2 /**< Minor version. */
#define LOBJ_VERSION_PATCH 1 /**< Patch version. */

/** A version as one comparable number: major * 10000 + minor * 100 + patch. */
#define LOBJ_MAKE_VERSION(major, minor, patch) \
    ((major) * 10000 + (minor) * 100 + (patch))

/** This version as one comparable number; see LOBJ_MAKE_VERSION(). */
#define LOBJ_VERSION \
    LOBJ_MAKE_VERSION(LOBJ_VERSION_MAJOR, LOBJ_VERSION_MINOR, LOBJ_VERSION_PATCH)

/** @cond INTERNAL */
#define LOBJ__STR2(x) #x
#define LOBJ__STR(x) LOBJ__STR2(x)
/** @endcond */

/** This version as a string, such as "0.2.0". */
#define LOBJ_VERSION_STRING                                              \
    LOBJ__STR(LOBJ_VERSION_MAJOR) "." LOBJ__STR(LOBJ_VERSION_MINOR) "." \
    LOBJ__STR(LOBJ_VERSION_PATCH)

#endif /* LOBJ_VERSION_H */
