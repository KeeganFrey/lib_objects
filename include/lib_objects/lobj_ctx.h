/**
 * @file lobj_ctx.h
 * @brief Library context and allocator (design note §4, §9.1).
 */
#ifndef LOBJ_CTX_H
#define LOBJ_CTX_H

#include <stddef.h>

#include "lib_objects/lobj_result.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @defgroup lobj_ctx Context
 * @brief Library-wide state: created by lobj_init(), freed by lobj_shutdown().
 * @{
 */

/**
 * @brief User allocator.
 *
 * Both function pointers must be non-NULL. The allocator must be thread-safe
 * if the context is shared across threads (§4.5).
 */
typedef struct lobj_allocator {
    /** Returns `size` bytes aligned for any object (like malloc), or NULL. */
    void *(*alloc)(size_t size, void *user);
    /** Frees memory from `alloc`. Never called with NULL. */
    void  (*free)(void *ptr, void *user);
    /** Passed unchanged to `alloc` and `free`; may be NULL. */
    void  *user;
} lobj_allocator;

/**
 * @brief Library context (opaque).
 *
 * Both `lobj_ctx *` and `struct lobj_ctx *` may be used. By convention the
 * variable or parameter holding it is named `lobj`.
 */
typedef struct lobj_ctx lobj_ctx;

/** Settings for lobj_init(). Zero-initialize it to get the defaults. */
typedef struct {
    /** NULL for the default malloc/free. Copied into the context at init,
     *  so the struct it points to need not outlive the call. */
    const lobj_allocator *allocator;
    /* Future: log callback, tolerances, debug flags, ... */
} lobj_desc;

/**
 * @brief Creates a context.
 *
 * The context itself is allocated with the chosen allocator, so a program
 * that supplies its own allocator never sees a hidden malloc.
 *
 * @param desc     Settings, or NULL to use all defaults.
 * @param[out] err Always written. Must not be NULL.
 *                 - LOBJ_OK on success.
 *                 - LOBJ_ERR_INVALID_ARG if `desc->allocator` has a NULL
 *                   `alloc` or `free`.
 *                 - LOBJ_ERR_OUT_OF_MEMORY if the allocator could not
 *                   allocate the context.
 * @return The new context, or NULL on failure.
 */
lobj_ctx *lobj_init(const lobj_desc *desc, lobj_result *err);

/**
 * @brief Frees a context.
 *
 * Every object created with it must already be released; debug builds
 * assert this.
 *
 * @param lobj Context to free. NULL does nothing.
 */
void      lobj_shutdown(lobj_ctx *lobj);

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* LOBJ_CTX_H */
