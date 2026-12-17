/* Library context, results and allocator (design note §3, §4, §9.1). */
#ifndef LOBJ_CTX_H
#define LOBJ_CTX_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Every function that can fail always writes *err, including LOBJ_OK on
 * success. err must not be NULL. */
typedef enum {
    LOBJ_OK = 0,
    LOBJ_ERR_OUT_OF_MEMORY,
    LOBJ_ERR_INVALID_ARG
} lobj_result;

/* User allocator. Both function pointers must be non-NULL. alloc must return
 * memory suitably aligned for any object (like malloc), or NULL on failure.
 * The allocator must be thread-safe if the context is shared across threads
 * (§4.5). */
typedef struct lobj_allocator {
    void *(*alloc)(size_t size, void *user);
    void  (*free)(void *ptr, void *user);
    void  *user;
} lobj_allocator;

/* Opaque: contents live in the .c file. Both `lobj_ctx *` and
 * `struct lobj_ctx *` may be used. */
typedef struct lobj_ctx lobj_ctx;

typedef struct {
    /* NULL = default malloc/free. Copied into the context at init. */
    const lobj_allocator *allocator;
    /* Future: log callback, tolerances, debug flags, ... */
} lobj_desc;

/* Creates a context. desc may be NULL to use all defaults.
 * Returns NULL on failure:
 *   LOBJ_ERR_INVALID_ARG   desc->allocator has a NULL alloc or free
 *   LOBJ_ERR_OUT_OF_MEMORY the allocator could not allocate the context */
lobj_ctx *lobj_init(const lobj_desc *desc, lobj_result *err);

/* Frees the context. Every object created with it must already be released
 * (checked in debug builds). Passing NULL does nothing. */
void      lobj_shutdown(lobj_ctx *lobj);

#ifdef __cplusplus
}
#endif

#endif /* LOBJ_CTX_H */
