/* Private to the library: the context layout and allocation helpers. */
#ifndef LOBJ_INTERNAL_H
#define LOBJ_INTERNAL_H

#include "lib_objects/lobj_ctx.h"

#ifndef NDEBUG
#include <stdatomic.h>
#endif

struct lobj_ctx {
    /* Copy of the user allocator, or the malloc/free default. Never changes
     * after lobj_init (§4.4 rule 5), so it is read without locks. */
    lobj_allocator allocator;
#ifndef NDEBUG
    /* Live heap objects created with this context; must be 0 at shutdown. */
    atomic_size_t live_objects;
#endif
};

static inline void *lobj__alloc(lobj_ctx *lobj, size_t size)
{
    return lobj->allocator.alloc(size, lobj->allocator.user);
}

static inline void lobj__free(lobj_ctx *lobj, void *ptr)
{
    if (ptr)
        lobj->allocator.free(ptr, lobj->allocator.user);
}

/* Call when a heap object (hull, mesh, compound) is created / finally freed. */
static inline void lobj__object_created(lobj_ctx *lobj)
{
#ifndef NDEBUG
    atomic_fetch_add_explicit(&lobj->live_objects, 1, memory_order_relaxed);
#else
    (void)lobj;
#endif
}

static inline void lobj__object_destroyed(lobj_ctx *lobj)
{
#ifndef NDEBUG
    atomic_fetch_sub_explicit(&lobj->live_objects, 1, memory_order_relaxed);
#else
    (void)lobj;
#endif
}

#endif /* LOBJ_INTERNAL_H */
