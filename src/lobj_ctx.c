#include "lobj_internal.h"

#include <assert.h>
#include <stdlib.h>

static void *default_alloc(size_t size, void *user)
{
    (void)user;
    return malloc(size);
}

static void default_free(void *ptr, void *user)
{
    (void)user;
    free(ptr);
}

static const lobj_allocator default_allocator = {
    default_alloc, default_free, NULL
};

lobj_ctx *lobj_init(const lobj_desc *desc, lobj_result *err)
{
    assert(err != NULL);

    lobj_allocator allocator = default_allocator;
    if (desc && desc->allocator) {
        if (!desc->allocator->alloc || !desc->allocator->free) {
            *err = LOBJ_ERR_INVALID_ARG;
            return NULL;
        }
        allocator = *desc->allocator;
    }

    /* The context itself comes from the chosen allocator, so a program with
     * its own allocator never sees a hidden malloc. */
    lobj_ctx *lobj = allocator.alloc(sizeof *lobj, allocator.user);
    if (!lobj) {
        *err = LOBJ_ERR_OUT_OF_MEMORY;
        return NULL;
    }

    lobj->allocator = allocator;
#ifndef NDEBUG
    atomic_init(&lobj->live_objects, 0);
#endif

    *err = LOBJ_OK;
    return lobj;
}

void lobj_shutdown(lobj_ctx *lobj)
{
    if (!lobj)
        return;

#ifndef NDEBUG
    /* An object created with this context was never released. */
    assert(atomic_load(&lobj->live_objects) == 0);
#endif

    /* Copy first: the allocator lives inside the block being freed. */
    lobj_allocator allocator = lobj->allocator;
    allocator.free(lobj, allocator.user);
}
