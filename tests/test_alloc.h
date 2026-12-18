/* A test allocator that counts live blocks and can be told to fail, for
 * checking that heap shapes free everything and handle out-of-memory. */
#ifndef TEST_ALLOC_H
#define TEST_ALLOC_H

#include "lib_objects/lobj_ctx.h"

#include <stdlib.h>

typedef struct {
    long allocs;     /* successful allocations so far */
    long frees;
    long fail_after; /* fail every allocation once `allocs` reaches this;
                        -1 never fails */
} test_alloc_state;

static void *test_alloc_fn(size_t size, void *user)
{
    test_alloc_state *s = (test_alloc_state *)user;
    if (s->fail_after >= 0 && s->allocs >= s->fail_after)
        return NULL;
    void *p = malloc(size);
    if (p)
        s->allocs++;
    return p;
}

static void test_free_fn(void *ptr, void *user)
{
    test_alloc_state *s = (test_alloc_state *)user;
    s->frees++;
    free(ptr);
}

/* A context whose allocator updates *s. The context itself counts as one
 * allocation, made before fail_after is applied. */
static lobj_ctx *test_ctx(test_alloc_state *s)
{
    static lobj_allocator a; /* copied by lobj_init */
    a.alloc = test_alloc_fn;
    a.free = test_free_fn;
    a.user = s;
    long fail_after = s->fail_after;
    s->allocs = s->frees = 0;
    s->fail_after = -1;
    lobj_desc desc = { &a };
    lobj_result err;
    lobj_ctx *lobj = lobj_init(&desc, &err);
    s->fail_after = fail_after < 0 ? -1 : fail_after + 1;
    return lobj;
}

/* Blocks allocated through *s and not yet freed. */
static long test_live_blocks(const test_alloc_state *s)
{
    return s->allocs - s->frees;
}

#endif /* TEST_ALLOC_H */
