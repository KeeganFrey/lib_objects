/* Tests for lobj_init / lobj_shutdown (design note §4). */
#include "lib_objects/lobj_ctx.h"
#include "test_check.h"

#include <stdlib.h>
#include <string.h>

/* An allocator that counts calls, records the user pointer it was given and
 * can be told to fail. */
typedef struct {
    int alloc_calls;
    int free_calls;
    int fail_alloc;
    void *last_alloc;
    void *last_free;
    void *alloc_user_seen;
    void *free_user_seen;
} counting_state;

static void *counting_alloc(size_t size, void *user)
{
    counting_state *s = user;
    s->alloc_calls++;
    s->alloc_user_seen = user;
    if (s->fail_alloc)
        return NULL;
    s->last_alloc = malloc(size);
    return s->last_alloc;
}

static void counting_free(void *ptr, void *user)
{
    counting_state *s = user;
    s->free_calls++;
    s->free_user_seen = user;
    s->last_free = ptr;
    free(ptr);
}

/* Never expected to be called: used to detect an allocator that was not
 * copied at init. */
static int wrong_calls = 0;
static void *wrong_alloc(size_t size, void *user)
{
    (void)size; (void)user;
    wrong_calls++;
    return NULL;
}
static void wrong_free(void *ptr, void *user)
{
    (void)ptr; (void)user;
    wrong_calls++;
}

/* Any value that is not LOBJ_OK, to prove *err is always written. */
#define ERR_GARBAGE ((lobj_result)0x7f)

static void init_null_desc_uses_defaults(void)
{
    lobj_result err = ERR_GARBAGE;
    lobj_ctx *lobj = lobj_init(NULL, &err);
    CHECK(lobj != NULL);
    CHECK(err == LOBJ_OK);
    lobj_shutdown(lobj);
}

static void init_desc_without_allocator_uses_defaults(void)
{
    lobj_desc desc;
    memset(&desc, 0, sizeof desc);
    lobj_result err = ERR_GARBAGE;
    lobj_ctx *lobj = lobj_init(&desc, &err);
    CHECK(lobj != NULL);
    CHECK(err == LOBJ_OK);
    lobj_shutdown(lobj);
}

static void custom_allocator_allocates_and_frees_context(void)
{
    counting_state s = {0};
    lobj_allocator a = { counting_alloc, counting_free, &s };
    lobj_desc desc = { &a };
    lobj_result err = ERR_GARBAGE;

    lobj_ctx *lobj = lobj_init(&desc, &err);
    CHECK(lobj != NULL);
    CHECK(err == LOBJ_OK);
    CHECK(s.alloc_calls == 1);
    CHECK(s.free_calls == 0);
    CHECK(s.alloc_user_seen == &s);
    CHECK((void *)lobj == s.last_alloc);

    lobj_shutdown(lobj);
    CHECK(s.alloc_calls == 1);
    CHECK(s.free_calls == 1);
    CHECK(s.free_user_seen == &s);
    CHECK(s.last_free == s.last_alloc);
}

static void allocator_is_copied_at_init(void)
{
    counting_state s = {0};
    lobj_allocator a = { counting_alloc, counting_free, &s };
    lobj_desc desc = { &a };
    lobj_result err;

    lobj_ctx *lobj = lobj_init(&desc, &err);
    CHECK(err == LOBJ_OK);

    /* Changing the caller's struct after init must not affect the context. */
    a.alloc = wrong_alloc;
    a.free = wrong_free;
    a.user = NULL;
    wrong_calls = 0;

    lobj_shutdown(lobj);
    CHECK(wrong_calls == 0);
    CHECK(s.free_calls == 1);
}

static void allocation_failure_returns_out_of_memory(void)
{
    counting_state s = {0};
    s.fail_alloc = 1;
    lobj_allocator a = { counting_alloc, counting_free, &s };
    lobj_desc desc = { &a };
    lobj_result err = ERR_GARBAGE;

    lobj_ctx *lobj = lobj_init(&desc, &err);
    CHECK(lobj == NULL);
    CHECK(err == LOBJ_ERR_OUT_OF_MEMORY);
    CHECK(s.alloc_calls == 1);
    CHECK(s.free_calls == 0);
}

static void allocator_missing_alloc_is_invalid(void)
{
    counting_state s = {0};
    lobj_allocator a = { NULL, counting_free, &s };
    lobj_desc desc = { &a };
    lobj_result err = ERR_GARBAGE;

    CHECK(lobj_init(&desc, &err) == NULL);
    CHECK(err == LOBJ_ERR_INVALID_ARG);
    CHECK(s.free_calls == 0);
}

static void allocator_missing_free_is_invalid(void)
{
    counting_state s = {0};
    lobj_allocator a = { counting_alloc, NULL, &s };
    lobj_desc desc = { &a };
    lobj_result err = ERR_GARBAGE;

    CHECK(lobj_init(&desc, &err) == NULL);
    CHECK(err == LOBJ_ERR_INVALID_ARG);
    /* Rejected before anything is allocated, so nothing leaks. */
    CHECK(s.alloc_calls == 0);
}

static void null_user_pointer_is_allowed(void)
{
    /* user is opaque to the library; NULL is a valid value. */
    lobj_allocator a = { wrong_alloc, wrong_free, NULL };
    lobj_desc desc = { &a };
    lobj_result err = ERR_GARBAGE;
    wrong_calls = 0;

    /* wrong_alloc returns NULL, so this is an allocation failure, not an
     * invalid argument. */
    CHECK(lobj_init(&desc, &err) == NULL);
    CHECK(err == LOBJ_ERR_OUT_OF_MEMORY);
    CHECK(wrong_calls == 1);
}

static void multiple_contexts_are_independent(void)
{
    counting_state s1 = {0}, s2 = {0};
    lobj_allocator a1 = { counting_alloc, counting_free, &s1 };
    lobj_allocator a2 = { counting_alloc, counting_free, &s2 };
    lobj_desc d1 = { &a1 }, d2 = { &a2 };
    lobj_result err1, err2, err3;

    lobj_ctx *c1 = lobj_init(&d1, &err1);
    lobj_ctx *c2 = lobj_init(&d2, &err2);
    lobj_ctx *c3 = lobj_init(NULL, &err3);
    CHECK(c1 && c2 && c3);
    CHECK(err1 == LOBJ_OK && err2 == LOBJ_OK && err3 == LOBJ_OK);
    CHECK(c1 != c2 && c1 != c3 && c2 != c3);

    /* Shut down out of creation order; each frees through its own allocator. */
    lobj_shutdown(c2);
    CHECK(s1.free_calls == 0);
    CHECK(s2.free_calls == 1);
    lobj_shutdown(c3);
    lobj_shutdown(c1);
    CHECK(s1.free_calls == 1);
    CHECK(s2.free_calls == 1);
}

static void shutdown_null_is_noop(void)
{
    lobj_shutdown(NULL);
    CHECK(1); /* reaching here is the test */
}

static void repeated_init_shutdown(void)
{
    counting_state s = {0};
    lobj_allocator a = { counting_alloc, counting_free, &s };
    lobj_desc desc = { &a };

    for (int i = 0; i < 100; i++) {
        lobj_result err;
        lobj_ctx *lobj = lobj_init(&desc, &err);
        CHECK(lobj != NULL);
        lobj_shutdown(lobj);
    }
    CHECK(s.alloc_calls == 100);
    CHECK(s.free_calls == 100);
}

int main(void)
{
    RUN(init_null_desc_uses_defaults);
    RUN(init_desc_without_allocator_uses_defaults);
    RUN(custom_allocator_allocates_and_frees_context);
    RUN(allocator_is_copied_at_init);
    RUN(allocation_failure_returns_out_of_memory);
    RUN(allocator_missing_alloc_is_invalid);
    RUN(allocator_missing_free_is_invalid);
    RUN(null_user_pointer_is_allowed);
    RUN(multiple_contexts_are_independent);
    RUN(shutdown_null_is_noop);
    RUN(repeated_init_shutdown);
    return TEST_EXIT_CODE();
}
