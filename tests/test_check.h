/* Minimal test helpers. Placeholder until the test framework decision (D18 in
 * docs/design.md) is made; the CHECK/RUN interface is small so tests can be
 * moved to utest.h or greatest without rewriting their bodies.
 *
 * CHECK does not use assert(), so it still runs in Release (NDEBUG) builds. */
#ifndef TEST_CHECK_H
#define TEST_CHECK_H

#include <stdio.h>

static int test_failures = 0;

#define CHECK(cond)                                                        \
    do {                                                                   \
        if (!(cond)) {                                                     \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__,         \
                    __LINE__, #cond);                                      \
            test_failures++;                                               \
        }                                                                  \
    } while (0)

#define RUN(test)                                                          \
    do {                                                                   \
        int before_ = test_failures;                                       \
        test();                                                            \
        printf("%s %s\n", test_failures == before_ ? "PASS" : "FAIL",     \
               #test);                                                     \
    } while (0)

#define TEST_EXIT_CODE() (test_failures == 0 ? 0 : 1)

#endif /* TEST_CHECK_H */
