/* Tests for lobj_version.h (design note §10): the macros agree with each
 * other and with the version CMake read for project(). The numeric checks
 * are done with #if, the way a consumer uses them, so a failure stops the
 * build. */
#include "lib_objects/lobj_version.h"
#include "test_check.h"

#include <stdio.h>
#include <string.h>

#ifndef LOBJ_TEST_PROJECT_VERSION
#error "tests/CMakeLists.txt must define LOBJ_TEST_PROJECT_VERSION"
#endif

#if LOBJ_VERSION != \
    LOBJ_VERSION_MAJOR * 10000 + LOBJ_VERSION_MINOR * 100 + LOBJ_VERSION_PATCH
#error "LOBJ_VERSION does not match its parts"
#endif

#if LOBJ_VERSION_MINOR >= 100 || LOBJ_VERSION_PATCH >= 100
#error "minor and patch must stay below 100 for LOBJ_MAKE_VERSION to order"
#endif

#if LOBJ_MAKE_VERSION(0, 10, 0) <= LOBJ_MAKE_VERSION(0, 9, 99) || \
    LOBJ_MAKE_VERSION(1, 0, 0) <= LOBJ_MAKE_VERSION(0, 99, 99)
#error "LOBJ_MAKE_VERSION does not order versions"
#endif

static void string_matches_parts(void)
{
    char buf[32];
    snprintf(buf, sizeof buf, "%d.%d.%d", LOBJ_VERSION_MAJOR, LOBJ_VERSION_MINOR,
             LOBJ_VERSION_PATCH);
    CHECK(strcmp(buf, LOBJ_VERSION_STRING) == 0);
}

static void matches_cmake(void)
{
    CHECK(strcmp(LOBJ_VERSION_STRING, LOBJ_TEST_PROJECT_VERSION) == 0);
}

int main(void)
{
    RUN(string_matches_parts);
    RUN(matches_cmake);
    return TEST_EXIT_CODE();
}
