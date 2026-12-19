cmake_minimum_required(VERSION 3.20)

# The version is written once, in lobj_version.h; read it from there, and
# re-run CMake whenever that header changes so PROJECT_VERSION never goes
# stale.
set(lobj_version_header "${CMAKE_CURRENT_SOURCE_DIR}/include/lib_objects/lobj_version.h")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${lobj_version_header}")
file(STRINGS "${lobj_version_header}"
     lobj_version_lines REGEX "^#define LOBJ_VERSION_(MAJOR|MINOR|PATCH) ")
foreach(part MAJOR MINOR PATCH)
    if(NOT lobj_version_lines MATCHES "LOBJ_VERSION_${part} +([0-9]+)")
        message(FATAL_ERROR "Could not read LOBJ_VERSION_${part} from lobj_version.h")
    endif()
    set(lobj_version_${part} ${CMAKE_MATCH_1})
endforeach()

project(lib_objects
    VERSION ${lobj_version_MAJOR}.${lobj_version_MINOR}.${lobj_version_PATCH}
    LANGUAGES C)

set(CMAKE_C_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

# Programs are .exe on Windows and .x elsewhere (design note §3).
if(NOT WIN32)
    set(CMAKE_EXECUTABLE_SUFFIX ".x")
endif()

# True when this is the project being built, false when another project
# pulls lib_objects in with add_subdirectory() (e.g. as a git submodule).
# Same as PROJECT_IS_TOP_LEVEL, which needs CMake 3.21.
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    set(LOBJ_IS_TOP_LEVEL ON)
else()
    set(LOBJ_IS_TOP_LEVEL OFF)
endif()

option(LOBJ_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)
# Tests are built by default only when lib_objects is the top-level project,
# so a project that includes it does not build and run them too.
option(LOBJ_BUILD_TESTS "Build the lib_objects tests" ${LOBJ_IS_TOP_LEVEL})

add_library(lib_objects
    src/lobj_compound.c
    src/lobj_ctx.c
    src/lobj_hull.c
    src/lobj_mass.c
    src/lobj_mesh.c
    src/lobj_mtl.c
    src/lobj_obj.c
    src/lobj_shape.c
    src/lobj_text.c
)
# Namespaced name for consumers; it also matches what an installed package
# found with find_package() would provide.
add_library(lib_objects::lib_objects ALIAS lib_objects)
target_include_directories(lib_objects
    PUBLIC  ${CMAKE_CURRENT_SOURCE_DIR}/include
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src
)

# lobj_math.h is header-only and calls sqrt/sin/cos, so anything that
# includes it needs libm where it is a separate library (Linux, some BSDs).
find_library(LOBJ_LIBM m)
if(LOBJ_LIBM)
    target_link_libraries(lib_objects PUBLIC ${LOBJ_LIBM})
endif()

# Warning flags for every target in the project (design note §10).
function(lobj_set_warnings target)
    if(MSVC)
        target_compile_options(${target} PRIVATE /W4)
        if(LOBJ_WARNINGS_AS_ERRORS)
            target_compile_options(${target} PRIVATE /WX)
        endif()
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
        if(LOBJ_WARNINGS_AS_ERRORS)
            target_compile_options(${target} PRIVATE -Werror)
        endif()
    endif()
endfunction()

lobj_set_warnings(lib_objects)

# <stdatomic.h> needs this flag on MSVC (design note §4.5).
if(MSVC)
    target_compile_options(lib_objects PRIVATE /experimental:c11atomics)
endif()

# API reference from the Doxygen comments in the public headers. Optional:
# the target only exists when Doxygen is installed, and is not part of ALL.
#   cmake --build <dir> --target lobj_docs   ->   <dir>/docs/html/index.html
find_package(Doxygen QUIET)
if(DOXYGEN_FOUND)
    set(DOXYGEN_PROJECT_NAME "lib_objects")
    set(DOXYGEN_OUTPUT_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/docs)
    set(DOXYGEN_GENERATE_LATEX NO)
    set(DOXYGEN_OPTIMIZE_OUTPUT_FOR_C YES)
    set(DOXYGEN_EXTRACT_STATIC YES)       # every math function is static inline
    # Doxygen wants YES/NO; doxygen_add_docs copies values as-is, so ON/OFF
    # from the option would be invalid.
    if(LOBJ_WARNINGS_AS_ERRORS)
        set(DOXYGEN_WARN_AS_ERROR YES)
    else()
        set(DOXYGEN_WARN_AS_ERROR NO)
    endif()
    set(DOXYGEN_STRIP_FROM_PATH ${CMAKE_CURRENT_SOURCE_DIR}/include)
    set(DOXYGEN_USE_MDFILE_AS_MAINPAGE ${CMAKE_CURRENT_SOURCE_DIR}/docs/math.md)
    doxygen_add_docs(lobj_docs
        ${CMAKE_CURRENT_SOURCE_DIR}/include/lib_objects
        ${CMAKE_CURRENT_SOURCE_DIR}/docs/math.md
        ${CMAKE_CURRENT_SOURCE_DIR}/docs/shapes.md
        COMMENT "Generating API documentation")
endif()

if(LOBJ_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
