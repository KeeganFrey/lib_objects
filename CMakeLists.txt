cmake_minimum_required(VERSION 3.20)
project(lib_objects VERSION 0.1.0 LANGUAGES C)

set(CMAKE_C_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

# Programs are .exe on Windows and .x elsewhere (design note §3).
if(NOT WIN32)
    set(CMAKE_EXECUTABLE_SUFFIX ".x")
endif()

option(LOBJ_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)
option(LOBJ_BUILD_TESTS "Build the lib_objects tests" ON)

add_library(lib_objects
    src/lobj_compound.c
    src/lobj_ctx.c
    src/lobj_hull.c
    src/lobj_mass.c
    src/lobj_mesh.c
    src/lobj_obj.c
    src/lobj_shape.c
)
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
#   cmake --build <dir> --target docs   ->   <dir>/docs/html/index.html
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
    doxygen_add_docs(docs
        ${CMAKE_CURRENT_SOURCE_DIR}/include/lib_objects
        ${CMAKE_CURRENT_SOURCE_DIR}/docs/math.md
        ${CMAKE_CURRENT_SOURCE_DIR}/docs/shapes.md
        COMMENT "Generating API documentation")
endif()

if(LOBJ_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
