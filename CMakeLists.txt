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
    src/lobj_ctx.c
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

if(LOBJ_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
