function(lobj_add_test name)
    add_executable(${name} ${name}.c)
    target_link_libraries(${name} PRIVATE lib_objects)
    lobj_set_warnings(${name})
    add_test(NAME ${name} COMMAND ${name})
endfunction()

lobj_add_test(test_ctx)
lobj_add_test(test_math)
lobj_add_test(test_shape)
lobj_add_test(test_mass)
lobj_add_test(test_material)
lobj_add_test(test_hull)

# The public headers have extern "C" guards, so check they compile as C++.
# Skipped (with a message) when no C++ compiler is available.
include(CheckLanguage)
check_language(CXX)
if(CMAKE_CXX_COMPILER)
    enable_language(CXX)
    add_executable(test_math_cpp test_math_cpp.cpp)
    set_target_properties(test_math_cpp PROPERTIES
        CXX_STANDARD 11 CXX_STANDARD_REQUIRED ON CXX_EXTENSIONS OFF)
    target_link_libraries(test_math_cpp PRIVATE lib_objects)
    lobj_set_warnings(test_math_cpp)
    add_test(NAME test_math_cpp COMMAND test_math_cpp)
else()
    message(STATUS "lib_objects: no C++ compiler, skipping test_math_cpp")
endif()
