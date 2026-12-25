cmake_minimum_required(VERSION 3.20)
project(rd3_native_physics LANGUAGES CXX)

include(CTest)

add_library(rd3_physics STATIC
    physics/differential.cpp
    physics/spring.cpp
    physics/suspension_geometry.cpp
    physics/thermal.cpp
)
target_compile_features(rd3_physics PUBLIC cxx_std_17)
target_include_directories(rd3_physics PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(rd3_physics PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

if(BUILD_TESTING)
    foreach(test_name IN ITEMS differential spring suspension_geometry thermal)
        add_executable(rd3_${test_name}_test tests/${test_name}_test.cpp)
        target_link_libraries(rd3_${test_name}_test PRIVATE rd3_physics)
        # These tests use assert: keep checks active in Release as well.
        if(MSVC)
            target_compile_options(rd3_${test_name}_test PRIVATE /UNDEBUG)
        else()
            target_compile_options(rd3_${test_name}_test PRIVATE -UNDEBUG)
        endif()
        if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
            target_compile_options(rd3_${test_name}_test PRIVATE -Wall -Wextra -Wpedantic -Werror)
        endif()
        add_test(NAME ${test_name} COMMAND rd3_${test_name}_test)
    endforeach()
endif()
