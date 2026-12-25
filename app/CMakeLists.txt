cmake_minimum_required(VERSION 3.25)
project(rd3_rbfx_app LANGUAGES CXX)

if(NOT DEFINED RBFX_SDK_DIR)
    message(FATAL_ERROR "Set RBFX_SDK_DIR to the installed rbfx SDK")
endif()
find_package(Urho3D CONFIG REQUIRED PATHS "${RBFX_SDK_DIR}/share/Urho3D/CMake" NO_DEFAULT_PATH)

add_executable(rd3-rbfx-app main.cpp)
target_compile_features(rd3-rbfx-app PRIVATE cxx_std_17)
target_include_directories(rd3-rbfx-app PRIVATE "${CMAKE_CURRENT_LIST_DIR}/../include")
target_link_libraries(rd3-rbfx-app PRIVATE Urho3D "${CMAKE_CURRENT_LIST_DIR}/../target/release/librd3_bridge.so")
set_target_properties(rd3-rbfx-app PROPERTIES
    BUILD_RPATH "${RBFX_SDK_DIR}/bin/RelWithDebInfo;${CMAKE_CURRENT_LIST_DIR}/../target/release")
