cmake_minimum_required(VERSION 3.16)
project(SpatioFuse3D VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -Wextra -Wpedantic")

include_directories(${CMAKE_SOURCE_DIR}/include)

add_executable(spatiofuse_demo apps/main.cpp)

enable_testing()
add_executable(spatiofuse_tests tests/test_engine.cpp)
add_test(NAME PhysicsAndMathTests COMMAND spatiofuse_tests)
