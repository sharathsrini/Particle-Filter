cmake_minimum_required(VERSION 3.16)
project(locate CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)
find_package(Threads REQUIRED)

add_library(locate locate/src/geometry.cpp locate/src/noise.cpp locate/src/cloud.cpp locate/src/single.cpp
                   locate/src/yard.cpp locate/src/round.cpp)
target_include_directories(locate PUBLIC locate/include)
set_target_properties(locate PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(bench examples/bench.cpp)
target_link_libraries(bench locate Threads::Threads)
add_executable(trace examples/trace.cpp)
target_link_libraries(trace locate)
add_library(bridge SHARED tests/bridge.cpp)       # lets the Python tests call the library
target_link_libraries(bridge locate)
