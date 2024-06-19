project(robust-inference CXX C)
cmake_minimum_required(VERSION 2.8.3)

set(CMAKE_CXX_STANDARD 17)
find_package(GTSAM REQUIRED)
include_directories(${GTSAM_INCLUDE_DIR})

message(STATUS "================  risam  ======================")

file(GLOB_RECURSE risam_srcs "risam/*/*.cpp" "risam/*/*.h")
add_library(risam ${risam_srcs})
target_link_libraries(risam gtsam)
target_include_directories(risam PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/risam/include")

