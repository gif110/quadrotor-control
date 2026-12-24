cmake_minimum_required(VERSION 3.10)
project(quadrotor_control LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

add_compile_options(-Wall -Wextra)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)

# 主线工程
add_executable(eigen_check src/eigen_check.cpp)
target_link_libraries(eigen_check PRIVATE Eigen3::Eigen)

# 第 1 周 Day 1：手写 Vec3
add_executable(test_vec3 exercises/week1/day1_vec3/test_vec3.cpp)
add_executable(vec3_demo exercises/week1/day1_vec3/demo.cpp)

# 第 1 周 Day 2：旋转矩阵、Eigen 与四旋翼动力分配
add_executable(rot_demo exercises/week1/day2/rot_demo.cpp)
add_executable(eigen_demo exercises/week1/day2/eigen_demo.cpp)
target_link_libraries(eigen_demo PRIVATE Eigen3::Eigen)
add_executable(quad_mix exercises/week1/day2/quad_mix.cpp)
