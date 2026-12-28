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

# 第 1 周 Day 3：三区动力学 1D 教学模型
add_executable(three_zone_1d exercises/week1/day3/three_zone_1d.cpp)

# 第 1 周 Day 4：三区动力学、增益调度、定深 PID、横滚 PD 与倾斜推力
add_executable(day4_three_zone_1d exercises/week1/day4/three_zone_1d.cpp)
add_executable(three_zone_gain_schedule exercises/week1/day4/three_zone_gain_schedule.cpp)
add_executable(three_zone_skeleton exercises/week1/day4/three_zone_skeleton.cpp)
add_executable(depth_pid exercises/week1/day4/depth_pid.cpp)
add_executable(roll_pd exercises/week1/day4/roll_pd.cpp)
add_executable(tilt_thrust exercises/week1/day4/tilt_thrust.cpp)
target_link_libraries(tilt_thrust PRIVATE Eigen3::Eigen)
