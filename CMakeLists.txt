cmake_minimum_required(VERSION 3.10)
project(quadrotor_control LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)

add_executable(eigen_check src/eigen_check.cpp)
target_link_libraries(eigen_check PRIVATE Eigen3::Eigen)
