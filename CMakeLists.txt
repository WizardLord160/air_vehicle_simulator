cmake_minimum_required(VERSION 3.10)
project(sim)

# C++17 standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Eigen3
find_package(Eigen3 REQUIRED NO_MODULE)

# Compile main.cpp into executable
add_executable(sim main.cpp)
target_link_libraries(sim Eigen3::Eigen)