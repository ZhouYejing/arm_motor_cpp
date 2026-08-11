cmake_minimum_required(VERSION 3.16)
project(arm_motor_package_consumer LANGUAGES CXX)

# 该最小工程不读取源码树，只验证 install() 导出的 CMake package 能被下游项目使用。
find_package(arm_motor CONFIG REQUIRED)
add_executable(package_consumer main.cpp)
target_link_libraries(package_consumer PRIVATE arm_motor::arm_motor)
