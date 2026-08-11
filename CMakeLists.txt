cmake_minimum_required(VERSION 3.16)
project(arm_motor VERSION 0.1.0 LANGUAGES CXX)
find_package(Threads REQUIRED)

option(ARM_MOTOR_BUILD_EXAMPLES "构建电机例程" ON)
option(ARM_MOTOR_BUILD_TESTS "构建测试" ON)

add_library(arm_motor
    src/can_bus.cpp
    src/rmd_motor.cpp
    src/ze300_motor.cpp
)
add_library(arm_motor::arm_motor ALIAS arm_motor)
target_compile_features(arm_motor PUBLIC cxx_std_17)
target_include_directories(arm_motor PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
target_link_libraries(arm_motor PUBLIC Threads::Threads)
target_compile_options(arm_motor PRIVATE -Wall -Wextra -Wpedantic -Wconversion)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
configure_package_config_file(cmake/arm_motorConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/arm_motorConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/arm_motor)
write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/arm_motorConfigVersion.cmake
    VERSION ${PROJECT_VERSION} COMPATIBILITY SameMajorVersion)
install(TARGETS arm_motor EXPORT arm_motorTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT arm_motorTargets NAMESPACE arm_motor::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/arm_motor)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/arm_motorConfig.cmake
              ${CMAKE_CURRENT_BINARY_DIR}/arm_motorConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/arm_motor)

if(ARM_MOTOR_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

if(ARM_MOTOR_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
