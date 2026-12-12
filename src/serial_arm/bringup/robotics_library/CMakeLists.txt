cmake_minimum_required(VERSION 3.20)
project(serial_arm_rl VERSION 0.6.3 LANGUAGES C CXX)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

# A separate consumer keeps RL out of the regular Core, Python and ROS 2 builds
find_package(serial_arm_core CONFIG REQUIRED)
find_package(RL CONFIG REQUIRED COMPONENTS HAL MDL)
find_package(urdfdom CONFIG REQUIRED)
find_package(nlohmann_json CONFIG REQUIRED)
if(NOT TARGET rl::mdl OR NOT TARGET rl::hal)
    message(FATAL_ERROR "Use a Robotics Library build exporting rl::mdl and rl::hal")
endif()

add_library(serial_arm_rl SHARED src/kinematics.cpp src/joint_device.cpp)
add_library(serial_arm::rl ALIAS serial_arm_rl)
set_target_properties(serial_arm_rl PROPERTIES EXPORT_NAME rl)
target_compile_features(serial_arm_rl PUBLIC cxx_std_17)
# Pinocchio raises the MPL vector limit above the precompiled Boost headers
target_compile_definitions(serial_arm_rl PUBLIC BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS)
target_include_directories(serial_arm_rl PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_link_libraries(serial_arm_rl
    PUBLIC serial_arm::robot rl::mdl rl::hal
    PRIVATE urdfdom::urdfdom_model)

add_executable(serial_arm_rl_probe app/probe.cpp)
target_link_libraries(serial_arm_rl_probe PRIVATE serial_arm::rl serial_arm::dynamics nlohmann_json::nlohmann_json)
target_compile_definitions(serial_arm_rl_probe PRIVATE SERIAL_ARM_RL_VERSION="${RL_VERSION}")
foreach(target IN ITEMS serial_arm_rl serial_arm_rl_probe)
    set_target_properties(${target} PROPERTIES
        INSTALL_RPATH "$ORIGIN;$ORIGIN/../${CMAKE_INSTALL_LIBDIR}"
        INSTALL_RPATH_USE_LINK_PATH TRUE)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endforeach()

set(config_dir "${CMAKE_INSTALL_LIBDIR}/cmake/serial_arm_rl")
install(TARGETS serial_arm_rl EXPORT serial_arm_rl_targets LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(TARGETS serial_arm_rl_probe RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT serial_arm_rl_targets NAMESPACE serial_arm:: DESTINATION ${config_dir})
configure_package_config_file(cmake/serial_arm_rlConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/serial_arm_rlConfig.cmake INSTALL_DESTINATION ${config_dir})
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/serial_arm_rlConfig.cmake DESTINATION ${config_dir})
