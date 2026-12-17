# ------------------------------------------------------------------------------
#        A Modular Optimization framework for Localization and mApping
#                              (MOLA)
#
# Copyright (C) 2018-2026, Jose Luis Blanco-Claraco
# All rights reserved.
# Released under GNU GPL v3. See LICENSE file
# ------------------------------------------------------------------------------

# Minimum CMake version: limited by CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS
cmake_minimum_required(VERSION 3.22...3.31)  # Ubuntu 22.04+

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(default_build_type "Release")
  message(STATUS "Setting build type to '${default_build_type}' as none was specified.")
  set(CMAKE_BUILD_TYPE "${default_build_type}" CACHE STRING "Choose the type of build." FORCE)
endif()

# Set the possible values of build type for cmake-gui
set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS "Debug" "Release" "MinSizeRel" "RelWithDebInfo" "Coverage")
# Set flags for the "Coverage" build type. This is robust for use with colcon.
set(CMAKE_CXX_FLAGS_COVERAGE "-g -O0 --coverage -fprofile-update=atomic" CACHE STRING "Flags for C++ coverage build")
set(CMAKE_C_FLAGS_COVERAGE "-g -O0 --coverage -fprofile-update=atomic" CACHE STRING "Flags for C coverage build")
set(CMAKE_EXE_LINKER_FLAGS_COVERAGE "--coverage" CACHE STRING "Linker flags for coverage build")
set(CMAKE_SHARED_LINKER_FLAGS_COVERAGE "--coverage" CACHE STRING "Linker flags for coverage build")


if("$ENV{ROS_VERSION}" STREQUAL "2")
  set(DETECTED_ROS2 TRUE)
endif()

# Tell CMake we'll use C++ for use in its tests/flags
project(mola_gtsam_factors LANGUAGES CXX)

# MOLA CMake scripts: "mola_xxx()"
find_package(mola_common REQUIRED)
find_package(GTSAM REQUIRED)
find_package(mrpt_poses REQUIRED)

# -----------------------
# define lib:
# -----------------------
mola_add_library(
  TARGET ${PROJECT_NAME}
  SOURCES
    include/mola_gtsam_factors/FactorAngularVelocityIntegration.h
    include/mola_gtsam_factors/FactorConstLocalVelocity.h
    include/mola_gtsam_factors/FactorGnssEnu.h
    include/mola_gtsam_factors/FactorGnssMapEnu.h
    include/mola_gtsam_factors/FactorGnssMapEnuBias.h
    include/mola_gtsam_factors/FactorGnssMapEnuConstVelBias.h
    include/mola_gtsam_factors/FactorGnssMapEnuConstVel.h
    include/mola_gtsam_factors/FactorGyroPreintegration.h
    include/mola_gtsam_factors/FactorTrapezoidalIntegrator.h
    include/mola_gtsam_factors/FactorTricycleKinematic.h
    include/mola_gtsam_factors/GaussMarkovPoint3.h
    include/mola_gtsam_factors/gtsam_detect_version.h
    include/mola_gtsam_factors/id.h
    include/mola_gtsam_factors/imu_helpers.h
    include/mola_gtsam_factors/imu_preintegration.h
    include/mola_gtsam_factors/MapGravityFactor.h
    include/mola_gtsam_factors/MeasuredGravityFactor.h
    include/mola_gtsam_factors/mrpt_gtsam_compat.h
    include/mola_gtsam_factors/Pose3RotationFactor.h
    include/mola_gtsam_factors/Pose3RotationYawBiasFactor.h
    src/FactorAngularVelocityIntegration.cpp
    src/FactorConstLocalVelocity.cpp
    src/FactorGnssEnu.cpp
    src/FactorGnssMapEnu.cpp
    src/FactorGnssMapEnuBias.cpp
    src/FactorGnssMapEnuConstVelBias.cpp
    src/FactorGnssMapEnuConstVel.cpp
    src/FactorTrapezoidalIntegrator.cpp
    src/FactorTricycleKinematic.cpp
    src/GaussMarkovPoint3.cpp
    src/imu_helpers.cpp
    src/imu_preintegration.cpp
    src/MapGravityFactor.cpp
    src/MeasuredGravityFactor.cpp
    src/Pose3RotationFactor.cpp
    src/Pose3RotationYawBiasFactor.cpp
    src/register.cpp
  PUBLIC_LINK_LIBRARIES
    gtsam
    mrpt::mrpt_poses
  #PRIVATE_LINK_LIBRARIES
  CMAKE_DEPENDENCIES
    GTSAM
    mrpt_poses
)

# -----------------------
# define tests:
option(BUILD_TESTING "Build unit tests" ON)
if(BUILD_TESTING)
  enable_testing()
  add_subdirectory(tests)
endif()

# -----------------------------------------------------------------------------
#  ROS2
# -----------------------------------------------------------------------------
if (DETECTED_ROS2)
  # find dependencies
  find_package(ament_cmake REQUIRED)

  ament_package()
endif()
