# Copyright (c) 2026, Autofactory
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
# 1. Redistributions of source code must retain the above copyright notice,
#    this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in the
#    documentation and/or other materials provided with the distribution.
# 3. Neither the name of the copyright holder nor the names of its
#    contributors may be used to endorse or promote products derived from
#    this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

cmake_minimum_required(VERSION 3.8)
project(movement_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# --------------------------------------------------------------------------
# Required packages
# --------------------------------------------------------------------------
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Python version — needed to compute the correct site-packages install path
find_package(Python3 REQUIRED COMPONENTS Interpreter Development)

# Message dependencies used in interface files
find_package(geometry_msgs REQUIRED)
find_package(shape_msgs REQUIRED)

# --------------------------------------------------------------------------
# ROS2 interface generation
# SKIP_INSTALL: prevents rosidl from calling ament_python_install_package
# internally, which would conflict with our own call below.
# See: https://github.com/ros2/rosidl_python/issues/141
# --------------------------------------------------------------------------
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/ExecuteTrajectory.action"
  "msg/TrajectoryPath.msg"
  "srv/InSession.srv"
  "srv/CloseSession.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs shape_msgs
  SKIP_INSTALL
)

# --------------------------------------------------------------------------
# Python package installation
# --------------------------------------------------------------------------
# Install our Python source (symlinked with --symlink-install)
ament_python_install_package(${PROJECT_NAME})

# Install the generated Python interface code that SKIP_INSTALL skipped.
# rosidl_generator_py writes these files to ${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_py/.
# Evaluated at install time (after build), so the directory will exist.
install(
  DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_py/${PROJECT_NAME}/"
  DESTINATION
    "lib/python${Python3_VERSION_MAJOR}.${Python3_VERSION_MINOR}/site-packages/${PROJECT_NAME}"
)

install(
  DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_type_description/${PROJECT_NAME}/"
  DESTINATION "share/${PROJECT_NAME}"
)

install(
  DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_c/${PROJECT_NAME}/"
  DESTINATION "include/${PROJECT_NAME}"
)

install(
  DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp/${PROJECT_NAME}/"
  DESTINATION "include/${PROJECT_NAME}"
)

install(
  DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/rosidl_typesupport_introspection_c/${PROJECT_NAME}/"
  DESTINATION "include/${PROJECT_NAME}"
)

install(
  DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/rosidl_typesupport_introspection_cpp/${PROJECT_NAME}/"
  DESTINATION "include/${PROJECT_NAME}"
)

install(
  DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/rosidl_typesupport_fastrtps_c/${PROJECT_NAME}/"
  DESTINATION "include/${PROJECT_NAME}"
)

install(
  DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/rosidl_typesupport_fastrtps_cpp/${PROJECT_NAME}/"
  DESTINATION "include/${PROJECT_NAME}"
)

# Install the generated C/C++ type support shared libraries that SKIP_INSTALL skipped.
# These are required at runtime by any node (Python or C++) that uses these interfaces.
#
# EXPORT: SKIP_INSTALL also suppresses the typesupport target export that rosidl
# normally emits. Without it, downstream packages that reference these interfaces
# in their own `rosidl_generate_interfaces(... DEPENDENCIES movement_controller)`
# cannot link against these libraries, producing a runtime
# "undefined symbol: movement_controller__msg__..." / "Could not import
# 'rosidl_typesupport_c'" failure. Re-export the targets to restore that linkage.
install(
  TARGETS
    ${PROJECT_NAME}__rosidl_generator_c
    ${PROJECT_NAME}__rosidl_generator_cpp
    ${PROJECT_NAME}__rosidl_typesupport_c
    ${PROJECT_NAME}__rosidl_typesupport_cpp
    ${PROJECT_NAME}__rosidl_typesupport_fastrtps_c
    ${PROJECT_NAME}__rosidl_typesupport_fastrtps_cpp
    ${PROJECT_NAME}__rosidl_typesupport_introspection_c
    ${PROJECT_NAME}__rosidl_typesupport_introspection_cpp
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Export the installed targets (namespace defaults to ${PROJECT_NAME}::) and
# register them as typesupport targets so downstream `rosidl_generate_interfaces`
# populates ${PROJECT_NAME}_TARGETS and links against them.
ament_export_targets(export_${PROJECT_NAME})
rosidl_export_typesupport_targets(__rosidl_generator_c
  ${PROJECT_NAME}__rosidl_generator_c)
rosidl_export_typesupport_targets(__rosidl_generator_cpp
  ${PROJECT_NAME}__rosidl_generator_cpp)
rosidl_export_typesupport_targets(__rosidl_typesupport_c
  ${PROJECT_NAME}__rosidl_typesupport_c)
rosidl_export_typesupport_targets(__rosidl_typesupport_cpp
  ${PROJECT_NAME}__rosidl_typesupport_cpp)
rosidl_export_typesupport_targets(__rosidl_typesupport_fastrtps_c
  ${PROJECT_NAME}__rosidl_typesupport_fastrtps_c)
rosidl_export_typesupport_targets(__rosidl_typesupport_fastrtps_cpp
  ${PROJECT_NAME}__rosidl_typesupport_fastrtps_cpp)
rosidl_export_typesupport_targets(__rosidl_typesupport_introspection_c
  ${PROJECT_NAME}__rosidl_typesupport_introspection_c)
rosidl_export_typesupport_targets(__rosidl_typesupport_introspection_cpp
  ${PROJECT_NAME}__rosidl_typesupport_introspection_cpp)

# The Python conversion library (lib${PROJECT_NAME}__rosidl_generator_py.so) is a
# SEPARATE chain from the C typesupport libraries above, and SKIP_INSTALL drops its
# install + export too. Downstream interface packages link it via the *unsuffixed*
# ${PROJECT_NAME}_TARGETS variable; without it they fail at runtime with
# "undefined symbol: <pkg>__msg__<type>__convert_from_py".
# Installing it also keeps the Python extension modules from depending on build/.
install(
  TARGETS ${PROJECT_NAME}__rosidl_generator_py
  EXPORT export_${PROJECT_NAME}__rosidl_generator_py
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
rosidl_export_typesupport_targets("" ${PROJECT_NAME}__rosidl_generator_py)
ament_export_targets(export_${PROJECT_NAME}__rosidl_generator_py)

# --------------------------------------------------------------------------
# Testing
# --------------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)

  # NOTE: ament_cmake_pytest does NOT auto-discover tests — list each file explicitly.
  # PYTEST_ADDOPTS passes --import-mode=importlib to prevent pytest from inserting
  # the rootdir into sys.path[0], which would shadow the installed package.
  ament_add_pytest_test(test_imports
    "tests/unit/test_imports.py"
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_py
    ENV PYTEST_ADDOPTS=--import-mode=importlib
    TIMEOUT 60
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  )

  ament_add_pytest_test(test_enums_and_dtos
    "tests/unit/test_enums_and_dtos.py"
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_py
    ENV PYTEST_ADDOPTS=--import-mode=importlib
    TIMEOUT 60
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  )

  ament_add_pytest_test(test_trajectory_grouper
    "tests/unit/test_trajectory_grouper.py"
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_py
    ENV PYTEST_ADDOPTS=--import-mode=importlib
    TIMEOUT 60
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  )

  ament_add_pytest_test(test_movement_controller
    "tests/unit/test_movement_controller.py"
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_py
    ENV PYTEST_ADDOPTS=--import-mode=importlib
    TIMEOUT 60
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  )

  ament_add_pytest_test(test_robot_controller_supervision
    "tests/unit/test_robot_controller_supervision.py"
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_py
    ENV PYTEST_ADDOPTS=--import-mode=importlib
    TIMEOUT 60
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  )
endif()

# --------------------------------------------------------------------------
# Install executable scripts
# --------------------------------------------------------------------------
install(
  PROGRAMS
    scripts/movement_controller
    scripts/gazebo_gui
    scripts/rviz_gui
  DESTINATION lib/${PROJECT_NAME}
)

# --------------------------------------------------------------------------
# Install launch and config files
# --------------------------------------------------------------------------
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

# --------------------------------------------------------------------------
# Finalize
# --------------------------------------------------------------------------
ament_export_include_directories(include)
# Re-export the interface dependencies that SKIP_INSTALL dropped. Downstream
# packages that link the exported typesupport targets need these imported
# targets (e.g. geometry_msgs::..., shape_msgs::...) to be defined via
# find_package; without this they fail to configure with
# "target ... was not found".
ament_export_dependencies(
  rosidl_default_runtime
  geometry_msgs
  shape_msgs
  action_msgs
)
ament_package()
