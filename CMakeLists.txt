cmake_minimum_required(VERSION 3.20)
project(oring LANGUAGES CXX)

set(MUJOCO_ROOT "" CACHE PATH "Root of the extracted MuJoCo distribution")
if(NOT IS_DIRECTORY "${MUJOCO_ROOT}")
  message(FATAL_ERROR "Set -DMUJOCO_ROOT to the extracted MuJoCo directory")
endif()

# Resolve only against the supplied release, even if the system has other versions.
unset(MUJOCO_INCLUDE_DIR CACHE)
unset(MUJOCO_LIBRARY CACHE)
find_path(MUJOCO_INCLUDE_DIR mujoco/mujoco.h
          PATHS "${MUJOCO_ROOT}/include" NO_DEFAULT_PATH REQUIRED)
find_library(MUJOCO_LIBRARY NAMES mujoco libmujoco.so.4.2.0
             PATHS "${MUJOCO_ROOT}/lib" "${MUJOCO_ROOT}/lib64" "${MUJOCO_ROOT}/bin"
             NO_DEFAULT_PATH REQUIRED)
add_library(mujoco::mujoco SHARED IMPORTED)
set_target_properties(mujoco::mujoco PROPERTIES
  IMPORTED_LOCATION "${MUJOCO_LIBRARY}"
  INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_INCLUDE_DIR}")

add_executable(oring_reference src/simulation/reference.cpp)
target_compile_features(oring_reference PRIVATE cxx_std_20)
set_target_properties(oring_reference PROPERTIES CXX_EXTENSIONS OFF)
target_link_libraries(oring_reference PRIVATE mujoco::mujoco)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(oring_reference PRIVATE -Wall -Wextra -Wpedantic)
endif()

include(CTest)
if(BUILD_TESTING)
  add_test(NAME sphere_drop
    COMMAND "${CMAKE_COMMAND}" "-DPROGRAM=$<TARGET_FILE:oring_reference>"
            "-DROOT=${CMAKE_CURRENT_SOURCE_DIR}" -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/reference.cmake")
  add_test(NAME require_output_directory COMMAND oring_reference)
  set_tests_properties(require_output_directory PROPERTIES WILL_FAIL TRUE)
  set_tests_properties(sphere_drop require_output_directory PROPERTIES TIMEOUT 30)
endif()
