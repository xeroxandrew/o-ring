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

function(oring_program target source)
  add_executable(${target} ${source})
  target_compile_features(${target} PRIVATE cxx_std_20)
  set_target_properties(${target} PROPERTIES CXX_EXTENSIONS OFF)
  target_link_libraries(${target} PRIVATE mujoco::mujoco)
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
  endif()
endfunction()

oring_program(oring_reference src/simulation/reference.cpp)
option(ORING_STATION "Build the dual YAM station and ring tests" OFF)
if(ORING_STATION)
  find_library(OSMESA OSMesa REQUIRED)
  oring_program(oring_validation src/physics/validation.cpp)
  oring_program(oring_station src/simulation/station.cpp)
  target_link_libraries(oring_station PRIVATE "${OSMESA}")
endif()

include(CTest)
if(BUILD_TESTING)
  add_test(NAME sphere_drop
    COMMAND "${CMAKE_COMMAND}" "-DPROGRAM=$<TARGET_FILE:oring_reference>"
            "-DROOT=${CMAKE_CURRENT_SOURCE_DIR}" -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/reference.cmake")
  add_test(NAME require_output_directory COMMAND oring_reference)
  set_tests_properties(require_output_directory PROPERTIES WILL_FAIL TRUE)
  set_tests_properties(sphere_drop require_output_directory PROPERTIES TIMEOUT 30)
  if(ORING_STATION)
    find_package(Python3 3.11 REQUIRED COMPONENTS Interpreter)
    add_test(NAME groove_geometry COMMAND "${Python3_EXECUTABLE}" -B -m unittest discover
             -s tests -p test_fixture.py)
    set_tests_properties(groove_geometry PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
    add_test(NAME reject_holdout COMMAND oring_validation C unused.xml unused.csv)
    set_tests_properties(reject_holdout PROPERTIES PASS_REGULAR_EXPRESSION "Usage: oring_validation A[|]B")
  endif()
endif()
