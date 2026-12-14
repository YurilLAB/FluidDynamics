cmake_minimum_required(VERSION 3.24)

project(FluidDynamics
  VERSION 0.1.0
  DESCRIPTION "Reusable procedural animation and movement framework"
  LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(FD_BUILD_TESTS "Build the unit and regression tests" ON)
option(FD_BUILD_BENCH "Build the benchmark executable" ON)
option(FD_BUILD_DEMO "Build the GLFW + Dear ImGui visual debugger (downloads GLFW and ImGui)" OFF)
option(FD_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)
set(FD_SANITIZE "" CACHE STRING "Sanitizers to enable, e.g. address;undefined (GCC/Clang) or address (MSVC)")

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(FDCompilerOptions)

# Each module is a static library fd_<name> with alias fd::<name>.
# Dependencies are explicit so the layering (core -> skeleton -> systems) is enforced by the linker.
function(fd_add_module name)
  cmake_parse_arguments(ARG "" "" "SOURCES;DEPS" ${ARGN})
  add_library(fd_${name} STATIC ${ARG_SOURCES})
  add_library(fd::${name} ALIAS fd_${name})
  target_include_directories(fd_${name} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
  target_link_libraries(fd_${name} PUBLIC ${ARG_DEPS})
  fd_apply_compiler_options(fd_${name})
endfunction()

find_package(Threads REQUIRED)

fd_add_module(core
  SOURCES src/core/math.cpp src/core/job_system.cpp src/core/status.cpp
  DEPS Threads::Threads)

fd_add_module(skeleton
  SOURCES src/skeleton/skeleton.cpp src/skeleton/pose.cpp src/skeleton/bone_mask.cpp
          src/skeleton/modifier.cpp
  DEPS fd::core)

fd_add_module(anim
  SOURCES src/anim/clip.cpp src/anim/blend.cpp src/anim/sources.cpp
          src/anim/layer_stack.cpp src/anim/state_machine.cpp
  DEPS fd::skeleton)

fd_add_module(attach
  SOURCES src/attach/attachment.cpp
  DEPS fd::skeleton)

fd_add_module(ik
  SOURCES src/ik/constraints.cpp src/ik/chain.cpp src/ik/two_bone.cpp
          src/ik/fabrik.cpp src/ik/ccd.cpp src/ik/ik_rig.cpp
  DEPS fd::skeleton)

fd_add_module(procedural
  SOURCES src/procedural/ground.cpp src/procedural/foot_placement.cpp
          src/procedural/locomotion.cpp src/procedural/balance.cpp src/procedural/aim.cpp
  DEPS fd::ik)

fd_add_module(physics
  SOURCES src/physics/ragdoll.cpp src/physics/physical_animation.cpp
  DEPS fd::procedural)

fd_add_module(interaction
  SOURCES src/interaction/grip.cpp
  DEPS fd::ik fd::attach)

fd_add_module(retarget
  SOURCES src/retarget/retarget.cpp
  DEPS fd::anim)

fd_add_module(motion
  SOURCES src/motion/motion_matching.cpp
  DEPS fd::anim fd::procedural)

fd_add_module(io
  SOURCES src/io/test_rigs.cpp
  DEPS fd::anim)

add_library(fd_all INTERFACE)
add_library(fd::all ALIAS fd_all)
target_link_libraries(fd_all INTERFACE
  fd::core fd::skeleton fd::anim fd::attach fd::ik fd::procedural
  fd::physics fd::interaction fd::retarget fd::motion fd::io)

if(FD_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()

if(FD_BUILD_BENCH)
  add_subdirectory(bench)
endif()

if(FD_BUILD_DEMO)
  add_subdirectory(demo)
endif()
