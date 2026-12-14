add_executable(fd_tests
  test_main.cpp
  test_core.cpp
  test_skeleton.cpp
  test_anim.cpp
  test_attach.cpp
  test_ik.cpp
  test_procedural.cpp
  test_physics.cpp
  test_systems.cpp
  test_alloc.cpp)
target_include_directories(fd_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(fd_tests PRIVATE fd::all)
fd_apply_compiler_options(fd_tests)

# One CTest entry per suite (the runner filters by "suite/" prefix).
foreach(suite core skeleton anim attach ik procedural physics interaction retarget motion alloc)
  add_test(NAME ${suite} COMMAND fd_tests "${suite}/")
endforeach()

# The README example, compiled and run so the documentation cannot drift from the API.
add_executable(fd_example_minimal ${PROJECT_SOURCE_DIR}/examples/minimal_character.cpp)
target_link_libraries(fd_example_minimal PRIVATE fd::all)
fd_apply_compiler_options(fd_example_minimal)
add_test(NAME example_minimal COMMAND fd_example_minimal)
