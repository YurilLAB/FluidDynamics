# Visual debugger / demo: GLFW window, Dear ImGui panels, fixed-function OpenGL drawing.
# Third-party code is fetched at pinned tags and built without the project's warning flags.

include(FetchContent)

set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)

FetchContent_Declare(glfw
  GIT_REPOSITORY https://github.com/glfw/glfw.git
  GIT_TAG 3.4
  GIT_SHALLOW TRUE
  SYSTEM)
FetchContent_Declare(imgui
  GIT_REPOSITORY https://github.com/ocornut/imgui.git
  GIT_TAG v1.91.9b
  GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(glfw imgui)

find_package(OpenGL REQUIRED)

add_library(fd_demo_imgui STATIC
  ${imgui_SOURCE_DIR}/imgui.cpp
  ${imgui_SOURCE_DIR}/imgui_draw.cpp
  ${imgui_SOURCE_DIR}/imgui_tables.cpp
  ${imgui_SOURCE_DIR}/imgui_widgets.cpp
  ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
  ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl2.cpp)
target_include_directories(fd_demo_imgui SYSTEM PUBLIC ${imgui_SOURCE_DIR} ${imgui_SOURCE_DIR}/backends)
target_link_libraries(fd_demo_imgui PUBLIC glfw OpenGL::GL)

add_executable(fd_demo
  main.cpp
  draw.cpp
  png.cpp
  scenes.cpp
  scene_locomotion.cpp
  scene_ik.cpp
  scene_physics.cpp
  scene_creature.cpp)
target_link_libraries(fd_demo PRIVATE fd::all fd_demo_imgui glfw OpenGL::GL)
fd_apply_compiler_options(fd_demo)
