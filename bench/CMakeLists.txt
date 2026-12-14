add_executable(fd_bench fd_bench.cpp)
target_link_libraries(fd_bench PRIVATE fd::all)
fd_apply_compiler_options(fd_bench)

# Quality audit: foot contact, hand contact and physical-animation measurements.
add_executable(fd_quality fd_quality.cpp)
target_link_libraries(fd_quality PRIVATE fd::all)
fd_apply_compiler_options(fd_quality)
