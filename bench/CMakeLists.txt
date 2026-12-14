add_executable(fd_bench fd_bench.cpp)
target_link_libraries(fd_bench PRIVATE fd::all)
fd_apply_compiler_options(fd_bench)
