# Shared warning, determinism and sanitizer settings for every FluidDynamics target.

function(fd_apply_compiler_options target)
  if(MSVC)
    target_compile_options(${target} PRIVATE /W4 /permissive- /utf-8 /fp:precise /Zc:__cplusplus)
    if(FD_WARNINGS_AS_ERRORS)
      target_compile_options(${target} PRIVATE /WX)
    endif()
    if(FD_SANITIZE MATCHES "address")
      target_compile_options(${target} PRIVATE /fsanitize=address)
    endif()
  else()
    target_compile_options(${target} PRIVATE
      -Wall -Wextra -Wpedantic -Wshadow -Wnon-virtual-dtor -Wold-style-cast
      -Wcast-align -Woverloaded-virtual -Wdouble-promotion
      -Wformat=2 -Wimplicit-fallthrough
      # Determinism: never let the optimiser reassociate or contract float maths.
      -fno-fast-math -ffp-contract=off)
    if(FD_WARNINGS_AS_ERRORS)
      target_compile_options(${target} PRIVATE -Werror)
    endif()
    if(FD_SANITIZE)
      string(REPLACE ";" "," _fd_san "${FD_SANITIZE}")
      target_compile_options(${target} PRIVATE -fsanitize=${_fd_san} -fno-omit-frame-pointer -fno-sanitize-recover=all)
      target_link_options(${target} PRIVATE -fsanitize=${_fd_san})
    endif()
  endif()
endfunction()
