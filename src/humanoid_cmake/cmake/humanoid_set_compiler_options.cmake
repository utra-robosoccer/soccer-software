# humanoid_set_compiler_options()
#
# The workspace's C++ policy, defined once: C++23 as GCC 13 implements it, without compiler
# extensions, and every warning an error, including -Wsuggest-override
# (docs/standards/CPP_GUIDELINES.md §1). Call it right after project(). It is a macro, not a
# function, so the settings land in the calling package's directory scope and reach every target
# the package defines, its tests included. A CMAKE_CXX_STANDARD given on the command line still
# wins.
macro(humanoid_set_compiler_options)
  # GCC 12 compiles -std=c++23 but lacks library parts the code uses (std::views::zip and chunk,
  # std::ranges::contains), which would surface as unrelated-looking errors.
  if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 13)
    message(FATAL_ERROR
      "GCC ${CMAKE_CXX_COMPILER_VERSION} is older than 13, the oldest this workspace builds with. "
      "Build in the dev container (GCC 13.3).")
  endif()
  if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 23)
  endif()
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)

  if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
    add_compile_options(
      -Wall -Wextra -Wpedantic -Wconversion -Wshadow -Wsuggest-override -Werror)
  endif()
endmacro()
