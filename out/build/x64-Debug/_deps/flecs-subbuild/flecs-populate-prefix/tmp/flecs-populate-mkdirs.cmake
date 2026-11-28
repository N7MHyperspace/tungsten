# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file LICENSE.rst or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION ${CMAKE_VERSION}) # this file comes with cmake

# If CMAKE_DISABLE_SOURCE_CHANGES is set to true and the source directory is an
# existing directory in our source tree, calling file(MAKE_DIRECTORY) on it
# would cause a fatal error, even though it would be a no-op.
if(NOT EXISTS "C:/Users/valen/Desktop/rectangle_wa/out/build/x64-Debug/_deps/flecs-src")
  file(MAKE_DIRECTORY "C:/Users/valen/Desktop/rectangle_wa/out/build/x64-Debug/_deps/flecs-src")
endif()
file(MAKE_DIRECTORY
  "C:/Users/valen/Desktop/rectangle_wa/out/build/x64-Debug/_deps/flecs-build"
  "C:/Users/valen/Desktop/rectangle_wa/out/build/x64-Debug/_deps/flecs-subbuild/flecs-populate-prefix"
  "C:/Users/valen/Desktop/rectangle_wa/out/build/x64-Debug/_deps/flecs-subbuild/flecs-populate-prefix/tmp"
  "C:/Users/valen/Desktop/rectangle_wa/out/build/x64-Debug/_deps/flecs-subbuild/flecs-populate-prefix/src/flecs-populate-stamp"
  "C:/Users/valen/Desktop/rectangle_wa/out/build/x64-Debug/_deps/flecs-subbuild/flecs-populate-prefix/src"
  "C:/Users/valen/Desktop/rectangle_wa/out/build/x64-Debug/_deps/flecs-subbuild/flecs-populate-prefix/src/flecs-populate-stamp"
)

set(configSubDirs )
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "C:/Users/valen/Desktop/rectangle_wa/out/build/x64-Debug/_deps/flecs-subbuild/flecs-populate-prefix/src/flecs-populate-stamp/${subDir}")
endforeach()
if(cfgdir)
  file(MAKE_DIRECTORY "C:/Users/valen/Desktop/rectangle_wa/out/build/x64-Debug/_deps/flecs-subbuild/flecs-populate-prefix/src/flecs-populate-stamp${cfgdir}") # cfgdir has leading slash
endif()
