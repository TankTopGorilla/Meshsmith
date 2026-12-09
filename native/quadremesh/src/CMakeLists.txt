cmake_minimum_required(VERSION 3.10)
project(meshsmith-quadremesh LANGUAGES C CXX)

set(IM_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/..")

if(MSVC)
  add_definitions(/D "_CRT_SECURE_NO_WARNINGS" /D "__TBB_NO_IMPLICIT_LINKAGE")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /MP /O2 /W2")
  set(CompilerFlags
    CMAKE_CXX_FLAGS CMAKE_CXX_FLAGS_DEBUG CMAKE_CXX_FLAGS_RELEASE
    CMAKE_CXX_FLAGS_MINSIZEREL CMAKE_CXX_FLAGS_RELWITHDEBINFO
    CMAKE_C_FLAGS CMAKE_C_FLAGS_DEBUG CMAKE_C_FLAGS_RELEASE
    CMAKE_C_FLAGS_MINSIZEREL CMAKE_C_FLAGS_RELWITHDEBINFO)
  foreach(CompilerFlag ${CompilerFlags})
    string(REPLACE "/MD" "/MT" ${CompilerFlag} "${${CompilerFlag}}")
  endforeach()
endif()

set(TBB_BUILD_STATIC ON CACHE BOOL " " FORCE)
set(TBB_BUILD_SHARED OFF CACHE BOOL " " FORCE)
set(TBB_BUILD_TBBMALLOC OFF CACHE BOOL " " FORCE)
set(TBB_BUILD_TBBMALLOC_PROXY OFF CACHE BOOL " " FORCE)
set(TBB_BUILD_TESTS OFF CACHE BOOL " " FORCE)
add_subdirectory("${IM_ROOT}/ext/tbb" ext_build/tbb)

include_directories(
  "${IM_ROOT}/src"
  "${IM_ROOT}/ext/nanogui/ext/eigen"
  "${IM_ROOT}/ext/tbb/include"
  "${IM_ROOT}/ext/dset"
  "${IM_ROOT}/ext/pss"
  "${IM_ROOT}/ext/pcg32"
  "${IM_ROOT}/ext/rply"
  "${IM_ROOT}/ext/half"
)

add_executable(meshsmith-quadremesh
  cli_main.cpp
  "${IM_ROOT}/src/meshio.cpp"
  "${IM_ROOT}/src/normal.cpp"
  "${IM_ROOT}/src/adjacency.cpp"
  "${IM_ROOT}/src/meshstats.cpp"
  "${IM_ROOT}/src/hierarchy.cpp"
  "${IM_ROOT}/src/extract.cpp"
  "${IM_ROOT}/src/field.cpp"
  "${IM_ROOT}/src/bvh.cpp"
  "${IM_ROOT}/src/subdivide.cpp"
  "${IM_ROOT}/src/reorder.cpp"
  "${IM_ROOT}/src/batch.cpp"
  "${IM_ROOT}/src/smoothcurve.cpp"
  "${IM_ROOT}/src/cleanup.cpp"
  "${IM_ROOT}/src/dedge.cpp"
  "${IM_ROOT}/ext/rply/rply.c"
)

target_link_libraries(meshsmith-quadremesh tbb_static)
