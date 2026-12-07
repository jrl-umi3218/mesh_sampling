cmake_minimum_required(VERSION 3.22)
include(CMakeDependentOption)

if(NOT DEFINED CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(PROJECT_NAME mesh_sampling)
set(PROJECT_DESCRIPTION "Sample pointcloud from meshes")
set(PROJECT_URL https://github.com/jrl-umi3218/mesh_sampling)
set(PROJECT_VERSION 1.3.1)
set(PROJECT_USE_CMAKE_EXPORT TRUE)
set(PROJECT_DEBUG_POSTFIX "_d")
set(CXX_DISABLE_WERROR 1)

option(USE_SYSTEM_QHULL "Use the system-provided Qhull" ON)
cmake_dependent_option(
  USE_LEGACY_QHULL_STREAM
  "Force use of legacy C open_memstream workaround for Qhull output to prevent symbol interposition crashes"
  ON
  "USE_SYSTEM_QHULL"
  ON) # Default to ON when USE_SYSTEM_QHULL is ON
set(QHULL_ROOT
    ""
    CACHE PATH "Prefix containing the bundled Qhull installation")

# Check if the submodule cmake have been initialized
set(JRL_CMAKE_MODULES "${CMAKE_CURRENT_LIST_DIR}/cmake")
if(EXISTS "${JRL_CMAKE_MODULES}/base.cmake")
  message(STATUS "JRL cmakemodules found in 'cmake/' git submodule")
else()
  find_package(jrl-cmakemodules QUIET CONFIG)
  if(jrl-cmakemodules_FOUND)
    get_property(
      JRL_CMAKE_MODULES
      TARGET jrl-cmakemodules::jrl-cmakemodules
      PROPERTY INTERFACE_INCLUDE_DIRECTORIES)
    message(STATUS "JRL cmakemodules found on system at ${JRL_CMAKE_MODULES}")
  else()
    message(STATUS "JRL cmakemodules not found. Let's fetch it.")
    include(FetchContent)
    FetchContent_Declare(
      "jrl-cmakemodules"
      GIT_REPOSITORY "https://github.com/jrl-umi3218/jrl-cmakemodules.git")
    FetchContent_MakeAvailable("jrl-cmakemodules")
    FetchContent_GetProperties("jrl-cmakemodules" SOURCE_DIR JRL_CMAKE_MODULES)
  endif()
endif()
include(${JRL_CMAKE_MODULES}/base.cmake)

project(
  ${PROJECT_NAME}
  LANGUAGES CXX
  HOMEPAGE_URL "https://github.com/jrl-umi3218/mesh_sampling"
  VERSION ${PROJECT_VERSION})

list(APPEND CMAKE_MODULE_PATH ${PROJECT_SOURCE_DIR}/CMakeModules)

# Note: Since we are using custom cmake scripts to look at
# mesh_sampling_3rd_party_assimp and create clean modern cmake targets, using
# add_project_dependency leads to the mesh_samplingConfig script to try and find
# these dependencies before the path to the required
# mesh_sampling_3rd_party_*.cmake have been included.
find_package(mesh_sampling_3rd_party_assimp REQUIRED)
find_package(CLI11 REQUIRED)
add_project_dependency(Eigen3 REQUIRED NO_MODULE)
if(USE_SYSTEM_QHULL)
  find_package(Qhull CONFIG REQUIRED)
else()
  if(QHULL_ROOT STREQUAL "")
    message(FATAL_ERROR "QHULL_ROOT must be set when USE_SYSTEM_QHULL=OFF")
  endif()
  find_package(Qhull CONFIG REQUIRED PATHS "${QHULL_ROOT}" NO_DEFAULT_PATH)
endif()

install(
  FILES CMakeModules/Findmesh_sampling_3rd_party_assimp.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/mesh_sampling
  RENAME mesh_sampling_3rd_party_assimpConfig.cmake)

# Export custom package dependencies to the mesh_samplingConfig script such that
# they are found when importing the package with find_package(mesh_sampling)
set(PACKAGE_EXTRA_MACROS
    "include(\"\$\{CMAKE_CURRENT_LIST_DIR\}/mesh_sampling_3rd_party_assimpConfig.cmake\")"
)

add_subdirectory(src)
add_subdirectory(utils)

if(${BUILD_TESTING})
  add_subdirectory(tests)
endif()
