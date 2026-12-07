find_package(GTest REQUIRED)
include(GoogleTest)

macro(mesh_sampling_test NAME)
  add_executable(${NAME} ${NAME}.cpp)
  target_link_libraries(${NAME} PUBLIC GTest::gtest ${ARGN})
  target_compile_definitions(
    ${NAME} PRIVATE -DPROJECT_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
  if(APPLE)
    # macOS does not have --disable-new-dtags
  else()
    # Always prefer the build folder library
    target_link_options(${NAME} PRIVATE "LINKER:--disable-new-dtags")
  endif()
  gtest_discover_tests(${NAME})
endmacro()

mesh_sampling_test(testWeightedRandomSampling mesh_sampling)
