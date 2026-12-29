add_library(
  roadside
  STATIC
  src/fence.cpp
  src/posts.cpp
  src/rows.cpp
  src/signs.cpp
  src/standing.cpp
  src/state.cpp
)

target_include_directories(
  roadside
  PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

wire_enable_msvc_target_defaults(roadside)

if(BUILD_TESTING)
  add_executable(roadside_tests tests/roadside_tests.cpp)
  target_link_libraries(roadside_tests PRIVATE roadside)
  wire_enable_msvc_target_defaults(roadside_tests)
  add_test(NAME roadside_tests COMMAND roadside_tests)
endif()
