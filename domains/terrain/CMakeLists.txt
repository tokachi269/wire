add_library(
  terrain
  STATIC
  src/earthwork.cpp
  src/height_field.cpp
  src/surface.cpp
)

target_include_directories(
  terrain
  PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

wire_enable_msvc_target_defaults(terrain)

if(BUILD_TESTING)
  add_executable(terrain_tests tests/terrain_tests.cpp)
  target_link_libraries(terrain_tests PRIVATE terrain)
  wire_enable_msvc_target_defaults(terrain_tests)
  add_test(NAME terrain_tests COMMAND terrain_tests)
endif()
