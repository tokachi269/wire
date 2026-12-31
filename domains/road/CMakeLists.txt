add_library(
  road
  STATIC
  src/state.cpp
  src/geometry/alignment.cpp
  src/operations/create.cpp
  src/operations/crossings.cpp
  src/operations/split.cpp
  src/operations/edit.cpp
  src/operations/change_area.cpp
  src/operations/layout_template.cpp
  src/operations/change_lanes.cpp
  src/lookup.cpp
  src/generation/generate.cpp
  src/generation/segments.cpp
  src/generation/islands.cpp
  src/generation/through.cpp
  src/generation/nose.cpp
  src/generation/connections.cpp
  src/generation/markings.cpp
  src/generation/line_breaks.cpp
  src/generation/figures.cpp
  src/generation/wear.cpp
  src/generation/emit.cpp
  src/generation/lay_along.cpp
  src/generation/footprint.cpp
  src/generation/area.cpp
  src/generation/overpass.cpp
  src/generation/structure.cpp
  src/generation/vertical.cpp
  src/geometry/geometry.cpp
  src/geometry/section.cpp
  src/geometry/junction.cpp
  src/geometry/side_profile.cpp
  src/geometry/area_ring.cpp
  src/geometry/triangulate.cpp
  src/operations/operation_plan.cpp
  src/operations/ground_fit.cpp
  src/operations/street_plan.cpp
  src/persistence/archive.cpp
  src/persistence/validate.cpp
)

target_include_directories(
  road
  PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

wire_enable_msvc_target_defaults(road)

if(BUILD_TESTING)
  add_executable(
    road_tests
    tests/road_tests.cpp
    tests/fixtures/layouts.cpp
  )

  target_link_libraries(
    road_tests
    PRIVATE
    road
  )

  wire_enable_msvc_target_defaults(road_tests)

  add_test(NAME road_tests COMMAND road_tests)

  add_executable(
    road_architecture_contract_tests
    tests/architecture_contract_tests.cpp
    tests/fixtures/layouts.cpp
  )

  target_link_libraries(
    road_architecture_contract_tests
    PRIVATE
    road
  )

  wire_enable_msvc_target_defaults(road_architecture_contract_tests)

  add_test(NAME road_architecture_contract_tests COMMAND road_architecture_contract_tests)
endif()
