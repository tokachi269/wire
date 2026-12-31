#pragma once

#include "city/road/road.hpp"
#include "city/wire/core_view.hpp"

#include <map>
#include <string_view>

// How the street round a pole weighs what hangs on it. docs/wire/pole_fittings.md
// has the table.
namespace city::web {

struct PolePlace {
  road::RoadClass road = road::RoadClass::kUnspecified;
  double road_width_m = 0.0;
  bool by_a_mouth = false;
  bool carries_a_sign = false;
};

[[nodiscard]] inline std::map<wire::ModelAssemblyTemplateId, double> device_shares_at(const PolePlace& place,
                                                                                    const wire::CoreView& view) {
  constexpr double kNarrowM = 4.5;
  double lamp = 1.0;
  double poster = 1.0;
  if (place.road == road::RoadClass::kLocal) {
    lamp = place.by_a_mouth ? 2.6 : 1.8;
    if (place.road_width_m < kNarrowM) poster = 0.5;
  } else if (place.road == road::RoadClass::kCollector || place.road == road::RoadClass::kArterial) {
    lamp = 0.4;
    poster = 1.5;
  }
  std::map<wire::ModelAssemblyTemplateId, double> shares{};
  for (const auto& [id, device] : view.model_assembly_templates()) {
    if (device.pole_space.empty() || device.parts.empty()) continue;
    const std::string_view model = device.parts.front().model_key;
    double times = 1.0;
    if (model.starts_with("street_light")) times = lamp;
    if (model.starts_with("wrap_ad")) times = poster;
    // The boards of a sign hang where these are.
    if (place.carries_a_sign && device.pole_space == "low") times = 0.0;
    if (times != 1.0) shares.emplace(id, times);
  }
  return shares;
}

} // namespace city::web
