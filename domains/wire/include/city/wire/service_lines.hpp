#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include "city/wire/id.hpp"
#include "city/wire/types.hpp"

namespace city::wire {

class CoreView;

/** Where a line may arrive, and from which directions about its middle one. */
struct ServiceEntry {
  Vec3d point{};
  double heading_rad = 0.0;
  double arc_rad = 0.0;
};

/** What a service line runs to. Outlines go counter-clockwise; their z is not read. */
struct ServiceTarget {
  std::string key{};
  std::vector<ServiceEntry> entries{};
  std::vector<Vec3d> obstacle{};
  double obstacle_top_m = 0.0;
  std::vector<Vec3d> ground{};
  double ground_m = 0.0;
};

/** The pole a line leaves from, or the nearer one of the span it leaves. */
struct ServiceChoice {
  ObjectId pole_id = kInvalidObjectId;
  std::size_t entry = 0;
  bool operator==(const ServiceChoice&) const = default;
};
using ServiceChoices = std::unordered_map<std::string, ServiceChoice>;

struct ServiceRules {
  double longest_m = 0.0;
  double over_road_m = 0.0;
  double clear_of_others_m = 0.0;
  /** Metres a line may be longer before it moves to another pole. */
  double stay_m = 0.0;
};

enum class ServiceLineKind : std::uint8_t {
  kPower = 0,
  /** From the line to where the power line is held. */
  kPowerLead = 1,
  kCommunication = 2,
};

struct ServiceLine {
  std::string key{};
  ServiceLineKind kind = ServiceLineKind::kPower;
  std::vector<Vec3d> points{};
};

struct ServicePlan {
  ServiceChoices choices{};
  std::vector<ServiceLine> lines{};
  std::vector<std::string> without{};
};

/** Reads the lines as they hang now and changes nothing. docs/wire/service_lines.md has the rules. */
[[nodiscard]] ServicePlan plan_service_lines(const CoreView& view, const std::vector<ServiceTarget>& targets,
                                             const ServiceRules& rules, const ServiceChoices& before);

} // namespace city::wire
