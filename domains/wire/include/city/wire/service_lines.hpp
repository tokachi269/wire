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
  /**
   * From the point along the wall to where the line goes inside. Empty where nothing is known of the wall.
   * On a small pole only the mouth of its pipe.
   */
  std::vector<Vec3d> run{};
  /**
   * Of a small pole beside the target, whose axis the point is on; 0 on a wall.
   * Such a pole is there only if a line comes to it, and none does that could reach a wall.
   */
  double pole_radius_m = 0.0;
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
  /** One core between the end of a power line and what it feeds from or into. */
  kPowerLead = 1,
  kCommunication = 2,
  kCommunicationLead = 3,
  /** The pipe on the wall. */
  kConduit = 4,
};

enum class ServicePartKind : std::uint8_t {
  /** Holds the end of a power line on a wall or a pole. */
  kLineHook = 0,
  /** Covers a joint between two cores. */
  kSleeve = 1,
  /** Pulls a power line off the span it branches from. */
  kTapGrip = 2,
  kLineClamp = 3,
  kCableAnchor = 4,
  kWallEye = 5,
  kCabinet = 6,
  kProtector = 7,
  kConduitCap = 8,
  kSaddle = 9,
};

struct ServiceLine {
  std::string key{};
  ServiceLineKind kind = ServiceLineKind::kPower;
  std::vector<Vec3d> points{};
};

struct ServicePart {
  std::string key{};
  ServicePartKind kind = ServicePartKind::kLineHook;
  Vec3d at{};
  /** Unit vectors. `up` is only roughly square to `along`. */
  Vec3d along{};
  Vec3d up{};
};

struct ServicePlan {
  ServiceChoices choices{};
  std::vector<ServiceLine> lines{};
  std::vector<ServicePart> parts{};
  std::vector<std::string> without{};
};

/** Reads the lines as they hang now and changes nothing. docs/wire/service_lines.md has the rules. */
[[nodiscard]] ServicePlan plan_service_lines(const CoreView& view, const std::vector<ServiceTarget>& targets,
                                             const ServiceRules& rules, const ServiceChoices& before);

} // namespace city::wire
