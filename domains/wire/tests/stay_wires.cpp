#include "city/wire/stay_wires.hpp"
#include "helpers.hpp"
#include "registry.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <string>
#include <vector>

using namespace city::wire;

namespace {

CoreState line_of_poles(const std::vector<Vec3d>& path) {
  CoreState state;
  BackboneSpec spec{};
  spec.pole_type_id = 2;
  spec.path.polyline = path;
  helpers::add_backbone_bundle(spec, BundleKind::kLowVoltage);
  helpers::add_backbone_bundle(spec, BundleKind::kCommunication);
  if (!state.GenerateFromBackboneSpec(spec).ok) state = CoreState{};
  return state;
}

/** Thirty metres straight on, and as far again after a turn. */
CoreState turning(double turn_deg) {
  const double turn = turn_deg * std::numbers::pi / 180.0;
  return line_of_poles({{0.0, 0.0, 0.0}, {30.0, 0.0, 0.0}, {30.0 + 30.0 * std::cos(turn), 30.0 * std::sin(turn), 0.0}});
}

const StayWire* stay_at(const std::vector<StayWire>& stays, double x, double y) {
  const auto found = std::ranges::find_if(stays, [&](const StayWire& stay) { return std::hypot(stay.top.x - x, stay.top.y - y) < 1.0; });
  return found == stays.end() ? nullptr : &*found;
}

StayObstacle box(double left, double low, double right, double high, double over_m, bool hollow = false) {
  return {{{left, low, 0.0}, {right, low, 0.0}, {right, high, 0.0}, {left, high, 0.0}}, over_m, hollow};
}

bool C951_a_pole_pulled_to_one_side_gets_a_stay() {
  for (const double turn_deg : {0.0, 15.0, 90.0, -90.0}) {
    const CoreState state = turning(turn_deg);
    const std::string where = "turned " + std::to_string(turn_deg) + ": ";
    std::string before{};
    WIRE_TEST_EXPECT(state.SerializeAuthoritative(&before).ok, where + "the line could not be saved");
    const std::vector<StayWire> stays = plan_stay_wires(state.view(), {});
    const StayWire* first = stay_at(stays, 0.0, 0.0);
    WIRE_TEST_EXPECT_PRESENCE(first != nullptr, where + "the first pole has nothing to hold it");
    WIRE_TEST_EXPECT_ORACLE(first->foot.x < -2.0 && std::abs(first->foot.y) < 0.5, where + "a stay does not pull against the line");
    WIRE_TEST_EXPECT_ORACLE(first->foot.z == 0.0 && first->top.z > 4.0, where + "a stay does not run from a pole to the ground");
    const StayWire* middle = stay_at(stays, 30.0, 0.0);
    WIRE_TEST_EXPECT_ORACLE((middle != nullptr) == (std::abs(turn_deg) > 40.0), where + "the middle pole is held where it need not be, or not where it must");
    if (middle != nullptr)
      WIRE_TEST_EXPECT_ORACLE(middle->foot.x > 31.0 && middle->foot.y * turn_deg < 0.0, where + "a corner is held from its inside");
    std::string after{};
    WIRE_TEST_EXPECT(state.SerializeAuthoritative(&after).ok && after == before, where + "a stay changed what is saved");
  }
  CoreState branched = line_of_poles({{0.0, 0.0, 0.0}, {30.0, 0.0, 0.0}, {60.0, 0.0, 0.0}});
  const auto& poles = branched.view().poles().items();
  const auto middle = std::ranges::find_if(poles, [](const Pole& pole) { return std::abs(pole.world_transform.position.x - 30.0) < 1.0; });
  WIRE_TEST_EXPECT(middle != poles.end(), "the line has no pole to branch from");
  BackboneSpec side{};
  side.pole_type_id = 2;
  side.path.polyline = {middle->world_transform.position, {30.0, 30.0, 0.0}};
  BackboneInputSpec::NodeSpec from{};
  from.point_index = 0;
  from.support_kind = SupportKind::kPole;
  from.node_id = middle->id;
  side.path.node_specs = {from};
  helpers::add_backbone_bundle(side, BundleKind::kLowVoltage);
  helpers::add_backbone_bundle(side, BundleKind::kCommunication);
  const auto laid = branched.GenerateFromBackboneSpec(side);
  WIRE_TEST_EXPECT(laid.ok, "nothing branches off: " + laid.error);
  const std::vector<StayWire> held = plan_stay_wires(branched.view(), {});
  WIRE_TEST_EXPECT_ORACLE(held.size() == 3 && stay_at(held, 30.0, 0.0) == nullptr,
                          "a branched line is held at " + std::to_string(held.size()) + " poles, not at its three ends");
  return true;
}

bool C952_a_stay_keeps_off_what_is_there() {
  const CoreState state = turning(0.0);
  const StayWire open = *stay_at(plan_stay_wires(state.view(), {}), 0.0, 0.0);
  struct Case {
    std::string name;
    std::vector<StayObstacle> obstacles;
    bool held;
  };
  const double out_m = -open.foot.x;
  const std::vector<Case> cases{
      {"a house beside it", {box(-20.0, 1.0, 20.0, 9.0, 8.0)}, true},
      {"something small where the stay would stand", {box(-out_m - 0.5, -0.5, -out_m + 0.5, 0.5, 2.0)}, true},
      {"a road along it", {box(-40.0, -3.0, 40.0, -0.2, 4.5)}, true},
      {"a road across it", {box(-40.0, -20.0, -0.4, 20.0, 4.5)}, false},
      {"a fence round the pole", {box(-9.0, -9.0, 9.0, 9.0, 2.0, true)}, true},
      {"a fence right along it", {box(-9.0, -0.1, 9.0, 0.1, 2.0, true)}, true},
      {"walls on every side", {box(-9.0, -9.0, 9.0, 9.0, 12.0)}, false},
  };
  for (const Case& item : cases) {
    const std::vector<StayWire> stays = plan_stay_wires(state.view(), item.obstacles);
    const StayWire* stay = stay_at(stays, 0.0, 0.0);
    WIRE_TEST_EXPECT_ORACLE((stay != nullptr) == item.held, item.name + ": a stay stands where there is no room, or nowhere");
    if (stay == nullptr) continue;
    for (const StayObstacle& obstacle : item.obstacles) {
      const auto [low, high] = std::pair{obstacle.outline[0], obstacle.outline[2]};
      for (int step = 0; step <= 200; ++step) {
        const double t = step / 200.0;
        const Vec3d at{std::lerp(stay->foot.x, stay->top.x, t), std::lerp(stay->foot.y, stay->top.y, t),
                       std::lerp(stay->foot.z, stay->top.z, t)};
        const bool within = at.x > low.x && at.x < high.x && at.y > low.y && at.y < high.y;
        const double edge_m = std::min({std::abs(at.x - low.x), std::abs(at.x - high.x), std::abs(at.y - low.y), std::abs(at.y - high.y)});
        const bool on_it = obstacle.hollow ? within && edge_m < 0.05 : within;
        WIRE_TEST_EXPECT_ORACLE(!on_it || at.z > obstacle.over_m - 0.05, item.name + ": a stay goes through it");
      }
    }
  }
  return true;
}

void register_stay_wire_tests(test_registry::TestRegistry& tests) {
  test_registry::AddTest(tests, "C951_StayWires_AgainstThePull",
                         "A pole at an end or a corner is held against the pull of its lines, and nothing saved changes",
                         "Invariant", false, C951_a_pole_pulled_to_one_side_gets_a_stay);
  test_registry::AddTest(tests, "C952_StayWires_KeepOff",
                         "A stay stands on no road, house or fence, and passes over them high enough", "Boundary", false,
                         C952_a_stay_keeps_off_what_is_there);
}

WIRE_REGISTER_TEST_SUITE(register_stay_wire_tests);

} // namespace
