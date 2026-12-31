#include "city/wire/service_lines.hpp"
#include "city/wire/coord_utils.hpp"
#include "helpers.hpp"
#include "registry.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <string>
#include <vector>

using namespace city::wire;

namespace {

constexpr ServiceRules kRules{35.0, 5.0, 0.4, 4.0};

CoreState street() {
  CoreState state;
  BackboneSpec spec{};
  spec.pole_type_id = 2;
  spec.path.polyline = {{0.0, 0.0, 0.0}, {30.0, 0.0, 0.0}, {60.0, 0.0, 0.0}};
  helpers::add_backbone_bundle(spec, BundleKind::kLowVoltage);
  helpers::add_backbone_bundle(spec, BundleKind::kCommunication);
  if (!state.GenerateFromBackboneSpec(spec).ok) state = CoreState{};
  return state;
}

/** Ten metres square and two storeys, with its door to the street and a place for a line on that wall. */
ServiceTarget house(const std::string& key, double x, double y) {
  const auto square = [&](double half) {
    return std::vector<Vec3d>{{x - half, y - half, 0.0}, {x + half, y - half, 0.0}, {x + half, y + half, 0.0},
                              {x - half, y + half, 0.0}};
  };
  const std::vector<Vec3d> run{{x, y - 5.08, 5.65}, {x, y - 5.015, 5.65}, {x + 3.0, y - 5.015, 5.65}, {x + 3.0, y - 5.015, 1.8}};
  return {key, {{run.front(), -std::numbers::pi / 2.0, std::numbers::pi, run}}, square(5.0), 8.65, square(6.0), 0.0};
}

std::vector<const ServiceLine*> lines_of(const ServicePlan& plan, const std::string& key, ServiceLineKind kind) {
  std::vector<const ServiceLine*> found{};
  for (const ServiceLine& line : plan.lines)
    if (line.key == key && line.kind == kind) found.push_back(&line);
  return found;
}

double flat(const Vec3d& a, const Vec3d& b) { return std::hypot(a.x - b.x, a.y - b.y); }

const Pole& pole_near(const CoreState& state, double x) {
  const auto& poles = state.view().poles().items();
  return *std::ranges::min_element(poles, {}, [x](const Pole& pole) { return std::abs(pole.world_transform.position.x - x); });
}

bool C942_a_house_by_a_pole_is_served_from_it() {
  const CoreState state = street();
  WIRE_TEST_EXPECT(state.view().poles().size() == 3, "the street could not be put up");
  std::string before{};
  WIRE_TEST_EXPECT(state.SerializeAuthoritative(&before).ok, "the street could not be saved");
  const ServicePlan plan = plan_service_lines(state.view(), {house("a", 29.0, 14.0)}, kRules, {});
  const auto power = lines_of(plan, "a", ServiceLineKind::kPower);
  const auto lead = lines_of(plan, "a", ServiceLineKind::kPowerLead);
  const auto phone = lines_of(plan, "a", ServiceLineKind::kCommunication);
  WIRE_TEST_EXPECT_PRESENCE(power.size() == 1 && lead.size() == 6 && !phone.empty() && plan.without.empty(),
                            "the house did not get its lines");
  const Pole& middle = pole_near(state, 30.0);
  WIRE_TEST_EXPECT_ORACLE(plan.choices.at("a").pole_id == middle.id, "another pole than the nearest serves the house");
  const Vec3d foot = middle.world_transform.position;
  WIRE_TEST_EXPECT_ORACLE(flat(power.front()->points.front(), foot) < 0.4, "the power line is not held on the pole");
  WIRE_TEST_EXPECT_ORACLE(flat(lead.front()->points.back(), power.front()->points.front()) < 1e-6 &&
                              lead.front()->points.front().z > lead.front()->points.back().z,
                          "nothing brings the power down to where the line is held");
  for (const ServiceLine* line : phone) {
    const double run_m = flat(line->points.front(), foot);
    WIRE_TEST_EXPECT_ORACLE(run_m > 0.4 && run_m < 3.6, "the telephone does not leave the line beside the pole");
  }
  WIRE_TEST_EXPECT_ORACLE(std::abs(power.front()->points.back().z - 5.65) < 1e-9 &&
                              phone.front()->points.back().z < 5.65,
                          "a line does not arrive where it may");
  std::string after{};
  WIRE_TEST_EXPECT(state.SerializeAuthoritative(&after).ok, "the street could not be saved again");
  WIRE_TEST_EXPECT_ORACLE(after == before, "serving a house changed what is saved");
  return true;
}

bool C946_a_house_between_poles_is_served_from_the_span() {
  const CoreState state = street();
  for (const double x : {9.0, 15.0, 21.0, 40.0, 46.0, 51.0}) {
    const std::string where = "at " + std::to_string(x) + ": ";
    const ServiceTarget target = house("a", x, 14.0);
    const Vec3d end = target.entries.front().point;
    const ServicePlan plan = plan_service_lines(state.view(), {target}, kRules, {});
    const auto power = lines_of(plan, "a", ServiceLineKind::kPower);
    const auto lead = lines_of(plan, "a", ServiceLineKind::kPowerLead);
    const auto phone = lines_of(plan, "a", ServiceLineKind::kCommunication);
    WIRE_TEST_EXPECT_PRESENCE(power.size() == 1 && lead.size() == 6 && !phone.empty(), where + "a line is missing");
    const auto& points = power.front()->points;
    const Pole& nearest = pole_near(state, x);
    WIRE_TEST_EXPECT_ORACLE(plan.choices.at("a").pole_id == nearest.id, where + "the line belongs to the farther pole");
    WIRE_TEST_EXPECT_ORACLE(std::abs(points.front().x - x) < 2.6, where + "the line leaves far from the house");
    WIRE_TEST_EXPECT_ORACLE(flat(points.front(), end) + 1.0 < flat(nearest.world_transform.position, end),
                            where + "the line is no shorter than one from the pole");
    double off_line_m = 1e9;
    for (const Span& span : state.view().spans().items()) {
      if (state.view().ports().find(span.port_a_id)->category != ConnectionCategory::kLowVoltage) continue;
      const auto& hung = state.find_curve_cache(span.id)->detail.sample_points;
      for (std::size_t i = 1; i < hung.size(); ++i) {
        const Vec3d way = hung[i] - hung[i - 1];
        const double t = std::clamp(Dot(points.front() - hung[i - 1], way) / Dot(way, way), 0.0, 1.0);
        off_line_m = std::min(off_line_m, Length(points.front() - hung[i - 1] - ScaleVec(way, t)));
      }
    }
    WIRE_TEST_EXPECT_ORACLE(off_line_m < 1e-6, where + "the line begins in the air");
    for (const ServiceLine* line : phone)
      WIRE_TEST_EXPECT_ORACLE(flat(line->points.front(), points.front()) < 1.6, where + "the telephone leaves elsewhere");
  }
  return true;
}

bool C943_a_service_line_keeps_clear() {
  const CoreState state = street();
  const auto served = [&](const std::vector<ServiceTarget>& targets) {
    return plan_service_lines(state.view(), targets, kRules, {});
  };
  WIRE_TEST_EXPECT_ORACLE(served({house("far", 30.0, 60.0)}).without == std::vector<std::string>{"far"},
                          "a line longer than allowed was put up");
  ServiceTarget turned = house("turned", 30.0, 14.0);
  turned.entries.front().heading_rad = std::numbers::pi / 2.0;
  WIRE_TEST_EXPECT_ORACLE(served({turned}).without.size() == 1, "a line went through the house it serves");
  ServiceTarget low = house("low", 30.0, 14.0);
  low.entries.front().point.z = 2.8;
  low.ground = {};
  WIRE_TEST_EXPECT_ORACLE(served({low}).without.size() == 1, "a line hangs too low over the road");
  low.ground = {{18.0, -1.0, 0.0}, {42.0, -1.0, 0.0}, {42.0, 20.0, 0.0}, {18.0, 20.0, 0.0}};
  WIRE_TEST_EXPECT_ORACLE(served({low}).without.empty(), "a line over the lot it serves was refused for its height");

  // Its nearest pole is behind another house.
  const ServiceTarget behind = house("behind", 30.0, 26.0);
  WIRE_TEST_EXPECT_ORACLE(served({behind}).choices.at("behind").pole_id == pole_near(state, 30.0).id,
                          "the pole in front does not serve a house with nothing before it");
  ServiceTarget between = house("between", 30.0, 9.0);
  between.obstacle_top_m = 20.0;
  between.entries.clear();
  const ServicePlan around = served({behind, between});
  WIRE_TEST_EXPECT_ORACLE(!around.choices.contains("behind") ||
                              around.choices.at("behind").pole_id != pole_near(state, 30.0).id,
                          "a line went through the house of another");
  return true;
}

bool C944_a_service_line_stays_with_its_pole() {
  const CoreState state = street();
  const Pole& middle = pole_near(state, 30.0);
  const Pole& last = pole_near(state, 60.0);
  // A little nearer to the middle one.
  const std::vector<ServiceTarget> targets{house("a", 44.0, 14.0)};
  const auto pole_of = [&](const ServiceChoices& before) {
    return plan_service_lines(state.view(), targets, kRules, before).choices.at("a").pole_id;
  };
  WIRE_TEST_EXPECT_ORACLE(pole_of({}) == middle.id, "the nearer pole does not serve the house");
  WIRE_TEST_EXPECT_ORACLE(pole_of({{"a", {last.id, 0}}}) == last.id, "a small gain moved the line to another pole");
  const std::vector<ServiceTarget> nearer{house("a", 34.0, 14.0)};
  WIRE_TEST_EXPECT_ORACLE(plan_service_lines(state.view(), nearer, kRules, {{"a", {last.id, 0}}}).choices.at("a").pole_id ==
                              middle.id,
                          "the line stayed with a pole that is far worse");
  WIRE_TEST_EXPECT_ORACLE(pole_of({{"a", {ObjectId{999999}, 7}}}) == middle.id,
                          "a pole that is gone still counts");
  return true;
}

/** How far a point is from the nearest of some lines. */
double off_lines(const Vec3d& at, const std::vector<const std::vector<Vec3d>*>& lines) {
  double least_m = 1e9;
  for (const auto* points : lines)
    for (std::size_t i = 1; i < points->size(); ++i) {
      const Vec3d way = (*points)[i] - (*points)[i - 1];
      const double t = std::clamp(Dot(at - (*points)[i - 1], way) / std::max(1e-12, Dot(way, way)), 0.0, 1.0);
      least_m = std::min(least_m, Length(at - (*points)[i - 1] - ScaleVec(way, t)));
    }
  return least_m;
}

bool C949_nothing_of_a_service_line_hangs_in_the_air() {
  const CoreState state = street();
  std::vector<const std::vector<Vec3d>*> spans{};
  for (const Span& span : state.view().spans().items()) spans.push_back(&state.find_curve_cache(span.id)->detail.sample_points);
  for (const double x : {15.0, 29.0, 46.0}) {
    for (const auto& [legs, far_m] : {std::pair{4, 3.0}, {4, 9.0}, {2, 3.0}, {0, 3.0}}) {
      const bool walled = legs == 4 && far_m < 4.0;
      for (int i = 0; i < 8; ++i) {
        const std::string key = "lot/" + std::to_string(i);
        ServiceTarget target = house(key, x, 14.0);
        // With two, the run goes into the house right where the line arrives.
        for (const std::size_t end : {2U, 3U}) target.entries.front().run[end].x = x + far_m;
        target.entries.front().run.resize(static_cast<std::size_t>(legs));
        const ServicePlan plan = plan_service_lines(state.view(), {target}, kRules, {});
        const std::string where = key + " at " + std::to_string(x) + (walled ? ": " : " with no wall: ");
        std::vector<const std::vector<Vec3d>*> held = spans;
        for (const ServiceLine& line : plan.lines)
          if (line.kind == ServiceLineKind::kPower || line.kind == ServiceLineKind::kCommunication) held.push_back(&line.points);
        const auto part_at = [&](const Vec3d& at, double within_m) {
          return std::ranges::any_of(plan.parts, [&](const ServicePart& part) { return Length(part.at - at) < within_m; });
        };
        for (const ServiceLine& line : plan.lines) {
          WIRE_TEST_EXPECT_ORACLE(line.points.size() > 1, where + "a line has no length");
          WIRE_TEST_EXPECT_ORACLE(line.kind != ServiceLineKind::kConduit || flat(line.points.front(), line.points.back()) < 3.3,
                                  where + "a pipe crosses the windows of a whole wall");
          for (const Vec3d& end : {line.points.front(), line.points.back()}) {
            const bool inside = line.kind == ServiceLineKind::kConduit && &end != &line.points.front();
            WIRE_TEST_EXPECT_ORACLE(inside || off_lines(end, held) < 0.03 || part_at(end, 0.13) ||
                                        line.kind == ServiceLineKind::kConduit,
                                    where + "a line of kind " + std::to_string(static_cast<int>(line.kind)) + " ends in the air");
          }
          for (const Vec3d& at : line.points)
            WIRE_TEST_EXPECT_ORACLE(at.y < 9.0 + 1e-9, where + "a line of kind " +
                                    std::to_string(static_cast<int>(line.kind)) + " goes into the wall");
        }
        for (const ServicePart& part : plan.parts) {
          WIRE_TEST_EXPECT_ORACLE(std::abs(Length(part.along) - 1.0) < 1e-6 && std::abs(Dot(part.along, part.up)) < 0.99,
                                  where + "a part of kind " + std::to_string(static_cast<int>(part.kind)) + " faces nowhere");
          WIRE_TEST_EXPECT_ORACLE(part.at.y < 9.0 + 1e-9, where + "a part is inside the wall");
        }
        const auto count = [&](ServicePartKind kind) {
          return std::ranges::count(plan.parts, kind, &ServicePart::kind);
        };
        WIRE_TEST_EXPECT_PRESENCE(count(ServicePartKind::kLineHook) + count(ServicePartKind::kTapGrip) == 2 &&
                                      count(ServicePartKind::kSleeve) == 6 && count(ServicePartKind::kCabinet) == 1 &&
                                      (count(ServicePartKind::kSaddle) > 3) == walled,
                                  where + "a part is missing");
      }
    }
  }
  return true;
}

bool C947_a_service_line_hangs_loose() {
  const CoreState state = street();
  std::vector<double> shares{};
  for (int i = 0; i < 12; ++i) {
    const std::string key = "lot/" + std::to_string(i);
    const ServicePlan plan = plan_service_lines(state.view(), {house(key, 18.0 + i, 17.0)}, kRules, {});
    for (const ServiceLineKind kind : {ServiceLineKind::kPower, ServiceLineKind::kCommunication}) {
      const auto lines = lines_of(plan, key, kind);
      WIRE_TEST_EXPECT_PRESENCE(!lines.empty(), key + " did not get its lines");
      for (const ServiceLine* line : lines) {
        const auto& points = line->points;
        const double sag_m = (points.front().z + points.back().z) * 0.5 - points[points.size() / 2].z;
        const double share = sag_m / flat(points.front(), points.back());
        WIRE_TEST_EXPECT_ORACLE(share > 0.015 - 1e-9 && share < 0.04, key + " hangs by " + std::to_string(share) + " of its length");
        shares.push_back(share);
      }
    }
  }
  const auto [least, most] = std::ranges::minmax(shares);
  WIRE_TEST_EXPECT_ORACLE(most > least * 1.3, "all lines are pulled alike");
  return true;
}

/** As `house`, but with walls too low for a line over the road, and places for a small pole at its front. */
ServiceTarget low_house(double x, double mouth_rad) {
  ServiceTarget target = house("low", x, 14.0);
  ServiceEntry& wall = target.entries.front();
  wall.point.z = 2.8;
  for (Vec3d& at : wall.run) at.z = std::min(at.z, 2.8);
  target.obstacle_top_m = 5.8;
  for (const double aside : {-5.0, 5.0})
    target.entries.push_back({{x + aside, 8.4, 5.55}, 0.0, 3.0 * std::numbers::pi, {{x + aside + 0.1 * std::cos(mouth_rad), 8.4 + 0.1 * std::sin(mouth_rad), 5.35}}, 0.06});
  return target;
}

bool C956_a_house_out_of_reach_has_a_pole_of_its_own() {
  const CoreState state = street();
  std::vector<const std::vector<Vec3d>*> spans{};
  for (const Span& span : state.view().spans().items()) spans.push_back(&state.find_curve_cache(span.id)->detail.sample_points);
  for (const auto& [x, mouth_rad] : {std::pair{15.0, 0.0}, {29.0, 0.0}, {46.0, 0.0}, {15.0, 1.3}, {29.0, 1.6}, {46.0, 2.0}}) {
    const std::string where = "at " + std::to_string(x) + ", mouth at " + std::to_string(mouth_rad) + ": ";
    const ServiceTarget target = low_house(x, mouth_rad);
    const ServicePlan plan = plan_service_lines(state.view(), {target}, kRules, {});
    WIRE_TEST_EXPECT_ORACLE(plan.without.empty() && plan.choices.at("low").entry > 0, where + "the house has no line at a pole of its own");
    const ServiceEntry& stand = target.entries[plan.choices.at("low").entry];
    const auto power = lines_of(plan, "low", ServiceLineKind::kPower);
    const auto phone = lines_of(plan, "low", ServiceLineKind::kCommunication);
    WIRE_TEST_EXPECT_PRESENCE(power.size() == 1 && !phone.empty(), where + "a line is missing");
    std::vector<const std::vector<Vec3d>*> held = spans;
    for (const auto& lines : {power, phone})
      for (const ServiceLine* line : lines) {
        held.push_back(&line->points);
        const Vec3d& end = line->points.back();
        const double off_m = flat(end, stand.point);
        WIRE_TEST_EXPECT_ORACLE(off_m > stand.pole_radius_m && off_m < stand.pole_radius_m + 0.12, where + "a line ends inside the pole or beside it");
        WIRE_TEST_EXPECT_ORACLE(flat(line->points.front(), end) < flat(line->points.front(), stand.point) + 1e-9,
                                where + "a line goes round the pole that holds it");
      }
    for (const Vec3d& at : power.front()->points)
      WIRE_TEST_EXPECT_ORACLE(at.y > 8.0 || at.z > kRules.over_road_m - 1e-9, where + "a line hangs too low over the road");
    for (const ServiceLine& line : plan.lines)
      for (const Vec3d& end : {line.points.front(), line.points.back()})
        WIRE_TEST_EXPECT_ORACLE(off_lines(end, held) < 0.03 || Length(end - stand.run.front()) < 1e-6 ||
                                    std::ranges::any_of(plan.parts, [&](const ServicePart& part) { return Length(part.at - end) < 0.13; }),
                                where + "a line of kind " + std::to_string(static_cast<int>(line.kind)) + " ends in the air");
    for (const ServiceLine& line : plan.lines)
      for (std::size_t i = 1; i < line.points.size(); ++i)
        WIRE_TEST_EXPECT_ORACLE(flat(ScaleVec(line.points[i - 1] + line.points[i], 0.5), stand.point) > stand.pole_radius_m &&
                                    flat(line.points[i], stand.point) > stand.pole_radius_m,
                                where + "a line of kind " + std::to_string(static_cast<int>(line.kind)) + " goes through the pole");
    const auto on_wall = [](const ServicePart& part) {
      return part.kind == ServicePartKind::kCabinet || part.kind == ServicePartKind::kProtector || part.kind == ServicePartKind::kSaddle;
    };
    WIRE_TEST_EXPECT_ORACLE(lines_of(plan, "low", ServiceLineKind::kConduit).empty() && std::ranges::none_of(plan.parts, on_wall),
                            where + "what belongs on a wall hangs on the pole");
    for (const ServicePart& part : plan.parts)
      WIRE_TEST_EXPECT_ORACLE(std::abs(Length(part.along) - 1.0) < 1e-6 && std::abs(Dot(part.along, part.up)) < 0.99,
                              where + "a part of kind " + std::to_string(static_cast<int>(part.kind)) + " faces nowhere");

    ServiceTarget tall = target;
    tall.entries.front() = house("low", x, 14.0).entries.front();
    WIRE_TEST_EXPECT_ORACLE(plan_service_lines(state.view(), {tall}, kRules, plan.choices).choices.at("low").entry == 0,
                            where + "the house keeps its pole though a line reaches its wall");
  }
  return true;
}

void register_service_line_tests(test_registry::TestRegistry& tests) {
  test_registry::AddTest(tests, "C942_ServiceLines_FromTheNearestPole",
                         "A house gets power from the pole and the telephone from the line beside it, and nothing saved changes",
                         "Invariant", false, C942_a_house_by_a_pole_is_served_from_it);
  test_registry::AddTest(tests, "C946_ServiceLines_LeaveTheSpanBetweenPoles",
                         "A house between two poles gets its lines from the span right before it", "Invariant", false,
                         C946_a_house_between_poles_is_served_from_the_span);
  test_registry::AddTest(tests, "C943_ServiceLines_KeepClear",
                         "Lines are not too long or low, and go through no house", "Boundary", false,
                         C943_a_service_line_keeps_clear);
  test_registry::AddTest(tests, "C944_ServiceLines_StayWithTheirPole",
                         "A line moves to another pole only where that gains enough", "Invariant", false,
                         C944_a_service_line_stays_with_its_pole);
  test_registry::AddTest(tests, "C949_ServiceLines_NothingInTheAir",
                         "Both ends of every piece of a line to a house are held, and nothing goes into the wall", "Invariant",
                         false, C949_nothing_of_a_service_line_hangs_in_the_air);
  test_registry::AddTest(tests, "C947_ServiceLines_HangLoose",
                         "Lines to houses hang by 1.5 to 4 percent of their length, not all alike", "Boundary", false,
                         C947_a_service_line_hangs_loose);
  test_registry::AddTest(tests, "C956_ServiceLines_OwnPole",
                         "A house whose walls no line reaches gets one at a small pole on its lot, and only such a house", "Boundary",
                         false, C956_a_house_out_of_reach_has_a_pole_of_its_own);
}

WIRE_REGISTER_TEST_SUITE(register_service_line_tests);

} // namespace
