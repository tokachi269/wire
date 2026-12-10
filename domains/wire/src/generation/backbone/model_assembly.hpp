#pragma once

#include "city/wire/core_state.hpp"
#include "city/wire/core_view.hpp"

#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace city::wire::generation::backbone {

[[nodiscard]] VisualModelInstance place_line_model(const ModelAssemblyPart& part,
    const Vec3d& position, const Vec3d& tangent, const Vec3d& toward, std::string key);

[[nodiscard]] std::optional<Vec3d> pole_model_socket(const CoreState& state, const Pole& pole, std::string_view name);

struct ResolvedEndpointPlacement {
  Transformd fixture_root{};
  Vec3d wire_endpoint{};
};

struct RowFixturePlacementPlan {
  bool available = false;
  double placement_height_m = 0.0;
  Transformd root{};
  Vec3d rigid_offset_world{};
};

struct FixturePlacementPlan {
  double down_offset_m = 0.0;
  RowFixturePlacementPlan row_fixture{};
  Transformd endpoint_fixture_root{};
  Vec3d wire_endpoint{};
};

using FixturePlacementPlanByPort = std::unordered_map<ObjectId, FixturePlacementPlan>;

struct PoleDecorationPlacement {
  const ModelAssemblyTemplate* assembly = nullptr;
  // The pole transform turned to the layout yaw of the row the decoration
  // taps, so it hangs off the same side of the pole as the fittings the wires
  // land on instead of pointing along the route.
  Transformd root{};
};

// Picks the pole decoration this pole wears, with a null assembly when it
// wears none. Model instances and the drop wires that land on them are built
// in different translation units, so both have to ask here.
[[nodiscard]] PoleDecorationPlacement pole_decoration_for(const CoreView& view, const Pole& pole);

[[nodiscard]] double endpoint_down_offset(const EndpointLayoutRule& endpoint);


// Resolves the endpoint-fixture root and its exported wire point from one
// placement chain. A row fixture may contribute position through its explicit
// endpoint mount socket; endpoint orientation remains the Port PoleFrame.
[[nodiscard]] EditResult<ResolvedEndpointPlacement> resolve_endpoint_placement(
    const CoreState& state, const Port& port, double down_offset_m = 0.0);

// Resolves the generic endpoint fixture attached to a backbone Port. Ports without
// an endpoint assembly keep their authoritative position unchanged.
[[nodiscard]] EditResult<Vec3d> resolve_model_assembly_wire_socket(const CoreState& state,
                                                                   const Port& port,
                                                                   double down_offset_m = 0.0);

// World position of the fitting that holds a drop wire part way down, when the
// row assembly this Port hangs from carries a socket named after the drop
// wire's connect socket. Drop wires are built in another translation unit, so
// they have to ask here. An absent socket is not an error: most rows carry none.
[[nodiscard]] EditResult<std::optional<Vec3d>> resolve_row_lead_support(
    const CoreState& state, const Port& port, const std::string& connect_socket_name,
    const VisualModelInstanceCache& model_instances);

[[nodiscard]] EditResult<FixturePlacementPlanByPort> fixture_placement_plan_from_rules(
    const CoreState& state, const std::vector<SpanLayoutRule>& rules);

[[nodiscard]] EditResult<FixturePlacementPlanByPort> fixture_placement_plan_from_cache_with_rules(
    const CoreState& state, const std::vector<SpanLayoutRule>& rules);

[[nodiscard]] EditResult<FixturePlacementPlanByPort> fixture_placement_plan_from_cache(
    const CoreState& state);

// Produces generic model instances from Pole, saved row, and Port ownership.
// The result is derived runtime output and never creates topology objects.
[[nodiscard]] EditResult<VisualModelInstanceCache> materialize_model_assemblies(
    const CoreState& state, const FixturePlacementPlanByPort& fixture_plan);

[[nodiscard]] EditResult<VisualModelInstanceCache> materialize_model_assemblies(
    const CoreState& state, const std::vector<SpanLayoutRule>& rules);

} // namespace city::wire::generation::backbone
