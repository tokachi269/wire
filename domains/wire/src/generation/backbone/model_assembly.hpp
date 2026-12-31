#pragma once

#include "row_representation.hpp"

#include "city/wire/core_state.hpp"
#include "city/wire/core_view.hpp"

#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace city::wire::generation::backbone {

[[nodiscard]] VisualModelInstance place_line_model(const ModelAssemblyPart& part,
    const Vec3d& position, const Vec3d& tangent, const Vec3d& toward, std::string key);

// The socket a pole top holds the ground wire by.
inline constexpr std::string_view kGroundWireSocket = "peak_tip";
[[nodiscard]] bool edge_carries_ground_wire(const CoreView& view, const SavedBackboneEdge& edge);

[[nodiscard]] std::optional<Vec3d> pole_model_socket(const CoreState& state, const Pole& pole, std::string_view name);

// The poles an edit touched. Instances, rows and endpoint fixtures each belong
// to one Pole, so naming the poles is enough to derive just that share. No
// scope means every pole, which is what a load or a full regeneration needs.
using ModelPoleScope = std::unordered_set<ObjectId>;

struct ResolvedEndpointPlacement {
  Transformd fixture_root{};
  Vec3d wire_endpoint{};
};

struct RowFixtureContext {
  const Pole* pole = nullptr;
  DerivedBackboneRowKey row_key{};
  ObjectId bundle_id = kInvalidObjectId;
  BundleTemplateId bundle_template_id = kInvalidBundleTemplateId;
  ModelAssemblyTemplateId assembly_id = kInvalidModelAssemblyTemplateId;
  double layout_yaw_deg = 0.0;
  struct Member {
    ObjectId port_id = kInvalidObjectId;
    std::vector<ObjectId> port_ids{};
    std::size_t lane_index = 0;
    int placement_band_id = 0;
    double edge_lateral_offset_m = 0.0;
    bool placement_explicit = false;
    double bundle_lateral_m = 0.0;
    double phase_spacing_m = 0.0;
  };
  std::vector<Member> members{};
};

struct RowFixtureContexts {
  struct Endpoint {
    ObjectId port_id = kInvalidObjectId;
    DerivedBackboneRowKey row_key{};
    ObjectId bundle_id = kInvalidObjectId;
    std::size_t lane_index = 0;
  };
  std::vector<RowFixtureContext> rows{};
  std::vector<Endpoint> endpoints{};
};

// One pass resolves many drop wires. Building the rows and indexing the placed
// instances once keeps the pass from walking the whole world per wire.
struct RowLeadSupportScratch {
  bool built = false;
  RowFixtureContexts contexts{};
  std::unordered_map<std::string, const VisualModelInstance*> instance_by_key{};
  std::unordered_map<ObjectId, std::vector<std::size_t>> rows_by_port{};
};

struct RowFixturePlacementPlan {
  bool available = false;
  double placement_height_m = 0.0;
  Transformd root{};
  Vec3d rigid_offset_world{};
  // Signed by the side of the pole the arm is on; zero for a row without one.
  double arm_reach_m = 0.0;
  double seat_shift_m = 0.0;
  bool carries_arm = false;
  bool on_shaft = false;
  // How far out of true the arm was bolted on, and the clamp on the arm.
  double arm_turn_deg = 0.0;
  double arm_tilt_deg = 0.0;
  double clamp_turn_deg = 0.0;
};

struct FixturePlacementPlan {
  double down_offset_m = 0.0;
  RowFixturePlacementPlan row_fixture{};
  Transformd endpoint_fixture_root{};
  Vec3d wire_endpoint{};
};

using FixturePlacementPlanByPort = std::unordered_map<ObjectId, FixturePlacementPlan>;

[[nodiscard]] double endpoint_down_offset(const CoreView& view, const EndpointLayoutRule& endpoint);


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
    const VisualModelInstanceCache& model_instances, const ModelPoleScope* scope,
    RowLeadSupportScratch& scratch);

[[nodiscard]] EditResult<FixturePlacementPlanByPort> fixture_placement_plan_from_rules(
    const CoreState& state, const std::vector<SpanLayoutRule>& rules,
    const ModelPoleScope* scope = nullptr);

[[nodiscard]] EditResult<FixturePlacementPlanByPort> fixture_placement_plan_from_cache_with_rules(
    const CoreState& state, const std::vector<SpanLayoutRule>& rules,
    const ModelPoleScope* scope = nullptr);

[[nodiscard]] EditResult<FixturePlacementPlanByPort> fixture_placement_plan_from_cache(
    const CoreState& state, const ModelPoleScope* scope = nullptr);

// The poles whose model instances an edit to these spans can change. A Pole
// reads its own ports and the fixture plan of the spans that end on it, and
// nothing beyond, so the endpoints of the changed spans close the set.
[[nodiscard]] ModelPoleScope model_pole_scope(const CoreState& state,
                                              const std::vector<ObjectId>& span_ids);

// Those of the poles that would carry other devices than they do.
[[nodiscard]] std::vector<ObjectId> poles_to_dress_again(const CoreState& state, const std::vector<ObjectId>& pole_ids);

// Produces generic model instances from Pole, saved row, and Port ownership.
// The result is derived runtime output and never creates topology objects.
[[nodiscard]] EditResult<VisualModelInstanceCache> materialize_model_assemblies(
    const CoreState& state, const FixturePlacementPlanByPort& fixture_plan,
    const ModelPoleScope* scope = nullptr);

[[nodiscard]] EditResult<VisualModelInstanceCache> materialize_model_assemblies(
    const CoreState& state, const std::vector<SpanLayoutRule>& rules,
    const ModelPoleScope* scope = nullptr);

} // namespace city::wire::generation::backbone
