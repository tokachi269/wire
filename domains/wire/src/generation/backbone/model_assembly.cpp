#include "model_assembly.hpp"

#include "emit_shared.hpp"
#include "mount_graph.hpp"
#include "model_placement_rules.hpp"
#include "row_representation.hpp"
#include "route_support.hpp"

#include "../../support/hash_mix.hpp"
#include "../../support/instrumentation.hpp"

#include "city/wire/coord_utils.hpp"
#include "city/wire/line_fitting.hpp"
#include "city/wire/support/numeric_tolerances.hpp"
#include "city/wire/core_view.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <numbers>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_set>
#include <utility>
#include <vector>

namespace city::wire::generation::backbone {
namespace {

constexpr double kPi = 3.14159265358979323846;

struct Matrix3 {
  double m[3][3]{};
};

struct PortFixtureContext {
  const Pole* pole = nullptr;
  const ModelAssemblyTemplate* assembly = nullptr;
  const ModelAssemblyTemplate* row_assembly = nullptr;
  double layout_yaw_deg = 0.0;
};

Matrix3 matrix_from_euler(const Vec3d& euler_deg) {
  const Vec3d x = RotateEulerXYZDeg({1.0, 0.0, 0.0}, euler_deg);
  const Vec3d y = RotateEulerXYZDeg({0.0, 1.0, 0.0}, euler_deg);
  const Vec3d z = RotateEulerXYZDeg({0.0, 0.0, 1.0}, euler_deg);
  return {{{x.x, y.x, z.x}, {x.y, y.y, z.y}, {x.z, y.z, z.z}}};
}

Matrix3 matrix_from_frame(const PoleFrame& frame) {
  return {{{frame.forward.x, frame.lateral.x, frame.up.x},
           {frame.forward.y, frame.lateral.y, frame.up.y},
           {frame.forward.z, frame.lateral.z, frame.up.z}}};
}

Matrix3 multiply(const Matrix3& a, const Matrix3& b) {
  Matrix3 out{};
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      for (int k = 0; k < 3; ++k) {
        out.m[row][column] += a.m[row][k] * b.m[k][column];
      }
    }
  }
  return out;
}

Vec3d multiply(const Matrix3& matrix, const Vec3d& value) {
  return {
      matrix.m[0][0] * value.x + matrix.m[0][1] * value.y + matrix.m[0][2] * value.z,
      matrix.m[1][0] * value.x + matrix.m[1][1] * value.y + matrix.m[1][2] * value.z,
      matrix.m[2][0] * value.x + matrix.m[2][1] * value.y + matrix.m[2][2] * value.z,
  };
}

Vec3d euler_from_matrix(const Matrix3& matrix) {
  const double y = std::asin(std::clamp(-matrix.m[2][0], -1.0, 1.0));
  const double cos_y = std::cos(y);
  double x = 0.0;
  double z = 0.0;
  if (std::abs(cos_y) > kUnitlessTolerance) {
    x = std::atan2(matrix.m[2][1], matrix.m[2][2]);
    z = std::atan2(matrix.m[1][0], matrix.m[0][0]);
  } else {
    x = std::atan2(-matrix.m[1][2], matrix.m[1][1]);
  }
  constexpr double kDegrees = 180.0 / kPi;
  return {x * kDegrees, y * kDegrees, z * kDegrees};
}

Transformd transform_from_frame(const PoleFrame& frame, const Vec3d& position) {
  Transformd out{};
  out.position = position;
  out.rotation_euler_deg = euler_from_matrix(matrix_from_frame(frame));
  return out;
}

void hash_bytes(std::uint64_t* hash, const void* data, std::size_t size) {
  const auto* bytes = static_cast<const unsigned char*>(data);
  for (std::size_t i = 0; i < size; ++i) {
    *hash ^= bytes[i];
    *hash *= 1099511628211ull;
  }
}

void hash_u64(std::uint64_t* hash, std::uint64_t value) {
  hash_bytes(hash, &value, sizeof(value));
}

void hash_double(std::uint64_t* hash, double value) {
  hash_u64(hash, std::bit_cast<std::uint64_t>(value));
}

std::uint64_t content_version(ModelAssemblyTemplateId assembly_id,
                              const ModelAssemblyPart& part,
                              const Transformd& world_transform) {
  std::uint64_t hash = 1469598103934665603ull;
  hash_u64(&hash, assembly_id);
  hash_u64(&hash, part.part_id);
  hash_u64(&hash, part.descriptor_version);
  hash_bytes(&hash, part.model_key.data(), part.model_key.size());
  hash_double(&hash, world_transform.position.x);
  hash_double(&hash, world_transform.position.y);
  hash_double(&hash, world_transform.position.z);
  hash_double(&hash, world_transform.rotation_euler_deg.x);
  hash_double(&hash, world_transform.rotation_euler_deg.y);
  hash_double(&hash, world_transform.rotation_euler_deg.z);
  hash_double(&hash, world_transform.scale.x);
  hash_double(&hash, world_transform.scale.y);
  hash_double(&hash, world_transform.scale.z);
  return hash == 0 ? 1 : hash;
}

std::vector<ConnectionCategory> connect_socket_categories(const ModelAssemblyTemplate& assembly) {
  std::vector<ConnectionCategory> out{};
  for (const ModelAssemblyPart& part : assembly.parts) {
    for (const ModelAssemblySocket& socket : part.sockets) {
      const auto connection = connection_socket(socket.name);
      if (connection && std::ranges::find(out, connection->category) == out.end()) {
        out.push_back(connection->category);
      }
    }
  }
  return out;
}

// Fittings are modelled for lines on the negative lateral side of the pole.
bool lines_lean_other_way(const CoreView& view, const Pole& pole, double layout_yaw_deg) {
  const SavedBackboneNode* node = view.backbone_node_for_pole(pole.id);
  if (node == nullptr) return false;
  const PoleFrame frame = BuildPoleFrame(pole.world_transform, layout_yaw_deg);
  double lean_m = 0.0;
  for (const SavedBackbonePortBinding* binding : view.backbone_port_bindings_for_node(node->node_id)) {
    const Port* port = view.ports().find(binding->port_id);
    if (port != nullptr) lean_m += WorldPointToLocal(frame, port->world_position).y;
  }
  return lean_m > kLengthToleranceM;
}

// A row at a corner looks between its two lines, which is along neither street.
// The short lines of a pole cross one, so the longest runs along it.
double street_yaw_deg(const CoreView& view, const SavedBackboneNode& node, double row_yaw_deg) {
  const auto edges = view.backbone_index().node_edges.find(node.node_id);
  if (edges == view.backbone_index().node_edges.end() || edges->second.empty()) return row_yaw_deg;
  Vec3d way{};
  for (const auto edge_id : edges->second) {
    const SavedBackboneEdge* edge = view.backbone_edge(edge_id);
    if (edge == nullptr) continue;
    const SavedBackboneNode* other = view.backbone_node(edge->node_a == node.node_id ? edge->node_b : edge->node_a);
    if (other == nullptr) continue;
    const Vec3d to_other = other->position - node.position;
    if (std::hypot(to_other.x, to_other.y) > std::hypot(way.x, way.y)) way = to_other;
  }
  if (way.x == 0.0 && way.y == 0.0) return row_yaw_deg;
  const double along_deg = std::atan2(way.y, way.x) * 180.0 / std::numbers::pi;
  // Either way along the street will do, so the side of the pole stays that of the row.
  return row_yaw_deg + std::remainder(along_deg - row_yaw_deg, 180.0);
}

// Yaw for the row this decoration taps, or nullopt unless every kind of
// line it ties to lands on the pole. A device that taps nothing is there for
// the street.
// A pole may carry rows at two angles, so the lowest bundle and lane decide
// instead of the stored binding order.
std::optional<double> decoration_target_yaw_deg(const CoreView& view,
                                                const Pole& pole,
                                                const ModelAssemblyTemplate& assembly) {
  const SavedBackboneNode* node = view.backbone_node_for_pole(pole.id);
  if (node == nullptr) {
    return std::nullopt;
  }
  const std::vector<ConnectionCategory> categories = connect_socket_categories(assembly);
  std::set<ConnectionCategory> present{};
  const SavedBackbonePortBinding* chosen = nullptr;
  for (const SavedBackbonePortBinding* held : view.backbone_port_bindings_for_node(node->node_id)) {
    const SavedBackbonePortBinding& binding = *held;
    const auto bundle_it = view.bundle_templates().find(binding.bundle_template_id);
    if (bundle_it == view.bundle_templates().end()) {
      continue;
    }
    if (!categories.empty() && std::ranges::find(categories, bundle_it->second.category) == categories.end()) {
      continue;
    }
    present.insert(bundle_it->second.category);
    if (chosen == nullptr ||
        std::tie(binding.bundle_template_id, binding.lane_index) <
            std::tie(chosen->bundle_template_id, chosen->lane_index)) {
      chosen = &binding;
    }
  }
  if (chosen == nullptr || (!categories.empty() && present.size() < categories.size())) {
    return std::nullopt;
  }
  return categories.empty() ? street_yaw_deg(view, *node, chosen->layout_yaw_deg) : chosen->layout_yaw_deg;
}

EditResult<PortFixtureContext> port_fixture_context(const CoreState& state, const Port& port) {
  EditResult<PortFixtureContext> out{};
  const CoreView view = state.view();
  const Pole* pole = view.poles().find(port.owner_pole_id);
  if (pole == nullptr) {
    out.ok = true;
    return out;
  }
  const std::vector<const SavedBackbonePortBinding*> bindings =
      view.backbone_port_bindings_for_port(port.id);
  if (bindings.empty()) {
    out.ok = true;
    return out;
  }

  std::optional<ModelAssemblyTemplateId> assembly_id{};
  std::optional<ModelAssemblyTemplateId> row_assembly_id{};
  double layout_yaw_deg = bindings.front()->layout_yaw_deg;
  for (const SavedBackbonePortBinding* binding : bindings) {
    const auto bundle_it = view.bundle_templates().find(binding->bundle_template_id);
    if (bundle_it == view.bundle_templates().end()) {
      out.error = "model assembly unsupported: Port binding bundle template is missing";
      return out;
    }
    ModelAssemblyTemplateId candidate = kInvalidModelAssemblyTemplateId;
    ModelAssemblyTemplateId row_candidate = kInvalidModelAssemblyTemplateId;
    for (const ModelPlacementRule& rule : placement_rules_from_bundle_template(bundle_it->second)) {
      if (rule.kind == ModelPlacementRuleKind::kAtEndpoint) {
        candidate = rule.assembly_id;
      } else if (rule.kind == ModelPlacementRuleKind::kAtRow) {
        row_candidate = rule.assembly_id;
      }
    }
    if (assembly_id.has_value() && candidate != *assembly_id) {
      out.error = "model assembly unsupported: shared Port resolves different endpoint assemblies";
      return out;
    }
    if (row_assembly_id.has_value() && row_candidate != *row_assembly_id) {
      out.error = "model assembly unsupported: shared Port resolves different row assemblies";
      return out;
    }
    if (std::abs(binding->layout_yaw_deg - layout_yaw_deg) > kStrictAngleToleranceDeg) {
      out.error = "model assembly unsupported: shared Port resolves different row frames";
      return out;
    }
    assembly_id = candidate;
    row_assembly_id = row_candidate;
  }
  if (row_assembly_id.has_value() && *row_assembly_id != kInvalidModelAssemblyTemplateId) {
    const auto row_it = view.model_assembly_templates().find(*row_assembly_id);
    if (row_it == view.model_assembly_templates().end()) {
      out.error = "model assembly unsupported: row assembly is missing";
      return out;
    }
    out.value.row_assembly = &row_it->second;
  }
  if (assembly_id.has_value() && *assembly_id != kInvalidModelAssemblyTemplateId) {
    const auto assembly_it = view.model_assembly_templates().find(*assembly_id);
    if (assembly_it == view.model_assembly_templates().end() || !assembly_it->second.wire_socket.has_value()) {
      out.error = "model assembly unsupported: endpoint assembly or wire socket is missing";
      return out;
    }
    out.value.assembly = &assembly_it->second;
  }
  out.value.pole = pole;
  out.value.layout_yaw_deg = layout_yaw_deg;
  out.ok = true;
  return out;
}

EditResult<Transformd> resolve_model_part_world_transform(const CoreState& state,
                                                          const Pole& pole,
                                                          const PoleFrame& frame,
                                                          double placement_height_m,
                                                          const Transformd& owner_root,
                                                          const Vec3d& owner_offset_world,
                                                          const ModelAssemblyPart& part,
                                                          double arm_reach_m = 0.0) {
  EditResult<Transformd> out{};
  Transformd fitted = part.local_transform;
  Transformd part_root = owner_root;
  if (part.fit_mode == ModelFitMode::kPoleHeight || part.fit_mode == ModelFitMode::kUnitPoleHeight) {
    double height_scale = pole.height_m;
    if (part.fit_mode == ModelFitMode::kPoleHeight) {
      const auto pole_type = state.view().pole_types().find(pole.pole_type_id);
      if (pole_type == state.view().pole_types().end() || pole_type->second.default_height_m <= kLengthToleranceM) {
        out.error = "model assembly unsupported: pole height fit requires a valid PoleType default height";
        return out;
      }
      height_scale /= pole_type->second.default_height_m;
    }
    fitted.position.z *= height_scale;
    fitted.scale.z *= height_scale;
  } else if (part.fit_mode == ModelFitMode::kPoleRadial) {
    const double radius = state.view().pole_radius_at_height_m(pole, placement_height_m);
    part_root.position = LocalPointToWorld(frame, {0.0, 0.0, placement_height_m});
    fitted.scale.x *= radius;
    fitted.scale.y *= radius;
  } else if (part.fit_mode == ModelFitMode::kPoleSurface) {
    // On the pole surface, which is a place, not a distance to add to wherever
    // the fixture already sits. Adding a radius along the forward axis slid the
    // part down the route, away from the cable it holds. A fixture already
    // clear of the shaft is on the surface it mounts to and does not move.
    const Vec3d seat = owner_root.position + owner_offset_world;
    Vec3d outward = seat - LocalPointToWorld(frame, {0.0, 0.0, placement_height_m});
    outward.z = 0.0;
    const double reach = std::sqrt(outward.x * outward.x + outward.y * outward.y);
    const double radius = state.view().pole_radius_at_height_m(pole, placement_height_m);
    part_root.position = reach > kLengthToleranceM
        ? seat + ScaleVec(outward, std::max(0.0, radius - reach) / reach)
        : seat + ScaleVec(frame.forward, radius);
  } else if (part.fit_mode == ModelFitMode::kPoleArm) {
    PoleFrame arm = frame;
    if (arm_reach_m < 0.0) {
      arm.forward = ScaleVec(frame.forward, -1.0);
      arm.lateral = ScaleVec(frame.lateral, -1.0);
    }
    part_root = transform_from_frame(arm, LocalPointToWorld(frame, {0.0, 0.0, placement_height_m}));
    fitted.scale.y *= std::abs(arm_reach_m);
  } else if (part.fit_mode == ModelFitMode::kPoleShaft) {
    PoleFrame side = frame;
    if (arm_reach_m < 0.0) {
      side.forward = ScaleVec(frame.forward, -1.0);
      side.lateral = ScaleVec(frame.lateral, -1.0);
    }
    part_root = transform_from_frame(side, LocalPointToWorld(frame, {0.0, 0.0, placement_height_m}));
    fitted.position.y += state.view().pole_radius_at_height_m(pole, placement_height_m);
  } else {
    part_root.position = part_root.position + owner_offset_world;
  }
  out.value = compose_mount_transform(part_root, fitted);
  out.ok = true;
  return out;
}

const ModelAssemblySocket* socket_for(const ModelAssemblyTemplate& assembly,
                                      const AssemblySocketRef& ref,
                                      const ModelAssemblyPart** part_out) {
  for (const ModelAssemblyPart& part : assembly.parts) {
    if (part.part_id != ref.part_id) {
      continue;
    }
    for (const ModelAssemblySocket& socket : part.sockets) {
      if (socket.name == ref.socket_name) {
        if (part_out != nullptr) {
          *part_out = &part;
        }
        return &socket;
      }
    }
  }
  return nullptr;
}

EditResult<Vec3d> resolve_part_socket_world(const Transformd& part_world,
                                            const ModelAssemblySocket& socket) {
  MountGraphNode node{};
  node.node = 0;
  node.parent.kind = MountRefKind::kPoleFrame;
  node.parent.anchor_transform = part_world;
  MountGraphSocket graph_socket{};
  graph_socket.name = socket.name;
  graph_socket.local_transform.position = socket.local_position;
  node.sockets.push_back(std::move(graph_socket));
  const EditResult<Transformd> socket_world = resolve_mount_socket({node}, 0, socket.name);
  EditResult<Vec3d> out{};
  if (!socket_world.ok) {
    out.error = socket_world.error;
    return out;
  }
  out.value = socket_world.value.position;
  out.ok = true;
  return out;
}

const ModelAssemblyPart* part_fitted(const ModelAssemblyTemplate& assembly, ModelFitMode mode) {
  const auto it = std::ranges::find(assembly.parts, mode, &ModelAssemblyPart::fit_mode);
  return it == assembly.parts.end() ? nullptr : &*it;
}

bool has_arm(const ModelAssemblyTemplate& assembly) {
  return part_fitted(assembly, ModelFitMode::kPoleArm) != nullptr;
}

bool holds_leads(const ModelAssemblyPart& part) {
  return std::ranges::any_of(part.sockets, [](const ModelAssemblySocket& socket) {
    return socket.name.starts_with("lead_");
  });
}

bool holds_ground_wire(const ModelAssemblyPart& part) {
  return std::ranges::any_of(part.sockets, [](const ModelAssemblySocket& socket) {
    return socket.name == kGroundWireSocket;
  });
}

// Whatever hangs on an arm goes with it, so a wire never leaves its clamp.
Transformd bolted_on(const Transformd& world, const RowFixturePlacementPlan& row) {
  const Matrix3 square = matrix_from_euler(row.root.rotation_euler_deg);
  Matrix3 back{};
  for (std::size_t r = 0; r < 3; ++r) {
    for (std::size_t c = 0; c < 3; ++c) back.m[r][c] = square.m[c][r];
  }
  const Matrix3 turn = multiply(multiply(square, matrix_from_euler({row.arm_tilt_deg, 0.0, row.arm_turn_deg})), back);
  Transformd out = world;
  out.position = row.root.position + multiply(turn, world.position - row.root.position);
  out.rotation_euler_deg = euler_from_matrix(multiply(turn, matrix_from_euler(world.rotation_euler_deg)));
  return out;
}

constexpr auto kEveryPart = [](const ModelAssemblyPart&) { return true; };

// A radial band goes all the way round, so rows leaving at other angles share it.
using RadialBands = std::set<std::tuple<ObjectId, ModelAssemblyTemplateId, std::uint32_t, double>>;

void append_instances(const CoreState& state, const Pole& pole, double placement_height_m,
                      const ModelAssemblyTemplate& assembly, const Transformd& root,
                      const Vec3d& rigid_offset_world,
                      const std::string& key_prefix, VisualModelInstanceCache* cache,
                      std::string* error, const auto& used, const RowFixturePlacementPlan* row = nullptr,
                      RadialBands* bands = nullptr) {
  for (const ModelAssemblyPart& part : assembly.parts) {
    if (!used(part)) continue;
    if (bands != nullptr && part.fit_mode == ModelFitMode::kPoleRadial &&
        !bands->emplace(pole.id, assembly.id, part.part_id, placement_height_m).second) continue;
    const PoleFrame frame = BuildPoleFrame(pole.world_transform, root.rotation_euler_deg.z);
    const EditResult<Transformd> world =
        resolve_model_part_world_transform(state, pole, frame, placement_height_m, root, rigid_offset_world, part,
                                           row == nullptr ? 0.0 : row->arm_reach_m);
    if (!world.ok) {
      *error = world.error;
      return;
    }
    VisualModelInstance instance{};
    instance.stable_key = key_prefix + ":" + std::to_string(assembly.id) + ":" +
                          std::to_string(part.part_id);
    instance.owner_pole_id = pole.id;
    instance.model_key = part.model_key;
    instance.world_transform =
        row == nullptr || part.fit_mode == ModelFitMode::kPoleRadial ? world.value : bolted_on(world.value, *row);
    instance.content_version = content_version(assembly.id, part, instance.world_transform);
    cache->instances.push_back(std::move(instance));
  }
}

EditResult<double> row_lateral_position(const CoreState& state,
                                        const RowFixtureContext& row) {
  EditResult<double> out{};
  const CoreView view = state.view();
  const auto pole_type_it = view.pole_types().find(row.pole->pole_type_id);
  if (pole_type_it == view.pole_types().end() || row.members.empty()) {
    out.error = "model assembly unsupported: row placement definition is missing";
    return out;
  }
  const bool placement_explicit = row.members.front().placement_explicit;
  const bool uses_lane_bands = !placement_explicit && std::any_of(
      row.members.begin() + 1, row.members.end(), [&](const RowFixtureContext::Member& member) {
        return member.placement_band_id != row.members.front().placement_band_id;
      });
  double sum = 0.0;
  for (const RowFixtureContext::Member& member : row.members) {
    const auto band_it = std::find_if(
        pole_type_it->second.port_bands.begin(), pole_type_it->second.port_bands.end(),
        [&](const PortPlacementBand& band) { return band.band_id == member.placement_band_id; });
    if (band_it == pole_type_it->second.port_bands.end()) {
      out.error = "model assembly unsupported: row placement band is missing";
      return out;
    }
    const double lane_offset = uses_lane_bands
                                   ? 0.0
                                   : LaneOffset(member.lane_index,
                                                static_cast<int>(row.members.size()),
                                                member.phase_spacing_m);
    const double placement_lateral = placement_explicit
                                         ? SeatedLateralM(view.variation_settings(), row.pole->world_transform.position,
                                                          band_it->category, member.bundle_lateral_m)
                                         : band_it->lateral_center_m;
    sum += placement_lateral + lane_offset + member.edge_lateral_offset_m;
  }
  out.value = sum / static_cast<double>(row.members.size());
  out.ok = true;
  return out;
}

bool in_scope(const ModelPoleScope* scope, ObjectId pole_id) {
  return scope == nullptr || scope->contains(pole_id);
}

std::string row_key_text(const DerivedBackboneRowKey& row_key) {
  std::ostringstream out;
  out << row_key.node_id << ":" << row_key.edge_a << ":" << row_key.edge_b;
  return out.str();
}

EditResult<RowFixtureContexts> row_fixture_contexts(const CoreState& state,
                                                   const ModelPoleScope* scope = nullptr) {
  EditResult<RowFixtureContexts> out{};
  const CoreView view = state.view();
  // Every binding looked for its row and its endpoint by scanning the ones
  // already built, which costs the square of the world's rows.
  using endpoint_key = std::tuple<ObjectId, ObjectId, ObjectId, ObjectId, std::size_t>;
  using row_key = std::tuple<ObjectId, ObjectId, ObjectId, ObjectId, ObjectId>;
  std::map<endpoint_key, std::size_t> endpoint_index{};
  std::map<row_key, std::size_t> row_index{};
  // Only the bindings at the scope's poles survive the filter below, so they
  // are gathered through the index rather than by reading the world's.
  const auto& all_bindings = view.backbone().port_bindings;
  std::vector<std::size_t> binding_positions{};
  if (scope == nullptr) {
    binding_positions.resize(all_bindings.size());
    for (std::size_t index = 0; index < all_bindings.size(); ++index) {
      binding_positions[index] = index;
    }
  } else {
    for (const ObjectId pole_id : *scope) {
      const auto ports = view.relation_index().ports_by_pole.find(pole_id);
      if (ports == view.relation_index().ports_by_pole.end()) continue;
      for (const ObjectId port_id : ports->second) {
        const auto positions = view.backbone_index().port_bindings_by_port.find(port_id);
        if (positions == view.backbone_index().port_bindings_by_port.end()) continue;
        for (const std::size_t position : positions->second) {
          if (position < all_bindings.size()) binding_positions.push_back(position);
        }
      }
    }
    std::sort(binding_positions.begin(), binding_positions.end());
    binding_positions.erase(std::unique(binding_positions.begin(), binding_positions.end()),
                            binding_positions.end());
  }
  for (const std::size_t binding_position : binding_positions) {
    const SavedBackbonePortBinding& binding = all_bindings[binding_position];
    const Port* port = view.ports().find(binding.port_id);
    const Pole* pole = port == nullptr ? nullptr : view.poles().find(port->owner_pole_id);
    const auto bundle_it = view.bundle_templates().find(binding.bundle_template_id);
    if (port == nullptr || pole == nullptr || bundle_it == view.bundle_templates().end() ||
        !in_scope(scope, pole->id)) {
      continue;
    }
    instrumentation::count_row_binding_visit();
    const SavedBackboneEdgeBundle* edge_bundle =
        view.backbone_edge_bundle(binding.edge_bundle_id);
    const SavedBackboneEdge* edge =
        edge_bundle == nullptr ? nullptr : view.backbone_edge(edge_bundle->edge_id);
    const Bundle* bundle =
        edge_bundle == nullptr ? nullptr : view.bundles().find(edge_bundle->bundle_id);
    if (edge_bundle == nullptr || edge == nullptr || bundle == nullptr) {
      out.error = "model assembly unsupported: row source bundle is missing";
      return out;
    }
    const EditResult<EndpointRowRepresentation> representation =
        DeriveEndpointRowRepresentation(state, binding);
    if (!representation.ok) {
      out.error = representation.error;
      return out;
    }
    const DerivedBackboneRowKey& derived_row = representation.value.row_key;
    const endpoint_key endpoint_at{derived_row.node_id, derived_row.edge_a, derived_row.edge_b,
                                   edge_bundle->bundle_id, binding.lane_index};
    if (endpoint_index.emplace(endpoint_at, out.value.endpoints.size()).second) {
      out.value.endpoints.push_back(
          {port->id, representation.value.row_key, edge_bundle->bundle_id,
           binding.lane_index});
    }
    ModelAssemblyTemplateId row_assembly_id = kInvalidModelAssemblyTemplateId;
    for (const ModelPlacementRule& rule : placement_rules_from_bundle_template(bundle_it->second)) {
      if (rule.kind == ModelPlacementRuleKind::kAtRow) {
        row_assembly_id = rule.assembly_id;
        break;
      }
    }
    if (row_assembly_id == kInvalidModelAssemblyTemplateId) {
      continue;
    }
    const row_key row_at{pole->id, derived_row.node_id, derived_row.edge_a, derived_row.edge_b,
                         edge_bundle->bundle_id};
    const auto found_row = row_index.find(row_at);
    if (found_row == row_index.end()) {
      row_index.emplace(row_at, out.value.rows.size());
      out.value.rows.push_back({pole, representation.value.row_key,
                                edge_bundle->bundle_id,
                                binding.bundle_template_id, row_assembly_id,
                                binding.layout_yaw_deg,
                                {{port->id, {port->id}, binding.lane_index, binding.placement_band_id,
                                  edge->lateral_offset_m, bundle->placement_explicit,
                                  bundle->lateral_m,
                                  bundle->phase_spacing_m}}});
    } else {
      RowFixtureContext* row_it = &out.value.rows[found_row->second];
      const auto member_it = std::find_if(
          row_it->members.begin(), row_it->members.end(),
          [&](const RowFixtureContext::Member& member) {
            return member.lane_index == binding.lane_index;
          });
      if (member_it == row_it->members.end()) {
        row_it->members.push_back({port->id, {port->id}, binding.lane_index, binding.placement_band_id,
                                   edge->lateral_offset_m, bundle->placement_explicit,
                                   bundle->lateral_m,
                                   bundle->phase_spacing_m});
      } else if (std::find(member_it->port_ids.begin(), member_it->port_ids.end(),
                           port->id) == member_it->port_ids.end()) {
        member_it->port_ids.push_back(port->id);
      }
    }
  }
  std::sort(out.value.endpoints.begin(), out.value.endpoints.end(),
            [](const RowFixtureContexts::Endpoint& a,
               const RowFixtureContexts::Endpoint& b) {
              return std::tie(a.row_key.node_id, a.row_key.edge_a,
                              a.row_key.edge_b,
                              a.bundle_id, a.lane_index, a.port_id) <
                     std::tie(b.row_key.node_id, b.row_key.edge_a,
                              b.row_key.edge_b,
                              b.bundle_id, b.lane_index, b.port_id);
            });
  out.ok = true;
  return out;
}

EditResult<RowFixturePlacementPlan> row_fixture_placement_plan(
    const CoreState& state, const RowFixtureContext& row,
    const FixturePlacementPlanByPort& fixture_plan) {
  EditResult<RowFixturePlacementPlan> out{};
  const CoreView view = state.view();
  if (row.members.empty()) {
    out.error = "model assembly unsupported: row fixture has no members";
    return out;
  }
  const PoleFrame frame = BuildPoleFrame(row.pole->world_transform, row.layout_yaw_deg);
  double height_m = 0.0;
  int placed_member_count = 0;
  for (const RowFixtureContext::Member& member : row.members) {
    const Port* port = view.ports().find(member.port_id);
    if (port == nullptr) {
      out.error = "model assembly unsupported: row fixture port is missing";
      return out;
    }
    const auto plan_it = fixture_plan.find(member.port_id);
    if (plan_it == fixture_plan.end()) {
      continue;
    }
    // Where a line hangs lower on one side of its pole than the other, its arm is
    // the lower one.
    double member_down_offset_m = plan_it->second.down_offset_m;
    for (ObjectId port_id : member.port_ids) {
      const auto peer_plan = fixture_plan.find(port_id);
      if (peer_plan != fixture_plan.end()) {
        member_down_offset_m = std::max(member_down_offset_m, peer_plan->second.down_offset_m);
      }
    }
    height_m += WorldPointToLocal(frame, port->world_position).z - member_down_offset_m;
    placed_member_count += 1;
  }
  if (placed_member_count == 0) {
    out.ok = true;
    return out;
  }
  height_m /= static_cast<double>(placed_member_count);
  const EditResult<double> lateral = row_lateral_position(state, row);
  if (!lateral.ok) {
    out.error = lateral.error;
    return out;
  }
  out.value.available = true;
  out.value.placement_height_m = height_m;
  out.value.root = transform_from_frame(frame, LocalPointToWorld(frame, {0.0, 0.0, height_m}));
  out.value.rigid_offset_world = ScaleVec(frame.lateral, lateral.value);
  out.ok = true;
  return out;
}

} // namespace

bool edge_carries_ground_wire(const CoreView& view, const SavedBackboneEdge& edge) {
  for (const ObjectId node_id : {edge.node_a, edge.node_b}) {
    const SavedBackboneNode* node = view.backbone_node(node_id);
    if (node == nullptr || node->pole_id == kInvalidObjectId) return false;
  }
  const auto rows = view.backbone_index().edge_bundles.find(edge.edge_id);
  return rows != view.backbone_index().edge_bundles.end() &&
         std::ranges::any_of(rows->second, [&](ObjectId row_id) {
           const SavedBackboneEdgeBundle* row = view.backbone_edge_bundle(row_id);
           const Bundle* bundle = row == nullptr ? nullptr : view.bundles().find(row->bundle_id);
           return bundle != nullptr && view.bundle_templates().at(bundle->bundle_template_id).category ==
                                           ConnectionCategory::kHighVoltage;
         });
}

static bool pole_carries_ground_wire(const CoreView& view, const Pole& pole) {
  const SavedBackboneNode* node = view.backbone_node_for_pole(pole.id);
  if (node == nullptr) return false;
  const auto edges = view.backbone_index().node_edges.find(node->node_id);
  return edges != view.backbone_index().node_edges.end() &&
         std::ranges::any_of(edges->second, [&](ObjectId edge_id) {
           const SavedBackboneEdge* edge = view.backbone_edge(edge_id);
           return edge != nullptr && edge_carries_ground_wire(view, *edge);
         });
}

std::optional<Vec3d> pole_model_socket(const CoreState& state, const Pole& pole, std::string_view name) {
  const auto view = state.view();
  const auto& type = view.pole_types().at(pole.pole_type_id);
  const auto assembly = view.model_assembly_templates().find(type.pole_visual_assembly_id);
  if (assembly == view.model_assembly_templates().end()) return {};
  const auto& root = pole.world_transform;
  const auto frame = BuildPoleFrame(root, root.rotation_euler_deg.z);
  for (const auto& part : assembly->second.parts) {
    for (const auto& socket : part.sockets) {
      if (socket.name != name) continue;
      const auto world = resolve_model_part_world_transform(state, pole, frame, 0, root, {}, part);
      if (world.ok) return transform_mount_point(world.value, socket.local_position);
    }
  }
  return {};
}

VisualModelInstance place_line_model(const ModelAssemblyPart& part, const Vec3d& position,
    const Vec3d& tangent, const Vec3d& toward, std::string key) {
  PoleFrame frame{};
  frame.forward = tangent;
  frame.lateral = Cross(toward, tangent);
  if (!Normalize(&frame.lateral)) {
    const Vec3d reference = std::abs(tangent.z) < 0.9 ? WorldUp() : WorldLateral();
    frame.lateral = Cross(reference, tangent);
    Normalize(&frame.lateral);
  }
  frame.up = Cross(tangent, frame.lateral);
  VisualModelInstance instance{};
  instance.stable_key = std::move(key);
  instance.model_key = part.model_key;
  instance.world_transform = transform_from_frame(frame, position);
  instance.content_version = content_version(kInvalidModelAssemblyTemplateId, part, instance.world_transform);
  return instance;
}

// How far a crew's work strays from square to the line and from the drawn height.
constexpr double kDecorationTurnDeg = 16.0;
// What is read from the street, or lights it, is set square to it by eye.
constexpr double kStreetTurnDeg = 3.0;
constexpr double kDecorationRiseM = 0.22;

using PoleDevices = std::map<std::string_view, std::vector<const ModelAssemblyTemplate*>>;

static PoleDevices pole_devices(const CoreView& view) {
  PoleDevices out{};
  for (const auto& [id, assembly] : view.model_assembly_templates()) {
    if (!assembly.pole_space.empty()) out[assembly.pole_space].push_back(&assembly);
  }
  // Those that lines run to come first in the draw, so that the surroundings of
  // a pole never change which of them it carries.
  for (auto& [space, devices] : out) {
    std::ranges::sort(devices, {}, [](const ModelAssemblyTemplate* device) {
      return std::pair{connect_socket_categories(*device).empty(), device->id};
    });
  }
  return out;
}

static PoleDecorationPlacement place_device(const VariationSettings& settings, const Pole& pole,
                                            const ModelAssemblyTemplate& device, double yaw_deg, bool turned) {
  const ModelAssemblyTemplateId id = device.id;
  const double stray_deg = connect_socket_categories(device).empty() ? kStreetTurnDeg : kDecorationTurnDeg;
  const Vec3d& place = pole.world_transform.position;
  const std::uint64_t turn = support::hash_combine(id, std::uint64_t{1});
  const std::uint64_t rise = support::hash_combine(id, std::uint64_t{2});
  PoleDecorationPlacement placement{};
  placement.assembly_id = id;
  placement.turned = turned;
  placement.root = pole.world_transform;
  // Turn around the physical pole axis, preserving its tilt. Replacing only
  // Euler Z would also turn the tilt direction and move the mounting datum.
  const PoleFrame frame = BuildPoleFrame(
      pole.world_transform, yaw_deg + (turned ? 90.0 : -90.0) + stray_deg * DrawAt(settings, place, turn));
  placement.root.rotation_euler_deg = transform_from_frame(frame, frame.origin).rotation_euler_deg;
  placement.root.position = placement.root.position +
      ScaleVec(frame.up, kDecorationRiseM * DrawAt(settings, place, rise));
  return placement;
}

// Keep the chosen assembly and root with the instances for downstream wiring.
static std::vector<PoleDecorationPlacement> pole_decorations_for(const CoreView& view, const PoleDevices& spaces,
                                                                 const Pole& pole) {
  const VariationSettings& settings = view.variation_settings();
  std::vector<PoleDecorationPlacement> chosen{};
  // Work gathers on some poles and passes others by. One draw shared by every
  // space of a pole leans them all the same way, about the share each was given.
  const double crowding = DrawAt(settings, pole.world_transform.position, 0x63726F7764ull);
  const auto around = view.pole_share_factors().find(pole.id);
  const auto share_of = [&](const ModelAssemblyTemplate& device) {
    if (around == view.pole_share_factors().end() || !connect_socket_categories(device).empty()) return device.pole_share;
    const auto times = around->second.find(device.id);
    return times == around->second.end() ? device.pole_share : device.pole_share * times->second;
  };
  for (const auto& [space, devices] : spaces) {
    std::uint64_t key = 1469598103934665603ull;
    hash_bytes(&key, space.data(), space.size());
    double share = 0.0;
    for (const ModelAssemblyTemplate* device : devices) share += device->pole_share;
    const double taken = share + std::max(0.0, std::min(share, 1.0 - share)) * crowding;
    double left = 0.5 + 0.5 * DrawAt(settings, pole.world_transform.position, key);
    left = left < taken || taken >= 1.0 ? left * share / taken : share + (left - taken) * (1.0 - share) / (1.0 - taken);
    for (const ModelAssemblyTemplate* device : devices) {
      left -= share_of(*device);
      if (left >= 0.0) continue;
      if (const auto yaw_deg = decoration_target_yaw_deg(view, pole, *device)) {
        chosen.push_back(place_device(settings, pole, *device, *yaw_deg,
                                      lines_lean_other_way(view, pole, *yaw_deg)));
      }
      break;
    }
  }
  return chosen;
}

std::vector<ObjectId> poles_to_dress_again(const CoreState& state, const std::vector<ObjectId>& pole_ids) {
  const CoreView view = state.view();
  const PoleDevices spaces = pole_devices(view);
  const auto& worn = view.cache_state().visual_model_instance_cache.pole_decorations;
  static const std::vector<PoleDecorationPlacement> bare{};
  std::vector<ObjectId> changed{};
  for (const ObjectId id : pole_ids) {
    const Pole* pole = view.poles().find(id);
    if (pole == nullptr) continue;
    const auto held = worn.find(id);
    if (!std::ranges::equal(pole_decorations_for(view, spaces, *pole), held == worn.end() ? bare : held->second, {},
                            &PoleDecorationPlacement::assembly_id, &PoleDecorationPlacement::assembly_id)) {
      changed.push_back(id);
    }
  }
  return changed;
}

namespace {

EditResult<ResolvedEndpointPlacement> resolve_endpoint_placement(
    const CoreState& state, const Port& port, double down_offset_m,
    const RowFixturePlacementPlan* row_fixture) {
  EditResult<ResolvedEndpointPlacement> out{};
  out.value.fixture_root.position = port.world_position;
  out.value.wire_endpoint = port.world_position;
  const EditResult<PortFixtureContext> context = port_fixture_context(state, port);
  if (!context.ok) {
    out.error = context.error;
    return out;
  }
  if (context.value.pole == nullptr) {
    out.ok = true;
    return out;
  }

  const PoleFrame frame = BuildPoleFrame(context.value.pole->world_transform,
                                         context.value.layout_yaw_deg);
  const double resolved_down_offset_m = std::max(0.0, down_offset_m);
  const Vec3d final_anchor = port.world_position - ScaleVec(frame.up, resolved_down_offset_m);
  const double placement_height_m = WorldPointToLocal(frame, final_anchor).z;
  Transformd fixture_root = transform_from_frame(frame, final_anchor);
  Vec3d seat = final_anchor;

  if (context.value.row_assembly != nullptr &&
      context.value.row_assembly->endpoint_mount_socket.has_value()) {
    const ModelAssemblyPart* mount_part = nullptr;
    const ModelAssemblyPart* bracket =
        row_fixture != nullptr && row_fixture->available && row_fixture->on_shaft
            ? part_fitted(*context.value.row_assembly, ModelFitMode::kPoleShaft) : nullptr;
    AssemblySocketRef held = *context.value.row_assembly->endpoint_mount_socket;
    if (bracket != nullptr) held.part_id = bracket->part_id;
    const ModelAssemblySocket* mount = socket_for(*context.value.row_assembly, held, &mount_part);
    if (mount == nullptr || mount_part == nullptr) {
      out.error = "model assembly unsupported: row endpoint mount socket does not resolve";
      return out;
    }
    const Transformd& row_root =
        row_fixture != nullptr && row_fixture->available ? row_fixture->root : fixture_root;
    const double row_height =
        row_fixture != nullptr && row_fixture->available ? row_fixture->placement_height_m : placement_height_m;
    const Vec3d row_offset =
        row_fixture != nullptr && row_fixture->available ? row_fixture->rigid_offset_world : Vec3d{};
    if (row_fixture == nullptr || !row_fixture->available) {
      instrumentation::count_row_fixture_fallback();
    }
    const bool on_arm = mount_part->fit_mode == ModelFitMode::kPoleArm;
    double arm_reach_m = row_fixture != nullptr ? row_fixture->arm_reach_m : 0.0;
    if (on_arm && arm_reach_m == 0.0) arm_reach_m = WorldPointToLocal(frame, port.world_position).y;
    const EditResult<Transformd> mount_world = resolve_model_part_world_transform(
        state, *context.value.pole, frame, row_height, row_root, row_offset, *mount_part, arm_reach_m);
    if (!mount_world.ok) {
      out.error = mount_world.error;
      return out;
    }
    const Vec3d row_reference_world = on_arm ? LocalPointToWorld(frame, {0.0, 0.0, row_height})
                                             : row_root.position + row_offset;
    if (on_arm && row_fixture != nullptr && row_fixture->available) {
      seat = seat + ScaleVec(frame.up, row_height - placement_height_m) +
             ScaleVec(frame.lateral, row_fixture->seat_shift_m);
    }
    const EditResult<Vec3d> mount_socket_world = resolve_part_socket_world(mount_world.value, *mount);
    if (!mount_socket_world.ok) {
      out.error = mount_socket_world.error;
      return out;
    }
    const Vec3d mount_delta_world = mount_socket_world.value - row_reference_world;
    fixture_root.position = seat + mount_delta_world;
    if (bracket != nullptr) fixture_root.position = mount_socket_world.value;
    if (row_fixture != nullptr && row_fixture->available) {
      fixture_root.rotation_euler_deg.z += row_fixture->clamp_turn_deg;
      fixture_root = bolted_on(fixture_root, *row_fixture);
    }
  }
  out.value.fixture_root = fixture_root;
  out.value.wire_endpoint = fixture_root.position;

  if (context.value.assembly != nullptr) {
    const ModelAssemblyPart* socket_part = nullptr;
    const ModelAssemblySocket* socket = socket_for(
        *context.value.assembly, *context.value.assembly->wire_socket, &socket_part);
    if (socket == nullptr || socket_part == nullptr) {
      out.error = "model assembly unsupported: endpoint wire socket does not resolve";
      return out;
    }
    const EditResult<Transformd> world = resolve_model_part_world_transform(
        state, *context.value.pole, frame, placement_height_m, fixture_root, {}, *socket_part);
    if (!world.ok) {
      out.error = world.error;
      return out;
    }
    const EditResult<Vec3d> socket_world = resolve_part_socket_world(world.value, *socket);
    if (!socket_world.ok) {
      out.error = socket_world.error;
      return out;
    }
    out.value.wire_endpoint = socket_world.value;
  }
  out.ok = true;
  return out;
}

} // namespace

EditResult<ResolvedEndpointPlacement> resolve_endpoint_placement(const CoreState& state,
                                                                  const Port& port,
                                                                  double down_offset_m) {
  const ModelPoleScope scope{port.owner_pole_id};
  EditResult<FixturePlacementPlanByPort> plan = fixture_placement_plan_from_cache(state, &scope);
  if (plan.ok) {
    const auto plan_it = plan.value.find(port.id);
    if (plan_it != plan.value.end() &&
        std::abs(plan_it->second.down_offset_m - std::max(0.0, down_offset_m)) <= kLengthToleranceM) {
      EditResult<ResolvedEndpointPlacement> out{};
      out.value.fixture_root = plan_it->second.endpoint_fixture_root;
      out.value.wire_endpoint = plan_it->second.wire_endpoint;
      out.ok = true;
      return out;
    }
  }
  instrumentation::count_endpoint_placement_fallback();
  return resolve_endpoint_placement(state, port, down_offset_m, nullptr);
}

EditResult<Vec3d> resolve_model_assembly_wire_socket(const CoreState& state, const Port& port,
                                                     double down_offset_m) {
  EditResult<Vec3d> out{};
  const EditResult<ResolvedEndpointPlacement> placement = resolve_endpoint_placement(state, port, down_offset_m);
  out.ok = placement.ok;
  out.error = placement.error;
  out.value = placement.value.wire_endpoint;
  return out;
}

namespace {

// Only a cable carried on a support line can hang below its support point; one
// bolted straight to the pole stays at its fitting. A support group keeps the
// deepest drop among its members, so without this one lowered cable takes the
// whole row down with it.
template <typename Endpoint>
double endpoint_down_offset_of(const CoreView& view, const Endpoint& endpoint) {
  if (!endpoint.default_lower_required && !endpoint.semantic.lower_required) {
    return 0.0;
  }
  const SavedBackbonePortBinding* binding =
      view.backbone_port_binding_for_port(endpoint.port_id);
  const auto bundle_template =
      binding == nullptr ? view.bundle_templates().end()
                         : view.bundle_templates().find(binding->bundle_template_id);
  if (bundle_template == view.bundle_templates().end() ||
      !bundle_template->second.span_visual_assembly.support_path_enabled) {
    return 0.0;
  }
  if (endpoint.branch_down_offset_m > 0.0) {
    return endpoint.branch_down_offset_m;
  }
  if (endpoint.endpoint_offset_z_m < 0.0) {
    return -endpoint.endpoint_offset_z_m;
  }
  if (endpoint.automatic_branch_down_offset_m > 0.0) {
    return endpoint.automatic_branch_down_offset_m;
  }
  return std::max(0.0, -endpoint.automatic_endpoint_offset_z_m);
}

} // namespace

double endpoint_down_offset(const CoreView& view, const EndpointLayoutRule& endpoint) {
  return endpoint_down_offset_of(view, endpoint);
}

namespace {

void append_fixture_placement_plan(EditResult<FixturePlacementPlanByPort>* out,
                                   const CoreState& state,
                                   const EndpointLayoutRule& endpoint,
                                   const ModelPoleScope* scope) {
  if (out == nullptr || !out->ok || endpoint.port_id == kInvalidObjectId) {
    return;
  }
  if (scope != nullptr) {
    // A port that is gone still has to reach the check further down that
    // reports it, so only a port on an untouched pole is dropped here.
    const Port* port = state.view().ports().find(endpoint.port_id);
    if (port != nullptr && !scope->contains(port->owner_pole_id)) {
      return;
    }
  }
  const double down_offset = endpoint_down_offset(state.view(), endpoint);
  FixturePlacementPlan plan{};
  plan.down_offset_m = down_offset;
  const auto [it, inserted] = out->value.emplace(endpoint.port_id, plan);
  if (!inserted) it->second.down_offset_m = std::max(it->second.down_offset_m, down_offset);
}

// Arms are cut to a few lengths and bolted up from a bucket: near enough, never exact.
constexpr double kArmTurnDeg = 9.0;
constexpr double kArmTiltDeg = 3.0;
constexpr double kArmToSpareM = 0.14;
constexpr double kClampTurnDeg = 14.0;
constexpr double kSeatSlipM = 0.06;

// Cables hung at nearly one height sit side by side on one arm, and every other
// cable has its own, so no arm is ever bare or runs through its neighbour.
void share_arms(const CoreState& state, const std::vector<RowFixtureContext>& rows,
                std::vector<RowFixturePlacementPlan>* plans) {
  const CoreView view = state.view();
  struct Seat {
    std::size_t row = 0;
    int side = 0;
    double from_pole_m = 0.0;
    double half_width_m = 0.0;
    double facing_deg = 0.0;
    std::uint64_t key = 0;
  };
  const VariationSettings& settings = view.variation_settings();
  std::vector<Seat> seats{};
  for (std::size_t index = 0; index < rows.size(); ++index) {
    const RowFixtureContext& row = rows[index];
    const auto assembly = view.model_assembly_templates().find(row.assembly_id);
    if (!(*plans)[index].available || assembly == view.model_assembly_templates().end() ||
        !has_arm(assembly->second)) continue;
    const PoleFrame frame = BuildPoleFrame(row.pole->world_transform, row.layout_yaw_deg);
    double low = std::numeric_limits<double>::infinity();
    double high = -low;
    for (const RowFixtureContext::Member& member : row.members) {
      const double lateral = WorldPointToLocal(frame, view.ports().find(member.port_id)->world_position).y;
      low = std::min(low, lateral);
      high = std::max(high, lateral);
    }
    const double center = 0.5 * (low + high);
    seats.push_back({index, center < 0.0 ? -1 : 1, std::abs(center), 0.5 * (high - low), row.layout_yaw_deg,
                     view.bundles().find(row.bundle_id)->placement_key});
  }
  const auto arm_order = [&](const Seat& seat) {
    const RowFixtureContext& row = rows[seat.row];
    return std::tuple(row.pole->id, row.assembly_id, seat.side, seat.facing_deg,
                      (*plans)[seat.row].placement_height_m, row.bundle_id);
  };
  const auto by_arm = [&](const Seat& a, const Seat& b) { return arm_order(a) < arm_order(b); };
  std::ranges::sort(seats, by_arm);
  // Rows a rounding apart face one way. Left apart, each starts its heights over
  // and lines metres from each other would be averaged onto one arm.
  for (std::size_t index = 1; index < seats.size(); ++index) {
    const Seat& before = seats[index - 1];
    Seat& seat = seats[index];
    if (rows[seat.row].pole == rows[before.row].pole && rows[seat.row].assembly_id == rows[before.row].assembly_id &&
        seat.side == before.side && seat.facing_deg - before.facing_deg <= kStrictAngleToleranceDeg) {
      seat.facing_deg = before.facing_deg;
    }
  }
  std::ranges::sort(seats, by_arm);
  for (std::size_t first = 0; first < seats.size();) {
    const RowFixtureContext& lead = rows[seats[first].row];
    double height_m = 0.0;
    std::size_t last = first;
    for (; last < seats.size(); ++last) {
      const RowFixtureContext& row = rows[seats[last].row];
      const double next_m = (*plans)[seats[last].row].placement_height_m;
      const double count = static_cast<double>(last - first);
      if (last > first &&
          (row.pole->id != lead.pole->id || row.assembly_id != lead.assembly_id ||
           seats[last].side != seats[first].side ||
           seats[last].facing_deg != seats[first].facing_deg ||
           next_m - height_m > route_support::kRowMergeDistanceM)) break;
      height_m = (height_m * count + next_m) / (count + 1.0);
    }
    std::ranges::sort(seats.begin() + first, seats.begin() + last, {}, [&](const Seat& seat) {
      return std::pair(seat.from_pole_m, rows[seat.row].bundle_id);
    });
    const PoleFrame frame = BuildPoleFrame(lead.pole->world_transform, lead.layout_yaw_deg);
    const auto by_hand = [&](const Seat& seat, std::uint64_t work) {
      return DrawAt(settings, lead.pole->world_transform.position, support::hash_combine(seat.key, work));
    };
    const Seat& nearest = seats[first];
    const bool needs_arm = last - first > 1 || nearest.from_pole_m + nearest.half_width_m > kShaftReachM;
    double taken_m = 0.0;
    for (std::size_t index = first; index < last; ++index) {
      const Seat& seat = seats[index];
      RowFixturePlacementPlan& plan = (*plans)[seat.row];
      const double inner_m = (index == first ? seat.from_pole_m
                                             : std::max(seat.from_pole_m, taken_m + seat.half_width_m +
                                                                             route_support::kSeatPitchM)) +
                             (needs_arm ? kSeatSlipM * std::abs(by_hand(seat, 1)) : 0.0);
      taken_m = inner_m + seat.half_width_m;
      plan.seat_shift_m = seat.side * (inner_m - seat.from_pole_m);
      plan.placement_height_m = height_m;
      plan.root = transform_from_frame(frame, LocalPointToWorld(frame, {0.0, 0.0, height_m}));
    }
    for (std::size_t index = first; index < last; ++index) {
      RowFixturePlacementPlan& plan = (*plans)[seats[index].row];
      plan.arm_reach_m = seats[index].side *
                         (taken_m + route_support::kReachMarginM + kArmToSpareM * std::abs(by_hand(nearest, 2)));
      plan.arm_turn_deg = kArmTurnDeg * by_hand(nearest, 3);
      plan.arm_tilt_deg = kArmTiltDeg * by_hand(nearest, 4);
      plan.clamp_turn_deg = kClampTurnDeg * by_hand(seats[index], 5);
      plan.carries_arm = index == first;
      // An arm is put up for what a bracket on the shaft cannot hold.
      plan.on_shaft = !needs_arm &&
                      part_fitted(view.model_assembly_templates().at(lead.assembly_id), ModelFitMode::kPoleShaft);
    }
    first = last;
  }
}

void attach_row_fixture_placement_plans(EditResult<FixturePlacementPlanByPort>* out,
                                        const CoreState& state,
                                        const ModelPoleScope* scope) {
  if (out == nullptr || !out->ok) {
    return;
  }
  EditResult<RowFixtureContexts> contexts = row_fixture_contexts(state, scope);
  if (!contexts.ok) {
    out->ok = false;
    out->error = contexts.error;
    return;
  }
  std::vector<RowFixturePlacementPlan> plans{};
  plans.reserve(contexts.value.rows.size());
  for (const RowFixtureContext& row : contexts.value.rows) {
    EditResult<RowFixturePlacementPlan> row_plan =
        row_fixture_placement_plan(state, row, out->value);
    if (!row_plan.ok) {
      out->ok = false;
      out->error = row_plan.error;
      return;
    }
    plans.push_back(std::move(row_plan.value));
  }
  share_arms(state, contexts.value.rows, &plans);
  for (std::size_t index = 0; index < plans.size(); ++index) {
    for (const RowFixtureContext::Member& member : contexts.value.rows[index].members) {
      for (ObjectId port_id : member.port_ids) {
        const auto plan_it = out->value.find(port_id);
        if (plan_it != out->value.end()) {
          plan_it->second.row_fixture = plans[index];
        }
      }
    }
  }
}

void resolve_endpoint_fixture_placements(EditResult<FixturePlacementPlanByPort>* out,
                                         const CoreState& state) {
  if (out == nullptr || !out->ok) {
    return;
  }
  const CoreView view = state.view();
  for (auto& [port_id, plan] : out->value) {
    const Port* port = view.ports().find(port_id);
    if (port == nullptr) {
      out->ok = false;
      out->error =
          "model assembly unsupported: endpoint fixture plan port is missing: " +
          std::to_string(port_id);
      return;
    }
    const RowFixturePlacementPlan* row_fixture =
        plan.row_fixture.available ? &plan.row_fixture : nullptr;
    EditResult<ResolvedEndpointPlacement> placement =
        resolve_endpoint_placement(state, *port, plan.down_offset_m, row_fixture);
    if (!placement.ok) {
      out->ok = false;
      out->error = placement.error;
      return;
    }
    plan.endpoint_fixture_root = placement.value.fixture_root;
    plan.wire_endpoint = placement.value.wire_endpoint;
  }
}

} // namespace

namespace {

EditResult<FixturePlacementPlanByPort> fixture_placement_plan_from_rule_pointers(
    const CoreState& state, const std::vector<const SpanLayoutRule*>& rules,
    const ModelPoleScope* scope) {
  instrumentation::count_fixture_plan_build();
  instrumentation::set_fixture_rule_count(rules.size());
  EditResult<FixturePlacementPlanByPort> out{};
  out.ok = true;
  for (const SpanLayoutRule* rule : rules) {
    append_fixture_placement_plan(&out, state, rule->start, scope);
    append_fixture_placement_plan(&out, state, rule->end, scope);
  }
  attach_row_fixture_placement_plans(&out, state, scope);
  resolve_endpoint_fixture_placements(&out, state);
  return out;
}

} // namespace

EditResult<FixturePlacementPlanByPort> fixture_placement_plan_from_rules(
    const CoreState& state, const std::vector<SpanLayoutRule>& rules,
    const ModelPoleScope* scope) {
  std::vector<const SpanLayoutRule*> pointers{};
  pointers.reserve(rules.size());
  for (const SpanLayoutRule& rule : rules) {
    pointers.push_back(&rule);
  }
  return fixture_placement_plan_from_rule_pointers(state, pointers, scope);
}

EditResult<std::optional<Vec3d>> resolve_row_lead_support(
    const CoreState& state, const Port& port, const std::string& connect_socket_name,
    const VisualModelInstanceCache& model_instances, const ModelPoleScope* scope,
    RowLeadSupportScratch& scratch) {
  EditResult<std::optional<Vec3d>> out{};
  out.ok = true;
  static constexpr std::string_view kConnectPrefix = "connect_";
  if (connect_socket_name.rfind(kConnectPrefix, 0) != 0) {
    return out;
  }
  const std::string support_name =
      "lead_" + connect_socket_name.substr(kConnectPrefix.size());
  const EditResult<PortFixtureContext> context = port_fixture_context(state, port);
  if (!context.ok) {
    out.ok = false;
    out.error = context.error;
    return out;
  }
  if (context.value.pole == nullptr || context.value.row_assembly == nullptr) {
    return out;
  }
  const ModelAssemblyPart* support_part = nullptr;
  const ModelAssemblySocket* support_socket = nullptr;
  for (const ModelAssemblyPart& part : context.value.row_assembly->parts) {
    for (const ModelAssemblySocket& socket : part.sockets) {
      if (socket.name == support_name) {
        support_part = &part;
        support_socket = &socket;
      }
    }
  }
  if (support_part == nullptr || support_socket == nullptr) {
    return out;
  }

  if (!scratch.built) {
    EditResult<RowFixtureContexts> contexts = row_fixture_contexts(state, scope);
    if (!contexts.ok) {
      out.ok = false;
      out.error = contexts.error;
      return out;
    }
    scratch.contexts = std::move(contexts.value);
    for (const VisualModelInstance& instance : model_instances.instances) {
      // Only the drawn poles' fittings can hold these wires, and keying the
      // rest would cost what the whole world holds.
      if (scope != nullptr && !scope->contains(instance.owner_pole_id)) continue;
      scratch.instance_by_key.emplace(instance.stable_key, &instance);
    }
    for (std::size_t i = 0; i < scratch.contexts.rows.size(); ++i) {
      for (const RowFixtureContext::Member& member : scratch.contexts.rows[i].members) {
        for (const ObjectId port_id : member.port_ids) {
          scratch.rows_by_port[port_id].push_back(i);
        }
      }
    }
    scratch.built = true;
  }
  const auto held_rows = scratch.rows_by_port.find(port.id);
  if (held_rows == scratch.rows_by_port.end()) {
    return out;
  }
  // The wire reads the fitting that was actually placed, so it cannot drift
  // from it when the row moves or the row placement is resolved elsewhere.
  for (const std::size_t row_index : held_rows->second) {
    const RowFixtureContext& row = scratch.contexts.rows[row_index];
    if (row.pole == nullptr) {
      continue;
    }
    const std::string key = "row:" + std::to_string(row.pole->id) + ":" +
                            row_key_text(row.row_key) + ":" + std::to_string(row.bundle_id) +
                            ":" + std::to_string(context.value.row_assembly->id) + ":" +
                            std::to_string(support_part->part_id);
    const auto instance = scratch.instance_by_key.find(key);
    if (instance == scratch.instance_by_key.end()) {
      continue;
    }
    const EditResult<Vec3d> socket_world =
        resolve_part_socket_world(instance->second->world_transform, *support_socket);
    if (!socket_world.ok) {
      out.ok = false;
      out.error = socket_world.error;
      return out;
    }
    out.value = socket_world.value;
    return out;
  }
  return out;
}

std::vector<ObjectId> spans_touching_scope(const CoreState& state, const ModelPoleScope& scope) {
  const BackboneIndex& index = state.view().backbone_index();
  std::unordered_set<ObjectId> found{};
  for (const ObjectId pole_id : scope) {
    const auto node = index.pole_node.find(pole_id);
    if (node == index.pole_node.end()) continue;
    const auto edges = index.node_edges.find(node->second);
    if (edges == index.node_edges.end()) continue;
    for (const ObjectId edge_id : edges->second) {
      const auto bundles = index.edge_bundles.find(edge_id);
      if (bundles == index.edge_bundles.end()) continue;
      for (const ObjectId edge_bundle_id : bundles->second) {
        const auto spans = index.edge_bundle_spans.find(edge_bundle_id);
        if (spans == index.edge_bundle_spans.end()) continue;
        found.insert(spans->second.begin(), spans->second.end());
      }
    }
  }
  std::vector<ObjectId> out(found.begin(), found.end());
  std::sort(out.begin(), out.end());
  return out;
}

EditResult<FixturePlacementPlanByPort> fixture_placement_plan_from_cache(
    const CoreState& state, const ModelPoleScope* scope) {
  instrumentation::count_fixture_plan_build();
  EditResult<FixturePlacementPlanByPort> out{};
  out.ok = true;
  const auto read_record =
      [&](ObjectId span_id, const SpanLayoutCacheRecord& record) {
        if (!out.ok) {
          return;
        }
        const SpanLayoutRule* rule = record.span_layout_rule();
        if (rule == nullptr) {
          return;
        }
        for (ObjectId port_id : {rule->start.port_id, rule->end.port_id}) {
          if (port_id != kInvalidObjectId &&
              state.view().ports().find(port_id) == nullptr) {
            const Span* span = state.view().spans().find(span_id);
            out.ok = false;
            out.error =
                "model assembly unsupported: span layout cache " +
                std::to_string(span_id) + " references missing Port " +
                std::to_string(port_id) + " while authoritative span is " +
                (span == nullptr
                     ? std::string("missing")
                     : "present with ports " + std::to_string(span->port_a_id) +
                           " and " + std::to_string(span->port_b_id));
            return;
          }
        }
        append_fixture_placement_plan(&out, state, rule->start, scope);
        append_fixture_placement_plan(&out, state, rule->end, scope);
      };
  const SpanLayoutCache& layout_cache = state.view().cache_state().span_layout_cache;
  if (scope == nullptr) {
    layout_cache.for_each_layout_record(
        [&](ObjectId span_id, const SpanLayoutCacheRecord& record, const SpanLayoutEntry&) {
          instrumentation::count_graph_scan_visit();
          read_record(span_id, record);
        });
  } else {
    // A plan only reaches the scope's poles, so only the spans that touch them
    // are worth reading.
    for (const ObjectId span_id : spans_touching_scope(state, *scope)) {
      const auto held = layout_cache.records_by_span.find(span_id);
      if (held == layout_cache.records_by_span.end()) continue;
      if (held->second.span_layout() == nullptr) continue;
      read_record(span_id, held->second);
    }
  }
  attach_row_fixture_placement_plans(&out, state, scope);
  resolve_endpoint_fixture_placements(&out, state);
  return out;
}

EditResult<FixturePlacementPlanByPort> fixture_placement_plan_from_cache_with_rules(
    const CoreState& state, const std::vector<SpanLayoutRule>& rules,
    const ModelPoleScope* scope) {
  instrumentation::count_fixture_rule_merge();
  // The cached rules are only read here, so the merge keeps pointers: a rule
  // owns a hash map, and copying every one of them cost more than the plan.
  std::unordered_map<ObjectId, const SpanLayoutRule*> rule_by_span{};
  const CoreView view = state.view();
  const SpanLayoutCache& layout_cache = view.cache_state().span_layout_cache;
  // A rule whose ends are both outside the scope is dropped by the plan anyway,
  // so only the spans that reach the scope's poles are worth reading.
  if (scope == nullptr) {
    layout_cache.for_each_layout_record(
        [&](ObjectId span_id, const SpanLayoutCacheRecord& record, const SpanLayoutEntry&) {
          const SpanLayoutRule* cached_rule = record.span_layout_rule();
          if (cached_rule != nullptr) {
            rule_by_span[span_id] = cached_rule;
          }
        });
  } else {
    for (const ObjectId pole_id : *scope) {
      const auto ports = view.relation_index().ports_by_pole.find(pole_id);
      if (ports == view.relation_index().ports_by_pole.end()) continue;
      for (const ObjectId port_id : ports->second) {
        const auto spans = view.connection_index().spans_by_port.find(port_id);
        if (spans == view.connection_index().spans_by_port.end()) continue;
        for (const ObjectId span_id : spans->second) {
          const SpanLayoutRule* cached_rule = layout_cache.rules_view(span_id).rule;
          if (cached_rule != nullptr) {
            rule_by_span[span_id] = cached_rule;
          }
        }
      }
    }
  }
  for (const SpanLayoutRule& rule : rules) {
    if (rule.span_id != kInvalidObjectId) {
      rule_by_span[rule.span_id] = &rule;
    }
  }
  std::vector<const SpanLayoutRule*> merged_rules{};
  merged_rules.reserve(rule_by_span.size());
  for (const auto& [span_id, rule] : rule_by_span) {
    static_cast<void>(span_id);
    merged_rules.push_back(rule);
  }
  std::sort(merged_rules.begin(), merged_rules.end(),
            [](const SpanLayoutRule* a, const SpanLayoutRule* b) { return a->span_id < b->span_id; });
  return fixture_placement_plan_from_rule_pointers(state, merged_rules, scope);
}

EditResult<VisualModelInstanceCache> materialize_model_assemblies(
    const CoreState& state, const FixturePlacementPlanByPort& fixture_plan,
    const ModelPoleScope* scope) {
  instrumentation::count_model_emit();
  EditResult<VisualModelInstanceCache> out{};
  const CoreView view = state.view();

  std::vector<const Pole*> poles{};
  if (scope == nullptr) {
    poles.reserve(view.poles().size());
    for (const Pole& pole : view.poles().items()) poles.push_back(&pole);
  } else {
    poles.reserve(scope->size());
    for (const ObjectId pole_id : *scope) {
      if (const Pole* pole = view.poles().find(pole_id)) poles.push_back(pole);
    }
    // Instances are compared against a full rebuild, which reads the poles in
    // the order the store holds them.
    std::sort(poles.begin(), poles.end(), [&](const Pole* a, const Pole* b) {
      return view.poles().index_of(a->id) < view.poles().index_of(b->id);
    });
  }

  for (const Pole* pole_held : poles) {
    const Pole& pole = *pole_held;
    const auto pole_type_it = view.pole_types().find(pole.pole_type_id);
    if (pole_type_it == view.pole_types().end() ||
        pole_type_it->second.pole_visual_assembly_id == kInvalidModelAssemblyTemplateId ||
        !in_scope(scope, pole.id)) {
      continue;
    }
    const auto assembly_it = view.model_assembly_templates().find(
        pole_type_it->second.pole_visual_assembly_id);
    if (assembly_it == view.model_assembly_templates().end()) {
      out.error = "model assembly unsupported: pole visual assembly is missing";
      return out;
    }
    std::string error{};
    append_instances(state, pole, 0.0, assembly_it->second, pole.world_transform, {},
                     "pole:" + std::to_string(pole.id), &out.value, &error,
                     [&, ground = pole_carries_ground_wire(view, pole)](const ModelAssemblyPart& part) {
                       return ground || !holds_ground_wire(part);
                     });
    if (!error.empty()) {
      out.error = std::move(error);
      return out;
    }
  }

  const PoleDevices devices = pole_devices(view);
  std::set<std::pair<ObjectId, ConnectionCategory>> tapped{};
  for (const Pole* pole_held : poles) {
    const Pole& pole = *pole_held;
    std::vector<PoleDecorationPlacement> decorations = pole_decorations_for(view, devices, pole);
    if (decorations.empty()) continue;
    for (const PoleDecorationPlacement& decoration : decorations) {
      const ModelAssemblyTemplate& assembly = view.model_assembly_templates().at(decoration.assembly_id);
      for (const ConnectionCategory category : connect_socket_categories(assembly)) tapped.emplace(pole.id, category);
      std::string error{};
      append_instances(state, pole, 0.0, assembly, decoration.root, {},
                       "pole-decoration:" + std::to_string(pole.id), &out.value, &error,
                       kEveryPart);
      if (!error.empty()) {
        out.error = std::move(error);
        return out;
      }
    }
    out.value.pole_decorations.emplace(pole.id, std::move(decorations));
  }

  EditResult<RowFixtureContexts> contexts = row_fixture_contexts(state, scope);
  if (!contexts.ok) {
    out.error = contexts.error;
    return out;
  }

  RadialBands bands{};
  for (const RowFixtureContext& row : contexts.value.rows) {
    const auto assembly_it = view.model_assembly_templates().find(row.assembly_id);
    if (assembly_it == view.model_assembly_templates().end()) {
      out.error = "model assembly unsupported: row fixture assembly is missing";
      return out;
    }
    const RowFixturePlacementPlan* row_plan = nullptr;
    for (const RowFixtureContext::Member& member : row.members) {
      const auto plan_it = fixture_plan.find(member.port_id);
      if (plan_it != fixture_plan.end() && plan_it->second.row_fixture.available) {
        row_plan = &plan_it->second.row_fixture;
        break;
      }
    }
    if (row_plan == nullptr || (row_plan->arm_reach_m != 0.0 && !row_plan->carries_arm)) continue;
    const bool leads =
        tapped.contains({row.pole->id, view.bundle_templates().at(row.bundle_template_id).category});
    const ModelFitMode unused = row_plan->on_shaft ? ModelFitMode::kPoleArm : ModelFitMode::kPoleShaft;
    std::string error{};
    const bool turned = leads && lines_lean_other_way(view, *row.pole, row_plan->root.rotation_euler_deg.z);
    const auto append_row = [&](const Transformd& root, const auto& used) {
      append_instances(
          state, *row.pole, row_plan->placement_height_m, assembly_it->second, root,
          row_plan->rigid_offset_world,
          "row:" + std::to_string(row.pole->id) + ":" + row_key_text(row.row_key) + ":" +
              std::to_string(row.bundle_id),
          &out.value, &error, used, row_plan, &bands);
    };
    append_row(row_plan->root, [&](const ModelAssemblyPart& part) {
      return part.fit_mode != unused && (!holds_leads(part) || (leads && !turned));
    });
    if (turned && error.empty()) {
      const PoleFrame facing =
          BuildPoleFrame(row.pole->world_transform, row_plan->root.rotation_euler_deg.z + 180.0);
      append_row(transform_from_frame(facing, row_plan->root.position), [&](const ModelAssemblyPart& part) {
        return part.fit_mode != unused && holds_leads(part);
      });
    }
    if (!error.empty()) {
      out.error = std::move(error);
      return out;
    }
  }

  for (const RowFixtureContexts::Endpoint& endpoint : contexts.value.endpoints) {
    const ObjectId port_id = endpoint.port_id;
    const Port* port = view.ports().find(port_id);
    if (port == nullptr) {
      continue;
    }
    const EditResult<PortFixtureContext> context = port_fixture_context(state, *port);
    if (!context.ok) {
      out.error = context.error;
      return out;
    }
    if (context.value.assembly == nullptr || context.value.pole == nullptr) {
      continue;
    }
    const PoleFrame frame = BuildPoleFrame(context.value.pole->world_transform,
                                           context.value.layout_yaw_deg);
    const double height_m = WorldPointToLocal(frame, port->world_position).z;
    ResolvedEndpointPlacement placement{};
    const auto plan_it = fixture_plan.find(port->id);
    if (plan_it == fixture_plan.end()) {
      continue;
    }
    placement.fixture_root = plan_it->second.endpoint_fixture_root;
    placement.wire_endpoint = plan_it->second.wire_endpoint;
    std::string error{};
    append_instances(state, *context.value.pole, height_m, *context.value.assembly,
                     placement.fixture_root, {},
                     "port:" + std::to_string(port->id),
                     &out.value, &error, kEveryPart);
    if (!error.empty()) {
      out.error = std::move(error);
      return out;
    }
  }

  std::sort(out.value.instances.begin(), out.value.instances.end(),
            [](const VisualModelInstance& a, const VisualModelInstance& b) {
              return a.stable_key < b.stable_key;
            });
  out.ok = true;
  return out;
}

EditResult<VisualModelInstanceCache> materialize_model_assemblies(
    const CoreState& state, const std::vector<SpanLayoutRule>& rules,
    const ModelPoleScope* scope) {
  EditResult<FixturePlacementPlanByPort> fixture_plan =
      fixture_placement_plan_from_cache_with_rules(state, rules, scope);
  if (!fixture_plan.ok) {
    EditResult<VisualModelInstanceCache> out{};
    out.error = fixture_plan.error;
    return out;
  }
  return materialize_model_assemblies(state, fixture_plan.value, scope);
}

ModelPoleScope model_pole_scope(const CoreState& state, const std::vector<ObjectId>& span_ids) {
  const CoreView view = state.view();
  ModelPoleScope scope{};
  for (ObjectId span_id : span_ids) {
    const Span* span = view.spans().find(span_id);
    if (span == nullptr) {
      continue;
    }
    for (ObjectId port_id : {span->port_a_id, span->port_b_id}) {
      const Port* port = view.ports().find(port_id);
      if (port != nullptr && port->owner_pole_id != kInvalidObjectId) {
        scope.insert(port->owner_pole_id);
      }
    }
  }
  return scope;
}

} // namespace city::wire::generation::backbone
